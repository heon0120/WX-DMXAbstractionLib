# SPDX-License-Identifier: GPL-3.0-only
"""dmx_ft232 - ctypes 래퍼.

C 라이브러리(dmx_ft232.dll / libdmx_ft232.so)를 파이썬 객체로 감싼다.

ctypes 에서 가장 흔한 사고 두 가지를 이 모듈이 막아 준다:
  1) 함수마다 argtypes/restype 을 지정하지 않으면 기본 restype 이 c_int(32비트)라서
     64비트에서 dmx_create 가 돌려주는 포인터가 잘려 크래시가 난다  ->  restype=c_void_p 로 고정.
  2) 파이썬 3.8+ (Windows)는 DLL 검색 경로에 PATH 를 쓰지 않는다 -> 절대 경로로 로드.

사용 예:
    from dmx_ft232 import Dmx
    with Dmx("COM5", 512) as d:          # 컨텍스트 매니저: 끝나면 stop + destroy
        d.start()
        d.set_channels(1, [255, 128, 0])  # CH1..CH3
        d.set_channel(10, 200)
        print(d.stats())                  # (frames_tx, tx_errors)
"""
from __future__ import annotations

import ctypes
import os
import sys
from ctypes import (POINTER, byref, c_char_p, c_int, c_uint, c_size_t, c_uint8, c_uint16,
                    c_uint32, c_uint64, c_void_p, create_string_buffer)
from typing import Iterable, Optional, Tuple

# 상태 코드 (dmx_ft232.h 의 dmx_status_t 와 동일해야 한다)
DMX_OK = 0
DMX_ERR_INVALID_ARG = -1
DMX_ERR_PORT_OPEN = -2
DMX_ERR_IO = -3
DMX_ERR_THREAD = -4
DMX_ERR_NOT_RUNNING = -5

DMX_MAX_CHANNELS = 512
DMX_RTS_OFF, DMX_RTS_ON = range(2)
DMX_LINK_STOPPED, DMX_LINK_STARTING, DMX_LINK_OK, DMX_LINK_ERROR, DMX_LINK_RECONNECTING = range(5)


def _unsigned(value: int, bits: int) -> int:
    # ctypes silently truncates out-of-range integers.
    if not 0 <= value < (1 << bits):
        raise DmxError(DMX_ERR_INVALID_ARG, f"outside uint{bits} range: {value}")
    return value


class DmxError(RuntimeError):
    """C 라이브러리가 음수 상태 코드를 돌려줬을 때 발생. .code 에 상태 코드, 메시지에 dmx_last_error()."""

    def __init__(self, code: int, message: str):
        super().__init__(f"[{code}] {message}")
        self.code = code


def _default_library_path() -> str:
    """환경변수 DMX_FT232_LIB > 이 파일 주변의 빌드 산출물 순서로 탐색."""
    env = os.environ.get("DMX_FT232_LIB")
    if env:
        return env
    name = "dmx_ft232.dll" if sys.platform == "win32" else "libdmx_ft232.so"
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        os.path.join(here, name),
        os.path.join(here, "..", "build", name),
        os.path.join(here, "..", "build", "Release", name),   # Visual Studio 다중 구성 생성기
        os.path.join(here, "..", "build", "Debug", name),
    ]
    for c in candidates:
        if os.path.isfile(c):
            return os.path.abspath(c)
    raise FileNotFoundError(f"{name} not found. Build it or set DMX_FT232_LIB. Tried: {candidates}")


def load_library(path: Optional[str] = None) -> ctypes.CDLL:
    """라이브러리를 로드하고 모든 함수의 시그니처를 선언한다 (C 헤더와 1:1)."""
    lib = ctypes.CDLL(path or _default_library_path())      # cdecl 호출 규약

    lib.dmx_create.argtypes = [c_char_p, c_uint16]
    lib.dmx_create.restype = c_void_p                        # ★ 포인터 잘림 방지

    lib.dmx_destroy.argtypes = [c_void_p]
    lib.dmx_destroy.restype = None

    lib.dmx_set_timing.argtypes = [c_void_p, c_uint32, c_uint32, c_uint32]
    lib.dmx_set_timing.restype = c_int

    lib.dmx_min_frame_interval_us.argtypes = [c_uint16, c_uint32, c_uint32]
    lib.dmx_min_frame_interval_us.restype = c_uint32

    for fn in ("dmx_start", "dmx_stop", "dmx_blackout"):
        getattr(lib, fn).argtypes = [c_void_p]
        getattr(lib, fn).restype = c_int

    lib.dmx_stop_with_blackout.argtypes = [c_void_p, c_uint]
    lib.dmx_stop_with_blackout.restype = c_int
    lib.dmx_set_rts_mode.argtypes = [c_void_p, c_int]
    lib.dmx_set_rts_mode.restype = c_int
    lib.dmx_get_link_status.argtypes = [c_void_p, POINTER(c_int), POINTER(c_uint64), POINTER(c_uint64)]
    lib.dmx_get_link_status.restype = c_int
    lib.dmx_get_timing_stats.argtypes = [c_void_p, POINTER(c_uint32), POINTER(c_uint32), POINTER(c_uint32)]
    lib.dmx_get_timing_stats.restype = c_int

    lib.dmx_set_paused.argtypes = [c_void_p, c_int]
    lib.dmx_set_paused.restype = c_int

    lib.dmx_set_channel.argtypes = [c_void_p, c_uint16, c_uint8]
    lib.dmx_set_channel.restype = c_int

    lib.dmx_set_channels.argtypes = [c_void_p, c_uint16, POINTER(c_uint8), c_size_t]
    lib.dmx_set_channels.restype = c_int

    lib.dmx_get_stats.argtypes = [c_void_p, POINTER(c_uint64), POINTER(c_uint64)]
    lib.dmx_get_stats.restype = c_int

    lib.dmx_last_error.argtypes = [c_void_p, c_char_p, c_size_t]
    lib.dmx_last_error.restype = c_size_t

    lib.dmx_version.argtypes = []
    lib.dmx_version.restype = c_char_p
    return lib


class Dmx:
    """하나의 DMX 유니버스(= dmx_context_t)를 감싸는 객체."""

    def __init__(self, port: str, channel_count: int = DMX_MAX_CHANNELS, lib_path: Optional[str] = None):
        self._ctx = None
        if "\x00" in port:
            raise DmxError(DMX_ERR_INVALID_ARG, "NUL in port name")
        self._lib = load_library(lib_path)
        self._ctx = self._lib.dmx_create(port.encode("ascii"), _unsigned(channel_count, 16))
        if not self._ctx:
            raise DmxError(DMX_ERR_INVALID_ARG, self.last_error(None))
        self.channel_count = channel_count

    # ---- 내부 유틸 ------------------------------------------------------
    def last_error(self, ctx="self") -> str:
        """마지막 오류 문자열. 크기 조회(buf=NULL) -> 할당 -> 복사의 2단계 패턴."""
        handle = self._ctx if ctx == "self" else ctx
        need = self._lib.dmx_last_error(handle, None, 0)
        buf = create_string_buffer(need)
        self._lib.dmx_last_error(handle, buf, need)
        return buf.value.decode("ascii", errors="replace")

    def _check(self, rc: int) -> None:
        if rc < 0:
            raise DmxError(rc, self.last_error())

    def _handle(self):
        if not self._ctx:
            raise DmxError(DMX_ERR_INVALID_ARG, "context already destroyed")
        return self._ctx

    # ---- 수명 -----------------------------------------------------------
    def start(self) -> None:
        self._check(self._lib.dmx_start(self._handle()))

    def stop(self) -> None:
        """실행 중이 아니면 조용히 무시 (정리 코드에서 편하도록)."""
        rc = self._lib.dmx_stop(self._handle())
        if rc not in (DMX_OK, DMX_ERR_NOT_RUNNING):
            raise DmxError(rc, self.last_error())

    def stop_with_blackout(self, frames: int = 3) -> None:
        self._check(self._lib.dmx_stop_with_blackout(self._handle(), _unsigned(frames, 32)))

    def set_rts_mode(self, mode: int) -> None:
        if mode not in (DMX_RTS_OFF, DMX_RTS_ON):
            raise DmxError(DMX_ERR_INVALID_ARG, "RTS mode must be 0 or 1")
        self._check(self._lib.dmx_set_rts_mode(self._handle(), mode))

    def link_status(self) -> Tuple[int, int, Optional[int]]:
        """State, reconnect count and ms since last success (None before first success)."""
        state, count, age = c_int(), c_uint64(), c_uint64()
        self._check(self._lib.dmx_get_link_status(self._handle(), byref(state), byref(count), byref(age)))
        return state.value, count.value, None if age.value == 2**64 - 1 else age.value

    def timing_stats(self) -> Tuple[int, Optional[int], int]:
        """Last period, minimum period (None until measured) and last Break + MAB call duration in microseconds."""
        last, minimum, duration = c_uint32(), c_uint32(), c_uint32()
        self._check(self._lib.dmx_get_timing_stats(
            self._handle(), byref(last), byref(minimum), byref(duration)))
        return last.value, None if minimum.value == 2**32 - 1 else minimum.value, duration.value

    def close(self) -> None:
        """stop + destroy. 여러 번 호출해도 안전. 이후 이 객체는 사용 불가."""
        if self._ctx:
            self._lib.dmx_destroy(self._ctx)     # destroy 가 내부에서 stop 도 한다
            self._ctx = None

    def __enter__(self) -> "Dmx":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def __del__(self) -> None:                   # 안전망. 가능하면 close()/with 를 쓸 것.
        try:
            self.close()
        except Exception:
            pass

    # ---- 설정 -----------------------------------------------------------
    def set_timing(self, break_us: int, mab_us: int, frame_interval_us: int) -> None:
        self._check(self._lib.dmx_set_timing(self._handle(), _unsigned(break_us, 32),
                                             _unsigned(mab_us, 32), _unsigned(frame_interval_us, 32)))

    def min_frame_interval_us(self, break_us: int = 120, mab_us: int = 16) -> int:
        return self._lib.dmx_min_frame_interval_us(self.channel_count, _unsigned(break_us, 32), _unsigned(mab_us, 32))

    def set_paused(self, paused: bool) -> None:
        self._check(self._lib.dmx_set_paused(self._handle(), 1 if paused else 0))

    # ---- 채널 -----------------------------------------------------------
    def set_channel(self, ch: int, value: int) -> None:
        """ch 는 1-based. 값 0..255."""
        self._check(self._lib.dmx_set_channel(self._handle(), _unsigned(ch, 16), _unsigned(value, 8)))

    def set_channels(self, start_ch: int, values: Iterable[int]) -> None:
        data = bytes(values)                      # 0..255 범위를 벗어나면 ValueError (C 에 닿기 전에 차단)
        arr = (c_uint8 * len(data)).from_buffer_copy(data)
        self._check(self._lib.dmx_set_channels(self._handle(), _unsigned(start_ch, 16), arr, len(data)))

    def blackout(self) -> None:
        self._check(self._lib.dmx_blackout(self._handle()))

    # ---- 진단 -----------------------------------------------------------
    def stats(self) -> Tuple[int, int]:
        """(frames_tx, tx_errors)"""
        frames, errors = c_uint64(0), c_uint64(0)
        self._check(self._lib.dmx_get_stats(self._handle(), byref(frames), byref(errors)))
        return frames.value, errors.value

    @property
    def version(self) -> str:
        return self._lib.dmx_version().decode("ascii")
