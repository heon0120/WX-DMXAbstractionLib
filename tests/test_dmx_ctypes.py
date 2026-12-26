# SPDX-License-Identifier: GPL-3.0-only
"""명세 7장 검증 시나리오 (Python ctypes).

실행:
    python tests/test_dmx_ctypes.py                  # 하드웨어 불필요한 테스트만
    python tests/test_dmx_ctypes.py --port COM5      # + 실제 포트 테스트 (Linux: --port /dev/ttyUSB0)
    python tests/test_dmx_ctypes.py --lib path/to/dmx_ft232.dll

하드웨어 테스트는 ADAM-4561 등 수신기를 연결해 두면 와이어 쪽도 육안/스코프로 확인할 수 있다.
테스트 중 프레임이 실제로 송출되므로 조명 장비를 연결했다면 주의.
"""
import argparse
import ctypes
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "python"))
from dmx_ft232 import (DMX_ERR_INVALID_ARG, DMX_ERR_NOT_RUNNING, DMX_ERR_PORT_OPEN, DMX_OK,  # noqa: E402
                       Dmx, DmxError, load_library)

_results = []


def check(name, cond, detail=""):
    _results.append(bool(cond))
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))


def last_err(lib, ctx):
    n = lib.dmx_last_error(ctx, None, 0)
    buf = ctypes.create_string_buffer(n)
    lib.dmx_last_error(ctx, buf, n)
    return buf.value.decode()


# ------------------------------------------------------------------ 하드웨어 불필요
def test_invalid_args(lib):
    print("잘못된 인자 -> 크래시 없이 음수 코드 + dmx_last_error()")
    check("create(NULL port) == NULL", not lib.dmx_create(None, 512))
    check("  last_error(NULL) 설명 있음", "port_name" in last_err(lib, None), last_err(lib, None))
    check("create('') == NULL", not lib.dmx_create(b"", 512))
    check("create(ch=0) == NULL", not lib.dmx_create(b"COM_X", 0))
    check("create(ch=513) == NULL", not lib.dmx_create(b"COM_X", 513))

    ctx = lib.dmx_create(b"COM_NOT_EXIST", 16)
    check("create(valid) != NULL (포트는 아직 안 연다)", bool(ctx))
    check("set_channel(0) -> INVALID_ARG", lib.dmx_set_channel(ctx, 0, 1) == DMX_ERR_INVALID_ARG)
    check("  last_error 가 채널 범위를 설명", "out of range" in last_err(lib, ctx), last_err(lib, ctx))
    check("set_channel(count+1) -> INVALID_ARG", lib.dmx_set_channel(ctx, 17, 1) == DMX_ERR_INVALID_ARG)
    check("set_channel(1) / (count) OK",
          lib.dmx_set_channel(ctx, 1, 1) == DMX_OK and lib.dmx_set_channel(ctx, 16, 1) == DMX_OK)

    data = (ctypes.c_uint8 * 4)(1, 2, 3, 4)
    check("set_channels(NULL) -> INVALID_ARG", lib.dmx_set_channels(ctx, 1, None, 4) == DMX_ERR_INVALID_ARG)
    check("set_channels(count=0) -> INVALID_ARG", lib.dmx_set_channels(ctx, 1, data, 0) == DMX_ERR_INVALID_ARG)
    check("set_channels(start=0) -> INVALID_ARG", lib.dmx_set_channels(ctx, 0, data, 4) == DMX_ERR_INVALID_ARG)
    check("set_channels(범위 초과) -> INVALID_ARG", lib.dmx_set_channels(ctx, 15, data, 4) == DMX_ERR_INVALID_ARG)
    check("set_channels(count=SIZE_MAX) 오버플로 방어",
          lib.dmx_set_channels(ctx, 2, data, ctypes.c_size_t(-1).value) == DMX_ERR_INVALID_ARG)
    check("set_channels(경계 13..16) OK", lib.dmx_set_channels(ctx, 13, data, 4) == DMX_OK)

    u64 = ctypes.c_uint64
    f = u64(99)
    check("get_stats(out NULL 허용)", lib.dmx_get_stats(ctx, None, None) == DMX_OK)
    check("get_stats 초기값 0", lib.dmx_get_stats(ctx, ctypes.byref(f), None) == DMX_OK and f.value == 0)

    check("NULL ctx 인자들 -> INVALID_ARG(크래시 없음)",
          lib.dmx_start(None) == DMX_ERR_INVALID_ARG and lib.dmx_stop(None) == DMX_ERR_INVALID_ARG and
          lib.dmx_set_paused(None, 1) == DMX_ERR_INVALID_ARG and lib.dmx_blackout(None) == DMX_ERR_INVALID_ARG and
          lib.dmx_set_timing(None, 120, 16, 25000) == DMX_ERR_INVALID_ARG)
    lib.dmx_destroy(None)
    check("destroy(NULL) 안전", True)

    check("stop(실행 중 아님) -> NOT_RUNNING", lib.dmx_stop(ctx) == DMX_ERR_NOT_RUNNING)
    check("start(없는 포트) -> PORT_OPEN", lib.dmx_start(ctx) == DMX_ERR_PORT_OPEN, last_err(lib, ctx))

    # last_error 버퍼 처리: 크기 조회 / 잘림
    need = lib.dmx_last_error(ctx, None, 0)
    small = ctypes.create_string_buffer(8)
    n = lib.dmx_last_error(ctx, small, 8)
    check("last_error 크기조회 > 길이, 작은 버퍼는 잘림+NUL", need > 8 and n == 7 and len(small.value) == 7)
    lib.dmx_destroy(ctx)


def test_timing(lib):
    print("타이밍 검증 (주기 하한 = max(1204, break+mab+(1+N)*44) us)")
    ctx = lib.dmx_create(b"X", 512)
    check("min_interval(512,120,16) == 22708", lib.dmx_min_frame_interval_us(512, 120, 16) == 22708)
    check("기본값 25000/120/16 허용", lib.dmx_set_timing(ctx, 120, 16, 25000) == DMX_OK)
    check("주기 1000us (512ch) 거부 - 물리적으로 불가능", lib.dmx_set_timing(ctx, 120, 16, 1000) == DMX_ERR_INVALID_ARG)
    check("  메시지에 최소값 포함", "22708" in last_err(lib, ctx), last_err(lib, ctx))
    check("break 91us 거부 / 92us 허용",
          lib.dmx_set_timing(ctx, 91, 16, 25000) == DMX_ERR_INVALID_ARG and lib.dmx_set_timing(ctx, 92, 16, 25000) == DMX_OK)
    check("mab 11us 거부 / 12us 허용",
          lib.dmx_set_timing(ctx, 120, 11, 25000) == DMX_ERR_INVALID_ARG and lib.dmx_set_timing(ctx, 120, 12, 25000) == DMX_OK)
    check("주기 상한(800ms) 초과 거부", lib.dmx_set_timing(ctx, 120, 16, 800_001) == DMX_ERR_INVALID_ARG)
    lib.dmx_destroy(ctx)

    ctx = lib.dmx_create(b"X", 24)
    check("24채널은 1.5ms 주기도 가능", lib.dmx_set_timing(ctx, 120, 16, 1500) == DMX_OK)
    lib.dmx_destroy(ctx)


# ------------------------------------------------------------------ 하드웨어 필요
def test_hardware(lib, port):
    print(f"실제 포트 시나리오 ({port})")
    with Dmx(port, 512, lib._name) as d:
        check("create -> start", (d.start() or True))
        d.start()  # 멱등
        check("start 중복 호출 OK", True)
        d.set_channels(1, [255, 128, 64, 32])
        d.set_channel(512, 7)

        # 채널 값이 바뀌지 않아도 25ms 주기(≈40Hz)로 계속 송출되는가?
        f0, e0 = d.stats()
        time.sleep(1.0)
        f1, e1 = d.stats()
        rate = f1 - f0
        # Windows+FTDI 는 Break 가 ~1-2ms 로 늘어나 약간 느릴 수 있다 -> 허용 범위를 넓게
        check("Refresh: 1초간 프레임 수 증가 (기대 ≈ 30~42)", 25 <= rate <= 45, f"{rate} frames/s, errors+={e1 - e0}")
        check("오류 없음", e1 == e0)

        # 일시정지 / 재개
        d.set_paused(True)
        time.sleep(0.1)                       # 진행 중이던 프레임이 끝나도록
        p0, _ = d.stats()
        time.sleep(0.5)
        p1, _ = d.stats()
        check("paused: 프레임 증가 없음", p1 == p0, f"{p0}->{p1}")
        d.set_paused(False)
        time.sleep(0.5)
        p2, _ = d.stats()
        check("resume: 프레임 증가 재개", p2 > p1, f"{p1}->{p2}")

        # 타이밍 변경: 40Hz -> 약 20Hz
        d.set_timing(120, 16, 50000)
        time.sleep(0.2)
        t0, _ = d.stats()
        time.sleep(1.0)
        t1, _ = d.stats()
        check("주기 50ms 로 변경 -> 약 20 fps", 15 <= t1 - t0 <= 22, f"{t1 - t0} frames/s")

        # stop 응답성: 주기를 1초로 늘려 둔 상태에서도 수십 ms 안에 멈춰야 한다
        d.set_timing(120, 16, 1_000_000)
        time.sleep(0.1)
        t = time.perf_counter()
        d.stop()
        dt = (time.perf_counter() - t) * 1000
        check("stop 응답 < 100ms (주기 1s 설정에서도)", dt < 100, f"{dt:.1f} ms")
        check("stop 재호출 -> 무시됨(래퍼) / C 는 NOT_RUNNING", lib.dmx_stop(d._ctx) == DMX_ERR_NOT_RUNNING)
    check("with 종료 후 destroy 완료", True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="예: COM5 또는 /dev/ttyUSB0 (생략 시 하드웨어 테스트 건너뜀)")
    ap.add_argument("--lib", help="라이브러리 경로 (기본: 자동 탐색 또는 $DMX_FT232_LIB)")
    args = ap.parse_args()

    lib = load_library(args.lib)
    print("dmx_ft232 version:", lib.dmx_version().decode())
    test_invalid_args(lib)
    test_timing(lib)
    with Dmx("unused", 8, args.lib) as d:
        d.set_rts_mode(1)
        check("initial link status", d.link_status() == (0, 0, None))
        check("initial timing stats", d.timing_stats() == (0, None, 0))
        for name, action, expected in [
            ("blackout while stopped", d.stop_with_blackout, DMX_ERR_NOT_RUNNING),
            ("channel overflow", lambda: d.set_channel(65537, 1), DMX_ERR_INVALID_ARG),
            ("value overflow", lambda: d.set_channel(1, 256), DMX_ERR_INVALID_ARG),
            ("start channel overflow", lambda: d.set_channels(65537, [1]), DMX_ERR_INVALID_ARG),
            ("timing overflow", lambda: d.set_timing(2**32 + 120, 16, 25000), DMX_ERR_INVALID_ARG),
        ]:
            try:
                action()
            except DmxError as error:
                check(name, error.code == expected)
            else:
                check(name, False)
    if args.port:
        test_hardware(lib, args.port)
    else:
        print("(하드웨어 테스트 건너뜀: --port 지정 시 실행)")

    ok = all(_results)
    print(f"\n{sum(_results)}/{len(_results)} passed")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
