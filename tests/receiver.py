# SPDX-License-Identifier: GPL-3.0-only
"""송신(dmx_ft232) -> RS-485 -> 다른 포트의 수신기로 와이어 레벨 검증 (상세 로깅 버전).

배선:  송신 변환기(COM5)의 A,B,GND  ->  수신 변환기(COM6)의 A,B,GND  (A-A, B-B)
       (길이가 짧아도 버스 양 끝에 120옴 종단이 있으면 안정적. 극성이 뒤집히면 쓰레기값이 들어온다.)

실행 (tests 폴더에서):
    pip install pyserial
    python receiver.py --tx COM5 --rx COM6
    python receiver.py --tx COM5 --rx COM6 --channels 512 --phase-seconds 2
    python receiver.py --tx COM5 --rx COM6 --log-chunks --max-event-logs 50
"""

import argparse
import os
import sys
import threading
import time

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "python")
)
from dmx_ft232 import Dmx  # noqa: E402

try:
    import serial  # pyserial
except ImportError:
    sys.exit("pyserial 이 필요합니다:  pip install pyserial")

MARKER = 0xA5
MARKER_SEQ = bytes([0x00, MARKER])  # Start Code 다음에 마커가 오는 위치 = 프레임 시작


def build_frames(n):
    """카운터 c=1..255 에 대한 채널 데이터(길이 n) 미리 계산. 인덱스 0 = ch1."""
    frames = [None] * 256
    for c in range(1, 256):
        f = bytearray(n)
        f[0] = MARKER
        f[1] = c
        for k in range(3, n + 1):
            f[k - 1] = (c + k) & 0xFF
        frames[c] = bytes(f)
    return frames


def fmt_hex(b, limit=48):
    """바이트열을 공백 구분 16진수로 변환(길이 제한 포함)."""
    if not b:
        return "(없음)"
    view = b[:limit]
    s = bytes(view).hex(" ")
    if len(b) > limit:
        s += f" ... (+{len(b) - limit}B)"
    return s


# --------------------------------------------------------------------------- 수신기
class Receiver(threading.Thread):
    """수신 포트를 읽어 프레임을 자르고 검증하며 상세 로그를 수집하는 스레드."""

    def __init__(
        self,
        ser,
        n,
        t_origin=None,
        log_chunks=False,
        live_events=True,
        max_event_logs=30,
    ):
        super().__init__(daemon=True)
        self.ser, self.n = ser, n
        self.t_origin = time.perf_counter() if t_origin is None else t_origin
        self.log_chunks = log_chunks
        self.live_events = live_events
        self.max_event_logs = max_event_logs

        self.frames_ref = build_frames(n)
        self.lock = threading.Lock()
        self.stop_flag = threading.Event()
        self.buf = bytearray()
        self.last_c = None
        self._last_good_c = None
        self._last_frame_end_t = None

        # 누적 통계 (lock 으로 보호)
        self.bytes = 0
        self.zero_bytes = 0
        self.nonzero_bytes = 0
        self.read_calls = 0
        self.frames = 0  # 마커로 잘려 나온 프레임 수
        self.bad = 0  # 내용이 어떤 c 와도 일치하지 않는 프레임 (tearing/깨짐)
        self.reordered = 0  # 카운터가 거꾸로 간 횟수
        self.buffer_drops = 0  # 마커 미발견으로 버퍼를 잘라낸 횟수
        self.gaps = {}  # 프레임 사이 여분 바이트 수 -> 횟수
        self.head = bytearray()  # 처음 수신한 64바이트 (진단용)
        self.first_bad = None  # 첫 불량 프레임의 (c, 첫 불일치 채널, 기대값, 실제값)
        self._seen_first = False

        # 상세 이벤트 로그 목록 (lock 으로 보호)
        self.chunk_logs = []
        self.anomaly_logs = []
        self.bad_logs = []
        self.reorder_logs = []
        self.drop_logs = []
        self._suppressed = {
            "anomaly": 0,
            "bad": 0,
            "reorder": 0,
            "drop": 0,
            "chunk": 0,
        }

    def _ts(self):
        return time.perf_counter() - self.t_origin

    def _emit_event(self, kind, store, entry, console_line):
        if len(store) < self.max_event_logs:
            store.append(entry)
            if self.live_events:
                print(console_line, flush=True)
        else:
            self._suppressed[kind] = self._suppressed.get(kind, 0) + 1

    def run(self):
        while not self.stop_flag.is_set():
            try:
                waiting = self.ser.in_waiting
                data = self.ser.read(max(1, waiting))
            except Exception as e:  # 포트가 뽑히는 등
                ts = self._ts()
                print(f"    [RX_ERR +{ts:.3f}s] 수신 포트 오류: {e}", flush=True)
                return
            if data:
                self._feed(data, waiting=waiting)

    def _feed(self, data, waiting=None):
        n = self.n
        now_ts = self._ts()
        with self.lock:
            self.read_calls += 1
            call_no = self.read_calls
            buf_before_len = len(self.buf)
            self.bytes += len(data)
            z = data.count(0)
            self.zero_bytes += z
            self.nonzero_bytes += len(data) - z
            if len(self.head) < 64:
                self.head += data[: 64 - len(self.head)]
            self.buf += data

            if self.log_chunks:
                entry = (
                    call_no,
                    now_ts,
                    len(data),
                    waiting,
                    buf_before_len,
                    len(self.buf),
                    fmt_hex(data, 24),
                )
                line = (
                    f"    [CHUNK #{call_no} +{now_ts:.3f}s] len={len(data)} "
                    f"in_waiting={waiting} buf:{buf_before_len}->{len(self.buf)} "
                    f"hex={entry[6]}"
                )
                self._emit_event("chunk", self.chunk_logs, entry, line)

            while True:
                i = self.buf.find(MARKER_SEQ)
                if i < 0:
                    if len(self.buf) > 4 * (
                        n + 2
                    ):  # 마커가 한참 없으면 버퍼 폭주 방지 (끝 1바이트만 보존)
                        drop_count = len(self.buf) - 1
                        sample = fmt_hex(self.buf, 32)
                        self.buffer_drops += 1
                        del self.buf[:-1]
                        entry = (
                            self.frames,
                            now_ts,
                            drop_count,
                            len(self.buf),
                            sample,
                        )
                        line = (
                            f"    [DROP +{now_ts:.3f}s] frame#{self.frames} "
                            f"dropped={drop_count}B left={len(self.buf)}B sample={sample}"
                        )
                        self._emit_event("drop", self.drop_logs, entry, line)
                    return

                end = i + n + 1  # [Start Code] + n 채널
                if len(self.buf) < end:
                    return  # 프레임이 아직 다 안 옴

                gap_bytes = bytes(self.buf[:i])
                chans = bytes(self.buf[i + 1 : end])
                after_bytes = bytes(self.buf[end : min(len(self.buf), end + 16)])

                if self._seen_first:
                    self.gaps[i] = self.gaps.get(i, 0) + 1
                    if i != 1:
                        dt_ms = (
                            (now_ts - self._last_frame_end_t) * 1000.0
                            if self._last_frame_end_t is not None
                            else -1.0
                        )
                        entry = (
                            self.frames + 1,
                            now_ts,
                            dt_ms,
                            i,
                            self._last_good_c,
                            chans[1],
                            fmt_hex(gap_bytes, 32),
                            fmt_hex(chans[:16], 16),
                            fmt_hex(chans[-16:], 16),
                            fmt_hex(after_bytes, 16),
                        )
                        line = (
                            f"    [GAP_ANOMALY +{now_ts:.3f}s dt={dt_ms:.1f}ms] "
                            f"f#{self.frames + 1} gap={i} "
                            f"last_good_c={self._last_good_c} next_c={chans[1]}\n"
                            f"      gap_hex   : {entry[6]}\n"
                            f"      frame_head: {entry[7]} | frame_tail: {entry[8]}\n"
                            f"      after_hex : {entry[9]}"
                        )
                        self._emit_event("anomaly", self.anomaly_logs, entry, line)

                self._seen_first = True
                self._last_frame_end_t = now_ts
                del self.buf[:end]
                self.frames += 1
                self._check(chans, now_ts, i, gap_bytes)

    def _check(self, chans, now_ts, gap, gap_bytes):
        c = chans[1]
        ref = self.frames_ref[c] if 1 <= c <= 255 else None
        if ref is None or chans != ref:
            self.bad += 1
            exp = ref if ref is not None else b""
            diffs = []
            for j in range(max(len(chans), len(exp))):
                ev = exp[j] if j < len(exp) else None
                av = chans[j] if j < len(chans) else None
                if ev != av:
                    diffs.append((j + 1, ev, av))

            if self.first_bad is None:
                if diffs:
                    k_ch, ev0, av0 = diffs[0]
                    self.first_bad = (c, k_ch, ev0, av0)
                else:
                    self.first_bad = (c, -1, None, None)

            diff_summary = ", ".join(
                f"ch{ch}(exp={ev},act={av})" for ch, ev, av in diffs[:6]
            )
            if len(diffs) > 6:
                diff_summary += f" ... (+{len(diffs) - 6} diffs)"

            entry = (
                self.frames,
                now_ts,
                gap,
                c,
                self._last_good_c,
                len(diffs),
                diff_summary,
                fmt_hex(gap_bytes, 16),
                fmt_hex(chans[:24], 24),
                fmt_hex(chans[-24:], 24),
            )
            line = (
                f"    [BAD_FRAME +{now_ts:.3f}s] f#{self.frames} gap={gap} "
                f"c={c} (last_good_c={self._last_good_c}) diffs={len(diffs)} "
                f"[{diff_summary}]\n"
                f"      gap_hex={entry[7]} head={entry[8]} tail={entry[9]}"
            )
            self._emit_event("bad", self.bad_logs, entry, line)
            return

        # 정상 프레임
        prev_good = self._last_good_c
        self._last_good_c = c
        if self.last_c is not None and (c - self.last_c) % 255 > 127:
            self.reordered += 1
            entry = (self.frames, now_ts, self.last_c, c, prev_good)
            line = (
                f"    [REORDER +{now_ts:.3f}s] f#{self.frames} "
                f"prev_c={self.last_c} -> cur_c={c}"
            )
            self._emit_event("reorder", self.reorder_logs, entry, line)
        self.last_c = c

    def snapshot(self):
        with self.lock:
            return dict(
                bytes=self.bytes,
                zero=self.zero_bytes,
                nonzero=self.nonzero_bytes,
                read_calls=self.read_calls,
                frames=self.frames,
                bad=self.bad,
                reordered=self.reordered,
                buffer_drops=self.buffer_drops,
                gaps=dict(self.gaps),
                last_c=self.last_c,
                last_good_c=self._last_good_c,
                buf_len=len(self.buf),
            )

    def dump_summary(self):
        with self.lock:
            print("\n=== 수신기 상세 진단 로그 요약 ===", flush=True)
            print(
                f"  총 수신: bytes={self.bytes}, zero={self.zero_bytes}, nonzero={self.nonzero_bytes}, "
                f"read_calls={self.read_calls}, frames={self.frames}, bad={self.bad}, "
                f"reordered={self.reordered}, buffer_drops={self.buffer_drops}, buf_rem={len(self.buf)}",
                flush=True,
            )
            print(f"  gap 분포: {self.gaps}", flush=True)
            print(f"  first_bad: {self.first_bad}", flush=True)
            print(f"  누락된 이벤트 카운트: {self._suppressed}", flush=True)

            if self.anomaly_logs:
                print(
                    f"  -- GAP_ANOMALY 목록 ({len(self.anomaly_logs)}건 기록) --",
                    flush=True,
                )
                for item in self.anomaly_logs:
                    (
                        f_no,
                        ts,
                        dt_ms,
                        gap,
                        prev_c,
                        next_c,
                        g_hex,
                        h_hex,
                        t_hex,
                        a_hex,
                    ) = item
                    print(
                        f"    f#{f_no} +{ts:.3f}s (dt={dt_ms:.1f}ms) gap={gap} "
                        f"prev_good_c={prev_c} next_c={next_c}",
                        flush=True,
                    )
                    print(f"      gap_hex   : {g_hex}", flush=True)
                    print(f"      frame_head: {h_hex}", flush=True)
                    print(f"      frame_tail: {t_hex}", flush=True)
                    print(f"      after_hex : {a_hex}", flush=True)

            if self.bad_logs:
                print(
                    f"  -- BAD_FRAME 목록 ({len(self.bad_logs)}건 기록) --",
                    flush=True,
                )
                for item in self.bad_logs:
                    (
                        f_no,
                        ts,
                        gap,
                        c,
                        prev_c,
                        n_diff,
                        d_sum,
                        g_hex,
                        h_hex,
                        t_hex,
                    ) = item
                    print(
                        f"    f#{f_no} +{ts:.3f}s gap={gap} c={c} prev_good_c={prev_c} "
                        f"diffs={n_diff}: {d_sum}",
                        flush=True,
                    )
                    print(f"      gap_hex={g_hex} head={h_hex} tail={t_hex}", flush=True)

            if self.reorder_logs:
                print(
                    f"  -- REORDER 목록 ({len(self.reorder_logs)}건 기록) --",
                    flush=True,
                )
                for f_no, ts, prev_c, cur_c, prev_good in self.reorder_logs:
                    print(
                        f"    f#{f_no} +{ts:.3f}s prev_c={prev_c} -> cur_c={cur_c} (last_good={prev_good})",
                        flush=True,
                    )

            if self.drop_logs:
                print(
                    f"  -- DROP 목록 ({len(self.drop_logs)}건 기록) --",
                    flush=True,
                )
                for f_no, ts, drop_cnt, left_cnt, samp in self.drop_logs:
                    print(
                        f"    f#{f_no} +{ts:.3f}s dropped={drop_cnt}B left={left_cnt}B sample={samp}",
                        flush=True,
                    )

    def stop(self):
        self.stop_flag.set()
        self.join(timeout=1.0)


# --------------------------------------------------------------------------- 송신 갱신기
class Updater(threading.Thread):
    """프레임 송출(≈40Hz)보다 훨씬 빠르게 패턴을 갱신해 Tearing 을 일부러 유발해 본다."""

    def __init__(self, dmx, n, t_origin=None):
        super().__init__(daemon=True)
        self.dmx, self.frames = dmx, build_frames(n)
        self.t_origin = time.perf_counter() if t_origin is None else t_origin
        self.stop_flag = threading.Event()
        self.updates = 0
        self.set_errors = 0

    def run(self):
        c = 0
        while not self.stop_flag.is_set():
            c = c % 255 + 1
            try:
                self.dmx.set_channels(
                    1, self.frames[c]
                )  # 512채널을 한 번에 = 한 락 구간
                self.updates += 1
            except Exception as e:
                self.set_errors += 1
                ts = time.perf_counter() - self.t_origin
                print(
                    f"    [UPD_ERR +{ts:.3f}s] set_channels(c={c}) 실패: {e}",
                    flush=True,
                )
            time.sleep(0.0005)

    def stop(self):
        self.stop_flag.set()
        self.join(timeout=1.0)


# --------------------------------------------------------------------------- 테스트 진행
results = []


def check(name, cond, detail=""):
    results.append(bool(cond))
    print(
        f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""),
        flush=True,
    )


def delta(a, b):
    return {
        k: (b[k] - a[k])
        for k in (
            "bytes",
            "zero",
            "nonzero",
            "read_calls",
            "frames",
            "bad",
            "reordered",
            "buffer_drops",
        )
    }


def measure(rx, dmx, seconds, phase_name=""):
    s0, t0 = rx.snapshot(), time.perf_counter()
    f0, err0 = dmx.stats()
    time.sleep(seconds)
    s1, t1 = rx.snapshot(), time.perf_counter()
    f1, err1 = dmx.stats()
    d = delta(s0, s1)
    d["secs"] = t1 - t0
    d["tx_frames"] = f1 - f0
    d["tx_errors_delta"] = err1 - err0
    d["tx_errors_total"] = err1
    d["fps"] = d["frames"] / d["secs"] if d["secs"] > 0 else 0.0
    print(
        f"    [PHASE_STAT {phase_name}] dt={d['secs']:.3f}s rx_frames={d['frames']} "
        f"tx_frames={d['tx_frames']} fps={d['fps']:.2f} bad={d['bad']} "
        f"reordered={d['reordered']} drops={d['buffer_drops']} "
        f"bytes={d['bytes']} (z={d['zero']}, nz={d['nonzero']}) "
        f"reads={d['read_calls']} tx_err_total={d['tx_errors_total']}",
        flush=True,
    )
    return d


def diagnose_no_lock(rx):
    s = rx.snapshot()
    print(
        f"    수신 바이트 {s['bytes']}개, 앞부분: {bytes(rx.head[:32]).hex(' ') or '(없음)'}",
        flush=True,
    )
    if s["bytes"] == 0:
        print(
            "    -> 아무것도 안 들어옴: A/B/GND 배선, COM 번호, 수신기 전원/방향 제어, 포트 점유를 확인",
            flush=True,
        )
    else:
        print(
            "    -> 바이트는 오는데 프레임이 안 잡힘: A/B 극성 반전, 보레이트/정지비트, 종단/바이어스 저항을 확인",
            flush=True,
        )


def run(args):
    n = args.channels
    secs = args.phase_seconds
    t_origin = time.perf_counter()

    print(
        f"[INIT +{time.perf_counter() - t_origin:.3f}s] RX 포트 오픈: {args.rx} (250000 8N2, timeout=0.05)",
        flush=True,
    )
    rx_ser = serial.Serial(
        args.rx,
        250000,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_TWO,
        timeout=0.05,
    )
    rx_ser.reset_input_buffer()
    rx = Receiver(
        rx_ser,
        n,
        t_origin=t_origin,
        log_chunks=args.log_chunks,
        live_events=not args.quiet_events,
        max_event_logs=args.max_event_logs,
    )
    rx.start()
    try:
        print(
            f"[INIT +{time.perf_counter() - t_origin:.3f}s] TX Dmx 오픈: {args.tx}, channels={n}, lib={args.lib}",
            flush=True,
        )
        with Dmx(args.tx, n, lib_path=args.lib) as d:
            upd = Updater(d, n, t_origin=t_origin)
            d.set_channels(1, build_frames(n)[1])
            d.start()
            upd.start()
            print(
                f"TX {args.tx} -> RX {args.rx}, {n} channels (start={time.perf_counter() - t_origin:.3f}s)",
                flush=True,
            )

            # 1) 수신 잠금 -------------------------------------------------------
            print("1) 수신 잠금", flush=True)
            t_end = time.perf_counter() + 3.0
            while time.perf_counter() < t_end and rx.snapshot()["frames"] < 5:
                time.sleep(0.05)
            snap_lock = rx.snapshot()
            locked = snap_lock["frames"] >= 5
            check(
                "5개 이상 프레임 수신",
                locked,
                f"frames={snap_lock['frames']}, bytes={snap_lock['bytes']}, buf_rem={snap_lock['buf_len']}",
            )
            if not locked:
                diagnose_no_lock(rx)
                return

            # 2) 정상 상태 --------------------------------------------------------
            print(
                f"2) 정상 상태 {secs:.0f}초 (패턴을 ~1kHz 로 갱신하며 수신 검증)",
                flush=True,
            )
            upd_before = upd.updates
            m = measure(rx, d, secs, phase_name="normal_2s")
            print(
                f"    [UPD_STAT] normal_2s 동안 set_channels 호출 수: {upd.updates - upd_before} (총 {upd.updates}, err={upd.set_errors})",
                flush=True,
            )
            check(
                "수신 프레임 수 ≈ 송신 프레임 수 (±3)",
                abs(m["frames"] - m["tx_frames"]) <= 3,
                f"rx={m['frames']} tx={m['tx_frames']}",
            )
            check(
                "프레임 레이트 ≈ 40 fps (36~42)",
                36 <= m["fps"] <= 42,
                f"{m['fps']:.1f} fps",
            )
            check(
                "Tearing/깨진 프레임 0 (모든 프레임이 단일 카운터와 일치)",
                m["bad"] == 0,
                f"bad={m['bad']}"
                + (
                    f", 첫 불량 (c,ch,기대,실제)={rx.first_bad}"
                    if rx.first_bad
                    else ""
                ),
            )
            check(
                "카운터 역행(순서 꼬임) 0",
                m["reordered"] == 0,
                f"reordered={m['reordered']}",
            )
            gaps = rx.snapshot()["gaps"]
            check(
                "프레임 사이 여분 바이트가 0 또는 1개뿐",
                set(gaps) <= {0, 1},
                f"분포={gaps}",
            )
            if gaps.get(1, 0) > gaps.get(0, 0):
                print(
                    "    참고: 프레임마다 여분 0x00 1개 = 수신 UART 가 Break 를 널문자로 인식 (정상)",
                    flush=True,
                )
            else:
                print(
                    "    참고: 여분 바이트 없음 = 수신 드라이버가 Break 문자를 버림 (정상일 수 있음)",
                    flush=True,
                )

            # 3) Pause / Resume --------------------------------------------------------
            print("3) 일시정지 / 재개", flush=True)
            d.set_paused(True)
            print(
                f"    [CMD +{time.perf_counter() - t_origin:.3f}s] d.set_paused(True) -> 0.2s 대기",
                flush=True,
            )
            time.sleep(0.2)  # 진행 중이던 프레임이 끝나도록
            m = measure(rx, d, 0.6, phase_name="paused_0.6s")
            check(
                "paused: 수신 바이트 0",
                m["bytes"] == 0,
                f"bytes={m['bytes']}, frames={m['frames']}",
            )
            d.set_paused(False)
            print(
                f"    [CMD +{time.perf_counter() - t_origin:.3f}s] d.set_paused(False)",
                flush=True,
            )
            m = measure(rx, d, 0.6, phase_name="resumed_0.6s")
            check(
                "resume: 프레임 수신 재개",
                m["frames"] >= 15,
                f"frames={m['frames']} in 0.6s",
            )
            check(
                "  재개 직후에도 깨진 프레임 없음", m["bad"] == 0, f"bad={m['bad']}"
            )

            # 4) 주기 변경 ----------------------------------------------------------------
            print("4) 주기 50ms 로 변경", flush=True)
            d.set_timing(120, 16, 50000)
            print(
                f"    [CMD +{time.perf_counter() - t_origin:.3f}s] set_timing(120, 16, 50000) -> 0.2s 대기",
                flush=True,
            )
            time.sleep(0.2)
            m = measure(rx, d, secs, phase_name="interval_50ms")
            check(
                "약 20 fps (18~22)", 18 <= m["fps"] <= 22, f"{m['fps']:.1f} fps"
            )
            d.set_timing(120, 16, 25000)
            print(
                f"    [CMD +{time.perf_counter() - t_origin:.3f}s] set_timing(120, 16, 25000) 복구 -> 0.2s 대기",
                flush=True,
            )
            time.sleep(0.2)

            # 5) Blackout + Refresh(값 변화 없음) --------------------------------------------
            print(
                "5) Blackout 후 값이 안 바뀌어도 계속 송출 (Refresh/Keep-alive)",
                flush=True,
            )
            upd.stop()  # 더 이상 갱신하지 않음
            d.blackout()
            print(
                f"    [CMD +{time.perf_counter() - t_origin:.3f}s] upd.stop() & d.blackout() -> 0.4s 대기",
                flush=True,
            )
            time.sleep(0.4)  # 이미 나간 패턴 프레임이 빠지도록
            m = measure(rx, d, secs, phase_name="blackout_refresh")
            check(
                "전부 0x00 만 수신 (blackout 반영)",
                m["nonzero"] == 0,
                f"nonzero={m['nonzero']}",
            )
            check(
                "값 변화가 없어도 프레임이 계속 나옴 (바이트 수 ≥ 20프레임분)",
                m["bytes"] >= 20 * (n + 1),
                f"bytes={m['bytes']} in {m['secs']:.1f}s (≈{m['bytes'] / (n + 1) / m['secs']:.0f} fps 상당)",
            )
            check(
                "  송신 통계와 일치 (tx_errors == 0)",
                d.stats()[1] == 0,
                f"tx_errors={d.stats()[1]}",
            )

            upd.stop()
            tx_f, tx_e = d.stats()
            print(
                f"    [FINAL_TX_STAT] frames_tx={tx_f}, tx_errors={tx_e}, upd_updates={upd.updates}, upd_errors={upd.set_errors}",
                flush=True,
            )
    finally:
        rx.stop()
        rx_ser.close()
        rx.dump_summary()


def main():
    ap = argparse.ArgumentParser(
        description="DMX 송신(COM) -> 수신(COM) 루프백 검증 (상세 로깅)"
    )
    ap.add_argument("--tx", required=True, help="송신 포트 (예: COM5)")
    ap.add_argument("--rx", required=True, help="수신 포트 (예: COM6)")
    ap.add_argument(
        "--channels", type=int, default=512, help="채널 수 3..512 (기본 512)"
    )
    ap.add_argument(
        "--phase-seconds", type=float, default=2.0, help="측정 단계 길이 (기본 2초)"
    )
    ap.add_argument("--lib", help="라이브러리 경로")
    ap.add_argument(
        "--log-chunks",
        action="store_true",
        help="매 serial.read() 청크 수신 로그까지 출력",
    )
    ap.add_argument(
        "--quiet-events",
        action="store_true",
        help="실시간 이벤트 라인 출력을 줄이고 종료 시 요약만 출력",
    )
    ap.add_argument(
        "--max-event-logs",
        type=int,
        default=30,
        help="이벤트 종류별 최대 상세 기록 수 (기본 30)",
    )
    args = ap.parse_args()
    if not 3 <= args.channels <= 512:
        sys.exit("--channels 는 3..512")
    run(args)
    print(f"\n{sum(results)}/{len(results)} passed", flush=True)
    sys.exit(0 if results and all(results) else 1)


if __name__ == "__main__":
    main()