# SPDX-License-Identifier: GPL-3.0-only
"""장시간 DMX 루프백 스트레스 테스트 (TX -> RS-485 -> RX, 가속화 & 진행률 표시).

외부 의존성(tqdm 등) 없이 표준 라이브러리 + pyserial 만 사용:
  - 경과 시간 / 예상 남은 시간(ETA) / 프레임 목표 기준 진행률 바 표시
  - --fast-wire 로 최소 프레임 주기 + 0ms 갱신 슬립 가속
  - --max-frames 로 프레임 수 기준 조기 종료 지원

실행 예:
    python stress_test.py --tx COM5 --rx COM6 --fast-wire --max-frames 5000
    python stress_test.py --tx COM5 --rx COM6 --duration 600 --report-interval 30 --csv stress_log.csv
"""

import argparse
import csv
from datetime import datetime
import os
import signal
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
MARKER_SEQ = bytes([0x00, MARKER])
DMX_BYTE_TIME_US = 44


def build_frames(n):
    frames = [None] * 256
    for c in range(1, 256):
        f = bytearray(n)
        f[0] = MARKER
        f[1] = c
        for k in range(3, n + 1):
            f[k - 1] = (c + k) & 0xFF
        frames[c] = bytes(f)
    return frames


def fmt_hex(b, limit=32):
    if not b:
        return "(없음)"
    s = bytes(b[:limit]).hex(" ")
    if len(b) > limit:
        s += f" ... (+{len(b) - limit}B)"
    return s


def fmt_duration(sec):
    if sec is None or sec < 0:
        return "--:--"
    sec = int(round(sec))
    h, rem = divmod(sec, 3600)
    m, s = divmod(rem, 60)
    if h > 0:
        return f"{h:d}:{m:02d}:{s:02d}"
    return f"{m:02d}:{s:02d}"


def render_progress_bar(ratio, width=24):
    clamped = max(0.0, min(1.0, ratio))
    filled = int(round(clamped * width))
    return "[" + ("#" * filled) + ("-" * (width - filled)) + "]"


class StressReceiver(threading.Thread):
    def __init__(self, ser, n, t_origin, max_event_logs=200):
        super().__init__(daemon=True)
        self.ser = ser
        self.n = n
        self.t_origin = t_origin
        self.max_event_logs = max_event_logs
        self.frames_ref = build_frames(n)

        self.lock = threading.Lock()
        self.stop_flag = threading.Event()
        self.buf = bytearray()
        self.last_c = None
        self._last_good_c = None
        self._seen_first = False

        # 누적 카운터
        self.bytes = 0
        self.zero_bytes = 0
        self.nonzero_bytes = 0
        self.read_calls = 0
        self.frames = 0
        self.bad = 0
        self.reordered = 0
        self.buffer_drops = 0
        self.read_errors = 0
        self.gaps = {}
        self.first_bad = None

        # 이상 이벤트 저장소(상한 적용)
        self.events = []
        self.suppressed_events = 0

    def _ts(self):
        return time.perf_counter() - self.t_origin

    def _record_event(self, kind, msg):
        ts = self._ts()
        with self.lock:
            if len(self.events) < self.max_event_logs:
                line = f"[{kind} +{ts:.3f}s] {msg}"
                self.events.append(line)
                print("\r" + (" " * 110) + "\r  " + line, flush=True)
            else:
                self.suppressed_events += 1

    def run(self):
        while not self.stop_flag.is_set():
            try:
                waiting = self.ser.in_waiting
                data = self.ser.read(max(1, waiting))
            except Exception as e:
                if self.stop_flag.is_set():
                    return
                with self.lock:
                    self.read_errors += 1
                self._record_event("RX_ERR", str(e))
                time.sleep(0.01)
                continue
            if data:
                self._feed(data)

    def _feed(self, data):
        n = self.n
        with self.lock:
            self.read_calls += 1
            self.bytes += len(data)
            z = data.count(0)
            self.zero_bytes += z
            self.nonzero_bytes += len(data) - z
            self.buf += data

            while True:
                i = self.buf.find(MARKER_SEQ)
                if i < 0:
                    if len(self.buf) > 4 * (n + 2):
                        drop_cnt = len(self.buf) - 1
                        sample = fmt_hex(self.buf, 24)
                        self.buffer_drops += 1
                        del self.buf[:-1]
                        self._record_event(
                            "DROP",
                            f"f#{self.frames} dropped={drop_cnt}B sample={sample}",
                        )
                    return

                end = i + n + 1
                if len(self.buf) < end:
                    return

                gap_bytes = bytes(self.buf[:i])
                chans = bytes(self.buf[i + 1 : end])

                if self._seen_first:
                    self.gaps[i] = self.gaps.get(i, 0) + 1
                    if i != 1:
                        self._record_event(
                            "GAP_ANOMALY",
                            f"f#{self.frames + 1} gap={i} last_good_c={self._last_good_c} "
                            f"next_c={chans[1]} gap_hex={fmt_hex(gap_bytes, 24)} "
                            f"head={fmt_hex(chans[:12], 12)} tail={fmt_hex(chans[-12:], 12)}",
                        )

                self._seen_first = True
                del self.buf[:end]
                self.frames += 1
                self._check(chans, i)

    def _check(self, chans, gap):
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
                    if len(diffs) >= 6:
                        break
            if self.first_bad is None and diffs:
                k_ch, ev0, av0 = diffs[0]
                self.first_bad = (c, k_ch, ev0, av0)
            diff_str = ", ".join(f"ch{ch}({ev}->{av})" for ch, ev, av in diffs)
            self._record_event(
                "BAD_FRAME",
                f"f#{self.frames} gap={gap} c={c} last_good_c={self._last_good_c} "
                f"diffs=[{diff_str}] head={fmt_hex(chans[:16], 16)} tail={fmt_hex(chans[-16:], 16)}",
            )
            return

        prev_good = self._last_good_c
        self._last_good_c = c
        if self.last_c is not None and (c - self.last_c) % 255 > 127:
            self.reordered += 1
            self._record_event(
                "REORDER",
                f"f#{self.frames} prev_c={self.last_c} -> cur_c={c} (last_good={prev_good})",
            )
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
                read_errors=self.read_errors,
                gaps=dict(self.gaps),
                first_bad=self.first_bad,
                suppressed=self.suppressed_events,
                buf_len=len(self.buf),
            )

    def stop(self):
        self.stop_flag.set()
        self.join(timeout=2.0)


class StressUpdater(threading.Thread):
    def __init__(self, dmx, n, sleep_sec=0.0):
        super().__init__(daemon=True)
        self.dmx = dmx
        self.frames = build_frames(n)
        self.sleep_sec = sleep_sec
        self.stop_flag = threading.Event()
        self.updates = 0
        self.errors = 0

    def run(self):
        c = 0
        while not self.stop_flag.is_set():
            c = c % 255 + 1
            try:
                self.dmx.set_channels(1, self.frames[c])
                self.updates += 1
            except Exception:
                self.errors += 1
            if self.sleep_sec > 0:
                time.sleep(self.sleep_sec)

    def stop(self):
        self.stop_flag.set()
        self.join(timeout=2.0)


def compute_min_interval_us(channels, break_us, mab_us):
    return max(1204, break_us + mab_us + (1 + channels) * DMX_BYTE_TIME_US)


def compute_progress(elapsed, duration, cur_frames, max_frames, avg_fps):
    ratios = []
    eta_candidates = []

    if duration > 0:
        ratios.append(elapsed / duration)
        eta_candidates.append(max(0.0, duration - elapsed))

    if max_frames > 0:
        ratios.append(cur_frames / max_frames)
        if avg_fps > 1e-6 and cur_frames < max_frames:
            eta_candidates.append((max_frames - cur_frames) / avg_fps)
        elif cur_frames >= max_frames:
            eta_candidates.append(0.0)

    pct = (min(ratios) * 100.0) if ratios else 0.0
    bar_ratio = min(ratios) if ratios else 0.0
    eta = min(eta_candidates) if eta_candidates else None
    return pct, bar_ratio, eta


def main():
    ap = argparse.ArgumentParser(description="DMX 장시간 스트레스 테스트 (가속화 & 진행률 표시)")
    ap.add_argument("--tx", required=True, help="송신 포트 (예: COM5)")
    ap.add_argument("--rx", required=True, help="수신 포트 (예: COM6)")
    ap.add_argument("--channels", type=int, default=512, help="채널 수 3..512 (기본 512)")
    ap.add_argument("--interval-us", type=int, default=25000, help="프레임 주기 us (기본 25000 = 40fps)")
    ap.add_argument("--break-us", type=int, default=120, help="Break 길이 us (기본 120)")
    ap.add_argument("--mab-us", type=int, default=16, help="MAB 길이 us (기본 16)")
    ap.add_argument("--duration", type=float, default=600.0, help="총 테스트 시간(초, 기본 600; --max-frames만 쓰면 0 가능)")
    ap.add_argument("--max-frames", type=int, default=0, help="목표 수신 프레임 수 도달 시 조기 종료 (0=무제한)")
    ap.add_argument("--fast-wire", action="store_true", help="최소 프레임 주기 + update-sleep=0 가속 적용")
    ap.add_argument("--report-interval", type=float, default=30.0, help="상세 체크포인트 출력 주기(초, 기본 30)")
    ap.add_argument("--progress-interval", type=float, default=2.0, help="진행률 라인 갱신 주기(초, 기본 2.0)")
    ap.add_argument("--update-sleep", type=float, default=None, help="패턴 갱신 루프 sleep 초 (기본: --fast-wire 시 0.0, 아니면 0.0005)")
    ap.add_argument("--max-event-logs", type=int, default=200, help="상세 이상 이벤트 로그 상한 (기본 200)")
    ap.add_argument("--csv", help="체크포인트 기록용 CSV 파일 경로 (선택)")
    ap.add_argument("--lib", help="공유 라이브러리 경로 (선택)")
    args = ap.parse_args()

    if not 3 <= args.channels <= 512:
        sys.exit("--channels 는 3..512")
    if args.duration <= 0 and args.max_frames <= 0:
        sys.exit("--duration 또는 --max-frames 중 하나는 0보다 커야 합니다")

    min_us = compute_min_interval_us(args.channels, args.break_us, args.mab_us)
    if args.fast_wire:
        interval_us = min_us
        update_sleep = 0.0 if args.update_sleep is None else args.update_sleep
    else:
        interval_us = args.interval_us
        update_sleep = 0.0005 if args.update_sleep is None else args.update_sleep

    if interval_us < min_us:
        print(
            f"[WARN] 요청 주기({interval_us}us)가 최소 주기({min_us}us)보다 짧아 {min_us}us 로 보정합니다.",
            flush=True,
        )
        interval_us = min_us

    stop_requested = threading.Event()

    def _on_sig(_signum, _frame):
        print("\n[SIGINT/SIGTERM] 중단 요청 수신 — 안전하게 마무리 중...", flush=True)
        stop_requested.set()

    signal.signal(signal.SIGINT, _on_sig)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _on_sig)

    csv_file = None
    csv_writer = None
    if args.csv:
        csv_file = open(args.csv, "w", newline="", encoding="utf-8")
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow([
            "wall_time", "elapsed_s", "win_dt_s",
            "win_rx_frames", "win_tx_frames", "win_fps",
            "win_bad", "win_reordered", "win_drops", "win_tx_err",
            "tot_rx_frames", "tot_tx_frames", "tot_fps",
            "tot_bad", "tot_reordered", "tot_drops", "tot_tx_err", "tot_rx_err",
            "upd_updates", "upd_errors", "buf_len",
        ])

    t_origin = time.perf_counter()
    start_wall = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    theo_fps = 1_000_000.0 / interval_us
    print(
        f"[START {start_wall}] TX={args.tx} -> RX={args.rx}, ch={args.channels}, "
        f"interval={interval_us}us (~{theo_fps:.1f}fps), upd_sleep={update_sleep}s, "
        f"duration={args.duration}s, max_frames={args.max_frames}",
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
    rx = StressReceiver(rx_ser, args.channels, t_origin=t_origin, max_event_logs=args.max_event_logs)
    rx.start()

    try:
        with Dmx(args.tx, args.channels, lib_path=args.lib) as d:
            d.set_timing(args.break_us, args.mab_us, interval_us)
            upd = StressUpdater(d, args.channels, sleep_sec=update_sleep)
            d.set_channels(1, build_frames(args.channels)[1])
            d.start()
            upd.start()

            prev_s = rx.snapshot()
            prev_tx_f, prev_tx_e = d.stats()
            prev_t = time.perf_counter()
            next_report_t = prev_t + args.report_interval
            deadline = (t_origin + args.duration) if args.duration > 0 else None

            while not stop_requested.is_set():
                now = time.perf_counter()
                cur_s = rx.snapshot()
                if args.max_frames > 0 and cur_s["frames"] >= args.max_frames:
                    print("\r" + (" " * 110) + "\r  [DONE] 목표 프레임 수 도달", flush=True)
                    break
                if deadline is not None and now >= deadline:
                    break

                wait_targets = [next_report_t, now + max(0.2, args.progress_interval)]
                if deadline is not None:
                    wait_targets.append(deadline)
                step = max(0.05, min(wait_targets) - now)
                if stop_requested.wait(timeout=step):
                    break

                now = time.perf_counter()
                cur_s = rx.snapshot()
                cur_tx_f, cur_tx_e = d.stats()
                tot_dt = max(1e-6, now - t_origin)
                avg_fps = cur_s["frames"] / tot_dt

                if args.max_frames > 0 and cur_s["frames"] >= args.max_frames:
                    print("\r" + (" " * 110) + "\r  [DONE] 목표 프레임 수 도달", flush=True)
                    break

                # 진행률 라인 갱신
                pct, bar_ratio, eta = compute_progress(
                    tot_dt, args.duration, cur_s["frames"], args.max_frames, avg_fps
                )
                bar = render_progress_bar(bar_ratio)
                frame_info = (
                    f"rx={cur_s['frames']}/{args.max_frames}"
                    if args.max_frames > 0
                    else f"rx={cur_s['frames']}"
                )
                prog_line = (
                    f"\r  진행 {bar} {pct:5.1f}% | 경과 {fmt_duration(tot_dt)} "
                    f"| 남은 {fmt_duration(eta)} | {frame_info} | fps={avg_fps:4.1f} "
                    f"| bad={cur_s['bad']} drp={cur_s['buffer_drops']} upd={upd.updates}"
                )
                print(prog_line, end="", flush=True)

                # 체크포인트 상세 출력 및 CSV 기록
                if now >= next_report_t or (deadline is not None and now >= deadline):
                    print("\r" + (" " * 115) + "\r", end="", flush=True)
                    win_dt = max(1e-6, now - prev_t)
                    w_rx_f = cur_s["frames"] - prev_s["frames"]
                    w_tx_f = cur_tx_f - prev_tx_f
                    w_fps = w_rx_f / win_dt
                    w_bad = cur_s["bad"] - prev_s["bad"]
                    w_reo = cur_s["reordered"] - prev_s["reordered"]
                    w_drp = cur_s["buffer_drops"] - prev_s["buffer_drops"]
                    w_tx_e = cur_tx_e - prev_tx_e

                    wall_now = datetime.now().strftime("%H:%M:%S")
                    print(
                        f"[{wall_now} +{tot_dt:6.1f}s ({pct:5.1f}%)] "
                        f"WIN({win_dt:4.1f}s): rx={w_rx_f:4d} tx={w_tx_f:4d} fps={w_fps:5.2f} "
                        f"bad={w_bad} reo={w_reo} drp={w_drp} tx_err={w_tx_e} | "
                        f"TOT: rx={cur_s['frames']:6d} tx={cur_tx_f:6d} avg_fps={avg_fps:5.2f} "
                        f"bad={cur_s['bad']} reo={cur_s['reordered']} drp={cur_s['buffer_drops']} "
                        f"tx_err={cur_tx_e} rx_err={cur_s['read_errors']} upd={upd.updates}",
                        flush=True,
                    )

                    if csv_writer:
                        csv_writer.writerow([
                            datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                            f"{tot_dt:.3f}", f"{win_dt:.3f}",
                            w_rx_f, w_tx_f, f"{w_fps:.3f}",
                            w_bad, w_reo, w_drp, w_tx_e,
                            cur_s["frames"], cur_tx_f, f"{avg_fps:.3f}",
                            cur_s["bad"], cur_s["reordered"], cur_s["buffer_drops"],
                            cur_tx_e, cur_s["read_errors"],
                            upd.updates, upd.errors, cur_s["buf_len"],
                        ])
                        csv_file.flush()

                    prev_s = cur_s
                    prev_tx_f, prev_tx_e = cur_tx_f, cur_tx_e
                    prev_t = now
                    next_report_t = now + args.report_interval

            print("\r" + (" " * 115) + "\r", end="", flush=True)
            upd.stop()
            final_s = rx.snapshot()
            final_tx_f, final_tx_e = d.stats()
            tot_elapsed = max(1e-6, time.perf_counter() - t_origin)
            final_pct, final_bar_ratio, _ = compute_progress(
                tot_elapsed, args.duration, final_s["frames"], args.max_frames,
                final_s["frames"] / tot_elapsed
            )

            print("\n=== 스트레스 테스트 최종 요약 ===", flush=True)
            print(
                f"  진행률: {render_progress_bar(final_bar_ratio)} {final_pct:5.1f}% | "
                f"경과 시간: {tot_elapsed:.2f}s ({fmt_duration(tot_elapsed)})",
                flush=True,
            )
            print(
                f"  총 수신 프레임: {final_s['frames']} / 총 송신 프레임: {final_tx_f} "
                f"(평균 {final_s['frames'] / tot_elapsed:.2f} fps, 총 갱신 호출: {upd.updates})",
                flush=True,
            )
            print(
                f"  오류 누적: bad={final_s['bad']}, reordered={final_s['reordered']}, "
                f"buffer_drops={final_s['buffer_drops']}, tx_errors={final_tx_e}, "
                f"rx_errors={final_s['read_errors']}, upd_errors={upd.errors}",
                flush=True,
            )
            print(f"  gap 분포: {final_s['gaps']}", flush=True)
            print(f"  first_bad: {final_s['first_bad']}", flush=True)
            print(
                f"  기록된 이상 이벤트: {len(rx.events)}건 (상한 초과 생략: {final_s['suppressed']}건)",
                flush=True,
            )

            passed = (
                final_s["frames"] > 0
                and final_s["bad"] == 0
                and final_s["buffer_drops"] == 0
                and final_tx_e == 0
                and final_s["read_errors"] == 0
            )
            print(f"\n최종 판정: {'PASS' if passed else 'FAIL / ANOMALY DETECTED'}", flush=True)
    finally:
        rx.stop()
        rx_ser.close()
        if csv_file:
            csv_file.close()


if __name__ == "__main__":
    main()