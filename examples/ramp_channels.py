# SPDX-License-Identifier: GPL-3.0-only
"""채널 1..512 를 천천히 올려 보는 테스트.

실행 (tests 폴더에서):
    python ramp_channels.py --port COM5                  # 전체 채널을 0 -> 255 로 10초간 페이드 인
    python ramp_channels.py --port COM5 --seconds 20     # 20초 동안
    python ramp_channels.py --port COM5 --mode chase     # 채널 1,2,3... 을 하나씩 순서대로 255 로 켬
    python ramp_channels.py --port COM5 --mode wave      # 채널 번호에 따라 위상이 다른 물결
    python ramp_channels.py --port COM5 --channels 64    # 앞쪽 64채널만 사용

Ctrl+C 를 누르면 블랙아웃 후 정상 종료한다.
조명을 연결했다면 모든 채널이 켜지므로 주의 (전류/밝기).
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "python"))
from dmx_ft232 import Dmx  # noqa: E402

UPDATE_HZ = 40  # 프레임 송출 주기(약 40Hz)와 비슷하게 갱신. 더 빨리 갱신해도 의미 없음.


def run_fade(d, n, seconds):
    """모든 채널을 같은 값으로 0 -> 255 (페이드 인)."""
    steps = max(1, int(seconds * UPDATE_HZ))
    for i in range(steps + 1):
        v = round(255 * i / steps)
        d.set_channels(1, bytes([v]) * n)          # 한 번의 호출 = 한 프레임에 일관되게 반영
        if i % UPDATE_HZ == 0:
            print(f"  level = {v:3d}/255")
        time.sleep(1.0 / UPDATE_HZ)


def run_chase(d, n, seconds):
    """채널 1 부터 n 까지 하나씩 255 로 켠다 (켠 채널은 유지). 어느 채널이 몇 번째인지 확인하기 좋다."""
    delay = seconds / n
    for ch in range(1, n + 1):
        d.set_channel(ch, 255)
        if ch % 16 == 0 or ch == n:
            print(f"  channel 1..{ch} ON")
        time.sleep(delay)


def run_wave(d, n, seconds):
    """채널 번호마다 위상이 다른 사인파가 흘러가게 한다. 끝나면 모두 0."""
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        t = time.perf_counter()
        vals = bytes(int(127.5 + 127.5 * math.sin(t * 2.0 - ch * 2 * math.pi / 64)) for ch in range(n))
        d.set_channels(1, vals)
        time.sleep(1.0 / UPDATE_HZ)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="예: COM5 또는 /dev/ttyUSB0")
    ap.add_argument("--channels", type=int, default=512, help="사용할 채널 수 1..512 (기본 512)")
    ap.add_argument("--seconds", type=float, default=10.0, help="전체 소요 시간 (기본 10초)")
    ap.add_argument("--mode", choices=["fade", "chase", "wave"], default="fade")
    ap.add_argument("--hold", type=float, default=2.0, help="끝난 뒤 값을 유지할 시간 (fade/chase, 기본 2초)")
    ap.add_argument("--lib", help="라이브러리 경로 (기본: 자동 탐색 또는 $DMX_FT232_LIB)")
    args = ap.parse_args()

    n = args.channels
    runner = {"fade": run_fade, "chase": run_chase, "wave": run_wave}[args.mode]

    with Dmx(args.port, n, lib_path=args.lib) as d:
        d.start()
        print(f"{args.port}: {n} channels, mode={args.mode}, {args.seconds}s  (Ctrl+C 로 중단)")
        try:
            runner(d, n, args.seconds)
            if args.mode != "wave":
                print(f"  holding for {args.hold}s")
                time.sleep(args.hold)
        except KeyboardInterrupt:
            print("\n중단됨")
        finally:
            d.blackout()
            time.sleep(0.15)                       # 0 값 프레임이 한두 번 나가도록 잠깐 대기
            frames, errors = d.stats()
            print(f"blackout. frames_tx={frames}, tx_errors={errors}")


if __name__ == "__main__":
    main()