# SPDX-License-Identifier: GPL-3.0-only
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "python"))
from dmx_ft232 import Dmx

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True)
    args = parser.parse_args()
    samples = []
    for _ in range(20):
        with Dmx(args.port, 512) as d:
            d.start()
            time.sleep(0.15)
            start = time.perf_counter()
            d.stop()
            samples.append((time.perf_counter() - start) * 1000)
    samples.sort()
    print("stop() ms min/median/max: %.1f / %.1f / %.1f"
          % (samples[0], (samples[9] + samples[10]) / 2, samples[-1]))
    print("all:", ", ".join("%.0f" % v for v in samples))


if __name__ == "__main__":
    main()
