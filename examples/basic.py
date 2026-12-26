# SPDX-License-Identifier: GPL-3.0-only
"""Send a low level on channel 1 until Enter is pressed."""
import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from dmx_ft232 import Dmx


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    args = parser.parse_args()
    with Dmx(args.port) as dmx:
        dmx.set_channel(1, 32)
        dmx.start()
        try:
            input("Transmitting. Press Enter to send blackout and stop. ")
        finally:
            dmx.stop_with_blackout()


if __name__ == "__main__":
    main()
