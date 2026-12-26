# Hardware and optional tools

Use an FT232RL interface with an RS-485 line driver and a driver supporting 250000 baud, 8 data bits, no parity, 2 stop bits and serial Break. A bare TTL UART needs an RS-485 transceiver. Check pin polarity, termination and the adapter’s direction control. Select RTS high only if required by the adapter.

Choose the actual port on your system. Close other serial monitors first. On Linux, check access to the serial device. For two-port tests, connect a separate RS-485 receiver to the test bus. Use a test fixture with a known channel map. A fixture may retain its last state after signal loss.

| Command | Purpose |
| --- | --- |
| `python -X utf8 tests/test_dmx_ctypes.py --port COM5` | Native API checks and live transmission |
| `python examples/ramp_channels.py --port COM5` | Channel fades |
| `python tests/stop_timing.py --port COM5` | Repeated stop latency measurements |
| `python tests/receiver.py --tx COM5 --rx COM6` | Two-port capture with pyserial |
| `python tests/stress_test.py --tx COM5 --rx COM6 --duration 60` | Timed loopback with pyserial |
| `python examples/dmx_console.py --tx COM5 --rx COM6` | Graphical console with PySide6 and pyserial |

Install optional packages with `python -m pip install pyserial PySide6`. No extra Python packages are required for basic transmission.
