# Transmission model

[dmx_core.c](../src/dmx_core.c) owns the channel buffer, timing, link state and transmitter thread. [hal.h](../src/hal.h) isolates serial I/O, clocks, synchronization and threads. Windows uses Win32 serial APIs. Linux uses termios2 with BOTHER for 250000 baud.

A frame consists of Break, Mark After Break (MAB), a zero start code and 1–512 channel bytes. Each 8N2 slot occupies 44 microseconds. The minimum accepted period in microseconds is

```text
max(1204, break_us + mab_us + (channels + 1) * 44)
```

Defaults are 120 µs Break, 16 µs MAB and a 25,000 µs target period (40 Hz). At 512 channels the calculated minimum is 22,708 µs. The sender requires at least 92 µs Break and 12 µs MAB. The maximum requested period is 800,000 µs.

USB buffering, driver latency and scheduling can lengthen a frame. The core also accounts for the previous write and a platform margin (2,000 µs on Windows, 300 µs on Linux). Timing statistics measure software calls. Verify physical edges with a logic analyzer when precise timing matters.

An initial open failure is returned to the caller. After transmission starts, repeated I/O failures trigger close and reopen attempts with backoff. No frames reach the adapter while disconnected.

The core test links the production platform clock and thread primitives with a simulated port. It exercises timing, injected failures, recovery, blackout, RTS and repeated start/stop cycles. Run `sh tests/run_tests.sh` on Linux with GCC and ThreadSanitizer for an additional race check.
