# DMXAbstractionLib
> [!warning]
> Development Discontinued.
> 
> Active development of this project has been discontinued.
> No further feature development, updates, or maintenance is planned at this time.
> Existing source code remains available under its respective license. However, compatibility, stability, and future support are no longer guaranteed.




Send DMX512 frames from C or Python through an FT232RL-based USB-to-RS-485 interface on Windows or Linux. Each context owns one serial port and a background transmitter. Update one channel or a contiguous range while the sender repeats the current frame.

The native target is `dmx_ft232`. The Python wrapper uses the standard library and the shared library from this release.

## Build and test

Use CMake 3.15+ and a C99 compiler. On Windows, use Visual Studio with the C++ desktop workload. On Linux, use GCC, glibc and Linux kernel headers. Select the same architecture as Python.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DDMX_BUILD_EXAMPLES=ON
cmake --build build --config Release
cd build
ctest -C Release --output-on-failure
cd ..
```

Tests run without a device. Omit both options to build just the library. To install the native library, header and license, run `cmake --install build --config Release --prefix ./install`.

| Option | Effect |
| --- | --- |
| `DMX_BUILD_STATIC=ON` | Build a static library. Standalone C consumers must define `DMX_STATIC`. Python requires a shared build. |
| `DMX_WARNINGS_AS_ERRORS=ON` | Treat native library warnings as errors. |
| `DMX_HAL_RTS_ENABLE=ON` | Default to asserted RTS on Windows. Runtime selection is also available. |

## Send a first frame

Use an isolated test setup. The examples transmit real values and may move or light connected fixtures. Check [hardware requirements](docs/HARDWARE.md) first.

```sh
# Windows
python examples/basic.py --port COM5
# Linux
python3 examples/basic.py --port /dev/ttyUSB0
```

The example sets channel 1 to 32, repeats the frame and requests three zero frames on exit. The [C example](examples/basic.c) accepts the port as its only argument, e.g. `build/Release/dmx_basic.exe COM5` or `./build/dmx_basic /dev/ttyUSB0`.

For your own Python application, put [dmx_ft232.py](python/dmx_ft232.py) on the import path. Set `DMX_FT232_LIB` to the absolute path of `dmx_ft232.dll` or `libdmx_ft232.so` if using a different build directory.

```python
from dmx_ft232 import Dmx

with Dmx("COM5", 512) as dmx:
    dmx.set_channels(1, [32, 0, 0])
    dmx.start()
    try:
        input("Press Enter to stop ")
        print(dmx.stats())
    finally:
        dmx.stop_with_blackout(3)
```

## Reference

- [API and lifecycle](docs/API.md) · [Public C header](include/dmx_ft232.h)
- [Threading, timing and recovery](docs/ARCHITECTURE.md)
- [Hardware tests and optional tools](docs/HARDWARE.md)
- [Change log](CHANGELOG.md)

## License

Copyright (c) 2026 AVUX LABORATORY. Developer: Sung Heon Cho.

Distributed under the [GNU General Public License version 3 only](LICENSE) (`GPL-3.0-only`), without warranty.
