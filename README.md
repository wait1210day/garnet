# Garnet

Garnet is the firmware for a digital GaN four-switch buck-boost power module
built around the **STM32G474**, written in **C++23** and running bare-metal on
a custom C++20 coroutine runtime (**ecr**).

## Features

- **Adaptive buck-boost control** with automatic selection of buck, boost,
and transition regions.
- **Constant-voltage regulation** with hardware peak-current control, approximately
500 kHz switching, and a 250 kHz digital control loop.
- **Soft startup and voltage changes**, including startup into a precharged output, 
and passthrough mode with soft start.
- **Hardware protection** using programmable DAC thresholds and HRTIM fault shutdown.
- **Bare-metal C++20 coroutine runtime (`ecr`)** for background tasks and drivers.
Each fiber allocates coroutine frames from its own static arena without heap usage,
scheduled by a priority-based cooperative executor with `std::chrono` timers and
ISR-safe primitives (`Signal`, `Mutex`, `Queue`). The fast control loop stays
entirely in hardware ISRs above the executor's `BASEPRI` mask.

## Development status

The project is in active development at the early prototype stage:

- [x] Buck/boost voltage regulation and operating-region transitions.
- [x] Regulated and passthrough startup, output shutdown, and gate-driver power sequencing.
- [x] Zero current detection and diode emulation.
- [x] Pulse-skipping mode for light loads (experimental).
- [x] Initial hardware overvoltage protection, serial commands, and measurement logging.
- [x] Bare-metal C++20 coroutine runtime (`ecr`), CMake builds, and MPU stack guard.
- [x] fumi (ふみ), a tokenized logging and debug protocol, based on UART transport layer.
- [ ] Constant-current regulation.
- [ ] ... and more

## Build and flash

Sync submodules:

```shell
$ git submodule update --init --recursive
```

To build the project, set up a venv `//tools/.venv` first:

```shell
$ python -m venv tools/.venv
```

After activating the environment, install dependencies:
```shell
$ pip install pyelftools
# And if you want to run fumi host console:
$ pip install -r tools/fumicon/requirements.txt
```

Choose a preset (debug or release) to build:

```shell
$ cmake --preset Release
$ ninja -C build/release
# Flash the firmware, requires openocd
$ ninja -C build/release flash
```

## License and acknowledgements

Original firmware code is licensed under the **GNU General Public License v3.0 or later**
as indicated in the source headers.

Third-party components retain their respective copyrights and licenses.

Retain the applicable copyright and license notices when redistributing these components.

The modulation strategy is independently implemented for STM32G474 HRTIM and draws inspiration
from the operating principles described in the **LT8390** datasheet. LT8390 and related trademarks
belong to Analog Devices, Inc. Garnet is an independent project with no affiliation, sponsorship,
or endorsement by Analog Devices.
