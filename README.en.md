# CJ40076 Laser Rangefinder Firmware

Laser rangefinder firmware for the Nations **N32G4FRHEQ7** (Cortex-M4F,
512K Flash / 144K RAM), running **FreeRTOS**.

## Features

- **Four measurement modes**: Single, Continuous, Multi (with target coordinate
  solving), and Test
- **Electronic compass attitude**: heading and pitch at 0.01° resolution,
  three supported compass models
- **GNSS positioning**: NMEA parsing, local position display, and target
  coordinate/altitude projection
- **Extreme-low-temperature adaptive heating**: closed-loop screen heating for
  -40°C operation with battery voltage protection
- **Segment LCD**: P1237 segment display with F/E target and lat/lon alternation
- **Parameter persistence**: measurement count and compensation offsets stored
  in Flash with CRC16 validation
- **Battery management**: voltage tiering, undervoltage auto-shutdown, low
  battery flash alarm

## Hardware

| Item | Configuration |
|---|---|
| MCU | N32G4FRHEQ7 (Cortex-M4F, 512K Flash / 144K RAM) |
| Display | P1237 segment LCD (4-wire shift + TIM3 FR AC square wave) |
| Rangefinder | TFC-03D laser module (UART6 remapped PB0/PB1, 115200, PB3 gated per round) |
| Compass | JY901B / MCP406 / MCG505, selected at compile time (USART2; JY901B at 9600, others at 115200) |
| GNSS | BV-220 module (USART1, 115200, GGA only @10Hz) |
| Heater | 3.5Ω heating wire (TIM4_CH1 PWM, 10kHz) |
| Sampling | Battery divider PA0, NTC thermistor PA1 (ADC1 software-triggered) |
| Keys | Power PA5, Mode PA4 (pull-up input, active low) |

## Architecture

### Application layer `src/app`

| File | Responsibility |
|---|---|
| `app.c` | Core scheduler: 4 tasks, mode switching, power policy, watchdog coordination |
| `app_measure.c` | Measurement round state machine (non-blocking, cancellable) |
| `app_attitude.c` | Compass attitude plus host installation-offset compensation |
| `app_coord.c` | Target lat/lon and altitude projection solving |
| `app_display.c` | LCD rendering (segment mapping, F/E and lat/lon alternation) |
| `app_key.c` | Debounce and click/long-press/multi-click/chord state machine |
| `app_calib.c` | Three-model hardware calibration and PIt/HIt/HEr offset pages |
| `app_power.c` | Battery monitoring, undervoltage protection, soft shutdown |
| `app_thermal.c` | Low-temperature heating loop (temperature tiers + voltage hysteresis) |
| `app_store.c` | Flash parameter region (magic + CRC16) |

### Device layer `src/device`

| File | Responsibility |
|---|---|
| `dev_ranger.c` | TFC-03D protocol framing and checksum validation (compatible with DYC-15A protocol 2) |
| `dev_compass.c` | Three-model compass parsing and calibration command sequences |
| `dev_gnss.c` | NMEA0183 line parsing with XOR checksum |
| `dev_display.c` | P1237 segment LCD shift driver |
| `dev_display_map.c` | Segment truth table (digit/symbol → Y pin) |
| `dev_storage.c` | On-chip Flash storage device |
| `dev_key.c` | Key GPIO init and instantaneous level sampling |
| `dev_heater.c` | Heater actuator (PWM wrapper) |

### BSP layer `src/bsp`

`bsp_adc.c` (sampling + filtering), `bsp_uart.c` (three UARTs, RX interrupt ring
buffer), `bsp_flash.c`, `bsp_gpio.c`, `bsp_power.c` (per-peripheral power),
`bsp_pwm.c`, `bsp_timer.c`, `bsp_iwdg.c`

### Common layer `src/common`

`rtt_log.c` / `rtt_log.h` — SEGGER RTT up-channel plus modular debug logging
(see below)

## Task Model

Four worker tasks are created by `T_BOOT`, which then deletes itself. The
watchdog uses a **cooperative check-in** scheme.

| Task | Priority | Period | Responsibility |
|---|---|---|---|
| `T_KEY` | 4 | 10ms | Key scan and event dispatch, power policy, compass/calibration stepping |
| `T_SENS` | 3 | 10ms | Rangefinder polling, attitude update, GNSS parsing, result publishing |
| `T_DISP` | 2 | 100ms | Screen rendering; 1s thermal step internally |
| `T_PWR` | 1 | 500ms | Feed watchdog after checking all 4 tasks' health, battery check |

**Watchdog**: independent watchdog with 2500ms timeout. `T_PWR` feeds it only
when all four tasks have checked in within their periods; if any task stalls,
feeding stops and the hardware resets the MCU after 2.5s.

**Shutdown**: triggered by a 3s long-press of the power key. It suspends other
tasks, latches the shutdown flag, saves the count, powers off peripherals, and
finally releases the power-hold pin.

## Measurement Modes

| Mode | Trigger | Behavior |
|---|---|---|
| Single | Power key short press | One measurement; pressing again restarts |
| Continuous | Power key short press (in Continuous) | Measures immediately, then every 8s; power key stops |
| Multi | Mode key single click | Single measurement plus compass and GNSS target coordinate solving |
| Test | Mode key single click | One round every 12s, for production/test verification |

A round ends after 200ms of frame silence; 3s without any reply is treated as
timeout (publishes no target).

## Key Operations

| Action | Function |
|---|---|
| Power key short press | Trigger measurement / stop (Continuous, Test) |
| Power key 3s long press | Shutdown |
| Mode key single click | Cycle measurement mode |
| Mode key triple click | Clear count and write Flash immediately |
| Mode key 4/5/7 clicks | Enter HEr / magnetic calibration / PIt offset page |
| Mode key 6 clicks | Finish magnetic calibration |
| Mode key 8/9 clicks | Accelerometer calibration / angle reference (**JY901B only**, ignored on other models) |
| Mode key 10 clicks | Factory reset, restoring host default offsets |
| Both keys 1s (calibration page) | PIt → HIt page switch / save and exit |
| Short press (calibration page) | Power key +0.1°, Mode key −0.1°; auto-repeat every 100ms after 800ms hold |

## Low-Temperature Heating Strategy

Designed for -40°C operation with an ICR18650 cell:

- **Temperature tiers** (±0.5°C hysteresis): >15.5°C off / 0–15°C keep-warm 15% /
  -5–0°C warm-up 35% / <-5.5°C cold 20–40% (voltage-adaptive)
- **Voltage hysteresis**: heating is cut when loaded voltage drops below 3150mV
  and resumes only at ≥3300mV, preventing oscillation in the cold
- **Cold-start preheat**: below -5°C with low voltage (<3500mV), 10% self-heating
  for 10s before stepping up. The timer re-arms every time this state is re-entered
  (voltage recovers then sags again, recovery after a voltage cut, or temperature
  dropping back into the cold zone) — not just once per power-up
  first
- **Ranging avoidance**: during a measurement round the heater is forced down to
  10% so the laser and heater do not load the cell simultaneously. If the
  temperature is already above the off threshold, heating stays off rather than
  being switched on by ranging.

## Battery Management

| Tier | Threshold | Display |
|---|---|---|
| 4 | ≥3950mV | Full (frame + 3 bars) |
| 3 | ≥3750mV | 2 bars |
| 2 | ≥3550mV | 1 bar |
| 1 | <3550mV | Frame only, flashing at 1Hz |

Automatic shutdown below **3000mV** to prevent over-discharge of the single
Li-ion cell. Tier decisions use a 30mV hysteresis to avoid flicker at
boundaries.

## Debug Logging (RTT)

Debug output goes to SEGGER RTT channel 0 and is viewed with J-Link RTT Viewer;
no extra UART is needed.

### Automatic master switch

| Build type | `ENABLE_DEBUG_LOG` | Effect |
|---|---|---|
| Debug | 1 | All logs emitted, about +13KB Flash |
| Release | 0 | **Fully compiled out**, zero Flash/RAM/time cost |

Injected by `CMakeLists.txt` per build type through a generator expression; when
building outside CMake it falls back to `NDEBUG`.

### Output format

```
[module][level] message
[MEAS][I] round 3 done: silence frames=5 n=12.345m f=-- t=1420ms
[RANG][D] rx: EE 16 06 03 02 04 B2 01 ...
```

### Modular filtering

`LOG_MOD_ENABLED` is a bitmask selecting output categories; all are enabled by
default. It has two groups:

**Module bits** (per-file lifecycle and status logs)
`LOG_MOD_APP` / `MEAS` / `RANGER` / `ATT` / `GNSS` / `PWR` / `THERM` / `STORE` /
`CALIB` / `BSP`

**Device data bits** (raw traffic and parsed data for the three serial devices)
`LOG_MOD_CMPS_RAW` / `CMPS_PARSED` / `RANGER_RAW` / `RANGER_PARSED` /
`GNSS_RAW` / `GNSS_PARSED`

Device data bits are a refinement of the module bits: both must be set for a
line to be emitted. Examples:

```c
/* Only the measurement and compass modules */
#define LOG_MOD_ENABLED (LOG_MOD_MEAS | LOG_MOD_RANGER | LOG_MOD_ATT)

/* Only raw GNSS NMEA sentences */
#define LOG_MOD_ENABLED (LOG_MOD_GNSS | LOG_MOD_GNSS_RAW)

/* Everything except raw compass bytes */
#define LOG_MOD_ENABLED (LOG_MOD_ALL & ~LOG_MOD_CMPS_RAW)
```

A level threshold `LOG_LEVEL` (DEBUG < INFO < WARN < ERROR) is also available.
Raw data is emitted at DEBUG level and parsed data at INFO level, so raising the
threshold quickly silences high-rate noise.

Each `.c` file defines its tag and module bit before including the header:

```c
#define LOG_TAG    "MEAS"
#define LOG_MOD_ID LOG_MOD_MEAS
#include "rtt_log.h"
```

> **Note**: log formatting (`vsnprintf`) is relatively slow and must not be
> called inside a critical section. Compass parsing runs entirely inside one, so
> it stages data there and prints after leaving the section.

## Building

### Requirements

- `arm-none-eabi-gcc` toolchain
- CMake ≥ 3.20
- Ninja

### Commands

```bash
# Debug (logging enabled)
cmake -S . -B build_Debug -G Ninja \
      -DCMAKE_BUILD_TYPE=Debug \
      -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake
cmake --build build_Debug --parallel

# Release (logging stripped, for production)
cmake -S . -B build_Release -G Ninja \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake
cmake --build build_Release --parallel
```

Artifacts: `CJ40076.elf` / `.hex` / `.bin`, with Flash/RAM usage reported.

### Compile-time options

| Option | Default | Description |
|---|---|---|
| `COMPASS_MODEL` | `MCG505` | Compass model: `JY901B` / `MCP406` / `MCG505` |
| `ENABLE_PRINTF_FLOAT` | ON | Enable `%f` formatting (links `_printf_float`) |
| `N32_USE_FPU` | ON | Cortex-M4F single-precision FPU |
| `N32_FLOAT_ABI` | `hard` | Floating-point ABI |

```bash
# Switch compass model
cmake -S . -B build_Debug -G Ninja -DCMAKE_BUILD_TYPE=Debug \
      -DCOMPASS_MODEL=JY901B \
      -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake
```

### VS Code tasks

`.vscode/tasks.json` provides Debug/Release configure and build, J-Link
flashing, and J-Link RTT Viewer launch.

### Flashing and debugging

```bash
JLink.exe -NoGui 1 -CommandFile .vscode/jlink_flash_debug.jlink
```

## Testing

Host-side unit tests, no hardware required, covering all three compass models
and multiple tick rates.

```bash
# All suites
tests/run_all.sh

# Individual suites
tests/adc/run.sh          # ADC filtering/conversion/thermal
tests/app/run.sh          # Calibration state machine, storage, shutdown
tests/compass/run.sh      # Compass protocol (3 models × 2 tick rates)
tests/display/run.sh      # Display range regressions
tests/gnss/run.sh         # NMEA parsing and fix snapshot
tests/key/run.sh          # Key event state machine
tests/measurement/run.sh  # Measurement round state machine
tests/runtime/run.sh      # Boot order and task heartbeat
```

To select a compiler: `CC=/path/to/gcc tests/run_all.sh`

## Project Layout

```
├── CMakeLists.txt
├── cmake/
│   └── arm-none-eabi-gcc.cmake     # Toolchain definition
├── linker/
│   └── n32g4fr_flash.ld.in         # Linker script template
├── inc/
│   ├── app/                        # Application headers
│   ├── bsp/
│   ├── common/                     # rtt_log.h
│   ├── config/                     # FreeRTOSConfig.h
│   ├── device/
│   ├── system/
│   └── main.h
├── src/
│   ├── app/
│   ├── bsp/
│   ├── common/                     # rtt_log.c
│   ├── device/
│   ├── system/                     # Interrupt vectors, syscalls
│   └── main.c
├── tests/                          # Host-side tests (8 suites)
├── .vscode/                        # Build/flash/RTT tasks
└── vendor/
    ├── FreeRTOS-Kernel/            # V11.3.0
    └── Nations.N32G4FR_Library.2.6.0/
```

## License

This project is licensed under [Apache-2.0](LICENSE).
