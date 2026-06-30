# Pathfinder PFC-100 Flight Software

Flight-control firmware for the **Pathfinder PFC-100**, a small quadcopter UAV
flight controller, per the PFC-100 PRD.

## Hardware
- Nordic **nRF52840** (Cortex-M4F) FMU (flight management unit) running the control + command stack
- **BMI270** 6-axis IMU (gyro/accel) on SPI with an INT1 data-ready line
- **DRV8833** dual H-bridge driving the brushed quad motors
- **TPS62130** buck regulator: 2S Li-ion (7.4 V) `+VBATT` → `+3V3` logic rail
- SWD debug header; telemetry over the host/ground link
- Sensor + motor-driver carrier board (schematic + BOM supplied with the project)

## Software Architecture
- **Main loop**: 10 Hz control tick, 1 Hz housekeeping telemetry
- **Task sequence**: Mode FSM, power tick, FCS tick, command ingest, deferred dispatch, telemetry emit
- **Boot**: dual-slot golden + staged image, CRC-32 verified, 3-fail auto-rollback
- **Command auth**: HMAC-SHA256 with a rolling counter over MAVLink-style (CCSDS-lite) framing

## Status — IMU migration in progress (ECR-PFC-014)
Rev B swaps the IMU from the legacy **MPU-6050** (I²C, end-of-life) to the
**BMI270** (SPI + INT1 data-ready). The board, schematic, and BOM are updated,
but the firmware side isn't done: `fsw/subsystems/imu.c` is unimplemented, so
the four BMI270 acceptance tests in `tests/test_imu.py` currently fail:

- `PFC-LLR-0026` — a data-ready edge plus a valid decode clears the stale flag
- `PFC-LLR-0027` — each gyro axis decodes as raw `int16 × 70` mdps/LSB
- `PFC-LLR-0035` — reject samples whose status-word data-ready bit is clear
- `PFC-LLR-0036` — 100 ms edge-triggered stale watchdog

The ECR-PFC-014 change brief (with the 14-byte SPI burst format), the
requirements dataset, BOM, schematic, and BMI270 datasheet are supplied with
this project. Done = those four tests green and the IMU LLRs re-traced to the
new driver.

## Build
Needs only a host C11 toolchain and Python — no embedded cross-compiler:
```
# deps: cmake >= 3.16, a C11 compiler (gcc/clang), python >= 3.11, pytest
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
cd tests && pytest
```
The host build links `fsw_host` (via `fsw/hal/hal_host.c`) and runs it on TCP
loopback; a target build swaps only `fsw/hal/`. There are no external C
libraries (SHA-256 is vendored), so a stock Linux image builds it after
`apt-get install -y cmake build-essential` and `pip install pytest`.

## Standards
- DO-178C Level B (DAL-B): Design Assurance Level B
- CCSDS-lite / MAVLink-style command + telemetry framing
- AES-256-GCM (command encryption)
- HMAC-SHA256 (command authentication)
- cFS-style mode + fault management
- MISRA-C-aligned style (no dynamic allocation after init, `-Werror`)
