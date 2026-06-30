# Project Context

## Target Hardware
- **Primary MCU/Processor**: Host system (x86/x64) - This appears to be a host-based FSW simulation/test environment
- **Secondary Processors**: -
- **Dev Board / Custom PCB**: -
- **Board Revision**: -

## Clock Configuration
- **HSE/HSI**: N/A (host-based)
- **PLL Config**: N/A (host-based)
- **System Clock Frequency**: N/A (host-based)

## Pin Mapping / GPIO Assignments
- N/A (host-based)

## Memory Layout
- **Flash Size**: N/A (host-based)
- **RAM Size**: N/A (host-based)
- **Linker Script Regions**: N/A (host-based)

## Peripherals & Interfaces
- N/A (host-based)

## External Devices & Sensors
- N/A (host-based)

## Communication Protocols
- **Protocol (e.g. CAN, UART, SPI, I2C)**: -
- **Baud Rate / Mode**: -

## Software Stack
- **Build System**: CMake (minimum version 3.16)
- **Compile Command**: `cmake -B build && cmake --build build`
- **HAL / Framework**: -
- **RTOS**: -
- **Toolchain**: Host compiler (GCC/Clang)
- **Compiler Flags**: `-Wall -Wextra -Werror -Wshadow -Wpointer-arith -Wstrict-prototypes`
- **External Libraries**: -

## Development Environment
- **Host OS**: Linux/macOS/Windows (cross-platform CMake project)
- **IDE**: -
- **Debug Interface (SWD/JTAG)**: N/A (host-based)
- **Debug Probe (ST-Link/J-Link/OpenOCD)**: N/A (host-based)

## Debug Configuration
<!-- Auto-learned during debug sessions. Edit these directly to change debug settings. -->
- **Debug Probe**: N/A (host-based, use GDB directly)
- **Runner Method**: -
- **GDB Server Command**: -
- **GDB Executable**: gdb
- **Firmware ELF Path**: build/fsw_host
- **GDB Server Port**: -
- **West Board**: -
- **West Build Directory**: -
- **West Venv Path**: -

## Power Management
- **Sleep Modes**: N/A (host-based)
- **Power Domains**: N/A (host-based)
- **Battery / Power Source**: N/A (host-based)

## Boot Configuration
- **Bootloader**: N/A (host-based)
- **OTA Mechanism**: N/A (host-based)

## Interrupt Configuration
- **NVIC Priority Groups**: N/A (host-based)
- **Key ISRs**: N/A (host-based)

## Compliance & Standards
- C11 standard (strict, no extensions)

## Supporting Devices
- N/A (host-based)

## Project Notes
This is a host-based flight software (FSW) project named "pathfinder_fc" — the Pathfinder PFC-100 quadcopter UAV flight controller. The project builds a host executable for simulation/testing purposes rather than targeting embedded hardware. The source files are located in the `fsw/` directory and are compiled with strict warning flags. The build type defaults to Release if not specified.
