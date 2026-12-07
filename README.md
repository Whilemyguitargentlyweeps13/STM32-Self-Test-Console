# STM32 Self-Test Console

STM32CubeIDE firmware for qualifying peripheral drivers on the NUCLEO-F401RE (STM32F401RE). The firmware communicates with a laptop over USART2 through the board's ST-LINK virtual COM port.

## Current contents

- `Demo_Driver/` — STM32CubeIDE project, CubeMX `.ioc` configuration, startup/linker files, CMSIS, STM32F4 HAL sources, and the firmware application.
- `host/QtConsole/` — Qt 6/C++17 desktop application for serial communication and firmware qualification tests.
- `docs/STM32_Driver_Qualification_Console_Production_Guide.md` — detailed Markdown guide for the firmware, protocol, and host tests.
- The provided archive's generated `Debug/` output is not included; CubeIDE can regenerate it.
- Qt deployment binaries and local `results.csv` files are not included; build/run output is generated locally.

## Firmware features

- USART2 at 115200 baud, 8-N-1, using a register-level UART driver in `Demo_Driver/Core/Src/uart_reg.c`.
- Bounded UART receive ring and text-frame collector with incomplete-frame timeout and overflow counters.
- CRC-16/CCITT-FALSE frame validation, version/length/command checks, and repeated-sequence rejection.
- HELLO, STATUS, STATS, OVF, RXPAUSE, GPIO, BTN, TIM, CYC, ADC, and WDG commands.
- PA5 LED and PC13 button handling, timer/cycle statistics, ADC temperature/VREFINT sampling with timer trigger and DMA, and IWDG reset-cause reporting.

The firmware currently uses STM32 HAL setup and support for several peripherals, alongside a register-level USART2 driver. The Qt application is the host test runner. A matched HAL-versus-register-level benchmark is not yet included.

## Frame format

The firmware accepts newline-terminated text frames:

`@,1,CMD,SEQ,LEN,PAYLOAD,CRC<LF>`

- `@` starts a frame; `1` is the protocol version.
- `CMD` is one of the supported command names.
- `SEQ` identifies the request; a repeated most-recently accepted sequence is rejected.
- `LEN` is the payload length in bytes. Payloads cannot contain commas.
- `CRC` is four uppercase hexadecimal digits.
- CRC is CRC-16/CCITT-FALSE over the bytes after `@,` and before the comma preceding the CRC. The line feed is excluded. A carriage return before the line feed is ignored.

Example command: `HELLO` with sequence `1` and no payload. The firmware replies with `HELLO_RSP`, the same sequence number, and payload `OK COMPUTER`.

### Commands

| Command | Purpose |
|---|---|
| `HELLO` | Check that the firmware is responding. |
| `STATUS` | Return reset cause, uptime, and build identifier. |
| `STATS` | Return frame and UART counters. |
| `OVF` | Return receive-ring and frame overflow counters. |
| `RXPAUSE` | Pause foreground receive processing for a requested 1–250 ms interval to exercise ring overflow. |
| `GPIO` | Set/read the LED or read the button state. |
| `BTN` | Return button event count, timestamp, and raw state. |
| `TIM` | Return timer tick and timing statistics. |
| `CYC` | Return UART and frame cycle statistics. |
| `ADC` | Return temperature/VREFINT raw values, estimated VDDA, DMA counts, and status. |
| `WDG` | `STOP` intentionally stops watchdog servicing to test reset reporting. |

## Open in STM32CubeIDE

1. Clone or download this repository.
2. In CubeIDE, choose **File → Import → Existing Projects into Workspace**.
3. Select the `Demo_Driver` directory and import the project.
4. Build the Debug configuration and program the NUCLEO-F401RE.
5. Open the board's ST-LINK virtual COM port in a serial terminal at 115200 baud, 8 data bits, no parity, one stop bit, and no flow control.

The project clock configuration is 84 MHz SYSCLK with a 42 MHz APB1 clock; the register-level USART2 driver depends on that clock configuration. Recalculate its baud-rate setup if the clock tree changes.

## Build the Qt host application

The host application requires Qt 6 with the **Widgets** and **SerialPort** components, CMake 3.16 or later, and a C++17 compiler. Open `host/QtConsole/CMakeLists.txt` in Qt Creator or configure that directory with CMake. The application scans available serial ports, connects at 115200 8-N-1, validates the protocol replies, runs the firmware tests, and appends results to `results.csv` in its working directory.

The app includes protocol/fault-recovery, buffer-overflow, burst/throughput, GPIO/button, timer/cycle, ADC/DMA, reset diagnostic, and watchdog recovery checks. See the [detailed project guide](docs/STM32_Driver_Qualification_Console_Production_Guide.md) for the frame format, test behavior, and interpretation of the reported measurements.

## Licensing

The STM32 CMSIS and HAL components include their upstream license files under `Demo_Driver/Drivers/`. No repository-wide license has been selected for the application code.

