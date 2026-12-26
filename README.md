# Automotive CAN Telematics Gateway and Powertrain ECU Network

[![Gateway Node](https://img.shields.io/badge/Node%201-STM32F746NG%20(Cortex--M7%20%40%20216MHz)-0284C7.svg)](#node-1-stm32f746ng-zephyr-telematics-gateway)
[![ECU Node](https://img.shields.io/badge/Node%202-STM32F103C8T6%20(Cortex--M3%20%40%2072MHz)-0D9488.svg)](#node-2-stm32f103c8t6-bare-metal-powertrain-ecu)
[![RTOS](https://img.shields.io/badge/RTOS-Zephyr%20RTOS-4F46E5.svg)](#system-architecture)
[![Protocol](https://img.shields.io/badge/Bus-CAN%202.0B%20500%20kbps%20%2B%20AUTOSAR%20E2E-D97706.svg)](#vector-dbc-and-autosar-e2e-frame-layout)

Two-node physical **CAN 2.0B (500 kbps)** network pairing a **bare-metal STM32F103C8T6 Powertrain ECU node** with a **multi-threaded Zephyr RTOS telematics gateway on an STM32F746NG**. Node 2 encodes multi-rate engine, transmission, and brake telemetry across three hardware bxCAN TX mailboxes; Node 1 filters, decodes, and validates incoming frames using **AUTOSAR E2E Profile 1 (CRC-8 SAE J1850 + Data ID + rolling counter)**, tracks **Diagnostic Trouble Codes (DTCs)**, and exposes an interactive **Zephyr UART Shell CLI** with live fault injection.

---

## Table of Contents

- [System Architecture](#system-architecture)
- [Vector DBC and AUTOSAR E2E Frame Layout](#vector-dbc-and-autosar-e2e-frame-layout)
- [Safety Monitoring and DTC Table](#safety-monitoring-and-dtc-table)
- [Hardware Wiring and Pre-Power Checks](#hardware-wiring-and-pre-power-checks)
- [Build and Flash Guide](#build-and-flash-guide)
  - [Node 1: STM32F746NG Zephyr Telematics Gateway](#node-1-stm32f746ng-zephyr-telematics-gateway)
  - [Node 2: STM32F103C8T6 Bare-Metal Powertrain ECU](#node-2-stm32f103c8t6-bare-metal-powertrain-ecu)
- [Zephyr Diagnostic Shell CLI](#zephyr-diagnostic-shell-cli)
- [Hardware Verification and Fault-Injection Demo](#hardware-verification-and-fault-injection-demo)
- [Project Structure](#project-structure)
- [Design Notes and Scope](#design-notes-and-scope)
- [Author](#author)

---

## System Architecture

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="img/arch_can_system_dark.svg">
    <source media="(prefers-color-scheme: light)" srcset="img/arch_can_system_light.svg">
    <img alt="2-Node Automotive CAN Telematics and E2E Architecture" src="img/arch_can_system_light.svg" width="100%">
  </picture>
</p>

### End-to-End Execution Pipeline
1. **Multi-Rate ECU Scheduling (`Node 2`, `STM32F103` @ `72 MHz`):** Driven by a `10 ms` bare-metal SysTick timebase, Node 2 packs three automotive subsystem messages at realistic rates: **`0x123` Engine (`20 ms` / `50 Hz`)**, **`0x124` Transmission (`50 ms` / `20 Hz`)**, and **`0x125` Chassis/Brake (`100 ms` / `10 Hz`)** — producing a deterministic `5 : 2 : 1` frame ratio on the bus.
2. **Concurrent 3-Mailbox Transmission (`CAN1_Transmit`):** Inspects `TME0..TME2` in `CAN_TSR` to load all three hardware TX mailboxes without blocking when all three timers align at the `100 ms` boundary; `bxCAN` hardware arbitrates priority bitwise (`0x123` -> `0x124` -> `0x125`).
3. **Zero-Lock Hardware Filtering (`Node 1`, `STM32F746` @ `216 MHz`):** A single masked filter bank (`id = 0x120`, `mask = 0x7F8`) captures the `0x120-0x127` powertrain ID block directly in ISR context and pushes frames into a 16-slot `k_msgq` (`raw_can_msgq`).
4. **E2E Verification & Fixed-Point DBC Decode (`can_worker_thread`, Priority `5`, `2 KB`):** Blocks on `k_msgq` (`0%` CPU load when bus is idle), verifies the **CRC-8 checksum** (seeded with 16-bit `Data ID = 0x1A2B`) and **per-ID 4-bit rolling counter delta**, unpacks signals with integer arithmetic, and updates `g_current_telemetry` under `k_mutex` (with priority inheritance). Corrupted or replayed frames trigger **Data Freeze** so invalid values never overwrite last-known-good telemetry.
5. **Safety Supervision (`safety_thread`, Priority `6`, `1 KB`):** Runs every `200 ms` to check operating thresholds and bus liveness, latches active DTCs, and toggles the on-board warning LED (`PI1`). Hardware stack overflows are trapped by Cortex-M7 MPU guards (`CONFIG_MPU_STACK_GUARD=y`).

---

## Vector DBC and AUTOSAR E2E Frame Layout

The machine-readable signal database is provided in [`node1_stm32f7_gateway/powertrain.dbc`](node1_stm32f7_gateway/powertrain.dbc). All three frames use **11-bit Standard IDs** with `DLC = 8` bytes and share the same two-byte AUTOSAR E2E Profile 1 header:

| Byte | `0x123` Engine (`20 ms`, MB0) | `0x124` Transmission (`50 ms`, MB1) | `0x125` Chassis / Brake (`100 ms`, MB2) |
| :--- | :--- | :--- | :--- |
| **Byte 0** | **E2E CRC-8** (SAE J1850 poly `0x2F`, init `0xFF`, XOR-out `0xFF`, `Data ID = 0x1A2B`) | Same CRC-8 scheme over `Data ID` + Bytes `1..7` | Same CRC-8 scheme over `Data ID` + Bytes `1..7` |
| **Byte 1** | **4-bit Rolling Counter** (`0..15`, modulo `16`, independent per CAN ID) | Independent 4-bit Rolling Counter (`0..15`) | Independent 4-bit Rolling Counter (`0..15`) |
| **Byte 2** | **Vehicle Speed:** `0-240 km/h` (`factor = 1`) | **Gear Position:** `1-5` | **Brake Pressure:** `0-100 %` |
| **Bytes 3-4** | **Engine RPM:** 16-bit LE (`factor = 0.25`, `RPM = raw >> 2`) | **Engine Torque:** 16-bit LE (`Nm`) | **Wheel Speed:** 16-bit LE (`0.1 km/h`) |
| **Byte 5** | **Coolant Temp:** `raw = degC + 40` (`-40..+150 degC`) | **Gearbox Oil Temp:** `raw = degC + 40` | **Brake Pad Temp:** `raw = degC + 40` |
| **Bytes 6-7** | Reserved (`0x00`) | Reserved (`0x00`) | Reserved (`0x00`) |

---

## Safety Monitoring and DTC Table

| DTC Code | Fault Condition | Trigger & Debounce Rule | Gateway Action |
| :--- | :--- | :--- | :--- |
| `DTC_U0100` | Lost Communication with ECM/PCM | No valid frame received for **`> 1000 ms`** | Marks E2E status `TIMEOUT / LOST COMM`, freezes last valid telemetry, blinks `PI1` LED |
| `DTC_U0401` | Invalid Data Received from ECM/PCM | **`>= 3` cumulative E2E violations** (CRC-8 mismatch or duplicate replay counter) | Rejects bad frame before control logic, increments CRC/replay counters, latches `U0401`, blinks `PI1` |
| `DTC_P0115` | Engine Coolant Over-Temperature | Decoded coolant temperature **`> 105 degC`** | Latches `P0115` and blinks `PI1` warning LED |
| `DTC_P0219` | Engine Overspeed Condition | Decoded engine speed **`> 6500 RPM`** | Latches `P0219` and blinks `PI1` warning LED |

---

## Hardware Wiring and Pre-Power Checks

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="img/arch_can_wiring_dark.svg">
    <source media="(prefers-color-scheme: light)" srcset="img/arch_can_wiring_light.svg">
    <img alt="2-Node CAN Hardware Pinout and Differential Bus Wiring" src="img/arch_can_wiring_light.svg" width="100%">
  </picture>
</p>

| Signal | Node 1 (`STM32F746G-DISCO`) | Node 2 (`STM32F103 Blue Pill`) | Transceiver (`SN65HVD230` 3.3V) |
| :--- | :--- | :--- | :--- |
| **MCU TX -> Transceiver** | `PB9` (Arduino Header `CN4`, `D14`) | `PA12` (or `PB9` if `USE_CAN_REMAP_PB8_PB9=1`) | `CTX` / `TXD` |
| **Transceiver -> MCU RX** | `PB8` (Arduino Header `CN4`, `D15`) | `PA11` (or `PB8` if `USE_CAN_REMAP_PB8_PB9=1`) | `CRX` / `RXD` |
| **Standby / Slope (`STB`)** | `PI0` (`CN7`, `D5`, driven `LOW` in firmware) | Tied directly to `GND` | `Rs` / `STB` |
| **Supply & Reference** | `3.3V` (`CN6`) and **shared `GND`** | `3.3V` and **shared `GND`** | `3V3`, `GND` |
| **Differential Bus** | — | — | `CAN_H` <-> `CAN_H`, `CAN_L` <-> `CAN_L` (twisted pair, `120 Ohm` at each end) |

**Pre-Power Verification:**
1. **Common Ground:** Verify continuity (`~0 V` offset) between both boards' `GND` pins so differential common-mode voltage stays within transceiver limits.
2. **Termination Impedance:** With both boards powered off, measure resistance across `CAN_H` and `CAN_L`. Two parallel `120 Ohm` end resistors yield **`55-65 Ohm`** (`~120 Ohm` indicates one missing terminator; open circuit indicates both are missing).

---

## Build and Flash Guide

### Node 1: STM32F746NG Zephyr Telematics Gateway

Requires **Zephyr SDK** and `west`:

```bash
cd node1_stm32f7_gateway
west build -b stm32f746g_disco .
west flash
```

Connect a serial terminal to the on-board ST-LINK Virtual COM Port at **`115200 bps` (`8N1`)** to access the `ecu:~$` diagnostic prompt.

> **Single-Board Loopback Self-Test (Optional):** To test Node 1 without Node 2 hardware, add `target_compile_definitions(app PRIVATE USE_CAN_LOOPBACK_MODE)` in `node1_stm32f7_gateway/CMakeLists.txt` (or uncomment `loopback;` in `app.overlay`), flash, and run `can auto on` in the shell to enable the internal `5 Hz` `sim_thread`.

### Node 2: STM32F103C8T6 Bare-Metal Powertrain ECU

Requires `arm-none-eabi-gcc` (or Keil MDK via `stm32f103_node.uvprojx`):

```bash
cd node2_stm32f103_ecu
make            # Or: cmake -B build -DCMAKE_C_COMPILER=arm-none-eabi-gcc && cmake --build build
```

Flash `stm32f103_node.bin` (to `0x08000000`) or `stm32f103_node.hex` onto the Blue Pill via ST-LINK V2. Once the CAN bus is terminated and Node 1 acknowledges frames, the Blue Pill's **`PC13` LED toggles every `100 ms`**.

---

## Zephyr Diagnostic Shell CLI

| Command | Description |
| :--- | :--- |
| `vehicle status` | Displays decoded speed, RPM, coolant temp, gear, torque, brake pressure, rolling counter, and E2E status |
| `can stat` | Prints total RX frames, E2E pass rate, CRC-8 errors, dropped frames, replay count, and per-ID (`0x123`/`0x124`/`0x125`) counters |
| `can stat_reset` | Resets all E2E and per-ID counters to zero |
| `dtc read` | Lists currently latched Diagnostic Trouble Codes (`U0100`, `U0401`, `P0115`, `P0219`) |
| `dtc clear [CODE]` | Clears a specific DTC (e.g., `dtc clear P0115`) or clears all latched DTCs and turns off warning LED `PI1` |
| `can inject <fault>` | Arms decoder-level fault injection (`overheat`, `overspeed`, `timeout`, `corrupt`, `replay`, `drop [n]`) on live traffic |
| `can sim <speed_kmh>` | Transmits a single synthetic frame at `<speed_kmh>` (useful in loopback testing) |
| `can auto <on\|off>` | Toggles the internal `5 Hz` `sim_thread` generator |

---

## Hardware Verification and Fault-Injection Demo

All captures below were recorded on the physical two-board `500 kbps` bus (`STM32F103` -> `SN65HVD230` -> `STM32F746` Zephyr Shell).

### 1. Live Bus Disconnect and Automatic Reconnection (`DTC_U0100`)
![Live Telemetry and Bus Timeout Recovery](img/hinh1.jpg)
- With the bus intact, `vehicle status` reports live multi-ID telemetry and `E2E Integrity: VALID (OK)`.
- Unplugging the transceiver wire triggers `DTC_U0100` (`> 1000 ms` timeout) and switches integrity to `TIMEOUT / LOST COMM (FAIL)` while holding the last valid readings.
- Reconnecting the bus restores `VALID (OK)` automatically without resetting the gateway.

### 2. Multi-Mailbox `5 : 2 : 1` Frame Ratio Under Disconnect
![Frame Counter Freeze on Disconnect](img/hinh2.jpg)
- While disconnected, consecutive `can stat` calls hold steady at `912` frames, with per-mailbox counts at **`570 : 228 : 114`** — matching the exact **`5 : 2 : 1`** scheduling ratio (`20 ms` / `50 ms` / `100 ms`) generated by Node 2.

### 3. Rolling-Counter Drop Detection on Hot Replug
![Dropped Frame Detection via Rolling Counter](img/hinh3.jpg)
- Upon replugging the bus, total frames resume climbing (`912 -> 1113`), and the rolling-counter delta check reports `24` missed frames during the outage while `CRC-8` errors remain `0`.

### 4. Selective vs Full DTC Clearing
![Selective and Full DTC Clear](img/hinh4.jpg)
- Injecting `overheat` (`> 105 degC`) and `overspeed` (`> 6500 RPM`) alongside `U0100` latches three active DTCs (`U0100`, `P0115`, `P0219`).
- Running `dtc clear P0115` removes only `P0115`; running `dtc clear` clears all active codes.

### 5. CRC-8 Payload Corruption & 3-Strike `DTC_U0401` Debounce
![CRC-8 Tampering Detection and Debounce](img/hinh7.jpg)
- Each `can inject corrupt` command flips bits on the next incoming frame, logging expected vs received CRC-8 values (`1/3`, `2/3`). On the third violation (`3/3`), `safety_monitor` latches `DTC_U0401` while keeping corrupted bytes out of `g_current_telemetry`.

### 6. Rolling-Counter Replay Attack Detection
![Replay Attack Detection](img/hinh6.jpg)
- `can inject replay` forces duplicate rolling counters (`Counter = 10`), incrementing the dedicated duplicate-frame counter (with `0` CRC errors) and latching `DTC_U0401` once the 3-violation debounce threshold is reached.

---

## Project Structure

```text
stm32f7-zephyr-can-gateway/
├── node1_stm32f7_gateway/                  # Node 1: Zephyr RTOS Gateway (STM32F746G-Discovery)
│   ├── CMakeLists.txt                      # Zephyr application build configuration
│   ├── prj.conf                            # Kconfig: CAN, UART Shell, MPU Stack Guard, Thread Analyzer
│   ├── app.overlay                         # Devicetree: CAN1 (PB8/PB9 @ 500 kbps, 87.5% SP), PI0 STB, PI1 LED
│   ├── powertrain.dbc                      # Vector DBC signal definitions (0x123, 0x124, 0x125)
│   ├── main/
│   │   └── main.c                          # can_worker_thread (Prio 5), safety_thread (Prio 6) & k_mutex
│   └── components/
│       ├── can_gateway/can_gateway.c/.h    # Transceiver STB wake, Bus-Off recovery, 0x120/0x7F8 filter -> k_msgq
│       ├── dbc_decoder/dbc_decoder.c/.h    # 256-byte CRC-8 LUT, per-ID rolling counter delta, DBC unpacker
│       ├── safety_monitor/safety_monitor.c/.h  # Timeout watchdog, 3-strike E2E debounce & DTC registry
│       └── diag_shell/diag_shell.c         # Zephyr Shell CLI commands, sim_thread & fault injector
├── node2_stm32f103_ecu/                    # Node 2: Bare-Metal Powertrain ECU (STM32F103C8T6 Blue Pill)
│   ├── Makefile / CMakeLists.txt           # Bare-metal GCC build scripts (arm-none-eabi-gcc)
│   ├── stm32f103_node.uvprojx              # Keil MDK project file
│   ├── startup_stm32f103c8tx.s             # Cortex-M3 vector table & Reset_Handler
│   ├── stm32f103c8tx.ld                    # Flash (64 KB) & SRAM (20 KB) linker script
│   ├── include/
│   │   ├── can_f103.h                      # bxCAN1 register interface & pin-remap option
│   │   └── e2e_encoder.h                   # DBC & AUTOSAR E2E Profile 1 encoder API
│   ├── src/
│   │   ├── main.c                          # 72 MHz PLL setup & 20/50/100 ms multi-rate TX scheduler
│   │   ├── can_f103.c                      # Direct register bxCAN1 driver (BRP=4, TS1=14, TS2=3, 3x TX MB)
│   │   └── e2e_encoder.c                   # CRC-8 SAE J1850 LUT & independent rolling counters
│   └── README.md                           # Node 2 bit-timing derivation & standalone wiring notes
├── img/                                    # Light/Dark SVG architecture diagrams & hardware CLI captures
└── README.md
```

---

## Design Notes and Scope

- **Bit-Timing Configuration:** Node 2 configures `CAN_BTR` directly at register level off the `36 MHz` APB1 clock (`BRP = 4`, `TS1 = 14 tq`, `TS2 = 3 tq`, `SJW = 1 tq` -> `18 tq/bit` = `500 kbps`, `83.33%` sample point). Node 1 delegates `CAN_BTR` calculation to Zephyr's `can_stm32_bxcan` driver using `bitrate = <500000>` and `sample-point = <875>` (`87.5%`) in `app.overlay`.
- **Decoder-Level Fault Injection:** Commands under `can inject` (`corrupt`, `replay`, `drop`, `overheat`, `overspeed`, `timeout`) perturb frames inside Node 1's decoder boundary so E2E debounce and DTC state transitions can be tested deterministically on live Node 2 traffic without external bus-jamming hardware.
- **Current DTC Coverage:** Threshold checks currently monitor engine coolant temperature (`> 105 degC` -> `P0115`) and engine speed (`> 6500 RPM` -> `P0219`) alongside bus timeout (`U0100`) and E2E data integrity (`U0401`). Extending range checks to transmission torque/oil (`0x124`) and brake pressure (`0x125`) is straightforward inside `safety_monitor_update()`.
- **Hardware ACK Behavior on Node 2:** When Node 1 is disconnected, STM32F103's `bxCAN` hardware automatically retries unacknowledged frames per ISO 11898 without raising an application-level software fault flag on Node 2; once Node 1 reconnects and asserts dominant ACK bits, `PC13` resumes its `100 ms` blink cadence immediately.

---

## Author

- **Trần Huỳnh** — Bachelor of Engineering in Computer Engineering Technology, Ho Chi Minh City University of Technology and Education (HCMUTE)
- **Email:** [huynhtran30112004@gmail.com](mailto:huynhtran30112004@gmail.com)
- **GitHub:** [github.com/HuynhTran112](https://github.com/HuynhTran112)
