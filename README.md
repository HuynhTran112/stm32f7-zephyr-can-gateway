# Automotive CAN Telematics Gateway and Powertrain ECU Network

[![Gateway Node](https://img.shields.io/badge/Node%201-STM32F746NG%20(Cortex--M7%20%40%20216MHz)-0284C7.svg)](#node-1-stm32f746ng-zephyr-telematics-gateway)
[![ECU Node](https://img.shields.io/badge/Node%202-STM32F103C8T6%20(Cortex--M3%20%40%2072MHz)-0D9488.svg)](#node-2-stm32f103c8t6-bare-metal-powertrain-ecu)
[![RTOS](https://img.shields.io/badge/RTOS-Zephyr%20RTOS-4F46E5.svg)](#how-the-two-nodes-work)
[![Protocol](https://img.shields.io/badge/Bus-CAN%202.0B%20500%20kbps%20%2B%20CRC--8H2F%20E2E-D97706.svg)](#dbc-signals-and-e2e-protection)

A physical two-node CAN 2.0B (`500 kbps`) network connecting a bare-metal **STM32F103C8T6** Powertrain ECU node to a multi-threaded **Zephyr RTOS** telematics gateway on an **STM32F746NG**. Node 2 schedules engine, transmission, and brake frames across all three `bxCAN` hardware TX mailboxes; Node 1 filters, validates, and decodes the stream using `CRC-8H2F` (`0x2F`) with a 16-bit Data ID and per-message rolling counters, latches Diagnostic Trouble Codes (DTCs), and provides a UART diagnostic CLI with live fault injection.

---

## Table of Contents

- [How the Two Nodes Work](#how-the-two-nodes-work)
- [DBC Signals and E2E Protection](#dbc-signals-and-e2e-protection)
- [Safety Supervision and DTCs](#safety-supervision-and-dtcs)
- [Hardware Wiring and Pre-Power Checks](#hardware-wiring-and-pre-power-checks)
- [Build and Flash Guide](#build-and-flash-guide)
  - [Node 1: STM32F746NG Zephyr Telematics Gateway](#node-1-stm32f746ng-zephyr-telematics-gateway)
  - [Node 2: STM32F103C8T6 Bare-Metal Powertrain ECU](#node-2-stm32f103c8t6-bare-metal-powertrain-ecu)
- [Zephyr Diagnostic Shell CLI](#zephyr-diagnostic-shell-cli)
- [Hardware Verification and Fault-Injection Captures](#hardware-verification-and-fault-injection-captures)
- [Project Structure](#project-structure)
- [Implementation Notes](#implementation-notes)
- [Author](#author)

---

## How the Two Nodes Work

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="img/arch_can_system_dark.svg">
    <source media="(prefers-color-scheme: light)" srcset="img/arch_can_system_light.svg">
    <img alt="2-Node Automotive CAN Telematics and E2E Architecture" src="img/arch_can_system_light.svg" width="100%">
  </picture>
</p>

The two boards sit at opposite ends of the firmware stack on purpose. Node 2 (`STM32F103C8T6` @ `72 MHz`) is written directly against memory-mapped registers (RM0008) with no HAL. Driven by a `10 ms` SysTick base, it transmits three periodic powertrain messages: `0x123` Engine every `20 ms` (`50 Hz`), `0x124` Transmission every `50 ms` (`20 Hz`), and `0x125` Chassis/Brake every `100 ms` (`10 Hz`). Whenever all three periods coincide on a `100 ms` tick, `CAN1_Transmit()` checks `TME0..TME2` in `CAN_TSR` and loads all three hardware TX mailboxes in one pass. Because `CAN_MCR` is configured with `TXFP = 1` (chronological transmit FIFO) and `ABOM = 1` (automatic bus-off recovery), the controller drains the burst in deterministic enqueue order (`0x123` -> `0x124` -> `0x125`), yielding a steady `5 : 2 : 1` frame count ratio on the wire.

On Node 1 (`STM32F746G-Discovery` @ `216 MHz`, Zephyr RTOS), a single masked hardware filter bank (`id = 0x120`, `mask = 0x7F8`) accepts the `0x120-0x127` ID range in ISR context and pushes raw frames straight into a 16-slot `k_msgq` (`raw_can_msgq`). Work is split across separated threads with Cortex-M7 hardware stack guards (`CONFIG_MPU_STACK_GUARD=y`) enabled:

- `can_worker_thread` (`Priority 5`, `2 KB` stack) sleeps on `raw_can_msgq` (`0%` CPU when the bus is quiet), verifies the E2E CRC and rolling counter, unpacks DBC signals using fixed-point integer math, and updates `g_current_telemetry` under `g_telemetry_mutex` (with priority inheritance). If a frame fails E2E validation, the worker freezes last-known-good telemetry instead of letting corrupted bytes reach downstream logic.
- `safety_thread` (`Priority 6`, `1 KB` stack) wakes every `200 ms` to check operating limits and bus timeout, latches active DTCs, and blinks the warning LED (`PI1`) whenever a fault is present.
- Zephyr's serial shell (`115200 bps`) and an optional `5 Hz` `sim_thread` (`Priority 7`) allow live telemetry inspection, DTC clearing, and fault injection without recompiling.

---

## DBC Signals and E2E Protection

Signal definitions are provided in [`node1_stm32f7_gateway/powertrain.dbc`](node1_stm32f7_gateway/powertrain.dbc). All three messages use 11-bit Standard IDs (`DLC = 8`).

To catch bit flips, stale frames, and masquerading IDs without spending CPU cycles on bit-by-bit loops, both nodes implement an AUTOSAR-inspired E2E header in Bytes `0..1` using the **AUTOSAR `CRC-8H2F` polynomial (`0x2F`, `Init = 0xFF`, `XOR-out = 0xFF`, 256-byte lookup table)**. Before hashing Bytes `1..7`, the encoder folds a shared 16-bit `Data ID` (`0x1A2B`, little-endian) into the CRC seed, and increments an independent 4-bit alive counter (`0..15`) for each CAN ID.

| Byte | `0x123` Engine (`20 ms`, MB0) | `0x124` Transmission (`50 ms`, MB1) | `0x125` Chassis / Brake (`100 ms`, MB2) |
| :--- | :--- | :--- | :--- |
| **Byte 0** | `CRC-8H2F` (`poly 0x2F`, `init 0xFF`, `xor 0xFF`) over `Data ID 0x1A2B` + Bytes `1..7` | Same `CRC-8H2F` scheme | Same `CRC-8H2F` scheme |
| **Byte 1** | 4-bit Rolling Counter (`0..15`, independent per ID) | Independent 4-bit Counter (`0..15`) | Independent 4-bit Counter (`0..15`) |
| **Byte 2** | Vehicle Speed: `0-240 km/h` (`factor = 1`) | Gear Position: `1-5` | Brake Pressure: `0-100 %` |
| **Bytes 3-4** | Engine RPM: 16-bit LE (`factor = 0.25`, `RPM = raw >> 2`) | Engine Torque: 16-bit LE (`Nm`) | Wheel Speed: 16-bit LE (`0.1 km/h`) |
| **Byte 5** | Coolant Temp: `raw = degC + 40` (`-40..+150 degC`) | Gearbox Oil Temp: `raw = degC + 40` | Brake Pad Temp: `raw = degC + 40` |
| **Bytes 6-7** | Reserved (`0x00`) | Reserved (`0x00`) | Reserved (`0x00`) |

On reception, Node 1 computes `(rx_cnt - last_cnt) & 0x0F` per CAN ID: a delta of `1` is normal, `0` flags a duplicate/replay frame, and `> 1` records `delta - 1` dropped frames on the bus.

---

## Safety Supervision and DTCs

| DTC Code | Condition | Trigger & Debounce Rule | Gateway Response |
| :--- | :--- | :--- | :--- |
| `DTC_U0100` | Lost Communication with Powertrain ECU | No valid frame for `> 1000 ms` | Sets status to `TIMEOUT / LOST COMM`, holds last valid readings, blinks `PI1` |
| `DTC_U0401` | Invalid / Corrupted ECU Data | `>= 3` cumulative CRC-8 or replay violations | Discards bad frames, increments error counters, latches `U0401`, blinks `PI1` |
| `DTC_P0115` | Engine Coolant Overheat | Coolant temperature `> 105 degC` | Latches `P0115` and blinks `PI1` |
| `DTC_P0219` | Engine Overspeed | Engine speed `> 6500 RPM` | Latches `P0219` and blinks `PI1` |

---

## Hardware Wiring and Pre-Power Checks

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="img/arch_can_wiring_dark.svg">
    <source media="(prefers-color-scheme: light)" srcset="img/arch_can_wiring_light.svg">
    <img alt="2-Node CAN Hardware Pinout and Differential Bus Wiring" src="img/arch_can_wiring_light.svg" width="100%">
  </picture>
</p>

| Signal | Node 1 (`STM32F746G-DISCO`) | Node 2 (`STM32F103 Blue Pill`) | Transceivers (`SN65HVD230` 3.3V) |
| :--- | :--- | :--- | :--- |
| **MCU TX -> CTX** | `PB9` (Header `CN4`, `D14`) | `PA12` (or `PB9` when `USE_CAN_REMAP_PB8_PB9=1`) | `CTX` / `TXD` |
| **CRX -> MCU RX** | `PB8` (Header `CN4`, `D15`) | `PA11` (or `PB8` when `USE_CAN_REMAP_PB8_PB9=1`) | `CRX` / `RXD` |
| **Standby (`STB` / `Rs`)** | `PI0` (`CN7`, `D5`, driven `LOW` at boot) | Tied to `GND` | `Rs` / `STB` |
| **Power & Ground** | `3.3V` (`CN6`) + common `GND` | `3.3V` + common `GND` | `3V3`, `GND` |
| **Differential Bus** | — | — | `CAN_H` to `CAN_H`, `CAN_L` to `CAN_L` (`120 Ohm` at each end) |

Before applying power, verify that both boards share a common `GND` wire (`~0 V` offset) and measure resistance across `CAN_H` and `CAN_L` with power off: two `120 Ohm` terminators in parallel read **`55-65 Ohm`** (`~120 Ohm` means one terminator is missing). If you substitute 5V `TJA1050` modules on Node 1, power the transceiver from `5V` — `PB8` on the STM32F746 is 5V-tolerant.

---

## Build and Flash Guide

### Node 1: STM32F746NG Zephyr Telematics Gateway

```bash
cd node1_stm32f7_gateway
west build -b stm32f746g_disco .
west flash
```

Open a serial monitor on the ST-LINK Virtual COM Port at `115200 bps` (`8N1`) to reach the `ecu:~$` prompt. To run Node 1 standalone without a second board, add `target_compile_definitions(app PRIVATE USE_CAN_LOOPBACK_MODE)` to `CMakeLists.txt` (or uncomment `loopback;` in `app.overlay`), flash, and run `can auto on`.

### Node 2: STM32F103C8T6 Bare-Metal Powertrain ECU

```bash
cd node2_stm32f103_ecu
make            # Or: cmake -B build -DCMAKE_C_COMPILER=arm-none-eabi-gcc && cmake --build build
```

Flash `stm32f103_node.bin` (`0x08000000`) or `stm32f103_node.hex` via ST-LINK V2 (a Keil MDK project `stm32f103_node.uvprojx` is also included). Once Node 1 is online and acknowledging frames on the terminated bus, the Blue Pill's `PC13` LED blinks every `100 ms`.

---

## Zephyr Diagnostic Shell CLI

| Command | Action |
| :--- | :--- |
| `vehicle status` | Prints speed, RPM, coolant temp, gear, torque, brake pressure, rolling counter, and E2E integrity state |
| `can stat` | Shows total RX frames, E2E pass rate, CRC errors, dropped frames, duplicate counters, and per-ID counts |
| `can stat_reset` | Resets all E2E and traffic statistics |
| `dtc read` | Lists latched Diagnostic Trouble Codes |
| `dtc clear [CODE]` | Clears one specific code (e.g., `dtc clear P0115`) or clears all latched codes and turns off `PI1` |
| `can inject <fault>` | Injects `overheat`, `overspeed`, `timeout`, `corrupt`, `replay`, or `drop [n]` at the decoder boundary |
| `can sim <speed_kmh>` | Sends one synthetic frame at `<speed_kmh>` (for loopback testing) |
| `can auto <on\|off>` | Starts or stops the internal `5 Hz` `sim_thread` generator |

---

## Hardware Verification and Fault-Injection Captures

Recorded live on the two physical boards over a `500 kbps` bus via Node 1's Zephyr Shell:

### 1. Wire Disconnect and Self-Recovery (`DTC_U0100`)
![Live Telemetry and Bus Timeout Recovery](img/hinh1.jpg)
With the bus connected, `vehicle status` reports `VALID (OK)`. Pulling the transceiver wire triggers `DTC_U0100` after `1000 ms` and switches status to `TIMEOUT / LOST COMM (FAIL)` while holding the last valid telemetry; reconnecting restores `VALID (OK)` without a reset.

### 2. `5 : 2 : 1` Multi-Rate Ratio When Unplugged
![Frame Counter Freeze on Disconnect](img/hinh2.jpg)
While the wire is unplugged, `can stat` stays frozen at `912` frames with per-mailbox totals at `570 : 228 : 114` — matching Node 2's `20 ms / 50 ms / 100 ms` (`5 : 2 : 1`) transmit schedule.

### 3. Dropped-Frame Accounting on Replug
![Dropped Frame Detection via Rolling Counter](img/hinh3.jpg)
Reconnecting the wire resumes traffic (`912 -> 1113` frames). The rolling-counter delta check detects `24` frames missed during the disconnect, while `CRC-8` errors remain `0`.

### 4. Selective vs Full DTC Reset
![Selective and Full DTC Clear](img/hinh4.jpg)
Injecting `overheat` and `overspeed` alongside `U0100` latches three codes (`U0100`, `P0115`, `P0219`). `dtc clear P0115` clears only that single code; `dtc clear` with no arguments clears the rest.

### 5. CRC-8 Corruption & 3-Strike Debounce (`DTC_U0401`)
![CRC-8 Tampering Detection and Debounce](img/hinh7.jpg)
`can inject corrupt` flips bits on the next frame (`1/3`, `2/3`). On the third corrupted frame (`3/3`), `safety_monitor` latches `DTC_U0401` while keeping the bad payload out of `g_current_telemetry`.

### 6. Duplicate Rolling-Counter (Replay) Detection
![Replay Attack Detection](img/hinh6.jpg)
`can inject replay` repeats `Counter = 10`, incrementing the replay counter (with `0` CRC errors) and latching `DTC_U0401` on the third violation.

---

## Project Structure

```text
stm32f7-zephyr-can-gateway/
├── node1_stm32f7_gateway/                  # Node 1: Zephyr RTOS Gateway (STM32F746G-Discovery)
│   ├── CMakeLists.txt                      # Zephyr build definition
│   ├── prj.conf                            # Kconfig: CAN, UART Shell, MPU Stack Guard, Thread Analyzer
│   ├── app.overlay                         # Devicetree: CAN1 (PB8/PB9 @ 500 kbps, 87.5% SP), PI0 STB, PI1 LED
│   ├── powertrain.dbc                      # Vector DBC signal database (0x123, 0x124, 0x125)
│   ├── main/main.c                         # can_worker_thread (Prio 5), safety_thread (Prio 6) & k_mutex
│   └── components/
│       ├── can_gateway/can_gateway.c/.h    # Transceiver STB wake, Bus-Off recovery, 0x120/0x7F8 filter -> k_msgq
│       ├── dbc_decoder/dbc_decoder.c/.h    # 256-byte CRC-8H2F LUT, per-ID counter delta, DBC unpacker
│       ├── safety_monitor/safety_monitor.c/.h  # 1000 ms timeout check, 3-strike E2E debounce & DTC list
│       └── diag_shell/diag_shell.c         # Shell CLI commands, sim_thread & fault injector
├── node2_stm32f103_ecu/                    # Node 2: Bare-Metal Powertrain ECU (STM32F103C8T6 Blue Pill)
│   ├── Makefile / CMakeLists.txt           # Bare-metal GCC build scripts (arm-none-eabi-gcc)
│   ├── stm32f103_node.uvprojx              # Keil MDK project
│   ├── startup_stm32f103c8tx.s             # Cortex-M3 vector table & Reset_Handler
│   ├── stm32f103c8tx.ld                    # Flash (64 KB) & SRAM (20 KB) linker script
│   ├── include/can_f103.h, e2e_encoder.h   # bxCAN1 register driver & E2E encoder headers
│   ├── src/main.c, can_f103.c, e2e_encoder.c
│   └── README.md                           # Node 2 CAN_BTR register math & wiring notes
├── img/                                    # Light/Dark SVG diagrams & hardware terminal captures
└── README.md
```

---

## Implementation Notes

Node 2 programs `CAN1_BTR = 0x002D0003` directly from its `36 MHz` APB1 clock (`BRP = 4`, `TS1 = 14 tq`, `TS2 = 3 tq`, `SJW = 1 tq`, giving `18 tq/bit` = `500 kbps` and an `83.33%` sample point). Node 1 lets Zephyr's `can_stm32_bxcan` driver compute `CAN_BTR` from `bitrate = <500000>` and `sample-point = <875>` (`87.5%`) in `app.overlay`.

The `can inject` commands perturb frames inside Node 1's decoder boundary rather than driving errors onto the physical transceiver pins; that makes 3-strike E2E debounce and DTC transitions reproducible on live Node 2 traffic without an external CAN disturbance generator. Threshold DTCs currently cover engine coolant temperature (`P0115`) and RPM (`P0219`) alongside bus loss (`U0100`) and E2E integrity (`U0401`), leaving gearbox oil temperature and brake pressure limits as straightforward additions in `safety_monitor_update()`.

---

## Author

- **Trần Huỳnh** — Bachelor of Engineering in Computer Engineering Technology, Ho Chi Minh City University of Technology and Education (HCMUTE)
- **Email:** [huynhtran30112004@gmail.com](mailto:huynhtran30112004@gmail.com)
- **GitHub:** [github.com/HuynhTran112](https://github.com/HuynhTran112)
