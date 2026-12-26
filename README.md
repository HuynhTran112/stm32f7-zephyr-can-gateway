# STM32 Automotive CAN Telematics Gateway (Zephyr RTOS + Bare-Metal Node)

Two-node physical CAN 2.0B (`500 kbps`) network pairing a bare-metal **STM32F103C8T6** Powertrain ECU transmitter with a multi-threaded **Zephyr RTOS** telematics gateway on an **STM32F746G-Discovery**.

Node 2 packs multi-rate engine, transmission, and brake frames across three hardware `bxCAN` TX mailboxes. Node 1 filters, validates, and decodes incoming traffic using `CRC-8H2F` (`0x2F`) with a 16-bit Data ID and per-ID rolling counters, tracks Diagnostic Trouble Codes (DTCs), and exposes a UART diagnostic shell with live fault injection.

## System Design

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="img/arch_can_system_dark.svg">
    <source media="(prefers-color-scheme: light)" srcset="img/arch_can_system_light.svg">
    <img alt="2-Node CAN Telematics Architecture" src="img/arch_can_system_light.svg" width="100%">
  </picture>
</p>

- **Node 2 (`STM32F103` @ `72 MHz`, Direct RM0008 Registers):** Driven by a `10 ms` SysTick base, it schedules `0x123` Engine (`20 ms`), `0x124` Transmission (`50 ms`), and `0x125` Brake (`100 ms`). On `100 ms` boundaries when all three coincide, `CAN1_Transmit()` loads all three hardware TX mailboxes (`TME0..2`) in one pass. With `TXFP = 1` (chronological FIFO order) and `ABOM = 1` (auto bus-off recovery) set in `CAN1_MCR`, bursts drain in deterministic enqueue order and maintain a `5 : 2 : 1` traffic ratio on the wire.
- **Node 1 (`STM32F746` @ `216 MHz`, Zephyr RTOS + MPU Stack Guard):** A single masked hardware filter (`0x120 / 0x7F8`) routes `0x120–0x127` frames from the ISR straight into a 16-slot `k_msgq`. `can_worker_thread` (`Priority 5`) blocks on the queue, verifies E2E integrity, unpacks fixed-point DBC signals, and updates `g_current_telemetry` under `k_mutex` (freezing last-known-good data whenever a frame fails E2E). `safety_thread` (`Priority 6`, `200 ms` period) monitors thresholds and bus liveness, latching DTCs and blinking warning LED `PI1`.

## Frame Map, E2E Header & DTCs

Signal definitions are in [`node1_stm32f7_gateway/powertrain.dbc`](node1_stm32f7_gateway/powertrain.dbc). All frames use 11-bit Standard IDs (`DLC = 8`) with a two-byte E2E header modeled on AUTOSAR E2E: Byte `0` carries **`CRC-8H2F`** (`poly 0x2F`, `init 0xFF`, `xor 0xFF`, 256-byte lookup table) computed over `Data ID = 0x1A2B` (little-endian) plus Bytes `1..7`; Byte `1` carries an independent 4-bit alive counter (`0..15`) per CAN ID.

| Byte | `0x123` Engine (`20 ms`) | `0x124` Transmission (`50 ms`) | `0x125` Chassis / Brake (`100 ms`) |
| :--- | :--- | :--- | :--- |
| **0** | `CRC-8H2F` (`0x2F`, `Data ID 0x1A2B`) | `CRC-8H2F` (`0x2F`, `Data ID 0x1A2B`) | `CRC-8H2F` (`0x2F`, `Data ID 0x1A2B`) |
| **1** | 4-bit Rolling Counter (`0..15`) | 4-bit Rolling Counter (`0..15`) | 4-bit Rolling Counter (`0..15`) |
| **2** | Vehicle Speed (`0–240 km/h`) | Gear Position (`1–5`) | Brake Pressure (`0–100 %`) |
| **3–4** | Engine RPM (16-bit LE, `0.25 RPM/LSB`) | Engine Torque (16-bit LE, `Nm`) | Wheel Speed (16-bit LE, `0.1 km/h`) |
| **5** | Coolant Temp (`raw - 40 degC`) | Gearbox Oil Temp (`raw - 40 degC`) | Brake Pad Temp (`raw - 40 degC`) |
| **6–7** | Reserved (`0x00`) | Reserved (`0x00`) | Reserved (`0x00`) |

| DTC | Trigger Condition | Gateway Action |
| :--- | :--- | :--- |
| `U0100` | Bus silent for `> 1000 ms` | Sets `TIMEOUT / LOST COMM`, holds last valid readings, blinks `PI1` |
| `U0401` | `>= 3` cumulative CRC-8 or duplicate-counter errors | Drops bad frames, increments error stats, latches `U0401`, blinks `PI1` |
| `P0115` | Coolant temperature `> 105 degC` | Latches `P0115`, blinks `PI1` (`0x123` threshold check) |
| `P0219` | Engine speed `> 6500 RPM` | Latches `P0219`, blinks `PI1` (`0x123` threshold check) |

## Hardware Wiring

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="img/arch_can_wiring_dark.svg">
    <source media="(prefers-color-scheme: light)" srcset="img/arch_can_wiring_light.svg">
    <img alt="2-Node CAN Hardware Wiring" src="img/arch_can_wiring_light.svg" width="100%">
  </picture>
</p>

Before powering up, tie `GND` together between both boards and measure resistance across `CAN_H` and `CAN_L` with power off: two parallel `120 Ohm` terminators should read **`55–65 Ohm`** (`~120 Ohm` means one terminator is missing). If using 5V `TJA1050` transceivers instead of 3.3V `SN65HVD230` modules, power the transceiver from `5V` (`PB8` on the STM32F746 is 5V-tolerant).

## Build, Flash & CLI

```bash
# Node 1 — STM32F746G-Discovery (Zephyr SDK + west)
cd node1_stm32f7_gateway
west build -b stm32f746g_disco .
west flash                      # Serial console on ST-LINK VCP @ 115200 8N1

# Node 2 — STM32F103C8T6 Blue Pill (arm-none-eabi-gcc or Keil .uvprojx)
cd ../node2_stm32f103_ecu
make                            # Flash stm32f103_node.bin to 0x08000000 via ST-LINK V2
```

For single-board testing without Node 2 hardware, define `USE_CAN_LOOPBACK_MODE` in `node1_stm32f7_gateway/CMakeLists.txt` (or uncomment `loopback;` in `app.overlay`) and enable the `5 Hz` internal generator via `can auto on`.

| Shell Command (`ecu:~$`) | Description |
| :--- | :--- |
| `vehicle status` | Decoded speed, RPM, coolant temp, gear, torque, brake %, counter, and E2E status |
| `can stat` / `can stat_reset` | RX totals, E2E pass rate, CRC/drop/replay counters, and per-ID (`0x123..0x125`) traffic |
| `dtc read` / `dtc clear [CODE]` | List active DTCs, clear one code (`dtc clear P0115`), or clear all codes |
| `can inject <fault>` | Decoder-boundary fault test: `overheat`, `overspeed`, `timeout`, `corrupt`, `replay`, `drop [n]` |
| `can sim <kmh>` / `can auto <on\|off>` | Send a single test frame or toggle the `5 Hz` internal `sim_thread` |

## Bench Verification (`500 kbps` Physical Bus)

**1. Bus disconnect & self-recovery (`U0100`):** Pulling the transceiver wire latches `DTC_U0100` after `1000 ms` and holds the last valid telemetry; reconnecting restores `VALID (OK)` without a reset.
![Disconnect and Reconnect](img/hinh1.jpg)

**2. `5 : 2 : 1` mailbox scheduling ratio:** While unplugged, `can stat` freezes at `912` frames split `570 : 228 : 114` across `0x123`, `0x124`, and `0x125` (`20 / 50 / 100 ms`).
![Mailbox Ratio](img/hinh2.jpg)

**3. Dropped-frame count via rolling counter:** Replugging resumes reception (`912 -> 1113`) and logs `24` missed frames from counter jumps while `CRC-8` errors stay at `0`.
![Dropped Frames](img/hinh3.jpg)

**4. Selective & full DTC reset:** Latches `U0100`, `P0115`, and `P0219` together, clears `P0115` selectively (`dtc clear P0115`), then clears all remaining codes (`dtc clear`).
![DTC Clear](img/hinh4.jpg)

**5. `CRC-8H2F` bit-flip detection (`U0401` debounce):** `can inject corrupt` rejects tampered payloads (`1/3`, `2/3`) and latches `DTC_U0401` on the third violation (`3/3`).
![CRC Corruption](img/hinh7.jpg)

**6. Replay detection (`U0401` debounce):** `can inject replay` repeats `Counter = 10`, incrementing the duplicate counter (`0` CRC errors) and latching `DTC_U0401` at `3/3`.
![Replay Detection](img/hinh6.jpg)

## Repository Layout & Notes

```text
├── node1_stm32f7_gateway/                  # Zephyr RTOS Gateway (STM32F746G-Discovery)
│   ├── CMakeLists.txt, prj.conf, app.overlay, powertrain.dbc
│   ├── main/main.c                         # can_worker_thread (Prio 5), safety_thread (Prio 6), k_mutex
│   └── components/
│       ├── can_gateway/                    # STB wake, Bus-Off callback, 0x120/0x7F8 filter -> k_msgq
│       ├── dbc_decoder/                    # 256-byte CRC-8H2F LUT, counter delta, fixed-point DBC decode
│       ├── safety_monitor/                 # 1000 ms timeout watchdog, 3-strike E2E debounce, DTC store
│       └── diag_shell/                     # UART Shell CLI commands, sim_thread, decoder fault injector
├── node2_stm32f103_ecu/                    # Bare-Metal ECU (STM32F103C8T6 Blue Pill)
│   ├── Makefile, CMakeLists.txt, stm32f103_node.uvprojx, startup_stm32f103c8tx.s, stm32f103c8tx.ld
│   ├── include/can_f103.h, e2e_encoder.h
│   └── src/main.c, can_f103.c, e2e_encoder.c
└── img/                                    # Light/Dark SVG diagrams & terminal captures
```

Node 2 sets `CAN1_BTR = 0x002D0003` directly off its `36 MHz` APB1 clock (`BRP = 4`, `TS1 = 14 tq`, `TS2 = 3 tq`, `SJW = 1 tq` -> `83.33%` sample point; see [`node2_stm32f103_ecu/README.md`](node2_stm32f103_ecu/README.md)). Node 1 configures `500 kbps` and `sample-point = <875>` (`87.5%`) through Zephyr Devicetree. Note that `can inject` perturbs frames inside Node 1's decoder entry point rather than jamming physical transceiver lines, allowing deterministic fault testing against live Node 2 traffic without external bus-disturbance hardware.
