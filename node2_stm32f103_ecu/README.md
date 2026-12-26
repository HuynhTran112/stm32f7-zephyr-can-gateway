# Node 2: STM32F103 Bare-Metal Powertrain ECU

Register-level **STM32F103C8T6** (`72 MHz` Cortex-M3) transmitter for the two-node CAN setup, written directly against RM0008 registers without ST HAL.

## Hardware & Timing Summary

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| **Clocks** | `72 MHz` `HCLK` / `36 MHz` `APB1` | `8 MHz` HSE × `9` (`2` Flash WS) |
| **`CAN1_BTR`** | `0x002D0003` (`500 kbps`) | `BRP = 4`, `TS1 = 14 tq`, `TS2 = 3 tq`, `SJW = 1 tq` (`83.33%` sample point) |
| **`CAN1_MCR`** | `TXFP = 1`, `ABOM = 1` | Chronological FIFO order across all 3 TX mailboxes + auto Bus-Off recovery |
| **TX Periods** | `20 / 50 / 100 ms` | `0x123` Engine, `0x124` Transmission, `0x125` Brake (`PC13` LED toggles every `100 ms`) |
| **E2E Header** | `CRC-8H2F` + 4-bit Counter | Poly `0x2F` (`init 0xFF`, `xor 0xFF`, 256-byte LUT, `Data ID 0x1A2B`) |

## Build & Flash

```bash
make                                # Default: arm-none-eabi-gcc
make CROSS_COMPILE=arm-zephyr-eabi- # Optional toolchain prefix
```

Flash `stm32f103_node.bin` to `0x08000000` via ST-LINK V2. Set `USE_CAN_REMAP_PB8_PB9` to `1` in `include/can_f103.h` to move `CAN1` from `PA11/PA12` to `PB8/PB9`.
