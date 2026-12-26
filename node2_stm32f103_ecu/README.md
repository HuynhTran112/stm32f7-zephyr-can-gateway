# Node 2: STM32F103 Bare-Metal Powertrain ECU

Register-level **STM32F103C8T6 (Cortex-M3 @ 72 MHz)** firmware acting as the Powertrain ECU transmitter in the two-node CAN setup. It configures RCC, Flash wait states, SysTick, GPIO/AFIO, and `bxCAN1` directly through memory-mapped registers (RM0008) with no HAL or CMSIS wrapper libraries.

## Hardware Parameters and `CAN_BTR` Math

| Parameter | Value | Derivation (RM0008 Chapter 24) |
| :--- | :--- | :--- |
| **System / APB1 Clock** | `72 MHz` / `36 MHz` | `8 MHz` HSE × `PLLMUL 9` (`2` Flash wait states); `APB1 = HCLK / 2 = 36 MHz` |
| **`CAN1_BTR` Register** | `0x002D0003` | `BRP = 4` (`3`), `TS1 = 14 tq` (`13`), `TS2 = 3 tq` (`2`), `SJW = 1 tq` (`0`) -> `18 tq/bit` = `500 kbps` |
| **Sample Point** | `83.33%` | `(1 + 14) / 18 = 83.33%` |
| **Mailbox Ordering** | `TXFP = 1`, `ABOM = 1` | Chronological FIFO order across all 3 TX mailboxes + automatic Bus-Off recovery |
| **Multi-Rate Schedule** | `20 / 50 / 100 ms` | `0x123` Engine (`50 Hz`), `0x124` Transmission (`20 Hz`), `0x125` Brake (`10 Hz`) |
| **E2E Header** | `CRC-8H2F` + Counter | Polynomial `0x2F` (`init 0xFF`, `xor 0xFF`, 256-entry LUT, `Data ID 0x1A2B`) + per-ID 4-bit counter |

## Build and Flash

```bash
make                                # Uses arm-none-eabi-gcc by default
make CROSS_COMPILE=arm-zephyr-eabi- # Optional prefix override
```

Flash `stm32f103_node.bin` to `0x08000000` (or `stm32f103_node.hex`) using ST-LINK V2. To remap `CAN1` from `PA11/PA12` to `PB8/PB9`, set `#define USE_CAN_REMAP_PB8_PB9 1` in `include/can_f103.h`.
