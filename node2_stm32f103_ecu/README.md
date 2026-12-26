# Node 2: STM32F103 Bare-Metal Powertrain ECU

Register-level **STM32F103C8T6 (Cortex-M3 @ 72 MHz)** firmware acting as the Powertrain ECU transmitter for the 2-node CAN network. It runs without HAL or CMSIS wrapper libraries, configuring RCC, Flash wait states, SysTick, GPIO, and `bxCAN1` directly through memory-mapped registers (RM0008).

## Key Parameters

| Parameter | Value | Hardware Derivation (RM0008) |
| :--- | :--- | :--- |
| **System / APB1 Clock** | `72 MHz` / `36 MHz` | `8 MHz` HSE × `PLLMUL 9` (`2` Flash wait states); `APB1 = HCLK / 2 = 36 MHz` |
| **CAN Bitrate** | `500 kbps` | `tq = (BRP) / f_PCLK1 = 4 / 36 MHz = 111.11 ns`; `1 + 14 + 3 = 18 tq` -> `2.0 us/bit` |
| **Sample Point** | `83.33%` | `(1 + 14) / 18 = 83.33%` (`SJW = 1`, `TS1 = 14`, `TS2 = 3`) |
| **Multi-Rate TX Schedule** | `20 / 50 / 100 ms` | `0x123` Engine (`50 Hz`), `0x124` Transmission (`20 Hz`), `0x125` Brake (`10 Hz`) across 3 TX mailboxes |
| **E2E Protection** | AUTOSAR Profile 1 | CRC-8 SAE J1850 (`0x2F`, 256-entry lookup table, `Data ID = 0x1A2B`) + per-ID 4-bit alive counter |
| **Activity Indicator** | `PC13` LED | Toggles every `100 ms` upon scheduled chassis frame transmission |

## Build and Flash

```bash
make                                # Uses arm-none-eabi-gcc by default
# Or override toolchain prefix:
make CROSS_COMPILE=arm-zephyr-eabi-
```

Flash `stm32f103_node.bin` at `0x08000000` (or `stm32f103_node.hex`) using ST-LINK V2 (`st-flash write stm32f103_node.bin 0x8000000` or STM32CubeProgrammer). To remap `CAN1` from `PA11/PA12` to `PB8/PB9`, set `#define USE_CAN_REMAP_PB8_PB9 1` in `include/can_f103.h`.
