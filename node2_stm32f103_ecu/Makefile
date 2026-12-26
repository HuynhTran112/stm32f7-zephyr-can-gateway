CROSS_COMPILE ?= arm-none-eabi-
CC      = $(CROSS_COMPILE)gcc
OBJCOPY = $(CROSS_COMPILE)objcopy
SIZE    = $(CROSS_COMPILE)size

TARGET   = stm32f103_node
SRCS     = startup_stm32f103c8tx.s src/main.c src/can_f103.c src/e2e_encoder.c
INCLUDES = -Iinclude
LDSCRIPT = stm32f103c8tx.ld

CFLAGS  = -mcpu=cortex-m3 -mthumb -mfloat-abi=soft -O2 -Wall -fdata-sections -ffunction-sections $(INCLUDES)
LDFLAGS = -T$(LDSCRIPT) -nostartfiles -Wl,--gc-sections -Wl,-Map=$(TARGET).map

all: $(TARGET).elf $(TARGET).bin $(TARGET).hex

$(TARGET).elf: $(SRCS)
	$(CC) $(CFLAGS) $(LDFLAGS) $^ -o $@
	$(SIZE) $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(TARGET).hex: $(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

clean:
	rm -f $(TARGET).elf $(TARGET).bin $(TARGET).hex $(TARGET).map

.PHONY: all clean
