# VoltGuard BMS firmware for STM32F446RE (Cortex-M4F, 168 MHz).
# Requires arm-none-eabi-gcc (e.g. apt install gcc-arm-none-eabi).
#   make            -> build/voltguard_f446.elf, .bin, size report
#   make flash      -> program a Nucleo-F446RE with st-flash (not used in CI)

TARGET  := voltguard_f446
BUILD   := build
CORE    := ../../core
CC      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size

CPU   := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFS  := -DSTM32F446xx
INC   := -I$(CORE)/include -Isrc -Ivendor/cmsis_device_f4 -Ivendor/cmsis_core
WARN  := -Wall -Wextra -Wshadow -Wdouble-promotion -Wconversion -Werror
CFLAGS := $(CPU) $(DEFS) $(INC) $(WARN) -std=c11 -O2 -g3 -ffunction-sections -fdata-sections \
          -fno-common -fsingle-precision-constant
# Vendored CMSIS headers trigger -Wconversion; treat them as system headers.
CFLAGS += -isystem vendor/cmsis_device_f4 -isystem vendor/cmsis_core
LDFLAGS := $(CPU) -T stm32f446re.ld -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map \
           --specs=nano.specs --specs=nosys.specs -nostartfiles

SRC := $(wildcard $(CORE)/src/*.c) $(wildcard src/*.c)
OBJ := $(patsubst %.c,$(BUILD)/%.o,$(notdir $(SRC)))
vpath %.c $(CORE)/src src

all: $(BUILD)/$(TARGET).bin size

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJ) stm32f446re.ld
	$(CC) $(LDFLAGS) $(OBJ) -lm -o $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD):
	mkdir -p $@

size: $(BUILD)/$(TARGET).elf
	$(SIZE) $<

flash: $(BUILD)/$(TARGET).bin
	st-flash write $< 0x08000000

clean:
	rm -rf $(BUILD)

.PHONY: all size flash clean
