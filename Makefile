# =============================================================================
# MAG662 / STM32L051C8T6 bootloader-jumper firmware
# =============================================================================

TARGET      := bin/mag662-jumper
BUILD_DIR   := obj
SRC_DIR     := src

# =============================================================================
# Toolchain
# =============================================================================
PREFIX      := arm-none-eabi-
CC          := $(PREFIX)gcc
OBJCOPY     := $(PREFIX)objcopy
SIZE        := $(PREFIX)size

# =============================================================================
# Sources
# =============================================================================
CMSIS_CORE_INC   := external/cmsis-core/CMSIS/Core/Include
CMSIS_DEVICE_DIR := external/cmsis-device-l0
CMSIS_DEVICE_INC := $(CMSIS_DEVICE_DIR)/Include

MAIN ?= $(SRC_DIR)/main.c

C_SOURCES := $(MAIN) \
             $(SRC_DIR)/bootloader.c \
             $(SRC_DIR)/bands.c \
             $(SRC_DIR)/store.c \
             $(SRC_DIR)/driver/st7565.c \
             $(SRC_DIR)/driver/tef6686.c \
             $(SRC_DIR)/driver/eeprom.c \
             $(SRC_DIR)/ui/graphics.c \
             $(CMSIS_DEVICE_DIR)/Source/Templates/system_stm32l0xx.c

ASM_SOURCES := $(CMSIS_DEVICE_DIR)/Source/Templates/gcc/startup_stm32l051xx.s

OBJECTS := $(patsubst %.c,$(BUILD_DIR)/%.o,$(C_SOURCES)) \
           $(patsubst %.s,$(BUILD_DIR)/%.o,$(ASM_SOURCES))

# =============================================================================
# Flags
# =============================================================================
MCU_FLAGS := -mcpu=cortex-m0plus -mthumb -mfloat-abi=soft

DEFINES := -DSTM32L051xx \
           -DUSER_VECT_TAB_ADDRESS

INCLUDES := -I$(SRC_DIR) \
            -I$(CMSIS_CORE_INC) \
            -I$(CMSIS_DEVICE_INC)

CFLAGS := $(MCU_FLAGS) $(DEFINES) $(INCLUDES) \
          -std=c11 -Os -g3 -Wall -Wextra -Wpedantic \
          -ffunction-sections -fdata-sections \
          -fno-common -MMD -MP

ASFLAGS := $(MCU_FLAGS) $(DEFINES) -I$(CMSIS_DEVICE_INC)

LDFLAGS := $(MCU_FLAGS) \
           -Tfirmware.ld \
           -nostartfiles \
           --specs=nano.specs \
           -Wl,--gc-sections \
           -Wl,--build-id=none \
           -Wl,-Map=$(BUILD_DIR)/firmware.map \
           -Wl,--print-memory-usage

# =============================================================================
# Targets
# =============================================================================
.PHONY: all diag clean size flash

all: $(TARGET).bin

diag:
	$(MAKE) TARGET=bin/mag662-diag BUILD_DIR=obj-diag MAIN=$(SRC_DIR)/diag_main.c all

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@
	@$(SIZE) $<

$(TARGET).elf: $(OBJECTS) firmware.ld
	@mkdir -p $(dir $@)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@

$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: %.s
	@mkdir -p $(dir $@)
	$(CC) $(ASFLAGS) -c $< -o $@

size: $(TARGET).elf
	$(SIZE) $<

# =============================================================================
# Flashing (via ESP32-C3 USB-UART bridge, STM32 UART bootloader 8E1)
# =============================================================================
PORT ?= /dev/ttyACM0
BAUD ?= 115200

flash: $(TARGET).bin
	stm32flash -b $(BAUD) -w $(TARGET).bin -v -g 0x08000000 $(PORT)

clean:
	rm -rf $(BUILD_DIR) obj-diag bin

-include $(OBJECTS:.o=.d)
