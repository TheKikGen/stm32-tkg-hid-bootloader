TARGET = tkg_hid_bootloader_f4
DEVICE ?= STM32F401xC
LINKER_SCRIPT ?= STM32F401.ld

C_SRCS = Src/main.c Src/usb.c Src/hid.c Src/flash.c CMSIS/Device/ST/STM32F4xx/Source/Templates/system_stm32f4xx.c

V ?= 0
ifeq ($(V),0)
Q       := @
NULL    := 2>/dev/null
endif

INCLUDE_DIRS += -I Inc
INCLUDE_DIRS += -I CMSIS/Device/ST/STM32F4xx/Include
INCLUDE_DIRS += -I CMSIS/Include

SRCS += $(C_SRCS)
vpath %.c $(sort $(dir $(C_SRCS)))
BUILD_DIR = build
BIN_DIR = bootloader_only_binaries

OBJS = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SRCS:.c=.o)))

CFLAGS += -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -Wall -Os
CFLAGS += -std=gnu99 -fno-common -static
CFLAGS += -ffunction-sections -fdata-sections
CFLAGS += -Wextra -Wundef -Wshadow -Wno-unused-parameter -Wno-unused-variable -Wimplicit-function-declaration
CFLAGS += -Wredundant-decls -Wstrict-prototypes -Wmissing-prototypes
CFLAGS += $(INCLUDE_DIRS)
CFLAGS += -D$(DEVICE)
CFLAGS += -nostdlib
CFLAGS += $(TARGETFLAGS)

LDFLAGS += -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref
LDFLAGS += -Wl,--gc-sections
LDFLAGS += -Wl,--print-memory-usage
LDFLAGS += -nostdlib
LDFLAGS += -T$(LINKER_SCRIPT)

PREFIX  ?= arm-none-eabi-
CC = $(PREFIX)gcc
LD = $(PREFIX)ld
OBJCOPY = $(PREFIX)objcopy
SIZE = $(PREFIX)size

ECHO = @echo
MKDIR = mkdir -p
RM = rm -f

.PHONY: all clean info size blackpill-f401 blackpill-f411 discovery-f407 generic-pa1

all: blackpill-f401

blackpill-f401: TARGETFLAGS = -DSTM32F401xC -DTARGET_GENERIC_PC13 -DHSE_VALUE=25000000
blackpill-f401: clean $(BUILD_DIR)/$(TARGET).bin
	@mkdir -p $(BIN_DIR)
	cp $(BUILD_DIR)/$(TARGET).bin $(BIN_DIR)/tkg_hid_blackpill_f401.bin
	$(SIZE) $(BUILD_DIR)/$(TARGET).elf

blackpill-f411: DEVICE = STM32F411xE
blackpill-f411: TARGETFLAGS = -DSTM32F411xE -DTARGET_GENERIC_PC13 -DHSE_VALUE=25000000
blackpill-f411: clean $(BUILD_DIR)/$(TARGET).bin
	@mkdir -p $(BIN_DIR)
	cp $(BUILD_DIR)/$(TARGET).bin $(BIN_DIR)/tkg_hid_blackpill_f411.bin
	$(SIZE) $(BUILD_DIR)/$(TARGET).elf

discovery-f407: DEVICE = STM32F407xx
discovery-f407: TARGETFLAGS = -DSTM32F407xx -DTARGET_DISCOVERY_F407 -DHSE_VALUE=8000000
discovery-f407: clean $(BUILD_DIR)/$(TARGET).bin
	@mkdir -p $(BIN_DIR)
	cp $(BUILD_DIR)/$(TARGET).bin $(BIN_DIR)/tkg_hid_discovery_f407.bin
	$(SIZE) $(BUILD_DIR)/$(TARGET).elf

generic-pa1: TARGETFLAGS = -DSTM32F401xC -DTARGET_GENERIC_PA1 -DHSE_VALUE=25000000
generic-pa1: clean $(BUILD_DIR)/$(TARGET).bin
	@mkdir -p $(BIN_DIR)
	cp $(BUILD_DIR)/$(TARGET).bin $(BIN_DIR)/tkg_hid_generic_f4_pa1.bin
	$(SIZE) $(BUILD_DIR)/$(TARGET).elf

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(Q)$(OBJCOPY) -O binary $< $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJS)
	$(ECHO) "LD      $@"
	$(Q)$(CC) $(OBJS) $(LDFLAGS) -o $@

$(BUILD_DIR)/%.o: %.c
	@$(MKDIR) $(BUILD_DIR)
	$(ECHO) "CC      $<"
	$(Q)$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f -r $(BUILD_DIR)
