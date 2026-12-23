TARGET = tkg_btl_updater
DEVICE = STM32F10X_MD

# Updater lives in user flash, after the 4 KB bootloader (0x08001000)

# Bootloader image embedded in the updater.
# Target name matches F1/bootloader_only_binaries/tkg_hid_<target>.bin
BTL_TARGET ?= generic_pc13
BTL_BIN    ?= ../F1/bootloader_only_binaries/tkg_hid_$(BTL_TARGET).bin

C_SRCS = Src/main.c
F1_CMSIS = ../F1/CMSIS
F1_SYSTEM = $(F1_CMSIS)/Device/ST/STM32F10x/Source/Templates/system_stm32f10x.c

V ?= 0
ifeq ($(V),0)
Q	:= @
endif

INCLUDE_DIRS += -I Inc
INCLUDE_DIRS += -I $(F1_CMSIS)/Device/ST/STM32F10x/Include
INCLUDE_DIRS += -I $(F1_CMSIS)/Include

BUILD_DIR = build
BIN_DIR = updater_binaries
LINKER_SCRIPT = STM32F103C8T6_updater.ld

OBJS = $(BUILD_DIR)/main.o $(BUILD_DIR)/system_stm32f10x.o

CFLAGS += -mcpu=cortex-m3 -mthumb -Wall -Os
CFLAGS += -std=gnu99 -fno-common -static
CFLAGS += -Wextra -Wundef -Wshadow -Wno-unused-variable -Wimplicit-function-declaration
CFLAGS += -Wredundant-decls -Wstrict-prototypes -Wmissing-prototypes
CFLAGS += $(INCLUDE_DIRS)
CFLAGS += -D$(DEVICE)
CFLAGS += -nostdlib
CFLAGS += $(TARGETFLAGS)
CFLAGS += -I $(BUILD_DIR)

LDFLAGS += -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref
LDFLAGS += -Wl,--gc-sections
LDFLAGS += -Wl,--print-memory-usage
LDFLAGS += -Wl,--no-wchar-size-warning
LDFLAGS += -nostdlib
LDFLAGS += -T$(LINKER_SCRIPT)

PREFIX ?= arm-none-eabi-
CC = $(PREFIX)gcc
OBJCOPY = $(PREFIX)objcopy
SIZE = $(PREFIX)size

ECHO = @echo

.PHONY: all clean size

all: $(BIN_DIR)/$(TARGET).bin

# Stamp file: re-generate the payload whenever BTL_TARGET/BTL_BIN changes.
STAMP = $(BUILD_DIR)/payload_target.txt

$(STAMP): FORCE
	@mkdir -p $(BUILD_DIR)
	@echo "$(BTL_BIN)" > $@.tmp
	@if ! cmp -s $@.tmp $@ 2>/dev/null; then \
	    mv $@.tmp $@; \
	else \
	    rm -f $@.tmp; \
	fi

.PHONY: FORCE
FORCE:

$(BUILD_DIR)/tkg_bootloader_payload.inc: $(STAMP) $(BTL_BIN)
	@mkdir -p $(BUILD_DIR)
	@python3 -c "d=open('$(BTL_BIN)','rb').read(); print(','.join('0x%02X'%b for b in d))" > $@

$(BIN_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf | $(BIN_DIR)
	$(OBJCOPY) -O binary $< $@
	$(ECHO) "UPDATER $(BIN_DIR)/$(TARGET).bin (bootloader $(BTL_TARGET))"

$(BIN_DIR):
	mkdir -p $(BIN_DIR)

$(BUILD_DIR)/$(TARGET).elf: $(OBJS)
	$(CC) $(LDFLAGS) $(CFLAGS) $(OBJS) -o $@

$(BUILD_DIR)/main.o: Src/main.c Inc/config.h Inc/updater.h Makefile $(LINKER_SCRIPT) $(BUILD_DIR)/tkg_bootloader_payload.inc
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/system_stm32f10x.o: $(F1_SYSTEM)
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

size: $(BIN_DIR)/$(TARGET).bin
	$(SIZE) $(BUILD_DIR)/$(TARGET).elf

clean:
	rm -f -r $(BUILD_DIR)
	rm -f -r $(BIN_DIR)
