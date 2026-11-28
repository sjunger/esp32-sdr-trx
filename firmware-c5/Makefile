# ESP32-C5 IQ source firmware, built as a RAM image for the ROM loader.
#
# Requires ESP-IDF v5.5 (for its headers, ROM linker scripts and a few clock
# sources) and its riscv32-esp-elf toolchain. After `. $IDF_PATH/export.sh`,
# a plain `make` builds build/iq-source.bin.

IDF_PATH ?= $(error IDF_PATH is not set; source ESP-IDF v5.5's export.sh)
CROSS ?= riscv32-esp-elf-
ESPTOOL ?= esptool.py
# CPU_MHZ=160 builds a 160 MHz image into build-160 (default 240 MHz, build/).
CPU_MHZ ?= 240
# TX=1 adds the experimental transmitter (protocol/transmit.h) in build-tx/, as in firmware/.
TX ?= 0
ifeq ($(TX),1)
BUILD ?= build-tx
TX_FLAGS := -DESPDR_TX=1
else ifeq ($(CPU_MHZ),240)
BUILD ?= build
else
BUILD ?= build-$(CPU_MHZ)
endif

CC := $(CROSS)gcc
NM := $(CROSS)nm
OBJDUMP := $(CROSS)objdump
IDF := $(IDF_PATH)/components
# Shared with the ESP32-S3 firmware.
PROTOCOL := ../firmware/protocol
SHARED_SRC := ../firmware/src

ARCH_FLAGS := -march=rv32imac_zicsr_zifencei -mabi=ilp32

APP_INCLUDE_DIRS := \
	soc/esp32c5/include soc/esp32c5/register soc/include esp_common/include \
	hal/esp32c5/include hal/include hal/platform_port/include \
	esp_rom/include esp_rom/esp32c5/include esp_rom/esp32c5/include/esp32c5 esp_rom/esp32c5 \
	esp_hw_support/include esp_hw_support/port/esp32c5/include esp_hw_support/port/esp32c5/private_include \
	riscv/include esp_system/include esp_libc/include log/include \
	esp_phy/include esp_phy/esp32c5/include
SDK_INCLUDE_DIRS := \
	esp_hw_support/include esp_hw_support/include/soc esp_hw_support/include/soc/esp32c5 \
	esp_hw_support/dma/include esp_hw_support/ldo/include esp_hw_support/debug_probe/include \
	esp_hw_support/mspi_timing_tuning/include \
	esp_hw_support/power_supply/include esp_hw_support/port/include \
	esp_hw_support/include/esp_private esp_hw_support/port/esp32c5 \
	esp_hw_support/port/esp32c5/include esp_hw_support/port/esp32c5/private_include \
	log/include esp_rom/include esp_rom/esp32c5/include esp_rom/esp32c5/include/esp32c5 \
	esp_rom/esp32c5 esp_common/include newlib/platform_include esp_libc/platform_include \
	riscv/include soc/include soc/esp32c5 soc/esp32c5/include soc/esp32c5/register \
	efuse/include efuse/esp32c5/include spi_flash/include \
	hal/platform_port/include hal/esp32c5/include hal/include \
	bootloader_support/include bootloader_support/private_include esp_security/include \
	esp_system/include esp_pm/include esp_phy/include esp_phy/esp32c5/include
# firmware-c5/src comes first: its board.h and platform.h take the place of the
# S3's for the shared sources; their other headers come from firmware/src.
APP_INCLUDES := -I. -Isrc -I$(SHARED_SRC) -I$(PROTOCOL) $(addprefix -I$(IDF)/,$(APP_INCLUDE_DIRS))
SDK_INCLUDES := -I. $(addprefix -I$(IDF)/,$(SDK_INCLUDE_DIRS))

COMMON_FLAGS := -g $(ARCH_FLAGS) -ffunction-sections -fdata-sections
APP_CFLAGS := $(COMMON_FLAGS) -O3 -std=gnu11 -ffreestanding -fno-builtin \
	-fno-tree-loop-distribute-patterns -Wall -Wextra -Werror \
	-DESPDR_C5=1 -DESPDR_NARROWBAND=1 -DCPU_MHZ=$(CPU_MHZ) $(TX_FLAGS) $(EXTRA_CFLAGS) $(APP_INCLUDES)
# ESP-IDF sources, compiled as ESP-IDF compiles them for its bootloader.
SDK_CFLAGS := $(COMMON_FLAGS) -Os -std=gnu17 -freorder-blocks -fstrict-volatile-bitfields \
	-fno-builtin-memcpy -fno-builtin-memset -fno-builtin-bzero \
	-fno-jump-tables -fno-tree-switch-conversion -fno-stack-protector \
	-DBOOTLOADER_BUILD=1 -DESP_PLATFORM -DNON_OS_BUILD=1 -D_GNU_SOURCE \
	-DSOC_MMU_PAGE_SIZE=CONFIG_MMU_PAGE_SIZE -DSOC_XTAL_FREQ_MHZ=CONFIG_XTAL_FREQ \
	-Wno-unused-parameter $(SDK_INCLUDES)
ASFLAGS := -g $(ARCH_FLAGS) -Isrc

# C5-specific: start, platform, radio and capture.
APP_SOURCES := platform.c radio.c capture.c dsp_c5.c
# The ESP32-S3 firmware's own sources (main.c and stream.c with ESPDR_C5 switches). Its
# decimator dsp.c is replaced by dsp_c5.c: the C5's ring has 4-bit samples at 40 MS/s.
SHARED_SOURCES := main.c stream.c libc.c
SDK_SOURCES := \
	$(IDF)/esp_hw_support/port/esp32c5/rtc_clk.c \
	$(IDF)/esp_rom/patches/esp_rom_hp_regi2c_esp32c5.c \
	$(IDF)/hal/efuse_hal.c \
	$(IDF)/hal/esp32c5/efuse_hal.c \
	$(IDF)/esp_phy/esp32c5/phy_init_data.c \
	$(IDF)/esp_hw_support/port/esp32c5/pmu_pvt.c \
	$(IDF)/hal/esp32c5/modem_clock_hal.c \
	$(IDF)/esp_hw_support/port/esp32c5/pmu_init.c \
	$(IDF)/esp_hw_support/port/esp32c5/pmu_param.c \
	$(IDF)/esp_hw_support/port/esp32c5/ocode_init.c \
	$(IDF)/hal/esp32c5/pmu_hal.c \
	$(IDF)/esp_hw_support/port/esp32c5/rtc_time.c \
	$(IDF)/hal/lp_timer_hal.c

OBJECTS := \
	$(addprefix $(BUILD)/,$(APP_SOURCES:.c=.o)) \
	$(addprefix $(BUILD)/shared/,$(SHARED_SOURCES:.c=.o)) \
	$(BUILD)/sdk/rtc_clk.o $(BUILD)/sdk/esp_rom_hp_regi2c_esp32c5.o $(BUILD)/sdk/efuse_hal.o $(BUILD)/sdk/efuse_hal_esp32c5.o $(BUILD)/sdk/phy_init_data.o $(BUILD)/sdk/pmu_pvt.o $(BUILD)/sdk/modem_clock_hal.o $(BUILD)/sdk/pmu_init.o $(BUILD)/sdk/pmu_param.o $(BUILD)/sdk/ocode_init.o $(BUILD)/sdk/pmu_hal.o $(BUILD)/sdk/rtc_time.o $(BUILD)/sdk/lp_timer_hal.o \
	$(BUILD)/startup.o

ROM_LD := $(IDF)/esp_rom/esp32c5/ld
# The ECO3 ROM (chip revision v1.2 and later) moved many functions; its script
# comes last and overrides those addresses, as ESP-IDF does for REV_MIN >= 1.2.
# Images built this way need a v1.2 chip or later.
# The ROM's soft-float and integer helpers (rom.libgcc.ld) are not used: the
# PHY library's float arithmetic trapped inside them (illegal instruction in
# the ROM's float code); the toolchain's libgcc is linked into the image instead.
LINKER_SCRIPTS := -T memory.ld -T $(ROM_LD)/esp32c5.rom.ld -T $(BUILD)/rom-libc.ld \
	-T $(ROM_LD)/esp32c5.rom.api.ld \
	-T $(ROM_LD)/esp32c5.rom.phy.ld -T $(ROM_LD)/esp32c5.rom.version.ld \
	-T $(ROM_LD)/esp32c5.rom.eco3.ld \
	-T $(IDF)/soc/esp32c5/ld/esp32c5.peripherals.ld
LIBRARIES := $(IDF)/esp_phy/lib/esp32c5/libphy.a $(IDF)/esp_phy/lib/esp32c5/librftest.a -lgcc

.PHONY: all clean images
.DEFAULT_GOAL := all
all: $(BUILD)/iq-source.bin

$(BUILD)/%.o: src/%.c $(wildcard src/*.h) $(wildcard $(PROTOCOL)/*.h) sdkconfig.h | $(BUILD)
	$(CC) $(APP_CFLAGS) -c $< -o $@

# The shared sources are copied next to their objects before compiling: a
# quoted #include looks in the source file's own folder first, which would
# find the S3's board.h and platform.h instead of the C5's.
$(BUILD)/shared/%.c: $(SHARED_SRC)/%.c | $(BUILD)/shared
	cp $< $@

$(BUILD)/shared/%.o: $(BUILD)/shared/%.c $(wildcard src/*.h) $(wildcard $(SHARED_SRC)/*.h) $(wildcard $(PROTOCOL)/*.h) sdkconfig.h
	$(CC) $(APP_CFLAGS) -c $< -o $@

$(BUILD)/sdk/efuse_hal.o: $(IDF)/hal/efuse_hal.c sdkconfig.h | $(BUILD)/sdk
	$(CC) $(SDK_CFLAGS) -c $< -o $@

$(BUILD)/sdk/efuse_hal_esp32c5.o: $(IDF)/hal/esp32c5/efuse_hal.c sdkconfig.h | $(BUILD)/sdk
	$(CC) $(SDK_CFLAGS) -c $< -o $@

$(BUILD)/sdk/%.o: sdkconfig.h | $(BUILD)/sdk
	$(CC) $(SDK_CFLAGS) -c $(filter %/$*.c,$(SDK_SOURCES)) -o $@

$(BUILD)/startup.o: src/startup.S | $(BUILD)
	$(CC) $(ASFLAGS) -c $< -o $@

# The ROM's memcpy/memset/memmove are dropped so libc.c's versions are linked
# instead, as in the ESP32-S3 firmware (the capture will overwrite ROM data).
$(BUILD)/rom-libc.ld: $(ROM_LD)/esp32c5.rom.libc.ld | $(BUILD)
	sed -E '/^(memcpy|memset|memmove) = /d' $< > $@.tmp && mv $@.tmp $@

$(BUILD)/iq-source.elf: $(OBJECTS) $(BUILD)/rom-libc.ld memory.ld
	$(CC) $(ARCH_FLAGS) -nostdlib -Wl,--gc-sections -Wl,--orphan-handling=warn -Wl,--fatal-warnings \
		-Wl,-Map,$(BUILD)/iq-source.map $(LINKER_SCRIPTS) $(OBJECTS) \
		-Wl,--start-group $(LIBRARIES) -Wl,--end-group -o $@
	$(NM) -n $@ > $(BUILD)/iq-source.sym
	@# ROM linker scripts silently override same-named functions; every
	@# symbol this firmware defines must resolve inside the image.
	@for symbol in $$($(NM) -g --defined-only $(filter $(BUILD)/%.o,$(OBJECTS)) | awk 'NF == 3 {print $$3}'); do \
		address=$$(awk -v s="$$symbol" '$$3 == s {print $$1}' $(BUILD)/iq-source.sym); \
		case $$address in 4000*) echo "error: $$symbol resolves to ROM at 0x$$address" >&2; exit 1;; esac; \
	done
	$(OBJDUMP) -d $@ > $(BUILD)/iq-source.lst

$(BUILD)/iq-source.bin: $(BUILD)/iq-source.elf
	$(ESPTOOL) --chip esp32c5 elf2image $< -o $@

$(BUILD) $(BUILD)/sdk $(BUILD)/shared:
	mkdir -p $@

clean:
	rm -rf $(BUILD)

# Both images: the receiver (build) and the one with the transmitter (build-tx).
images:
	$(MAKE) TX=0
	$(MAKE) TX=1
