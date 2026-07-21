# ==============================================================================
# STM32 UWB Ranging Firmware - Makefile
# STM32F103CBT6 (Cortex-M3, 72MHz, 128KB Flash, 20KB SRAM)
#
# Usage:
#   make TAG=y                   Build tag firmware (real driver)
#   make ANCHOR=y                Build anchor firmware (real driver)
#   make TAG=y UWB_STUB_MODE=1   Build tag firmware (stub, no RF)
#   make ANCHOR=y UWB_STUB_MODE=1 Build anchor firmware (stub, no RF)
#   make clean                   Remove all build artifacts
#   make test                    Run host-based protocol tests
#
# Shell: requires Git Bash or MSYS2 (uses mkdir -p / rm -rf).
# ==============================================================================

# --- Validate configuration ------------------------------------------------
ifdef TAG
ifdef ANCHOR
    $(error Cannot set both TAG=y and ANCHOR=y)
endif
endif

ifeq ($(TAG), y)
    BUILD_MODE = TAG
    MODE_DEF   = -DTAG_MODE
else ifeq ($(ANCHOR), y)
    BUILD_MODE = ANCHOR
    MODE_DEF   = -DANCHOR_MODE
else ifneq ($(filter clean test info,$(MAKECMDGOALS)),)
    # clean / test / info targets do not require TAG or ANCHOR
else
    $(error Must specify TAG=y or ANCHOR=y)
endif

# --- Stub mode -------------------------------------------------------------
ifeq ($(UWB_STUB_MODE), 1)
    STUB_SUFFIX = _stub
    STUB_DEF    = -DUWB_STUB_MODE
else
    STUB_SUFFIX =
    STUB_DEF    =
endif

# --- Per-mode build directory ----------------------------------------------
ifdef BUILD_MODE
    BUILD_DIR  = build/$(BUILD_MODE)$(STUB_SUFFIX)
    TARGET_ELF = $(BUILD_DIR)/uwb_$(BUILD_MODE)$(STUB_SUFFIX).elf
    TARGET_BIN = $(BUILD_DIR)/uwb_$(BUILD_MODE)$(STUB_SUFFIX).bin
    TARGET_HEX = $(BUILD_DIR)/uwb_$(BUILD_MODE)$(STUB_SUFFIX).hex
endif

# --- Toolchain -------------------------------------------------------------
CC       = arm-none-eabi-gcc
AS       = arm-none-eabi-gcc -x assembler-with-cpp
LD       = arm-none-eabi-gcc
OBJCOPY  = arm-none-eabi-objcopy
OBJDUMP  = arm-none-eabi-objdump
SIZE     = arm-none-eabi-size
GDB      = arm-none-eabi-gdb

# --- CPU / FPU flags -------------------------------------------------------
CPUFLAGS  = -mcpu=cortex-m3 -mthumb
FPUFLAGS  = -mfloat-abi=soft

# --- C flags ---------------------------------------------------------------
C_DEFS  = -DSTM32F103xB
C_DEFS += -DUSE_HAL_DRIVER
C_DEFS += -DUSE_DRV_DW3000
C_DEFS += $(MODE_DEF)
C_DEFS += $(STUB_DEF)

C_INCLUDES  = -ICore/Inc
C_INCLUDES += -IApplication
C_INCLUDES += -IApplication/Positioning
C_INCLUDES += -Itag
C_INCLUDES += -Ianchor
C_INCLUDES += -Ishared
C_INCLUDES += -IDrivers/UWB
C_INCLUDES += -IDrivers/UWB/dw3000_driver
C_INCLUDES += -IDrivers/STM32F1xx_HAL_Driver/Inc
C_INCLUDES += -IDrivers/CMSIS/Device/ST/STM32F1xx/Include
C_INCLUDES += -IDrivers/CMSIS/Include

CFLAGS   = $(CPUFLAGS) $(FPUFLAGS) $(C_DEFS) $(C_INCLUDES)
CFLAGS  += -Wall -Wextra -Og -g3
CFLAGS  += -ffunction-sections -fdata-sections
CFLAGS  += -fno-common -fmessage-length=0
CFLAGS  += -std=gnu11
CFLAGS  += -Wconversion -Wshadow -Wundef -Wcast-align
CFLAGS  += -Wstrict-prototypes -Wmissing-prototypes
CFLAGS  += -MMD -MP -MF $(@:.o=.d)

# --- Assembler flags -------------------------------------------------------
ASFLAGS  = $(CPUFLAGS) $(FPUFLAGS)
ASFLAGS += -Wa,--warn

# --- Linker flags ----------------------------------------------------------
LDSCRIPT  = STM32F103CBTx_FLASH.ld
LDFLAGS   = $(CPUFLAGS) $(FPUFLAGS)
LDFLAGS  += -T$(LDSCRIPT)
LDFLAGS  += -specs=nano.specs -specs=nosys.specs
LDFLAGS  += -Wl,--gc-sections
# --no-warn-exidx removed — not supported by all ARM toolchain versions
LDFLAGS  += -Wl,-Map=$(subst .elf,.map,$(TARGET_ELF))
LDFLAGS  += -Wl,--print-memory-usage
LDFLAGS  += -Wl,--start-group -lc -lm -Wl,--end-group

# --- Source files ----------------------------------------------------------

# Core sources
CORE_SRC  = Core/Src/main.c
CORE_SRC += Core/Src/stm32f1xx_hal_msp.c
CORE_SRC += Core/Src/stm32f1xx_it.c
CORE_SRC += Core/Src/syscalls.c
CORE_SRC += Core/Src/sysmem.c
CORE_SRC += Core/Src/system_stm32f1xx.c

# HAL library sources
HAL_SRC   = Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_cortex.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_dma.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_exti.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash_ex.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio_ex.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_i2c.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_pwr.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc_ex.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_spi.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim_ex.c
HAL_SRC  += Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_uart.c

# Optional HAL extension sources
HAL_SRC += $(wildcard Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_spi_ex.c)
HAL_SRC += $(wildcard Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_i2c_ex.c)

# Application sources
APP_SRC  = Application/led_manager.c
APP_SRC += Application/config_store.c

# UWB driver sources — real Qorvo DW3000 SDK files
UWB_REAL_SRC  = Drivers/UWB/dw3000_driver/deca_interface.c
UWB_REAL_SRC += Drivers/UWB/dw3000_driver/deca_rsl.c
UWB_REAL_SRC += Drivers/UWB/dw3000_driver/deca_compat.c
UWB_REAL_SRC += Drivers/UWB/dw3000_driver/dw3000_device.c
UWB_REAL_SRC += Drivers/UWB/dw3000_driver/qmath.c
UWB_REAL_SRC += Drivers/UWB/dw3000_driver/deca_platform.c

# UWB stub driver (only linked in stub mode)
UWB_STUB_SRC  = Drivers/UWB/dw3000_driver/deca_stub.c

# UWB platform sources (always linked)
UWB_PORT_SRC  = Drivers/UWB/dw3000_port.c
UWB_PORT_SRC += Drivers/UWB/deca_port.c
UWB_PORT_SRC += Drivers/UWB/uwb_radio.c
UWB_PORT_SRC += Drivers/UWB/uwb_twr.c

# --- Driver selection (stub vs real) ---------------------------------------
ifeq ($(UWB_STUB_MODE), 1)
    ifneq ($(UWB_REAL_SRC),)
        $(warning UWB_STUB_MODE=1 but real Qorvo driver files found. Stub will be used but real files are also present.)
    endif
    UWB_SRC  = $(UWB_STUB_SRC) $(UWB_PORT_SRC)
else
    UWB_SRC  = $(UWB_REAL_SRC) $(UWB_PORT_SRC)
endif

# Role-specific sources
ifeq ($(BUILD_MODE), TAG)
    ROLE_SRC   = tag/tag_main.c
    ROLE_SRC  += Application/Positioning/positioning.c
    ROLE_SRC  += Application/Positioning/uwb_ekf.c
    ROLE_SRC  += Application/Positioning/uwb_nmea.c
    ROLE_SRC  += Application/Positioning/nmea_uart.c
else
    ROLE_SRC  = anchor/anchor_main.c
endif

# Startup
STARTUP_SRC = Core/Src/startup_stm32f103c8tx.s

# --- Collect all sources ---------------------------------------------------
C_SOURCES  = $(CORE_SRC) $(HAL_SRC) $(APP_SRC) $(UWB_SRC) $(ROLE_SRC)
ASM_SOURCES = $(STARTUP_SRC)

# --- Generate object list --------------------------------------------------
OBJECTS    = $(addprefix $(BUILD_DIR)/, $(C_SOURCES:.c=.o))
OBJECTS   += $(addprefix $(BUILD_DIR)/, $(ASM_SOURCES:.s=.o))

# vpath for finding sources across multiple directories
vpath %.c $(sort $(dir $(C_SOURCES)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

# --- Build targets ---------------------------------------------------------

.PHONY: all clean flash debug info test check-stub

all: check-stub $(BUILD_DIR) $(TARGET_ELF) $(TARGET_BIN) $(TARGET_HEX)
	@echo "=============================================="
	@echo " BUILD COMPLETE: $(BUILD_MODE) mode"
	@echo " ELF:  $(TARGET_ELF)"
	@echo " BIN:  $(TARGET_BIN)"
	@echo " HEX:  $(TARGET_HEX)"
	@echo "=============================================="
	$(SIZE) $(TARGET_ELF)

# --- Stub mode check -------------------------------------------------------
check-stub:
ifeq ($(UWB_STUB_MODE), 1)
	@echo "=============================================="
	@echo " RADIO DRIVER: STUB / NO RF                   "
	@echo "=============================================="
else
ifneq ($(wildcard Drivers/UWB/dw3000_driver/dw3000_device.c),)
	@echo "=============================================="
	@echo " RADIO DRIVER: Qorvo DW3000 (real)            "
	@echo "=============================================="
else
	$(error Real Qorvo DW3000 driver not found. \
	        Expected: Drivers/UWB/dw3000_driver/dw3000_device.c \
	        etc. from the integrated Qorvo v08.02.02 driver. \
	        To build without real RF, use: UWB_STUB_MODE=1)
endif
endif

$(BUILD_DIR):
	@mkdir -p $(BUILD_DIR)

# --- ELF linking -----------------------------------------------------------
$(TARGET_ELF): $(OBJECTS)
	@echo "Linking $(TARGET_ELF)..."
	$(LD) -o $@ $(OBJECTS) $(LDFLAGS) -lm

# --- C compilation ---------------------------------------------------------
$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	@echo "CC  $(notdir $<)"
	$(CC) -c $(CFLAGS) -o $@ $<

# --- Assembly compilation --------------------------------------------------
$(BUILD_DIR)/%.o: %.s
	@mkdir -p $(dir $@)
	@echo "AS  $(notdir $<)"
	$(AS) -c $(ASFLAGS) -o $@ $<

# --- Binary targets --------------------------------------------------------
$(TARGET_BIN): $(TARGET_ELF)
	$(OBJCOPY) -O binary $< $@

$(TARGET_HEX): $(TARGET_ELF)
	$(OBJCOPY) -O ihex $< $@

# --- Flash -----------------------------------------------------------------
flash: $(TARGET_BIN)
	@echo "Flashing $(TARGET_BIN)..."
	st-flash --reset write $(TARGET_BIN) 0x08000000

# --- GDB debug -------------------------------------------------------------
debug: $(TARGET_ELF)
	$(GDB) -ex "target extended-remote :4242" -ex "file $(TARGET_ELF)" -ex "load"

# --- Info ------------------------------------------------------------------
info:
	@echo "Build mode:     $(BUILD_MODE)"
	@echo "Stub mode:      $(if $(UWB_STUB_MODE),YES,NO)"
	@echo "Target ELF:     $(TARGET_ELF)"
	@echo "Build dir:      $(BUILD_DIR)"
	@echo "Object count:   $(words $(OBJECTS))"

# --- Clean -----------------------------------------------------------------
clean:
	@echo "Cleaning build artifacts..."
	rm -rf build/

# --- Host tests ------------------------------------------------------------

# --- Host test compilation flags
HOST_CFLAGS := -Wall -Wextra -Wconversion -std=c11
HOST_CFLAGS += -Itests/stubs -Ishared -IDrivers/UWB -IDrivers/UWB/dw3000_driver
HOST_LIBS   := -lm

# Protocol test (no role macros)
build/test_protocol.o: tests/test_protocol.c
	@mkdir -p build
	gcc $(HOST_CFLAGS) -MMD -MP -MF $@.d -c -o $@ $<

build/uwb_stubs.o: tests/stubs/uwb_stubs.c
	gcc $(HOST_CFLAGS) -MMD -MP -MF $@.d -c -o $@ $<

build/uwb_twr_test.o: Drivers/UWB/uwb_twr.c
	gcc $(HOST_CFLAGS) -MMD -MP -MF $@.d -c -o $@ $<

build/test_protocol: build/test_protocol.o build/uwb_stubs.o build/uwb_twr_test.o
	@mkdir -p build
	gcc -o $@ $^ $(HOST_LIBS)

# TAG radio callback test
build/test_radio_tag_cb.o: tests/test_radio_callbacks.c
	@mkdir -p build
	gcc $(HOST_CFLAGS) -DTAG_MODE -DUWB_HOST_TEST -MMD -MP -MF $@.d -c -o $@ $<

build/uwb_radio_tag.o: Drivers/UWB/uwb_radio.c
	gcc $(HOST_CFLAGS) -DTAG_MODE -DUWB_HOST_TEST -MMD -MP -MF $@.d -c -o $@ $<

build/test_radio_tag: build/test_radio_tag_cb.o build/uwb_stubs.o build/uwb_twr_test.o build/uwb_radio_tag.o
	@mkdir -p build
	gcc -o $@ $^ $(HOST_LIBS)

# Anchor radio callback test
build/test_radio_anchor_cb.o: tests/test_radio_callbacks.c
	@mkdir -p build
	gcc $(HOST_CFLAGS) -DANCHOR_MODE -DUWB_HOST_TEST -MMD -MP -MF $@.d -c -o $@ $<

build/uwb_radio_anchor.o: Drivers/UWB/uwb_radio.c
	gcc $(HOST_CFLAGS) -DANCHOR_MODE -DUWB_HOST_TEST -MMD -MP -MF $@.d -c -o $@ $<

build/test_radio_anchor: build/test_radio_anchor_cb.o build/uwb_stubs.o build/uwb_twr_test.o build/uwb_radio_anchor.o
	@mkdir -p build
	gcc -o $@ $^ $(HOST_LIBS)

test: build/test_protocol build/test_radio_tag build/test_radio_anchor
	@echo "=== Protocol tests ==="
	build/test_protocol || exit 1
	@echo "=== TAG radio callback tests ==="
	build/test_radio_tag || exit 1
	@echo "=== Anchor radio callback tests ==="
	build/test_radio_anchor || exit 1
	@echo "=== Host tests complete ==="

# --- Host test auto-dependency files -----
-include $(wildcard build/*.o.d)
