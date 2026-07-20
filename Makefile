# ==============================================================================
# STM32 UWB Ranging Firmware - Makefile
# STM32F103CBT6 (Cortex-M3, 72MHz, 128KB Flash, 20KB SRAM)
#
# Usage:
#   make TAG=y           Build tag firmware
#   make ANCHOR=y        Build anchor firmware
#   make clean           Remove build artifacts
#   make flash           Flash via stlink (requires st-flash)
# ==============================================================================

# --- Validate configuration ------------------------------------------------
ifeq ($(TAG), y)
    BUILD_MODE = TAG
    MODE_DEF   = -DTAG_MODE
    TARGET_ELF = build/uwb_tag.elf
    TARGET_BIN = build/uwb_tag.bin
    TARGET_HEX = build/uwb_tag.hex
else ifeq ($(ANCHOR), y)
    BUILD_MODE = ANCHOR
    MODE_DEF   = -DANCHOR_MODE
    TARGET_ELF = build/uwb_anchor.elf
    TARGET_BIN = build/uwb_anchor.bin
    TARGET_HEX = build/uwb_anchor.hex
else ifneq ($(MAKECMDGOALS), clean)
    $(error Must specify TAG=y or ANCHOR=y (or use 'make clean'))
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
C_DEFS += $(MODE_DEF)

C_INCLUDES  = -ICore/Inc
C_INCLUDES += -IApplication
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

# Uncomment to build with stub Qorvo driver (no real RF):
# C_DEFS += -DUWB_STUB_MODE

# --- Assembler flags -------------------------------------------------------
ASFLAGS  = $(CPUFLAGS) $(FPUFLAGS)
ASFLAGS += -Wa,--warn

# --- Linker flags ----------------------------------------------------------
LDSCRIPT  = STM32F103CBTx_FLASH.ld
LDFLAGS   = $(CPUFLAGS) $(FPUFLAGS)
LDFLAGS  += -T$(LDSCRIPT)
LDFLAGS  += -specs=nano.specs -specs=nosys.specs
LDFLAGS  += -Wl,--gc-sections
LDFLAGS  += -Wl,-Map=$(subst .elf,.map,$(TARGET_ELF))
LDFLAGS  += -Wl,--print-memory-usage
LDFLAGS  += -Wl,--start-group -lc -lm -Wl,--end-group

# --- Source files ----------------------------------------------------------

# Core HAL sources (user provides STM32CubeF1)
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

# Optional HAL extension sources (added if present in the driver tree)
HAL_SRC += $(wildcard Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_spi_ex.c)
HAL_SRC += $(wildcard Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_i2c_ex.c)

# Application sources
APP_SRC  = Application/led_manager.c
APP_SRC += Application/config_store.c

# UWB driver sources
UWB_SRC  = $(wildcard Drivers/UWB/dw3000_driver/dw3000.c)
UWB_SRC += $(wildcard Drivers/UWB/dw3000_driver/dw3000_hal.c)
UWB_SRC += $(wildcard Drivers/UWB/dw3000_driver/dw3000_spi.c)
UWB_SRC += Drivers/UWB/dw3000_driver/deca_device_api.c
UWB_SRC += Drivers/UWB/dw3000_port.c
UWB_SRC += Drivers/UWB/deca_port.c
UWB_SRC += Drivers/UWB/uwb_radio.c
UWB_SRC += Drivers/UWB/uwb_twr.c

# Role-specific sources
ifeq ($(BUILD_MODE), TAG)
    ROLE_SRC  = tag/tag_main.c
else
    ROLE_SRC  = anchor/anchor_main.c
endif

# Startup
STARTUP_SRC = Core/Src/startup_stm32f103c8tx.s

# --- Collect all sources ---------------------------------------------------
C_SOURCES  = $(CORE_SRC) $(HAL_SRC) $(APP_SRC) $(UWB_SRC) $(ROLE_SRC)
ASM_SOURCES = $(STARTUP_SRC)

# --- Generate object list --------------------------------------------------
BUILD_DIR  = build
OBJECTS    = $(addprefix $(BUILD_DIR)/, $(C_SOURCES:.c=.o))
OBJECTS   += $(addprefix $(BUILD_DIR)/, $(ASM_SOURCES:.s=.o))

# vpath for finding sources across multiple directories
vpath %.c $(sort $(dir $(C_SOURCES)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

# --- Build targets ---------------------------------------------------------

.PHONY: all clean flash debug info

all: $(BUILD_DIR) $(TARGET_ELF) $(TARGET_BIN) $(TARGET_HEX)
	@echo "=============================================="
	@echo " BUILD COMPLETE: $(BUILD_MODE) mode"
	@echo " ELF:  $(TARGET_ELF)"
	@echo " BIN:  $(TARGET_BIN)"
	@echo " HEX:  $(TARGET_HEX)"
	@echo "=============================================="
	$(SIZE) $(TARGET_ELF)

$(BUILD_DIR):
	@mkdir -p $(BUILD_DIR)

# --- ELF linking -----------------------------------------------------------
$(TARGET_ELF): $(OBJECTS)
	@echo "Linking $(TARGET_ELF)..."
	$(LD) $(LDFLAGS) -o $@ $(OBJECTS)

# --- C compilation ---------------------------------------------------------
$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	@echo "CC  $(notdir $<)"
	$(CC) -c $(CFLAGS) -o $@ $<

# --- Assembly compilation --------------------------------------------------
$(BUILD_DIR)/%.o: %.s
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
	@echo "Target ELF:     $(TARGET_ELF)"
	@echo "Target BIN:     $(TARGET_BIN)"
	@echo "Object count:   $(words $(OBJECTS))"
	@echo "CFLAGS:         $(CFLAGS)"

# --- Clean -----------------------------------------------------------------
clean:
	@echo "Cleaning build artifacts..."
	rm -rf $(BUILD_DIR)

# --- Dependency generation (optional) --------------------------------------
-include $(wildcard $(BUILD_DIR)/*.d)
