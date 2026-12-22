# On case-insensitive Windows, built-in .S -> .s rules can overwrite startup.
MAKEFLAGS += --no-builtin-rules
.SUFFIXES:
.DELETE_ON_ERROR:
.DEFAULT_GOAL := all
TARGET := wheel_leg_rl
GETUP_PROFILE ?= supported
CONTINUOUS_STANDING ?= 1
CONTINUOUS_BUNDLE ?= model_bundles/continuous_update21.zip
HISTORY_MODEL_DIR ?= build/history_getup_model
ifneq ($(strip $(GETUP_PROFILE)),)
ifeq ($(GETUP_PROFILE),shadow)
HISTORY_OUTPUT := 0
else ifeq ($(GETUP_PROFILE),supported)
HISTORY_OUTPUT := 1
else
$(error GETUP_PROFILE must be shadow or supported)
endif
ifeq ($(HERO_3084),1)
BUILD_DIR ?= build/hero_3084_$(GETUP_PROFILE)
else ifeq ($(CONTINUOUS_STANDING),1)
BUILD_DIR ?= build/continuous_standing_$(GETUP_PROFILE)
else
BUILD_DIR ?= build/history_getup_$(GETUP_PROFILE)
endif
endif
BUILD_DIR ?= build/rl
PYTHON ?= python
POLICY_PROFILE ?= qualified_u400
SEATED_ROUND_DIR ?=
SEATED_REPLAY_ARGS = $(if $(strip $(SEATED_ROUND_DIR)),--experiment "$(SEATED_ROUND_DIR)/experiment.json" --gate-traces "$(SEATED_ROUND_DIR)",)
OPENOCD ?=
OPENOCD_CONFIG ?= openocd_dap.cfg
OPENOCD_ARG = $(if $(strip $(OPENOCD)),--openocd "$(OPENOCD)",)

TOOLCHAIN_DIR ?=
CROSS_COMPILE ?= $(TOOLCHAIN_DIR)arm-none-eabi-
CC := $(CROSS_COMPILE)gcc
AS := $(CROSS_COMPILE)gcc
OBJCOPY := $(CROSS_COMPILE)objcopy
SIZE := $(CROSS_COMPILE)size

ifeq ($(OS),Windows_NT)
MKDIR_P = powershell.exe -NoProfile -NonInteractive -ExecutionPolicy Bypass -File tools/build_helper.ps1 mkdir "$(1)"
REMOVE_DIR = powershell.exe -NoProfile -NonInteractive -ExecutionPolicy Bypass -File tools/build_helper.ps1 clean "$(1)"
else
MKDIR_P = mkdir -p "$(1)"
REMOVE_DIR = rm -rf "$(1)"
endif

CPU_FLAGS := -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
DEFINES := -DUSE_HAL_DRIVER -DSTM32H723xx -DUSE_PWR_LDO_SUPPLY
ifeq ($(FIELD_WHEEL_FORWARD_1128),1)
DEFINES += -DROBOT_FIELD_WHEEL_FORWARD_1128=1
endif
ifeq ($(BOARD_FIELD_STAND),1)
ifneq ($(CONTINUOUS_STANDING):$(FIELD_WHEEL_FORWARD_1128),1:1)
$(error BOARD_FIELD_STAND requires CONTINUOUS_STANDING=1 and FIELD_WHEEL_FORWARD_1128=1)
endif
DEFINES += -DROBOT_BOARD_FIELD_STAND=1
BOARD_FIELD_CPU_FLAGS := -mfp16-format=ieee
endif
ifeq ($(BOARD_FIELD_SEATED),1)
ifneq ($(BOARD_FIELD_STAND),1)
$(error BOARD_FIELD_SEATED requires BOARD_FIELD_STAND=1)
endif
DEFINES += -DROBOT_BOARD_FIELD_SEATED=1
endif
ifeq ($(HERO_3084),1)
ifneq ($(CONTINUOUS_STANDING):$(FIELD_WHEEL_FORWARD_1128):$(BOARD_FIELD_STAND):$(BOARD_FIELD_SEATED),1:1:1:1)
$(error HERO_3084 requires the board-field seated profile)
endif
ifeq ($(strip $(GETUP_PROFILE)),)
$(error HERO_3084 requires an explicit shadow or supported profile)
endif
DEFINES += -DROBOT_HERO_CLOSED_LOOP=1
endif
INCLUDES := \
  -ICore/Inc -Iuser -Iuser/algorithm \
  -IDrivers/STM32H7xx_HAL_Driver/Inc \
  -IDrivers/STM32H7xx_HAL_Driver/Inc/Legacy \
  -IDrivers/CMSIS/Device/ST/STM32H7xx/Include \
  -IDrivers/CMSIS/Core/Include

C_SOURCES := \
  Core/Src/main.c \
  Core/Src/fdcan.c \
  Core/Src/stm32h7xx_it.c \
  Core/Src/stm32h7xx_hal_msp.c \
  Core/Src/system_stm32h7xx.c \
  Core/Src/syscalls.c \
  user/board.c user/imu.c user/chassis.c user/control_state.c \
  user/imu_filter.c user/startup_control.c user/stand_entry.c user/telemetry.c user/trial_trace.c user/supported_trial.c \
  user/motor_io.c user/remote_control.c user/state_estimator.c \
  user/algorithm/rl.c user/algorithm/model/model.c user/algorithm/model/getup_model.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_cortex.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash_ex.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_gpio.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_fdcan.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi_ex.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart_ex.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma_ex.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_iwdg.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr.c \
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr_ex.c

ifneq ($(strip $(GETUP_PROFILE)),)
DEFINES += -DROBOT_HISTORY_GETUP=1 -DROBOT_SEATED_SUPPORTED=1 -DROBOT_HISTORY_GETUP_OUTPUT=$(HISTORY_OUTPUT)
C_SOURCES += user/algorithm/history_getup.c
ifeq ($(CONTINUOUS_STANDING),1)
DEFINES += -DROBOT_CONTINUOUS_STANDING=1
C_SOURCES += user/algorithm/continuous_standing.c
endif
INCLUDES += -I$(HISTORY_MODEL_DIR)
ifeq ($(HERO_3084),1)
INCLUDES += -Imodel_bundles/hero_3084
endif
endif

ifeq ($(HERO_GAIN1),1)
ifneq ($(HERO_3084):$(GETUP_PROFILE):$(BUILD_DIR),1:shadow:build/hero_gain1_shadow)
$(error Gain1 requires the isolated hero-gain1 shadow target)
endif
DEFINES += -DROBOT_HERO_GAIN1=1
C_SOURCES += user/algorithm/gain1.c
INCLUDES += -Imodel_bundles/gain1
endif

.PHONY: hero-gain1 test-hero-gain1
hero-gain1:
	$(MAKE) all $(HERO_PROFILE_ARGS) HERO_GAIN1=1 GETUP_PROFILE=shadow BUILD_DIR=build/hero_gain1_shadow
test-hero-gain1:
	@$(call MKDIR_P,build/host)
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -O2 -Iuser/algorithm -Imodel_bundles/gain1 tests/test_gain1.c user/algorithm/gain1.c -o build/host/test_gain1 -lm
	build/host/test_gain1
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Werror -Iuser -I$(HISTORY_MODEL_DIR) -Imodel_bundles/hero_3084 -Imodel_bundles/gain1 \
		-DROBOT_HISTORY_GETUP=1 -DROBOT_HISTORY_GETUP_OUTPUT=0 -DROBOT_SEATED_SUPPORTED=1 -DROBOT_CONTINUOUS_STANDING=1 \
		-DROBOT_BOARD_FIELD_STAND=1 -DROBOT_BOARD_FIELD_SEATED=1 -DROBOT_HERO_CLOSED_LOOP=1 -DROBOT_HERO_GAIN1=1 \
		tests/test_gain1_pipeline.c user/algorithm/gain1.c user/algorithm/rl.c user/algorithm/model/model.c user/algorithm/model/getup_model.c user/motor_io.c \
		-o build/host/test_gain1_pipeline -lm
	build/host/test_gain1_pipeline

ASM_SOURCES := Drivers/CMSIS/Device/ST/STM32H7xx/Source/Templates/gcc/startup_stm32h723xx.s
OBJECTS := $(addprefix $(BUILD_DIR)/,$(C_SOURCES:.c=.o))
OBJECTS += $(addprefix $(BUILD_DIR)/,$(ASM_SOURCES:.s=.o))
DEPS := $(OBJECTS:.o=.d)
OBJECT_DIRS := $(sort $(dir $(OBJECTS)))

CFLAGS := $(CPU_FLAGS) $(BOARD_FIELD_CPU_FLAGS) $(DEFINES) $(INCLUDES) -O2 -g3 -DDEBUG -std=gnu11 \
          -ffunction-sections -fdata-sections -fstack-usage \
          -Wall -Wextra -Wshadow -MMD -MP
ASFLAGS := $(CPU_FLAGS) $(DEFINES) $(INCLUDES) -x assembler-with-cpp -MMD -MP
LDSCRIPT := STM32H723VGTx_FLASH.ld
LDFLAGS := $(CPU_FLAGS) -specs=nano.specs -specs=nosys.specs \
           -T$(LDSCRIPT) -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref \
           -Wl,--gc-sections -Wl,--print-memory-usage -Wl,--require-defined=Reset_Handler
LDLIBS := -Wl,--start-group -lc -lm -lnosys -Wl,--end-group

.PHONY: all clean size export-policy export-history-getup test flash flash-check monitor

export-history-getup:
ifeq ($(CONTINUOUS_STANDING),1)
	$(PYTHON) tools/export_continuous_standing.py "$(CONTINUOUS_BUNDLE)" . model_bundles/continuous_update21_equilibrium.json
else
	$(PYTHON) tools/export_history_getup.py --handoff-root "$(HISTORY_HANDOFF_ROOT)" --out "$(HISTORY_MODEL_DIR)"
endif

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin size

$(BUILD_DIR)/:
	@$(call MKDIR_P,$@)

$(OBJECT_DIRS):
	@$(call MKDIR_P,$@)

$(BUILD_DIR)/%.o: %.c | $(OBJECT_DIRS)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/%.o: %.s | $(OBJECT_DIRS)
	$(AS) -c $(ASFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) $(LDSCRIPT) Makefile
	$(CC) $(OBJECTS) $(LDFLAGS) $(LDLIBS) -o $@

$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary -S $< $@

size: $(BUILD_DIR)/$(TARGET).elf
	$(SIZE) $<

export-policy:
ifeq ($(POLICY_PROFILE),seated_residual_shadow)
ifeq ($(OS),Windows_NT)
	wsl.exe -d Ubuntu-22.04 -- bash tools/export_residual_shadow.sh
else
	bash tools/export_residual_shadow.sh
endif
	$(MAKE) -C build/seated_residual_shadow
else ifeq ($(POLICY_PROFILE),seated_shared_shadow)
	$(PYTHON) tools/seated_shadow.py --candidate "real_data_collection/seated_branch_replay_03/spring_near/candidate.json" $(SEATED_REPLAY_ARGS)
else ifeq ($(POLICY_PROFILE),seated_primary_shadow)
	$(PYTHON) tools/seated_shadow.py
else
	$(PYTHON) tools/export_policy.py --profile "$(POLICY_PROFILE)"
endif

test:
	$(PYTHON) tools/test_host.py

HERO_PROFILE_ARGS := HERO_3084=1 FIELD_WHEEL_FORWARD_1128=1 BOARD_FIELD_STAND=1 BOARD_FIELD_SEATED=1 CONTINUOUS_STANDING=1
HOST_CC ?= gcc
.PHONY: hero-3084 test-hero-3084
hero-3084:
	$(MAKE) all $(HERO_PROFILE_ARGS) GETUP_PROFILE=$(GETUP_PROFILE) BUILD_DIR=build/hero_3084_$(GETUP_PROFILE)

test-hero-3084:
	@$(call MKDIR_P,build/host)
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Werror -Iuser -I$(HISTORY_MODEL_DIR) -Imodel_bundles/hero_3084 \
		-DROBOT_HISTORY_GETUP=1 -DROBOT_HISTORY_GETUP_OUTPUT=0 -DROBOT_SEATED_SUPPORTED=1 -DROBOT_CONTINUOUS_STANDING=1 \
		-DROBOT_BOARD_FIELD_STAND=1 -DROBOT_BOARD_FIELD_SEATED=1 -DROBOT_HERO_CLOSED_LOOP=1 -DHERO_HOST_PARITY \
		tests/test_hero_3084.c user/algorithm/rl.c user/algorithm/model/model.c user/algorithm/model/getup_model.c user/motor_io.c \
		-o build/host/test_hero_3084 -lm
	build/host/test_hero_3084


# Explicit user-invoked target; make/all never accesses a debugger or motor.
ifeq ($(strip $(GETUP_PROFILE)),)
flash: all
	$(PYTHON) tools/flash_firmware.py --config "$(OPENOCD_CONFIG)" $(OPENOCD_ARG)

flash-check: all
	$(PYTHON) tools/flash_firmware.py --config "$(OPENOCD_CONFIG)" $(OPENOCD_ARG) --dry-run

else
flash: all
	$(PYTHON) tools/flash_firmware.py --config "$(OPENOCD_CONFIG)" $(OPENOCD_ARG) --getup-profile "$(GETUP_PROFILE)" --build-dir "$(BUILD_DIR)" $(if $(filter 1,$(CONTINUOUS_STANDING)),--continuous-standing,)

flash-check: all
	$(PYTHON) tools/flash_firmware.py --config "$(OPENOCD_CONFIG)" $(OPENOCD_ARG) --getup-profile "$(GETUP_PROFILE)" --build-dir "$(BUILD_DIR)" $(if $(filter 1,$(CONTINUOUS_STANDING)),--continuous-standing,) --dry-run
endif

monitor:
	$(PYTHON) tools/monitor_can.py $(OPENOCD_ARG)

clean:
	@$(call REMOVE_DIR,build)

-include $(DEPS)
