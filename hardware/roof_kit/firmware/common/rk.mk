# SPDX-License-Identifier: Apache-2.0
# Build rules for a board firmware and its host tests. A board Makefile sets variables and includes this file:
#   NAME      name of the image
#   BOARD     pwr or nav
#   APP_SRCS  C files of the firmware
#   INC       more include folders (optional)
#   TESTS     names of host test programs (optional). For each name T: T_SRCS lists its C files. They get the common host sources too
#   BUILD     folder for all output, default build
#   VERSION   major.minor.patch, default 0.1.0
#   APP_OFFSET  0 without a boot loader (default), 0x8000 behind one
# Targets: all (tests and image), image, test, clean
COMMON := $(patsubst %/,%,$(dir $(lastword $(MAKEFILE_LIST))))
PROTO  := $(COMMON)/../protocol
ROOT   := $(COMMON)/../../../..
BUILD  ?= build
VERSION ?= 0.1.0
APP_OFFSET ?= 0
BUILD_ID ?= $(shell git -C $(COMMON) rev-parse --short=8 HEAD 2>/dev/null || echo 0)
# CMSIS headers of the core and of the device. They are not part of this repository.
CMSIS_CORE   ?= $(ROOT)/../arm-software/cmsis_6/CMSIS/Core/Include
CMSIS_DEVICE ?= $(ROOT)/../stmicroelectronics/cmsis-device-g4/Include

WARN   := -std=c11 -Wall -Wextra -Werror -Wconversion -Wsign-conversion -Wshadow -Wundef -Wstrict-prototypes -Wmissing-prototypes -Wvla
INCS   := -I$(COMMON)/include -I$(COMMON)/pins -I$(PROTO)/c $(INC)
COMMON_SRCS := $(wildcard $(COMMON)/src/*.c) $(PROTO)/c/rk_link.c
PORT_SRCS   := $(wildcard $(COMMON)/stm32g474/*.c)

# ---------------------------------------------------------------- host tests
HOSTCC  ?= gcc
HOSTCFLAGS := $(WARN) -g -O1 -fsanitize=address,undefined -fno-sanitize-recover=all $(INCS)

.PHONY: all image test clean
all: test image

define TEST_RULE
$(BUILD)/host/$(1): $$($(1)_SRCS) $$(COMMON_SRCS) $$(wildcard $$(COMMON)/include/*.h $$(PROTO)/c/*.h)
	@mkdir -p $$(@D)
	$$(HOSTCC) $$(HOSTCFLAGS) $$($(1)_SRCS) $$(COMMON_SRCS) -lm -o $$@
.PHONY: run-$(1)
run-$(1): $(BUILD)/host/$(1)
	$$<
test: run-$(1)
endef
$(foreach t,$(TESTS),$(eval $(call TEST_RULE,$(t))))
test:

# ---------------------------------------------------------------- image
CROSS  ?= arm-none-eabi-
CPU    := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
VER    := $(subst ., ,$(VERSION))
DEFS   := -DSTM32G474xx -DRK_BOARD_$(shell echo $(BOARD) | tr a-z A-Z)=1 -DRK_APP_START=$(shell printf '0x%08xu' $$((0x08000000 + $(APP_OFFSET)))) \
          -DRK_VERSION_MAJOR=$(word 1,$(VER)) -DRK_VERSION_MINOR=$(word 2,$(VER)) -DRK_VERSION_PATCH=$(word 3,$(VER)) -DRK_BUILD_ID=0x$(BUILD_ID)u
CFLAGS := $(CPU) $(WARN) -Wdouble-promotion -Os -g3 -ffunction-sections -fdata-sections -fno-common -fstack-usage $(DEFS) $(INCS) -I$(COMMON)/stm32g474 \
          -isystem $(CMSIS_DEVICE) -isystem $(CMSIS_CORE)
LDFLAGS := $(CPU) -nostartfiles --specs=nano.specs -Wl,--gc-sections -Wl,--fatal-warnings -Wl,--defsym=app_offset=$(APP_OFFSET) -T$(COMMON)/stm32g474/rk_stm32g474.ld

ifneq ($(NAME),)
OUT  := $(BUILD)/$(NAME)
SRCS := $(APP_SRCS) $(COMMON_SRCS) $(PORT_SRCS)
OBJS := $(addprefix $(OUT)/,$(addsuffix .o,$(notdir $(basename $(SRCS)))))
ifneq ($(words $(sort $(notdir $(SRCS)))),$(words $(SRCS)))
$(error two C files have the same name)
endif
VPATH := $(sort $(dir $(SRCS)))

image: $(OUT).bin
# Changes when the flags change, for example the board, the version or the start address. Then everything is compiled again.
.PHONY: FORCE
$(OUT)/flags: FORCE
	@mkdir -p $(@D)
	@echo '$(CFLAGS) $(LDFLAGS)' | cmp -s - $@ || echo '$(CFLAGS) $(LDFLAGS)' > $@
$(OUT)/%.o: %.c $(OUT)/flags $(COMMON)/rk.mk
	$(CROSS)gcc $(CFLAGS) -MMD -MP -c $< -o $@
$(OUT).elf: $(OBJS) $(OUT)/flags $(COMMON)/stm32g474/rk_stm32g474.ld
	$(CROSS)gcc $(LDFLAGS) $(OBJS) -Wl,-Map=$(OUT).map -lm -o $@
	$(CROSS)size $@
$(OUT).bin: $(OUT).elf
	$(CROSS)objcopy -O binary $< $@
	python3 $(COMMON)/tools/fw_image.py $@
-include $(OBJS:.o=.d)
endif

clean:
	rm -rf $(BUILD)
