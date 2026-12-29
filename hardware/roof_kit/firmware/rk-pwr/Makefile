# SPDX-License-Identifier: Apache-2.0
# make            tests, all images, emulator
# make test       tests on this computer with address and undefined behaviour checks
# make images     program, boot loader, bring-up program. With the development key also the signature and the file for the first programming.
#                 With an own key sign and pack with tools/image.py
# make release    steps for boards that leave the desk, for this board and RK-NAV: no file may have the development key in it
# make coverage   the same tests with gcov
# make emulate    boot test in a processor emulator, needs the Python package unicorn
# make check      static checks with cppcheck
IMAGE    ?= app
BOARD    := pwr
VERSION  ?= 0.1.0
BUILD    ?= build
# Ed25519 key for updates. This is the public development key, see tools/image.py
DEV_KEY  := 19cb66accad078fdd3acb94ad493e7e665f07035bd328049e74d9af4974eba85
PUBKEY   ?= $(DEV_KEY)
override PUBKEY := $(shell echo '$(PUBKEY)' | tr A-F a-f)
PYTHON     ?= python3
PYTHON_EMU ?= python3
.DEFAULT_GOAL := everything

LOGIC    := $(addprefix src/,app.c ctl.c pwr.c keep.c handover.c fans.c limits.c meas.c expand.c)
BOOT     := $(addprefix src/boot/,slots.c update.c sha2.c ed25519.c)
G4       := $(wildcard src/g4/*.c)
ifeq ($(IMAGE),app)
NAME       := rk-pwr
APP_OFFSET ?= 0x8000
APP_SRCS   := src/main.c $(LOGIC) $(BOOT) $(G4)
else ifeq ($(IMAGE),loader)
NAME       := rk-pwr-loader
override APP_OFFSET := 0
APP_SRCS   := $(wildcard loader/*.c) src/boot/recover.c src/keep.c src/handover.c src/expand.c $(BOOT) $(G4)
else ifeq ($(IMAGE),bringup)
NAME       := rk-pwr-bringup
override APP_OFFSET := 0
APP_SRCS   := $(wildcard bringup/*.c) src/keep.c src/handover.c src/meas.c src/expand.c $(G4)
else
$(error IMAGE is app, loader or bringup)
endif
INC      := -Isrc -Isrc/boot -Isrc/g4 -Iloader -I$(BUILD)/key
TESTS    := test_units test_update test_power
SIM      := tests/plant.c $(LOGIC) $(BOOT)
test_units_SRCS  := tests/test_units.c $(LOGIC) $(BOOT) tests/plant.c
test_update_SRCS := tests/test_update.c src/boot/recover.c $(SIM)
test_power_SRCS  := tests/test_power.c $(SIM)

include ../common/rk.mk

ifeq ($(RELEASE)$(PUBKEY),1$(DEV_KEY))
$(error RELEASE=1 needs an own key: make a key with tools/image.py and set PUBKEY)
endif
# The key as a header, written again only when it changes.
$(BUILD)/key/update_key.h: FORCE
	@mkdir -p $(@D)
	@echo '#define UPDATE_KEY $(shell echo $(PUBKEY) | sed 's/../0x&,/g')' > $@.new
	@cmp -s $@.new $@ && rm $@.new || mv $@.new $@
$(OUT)/main.o $(OUT)/loader.o: $(BUILD)/key/update_key.h
LDFLAGS += src/g4/shared.ld $(if $(filter loader,$(IMAGE)),loader/loader.ld)
HOSTCFLAGS += -O2
$(addprefix $(BUILD)/host/,$(TESTS)): $(wildcard src/*.h src/boot/*.h tests/*.h)

.PHONY: everything images release coverage emulate check test-tool
everything: test images release emulate
test: test-tool
test-tool:
	$(PYTHON) -B tests/test_service.py
# The two files that need the private key are removed first. Else the one of an older build with another key stays next to the new images.
images:
	@rm -f $(BUILD)/rk-pwr-factory.bin $(BUILD)/rk-pwr.bin.sig
	+$(MAKE) --no-print-directory image IMAGE=app APP_OFFSET=0x8000
	+$(MAKE) --no-print-directory image IMAGE=loader
	+$(MAKE) --no-print-directory image IMAGE=bringup
ifeq ($(PUBKEY),$(DEV_KEY))
	$(PYTHON) tools/image.py sign $(BUILD)/rk-pwr.bin --development
	$(PYTHON) tools/image.py factory $(BUILD)/rk-pwr-loader.bin $(BUILD)/rk-pwr.bin $(BUILD)/rk-pwr-factory.bin --development
else
	@echo "Own key: no signature and no file for the first programming yet. Make them with tools/image.py sign and tools/image.py factory"
endif
release:
	$(PYTHON) -B tests/test_release.py $(BUILD)
# Lines and branches of the logic that the host tests reach. The files in src/g4, loader and bringup only run in the emulator.
# The counts of several runs add up. For a fresh count use a new BUILD folder.
COV = $(BUILD)/cov/$(1)
define COV_RULE
.PHONY: cov-$(1)
cov-$(1):
	@mkdir -p $$(call COV,$(1))
	cd $$(call COV,$(1)) && $$(HOSTCC) $$(WARN) $$(patsubst -I%,-I$$(CURDIR)/%,$$(filter-out -I$$(BUILD)%,$$(INCS))) -O0 -g --coverage -c \
	    $$(abspath $$($(1)_SRCS) $$(COMMON_SRCS))
	cd $$(call COV,$(1)) && $$(HOSTCC) --coverage $$(notdir $$(patsubst %.c,%.o,$$($(1)_SRCS) $$(COMMON_SRCS))) -lm -o run && ./run
endef
$(foreach t,$(TESTS),$(eval $(call COV_RULE,$(t))))
coverage: $(addprefix cov-,$(TESTS))
	$(PYTHON) tests/coverage.py $(BUILD)/cov $(LOGIC) $(BOOT) src/boot/recover.c
check: $(BUILD)/key/update_key.h
	cppcheck --std=c11 --enable=warning,performance,portability --inline-suppr --error-exitcode=1 --quiet --suppress=missingIncludeSystem \
	    -DSTM32G474xx -DRK_BOARD_PWR=1 $(INCS) -I../common/stm32g474 $(LOGIC) $(BOOT) src/boot/recover.c src/main.c $(G4) $(wildcard loader/*.c bringup/*.c)
emulate: images
	$(PYTHON_EMU) tests/test_images.py $(BUILD) || [ $$? = 77 ]
