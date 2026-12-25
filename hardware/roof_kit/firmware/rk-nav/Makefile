# SPDX-License-Identifier: Apache-2.0
# Firmware of RK-NAV, see README.md.
#   make           host tests, firmware, boot loader and one file with both for the first programming over SWD
#   make test      host tests only
#   make image     firmware only, make boot: boot loader only
#   make emulate   both images on the emulated board. PYTHON_EMU is a Python with the package unicorn
#   make coverage  host tests again with gcov
#   make faults    puts faults into a copy, the host tests must find them
#   make check     cppcheck
# BUILD is the folder for all output. PUBKEY and RELEASE go to the boot loader, see boot/Makefile.
NAME    := rk-nav
BOARD   := nav
VERSION ?= 0.1.0
APP_OFFSET ?= 0x8000
BUILD ?= build
INC     := -Isrc -Iboot -Itests
TESTS   := test_time test_boot test_nav
NAV_SRCS := src/nav.c src/timebase.c src/pulse.c src/gnss.c src/sbf.c src/imu.c src/health.c src/update.c src/bootlog.c src/sha256.c
APP_SRCS := src/main.c src/hw_timer.c src/hw_spi.c src/hw_uart.c src/hw_analog.c $(NAV_SRCS)
test_time_SRCS := tests/test_time.c src/timebase.c src/pulse.c
test_nav_SRCS := tests/test_nav.c $(NAV_SRCS)
test_boot_SRCS := tests/test_boot.c src/bootlog.c src/update.c src/sha256.c boot/boot.c boot/ed25519.c
include ../common/rk.mk
HOSTCFLAGS += $(HOST_EXTRA)

override BUILD := $(abspath $(BUILD))
HEADERS := $(wildcard src/*.h boot/*.h tests/*.h)
$(BUILD)/host/test_time $(BUILD)/host/test_boot $(BUILD)/host/test_nav: $(HEADERS)

all: boot factory
.PHONY: boot factory emulate coverage faults check
boot:
	$(MAKE) --no-print-directory -C boot BUILD=$(BUILD) VERSION=$(VERSION) size

# Boot loader and firmware in one file for address 0x08000000.
factory: boot image
	python3 -c "import sys; b, a = (open(p, 'rb').read() for p in sys.argv[1:3]); open(sys.argv[3], 'wb').write(b.ljust(0x8000, b'\xff') + a)" \
	  $(BUILD)/rk-nav-boot.bin $(BUILD)/rk-nav.bin $(BUILD)/rk-nav-factory.bin

PYTHON_EMU ?= python3
$(BUILD)/host/receiver.so: tests/receiver_lib.c src/sbf.c $(HEADERS)
	@mkdir -p $(@D)
	$(HOSTCC) -std=c11 -Wall -Wextra -Werror -O1 -shared -fPIC $(INCS) tests/receiver_lib.c src/sbf.c -lm -o $@
emulate: boot image $(BUILD)/host/receiver.so
	$(MAKE) --no-print-directory BUILD=$(BUILD)/next VERSION=0.2.0 image
	$(PYTHON_EMU) -B tests/test_image.py $(BUILD)

coverage:
	rm -rf $(BUILD)/coverage
	$(MAKE) --no-print-directory BUILD=$(BUILD)/coverage HOST_EXTRA="--coverage" test
	python3 tools/coverage.py $(BUILD)/coverage/host .

faults:
	python3 -B tests/test_faults.py $(BUILD)

check:
	cppcheck --std=c11 --enable=warning,style,performance,portability --inline-suppr --error-exitcode=1 --quiet \
	  --suppress=missingIncludeSystem --suppress=missingInclude --suppress=unusedStructMember --suppress=constParameterCallback --suppress=unusedFunction --suppress='*:../protocol/*' --suppress='*:../common/*' \
	  $(INCS) -I../common/stm32g474 -DRK_VERSION_MAJOR=0 -DRK_VERSION_MINOR=1 -DRK_VERSION_PATCH=0 -DRK_BUILD_ID=0 -DRK_APP_START=0x08008000u -DBOOT_KEY=0 \
	  $(APP_SRCS) $(wildcard boot/*.c)
