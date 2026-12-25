# SPDX-License-Identifier: Apache-2.0
# Host tests of the shared parts and of the protocol, and the base image for both boards.
#   make            tests and both images
#   make test       tests only
#   make image      both images only
#   make emulate    starts both images in an emulator. Needs the Python package unicorn, is skipped without it
#   make BUILD=dir  output somewhere else
BUILD ?= build
PYTHON_EMU ?= python3
export PYTHONDONTWRITEBYTECODE := 1

.PHONY: all test image emulate check clean
all: test image emulate

test: check
	$(MAKE) -f host.mk BUILD=$(BUILD) test

# The generated files must fit to their sources.
check:
	python3 gen_pins.py --check
	python3 ../protocol/gen_protocol.py --check

image:
	$(MAKE) -f rk.mk NAME=base-pwr BOARD=pwr APP_SRCS=base/main.c BUILD=$(BUILD) image
	$(MAKE) -f rk.mk NAME=base-nav BOARD=nav APP_SRCS=base/main.c BUILD=$(BUILD) image

# The third image is linked for the place behind a boot loader.
emulate: image
	$(MAKE) -f rk.mk NAME=base-pwr-slot BOARD=pwr APP_SRCS=base/main.c APP_OFFSET=0x8000 BUILD=$(BUILD) image
	for i in base-pwr base-nav base-pwr-slot; do $(PYTHON_EMU) tests/test_image.py $(BUILD)/$$i.bin || [ $$? = 77 ] || exit 1; done

clean:
	rm -rf $(BUILD)
