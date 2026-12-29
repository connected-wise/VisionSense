# SPDX-License-Identifier: Apache-2.0
# make            tests, image, start of the image in an emulator
# make test       tests on this computer with address and undefined behaviour checks, pins against the board file
# make image      build/rf-pwr.bin, needs arm-none-eabi-gcc and the CMSIS headers, see ../common/rk.mk
# make emulate    needs the Python package unicorn, is skipped without it
NAME     := rf-pwr
BOARD    := rf
VERSION  ?= 0.1.0
APP_SRCS := src/main.c src/pwr.c src/meas.c src/g4/board.c
INC      := -Isrc -Isrc/g4
TESTS    := test_pwr
test_pwr_SRCS := tests/test_pwr.c src/pwr.c src/meas.c
PYTHON_EMU ?= python3
.DEFAULT_GOAL := everything
include ../common/rk.mk
$(BUILD)/host/test_pwr: $(wildcard src/*.h)

.PHONY: everything pins emulate
everything: test image emulate
test: pins
pins:
	python3 -B tests/test_pins.py
	python3 -B tests/test_host.py
emulate: image
	$(PYTHON_EMU) -B tests/test_image.py $(BUILD)/rf-pwr.bin || [ $$? = 77 ]
