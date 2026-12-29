# SPDX-License-Identifier: Apache-2.0
# Device tree of RK-CAR.
#
#   make                 board trees and camera overlays from the pin table
#   make check           build again with test pins and run every check
#   make open            pins that still have to be read from the pinmux sheet
#
# Three folders with public sources of Jetson Linux R39.2, with their full paths.
# Where they come from: ../README.md, "Run the checks".
T264_DTS  ?=
TEGRA_DTS ?=
KERNEL    ?=
OUT       ?= out
PINS      ?= pins/module-pins.csv

DTC    ?= dtc
PY     ?= python3
BOARDS := rk-car-t4000 rk-car-t5000
CAMS   := rk-cam-a rk-cam-ab

CPP    := cpp
CPPFLAGS_DT := -nostdinc -undef -D__DTS__ -x assembler-with-cpp \
	-I$(OUT) -I. \
	-I$(T264_DTS)/include/kernel-t264 -I$(TEGRA_DTS)/include/kernel \
	-I$(TEGRA_DTS)/include/nvidia-oot -I$(KERNEL)/include \
	-I$(T264_DTS) -I$(T264_DTS)/nv-platform

# The vendor's own tree gives these warnings. Everything else stays on.
VENDOR_QUIET := -Wno-unique_unit_address -Wno-unit_address_vs_reg \
	-Wno-simple_bus_reg -Wno-avoid_unnecessary_addr_size -Wno-i2c_bus_reg \
	-Wno-spi_bus_reg -Wno-graph_child_address -Wno-interrupts_property

HAVE_CAM = $(shell grep -c RK_HAVE_I2C4 $(OUT)/rk-car-pins.h 2>/dev/null)

all: boards cams

boards: $(BOARDS:%=$(OUT)/%.dtb)

# One clear line in place of an error of the compiler.
sources:
	@need() { [ -n "$$2" ] && [ -d "$$2/$$3" ] || { \
		echo "$$1=$$2 is not the folder of $$4. See \"Run the checks\" in software/linux/README.md" >&2; exit 1; }; }; \
	need T264_DTS "$(T264_DTS)" include/kernel-t264 t264-public-dts && \
	need TEGRA_DTS "$(TEGRA_DTS)" include/kernel tegra-public-dts && \
	need KERNEL "$(KERNEL)" include/dt-bindings linux-noble

# The camera overlays need the controller behind the module pins I2C4.
cams: $(OUT)/rk-car-pins.h
	@if grep -q RK_HAVE_I2C4 $(OUT)/rk-car-pins.h; then \
		$(MAKE) --no-print-directory $(CAMS:%=$(OUT)/%.dtbo); \
	else \
		echo "camera overlays not built: I2C4 is open in $(PINS)"; \
	fi

$(OUT)/rk-car-pins.h: $(PINS) pins/make_pins.py
	@mkdir -p $(OUT)
	$(PY) pins/make_pins.py header $(PINS) $@

$(OUT)/%.dtb: %.dts rk-car.dtsi $(OUT)/rk-car-pins.h | sources
	@$(CPP) $(CPPFLAGS_DT) $< -o $(OUT)/$*.pre.dts
	@echo "DTC $@"; $(DTC) -@ $(VENDOR_QUIET) -I dts -O dtb -o $@ $(OUT)/$*.pre.dts

$(OUT)/%.dtbo: %.dtso rk-cam4.dtsi $(OUT)/rk-car-pins.h | sources
	@$(CPP) $(CPPFLAGS_DT) $< -o $(OUT)/$*.pre.dtso
	@echo "DTC $@"; $(DTC) -@ -Wno-graph_child_address -I dts -O dtb -o $@ $(OUT)/$*.pre.dtso

open:
	@$(PY) pins/make_pins.py open $(PINS)

check: all
	@mkdir -p $(OUT)/test
	$(PY) pins/make_pins.py testfill $(PINS) $(OUT)/test/test-fill.csv
	$(MAKE) --no-print-directory OUT=$(OUT)/test PINS=$(OUT)/test/test-fill.csv all
	for b in $(BOARDS); do for c in $(CAMS); do \
		fdtoverlay -i $(OUT)/test/$$b.dtb -o $(OUT)/test/$$b+$$c.dtb \
			$(OUT)/test/$$c.dtbo || exit 1; done; done
	$(PY) check_dt.py --spec ../../../spec/spec.yaml --pins $(PINS) \
		--build $(OUT) --test-build $(OUT)/test \
		--gpio-header $(T264_DTS)/include/kernel-t264/dt-bindings/gpio/tegra264-gpio.h

pins/PINMUX.md: $(PINS) pins/make_pins.py
	$(PY) pins/make_pins.py table $(PINS) $@

clean:
	rm -rf $(OUT)

.PHONY: all boards cams sources open check clean
