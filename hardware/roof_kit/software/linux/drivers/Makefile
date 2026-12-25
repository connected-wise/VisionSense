# SPDX-License-Identifier: GPL-2.0-only
# Out-of-tree build of the RK-CAM4 modules for the arm64 kernel of the BSP.
#
#   make KERNEL_OUT=<prepared kernel tree> NV_OOT=<linux-nv-oot> modules
#   make symbols     look the kernel symbols up in the sources
#   make test        logic test on this PC, no kernel needed
#
# On the module itself KERNEL_OUT defaults to the installed headers.

KERNEL_OUT    ?= /lib/modules/$(shell uname -r)/build
NV_OOT        ?=
ARCH          ?= arm64
CROSS_COMPILE ?= aarch64-linux-gnu-
BUILD         ?= $(CURDIR)/build
NV_CONFTEST   ?= $(BUILD)/nvidia-conftest
# Symbol lists of the kernel and of linux-nv-oot. Without them the modules
# compile, but unknown symbols are only listed.
SYMVERS       ?=

KMAKE := $(MAKE) -C $(KERNEL_OUT) ARCH=$(ARCH) CROSS_COMPILE=$(CROSS_COMPILE)

modules: $(if $(NV_OOT),$(NV_CONFTEST)/nvidia/conftest/generic.h)
	@mkdir -p $(BUILD)/src
	cp Kbuild *.c *.h $(BUILD)/src/
	$(KMAKE) M=$(BUILD)/src NV_OOT=$(NV_OOT) NV_CONFTEST=$(NV_CONFTEST) \
		$(if $(SYMVERS),KBUILD_EXTRA_SYMBOLS="$(SYMVERS)",KBUILD_MODPOST_WARN=1) \
		modules

# The vendor's headers ask small compile tests what the kernel looks like.
$(NV_CONFTEST)/nvidia/conftest/generic.h:
	@mkdir -p $(NV_CONFTEST)/nvidia
	cp -r $(NV_OOT)/scripts/conftest/. $(NV_CONFTEST)/nvidia/
	$(if $(SYMVERS),,IGNORE_MISSING_MODULE_SYMVERS=1) \
	$(MAKE) -C $(NV_CONFTEST)/nvidia src=$(NV_CONFTEST)/nvidia \
		obj=$(NV_CONFTEST)/nvidia CC=$(CROSS_COMPILE)gcc \
		LD=$(CROSS_COMPILE)ld ARCH=$(ARCH) \
		NV_KERNEL_SOURCES=$(or $(KERNEL_SRC),$(KERNEL_OUT)) \
		NV_KERNEL_OUTPUT=$(KERNEL_OUT) -f Makefile

# KERNEL_SRC is the kernel source, NV_OOT the vendor's module source.
symbols:
	./check_symbols.sh $(KERNEL_SRC) $(NV_OOT) $(BUILD)/src/rk_gmsl.ko \
		$(BUILD)/src/rk_isx031.ko

test:
	@mkdir -p $(BUILD)
	$(HOSTCC) -std=gnu11 -Wall -Wextra -Werror -g -O1 \
		-fsanitize=address,undefined \
		test/test_gmsl.c rk_gmsl_core.c -o $(BUILD)/test_gmsl
	$(BUILD)/test_gmsl

HOSTCC ?= gcc

clean:
	rm -rf $(BUILD)

.PHONY: modules symbols test clean
