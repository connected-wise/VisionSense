# SPDX-License-Identifier: Apache-2.0
#   make check      everything that can be checked without a kit. It needs three
#                   folders: T264_DTS, TEGRA_DTS and KERNEL, see README.md
#   make modules    kernel modules for arm64, see drivers/Makefile for the paths
# All results go to OUT, nothing else is written.
OUT ?= $(CURDIR)/build
SHELL_FILES := host/install.sh host/tests/check_config.sh \
	host/root/usr/lib/rk1/rk1-ptp-class host/root/usr/lib/udev/rk1-dt-link \
	drivers/check_symbols.sh

export PYTHONDONTWRITEBYTECODE := 1

check:
	$(MAKE) -C dt OUT=$(OUT)/dt check
	$(MAKE) -C drivers BUILD=$(OUT)/drivers test
	for f in $(SHELL_FILES); do bash -n $$f || exit 1; done
	if command -v shellcheck >/dev/null; then shellcheck $(SHELL_FILES); else echo "shellcheck is not installed"; fi
	python3 -B host/tests/test_heat.py
	python3 -B host/tests/test_powerd.py
	RK1_DTB=$(OUT)/dt/test/rk-car-t4000.dtb python3 -B host/tests/test_host.py
	if [ $$(id -u) = 0 ]; then host/tests/check_config.sh; else echo "check_config.sh needs root"; fi

modules:
	$(MAKE) -C drivers BUILD=$(OUT)/drivers modules

.PHONY: check modules
