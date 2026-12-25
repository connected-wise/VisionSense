#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Look every undefined symbol of the built modules up in the kernel sources.
# This replaces a missing Module.symvers on a machine without a full kernel
# build. It finds a wrong or not exported name. It cannot find a symbol that
# the kernel configuration leaves out.
#
# check_symbols.sh KERNEL_SRC NV_OOT module.ko...
set -eu
src=$1 oot=$2
shift 2
NM=${NM:-aarch64-linux-gnu-nm}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

# Compiler helpers and assembly functions are exported in other ways.
grep -rhoE 'EXPORT_(TRACEPOINT_SYMBOL|SYMBOL|PER_CPU_SYMBOL|STATIC_CALL)[A-Z_]*\((__)?[A-Za-z0-9_]+' \
	--include='*.c' --include='*.S' --include='*.h' \
	"$src/kernel" "$src/lib" "$src/mm" "$src/fs/sysfs" "$src/arch/arm64" \
	"$src/drivers/base" "$src/drivers/i2c" "$src/drivers/of" \
	"$src/drivers/regulator" "$src/drivers/media/v4l2-core" \
	"$oot/drivers/media" "$(dirname "$1")" |
	sed 's/.*(//' | sort -u >"$tmp/exported"
for ko in "$@"; do
	$NM --defined-only "$ko" | awk '{print $3}' |
		sed -n 's/^__ksymtab_//p' >>"$tmp/exported"
done
sort -u -o "$tmp/exported" "$tmp/exported"
bad=0
for ko in "$@"; do
	$NM -u "$ko" | awk '{print $2}' | sort -u >"$tmp/need"
	# Made by the build itself, or exported by a macro in drivers/base/core.c.
	comm -23 "$tmp/need" "$tmp/exported" |
		grep -vE '^(__this_module|_mcount|ftrace_.*|_dev_(err|warn|info|notice))$' >"$tmp/missing" || true
	n=$(wc -l <"$tmp/need")
	m=$(wc -l <"$tmp/missing")
	echo "$(basename "$ko"): $n symbols, $m without an export"
	sed 's/^/  /' "$tmp/missing"
	bad=$((bad + m))
done
[ "$bad" -eq 0 ]
