#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Installs the host files of the RK1 kit on a module with Jetson Linux R39.2.
set -euo pipefail

usage() {
	cat <<'T'
sudo ./install.sh [options]
  --dry-run         show every step, change nothing
  --modules DIR     also install rk_gmsl.ko and rk_isx031.ko from this folder
  --no-packages     do not call apt-get
  --root DIR        copy the files below DIR and leave the running system alone
  --remove          take everything out again and put the old files back
T
}

here=$(cd "$(dirname "$0")" && pwd)
proto=$here/../../../firmware/protocol/python/rk_proto.py
root='' modules='' dry=0 packages=1 remove=0
while [ $# -gt 0 ]; do
	case $1 in
	--dry-run) dry=1 ;;
	--modules) modules=${2:?folder missing}; shift ;;
	--no-packages) packages=0 ;;
	--root) root=$(readlink -m "${2:?folder missing}"); shift ;;
	--remove) remove=1 ;;
	-h | --help) usage; exit 0 ;;
	*) usage >&2; exit 2 ;;
	esac
	shift
done

units=(rk1-powerd rk1-switch rk1-ts2phc rk1-time-ready rk1-ptp4l rk1-chrony rk1-can)
# These would steer the same clock, wait for ports without a cable, or drive a
# fan that the pod does not have. RK-PWR runs the fans.
rivals=(chrony systemd-timesyncd systemd-networkd-wait-online nvfancontrol)
needed=(chrony can-utils ethtool iproute2 iputils-ping linuxptp pciutils python3 tzdata-legacy v4l-utils)

run() {
	if [ $dry = 1 ]; then
		echo "would run: $*"
	else
		"$@"
	fi
}

# The running system: only without --root.
system() {
	[ -n "$root" ] || run "$@"
}

# Copies one file. A foreign file with the same name is kept as .before-rk1.
# Settings that somebody changed stay, the new ones come beside them as .new.
put() {
	local from=$1 to=$2 mode=$3 target=$root$2
	if [ -e "$target" ] && cmp -s "$from" "$target"; then
		return
	fi
	if [ -e "$target" ] && [[ $to == /etc/rk1/* ]]; then
		echo "$to was changed here and stays, see $to.new"
		target=$target.new
	elif [ -e "$target" ] && [ ! -e "$target.before-rk1" ] && ! grep -qs "^$to$" "$root$list"; then
		run cp -a "$target" "$target.before-rk1"
	fi
	echo "$to"
	run install -D -m "$mode" "$from" "$target"
}

list=/var/lib/rk1/installed
files() {
	(cd "$here/root" && find . -type f ! -name '*.pyc' -printf '/%P\n' | sort)
}

if [ $dry = 0 ] && [ -z "$root" ] && [ "$(id -u)" != 0 ]; then
	echo "needs root, or use --dry-run" >&2
	exit 1
fi

if [ $remove = 1 ]; then
	if [ ! -e "$root$list" ]; then
		echo "nothing is installed" >&2
		exit 1
	fi
	system systemctl disable --now "${units[@]/%/.service}"
	while read -r f; do
		run rm -f "$root$f"
		if [ -e "$root$f.before-rk1" ]; then
			run mv "$root$f.before-rk1" "$root$f"
		fi
	done <"$root$list"
	run rm -f "$root$list"
	system systemctl daemon-reload
	system udevadm control --reload
	echo "Removed. Not undone: packages, and the services ${rivals[*]} stay off."
	exit 0
fi

if [ -z "$root" ]; then
	if ! grep -qs 'R39' /etc/nv_tegra_release; then
		echo "warning: this is not Jetson Linux R39" >&2
		[ $dry = 1 ] || exit 1
	fi
	if ! grep -qs 'rk1,rk-car' /proc/device-tree/compatible; then
		echo "warning: the device tree is not the one of RK-CAR, see README.md" >&2
	fi
fi

if [ $packages = 1 ] && [ -z "$root" ]; then
	run apt-get install -y "${needed[@]}"
fi

new=$(mktemp)
trap 'rm -f "$new"' EXIT
while read -r f; do
	mode=644
	if [ -x "$here/root$f" ]; then
		mode=755
	fi
	put "$here/root$f" "$f" $mode
	echo "$f" >>"$new"
done < <(files)
put "$proto" /usr/lib/rk1/rk_proto.py 644
echo /usr/lib/rk1/rk_proto.py >>"$new"
for tool in rk1-selftest rk1-switch; do
	run mkdir -p "$root/usr/sbin"
	run ln -sfn ../lib/rk1/$tool "$root/usr/sbin/$tool"
	echo /usr/sbin/$tool >>"$new"
done

if [ -n "$modules" ]; then
	kernel=$(modinfo -F vermagic "$modules/rk_gmsl.ko" | cut -d' ' -f1)
	if [ -z "$root" ] && [ "$kernel" != "$(uname -r)" ]; then
		echo "the modules are for kernel $kernel, this one is $(uname -r)" >&2
		[ $dry = 1 ] || exit 1
	fi
	for m in rk_gmsl rk_isx031; do
		put "$modules/$m.ko" "/lib/modules/$kernel/updates/rk1/$m.ko" 644
		echo "/lib/modules/$kernel/updates/rk1/$m.ko" >>"$new"
	done
	system depmod -a "$kernel"
fi
run install -D -m 644 "$new" "$root$list"

system systemctl daemon-reload
for s in "${rivals[@]}"; do
	if [ -z "$root" ] && systemctl cat "$s.service" >/dev/null 2>&1; then
		run systemctl disable --now "$s.service"
	fi
done
system systemctl enable systemd-networkd.service "${units[@]/%/.service}"
system udevadm control --reload
echo "Restart the kit, then run: sudo rk1-selftest"
