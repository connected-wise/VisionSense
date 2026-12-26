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
  --cabin-port-ok   go on although your SSH session comes over the cabin port,
                    which gets a new name and a second address
  --root DIR        copy the files below DIR and leave the running system alone
  --remove          take everything out again and put the old files back
T
}

here=$(cd "$(dirname "$0")" && pwd)
proto=$here/../../../firmware/protocol/python/rk_proto.py
root='' modules='' dry=0 packages=1 remove=0 cabin_ok=0
while [ $# -gt 0 ]; do
	case $1 in
	--dry-run) dry=1 ;;
	--modules) modules=${2:?folder missing}; shift ;;
	--no-packages) packages=0 ;;
	--cabin-port-ok) cabin_ok=1 ;;
	--root) root=$(readlink -m "${2:?folder missing}"); shift ;;
	--remove) remove=1 ;;
	-h | --help) usage; exit 0 ;;
	*) usage >&2; exit 2 ;;
	esac
	shift
done
# The test sets RK1_LIVE together with --root and with stand-ins for the system programs.
live=${RK1_LIVE:-$([ -z "$root" ] && echo 1 || echo 0)}

units=(rk1-powerd rk1-switch rk1-ts2phc rk1-time-ready rk1-time-late rk1-ptp4l rk1-chrony rk1-can rk1-ros)
# These would steer the same clock, wait for ports without a cable, or drive
# the fan on J15 against the levels in the device tree.
rivals=(chrony systemd-timesyncd systemd-networkd-wait-online nvfancontrol)
needed=(chrony can-utils ethtool iproute2 iputils-ping linuxptp pciutils python3 tzdata tzdata-legacy util-linux v4l-utils)
state=/var/lib/rk1
list=$state/installed	# every file, written before it is copied
off=$state/disabled	# services that were on before
first=$state/original	# settings as they came, to see later if somebody changed them

run() {
	if [ $dry = 1 ]; then
		echo "would run: $*"
	else
		"$@"
	fi
}

system() {
	[ "$live" = 0 ] || run "$@"
}

stop() {
	echo "$*" >&2
	[ $dry = 1 ] || exit 1
}

# One line in a file, once.
note() {
	if [ $dry = 0 ] && ! grep -qsxF -- "$2" "$root$1"; then
		mkdir -p "$root$state"
		echo "$2" >>"$root$1"
	fi
}

# Copies one file. A foreign file with the same name is kept as .before-rk1.
# Settings that somebody changed stay, the new ones come beside them as .new.
put() {
	local from=$1 to=$2 mode=$3 target=$root$2
	if [ -e "$target" ] && [ ! -e "$target.before-rk1" ] && ! cmp -s "$from" "$target" && ! grep -qsxF -- "$to" "$root$list"; then
		run cp -a "$target" "$target.before-rk1"
	fi
	if [ -e "$target" ] && [[ $to == /etc/rk1/* ]] && grep -qsxF -- "$to" "$root$list" &&
		! cmp -s "$target" "$root$first$to" && ! cmp -s "$from" "$target"; then
		echo "$to was changed here and stays, see $to.new"
		run install -D -m "$mode" "$from" "$target.new"
		return
	fi
	note "$list" "$to"
	if [[ $to == /etc/rk1/* ]]; then
		run install -D -m 644 "$from" "$root$first$to"
	fi
	if ! cmp -s "$from" "$target"; then
		echo "$to"
		run install -D -m "$mode" "$from" "$target"
	fi
}

files() {
	(cd "$here/root" && find . -type f ! -name '*.pyc' -printf '/%P\n' | sort)
}

# The network interface of the SSH session that runs this, also below sudo.
ssh_port() {
	local pid=$$ from=${SSH_CONNECTION:-} address
	while [ -z "$from" ] && [ "$pid" -gt 1 ]; do
		from=$(tr '\0' '\n' 2>/dev/null <"/proc/$pid/environ" | sed -n 's/^SSH_CONNECTION=//p') || true
		pid=$(sed 's/.*) . //; s/ .*//' "/proc/$pid/stat")
	done
	read -r _ _ address _ <<<"$from" || true
	[ -z "${address:-}" ] || ip -o address show | awk -v a="${address%%%*}" '{split($4, x, "/"); if (x[1] == a) print $2}' | head -1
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
	for s in "${units[@]}"; do
		system systemctl disable --now "$s.service" || true
	done
	while read -r f; do
		if [[ $f == /etc/rk1/* ]] && [ -e "$root$f" ] && ! cmp -s "$root$f" "$root$first$f"; then
			echo "$f was changed here, it is now $f.saved"
			run mv "$root$f" "$root$f.saved"
		fi
		run rm -f "$root$f" "$root$f.new"
		if [ -e "$root$f.before-rk1" ]; then
			run mv "$root$f.before-rk1" "$root$f"
		fi
	done <"$root$list"
	system systemctl daemon-reload
	system udevadm control --reload
	back=()
	if [ -e "$root$off" ]; then
		while read -r s; do
			# The package chrony replaces systemd-timesyncd. One of them must set the clock.
			if [ "$s" = systemd-timesyncd ] && [ "$live" = 1 ] && ! systemctl cat "$s.service" >/dev/null 2>&1; then
				s=chrony
			fi
			back+=("$s")
			system systemctl enable "$s.service" || echo "$s cannot be switched on" >&2
			system systemctl start --no-block "$s.service" || true
		done <"$root$off"
	fi
	run rm -rf "$root$state"
	cat <<T
Removed. On again: ${back[*]:-no service}. Not undone: the packages.

WARNING: nothing answers RK-PWR now. It switches the computer off and on again
180 s after each start, three times, and then leaves it off. Do not run this
computer on RK-PWR without rk1-powerd, or feed RK-CAR from a bench supply.
See "Work without the power service" in software/linux/README.md.
T
	exit 0
fi

# --- Checks. All of them before the first change.
if [ "$live" = 1 ]; then
	grep -qs 'R39' "$root/etc/nv_tegra_release" || stop "this is not Jetson Linux R39"
	if ! grep -qs 'rk1,rk-car' "$root/proc/device-tree/compatible"; then
		echo "warning: the device tree is not the one of RK-CAR, see README.md" >&2
	fi
fi
# Also in a dry run on a PC: it shows whether the copy is complete.
if [ ! -f "$proto" ]; then
	echo "$proto is missing. Copy the whole folder roof_kit, not only software/linux" >&2
	exit 1
fi
if [ -n "$modules" ]; then
	for m in rk_gmsl rk_isx031; do
		[ -f "$modules/$m.ko" ] || { echo "$modules/$m.ko is missing" >&2; exit 1; }
	done
	kernel=$(modinfo -F vermagic "$modules/rk_gmsl.ko" | cut -d' ' -f1)
	if [ "$live" = 1 ] && [ "$kernel" != "$(uname -r)" ]; then
		stop "the modules are for kernel $kernel, this one is $(uname -r)"
	fi
fi
if [ "$live" = 1 ]; then
	port=$(ssh_port)
	cabin=$(sed -n 's/^Path=platform-//p' "$here/root/etc/systemd/network/10-uplink0.link")
	cat <<'T'
After the next restart the cabin port has the name uplink0. It takes an address
by DHCP if the cabin network gives one, and it always has 192.168.61.1/24. An
address that somebody set by hand on this port is no longer used.
Ways back in: a computer with 192.168.61.2/24 on the same cable, or the console
on J7 of RK-CAR with 115200 baud.
T
	if [ -n "$port" ] && [ "$(basename "$(readlink -f "$root/sys/class/net/$port/device")")" = "$cabin" ]; then
		echo "Your SSH session comes over this port ($port)."
		[ $cabin_ok = 1 ] || stop "Nothing is changed. Go on with --cabin-port-ok when one of the ways back is ready"
	fi
fi

# --- Changes
if [ "$live" = 1 ]; then
	for s in "${rivals[@]}"; do
		if systemctl is-enabled --quiet "$s.service" 2>/dev/null; then
			note "$off" "$s"
		fi
	done
fi
# Without a network the files and rk1-powerd still go in, because RK-PWR waits only 180 s for them.
missing=0
if [ $packages = 1 ]; then
	system apt-get update || echo "apt-get update failed, going on with the old lists" >&2
	system apt-get install -y "${needed[@]}" || missing=1
fi
while read -r f; do
	mode=644
	if [ -x "$here/root$f" ]; then
		mode=755
	fi
	put "$here/root$f" "$f" $mode
done < <(files)
put "$proto" /usr/lib/rk1/rk_proto.py 644
for tool in rk1-selftest rk1-switch; do
	note "$list" /usr/sbin/$tool
	run mkdir -p "$root/usr/sbin"
	run ln -sfn ../lib/rk1/$tool "$root/usr/sbin/$tool"
done
if [ -n "$modules" ]; then
	for m in rk_gmsl rk_isx031; do
		put "$modules/$m.ko" "/lib/modules/$kernel/updates/rk1/$m.ko" 644
	done
	system depmod -a "$kernel"
fi

system systemctl daemon-reload
for s in "${rivals[@]}"; do
	if [ "$live" = 1 ] && systemctl cat "$s.service" >/dev/null 2>&1; then
		run systemctl disable --now "$s.service"
	fi
done
system systemctl enable systemd-networkd.service "${units[@]/%/.service}"
system udevadm control --reload
# RK-PWR switches a silent computer off after 180 s, so its service must not wait for the restart.
system udevadm trigger --action=add --subsystem-match=tty
system systemctl start --no-block rk1-powerd.service
if [ -e "$root/etc/rk1/host.conf.saved" ]; then
	echo "Your settings of an earlier installation are in /etc/rk1/host.conf.saved"
fi
echo "Set the ROS workspace in /etc/rk1/host.conf, section [ros]. Without it the clocks get no GNSS time."
if [ $missing = 1 ]; then
	echo "The files are in and rk1-powerd starts, but packages are missing. Run install.sh again with a network" >&2
	exit 1
fi
echo "Restart the kit, then run: sudo rk1-selftest"
