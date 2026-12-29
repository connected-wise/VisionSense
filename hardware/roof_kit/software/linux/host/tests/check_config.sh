#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Gives the settings to the programs that will read them. Needs root, because
# it works in private mount and network namespaces. All its files are on a
# tmpfs in there, so nothing stays on the machine.
# Programs that are not installed are skipped. To use unpacked packages:
#   TOOLS=/folder/with/usr ./check_config.sh
set -uo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if [ "${1:-}" != inside ]; then
	exec unshare -mn "$0" inside
fi
if [ -n "${TOOLS:-}" ]; then
	PATH=$TOOLS/usr/sbin:$TOOLS/usr/bin:$PATH
fi
PATH=$PATH:/usr/lib/systemd
bad=0
result() { # name, 0 if good, text
	if [ "$2" = 0 ]; then
		echo "PASS  $1"
	else
		echo "FAIL  $1"
		head -8 <<<"$3"
		bad=1
	fi
}
have() {
	command -v "$1" >/dev/null && return
	echo "SKIP  $2: $1 is not installed"
	return 1
}

mount -t tmpfs tmpfs /run || exit 1
mkdir -p /run/tmp /run/systemd/netif/links
export TMPDIR=/run/tmp
kit=/run/kit
"$here/../install.sh" --root $kit >/dev/null || exit 1

# Stands for the ROS node rk_nav. RK-NAV knows one leap second more than the
# list of the system, so the list that ts2phc gets is a new one.
python3 - "$here/../root/usr/lib/rk1" <<'EOF_NAV' &
import socket, sys, time
sys.path.insert(0, sys.argv[1])
sys.dont_write_bytecode = True
import rk1_time
s = socket.create_server(('127.0.0.1', 10110))
while True:
    c, _ = s.accept()
    for body in ('GNRMC,101112.00,A,,,,,,,251240,,,A', 'PRK1T,38,A,0,A'):
        c.sendall(f'${body}*{rk1_time.checksum(body):02X}\r\n'.encode())
EOF_NAV
nav=$!
python3 -c "import fcntl, socket, struct; fcntl.ioctl(socket.socket(), 0x8914, struct.pack('16sH', b'lo', 0x1041))"
for p in ts2phc ptp4l; do
	have $p "$p-rk1.conf" || continue
	run=$p
	[ $p = ptp4l ] || run=$kit/usr/lib/rk1/rk1-ts2phc
	out=$(timeout 5 "$run" -f "$kit/etc/linuxptp/$p-rk1.conf" 2>&1)
	# The file is good if the program gets as far as the port, which is not here.
	grep -q 'No such device' <<<"$out" &&
		! grep -qiE 'unknown option|out of range|failed to parse|line [0-9]+' <<<"$out"
	result "$p-rk1.conf" $? "$out"
done
kill $nav
if have ts2phc "leap second list"; then
	grep -q '	38$' /run/rk1/leap-seconds.list
	result "leap second list from RK-NAV" $? "$(cat /run/rk1/leap-seconds.list)"
fi
if have chronyd rk1.conf; then
	out=$(chronyd -p -f "$kit/etc/chrony/rk1.conf" 2>&1)
	result "chrony rk1.conf" $? "$out"
fi
if have systemd-analyze services; then
	out=$(SYSTEMD_UNIT_PATH=$kit/usr/lib/systemd/system: \
		systemd-analyze verify $kit/usr/lib/systemd/system/rk1-*.service 2>&1 |
		grep -v 'is not executable: No such file')
	[ -z "$out" ]
	result "services" $? "$out"
fi
if have udevadm 70-rk1.rules; then
	out=$(udevadm verify $kit/usr/lib/udev/rules.d/70-rk1.rules 2>&1)
	result "70-rk1.rules" $? "$out"
fi

mount --bind $kit/etc/systemd/network /etc/systemd/network || exit 1
if have udevadm "link files"; then
	out=$(SYSTEMD_LOG_LEVEL=debug udevadm test-builtin net_setup_link /sys/class/net/lo 2>&1 |
		grep /etc/systemd/network/)
	[ "$(grep -c '^Parsed configuration file' <<<"$out")" = 7 ] && ! grep -qv '^Parsed' <<<"$out"
	result "7 link files" $? "$out"
fi
networkd_errors() {
	SYSTEMD_LOG_LEVEL=debug SYSTEMD_LOG_TARGET=console timeout 2 systemd-networkd 2>&1 |
		grep '/etc/systemd/network/.*:[0-9]'
}
if have systemd-networkd "network files"; then
	out=$(networkd_errors)
	# The second run proves that an error would show.
	echo 'Nonsense=1' >>/etc/systemd/network/20-sens0.network
	[ -z "$out" ] && grep -q Nonsense <<<"$(networkd_errors)"
	result "7 network files" $? "$out"
fi
if have pmc rk1-ptp-class && have ptp4l rk1-ptp-class; then
	conf=$kit/etc/linuxptp/ptp4l-rk1.conf
	sed -i 's/^time_stamping .*/time_stamping software/; s/^\[sens0\]/free_running 1\n[lo]/' $conf
	timeout 8 ptp4l -f $conf >/dev/null 2>&1 &
	sleep 1
	out=$(for c in locked holdover free; do RK1_PTP_CONF=$conf $kit/usr/lib/rk1/rk1-ptp-class $c; done 2>&1 |
		grep -E 'clockClass|timeTraceable' | tr -s '\t ' ' ' | tr -d '\n')
	[ "$out" = ' clockClass 6 timeTraceable 1 clockClass 7 timeTraceable 1 clockClass 248 timeTraceable 0' ]
	result "rk1-ptp-class with a running ptp4l" $? "$out"
	wait
fi
exit $bad
