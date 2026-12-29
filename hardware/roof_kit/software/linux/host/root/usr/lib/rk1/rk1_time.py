# SPDX-License-Identifier: Apache-2.0
"""Time sentences of the ROS node rk_nav and the list of leap seconds. Used by rk1-ts2phc, rk1-time-ready and rk1-selftest."""
import calendar
import re
import socket
import time

SYSTEM_LIST = '/usr/share/zoneinfo/leap-seconds.list'      # of the Debian package tzdata
NAV = ('127.0.0.1', 10110)
NTP = 2208988800            # s from 1900, where the list counts from, to 1970
DAY = 86400
WARN_DAYS = 180
KEEP = 28                   # entries of the list since 1972, the length of the table inside linuxptp (from memory)
LAST_KNOWN = [(3692217600, 37)]     # 2017-01-01, if the system has no list


def checksum(body):
    x = 0
    for c in body.encode():
        x ^= c
    return x


def fields(line):
    """The parts of a good NMEA sentence, else an empty list."""
    m = re.fullmatch(r'\$([^*$]+)\*([0-9A-Fa-f]{2})', line.strip())
    return m[1].split(',') if m and int(m[2], 16) == checksum(m[1]) else []


def sentences(address=NAV, retry=1.0, quiet=5.0):
    """Sentences of rk_nav for ever, each as a list of its parts. An empty list tells that the node is not there or silent."""
    while True:
        try:
            with socket.create_connection(address, timeout=quiet) as s:
                rest = b''
                while data := s.recv(4096):
                    *lines, rest = (rest + data).split(b'\n')
                    for line in lines:
                        if part := fields(line.decode(errors='replace')):
                            yield part
        except OSError:
            pass
        yield []
        time.sleep(retry)


def utc_of(rmc):
    """UTC in s of a valid RMC sentence, else None."""
    try:
        if rmc[2] != 'A':
            return None
        t = time.strptime(rmc[9] + rmc[1][:6], '%d%m%y%H%M%S')
    except (IndexError, ValueError):
        return None
    return calendar.timegm(t)


def read_list(path=SYSTEM_LIST):
    """([(NTP second, TAI minus UTC)], end of its validity as UTC in s or None)"""
    entries, end = [], None
    try:
        with open(path, encoding='ascii', errors='replace') as f:
            for line in f:
                if m := re.match(r'#@\s+(\d+)', line):
                    end = int(m[1]) - NTP
                elif m := re.match(r'(\d+)\s+(\d+)', line):
                    entries.append((int(m[1]), int(m[2])))
    except OSError:
        pass
    return entries, end


def days_left(now, path=SYSTEM_LIST):
    """Days until the list of the system ends. Negative after that, None without a list."""
    end = read_list(path)[1]
    return None if end is None else (end - now) // DAY


def make_list(entries, end, now, offset, pending=0):
    """Brings the list in line with what the satellites say now. Returns (entries, end, True if something changed)."""
    out = list(entries) or list(LAST_KNOWN)
    if [o for t, o in out if t - NTP <= now][-1:] != [offset]:
        # When exactly it happened does not matter for the times from now on. It was at a change of the half-year.
        y, m = time.gmtime(now)[:2]
        start = calendar.timegm((y, 7 if m > 6 else 1, 1, 0, 0, 0)) + NTP
        out = [e for e in out if e[0] < start] + [(start, offset)]
    if pending:
        midnight = (now // DAY + 1) * DAY + NTP
        if (midnight, offset + pending) not in out:
            out = [e for e in out if e[0] < midnight] + [(midnight, offset + pending)]
    # The satellites announce a leap second about half a year before it. So today's word is good for the time of one run.
    new_end = end if end and end > now + 30 * DAY else now + 90 * DAY
    changed = out != list(entries) or new_end != end
    return out[-KEEP:], new_end, changed


def list_text(entries, end):
    return f'#@\t{end + NTP}\n' + ''.join(f'{t}\t{o}\n' for t, o in entries)
