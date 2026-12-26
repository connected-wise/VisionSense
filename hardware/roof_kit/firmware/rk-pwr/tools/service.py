#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Service hold of RK-PWR from a computer: keeps the carrier on while the module is flashed. The rules and the steps are in ../README.md.

  service.py LINK status            shows the state of the board
  service.py LINK hold              opens service mode, asks for the hold and waits until the carrier is on
  service.py LINK end               ends the hold. The kit shuts down in order and starts again normally. On J12 shut the module down by hand
                                    before. Without that the tool refuses, --force does it all the same, for a module without a system
  service.py LINK channel N on|off  one sensor output, 0 to 9

LINK is --can can0 for the service bus, connector J11, or --uart /dev/ttyUSB0 for connector J12 in the place of RK-NET. Both need Linux.
The CAN interface must be up:  ip link set can0 up type can bitrate 500000 dbitrate 2000000 fd on"""
import argparse
import os
import select
import socket
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'protocol' / 'python'))
import rk_proto as rk                                                                 # noqa: E402

KEY = 0x4B523153                                                                     # against accidents, see SERVICE in PROTOCOL.md
CAN_FRAME = struct.Struct('=IBB2x64s')                                               # struct canfd_frame of Linux
CAN_EFF, CAN_BRS, CAN_FDF = 0x80000000, 1, 4
SERVICE_S = 3600
RUNS = 300                                                                           # mA of the carrier, I_CAR_LOW in src/pwr.h


class Failed(Exception):
    pass


class Can:
    """Service bus over SocketCAN."""
    uart = False

    def __init__(self, name):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        self.sock.bind((name,))
        self.join = rk.CanJoiner(rk.Board.PWR, False)

    def write(self, frame):
        for ident, data in rk.can_split(frame, rk.Board.PWR, True):
            self.sock.send(CAN_FRAME.pack(ident | CAN_EFF, len(data), CAN_BRS | CAN_FDF, data))

    def read(self, seconds):
        if not select.select([self.sock], [], [], seconds)[0]:
            return []
        ident, size, _, data = CAN_FRAME.unpack(self.sock.recv(CAN_FRAME.size).ljust(CAN_FRAME.size, b'\0'))
        frame = self.join.push(ident & 0x1FFFFFFF, data[:size]) if ident & CAN_EFF else None
        return [frame] if frame else []

    def now(self):
        return time.monotonic()


class Uart:
    """Connector J12 with an adapter for 3.3 V."""
    uart = True

    def __init__(self, path):
        import termios
        import tty
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        tty.setraw(self.fd)
        mode = termios.tcgetattr(self.fd)
        mode[4] = mode[5] = getattr(termios, f'B{rk.BAUD}')
        termios.tcsetattr(self.fd, termios.TCSANOW, mode)
        self.rx = rk.Receiver()

    def write(self, frame):
        os.write(self.fd, frame.wire())

    def read(self, seconds):
        return self.rx.push(os.read(self.fd, 4096)) if select.select([self.fd], [], [], seconds)[0] else []

    def now(self):
        return time.monotonic()


class Board:
    """Commands over one link. A link has write(frame), read(seconds) that gives frames, now() and uart."""

    def __init__(self, link):
        self.link, self.seq, self.state, self.carrier = link, int.from_bytes(os.urandom(2), 'little'), None, None

    def ask(self, m, seconds=2.0):
        """Sends the command until its ACK comes. None: no answer. A sleeping board wakes up with the first frame and loses it."""
        self.seq = self.seq + 1 & 0xFFFF
        frame, end, again = rk.Frame(m.ID, self.seq, 0, m.pack()), self.link.now() + seconds, 0
        while self.link.now() < end:
            if self.link.now() >= again:
                self.link.write(frame)
                again = self.link.now() + 0.2
            for m in self.messages(0.02):
                if isinstance(m, rk.Ack) and m.acked_seq == self.seq:
                    return rk.Result(m.result)
        return None

    def messages(self, seconds):
        out = []
        for frame in self.link.read(seconds):
            try:
                m = frame.message()
            except rk.ProtocolError:
                continue                                                             # from a board with another schema
            if isinstance(m, rk.PwrState):
                self.state = m
            if isinstance(m, rk.PwrChannels):
                self.carrier = m.channel[rk.Channel.CARRIER][0]
            out.append(m)
        return out

    def wait(self, what, seconds):
        """Waits for a PWR_STATE that fits. It comes once per second."""
        end, self.state = self.link.now() + seconds, None
        while self.link.now() < end:
            self.messages(0.05)
            if self.state is not None and what(self.state):
                return self.state
        return None

    def service(self, seconds=2.0):
        return self.ask(rk.Service(mode=1, timeout_s=SERVICE_S, key=KEY), seconds)


def text(s):
    left = '' if s.timer == 0xFFFF else f', {s.timer} s left'
    faults = f', faults {rk.PowerFaults(s.faults)!r}' if s.faults else ''
    return f'{rk.PowerState(s.state).name}, reason {rk.PowerReason(s.reason).name}, step {s.step}{left}{faults}'


def status(board):
    s = board.wait(lambda s: True, 4)
    if s is None:
        board.ask(rk.Get(type=rk.PwrState.ID), 1)                                     # it may sleep
        s = board.wait(lambda s: True, 4)
    if s is None:
        raise Failed('no message from the board. On J12 it only talks while the carrier is on')
    return s


def hold(board, say=print, seconds=180):
    """On the UART the board only listens while the carrier is on, and a module that does not run gives it about 11 s in each try."""
    link, end = board.link, board.link.now() + seconds
    if link.uart:
        say('waiting for the carrier. Switch the kit on now')
    while True:
        r = board.service(1.0)
        if r == rk.Result.NOT_NOW:
            raise Failed('NOT_NOW: the carrier is on. Switch the kit off first, see the README')
        if r == rk.Result.OK:
            r = board.ask(rk.ServiceHold(action=rk.HoldAction.START))
            if r == rk.Result.OK or (r == rk.Result.NOT_NOW and status(board).state == rk.PowerState.SERVICE_HOLD):
                break                                                                # the second case: it is on already
            if r is not None:
                raise Failed(f'{r.name}: the board does not allow a hold now, see the README')
        if link.now() > end:
            raise Failed('no answer from the board')
    s = board.wait(lambda s: s.state == rk.PowerState.SERVICE_HOLD, 5)
    if s is not None and s.step == 0:
        say('asked. Now the kit must start: switch on, ignition on. The request ends after 10 minutes')
        s = board.wait(lambda s: s.state != rk.PowerState.SERVICE_HOLD or s.step >= 3, 660)
    if s is None or s.state != rk.PowerState.SERVICE_HOLD:
        raise Failed('the hold did not start: ' + (text(s) if s else 'no message from the board'))
    say('the carrier is on and stays on. ' + text(s))
    return s


def end(board, say=print, force=False):
    """On J12 the adapter has the place of the module. RK-PWR can ask nobody to shut down then, and cuts the power after 60 s."""
    if board.link.uart and not force:
        board.carrier = None
        s = board.wait(lambda s: board.carrier is not None, 4)
        if s is not None and s.state == rk.PowerState.SERVICE_HOLD and board.carrier >= RUNS:
            raise Failed(f'the carrier draws {board.carrier / 1000:.1f} A, so the module still runs. On J12 the board cannot ask it to stop, and the '
                         'power would go off after 60 s. Shut it down first: sudo poweroff. For a module without a system: end --force')
    for m in (rk.Service(mode=1, timeout_s=SERVICE_S, key=KEY), rk.ServiceHold(action=rk.HoldAction.END)):
        r = board.ask(m)
        if r != rk.Result.OK:
            raise Failed('no answer from the board' if r is None else f'{r.name}: there is no hold to end')
    say('the hold ends. The kit shuts down, then it starts normally')


def channel(board, number, on, say=print):
    r = board.service()
    if r == rk.Result.OK:
        r = board.ask(rk.ChannelSet(channel=number, action=rk.ChannelAction.ON if on else rk.ChannelAction.OFF))
    if r != rk.Result.OK:
        raise Failed('no answer from the board' if r is None else f'{r.name}')
    say(f'output {number} {"on" if on else "off"}')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    link = p.add_mutually_exclusive_group(required=True)
    link.add_argument('--can', metavar='NAME')
    link.add_argument('--uart', metavar='DEVICE')
    sub = p.add_subparsers(dest='what', required=True)
    for name in ('status', 'hold', 'end'):
        s = sub.add_parser(name)
    s.add_argument('--force', action='store_true')
    c = sub.add_parser('channel')
    c.add_argument('number', type=int, choices=range(10))
    c.add_argument('level', choices=('on', 'off'))
    a = p.parse_args()
    try:
        board = Board(Can(a.can) if a.can else Uart(a.uart))
        if a.what == 'status':
            print(text(status(board)))
        elif a.what == 'channel':
            channel(board, a.number, a.level == 'on')
        elif a.what == 'hold':
            hold(board)
        else:
            end(board, force=a.force)
    except (Failed, OSError) as e:
        sys.exit(f'{e}')


if __name__ == '__main__':
    main()
