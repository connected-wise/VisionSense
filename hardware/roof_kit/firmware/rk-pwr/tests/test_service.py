#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The two links of tools/service.py against a small stand-in for the board: a pseudo terminal for the UART and a pair of sockets for the
CAN bus. What the real program answers is tested in test_images.py. No CAN adapter and no real bus are involved."""
import os
import pty
import socket
import struct
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import service                                                                        # noqa: E402
import rk_proto as rk                                                                 # noqa: E402


class StandIn(threading.Thread):
    """Answers every second time only, as a board that sleeps or a link that loses frames."""

    def __init__(self, read, write, results):
        super().__init__(daemon=True)
        self.current = 3500                                                          # mA, of the carrier
        self.read, self.write, self.results, self.got, self.held, self.seq = read, write, results, [], False, 0
        self.lock, self.over = threading.Lock(), False

    def send(self, m):
        with self.lock:
            self.seq += 1
            if not self.over:
                self.write(rk.Frame(m.ID, self.seq, 0, m.pack()))

    def stop(self):
        with self.lock:
            self.over = True                                                         # before the link goes away

    def state(self):
        while not self.over:
            self.send(rk.PwrState(state=6 if self.held else 1, reason=15, inputs=0, faults=0, faults_latched=0, timer=7180, step=4 * self.held, carrier_restarts=0))
            self.send(rk.PwrChannels(channel=[(self.current if c == rk.Channel.CARRIER else 0, 0) for c in range(13)]))
            time.sleep(0.05)

    def run(self):
        threading.Thread(target=self.state, daemon=True).start()
        while True:
            for frame in self.read():
                self.got.append(frame)
                if len(self.got) % 2:
                    continue
                m = frame.message()
                result = self.results.get(type(m), rk.Result.OK)
                if isinstance(m, rk.ServiceHold) and result == rk.Result.OK:
                    self.held = m.action == rk.HoldAction.START
                self.send(rk.Ack(acked_type=frame.type, result=result, acked_seq=frame.seq))


def uart(results):
    board, computer = pty.openpty()
    link, rx = service.Uart(os.ttyname(computer)), rk.Receiver()
    return link, StandIn(lambda: rx.push(os.read(board, 4096)), lambda f: os.write(board, f.wire()), results)


def can(results):
    board, computer = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    link, join = service.Can.__new__(service.Can), rk.CanJoiner(rk.Board.PWR, True)
    link.sock, link.join = computer, rk.CanJoiner(rk.Board.PWR, False)

    def read():
        raw = board.recv(100)
        assert len(raw) == 72, 'struct canfd_frame'
        ident, size, flags = struct.unpack_from('=IBB', raw)
        assert ident >> 29 == 4 and flags & 1, 'extended identifier, fast data'
        frame = join.push(ident & 0x1FFFFFFF, raw[8:8 + size])
        return [frame] if frame else []

    def write(frame):
        for ident, data in rk.can_split(frame, rk.Board.PWR, False):
            board.send(struct.pack('=IBB2x64s', ident | 1 << 31, len(data), 5, data))
    return link, StandIn(read, write, results)


def refused(run, link, other, word):
    try:
        run(service.Board(link))
    except service.Failed as e:
        assert word in str(e), e
    else:
        raise AssertionError('not refused')
    other.stop()


def main():
    for make in (uart, can):
        link, other = make({})
        other.start()
        board, said = service.Board(link), []
        state = service.hold(board, said.append)
        assert state.state == rk.PowerState.SERVICE_HOLD and 'stays on' in said[-1], said
        service.channel(board, 3, True, said.append)
        if link.uart:                                                                # the board cannot ask the module to stop
            try:
                service.end(board, said.append)
            except service.Failed as e:
                assert 'poweroff' in str(e) and '3.5 A' in str(e) and '--force' in str(e), e
            else:
                raise AssertionError('END with a running module is not refused')
            assert other.held and rk.HoldAction.END not in [f.message().action for f in other.got if isinstance(f.message(), rk.ServiceHold)]
            other.current = 80
        service.end(board, said.append)
        assert not other.held and board.wait(lambda s: service.text(s).startswith('STANDBY'), 4)
        other.stop()
        kinds = [type(f.message()) for f in other.got]
        assert {rk.Service, rk.ServiceHold, rk.ChannelSet} == set(kinds) - {rk.Get}, kinds
        for command, result, run, word in ((rk.Service, rk.Result.NOT_NOW, service.hold, 'Switch the kit off'),
                                           (rk.ServiceHold, rk.Result.NOT_NOW, service.hold, 'NOT_NOW'),
                                           (rk.ServiceHold, rk.Result.NOT_NOW, lambda b: service.end(b, force=True), 'no hold'),
                                           (rk.Service, rk.Result.NOT_ALLOWED, lambda b: service.channel(b, 0, False), 'NOT_ALLOWED')):
            link, other = make({command: result})
            other.start()
            refused(run, link, other, word)
        link, other = make({})
        refused(service.end, link, other, 'no answer')
    link, other = uart({})
    other.start()
    service.end(service.Board(link), lambda t: None, True)                            # a module in recovery mode cannot be shut down
    other.stop()
    assert other.got[-1].message().action == rk.HoldAction.END
    print('PASS test_service')


if __name__ == '__main__':
    main()
