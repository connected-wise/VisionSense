# SPDX-License-Identifier: Apache-2.0
"""Flashing in the pod, without a kit: tools/service.py of the firmware RK-PWR and the service rk1-powerd against the simulated board.

The UART is a pseudo terminal and the service bus a pair of sockets. No CAN adapter, no module and no real board are involved. What the
real firmware answers is tested in firmware/rk-pwr/tests."""
import configparser
import importlib.machinery
import importlib.util
import os
import socket
import subprocess
import sys
import threading
import time

import pytest
from rk1_hw_sim import rk_proto as p
from rk1_hw_sim.boards import PowerBoard

KIT = os.path.join(os.path.dirname(os.path.realpath(__file__)), *['..'] * 4)
TOOL = os.path.join(KIT, 'firmware', 'rk-pwr', 'tools', 'service.py')
HOST = os.path.join(KIT, 'software', 'linux', 'host', 'root')
STATE, REASON, IN, RESULT = p.PowerState, p.PowerReason, p.PowerInputs, p.Result
pytestmark = pytest.mark.skipif(not os.path.isfile(TOOL), reason='firmware/rk-pwr is not here')


def load(name, path):
    sys.dont_write_bytecode = True
    loader = importlib.machinery.SourceFileLoader(name, path)
    module = importlib.util.module_from_spec(importlib.util.spec_from_loader(name, loader))
    loader.exec_module(module)
    return module


def wait(condition, limit=10.0):
    end = time.monotonic() + limit
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.01)
    return bool(condition())


@pytest.fixture
def board(tmp_path):
    b = PowerBoard(str(tmp_path / 'rk_pwr'))
    b.start_thread()
    yield b
    b.stop()


def kit_off(b):
    b.switch(False)
    assert wait(lambda: b.state == STATE.STANDBY)


def bus(b):
    """The service bus with a computer on it."""
    service = load('service', TOOL)
    b.can, computer = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    b.can.setblocking(False)
    link = service.Can.__new__(service.Can)
    link.sock, link.join = computer, service.rk.CanJoiner(service.rk.Board.PWR, False)
    return service, service.Board(link)


def inputs(b):
    """The bits of the next PWR_STATE."""
    seen, send = [], b.send

    def spy(m, *a, **k):
        if isinstance(m, p.PwrState):
            seen.append(m)
        send(m, *a, **k)
    b.send = spy
    assert wait(lambda: len(seen) > 1)
    b.send = send
    return IN(seen[-1].inputs)


def test_over_the_uart(board):
    """The way over J12: the tool waits, then the kit is switched on."""
    def tool(*words):
        return subprocess.run([sys.executable, TOOL, '--uart', board.pty.link, *words], capture_output=True, text=True, timeout=30)

    kit_off(board)
    hold = subprocess.Popen([sys.executable, TOOL, '--uart', board.pty.link, 'hold'], stdout=subprocess.PIPE, text=True)
    time.sleep(1.0)
    assert hold.poll() is None and board.hold_end is None       # nobody hears it
    board.switch(True)
    said = hold.communicate(timeout=30)[0]
    assert hold.returncode == 0 and 'the carrier is on and stays on' in said, said
    assert board.held()
    r = tool('status')
    assert r.stdout.startswith('SERVICE_HOLD, reason SERVICE_HOLD, step 4, 7') and 's left' in r.stdout, r
    assert set(board.outputs.values()) == {p.ChannelStatus.OFF, p.ChannelStatus.ON, p.ChannelStatus.NOT_FITTED}
    assert [c for c, s in board.outputs.items() if s == p.ChannelStatus.ON] == [p.Channel.CARRIER]
    assert tool('channel', '3', 'on').returncode == 0
    assert board.outputs[p.Channel(3)] == p.ChannelStatus.ON
    r = tool('hold')            # it is on already, and it does not get longer
    assert r.returncode == 0, r
    r = tool('end')             # the board cannot shut the new system down, so somebody has to do it first
    assert r.returncode == 1 and 'sudo poweroff' in r.stderr and board.held(), r
    assert tool('end', '--force').returncode == 0
    assert wait(lambda: board.state == STATE.RUNNING) and board.hold_end is None
    assert board.outputs[p.Channel.LIDAR_A] == p.ChannelStatus.ON
    r = tool('end')
    assert r.returncode == 1 and 'there is no hold to end' in r.stderr, r


def test_over_the_service_bus(board):
    service, computer = bus(board)
    said = []
    with pytest.raises(service.Failed, match='Switch the kit off first'):
        service.hold(computer, said.append)
    assert computer.ask(service.rk.ServiceHold(action=1)) == RESULT.NOT_ALLOWED
    kit_off(board)
    later = threading.Timer(0.7, board.switch, [True])
    later.start()
    s = service.hold(computer, said.append)
    assert said[0].startswith('asked') and 'stays on' in said[-1] and s.step == 4
    # The start has closed the service mode on the bus. In the hold it opens again.
    assert computer.ask(service.rk.ChannelSet(channel=0, action=1)) == RESULT.NOT_ALLOWED
    service.channel(computer, 0, True, said.append)
    assert computer.ask(service.rk.Reset(mode=1)) == RESULT.NOT_NOW
    service.end(computer, said.append)
    assert computer.wait(lambda s: s.state == STATE.RUNNING, 10)
    assert [e.value for _, _, e in board.events if e.code == 23] == [1, 2, 0]


def test_time_runs_out(board):
    service, computer = bus(board)
    board.HOLD_ASK = 0.5
    kit_off(board)
    assert computer.service() == RESULT.OK and computer.ask(service.rk.ServiceHold(action=1)) == RESULT.OK
    assert wait(lambda: board.state == STATE.STANDBY, 3) and not board.carrier      # asked, but nobody switched on
    board.HOLD_ASK = 600.0
    board.parameters[0x0111][1] = 1
    assert computer.ask(service.rk.ServiceHold(action=1)) == RESULT.OK
    board.switch(True)
    assert board.held()
    assert wait(lambda: board.state == STATE.STOPPING, 3) and board.reason == REASON.SERVICE_HOLD
    assert wait(lambda: board.state == STATE.RUNNING, 5)


def test_a_module_that_speaks(board):
    """No hold for a running kit, no motion and no sensor in the hold."""
    def ask(m):
        with board.lock:
            return board.command(m, 'uart')

    good = p.MESSAGES[0x50](state=1, flags=int(p.HostFlags.PERMIT_MOTION))
    board.other(good)
    assert inputs(board) & IN.MOTION_PERMITTED
    board.service['uart'] = time.monotonic() + 100
    assert ask(p.ServiceHold(action=1)) == RESULT.NOT_NOW
    board.switch(False)
    assert ask(p.Shutdown(action=p.ShutdownAction.POWER_OFF, timeout=60)) == RESULT.OK
    assert wait(lambda: board.state == STATE.STANDBY)
    board.hold_end = time.monotonic() + 600     # asked over the bus
    board.switch(True)
    board.other(good)
    assert not inputs(board) & (IN.MOTION_PERMITTED | IN.SERVICE_MODE)
    assert board.outputs[p.Channel.CAMERA_A] == p.ChannelStatus.OFF
    assert ask(p.ChannelSet(channel=0, action=1)) == RESULT.NOT_ALLOWED


def test_stop_loop(board):
    good = p.MESSAGES[0x50](state=1, flags=int(p.HostFlags.PERMIT_MOTION))
    board.other(good)
    assert inputs(board) & (IN.LOOP_CLOSED | IN.LOOP_SEEN | IN.MOTION_PERMITTED) == IN.LOOP_CLOSED | IN.LOOP_SEEN | IN.MOTION_PERMITTED
    board.loop = False
    assert inputs(board) & (IN.LOOP_CLOSED | IN.LOOP_SEEN | IN.MOTION_PERMITTED) == IN.LOOP_SEEN
    board.loop = True
    assert inputs(board) & IN.MOTION_PERMITTED
    assert [e.code for _, _, e in board.events] == [20, 21]
    board.set_fault(p.PowerFaults.FAN_1)
    assert not inputs(board) & IN.MOTION_PERMITTED
    board.set_fault(p.PowerFaults.FAN_1, False)
    # A kit without a stop switch: SUP_OK alone does not close the contact.
    board.loop, board.loop_seen = None, False
    assert not inputs(board) & (IN.LOOP_CLOSED | IN.LOOP_SEEN | IN.MOTION_PERMITTED)


class System:
    """Stands for the operating system of the module."""

    def __init__(self):
        self.offs, self.recorded = 0, None

    def power_off(self):
        self.offs += 1

    def __getattr__(self, name):
        return {'module': lambda: p.ModuleType.T4000, 'temperature': lambda: 40.0, 'power': lambda: 20.0, 'started': lambda: True,
                'stopping_for_good': lambda: False, 'modes': lambda: [(70, 1)], 'set_mode': lambda mode: True,
                'recording': lambda on: None, 'drive_temperature': lambda: 45.0, 'report': lambda *_: None, 'mode': lambda: 1}[name]


def test_new_system_in_the_hold(board):
    """The kit software is installed while the hold is on. The end of the hold then stops the system in order."""
    service, computer = bus(board)
    kit_off(board)
    assert computer.service() == RESULT.OK and computer.ask(service.rk.ServiceHold(action=1)) == RESULT.OK
    board.switch(True)
    sys.modules['rk_proto'] = p         # on the kit the generated module lies beside the program
    sys.path.insert(0, os.path.join(HOST, 'usr', 'lib', 'rk1'))
    conf = configparser.ConfigParser()
    conf.read(os.path.join(HOST, 'etc', 'rk1', 'host.conf'))
    conf['power'].update({'device': board.pty.link, 'link': board.pty.link + '_ros', 'ready_without_ros': 'yes'})
    system = System()
    daemon = load('rk1_powerd', os.path.join(HOST, 'usr', 'lib', 'rk1', 'rk1-powerd')).Daemon(conf['power'], system)
    thread = threading.Thread(target=daemon.run, daemon=True)
    thread.start()
    try:
        assert wait(lambda: board.host is not None)
        time.sleep(1.0)
        assert board.held() and system.offs == 0
        service.end(computer, lambda text: None)
        assert wait(lambda: system.offs == 1)
        assert board.shutdowns[0].action == p.ShutdownAction.POWER_OFF
        assert wait(lambda: board.state == STATE.RUNNING and board.hold_end is None)
    finally:
        daemon.running = False
        thread.join()
