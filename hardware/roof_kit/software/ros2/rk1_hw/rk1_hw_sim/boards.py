# SPDX-License-Identifier: Apache-2.0
"""Simulated boards. They speak the protocol of firmware/protocol over a pseudo terminal.

This checks the host software against the protocol. It says nothing about the real boards.
"""
import math
import os
import select
import threading
import time
import tty

from . import rk_proto as p

TAI_MINUS_UTC = 37

# rk_proto.py uses the names Event and HostState twice, first for the enum and then for the message. These are the enum values.
EVENT_START = 1
EVENT_SHUTDOWN_REQUEST = 22
HOST_STOPPING = 3


def tai_ns():
    return time.time_ns() + TAI_MINUS_UTC * 10**9


class Pty:
    """A pseudo terminal with a fixed link name. unplug() and plug() play a device that goes away."""

    def __init__(self, link):
        self.link = link
        self.master = None
        self.plug()

    def plug(self):
        self.master, slave = os.openpty()
        tty.setraw(slave)
        os.set_blocking(self.master, False)
        name = os.ttyname(slave)
        self.slave = slave    # kept open, so that reading does not fail while the node has the device closed
        temporary = f'{self.link}.new'
        if os.path.lexists(temporary):
            os.unlink(temporary)
        os.symlink(name, temporary)
        os.replace(temporary, self.link)

    def unplug(self):
        if self.master is None:
            return
        if os.path.lexists(self.link):
            os.unlink(self.link)
        os.close(self.slave)
        os.close(self.master)
        self.master = None

    def read(self):
        if self.master is None:
            return b''
        try:
            return os.read(self.master, 4096)
        except (BlockingIOError, OSError):
            return b''

    def write(self, data):
        if self.master is None:
            return False
        try:
            return os.write(self.master, data) == len(data)
        except (BlockingIOError, OSError):
            return False


class Board:
    """What both boards have in common."""
    BOARD = None

    def __init__(self, link):
        self.pty = Pty(link)
        self.rx = p.Receiver()
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.jobs = []                  # [period in s, next time, function]
        self.received = []              # (frame type, message) of everything the host sent
        self.commands = {}              # (type, seq) -> (time, result), as in the firmware
        self.drop_acks = 0              # answers to swallow
        self.damage = 0                 # frames to damage
        self.drop = 0                   # frames to leave out, their numbers are used up
        self.silent = False
        self.schema = p.SCHEMA
        self.parameters = {v[0]: [v[1], p.param_bits(v[1], v[2]), True] for v in p.PARAMETERS.values()}
        self.events = []
        self.restart()
        self.every(1.0, self.heartbeat)
        self.every(10.0, self.info)

    # ---- time and sending
    def restart(self):
        """A new start of the board: the clock begins at zero again."""
        with self.lock:
            self.start = time.monotonic_ns()
            self.seq = 0
            self.boots = getattr(self, 'boots', 0) + 1

    def uptime_ns(self):
        return time.monotonic_ns() - self.start

    def now(self):
        """Board time and frame flags."""
        return self.uptime_ns(), 0

    def every(self, period, function):
        self.jobs.append([period, time.monotonic() + period, function])

    def send(self, message, at=None, flags=None):
        with self.lock:
            t, f = self.now()
            frame = p.Frame(message.ID, self.seq, t if at is None else at, message.pack(), f if flags is None else flags)
            self.seq = (self.seq + 1) & 0xffff
            if self.silent:
                return
            if self.drop:
                self.drop -= 1
                return
            wire = bytearray(frame.wire())
            if self.damage:
                self.damage -= 1
                wire[len(wire) // 2] = wire[len(wire) // 2] % 255 + 1    # another byte, but no zero
            self.pty.write(bytes(wire))

    # ---- messages of both boards
    def info(self):
        self.send(p.Info(board=self.BOARD, hw_rev=65, reset_cause=p.ResetCause.POWER, slot=p.Slot.NO_LOADER, fw_major=0, fw_minor=1,
                         fw_patch=2, build_id=0x51A, uid=bytes(range(12)), uptime_s=self.uptime_ns() // 10**9, schema=self.schema))

    def heartbeat(self):
        self.send(p.Heartbeat(uptime_ms=self.uptime_ns() // 10**6, faults=int(self.faults()), rx_frames=self.rx.good,
                              rx_damaged=self.rx.damaged, tx_dropped=0, rx_lost=self.rx.lost, rx_version=self.rx.other_version,
                              cpu_load=7, stack_free=2000))

    def faults(self):
        return 0

    def event(self, code, source=255, severity=1, value=0):
        t, f = self.now()
        flags = p.EventFlags.TIME_IS_TAI if f else 0
        e = p.Event(index=len(self.events), start=self.boots, code=code, source=source, severity=severity, flags=flags, value=value,
                    uptime_ms=self.uptime_ns() // 10**6)
        self.events.append((t, f, e))
        self.send(e, t, f)

    def on_frame(self, frame):
        message = frame.message()
        self.received.append((frame.type, message))
        info = type(message)
        if info is p.TimeReq:
            t, f = self.now()
            self.send(p.TimeResp(t1=message.t1, t2=t, t3=self.now()[0]), flags=f)
        elif info is p.Get:
            self.get(message)
        elif info.ACK:
            key = (frame.type, frame.seq)
            old = self.commands.get(key)
            if old and time.monotonic() - old[0] < 1.0:
                result = old[1]
            else:
                result = self.command(message)
                self.commands[key] = (time.monotonic(), result)
            if self.drop_acks:
                self.drop_acks -= 1
            else:
                self.send(p.Ack(acked_type=frame.type, result=result, acked_seq=frame.seq))
        else:
            self.other(message)

    def get(self, m):
        if m.type == p.Info.ID:
            self.info()
        elif m.type == p.ParamValue.ID and m.param_id in self.parameters:
            kind, bits, stored = self.parameters[m.param_id]
            self.send(p.ParamValue(param_id=m.param_id, value_type=['u32', 'i32', 'f32'].index(kind), stored=int(stored), value=bits))
        else:
            self.send(p.Ack(acked_type=p.Get.ID, result=p.Result.UNKNOWN, acked_seq=0))

    def command(self, m):
        if isinstance(m, p.ParamSet):
            limits = {v[0]: v for v in p.PARAMETERS.values()}.get(m.param_id)
            if not limits:
                return p.Result.UNKNOWN
            if not limits[3] <= p.param_value(limits[1], m.value) <= limits[4]:
                return p.Result.BAD_VALUE
            self.parameters[m.param_id] = [limits[1], m.value, bool(m.store)]
            return p.Result.OK
        if isinstance(m, p.Service):
            return p.Result.OK if m.mode == 0 or m.key == 0x4B523153 else p.Result.BAD_VALUE
        if isinstance(m, p.EventLogReq):
            for t, f, e in self.events[m.first:]:
                e.flags |= p.EventFlags.REPLAY
                self.send(e, t, f)
            return p.Result.OK
        return p.Result.UNKNOWN

    def other(self, message):
        pass

    # ---- main loop
    def run(self):
        while not self.stop_event.is_set():
            now = time.monotonic()
            due = min((j[1] for j in self.jobs), default=now + 0.05)
            if self.pty.master is None:
                time.sleep(0.005)
            else:
                try:
                    select.select([self.pty.master], [], [], max(0.0, min(due - now, 0.05)))
                except (OSError, ValueError):
                    pass
            for frame in self.rx.push(self.pty.read()):
                self.on_frame(frame)
            now = time.monotonic()
            for job in self.jobs:
                if now >= job[1]:
                    job[1] += job[0]
                    if now - job[1] > 0.5:    # the computer was busy, do not send a burst
                        job[1] = now + job[0]
                    job[2]()

    def start_thread(self):
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_event.set()
        if hasattr(self, 'thread'):
            self.thread.join()
        self.pty.unplug()


class PowerBoard(Board):
    BOARD = p.Board.PWR

    def __init__(self, link):
        self.state = p.PowerState.RUNNING
        self.reason = p.PowerReason.PWR_EN_HIGH
        self.timer = 0xffff
        self.active_faults = p.PowerFaults(0)
        self.latched = p.PowerFaults(0)
        self.outputs = {c: p.ChannelStatus.ON for c in p.Channel}
        self.outputs[p.Channel.LIDAR_B] = self.outputs[p.Channel.LIDAR_C] = p.ChannelStatus.NOT_FITTED
        # The cameras wait for the first READY of the host.
        self.outputs[p.Channel.CAMERA_A] = self.outputs[p.Channel.CAMERA_B] = p.ChannelStatus.OFF
        self.limit = (p.LimitRequest.NORMAL, 0, 0xffff)
        self.host = None
        self.fans = [3000, 3000]
        self.shutdowns = []
        super().__init__(link)
        self.every(0.5, self.send_state)
        self.every(0.2, self.rails)
        self.every(0.5, self.channels)
        self.every(1.0, self.thermal)
        self.every(1.0, self.send_limit)

    def faults(self):
        return self.active_faults

    def set_state(self, state, reason, timer=0xffff):
        self.state, self.reason, self.timer = state, reason, timer
        self.send_state()

    def set_fault(self, fault, on=True):
        self.active_faults = self.active_faults | fault if on else self.active_faults & ~fault
        self.latched |= fault if on else 0
        self.send_state()

    def set_limit(self, request, reason=0, watt=None):
        self.limit = (request, reason, 0xffff if watt is None else round(watt * 10))
        self.send_limit()

    def send_state(self):
        i = p.PowerInputs
        inputs = i.PWR_EN | i.IGNITION | i.LOOP_CLOSED | i.FE_PG | i.PG_A | i.PG_B | i.PG_12V | i.CAR_PG
        if self.host is not None:
            inputs |= i.HOST_ALIVE
            if self.host.flags & p.HostFlags.PERMIT_MOTION:
                inputs |= i.MOTION_PERMITTED
        self.send(p.PwrState(state=self.state, reason=self.reason, inputs=int(inputs), faults=int(self.active_faults),
                             faults_latched=int(self.latched), timer=self.timer, step=9, carrier_restarts=0))

    def rails(self):
        self.send(p.PwrRails(battery=1360, battery_current=14200, input=1352, bus=23500, phase_a=4100, phase_b=4050, camera_bus=12010,
                             ignition=1355, stop_loop=3000, vdda=3300, energy=self.uptime_ns() / 3.6e12 * 190))

    def channels(self):
        current = {p.Channel.LIDAR_A: 900, p.Channel.CARRIER: 5200, p.Channel.FAN_0: 150, p.Channel.FAN_1: 150,
                   p.Channel.CAMERA_A: 1500, p.Channel.CAMERA_B: 800}
        items = [(current.get(c, 350) if self.outputs[c] == p.ChannelStatus.ON else 0, int(self.outputs[c])) for c in p.Channel]
        self.send(p.PwrChannels(channel=items, standby_5v=p.ChannelStatus.ON))

    def thermal(self):
        flags = (p.ThermalFlags.FAN_0_STOPPED if self.fans[0] == 0 else 0) | (p.ThermalFlags.FAN_1_STOPPED if self.fans[1] == 0 else 0)
        if self.host is not None and self.host.module_temperature != 0x7fff:
            flags |= p.ThermalFlags.HOST_TEMPERATURE_USED
        self.send(p.PwrThermal(phase_a=6120, phase_b=6050, front_end=4810, chip=0x7fff, fan_speed=self.fans, fan_duty=[45, 45], flags=int(flags)))

    def send_limit(self):
        self.send(p.PwrLimit(*self.limit))

    def other(self, message):
        if message.ID == 0x50:    # HOST_STATE
            self.host = message
            for c in (p.Channel.CAMERA_A, p.Channel.CAMERA_B):
                if self.outputs[c] == p.ChannelStatus.OFF and message.state in (1, 2) and not getattr(self, 'cameras_held', False):
                    self.outputs[c] = p.ChannelStatus.ON

    def command(self, m):
        if isinstance(m, p.ChannelSet):
            if m.channel > p.Channel.CAMERA_B:
                return p.Result.NOT_ALLOWED
            if self.outputs[m.channel] == p.ChannelStatus.NOT_FITTED:
                return p.Result.NOT_NOW
            self.cameras_held = m.action == p.ChannelAction.OFF
            self.outputs[p.Channel(m.channel)] = p.ChannelStatus.OFF if m.action == p.ChannelAction.OFF else p.ChannelStatus.ON
            self.channels()
            return p.Result.OK
        if isinstance(m, p.FaultClear):
            self.latched = self.active_faults | (self.latched & ~p.PowerFaults(m.mask & 0xffffffff))
            self.send_state()
            return p.Result.OK
        if isinstance(m, p.Shutdown):
            self.shutdowns.append(m)
            self.event(EVENT_SHUTDOWN_REQUEST, value=m.action)
            if m.action == p.ShutdownAction.CANCEL:
                self.set_state(p.PowerState.RUNNING, p.PowerReason.HOST_REQUEST)
            else:
                self.set_state(p.PowerState.STOPPING, p.PowerReason.HOST_REQUEST, m.timeout)
            return p.Result.OK
        return super().command(m)


class Track:
    """The car drives a circle. Everything is a function of time, so all sensors agree."""
    LAT, LON, HEIGHT = 48.137, 11.575, 565.0
    SPEED, RADIUS = 8.0, 60.0

    def at(self, t):
        w = self.SPEED / self.RADIUS
        a = w * t                               # yaw of the car, from east, counterclockwise
        east, north = self.RADIUS * math.sin(a), self.RADIUS * (1 - math.cos(a))
        return {
            'yaw': a, 'rate': w, 'centripetal': self.SPEED * w,
            'velocity': (self.SPEED * math.cos(a), self.SPEED * math.sin(a), 0.0),
            'latitude': self.LAT + north / 111320.0,
            'longitude': self.LON + east / (111320.0 * math.cos(math.radians(self.LAT))),
        }


class NavBoard(Board):
    BOARD = p.Board.NAV
    TRIGGER_WIDTH = 1000

    def __init__(self, link, state=p.TimeState.LOCKED, on_trigger=None, shift=0.0):
        self.time_state = state
        self.shift = round(shift * 1e9)     # GNSS time minus the clock of this computer
        self.leap_known = True
        self.track = Track()
        self.sample = self.frame = self.pps = 0
        self.holdover_since = None
        self.nav_faults = p.NavFaults(0)
        self.fix = p.Fix.RTK_FIXED
        self.trigger_on, self.trigger_rate = True, 30
        self.next_edge = 0
        self.skip_edges = 0
        self.on_trigger = on_trigger
        self.rtcm = bytearray()
        super().__init__(link)
        self.every(0.005, self.imu)
        self.every(0.05, self.gnss)
        self.every(1.0, self.health)
        self.every(0.001, self.edges)

    def faults(self):
        return self.nav_faults

    def now(self):
        if self.time_state == p.TimeState.LOCKED:
            return tai_ns() + self.shift, p.FLAG_TIME_LOCKED
        if self.time_state == p.TimeState.HOLDOVER:
            return tai_ns() + self.shift, p.FLAG_TIME_HOLDOVER
        return self.uptime_ns(), 0

    def set_time_state(self, state):
        self.holdover_since = time.monotonic() if state == p.TimeState.HOLDOVER else None
        self.time_state = state

    def imu(self):
        t, _ = self.now()
        s = self.track.at(t % 10**12 * 1e-9)
        # The data ready rate is 1 kHz, every fifth sample is sent.
        self.sample += 5
        self.send(p.Imu(gyro=[0.0, 0.0, s['rate']], accel=[0.0, s['centripetal'], 9.80665], temperature=3510, status=0, sample=self.sample), at=t)

    def gnss(self):
        t, f = self.now()
        t -= t % 50_000_000
        s = self.track.at(t % 10**12 * 1e-9)
        fl = p.PvtFlags
        flags = fl.VELOCITY_VALID | fl.COVARIANCE_VALID | fl.CORRECTIONS_USED | fl.TIME_VALID | fl.HEIGHT_VALID
        good = self.fix != p.Fix.NO_FIX
        self.send(p.GnssPvt(fix=self.fix, satellites=24 if good else 0, flags=int(flags) if good else 0, latitude=s['latitude'],
                            longitude=s['longitude'], height=round(self.track.HEIGHT * 1000), velocity=list(s['velocity']),
                            position_cov=[1e-4, 2e-4, 4e-4, 1e-5, 2e-5, 3e-5], velocity_cov=[1e-4, 1e-4, 4e-4, 0, 0, 0],
                            correction_age=80 if good else 0xffff, latency=12), at=t, flags=f)
        heading = (math.pi / 2 - s['yaw']) % (2 * math.pi)
        self.send(p.GnssHeading(mode=p.HeadingMode.FIXED if good else p.HeadingMode.NO_HEADING, satellites=20 if good else 0, flags=0,
                                heading=heading, pitch=0.01, heading_sd=0.012, pitch_sd=0.03, baseline=0.236), at=t, flags=f)

    def edges(self):
        """Second edges and camera triggers. Without GNSS the triggers keep their grid, because a simulated camera cannot follow them."""
        t, f = self.now()
        second = t // 10**9
        if second != self.pps:
            self.pps = second
            self.second(second * 10**9, f)
        if not self.trigger_on:
            return
        period = 10**9 / self.trigger_rate
        tai = tai_ns() + self.shift
        start = tai // 10**9 * 10**9
        edge = start + round(math.floor((tai - start) / period) * period)
        if edge == self.next_edge:
            return
        self.next_edge = edge
        if not f:
            edge += t - tai
            if edge < 0:
                return          # before the start of the board
        self.frame += 1
        flags = p.TrigFlags(0)
        if self.skip_edges:
            self.skip_edges -= 1
            self.skipped = True
            return
        if getattr(self, 'skipped', False):
            flags |= p.TrigFlags.EDGE_SKIPPED
            self.skipped = False
        # The receiver measures the real edge 80 ns after the plan.
        measured = edge + 80 if self.time_state == p.TimeState.LOCKED else 0
        if measured:
            flags |= p.TrigFlags.EVENT_TIME_VALID
        if self.time_state == p.TimeState.HOLDOVER:
            flags |= p.TrigFlags.HOLDOVER
        if self.on_trigger:
            self.on_trigger(self.frame, measured or edge)
        self.send(p.CamTrig(frame=self.frame, event_time=measured, width=self.TRIGGER_WIDTH, flags=int(flags)), at=edge, flags=f)

    def second(self, t, f):
        hold = 0 if self.holdover_since is None else int(time.monotonic() - self.holdover_since)
        flags = p.TimeFlags.EVENT_CHECK_VALID | (p.TimeFlags.LEAP_KNOWN if self.leap_known else 0)
        self.send(p.TimeStatus(state=self.time_state, flags=int(flags), tai_minus_utc=TAI_MINUS_UTC if self.leap_known else 0, leap_pending=0,
                               pps_count=self.pps & 0xffffffff, pps_error=4.0, oscillator_offset=-120.0, holdover_s=hold, phase_error=80),
                  at=t, flags=f)

    def health(self):
        s = p.NavStatus
        status = s.RAIL_3V3A_GOOD | s.GNSS_CONFIGURED | s.IMU_RUNNING
        status |= (s.TRIGGER_ON if self.trigger_on else 0) | (s.CORRECTIONS_FLOWING if self.rtcm else 0)
        self.send(p.NavHealth(input=11900, board_temperature=4100, imu_temperature=3510, chip_temperature=4600, cn0_main=44, cn0_heading=42,
                              rf_flags=0, status=int(status), gnss_crc_errors=0, pps_rejected=0, gnss_resets=0, receiver_cpu=38,
                              receiver_error=0, receiver_temperature=5000))

    def other(self, message):
        if isinstance(message, p.Rtcm):
            self.rtcm += message.data

    def command(self, m):
        if isinstance(m, p.TrigSet):
            if m.rate not in (10, 15, 20, 30) or not 100 <= m.width <= 5000:
                return p.Result.BAD_VALUE
            self.trigger_on, self.trigger_rate = bool(m.enable), m.rate
            return p.Result.OK
        return super().command(m)
