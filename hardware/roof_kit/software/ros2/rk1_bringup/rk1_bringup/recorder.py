# SPDX-License-Identifier: Apache-2.0
"""Starts and stops "ros2 bag record" and tells the kit about it.

One folder for each recording: bag/ with the MCAP files, and copies of sensors.yaml, rk1.urdf, the calibration and the versions.
"""
import datetime
import os
import re
import shutil
import signal
import subprocess
import time

import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rk1_msgs.msg import RecordingStatus, ShutdownRequest
from std_srvs.srv import SetBool

from . import kit, rk1_heat

PACKAGES = ('rk1_msgs', 'rk1_hw', 'rk1_camera', 'rk1_radar', 'rk1_bringup', 'ouster_ros', 'umrr_ros2_driver', 'visionconnect')


def versions():
    out = {'ros_distro': os.environ.get('ROS_DISTRO', '')}
    for name in PACKAGES:
        try:
            with open(os.path.join(kit.get_package_share_directory(name), 'package.xml'), encoding='utf-8') as f:
                out[name] = re.search(r'<version[^>]*>(.*?)</version>', f.read())[1].strip()
        except (LookupError, OSError, TypeError):
            pass
    return out


def folder_size(path):
    total = 0
    for root, _, files in os.walk(path):
        for f in files:
            try:
                total += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
    return total


def new_folder(directory, name):
    """The name has whole seconds. A stop and a start within the same second get a number behind it."""
    for n in range(1, 100):
        path = os.path.join(directory, name if n == 1 else f'{name}_{n}')
        try:
            os.makedirs(path)
            return path
        except FileExistsError:
            pass
    raise OSError(f'{name} exists 99 times')


class CameraRate:
    """Halves the images that the recording takes from the cameras, and nothing else. Every other reader of the same topic gets fewer too."""
    AGAIN = 5.0         # s. A camera that has started again knows nothing of it

    def __init__(self, node, cameras):
        self.node = node
        self.clients = {c: node.create_client(SetParameters, f'{kit.NS}/camera/{c}/{c}/set_parameters') for c in cameras}
        self.known, self.sent = {}, dict.fromkeys(cameras, (0.0, None))

    def want(self, topics, divider):
        """topics: those of the recording. Call it once per second."""
        now = time.monotonic()
        for c, client in self.clients.items():
            wanted = tuple(divider if f'{kit.NS}/camera/{c}/{image}' in topics else 1 for image in ('image_raw', 'image_half'))
            at, open_question = self.sent[c]
            if self.known.get(c) == wanted and (wanted == (1, 1) or now - at < self.AGAIN):
                continue
            if open_question and now - at < self.AGAIN:
                continue
            if open_question:
                client.remove_pending_request(open_question)
            if not client.service_is_ready():
                self.sent[c] = (at, None)
                continue
            q = SetParameters.Request(parameters=[
                Parameter(n, value=v).to_parameter_msg() for n, v in zip(('raw_divider', 'half_divider'), wanted)])
            self.known.pop(c, None)
            self.sent[c] = (now, client.call_async(q))
            self.sent[c][1].add_done_callback(lambda f, c=c, wanted=wanted: self.answer(c, wanted, f))

    def all_images(self):
        return all(self.known.get(c, (1, 1)) == (1, 1) and not self.sent[c][1] for c in self.clients)

    def answer(self, camera, wanted, future):
        self.sent[camera] = (self.sent[camera][0], None)
        r = future.result()
        if r and all(x.successful for x in r.results):
            self.known[camera] = wanted
        else:
            self.node.get_logger().warning(f'camera {camera} does not change its image rate')


class Recorder(Node):
    def __init__(self, **kw):
        super().__init__('recorder', **kw)
        self.profile = self.declare_parameter('profile', 'sensors').value
        self.directory = os.path.expanduser(self.declare_parameter('directory', '/data').value)
        self.calibration = self.declare_parameter('calibration_dir', '').value
        self.wanted = self.declare_parameter('autostart', False).value
        self.conf, self.kit = kit.config('recording.yaml'), kit.sensors()
        kit.recording_topics(self.conf, self.profile, self.kit)        # a wrong name shall fail at the start
        self.limit = float(self.declare_parameter('disk_limit', float(self.conf['disk_limit'])).value)
        self.split = int(self.declare_parameter('split_seconds', int(self.conf['split_seconds'])).value)
        # The host services of software/linux tell the state of the clocks and the heat of the drive here. Empty: record at any time.
        self.time_folder = self.declare_parameter('time_folder', '/run/rk1').value
        self.add_on_set_parameters_callback(self.on_parameters)

        self.child, self.path, self.since, self.retry_at = None, '', 0.0, 0.0
        self.message, self.failed, self.kit_stops = 'not started', False, False
        self.topics, self.heat = [], None
        self.cameras = CameraRate(self, [c['name'] for c in self.kit['cameras']])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(RecordingStatus, 'recording/status', latched)
        self.diagnostics = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_service(SetBool, 'recording/set_active', self.on_set_active)
        self.create_subscription(ShutdownRequest, 'power/shutdown_request', self.on_shutdown_request, latched)
        self.create_timer(0.2, self.watch)
        self.create_timer(1.0, self.report)

    def on_parameters(self, parameters):
        from rcl_interfaces.msg import SetParametersResult
        for p in parameters:
            if p.name == 'profile':
                if p.value not in self.conf['profiles']:
                    return SetParametersResult(successful=False, reason=f'no profile {p.value}')
                self.profile = p.value         # for the next recording
        return SetParametersResult(successful=True)

    def disk_used(self):
        try:
            d = shutil.disk_usage(self.directory)
            return 1.0 - d.free / d.total
        except OSError:
            return 1.0

    def clock_problem(self):
        """A step of the clocks inside a recording would make its stamps useless."""
        folder = self.time_folder
        if not folder or not os.path.isdir(folder):
            return ''        # no host services on this computer
        if os.path.exists(os.path.join(folder, 'syncing')):
            return 'the clocks are being set to GNSS, that takes up to three minutes'
        if not os.path.exists(os.path.join(folder, 'time')):
            return 'the clocks are not ready, see rk1-time-ready.service'
        return ''

    def check_heat(self):
        """The rule for the drive in mechanical/pod/cooling.md. rk1-powerd reads the temperature and decides, see rk1_heat.py."""
        self.heat = rk1_heat.Report.read(os.path.join(self.time_folder, 'heat')) if self.time_folder else None
        rule = self.heat['recording'] if self.heat else 'full'
        if rule == 'stop' and self.child:
            # It does not start again by itself. At this temperature something is wrong, and each new start would heat the drive again.
            self.wanted, self.failed = False, True
            self.stop(self.heat_problem())
        self.cameras.want(self.topics if self.child else [], 2 if rule == 'half' else 1)

    def drive(self):
        t = self.heat['drive']
        return 'the drive was hot at its last reading' if t is None else f'the drive has {t:.0f} degC'

    def heat_problem(self):
        return f'{self.drive()}, too hot to record' if self.heat and self.heat['recording'] == 'stop' else ''

    def slow(self):
        """What the rule does to this recording, for people."""
        if not self.child or not self.heat or self.heat['recording'] != 'half':
            return ''
        images = any(t.endswith(('/image_raw', '/image_half')) for t in self.topics)
        return f'{self.drive()}, ' + ('half of the images' if images else 'this profile has no images that could be halved')

    def start(self):
        now = time.monotonic()
        if self.child or now < self.retry_at:
            return
        self.retry_at = now + 5.0
        try:
            if problem := self.clock_problem() or self.heat_problem():
                raise OSError(problem)
            os.makedirs(self.directory, exist_ok=True)
            if self.disk_used() >= self.limit:
                raise OSError(f'less than {100 * (1 - self.limit):.0f} % of the disk is free')
            name = f'rk1_{datetime.datetime.now(datetime.timezone.utc):%Y%m%dT%H%M%SZ}_{self.profile}'
            path = new_folder(self.directory, name)
            for f in ('sensors.yaml', 'rk1.urdf'):
                shutil.copy(kit.share(f), path)
            if self.calibration and os.path.isdir(self.calibration):
                shutil.copytree(self.calibration, os.path.join(path, 'calibration'))
            self.topics = topics = kit.recording_topics(self.conf, self.profile, self.kit)
            with open(os.path.join(path, 'recording.yaml'), 'w', encoding='utf-8') as f:
                yaml.safe_dump({'profile': self.profile, 'topics': topics, 'versions': versions()}, f)
            cache = self.conf['profiles'][self.profile].get('cache_mb', 100)
            # A pattern works the same in Humble and Jazzy. Humble has no --topics.
            command = [
                'ros2', 'bag', 'record', '-s', 'mcap', '-d', str(self.split), '-o', os.path.join(path, 'bag'),
                '--max-cache-size', str(int(cache * 1e6)), '--disable-keyboard-controls',
                '-e', '^(' + '|'.join(re.escape(t).replace('\\_', '_') for t in topics) + ')$']
            # An own session, so that Ctrl-C reaches this node only and the order of the stop is known.
            self.child = subprocess.Popen(command, stdin=subprocess.DEVNULL, start_new_session=True)
        except OSError as e:
            self.failed, self.message = True, f'cannot record: {e}'
            self.get_logger().error(self.message)
            return
        self.path, self.since, self.failed, self.message = path, now, False, 'recording'
        self.get_logger().info(f'records {self.profile} to {path}')
        self.report()

    def stop(self, why):
        """Asks the child to close its files. watch() sees the end."""
        if self.child and self.child.poll() is None and self.message == 'recording':
            self.message = why
            self.child.send_signal(signal.SIGINT)
            self.get_logger().info(f'stops: {why}')

    def watch(self):
        if self.child:
            code = self.child.poll()
            if code is not None:
                self.child = None
                if self.message == 'recording':
                    self.failed, self.message = True, f'ros2 bag record ended by itself with code {code}'
                    self.retry_at = time.monotonic() + 5.0
                    self.get_logger().error(self.message)
                else:
                    self.get_logger().info(f'recording is closed, {folder_size(self.path) / 1e6:.1f} MB')
                    self.retry_at = 0.0
                self.report()
            elif self.disk_used() >= self.limit:
                self.wanted, self.failed = False, True
                self.stop('the disk is full')
        elif self.wanted and not self.kit_stops:
            self.start()

    def report(self):
        self.check_heat()
        m = RecordingStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.active = self.child is not None
        m.profile, m.path, m.message = self.profile, self.path, ', '.join(filter(None, (self.message, self.slow())))
        used = self.disk_used()
        m.disk_free = 1.0 - used
        if m.active:
            m.bytes = folder_size(self.path)
            m.duration = time.monotonic() - self.since
        self.status.publish(m)
        s = DiagnosticStatus(name='recorder: recording', hardware_id='disk', message=m.message, level=DiagnosticStatus.OK)
        if self.failed:
            s.level = DiagnosticStatus.ERROR
        elif used > self.limit - 0.1:
            s.level, s.message = DiagnosticStatus.WARN, f'{100 * used:.0f} % of the disk is used'
        elif self.slow():
            s.level = DiagnosticStatus.WARN
        s.values = [KeyValue(key='path', value=self.path), KeyValue(key='megabytes', value=f'{m.bytes / 1e6:.0f}')]
        self.diagnostics.publish(DiagnosticArray(header=m.header, status=[s]))

    def on_set_active(self, request, response):
        if request.data and self.kit_stops:
            response.success, response.message = False, 'the kit is going to switch off'
            return response
        self.wanted, self.failed = request.data, False
        if request.data:
            self.retry_at = 0.0
            self.start()
            response.success = self.child is not None
        else:
            self.stop('stopped by request')
            response.success = True
        response.message = self.path if response.success and request.data else self.message
        return response

    def on_shutdown_request(self, m):
        self.kit_stops = m.active      # after a cancelled stop the recording goes on in a new folder
        if m.active:
            self.stop(f'the kit switches off, {m.reason}')

    def close(self):
        if not self.child:
            return
        if self.child.poll() is None:
            if self.message == 'recording':
                self.child.send_signal(signal.SIGINT)
            try:
                self.child.wait(25)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait()


def main():
    # The handler of rclpy raises an exception in the middle of the work, and the launch system can send the signal twice.
    # The bag has to be closed in any case.
    stop = []
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.append(True))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Recorder()
    while not stop:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.close()
    # The cameras can go on without the recorder, and then with all their images.
    for _ in range(10):
        node.cameras.want([], 1)
        if node.cameras.all_images():
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.shutdown()
    return 0
