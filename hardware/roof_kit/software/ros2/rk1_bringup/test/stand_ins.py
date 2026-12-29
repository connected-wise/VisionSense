# SPDX-License-Identifier: Apache-2.0
"""Stand-ins for the three packages that cannot be built on a test machine: visionconnect needs the module, umrr_ros2_driver a
closed library, ouster_ros its SDK. They have the names, topics and QoS of the real nodes, copied from their sources, and tell on
/stand_in/<node> what they got. This tests the launch files, not the packages.
"""
import json
import os
import signal
import sys

PROGRAMS = {
    'visionconnect': ['detect', 'classify', 'lanedet', 'adas', 'bev', 'gui', 'dashboard', 'camera_stereo', 'imu_gps'],
    'umrr_ros2_driver': ['smartmicro_radar_node_exe'],
    'ouster_ros': ['os_driver'],
}
IMAGE, IMU, FIX, TWIST = 'Image', 'Imu', 'NavSatFix', 'TwistStamped'
OWN = 'String'          # stands for the own messages of visionconnect
# (topic, type, reliable, depth), from src/node_*.cpp
INPUTS = {
    'detect': [('image_in', IMAGE, False, 1)],
    'classify': [('signs_in', OWN, True, 1)],
    'lanedet': [('image_in', IMAGE, False, 1)],
    'adas': [('lanes_in', OWN, True, 1)],
    'bev': [('detect_in', OWN, True, 1), ('lanes_in', OWN, True, 1), ('adas_in', OWN, True, 1), ('/stereo_depth/depth', IMAGE, False, 1),
            ('/imu_gps/imu/data', IMU, True, 2), ('/imu_gps/gps/fix', FIX, True, 2), ('/imu_gps/gps/velocity', TWIST, True, 2)],
    'gui': [('image_in', IMAGE, False, 1), ('detect_in', OWN, True, 1), ('signs_in', OWN, True, 1), ('lanes_in', OWN, True, 1),
            ('adas_in', OWN, True, 1), ('/bev/image', IMAGE, False, 2), ('/imu_gps/imu/data', IMU, True, 2), ('/imu_gps/gps/fix', FIX, True, 2)],
    'dashboard': [('image_in', IMAGE, False, 1), ('image_in_right', IMAGE, False, 1), ('gui_in', IMAGE, False, 1), ('bev_in', IMAGE, False, 1),
                  ('detect_in', OWN, True, 1), ('lanes_in', OWN, True, 1), ('signs_in', OWN, True, 1), ('gps_in', FIX, True, 10),
                  ('imu_in', IMU, True, 10)],
}
OUTPUTS = {'detect': ['detections', 'signs'], 'classify': ['signs'], 'lanedet': ['lanes'], 'adas': ['adas_alerts'],
           'bev': [('image', IMAGE)], 'gui': [('fusion', IMAGE)]}


def make_prefix(folder):
    """An install folder with the stand-ins. It goes in front of AMENT_PREFIX_PATH."""
    for package, programs in PROGRAMS.items():
        for d in (f'{folder}/lib/{package}', f'{folder}/share/{package}', f'{folder}/share/ament_index/resource_index/packages'):
            os.makedirs(d, exist_ok=True)
        open(f'{folder}/share/ament_index/resource_index/packages/{package}', 'w').close()
        for name in programs:
            path = f'{folder}/lib/{package}/{name}'
            with open(path, 'w') as f:
                f.write(f'#!/bin/sh\nexec "{sys.executable}" "{os.path.abspath(__file__)}" {name} "$@"\n')
            os.chmod(path, 0o755)
    os.environ['AMENT_PREFIX_PATH'] = folder + os.pathsep + os.environ['AMENT_PREFIX_PATH']


def main(program):
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image, Imu, NavSatFix
    from std_msgs.msg import String
    kinds = {'Image': Image, 'Imu': Imu, 'NavSatFix': NavSatFix, 'TwistStamped': TwistStamped, 'String': String}

    # All parameters that the launch file gives, also those this stand-in does not know.
    options = {'allow_undeclared_parameters': True, 'automatically_declare_parameters_from_overrides': True}
    states = []

    class Lifecycle(LifecycleNode):
        def on_configure(self, _):
            states.append('configure')
            return TransitionCallbackReturn.SUCCESS

        def on_activate(self, state):
            states.append('activate')
            return super().on_activate(state)

    # The handler of rclpy raises an exception in the middle of the work.
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    if program in INPUTS:
        node = Node(program, namespace=program, **options)
    else:
        node = (Lifecycle if program == 'os_driver' else Node)(program, **options)
    seen = {}

    def keep(topic, m):
        s = seen.setdefault(topic, {'count': 0})
        s['count'] += 1
        s['frame'] = m.header.frame_id if hasattr(m, 'header') else m.data
        if isinstance(m, Imu):
            s['z'] = (m.angular_velocity.z, m.linear_acceleration.z)
        if isinstance(m, TwistStamped):
            s['x'] = m.twist.linear.x
        if isinstance(m, Image):
            s['size'] = (m.width, m.height, m.encoding)
    for topic, kind, reliable, depth in INPUTS.get(program, []):
        qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(kinds[kind], topic, lambda m, t=topic: keep(t, m), qos)
    out = []
    for o in OUTPUTS.get(program, []):
        name, kind = o if isinstance(o, tuple) else (o, OWN)
        out.append((name, kinds[kind], node.create_publisher(kinds[kind], name, 2 if kind == OWN else QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))))
    report = rclpy.create_node(f'stand_in_{program}', use_global_arguments=False)
    told = report.create_publisher(String, f'/stand_in/{program}', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def tick():
        for name, kind, pub in out:
            pub.publish(kind(data=f'{program}/{name}') if kind is String else kind())
        parameters = {k: v.value for k, v in node.get_parameters_by_prefix('').items()}
        told.publish(String(data=json.dumps({
            'pid': os.getpid(), 'name': node.get_fully_qualified_name(), 'seen': seen, 'states': states, 'parameters': parameters}, default=list)))
    report.create_timer(0.5, tick)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(report)
    while not stop:
        executor.spin_once(0.1)
    rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv.pop(1))
