#!/usr/bin/env python3
"""Generate rk1.urdf and sensors.yaml from ../spec/spec.yaml, then check them.

    generate.py            write both files, then check them
    generate.py --check    check the files on disk, write nothing

The check parses the URDF, walks the joints from the root and compares the pose of every
sensor frame with the spec. It builds the expected axes from yaw and elevation with plain
geometry, not with the roll-pitch-yaw code used to write the file. It also looks up the topic
names of the ROS 2 package in the repository, and compares the lens data with the spec.
Exit code 0 means pass.

Needs Python 3.9+, numpy and PyYAML.
"""
import argparse
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
SPEC = HERE.parent / "spec" / "spec.yaml"
URDF = HERE / "rk1.urdf"
SENSORS = HERE / "sensors.yaml"

ROOT, KIT = "base_link", "rk1_kit_link"
OPTICAL_RPY = (-math.pi / 2, 0.0, -math.pi / 2)  # REP-103: z forward, x right, y down
POS_TOL_M, ANGLE_TOL_RAD = 1e-6, 1e-6

# Frame and topic names. They are fixed here so that rewording a role in the spec does not rename a topic.
CAMERAS = {"C0": "front_wide", "C1": "front_tele", "C2": "left_cross", "C3": "right_cross",
           "C4": "rear_wide", "C5": "rear_tele"}
RADARS = {"R0": "front", "R1": "front_left", "R2": "front_right", "R3": "rear_left", "R4": "rear_right"}
LIDARS = {"L0": "top"}
# imu_link and gps_link are the frame names that src/node_imu_gps.cpp of this repository uses.
ANTENNAS = {"A0": "gps_link", "A1": "gps_heading_link"}
IMU = {"I0": "imu_link"}

# Topics of the visionconnect package in this repository, and the kit topic that feeds each of them.
LAUNCH = HERE.parents[2] / "launch" / "visionsense.launch.py"
NODES = HERE.parents[2] / "src"
VISIONCONNECT = {
    "/detect/image_in": "/rk1/camera/front_wide/image_half", "/lanedet/image_in": "/rk1/camera/front_wide/image_half",
    "/gui/image_in": "/rk1/camera/front_wide/image_half", "/dashboard/image_in": "/rk1/camera/front_wide/image_half",
    "/imu_gps/imu/data": "/rk1/nav/imu/data_raw", "/imu_gps/gps/fix": "/rk1/nav/fix", "/imu_gps/gps/velocity": "/rk1/nav/velocity"}

# Deserializer ports 1 and 2 leave on CSI output A, ports 3 and 4 on output B (two cameras per x4 port).
# The Tegra port index follows the carrier netlist: J11 carries CSI2+3 and CSI0+1, J10 carries CSI4+5 and CSI6+7.
CSI_PORT = {("A", 0): 2, ("A", 1): 0, ("B", 0): 4, ("B", 1): 6}
LANES = 4

SIZEOF_OUSTER_POINT = 48  # ouster_ros::Point, 16-byte aligned (os_point.h, ros2 branch)
LIDAR_CHANNELS = 128


# ------------------------------------------------------------------ geometry
def rot_rpy(r, p, y):
    """URDF fixed-axis roll, pitch, yaw as a rotation matrix."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def spec_axes(rpy_deg):
    """Expected x, y, z axes of a sensor frame. The spec writes pitch as elevation, up is positive."""
    roll, elev, yaw = (math.radians(v) for v in rpy_deg)
    x = np.array([math.cos(elev) * math.cos(yaw), math.cos(elev) * math.sin(yaw), math.sin(elev)])
    left = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
    up = np.cross(x, left)
    y = math.cos(roll) * left + math.sin(roll) * up
    return np.column_stack([x, y, np.cross(x, y)])


# ------------------------------------------------------------------ spec access
def named(units, names, kind):
    """Pair each spec unit with its fixed name. Stops when the spec and the name table differ."""
    ids = [u["id"] for u in units]
    if sorted(ids) != sorted(names):
        sys.exit(f"{kind}: spec has {ids}, generate.py names {list(names)}. Update the name table.")
    return [(u, names[u["id"]]) for u in units]


def sensor_frames(spec):
    """List of (id, link name, position mm, rpy deg as in the spec)."""
    s = spec["sensors"]
    out = []
    for u, n in named(s["lidar"]["units"], LIDARS, "lidar"):
        out.append((u["id"], f"lidar_{n}_link", u["pos"], u["rpy"]))
        # Mounting face of the lidar. The Ouster driver puts its own sensor frame here.
        base = [u["pos"][0], u["pos"][1], u["pos"][2] - u["body"]["centre_above_base"]]
        out.append((u["id"], f"lidar_{n}_base_link", base, u["rpy"]))
    for u, n in named(s["radar"]["units"], RADARS, "radar"):
        out.append((u["id"], f"radar_{n}_link", u["pos"], u["rpy"]))
    for u, n in named(s["camera"]["units"], CAMERAS, "camera"):
        out.append((u["id"], f"camera_{n}_link", u["pos"], u["rpy"]))
    for u, n in named(s["gnss_antennas"], ANTENNAS, "GNSS antennas"):
        out.append((u["id"], n, u["pos"], u.get("rpy", [0, 0, 0])))
    for u, n in named([s["imu"]], IMU, "IMU"):
        out.append((u["id"], n, u["pos"], u["rpy"]))
    return out


def kit_height_m(spec):
    ref = spec["frame"]["reference_vehicle"]
    return (ref["height_roof"] + ref["crossbar_top_above_roof"]) / 1000


# ------------------------------------------------------------------ URDF
def make_urdf(spec):
    fmt = lambda vals: " ".join(f"{v + 0.0:.9g}" for v in vals)
    lines = ['<?xml version="1.0"?>',
             "<!-- Generated by generate.py from spec/spec.yaml. Do not edit.",
             f"     {spec['product']['name']} rev {spec['product']['rev']}, spec date {spec['product']['date']}.",
             "     Metres and radians, REP-103 axes. Design poses, not a calibration.",
             "     The spec writes pitch as elevation (up positive). URDF pitch has the opposite sign.",
             "     base_link lies on the ground straight below the kit origin of the reference vehicle.",
             "     Replace the base_link to rk1_kit_link joint with the measured mounting pose of each car. -->",
             '<robot name="visionsense_rk1">', f'  <link name="{ROOT}"/>']

    def joint(parent, child, xyz, rpy, note=""):
        if note:
            lines.append(f"  <!-- {note} -->")
        lines.extend([f'  <link name="{child}"/>',
                      f'  <joint name="{child.removesuffix("_link")}_joint" type="fixed">',
                      f'    <parent link="{parent}"/>', f'    <child link="{child}"/>',
                      f'    <origin xyz="{fmt(xyz)}" rpy="{fmt(rpy)}"/>', "  </joint>"])

    joint(ROOT, KIT, (0, 0, kit_height_m(spec)), (0, 0, 0), "kit frame: " + spec["frame"]["origin"])
    for sid, link, pos, (roll, elev, yaw) in sensor_frames(spec):
        joint(KIT, link, [p / 1000 for p in pos], [math.radians(v) for v in (roll, -elev, yaw)],
              f"{sid}: position {pos} mm, roll {roll}, elevation {elev}, yaw {yaw} deg")
        if link.startswith("camera_"):
            joint(link, link.replace("_link", "_optical"), (0, 0, 0), OPTICAL_RPY)
    return "\n".join(lines + ["</robot>", ""])


# ------------------------------------------------------------------ sensors.yaml
def nominal_intrinsics(cam, size):
    """Intrinsics from the horizontal field of view alone. A start value, never a calibration."""
    (w, h), half = size, math.radians(cam["fov_h"] / 2)
    fisheye = cam["fov_h"] > 90
    f = (w / 2) / (half if fisheye else math.tan(half))
    fov_v = 2 * math.degrees((h / 2) / f if fisheye else math.atan((h / 2) / f))
    return {"nominal": True, "calibrated": False,
            "source": f"horizontal field of view {cam['fov_h']} deg, centred principal point, square pixels",
            "distortion_model": "equidistant" if fisheye else "plumb_bob",
            "d": [0.0] * (4 if fisheye else 5),
            "fx": round(f, 1), "fy": round(f, 1), "cx": w / 2 - 0.5, "cy": h / 2 - 0.5,
            "implied_fov_v_deg": round(fov_v, 1), "spec_fov_v_deg": cam["fov_v"]}


def make_sensors(spec):
    s, common = spec["sensors"], spec["sensors"]["camera"]["common"]
    w, h = common["resolution"]
    fps = common["fps"]
    frame_bytes = w * h * 2  # UYVY, 16 bit per pixel
    cams = []
    for u, n in named(s["camera"]["units"], CAMERAS, "camera"):
        out, vc = divmod(u["port"] - 1, 2)
        cams.append({"id": u["id"], "name": n, "role": u["role"],
                     "topics": {"image": f"/rk1/camera/{n}/image_raw", "image_half": f"/rk1/camera/{n}/image_half",
                                "info": f"/rk1/camera/{n}/camera_info"},
                     "type": "sensor_msgs/msg/Image", "encoding": "uyvy", "width": w, "height": h, "rate_hz": fps,
                     "half": {"encoding": "rgb8", "width": w // 2, "height": h // 2},
                     "bandwidth_mb_s": round(frame_bytes * fps / 1e6, 1),
                     "frame_id": f"camera_{n}_optical",
                     "deserializer": f"RK-CAM4-{u['board']}", "gmsl_port": u["port"],
                     "csi_port_index": CSI_PORT[(u["board"], out)], "virtual_channel": vc,
                     "intrinsics": nominal_intrinsics(u, (w, h))})
    gbps_per_port = 2 * frame_bytes * 8 * fps / 1e9
    lidars = []
    for u, n in named(s["lidar"]["units"], LIDARS, "lidar"):
        columns, hz = map(int, u["mode"].split("x"))
        mb_s = LIDAR_CHANNELS * columns * SIZEOF_OUSTER_POINT * hz / 1e6
        lidars.append({"id": u["id"], "name": n, "model": u["model"], "topic": f"/rk1/lidar/{n}/points",
                       "type": "sensor_msgs/msg/PointCloud2", "rate_hz": hz,
                       "mode": u["mode"], "bandwidth_mb_s": round(mb_s, 1),
                       "frame_id": f"lidar_{n}_base_link", "optical_centre_frame": f"lidar_{n}_link",
                       "ethernet_port": "LIDAR-A", "fov_h_deg": u["fov_h"], "fov_v_deg": u["fov_v"]})
    radars = []
    for i, (u, n) in enumerate(named(s["radar"]["units"], RADARS, "radar")):
        radars.append({"id": u["id"], "name": n, "model": u["model"], "topic": f"/rk1/radar/{n}/targets",
                       "driver_topic": f"smart_radar/can_targets_{i}", "type": "sensor_msgs/msg/PointCloud2",
                       "frame_id": f"radar_{n}_link", "can_interface": f"radar{i}",
                       "fov_h_deg": u["fov_h"], "fov_v_deg": u["fov_v"], "range_m": u["range_m"]})
    data = {
        "kit": {"name": spec["product"]["name"], "rev": spec["product"]["rev"], "spec_date": str(spec["product"]["date"])},
        "frames": {"root": ROOT, "kit": KIT, "description": "rk1.urdf"},
        "cameras": cams,
        "csi": {"lanes_per_port": LANES, "cameras_per_port_max": 2,
                "payload_gbps_per_port": round(gbps_per_port, 3),
                "payload_gbps_per_lane": round(gbps_per_port / LANES, 3)},
        "lidars": lidars, "radars": radars,
        "navigation": {
            "imu": {"topic": "/rk1/nav/imu/data_raw", "type": "sensor_msgs/msg/Imu", "rate_hz": 200, "frame_id": IMU["I0"]},
            "fix": {"topic": "/rk1/nav/fix", "type": "sensor_msgs/msg/NavSatFix", "rate_hz": 20, "frame_id": ANTENNAS["A0"]},
            "velocity": {"topic": "/rk1/nav/velocity", "type": "geometry_msgs/msg/TwistStamped", "rate_hz": 20, "frame_id": ANTENNAS["A0"]},
            "heading": {"topic": "/rk1/nav/heading", "type": "sensor_msgs/msg/Imu", "rate_hz": 20, "frame_id": KIT},
            "antenna_baseline_m": baseline(spec), "heading_offset_deg": spec["sensors"]["gnss"]["heading_offset_deg"],
            "antennas_measure": "heading and pitch"},
        "visionconnect": {"note": "topic of the ROS 2 package in this repository: kit topic that feeds it. Remap or relay",
                          "topics": dict(VISIONCONNECT)},
        "sync": {"camera_trigger_hz": fps, "budget_us": spec["time_sync"]["budget_us"]},
    }
    head = ("# Generated by generate.py from spec/spec.yaml. Do not edit.\n"
            "# Camera intrinsics are NOMINAL. They come from the lens field of view in the spec, not from a calibration.\n"
            "# Replace them with calibrated values before any measurement uses them.\n"
            "# Bandwidth is calculated payload: 1 MB = 1e6 bytes.\n")
    return head + yaml.safe_dump(data, sort_keys=False, width=120)


def baseline(spec):
    a = {u["id"]: np.array(u["pos"], float) for u in spec["sensors"]["gnss_antennas"]}
    return round(float(np.linalg.norm(a["A0"] - a["A1"])) / 1000, 4)


# ------------------------------------------------------------------ check
def read_urdf(path):
    """Return {link: 4x4 pose in the root frame}. Fails on a second root, a second parent or a loop."""
    robot = ET.parse(path).getroot()
    links = [l.get("name") for l in robot.findall("link")]
    if len(links) != len(set(links)):
        raise ValueError("duplicate link name")
    parent = {}
    for j in robot.findall("joint"):
        if j.get("type") != "fixed":
            raise ValueError(f"joint {j.get('name')} is not fixed")
        child, origin = j.find("child").get("link"), j.find("origin")
        if child in parent:
            raise ValueError(f"{child} has two parents")
        t = np.eye(4)
        t[:3, :3] = rot_rpy(*map(float, origin.get("rpy").split()))
        t[:3, 3] = [float(v) for v in origin.get("xyz").split()]
        parent[child] = (j.find("parent").get("link"), t)
    roots = [l for l in links if l not in parent]
    if roots != [ROOT]:
        raise ValueError(f"expected the single root {ROOT}, found {roots}")
    poses = {ROOT: np.eye(4)}

    def pose(link, depth=0):
        if depth > len(links):
            raise ValueError("loop in the joint tree")
        if link not in poses:
            up, t = parent[link]
            poses[link] = pose(up, depth + 1) @ t
        return poses[link]
    return {l: pose(l) for l in links}


def check(spec):
    poses = read_urdf(URDF)
    to_kit = np.linalg.inv(poses[KIT])
    problems, seen = [], {ROOT, KIT}
    worst_pos = worst_ang = 0.0

    def compare(link, pos_m, axes):
        nonlocal worst_pos, worst_ang
        seen.add(link)
        if link not in poses:
            problems.append(f"{link}: missing in the URDF")
            return
        t = to_kit @ poses[link]
        dp = float(np.linalg.norm(t[:3, 3] - pos_m))
        # Chordal distance is stable near zero, unlike acos of the trace.
        da = 2 * math.asin(min(1.0, float(np.linalg.norm(t[:3, :3] - axes)) / (2 * math.sqrt(2))))
        worst_pos, worst_ang = max(worst_pos, dp), max(worst_ang, da)
        if dp > POS_TOL_M or da > ANGLE_TOL_RAD:
            problems.append(f"{link}: off by {dp * 1000:.4f} mm and {math.degrees(da):.5f} deg")

    if abs(poses[KIT][2, 3] - kit_height_m(spec)) > POS_TOL_M:
        problems.append("kit height above ground differs from the spec")
    for sid, link, pos, rpy in sensor_frames(spec):
        axes, pos_m = spec_axes(rpy), np.array(pos, float) / 1000
        compare(link, pos_m, axes)
        if link.startswith("camera_"):  # optical frame: x right, y down, z forward
            compare(link.replace("_link", "_optical"), pos_m,
                    np.column_stack([-axes[:, 1], -axes[:, 2], axes[:, 0]]))
    problems += [f"{l}: in the URDF but not in the spec" for l in poses if l not in seen]

    if URDF.read_text() != make_urdf(spec):
        problems.append("rk1.urdf is older than the spec, run generate.py")
    if SENSORS.read_text() != make_sensors(spec):
        problems.append("sensors.yaml is older than the spec, run generate.py")
    data = yaml.safe_load(SENSORS.read_text())
    entries = data["cameras"] + data["lidars"] + data["radars"] + [v for v in data["navigation"].values() if isinstance(v, dict)]
    problems += [f"sensors.yaml frame {e['frame_id']} is not in the URDF" for e in entries if e["frame_id"] not in poses]
    topics = {t for c in data["cameras"] for t in c["topics"].values()} | {e["topic"] for e in entries if "topic" in e}
    problems += [f"visionconnect map: {t} is not a kit topic" for t in data["visionconnect"]["topics"].values() if t not in topics]
    if LAUNCH.exists():  # the names on the left side must exist in the launch file or in a node
        text = LAUNCH.read_text() + "".join(f.read_text() for f in sorted(NODES.glob("node_*.cpp")))
        problems += [f"visionconnect map: {t} is not used in this repository" for t in data["visionconnect"]["topics"] if f'"{t}"' not in text]
    slots = [(c["csi_port_index"], c["virtual_channel"]) for c in data["cameras"]]
    if len(slots) != len(set(slots)):
        problems.append("two cameras share one CSI port and virtual channel")
    for c in data["cameras"]:  # the vertical field of view that follows from the horizontal one, against the spec
        i = c["intrinsics"]
        if abs(i["implied_fov_v_deg"] - i["spec_fov_v_deg"]) > 1:
            problems.append(f"{c['id']}: lens gives {i['implied_fov_v_deg']} deg vertical, spec has {i['spec_fov_v_deg']}")

    print(f"{len(seen) - 2} sensor frames compared with {SPEC.name}: worst position error {worst_pos * 1e6:.3f} um, "
          f"worst angle error {math.degrees(worst_ang):.7f} deg")
    print("\n".join("FAIL " + p for p in problems) or "PASS")
    return not problems


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true", help="check the files on disk, write nothing")
    args = ap.parse_args()
    spec = yaml.safe_load(SPEC.read_text())
    if not args.check:
        URDF.write_text(make_urdf(spec))
        SENSORS.write_text(make_sensors(spec))
    sys.exit(0 if check(spec) else 1)
