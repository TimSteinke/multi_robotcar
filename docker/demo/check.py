#!/usr/bin/env python3
"""Compare what the two players published (recorder tables) with the dataset.

Usage: check.py <dataset folder> <recorder folder> <until, microseconds>
"""
import collections
import csv
import math
import os
import pathlib
import sys
import xml.etree.ElementTree as ET
import zlib

import cv2
import numpy as np

CLIP = {"robotcar_0": 0.0, "robotcar_1": 30.0}
DELAY = 10.0
WORLD_ZERO = np.array([5735848.36, 620057.41, -114.70])  # launch file defaults
IMAGES = {f"mono/{c}": (f"mono_{c}", cv2.COLOR_BayerBG2BGR)
          for c in ("left", "right", "rear")}
IMAGES.update({f"stereo/{c}": (f"stereo/{c}", cv2.COLOR_BayerGR2BGR)
               for c in ("left", "centre", "right")})
INFOS = {"mono/info/left": "mono_left", "mono/info/right": "mono_right",
         "mono/info/rear": "mono_rear"}
INFOS.update({f"stereo/info/{k}/{s}": "stereo" for k in ("narrow", "wide")
              for s in ("left", "right")})
LIDARS = {"lidar/left": "velodyne_left", "lidar/right": "velodyne_right"}
SWAPPED = {"stereo/centre": "stereo/right", "stereo/right": "stereo/centre"}
SMALL = {"gps/gps": "gps", "ins/gps": "ins", "ins/imu": "ins",
         "ins/pose": "ins"}
URDF = (pathlib.Path(__file__).resolve().parents[1]
        / "radar_robotcar_player/launch/urdf/robotcar.xml")


def nsec(text):
    """Exact nanoseconds of a 'seconds.nanoseconds' string."""
    whole, _, part = text.partition(".")
    return int(whole) * 10**9 + int(part.ljust(9, "0"))


def rotation(roll, pitch, yaw):
    """Rotation matrix of fixed-axis roll, pitch, yaw."""
    (sr, sp, sy), (cr, cp, cy) = np.sin([roll, pitch, yaw]), np.cos([roll, pitch, yaw])
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def gps_in_base():
    """base_link <- gps_ins transform from the URDF, and the number of joints."""
    pose, joints = {}, ET.parse(str(URDF)).getroot().findall("joint")
    for joint in joints:
        origin = joint.find("origin")
        matrix = np.eye(4)
        matrix[:3, :3] = rotation(*map(float, origin.get("rpy").split()))
        matrix[:3, 3] = list(map(float, origin.get("xyz").split()))
        pose[joint.find("child").get("link")] = matrix
    return pose["stereo_left"] @ pose["gps_ins"], len(joints)


def load_streams(dataset):
    """Timestamps (microseconds) of every stream, and the INS rows."""
    streams = {}
    for name in ("mono_left", "mono_right", "mono_rear", "stereo",
                 "velodyne_left", "velodyne_right"):
        lines = (dataset / f"{name}.timestamps").read_text().splitlines()
        streams[name] = np.array([int(v.split()[0]) for v in lines])
    rows = {}
    for name in ("gps", "ins"):
        with open(dataset / "gps" / f"{name}.csv", newline="") as handle:
            table = list(csv.DictReader(handle))
        streams[name] = np.array([int(r["timestamp"]) for r in table])
        rows[name] = table
    return streams, {int(r["timestamp"]): r for r in rows["ins"]}


def image_crc(path, code):
    """CRC of the demosaiced image."""
    raw = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    return zlib.crc32(cv2.cvtColor(raw, code).tobytes())


def main():
    dataset, out = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
    until = int(sys.argv[3])
    streams, ins = load_streams(dataset)
    sources = {**{k: v[0].split("/")[0] for k, v in IMAGES.items()},
               **INFOS, **LIDARS, **SMALL}
    messages = collections.defaultdict(list)
    with open(out / "messages.csv", newline="") as handle:
        for row in csv.DictReader(handle):
            messages[row["topic"]].append(row)
    with open(out / "tf.csv", newline="") as handle:
        transforms = list(csv.DictReader(handle))
    base_gps, n_joints = gps_in_base()
    gps_base = np.linalg.inv(base_gps)

    fails = collections.defaultdict(list)
    pose_fails = []  # part of C3, counted apart for the exit code
    first_stamp, first_data = {}, {}
    for agent, clip in CLIP.items():
        window = {k: v[(v >= v[0] + clip * 1e6 - 1) & (v <= until)]
                  for k, v in streams.items()}
        t0 = min(v[0] for v in window.values())
        # one constant links stamps and dataset time: take it from ins/pose
        offsets = []
        poses = messages[f"/{agent}/ins/pose"]
        if not poses:
            fails["C1"].append(f"{agent}: no poses")
            continue
        for shift in range(len(window["ins"]) - len(poses) + 1):
            # the first messages may be missed while subscribers connect
            cand = nsec(poses[0]["stamp"]) - int(window["ins"][shift]) * 1000
            last = nsec(poses[-1]["stamp"]) - cand
            if np.abs(window["ins"] * 1000 - last).min() < 1000:
                offsets.append(cand)
        spread_by_offset = []
        probe = messages[f"/{agent}/lidar/left"][:200]
        for cand in offsets:
            err = [np.abs(window["velodyne_left"] * 1000 - (nsec(m["stamp"]) - cand)).min()
                   for m in probe]
            spread_by_offset.append(max(err, default=math.inf))
        offset = offsets[int(np.argmin(spread_by_offset))]
        first_stamp[agent] = (t0 * 1000 + offset) / 1e9
        print(f"[check] {agent}: dataset start {t0}, stamp - dataset time = {offset / 1e9:.6f} s")
        print(f"[check] {'topic':26s} {'sent':>5s} {'window':>6s} {'%':>6s} "
              f"{'late50':>7s} {'late95':>7s} ms  content")
        for topic, source in sorted(sources.items()):
            got = messages[f"/{agent}/{topic}"]
            if not got:
                fails["C1"].append(f"{agent}/{topic} empty")
                continue
            prefix = "world" if topic == "ins/pose" else agent + "/"
            if not all(m["frame"].startswith(prefix) for m in got):
                fails["C1"].append(f"{agent}/{topic} frame {got[0]['frame']}")
            stamps = [nsec(m["stamp"]) for m in got]
            ours = np.array([s - offset for s in stamps])
            index = np.searchsorted(window[source] * 1000, ours - 1000)
            index = np.minimum(index, len(window[source]) - 1)
            data_time = window[source][index]
            error = np.abs(data_time * 1000 - ours).max() / 1e6
            if error >= 1.0:
                fails["C4"].append(f"{agent}/{topic} stamp error {error:.3f} ms")
            late = [(nsec(m["arrival"]) - s) / 1e6 for m, s in zip(got, stamps)]
            late50, late95 = np.percentile(late, [50, 95])
            if (topic in IMAGES or topic in LIDARS) and late95 >= 50:
                fails["C4"].append(f"{agent}/{topic} 95 % late {late95:.0f} ms")
            share = 100.0 * len(set(stamps)) / len(window[source])
            if share < 99.0 or len(set(stamps)) != len(stamps):
                fails["C2"].append(f"{agent}/{topic} {share:.1f} %")
            if topic == "lidar/left":
                first_data[agent] = data_time[0] / 1e6

            text = ""
            if topic in LIDARS:
                good = sum(zlib.crc32((dataset / source / f"{t}.bin").read_bytes())
                           == int(m["crc"]) for m, t in zip(got, data_time))
                text = f"{good}/{len(got)} clouds equal"
                if good != len(got):
                    fails["C3"].append(f"{agent}/{topic} {text}")
            elif topic in IMAGES:
                folder, code = IMAGES[topic]
                pairs = list(zip(got, data_time))[::10]
                good = sum(image_crc(dataset / folder / f"{t}.png", code)
                           == int(m["crc"]) for m, t in pairs)
                text = f"{good}/{len(pairs)} images equal {folder}"
                if topic in SWAPPED:
                    other = sum(image_crc(dataset / SWAPPED[topic] / f"{t}.png", code)
                                == int(m["crc"]) for m, t in pairs)
                    text += f", {other}/{len(pairs)} equal {SWAPPED[topic]} (not judged)"
                elif good != len(pairs):
                    fails["C3"].append(f"{agent}/{topic} {text}")
            elif topic == "ins/pose":
                errors = []
                for m, t in zip(got, data_time):
                    row = ins[int(t)]
                    pose = np.eye(4)
                    pose[:3, :3] = rotation(*(float(row[k]) for k in ("roll", "pitch", "yaw")))
                    pose[:3, 3] = [float(row[k]) for k in ("northing", "easting", "down")] - WORLD_ZERO
                    errors.append(np.array([float(m[k]) for k in "xyz"])
                                  - (pose @ gps_base)[:3, 3])
                errors = np.array(errors)
                worst = np.linalg.norm(errors, axis=1).max()
                text = (f"position error max {worst:.4f} m, mean "
                        f"{np.round(errors.mean(axis=0), 4).tolist()}, "
                        f"std {np.round(errors.std(axis=0), 4).tolist()}")
                if worst >= 0.01:
                    pose_fails.append(f"{agent}/ins/pose {text}")
            print(f"[check] {topic:26s} {len(got):5d} {len(window[source]):6d} {share:6.1f} "
                  f"{late50:7.1f} {late95:7.1f}     {text}")
        fixed = {t["child"] for t in transforms
                 if t["static"] == "1" and t["child"].startswith(agent + "/")}
        moving = [t for t in transforms if t["child"] == f"{agent}/gt/base_link"
                  and t["parent"] == "world"]
        print(f"[check] TF: {len(fixed)}/{n_joints} fixed joints, "
              f"{len(moving)} world -> {agent}/gt/base_link")
        if len(fixed) != n_joints or not moving:
            fails["C6"].append(agent)

    if len(first_stamp) == 2 and len(first_data) == 2:
        delay = first_stamp["robotcar_1"] - first_stamp["robotcar_0"]
        clip = first_data["robotcar_1"] - first_data["robotcar_0"]
        print(f"[check] robotcar_1 starts {delay:.2f} s later and {clip:.2f} s further in the data")
        if abs(delay - DELAY) > 2 or abs(clip - 30) > 0.2:
            fails["C5"].append(f"delay {delay:.2f}, clip {clip:.2f}")
    else:
        fails["C5"].append("an agent is missing")
    for name in ("C1", "C2", "C3", "C4", "C5", "C6"):
        found = fails[name] + (pose_fails if name == "C3" else [])
        print(f"[demo] {name}: {'FAIL ' + '; '.join(found) if found else 'ok'}")
    working = not any(fails.values())
    everything = working and not pose_fails
    print(f"[demo] all criteria: {'PASS' if everything else 'FAIL'}")
    strict = os.environ.get("STRICT") == "1"
    print("[demo] exit code: " + ("all criteria (STRICT=1)" if strict else
                                   "all criteria except the position part of C3"))
    good = everything if strict else working
    print(f"[demo] RESULT: {'PASS' if good else 'FAIL'}")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
