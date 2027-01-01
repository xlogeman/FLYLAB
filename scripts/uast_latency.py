"""Passive ROS 2 probe. Run after sourcing the workspace."""
import sys
import time
from collections import Counter, defaultdict
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 15
    rclpy.init(args=[])
    node = rclpy.create_node("uast_latency_probe")
    rows = defaultdict(list)
    counts = Counter()
    images = defaultdict(dict)
    cam = "/airsim/cam/uast_cam/"

    def record(key, msg):
        stamp = msg.header.stamp
        rows[key].append((time.time(), stamp.sec + stamp.nanosec * 1e-9))
        if key in ("display", "rgb"):
            images[key].setdefault(hash(memoryview(msg.data).tobytes()), rows[key][-1][0])
        if isinstance(msg, Image):
            counts[(key, msg.width, msg.height, msg.header.frame_id)] += 1
        if key == "mask":
            counts["nonzero" if np.any(np.frombuffer(msg.data, np.uint8)) else "empty"] += 1
        if key == "cmd":
            counts["flag_" + str(msg.trajectory_flag)] += 1

    for name, topic, cls in [
        ("display", "/flylab/display/image_raw", Image),
        ("rgb", cam+"image_raw", Image), ("depth", cam+"depth_image", Image),
        ("mask", "/flylab/seg_target_mask", Image),
        ("odom", "/airsim/odom", Odometry), ("cmd", "/planning/pos_cmd", PositionCommand)]:
        node.create_subscription(cls, topic, lambda msg, k=name: record(k, msg),
                                 qos_profile_sensor_data)
    end = time.monotonic() + duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()

    def stats(values):
        return np.round(np.percentile(values * 1000, [50, 95, 100]), 2)

    print("ms p50/p95/max", counts)
    if all(rows[k] for k in ("depth", "odom", "mask")):
        for wait in (0, .04):
            errors = []
            for t, stamp in rows["depth"]:
                pair = [[s-stamp for arrival, s in rows[k] if arrival <= t+wait]
                        for k in ("odom", "mask")]
                if all(pair):
                    errors.append([min(v, key=abs) for v in pair])
            if errors:
                e = np.array(errors)
                print("wait", wait, "pairs", len(e), "outside 100ms", (abs(e).max(axis=1)>.1).sum(),
                      "signed odom/mask minus depth ms p5/50/95",
                      np.percentile(e*1000, [5,50,95], axis=0).round(1))
    a, b = images["rgb"], images["display"]
    common = a.keys() & b.keys()
    print("unique RGB/display/matched", len(a), len(b), len(common))
    if common:
        print("RGB to display first receipt", stats(np.array([b[k]-a[k] for k in common])))
    for key, samples in rows.items():
        if len(samples) < 2:
            continue
        t, stamp = np.array(samples).T
        print(key, len(t), round(1/np.diff(t).mean(), 2), "Hz gap", stats(np.diff(t)),
              "age", stats(t-stamp))
    if rows["mask"] and rows["display"] and rows["depth"]:
        m, ms = np.array(rows["mask"]).T
        r, rs = np.array(rows["display"]).T
        d, ds = np.array(rows["depth"]).T
        _, im, ir = np.intersect1d(ms, rs, return_indices=True)
        print("matching display stamps", len(im), "/", len(m))
        if len(im):
            print("display to mask receipt", stats(m[im]-r[ir]))
            nearest = [min(abs(ms[m<=t]-stamp)) for t, stamp in zip(d, ds) if t>=m[0]]
            if nearest:
                print("nearest available mask skew", stats(np.array(nearest)))
            i = np.searchsorted(m, d)-1
            print("depth vs latest mask stamp abs", stats(abs(ds[i>=0]-ms[i[i>=0]]))
                  if np.any(i>=0) else "no overlap")


if __name__ == "__main__":
    main()
