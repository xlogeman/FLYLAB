"""Run with the built yolo_track_node path in an isolated ROS domain."""
import json
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node("light_start_test")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    profile = node.create_publisher(String, "/flylab/track_profile", qos)
    roi = node.create_publisher(String, "/test_roi", qos)
    cmd = node.create_publisher(String, "/test_cmd", 1)
    image = node.create_publisher(Image, "/test_image", 1)
    reports = []
    node.create_subscription(String, "/test_info", lambda m: reports.append(json.loads(m.data)), 10)
    profile.publish(String(data="light"))
    roi.publish(String(data='{"roi":[20,20,64,64]}'))
    frame = Image(width=128, height=128, encoding="bgr8", step=384, data=bytes(128*384))
    proc = subprocess.Popen([
        sys.argv[1], "--ros-args", "-p", "reid_model:=/missing/reid.onnx",
        "-p", "cmd_topic:=/test_cmd", "-p", "roi_topic:=/test_roi",
        "-p", "image_topic:=/test_image", "-p", "info_topic:=/test_info"])
    try:
        for mode, selected in [("light", True), ("enhanced", False), ("light", True)]:
            reports.clear()
            profile.publish(String(data=mode))
            if selected:
                roi.publish(String(data='{"roi":[20,20,64,64]}'))
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                assert proc.poll() is None, "node exited"
                cmd.publish(String(data="track_start"))
                image.publish(frame)
                rclpy.spin_once(node, timeout_sec=0.1)
                if reports:
                    assert reports[-1]['track_state'] == reports[-1]['state']
                if any(m.get("perf", {}).get("profile") == mode and
                       bool(m["sel"]) == selected for m in reports):
                    break
            else:
                raise RuntimeError((mode, reports[-2:]))
            print("PASS", mode, selected)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
