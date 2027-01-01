"""Offline synthetic UAST check. No subscriptions are spun or flight commands sent."""
import os
from pathlib import Path
import sys
from unittest.mock import Mock, patch
import time
import numpy as np

root = Path(__file__).resolve().parents[1] / "ros2_ws/src"
sys.path.insert(0, str(root / "UAST"))
os.environ["ROS_DOMAIN_ID"] = "101"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
import test_uast_ros as u


def check(node):
    node.ctrl_pub = Mock()
    node.tf_broadcaster = Mock()
    odom = u.Odometry()
    odom.pose.pose.orientation.w = 1.
    mask = np.zeros((360, 640), np.uint8)
    mask[150:211, 288:353] = 255
    depth = np.full(mask.shape, 7., np.float32)
    durations = []
    for _ in range(25):
        stamp = node.get_clock().now().to_msg()
        odom.header.stamp = stamp
        node.callback_odometry(odom)
        node.callback_target_mask(node._cv2_to_imgmsg(mask, "mono8", stamp, "display"))
        msg = node._cv2_to_imgmsg(depth, "32FC1", stamp, "camera")
        t = time.perf_counter()
        node.callback_depth(msg)
        node.pending.result(timeout=5)
        node.finish_plan()
        durations.append((time.perf_counter()-t)*1000)
        assert node.target_locked()
        node.control_pub(None)
    print("goal", node.noisy_goal, "depth callback ms p50/p95", np.percentile(durations, [50, 95]))
    np.testing.assert_allclose(node.noisy_goal, [7.13, 0, .08], atol=.001)
    assert node.ctrl_pub.publish.call_count == 25
    odom.pose.pose.position.x = 3.5
    node.callback_odometry(odom)
    assert node.arrive
    stamp = node.get_clock().now().to_msg()
    odom.header.stamp = stamp
    node.callback_odometry(odom)
    node.callback_target_mask(node._cv2_to_imgmsg(mask, "mono8", stamp, "display"))
    msg = node._cv2_to_imgmsg(depth - 3.5, "32FC1", stamp, "camera")
    node.callback_depth(msg)
    assert node.pending is not None
    mask.fill(0)
    node.callback_target_mask(node._cv2_to_imgmsg(mask, "mono8", stamp, "display"))
    assert not node.target_locked()
    node.pending.result(timeout=5)
    node.finish_plan()
    assert not node.target_locked() and node.stats['expired'] == 1
    node.callback_depth(msg)
    assert not node.target_locked()
    first, second = u.Pose(), u.Pose()
    first.orientation.w = 1.
    second.orientation.z = second.orientation.w = float(np.sqrt(.5))
    second.position.x = 2.
    node.pose_history.clear()
    node.pose_history.extend([(1., first), (1.08, second)])
    _, middle = node.pose_at(1.04)
    np.testing.assert_allclose([middle.position.x, middle.orientation.z], [1., np.sin(np.pi/8)])
    print("PASS")


if __name__ == "__main__":
    cfg = u.YAML().load(root / "flylab_flight/configs/uast/uast.yaml")
    cfg["use_tensorrt"] = False
    with patch.object(u.rclpy, "spin", check):
        u.UASTNet(cfg, str(root / "UAST/saved/epoch50.pth"))
