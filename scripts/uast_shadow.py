"""Measure UAST with live inputs. Discard all application outputs including TF."""
import sys
import time
from pathlib import Path
from unittest.mock import patch

root = Path(__file__).resolve().parents[1] / "ros2_ws/src"
sys.path.insert(0, str(root / "UAST"))
import test_uast_ros as u


class Sink:
    def publish(self, msg):
        pass

    def get_subscription_count(self):
        return 0


class Observer(u.UASTNet):
    node_name = "uast_shadow"

    def create_publisher(self, *args, **kwargs):
        return Sink()

def observe(node):
    assert isinstance(node.ctrl_pub, Sink)
    end = time.monotonic() + 22.
    while time.monotonic() < end:
        u.rclpy.spin_once(node, timeout_sec=.1)


if __name__ == "__main__":
    cfg = u.YAML().load(root / "flylab_flight/configs/uast/uast.yaml")
    cfg["use_tensorrt"] = False
    with patch.object(u.rclpy, "spin", observe), patch.object(u, "TransformBroadcaster"):
        Observer(cfg, str(root / "UAST/saved/epoch50.pth"))
