"""Exercise the real ROS nodes one input frame at a time with a fixed YOLO output."""
import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import onnx
from onnx import helper as h, TensorProto
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def face_outputs():
    # SCRFD returns scores, distances and landmarks at three strides.
    for width in (1, 4, 10):
        for stride in (8, 16, 32):
            side = 128 // stride
            count = 2 * side * side
            values = [0.] * (count * width)
            if stride == 8:
                for pos, score, radius in ((8, 0.95, 4), (2, 0.85, 1.5)):
                    start = 2 * (pos * side + pos) * width
                    if width == 1:
                        values[start] = score
                    elif width == 4:
                        values[start:start + 4] = [radius] * 4
            yield f"face_{width}_{stride}", [count, width], values


def fixture(path, kind):
    segment = kind == "seg"
    # A central box and, for segmentation, a second box clipped at the top left.
    channels = [64, 64, 64, 64, 0.95, 0] + ([1, 0] if segment else [])
    edge = [4, 4, 24, 24, 0, 0.9, 0, 1] if segment else [0] * len(channels)
    if kind == "obb":
        channels = [64, 64, 64, 24, 0.785398, 0.95, 0]
        edge = [14, 14, 20, 16, 0, 0, 0.90]
    if kind == "pose":
        channels = [64, 64, 64, 64, 0.95] + [64, 64, 0.9] * 17
        edge = [14, 14, 20, 20, 0.9] + [14, 14, 0.9] * 16 + [14, 14, 0.1]
    anchors = max(16, len(channels) + 1)
    outputs = [("boxes", [1, len(channels), anchors],
                [v for c, e in zip(channels, edge) for v in [c, e] + [0] * (anchors - 2)])]
    if segment:
        outputs.append(("proto", [1, 2, 32, 32],
                        [1] * 1024 + [1 if x < 2 else -1 for _ in range(32) for x in range(32)]))
    if kind == "face":
        outputs = list(face_outputs())
    nodes, results = [], []
    for name, shape, values in outputs:
        tensor = h.make_tensor(name, TensorProto.FLOAT, shape, values)
        nodes.append(h.make_node("Constant", [], [name], value=tensor))
        results.append(h.make_tensor_value_info(name, TensorProto.FLOAT, shape))
    image = h.make_tensor_value_info("image", TensorProto.FLOAT, [1, 3, 128, 128])
    graph = h.make_graph(nodes, "selection", [image], results)
    onnx.save(h.make_model(graph, ir_version=7, opset_imports=[h.make_opsetid("", 13)]), str(path))


def exercise(node, proc, kind, missing, log, recovery_model):
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    profile = node.create_publisher(String, "/flylab/track_profile", retained)
    select = node.create_publisher(String, "/flylab/vision_select", 1)
    cmd = node.create_publisher(String, "/test_cmd", 1)
    image = node.create_publisher(Image, "/test_image", 1)
    reports, masks, annotations = [], [], []
    node.create_subscription(
        String, "/test_anno", lambda m: annotations.append(json.loads(m.data)), 10)
    if kind == "track":
        roi = node.create_publisher(String, "/test_roi", retained)
    node.create_subscription(
        String, "/test_info", lambda m: reports.append(json.loads(m.data)), 10)
    if kind == "seg":
        node.create_subscription(Image, "/test_mask", masks.append, qos_profile_sensor_data)

    def wait(predicate, label):
        deadline = time.monotonic() + 10
        while not predicate():
            if proc.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"{label}: exit={proc.poll()}, reports={reports[-2:]}")
            rclpy.spin_once(node, timeout_sec=0.05)

    wait(lambda: all(p.get_subscription_count() for p in (profile, select, cmd, image))
         and node.count_publishers("/test_info") and node.count_publishers("/test_anno")
         # Face task subscription is created after the two models finish loading.
         and (kind != "face" or node.count_subscribers("/flylab/face_task"))
         and (kind != "track" or roi.get_subscription_count())
         and (kind != "seg" or node.count_publishers("/test_mask")),
         "DDS discovery")
    cmd.publish(String(data=kind + "_start"))
    frame = Image(width=128, height=128, encoding="bgr8", step=384, data=bytes(128*384))

    def step(mode, locked, event=None, crops=None, active=None, roi_started=False):
        profile.publish(String(data=mode))
        if event:
            select.publish(String(data=json.dumps(event)))
        # Allow separate command callbacks to run and clear the 33 ms panel throttle.
        time.sleep(0.15)
        reports.clear()
        annotations.clear()
        masks.clear()
        frame.header.stamp.sec += 1
        image.publish(frame)
        wait(lambda: reports, f"frame {frame.header.stamp.sec}: {mode} {event}")
        report = reports[0]
        phase = "TRACK" if locked else "IDLE"
        assert report["track_state"] == phase and bool(report["sel"]) == locked, report
        if kind == "track":
            assert report["state"] == phase, report
        if roi_started:
            # Forced ROI transition reports omit per-frame metrics.
            assert report["count"] == 0 and "perf" not in report, report
            return
        perf = report["perf"]
        assert perf["fps"] >= 0 and perf["infer_ms"] >= 0, report
        # Segmentation reports the full detection count even when showing one mask.
        if kind == "face":
            expected_x = [16] if event == edge_click else [64] if locked else [64, 16]
            assert report["count"] == len(expected_x), report
            assert [item["x"] for item in report["items"]] == expected_x, report
            assert report["task"] == "headpose", report
            assert ["result" in i for i in report["items"]] == [True] + [False] * (len(expected_x) - 1)
            wait(lambda: annotations, "face overlay")
            boxes = [i["box"] for i in annotations[-1]["items"] if i["type"] == "bbox"]
            assert [x + w / 2 for x, y, w, h in boxes] == expected_x, boxes
        elif kind == "pose":
            expected_people = [14] if event == edge_click else [64] if locked else [64, 14]
            assert report["count"] == len(expected_people), report
            assert [i["x"] for i in report["items"]] == expected_people, report
            wait(lambda: annotations, "pose overlay")
            shapes = annotations[-1]["items"]
            points = [i["point"][0] for i in shapes if i["type"] == "point"]
            assert set(points) == set(expected_people), shapes
            for item in report["items"]:
                expected = 17 if item["x"] == 64 else 16
                assert item["kpts_total"] == 17 and item["kpts"] == expected, item
                assert points.count(item["x"]) == expected, shapes
            assert [i["text"] for i in shapes if i["type"] == "text"] == (
                ["1"] if locked else ["1", "2"])
        elif kind == "obb":
            assert report["count"] == len(report["items"]) == (1 if locked else 2), report
            wait(lambda: annotations, "OBB overlay")
            shapes = annotations[-1]["items"]
            assert sum(i["type"] == "polyline" for i in shapes) == report["count"], shapes
            item = report["items"][0]
            if event == edge_click:
                assert item["x"] == 14 and item["angle"] == 0, item
            else:
                assert (item["w"], item["h"], item["angle"]) == (64, 24, 45), item
        else:
            assert report["count"] == (2 if kind == "seg" else 1), report
        assert perf["requested_profile"] == mode, report
        expected = active or mode
        assert perf["profile"] == expected, report
        if crops is not None:
            assert perf["crops"] == crops, report
        if kind == "seg" and locked:
            wait(lambda: masks, "selected mask")
            assert masks[0].header.stamp == frame.header.stamp
            pixels = masks[0].data
            if event == edge_click:
                assert pixels[0] == 255 and pixels[7] == 255 and pixels[8] == 0
                assert pixels[15 * 128] == 255 and pixels[16 * 128] == 0
            else:
                assert pixels[64 * 128 + 64] == 255 and pixels[0] == 0
        elif kind == "seg":
            # Current contract: unlocked frames do not publish even an empty mask.
            deadline = time.monotonic() + 0.1
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
            assert not masks, f"unexpected mask on idle frame {frame.header.stamp.sec}"

    edge_click = {"point": [2, 2]}
    click = {"point": [64, 64]}
    reset = {"reset": True}
    step("standard", False)
    if kind == "obb":
        # Inside the axis-aligned envelope, outside the rotated polygon.
        step("standard", False, {"point": [40, 88]})
    elif kind not in ("track", "pose", "face"):
        wait(lambda: annotations, "first annotations")
        items = annotations[0]["items"]
        label = next(i for i in items if i.get("label", i.get("text", "")).startswith("person "))
        assert label["color"] == [255, 20, 20], items
        if kind == "seg":
            assert items[0]["type"] == "polyline" and items[0]["color"] == label["color"], items
    if missing:
        # A real click forces lazy initialization, unlike a profile change alone.
        fallback = "light" if kind != "track" else "standard"
        step("standard", kind != "track", click, 0, fallback)
        if kind == "track":
            wait(lambda: "missing.onnx" in log.read_text(), "missing ReID diagnostic")
        step("standard", kind != "track", active=fallback)
        if recovery_model:
            (log.parent / "missing.onnx").symlink_to(Path(recovery_model).resolve())
            step("standard", True, click, 1)
            step("light", False)
        else:
            step("light", kind != "track")
    else:
        # A YOLO click initializes once without re-matching the same frame.
        step("standard", True, click, 1)
        step("stabilized", True)
        step("enhanced", True)
        step("light", False)
    step("light", True, click, 0)
    if kind in ("seg", "obb", "pose", "face"):
        if kind in ("obb", "pose"):
            edge_click = {"point": [14, 14]}
        if kind == "face":
            edge_click = {"point": [16, 16]}
        step("light", True, edge_click, 0)
    step("light", False, reset)
    step("light", False)
    # Let the valid click reach the pending slot before sending a bad second coordinate.
    select.publish(String(data=json.dumps(click)))
    time.sleep(0.15)
    step("light", True, {"point": [0, "bad"]})
    step("light", True, {"reset": False})
    if kind == "track":
        roi.publish(String(data=json.dumps(reset)))
        step("light", True)
        roi.publish(String(data=json.dumps({"roi": [32, 32, 64, 64]})))
        time.sleep(0.15)
        step("light", False, reset)
        select.publish(String(data=json.dumps(reset)))
        time.sleep(0.15)
        roi.publish(String(data=json.dumps({"roi": [32, 32, 64, 64]})))
        step("light", True, roi_started=True)
        step("light", True)
    annotations.clear()
    cmd.publish(String(data=kind + "_stop"))
    wait(lambda: any(not a["items"] for a in annotations), "stop clears annotations")
    cmd.publish(String(data=kind + "_start"))
    step("light", False)
    step("standard", False)


def main():
    executable, kind, model, *extra = sys.argv[1:]
    with tempfile.TemporaryDirectory() as tmp:
        detector = Path(tmp) / "fixture.onnx"
        fixture(detector, kind)
        log = Path(tmp) / "node.log"
        params = dict(model=detector, input_size=128, image_topic="/test_image",
                      cmd_topic="/test_cmd", annotation_topic="/test_anno", info_topic="/test_info",
                      reid_model=Path(tmp) / "missing.onnx" if model == "missing" else model)
        if kind == "face":
            params.update(facex_task="headpose", facex_topk=1,
                          facex_model=Path(__file__).resolve().parents[1] / "models/face/facexformer.onnx")
        if kind == "track":
            params["roi_topic"] = "/test_roi"
        if kind == "seg":
            params["mask_topic"] = "/test_mask"
        args = [executable, "--ros-args"]
        for key, value in params.items():
            args.extend(["-p", f"{key}:={value}"])
        rclpy.init(args=[])
        node = rclpy.create_node("selection_test")
        with log.open("w") as output, subprocess.Popen(
                args, stdout=output, stderr=subprocess.STDOUT) as proc:
            try:
                exercise(node, proc, kind, model == "missing", log, extra[0] if extra else None)
            except Exception:
                print(log.read_text(), file=sys.stderr)
                raise
            finally:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                node.destroy_node()
                rclpy.shutdown()


if __name__ == "__main__":
    main()
