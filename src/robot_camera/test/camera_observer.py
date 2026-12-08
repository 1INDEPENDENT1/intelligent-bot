"""Join camera observations to measured simulator steps and retain acceptance evidence."""
import csv
import json
import math
import os
from pathlib import Path
import time

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener


OPTICAL = "head_camera_optical_frame"


def stamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * 10**9 + stamp.nanosec


class FramePairs:
    def __init__(self):
        self.reset()

    def reset(self):
        self.pending = {"image": {}, "info": {}}
        self.ready = {}
        self.last_stamp = {}

    def add(self, kind, message):
        key = stamp_ns(message)
        if key < self.last_stamp.get(kind, key):
            self.reset()
            raise AssertionError(f"{kind} simulation epoch rewind")
        self.last_stamp[kind] = key
        self.pending[kind][key] = message
        if key in self.pending["image"] and key in self.pending["info"]:
            self.ready[key] = tuple(self.pending[name].pop(key) for name in ("image", "info"))
        for records in (*self.pending.values(), self.ready):
            while len(records) > 24:
                del records[min(records)]


def validate_frame(image, info, frame=OPTICAL):
    assert stamp_ns(image) == stamp_ns(info), "mismatched capture stamps"
    assert image.header.frame_id == info.header.frame_id == frame, "wrong frame"
    assert image.width == info.width == 640 and image.height == info.height == 480
    assert image.encoding == "rgb8" and image.step == 3 * image.width
    assert len(image.data) == image.step * image.height
    f = 320 / math.tan(math.pi/6)
    K = np.array([[f, 0, 320], [0, f, 240], [0, 0, 1]])
    for observed, expected in ((info.k.reshape(3, 3), K),
                               (info.p.reshape(3, 4), np.column_stack((K, [0, 0, 0]))),
                               (info.r.reshape(3, 3), np.eye(3))):
        assert np.allclose(observed, expected, rtol=1e-12, atol=1e-12), observed
    assert info.distortion_model == "plumb_bob" and tuple(info.d) == (0.,)*5
    return np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.width, 3)


class PoseTrace:
    """Keep the same native trace cursor from startup through all phases."""

    def __init__(self, path, pairs):
        self.path = path
        self.pairs = pairs
        self.offset = 0
        self.fields = None
        self.last_stamp = -1

    def read_available(self):
        with self.path.open() as stream:
            stream.seek(self.offset)
            while True:
                line = stream.readline()
                if not line.endswith("\n"):
                    break
                self.offset = stream.tell()
                values = next(csv.reader([line]))
                if self.fields is None:
                    self.fields = values
                    continue
                row = dict(zip(self.fields, values, strict=True))
                stamp = int(row["sim_ns"])
                if stamp <= self.last_stamp:
                    self.pairs.reset()
                    raise AssertionError("ambiguous pose stamp or simulation epoch rewind")
                self.last_stamp = stamp
                yield row


class Hold:
    def __init__(self, target):
        self.target = target
        self.start = self.previous = self.previous_stamp = self.end = None

    def observe(self, iteration, stamp, pitch):
        in_band = abs(pitch - self.target) <= math.pi / 90
        contiguous = (self.previous == iteration - 1
                      and stamp - self.previous_stamp == 1_000_000)
        if not contiguous or not in_band:
            self.start = self.end = None
        self.previous, self.previous_stamp = iteration, stamp
        if in_band:
            if self.start is None:
                self.start = stamp
            if self.end is None and stamp - self.start >= 3_000_000_000:
                self.end = stamp
            if self.end is not None and stamp > self.end:
                return self.end
        return None


def wait_until(predicate, spin, reason="observation missing"):
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        cancel = os.environ.get("ROBOT_DESCRIPTION_TEST_CANCEL_FILE")
        if cancel and Path(cancel).exists():
            raise RuntimeError("interrupted")
        value = predicate()
        if value:
            return value
        spin(timeout_sec=0.01)
    raise AssertionError(reason)


class CameraRun:
    def __init__(self, node, executor, process, directory, outside, reference):
        self.node, self.executor, self.process = node, executor, process
        self.directory, self.outside = directory, outside
        self.reference = reference
        self.pairs = FramePairs()
        self.trace = PoseTrace(directory / "pose.csv", self.pairs)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.target = node.create_publisher(Float64, "/head/pitch/target", 10)
        prefix = "/fixture/camera" if reference else "/head/camera"
        node.create_subscription(Image, prefix+"/image_raw",
                                 lambda m: self.pairs.add("image", m), qos_profile_sensor_data)
        node.create_subscription(CameraInfo, prefix+"/camera_info",
                                 lambda m: self.pairs.add("info", m), qos_profile_sensor_data)

    def spin(self, timeout_sec):
        assert self.process.poll() is None, f"launch exited; see {self.directory}"
        self.executor.spin_once(timeout_sec=timeout_sec)

    def pair_at(self, ns):
        image, info = self.pairs.ready[ns]
        rgb = validate_frame(image, info, "fixture_optical" if self.reference else OPTICAL)
        if not self.reference:
            tf = self.buffer.lookup_transform("head_link", OPTICAL, Time.from_msg(image.header.stamp))
            p, q = tf.transform.translation, tf.transform.rotation
            assert np.allclose([p.x,p.y,p.z], [.046,0,0], rtol=0, atol=1e-12)
            actual = np.array([q.x,q.y,q.z,q.w])
            expected = np.array([-.5,.5,-.5,.5])
            assert min(np.linalg.norm(actual-expected), np.linalg.norm(actual+expected)) < 1e-12
        return rgb, info

    def next_frame(self, after=-1):
        def available():
            for ns in sorted(self.pairs.ready):
                if ns <= after:
                    continue
                image = self.pairs.ready[ns][0]
                if self.reference or self.buffer.can_transform("head_link", OPTICAL,
                                                                Time.from_msg(image.header.stamp)):
                    self.pair_at(ns)
                    return ns
        return wait_until(available, self.spin, f"fresh image/calibration/TF missing: {self.directory}")

    def save_capture(self, label, ns):
        rgb, info = self.pair_at(ns)
        np.save(self.directory / (label + ".npy"), rgb)
        record = {"capture_ns": ns, "frame": info.header.frame_id,
                  "width": info.width, "height": info.height, "K": info.k.tolist(),
                  "P": info.p.tolist(), "R": info.r.tolist(), "D": list(info.d)}
        (self.directory / (label + ".json")).write_text(json.dumps(record, indent=2))
        return rgb, info, record

    def save(self, label, ns, xyz, quat, metadata):
        from camera_geometry import assess_frame
        rgb, info, record = self.save_capture(label, ns)
        record.update(metadata, head_xyz=xyz, head_xyzw=quat, outside=self.outside)
        try:
            result = assess_frame(rgb, xyz, quat, info.k.reshape(3,3), outside=self.outside)
            record.update(result=result, status="PASS")
            return result
        except Exception as error:
            record.update(status="FAIL", reason=str(error))
            raise
        finally:
            (self.directory / (label + ".json")).write_text(json.dumps(record, indent=2))

    def reference_capture(self):
        ns = self.next_frame()
        self.save("reference", ns, [.147,0,.075], [0,0,0,1], {"fixture":"surveyed static camera"})

    def observe_phase(self, label, target):
        wait_until(self.target.get_subscription_count, self.spin, "head controller missing")
        self.next_frame()
        wait_until(lambda: self.trace.path.exists() and self.trace.path.stat().st_size,
                   self.spin, "pose recorder missing")
        # Validate all recorded steps, including the boundary between phases.
        for _ in self.trace.read_available():
            pass
        self.target.publish(Float64(data=target))
        return self.observe_hold(label, target)

    def observe_hold(self, label, target):
        hold, eligible = Hold(target), {}

        def match():
            for row in self.trace.read_available():
                ns = int(row["sim_ns"])
                end = hold.observe(int(row["iteration"]), ns, float(row["pitch"]))
                if end is not None:
                    eligible[ns] = row, end
            for ns in sorted(self.pairs.ready):
                if ns in eligible:
                    return ns, *eligible[ns]
        ns, row, end = wait_until(match, self.spin, f"no fresh in-band camera/pose pair: {label}")
        xyz = [float(row["head_"+v]) for v in ("x","y","z")]
        quat = [float(row["head_q"+v]) for v in ("x","y","z","w")]
        return self.save(label, ns, xyz, quat, dict(target=target, hold_end_ns=end, pose=row))
