import math

import numpy as np
import pytest
import rclpy
from domain_coordinator import domain_id
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from camera_observer import FramePairs, Hold, validate_frame, wait_until


def messages():
    image = Image(width=640, height=480, encoding="rgb8", step=1920,
                  data=bytes(1920 * 480))
    f = 320 / math.tan(math.pi / 6)
    K = [f, 0., 320., 0., f, 240., 0., 0., 1.]
    info = CameraInfo(width=640, height=480, k=K, r=np.eye(3).flatten(),
                      p=[f,0.,320.,0.,0.,f,240.,0.,0.,0.,1.,0.],
                      distortion_model="plumb_bob", d=[0.] * 5)
    for msg in (image, info):
        msg.header.frame_id = "head_camera_optical_frame"
        msg.header.stamp.sec = 1
    return image, info


@pytest.mark.parametrize("reverse", [False, True])
def test_exact_pair_with_either_arrival_order(reverse):
    pairs = FramePairs()
    messages_in_order = list(zip(("image", "info"), messages()))
    for kind, msg in reversed(messages_in_order) if reverse else messages_in_order:
        pairs.add(kind, msg)
    assert list(pairs.ready) == [10**9]
    assert validate_frame(*pairs.ready[10**9]).shape == (480, 640, 3)


@pytest.mark.parametrize("fault", ["frame", "dimensions", "payload", "stride", "K", "P", "R", "D"])
def test_invalid_pair_fails(fault):
    image, info = messages()
    if fault == "frame": info.header.frame_id = "head_link"
    elif fault == "dimensions": info.width = 320
    elif fault == "payload": image.data = bytes(4)
    elif fault == "stride": image.step = 640
    elif fault == "K": info.k[0] = float("nan")
    elif fault == "P": info.p[3] = 1
    elif fault == "R": info.r[0] = 0
    elif fault == "D": info.d[0] = 1
    with pytest.raises(AssertionError):
        validate_frame(image, info)


def test_missing_calibration_and_epoch_reset():
    image, info = messages()
    pairs = FramePairs()
    pairs.add("image", image)
    info.header.stamp.nanosec = 1
    pairs.add("info", info)
    assert not pairs.ready
    pairs.reset()
    info.header.stamp.nanosec = 0
    pairs.add("info", info)
    assert not pairs.ready


def test_hold_needs_contiguous_native_steps_and_strictly_later_capture():
    hold = Hold(0.)
    assert hold.observe(1, 0, 0.) is None
    assert hold.observe(2, 3 * 10**9, 0.) is None  # Timestamp gap.
    assert hold.end is None
    assert hold.observe(4, 3 * 10**9 + 1_000_000, 0.) is None  # Step gap.
    start = 3 * 10**9 + 1_000_000
    for step in range(1, 3001):
        assert hold.observe(4 + step, start + step * 1_000_000, 0.) is None
    assert hold.observe(3005, start + 3_001_000_000, 0.) == start + 3_000_000_000
    assert hold.observe(3006, start + 3_002_000_000, math.pi / 4) is None


def test_native_rewind_between_phases_cannot_pair_with_old_capture(tmp_path):
    from camera_observer import PoseTrace

    trace_file = tmp_path / "pose.csv"
    trace_file.write_text("iteration,sim_ns,pitch\n1,1000000000,0\n")
    pairs = FramePairs()
    for kind, msg in zip(("image", "info"), messages()):
        pairs.add(kind, msg)
    trace = PoseTrace(trace_file, pairs)
    assert len(list(trace.read_available())) == 1

    with trace_file.open("a") as out:
        out.write("2,0,0\n3,1000000000,0\n")
    with pytest.raises(AssertionError, match="epoch rewind"):
        list(trace.read_available())
    assert not pairs.ready


def test_camera_stream_rewind_invalidates_pending_pairs():
    pairs = FramePairs()
    image, info = messages()
    pairs.add("image", image)
    pairs.add("info", info)
    image.header.stamp.sec = 0
    with pytest.raises(AssertionError, match="epoch rewind"):
        pairs.add("image", image)
    assert not pairs.ready


def test_ros_sensor_qos_pair():
    with domain_id() as domain:
        context = Context()
        context.init(domain_id=domain)
        node = rclpy.create_node("camera_interface_test", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        try:
            pairs = FramePairs()
            pubs = []
            for name, kind in (("image", Image), ("info", CameraInfo)):
                node.create_subscription(kind, name, lambda m, n=name: pairs.add(n, m),
                                         qos_profile_sensor_data)
                pubs.append(node.create_publisher(kind, name, qos_profile_sensor_data))
            wait_until(lambda: all(p.get_subscription_count() for p in pubs), executor.spin_once)
            for pub, msg in zip(pubs, messages()): pub.publish(msg)
            wait_until(lambda: pairs.ready, executor.spin_once)
            assert validate_frame(*pairs.ready[10**9]).shape == (480, 640, 3)
        finally:
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
