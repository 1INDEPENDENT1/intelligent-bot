"""Exercise the installed launch with a real ROS command publisher."""
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
from uuid import uuid4

from domain_coordinator import domain_id
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy

from robot_drive.msg import TrackCommand, TrackDriveState


def live_group_members(group):
    members = []
    for path in Path("/proc").glob("[0-9]*/stat"):
        try:
            fields = path.read_text().rsplit(")", 1)[1].split()
            if int(fields[2]) == group and fields[0] != "Z":
                members.append(path.parent.name)
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    return members


@contextmanager
def simulator(domain, partition, directory, gui):
    env = {
        **os.environ,
        "ROS_DOMAIN_ID": str(domain), "GZ_PARTITION": partition,
        "ROS_LOG_DIR": str(directory / "ros"),
    }
    with (directory / "launch.log").open("w") as log:
        process = subprocess.Popen(
            ["ros2", "launch", "robot_drive", "drive.launch.py", f"gui:={gui}",
             "motor_voltage_v:=6", "command_timeout_s:=0.25"],
            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            yield process
        finally:
            if live_group_members(process.pid):
                os.killpg(process.pid, signal.SIGINT)
            deadline = time.monotonic() + 10
            while live_group_members(process.pid) and time.monotonic() < deadline:
                process.poll()
                time.sleep(0.05)
            if live_group_members(process.pid):
                os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
            deadline = time.monotonic() + 5
            while live_group_members(process.pid) and time.monotonic() < deadline:
                time.sleep(0.05)
            assert not live_group_members(process.pid), "Test-owned launch processes survived cleanup"


@pytest.fixture
def drive(tmp_path):
    with domain_id() as domain:
        context = Context()
        context.init(domain_id=domain)
        node = rclpy.create_node("drive_launch_observer", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        samples = []
        subscription = node.create_subscription(
            TrackDriveState, "/track_drive/state", samples.append,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        command = node.create_publisher(TrackCommand, "/track_drive/command", 10)
        gui = os.environ.get("ROBOT_DRIVE_TEST_GUI", "false")
        try:
            with simulator(domain, f"drive-{uuid4().hex}", tmp_path, gui) as process:
                def observe(predicate, renew=False):
                    start = len(samples)
                    deadline = time.monotonic() + 25
                    next_send = 0.0
                    while time.monotonic() < deadline:
                        cancel = os.environ.get("ROBOT_DESCRIPTION_TEST_CANCEL_FILE")
                        if cancel and Path(cancel).exists():
                            raise RuntimeError("Test run interrupted")
                        assert process.poll() is None, (tmp_path / "launch.log").read_text()
                        now = time.monotonic()
                        if renew and now >= next_send:
                            command.publish(TrackCommand(direction=TrackCommand.FORWARD, drive=0.5))
                            next_send = now + 0.05
                        executor.spin_once(timeout_sec=0.02)
                        if len(samples) > start and predicate(samples[-1]):
                            return samples[-1]
                    pytest.fail(f"Required state missing from ROS trace: {tmp_path}")

                idle = observe(lambda s: s.chassis_state_valid and all(s.front_speed_valid))
                assert idle.state_reason == TrackDriveState.STARTUP
                yield command, observe, idle
        finally:
            with (tmp_path / "state.jsonl").open("w") as trace:
                for sample in samples:
                    trace.write(json.dumps({
                        "step": sample.step, "epoch": sample.epoch,
                        "stamp_ns": sample.header.stamp.sec * 10**9 + sample.header.stamp.nanosec,
                        "direction": sample.direction, "reason": sample.state_reason,
                        "accepted": sample.accepted_count, "rejected": sample.rejected_count,
                        "world_x": sample.chassis_pose.position.x,
                        "motor_speed_rad_s": list(sample.motor_speed_rad_s),
                        "motor_torque_nm": list(sample.motor_torque_nm),
                    }) + "\n")
            missed = sum(
                max(0, following.step - previous.step - 1)
                for previous, following in zip(samples, samples[1:])
                if following.epoch == previous.epoch
            )
            (tmp_path / "state-summary.json").write_text(json.dumps({
                "received_samples": len(samples), "missed_steps": missed,
            }) + "\n")
            node.destroy_subscription(subscription)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()


def forward_observation(observe, idle):
    return observe(
        lambda s: s.chassis_state_valid and all(s.front_speed_valid)
        and all(value > 0 for value in s.motor_speed_rad_s)
        and s.chassis_pose.position.x > idle.chassis_pose.position.x
        and any(value > 0 for value in s.motor_torque_nm),
        renew=True,
    )


def test_launch_forward_and_explicit_stop(drive):
    command, observe, idle = drive
    moving = forward_observation(observe, idle)
    command.publish(TrackCommand(direction=TrackCommand.STOP, drive=0.0))

    stopped = observe(lambda s: s.state_reason == TrackDriveState.EXPLICIT_STOP)

    assert stopped.accepted_count > moving.accepted_count
    assert list(stopped.motor_torque_nm) == [0.0] * 4
    assert not stopped.deadline_active


def test_launch_publisher_loss_and_recovery(drive):
    command, observe, idle = drive
    moving = forward_observation(observe, idle)
    renewed = observe(lambda s: s.accepted_count > moving.accepted_count, renew=True)
    command.publish(TrackCommand(direction=99, drive=0.5))
    rejected = observe(lambda s: s.rejected_count > renewed.rejected_count)
    expired = observe(lambda s: s.state_reason == TrackDriveState.EXPIRED)
    recovered = forward_observation(observe, idle)

    assert rejected.last_rejection == TrackDriveState.INVALID_DIRECTION
    assert list(expired.motor_torque_nm) == [0.0] * 4
    assert recovered.accepted_count > expired.accepted_count
    assert any(value > 0.0 and math.isfinite(value) for value in recovered.motor_speed_rad_s)


def test_launch_rejects_timeout_outside_wire_range():
    process = subprocess.run(
        ["ros2", "launch", "robot_drive", "drive.launch.py", "gui:=false",
         "motor_voltage_v:=6", "command_timeout_s:=2147483648"],
        capture_output=True, text=True, timeout=20,
    )

    assert process.returncode != 0
    assert "command_timeout_s" in process.stdout + process.stderr
