"""Own isolated launch processes and retain each simulation's evidence."""
from contextlib import ExitStack, contextmanager
import os
from pathlib import Path
import signal
import subprocess
import time
from uuid import uuid4

import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from domain_coordinator import domain_id
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor


def live_members(group):
    for path in Path("/proc").glob("[0-9]*/stat"):
        try:
            fields = path.read_text().rsplit(")", 1)[1].split()
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        if fields[0] != "Z" and int(fields[2]) == group:
            return True
    return False


@contextmanager
def process_group(args, env, log):
    with log.open("w") as out:
        proc = subprocess.Popen(args, env=env, stdout=out, stderr=subprocess.STDOUT,
                                start_new_session=True)
        try:
            yield proc
        finally:
            if live_members(proc.pid):
                os.killpg(proc.pid, signal.SIGINT)
            deadline = time.monotonic()+10
            while live_members(proc.pid) and time.monotonic() < deadline:
                proc.poll()
                time.sleep(.05)
            if live_members(proc.pid):
                os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=10)
            deadline = time.monotonic()+10
            while live_members(proc.pid) and time.monotonic() < deadline:
                time.sleep(.05)
            assert not live_members(proc.pid), "camera test subprocesses survived shutdown"


@pytest.fixture
def camera(request):
    from camera_observer import CameraRun
    from camera_scene import write_scene
    with ExitStack() as stack:
        def start(outside=False, known_pose=False):
            run_id = uuid4().hex
            workspace = Path(__file__).resolve().parents[3]
            directory = workspace / "log/head_camera_validation" / (request.node.name + "-" + run_id)
            directory.mkdir(parents=True)
            print(f"camera evidence: {directory}", flush=True)
            minimal = Path(get_package_share_directory("robot_description")) / "worlds/minimal.sdf"
            world = directory / "scene.sdf"
            write_scene(minimal, world, outside=outside, trace_path=directory/"pose.csv",
                        known_pose=known_pose)
            node, executor, env = observer_context(stack, directory, run_id)
            ros = ["ros2", "launch", "robot_camera", "head_camera.launch.py", "gui:=false",
                   "world_file:="+str(world)]
            proc = stack.enter_context(process_group(ros, env, directory/"launch.log"))
            if known_pose:
                args = [str(Path(get_package_prefix("ros_gz_bridge")) /
                            "lib/ros_gz_bridge/parameter_bridge"),
                        "/fixture/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                        "/fixture/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"]
                stack.enter_context(process_group(args, env, directory/"reference-bridge.log"))
            return CameraRun(node, executor, proc, directory, outside, known_pose)
        yield start


def observer_context(stack, directory, run_id):
    domain = stack.enter_context(domain_id())
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), GZ_PARTITION="camera-"+run_id,
               ROS_LOG_DIR=str(directory/"ros"))
    context = Context()
    context.init(domain_id=domain)
    stack.callback(context.shutdown)
    node = rclpy.create_node("camera_observer", context=context)
    stack.callback(node.destroy_node)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    stack.callback(executor.shutdown)
    return node, executor, env


@pytest.fixture
def motion(request):
    from motion_run import MotionRun
    from motion_scene import build_scene, share

    run_id = uuid4().hex
    root = Path(__file__).resolve().parents[3] / "log/motion_camera_validation"
    directory = root / (request.node.name + "-" + run_id)
    directory.mkdir(parents=True)
    print(f"motion evidence: {directory}", flush=True)
    period = build_scene(directory)
    with ExitStack() as stack:
        node, executor, env = observer_context(stack, directory, run_id)
        drive_lib = str(Path(get_package_prefix("robot_drive")) / "lib")
        env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = os.pathsep.join(
            [drive_lib, env["GZ_SIM_SYSTEM_PLUGIN_PATH"]])
        launch = ["ros2", "launch", "robot_head", "head_control.launch.py", "gui:=false",
                  "headless_rendering:=true", f"model_file:={directory}/combined.urdf",
                  f"world_file:={directory}/scene.sdf"]
        proc = stack.enter_context(process_group(launch, env, directory / "launch.log"))
        bridge = [str(Path(get_package_prefix("ros_gz_bridge")) /
                      "lib/ros_gz_bridge/parameter_bridge"), "--ros-args",
                  "-p", f"config_file:={share('robot_camera')}/config/bridge.yaml",
                  "-p", "use_sim_time:=true"]
        camera_bridge = stack.enter_context(process_group(bridge, env, directory / "bridge.log"))
        run = MotionRun(node, executor, proc, directory, camera_bridge, period)
        stack.callback(run.close)
        yield run
    if run.report["status"] == "observations passed":
        run.report["status"] = "passed"
        run.write_report()
