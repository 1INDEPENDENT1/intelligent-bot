"""Check launch compatibility and the model actually consumed by Harmonic."""
import importlib.util
import math
import shlex
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions


def share(package):
    return Path(get_package_share_directory(package))


def load_launch(package, filename):
    spec = importlib.util.spec_from_file_location("camera_test_launch", share(package) / "launch" / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("gui,egl,override,flags", [
    ("true", "false", None, ["-r"]),
    ("false", "false", None, ["-r", "-s"]),
    ("false", "true", "/tmp/test fixture's world.sdf", ["-r", "-s", "--headless-rendering"]),
])
def test_gazebo_world_arguments(gui, egl, override, flags):
    actions = load_launch("robot_description", "gazebo.launch.py").generate_launch_description().entities
    context = LaunchContext()
    context.launch_configurations.update(gui=gui, headless_rendering=egl)
    if override:
        context.launch_configurations["world_file"] = override
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    include = next(action for action in actions if isinstance(action, IncludeLaunchDescription))
    args = dict(include.launch_arguments)["gz_args"]
    command = perform_substitutions(context, normalize_to_list_of_substitutions(args))
    assert shlex.split(command) == flags + [override or str(share("robot_description") / "worlds/minimal.sdf")]


def test_head_forwards_world_and_render_settings(tmp_path):
    module = load_launch("robot_head", "head_control.launch.py")
    context = LaunchContext()
    context.launch_configurations.update(model_file=str(share("robot_description") / "urdf/robot.urdf"),
                                         gui="false", headless_rendering="true", world_file=str(tmp_path / "world.sdf"))
    include = next(a for a in module._setup(context) if isinstance(a, IncludeLaunchDescription))
    values = {k: perform_substitutions(context, normalize_to_list_of_substitutions(v))
              for k, v in include.launch_arguments}
    assert values["world_file"] == str(tmp_path / "world.sdf")
    assert values["headless_rendering"] == "true"


def converted(path):
    return ET.fromstring(subprocess.check_output(["gz", "sdf", "-p", str(path)], text=True))


def test_converted_sensor_and_head(tmp_path):
    from robot_camera.simulation_model import generate_model
    baseline = share("robot_description") / "urdf/robot.urdf"
    profile = yaml.safe_load((share("robot_camera") / "config/camera.yaml").read_text())
    gains = yaml.safe_load((share("robot_head") / "config/head_control.yaml").read_text())["gains"]
    model = tmp_path / "camera.urdf"
    generate_model(baseline, model, gains, profile)
    optical = ET.parse(model).find(".//joint[@name='head_camera_optical_joint']")
    assert optical.find("parent").get("link") == "head_link"
    assert optical.find("child").get("link") == "head_camera_optical_frame"
    origin = optical.find("origin")
    assert list(map(float, origin.get("xyz").split())) == [0.046, 0, 0]
    assert list(map(float, origin.get("rpy").split())) == pytest.approx([-math.pi/2, 0, -math.pi/2])
    actual, original = converted(model), converted(baseline)
    for path in [".//link[@name='head_link']/inertial", ".//joint[@name='head_pitch_joint']/axis/limit"]:
        assert ET.tostring(actual.find(path)).strip() == ET.tostring(original.find(path)).strip()
    sensor, = actual.findall(".//link[@name='head_link']/sensor[@type='camera']")
    assert list(map(float, sensor.findtext("pose").split())) == [0.046, 0, 0, 0, 0, 0]
    camera = sensor.find("camera")
    assert camera.findtext("optical_frame_id") == "head_camera_optical_frame"
    assert camera.findtext("image/width") == "640" and camera.findtext("image/height") == "480"
    assert float(camera.findtext("lens/intrinsics/fx")) == pytest.approx(320 / math.tan(math.pi/6))
    for key in ("fx", "fy", "cx", "cy"):
        assert float(camera.findtext(f"lens/projection/p_{key}")) == float(
            camera.findtext(f"lens/intrinsics/{key}"))
    assert len(actual.findall(".//plugin[@name='gz::sim::systems::JointPositionController']")) == 1


def test_camera_world_is_idempotent(tmp_path):
    from robot_camera.simulation_model import generate_world
    source = share("robot_description") / "worlds/minimal.sdf"
    first, second = tmp_path / "first.sdf", tmp_path / "second.sdf"
    generate_world(source, first)
    generate_world(first, second)
    world = ET.parse(second).find("world")
    assert world.get("name") == "minimal"
    sensors, = world.findall("plugin[@name='gz::sim::systems::Sensors']")
    assert sensors.findtext("render_engine") == "ogre2"
    assert world.find("physics/max_step_size").text == ET.parse(source).findtext("world/physics/max_step_size")
