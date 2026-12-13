"""One temporary robot with drive, head control and calibrated camera."""
import copy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import yaml

from camera_scene import write_scene
from robot_camera.simulation_model import generate_model, generate_world
from robot_drive_model.model import generate_model as drive_model


LIFETIME = 250_000_000
RADIUS = 1.093
COLORS = {"A": "1 0 0", "B": "0 1 0", "C": "0 0 1", "D": "1 0 1"}


def share(package):
    return Path(get_package_share_directory(package))


def build_scene(directory):
    description = share("robot_description")
    profile = yaml.safe_load((share("robot_camera") / "config/camera.yaml").read_text())
    gains = yaml.safe_load((share("robot_head") / "config/head_control.yaml").read_text())
    config = yaml.safe_load((share("robot_drive") / "config/drive_model.yaml").read_text())
    drive = directory / "drive.urdf"
    drive_model(description / "urdf/robot.urdf", drive, config, 6, LIFETIME)
    generate_model(drive, directory / "combined.urdf", gains["gains"], profile)
    scene = directory / "scene.sdf"
    write_scene(description / "worlds/minimal.sdf", scene, trace_path=directory / "pose.csv")
    tree = ET.parse(scene)
    world = tree.find("world")
    recorder = world.find("plugin[@name='robot_camera::PoseRecorder']")
    ET.SubElement(recorder, "image_trace").text = str(directory / "images.csv")
    template = world.find("model[@name='surveyed_marker']")
    world.remove(template)
    for i, (name, color) in enumerate(COLORS.items()):
        panel = copy.deepcopy(template)
        panel.set("name", name)
        angle = i * math.pi / 2
        x, y = RADIUS * math.cos(angle), RADIUS * math.sin(angle)
        panel.find("pose").text = f"{x} {y} 0.075 0 0 {angle}"
        for tag in ("ambient", "diffuse", "emissive"):
            panel.find(".//material/" + tag).text = color + " 1"
        world.append(panel)
    tree.write(scene)
    generate_world(scene, scene)
    return round(1e9 / profile["update_rate_hz"])
