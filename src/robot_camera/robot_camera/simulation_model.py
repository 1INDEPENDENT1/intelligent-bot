"""Add a forward-facing camera to the existing actuated head and world."""
import math
import xml.etree.ElementTree as ET

from robot_head.simulation_model import generate_model as generate_actuated_model


OPTICAL_FRAME = "head_camera_optical_frame"


def _fields(parent, **fields):
    for name, value in fields.items():
        ET.SubElement(parent, name).text = str(value)


def generate_model(source, destination, gains, profile):
    generate_actuated_model(source, destination, gains)
    tree = ET.parse(destination)
    robot = tree.getroot()
    offset = f"{profile['forward_offset_m']} 0 0"
    ET.SubElement(robot, "link", name=OPTICAL_FRAME)
    joint = ET.SubElement(robot, "joint", name="head_camera_optical_joint", type="fixed")
    ET.SubElement(joint, "parent", link="head_link")
    ET.SubElement(joint, "child", link=OPTICAL_FRAME)
    ET.SubElement(joint, "origin", xyz=offset, rpy=f"{-math.pi/2} 0 {-math.pi/2}")

    gazebo = ET.SubElement(robot, "gazebo", reference="head_link")
    sensor = ET.SubElement(gazebo, "sensor", name="head_camera", type="camera")
    _fields(sensor, pose=offset + " 0 0 0", always_on="true", update_rate=profile["update_rate_hz"],
            topic="/head/camera/image_raw")
    camera = ET.SubElement(sensor, "camera")
    _fields(camera, optical_frame_id=OPTICAL_FRAME, camera_info_topic="/head/camera/camera_info",
            horizontal_fov=profile["horizontal_fov_rad"])
    _fields(ET.SubElement(camera, "image"), width=profile["width"], height=profile["height"],
            format="R8G8B8", anti_aliasing=0)
    _fields(ET.SubElement(camera, "clip"), near=profile["near_clip_m"], far=profile["far_clip_m"])
    lens = ET.SubElement(camera, "lens")
    intrinsics = dict(fx=profile["focal_length_px"], fy=profile["focal_length_px"],
                      cx=profile["width"] / 2, cy=profile["height"] / 2)
    _fields(ET.SubElement(lens, "intrinsics"), **intrinsics, s=0)
    projection = {f"p_{key}": value for key, value in intrinsics.items()}
    _fields(ET.SubElement(lens, "projection"), **projection, tx=0, ty=0)
    tree.write(destination, encoding="utf-8", xml_declaration=True)


def generate_world(source, destination):
    tree = ET.parse(source)
    world = tree.find("world")
    if world is None or world.get("name") != "minimal":
        raise ValueError("Camera world must contain the robot launch world named minimal")
    systems = world.findall("plugin[@name='gz::sim::systems::Sensors']")
    if len(systems) > 1:
        raise ValueError("Camera world contains duplicate Sensors systems")
    system = systems[0] if systems else ET.SubElement(
        world, "plugin", name="gz::sim::systems::Sensors", filename="gz-sim-sensors-system")
    engine = system.find("render_engine")
    if engine is None:
        engine = ET.SubElement(system, "render_engine")
    engine.text = "ogre2"
    tree.write(destination, encoding="utf-8", xml_declaration=True)
