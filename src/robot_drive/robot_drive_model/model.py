"""Generate the effort-driven track variant from the baseline URDF."""

import math
from collections.abc import Mapping
from decimal import Decimal, InvalidOperation
from pathlib import Path
from xml.etree import ElementTree as ET


NANOSECONDS = 1_000_000_000
MAX_TIMEOUT_NS = 2_147_483_647_999_999_999
MAX_TIMEOUT_SECONDS = Decimal("2147483647.999999999")
MIN_TIMEOUT_SECONDS = Decimal("0.000000001")

_POSITIVE_FIELDS = (
    "front_axle_x_m",
    "left_track_offset_m",
    "axle_height_m",
    "contact_radius_m",
    "contact_width_m",
    "roller_mass_kg",
    "longitudinal_friction",
    "lateral_friction",
    "rolling_damping_nm_s_per_rad",
)
_REFLECTED_INERTIA = "front_reflected_inertia_kg_m2"
_NEGATIVE_FIELDS = ("rear_axle_x_m", "right_track_offset_m")
_JOINT_STATE_PUBLISHER = "gz::sim::systems::JointStatePublisher"


def parse_timeout_ns(text: str) -> int:
    """Parse decimal seconds without rounding at the nanosecond boundary."""
    message = "command_timeout_s must represent 1 to 2147483647999999999 whole nanoseconds"
    try:
        seconds = Decimal(text)
    except (InvalidOperation, TypeError) as error:
        raise ValueError(message) from error
    if not seconds.is_finite() or not MIN_TIMEOUT_SECONDS <= seconds <= MAX_TIMEOUT_SECONDS:
        raise ValueError(message)
    numerator, denominator = seconds.as_integer_ratio()
    nanoseconds, remainder = divmod(numerator * NANOSECONDS, denominator)
    if remainder:
        raise ValueError(message)
    return nanoseconds


def _validated_geometry(config):
    if not isinstance(config, Mapping):
        raise ValueError("drive model configuration must be a mapping")
    fields = (*_POSITIVE_FIELDS, *_NEGATIVE_FIELDS, _REFLECTED_INERTIA)
    if config.keys() - set(fields):
        raise ValueError("drive model configuration contains unknown fields")
    result = {}
    for key in fields:
        value = config.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{key} must be a finite number")
        try:
            finite = math.isfinite(value)
        except OverflowError as error:
            raise ValueError(f"{key} must be a finite number") from error
        if not finite:
            raise ValueError(f"{key} must be a finite number")
        if key in _POSITIVE_FIELDS and value <= 0:
            raise ValueError(f"{key} must be positive")
        if key in _NEGATIVE_FIELDS and value >= 0:
            raise ValueError(f"{key} must be negative")
        if key == _REFLECTED_INERTIA and value < 0:
            raise ValueError(f"{key} must be nonnegative")
        result[key] = float(value)
    return result


def _required(parent, path):
    node = parent.find(path)
    if node is None:
        raise ValueError(f"baseline URDF is missing {path}")
    return node


def _redistribute_mass(mount, axle_mass):
    inertial = _required(mount, "inertial")
    mass_element = _required(inertial, "mass")
    original_mass = float(mass_element.attrib["value"])
    mount_mass = original_mass - 2 * axle_mass
    if not math.isfinite(mount_mass) or mount_mass <= 0:
        raise ValueError("roller_mass_kg must leave positive mass on each track mount")
    mass_element.set("value", str(mount_mass))
    inertia = _required(inertial, "inertia")
    for key, old in inertia.attrib.items():
        inertia.set(key, str(float(old) * mount_mass / original_mass))


def _add_roller(robot, config, side, role, x):
    name = f"{side}_{role}"
    link_name = f"{name}_link"
    joint_name = f"{name}_joint"

    link = ET.SubElement(robot, "link", name=link_name)
    # An unnamed URDF collision lets SDFormat apply the link extension below.
    collision = ET.SubElement(link, "collision")
    ET.SubElement(collision, "origin", xyz="0 0 0", rpy=f"{math.pi / 2} 0 0")
    geometry = ET.SubElement(collision, "geometry")
    radius = config["contact_radius_m"]
    width = config["contact_width_m"]
    ET.SubElement(geometry, "cylinder", radius=str(radius), length=str(width))

    mass = config["roller_mass_kg"]
    radius_squared = radius * radius
    axial = mass * radius_squared / 2
    transverse = mass * (3 * radius_squared + width * width) / 12
    if role == "front_sprocket":
        # A disc-equivalent inertia represents the reflected drive train at the shaft.
        reflected = config[_REFLECTED_INERTIA]
        axial += reflected
        transverse += reflected / 2
    if not all(math.isfinite(value) and value > 0 for value in (axial, transverse)):
        raise ValueError("contact_radius_m, contact_width_m and roller_mass_kg must give finite positive inertia")
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "mass", value=str(mass))
    ET.SubElement(
        inertial, "inertia",
        ixx=str(transverse), ixy="0", ixz="0",
        iyy=str(axial), iyz="0", izz=str(transverse),
    )

    joint = ET.SubElement(robot, "joint", name=joint_name, type="continuous")
    ET.SubElement(joint, "parent", link=f"{side}_track_link")
    ET.SubElement(joint, "child", link=link_name)
    ET.SubElement(joint, "origin", xyz=f"{x} 0 0", rpy="0 0 0")
    ET.SubElement(joint, "axis", xyz="0 1 0")
    ET.SubElement(joint, "dynamics", damping=str(config["rolling_damping_nm_s_per_rad"]))

    contact = ET.SubElement(robot, "gazebo", reference=link_name)
    # The cylinder's local Z axis lies along the roller axle after its rotation.
    ET.SubElement(contact, "fdir1").text = "0 0 1"
    ET.SubElement(contact, "mu1").text = str(config["lateral_friction"])
    ET.SubElement(contact, "mu2").text = str(config["longitudinal_friction"])
    return joint_name


def generate_model(source: Path, destination: Path, config: Mapping, voltage: int, timeout_ns: int):
    """Write the drive variant without modifying the source or its mounting frames."""
    if type(voltage) is not int or voltage not in (3, 6):
        raise ValueError("motor_voltage_v must be 3 or 6")
    if type(timeout_ns) is not int or not 1 <= timeout_ns <= MAX_TIMEOUT_NS:
        raise ValueError("command_timeout_ns is outside the ROS time range")
    geometry = _validated_geometry(config)
    tree = ET.parse(source)
    robot = tree.getroot()
    publisher = _required(robot, f"gazebo/plugin[@name='{_JOINT_STATE_PUBLISHER}']")

    for side in ("left", "right"):
        mount = _required(robot, f"link[@name='{side}_track_link']")
        for collision in mount.findall("collision"):
            mount.remove(collision)
        _redistribute_mass(mount, geometry["roller_mass_kg"])

        origin = _required(robot, f"joint[@name='{side}_track_joint']/origin")
        x, _, _ = origin.attrib["xyz"].split()
        origin.set("xyz", f"{x} {geometry[f'{side}_track_offset_m']} {geometry['axle_height_m']}")

        front = _add_roller(robot, geometry, side, "front_sprocket", geometry["front_axle_x_m"])
        rear = _add_roller(robot, geometry, side, "rear_roller", geometry["rear_axle_x_m"])
        ET.SubElement(publisher, "joint_name").text = front
        ET.SubElement(publisher, "joint_name").text = rear

    gazebo = ET.SubElement(robot, "gazebo")
    system = ET.SubElement(
        gazebo, "plugin", name="robot_drive::DriveSystem", filename="librobot_drive_system.so"
    )
    ET.SubElement(system, "motor_voltage_v").text = str(voltage)
    ET.SubElement(system, "command_timeout_ns").text = str(timeout_ns)
    tree.write(destination, encoding="utf-8", xml_declaration=True)
