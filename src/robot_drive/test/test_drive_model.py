"""Check the configurable model before it reaches the simulator."""

import subprocess
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
import yaml

from robot_drive_model.model import generate_model, parse_timeout_ns


SOURCE = Path(__file__).resolve().parents[2] / "robot_description/urdf/robot.urdf"
CONFIG = Path(__file__).resolve().parents[1] / "config/drive_model.yaml"
MAX_TIME_NS = 2_147_483_647_999_999_999
JOINTS = (
    "left_front_sprocket_joint",
    "right_front_sprocket_joint",
    "left_rear_roller_joint",
    "right_rear_roller_joint",
)


@pytest.fixture
def model_config():
    return yaml.safe_load(CONFIG.read_text(encoding="utf-8"))


@pytest.fixture
def drive_urdf(tmp_path, model_config):
    destination = tmp_path / "drive.urdf"
    generate_model(SOURCE, destination, model_config, 6, 250_000_000)
    return destination


def test_baseline_geometry_and_interfaces_are_preserved(drive_urdf):
    baseline = ET.parse(SOURCE)
    expanded = ET.parse(drive_urdf)

    for name in ("base_link", "base_footprint", "head_link"):
        selector = f"link[@name='{name}']"
        assert ET.tostring(expanded.find(selector)) == ET.tostring(baseline.find(selector))

    for side in ("left", "right"):
        selector = f"joint[@name='{side}_track_joint']"
        assert ET.tostring(expanded.find(selector)) == ET.tostring(baseline.find(selector))

        selector = f"link[@name='{side}_track_link']"
        assert expanded.findall(f"{selector}/collision") == []
        assert ET.tostring(expanded.find(f"{selector}/visual")) == ET.tostring(
            baseline.find(f"{selector}/visual")
        )

    publisher = expanded.find(
        "gazebo/plugin[@name='gz::sim::systems::JointStatePublisher']"
    )
    assert publisher.findtext("topic") == "/robot/joint_states"
    assert {node.text for node in publisher.findall("joint_name")} == {
        "head_pitch_joint",
        *JOINTS,
    }


@pytest.mark.parametrize("side", ["left", "right"])
def test_track_mass_is_distributed_to_two_axles(drive_urdf, side):
    model = ET.parse(drive_urdf)
    mount = model.find(f"link[@name='{side}_track_link']/inertial")
    assembly_mass = float(mount.find("mass").get("value"))

    for name, offset in (("front_sprocket", 0.065), ("rear_roller", -0.065)):
        joint = model.find(f"joint[@name='{side}_{name}_joint']")
        assert joint.get("type") == "continuous"
        assert joint.find("parent").get("link") == f"{side}_track_link"
        assert [float(v) for v in joint.find("origin").get("xyz").split()] == [offset, 0, 0]
        assert joint.find("axis").get("xyz") == "0 1 0"
        assert float(joint.find("dynamics").get("damping")) > 0.0

        link = model.find(f"link[@name='{joint.find('child').get('link')}']")
        cylinder = link.find("collision/geometry/cylinder")
        assert float(cylinder.get("radius")) == 0.025
        assert float(cylinder.get("length")) == 0.025
        inertial = link.find("inertial")
        assembly_mass += float(inertial.find("mass").get("value"))
        for axis in ("ixx", "iyy", "izz"):
            assert float(inertial.find("inertia").get(axis)) > 0.0

    assert assembly_mass == pytest.approx(0.15)


def test_reflected_drive_inertia_changes_only_front_rotating_bodies(tmp_path, model_config):
    model_config["front_reflected_inertia_kg_m2"] = 0.000043
    destination = tmp_path / "inertia.urdf"
    generate_model(SOURCE, destination, model_config, 6, 250_000_000)
    model = ET.parse(destination)

    for side in ("left", "right"):
        front = model.find(f"link[@name='{side}_front_sprocket_link']/inertial")
        rear = model.find(f"link[@name='{side}_rear_roller_link']/inertial")
        assert front.find("mass").get("value") == rear.find("mass").get("value")
        assert float(front.find("inertia").get("iyy")) == pytest.approx(0.00005471875)
        assert float(rear.find("inertia").get("iyy")) == pytest.approx(0.00001171875)


def test_geometry_and_passive_loss_can_be_configured(tmp_path, model_config):
    model_config["contact_radius_m"] = 0.03
    model_config["left_track_offset_m"] = 0.08
    model_config["rolling_damping_nm_s_per_rad"] = 0.007
    destination = tmp_path / "override.urdf"
    generate_model(SOURCE, destination, model_config, 3, 10)
    model = ET.parse(destination)
    assert float(model.find("joint[@name='left_track_joint']/origin").get("xyz").split()[1]) == 0.08
    joint = model.find("joint[@name='left_front_sprocket_joint']")
    assert float(joint.find("dynamics").get("damping")) == 0.007
    cylinder = model.find("link[@name='left_front_sprocket_link']/collision/geometry/cylinder")
    assert float(cylinder.get("radius")) == 0.03
    plugin = model.find("gazebo/plugin[@name='robot_drive::DriveSystem']")
    assert plugin.get("filename") == "librobot_drive_system.so"
    assert plugin.findtext("motor_voltage_v") == "3"
    assert plugin.findtext("command_timeout_ns") == "10"


@pytest.mark.parametrize(
    ("key", "value"),
    [
        ("contact_radius_m", 0.0),
        ("contact_radius_m", 1e200),
        ("contact_width_m", float("nan")),
        ("front_axle_x_m", -0.08),
        ("left_track_offset_m", -0.08),
        ("rolling_damping_nm_s_per_rad", 0.0),
        ("roller_mass_kg", 0.075),
        ("lateral_friction", float("inf")),
    ],
)
def test_invalid_geometry_writes_no_variant(tmp_path, model_config, key, value):
    model_config[key] = value
    destination = tmp_path / "invalid.urdf"
    with pytest.raises(ValueError, match=key):
        generate_model(SOURCE, destination, model_config, 6, 10)
    assert not destination.exists()


@pytest.mark.parametrize("voltage,timeout", [(5, 10), (6, 0), (6, MAX_TIME_NS + 1), (6, True)])
def test_invalid_profile_or_deadline_writes_no_variant(tmp_path, model_config, voltage, timeout):
    destination = tmp_path / "invalid.urdf"
    with pytest.raises(ValueError):
        generate_model(SOURCE, destination, model_config, voltage, timeout)
    assert not destination.exists()


@pytest.mark.parametrize(
    ("text", "expected"),
    [("0.25", 250_000_000), ("1e-9", 1), ("2147483647.999999999", MAX_TIME_NS)],
)
def test_decimal_timeout_converts_to_exact_nanoseconds(text, expected):
    assert parse_timeout_ns(text) == expected


@pytest.mark.parametrize(
    "text",
    [
        "0",
        "-1",
        "0.0000000001",
        "0.250000000000000000000000000000001",
        "2147483648",
        "nan",
        "inf",
        "bad",
    ],
)
def test_unrepresentable_timeout_is_rejected(text):
    with pytest.raises(ValueError, match="command_timeout_s"):
        parse_timeout_ns(text)


def test_gazebo_conversion_retains_chassis_and_the_four_contacts(drive_urdf, model_config):
    def convert(path):
        result = subprocess.run(
            ["gz", "sdf", "-p", str(path)], check=True, capture_output=True, text=True, timeout=30
        )
        return ET.fromstring(result.stdout).find("model")

    baseline = convert(SOURCE)
    driven = convert(drive_urdf)
    assert driven.find("link").get("name") == baseline.find("link").get("name") == "base_footprint"
    for joint_name in JOINTS:
        joint = driven.find(f"joint[@name='{joint_name}']")
        assert joint is not None
        assert joint.findtext("axis/xyz") == "0 1 0"
        shaft = driven.find(f"link[@name='{joint.findtext('child')}']")
        assert shaft.find("collision/geometry/cylinder") is not None
        contact = shaft.find("collision/surface/friction/ode")
        assert float(contact.findtext("mu")) == model_config["lateral_friction"]
        assert float(contact.findtext("mu2")) == model_config["longitudinal_friction"]
        assert contact.findtext("fdir1") == "0 0 1"

    plugin = driven.find("plugin[@name='robot_drive::DriveSystem']")
    assert plugin.findtext("motor_voltage_v") == "6"
    assert plugin.findtext("command_timeout_ns") == "250000000"
