"""Launch the drive variant through the existing robot simulation entry point."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

from robot_drive_model.model import generate_model, parse_timeout_ns


def _setup(context):
    voltage = int(LaunchConfiguration("motor_voltage_v").perform(context))
    timeout_ns = parse_timeout_ns(LaunchConfiguration("command_timeout_s").perform(context))
    description = Path(get_package_share_directory("robot_description"))
    share = Path(get_package_share_directory("robot_drive"))
    with (share / "config" / "drive_model.yaml").open() as stream:
        config = yaml.safe_load(stream)

    temporary = TemporaryDirectory(prefix="robot-drive-")
    model = Path(temporary.name) / "drive.urdf"
    try:
        generate_model(description / "urdf" / "robot.urdf", model, config, voltage, timeout_ns)
    except Exception:
        temporary.cleanup()
        raise

    def cleanup(_context):
        temporary.cleanup()
        return []

    plugin_dir = str(Path(get_package_prefix("robot_drive")) / "lib")
    existing = context.environment.get("GZ_SIM_SYSTEM_PLUGIN_PATH")
    plugin_path = os.pathsep.join(part for part in (plugin_dir, existing) if part)
    return [
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", plugin_path),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(description / "launch" / "gazebo.launch.py")),
            launch_arguments={
                "model_file": str(model), "gui": LaunchConfiguration("gui"),
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("motor_voltage_v", choices=["3", "6"]),
        DeclareLaunchArgument("command_timeout_s", description="Positive command lifetime in simulation seconds"),
        OpaqueFunction(function=_setup),
    ])
