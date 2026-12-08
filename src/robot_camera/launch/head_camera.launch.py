"""Launch the calibrated camera on the simulated actuated head."""
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_camera.simulation_model import generate_model, generate_world


def _setup(context):
    description = Path(get_package_share_directory("robot_description"))
    head = Path(get_package_share_directory("robot_head"))
    camera = Path(get_package_share_directory("robot_camera"))
    gui = LaunchConfiguration("gui").perform(context)
    source = LaunchConfiguration("world_file").perform(context)
    tmp = TemporaryDirectory(prefix="robot-camera-")
    model = Path(tmp.name) / "camera.urdf"
    world = Path(tmp.name) / "camera.sdf"
    try:
        profile = yaml.safe_load((camera / "config/camera.yaml").read_text())
        gains = yaml.safe_load((head / "config/head_control.yaml").read_text())["gains"]
        generate_model(description / "urdf/robot.urdf", model, gains, profile)
        generate_world(source, world)
        launch = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(head / "launch/head_control.launch.py")),
            launch_arguments={"model_file": str(model), "world_file": str(world), "gui": gui,
                              "headless_rendering": "true" if gui == "false" else "false"}.items())
        bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", name="camera_bridge",
                      parameters=[{"config_file": str(camera / "config/bridge.yaml"), "use_sim_time": True}],
                      output="screen")
    except Exception:
        tmp.cleanup()
        raise

    def cleanup(context):
        tmp.cleanup()
        return []

    return [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])), launch, bridge]


def generate_launch_description():
    default_world = Path(get_package_share_directory("robot_description")) / "worlds/minimal.sdf"
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("world_file", default_value=str(default_world)),
        OpaqueFunction(function=_setup),
    ])
