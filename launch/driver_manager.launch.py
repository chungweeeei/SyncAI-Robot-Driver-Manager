# Launch the syncai_driver_manager node: the UDP bridge to the robot's motion controller.
#
# The system INI's [system] robot_id is the node's namespace, and robot_model / [sensor.lidar]
# source pick the params files laid over the shared one (README, "Params files and robot models").

import configparser
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch import logging as launch_logging
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Absolute, so it resolves from any cwd. ~/robot_ws is the workspace inside the robot container,
# where docker-compose bind-mounts the robot's instance INI over config/system.ini.
DEFAULT_SYSTEM_INI = os.path.expanduser("~/robot_ws/config/system.ini")
FALLBACK_ROBOT_ID = "default_robot"
# An INI with no robot_model is a G23's, as in the workspace's other launches
DEFAULT_ROBOT_MODEL = "g23"

logger = launch_logging.get_logger("driver_manager.launch")


def read_system_key(config_path: str, key: str, default: str) -> str:
    """[system] <key> of the INI, `default` (with a warning) when the key or the file is missing."""
    config = configparser.ConfigParser()
    config.read(config_path)
    value = config.get("system", key, fallback="").strip()
    if not value:
        logger.warning(f"No [system] {key} in '{config_path}'; reading it as '{default}'")
        return default
    return value


def model_params_file(model: str) -> str:
    """params/models/<model>.yaml in this package's share; raises when the model has none.

    The model's file is loaded after params_file and wins key by key. params_file holds only
    what every model shares (the sensor monitor); everything that is one robot's is in its file.

    Nothing falls back, as in the workspace's own launches: without its file a robot would come
    up on the code defaults (telemetry 0.0.0.0:50012, every scale 1.0), bind and look healthy,
    and never hear its controller.
    """
    path = os.path.join(
        get_package_share_directory("syncai_driver_manager"), "params", "models", f"{model}.yaml"
    )
    if not os.path.isfile(path):
        raise RuntimeError(
            f"robot_model '{model}' has no params/models/{model}.yaml in syncai_driver_manager; "
            "add one (see params/models/g23.yaml) or fix [system] robot_model"
        )
    return path


# The [sensor.lidar] source values that are a robot model's own lidar: its params are the model's
# file, so there is no <source>.yaml over it. bringup.launch.py checks the value against the model.
OWN_LIDARS = ("mid360", "mid360s", "robosense")


def read_lidar_source(config_path: str) -> str:
    """[sensor.lidar] source: empty is the model's own lidar (OWN_LIDARS), anything else names
    params/models/<model>/<source>.yaml, laid over the model's file."""
    config = configparser.ConfigParser()
    config.read(config_path)
    source = config.get("sensor.lidar", "source", fallback="").strip().lower()
    return "" if source in OWN_LIDARS else source


def source_params_file(model: str, source: str) -> str:
    """params/models/<model>/<source>.yaml; raises when missing, as the model's file does."""
    path = os.path.join(
        get_package_share_directory("syncai_driver_manager"), "params", "models", model,
        f"{source}.yaml",
    )
    if not os.path.isfile(path):
        raise RuntimeError(
            f"robot_model '{model}', lidar source '{source}' has no params/models/{model}/"
            f"{source}.yaml in syncai_driver_manager; add one or fix the INI"
        )
    return path


def launch_setup(context, *args, **kwargs):
    # LaunchConfiguration values only resolve inside an OpaqueFunction
    config_path = LaunchConfiguration("system_config").perform(context)
    robot_id = read_system_key(config_path, "robot_id", FALLBACK_ROBOT_ID)

    robot_model = read_system_key(config_path, "robot_model", DEFAULT_ROBOT_MODEL).lower()
    parameters = [LaunchConfiguration("params_file"), model_params_file(robot_model)]
    lidar_source = read_lidar_source(config_path)
    if lidar_source:
        parameters.append(source_params_file(robot_model, lidar_source))

    # No `name=`: the node names itself "driver_manager", and the params files' bare /** key
    # matches it in any namespace.
    driver_manager_node = Node(
        package="syncai_driver_manager",
        executable="driver_manager_node",
        namespace=robot_id,
        output="screen",
        parameters=parameters,
    )

    return [driver_manager_node]


def generate_launch_description():
    pkg_share = get_package_share_directory("syncai_driver_manager")
    default_params_file = os.path.join(pkg_share, "params", "driver_manager_params.yaml")

    declare_system_config = DeclareLaunchArgument(
        "system_config",
        default_value=DEFAULT_SYSTEM_INI,
        description="Path to the system INI file providing [system] robot_id and robot_model",
    )

    declare_params_file = DeclareLaunchArgument(
        "params_file",
        default_value=default_params_file,
        description="Full path to the driver_manager parameters YAML file",
    )

    return LaunchDescription(
        [
            declare_system_config,
            declare_params_file,
            OpaqueFunction(function=launch_setup),
        ]
    )
