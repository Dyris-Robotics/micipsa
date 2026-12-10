# ================
# Standard Library
# ================
import os

# ============
# ROS 2 Launch
# ============
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode

# ==============
# Micipsa Utils
# ==============
from micipsa_common.launch_utils import find_package_share, resolve_config_path
from utils.console.console_utils import warn

# =========
# Constants
# =========
SLAM_PACKAGE_NAME = "micipsa_slam"
BRINGUP_PACKAGE_NAME = "micipsa_bringup"
DEFAULT_CONFIG_FILE_NAME = "mapper_params_online_async.yaml"


def setup_launch(context, *args, **kwargs):
    slam_pkg_share = find_package_share(SLAM_PACKAGE_NAME, context)
    bringup_pkg_share = find_package_share(BRINGUP_PACKAGE_NAME, context)

    # ================
    # Launch Arguments
    # ================
    use_sim_time = LaunchConfiguration("use_sim_time")
    log_level = LaunchConfiguration("log_level")
    slam_toolbox_config_file = (
        LaunchConfiguration("slam_toolbox_config_file").perform(context).strip()
    )

    # ==================
    # SLAM Config Loading
    # ==================
    config_path = resolve_config_path(
        slam_toolbox_config_file,
        bringup_pkg_share,
        slam_pkg_share,
        bringup_config_subdir="config/slam",
        calling_config_subdir="config",
    )
    if config_path is None:
        if slam_pkg_share:
            print(
                warn(
                    "Given Config file not found, using default config: "
                    f"'{DEFAULT_CONFIG_FILE_NAME}'"
                )
            )
            config_path = os.path.join(
                slam_pkg_share, "config", DEFAULT_CONFIG_FILE_NAME
            )
        else:
            print(
                warn(
                    "Cannot fall back to default config: "
                    f"'{SLAM_PACKAGE_NAME}' package not found, skipping slam launch"
                )
            )
            return []

    # =================
    # Slam Toolbox Node
    # =================
    # Started directly instead of through the upstream online_async_launch.py,
    # which has no way to pass a log level to the node.
    slam_toolbox_node = LifecycleNode(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        namespace="",
        output="screen",
        autostart=True,
        parameters=[
            config_path,
            {"use_lifecycle_manager": False, "use_sim_time": use_sim_time},
        ],
        ros_arguments=["--log-level", log_level],
    )

    return [slam_toolbox_node]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
            ),
            DeclareLaunchArgument(
                "log_level",
                default_value="info",
                description="set to info, warn or error",
            ),
            DeclareLaunchArgument(
                "slam_toolbox_config_file",
                default_value=DEFAULT_CONFIG_FILE_NAME,
                description="Name of the slam_toolbox config file",
            ),
            OpaqueFunction(function=setup_launch),
        ]
    )
