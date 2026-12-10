"""Check the docking_server block of the system-level Nav2 config.

The block must hold only parameters that the installed opennav_docking reads, so
no setting looks active while the server silently ignores it. The allowed keys
below are written out for opennav_docking 1.3.11 rather than scraped from the
installed binaries: string scraping cannot tell a declared parameter from a log
text or a default value (the core library contains "odom" as a frame default),
and it would silently follow an upgrade. The version test pins the list instead,
so an upgrade fails here and the list gets reviewed.
"""

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

CONFIG_PACKAGE = "micipsa_bringup"
CONFIG_PATH = Path("config/navigation/nav2_params.yaml")

# The version whose parameter declarations the lists below were taken from.
DOCKING_PACKAGE = "opennav_docking"
DOCKING_VERSION = "1.3.11"

# Parameters read by DockingServer, DockDatabase and the node base class.
SERVER_KEYS = {
    "use_sim_time",
    "enable_stamped_cmd_vel",
    "controller_frequency",
    "initial_perception_timeout",
    "wait_charge_timeout",
    "dock_approach_timeout",
    "undock_linear_tolerance",
    "undock_angular_tolerance",
    "max_retries",
    "base_frame",
    "fixed_frame",
    "dock_backwards",
    "dock_prestaging_tolerance",
    "dock_plugins",
    "docks",
    "dock_database",
}

# Parameters read under "controller." by opennav_docking::Controller.
CONTROLLER_KEYS = {
    "k_phi",
    "k_delta",
    "beta",
    "lambda",
    "v_linear_min",
    "v_linear_max",
    "v_angular_max",
    "slowdown_radius",
    "use_collision_detection",
    "costmap_topic",
    "footprint_topic",
    "transform_tolerance",
    "projection_time",
    "simulation_time_step",
    "dock_collision_threshold",
}

NON_CHARGING_DOCK_KEYS = {
    "plugin",
    "docking_threshold",
    "staging_x_offset",
    "staging_yaw_offset",
    "use_external_detection_pose",
    "external_detection_timeout",
    "external_detection_translation_x",
    "external_detection_translation_y",
    "external_detection_rotation_roll",
    "external_detection_rotation_pitch",
    "external_detection_rotation_yaw",
    "filter_coef",
    "use_stall_detection",
    "stall_joint_names",
    "stall_velocity_threshold",
    "stall_effort_threshold",
}

DOCK_PLUGIN_KEYS = {
    "opennav_docking::SimpleNonChargingDock": NON_CHARGING_DOCK_KEYS,
    "opennav_docking::SimpleChargingDock": NON_CHARGING_DOCK_KEYS
    | {"use_battery_status", "charging_threshold"},
}


@pytest.fixture(scope="module")
def docking_params() -> dict:
    config_file = Path(get_package_share_directory(CONFIG_PACKAGE)) / CONFIG_PATH
    assert config_file.exists(), f"nav2 config not found: {config_file}"

    config = yaml.safe_load(config_file.read_text())
    assert isinstance(config, dict), f"nav2 config is not a mapping: {config_file}"
    params = config.get("docking_server", {}).get("ros__parameters")
    assert isinstance(
        params, dict
    ), f"docking_server.ros__parameters missing in {config_file}"
    return params


def test_allowed_keys_match_installed_docking_version() -> None:
    package_xml = Path(get_package_share_directory(DOCKING_PACKAGE)) / "package.xml"
    installed_version = ET.parse(package_xml).getroot().findtext("version")
    assert installed_version == DOCKING_VERSION, (
        f"allowed docking_server keys were written for {DOCKING_PACKAGE} "
        f"{DOCKING_VERSION}, installed is {installed_version}; review the lists"
    )


def test_docking_server_has_no_ignored_keys(docking_params: dict) -> None:
    dock_names = docking_params.get("dock_plugins", [])
    nested_names = set(dock_names) | {"controller"}

    ignored = [
        key
        for key in docking_params
        if key not in nested_names and key not in SERVER_KEYS
    ]
    ignored += [
        f"controller.{key}"
        for key in docking_params.get("controller", {})
        if key not in CONTROLLER_KEYS
    ]
    for dock_name in dock_names:
        dock = docking_params.get(dock_name, {})
        allowed_keys = DOCK_PLUGIN_KEYS.get(dock.get("plugin"))
        if allowed_keys is None:
            ignored.append(f"{dock_name}.plugin={dock.get('plugin')!r} (unknown)")
            continue
        ignored += [f"{dock_name}.{key}" for key in dock if key not in allowed_keys]

    assert not ignored, (
        f"docking_server keys not read by {DOCKING_PACKAGE} {DOCKING_VERSION}: "
        f"{sorted(ignored)}"
    )
