"""Check that the system-level controller config matches the URDF geometry.

The wheel separation and wheel radius in config/actuation/controllers.yaml, the
config used when the stack runs through bringup and on deployment, must equal the
values derived from the expanded URDF, so a change on either side fails the test.
"""

import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

# Values are written to the millimetre; 1e-6 m only absorbs floating-point rounding.
GEOMETRY_TOLERANCE_M = 1e-6

CONTROLLER_NAME = "micipsa_base_controller"

CONTROLLER_CONFIG_PACKAGE = "micipsa_bringup"
CONTROLLER_CONFIG_PATH = Path("config/actuation/controllers.yaml")


@pytest.fixture(scope="module")
def urdf_root() -> ET.Element:
    xacro_exe = shutil.which("xacro")
    assert (
        xacro_exe is not None
    ), "xacro executable not found, is ros-jazzy-xacro sourced?"

    xacro_file = (
        Path(get_package_share_directory("micipsa_description"))
        / "urdf"
        / "micipsa_urdf.xacro"
    )
    assert xacro_file.exists(), f"xacro file not found: {xacro_file}"

    proc = subprocess.run(
        [xacro_exe, str(xacro_file), "deploy_mode:=false"],
        check=False,
        capture_output=True,
        text=True,
        env=os.environ.copy(),
    )
    assert proc.returncode == 0, f"xacro failed:\n{proc.stderr}"
    return ET.fromstring(proc.stdout)


@pytest.fixture(scope="module")
def controller_params() -> dict:
    config_file = (
        Path(get_package_share_directory(CONTROLLER_CONFIG_PACKAGE))
        / CONTROLLER_CONFIG_PATH
    )
    assert config_file.exists(), f"controller config not found: {config_file}"

    config = yaml.safe_load(config_file.read_text())
    assert isinstance(config, dict), f"{config_file} is not a YAML mapping"
    params = config[CONTROLLER_NAME]["ros__parameters"]
    params["_config_file"] = str(config_file)
    return params


def find_joint(urdf_root: ET.Element, joint_name: str) -> ET.Element:
    joint = urdf_root.find(f"joint[@name='{joint_name}']")
    assert joint is not None, f"joint '{joint_name}' not found in the URDF"
    return joint


def joint_parent_link(joint: ET.Element) -> str | None:
    parent = joint.find("parent")
    assert parent is not None, f"joint '{joint.get('name')}' has no <parent>"
    return parent.get("link")


def joint_origin_y_m(joint: ET.Element) -> float:
    origin = joint.find("origin")
    assert origin is not None, f"joint '{joint.get('name')}' has no <origin>"
    return float(origin.get("xyz", "0 0 0").split()[1])


def wheel_radius_m(urdf_root: ET.Element, joint_name: str) -> float:
    child = find_joint(urdf_root, joint_name).find("child")
    assert child is not None
    link_name = child.get("link")
    cylinder = urdf_root.find(f"link[@name='{link_name}']/collision/geometry/cylinder")
    assert cylinder is not None, f"link '{link_name}' has no collision cylinder"
    radius = cylinder.get("radius")
    assert radius is not None, f"link '{link_name}' cylinder has no radius"
    return float(radius)


def test_wheel_separation_matches_urdf_track(
    urdf_root: ET.Element, controller_params: dict
) -> None:
    left_joints = [
        find_joint(urdf_root, n) for n in controller_params["left_wheel_names"]
    ]
    right_joints = [
        find_joint(urdf_root, n) for n in controller_params["right_wheel_names"]
    ]

    # The y-origins are only a track width if all wheels hang off one parent link.
    parent_links = {joint_parent_link(j) for j in left_joints + right_joints}
    assert len(parent_links) == 1, f"wheel joints have several parents: {parent_links}"

    left_y_m = sum(joint_origin_y_m(j) for j in left_joints) / len(left_joints)
    right_y_m = sum(joint_origin_y_m(j) for j in right_joints) / len(right_joints)
    urdf_track_m = abs(left_y_m - right_y_m)

    config_separation_m = float(controller_params["wheel_separation"])
    assert config_separation_m == pytest.approx(
        urdf_track_m, abs=GEOMETRY_TOLERANCE_M
    ), (
        f"{controller_params['_config_file']}: wheel_separation is "
        f"{config_separation_m} m, URDF track is {urdf_track_m} m"
    )


def test_wheel_radius_matches_urdf(
    urdf_root: ET.Element, controller_params: dict
) -> None:
    wheel_joint_names = (
        controller_params["left_wheel_names"] + controller_params["right_wheel_names"]
    )
    config_radius_m = float(controller_params["wheel_radius"])

    for joint_name in wheel_joint_names:
        urdf_radius_m = wheel_radius_m(urdf_root, joint_name)
        assert config_radius_m == pytest.approx(
            urdf_radius_m, abs=GEOMETRY_TOLERANCE_M
        ), (
            f"{controller_params['_config_file']}: wheel_radius is "
            f"{config_radius_m} m, URDF radius of '{joint_name}' is {urdf_radius_m} m"
        )
