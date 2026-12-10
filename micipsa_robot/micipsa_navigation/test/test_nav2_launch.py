"""Check how nav2_launch.py resolves the map handed to map_server.

The launch setup runs in-process against a LaunchContext, so no node starts.
Every test runs from an empty temporary directory, because a relative map path
would otherwise resolve against whatever directory the test happened to run in.
"""

import importlib.util
import os
from pathlib import Path
from types import ModuleType
from typing import Any

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.utilities import perform_substitutions
from launch_ros.actions import ComposableNodeContainer
from launch_ros.utilities import evaluate_parameters

NAVIGATION_PACKAGE_NAME = "micipsa_navigation"
MAPS_PACKAGE_NAME = "micipsa_maps"
DEFAULT_MAP_FILE_NAME = "mappy.yaml"
MAP_SERVER_NODE_NAME = "map_server"


@pytest.fixture
def nav2_launch() -> ModuleType:
    """Load a fresh copy of the installed nav2 launch file as a module."""
    launch_file = (
        Path(get_package_share_directory(NAVIGATION_PACKAGE_NAME))
        / "launch"
        / "nav2_launch.py"
    )
    spec = importlib.util.spec_from_file_location("nav2_launch_under_test", launch_file)
    assert spec is not None and spec.loader is not None, f"cannot load {launch_file}"
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(autouse=True)
def empty_working_directory(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """Run each test from an empty directory so relative paths resolve to nothing."""
    working_directory = tmp_path / "cwd"
    working_directory.mkdir()
    monkeypatch.chdir(working_directory)
    return working_directory


def make_context(map_file: str) -> LaunchContext:
    """Build a LaunchContext holding the launch arguments nav2_launch.py declares."""
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "use_sim_time": "true",
            "log_level": "info",
            "nav2_config_file": "nav2_params.yaml",
            "map_file": map_file,
            "dock_database": "dock_database.yaml",
            "use_intra_process_comms": "True",
        }
    )
    return context


def hide_maps_package(module: ModuleType, monkeypatch: pytest.MonkeyPatch) -> None:
    """Make find_package_share report micipsa_maps as missing, like the real helper."""
    real_find_package_share = module.find_package_share

    def find_package_share_without_maps(package_name: str, context: Any) -> str:
        if package_name == MAPS_PACKAGE_NAME:
            return ""
        return real_find_package_share(package_name, context)

    monkeypatch.setattr(module, "find_package_share", find_package_share_without_maps)


def find_map_server_yaml_filename(actions: list, context: LaunchContext) -> str:
    """Return the yaml_filename parameter given to the map_server composable node."""
    pending = list(actions)
    while pending:
        action = pending.pop()
        if isinstance(action, ComposableNodeContainer):
            # launch_ros exposes no public getter for the composable node list.
            descriptions = vars(action)[
                "_ComposableNodeContainer__composable_node_descriptions"
            ]
            for description in descriptions or []:
                if perform_substitutions(context, description.node_name) != (
                    MAP_SERVER_NODE_NAME
                ):
                    continue
                for parameters in evaluate_parameters(context, description.parameters):
                    if isinstance(parameters, dict) and "yaml_filename" in parameters:
                        yaml_filename = parameters["yaml_filename"]
                        assert isinstance(
                            yaml_filename, str
                        ), f"yaml_filename is not a string: {yaml_filename!r}"
                        return yaml_filename
                pytest.fail("map_server has no yaml_filename parameter")
        elif hasattr(action, "get_sub_entities"):
            pending.extend(action.get_sub_entities())
    pytest.fail("no map_server node found in the nav2 launch actions")


def test_missing_maps_package_with_map_name_raises(
    nav2_launch: ModuleType, monkeypatch: pytest.MonkeyPatch
) -> None:
    hide_maps_package(nav2_launch, monkeypatch)
    context = make_context(DEFAULT_MAP_FILE_NAME)

    with pytest.raises(RuntimeError) as raised:
        actions = nav2_launch.setup_launch(context)
        # Only reached on the bug: report the map path map_server would get.
        yaml_filename = find_map_server_yaml_filename(actions, context)
        pytest.fail(f"no RuntimeError, map_server got yaml_filename={yaml_filename!r}")

    message = str(raised.value)
    assert MAPS_PACKAGE_NAME in message, f"error does not name the package: {message}"
    assert DEFAULT_MAP_FILE_NAME in message, f"error does not name the map: {message}"


def test_missing_maps_package_with_absolute_map_path_uses_it(
    nav2_launch: ModuleType, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    hide_maps_package(nav2_launch, monkeypatch)
    map_file = tmp_path / "custom_map.yaml"
    map_file.write_text("image: custom_map.pgm\n")
    context = make_context(str(map_file))

    actions = nav2_launch.setup_launch(context)

    assert find_map_server_yaml_filename(actions, context) == str(map_file)


def test_missing_maps_package_with_missing_absolute_map_path_raises(
    nav2_launch: ModuleType, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    hide_maps_package(nav2_launch, monkeypatch)
    map_file = str(tmp_path / "missing_map.yaml")
    context = make_context(map_file)

    with pytest.raises(RuntimeError) as raised:
        actions = nav2_launch.setup_launch(context)
        # Only reached on the bug: report the map path map_server would get.
        yaml_filename = find_map_server_yaml_filename(actions, context)
        pytest.fail(f"no RuntimeError, map_server got yaml_filename={yaml_filename!r}")

    message = str(raised.value)
    assert MAPS_PACKAGE_NAME in message, f"error does not name the package: {message}"
    assert map_file in message, f"error does not name the map: {message}"


def test_maps_package_present_uses_installed_default_map(
    nav2_launch: ModuleType,
) -> None:
    context = make_context(DEFAULT_MAP_FILE_NAME)
    expected_map_path = os.path.join(
        get_package_share_directory(MAPS_PACKAGE_NAME), "maps", DEFAULT_MAP_FILE_NAME
    )

    actions = nav2_launch.setup_launch(context)

    yaml_filename = find_map_server_yaml_filename(actions, context)
    assert yaml_filename == expected_map_path
    assert os.path.isabs(yaml_filename) and os.path.isfile(yaml_filename)
