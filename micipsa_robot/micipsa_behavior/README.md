<div align="center">
  <p align="center">
    <img src="doc/images/package_banner.png" alt="Micipsa Behavior Banner" width="100%">
  </p>
</div>

<div style="display: flex; justify-content: center; gap: 10px;">
  <p>
    <img src="https://img.shields.io/badge/ROS%202-Jazzy-blue?logo=ros" alt="ROS 2 Jazzy">
  </p>
  <p>
    <img src="https://img.shields.io/badge/NVIDIA-Jetson Xavier NX-blue?logo=nvidia" alt="Jetson Xavier NX">
  </p>
  <p>
    <img src="https://img.shields.io/badge/Ubuntu-24.04-blue?logo=ubuntu" alt="ubuntu 24.04">
  </p>
</div>

---

## Overview

`micipsa_behavior` is a ROS 2 package that runs Micipsa's top-level mission logic as a BehaviorTree.CPP v4 tree. It defines a single `behavior_node` executable that loads a behavior tree from an XML file, ticks it at a fixed rate, and drives the robot's high-level actions.

---

## Architecture

`micipsa_behavior` sits at the top of the Micipsa autonomy stack, it is an orchestration layer that sequences calls into actions nodes to perform a specific mission/task

<div align="center">
  <p align="center">
    <img src="doc/images/micipsa_behavior_layer.png" alt="Micipsa Behavior Layer" width="100%">
  </p>
</div>

`DefaultMission` owns the entire lifecycle: it constructs a single `rclcpp::Node` (`behavior_node`), reads the `behavior_tree_xml` parameter, registers the four custom BT node types with a `BT::BehaviorTreeFactory`, places the shared node on a `BT::Blackboard`, and builds the tree with `factory_.createTreeFromFile()`. If the XML fails to parse or references an unregistered node type, the constructor logs a fatal error and rethrows, the executable will not start with a broken tree.

`run()` then spins a `MultiThreadedExecutor` on a background thread (so action client callbacks are serviced) while the main thread ticks the tree once per loop at 10 Hz via `tickOnce()`. A `BT::NodeStatus::FAILURE` result from the tree root is logged but does not stop the loop, the tree keeps ticking and may recover on a subsequent tick depending on how it's structured.

### BT Node Reference

`Spin`, `Dock` and `UnDock` each send one goal to a Nav2 action server per run, and share this behavior.

- The node returns `FAILURE` immediately when the action server is not ready.
- It returns `RUNNING` while it waits for the server to accept the goal and to send the result, without blocking the tick. Neither wait has a timeout.
- It returns `SUCCESS` when the goal succeeds. It returns `FAILURE` when the goal is rejected, aborted or canceled, or when its result cannot be retrieved.
- When it is halted, it asks the server to cancel the goal. If the server has not accepted the goal yet, the cancel request is sent once it does. A late answer to a halted goal does not affect the next run.

#### `Spin` (`micipsa_behavior::Spin`)

Wraps the Nav2 `nav2_msgs/action/Spin` action. Input port `angle` (float, radians) is required. If it is missing, the node fails immediately without sending a goal. It logs `angular_distance_traveled` at `debug` level, at most once per second.

#### `Dock` (`micipsa_behavior::Dock`)

Wraps the Nav2 `nav2_msgs/action/DockRobot` action. Has no input ports of its own, instead it reads `selected_dock` from the blackboard, which must have been set by a prior `SelectDock` tick in the same tree execution. If `selected_dock` is absent, the node fails without contacting the action server.

#### `UnDock` (`micipsa_behavior::UnDock`)

Wraps the Nav2 `nav2_msgs/action/UndockRobot` action. Reads `selected_dock_type` from the blackboard (also set by `SelectDock`). If `selected_dock_type` is absent, the node fails without contacting the action server. Undocking feedback is not logged.

#### `SelectDock` (`micipsa_behavior::SelectDock`)

Selects the dock that `Dock` and `UnDock` use. Input ports `dock` and `dock_type` (both `string`) are required. It sets the `dock_frame` parameter of the `/dock_pose_node` node (started by `micipsa_navigation`) and returns `RUNNING` while it waits for the answer, without blocking the tick.

- It returns `SUCCESS` when the parameter is accepted, after writing `selected_dock` and `selected_dock_type` onto the blackboard for `Dock` and `UnDock`.
- It returns `FAILURE` when the parameter is rejected, or when the service is unavailable or has not answered within 2 seconds of `SelectDock` starting. This timeout is fixed.
- When it is halted while waiting, it drops the request, and a later answer writes nothing to the blackboard.

> [!WARNING]
> `SelectDock` does not check the dock name itself. It must match a `tag.frames` entry of `micipsa_perception`'s `apriltags.yaml`, otherwise `dock_pose_node` never publishes a dock pose. It must also match a dock ID of `micipsa_navigation`'s `dock_database.yaml`, since `Dock` sends it as `dock_id`.

---

## ROS 2 Interface

`micipsa_behavior` has no topics of its own. All communication happens through action clients and a service client, both targeting nodes provided by other packages.

### Action Clients

| Action | Type | BT Node | Target Server |
|--------|------|---------|----------------|
| `/spin` | `nav2_msgs/action/Spin` | `Spin` | Nav2 behavior server (`micipsa_navigation`) |
| `/dock_robot` | `nav2_msgs/action/DockRobot` | `Dock` | Nav2 docking server (`micipsa_navigation`, `opennav_docking`) |
| `/undock_robot` | `nav2_msgs/action/UndockRobot` | `UnDock` | Nav2 docking server (`micipsa_navigation`, `opennav_docking`) |

### Service Clients

| Service | Type | BT Node | Description |
|---------|------|---------|-------------|
| `/dock_pose_node/set_parameters` | `rcl_interfaces/srv/SetParameters` | `SelectDock` | Sets the `dock_frame` parameter, the AprilTag-mapped frame the docking pipeline targets |

### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|--------------|
| `behavior_tree_xml` | `string` | `none.xml` | Absolute path to the resolved behavior tree XML, passed by the launch file. The literal default `none.xml` is never used in practice, the launch file always resolves and passes a real path. |

### Launch Arguments

| Argument | Type | Default | Description |
|----------|------|---------|--------------|
| `use_sim_time` | `bool` | `false` | Use simulation clock if true |
| `log_level` | `string` | `info` | ROS 2 log level (`info`, `warn`, `error`) |
| `behavior_config_file` | `string` | `behavior.xml` | Name or path of the behavior tree XML, resolved via `resolve_config_path()` |

### Blackboard Contract

These keys are not ROS interfaces, but form the contract between BT nodes within a single tree execution. Any custom tree mixing these nodes must respect this contract.

| Key | Written by | Read by | Type |
|-----|------------|---------|------|
| `node` | `DefaultMission` constructor | Every BT node's constructor | `rclcpp::Node::SharedPtr` |
| `selected_dock` | `SelectDock` | `Dock` | `std::string` |
| `selected_dock_type` | `SelectDock` | `UnDock` | `std::string` |

---

## Installation

> [!IMPORTANT]
> Micipsa can be run in two ways: **natively** on a ROS 2 host, or via **Docker** using pre-built containerized images. Choose your approach before proceeding:
>
> - **Native** build the package directly in a ROS 2 workspace. Follow [requirements](#requirements) and the [Native Install](#native-install) steps below.
> - **Docker** use the Micipsa container stack, no manual workspace setup required. Skip requirements section and follow [Docker](#docker) section.

### Requirements

First, make sure that the following packages are available in your workspace:

- [micipsa_common](../micipsa_common/README.md)

### Native Install

Source the ROS 2 environment:

```bash
source /opt/ros/jazzy/setup.bash
```

Install ROS 2 dependencies from the workspace root:

```bash
cd ~/ros2_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

Build the package:

```bash
colcon build --packages-select micipsa_behavior
```

Source the install overlay:

```bash
source install/setup.bash
```

> [!TIP]
> Add `source /opt/ros/jazzy/setup.bash` and `source ~/ros2_ws/install/setup.bash` to your `~/.bashrc` to avoid repeating these steps in every new terminal.

### Docker

> [!TIP]
> Reading Micipsa Docker documentation (architecture, dockerfile, docker compose,...) is **strongly recommended**, it covers how the Dockerfiles are structured, how images are built, how containers are orchestrated, and much more.

To build and run `Micipsa Behavior` Docker image, follow Micipsa Dockerfile README [Build Section](https://micipsa.netlify.app/micipsa_docs/docs/docker/docker_file.html#build).

---

## Configuration

### Behavior Tree XML (`behavior.xml`)

The behavior tree is defined as plain BehaviorTree.CPP v4 XML (`BTCPP_format="4"`). The shipped tree, `DockUndockTest`, is a single `Sequence` that exercises all three custom action nodes against every known dock, one full select → dock → undock cycle per dock, in order:

<div align="center">
  <p align="center">
    <img src="doc/images/behavior_tree.png" alt="Behavior Tree" width="100%">
  </p>
</div>

```xml
<?xml version="1.0" encoding="UTF-8"?>
<root BTCPP_format="4">
    <BehaviorTree ID="DockUndockTest">
        <Sequence>
            <SelectDock
        dock="home_dock"
        dock_type="charge_dock"/>
            <Dock/>
            <UnDock/>
            <SelectDock
        dock="fruit_dock"
        dock_type="check_dock"/>
            <Dock/>
            <UnDock/>
            <SelectDock
        dock="store_dock"
        dock_type="load_dock"/>
            <Dock/>
            <UnDock/>
        </Sequence>
    </BehaviorTree>
    <TreeNodesModel>
        <Action ID="SelectDock">
            <input_port name="dock"/>
            <input_port name="dock_type"/>
        </Action>
        <Action ID="Dock"/>
        <Action ID="UnDock"/>
    </TreeNodesModel>
</root>
```

`Dock` and `UnDock` take no input ports directly, each `SelectDock` call ahead of them sets `selected_dock` / `selected_dock_type` on the blackboard, which the following `Dock`/`UnDock` pair reads. Within one run of this plain `Sequence`, if any single action (e.g. `Dock` at `fruit_dock`) returns `FAILURE`, the sequence fails immediately and the remaining dock cycles are skipped. Since `behavior_node` keeps ticking the tree, a finished run, successful or not, starts again from the first `SelectDock`, so the mission repeats until the node is stopped. The dock names (`home_dock`, `fruit_dock`, `store_dock`) match both the `tag.frames` entries of `micipsa_perception`'s `apriltags.yaml` and the dock IDs of `micipsa_navigation`'s `dock_database.yaml`, keep all three files in sync when adding a dock.

---

## Usage

The shipped behavior tree requires Nav2 with the docking server and `dock_pose_node` (`micipsa_navigation`), and the AprilTags detection pipeline (`micipsa_perception`) to be running.

```bash
ros2 launch micipsa_behavior behavior_launch.py
```

In simulation, add `use_sim_time:=true`, the launch file defaults to `false`.

To use a custom behavior tree XML file:

```bash
ros2 launch micipsa_behavior behavior_launch.py \
  behavior_config_file:=my_custom_behavior.xml
```

---

## Validation

Confirm `behavior_node` is running and the tree loaded without a fatal error:

```bash
ros2 node list | grep behavior_node
```

Confirm the action clients can see their target servers (required before any `Spin`, `Dock`, or `UnDock` tick can succeed):

```bash
ros2 action list | grep -E "spin|dock_robot|undock_robot"
```

Watch the node's log output for tick-level state transitions (`Spin Goal Accepted`, `Spin succeeded`, etc.) at `info` level, or pass `log_level:=debug` for per-tick feedback throttled to once every 1-2 seconds.

---

## Additional Information

### Dependencies

#### Build Dependencies

These dependencies are required to build the package.

| Package | Role |
|---------|------|
| `ament_cmake` | Build system |
| `behaviortree_cpp` | BehaviorTree.CPP framework used to implement the mission behavior tree |
| `nav2_behavior_tree` | Navigation 2 Behavior Tree nodes and integration |
| `rclcpp` | ROS 2 C++ client library |
| `rcl_interfaces` | `SetParameters` service type used by `SelectDock` |
| `rclcpp_action` | ROS 2 C++ action client support |
| `nav2_msgs` | Navigation 2 action and message definitions |
| `geometry_msgs` | Standard geometry message definitions |
| `micipsa_common` | Launch utilities (`resolve_config_path()`, `find_package_share()`) used by `behavior_launch.py` |

#### Runtime Dependencies

These packages are required when running the behavior tree.

| Package | Role |
|---------|------|
| `behaviortree_cpp` | Executes the behavior tree |
| `nav2_behavior_tree` | Provides Navigation 2 BT plugins |
| `rclcpp` | ROS 2 runtime support |
| `rcl_interfaces` | `SetParameters` service type used by `SelectDock` |
| `rclcpp_action` | Action client communication |
| `nav2_msgs` | Navigation actions and messages |
| `geometry_msgs` | Geometry message types |
| `micipsa_common` | Launch utilities used by `behavior_launch.py` |

#### Test Dependencies

Used only when running the package test suite.

| Package | Role |
|---------|------|
| `ament_lint_auto` | Runs the standard suite of linters configured for the workspace |
| `ament_lint_common` | Provides the common lint configurations used by `ament_lint_auto` |
| `ament_cmake_gtest` | GoogleTest support for the component tests |
| `ament_cmake_ros` | Runs the component tests in an isolated ROS domain |

#### Micipsa Package Dependencies

The behavior package depends on the following Micipsa package:

| Package | Role |
|---------|------|
| `micipsa_common` | Provides the launch utilities used by `behavior_launch.py`, the C++ code does not depend on it |

---

### Testing

The package has component tests for its BT nodes and the standard `ament_lint` checks. The component tests run the nodes against a fake `dock_pose_node` and fake Nav2 action servers, so they need no robot or simulator.

- The `SelectDock` tests check that it succeeds or fails according to the answer, times out without blocking the tick, and ignores a late answer after being halted.
- The `Spin`, `Dock` and `UnDock` tests check that each node succeeds or fails according to the goal outcome, does not block the tick, fails on a missing input or server, cancels its goal when halted, and ignores late answers to a halted goal.

Run the tests from the workspace root, with the ROS 2 environment sourced:

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select micipsa_behavior
colcon test --packages-select micipsa_behavior
colcon test-result --verbose
```

---

### Troubleshooting

#### `behavior_node` fails to start with a fatal Behavior Tree error

**Symptom:** The node logs `Failed to load Behavior Tree: ...` and exits immediately.

**Cause:** The resolved `behavior_tree_xml` file is malformed XML, or it references a BT node ID that was not registered in `registerBehaviorTreeNodes()` (only `Spin`, `Dock`, `UnDock`, `SelectDock` are registered).

**Fix:** Validate the XML is well-formed and only references the four registered node IDs (case-sensitive). Confirm the resolved path is the file you expect by checking the launch output for the `resolve_config_path()` log line.

#### `Spin`/`Dock`/`UnDock` fails immediately every tick

**Symptom:** The tree ticks but the relevant action node returns `FAILURE` on the very first tick, with a log line like `Spin action server unavailable`.

**Cause:** The corresponding Nav2 action server is not running. `action_server_is_ready()` is a non-blocking check, the node fails fast rather than waiting for the server to come up.

**Fix:** Confirm `micipsa_navigation` is running and the relevant action appears in `ros2 action list`. Launch `micipsa_navigation` before `micipsa_behavior` if it isn't already running.

#### `Dock` or `UnDock` fails with "No dock selected" / "No dock type selected"

**Symptom:** `Dock` or `UnDock` returns `FAILURE` immediately with a missing-blackboard-key error, even though the action server is available.

**Cause:** `selected_dock` / `selected_dock_type` were never written to the blackboard, because no `SelectDock` node ran earlier in the same tree execution, or `SelectDock` itself failed before reaching the point where it writes those keys.

**Fix:** Ensure the tree places a `SelectDock` node before `Dock`/`UnDock` in execution order, and check `SelectDock`'s own log output for a parameter-set failure.

#### `SelectDock` fails with "did not answer within 2 s"

**Symptom:** `SelectDock` stays `RUNNING` for about 2 seconds, then returns `FAILURE` and logs `/dock_pose_node/set_parameters did not answer within 2 s, SelectDock fails for dock '<dock>'`.

**Cause:** `dock_pose_node` is not running, runs under another name, or does not answer in time. It is started by `micipsa_navigation`'s `dock_pose_launch.py` (the navigation layer in `micipsa_bringup`). `SelectDock`'s target node name is hardcoded in `select_dock.cpp`.

**Fix:** Confirm the dock pose node is launched and check its actual node name:

```bash
ros2 node list | grep dock_pose
```

If it is missing, launch `dock_pose_launch.py`. If it runs under a remapped name, either remove the remapping or update the hardcoded target in `select_dock.cpp` and rebuild.