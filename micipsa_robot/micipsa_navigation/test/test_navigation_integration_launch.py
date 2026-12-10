import math
import os
import unittest
from typing import Any

import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action.client import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

# ======================================================================
# Integration Test: micipsa_navigation (Nav2) — Full Navigation Stack
# ======================================================================
#
# Test Purpose
# ------------
# Validate that the full navigation pipeline initializes correctly in
# simulation and that Nav2 exposes its primary interfaces required for
# autonomous navigation.
#
# This test ensures that the robot can:
#   - start the navigation stack
#   - expose the navigation action server
#   - generate both global and local costmaps
#
#
# System Scope
# ------------
# The test launches the full robot stack:
#
#   micipsa_description
#       Robot model, URDF, TF tree
#
#   micipsa_simulation
#       Gazebo simulation environment
#
#   micipsa_control
#       ros2_control controllers providing robot motion interfaces
#
#   micipsa_localization
#       robot_localization EKF producing filtered odometry
#
#   micipsa_navigation
#       Nav2 stack (map_server with the saved dock_area map, AMCL,
#       planner, controller, BT navigator, costmaps)
#
# SLAM is deliberately not launched: slam_toolbox and AMCL both publish
# map -> odom, and running them together hides localization problems.
# AMCL is the only map -> odom source here, and it needs an initial pose,
# which the test publishes on /initialpose (the spawn pose of
# micipsa_simulation, x = 0, y = 0, yaw = 0, in the map frame).
#
#
# Test Dependencies
# -----------------
# The following subsystems must function correctly for this test to pass:
#
#   - Gazebo simulation
#   - ros2_control controller manager
#   - robot_localization EKF
#   - Nav2 lifecycle manager, map_server and AMCL
#
# Required ROS interfaces:
#
#   Action Servers:
#       /navigate_to_pose
#
#   Topics:
#       /initialpose (published by the test)
#       /amcl_pose
#       /tf (map -> odom)
#       /global_costmap/costmap
#       /local_costmap/costmap
#
#
# Success Criteria
# ----------------
# The test passes if:
#
#   1. Nav2 action server becomes available
#        /navigate_to_pose
#
#   2. AMCL accepts the initial pose, publishes /amcl_pose near the spawn
#      pose, and broadcasts map -> odom, with no SLAM node running
#
#   3. Global and local costmap topics appear
#        /global_costmap/costmap
#        /local_costmap/costmap
#
#   4. Both costmaps publish valid nav_msgs/OccupancyGrid messages
#
#   5. Global costmap frame is correctly set to:
#        frame_id == "map"
#
#   6. Costmap metadata fields are valid
#        width >= 0
#        height >= 0
#
#
# Failure Meaning
# ---------------
# If this test fails it may indicate:
#
#   - Nav2 lifecycle nodes failed to activate
#   - TF tree required for navigation is invalid
#   - AMCL did not accept the initial pose or failed to localize on the map
#   - costmap plugins failed to initialize
#   - Nav2 action servers were not created
#
# ======================================================================

MAP_FILE_NAME = "dock_area.yaml"

# Spawn pose of micipsa_simulation/launch/gazebo_launch.py, in the map frame.
SPAWN_X_M = 0.0
SPAWN_Y_M = 0.0
SPAWN_YAW_RAD = 0.0

# RViz "2D Pose Estimate" defaults: 0.5 m standard deviation in x and y,
# about 15 degrees in yaw.
INITIAL_POSE_XY_VARIANCE_M2 = 0.25
INITIAL_POSE_YAW_VARIANCE_RAD2 = 0.0685

# The robot is not commanded to move, so AMCL must stay within the initial
# pose standard deviation of the spawn pose.
LOCALIZATION_TOLERANCE_M = 0.5
LOCALIZATION_YAW_TOLERANCE_RAD = 0.3

# AMCL ignores /initialpose until it is active, so the pose is re-sent.
INITIAL_POSE_PERIOD_S = 1.0
LOCALIZATION_TIMEOUT_S = 180.0

SLAM_NODE_NAME_FRAGMENT = "slam"


def _yaw_from_quaternion_rad(z: float, w: float) -> float:
    """Return the yaw of a planar quaternion, in radians, wrapped to [-pi, pi]."""
    return math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)


def _wrapped_angle_diff_rad(a_rad: float, b_rad: float) -> float:
    """Return a_rad - b_rad wrapped to [-pi, pi], in radians."""
    return math.atan2(math.sin(a_rad - b_rad), math.cos(a_rad - b_rad))


@pytest.mark.launch_test
def generate_test_description():
    # ----- micipsa_description bringup -----#
    desc_share = get_package_share_directory("micipsa_description")
    desc_launch_file = os.path.join(
        desc_share, "launch", "micipsa_description_launch.py"
    )

    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(desc_launch_file),
        launch_arguments={
            "use_sim_time": "true",
            "deploy_mode": "false",
        }.items(),
    )

    # ----- micipsa_simulation bringup -----#
    gazebo_share = get_package_share_directory("micipsa_simulation")
    gazebo_launch_file = os.path.join(gazebo_share, "launch", "gazebo_launch.py")

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch_file),
        launch_arguments={
            "use_sim_time": "true",
            "headless": "true",
        }.items(),
    )

    # ----- micipsa_control bringup -----#
    ctrl_share = get_package_share_directory("micipsa_control")
    controllers_launch_file = os.path.join(
        ctrl_share, "launch", "controllers_launch.py"
    )

    controllers_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(controllers_launch_file),
        launch_arguments={
            "use_sim_time": "true",
            "deploy_mode": "false",
        }.items(),
    )

    # ----- micipsa_localization bringup -----#
    localization_share = get_package_share_directory("micipsa_localization")
    localization_launch_file = os.path.join(
        localization_share, "launch", "rl_ekf_launch.py"
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch_file),
        launch_arguments={
            "use_sim_time": "true",
        }.items(),
    )

    # ----- micipsa_navigation bringup -----#
    navigation_share = get_package_share_directory("micipsa_navigation")
    navigation_launch_file = os.path.join(navigation_share, "launch", "nav2_launch.py")

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(navigation_launch_file),
        launch_arguments={
            "use_sim_time": "true",
            # Saved map of the default simulation world, dock_area.world.
            "map_file": MAP_FILE_NAME,
        }.items(),
    )

    return LaunchDescription(
        [
            description_launch,
            gazebo_launch,
            controllers_launch,
            localization_launch,
            navigation_launch,
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestNavigationIntegration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node: Node = rclpy.create_node("test_navigation_integration")
        cls.amcl_pose: PoseWithCovarianceStamped | None = None

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _make_initial_pose(self) -> PoseWithCovarianceStamped:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        # A zero stamp makes AMCL use the latest odom transform, which avoids
        # mixing the wall clock of the test node with the simulation clock.
        msg.pose.pose.position.x = SPAWN_X_M
        msg.pose.pose.position.y = SPAWN_Y_M
        msg.pose.pose.orientation.z = math.sin(SPAWN_YAW_RAD / 2.0)
        msg.pose.pose.orientation.w = math.cos(SPAWN_YAW_RAD / 2.0)
        msg.pose.covariance[0] = INITIAL_POSE_XY_VARIANCE_M2
        msg.pose.covariance[7] = INITIAL_POSE_XY_VARIANCE_M2
        msg.pose.covariance[35] = INITIAL_POSE_YAW_VARIANCE_RAD2
        return msg

    def _localize(self) -> PoseWithCovarianceStamped:
        """Send the spawn pose to AMCL until it publishes /amcl_pose.

        AMCL only publishes /amcl_pose once it has accepted an initial pose,
        so the first /amcl_pose message proves the pose was taken. The result
        is cached so every test can depend on localization in any order.
        """
        cls = type(self)
        if cls.amcl_pose is not None:
            return cls.amcl_pose

        received: dict[str, PoseWithCovarianceStamped | None] = {"msg": None}

        def _amcl_pose_callback(msg: PoseWithCovarianceStamped) -> None:
            received["msg"] = msg

        reliable_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        pub = self.node.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", reliable_qos
        )
        sub = self.node.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", _amcl_pose_callback, reliable_qos
        )
        initial_pose = self._make_initial_pose()
        period = Duration(seconds=INITIAL_POSE_PERIOD_S)

        try:
            clock = self.node.get_clock()
            end_time = clock.now() + Duration(seconds=LOCALIZATION_TIMEOUT_S)
            next_send_time = clock.now()
            while clock.now() < end_time:
                if received["msg"] is not None:
                    cls.amcl_pose = received["msg"]
                    return cls.amcl_pose
                if clock.now() >= next_send_time:
                    pub.publish(initial_pose)
                    next_send_time = clock.now() + period
                rclpy.spin_once(self.node, timeout_sec=0.1)

            self.fail(
                f"AMCL published no /amcl_pose within {LOCALIZATION_TIMEOUT_S}s "
                "of sending the spawn pose on /initialpose"
            )
        finally:
            self.node.destroy_subscription(sub)
            self.node.destroy_publisher(pub)

    def _wait_for_map_to_odom(self, *, timeout_sec: float = 30.0):
        received: dict[str, Any | None] = {"tf": None}

        def _tf_callback(msg: TFMessage) -> None:
            for transform in msg.transforms:
                if (
                    transform.header.frame_id.lstrip("/") == "map"
                    and transform.child_frame_id.lstrip("/") == "odom"
                ):
                    received["tf"] = transform

        tf_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        sub = self.node.create_subscription(TFMessage, "/tf", _tf_callback, tf_qos)

        try:
            end_time = self.node.get_clock().now() + Duration(seconds=timeout_sec)
            while self.node.get_clock().now() < end_time:
                if received["tf"] is not None:
                    return received["tf"]
                rclpy.spin_once(self.node, timeout_sec=0.1)

            self.fail(f"No map -> odom transform on /tf within {timeout_sec}s")
        finally:
            self.node.destroy_subscription(sub)

    def test_amcl_localizes_and_publishes_map_to_odom(self):
        node_names = self.node.get_node_names()
        slam_nodes = [n for n in node_names if SLAM_NODE_NAME_FRAGMENT in n]
        self.assertEqual(
            slam_nodes, [], "A SLAM node is running, map -> odom is ambiguous"
        )

        amcl_pose = self._localize()

        self.assertEqual(amcl_pose.header.frame_id, "map")
        pose = amcl_pose.pose.pose
        self.assertLess(
            math.hypot(pose.position.x - SPAWN_X_M, pose.position.y - SPAWN_Y_M),
            LOCALIZATION_TOLERANCE_M,
            f"AMCL pose ({pose.position.x:.3f}, {pose.position.y:.3f}) m is far "
            "from the spawn pose",
        )
        amcl_yaw_rad = _yaw_from_quaternion_rad(pose.orientation.z, pose.orientation.w)
        self.assertLess(
            abs(_wrapped_angle_diff_rad(amcl_yaw_rad, SPAWN_YAW_RAD)),
            LOCALIZATION_YAW_TOLERANCE_RAD,
        )

        map_to_odom = self._wait_for_map_to_odom()

        # SLAM was ruled out above, so only AMCL may publish map -> odom.
        tf_publisher_nodes = {
            info.node_name for info in self.node.get_publishers_info_by_topic("/tf")
        }
        self.assertIn("amcl", tf_publisher_nodes)
        self.assertFalse(
            any(SLAM_NODE_NAME_FRAGMENT in n for n in tf_publisher_nodes),
            f"/tf publishers include a SLAM node: {sorted(tf_publisher_nodes)}",
        )

        # The robot is stationary and odom starts at the spawn pose, so
        # map -> odom stays close to identity.
        translation = map_to_odom.transform.translation
        self.assertLess(
            math.hypot(translation.x, translation.y),
            LOCALIZATION_TOLERANCE_M,
            f"map -> odom translation ({translation.x:.3f}, {translation.y:.3f}) m "
            "is inconsistent with the spawn pose",
        )

    def _wait_for_topic(
        self,
        topic_name: str,
        *,
        timeout_sec: float = 60.0,
    ) -> None:
        end_time = self.node.get_clock().now() + Duration(seconds=timeout_sec)

        while self.node.get_clock().now() < end_time:
            topics = {name for name, _ in self.node.get_topic_names_and_types()}
            if topic_name in topics:
                return
            rclpy.spin_once(self.node, timeout_sec=0.5)

        self.fail(f"Topic '{topic_name}' did not appear within {timeout_sec}s")

    def _wait_for_message(
        self,
        msg_type,
        topic_name: str,
        *,
        timeout_sec: float = 60.0,
    ):
        received: dict[str, Any | None] = {"msg": None}

        def _callback(msg: Any) -> None:
            received["msg"] = msg

        sub = self.node.create_subscription(
            msg_type,
            topic_name,
            _callback,
            10,
        )

        try:
            end_time = self.node.get_clock().now() + Duration(seconds=timeout_sec)
            while self.node.get_clock().now() < end_time:
                if received["msg"] is not None:
                    return received["msg"]
                rclpy.spin_once(self.node, timeout_sec=0.5)

            self.fail(f"No message received on '{topic_name}' within {timeout_sec}s")
        finally:
            self.node.destroy_subscription(sub)

    def test_navigation_action_server_available(self):
        client = ActionClient(self.node, NavigateToPose, "/navigate_to_pose")

        try:
            self.assertTrue(
                client.wait_for_server(timeout_sec=120.0),
                "Timed out waiting for Nav2 action server '/navigate_to_pose'",
            )
        finally:
            client.destroy()

    def test_navigation_costmaps_publish(self):
        # The planner_server and its global costmap only activate once
        # map -> base_link exists, which needs AMCL to have an initial pose.
        self._localize()

        self._wait_for_topic("/global_costmap/costmap", timeout_sec=120.0)
        self._wait_for_topic("/local_costmap/costmap", timeout_sec=120.0)

        global_costmap = self._wait_for_message(
            OccupancyGrid,
            "/global_costmap/costmap",
            timeout_sec=120.0,
        )
        local_costmap = self._wait_for_message(
            OccupancyGrid,
            "/local_costmap/costmap",
            timeout_sec=120.0,
        )

        self.assertEqual(global_costmap.header.frame_id, "map")
        self.assertNotEqual(local_costmap.header.frame_id, "")

        self.assertGreaterEqual(global_costmap.info.width, 0)
        self.assertGreaterEqual(global_costmap.info.height, 0)
        self.assertGreaterEqual(local_costmap.info.width, 0)
        self.assertGreaterEqual(local_costmap.info.height, 0)
