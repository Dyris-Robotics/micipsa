"""Component tests of pointcloud_node publishing in 2D and 3D mode.

Reproduces the reported crash: with pointcloud_is_3d false, the node must
survive incoming clouds while <sensor>/pointcloud/no_ground has a subscriber,
publish nothing on no_ground, and keep publishing the other processed topics.
With pointcloud_is_3d true, no_ground must still publish.

Two instances of the node run side by side, one per mode, each with its own
sensor name so their topics do not overlap. The test node provides the only
transform the node needs, map to the sensor frame, as a static transform.
"""

import time
import unittest
from collections.abc import Callable

import launch_testing.actions
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from launch import LaunchDescription
from launch.events.process import ProcessExited
from launch_ros.actions import Node as NodeAction
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster

WORLD_FRAME = "map"
SENSOR_FRAME = "test_sensor_link"
SENSOR_2D = "sensor_2d"
SENSOR_3D = "sensor_3d"
PROCESSED_OUTPUTS = ("voxel", "cropped", "sor")

# Several clouds in a row prove the node keeps running, not only that the
# first callback published before a crash.
MIN_CLOUDS_PROCESSED = 5
CLOUD_PERIOD_S = 0.1
WAIT_TIMEOUT_S = 30.0


def input_topic(sensor_name: str) -> str:
    """Return the input cloud topic of the node instance for a sensor."""
    return f"/{sensor_name}/points"


def output_topic(sensor_name: str, output: str) -> str:
    """Return a processed output topic of the node instance for a sensor."""
    return f"/{sensor_name}/pointcloud/{output}"


def make_pointcloud_node(sensor_name: str, *, is_3d: bool) -> NodeAction:
    """Create one pointcloud_node instance for a sensor in the given mode."""
    return NodeAction(
        package="micipsa_perception",
        executable="pointcloud_node",
        name=f"pointcloud_node_{sensor_name}",
        output="screen",
        parameters=[
            {
                "pointcloud_sensor_name": sensor_name,
                "pointcloud_input_topic": input_topic(sensor_name),
                "pointcloud_world_frame": WORLD_FRAME,
                "pointcloud_is_3d": is_3d,
                "plane_axis": "UnitZ",
                "model_type": "SACMODEL_PERPENDICULAR_PLANE",
            }
        ],
    )


@pytest.mark.launch_test
def generate_test_description() -> tuple[LaunchDescription, dict[str, NodeAction]]:
    """Launch one pointcloud_node in 2D mode and one in 3D mode."""
    pointcloud_2d_node = make_pointcloud_node(SENSOR_2D, is_3d=False)
    pointcloud_3d_node = make_pointcloud_node(SENSOR_3D, is_3d=True)
    return (
        LaunchDescription(
            [
                pointcloud_2d_node,
                pointcloud_3d_node,
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {
            "pointcloud_2d_node": pointcloud_2d_node,
            "pointcloud_3d_node": pointcloud_3d_node,
        },
    )


def make_test_cloud(stamp_node: Node) -> PointCloud2:
    """Build a flat ground patch with a box on it, inside the default crop box.

    The ground is a 1.6 m square at z = 0 and the box spans 0.1 m to 0.5 m in
    height, about 400 points in total, which is enough for the statistical
    outlier filter (mean_k 50) and the ground plane fit.
    """
    spacing_m = 0.1
    points = [
        (-0.8 + i * spacing_m, -0.8 + j * spacing_m, 0.0, 1.0)
        for i in range(17)
        for j in range(17)
    ]
    points += [
        (0.2 + i * spacing_m, 0.2 + j * spacing_m, 0.1 + k * spacing_m, 1.0)
        for i in range(5)
        for j in range(5)
        for k in range(5)
    ]
    fields = [
        PointField(name=name, offset=4 * index, datatype=PointField.FLOAT32, count=1)
        for index, name in enumerate(("x", "y", "z", "intensity"))
    ]
    header = Header(frame_id=SENSOR_FRAME, stamp=stamp_node.get_clock().now().to_msg())
    return point_cloud2.create_cloud(header=header, fields=fields, points=points)


class TestPointcloudNode(unittest.TestCase):
    """Drive both node instances through their topics."""

    @classmethod
    def setUpClass(cls) -> None:
        """Start the test node and publish the sensor transform."""
        rclpy.init()
        cls.node = rclpy.create_node("test_pointcloud_node")
        cls.tf_broadcaster = StaticTransformBroadcaster(cls.node)
        transform = TransformStamped()
        transform.header.stamp = cls.node.get_clock().now().to_msg()
        transform.header.frame_id = WORLD_FRAME
        transform.child_frame_id = SENSOR_FRAME
        transform.transform.rotation.w = 1.0
        cls.tf_broadcaster.sendTransform(transform)

    @classmethod
    def tearDownClass(cls) -> None:
        """Stop the test node."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self) -> None:
        """Track the subscriptions and publishers each test creates."""
        self.received_counts: dict[str, int] = {}
        self.received_frames: dict[str, list[str]] = {}
        self.subscriptions = []
        self.publishers = []

    def tearDown(self) -> None:
        """Remove what the test created so tests stay independent."""
        for subscription in self.subscriptions:
            self.node.destroy_subscription(subscription)
        for publisher in self.publishers:
            self.node.destroy_publisher(publisher)

    def subscribe(self, topic: str) -> None:
        """Count the clouds received on a topic and keep their frame ids."""
        self.received_counts[topic] = 0
        self.received_frames[topic] = []

        def cloud_callback(msg: PointCloud2) -> None:
            self.received_counts[topic] += 1
            self.received_frames[topic].append(msg.header.frame_id)

        # The node publishes best effort, keep last 1.
        self.subscriptions.append(
            self.node.create_subscription(
                PointCloud2, topic, cloud_callback, qos_profile_sensor_data
            )
        )

    def wait_for_discovery(self, sensor_name: str) -> None:
        """Wait until the node and the test see each other on every test topic.

        Every subscribed output topic needs a publisher and the input topic a
        subscriber before any cloud is sent. Otherwise the node may process
        clouds before it knows about the no_ground subscription, and a silent
        no_ground would pass for the wrong reason. Fails on timeout.
        """
        deadline_s = time.monotonic() + WAIT_TIMEOUT_S
        missing_topics: list[str] = []
        while time.monotonic() < deadline_s:
            missing_topics = [
                topic
                for topic in self.received_counts
                if self.node.count_publishers(topic) < 1
            ]
            if self.node.count_subscribers(input_topic(sensor_name)) < 1:
                missing_topics.append(input_topic(sensor_name))
            if not missing_topics:
                return
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.fail(
            f"no peer discovered within {WAIT_TIMEOUT_S} s on topics {missing_topics}"
        )

    def feed_clouds_until(self, sensor_name: str, is_done: Callable[[], bool]) -> None:
        """Publish test clouds to a node instance until is_done or timeout.

        Waits for discovery of the subscribed topics first. Returns without
        failing on timeout of is_done, the caller asserts.
        """
        publisher = self.node.create_publisher(
            PointCloud2, input_topic(sensor_name), qos_profile_sensor_data
        )
        self.publishers.append(publisher)
        self.wait_for_discovery(sensor_name)
        deadline_s = time.monotonic() + WAIT_TIMEOUT_S
        next_publish_s = 0.0
        while time.monotonic() < deadline_s and not is_done():
            if time.monotonic() >= next_publish_s:
                publisher.publish(make_test_cloud(self.node))
                next_publish_s = time.monotonic() + CLOUD_PERIOD_S
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def assert_process_running(self, proc_info, node_action: NodeAction) -> None:
        """Fail with the exit code when the node process has terminated."""
        event = proc_info[node_action]
        if isinstance(event, ProcessExited):
            self.fail(
                f"pointcloud_node for '{node_action.node_name}' exited with "
                f"code {event.returncode} (-11 is SIGSEGV)"
            )

    def test_2d_mode_publishes_nothing_on_no_ground(
        self, proc_info, pointcloud_2d_node: NodeAction
    ) -> None:
        """AC1 and AC2, the 2D node survives clouds with no_ground subscribed.

        It keeps publishing voxel, cropped and sor, and publishes nothing on
        no_ground. A crash fails first, with the process exit code.
        """
        processed_topics = [output_topic(SENSOR_2D, out) for out in PROCESSED_OUTPUTS]
        no_ground_topic = output_topic(SENSOR_2D, "no_ground")
        for topic in [*processed_topics, no_ground_topic]:
            self.subscribe(topic)

        def is_done() -> bool:
            if isinstance(proc_info[pointcloud_2d_node], ProcessExited):
                return True
            return all(
                self.received_counts[topic] >= MIN_CLOUDS_PROCESSED
                for topic in processed_topics
            )

        self.feed_clouds_until(SENSOR_2D, is_done)

        self.assert_process_running(proc_info, pointcloud_2d_node)
        for topic in processed_topics:
            self.assertGreaterEqual(
                self.received_counts[topic],
                MIN_CLOUDS_PROCESSED,
                f"{topic} received {self.received_counts[topic]} clouds, "
                f"expected at least {MIN_CLOUDS_PROCESSED}",
            )
        self.assertEqual(
            self.received_counts[no_ground_topic],
            0,
            f"{no_ground_topic} must publish nothing in 2D mode",
        )

    def test_3d_mode_publishes_no_ground(
        self, proc_info, pointcloud_3d_node: NodeAction
    ) -> None:
        """AC3, in 3D mode no_ground publishes in the world frame."""
        no_ground_topic = output_topic(SENSOR_3D, "no_ground")
        self.subscribe(no_ground_topic)

        def is_done() -> bool:
            return self.received_counts[no_ground_topic] >= MIN_CLOUDS_PROCESSED

        self.feed_clouds_until(SENSOR_3D, is_done)

        self.assert_process_running(proc_info, pointcloud_3d_node)
        self.assertGreaterEqual(
            self.received_counts[no_ground_topic],
            MIN_CLOUDS_PROCESSED,
            f"{no_ground_topic} received {self.received_counts[no_ground_topic]} "
            f"clouds, expected at least {MIN_CLOUDS_PROCESSED}",
        )
        self.assertEqual(set(self.received_frames[no_ground_topic]), {WORLD_FRAME})
