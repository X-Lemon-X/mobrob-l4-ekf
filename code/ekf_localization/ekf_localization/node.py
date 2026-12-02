"""ROS 2 node: online EKF localization (simple or baseline variant).

Subscribes (prefix = parameter `robot`, e.g. pioneer4), raw bytes decoded by beacon_localization:
  /<robot>/joint_states  sensor_msgs/JointState     control input (wheel speeds, mm/s)
  /<robot>/tag_status    decawave_msgs/AnchorArray  observation in mode `ranges` (baseline)
  /<robot>/tag_pose      decawave_msgs/Tag          observation in mode `tag_pose` (simple)
  /<robot>/odom          nav_msgs/Odometry          recorded only, for the comparison
Publishes:
  /<robot>/ekf_pose      geometry_msgs/PoseWithCovarianceStamped (frame `map`)
On Ctrl+C it runs the offline comparison (both variants) on the recorded messages.
"""

import math

import rclpy
from decawave_msgs.msg import AnchorArray, Tag
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from beacon_localization.bag_reader import BagData
from beacon_localization.messages import (
    decode_anchor_array,
    decode_joint_state,
    decode_odometry,
    decode_tag,
)

from .config import ComparisonConfig, EkfConfig, ObservationMode
from .localizer import EkfLocalizer, Estimate
from .measurement_sources import make_source

QUEUE_DEPTH = 10
FRAME_ID = "map"
POSE_TOPIC = "ekf_pose"
SESSION_NAME = "live"
COVARIANCE_SIZE = 6  # ROS pose covariance is 6x6: x, y, z, roll, pitch, yaw
STATE_TO_ROS = (0, 1, 5)  # our x, y, theta in the ROS covariance rows/columns


class EkfNode(Node):
    def __init__(self):
        super().__init__("ekf_localization")
        self.config, self.comparison = self._load_config()
        robot = self.declare_parameter("robot", "pioneer4").value
        self.localizer = EkfLocalizer(self.config, make_source(self.config))
        self.recorded = BagData([], [], [], [])
        self._subscribe(robot)
        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, f"/{robot}/{POSE_TOPIC}", QUEUE_DEPTH
        )

    def _load_config(self):
        config = EkfConfig()
        config.mode = ObservationMode(self.declare_parameter("mode", config.mode.value).value)
        noise = config.noise
        noise.range_sigma = self.declare_parameter("range_sigma", noise.range_sigma).value
        noise.position_sigma = self.declare_parameter("position_sigma", noise.position_sigma).value
        noise.wheel_noise = self.declare_parameter("wheel_noise", noise.wheel_noise).value
        height = self.declare_parameter("tag_height", config.localization.tag_height).value
        config.localization.tag_height = height
        output = self.declare_parameter("output_dir", ComparisonConfig.output_dir).value
        return config, ComparisonConfig(output_dir=output)

    def _subscribe(self, robot: str) -> None:
        # raw=True: only the type names of the installed decawave_msgs must match.
        topics = (
            (JointState, "joint_states", self.on_joints),
            (AnchorArray, "tag_status", self.on_status),
            (Tag, "tag_pose", self.on_tag),
            (Odometry, "odom", self.on_odom),
        )
        for msg_type, name, callback in topics:
            self.create_subscription(msg_type, f"/{robot}/{name}", callback, QUEUE_DEPTH, raw=True)

    def on_joints(self, data: bytes) -> None:
        msg = decode_joint_state(data)
        self.recorded.joint_states.append(msg)
        self.localizer.on_wheels(msg)
        self._publish()

    def on_status(self, data: bytes) -> None:
        msg = decode_anchor_array(data)
        self.recorded.tag_status.append(msg)
        self._measurement(msg, "tag_status")

    def on_tag(self, data: bytes) -> None:
        msg = decode_tag(data)
        self.recorded.tag_pose.append(msg)
        self._measurement(msg, "tag_pose")

    def on_odom(self, data: bytes) -> None:
        self.recorded.odom.append(decode_odometry(data))

    def _measurement(self, msg, topic: str) -> None:
        if topic != self.localizer.source.topic:
            return
        record = self.localizer.on_measurement(msg)
        if record is not None:
            result = record.result
            self.get_logger().info(
                f"update NIS/dim={result.nis / result.dimension:.2f} "
                f"used {result.accepted}/{result.dimension} rejected={list(result.rejected_labels)}"
            )
        self._publish()

    def _publish(self) -> None:
        estimate = self.localizer.estimate()
        if estimate is not None:
            self.pose_pub.publish(self._pose_msg(estimate))

    def _pose_msg(self, estimate: Estimate) -> PoseWithCovarianceStamped:
        msg = PoseWithCovarianceStamped()
        seconds = math.floor(estimate.stamp)
        msg.header.stamp.sec = int(seconds)
        msg.header.stamp.nanosec = int(round((estimate.stamp - seconds) * 1e9)) % 1_000_000_000
        msg.header.frame_id = FRAME_ID
        x, y, theta = estimate.state
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z = math.sin(theta / 2.0)
        msg.pose.pose.orientation.w = math.cos(theta / 2.0)
        covariance = [0.0] * COVARIANCE_SIZE**2
        for row, ros_row in enumerate(STATE_TO_ROS):
            for col, ros_col in enumerate(STATE_TO_ROS):
                covariance[ros_row * COVARIANCE_SIZE + ros_col] = float(
                    estimate.covariance[row, col]
                )
        msg.pose.covariance = covariance
        return msg

    def save_results(self) -> None:
        from .analyze import write_results
        from .settings import per_mode

        if not self.localizer.is_initialized or not self.recorded.odom:
            print("EKF never initialized or no odom received - no results saved")
            return
        print(
            write_results([(SESSION_NAME, self.recorded)], per_mode(self.config), self.comparison)
        )


def main(args=None):
    rclpy.init(args=args)
    node = EkfNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.save_results()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
