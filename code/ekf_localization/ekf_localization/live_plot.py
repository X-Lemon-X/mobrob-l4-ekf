"""ROS 2 node: live view of both EKFs, trilateration, tag_pose and all odometries.

  ros2 run ekf_localization live_plot --ros-args -p robot:=pioneer4

Computes everything itself (LiveTracker), so it does not need ekf_node.
ROS runs in a background thread, the window in the main thread.
Close the window or press Ctrl+C to stop; with -p snapshot_file:=FILE.png the
last view is saved on exit.
"""

import contextlib
import threading

import rclpy
from decawave_msgs.msg import AnchorArray, Tag
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from beacon_localization.config import EvaluationConfig
from beacon_localization.messages import (
    decode_anchor_array,
    decode_joint_state,
    decode_odometry,
    decode_tag,
)

from .config import EkfConfig, LivePlotConfig
from .live_tracker import LiveData, LiveTracker
from .live_view import LiveView

QUEUE_DEPTH = 10


class LivePlotNode(Node):
    def __init__(self):
        super().__init__("ekf_live_plot")
        self.robot = self.declare_parameter("robot", "pioneer4").value
        self.view_config = LivePlotConfig(
            refresh_period=self.declare_parameter(
                "refresh_period", LivePlotConfig.refresh_period
            ).value
        )
        self.snapshot_file = self.declare_parameter("snapshot_file", "").value
        config = self._load_ekf_config()
        self.tracker = LiveTracker(config, EvaluationConfig().max_sync_gap)
        self.lock = threading.Lock()
        self._subscribe()

    def _load_ekf_config(self) -> EkfConfig:
        config = EkfConfig()
        noise = config.noise
        noise.range_sigma = self.declare_parameter("range_sigma", noise.range_sigma).value
        noise.position_sigma = self.declare_parameter("position_sigma", noise.position_sigma).value
        noise.wheel_noise = self.declare_parameter("wheel_noise", noise.wheel_noise).value
        height = self.declare_parameter("tag_height", config.localization.tag_height).value
        config.localization.tag_height = height
        return config

    def _subscribe(self) -> None:
        # raw=True: decoded from bytes, so only the decawave_msgs type names must match.
        topics = (
            (JointState, "joint_states", decode_joint_state, self.tracker.on_wheels),
            (AnchorArray, "tag_status", decode_anchor_array, self.tracker.on_status),
            (Tag, "tag_pose", decode_tag, self.tracker.on_tag),
            (Odometry, "odom", decode_odometry, self.tracker.on_odom),
        )
        for msg_type, name, decode, handle in topics:
            callback = self._callback(decode, handle)
            self.create_subscription(
                msg_type, f"/{self.robot}/{name}", callback, QUEUE_DEPTH, raw=True
            )

    def _callback(self, decode, handle):
        def on_message(raw: bytes) -> None:
            msg = decode(raw)
            with self.lock:
                handle(msg)

        return on_message

    def snapshot(self) -> LiveData:
        with self.lock:
            return self.tracker.snapshot()


def _spin(executor) -> None:
    with contextlib.suppress(ExternalShutdownException):
        executor.spin()


def _run_view(node: LivePlotNode, view: LiveView) -> None:
    try:
        while rclpy.ok() and view.is_open():
            view.update(node.snapshot())
            view.pause(node.view_config.refresh_period)
    except KeyboardInterrupt:
        pass


def main(args=None):
    rclpy.init(args=args)
    node = LivePlotNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=_spin, args=(executor,), daemon=True).start()
    view = LiveView(node.robot, node.view_config)
    _run_view(node, view)
    if node.snapshot_file:
        view.update(node.snapshot())
        view.save(node.snapshot_file)
    executor.shutdown()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
