"""rclpy node owning all ROS 2 I/O for the Isaac Sim runner.

Single rclpy.Node with:
  * /clock                                 (rosgraph_msgs/Clock)
  * /robot_joint_states                    (sensor_msgs/JointState)  publisher
  * /robot_joint_commands                  (sensor_msgs/JointState)  subscription
  * /<camera>/image_raw + camera_info      one publisher pair per camera

Topic names match pai_isaac.config defaults and are kept in sync with
pai_isaac/urdf/so_arm_isaac.urdf.xacro (joint topics) and the gz/mujoco
bringups (camera topics).

The bridge is intentionally *passive*: callers in pai_isaac.runner push
data into it from physics/render callbacks; the bridge only spins ROS once per
tick to drain incoming subscriptions.
"""

from __future__ import annotations

from threading import Lock
from typing import TYPE_CHECKING, Callable, Dict, List, Optional

if TYPE_CHECKING:
    from .config import CameraCfg, RosCfg


class Bridge:
    """Owns all rclpy publishers/subscribers for the Isaac runner."""

    def __init__(self, ros_cfg: "RosCfg", joint_order: List[str], camera_cfgs: List["CameraCfg"]):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import (
            QoSProfile,
            QoSReliabilityPolicy,
            QoSDurabilityPolicy,
            QoSHistoryPolicy,
        )
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import CameraInfo, Image, JointState

        if not rclpy.ok():
            rclpy.init(args=None)
        self._rclpy = rclpy
        self._JointState = JointState
        self._Image = Image
        self._CameraInfo = CameraInfo
        self._Clock = Clock

        self._cfg = ros_cfg
        self._joint_order = list(joint_order)

        self._node: Node = rclpy.create_node("pai_isaac_runner")
        # Keep a dedicated single-threaded executor so we don't fight Isaac's
        # default asyncio loop.
        from rclpy.executors import SingleThreadedExecutor

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        cmd_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        # /clock — published from the runner each physics tick.
        self._clock_pub = self._node.create_publisher(Clock, "/clock", 10)

        # Joint command/state plumbing for topic_based_ros2_control.
        self._joint_state_pub = self._node.create_publisher(
            JointState, ros_cfg.joint_states_topic, sensor_qos
        )

        self._cmd_lock = Lock()
        self._latest_cmd_by_name: Dict[str, float] = {}
        self._joint_command_sub = self._node.create_subscription(
            JointState, ros_cfg.joint_commands_topic, self._on_joint_command, cmd_qos
        )

        # Per-camera publishers, keyed by camera name.
        self._image_pubs = {}
        self._info_pubs = {}
        for c in camera_cfgs:
            self._image_pubs[c.name] = self._node.create_publisher(Image, c.image_topic, sensor_qos)
            self._info_pubs[c.name] = self._node.create_publisher(CameraInfo, c.info_topic, sensor_qos)

    # ------------------------------------------------------------- shutdown
    def shutdown(self) -> None:
        try:
            self._executor.remove_node(self._node)
            self._node.destroy_node()
        finally:
            if self._rclpy.ok():
                self._rclpy.shutdown()

    # --------------------------------------------------------------- spin
    def spin_once(self, timeout_sec: float = 0.0) -> None:
        """Drain pending subscriptions without blocking the sim loop."""
        self._executor.spin_once(timeout_sec=timeout_sec)

    # ------------------------------------------------- joint command intake
    def _on_joint_command(self, msg) -> None:
        """Cache the latest position target for each named joint."""
        if not msg.name:
            return
        n = min(len(msg.name), len(msg.position))
        with self._cmd_lock:
            for i in range(n):
                self._latest_cmd_by_name[msg.name[i]] = float(msg.position[i])

    def latest_command_in_order(self) -> Optional[List[float]]:
        """Return the most recent command in `joint_order`, or None if no full set yet."""
        with self._cmd_lock:
            try:
                return [self._latest_cmd_by_name[n] for n in self._joint_order]
            except KeyError:
                return None

    # ------------------------------------------------- joint state publish
    def publish_joint_state(self, sim_time_s: float, positions: List[float], velocities: List[float]) -> None:
        msg = self._JointState()
        msg.header.stamp = _stamp_from_seconds(sim_time_s)
        msg.name = list(self._joint_order)
        msg.position = list(positions)
        msg.velocity = list(velocities)
        self._joint_state_pub.publish(msg)

    # --------------------------------------------------------- /clock pub
    def publish_clock(self, sim_time_s: float) -> None:
        msg = self._Clock()
        msg.clock = _stamp_from_seconds(sim_time_s)
        self._clock_pub.publish(msg)

    # ------------------------------------------------------- camera publish
    def publish_camera_image(self, cam_cfg: "CameraCfg", rgba, sim_time_s: float) -> None:
        import numpy as np

        # rgba is HxWx4 uint8 from Isaac; convert to RGB for sensor_msgs/Image.
        if rgba.ndim != 3 or rgba.shape[2] < 3:
            return
        rgb = np.ascontiguousarray(rgba[:, :, :3])
        msg = self._Image()
        msg.header.stamp = _stamp_from_seconds(sim_time_s)
        msg.header.frame_id = cam_cfg.frame_id
        msg.height = int(rgb.shape[0])
        msg.width = int(rgb.shape[1])
        msg.encoding = "rgb8"
        msg.is_bigendian = 0
        msg.step = int(rgb.shape[1] * 3)
        msg.data = rgb.tobytes()
        self._image_pubs[cam_cfg.name].publish(msg)

    def publish_camera_info(self, cam_cfg: "CameraCfg", sim_time_s: float) -> None:
        import math

        msg = self._CameraInfo()
        msg.header.stamp = _stamp_from_seconds(sim_time_s)
        msg.header.frame_id = cam_cfg.frame_id
        msg.height = cam_cfg.height
        msg.width = cam_cfg.width
        # Pinhole intrinsics derived from the configured horizontal FOV. These
        # are placeholder values consistent with cameras.yaml — the project
        # explicitly does NOT rely on accurate intrinsics for inference.
        fx = (cam_cfg.width / 2.0) / math.tan(cam_cfg.horizontal_fov / 2.0)
        fy = fx  # square pixels
        cx = cam_cfg.width / 2.0
        cy = cam_cfg.height / 2.0
        msg.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        msg.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        msg.distortion_model = "plumb_bob"
        self._info_pubs[cam_cfg.name].publish(msg)

    # ----------------------------------------------------------- accessors
    @property
    def logger(self):
        return self._node.get_logger()


def _stamp_from_seconds(t: float):
    """Build a builtin_interfaces/Time from a seconds float."""
    from builtin_interfaces.msg import Time

    sec = int(t)
    nanosec = int((t - sec) * 1e9)
    if nanosec < 0:
        sec -= 1
        nanosec += 1_000_000_000
    s = Time()
    s.sec = sec
    s.nanosec = nanosec
    return s


# Re-exported for callers that want the helper (e.g. from runner.py for logging).
__all__: Callable = ["Bridge"]
