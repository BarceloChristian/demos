"""Isaac Sim cameras + ROS 2 image publishers.

Cameras are created as isaacsim.sensors.camera.Camera instances parented to the
robot's gripper link (wrist camera) or the world (static camera). Frames are
captured in the **rendering callback** so that publish rate naturally tracks
the rendering rate configured in pai_isaac.kit.

The module owns no rclpy state itself, it pushes sensor_msgs/Image and
sensor_msgs/CameraInfo messages onto a callback supplied by
pai_isaac.bridge.Bridge.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Callable, List, Optional

if TYPE_CHECKING:
    from .config import CameraCfg


class CameraPublisher:
    """A single Isaac camera + matching ROS 2 publishers."""

    def __init__(self, cfg: "CameraCfg", parent_prim_path: Optional[str]):
        self._cfg = cfg
        self._parent_prim_path = parent_prim_path
        self._camera = None
        self._step_period = 1.0 / max(1.0, cfg.publish_rate_hz)
        self._last_publish_t: float = 0.0

    def initialize(self) -> None:
        """Spawn the camera prim and start its render product."""
        import math
        import numpy as np
        # Isaac Sim 5.x: Camera moved to `isaacsim.sensors.camera`.
        try:
            from isaacsim.sensors.camera import Camera
        except ImportError:  # pragma: no cover - 4.x fallback
            from omni.isaac.sensor import Camera

        # The camera prim is parented to the configured frame so it inherits
        # transforms (wrist camera moves with the gripper).
        if self._parent_prim_path:
            base_path = f"{self._parent_prim_path}/{self._cfg.name}"
        else:
            base_path = f"/World/{self._cfg.name}"

        # Convert ROS optical convention (Z forward, Y down) to USD camera
        # convention (-Z forward, Y up) by composing an extra rotation.
        # Camera looks down -Z, up is +Y.
        # ROS optical:    forward +Z, up -Y  → rotate +90° about X to align +Z (ROS) with -Z (USD).
        rpy = self._cfg.pose_rpy
        # Compose rpy = [roll-π/2, pitch, yaw] to go from optical to USD camera.
        adjusted_rpy = (rpy[0] - math.pi / 2.0, rpy[1], rpy[2])

        self._camera = Camera(
            prim_path=base_path,
            name=self._cfg.name,
            frequency=int(self._cfg.publish_rate_hz),
            resolution=(self._cfg.width, self._cfg.height),
            position=np.array(self._cfg.pose_xyz),
            orientation=_rpy_to_quat_wxyz(*adjusted_rpy),
        )
        self._camera.initialize()
        self._camera.set_horizontal_aperture(_horiz_aperture_from_fov(
            self._cfg.horizontal_fov, self._camera.get_focal_length()))

    # -------------------------------------------------------- render callback
    def maybe_publish(
        self,
        sim_time_s: float,
        publish_image: Callable[["CameraCfg", "object", float], None],
        publish_info: Callable[["CameraCfg", float], None],
    ) -> None:
        """If enough sim time has elapsed, push a frame to the bridge callbacks."""
        if self._camera is None:
            return
        if (sim_time_s - self._last_publish_t) < self._step_period:
            return
        rgba = self._camera.get_rgba()
        if rgba is None or rgba.size == 0:
            return
        publish_image(self._cfg, rgba, sim_time_s)
        publish_info(self._cfg, sim_time_s)
        self._last_publish_t = sim_time_s

    @property
    def cfg(self) -> "CameraCfg":
        return self._cfg


def build_camera_publishers(
    camera_cfgs: List["CameraCfg"], robot_prim_path: str
) -> List[CameraPublisher]:
    """Create :class:`CameraPublisher` instances for each configured camera.

    The wrist camera is parented to ``<robot_prim>/gripper_link`` so it follows
    the end-effector; the static camera is parented to ``/World``.
    """
    publishers: List[CameraPublisher] = []
    for c in camera_cfgs:
        if c.parent_frame == "world":
            parent = "/World"
        else:
            parent = f"{robot_prim_path}/{c.parent_frame}"
        publishers.append(CameraPublisher(c, parent))
    return publishers


# ------------------------------------------------------------- math helpers
def _rpy_to_quat_wxyz(r: float, p: float, y: float):
    import math

    cr, sr = math.cos(r * 0.5), math.sin(r * 0.5)
    cp, sp = math.cos(p * 0.5), math.sin(p * 0.5)
    cy, sy = math.cos(y * 0.5), math.sin(y * 0.5)
    return (
        cr * cp * cy + sr * sp * sy,  # w
        sr * cp * cy - cr * sp * sy,  # x
        cr * sp * cy + sr * cp * sy,  # y
        cr * cp * sy - sr * sp * cy,  # z
    )


def _horiz_aperture_from_fov(fov_rad: float, focal_length_mm: float) -> float:
    """Solve `fov = 2 * atan(aperture / (2 * focal))` for aperture in mm."""
    import math

    return 2.0 * focal_length_mm * math.tan(fov_rad / 2.0)
