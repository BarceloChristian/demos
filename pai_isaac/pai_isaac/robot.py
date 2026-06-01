"""SO-ARM101 articulation wrapper for the Isaac Sim runner.

Loads the URDF passed in from the host launch (the same one
robot_state_publisher is using), spawns it at the configured base pose, and
exposes read_state() / apply_command() methods that the
add_physics_callback in pai_isaac.runner calls each tick.

Joint command / state exchange happens through pai_isaac.bridge.Bridge
so this module stays free of rclpy imports.
"""

from __future__ import annotations

import os
from typing import TYPE_CHECKING, List, Optional, Tuple

if TYPE_CHECKING:
    from .config import RobotCfg


class SoArmRobot:
    """Wraps the imported SO-ARM articulation."""

    def __init__(self, robot_cfg: "RobotCfg", urdf_path: str):
        self._cfg = robot_cfg
        self._urdf_path = urdf_path
        self._articulation = None  # populated by ``import_and_spawn``
        # Order in which joint values are exchanged on the wire. Matches the
        # ros2_control xacro and pai_bringup/config/control/ros2_controllers.yaml.
        self._joint_order: List[str] = list(robot_cfg.joint_names)
        # Index map filled in once the articulation is initialized.
        self._dof_indices: Optional[List[int]] = None

    # ------------------------------------------------------------------ build
    def import_and_spawn(self) -> str:
        """Import the URDF into the stage and return the articulation prim path."""
        if not os.path.isfile(self._urdf_path):
            raise FileNotFoundError(f"URDF not found: {self._urdf_path}")

        # Isaac Sim 6.0 reworked the URDF importer: convert URDF -> USD with
        # ``URDFImporter`` and then add the resulting USD as a reference into
        # the live stage so we keep the scene that ``build_scene`` already set
        # up. The legacy ``_urdf``/``URDFParseAndImportFile`` interfaces were
        # removed.
        from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig  # type: ignore

        # Write USD assets next to the URDF (the launcher places it under
        # /tmp/pai_isaac which is mounted writable in docker-compose).
        urdf_dir = os.path.dirname(os.path.abspath(self._urdf_path))
        cfg = URDFImporterConfig(
            urdf_path=os.path.abspath(self._urdf_path),
            usd_path=urdf_dir,
            merge_mesh=False,
            collision_from_visuals=False,
            collision_type="Convex Hull",
            allow_self_collision=False,
        )
        importer = URDFImporter(cfg)
        usd_path = importer.import_urdf()

        # The converter writes ``<usd_path>/<robot_name>/<robot_name>.usda``
        # whose root prim is named after the URDF basename.
        robot_name = os.path.splitext(os.path.basename(self._urdf_path))[0]
        prim_path = f"/{robot_name}"

        try:
            from isaacsim.core.utils.stage import add_reference_to_stage  # type: ignore
        except ImportError:  # pragma: no cover - 4.x fallback
            from omni.isaac.core.utils.stage import add_reference_to_stage  # type: ignore

        add_reference_to_stage(usd_path=usd_path, prim_path=prim_path)

        # Place the base at the configured pose. SO-ARM URDF already encodes
        # the spawn pose via xacro args, but we still call set_world_pose to
        # cover the case where the URDF is regenerated with defaults.
        try:
            from isaacsim.core.utils.prims import get_prim_at_path
        except ImportError:  # pragma: no cover - 4.x fallback
            from omni.isaac.core.utils.prims import get_prim_at_path
        from pxr import Gf, UsdGeom

        prim = get_prim_at_path(prim_path)
        xform = UsdGeom.Xformable(prim)
        ops = {o.GetOpType(): o for o in xform.GetOrderedXformOps()}

        import math

        t_op = ops.get(UsdGeom.XformOp.TypeTranslate)
        if t_op is None:
            t_op = xform.AddTranslateOp()
        t_op.Set(Gf.Vec3d(*self._cfg.base_pose_xyz))

        # Match whatever rotation op the importer produced (orient quat in 5.x,
        # RotateXYZ in 4.x). Setting RPY into a quaternion needs conversion.
        rpy = self._cfg.base_pose_rpy
        if UsdGeom.XformOp.TypeRotateXYZ in ops:
            rpy_deg = tuple(math.degrees(a) for a in rpy)
            ops[UsdGeom.XformOp.TypeRotateXYZ].Set(Gf.Vec3f(*rpy_deg))
        elif UsdGeom.XformOp.TypeOrient in ops:
            cr, sr = math.cos(rpy[0] / 2), math.sin(rpy[0] / 2)
            cp, sp = math.cos(rpy[1] / 2), math.sin(rpy[1] / 2)
            cy, sy = math.cos(rpy[2] / 2), math.sin(rpy[2] / 2)
            qw = cr * cp * cy + sr * sp * sy
            qx = sr * cp * cy - cr * sp * sy
            qy = cr * sp * cy + sr * cp * sy
            qz = cr * cp * sy - sr * sp * cy
            ops[UsdGeom.XformOp.TypeOrient].Set(Gf.Quatd(qw, Gf.Vec3d(qx, qy, qz)))
        else:
            r_op = xform.AddRotateXYZOp()
            rpy_deg = tuple(math.degrees(a) for a in rpy)
            r_op.Set(Gf.Vec3f(*rpy_deg))

        return prim_path

    # ----------------------------------------------------- post-reset binding
    def bind_articulation(self, articulation_prim_path: str) -> None:
        """Resolve the Articulation handle. Call after the world is reset."""
        # Isaac Sim 5.x renamed `Articulation` -> `SingleArticulation` and moved
        # it to `isaacsim.core.prims`.
        try:
            from isaacsim.core.prims import SingleArticulation as Articulation
        except ImportError:  # pragma: no cover - 4.x fallback
            from omni.isaac.core.articulations import Articulation

        self._articulation = Articulation(prim_path=articulation_prim_path, name="so_arm101")
        self._articulation.initialize()

        dof_names = list(self._articulation.dof_names or [])
        try:
            self._dof_indices = [dof_names.index(n) for n in self._joint_order]
        except ValueError as exc:
            raise RuntimeError(
                f"Joint missing from articulation. Wanted {self._joint_order}, got {dof_names}"
            ) from exc

        # Apply the initial joint configuration.
        if self._cfg.initial_positions:
            self.apply_command(self._cfg.initial_positions)

    # ----------------------------------------------------------------- tick
    def read_state(self) -> Tuple[List[float], List[float]]:
        """Return ``(positions, velocities)`` in the configured joint order."""
        if self._articulation is None or self._dof_indices is None:
            return [], []
        positions = self._articulation.get_joint_positions()
        velocities = self._articulation.get_joint_velocities()
        return (
            [float(positions[i]) for i in self._dof_indices],
            [float(velocities[i]) for i in self._dof_indices],
        )

    def apply_command(self, target_positions: List[float]) -> None:
        """Apply joint position targets in the configured joint order."""
        if self._articulation is None or self._dof_indices is None:
            return
        if len(target_positions) != len(self._dof_indices):
            return  # silently drop malformed commands; bridge logs a warning
        import numpy as np
        try:
            from isaacsim.core.utils.types import ArticulationAction
        except ImportError:  # pragma: no cover - 4.x fallback
            from omni.isaac.core.utils.types import ArticulationAction

        full = np.array(self._articulation.get_joint_positions(), dtype=float)
        for i, dof_idx in enumerate(self._dof_indices):
            full[dof_idx] = float(target_positions[i])
        self._articulation.apply_action(ArticulationAction(joint_positions=full))

    # --------------------------------------------------------------- helpers
    @property
    def joint_order(self) -> List[str]:
        return list(self._joint_order)
