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


def _find_articulation_root_candidates(root_path: str) -> List[str]:
    """Return every descendant of ``root_path`` that has
    ``UsdPhysics.ArticulationRootAPI`` plus any prim that owns at least one
    ``UsdPhysics.RevoluteJoint`` / ``PrismaticJoint`` child. Ordered most
    likely-to-work first (deepest articulation-root first, then joint parents).

    SingleArticulation can be picky: pointing it at a wrapping Xform yields
    ``dof_names == []``, and pointing it at a child link beneath the joints
    yields the same. We try each candidate until one returns DoFs.
    """
    try:
        from isaacsim.core.utils.stage import get_current_stage  # type: ignore
    except ImportError:  # pragma: no cover - 4.x fallback
        from omni.isaac.core.utils.stage import get_current_stage  # type: ignore
    from pxr import Usd, UsdPhysics

    stage = get_current_stage()
    root_prim = stage.GetPrimAtPath(root_path)
    if not root_prim or not root_prim.IsValid():
        return []

    art_roots: List[str] = []
    joint_parents: List[str] = []
    for prim in Usd.PrimRange(root_prim, Usd.TraverseInstanceProxies()):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            art_roots.append(str(prim.GetPath()))
        if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint):
            parent_path = str(prim.GetParent().GetPath())
            if parent_path not in joint_parents:
                joint_parents.append(parent_path)
    # Deepest first — Isaac usually wants the prim closest to the joints.
    art_roots.sort(key=lambda p: p.count("/"), reverse=True)
    out: List[str] = []
    for p in [*art_roots, *joint_parents]:
        if p not in out:
            out.append(p)
    return out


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

    # --------------------------------------------------------------- helpers
    @staticmethod
    def _sanitize_urdf(urdf_path: str) -> str:
        """Drop ghost-root links so the URDF importer produces a PhysX-valid
        articulation. Returns the path to the sanitized URDF (or the original
        path if no changes are needed).

        Background: ``urdf_usd_converter`` (the bundled converter Isaac uses)
        special-cases the URDF root link. If it's a "ghost link" (no inertial,
        visuals, or collisions) every joint's ``physics:body0`` rel is set to
        the wrapping default-prim Xform instead of the joint's true parent
        link. PhysX then fails to register the articulation.
        """
        import xml.etree.ElementTree as ET

        tree = ET.parse(urdf_path)
        root = tree.getroot()

        # Build link->element map and parent counts via the joints.
        links = {l.get("name"): l for l in root.findall("link")}
        joints = root.findall("joint")
        child_links = {j.find("child").get("link") for j in joints if j.find("child") is not None}
        root_link_names = [n for n in links if n not in child_links]
        if len(root_link_names) != 1:
            return urdf_path  # don't touch ambiguous trees
        root_name = root_link_names[0]
        root_elem = links[root_name]

        def _is_ghost(link_elem) -> bool:
            return (
                link_elem.find("inertial") is None
                and not link_elem.findall("visual")
                and not link_elem.findall("collision")
            )

        if not _is_ghost(root_elem):
            return urdf_path  # already a valid PhysX root

        # Find the single fixed joint that connects root -> child, retarget
        # its child as the new root, and delete the joint + ghost link.
        fixed_joints = [
            j for j in joints
            if j.find("parent") is not None
            and j.find("parent").get("link") == root_name
            and (j.get("type") == "fixed")
        ]
        if len(fixed_joints) != 1:
            return urdf_path
        joint_to_drop = fixed_joints[0]
        new_root = joint_to_drop.find("child").get("link")
        if new_root not in links:
            return urdf_path

        root.remove(joint_to_drop)
        root.remove(root_elem)

        out_path = os.path.join(
            os.path.dirname(os.path.abspath(urdf_path)),
            os.path.splitext(os.path.basename(urdf_path))[0] + "_physx.urdf",
        )
        tree.write(out_path, encoding="utf-8", xml_declaration=True)
        print(
            f"[pai_isaac.robot] Sanitized URDF: dropped ghost root '{root_name}' "
            f"and fixed joint '{joint_to_drop.get('name')}', new root='{new_root}'. "
            f"Wrote {out_path}",
            flush=True,
        )
        return out_path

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

        # Sanitize the URDF before handing it to the importer. The bundled
        # ``urdf_usd_converter`` checks whether the root URDF link is a "ghost
        # link" (no inertia, visuals, or collisions) and, if so, sets every
        # joint's ``physics:body0`` rel to the wrapping default-prim Xform
        # instead of the joint's actual parent link. PhysX then sees joints
        # whose body0 has no rigid body and rejects the articulation, leaving
        # ``SingleArticulation.dof_names`` empty. Most ROS URDFs declare an
        # empty ``world`` link plus a fixed joint to ``base_link`` for
        # robot_state_publisher; strip both so the converter treats
        # ``base_link`` as the real root.
        urdf_path = self._sanitize_urdf(self._urdf_path)

        # Write USD assets next to the URDF (the launcher places it under
        # /tmp/pai_isaac which is mounted writable in docker-compose).
        urdf_dir = os.path.dirname(os.path.abspath(urdf_path))
        cfg = URDFImporterConfig(
            urdf_path=os.path.abspath(urdf_path),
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
        robot_name = os.path.splitext(os.path.basename(urdf_path))[0]
        prim_path = f"/{robot_name}"

        try:
            from isaacsim.core.utils.stage import add_reference_to_stage  # type: ignore
        except ImportError:  # pragma: no cover - 4.x fallback
            from omni.isaac.core.utils.stage import add_reference_to_stage  # type: ignore

        add_reference_to_stage(usd_path=usd_path, prim_path=prim_path)

        # Isaac Sim 6's URDF importer wraps the Physics variant in a *payload*
        # (``payloads/Physics/physx.usda``). Payloads are not loaded by default
        # when the asset is added via add_reference_to_stage, so PhysX never
        # sees the joints / ArticulationRootAPI and SingleArticulation returns
        # an empty DoF list. Force-load the full payload subtree here.
        try:
            from isaacsim.core.utils.stage import get_current_stage  # type: ignore
        except ImportError:  # pragma: no cover - 4.x fallback
            from omni.isaac.core.utils.stage import get_current_stage  # type: ignore
        from pxr import Usd

        stage = get_current_stage()
        ref_prim = stage.GetPrimAtPath(prim_path)
        if ref_prim and ref_prim.IsValid():
            ref_prim.Load(Usd.LoadWithDescendants)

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

        # `articulation_prim_path` is the Xform that holds the URDF reference
        # (e.g. ``/so_arm``). Isaac's URDF importer puts the actual
        # ArticulationRootAPI on a descendant prim (the URDF root link,
        # typically ``/<spawn>/<robot_name>``). SingleArticulation will return
        # an empty ``dof_names`` list if it's pointed at the Xform instead of
        # the articulation root, so resolve the descendant first.
        candidates = _find_articulation_root_candidates(articulation_prim_path)
        resolved_path = articulation_prim_path
        last_error: Optional[Exception] = None
        for candidate in [articulation_prim_path, *candidates]:
            try:
                art = Articulation(prim_path=candidate, name="so_arm101")
                art.initialize()
                if list(art.dof_names or []):
                    self._articulation = art
                    resolved_path = candidate
                    break
            except Exception as exc:  # noqa: BLE001 - try next candidate
                last_error = exc
        if self._articulation is None:
            raise RuntimeError(
                f"No articulation with DoFs found under {articulation_prim_path}. "
                f"Tried: {[articulation_prim_path, *candidates]}. "
                f"Last error: {last_error}"
            )

        dof_names = list(self._articulation.dof_names or [])
        try:
            self._dof_indices = [dof_names.index(n) for n in self._joint_order]
        except ValueError as exc:
            raise RuntimeError(
                f"Joint missing from articulation at {resolved_path} "
                f"(searched under {articulation_prim_path}). "
                f"Wanted {self._joint_order}, got {dof_names}"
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
