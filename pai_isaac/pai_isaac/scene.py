"""Programmatic scene builder mirroring pai_description/world/so_arm_table.sdf.

Why programmatic? Off-the-shelf SDF→USD converters do not handle the full SDF
feature surface used elsewhere in this project. The scene is small (ground +
spotlight + table = 6 prims), so encoding it directly here avoids a third
source of truth while keeping the SDF as the canonical reference for the
geometry.

The builder is intentionally framework-light: it only depends on Isaac Sim's
isaacsim.core.api.objects helpers and UsdLux for the spotlight.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:  # pragma: no cover - type-checker only
    from .config import SceneCfg


def build_scene(scene_cfg: "SceneCfg") -> None:
    """Build the static SO-ARM table scene under ``/World``."""
    # Imports are local so this module can be imported by tooling that does
    # not have the Isaac runtime on its PYTHONPATH.
    import numpy as np
    # Isaac Sim 5.x: helpers moved under the `isaacsim` namespace.
    try:
        from isaacsim.core.api.objects import FixedCuboid, GroundPlane
    except ImportError:  # pragma: no cover - 4.x fallback
        from omni.isaac.core.objects import FixedCuboid, GroundPlane
    from pxr import Gf, Sdf, UsdGeom, UsdLux  # noqa: F401  (UsdGeom for .Xform)
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    UsdGeom.Xform.Define(stage, "/World")

    g = scene_cfg.ground
    GroundPlane(
        prim_path="/World/ground_plane",
        size=float(max(g.size)),
        color=np.array(g.color),
        z_position=0.0,
    )

    # Spotlight, mirroring the SDF <light type="spot"> entry.
    light = scene_cfg.light
    light_prim_path = "/World/spot_light"
    light_xform = UsdGeom.Xform.Define(stage, light_prim_path)
    light_xform.AddTranslateOp().Set(Gf.Vec3d(*light.pose_xyz))
    spot = UsdLux.SphereLight.Define(stage, f"{light_prim_path}/spot")
    spot.CreateIntensityAttr(light.intensity * 1000.0)  # USD intensity is in cd/m²
    spot.CreateColorAttr(Gf.Vec3f(*light.color))
    UsdLux.ShapingAPI.Apply(spot.GetPrim())
    shaping = UsdLux.ShapingAPI(spot.GetPrim())
    shaping.CreateShapingConeAngleAttr(np.degrees(light.outer_angle))
    shaping.CreateShapingConeSoftnessAttr(0.2)

    # Table top.
    t = scene_cfg.table
    tx, ty, tz = t.pose_xyz
    FixedCuboid(
        prim_path="/World/table/top",
        position=np.array([tx, ty, tz]),
        scale=np.array(t.top_size),
        color=np.array(t.top_color),
    )

    # Four legs, offsets relative to the table top centre.
    for idx, (ox, oy, oz) in enumerate(t.leg_offsets):
        FixedCuboid(
            prim_path=f"/World/table/leg_{idx}",
            position=np.array([tx + ox, ty + oy, tz + oz]),
            scale=np.array(t.leg_size),
            color=np.array(t.leg_color),
        )
