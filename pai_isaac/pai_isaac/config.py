"""Typed configuration loaded from ``config/isaac/runtime.yaml``."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Tuple

import yaml


Vec3 = Tuple[float, float, float]


@dataclass
class SimulationCfg:
    physics_dt: float = 1.0 / 60.0
    rendering_dt: float = 1.0 / 30.0
    use_fabric: bool = True
    start_paused: bool = False


@dataclass
class RosCfg:
    joint_commands_topic: str = "/robot_joint_commands"
    joint_states_topic: str = "/robot_joint_states"
    joint_states_publish_rate_hz: float = 100.0
    use_sim_time: bool = True


@dataclass
class RobotCfg:
    joint_names: List[str] = field(default_factory=list)
    initial_positions: List[float] = field(default_factory=list)
    base_pose_xyz: Vec3 = (0.38, 0.0, 0.4)
    base_pose_rpy: Vec3 = (0.0, 0.0, 3.14159)


@dataclass
class TableCfg:
    pose_xyz: Vec3 = (0.2, 0.0, 0.38)
    top_size: Vec3 = (0.66, 0.6, 0.026)
    top_color: Vec3 = (0.18, 0.18, 0.2)
    leg_size: Vec3 = (0.03, 0.03, 0.367)
    leg_color: Vec3 = (0.82, 0.84, 0.86)
    leg_offsets: List[Vec3] = field(default_factory=list)


@dataclass
class LightCfg:
    pose_xyz: Vec3 = (0.0, 0.0, 2.0)
    intensity: float = 1.5
    color: Vec3 = (1.0, 1.0, 1.0)
    outer_angle: float = 1.5


@dataclass
class GroundCfg:
    size: Tuple[float, float] = (3.0, 3.0)
    color: Vec3 = (0.2, 0.3, 0.4)


@dataclass
class SceneCfg:
    ground: GroundCfg = field(default_factory=GroundCfg)
    light: LightCfg = field(default_factory=LightCfg)
    table: TableCfg = field(default_factory=TableCfg)


@dataclass
class CameraCfg:
    name: str
    parent_frame: str
    frame_id: str
    image_topic: str
    info_topic: str
    pose_xyz: Vec3
    pose_rpy: Vec3
    width: int = 640
    height: int = 480
    horizontal_fov: float = 1.2217
    publish_rate_hz: float = 30.0


@dataclass
class RuntimeCfg:
    simulation: SimulationCfg = field(default_factory=SimulationCfg)
    ros: RosCfg = field(default_factory=RosCfg)
    robot: RobotCfg = field(default_factory=RobotCfg)
    scene: SceneCfg = field(default_factory=SceneCfg)
    cameras: List[CameraCfg] = field(default_factory=list)


def _v3(seq) -> Vec3:
    a, b, c = seq
    return (float(a), float(b), float(c))


def load_runtime_cfg(path: str | Path) -> RuntimeCfg:
    """Parse ``runtime.yaml`` at ``path`` into a :class:`RuntimeCfg`."""
    with open(path, "r", encoding="utf-8") as fh:
        raw = yaml.safe_load(fh)

    sim = SimulationCfg(**(raw.get("simulation") or {}))
    ros = RosCfg(**(raw.get("ros") or {}))

    rraw = raw.get("robot") or {}
    base = rraw.get("base_pose") or {}
    robot = RobotCfg(
        joint_names=list(rraw.get("joint_names", [])),
        initial_positions=[float(x) for x in rraw.get("initial_positions", [])],
        base_pose_xyz=_v3(base.get("xyz", (0.38, 0.0, 0.4))),
        base_pose_rpy=_v3(base.get("rpy", (0.0, 0.0, 3.14159))),
    )

    sraw = raw.get("scene") or {}
    ground = GroundCfg(
        size=tuple(sraw.get("ground_plane", {}).get("size", (3.0, 3.0))),
        color=_v3(sraw.get("ground_plane", {}).get("color", (0.2, 0.3, 0.4))),
    )
    lraw = sraw.get("light", {})
    light = LightCfg(
        pose_xyz=_v3(lraw.get("pose_xyz", (0.0, 0.0, 2.0))),
        intensity=float(lraw.get("intensity", 1.5)),
        color=_v3(lraw.get("color", (1.0, 1.0, 1.0))),
        outer_angle=float(lraw.get("outer_angle", 1.5)),
    )
    traw = sraw.get("table", {})
    table = TableCfg(
        pose_xyz=_v3(traw.get("pose_xyz", (0.2, 0.0, 0.38))),
        top_size=_v3(traw.get("top_size", (0.66, 0.6, 0.026))),
        top_color=_v3(traw.get("top_color", (0.18, 0.18, 0.2))),
        leg_size=_v3(traw.get("leg_size", (0.03, 0.03, 0.367))),
        leg_color=_v3(traw.get("leg_color", (0.82, 0.84, 0.86))),
        leg_offsets=[_v3(o) for o in traw.get("leg_offsets", [])],
    )
    scene = SceneCfg(ground=ground, light=light, table=table)

    cameras = [
        CameraCfg(
            name=c["name"],
            parent_frame=c["parent_frame"],
            frame_id=c["frame_id"],
            image_topic=c["image_topic"],
            info_topic=c["info_topic"],
            pose_xyz=_v3(c["pose_xyz"]),
            pose_rpy=_v3(c["pose_rpy"]),
            width=int(c.get("width", 640)),
            height=int(c.get("height", 480)),
            horizontal_fov=float(c.get("horizontal_fov", 1.2217)),
            publish_rate_hz=float(c.get("publish_rate_hz", 30.0)),
        )
        for c in (raw.get("cameras") or [])
    ]

    return RuntimeCfg(simulation=sim, ros=ros, robot=robot, scene=scene, cameras=cameras)
