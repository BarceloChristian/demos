#!/usr/bin/env python3
# Copyright (C) 2026 ROS Physical AI Demos contributors
# Licensed under the Apache License, Version 2.0
"""Entry point invoked by Isaac Sim's python.sh to run the SO-ARM scene.

Typical invocation (inside the isaac-sim container):

    /isaac-sim/python.sh \
        /opt/ros/ws/install/pai_isaac/share/pai_isaac/scripts/run_isaac.py \
        --runtime-config /opt/ros/ws/install/pai_isaac/share/pai_isaac/config/isaac/runtime.yaml \
        --robot-urdf /tmp/pai_isaac/so_arm.urdf \
        [--headless] [--kit /opt/ros/ws/install/pai_isaac/share/pai_isaac/config/isaac/pai_isaac.kit]

The host-side launch (so_arm_isaac_bringup.launch.py) prepares the URDF
file and starts the container with the right command line.
"""

from __future__ import annotations

import argparse
import os
import sys


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="pai_isaac SO-ARM Isaac Sim runner")
    parser.add_argument(
        "--runtime-config",
        required=True,
        help="Path to runtime.yaml (joints, scene, cameras, ROS topics).",
    )
    parser.add_argument(
        "--robot-urdf",
        required=True,
        help="Path to the URDF rendered from so_arm_isaac.urdf.xacro.",
    )
    parser.add_argument(
        "--kit",
        default=None,
        help="Optional path to a custom .kit experience file (defaults to pai_isaac.kit alongside this script).",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Disable the GUI (use for CI / Docker without X11).",
    )
    return parser.parse_args()


def _default_kit_path() -> str:
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.normpath(os.path.join(here, "..", "config", "isaac", "pai_isaac.kit"))


def main() -> int:
    args = _parse_args()

    # SimulationApp MUST be the first Isaac import.
    # Isaac Sim 5.x: top-level `isaacsim` module exposes SimulationApp.
    # 4.x compatibility: fall back to the legacy `omni.isaac.kit` location.
    try:
        from isaacsim import SimulationApp  # type: ignore
    except ImportError:  # pragma: no cover - 4.x fallback
        from omni.isaac.kit import SimulationApp  # type: ignore

    kit_path = args.kit or _default_kit_path()
    app_cfg = {
        "headless": bool(args.headless),
        "renderer": "RayTracedLighting",
    }
    experience = kit_path if os.path.isfile(kit_path) else ""

    simulation_app = SimulationApp(app_cfg, experience=experience)

    # Imports of the rest of the runtime are deferred until SimulationApp lives.
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from pai_isaac.config import load_runtime_cfg  # noqa: E402
    from pai_isaac.runner import run  # noqa: E402

    runtime_cfg = load_runtime_cfg(args.runtime_config)
    return run(runtime_cfg, args.robot_urdf, simulation_app)


if __name__ == "__main__":
    raise SystemExit(main())
