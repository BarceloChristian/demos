#!/usr/bin/env python3
# Copyright (C) 2026 ROS Physical AI Demos contributors
# Licensed under the Apache License, Version 2.0
"""Entry point for the Isaac Sim SO-ARM101 scene.

Run via the ``isaac`` pixi environment::

    # Render the URDF first (in the default pixi env where xacro is available):
    pixi run isaac-render-urdf

    # Then start Isaac Sim:
    pixi run -e isaac run-isaac-sim

    # Or invoke directly:
    pixi run -e isaac python pai_isaac/scripts/run_isaac.py \\
        --runtime-config pai_isaac/config/isaac/runtime.yaml \\
        --robot-urdf /tmp/pai_isaac/so_arm.urdf \\
        [--headless] [--kit pai_isaac/config/isaac/pai_isaac.kit]

``isaacsim`` is installed as a pip package from https://pypi.nvidia.com into
the ``isaac`` pixi environment — no Docker required.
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

    # ---- warp.context shim --------------------------------------------------
    # Isaac Sim 6.0.0.0 ships omni.replicator.core 1.13.4, which references
    # `warp.context.Kernel` and `warp.types.array`. warp-lang >= 1.10 moved
    # most of the submodule contents to `warp._src.*` and only re-exports
    # individual symbols at the top level, so the extension fails to load
    # with:
    #   AttributeError: module 'warp' has no attribute 'context'
    #   AttributeError: module 'warp.types' has no attribute 'array'
    # That cascades into `isaacsim.core.nodes` failing to import `Writer`
    # and `Camera.get_rgba()` returning errors. Even Isaac Sim's bundled
    # `omni.warp.core-1.13.0` (Kit ext cache) uses the restructured layout,
    # so a version pin can't fix this — we patch the symbols back in before
    # SimulationApp triggers the extension loader. Safe to remove once
    # NVIDIA publishes a replicator wheel that uses the new path.
    try:
        import warp as _wp  # type: ignore
        from warp._src import context as _wp_context  # type: ignore
        from warp._src import types as _wp_types_src  # type: ignore
        import warp.types as _wp_types  # type: ignore

        if not hasattr(_wp, "context"):
            _wp.context = _wp_context  # type: ignore[attr-defined]
        sys.modules.setdefault("warp.context", _wp_context)

        # warp._src.types re-exports `array` (and the typed variants) used
        # by omni.replicator.core's annotator output reshaping.
        for _name in (
            "array",
            "array1d",
            "array2d",
            "array3d",
            "array4d",
            "array_t",
            "Array",
        ):
            if not hasattr(_wp_types, _name) and hasattr(_wp_types_src, _name):
                setattr(_wp_types, _name, getattr(_wp_types_src, _name))
    except ImportError:
        # warp not installed yet — Isaac Sim's extras should have pulled it
        # in; if it's missing the SimulationApp import below will fail loudly.
        pass

    # SimulationApp MUST be the first Isaac import.
    # Isaac Sim 5.x: top-level `isaacsim` module exposes SimulationApp.
    # 4.x compatibility: fall back to the legacy `omni.isaac.kit` location.
    try:
        from isaacsim import SimulationApp  # type: ignore
    except ImportError:  # pragma: no cover - 4.x fallback
        from omni.isaac.kit import SimulationApp  # type: ignore

    kit_path = args.kit or _default_kit_path()
    app_cfg = {
        "headless": False, #bool(args.headless),
        "renderer": "RayTracedLighting",
    }
    experience = kit_path if os.path.isfile(kit_path) else ""

    simulation_app = SimulationApp(app_cfg) #, experience=experience)

    # Imports of the rest of the runtime are deferred until SimulationApp lives.
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from pai_isaac.config import load_runtime_cfg  # noqa: E402
    from pai_isaac.runner import run  # noqa: E402

    runtime_cfg = load_runtime_cfg(args.runtime_config)
    return run(runtime_cfg, args.robot_urdf, simulation_app)


if __name__ == "__main__":
    raise SystemExit(main())
