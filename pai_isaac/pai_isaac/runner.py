"""Top-level wiring for the Isaac Sim SO-ARM101 runtime.

This module is invoked by scripts/run_isaac.py *after* the
SimulationApp instance has been constructed (importing any Isaac modules
before SimulationApp(...) is created will fail).
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Optional

if TYPE_CHECKING:
    from .config import RuntimeCfg


def run(runtime_cfg: "RuntimeCfg", urdf_path: str, simulation_app) -> int:
    """Build the scene, spawn the robot, and run the sim loop until shutdown.

    Returns a process exit code.
    """
    # Imports are deferred until SimulationApp exists.
    # Isaac Sim 5.x: SimulationContext lives under `isaacsim.core.api`.
    try:
        from isaacsim.core.api import SimulationContext
    except ImportError:  # pragma: no cover - 4.x fallback
        from omni.isaac.core import SimulationContext

    from .bridge import Bridge
    from .cameras import build_camera_publishers
    from .robot import SoArmRobot
    from .scene import build_scene

    sim_ctx = SimulationContext(
        physics_dt=runtime_cfg.simulation.physics_dt,
        rendering_dt=runtime_cfg.simulation.rendering_dt,
        stage_units_in_meters=1.0,
    )

    # ---- Scene ----------------------------------------------------------
    build_scene(runtime_cfg.scene)

    # ---- Robot ----------------------------------------------------------
    robot = SoArmRobot(runtime_cfg.robot, urdf_path)
    robot_prim_path = robot.import_and_spawn()

    # ---- Cameras --------------------------------------------------------
    camera_publishers = build_camera_publishers(runtime_cfg.cameras, robot_prim_path)
    for cam in camera_publishers:
        cam.initialize()

    # ---- ROS bridge -----------------------------------------------------
    bridge = Bridge(runtime_cfg.ros, robot.joint_order, runtime_cfg.cameras)
    bridge.logger.info(
        f"pai_isaac runner ready. robot={robot_prim_path} "
        f"cmd_topic={runtime_cfg.ros.joint_commands_topic} "
        f"state_topic={runtime_cfg.ros.joint_states_topic}"
    )

    # ---- Reset world ----------------------------------------------------
    sim_ctx.reset()
    # PhysX needs the timeline to be running (and a couple of frames stepped)
    # before SingleArticulation.initialize() can enumerate DoFs — otherwise
    # `dof_names` comes back empty. See Isaac's own
    # isaacsim.ros2.nodes/tests/test_joint_state.py which does
    # ``timeline.play(); simulate(0.5)`` *before* the SingleArticulation init.
    if not runtime_cfg.simulation.start_paused:
        sim_ctx.play()
    # Step physics (not just app.update()) so PhysX parses the stage and
    # registers the articulation, otherwise SingleArticulation.initialize()
    # finds no DoFs.
    for _ in range(5):
        sim_ctx.step(render=True)
    robot.bind_articulation(robot_prim_path)

    # State for the joint-state publish throttle.
    js_period = 1.0 / max(1.0, runtime_cfg.ros.joint_states_publish_rate_hz)
    last_js_pub: dict = {"t": -1.0}

    def physics_step(_step_size: float) -> None:
        """Apply the latest joint command and publish state at js_period."""
        cmd = bridge.latest_command_in_order()
        if cmd is not None:
            robot.apply_command(cmd)

        sim_t = float(sim_ctx.current_time)
        bridge.publish_clock(sim_t)

        if (sim_t - last_js_pub["t"]) >= js_period:
            positions, velocities = robot.read_state()
            if positions:
                bridge.publish_joint_state(sim_t, positions, velocities)
            last_js_pub["t"] = sim_t

    def render_step(_step_size: float) -> None:
        """Camera frames are produced by the renderer — publish them here."""
        sim_t = float(sim_ctx.current_time)
        for cam in camera_publishers:
            cam.maybe_publish(
                sim_t,
                publish_image=bridge.publish_camera_image,
                publish_info=bridge.publish_camera_info,
            )

    sim_ctx.add_physics_callback("pai_isaac_physics", physics_step)
    sim_ctx.add_render_callback("pai_isaac_render", render_step)

    # Timeline already started above (before bind_articulation) when
    # start_paused == False. Nothing else to do here.

    # ---- Main loop ------------------------------------------------------
    try:
        while simulation_app.is_running():
            simulation_app.update()
            bridge.spin_once(timeout_sec=0.0)
    except KeyboardInterrupt:
        bridge.logger.info("Interrupted, shutting down pai_isaac runner.")
    finally:
        try:
            sim_ctx.stop()
        except Exception:  # noqa: BLE001 - best-effort teardown
            pass
        bridge.shutdown()
        simulation_app.close()

    return 0
