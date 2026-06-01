"""Isaac Sim runtime for the SO-ARM101 demo.

This package is consumed by scripts/run_isaac.py, which is in turn invoked
by Isaac Sim's python.sh inside the isaac-sim Docker container. It
**must not** be imported from a regular ROS 2 / pixi process — it depends on
Isaac Sim's bundled Python (isaacsim namespace, 5.x; omni.isaac.kit on 4.x) being available.

Module layout:
    config.py    Dataclasses + YAML loader for ``config/isaac/runtime.yaml``.
    scene.py     Programmatic builder for the table/ground/light scene.
    robot.py     Articulation wrapper + topic_based_ros2_control I/O.
    cameras.py   Isaac ``Camera`` sensors with a ROS 2 image publisher.
    bridge.py    Single ``rclpy`` node that owns all pub/sub and a /clock pub.
    runner.py    Wires everything together against ``SimulationContext``.
"""
