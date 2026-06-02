"""Isaac Sim runtime for the SO-ARM101 demo.

This package is installed as a pip dependency (``isaacsim``) in the ``isaac``
pixi environment and invoked via ``pai_isaac/scripts/run_isaac.py``. It
**must not** be imported from the default pixi environment — it depends on
Isaac Sim's Python modules (``isaacsim`` namespace, 5.x/6.x; ``omni.isaac.kit``
on 4.x) which are only available after ``pixi install -e isaac``.

Module layout:
    config.py    Dataclasses + YAML loader for ``config/isaac/runtime.yaml``.
    scene.py     Programmatic builder for the table/ground/light scene.
    robot.py     Articulation wrapper + topic_based_ros2_control I/O.
    cameras.py   Isaac ``Camera`` sensors with a ROS 2 image publisher.
    bridge.py    Single ``rclpy`` node that owns all pub/sub and a /clock pub.
    runner.py    Wires everything together against ``SimulationContext``.
"""
