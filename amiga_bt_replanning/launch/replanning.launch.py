"""Launch the replanning loop: llm_server, world state, arbiter, mission planner.

    ros2 launch amiga_bt_replanning replanning.launch.py

This is everything a single robot needs to repair its own plan when a
behaviour-tree node fails. The planner replans on every fault; it does not wait
for a triage verdict (use_fault_route is false), because nothing here runs
triage.

world_state starts first so the planner's /world_state window has frames in it by
the time the first BT failure arrives.
"""

from launch import LaunchDescription
from launch_ros.actions import Node

PACKAGE = "amiga_bt_replanning"

AGENTS = ["world_state", "arbiter", "mission_planner"]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            Node(
                package="amiga_llm_bridge",
                executable="llm_server",
                name="llm_server",
                output="screen",
            ),
            *(
                Node(package=PACKAGE, executable=agent, output="screen")
                for agent in AGENTS
            ),
        ]
    )
