"""fleet_sim.launch.py adds the paper's arguments to the core simulation's.

The two files must agree on the arguments both of them read -- robot count,
name prefix, node id, the broken robot -- or the radio and agents for robot 2
end up in a namespace no robot is in. Both declare them; this checks the
defaults match, and that the core file no longer declares anything this one
owns.
"""

import importlib.util
import os

import pytest
from launch.actions import DeclareLaunchArgument

HERE = os.path.dirname(os.path.abspath(__file__))
FLEET_SIM = os.path.join(os.path.dirname(HERE), "launch", "fleet_sim.launch.py")

SHARED = {"robot_count", "robot_name_prefix", "broken_sampler_robot", "node_id"}


def _declared(path):
    spec = importlib.util.spec_from_file_location("launch_under_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return {
        e.name: e.default_value[0].text if e.default_value else None
        for e in module.generate_launch_description().entities
        if isinstance(e, DeclareLaunchArgument)
    }


def _core_sim_bringup():
    try:
        from ament_index_python.packages import get_package_share_directory

        share = get_package_share_directory("amiga_ros2_gazebo")
    except Exception:
        pytest.skip("amiga_ros2_gazebo is not installed")
    return os.path.join(share, "launch", "sim_bringup.launch.py")


def test_fleet_sim_declares_the_shared_arguments():
    assert SHARED <= set(_declared(FLEET_SIM))


def test_shared_defaults_match_the_core():
    ours = _declared(FLEET_SIM)
    core = _declared(_core_sim_bringup())
    for name in SHARED:
        assert ours[name] == core[name], name


def test_core_declares_none_of_the_paper_arguments():
    ours = set(_declared(FLEET_SIM)) - SHARED
    core = set(_declared(_core_sim_bringup()))
    assert not ours & core, sorted(ours & core)
