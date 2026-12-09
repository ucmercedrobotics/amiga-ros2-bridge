# amiga_shedding_bringup

Launch files for a simulated task-shedding fleet.

`fleet_sim.launch.py` includes the core simulation
(`amiga_ros2_gazebo`'s `sim_bringup.launch.py`) unchanged and adds, per robot,
the LoRa bridge, the reliability node, the mission bridge and the coordinator,
plus the agents with `launch_agents:=true`. Every argument `sim_bringup` takes
can be given here too.

```bash
ros2 launch amiga_shedding_bringup fleet_sim.launch.py robot_count:=3
ros2 launch amiga_shedding_bringup fleet_sim.launch.py robot_count:=3 launch_agents:=true
```

`make fleet-sim` runs the first; `ROBOT_COUNT`, `AGENTS`, `VLM`, `COORDINATION`
and `LORA_SF` set its arguments.

Both files work out each robot's namespace and fleet id from `robot_count`,
`robot_name_prefix` and `node_id`, and both declare those arguments.
`test/test_fleet_sim_launch.py` checks that their defaults agree.
