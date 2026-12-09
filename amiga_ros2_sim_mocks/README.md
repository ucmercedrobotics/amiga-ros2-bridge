# amiga_ros2_sim_mocks

Gazebo stand-ins for the two arm servers the behaviour tree calls at a tree:

| Executable | Stands in for | What it does |
| --- | --- | --- |
| `sim_segment_leaves_server` | `segment_leaves` (`SampleLeaf`) | Moves the simulated arm through a sampling motion and reports success, or fails for the goals in `fail_goals` the way the real segmenter does. |
| `sim_harvest_fruit_server` | `harvest_fruit` (`HarvestFruit`) | Moves the arm through a pick and reports fruit, except at the trees in `barren_trees`. |

`amiga_ros2_gazebo`'s `sim_arm.launch.py` starts both. They fail through the
behaviour tree's `mocks/failure_modes.hpp`, so a scenario can make them fail in
the same words as the real nodes. The tree's own `dummy_*` mocks, which move
nothing, stay in `amiga_ros2_behavior_tree`.
