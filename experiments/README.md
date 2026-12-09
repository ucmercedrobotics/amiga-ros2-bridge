# experiments

The scripts behind the task-shedding paper's numbers. None of them is a ROS
package. Run them from inside the container (`make bash`) after a full
`colcon build`.

| Path | What it is |
| --- | --- |
| `scenarios/registry.py` | The pre-registration: every scenario, its ground truth and how a trial is scored. |
| `scenarios/research_harness.py` | Single-robot scenarios against the real planner, arbiter and world state. |
| `scenarios/fleet_harness.py` | Fleet scenarios on an in-process fleet (`fleet_rig.py` in `amiga_ros2_coordinator/test/`). |
| `scenarios/analyze.py` | Scores a `results.jsonl` against the registry. |
| `scenarios/check_fleet_no_model.py` | Recomputes the fleet no-model column without running a fleet. |
| `scenarios/test_registry.py`, `scenarios/test_analyze.py` | Tests for the two files above; the baseline script runs them first. |
| `scenarios/test_agents_*.py`, `scenarios/demo_opportunistic_tree_feed.py` | Manual drivers for a live model. |
| `run_deterministic_baseline.sh` | The no-model baseline: both harnesses, deterministic and taxonomy arms. |
| `lora_characterize.py` | Range and loss measurements on a pair of real LoRa radios. |
| `demo_llm_auction_robot.sh` | The auction demo across two real robots. |
| `watch_agents.py` | Follows the agents' decisions in the logs; the demos run it. |

Results go to `runs/`, which is not committed.

```bash
experiments/run_deterministic_baseline.sh        # 5 trials per scenario
experiments/run_deterministic_baseline.sh 20     # 20
```
