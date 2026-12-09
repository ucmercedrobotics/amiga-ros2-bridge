# amiga_bt_replanning

Repairs a running behaviour-tree mission when one of its nodes fails. Three
nodes talk over ROS topics and services: the mission planner proposes an edit,
the arbiter checks it and is the only node that publishes `/mission/xml`, and
world state collects the telemetry the planner reads. All model calls go
through `llm_server` ([`amiga_llm`](../amiga_llm)).

## Layout

Three directories. Each one may import from the directories above it in this
table and never from the ones below it.

| Directory | What lives there |
| --- | --- |
| `runtime/` | How a node is wired: model client, prompts, status, spin, and the no-model policy arms. |
| `mission/` | The plan document: its schema, vocabulary, ontology, orchard and the tasks inside it. |
| `replanning/` | The planner, arbiter and world state nodes. |

One exception: `mission/vocabulary.py` is pure data and imports nothing from
this package, so any directory may import it. `mission/` holds no rclpy, so it
unit-tests without ROS. `test/test_layering.py` enforces these rules.

| File | What it is |
| --- | --- |
| `runtime/llm.py` | Client for `llm_server`. `complete(system, user, ...)`; `MODEL` names the model that answered. |
| `runtime/prompts.py` | Jinja2 templates. `render("<agent>/<file>.j2", **vars)`; `renderer_for(package)` for another package's templates. |
| `runtime/status.py` | `StatusPublisher`: each node's status snapshot on `/agents/<name>/status`. |
| `runtime/spin.py` | `run()`: the init/spin/shutdown each node's `main()` uses. |
| `runtime/policy.py` | `AGENT_POLICY` selection and the no-model replan, viability and permanence rules. |
| `runtime/taxonomy.py` | The fault taxonomy, `classify`, and the per-class replan ladders. |
| `mission/vocabulary.py` | `Capability`, `Target`, `ReasonCode`, task id and priority ranges. |
| `mission/xsd.py` | Loads the BT.CPP mission schema from `amiga_ros2_behavior_tree`. |
| `mission/mission_tasks.py` | Turns plan XML into task records and back. |
| `replanning/mission_planner_node.py` | **Mission planner**: makes a minimal edit to the XML plan when a node fails. |
| `replanning/arbiter_node.py` | **Arbiter**: checks candidate edits; the only publisher of `/mission/xml`. |
| `replanning/world_state_node.py` | **World state**: collects action feedback into `/world_state`. |

## The loop

```
                       /mission/xml
   tcp_demux_node ──────────────────▶ bt_runner
                            ▲             │
                            │             ▼ (BT node fails)
                        arbiter      /bt/status_change
                            ▲             │
                            │             ▼
   /mission/rejection ──────┴── /mission/candidate_xml ◀── mission_planner
   /mission/abort                                              ▲
                        world_state ──── /world_state (1 Hz) ──┘
```

`bt_runner` publishes `/bt/status_change` (see `FaultReporter` in
`amiga_ros2_behavior_tree`). The planner reads the fault, the `/rosout` lines
around it and its `/world_state` window, and proposes a candidate plan. The
arbiter accepts it (publishes it on `/mission/xml`), rejects it (the planner
retries with the reason), or aborts (the planner stops replanning for the rest
of the mission).

With `use_fault_route:=true` the planner first waits up to `ROUTE_TIMEOUT_SEC`
for a routing verdict on `/mission/fault_route` and opens a session only for
`repair`. Something else must publish that verdict: the task-shedding triage
agent does. The parameter is off by default, because without such an agent
every fault would wait out the timeout.

### Verification

Every candidate passes the same checks before it reaches the tree: well-formed
XML, validity against the mission schema, the ontology's preconditions (for
example, sampling a leaf requires that the plan has already moved the robot to
that tree), and the viability budget. The viability check is the only one
that can abort a mission: it bounds how many of the mission's objectives an
edit may drop. `arbiter_node.py:_evaluate` runs them; its module docstring
gives the order.

## ROS interfaces

| Node | Subscribes | Publishes | Services |
| --- | --- | --- | --- |
| `mission_planner` | `/mission/xml`, `/rosout`, `/bt/status_change`, `/mission/fault_route`, `/mission/rejection`, `/mission/abort`, `/world_state`, `/mission/replan_request` | `/mission/candidate_xml`, `/mission/planner_status` | — |
| `arbiter` | `/mission/candidate_xml`, `/mission/xml`, `/bt/status_change` | `/mission/xml`, `/mission/rejection`, `/mission/abort`, `/mission/viability_budget` | `/mission/verify_replan` (`amiga_interfaces/srv/VerifyReplan`) |
| `world_state` | action feedback/status topics, `/mission_status` | `/world_state` (1 Hz JSON) | — |

Every node also publishes `/agents/<node_name>/status` as JSON, `TRANSIENT_LOCAL`
depth 1, so a late subscriber still gets the startup snapshot.

`world_state` tracks the arm's `/segment_leaves` action only when
`kortex_interfaces` is installed (arm.repos).

## Launching

Inside the container (`make bash`), from `/amiga-ros2-bridge`:

```bash
colcon build --packages-up-to amiga_bt_replanning
source install/setup.bash

export AGENT_MODEL=hosted_vllm/openai/gpt-oss-20b   # must match `vllm serve <model>`
export AGENT_API_BASE=http://localhost:8000/v1      # "" for a cloud provider

ros2 launch amiga_bt_replanning replanning.launch.py   # llm_server + planner + arbiter + world state
ros2 run amiga_bt_replanning arbiter                   # one node
```

Do not build with `--symlink-install`: setuptools `develop` mode ignores the
`[build_scripts]` shebang in `setup.cfg` and hardcodes system Python, and the
nodes then fail on import outside `/.venv`.

`AGENT_PROMPT_DIR` (one directory, or several separated by `:`) overrides the
installed templates; `AMIGA_XSD_PATH` overrides the schema. See the top of
`prompts.py` and `xsd.py`.

## Example run

With the loop up, in a second shell:

```bash
source install/setup.bash
ros2 topic echo /mission/candidate_xml &
ros2 topic echo /mission/rejection &

ros2 topic pub --once /mission/xml std_msgs/msg/String \
  "{data: '$(cat amiga_ros2_behavior_tree/examples/sample_leafs.xml)'}"

ros2 topic pub --once /bt/status_change std_msgs/msg/String \
  "{data: '{\"node\":\"Visit_Tree_60\",\"reason\":\"navigation failed\",\"timestamp_ms\":0}'}"
```

The arbiter logs the mission's objective trees and its viability budget, the
planner publishes a candidate, and the arbiter accepts or rejects it.
