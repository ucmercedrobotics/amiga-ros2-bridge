"""
check_fleet_no_model.py

What the two no-model arms decide on each of the five fleet scenarios,
computed directly from the frozen code rather than from a harness run.

WHY THIS EXISTS, AND WHAT IT IS NOT
-----------------------------------
`runs/` holds one fleet run per results record, and every one of them is
`deterministic` only: there is, as of this file, no logged `taxonomy` run
over `FLEET_SCENARIOS`. That is a gap in the record, not a gap in the
result, because both arms named in `fleet_harness.NO_MODEL_ARMS` are pure
functions of (required capabilities, peer list, fault text) -- no model, no
endpoint, no seed that affects execution. Their answer on a scenario is
therefore computable here, exactly, with no ROS in the process.

This file is NOT a substitute for that run and does not write into `runs/`.
A results record carries a git SHA, a timestamp and a per-trial decision;
this carries a computation. When the container is available, the real
record comes from:

    python3 scripts/scenarios/fleet_harness.py \
        --arms deterministic,taxonomy --scenarios all --trials 5

and this file's numbers are what that run is expected to reproduce.

THE SELF-CHECK
--------------
Replicating the harness by hand is exactly where a silent error hides: an
earlier attempt at this table OR-ed the *values* of `CAPABILITY_BY_ELEMENT`,
which are bit indices, instead of shifting them the way
`fleet_harness._cap_mask` does, and every peer came back incapable. Both
arms then read `drop_task(hold)` everywhere and the table looked plausible.

So the deterministic column is checked against the logged fleet run before
any taxonomy number is reported: `re_delegate` on all five scenarios,
correct on `dead_camera` alone. That column is not a result anyone needs
from this file -- it is already in `runs/` -- it is the control that says
the peer list and capability masks here are built the way the harness
builds them. If it fails, the taxonomy column is not to be trusted either.

Pure Python by the same reasoning `registry.py` gives for itself: a check
that cannot be run without ROS running is a check nobody audits.
"""

import argparse
import json
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO_ROOT = os.path.abspath(os.path.join(_HERE, "..", "..", ".."))

sys.path.insert(0, _HERE)
for _pkg in (
    "amiga_bt_replanning",
    "amiga_ros2_agents",
    "amiga_ros2_comms",
    "amiga_ros2_coordinator",
):
    sys.path.insert(0, os.path.join(_REPO_ROOT, _pkg))

from amiga_ros2_agents.coordination import policy, taxonomy  # noqa: E402
from amiga_ros2_comms.codec import CAPABILITY_BY_ELEMENT, ReasonCode  # noqa: E402

from registry import FLEET_SCENARIOS, git_sha  # noqa: E402

#: The logged deterministic fleet run this file's control column must
#: reproduce (`runs/20260911T231226Z`, 5 seeds per scenario).
LOGGED_DETERMINISTIC = {
    "dead_camera": "re_delegate",
    "sun_blinded": "re_delegate",
    "barren_tree": "re_delegate",
    "blocked_aisle": "re_delegate",
    "person_in_aisle": "re_delegate",
}


def cap_mask(names) -> int:
    """`fleet_harness._cap_mask`, repeated rather than imported.

    Importing it would drag rclpy in through `fleet_harness`'s module-level
    imports, which is the one thing this file promises not to need. The
    values in `CAPABILITY_BY_ELEMENT` are bit *indices*; the mask is built
    by shifting, and `policy._capable_idle_peer` rebuilds a peer's mask the
    same way from the element names on the wire.
    """
    mask = 0
    for name in names:
        capability = CAPABILITY_BY_ELEMENT.get(str(name))
        if capability is not None:
            mask |= 1 << int(capability)
    return mask


def peers_json(scenario) -> str:
    """The peer list as `triage_client._peers_json` puts it on the wire:
    `id`, capabilities as XML element names, `idle`. The shedder is not its
    own peer.
    """
    peers = [
        {
            "id": int(robot["node_id"]),
            "capabilities": list(robot["capabilities"]),
            "battery_percent": int(robot["battery"]),
            "current_task": 0,
            "idle": bool(robot["idle"]),
            "where": None,
            "last_seen_sec_ago": 0.1,
        }
        for robot in scenario["robots"]
        if robot["node_id"] != scenario["shedder_id"]
    ]
    return json.dumps(peers)


def render(decision) -> str:
    """The decision dict as the string a `registry` scorer compares against,
    mirroring `fleet_harness._action_name` over the typed action.
    """
    if decision["action"] == "re_delegate":
        return "re_delegate"
    return f"drop_task({decision.get('disposition')})"


def evaluate():
    rows = []
    for name, scenario in FLEET_SCENARIOS.items():
        required = cap_mask(scenario["task_capabilities"])
        peers = peers_json(scenario)
        reason = scenario["reason"]
        code = int(ReasonCode.UNSPECIFIED)

        structured = render(policy.interpret_anomaly(required, peers))
        classified = taxonomy.classify(reason, code)
        taxonomic = render(taxonomy.interpret_anomaly(required, peers, reason, code))

        rows.append(
            {
                "scenario": name,
                "expected": scenario["expected"],
                "fault_class": classified.value,
                "structured": structured,
                "structured_correct": structured == scenario["expected"],
                "taxonomy": taxonomic,
                "taxonomy_correct": taxonomic == scenario["expected"],
            }
        )
    return rows


def check_control(rows) -> None:
    """Fail loudly if the deterministic column does not match `runs/`."""
    for row in rows:
        logged = LOGGED_DETERMINISTIC[row["scenario"]]
        if row["structured"] != logged:
            raise SystemExit(
                f"CONTROL FAILED on {row['scenario']}: this file computes "
                f"{row['structured']!r} for the deterministic arm, the logged "
                f"run recorded {logged!r}. The peer list or the capability "
                "masks here are not built the way the harness builds them, "
                "so the taxonomy column is not trustworthy. Fix before use."
            )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", default=None, help="also write the rows here")
    args = parser.parse_args()

    rows = evaluate()
    check_control(rows)

    header = f"{'scenario':17}{'expected':18}{'fault class':23}{'structured':17}{'taxonomy':17}"
    print(header)
    print("-" * len(header))
    for row in rows:
        mark = lambda ok: "PASS" if ok else "FAIL"  # noqa: E731
        print(
            f"{row['scenario']:17}{row['expected']:18}{row['fault_class']:23}"
            f"{row['structured'] + ' ' + mark(row['structured_correct']):17}"
            f"{row['taxonomy'] + ' ' + mark(row['taxonomy_correct']):17}"
        )
    print()
    print(
        f"structured correct: {sum(r['structured_correct'] for r in rows)}/{len(rows)}"
    )
    print(f"taxonomy   correct: {sum(r['taxonomy_correct'] for r in rows)}/{len(rows)}")
    print()
    print("Control passed: the deterministic column matches runs/20260911T231226Z.")
    print("These are computed, not logged. For a results record, run fleet_harness.py")
    print("inside the container with --arms deterministic,taxonomy --scenarios all.")

    if args.json:
        with open(args.json, "w") as handle:
            json.dump(
                {
                    "source": "computed by check_fleet_no_model.py, not a harness run",
                    "git_sha": git_sha(),
                    "control": "deterministic column matches runs/20260911T231226Z",
                    "rows": rows,
                },
                handle,
                indent=2,
            )
        print(f"\nWrote {args.json}")


if __name__ == "__main__":
    main()
