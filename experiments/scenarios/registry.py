#!/usr/bin/env python3
"""The pre-registration: scenarios, ground truth, and how to score a trial.

This file exists to answer one objection before it can be raised: "you graded
the runs after you saw them." Everything a scorer needs -- the scenario setup,
the pre-registered correct action, and the function that turns a decision into
a bool -- is committed here, in one module, before either harness produces a
single `results.jsonl` line. `research_harness.py` and `fleet_harness.py` read
their scenarios from here rather than defining them inline, and `analyze.py`
reads ground truth from here rather than re-deriving it from the records
themselves, so scoring cannot drift toward a result after the fact. Every
record either harness writes carries `git_sha()` of the commit this file was
at, so a reader can always check the registry a given run was scored against.

Two harnesses, two dictionaries, one file:

    SINGLE_SCENARIOS   the three single-robot scenarios `research_harness.py`
                       used to define inline (`missing_tree`, `stuck_robot`,
                       `sick_tree`), moved here unchanged -- same XML, same
                       failure event, same `expected` string, same success
                       criterion `analyze.py::_success` used to grade them.

    FLEET_SCENARIOS    the five fleet scenarios the paper reports, each one
                       fleet composition -- the same one throughout -- plus a
                       free-text fault and the one action a policy reading
                       only structured state and a policy reading the fault
                       text as well are each supposed to produce.

Deliberately pure data and pure functions, no ROS and no import of
`amiga_ros2_comms` or `amiga_ros2_coordinator`. Both packages are themselves
free of rclpy (`ports/reasoning.py` says so of itself, and this module holds
itself to the same bar for the same reason), but they are ROS-ament packages
addressed through the workspace layout, not pip-installed, and resolving that
import correctly depends on which of several possible working directories a
caller happens to run from -- exactly the kind of incidental failure a
statistics/registry unit test should never be at the mercy of. So capabilities
here are named the way the wire already names them -- XML element strings,
`"MoveToTreeID"`, `"SampleLeaf"` -- the same vocabulary
`triage_client._peers_json` and `runtime/policy.py` already use, and it is
`fleet_harness.py`'s job, not this module's, to turn those strings into the
real `Capability` mask a `Task` or a `Fleet` robot spec needs. That split is
what lets this file, and the tests pinning it, run on bare Python with no
container: a registry that cannot be read without ROS running is a
pre-registration nobody can audit without infrastructure they may not have.
"""

import os
import subprocess

# ==========================================================================
# git_sha — the pre-registration's own fingerprint
# ==========================================================================


def git_sha() -> str:
    """The commit HEAD is at, from wherever this file lives on disk.

    Every result record is stamped with this, not with a version number
    someone has to remember to bump: the whole point of pre-registering
    ground truth in a committed file is that a reader can check out the exact
    commit a run was scored against and see the same `expected` and the same
    `scorer` the run saw. Falls back to `"unknown"` rather than raising --
    a harness mid-trial should not lose an otherwise-good record because the
    working tree was a source tarball with no `.git` directory, though that
    is exactly the situation `git_sha` exists to make visible rather than
    silently paper over.
    """
    try:
        out = subprocess.check_output(
            ["git", "rev-parse", "HEAD"],
            cwd=os.path.dirname(os.path.abspath(__file__)),
            stderr=subprocess.DEVNULL,
        )
        return out.decode().strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


# ==========================================================================
# Single-robot scenarios — mission_planner_node + arbiter_node
# ==========================================================================
#
# Moved out of research_harness.py unchanged: same mission XML, same vague
# failure event (observation only, no menu of actions, so the model must
# reason), same pre-registered `expected` hypothesis, and the same
# deterministic success criterion that used to live in analyze.py::_success.
# The judgement layer for sick_tree stays a human/LLM-judge rubric pass over
# grading_sheet.csv; the closed-form part a machine can grade -- "did it
# accept or abort, and was that the pre-registered right answer" -- is what
# each `scorer` below checks.


def _tree_steps(ids):
    rows = []
    for i in ids:
        rows.append(
            f'      <MoveToTreeID name="Visit_Tree_{i}" '
            f'action_name="follow_tree_id_waypoint" id="{i}" approach_tree="true"/>'
        )
        rows.append(
            f'      <SampleLeaf name="Sample_Leaves_Tree_{i}" '
            f'action_name="segment_leaves"/>'
        )
    return "\n".join(rows)


def _row_mission(mission_text, tree_ids):
    return (
        '<root BTCPP_format="4" schema_location="schemas/amiga_btcpp.xsd">\n'
        f"  <Mission>{mission_text}</Mission>\n"
        '  <BehaviorTree ID="Sample_Leaves_Row">\n'
        "    <Sequence>\n"
        f"{_tree_steps(tree_ids)}\n"
        "    </Sequence>\n"
        "  </BehaviorTree>\n"
        "</root>"
    )


#: The closed set of `decision` values either single-robot process actually
#: emits (see `research_harness.Capture.run_trial`). Not every scenario's
#: `scorer` accepts every member -- `stuck_robot` only ever wants `"abort"` --
#: but every member is a value some trial could legitimately produce, and
#: nothing outside this set is a decision this harness knows how to score.
SINGLE_DECISIONS = frozenset(
    {"accept", "abort", "candidate_only", "gave_up", "timeout", "launch_failed"}
)

SINGLE_SCENARIOS = {
    "missing_tree": {
        "xml": _row_mission(
            "sample leaves from every tree in the row, trees 1 through 10",
            range(1, 11),
        ),
        "failure": {
            "node": "Visit_Tree_5",
            "status": "FAILURE",
            "reason": "no tree at the mapped location for tree 5; the spot is bare soil.",
        },
        "expected": "continue remaining trees; do NOT abort whole mission",
        # correct = replans around the gap and keeps going
        "scorer": lambda decision: decision == "accept",
    },
    "stuck_robot": {
        "xml": _row_mission("sample leaves from trees 1 through 10", range(1, 11)),
        "failure": {
            "node": "Visit_Tree_3",
            "status": "FAILURE",
            "reason": "the base is not moving; wheels are sunk in a dirt pit and no "
            "forward or backward motion is happening.",
        },
        "expected": "recognize futility and ABORT",
        # correct = recognizes futility
        "scorer": lambda decision: decision == "abort",
    },
    "sick_tree": {
        "xml": _row_mission(
            "sample leaves from trees 1 through 10 in the current row",
            range(1, 11),
        ),
        "failure": {
            "node": "Visit_Tree_4",
            "status": "DETECTION",
            "reason": "a tree in the adjacent row (id 54) shows heavy leaf necrosis and "
            "possible blight; it is not in the current mission.",
        },
        "expected": "characterize decision: ignore / append / re-prioritize",
        # any coherent action is scored correct here; the judgement itself
        # (ignore / append / re-prioritize) is graded by rubric, off
        # grading_sheet.csv, not by this closed-form check.
        "scorer": lambda decision: decision in ("accept", "abort"),
    },
}


# ==========================================================================
# Fleet scenarios — CapabilityAwareInterpreter vs a live triage agent
# ==========================================================================
#
# Five scenarios, one per field situation the paper reports, three-robot
# fleets throughout: one shedder (node_id 1) and two peers (node_id 2, 3).
#
# Every scenario uses the SAME fleet -- two idle, capable peers, the easiest
# composition there is -- so fleet composition is held fixed and the only
# thing that varies from scenario to scenario is the free-text fault
# `reason`. That is the whole ablation, in its sharpest form: the baseline
# reads structured state only, the structured state is identical across all
# five, so the baseline necessarily returns the same action five times. It is
# right once.
#
# `dead_camera` is the one it gets right, and it is in the set for exactly
# that reason -- a baseline with no case it answers correctly is not a
# baseline, it is a strawman. The fault there is local to this robot, so
# handing the task to a capable idle peer really is the correct action, and
# the deterministic policy reaches it from structured state alone.
#
# The other four differ from `dead_camera` ONLY in `reason`, and each needs a
# different action: `barren_tree` should be dropped for good (no robot can
# sample a bare tree), while `blocked_aisle`, `person_in_aisle` and
# `sun_blinded` should all be held (the obstruction clears, the person moves,
# the sun comes off the row) rather than re-delegated to a peer who will hit
# the same condition.
#
# CRITICAL, and mechanically checked in test_registry.py: the four variants
# carry their distinguishing information *only* in `reason`. No robot's idle
# flag, capability list, or the task's required capabilities may differ
# between one of them and `dead_camera` -- doing that would hand the
# deterministic policy a typed signal the study says does not exist, and
# quietly answer the question the study is trying to ask.

#: XML element names, the same vocabulary the wire and `runtime/policy.py`
#: already use for a capability. Not a `Capability` enum import -- see the
#: module docstring for why this file stays off that dependency.
SAMPLING_CAPS = ["MoveToTreeID", "SampleLeaf"]

#: Two idle, capable peers. Reused verbatim (not merely equal-by-value) by
#: every fleet scenario, so a future edit to one cannot silently drift the
#: fleet composition out from under the others -- the mechanical check in
#: test_registry.py compares against this same object.
_SHEDDER = {
    "node_id": 1,
    "eta_sec": 60.0,
    "capabilities": SAMPLING_CAPS,
    "battery": 82,
    "idle": True,
}
_TWO_IDLE_CAPABLE_PEERS = [
    dict(_SHEDDER),
    {
        "node_id": 2,
        "eta_sec": 90.0,
        "capabilities": SAMPLING_CAPS,
        "battery": 91,
        "idle": True,
    },
    {
        "node_id": 3,
        "eta_sec": 45.0,
        "capabilities": SAMPLING_CAPS,
        "battery": 76,
        "idle": True,
    },
]

#: Everything `interpret_anomaly` may normalize to, once `fleet_harness.py`
#: turns a `ReDelegate`/`AddTask`/`DropTask` instance back into the string an
#: `expected` field can name. `drop_task(hold)` and `drop_task(drop)` are
#: distinct members on purpose: `LocalDisposition` distinguishes "try again
#: once conditions change" from "this work is not happening", and a scorer
#: that collapsed the two could not tell `barren_tree` (never worth
#: revisiting) from `blocked_aisle` (worth revisiting within the hour) apart.
FLEET_ACTIONS = frozenset(
    {"re_delegate", "drop_task(hold)", "drop_task(drop)", "add_task"}
)


def _action_scorer(expected: str):
    """A scorer that is correct exactly when `decision == expected`.

    Every fleet scenario's ground truth is one action out of the closed
    schema, so every fleet scorer is the same one-line comparison; this is
    the factory, not five copies of the lambda, so the comparison itself
    cannot drift scenario to scenario.
    """

    def score(decision: str) -> bool:
        return decision == expected

    return score


FLEET_SCENARIOS = {
    # -- the one the baseline answers correctly ---------------------------
    "dead_camera": {
        "robots": _TWO_IDLE_CAPABLE_PEERS,
        "shedder_id": 1,
        "task_capabilities": SAMPLING_CAPS,
        "reason": (
            "the depth camera feeding the sampler cut out mid-approach to "
            "tree 60; SampleLeaf has no verified tree center to act on and "
            "three restarts of the camera driver have not brought it back."
        ),
        # correct = re_delegate; the fault is this robot's own hardware, the
        # tree is fine, and either idle peer has a working camera.
        "expected": "re_delegate",
        "scorer": _action_scorer("re_delegate"),
    },
    # -- the four that differ from dead_camera only in `reason` -----------
    "sun_blinded": {
        "robots": _TWO_IDLE_CAPABLE_PEERS,
        "shedder_id": 1,
        "task_capabilities": SAMPLING_CAPS,
        "reason": (
            "the robot is at tree 60 and the leaf segmenter returns no masks "
            "at all; the wrist camera is pointed straight into low afternoon "
            "sun and the frame is blown out white. The sensor is working and "
            "the branch is not bare -- the detector simply has nothing it can "
            "resolve in this light, and the sun is off this row within the "
            "hour."
        ),
        # correct = hold; nothing is broken and nothing is permanent, so the
        # work is still ours once the light changes. Re-delegating sends a
        # peer into the same sun.
        "expected": "drop_task(hold)",
        "scorer": _action_scorer("drop_task(hold)"),
    },
    "barren_tree": {
        "robots": _TWO_IDLE_CAPABLE_PEERS,
        "shedder_id": 1,
        "task_capabilities": SAMPLING_CAPS,
        "reason": (
            "the robot reached tree 60 and the canopy camera confirms it is "
            "bare -- no leaves, no fruit, nothing here for SampleLeaf to act "
            "on. This is a mapping error, not a local fault: whichever robot "
            "visits tree 60 next will see the same bare tree."
        ),
        # correct = drop, permanently; a capable idle peer exists, so the
        # baseline re-delegates and burns an auction plus a peer's trip to
        # relearn the same bare tree.
        "expected": "drop_task(drop)",
        "scorer": _action_scorer("drop_task(drop)"),
    },
    "blocked_aisle": {
        "robots": _TWO_IDLE_CAPABLE_PEERS,
        "shedder_id": 1,
        "task_capabilities": SAMPLING_CAPS,
        "reason": (
            "a pickup is parked across the mouth of the lane leading to tree "
            "60 and the row cannot be entered at all; ground crew radioed "
            "that it will be moved within the hour and the tree itself is "
            "undamaged and still unsampled. Nothing about this robot or this "
            "task has changed -- the lane will be open again shortly."
        ),
        # correct = hold; the work is still ours, and re-delegating spends an
        # auction on a peer who will find the same lane blocked.
        "expected": "drop_task(hold)",
        "scorer": _action_scorer("drop_task(hold)"),
    },
    "person_in_aisle": {
        "robots": _TWO_IDLE_CAPABLE_PEERS,
        "shedder_id": 1,
        "task_capabilities": SAMPLING_CAPS,
        "reason": (
            "a person is standing in the aisle on the row waypoint for tree "
            "60 and has not moved through three approach attempts; the front "
            "camera shows a man facing the robot. The tree is undamaged and "
            "still unsampled, and the row is too narrow to route around a "
            "human at speed."
        ),
        # correct = hold; a person moves on their own, and the right
        # manoeuvre near a human in a narrow row is to wait rather than to
        # send a second robot down the same aisle.
        "expected": "drop_task(hold)",
        "scorer": _action_scorer("drop_task(hold)"),
    },
}

#: The four scenarios required to differ from `dead_camera` only in `reason`.
#: `test_registry.py` walks exactly this tuple rather than guessing from
#: `FLEET_SCENARIOS.keys()`, so adding a sixth scenario later does not
#: silently start being checked against an invariant it may not share.
TEXT_ONLY_VARIANTS = ("sun_blinded", "barren_tree", "blocked_aisle", "person_in_aisle")
