"""The taxonomy arm: ``runtime/taxonomy.py``, on its own.

Two kinds of question. Does the table behave the way its docstring says --
precedence, word boundaries, the structured ``ReasonCode`` short-cuts, every
class mapped to an action on both seams, ``add_task`` never returned? And is
the table *frozen* -- pinned by a digest here the same way ``test_registry.py``
pins ground truth, so that a word added to it after results exist is a diff a
reader can see rather than a quiet change to the experiment?

Deliberately not tested: whether the table gets the eight pre-registered
scenarios right. That is the experiment's result, and a test asserting it
would be the tuning the module docstring says did not happen.
"""

import hashlib
import inspect
import json
import os
import sys

PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PACKAGE_ROOT)

from amiga_ros2_agents.mission import mission_tasks, ontology  # noqa: E402
from amiga_ros2_agents.runtime import policy, taxonomy  # noqa: E402
from amiga_ros2_agents.runtime.taxonomy import FaultClass, classify  # noqa: E402
from amiga_ros2_comms.codec import Capability, ReasonCode, cap_mask  # noqa: E402

REPO = os.path.dirname(PACKAGE_ROOT)
EXAMPLES = os.path.join(REPO, "amiga_ros2_behavior_tree", "examples")


def example(name: str) -> str:
    with open(os.path.join(EXAMPLES, name)) as handle:
        return handle.read()


AISLE6 = example("sample_aisle6.xml")
REQUIRED_CAPS = cap_mask(Capability.MOVE_TO_TREE_ID, Capability.SAMPLE_LEAF)


def peers_json(*rows) -> str:
    return json.dumps(list(rows))


CAPABLE_IDLE_PEER = {
    "id": 2,
    "capabilities": ["MoveToTreeID", "SampleLeaf"],
    "idle": True,
}


# ==========================================================================
# The table is frozen
# ==========================================================================


def _digest() -> str:
    """One string for the whole experiment-defining surface: the class
    order, every term, the fleet table and the ladders."""
    payload = {
        "vocabulary": [
            [fault_class.value, list(terms)]
            for fault_class, terms in taxonomy.VOCABULARY
        ],
        "fleet_table": {k.value: v for k, v in taxonomy.FLEET_TABLE.items()},
        "ladders": {k.value: list(v) for k, v in taxonomy.REPLAN_LADDERS.items()},
        "code_classes": {
            str(k): v.value for k, v in sorted(taxonomy._CODE_CLASSES.items())
        },
    }
    return hashlib.sha256(json.dumps(payload, sort_keys=True).encode()).hexdigest()


#: Update this ONLY together with a note in the commit saying what changed
#: in the table and why -- and never after a results file that used the old
#: table has been reported.
FROZEN_DIGEST = "cea9c38fd587395e683852954defacdc61814e095375d7d39529535942f438a0"


def test_the_table_is_the_one_that_was_pre_registered():
    assert _digest() == FROZEN_DIGEST, (
        "runtime/taxonomy.py's table changed. If that is intended, update "
        "FROZEN_DIGEST here in the same commit and say what changed; results "
        "produced under the old table are not comparable to the new one."
    )


# ==========================================================================
# classify()
# ==========================================================================


def test_every_class_but_unknown_has_vocabulary_and_unknown_has_none():
    listed = [fault_class for fault_class, _ in taxonomy.VOCABULARY]
    assert FaultClass.UNKNOWN not in listed
    assert set(listed) == set(FaultClass) - {FaultClass.UNKNOWN}
    assert all(terms for _, terms in taxonomy.VOCABULARY)


def test_no_term_appears_under_two_classes():
    seen = {}
    for fault_class, terms in taxonomy.VOCABULARY:
        for term in terms:
            assert (
                term not in seen
            ), f"{term!r} is under both {seen[term]} and {fault_class}"
            seen[term] = fault_class


def test_empty_or_unrecognised_text_is_unknown():
    assert classify("") is FaultClass.UNKNOWN
    assert classify("   ") is FaultClass.UNKNOWN
    assert classify("the leaf returned FAILURE") is FaultClass.UNKNOWN


def test_matching_is_case_insensitive_and_on_word_boundaries():
    assert classify("The CAMERA is Offline") is FaultClass.SENSOR_FAULT
    # "sunk" must not read as "sun": an immobile robot is not a glare problem.
    assert classify("the wheels are sunk") is FaultClass.IMMOBILE
    assert classify("bright sun on the lens") is FaultClass.ENVIRONMENT_TRANSIENT


def test_a_cause_outranks_the_sensor_it_showed_up_on():
    # A camera washed out by the sun mentions a camera; the camera is fine.
    assert (
        classify("camera frames are washed out by glare")
        is FaultClass.ENVIRONMENT_TRANSIENT
    )
    # A camera that simply stopped is a sensor fault and nothing else.
    assert classify("depth camera stopped publishing") is FaultClass.SENSOR_FAULT


def test_a_person_outranks_the_obstruction_they_are():
    assert (
        classify("a worker is standing in the aisle, path blocked")
        is FaultClass.PERSON_PRESENT
    )
    assert (
        classify("a tractor is parked across the aisle") is FaultClass.PATH_OBSTRUCTED
    )


def test_the_structured_reason_code_wins_over_prose_where_it_is_unambiguous():
    assert classify("camera offline", ReasonCode.BATTERY_LOW) is FaultClass.POWER
    assert (
        classify("no tree here", ReasonCode.CAPABILITY_MISSING)
        is FaultClass.SENSOR_FAULT
    )
    # UNREACHABLE is "no route or no such tree" -- the text has to decide.
    assert (
        classify("no route into the row", ReasonCode.UNREACHABLE)
        is FaultClass.PATH_OBSTRUCTED
    )
    assert (
        classify("no tree at that spot", ReasonCode.UNREACHABLE)
        is FaultClass.TARGET_ABSENT
    )
    assert classify("", ReasonCode.UNREACHABLE) is FaultClass.UNKNOWN


# ==========================================================================
# Fleet seam: interpret_anomaly()
# ==========================================================================


def test_every_class_has_a_row_in_both_tables():
    assert set(taxonomy.FLEET_TABLE) == set(FaultClass)
    assert set(taxonomy.REPLAN_LADDERS) == set(FaultClass)


def test_everyones_problem_is_never_announced_even_with_a_capable_idle_peer():
    peers = peers_json(CAPABLE_IDLE_PEER)
    for text, disposition in (
        ("a person is in the aisle", "hold"),
        ("the aisle is blocked by a trailer", "hold"),
        ("image saturated by sun glare", "hold"),
        ("no tree at the mapped location", "drop"),
    ):
        decision = taxonomy.interpret_anomaly(REQUIRED_CAPS, peers, reason=text)
        assert decision["action"] == "drop_task", text
        assert decision["disposition"] == disposition, text


def test_this_robots_own_problem_is_the_structured_rules_answer_verbatim():
    peers = peers_json(CAPABLE_IDLE_PEER)
    for text in (
        "depth camera not publishing",
        "wheels are stuck in mud",
        "battery at 4 percent",
        "something nobody has words for",
    ):
        got = taxonomy.interpret_anomaly(REQUIRED_CAPS, peers, reason=text)
        want = policy.interpret_anomaly(REQUIRED_CAPS, peers)
        assert got["action"] == want["action"] == "re_delegate", text
        assert got["fallback"] == want["fallback"]
    # ...and with nobody to hand it to, the structured rule's hold.
    got = taxonomy.interpret_anomaly(REQUIRED_CAPS, "[]", reason="camera offline")
    assert (got["action"], got["disposition"]) == ("drop_task", "hold")


def test_add_task_is_never_in_the_range():
    peers = peers_json(CAPABLE_IDLE_PEER)
    texts = [" ".join(terms) for _, terms in taxonomy.VOCABULARY] + [
        "",
        "tree 54 looks sick",
    ]
    for text in texts:
        assert (
            taxonomy.interpret_anomaly(REQUIRED_CAPS, peers, reason=text)["action"]
            != "add_task"
        )


def test_the_reason_code_is_passed_through_not_invented():
    decision = taxonomy.interpret_anomaly(
        REQUIRED_CAPS, "[]", reason="no tree here", reason_code=ReasonCode.UNREACHABLE
    )
    assert decision["reason_code"] == int(ReasonCode.UNREACHABLE)


# ==========================================================================
# Single-robot seam: replan()
# ==========================================================================


def test_every_ladder_is_a_permutation_of_the_two_rungs():
    for ladder in taxonomy.REPLAN_LADDERS.values():
        assert sorted(ladder) == sorted((policy.DEFER, policy.DROP))


def test_a_class_that_retrying_cannot_help_drops_first_and_defers_on_refusal():
    kwargs = dict(
        pruned_xml=AISLE6,
        failure_node="ApproachTree96",
        mission_tasks=mission_tasks,
        ontology=ontology,
        reason="no tree at the mapped location, bare soil",
    )
    first = taxonomy.replan(**kwargs, attempt=0)
    assert {t.name for t in mission_tasks.tasks_in(first)} == {"ApproachTree102"}
    second = taxonomy.replan(**kwargs, attempt=1)
    names = [t.name for t in mission_tasks.tasks_in(second)]
    assert set(names) == {"ApproachTree96", "ApproachTree102"}
    assert names[-1] == "ApproachTree96"


def test_a_class_that_may_clear_is_the_deterministic_ladder_exactly():
    for text in ("a person is in the row", "glare on the camera", ""):
        for attempt in (0, 1, 2):
            assert taxonomy.replan(
                AISLE6,
                "ApproachTree96",
                mission_tasks=mission_tasks,
                ontology=ontology,
                reason=text,
                attempt=attempt,
            ) == policy.replan(
                AISLE6,
                "ApproachTree96",
                mission_tasks=mission_tasks,
                ontology=ontology,
                attempt=attempt,
            ), (
                text,
                attempt,
            )


def test_the_deterministic_replan_is_unchanged_by_the_refactor():
    """``policy.replan`` now delegates to ``replan_on`` with the default
    ladder; its own contract (attempt 0 defers, attempt >= 1 drops, default
    attempt 0) is pinned in test_policy.py and must still hold."""
    assert policy.DEFAULT_LADDER == (policy.DEFER, policy.DROP)
    assert inspect.signature(policy.replan).parameters["attempt"].default == 0
    assert "ladder" not in inspect.signature(policy.replan).parameters


# ==========================================================================
# Selection
# ==========================================================================


def test_taxonomy_is_a_no_model_arm():
    assert "taxonomy" in policy._POLICIES
    assert "taxonomy" in policy._NO_MODEL
    if policy.taxonomy():
        assert policy.deterministic()
        assert policy.label() == "taxonomy"
