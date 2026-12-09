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
import json
import os
import sys

PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PACKAGE_ROOT)

from amiga_ros2_agents.coordination import policy, taxonomy  # noqa: E402
from amiga_ros2_agents.coordination.taxonomy import FaultClass  # noqa: E402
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
