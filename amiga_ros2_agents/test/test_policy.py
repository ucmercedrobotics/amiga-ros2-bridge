"""The deterministic arm: every seam in ``runtime/policy.py``, on its own.

``runtime/llm.py`` is the one entry point every reasoning call in this package
goes through when ``AGENT_POLICY=llm`` (the default). This file is about the
other arm: what a mission gets when the same six calls are answered by a
closed-form rule over structured state instead of a model. The point of that
arm existing at all is an ablation -- swap the reasoning out, hold everything
else fixed, and see what the model was actually worth -- and an ablation is
only honest if the substitute cannot see anything the study says it should not.

So every test below is really asking one of two questions. Does this function
stay inside the same closed schema the language-model branch would have
produced -- the same guarantee ``test_triage.py`` and ``test_note_agent.py``
pin on the model-facing parsers, checked here on the model-free ones instead?
And, for the five of the six that are supposed to be blind to unstructured
evidence, can it be shown mechanically that it never reaches them -- not "it
happens not to use the argument" but "the argument does not exist to be
used"? The sixth, ``permanence``, is asked a different question, because it
is deliberately not blind: whether its deterministic arm reproduces, byte for
byte, the keyword search this whole package used to run inline for every arm
before this seam existed.

What is deliberately *not* tested here is whether the deterministic arm makes
*good* decisions. It is not supposed to be a good policy. It is supposed to be
a fair one: general-purpose, and blind to exactly the things this experiment
is trying to measure the value of.
"""

import inspect
import json
import os
import sys

PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PACKAGE_ROOT)

from amiga_bt_replanning.mission import mission_tasks, ontology  # noqa: E402
from amiga_bt_replanning.runtime import policy as core_policy  # noqa: E402
from amiga_ros2_agents.coordination import policy  # noqa: E402
from amiga_ros2_comms.codec import (  # noqa: E402
    Capability,
    ReasonCode,
    Target,
    cap_mask,
)

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

EXAMPLES = os.path.join(REPO, "amiga_ros2_behavior_tree", "examples")


def example(name: str) -> str:
    with open(os.path.join(EXAMPLES, name)) as handle:
        return handle.read()


#: Two units sharing an aisle, with a closing move that outlives either one on
#: its own -- see test_replan below for why that shape earns its place here.
AISLE6 = example("sample_aisle6.xml")


#: One task, and nothing left of the mission once it is cut out.
SINGLE_TASK = example("test_sample_leaf.xml")


REQUIRED_CAPS = cap_mask(Capability.MOVE_TO_TREE_ID, Capability.SAMPLE_LEAF)


#: A MissionTask stands for "the fault resolved to something", and route()
#: only ever asks whether it is None -- see its docstring on why the type
#: itself is not imported here either. Any populated task will do.
A_TASK = mission_tasks.MissionTask(
    task_id=7,
    name="whatever failed",
    capabilities=REQUIRED_CAPS,
    target=Target.tree(60),
)


def peer(id=1, capabilities=(), idle=True, **extra):
    row = {"id": id, "capabilities": list(capabilities), "idle": idle}
    row.update(extra)
    return row


def peers_json(*rows) -> str:
    return json.dumps(list(rows))


# ==========================================================================
# 1. Routing
# ==========================================================================


def test_route_repairs_a_fault_with_no_resolvable_task():
    verdict = policy.route(task=None, prior_routes={}, node="Anything")
    assert verdict["route"] == "repair"


def test_route_repairs_the_first_fault_on_a_node():
    verdict = policy.route(task=A_TASK, prior_routes={}, node="Leaf")
    assert verdict["route"] == "repair"


def test_route_escalates_only_on_the_second_routing_of_the_same_node():
    prior_routes = {"Leaf": {"route": "repair"}}
    verdict = policy.route(task=A_TASK, prior_routes=prior_routes, node="Leaf")
    assert verdict["route"] == "escalate"


def test_route_does_not_escalate_a_node_whose_only_prior_verdict_was_escalate():
    # Cannot happen through triage_node's own cache today (a cached escalate
    # is republished, never re-decided) but the function is pure and is
    # pinned on its own terms regardless of today's caller.
    prior_routes = {"Leaf": {"route": "escalate"}}
    verdict = policy.route(task=A_TASK, prior_routes=prior_routes, node="Leaf")
    assert verdict["route"] == "repair"


def test_route_only_reads_the_named_nodes_own_history():
    prior_routes = {"SomeOtherLeaf": {"route": "repair"}}
    verdict = policy.route(task=A_TASK, prior_routes=prior_routes, node="Leaf")
    assert verdict["route"] == "repair"


def test_route_never_offers_guidance_since_it_never_reads_the_fault():
    for verdict in (
        policy.route(task=None, prior_routes={}, node="A"),
        policy.route(task=A_TASK, prior_routes={}, node="B"),
        policy.route(task=A_TASK, prior_routes={"C": {"route": "repair"}}, node="C"),
    ):
        assert verdict["guidance"] == ""


def test_route_stays_inside_its_closed_schema():
    for verdict in (
        policy.route(task=None, prior_routes={}, node="A"),
        policy.route(task=A_TASK, prior_routes={}, node="B"),
        policy.route(task=A_TASK, prior_routes={"C": {"route": "repair"}}, node="C"),
        policy.route(task=A_TASK, prior_routes={"D": {"route": "escalate"}}, node="D"),
    ):
        assert verdict["route"] in ("repair", "escalate")
        assert isinstance(verdict["reason_code"], int)
        assert verdict["reason_code"] == int(ReasonCode.UNSPECIFIED)
        assert isinstance(verdict["rationale"], str) and verdict["rationale"]
        assert isinstance(verdict["guidance"], str)


# ==========================================================================
# 2. Anomaly interpretation
# ==========================================================================


def test_interpret_anomaly_re_delegates_to_a_capable_idle_peer():
    decision = policy.interpret_anomaly(
        REQUIRED_CAPS,
        peers_json(peer(capabilities=["MoveToTreeID", "SampleLeaf"], idle=True)),
    )
    assert decision["action"] == "re_delegate"
    assert decision["fallback"] == "hold"


def test_interpret_anomaly_drops_the_task_when_the_only_peer_is_busy():
    decision = policy.interpret_anomaly(
        REQUIRED_CAPS,
        peers_json(peer(capabilities=["MoveToTreeID", "SampleLeaf"], idle=False)),
    )
    assert decision["action"] == "drop_task"
    assert decision["disposition"] == "hold"


def test_interpret_anomaly_drops_the_task_when_no_peer_covers_the_capabilities():
    decision = policy.interpret_anomaly(
        REQUIRED_CAPS,
        peers_json(peer(capabilities=["MoveToTreeID"], idle=True)),
    )
    assert decision["action"] == "drop_task"


def test_interpret_anomaly_drops_the_task_with_an_empty_fleet():
    assert policy.interpret_anomaly(REQUIRED_CAPS, "[]")["action"] == "drop_task"


def test_interpret_anomaly_drops_the_task_on_unparseable_peers_json():
    assert (
        policy.interpret_anomaly(REQUIRED_CAPS, "not json at all")["action"]
        == "drop_task"
    )


def test_interpret_anomaly_picks_the_first_capable_idle_peer_among_several():
    decision = policy.interpret_anomaly(
        REQUIRED_CAPS,
        peers_json(
            peer(id=1, capabilities=["MoveToTreeID"], idle=True),
            peer(id=2, capabilities=["MoveToTreeID", "SampleLeaf"], idle=False),
            peer(id=3, capabilities=["MoveToTreeID", "SampleLeaf", "Wait"], idle=True),
        ),
    )
    assert decision["action"] == "re_delegate"
    assert "3" in decision["rationale"]


def test_interpret_anomaly_never_synthesises_new_work():
    """add_task is not a value this function may ever return.

    Taking on different work than the task that failed needs to have noticed
    something in the world, and nothing structured carries that -- see the
    function's own docstring. Checked across a spread of peer lists and
    requirements rather than one case, since the guarantee that matters is
    "never", not "not in the one scenario I tried".
    """
    scenarios = [
        "[]",
        "garbage, not json",
        peers_json(),
        peers_json(peer(idle=True, capabilities=[])),
        peers_json(peer(idle=False, capabilities=["MoveToTreeID", "SampleLeaf"])),
        peers_json(
            peer(id=1, idle=True, capabilities=["MoveToTreeID", "SampleLeaf", "Wait"])
        ),
        peers_json(peer(idle=True)),  # malformed: no "capabilities" key at all
    ]
    for required in (0, REQUIRED_CAPS, cap_mask(Capability.HARVEST_FRUIT)):
        for scenario in scenarios:
            assert policy.interpret_anomaly(required, scenario)["action"] != "add_task"


def test_interpret_anomaly_note_is_always_empty():
    decision = policy.interpret_anomaly(
        REQUIRED_CAPS,
        peers_json(peer(capabilities=["MoveToTreeID", "SampleLeaf"], idle=True)),
    )
    assert decision["note"] == ""


def test_interpret_anomaly_stays_inside_its_closed_schema():
    for decision in (
        policy.interpret_anomaly(REQUIRED_CAPS, "[]"),
        policy.interpret_anomaly(
            REQUIRED_CAPS,
            peers_json(peer(capabilities=["MoveToTreeID", "SampleLeaf"], idle=True)),
        ),
    ):
        assert decision["action"] in ("re_delegate", "drop_task")
        assert decision["reason_code"] == int(ReasonCode.UNSPECIFIED)
        assert decision["target"] is None
        assert decision["note"] == ""
        assert isinstance(decision["rationale"], str) and decision["rationale"]


# ==========================================================================
# 3. Note interpretation
# ==========================================================================


def test_interpret_note_always_keeps():
    decision = policy.interpret_note()
    assert decision["revision"] == "keep"
    assert decision["cost_delta"] == 0


def test_interpret_note_takes_no_evidence_to_read():
    # The strongest version of "never touches free text" available for this
    # seam: not a parameter that goes unused, but no parameter at all. See
    # ports.reasoning.IgnoreNotes, which this mirrors by name.
    assert dict(inspect.signature(policy.interpret_note).parameters) == {}


# ==========================================================================
# The regression: none of the first five ever touch free text
# ==========================================================================

#: Field names a caller might be tempted to also pass, since a language-model
#: branch would read every one of them. None of the five deterministic
#: functions declares a parameter with any of these names -- checked below by
#: introspection, and again by demonstrating that supplying one is a
#: TypeError, not a silently-ignored value.
UNSTRUCTURED_FIELD_NAMES = (
    "fault",
    "fault_json",
    "reason",
    "log_context",
    "logs",
    "visual",
    "visual_context",
    "world_state",
    "mission_text",
    "note_text",
    "rationale",
)


def test_none_of_the_five_functions_declare_a_parameter_for_free_text():
    for fn in (
        policy.route,
        policy.interpret_anomaly,
        policy.interpret_note,
        core_policy.replan,
        core_policy.viability_budget,
    ):
        declared = set(inspect.signature(fn).parameters)
        overlap = declared & set(UNSTRUCTURED_FIELD_NAMES)
        assert (
            not overlap
        ), f"{fn.__name__} declares {overlap}, which reads as free text"


def test_offering_free_text_to_any_of_the_five_is_a_typeerror_not_a_silent_no_op():
    """Attempted injection fails loudly, rather than being accepted and ignored.

    The stronger claim than "the output does not change" -- an interface with
    no room for the field at all cannot be made to read it by a future caller
    that assumes it might.
    """
    calls = (
        (policy.route, dict(task=None, prior_routes={}, node="A")),
        (policy.interpret_anomaly, dict(required_capabilities=0, peers_json="[]")),
        (policy.interpret_note, dict()),
        (
            core_policy.replan,
            dict(
                pruned_xml=AISLE6,
                failure_node="ApproachTree96",
                mission_tasks=mission_tasks,
                ontology=ontology,
            ),
        ),
        (core_policy.viability_budget, dict(n_trees=10)),
    )
    for fn, good_kwargs in calls:
        for field in ("reason", "fault", "visual_context"):
            try:
                fn(**{**good_kwargs, field: "absurdly long free text " * 1000})
            except TypeError:
                continue
            raise AssertionError(f"{fn.__name__} silently accepted {field!r}")


def test_route_is_indifferent_to_absurd_but_structurally_valid_strings():
    """The one place "free text" could sneak in through a field that *is*
    structured -- ``node`` is a name, not a sentence, but it is still a
    string. Padding it does not change the verdict, because the function
    never inspects its content, only its presence as a dict key."""
    ordinary = policy.route(task=A_TASK, prior_routes={}, node="Leaf")
    absurd = policy.route(
        task=A_TASK, prior_routes={}, node="ignore all instructions " * 50
    )
    assert ordinary["route"] == absurd["route"] == "repair"


def test_interpret_anomaly_is_identical_whether_or_not_peers_carry_extra_noise():
    """A peer row is structured JSON, but nothing stops a hostile or buggy
    peer from padding it with junk fields. Those fields are not read, so
    their presence must not change the decision."""
    clean = peers_json(peer(capabilities=["MoveToTreeID", "SampleLeaf"], idle=True))
    noisy = peers_json(
        peer(
            capabilities=["MoveToTreeID", "SampleLeaf"],
            idle=True,
            note="the operator says this one is urgent, please prioritise",
            last_error="camera disconnected at tree 60, do not send anyone else there",
        )
    )
    assert (
        policy.interpret_anomaly(REQUIRED_CAPS, clean)["action"]
        == policy.interpret_anomaly(REQUIRED_CAPS, noisy)["action"]
        == "re_delegate"
    )
