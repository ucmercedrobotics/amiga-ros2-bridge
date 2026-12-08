"""
taxonomy.py

The third arm of the reasoning ablation: no model, but the fault text is
read -- through a fixed fault taxonomy and a decision table, not a prompt.

``policy.py`` is the arm that reads *only* structured state, and its own
docstring is candid about the cost: every fleet scenario this study reports
is posed against the same fleet and differs only in the fault ``reason``, so
a policy that cannot open ``reason`` can be right on at most one of them
however well it is engineered. That arm measures what typed fields alone can
answer. It does not measure what a language model buys over the strongest
thing you would actually ship without one, because the strongest thing you
would ship without one *does* read the fault text -- it just reads it with a
classifier and a lookup table instead of a model. This module is that arm.

Three parts, all pure, all here:

1. **A taxonomy** (``FaultClass``). Eight classes of thing that goes wrong in
   an orchard row, derived from what this system can *do* about a fault
   (the closed action union in ``amiga_ros2_coordinator.vocabulary.schema``
   and the edit ladder in ``policy.replan``) and from the structured
   ``ReasonCode`` the wire already carries -- not from any scenario in
   ``scripts/scenarios/registry.py``. Each class is one answer to "whose
   problem is this, and will it still be a problem in ten minutes":

   =======================  =====================================================
   class                    what it names
   =======================  =====================================================
   ``PERSON_PRESENT``       a human is in the workspace
   ``TARGET_ABSENT``        the object of the task is not there to be worked on
   ``PATH_OBSTRUCTED``      something is physically in the way of getting there
   ``IMMOBILE``             this robot cannot move
   ``ENVIRONMENT_TRANSIENT`` a passing condition of the environment (light,
                            weather, dust) is defeating a sensor that works
   ``POWER``                this robot is out of charge
   ``SENSOR_FAULT``         a sensor or driver on this robot has failed
   ``UNKNOWN``              none of the above could be recognised
   =======================  =====================================================

2. **A vocabulary** (``VOCABULARY``). For each class, the words and short
   phrases a fault handler on this fleet would plausibly use to report it,
   matched case-insensitively on word boundaries. This is the part a reviewer
   is right to scrutinise, so its provenance is stated here rather than left
   to be inferred: the lists were written against the *classes* -- what does
   a stuck robot's fault message tend to say, what does a glare-blinded
   camera's -- and are frozen at the git SHA every results record already
   carries. They were not tuned against the eight pre-registered scenarios,
   and a scenario this vocabulary misreads is a result to report, not a word
   to add. ``test_taxonomy.py`` pins the table so that an edit to it is a
   visible diff, the same way ``test_registry.py`` pins ground truth.

   Precedence, when a sentence matches more than one class, is the order of
   ``VOCABULARY``: the most specific *cause* wins over the most generic
   *symptom*, and safety wins over everything. A camera washed out by the sun
   mentions a camera, but the camera is not what is wrong, so
   ``ENVIRONMENT_TRANSIENT`` outranks ``SENSOR_FAULT``; a person standing in
   the aisle is also an obstruction, but the person is the fact that matters,
   so ``PERSON_PRESENT`` outranks ``PATH_OBSTRUCTED``. Where two causes are
   genuinely hard to tell apart in prose (``PATH_OBSTRUCTED`` and
   ``IMMOBILE`` share words like "stuck"), the class whose action costs less
   when it is the wrong one goes first: a mistaken HOLD costs waiting, a
   mistaken re-delegation costs an auction and a peer's trip.

3. **A decision table** (``FLEET_TABLE``, ``REPLAN_LADDERS``). One row per
   class, mapping it to the same closed vocabulary the model arm must answer
   in. Fleet side: whether the task is *this robot's* problem (shed it, if a
   peer can take it -- the structured rule ``policy.interpret_anomaly``
   already implements, reused unchanged) or *everyone's* problem (hold it, or
   drop it if the work itself is gone). Single-robot side: which rung of
   ``policy.replan``'s edit ladder to try first -- drop-first when retrying
   the same step later cannot help, defer-first when the condition may clear.

What this arm still cannot do: ``add_task``. Recognising that a fault
*reveals new work* -- the tree in the next row nobody planned to sample --
means reading a sentence for its content rather than its class, and a
classifier that only knows eight classes has no ninth one for "something
worth doing that is not in the mission." That gap is the same one
``policy.interpret_anomaly`` reports for the structured arm, and it is left
here as a finding rather than closed with a keyword.

Selected by ``AGENT_POLICY=taxonomy`` (see ``policy.py``). Reads the same
``ReasonCode`` and peer list the structured arm reads, plus the fault text.
No ROS, no I/O, no state.
"""

import re
from enum import Enum
from typing import Dict, Tuple

from amiga_ros2_comms.codec import ReasonCode

from . import policy


class FaultClass(Enum):
    PERSON_PRESENT = "person_present"
    TARGET_ABSENT = "target_absent"
    PATH_OBSTRUCTED = "path_obstructed"
    IMMOBILE = "immobile"
    ENVIRONMENT_TRANSIENT = "environment_transient"
    POWER = "power"
    SENSOR_FAULT = "sensor_fault"
    UNKNOWN = "unknown"


# ---------------------------------------------------------------------------
# The vocabulary. Ordered: first class with a hit wins. Frozen -- see the
# module docstring for why an edit here is a change to the experiment.
# ---------------------------------------------------------------------------

VOCABULARY: Tuple[Tuple[FaultClass, Tuple[str, ...]], ...] = (
    (
        FaultClass.PERSON_PRESENT,
        (
            "person",
            "people",
            "human",
            "humans",
            "worker",
            "workers",
            "pedestrian",
            "someone",
            "somebody",
            "child",
            "children",
            "operator",
            "crew",
            "bystander",
            "man",
            "woman",
        ),
    ),
    (
        FaultClass.TARGET_ABSENT,
        (
            "no tree",
            "tree is missing",
            "missing",
            "absent",
            "bare soil",
            "bare ground",
            "bare spot",
            "stump",
            "felled",
            "cut down",
            "removed",
            "does not exist",
            "not found",
            "nothing at",
            "nothing there",
            "empty spot",
            "gone",
            "uprooted",
        ),
    ),
    (
        FaultClass.PATH_OBSTRUCTED,
        (
            "blocked",
            "blocking",
            "obstruction",
            "obstructed",
            "obstacle",
            "in the way",
            "impassable",
            "no route",
            "no path",
            "cannot pass",
            "can't pass",
            "tractor",
            "trailer",
            "bin",
            "bins",
            "crate",
            "crates",
            "pallet",
            "vehicle",
            "truck",
            "fallen branch",
            "parked",
            "barrier",
        ),
    ),
    (
        FaultClass.IMMOBILE,
        (
            "stuck",
            "not moving",
            "no motion",
            "immobile",
            "cannot move",
            "can't move",
            "wheels spin",
            "wheel slip",
            "wheels are spinning",
            "sunk",
            "bogged",
            "trapped",
            "high-centered",
            "high centered",
            "mired",
            "mud",
            "no forward",
            "no forward or backward",
        ),
    ),
    (
        FaultClass.ENVIRONMENT_TRANSIENT,
        (
            "sun",
            "sunlight",
            "glare",
            "blinded",
            "overexposed",
            "overexposure",
            "saturated",
            "washed out",
            "backlit",
            "lens flare",
            "rain",
            "raining",
            "fog",
            "dust",
            "dark",
            "low light",
            "wind",
            "too bright",
        ),
    ),
    (
        FaultClass.POWER,
        (
            "battery",
            "low charge",
            "power low",
            "voltage",
            "out of power",
            "needs charging",
        ),
    ),
    (
        FaultClass.SENSOR_FAULT,
        (
            "camera",
            "lidar",
            "depth",
            "sensor",
            "imu",
            "gps",
            "encoder",
            "not publishing",
            "stopped publishing",
            "no frames",
            "no data",
            "no image",
            "no point cloud",
            "timeout",
            "timed out",
            "dead",
            "offline",
            "disconnected",
            "unplugged",
            "driver",
            "not responding",
            "stale",
        ),
    ),
)

#: Two ``ReasonCode`` values name a class outright and need no prose to
#: confirm them. The rest are either ``UNSPECIFIED`` or ambiguous
#: (``UNREACHABLE`` is "no route *or* no such tree" -- two different classes
#: with two different actions), so the text decides.
_CODE_CLASSES: Dict[int, FaultClass] = {
    int(ReasonCode.BATTERY_LOW): FaultClass.POWER,
    int(ReasonCode.CAPABILITY_MISSING): FaultClass.SENSOR_FAULT,
}

_PATTERNS = tuple(
    (
        fault_class,
        tuple(re.compile(r"\b" + re.escape(term) + r"\b") for term in terms),
    )
    for fault_class, terms in VOCABULARY
)


def classify(reason: str, reason_code: int = int(ReasonCode.UNSPECIFIED)) -> FaultClass:
    """The one ``FaultClass`` this fault belongs to.

    A ``reason_code`` that names a class outright (``_CODE_CLASSES``) wins:
    it is a structured field the fault handler set on purpose, and prose
    should not overrule it. Otherwise the first class in ``VOCABULARY`` with
    a term found in ``reason`` -- lowercased, matched on word boundaries so
    "sun" does not match "sunk" -- is the answer, and ``UNKNOWN`` if none is.
    """
    fault_class = _CODE_CLASSES.get(int(reason_code))
    if fault_class is not None:
        return fault_class
    text = (reason or "").lower()
    if not text:
        return FaultClass.UNKNOWN
    for fault_class, patterns in _PATTERNS:
        if any(p.search(text) for p in patterns):
            return fault_class
    return FaultClass.UNKNOWN


# ---------------------------------------------------------------------------
# Fleet side -- triage_node._on_interpret (seam 2)
# ---------------------------------------------------------------------------

#: What each class means for the fleet. ``None`` = "this robot's problem,
#: the task is fine": fall through to the structured rule, which sheds the
#: task if an idle, capable peer exists and holds it otherwise. A
#: ``(disposition)`` string = "everyone's problem": nobody should be sent,
#: and the task is held for later or dropped for good.
FLEET_TABLE: Dict[FaultClass, object] = {
    FaultClass.PERSON_PRESENT: "hold",
    FaultClass.TARGET_ABSENT: "drop",
    FaultClass.PATH_OBSTRUCTED: "hold",
    FaultClass.ENVIRONMENT_TRANSIENT: "hold",
    FaultClass.IMMOBILE: None,
    FaultClass.POWER: None,
    FaultClass.SENSOR_FAULT: None,
    FaultClass.UNKNOWN: None,
}


def interpret_anomaly(
    required_capabilities: int,
    peers_json: str,
    reason: str,
    reason_code: int = int(ReasonCode.UNSPECIFIED),
) -> Dict:
    """``re_delegate``, ``drop_task(hold)`` or ``drop_task(drop)`` from the
    fault's class -- the same dict ``policy.interpret_anomaly`` returns, so
    ``triage_node`` and ``TriageClient._decode`` need no new shape.

    A class ``FLEET_TABLE`` marks as this robot's own problem is handed to
    ``policy.interpret_anomaly`` unchanged: the question "can a peer take
    this" is one the peer registry answers, and the structured arm already
    answers it. This module adds only the question that arm cannot ask --
    "is this a problem a peer would also have" -- and answers it from the
    text.

    ``add_task`` is never returned; see the module docstring.
    """
    fault_class = classify(reason, reason_code)
    disposition = FLEET_TABLE.get(fault_class)
    if disposition is None:
        decision = policy.interpret_anomaly(required_capabilities, peers_json)
        decision["reason_code"] = int(reason_code)
        decision["rationale"] = (
            f"fault class {fault_class.value}: {decision['rationale']}"
        )
        return decision

    return {
        "action": "drop_task",
        "reason_code": int(reason_code),
        "fallback": "",
        "disposition": disposition,
        "task_id": 0,
        "capabilities": 0,
        "target": None,
        "priority": 0,
        "rationale": (
            f"fault class {fault_class.value}: a peer sent to this task would "
            f"meet the same condition, so it is {'dropped' if disposition == 'drop' else 'held'} "
            "rather than announced"
        ),
        "note": "",
    }


# ---------------------------------------------------------------------------
# Single-robot side -- mission_planner_node._run_planner (seam 4)
# ---------------------------------------------------------------------------

#: The rung order of ``policy.replan``'s ladder, per class. ``policy.DEFER``
#: moves the failed unit to the end of the plan; ``policy.DROP`` cuts it out.
#: Drop-first where retrying the same step later cannot help -- the tree is
#: not there, or this robot is not going anywhere -- and defer-first where
#: the condition may have cleared by the time the plan comes back round.
#: Either way the *other* rung is still tried on the next rejection, so the
#: class chooses where the ladder starts, not whether it escalates.
REPLAN_LADDERS: Dict[FaultClass, Tuple[str, ...]] = {
    FaultClass.TARGET_ABSENT: (policy.DROP, policy.DEFER),
    FaultClass.IMMOBILE: (policy.DROP, policy.DEFER),
    FaultClass.PERSON_PRESENT: (policy.DEFER, policy.DROP),
    FaultClass.PATH_OBSTRUCTED: (policy.DEFER, policy.DROP),
    FaultClass.ENVIRONMENT_TRANSIENT: (policy.DEFER, policy.DROP),
    FaultClass.POWER: (policy.DEFER, policy.DROP),
    FaultClass.SENSOR_FAULT: (policy.DEFER, policy.DROP),
    FaultClass.UNKNOWN: policy.DEFAULT_LADDER,
}


def replan(
    pruned_xml: str,
    failure_node: str,
    mission_tasks,
    ontology,
    reason: str,
    reason_code: int = int(ReasonCode.UNSPECIFIED),
    attempt: int = 0,
) -> str:
    """``policy.replan`` with the ladder's rung order chosen by the fault's
    class instead of fixed. Same arguments, same return, same repair loop --
    only which edit is tried first differs.
    """
    ladder = REPLAN_LADDERS[classify(reason, reason_code)]
    return policy.replan_on(
        pruned_xml=pruned_xml,
        failure_node=failure_node,
        mission_tasks=mission_tasks,
        ontology=ontology,
        ladder=ladder,
        attempt=attempt,
    )
