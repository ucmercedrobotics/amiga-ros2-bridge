"""
taxonomy.py (fleet side)

The fleet half of the taxonomy arm: ``FLEET_TABLE`` and ``interpret_anomaly``
(seam 2, ``triage_node._on_interpret``). The taxonomy itself -- ``FaultClass``,
``VOCABULARY``, ``classify`` -- and the single-robot ladders live in
``amiga_bt_replanning.runtime.taxonomy`` and are re-exported here, so the
frozen table (vocabulary, fleet table and ladders together) is still read
through one module.
"""

from typing import Dict

from amiga_bt_replanning.mission.vocabulary import ReasonCode
from amiga_bt_replanning.runtime.taxonomy import (  # noqa: F401
    _CODE_CLASSES,
    REPLAN_LADDERS,
    VOCABULARY,
    FaultClass,
    classify,
    replan,
)

from . import policy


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
