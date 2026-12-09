"""
policy.py (coordination seams)

Seams 1-3 of the no-model policy -- routing, anomaly interpretation and note
interpretation -- for the agents that meet the fleet. Selection (``AGENT_POLICY``)
and seams 4-6 belong to the replanning loop and live in
``amiga_bt_replanning.runtime.policy``; the names a caller needs from there are
re-exported below, so the agents here use one ``policy`` module as before.

Same rules as the core module: every function is pure, reads only structured
state, and never opens free text.
"""

import json
from typing import Dict, Optional

from amiga_bt_replanning.mission.vocabulary import CAPABILITY_BY_ELEMENT, ReasonCode
from amiga_bt_replanning.runtime.policy import (  # noqa: F401
    deterministic,
    label,
    taxonomy,
)


# ---------------------------------------------------------------------------
# 1. Routing -- triage_node._decide_route
# ---------------------------------------------------------------------------


def route(task: Optional[object], prior_routes: Dict, node: str) -> Dict:
    """``repair`` or ``escalate``, from the retry budget this replaced and
    nothing else.

    Before triage read the fault at all, this question was answered by a
    counter: the mission planner replanned until ``MAX_RETRIES`` ran out, and
    running out was taken to mean the robot was incapable. That counter is
    exactly the structured signal this policy has: not the fault text, not the
    logs, not what the camera saw -- only whether the fleet could be offered
    anything for this failure, and whether local repair has already been tried
    once and failed again.

    ``task`` is whatever ``mission_tasks.task_for_node`` returned for the
    failing leaf -- a ``MissionTask`` or ``None`` -- typed here as a bare
    ``object`` rather than imported, for the reason the module docstring
    gives. Only its presence is read. ``task is None`` means the leaf could
    not be resolved to a delegable unit, which makes ``repair`` the only
    sensible answer regardless of anything else: there is nothing here an
    ``escalate`` verdict could hand to the fleet.

    Otherwise: if ``node`` already has an entry in ``prior_routes`` whose
    ``route`` was ``"repair"``, local repair has had its one attempt and the
    fault recurred, so this escalates. Everything else -- the first fault on
    a node, or a node whose only prior verdict was already ``escalate`` --
    stays (or returns to) ``repair``. That second clause cannot actually
    recur in production today, since ``triage_node`` republishes a cached
    ``escalate`` without calling this function again, but a pure function is
    tested on its own terms, not on today's caller.

    ``prior_routes`` is read, never written: this module keeps no history of
    its own. The caller already has one -- ``TriageNode.routes`` -- and
    threading it in as an argument is what keeps a mission's routing state
    from existing in two places that could disagree.

    ``guidance`` is always empty. Advice about *how* to repair is exactly the
    kind of thing that can only come from reading the fault, and this policy
    does not. ``reason_code`` is always ``UNSPECIFIED``: without the fault
    text there is no basis for a more specific diagnostic label, and a label
    invented to look informative would be worse than none.
    """
    if task is None:
        return {
            "route": "repair",
            "reason_code": int(ReasonCode.UNSPECIFIED),
            "rationale": (
                "this fault does not resolve to a unit of work the fleet "
                "could be offered, so there is nothing to escalate"
            ),
            "guidance": "",
        }

    prior = prior_routes.get(node)
    if prior is not None and str(prior.get("route")) == "repair":
        return {
            "route": "escalate",
            "reason_code": int(ReasonCode.UNSPECIFIED),
            "rationale": (
                f"{node!r} was already routed to local repair once this "
                "mission and the fault recurred"
            ),
            "guidance": "",
        }

    return {
        "route": "repair",
        "reason_code": int(ReasonCode.UNSPECIFIED),
        "rationale": f"first fault on {node!r} this mission; try local repair",
        "guidance": "",
    }


# ---------------------------------------------------------------------------
# 2. Anomaly interpretation -- triage_node._on_interpret
# ---------------------------------------------------------------------------


def interpret_anomaly(required_capabilities: int, peers_json: str) -> Dict:
    """``re_delegate`` when the fleet can plausibly help, ``drop_task`` when
    it cannot, and never ``add_task``.

    The only structured evidence this decision has is the peer registry: who
    is out there, whether they are idle, and what they can do. Shedding a
    task to a peer that is already busy, or that cannot do the work, is not a
    real re-delegation -- it just moves the failure to whichever robot the
    coordinator's own retry logic finds next. So this scans ``peers_json``
    (the same list the language-model branch is shown, in the same shape
    ``triage_client._peers_json`` builds it in: ``id``, ``capabilities`` as
    element names, ``idle``) for the first peer that is both idle and whose
    capability set covers ``required_capabilities``, and re-delegates if one
    exists.

    ``add_task`` is not in this function's range, on purpose, and that is a
    finding of this study rather than a gap in it: taking on *different* work
    than the task that failed requires having noticed something in the world
    -- a tree with fruit on it nobody had planned for, a person who needs
    following -- and nothing structured carries that. Every field available
    here describes the task that already failed and the peers who might take
    it, never anything new to do instead. A policy that emitted ``add_task``
    anyway would have to invent the "something noticed", and an invented
    observation is worse than none.

    ``note`` is always empty: a note is a sentence written for whoever wins
    the task, and this policy writes no sentences -- there is nothing here
    that was not already in the structured fields the announcement carries
    regardless.

    Malformed or empty ``peers_json`` reads as no peers, which drops the task
    exactly as an empty fleet should: there is no one for a re-delegation to
    reach.
    """
    peer = _capable_idle_peer(required_capabilities, peers_json)
    if peer is not None:
        return {
            "action": "re_delegate",
            "reason_code": int(ReasonCode.UNSPECIFIED),
            "fallback": "hold",
            "disposition": "",
            "task_id": 0,
            "capabilities": 0,
            "target": None,
            "priority": 0,
            "rationale": (
                f"peer {peer.get('id')!r} is idle and its capabilities cover "
                "what this task requires"
            ),
            "note": "",
        }

    return {
        "action": "drop_task",
        "reason_code": int(ReasonCode.UNSPECIFIED),
        "fallback": "",
        "disposition": "hold",
        "task_id": 0,
        "capabilities": 0,
        "target": None,
        "priority": 0,
        "rationale": "no idle peer in the peer list covers this task's required capabilities",
        "note": "",
    }


def _capable_idle_peer(required_capabilities: int, peers_json: str) -> Optional[Dict]:
    """The first idle peer in ``peers_json`` whose capabilities cover the
    requirement, or None.

    ``peers_json`` names capabilities by XML element name (the same words the
    mission is written in -- see ``triage_client._peers_json``), so this
    rebuilds the mask from ``CAPABILITY_BY_ELEMENT`` rather than asking the
    wire for a number it does not carry. An element name the table does not
    recognise is skipped for that one peer rather than failing the whole
    lookup: a peer whose advertisement this robot cannot parse is exactly a
    peer this robot cannot confirm can help, which is the same as it not
    covering the requirement.
    """
    try:
        peers = json.loads(peers_json) if peers_json else []
    except (TypeError, ValueError):
        return None
    if not isinstance(peers, list):
        return None

    for peer in peers:
        if not isinstance(peer, dict) or not peer.get("idle"):
            continue
        names = peer.get("capabilities")
        if not isinstance(names, list):
            continue
        mask = 0
        for name in names:
            capability = CAPABILITY_BY_ELEMENT.get(str(name))
            if capability is not None:
                mask |= 1 << int(capability)
        if (mask & required_capabilities) == required_capabilities:
            return peer
    return None


# ---------------------------------------------------------------------------
# 3. Note interpretation -- note_node._on_interpret
# ---------------------------------------------------------------------------


def interpret_note() -> Dict:
    """Always ``keep``. Mirrors ``ports/reasoning.IgnoreNotes`` by name and
    by behaviour, because the two are the same policy for the same reason.

    A note is free text, in full: the coordinator's own protocol carries
    nothing else in it, and this module reads no free text anywhere. There is
    therefore no structured field for a general-purpose rule to act on here
    -- not a smaller one than the other four seams have, none at all. That is
    itself a result worth stating plainly rather than working around: this
    seam is not meaningfully ablatable, because a deterministic policy and
    "no policy" are the same function. ``IgnoreNotes`` already is that
    function, in the coordinator's own vocabulary, which is why this does not
    invent a second name for it.

    Takes no arguments at all, rather than accepting the note text and
    ignoring it, because a signature with room for the text would invite a
    future edit to start reading it "just this once". A function that cannot
    be called with the text in hand cannot be tempted.
    """
    return {
        "revision": "keep",
        "cost_delta": 0,
        "reason": "no note interpreter configured",
        "rationale": (
            "the deterministic policy has no structured field to revise a "
            "bid from; see ports.reasoning.IgnoreNotes"
        ),
    }
