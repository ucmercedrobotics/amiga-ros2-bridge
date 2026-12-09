"""Tests for the mission planner's side of a fault.

Split out of the triage tests when triage moved to the task-shedding agents:
these exercise ``MissionPlannerNode`` alone. Its planning budget and when a
give-up is reported, what it remembers about work a peer won, the edit a
workload-change session starts from, and the gate that waits for triage's
routing verdict before opening a session -- which is off unless
``use_fault_route`` is set.
"""

import json
import time

import pytest

from amiga_bt_replanning.mission.vocabulary import Target


def test_a_give_up_is_reported_once_however_often_the_planner_stops(monkeypatch):
    """Every later BT failure re-enters the planner; the give-up is still one.

    Without the dedup each subsequent fault would re-announce an exhausted
    budget, and each one would be a fresh escalation of work the fleet is
    already deciding about.
    """
    from amiga_bt_replanning.replanning.mission_planner_node import MissionPlannerNode

    published = []
    planner = MissionPlannerNode()
    try:
        monkeypatch.setattr(
            planner.status_pub, "publish", lambda msg: published.append(msg.data)
        )
        for _ in range(3):
            planner._report_gave_up(
                cause="rejection_retries_exhausted",
                node="Visit_Tree_60",
                reason="out of budget",
            )
        # Rejection retries are counted per node, so a different node that also
        # runs out is a second, genuine give-up.
        planner._report_gave_up(
            cause="rejection_retries_exhausted",
            node="Visit_Tree_10",
            reason="out of budget",
        )
    finally:
        planner.destroy_node()

    assert len(published) == 2


def test_running_out_of_sessions_escalates_once_not_once_per_failing_node(monkeypatch):
    """The shape a live fleet run actually produced, before this was keyed right.

    MAX_RETRIES counts planning sessions for the whole mission, not attempts at
    one node. And a leaf failure is *always* followed by the tree's own FAILURE
    event -- see test_scenario_bt_fault -- so whichever leaf was last in, the
    planner is re-entered a moment later with node="<tree>". Keying the dedup on
    the node made those two different give-ups: the run escalated the same
    exhausted budget twice, milliseconds apart, and the coordinator opened two
    interpretations of one fault.
    """
    from amiga_bt_replanning.replanning.mission_planner_node import (
        MAX_RETRIES,
        MissionPlannerNode,
    )

    published = []
    planner = MissionPlannerNode()
    try:
        monkeypatch.setattr(
            planner.status_pub, "publish", lambda msg: published.append(msg.data)
        )
        for node_name in ("EnterRow2", "<tree>", "ApproachTree20"):
            planner._report_gave_up(
                cause="max_retries_exhausted",
                node=node_name,
                reason=f"reached MAX_RETRIES ({MAX_RETRIES}) planning sessions",
            )
    finally:
        planner.destroy_node()

    assert len(published) == 1


def test_shedding_a_task_restores_the_planning_budget(monkeypatch):
    """A robot that sheds a task must be able to fail again, and shed again.

    The shape a live fleet run produced. amiga1's depth camera was broken for
    the whole mission, so tree 20 burned all three planning sessions, escalated,
    and was auctioned to amiga3 -- correctly. Then amiga1 drove to tree 64 and
    hit the identical fault with the budget still reported as spent, and
    _gave_up still holding max_retries_exhausted from the first one. No replan
    was possible and no second escalation could fire, so the one fault it could
    have offered the fleet twice was offered once and tree 64 was abandoned
    without a word.

    MAX_RETRIES bounds work on ONE situation. The transfer ends that situation:
    the coordinator has already committed the edit, so the plan the planner is
    now holding is not the plan the budget was spent on.
    """
    from amiga_bt_replanning.replanning.mission_planner_node import (
        MAX_RETRIES,
        MissionPlannerNode,
    )

    planner = MissionPlannerNode()
    try:
        # No model call: what is under test is the state around the session,
        # and _on_replan_request hands _run_planner to a thread.
        started = []
        monkeypatch.setattr(
            planner, "_run_planner", lambda *a, **kw: started.append((a, kw))
        )
        planner._last_status["sessions"] = MAX_RETRIES
        planner._gave_up.add(("max_retries_exhausted",))
        planner._rejection_retries = MAX_RETRIES

        planner._on_replan_request(
            _string(
                json.dumps(
                    {
                        "cause": "task_transferred",
                        "task_id": 43808,
                        "findings": [],
                    }
                )
            )
        )

        assert planner._last_status["sessions"] == 0
        # Not merely reset: still holding it would silence the give-up that
        # the NEXT exhausted budget has to publish for triage to escalate.
        assert planner._gave_up == set()
        assert planner._rejection_retries == 0
    finally:
        planner.destroy_node()


def test_a_tree_won_by_a_peer_is_remembered_as_theirs(monkeypatch):
    """The deadlock in aisle 2.

    amiga3 gave tree 20 to amiga2 at auction. ``remove_task`` took it out of
    the plan correctly and two published plans went out without it. Then the
    next fault replan put it back, because the <Mission> line still read
    "sample trees 20 and 26": a transfer removes the work but deliberately
    does not narrow the stated mission, so the model read the mission, saw an
    objective missing from the plan, and restored it. Both robots then drove
    at the same tree and one ended up parked on the approach waypoint the
    other needed.

    The plan cannot carry this fact and the mission text actively contradicts
    it, so the planner has to hold it the way it already holds completed work.
    """
    from amiga_bt_replanning.replanning.mission_planner_node import MissionPlannerNode

    planner = MissionPlannerNode()
    try:
        monkeypatch.setattr(planner, "_run_planner", lambda *a, **kw: None)

        planner._on_replan_request(
            _string(
                json.dumps(
                    {
                        "cause": "task_transferred",
                        "task_id": 43808,
                        "target": {"kind": "tree", "a": 20, "b": 0},
                        "findings": [],
                    }
                )
            )
        )
        assert planner.transferred_targets == {Target.tree(20)}

        # Won back: the ledger says who owns the work now, not what has ever
        # left, so a tree that comes home is plannable again.
        planner._on_replan_request(
            _string(
                json.dumps(
                    {
                        "cause": "task_absorbed",
                        "task_id": 43808,
                        "target": {"kind": "tree", "a": 20, "b": 0},
                        "findings": [],
                    }
                )
            )
        )
        assert planner.transferred_targets == set()
    finally:
        planner.destroy_node()


def test_an_aisle_won_by_a_peer_is_remembered_too(monkeypatch):
    """Not just trees. An aisle or a GPS waypoint a peer took at auction is
    exactly as re-sendable-to as a tree is -- a mission built from those
    targets needs the same protection, or the aisle-2 deadlock recurs for any
    non-tree task."""
    from amiga_bt_replanning.replanning.mission_planner_node import MissionPlannerNode

    planner = MissionPlannerNode()
    try:
        monkeypatch.setattr(planner, "_run_planner", lambda *a, **kw: None)

        planner._on_replan_request(
            _string(
                json.dumps(
                    {
                        "cause": "task_transferred",
                        "task_id": 43808,
                        "target": {"kind": "aisle", "a": 2, "b": 0},
                        "findings": [],
                    }
                )
            )
        )
        assert planner.transferred_targets == {Target.aisle(2)}
    finally:
        planner.destroy_node()


def test_an_unplaced_or_missing_target_is_not_recorded(monkeypatch):
    """A NONE target names nowhere, so there is nothing to keep out of a plan."""
    from amiga_bt_replanning.replanning.mission_planner_node import MissionPlannerNode

    planner = MissionPlannerNode()
    try:
        monkeypatch.setattr(planner, "_run_planner", lambda *a, **kw: None)

        for target in ({"kind": "none", "a": 0, "b": 0}, None):
            planner._on_replan_request(
                _string(
                    json.dumps(
                        {
                            "cause": "task_transferred",
                            "task_id": 43808,
                            "target": target,
                            "findings": [],
                        }
                    )
                )
            )
        assert planner.transferred_targets == set()
    finally:
        planner.destroy_node()


_TWO_TREE_MISSION = """<root BTCPP_format="4" schema_location="schemas/amiga_btcpp.xsd">
  <Mission>sample trees 20 and 64</Mission>
  <BehaviorTree ID="SampleTrees20And64">
    <Sequence name="SampleTreesMission">
      <MoveToAisleHead name="EnterRow2" action_name="move_to_aisle_head" id="2"/>
      <RetryUntilSuccessful name="SampleTree20WithRetry" num_attempts="3">
        <Sequence name="SampleTree20">
          <MoveToTreeID name="ApproachTree20" action_name="follow_tree_id_waypoint" id="20" approach_tree="true"/>
          <SampleLeaf name="SampleLeafTree20" action_name="segment_leaves"/>
        </Sequence>
      </RetryUntilSuccessful>
      <MoveToAisleHead name="ExitRow2" action_name="move_to_aisle_head" id="2"/>
      <MoveToAisleHead name="EnterRow4" action_name="move_to_aisle_head" id="4"/>
      <RetryUntilSuccessful name="SampleTree64WithRetry" num_attempts="3">
        <Sequence name="SampleTree64">
          <MoveToTreeID name="ApproachTree64" action_name="follow_tree_id_waypoint" id="64" approach_tree="true"/>
          <SampleLeaf name="SampleLeafTree64" action_name="segment_leaves"/>
        </Sequence>
      </RetryUntilSuccessful>
      <MoveToAisleHead name="ExitRow4" action_name="move_to_aisle_head" id="4"/>
    </Sequence>
  </BehaviorTree>
</root>"""


def test_strip_transferred_removes_a_target_the_model_restored():
    """The prompt asked the model not to re-add tree 20; it did anyway,
    reading the <Mission> line's "trees 20 and 64" rather than the
    instruction. This is the backstop: it cuts the task by target, so it
    catches the restoration however the model wrote the leaf names."""
    from amiga_bt_replanning.replanning.mission_planner_node import MissionPlannerNode

    planner = MissionPlannerNode()
    try:
        result = planner._strip_transferred(_TWO_TREE_MISSION, {Target.tree(20)})
        assert result is not None
        assert 'id="20"' not in result
        assert 'id="64"' in result
    finally:
        planner.destroy_node()


def test_strip_transferred_returns_none_when_nothing_is_left():
    """Every tree in the mission belongs to a peer -- there is nothing this
    robot could still publish, so the caller must not publish at all."""
    from amiga_bt_replanning.replanning.mission_planner_node import MissionPlannerNode

    planner = MissionPlannerNode()
    try:
        result = planner._strip_transferred(
            _TWO_TREE_MISSION, {Target.tree(20), Target.tree(64)}
        )
        assert result is None
    finally:
        planner.destroy_node()


def test_a_workload_change_session_edits_the_plan_its_own_commit_produced(monkeypatch):
    """Not whatever this robot last had a chance to adopt.

    ``current_mission_xml`` only updates when a plan is actually delivered on
    /mission/xml, and a robot mid-mission gets nothing delivered until its own
    mission ends -- which can be long after the arbiter committed this very
    edit. Editing that stale copy meant re-deriving, from scratch, a unit the
    commit had already built correctly: on a real run, a tree absorbed from a
    different aisle than any the stale copy mentioned got rewritten with the
    wrong aisle, because the right one was never in the document the model
    was shown. The arbiter now sends the committed plan itself in the replan
    request; this is that plan reaching the prompt instead of the stale one.
    """
    from amiga_bt_replanning.replanning.mission_planner_node import MissionPlannerNode
    from amiga_bt_replanning.runtime import llm

    planner = MissionPlannerNode()
    try:
        # Stale: this robot's last delivered plan, mentioning only aisles 2 and 4.
        planner.current_mission_xml = _TWO_TREE_MISSION

        # What the arbiter's own edit actually committed: _TWO_TREE_MISSION
        # plus a correctly-grafted tree 96, entered via its real aisle, 6 --
        # an aisle the stale copy never mentions at all.
        committed = _TWO_TREE_MISSION.replace(
            "    </Sequence>\n  </BehaviorTree>",
            '      <Sequence name="task_10554">'
            '<MoveToAisleHead name="task_10554_aisle_6" '
            'action_name="move_to_aisle_head" id="6"/>'
            '<MoveToTreeID name="task_10554_visit_96" '
            'action_name="follow_tree_id_waypoint" id="96" approach_tree="true"/>'
            '<SampleLeaf name="task_10554_sample_96" action_name="segment_leaves"/>'
            "</Sequence>\n    </Sequence>\n  </BehaviorTree>",
        )
        assert committed != _TWO_TREE_MISSION and "task_10554_aisle_6" in committed

        captured = {}

        def fake_complete(system, user, **kw):
            captured["user"] = user
            return committed  # a no-op edit: hands the committed plan straight back

        monkeypatch.setattr(llm, "complete", fake_complete)

        planner._run_planner(
            {
                "node": "task_absorbed:10554",
                "reason": "task_absorbed",
                "timestamp_ms": 0,
            },
            [],
            template="mission_planner/replan_request_user.j2",
            extra={
                "request": {
                    "cause": "task_absorbed",
                    "task_id": 10554,
                    "target": {"kind": "tree", "a": 96, "b": 0},
                    "findings": [],
                    "committed_mission_xml": committed,
                }
            },
        )

        assert "task_10554_aisle_6" in captured["user"], (
            "the tree's real aisle, present only in the committed plan, "
            "must reach the model"
        )
        assert "task_10554_visit_96" in captured["user"]
    finally:
        planner.destroy_node()


# ==========================================================================
# The other half of the contract: the planner's gate
# ==========================================================================


@pytest.fixture
def planner():
    from amiga_bt_replanning.replanning.mission_planner_node import MissionPlannerNode

    created = MissionPlannerNode()
    # The gate under test: on when triage runs (use_fault_route), off by default.
    created._use_fault_route = True
    yield created
    created.destroy_node()


def test_without_use_fault_route_a_fault_is_replanned_without_waiting(monkeypatch):
    """The default, for a robot with no triage: no verdict is awaited."""
    from amiga_bt_replanning.replanning.mission_planner_node import MissionPlannerNode

    node = MissionPlannerNode()
    try:
        assert node._use_fault_route is False
        monkeypatch.setattr(
            node, "_await_route", lambda name: pytest.fail("waited for a verdict")
        )
        opened = []
        monkeypatch.setattr(
            node, "_run_planner", lambda event, logs, **kw: opened.append(event)
        )
        node._repair_if_routed({"node": "Sample_Leaves_Tree_60"}, [])
        assert len(opened) == 1
    finally:
        node.destroy_node()


def sessions(planner, monkeypatch):
    """Capture the planning sessions that actually opened."""
    opened = []
    monkeypatch.setattr(
        planner,
        "_run_planner",
        lambda event, logs, **kw: opened.append((event, kw)),
    )
    return opened


def test_an_escalate_verdict_opens_no_planning_session(planner, monkeypatch):
    """The behaviour the whole reordering exists for.

    Every session opened against a permanently dead leaf makes things worse in
    two ways at once: the edit is usually another retry decorator around the
    dead thing, and the accepted plan replaces the one the escalation needs to
    resolve its failing node against.
    """
    opened = sessions(planner, monkeypatch)
    planner._on_fault_route(
        _string(json.dumps({"node": "Sample_Leaves_Tree_60", "route": "escalate"}))
    )

    planner._repair_if_routed({"node": "Sample_Leaves_Tree_60"}, [])

    assert opened == []


def test_a_repair_verdict_opens_one_and_carries_the_guidance(planner, monkeypatch):
    opened = sessions(planner, monkeypatch)
    planner._on_fault_route(
        _string(
            json.dumps(
                {
                    "node": "Sample_Leaves_Tree_60",
                    "route": "repair",
                    "guidance": "the arm was still stowed",
                }
            )
        )
    )

    planner._repair_if_routed({"node": "Sample_Leaves_Tree_60"}, [])

    assert len(opened) == 1
    assert opened[0][1]["route_guidance"] == "the arm was still stowed"


def test_no_verdict_replans_anyway_rather_than_stranding_the_fault(
    planner, monkeypatch
):
    """The gate fails open, or triage being down stops the robot recovering.

    Failing closed would make a new node a single point of failure for a loop
    that worked without it, which is a strictly worse trade than the wasted
    session the timeout occasionally costs.
    """
    from amiga_bt_replanning.replanning import mission_planner_node as mp

    monkeypatch.setattr(mp, "ROUTE_TIMEOUT_SEC", 0.05)
    opened = sessions(planner, monkeypatch)

    planner._repair_if_routed({"node": "Sample_Leaves_Tree_60"}, [])

    assert len(opened) == 1
    assert opened[0][1]["route_guidance"] == ""


@pytest.mark.parametrize(
    "event",
    [
        {"node": "<tree>", "source": "tree"},
        {"node": "", "source": "tree"},
        {"node": "<tree>"},
    ],
)
def test_the_trees_own_outcome_is_not_waited_on(planner, monkeypatch, event):
    """Triage rules on leaves, so the gate must not block on a whole-tree event.

    Seen live: the leaf was routed and escalated in 11s, then the tree's own
    FAILURE arrived and the planner sat for the full ROUTE_TIMEOUT_SEC waiting
    for a verdict on '<tree>' that triage will never publish -- because a
    verdict is only useful when it names a unit of work the fleet could be
    offered. The wait changed nothing except when the replan started.
    """
    from amiga_bt_replanning.replanning import mission_planner_node as mp

    monkeypatch.setattr(mp, "ROUTE_TIMEOUT_SEC", 30.0)
    opened = sessions(planner, monkeypatch)

    started = time.monotonic()
    planner._repair_if_routed(event, [])

    assert len(opened) == 1
    assert time.monotonic() - started < 1.0, "the gate waited on an unroutable event"


def test_a_verdict_arriving_late_wakes_the_waiting_session(planner, monkeypatch):
    """The wait is a condition, not a poll: the session starts when triage answers.

    Worth pinning because the alternative shapes both fail quietly -- a sleep
    long enough to be safe adds that delay to every repairable fault, and one
    short enough not to would fall through the gate before any model replies.
    """
    import threading

    from amiga_bt_replanning.replanning import mission_planner_node as mp

    monkeypatch.setattr(mp, "ROUTE_TIMEOUT_SEC", 10.0)
    opened = sessions(planner, monkeypatch)

    waiter = threading.Thread(
        target=planner._repair_if_routed,
        args=({"node": "Sample_Leaves_Tree_60"}, []),
        daemon=True,
    )
    waiter.start()
    time.sleep(0.1)
    assert opened == [], "the session started before any verdict arrived"

    planner._on_fault_route(
        _string(json.dumps({"node": "Sample_Leaves_Tree_60", "route": "repair"}))
    )
    waiter.join(timeout=5)

    assert not waiter.is_alive(), "the verdict did not wake the waiting session"
    assert len(opened) == 1


def test_a_verdict_for_a_different_node_does_not_release_the_gate(planner, monkeypatch):
    from amiga_bt_replanning.replanning import mission_planner_node as mp

    monkeypatch.setattr(mp, "ROUTE_TIMEOUT_SEC", 0.05)
    opened = sessions(planner, monkeypatch)
    planner._on_fault_route(
        _string(json.dumps({"node": "Visit_Tree_10", "route": "escalate"}))
    )

    # Times out and replans, rather than adopting another node's verdict and
    # standing down on work nobody ruled on.
    planner._repair_if_routed({"node": "Sample_Leaves_Tree_60"}, [])

    assert len(opened) == 1


def test_a_malformed_verdict_is_ignored_not_fatal(planner, monkeypatch):
    from amiga_bt_replanning.replanning import mission_planner_node as mp

    monkeypatch.setattr(mp, "ROUTE_TIMEOUT_SEC", 0.05)
    opened = sessions(planner, monkeypatch)
    planner._on_fault_route(_string("not json at all"))
    planner._on_fault_route(_string('"a bare string"'))
    planner._on_fault_route(_string(json.dumps({"route": "escalate"})))  # no node

    planner._repair_if_routed({"node": "Sample_Leaves_Tree_60"}, [])

    assert len(opened) == 1


# --------------------------------------------------------------------------
# Small helpers
# --------------------------------------------------------------------------


def _string(data: str):
    from std_msgs.msg import String

    return String(data=data)
