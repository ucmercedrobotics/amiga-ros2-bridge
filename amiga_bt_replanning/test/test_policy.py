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
import os
import subprocess
import sys

PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PACKAGE_ROOT)

from amiga_bt_replanning.mission import mission_tasks, ontology  # noqa: E402
from amiga_bt_replanning.runtime import llm, policy  # noqa: E402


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


# ==========================================================================
# Selection: AGENT_POLICY
# ==========================================================================


def test_the_policy_module_raises_at_import_for_an_unrecognised_name():
    # A subprocess, not importlib.reload: this interpreter already holds a
    # reference to ``policy`` (this file does, and so does every node module
    # collected in this session), and a module that raises partway through
    # re-exec leaves stale globals behind for every one of them. A fresh
    # process is the only way to see "raises at import" without corrupting
    # every other test that runs after this one.
    env = dict(os.environ, AGENT_POLICY="not-a-real-policy")
    # This interpreter reached the package via sys.path.insert above, which a
    # subprocess does not inherit -- only the environment does.
    env["PYTHONPATH"] = os.pathsep.join([PACKAGE_ROOT, env.get("PYTHONPATH", "")])
    result = subprocess.run(
        [sys.executable, "-c", "import amiga_bt_replanning.runtime.policy"],
        env=env,
        capture_output=True,
        text=True,
    )
    assert result.returncode != 0
    assert "AGENT_POLICY" in result.stderr


def test_deterministic_and_label_agree_with_the_active_policy():
    # This process's own policy.ACTIVE, whatever the test runner's
    # environment set it to (unset, i.e. "llm", unless a caller overrode it).
    if policy.deterministic():
        assert policy.label() == "deterministic"
    else:
        assert policy.label() == llm.MODEL


def test_label_reads_llm_model_fresh_not_a_value_cached_at_import(monkeypatch):
    if policy.deterministic():
        return  # label() does not consult llm.MODEL in this arm
    monkeypatch.setattr(llm, "MODEL", "a-different-model-for-this-test")
    assert policy.label() == "a-different-model-for-this-test"


# ==========================================================================
# Selection: AGENT_PERMANENCE
# ==========================================================================
#
# A second, narrower switch than AGENT_POLICY, and read the same way: once,
# at import, validated against a closed set of names so a typo fails loudly
# instead of quietly becoming whichever arm the fallback happens to favour.
# See policy.permanence_uses_model's own docstring, and the comment above
# AGENT_PERMANENCE in section 6 below, for why this cannot simply be a third
# value AGENT_POLICY takes: AGENT_POLICY's default ("llm") is safe to reach
# by doing nothing, because a model call was already the shipped behaviour at
# the five seams it governs. It is not safe to reach by doing nothing here,
# because a model call was never the shipped behaviour at this one -- which
# is exactly the leak this switch exists to keep sealed.


def test_the_policy_module_raises_at_import_for_an_unrecognised_permanence_name():
    # Same reasoning as the AGENT_POLICY version of this test just above: a
    # subprocess, not importlib.reload, because this interpreter already
    # holds a reference to ``policy`` and a partial re-exec would leave stale
    # globals behind for every other test in this session.
    env = dict(os.environ, AGENT_PERMANENCE="not-a-real-mode")
    env["PYTHONPATH"] = os.pathsep.join([PACKAGE_ROOT, env.get("PYTHONPATH", "")])
    result = subprocess.run(
        [sys.executable, "-c", "import amiga_bt_replanning.runtime.policy"],
        env=env,
        capture_output=True,
        text=True,
    )
    assert result.returncode != 0
    assert "AGENT_PERMANENCE" in result.stderr


def test_permanence_uses_model_is_false_by_default_regardless_of_agent_policy():
    """The property the sixth seam exists to guarantee, pinned at the
    smallest possible scope: this process's own environment, whatever
    ``AGENT_POLICY`` the test runner gave it, has not set ``AGENT_PERMANENCE``
    -- so the model arm for permanence must be unreachable here.
    """
    assert os.environ.get("AGENT_PERMANENCE", "keywords").strip().lower() == "keywords"
    assert policy.permanence_uses_model() is False


def test_permanence_uses_model_is_independent_of_deterministic(monkeypatch):
    """The bug this whole seam is the fix for, pinned directly: flipping
    ``AGENT_POLICY`` must never flip whether permanence reaches the model.
    Only ``AGENT_PERMANENCE`` may do that, and this test never touches it.
    """
    monkeypatch.setattr(policy, "ACTIVE", "llm")
    assert policy.permanence_uses_model() is False
    monkeypatch.setattr(policy, "ACTIVE", "deterministic")
    assert policy.permanence_uses_model() is False


def test_permanence_uses_model_is_true_only_when_agent_permanence_is_llm():
    env = dict(os.environ, AGENT_PERMANENCE="llm")
    env["PYTHONPATH"] = os.pathsep.join([PACKAGE_ROOT, env.get("PYTHONPATH", "")])
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            "from amiga_bt_replanning.runtime import policy;"
            "print(policy.permanence_uses_model())",
        ],
        env=env,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == "True"


# ==========================================================================
# 4. Replanning
# ==========================================================================


def test_replan_defers_rather_than_drops_on_the_first_attempt():
    """The first edit gives up nothing.

    Dropping a unit asserts the work will never be doable, which is a claim
    about permanence this policy has no way to establish -- it reads no free
    text. Moving the unit last asserts only that it did not work just now,
    which is what the fault event actually says. It also cannot be refused
    as an unjustified drop, which is what used to make every rejection-gated
    scenario score identically regardless of what the policy decided.
    """
    out = policy.replan(
        AISLE6, "ApproachTree96", mission_tasks=mission_tasks, ontology=ontology
    )
    names = [t.name for t in mission_tasks.tasks_in(out)]
    assert set(names) == {"ApproachTree96", "ApproachTree102"}, "nothing may be dropped"
    assert names[-1] == "ApproachTree96", "the failed unit belongs last"
    assert "SampleLeafTree96" in out


def test_replan_cuts_out_only_the_failed_units_own_elements_once_deferring_was_refused():
    # attempt >= 1 means the arbiter already rejected the deferred plan, so
    # the ladder escalates to the drop this used to do unconditionally.
    out = policy.replan(
        AISLE6,
        "ApproachTree96",
        mission_tasks=mission_tasks,
        ontology=ontology,
        attempt=1,
    )
    names = {t.name for t in mission_tasks.tasks_in(out)}
    assert names == {"ApproachTree102"}
    assert "ApproachTree96" not in out
    assert "SampleLeafTree96" not in out


def test_replan_escalates_to_a_drop_on_every_attempt_after_the_first():
    # Not just attempt 1: once refused, the ladder must not fall back to the
    # deferred plan the arbiter has already turned down.
    for attempt in (1, 2, 3):
        out = policy.replan(
            AISLE6,
            "ApproachTree96",
            mission_tasks=mission_tasks,
            ontology=ontology,
            attempt=attempt,
        )
        assert "ApproachTree96" not in out, f"attempt {attempt} did not drop"


def test_replan_defaults_to_the_first_rung_when_no_attempt_is_given():
    assert inspect.signature(policy.replan).parameters["attempt"].default == 0


def test_replan_leaves_a_missions_own_trailing_move_alone():
    """The regression this policy exists to avoid.

    ``ontology.dangling`` flags AISLE6's own closing ``ExitAisle6`` even on
    the pristine, untouched mission -- nothing follows it, and the module's
    own docstring says plainly that this is advice for a planner to weigh,
    not a defect ("a mission that ends by driving out of its last aisle is
    perfectly sensible"). A repair pass that fixed *every* dangling finding
    on the edited plan would delete that harmless closing move for no reason
    connected to the fault it was actually asked to fix. This pins that it
    does not: the move survives being on the losing end of an unrelated
    task's removal.
    """
    before = ontology.dangling(mission_tasks.parse(AISLE6))
    assert any("ExitAisle6" in finding for finding in before), (
        "test assumption broken: ExitAisle6 is expected to be a pre-existing "
        "dangling finding on the untouched mission"
    )
    out = policy.replan(
        AISLE6, "ApproachTree96", mission_tasks=mission_tasks, ontology=ontology
    )
    assert 'name="ExitAisle6"' in out


def test_replan_returns_empty_when_the_failed_node_is_not_in_the_plan():
    assert (
        policy.replan(
            AISLE6, "NoSuchNode", mission_tasks=mission_tasks, ontology=ontology
        )
        == ""
    )


def test_replan_returns_empty_when_removing_the_last_task_empties_the_plan():
    assert (
        policy.replan(
            SINGLE_TASK,
            "TestSampleLeaf",
            mission_tasks=mission_tasks,
            ontology=ontology,
        )
        == ""
    )


def test_replan_returns_empty_rather_than_raise_on_unparseable_xml():
    assert (
        policy.replan("not xml", "Leaf", mission_tasks=mission_tasks, ontology=ontology)
        == ""
    )


def test_replan_output_is_well_formed_xml_when_it_is_not_empty():
    from lxml import etree

    out = policy.replan(
        AISLE6, "ApproachTree96", mission_tasks=mission_tasks, ontology=ontology
    )
    etree.fromstring(out.encode("utf-8"))  # raises XMLSyntaxError if malformed


# ==========================================================================
# 5. Viability budget
# ==========================================================================


def test_viability_budget_is_a_fifth_of_the_trees_rounded():
    assert policy.viability_budget(10) == 2
    assert policy.viability_budget(20) == 4
    assert policy.viability_budget(100) == 20


def test_viability_budget_never_goes_below_one():
    assert policy.viability_budget(0) == 1
    assert policy.viability_budget(1) == 1
    assert policy.viability_budget(2) == 1


def test_viability_budget_is_a_pure_function_of_n_trees_alone():
    assert list(inspect.signature(policy.viability_budget).parameters) == ["n_trees"]
    # Same input, same output, called twice -- no hidden state to warm up or
    # drift between calls.
    assert policy.viability_budget(37) == policy.viability_budget(37)


# ==========================================================================
# 6. Permanence
# ==========================================================================
#
# The deliberate exception to the "none of them opens the fault text" rule
# the other five hold to -- see policy.permanence's own docstring for why.
# What is pinned here is narrower than for the other five: not "never touches
# free text" (it is supposed to), but "the deterministic arm reproduces
# exactly the keyword search arbiter_node.py used to run inline, for every
# arm, before this seam existed."


def test_permanence_matches_each_of_the_four_keywords():
    for keyword in ("permanent", "removed", "unavailable", "does not exist"):
        reason = f"the target tree is {keyword} from the orchard"
        assert policy.permanence(reason) is True, keyword


def test_permanence_is_false_for_a_reason_with_none_of_the_keywords():
    assert policy.permanence("the robot could not reach the target in time") is False


def test_permanence_is_case_insensitive_like_the_call_site_it_replaces():
    # arbiter_node.py has always lowercased ``_last_failure_reason`` before
    # matching it against the keyword table -- see _check_objective_preserved
    # -- so a keyword's own case, or the surrounding sentence's, must not
    # change the verdict.
    assert policy.permanence("Tree REMOVED from the orchard map") is True
    assert policy.permanence("PERMANENT fault: sensor destroyed") is True


def test_permanence_is_false_for_empty_or_missing_reason():
    assert policy.permanence("") is False


def test_permanence_returns_a_bool_and_never_anything_else():
    for reason in (
        "permanent",
        "removed",
        "unavailable",
        "does not exist",
        "",
        "transient sensor glitch, retrying",
        "no tree at the mapped location for tree 5; the spot is bare soil.",
    ):
        assert isinstance(policy.permanence(reason), bool)


def test_permanence_is_false_for_the_missing_tree_scenario_wording():
    """The study-relevant regression this seam exists to pin.

    ``missing_tree``'s fault text describes a permanent condition -- there is
    no tree there, full stop -- in words the keyword table does not
    recognise. That gap is not a bug to quietly fix: it is the wording
    sensitivity the ablation now measures instead of suffering from, and a
    fix here would be a second, undocumented change riding along inside a
    seam promotion. Pinned so a future edit cannot narrow that gap by
    accident and call it a refactor.
    """
    reason = "no tree at the mapped location for tree 5; the spot is bare soil."
    assert policy.permanence(reason) is False
