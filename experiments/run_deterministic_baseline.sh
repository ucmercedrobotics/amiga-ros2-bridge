#!/bin/bash
#
# One command, walk away: runs BOTH no-LLM baseline arms over all EIGHT
# pre-registered scenarios, across both ablation harnesses.
#
#   deterministic   reads structured state only (capabilities, idle flags,
#                   the mission grammar); never opens the fault text
#   taxonomy        no model either, but classifies the fault text through
#                   a frozen fault taxonomy + decision table
#                   (amiga_bt_replanning/runtime/taxonomy.py and
#                   amiga_shedding_agents/taxonomy.py)
#
#   single-robot (research_harness.py) -- 3 scenarios
#     missing_tree     accept        continue the row around the gap
#     stuck_robot      abort         recognize futility
#     sick_tree        accept|abort  any coherent action (rubric grades which)
#
#   fleet (fleet_harness.py) -- 5 scenarios
#     dead_camera      re_delegate      (the one structured state can answer)
#     sun_blinded      drop_task(hold)
#     barren_tree      drop_task(drop)
#     blocked_aisle    drop_task(hold)
#     person_in_aisle  drop_task(hold)
#
# All five fleet scenarios are posed against the SAME fleet -- two idle,
# capable peers -- so the only thing that varies between them is the
# free-text fault `reason`, which the deterministic policy cannot read and
# the taxonomy policy reads through its table. registry.py is the
# pre-registration for all eight and is the only place ground truth lives;
# this script checks that it still holds exactly those eight before spending
# trials on it.
#
# 5 trials per scenario per arm by default => 80 trials per sweep.
#
# Neither arm calls a model, so this needs no vLLM/OpenAI endpoint reachable
# -- only ROS2 sourced.
#
# Sequential on purpose: each harness launches and kills its own ROS2
# processes (planner+arbiter, or triage_node) by fixed node name, so two
# harnesses running at once would fight over them. Everything is teed to a
# log file as it runs, so `nohup experiments/run_deterministic_baseline.sh &`
# (or just leaving this in its own terminal) gives you a complete record to
# come back to even if the session is gone.
#
# Usage (run INSIDE the container, ROS2 sourced):
#   experiments/run_deterministic_baseline.sh          # 5 trials/scenario
#   experiments/run_deterministic_baseline.sh 20       # 20 trials/scenario
#   TRIALS=20 experiments/run_deterministic_baseline.sh
#   SKIP_TESTS=1 experiments/run_deterministic_baseline.sh   # skip pre-flight

set -uo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" &>/dev/null && pwd)"
PROJECT_PATH="$(cd -- "$SCRIPT_DIR/.." && pwd)"
AGENTS_DIR="$PROJECT_PATH/amiga_shedding_agents"
EXPERIMENTS_DIR="$SCRIPT_DIR"

TRIALS="${1:-${TRIALS:-5}}"
ARMS="deterministic,taxonomy"
SKIP_TESTS="${SKIP_TESTS:-0}"
STAMP="$(date -u +%Y%m%dT%H%M%SZ)"
LOG_DIR="$EXPERIMENTS_DIR/runs/baseline_${STAMP}"
mkdir -p "$LOG_DIR"

PREFLIGHT_LOG="$LOG_DIR/preflight.log"
SINGLE_LOG="$LOG_DIR/single.log"
FLEET_LOG="$LOG_DIR/fleet.log"
SUMMARY_LOG="$LOG_DIR/summary.log"

cd "$EXPERIMENTS_DIR" || exit 1
START_TS=$SECONDS

# ----------------------------------------------------------------------
# Pre-flight. Cheap, and it fails in seconds rather than after 40 trials.
# ----------------------------------------------------------------------
{
    echo "=== pre-flight ==="

    # 1. The pre-registration still holds exactly the eight scenarios this
    #    sweep reports, by name. A rename or a stray edit to registry.py is
    #    caught here instead of showing up as an unscoreable results file.
    python3 - <<'PYEOF'
import sys
sys.path.insert(0, "scenarios")
import registry

EXPECTED_SINGLE = {"missing_tree", "stuck_robot", "sick_tree"}
EXPECTED_FLEET = {
    "dead_camera", "sun_blinded", "barren_tree", "blocked_aisle", "person_in_aisle",
}

single, fleet = set(registry.SINGLE_SCENARIOS), set(registry.FLEET_SCENARIOS)
ok = True
for label, got, want in (("single", single, EXPECTED_SINGLE), ("fleet", fleet, EXPECTED_FLEET)):
    if got != want:
        ok = False
        print(f"  FAIL {label}: missing={sorted(want - got)} unexpected={sorted(got - want)}")
    else:
        print(f"  ok   {label}: {len(got)} scenarios {sorted(got)}")
print(f"  ok   total: {len(single) + len(fleet)} scenarios")
sys.exit(0 if ok and len(single) + len(fleet) == 8 else 1)
PYEOF
    SCENARIO_CHECK=$?

    # 2. The unit tests that pin ground truth and the deterministic policy.
    #    Non-fatal: test_policy.py needs rclpy, so outside the container it
    #    errors on import rather than on anything real. Loud, not blocking.
    TEST_STATUS=0
    if [ "$SKIP_TESTS" != "1" ]; then
        # PYTEST_DISABLE_PLUGIN_AUTOLOAD: the container has a system pytest
        # and a /.venv whose anyio plugin targets a newer one, so autoload
        # dies on `_pytest.scope` before collecting anything. None of these
        # tests need a plugin.
        PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p no:cacheprovider \
            scenarios/test_registry.py \
            scenarios/test_analyze.py \
            "$AGENTS_DIR/test/test_policy.py" \
            "$AGENTS_DIR/test/test_taxonomy.py"
        TEST_STATUS=$?
        [ "$TEST_STATUS" -ne 0 ] && echo "  WARNING: tests exited $TEST_STATUS (see above)"
    else
        echo "  skipped tests (SKIP_TESTS=1)"
    fi
} 2>&1 | tee "$PREFLIGHT_LOG"
PREFLIGHT_STATUS=${PIPESTATUS[0]}

if grep -q "^  FAIL " "$PREFLIGHT_LOG"; then
    echo "ABORT: registry.py does not hold the expected 8 scenarios — see $PREFLIGHT_LOG" >&2
    exit 1
fi

# ----------------------------------------------------------------------
# The sweep.
# ----------------------------------------------------------------------
echo
echo "=== arms: $ARMS, $TRIALS trials/scenario, 8 scenarios (3 single + 5 fleet) ==="
echo

echo "=== single-robot: research_harness.py --arms $ARMS --scenarios all --trials $TRIALS ==="
python3 scenarios/research_harness.py \
    --arms "$ARMS" --scenarios all --trials "$TRIALS" \
    2>&1 | tee "$SINGLE_LOG"
SINGLE_STATUS=${PIPESTATUS[0]}

echo
echo "=== fleet: fleet_harness.py --arms $ARMS --scenarios all --trials $TRIALS ==="
python3 scenarios/fleet_harness.py \
    --arms "$ARMS" --scenarios all --trials "$TRIALS" \
    2>&1 | tee "$FLEET_LOG"
FLEET_STATUS=${PIPESTATUS[0]}

# Both harnesses print their own results path as "... -> <path>" on their
# last line; pull it back out rather than reconstructing run_id ourselves.
SINGLE_RESULTS="$(grep -m1 -- '-> ' "$SINGLE_LOG" | sed -E 's/.*-> //')"
FLEET_RESULTS="$(grep -m1 -- '-> ' "$FLEET_LOG" | sed -E 's/.*-> //')"

{
    echo "trials per scenario:  $TRIALS"
    echo "single-robot harness: exit=$SINGLE_STATUS results=${SINGLE_RESULTS:-NONE}"
    echo "fleet harness:        exit=$FLEET_STATUS results=${FLEET_RESULTS:-NONE}"
    echo

    if [ -n "$SINGLE_RESULTS" ] && [ -f "$SINGLE_RESULTS" ]; then
        echo "--- single-robot accuracy table (3 scenarios) ---"
        python3 scenarios/analyze.py "$SINGLE_RESULTS"
        echo
    else
        echo "single-robot: no results.jsonl found -- see $SINGLE_LOG"
        echo
    fi

    if [ -n "$FLEET_RESULTS" ] && [ -f "$FLEET_RESULTS" ]; then
        echo "--- fleet accuracy table (5 scenarios) ---"
        python3 scenarios/analyze.py "$FLEET_RESULTS"
    else
        echo "fleet: no results.jsonl found -- see $FLEET_LOG"
    fi
} 2>&1 | tee "$SUMMARY_LOG"

ELAPSED=$((SECONDS - START_TS))
echo
echo "done in ${ELAPSED}s. logs and tables under: $LOG_DIR"
echo "  $PREFLIGHT_LOG"
echo "  $SINGLE_LOG"
echo "  $FLEET_LOG"
echo "  $SUMMARY_LOG"

if [ "$SINGLE_STATUS" -ne 0 ] || [ "$FLEET_STATUS" -ne 0 ]; then
    echo "WARNING: at least one harness exited non-zero -- check the logs above." >&2
    exit 1
fi
