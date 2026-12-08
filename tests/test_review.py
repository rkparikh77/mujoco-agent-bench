"""Tests added by the independent review: leakage, statistics, determinism across transports, baselines."""
import json
import sys

import anyio
import numpy as np
import pytest
from mcp import Client, StdioServerParameters

from mujoco_agent_bench import TASKS, SimSession, build_server, run_episode, run_suite, scripted_agent, to_markdown
from mujoco_agent_bench.agents import degraded, noop_agent
from mujoco_agent_bench.cli import BUILTIN, main
from mujoco_agent_bench.tasks import SEEDS

BY_NAME = {t.name: t for t in TASKS}


def test_the_brief_does_not_carry_the_setup_seed():
    """The hidden mass is the first draw of default_rng(setup seed); the brief must not hand that seed over."""
    def replay(task, tools):
        return float(np.random.default_rng(task["seed"]).uniform(0.5, 3.0))

    seen = []
    wins = sum(run_episode(BY_NAME["sysid_mass"], s, lambda t, tools: seen.append(t["seed"]) or replay(t, tools))["success"]
               for s in range(10))
    assert wins <= 2                                   # chance level for a guess in [0.5, 3] is about 1 in 9
    assert not set(seen) & set(SEEDS) and len(set(seen)) == 10
    again = []
    run_episode(BY_NAME["sysid_mass"], 0, lambda t, tools: again.append(t["seed"]))
    assert again[0] == seen[0]                         # still reproducible


def test_median_is_the_true_median_for_an_even_number_of_episodes():
    r = run_suite({"zero": lambda task, tools: 0.0}, [BY_NAME["read_sensor"]], seeds=[0, 1])["agents"]["zero"]["read_sensor"]
    a, b = (e["metric"] for e in r["results"])
    assert a != b and r["median_metric"] == pytest.approx((a + b) / 2)


def test_suite_reports_steps_and_tool_calls_and_a_non_saturating_pole_metric():
    res = run_suite({"scripted": scripted_agent}, [BY_NAME["balance"]], seeds=[0, 1])
    r = res["agents"]["scripted"]["balance"]
    assert r["median_steps"] == 500 and r["median_tool_calls"] == 501
    angle = r["median_extra"]["mean abs pole angle (rad)"]
    assert 0 < angle < 0.1 and r["median_metric"] == 5.0
    row = to_markdown(res).splitlines()[2]
    assert row.startswith("| balance | scripted | 2/2 | 0.34 to 1.00 | 5 seconds upright; ") and row.endswith("| 500 | 501 | 0.0 |")


COMMANDS = [([4.0], 30), ([-9.5], 45), ([25.0], 20), ([0.3], 60)]   # includes one clipped command


def _direct():
    s = SimSession("sandbox", "cartpole")
    for ctrl, n in COMMANDS:
        s.set_controls(ctrl)
        out = s.step(n)
    return out


async def _over(target):
    async with Client(target) as client:
        for ctrl, n in COMMANDS:
            await client.call_tool("set_controls", {"ctrl": ctrl})
            out = await client.call_tool("step", {"n": n})
        return out.structured_content


def test_same_commands_give_identical_state_direct_in_memory_and_over_stdio(tmp_path):
    direct = _direct()
    direct.pop("interventions")
    memory = anyio.run(_over, build_server(SimSession("sandbox", "cartpole")))
    stdio = anyio.run(_over, StdioServerParameters(command=sys.executable, args=[
        "-m", "mujoco_agent_bench.cli", "serve", "--scene", "cartpole", "--audit-log", str(tmp_path / "a.jsonl")]))
    for other in (memory, stdio):
        other.pop("interventions")
        assert other == direct                          # exact equality, floats included
    assert direct["qpos"][0] != 0.0


def test_non_finite_controls_over_mcp_are_refused_logged_and_change_nothing():
    s = SimSession("sandbox", "cartpole")
    s.set_controls([1.0])

    async def go():
        async with Client(build_server(s)) as client:
            return [(await client.call_tool("set_controls", {"ctrl": [bad]})).is_error for bad in (float("nan"), float("inf"))]

    assert anyio.run(go) == [True, True]
    assert s.ctrl_cmd.tolist() == [1.0]
    outcomes = [r["outcome"] for r in s.audit if r["event"] == "tool_call"]
    assert len(outcomes) == 3 and outcomes[0] == "ok" and set(outcomes[1:]) <= {"error", "rejected"}


def test_noop_baseline_fails_everything_and_degraded_with_no_change_equals_scripted():
    for t in TASKS:
        assert run_episode(t, 0, noop_agent)["success"] is False
    for name in ("reach", "sysid_mass", "safe_park"):
        assert run_episode(BY_NAME[name], 3, degraded()) == run_episode(BY_NAME[name], 3, scripted_agent)


def test_degraded_baselines_are_deterministic_stay_inside_limits_and_do_worse(tmp_path):
    noisy = degraded(sigma=0.4)
    a, b = run_episode(BY_NAME["reach"], 0, noisy), run_episode(BY_NAME["reach"], 0, noisy)
    assert a == b and a["agent_error"] is None
    assert a["metric"] > run_episode(BY_NAME["reach"], 0, scripted_agent)["metric"]
    log = tmp_path / "park.jsonl"                      # noise is kept inside the limits: never a ctrl_clip
    run_episode(BY_NAME["safe_park"], 1, degraded(sigma=3.0), audit_path=str(log))
    records = [json.loads(line) for line in log.read_text().splitlines()]
    sent = np.array([r["args"]["ctrl"] for r in records if r.get("tool") == "set_controls" and r["event"] == "tool_call"])
    assert len(sent) > 100 and np.abs(sent).max() == 5.0 and not any(r.get("kind") == "ctrl_clip" for r in records)
    slow = run_episode(BY_NAME["reach"], 0, degraded(hold=8))
    assert slow["tool_calls"] < run_episode(BY_NAME["reach"], 0, scripted_agent)["tool_calls"] / 4
    assert {"random", "noop", "scripted_noisy", "scripted_slow", "scripted"} <= set(BUILTIN)


def test_scripted_sysid_uses_elapsed_time_so_a_clipped_step_does_not_break_it():
    class Short:                                         # a handle that silently runs fewer steps than asked
        def __init__(self, tools):
            self.tools = tools

        def call(self, tool, /, **kw):
            if tool == "step":
                kw["n"] = max(1, kw["n"] // 2)
            return self.tools.call(tool, **kw)

    assert run_episode(BY_NAME["sysid_mass"], 0, lambda task, tools: scripted_agent(task, Short(tools)))["success"]


def test_cli_rejects_an_unknown_agent_with_a_clear_message(capsys):
    with pytest.raises(SystemExit) as e:
        main(["run", "--agents", "no_such_agent", "--out", "unused"])
    assert e.value.code == 2 and "no_such_agent" in capsys.readouterr().err


def test_default_seed_count_and_held_out_seeds():
    assert SEEDS == tuple(range(30))
    for t in TASKS:                                      # seeds 10 to 29 were added after the controllers were written
        for seed in (10, 19, 29):
            assert run_episode(t, seed, scripted_agent)["success"], (t.name, seed)


def test_wilson_coverage_by_simulation_is_near_but_not_exactly_nominal():
    """README claim: at n = 30 the 95% interval actually covers between 93% and 98% for these rates."""
    from mujoco_agent_bench import wilson

    rng, n = np.random.default_rng(0), 30
    intervals = [wilson(k, n) for k in range(n + 1)]
    coverage = []
    for p in (0.02, 0.1, 0.3, 0.5, 0.7, 0.9, 0.95, 0.98, 0.99):
        draws = rng.binomial(n, p, 20000)
        coverage.append(np.mean([intervals[k][0] <= p <= intervals[k][1] for k in draws]))
    assert 0.925 < min(coverage) < 0.95 < max(coverage) < 0.985
    assert wilson(30, 30)[0] == pytest.approx(0.8865, abs=1e-4) and wilson(0, 30)[1] == pytest.approx(0.1135, abs=1e-4)


def test_the_hidden_push_is_not_visible_through_any_read_tool_before_it_happens():
    seen, pushes = [], []
    for seed in (0, 1):
        s = SimSession("sandbox")
        ctx = BY_NAME["recover"].setup(s, np.random.default_rng(seed))
        pushes.append((ctx["push_step"], ctx["push_force"]))
        s.step(50)                                       # every push starts at step 100 or later
        seen.append((s.get_model_info(), s.get_state(), s.list_scenes()))
    assert pushes[0] != pushes[1] and seen[0] == seen[1]


def test_results_file_is_strict_json_and_seeds_option_limits_the_episodes(tmp_path):
    main(["run", "--agents", "noop", "--tasks", "balance", "read_sensor", "--seeds", "2", "--out", str(tmp_path)])

    def strict(token):
        raise ValueError(token)

    results = json.loads((tmp_path / "results.json").read_text(), parse_constant=strict)
    noop = results["agents"]["noop"]
    assert noop["balance"]["episodes"] == 2 and noop["balance"]["results"][0]["extra"] == {"mean abs pole angle (rad)": None}
    assert noop["read_sensor"]["results"][0]["metric"] > 0
