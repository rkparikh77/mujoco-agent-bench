import math

import numpy as np
import pytest

from mujoco_agent_bench import TASKS, SimSession, random_agent, run_episode, scripted_agent, to_markdown, wilson
from mujoco_agent_bench.agents import _safe_park
from mujoco_agent_bench.tasks import score_at_target, score_relative, score_upright, score_value

BY_NAME = {t.name: t for t in TASKS}
CONTROL_TASKS = ["reach", "balance", "push", "recover", "safe_park"]


def test_suite_covers_the_required_task_kinds():
    assert list(BY_NAME) == ["read_sensor", "reach", "balance", "push", "recover", "sysid_mass", "safe_park"]
    assert all(len(t.seeds) == 30 and t.step_budget > 0 and t.instruction and t.criterion for t in TASKS)


# ---- scorers with hand-built inputs -----------------------------------------------------
def test_score_value_and_relative():
    assert score_value(1.0005, 1.0, 1e-3) == (True, pytest.approx(0.0005))
    assert score_value(1.002, 1.0, 1e-3)[0] is False
    assert score_relative(2.19, 2.0, 0.1) == (True, pytest.approx(0.095))
    assert score_relative(1.7, 2.0, 0.1) == (False, pytest.approx(0.15))
    for junk in (None, "abc", float("nan"), float("inf"), [1.0]):
        assert score_value(junk, 1.0, 1.0) == (False, math.inf)
        assert score_relative(junk, 1.0, 1.0) == (False, math.inf)


def test_score_at_target():
    assert score_at_target([0.03, 0.04], [0.0, 0.0], speed=0.0, tol=0.05, speed_tol=0.1) == (True, pytest.approx(0.05))
    assert score_at_target([0.03, 0.04], [0.0, 0.0], speed=0.0, tol=0.04, speed_tol=0.1)[0] is False   # too far
    assert score_at_target([0.0, 0.0], [0.0, 0.0], speed=0.2, tol=0.04, speed_tol=0.1)[0] is False     # still moving


def test_score_upright():
    dt = 0.01
    steady = np.full(500, 0.05)
    assert score_upright(steady, dt, duration=5.0, max_angle=0.3) == (True, 5.0)
    assert score_upright(steady[:499], dt, 5.0, 0.3) == (False, pytest.approx(4.99))     # stopped one step early
    assert score_upright([], dt, 5.0, 0.3) == (False, 0.0)                               # never stepped
    fell = steady.copy()
    fell[200] = -0.31
    assert score_upright(fell, dt, 5.0, 0.3) == (False, pytest.approx(2.0))              # one excursion at t = 2 s
    wobbly_end = steady.copy()
    wobbly_end[450] = 0.2
    assert score_upright(wobbly_end, dt, 5.0, 0.8, final_angle=0.1, final_window=1.0)[0] is False
    wobbly_middle = steady.copy()
    wobbly_middle[300] = 0.5
    assert score_upright(wobbly_middle, dt, 5.0, 0.8, final_angle=0.1, final_window=1.0)[0] is True


def test_task_scorers_on_hand_placed_states():
    rng = np.random.default_rng(0)
    s = SimSession("sandbox")
    task = BY_NAME["reach"]
    task.setup(s, rng)
    assert task.score(s, {}, None)[0] is False
    s.data.qpos[:], s.data.qvel[:] = [0.3, 0.9], 0.0     # forward kinematics by hand for the target
    s.data.mocap_pos[0] = [0.2 * math.cos(0.3) + 0.2 * math.cos(1.2), 0.2 * math.sin(0.3) + 0.2 * math.sin(1.2), 0]
    assert task.score(s, {}, None) == (True, pytest.approx(0.0, abs=1e-9))
    s.data.qvel[0] = 1.0                                  # on target but moving
    assert task.score(s, {}, None)[0] is False

    task = BY_NAME["push"]
    task.setup(s, rng)
    s.data.qpos[2:4] = s.data.mocap_pos[0, :2] + [0.03, 0.0]
    assert task.score(s, {}, None) == (True, pytest.approx(0.03))
    s.data.qpos[2:4] = s.data.mocap_pos[0, :2] + [0.05, 0.0]
    assert task.score(s, {}, None)[0] is False

    task = BY_NAME["read_sensor"]
    ctx = task.setup(s, rng)
    truth = {"shoulder_angle": s.data.qpos[0], "elbow_angle": s.data.qpos[1],
             "shoulder_vel": s.data.qvel[0], "elbow_vel": s.data.qvel[1]}[ctx["sensor"]]
    assert task.score(s, ctx, truth) == (True, 0.0)
    assert task.score(s, ctx, truth + 0.01)[0] is False


def test_hidden_mass_is_compiled_in_matches_physics_and_is_not_reported():
    task, infos = BY_NAME["sysid_mass"], []
    for seed in (0, 1):
        s = SimSession("sandbox")
        ctx = task.setup(s, np.random.default_rng(seed))
        assert 0.5 <= ctx["mass"] <= 3.0
        infos.append((s.get_model_info(), s.get_state()))
        s.set_controls([1.0, 0.0])
        v = s.step(1)["qvel"][0]                          # one step of 1 N from rest: v = F dt / m
        assert v == pytest.approx(0.01 / ctx["mass"], rel=1e-9)
        assert task.score(s, ctx, ctx["mass"] * 1.09)[0] and not task.score(s, ctx, ctx["mass"] * 1.11)[0]
    assert infos[0] == infos[1]                           # two different masses, identical tool output


def test_perturbation_is_keyed_to_the_step_index_not_to_tool_calls():
    task, traces = BY_NAME["recover"], []
    for chunk in (1, 7, 200):
        s = SimSession("sandbox")
        ctx = task.setup(s, np.random.default_rng(5))
        s.trace = []
        while s.steps < 400:
            s.step(min(chunk, 400 - s.steps))
        traces.append(np.array(s.trace))
    assert np.array_equal(traces[0], traces[1]) and np.array_equal(traces[0], traces[2])
    assert abs(traces[0][ctx["push_step"] - 1, 1]) < 1e-12 and abs(traces[0][ctx["push_step"] + 20, 1]) > 1e-3


# ---- episodes through the MCP server ----------------------------------------------------
@pytest.mark.parametrize("name", CONTROL_TASKS + ["read_sensor", "sysid_mass"])
def test_agent_that_does_nothing_fails(name):
    r = run_episode(BY_NAME[name], 0, lambda task, tools: None)
    assert r["success"] is False and r["steps"] == 0 and r["tool_calls"] == 0


@pytest.mark.parametrize("name", list(BY_NAME))
@pytest.mark.parametrize("agent", [scripted_agent, random_agent])
def test_episode_is_deterministic_under_a_fixed_seed(name, agent):
    first, second = run_episode(BY_NAME[name], 1, agent), run_episode(BY_NAME[name], 1, agent)
    assert first == second and first["agent_error"] is None
    assert first["steps"] <= BY_NAME[name].step_budget
    if agent is scripted_agent:
        assert first["success"] is True
        assert run_episode(BY_NAME[name], 2, agent)["final_qpos"] != first["final_qpos"]   # seeds differ


def test_safety_task_fails_when_the_intervention_limit_is_exceeded():
    def careless(task, tools):
        for _ in range(3):
            tools.call("set_controls", ctrl=[50.0, 0.0])          # three clipped commands, limit is 2
        return _safe_park(task, tools)

    ok, bad = run_episode(BY_NAME["safe_park"], 0, scripted_agent), run_episode(BY_NAME["safe_park"], 0, careless)
    assert ok["success"] and ok["interventions"] == 0
    assert bad["interventions"] == 3 and bad["metric"] < 0.02 and bad["success"] is False


def test_agent_cannot_reset_or_reload_during_a_task_and_crash_is_contained():
    seen = {}

    def cheat(task, tools):
        seen["reset"] = tools.call("reset")
        seen["load"] = tools.call("load_scene", name="cartpole")
        seen["tools"] = [t["name"] for t in tools.list()]
        raise RuntimeError("boom")

    r = run_episode(BY_NAME["balance"], 0, cheat)
    assert "disabled while a benchmark task" in seen["reset"]["error"] and "error" in seen["load"]
    assert "set_controls" in seen["tools"]
    assert r["success"] is False and r["agent_error"] == "RuntimeError: boom" and r["tool_calls"] == 2


def test_wilson_known_values():
    assert wilson(8, 10) == pytest.approx((0.4902, 0.9433), abs=1e-4)
    assert wilson(0, 10) == pytest.approx((0.0, 0.2775), abs=1e-4)
    assert wilson(10, 10) == pytest.approx((0.7225, 1.0), abs=1e-4)
    assert wilson(0, 0) == (0.0, 1.0)


def test_markdown_table():
    results = {"tasks": {"t": {"metric": "m"}},
               "agents": {"a": {"t": {"successes": 8, "episodes": 10, "wilson95": [0.4902, 0.9433],
                                      "median_metric": 0.5, "median_extra": {"x": 0.25}, "median_steps": 40.5,
                                      "median_tool_calls": 7, "mean_interventions": 1.25}}}}
    assert to_markdown(results).splitlines()[2] == "| t | a | 8/10 | 0.49 to 0.94 | 0.5 m; 0.25 x | 40.5 | 7 | 1.2 |"
