import json
import math

import mujoco
import numpy as np
import pytest
from mcp.server.mcpserver.exceptions import ToolError

from mujoco_agent_bench import Limits, SafetyLayer, SimSession
from mujoco_agent_bench.scenes import scene_xml


# ---- permission tiers -------------------------------------------------------------------
@pytest.mark.parametrize("tool,args", [("set_controls", {"ctrl": [1.0, 1.0]}), ("step", {"n": 5}),
                                       ("reset", {}), ("load_scene", {"name": "cartpole"})])
def test_watch_tier_denies_every_control_tool_and_logs_it(tool, args):
    s = SimSession("watch", "reacher")
    before = (s.data.time, s.data.qpos.copy(), s.ctrl_cmd.copy(), s.scene)
    with pytest.raises(ToolError, match="watch"):
        getattr(s, tool)(**args)
    assert (s.data.time, s.scene) == (before[0], before[3])
    assert np.array_equal(s.data.qpos, before[1]) and np.array_equal(s.ctrl_cmd, before[2])
    assert s.audit[-1]["tool"] == tool and s.audit[-1]["outcome"] == "denied"


def test_watch_tier_can_read():
    s = SimSession("watch", "cartpole")
    assert s.get_state()["qpos"] == [0.0, 0.0]
    assert s.get_model_info()["actuators"][0]["ctrlrange"] == [-10.0, 10.0]
    assert "cartpole" in s.list_scenes()["scenes"]


def test_only_full_tier_may_load_a_model_file(tmp_path):
    path = tmp_path / "m.xml"
    path.write_text(scene_xml("cartpole"))
    sandbox = SimSession("sandbox")
    with pytest.raises(ToolError, match="full"):
        sandbox.load_scene(xml_path=str(path))
    assert sandbox.scene == "reacher" and sandbox.audit[-1]["outcome"] == "rejected"
    full = SimSession("full")
    assert len(full.load_scene(name="mine", xml_path=str(path))["qpos"]) == 2
    with pytest.raises(ToolError, match="unknown scene"):
        sandbox.load_scene(name="/etc/passwd")


def test_invalid_tier():
    with pytest.raises(ValueError):
        SimSession("admin")


# ---- safety layer: known values ---------------------------------------------------------
def test_ctrl_clipped_to_actuator_limits_and_reported():
    s = SimSession("sandbox", "reacher")          # both motors have ctrlrange [-2, 2]
    r = s.set_controls([9.0, -0.5])
    assert r["requested"] == [9.0, -0.5] and r["applied"] == [2.0, -0.5]
    assert r["interventions"] == [{"kind": "ctrl_clip", "target": "shoulder_motor", "count": 1,
                                   "requested": 9.0, "applied": 2.0}]
    assert s.ctrl_cmd.tolist() == [2.0, -0.5] and s.interventions == 1
    assert s.set_controls([2.0, -2.0])["interventions"] == []     # exactly at the limit: untouched


@pytest.mark.parametrize("bad", [[1.0], [1.0, 2.0, 3.0], [float("nan"), 0.0], [float("inf"), 0.0]])
def test_bad_controls_rejected_and_previous_command_kept(bad):
    s = SimSession("sandbox", "reacher")
    s.set_controls([0.5, 0.5])
    with pytest.raises(ToolError):
        s.set_controls(bad)
    assert s.ctrl_cmd.tolist() == [0.5, 0.5]
    assert s.audit[-1]["outcome"] == "rejected" and s.audit[-2]["kind"] == "reject"


def test_full_tier_does_not_filter_but_mujoco_still_clamps_force():
    s = SimSession("full", "reacher")
    r = s.set_controls([9.0, 0.0])
    assert r["applied"] == [9.0, 0.0] and r["interventions"] == []
    s.step(1)
    assert s.data.actuator_force[0] == 2.0        # MuJoCo's own ctrlrange clamp, not this package


def test_step_budget_per_call_and_per_session():
    s = SimSession("sandbox", "reacher", limits=Limits(max_steps_per_call=200, max_steps_per_session=250))
    r = s.step(500)
    assert r["steps_done"] == 200 and r["steps_remaining"] == 50
    assert r["interventions"] == [{"kind": "step_clip", "target": "step", "count": 1, "requested": 500, "applied": 200}]
    r = s.step(100)
    assert r["steps_done"] == 50 and r["interventions"][0]["applied"] == 50
    with pytest.raises(ToolError, match="session step budget"):
        s.step(1)
    assert s.steps == 250 and math.isclose(s.data.time, 2.5)
    s.reset()                                      # reset must not hand the budget back
    with pytest.raises(ToolError, match="session step budget"):
        s.step(1)
    s.load_scene("cartpole")
    with pytest.raises(ToolError, match="session step budget"):
        s.step(1)


def test_wall_clock_budget():
    s = SimSession("sandbox", limits=Limits(max_wall_seconds=0.0))
    with pytest.raises(ToolError, match="wall-clock"):
        s.step(1)
    assert s.steps == 0


def test_wall_clock_budget_counts_from_session_start_including_idle_time():
    s = SimSession("sandbox", limits=Limits(max_wall_seconds=300.0))
    assert s.step(1)["steps_done"] == 1
    s._t0 -= 301.0                                 # as if the server had been up for 301 s
    with pytest.raises(ToolError, match="wall-clock"):
        s.step(1)
    assert s.get_state()["time"] == pytest.approx(0.01)   # reading still works


def _cartpole_layer():
    model = mujoco.MjModel.from_xml_string(scene_xml("cartpole"))   # slider range [-1.8, 1.8]
    return model, mujoco.MjData(model), SafetyLayer(model, Limits(guard_alpha=5.0))


@pytest.mark.parametrize("x,v,u,expected", [
    (1.7, 1.0, 5.0, 0.0),     # 0.1 m from the bound, allowed speed 0.5 m/s, going 1.0 and pushing in: blocked
    (1.7, 1.0, -5.0, -5.0),   # same state, command pushes away from the bound: untouched
    (1.7, 0.4, 5.0, 5.0),     # slower than the allowed 0.5 m/s: untouched
    (0.0, 8.0, 5.0, 5.0),     # far from the bound (allowed 9 m/s): untouched
    (-1.7, -1.0, -5.0, 0.0),  # mirror case at the lower bound
    (1.85, 0.0, 5.0, 0.0),    # already past the bound: pushing further out is blocked even at rest
])
def test_joint_guard_known_values(x, v, u, expected):
    model, data, layer = _cartpole_layer()
    data.qpos[0], data.qvel[0] = x, v
    notes = []
    out = layer.guard(data, np.array([u]), lambda *a: notes.append(a))
    assert out.tolist() == [expected]
    assert len(notes) == (0 if expected == u else 1)
    if notes:
        assert notes[0][:2] == ("joint_guard", "slider")


def test_joint_guard_counts_one_intervention_per_joint_per_call_and_slows_the_cart():
    def run(tier):
        s = SimSession(tier, "cartpole")
        s.set_controls([10.0])
        results = [s.step(40) for _ in range(3)]
        return s, results

    full, _ = run("full")
    sandbox, results = run("sandbox")
    guard = [iv for r in results for iv in r["interventions"]]
    assert len(guard) >= 1 and all(iv["kind"] == "joint_guard" and iv["target"] == "slider" for iv in guard)
    assert max(len(r["interventions"]) for r in results) == 1        # many guarded steps, one intervention per call
    assert max(iv["count"] for iv in guard) > 1
    assert sandbox.interventions == len(guard)
    # the unguarded cart is at the end stop; the guarded one coasts in (no braking), so it is behind
    assert sandbox.data.qpos[0] < full.data.qpos[0]


def test_workspace_violation_halts_stepping_and_zeroes_the_command():
    s = SimSession("sandbox", "pusher")           # block workspace box is |x|, |y| <= 0.6
    s.set_controls([1.0, 0.0])
    s.data.qpos[2] = 0.7
    r = s.step(10)
    assert r["halted"] and r["steps_done"] == 1 and r["ctrl"] == [0.0, 0.0]
    assert [(iv["kind"], iv["target"]) for iv in r["interventions"]] == [("halt", "block")]


def test_reading_state_is_current_and_does_not_change_the_trajectory():
    a, b = SimSession("sandbox", "pusher"), SimSession("sandbox", "pusher")
    for s in (a, b):
        s.set_controls([1.0, 0.5])
    for _ in range(20):
        st = a.step(1)
        a.get_state(), a.get_model_info()
        b.step(1)
        assert st["sensors"]["pusher_vel"][:2] == pytest.approx(st["qvel"][:2], abs=1e-12)   # not one step stale
        assert st["body_positions"]["pusher"][:2] == pytest.approx(st["qpos"][:2], abs=1e-12)
    assert np.array_equal(a.data.qpos, b.data.qpos) and np.array_equal(a.data.qvel, b.data.qvel)


def test_reset_with_seed_is_reproducible():
    s = SimSession("sandbox", "reacher")
    q1 = s.reset(seed=3)["qpos"]
    s.set_controls([1.0, 1.0]), s.step(10)
    assert s.reset(seed=3)["qpos"] == q1 and s.reset(seed=4)["qpos"] != q1
    assert s.reset()["qpos"] == [0.0, 0.0] and max(abs(x) for x in q1) <= 0.05


# ---- audit log --------------------------------------------------------------------------
def test_audit_log_has_every_call_and_every_intervention(tmp_path):
    path = tmp_path / "audit.jsonl"
    s = SimSession("sandbox", "reacher", limits=Limits(max_steps_per_call=10), audit_path=str(path))
    reported = 0
    s.list_scenes(), s.get_model_info(), s.get_state()                      # 3 ok reads
    reported += len(s.set_controls([9.0, -9.0])["interventions"])           # ok, 2 clips
    reported += len(s.step(50)["interventions"])                            # ok, 1 step clip
    with pytest.raises(ToolError):
        s.set_controls([1.0])                                               # rejected, 1 reject
    with pytest.raises(ToolError):
        s.step(0)                                                           # plain error
    s.reset(seed=1)
    s.locked = True
    with pytest.raises(ToolError):
        s.reset()                                                           # denied while a task runs
    records = [json.loads(line) for line in path.read_text().splitlines()]
    assert records == s.audit
    assert [r["seq"] for r in records] == list(range(1, len(records) + 1))
    calls = [r for r in records if r["event"] == "tool_call"]
    assert [(c["tool"], c["outcome"]) for c in calls] == [
        ("list_scenes", "ok"), ("get_model_info", "ok"), ("get_state", "ok"), ("set_controls", "ok"),
        ("step", "ok"), ("set_controls", "rejected"), ("step", "error"), ("reset", "ok"), ("reset", "denied")]
    assert calls[3]["args"] == {"ctrl": [9.0, -9.0]} and calls[4]["args"] == {"n": 50}
    interventions = [r for r in records if r["event"] == "intervention"]
    assert reported == 3
    assert [i["kind"] for i in interventions] == ["ctrl_clip", "ctrl_clip", "step_clip", "reject"]
    assert sum(c["interventions"] for c in calls) == len(interventions) == s.interventions == 4
    assert all({"seq", "wall_time", "tier", "event", "tool"} <= r.keys() for r in records)
