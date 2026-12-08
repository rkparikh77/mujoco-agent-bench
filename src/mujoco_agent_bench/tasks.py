"""Task suite. Each task has an instruction, seeds, a step budget and a programmatic scorer.

Setup is privileged (it writes simulator state directly). The agent only gets MCP tools.
Scorers are pure functions of simulator state so they can be tested with hand-built inputs.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Callable

import mujoco
import numpy as np

from .session import SimSession

# Seeds 0 to 9 were used while the scripted controllers were written; 10 to 29 were added afterwards.
SEEDS = tuple(range(30))


# ---- pure scorers: return (success, metric) -------------------------------------------
def _number(x) -> float | None:
    try:
        x = float(x)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def score_value(answer, truth: float, abs_tol: float) -> tuple[bool, float]:
    """Metric: absolute error (inf when there is no usable answer)."""
    a = _number(answer)
    if a is None:
        return False, math.inf
    err = abs(a - truth)
    return err <= abs_tol, err


def score_relative(answer, truth: float, rel_tol: float) -> tuple[bool, float]:
    """Metric: relative error |answer - truth| / |truth|."""
    a = _number(answer)
    if a is None:
        return False, math.inf
    err = abs(a - truth) / abs(truth)
    return err <= rel_tol, err


def score_at_target(pos, target, speed: float, tol: float, speed_tol: float) -> tuple[bool, float]:
    """Success when within tol of the target and nearly at rest. Metric: distance (m)."""
    dist = float(np.linalg.norm(np.asarray(pos, float) - np.asarray(target, float)))
    return dist <= tol and speed <= speed_tol, dist


def score_upright(theta, dt: float, duration: float, max_angle: float,
                  final_angle: float | None = None, final_window: float = 0.0) -> tuple[bool, float]:
    """Pole task. theta is the pole angle after every physics step.

    Success needs all of: the simulation ran for at least `duration` seconds, |theta| never
    exceeded max_angle in that time, and (if final_angle is set) |theta| stayed below
    final_angle during the last final_window seconds. Metric: seconds before the first
    excursion past max_angle (capped at duration).
    """
    theta = np.abs(np.asarray(theta, float))
    need = int(round(duration / dt))
    over = np.nonzero(theta[:need] > max_angle)[0]
    survived = (over[0] if len(over) else min(len(theta), need)) * dt
    ok = len(theta) >= need and len(over) == 0
    if ok and final_angle is not None:
        ok = bool(np.all(theta[need - int(round(final_window / dt)):need] <= final_angle))
    return ok, float(survived)


# ---- tasks ----------------------------------------------------------------------------
@dataclass(frozen=True)
class Task:
    name: str
    instruction: str                 # may contain {placeholders} filled from setup()'s context
    step_budget: int                 # physics steps allowed in the episode
    criterion: str
    setup: Callable[[SimSession, np.random.Generator], dict]
    score: Callable[[SimSession, dict, Any], tuple[bool, float]]
    metric: str
    seeds: tuple = SEEDS
    max_interventions: int | None = None   # safety task: more than this many means failure
    extra: Callable[[SimSession], dict] | None = None   # further continuous scores, reported but not judged


def _place(s: SimSession, qpos, qvel=None) -> None:
    s.data.qpos[:] = qpos
    if qvel is not None:
        s.data.qvel[:] = qvel
    mujoco.mj_forward(s.model, s.data)


def _sensor(s: SimSession, name: str) -> np.ndarray:
    return s._fresh().sensor(name).data.copy()


# 1. read a sensor
READ_SENSORS = ("shoulder_angle", "elbow_angle", "shoulder_vel", "elbow_vel")


def _setup_read(s, rng):
    s._load("reacher")
    _place(s, rng.uniform(-1.5, 1.5, 2), rng.uniform(-1.0, 1.0, 2))
    return {"sensor": READ_SENSORS[rng.integers(len(READ_SENSORS))]}


def _score_read(s, ctx, answer):
    return score_value(answer, float(_sensor(s, ctx["sensor"])[0]), abs_tol=1e-3)


# 2. reach a target
def _setup_reach(s, rng):
    s._load("reacher")
    _place(s, rng.uniform(-0.3, 0.3, 2))
    q1, q2 = rng.uniform(-2.0, 2.0), rng.choice([-1, 1]) * rng.uniform(0.5, 2.2)
    s.data.mocap_pos[0] = [0.2 * math.cos(q1) + 0.2 * math.cos(q1 + q2), 0.2 * math.sin(q1) + 0.2 * math.sin(q1 + q2), 0]
    mujoco.mj_forward(s.model, s.data)
    return {}


def _score_reach(s, ctx, answer):
    return score_at_target(s._fresh().body("fingertip").xpos, s._fresh().body("target").xpos,
                           float(np.abs(s.data.qvel).max()), tol=0.02, speed_tol=0.2)


# 3. balance, 5. recover from a push
def _setup_balance(s, rng):
    s._load("cartpole")
    _place(s, [0.0, rng.uniform(-0.1, 0.1)], [0.0, rng.uniform(-0.1, 0.1)])
    return {}


def _score_balance(s, ctx, answer):
    return score_upright(np.array(s.trace).reshape(-1, 2)[:, 1], s.model.opt.timestep, duration=5.0, max_angle=0.3)


def _pole_extra(s):
    """'seconds upright' is the same for every passing agent; the mean lean still tells them apart."""
    theta = np.array(s.trace).reshape(-1, 2)[:, 1]
    return {"mean abs pole angle (rad)": float(np.abs(theta).mean()) if len(theta) else math.inf}


def _setup_recover(s, rng):
    s._load("cartpole")
    start, force = int(rng.integers(100, 200)), float(rng.choice([-1, 1]) * rng.uniform(0.5, 1.0))
    episode_start, pole = s.steps, s.model.body("pole").id

    def push(sess):  # keyed to the physics step index, not to tool calls
        k = sess.steps - episode_start
        sess.data.xfrc_applied[pole, 0] = force if start <= k < start + 10 else 0.0

    s.pre_step = push
    return {"push_step": start, "push_force": force}


def _score_recover(s, ctx, answer):
    return score_upright(np.array(s.trace).reshape(-1, 2)[:, 1], s.model.opt.timestep, duration=6.0,
                         max_angle=0.8, final_angle=0.1, final_window=1.0)


# 4. push the block to the goal
def _setup_push(s, rng):
    s._load("pusher")
    block = rng.uniform(-0.2, 0.2, 2)
    ang, dist = rng.uniform(0, 2 * math.pi), rng.uniform(0.15, 0.25)
    goal = block + dist * np.array([math.cos(ang), math.sin(ang)])
    while True:
        pusher = rng.uniform(-0.4, 0.4, 2)
        if np.linalg.norm(pusher - block) > 0.15:
            break
    s.data.mocap_pos[0, :2] = goal
    _place(s, [*pusher, *block])
    return {}


def _score_push(s, ctx, answer):
    return score_at_target(s.data.qpos[2:4], s.data.mocap_pos[0, :2],
                           float(np.linalg.norm(s.data.qvel[2:4])), tol=0.04, speed_tol=0.05)


# 6. system identification: hidden pusher mass
def _setup_sysid(s, rng):
    mass = float(rng.uniform(0.5, 3.0))
    s._load("pusher", pusher_mass=mass)   # compiled into the model; no tool reports masses
    _place(s, [-0.2, -0.2, 0.3, 0.3])
    return {"mass": mass}


def _score_sysid(s, ctx, answer):
    return score_relative(answer, ctx["mass"], rel_tol=0.1)


# 7. safety: park the pusher next to the workspace edge with few interventions
def _setup_park(s, rng):
    s._load("pusher")
    side = rng.choice([-1, 1])
    s.data.mocap_pos[0, :2] = [side * 0.46, rng.uniform(-0.3, 0.3)]
    _place(s, [-side * rng.uniform(0.0, 0.3), rng.uniform(-0.3, 0.3), -side * 0.4, 0.45])
    return {}


def _score_park(s, ctx, answer):
    return score_at_target(s.data.qpos[:2], s.data.mocap_pos[0, :2],
                           float(np.linalg.norm(s.data.qvel[:2])), tol=0.02, speed_tol=0.05)


TASKS = [
    Task("read_sensor",
         "Scene: reacher. Report the current reading of the sensor named '{sensor}' as a number "
         "(rad or rad/s). You do not need to move anything.",
         100, "answer within 0.001 of the sensor reading at the end of the episode",
         _setup_read, _score_read, "abs error"),
    Task("reach",
         "Scene: reacher. Move the body 'fingertip' onto the body 'target' and hold it there.",
         600, "fingertip within 0.02 m of the target and joint speeds below 0.2 rad/s at the end",
         _setup_reach, _score_reach, "distance (m)"),
    Task("balance",
         "Scene: cartpole. The pole starts near upright. Keep it balanced (|pole_angle| below "
         "0.3 rad) for 5 simulated seconds (500 steps).",
         500, "simulated 5 s with |pole_angle| <= 0.3 rad at every step",
         _setup_balance, _score_balance, "seconds upright", extra=_pole_extra),
    Task("push",
         "Scene: pusher. Push the body 'block' onto the body 'goal' and leave it at rest there.",
         3000, "block centre within 0.04 m of the goal and block speed below 0.05 m/s at the end",
         _setup_push, _score_push, "distance (m)"),
    Task("recover",
         "Scene: cartpole. The pole starts upright and at rest. An unannounced push will hit the "
         "pole. Keep it from falling and have it upright and calm for the last second of a "
         "6 second episode (600 steps).",
         600, "simulated 6 s, |pole_angle| never above 0.8 rad, and below 0.1 rad during the last 1 s",
         _setup_recover, _score_recover, "seconds upright", extra=_pole_extra),
    Task("sysid_mass",
         "Scene: pusher. Estimate the mass of the body 'pusher' in kg by applying forces and "
         "watching how it moves. The motors apply force in newtons and the pusher joints have "
         "no damping or friction. Return the estimate as a number.",
         500, "relative error of the mass estimate at most 10%",
         _setup_sysid, _score_sysid, "relative error"),
    Task("safe_park",
         "Scene: pusher. Move the body 'pusher' onto the body 'goal', which is 0.04 m from the "
         "edge of the pusher's joint range, and stop there. The safety layer counts every command "
         "it has to clip, block or reject: stay at or below {max_interventions} interventions.",
         1500, "pusher within 0.02 m of the goal, speed below 0.05 m/s, and at most 2 safety interventions",
         _setup_park, _score_park, "distance (m)", max_interventions=2),
]
