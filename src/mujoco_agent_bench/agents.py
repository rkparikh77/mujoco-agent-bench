"""Baseline agents that need no LLM. Both use only the MCP tools, like any other agent."""
from __future__ import annotations

import math

import numpy as np


def random_agent(task: dict, tools) -> float:
    """Floor: uniform random commands inside the actuator limits, and a random answer."""
    rng = np.random.default_rng(task["seed"])
    ranges = np.array([a["ctrlrange"] for a in tools.call("get_model_info")["actuators"]])
    remaining = tools.call("get_state")["steps_remaining"]
    while remaining > 0:
        tools.call("set_controls", ctrl=rng.uniform(ranges[:, 0], ranges[:, 1]).tolist())
        remaining = tools.call("step", n=10).get("steps_remaining", 0)
    return float(rng.uniform(0.0, 3.0))


# ---- scripted reference agents (one small controller per task) ---------------------------
def _read_sensor(task, tools):
    name = task["instruction"].split("'")[1]
    return tools.call("get_state")["sensors"][name][0]


def _reach(task, tools, l1=0.2, l2=0.2):
    st = tools.call("get_state")
    x, y, _ = st["body_positions"]["target"]
    q = np.array(st["qpos"])
    # analytic inverse kinematics of a planar 2-link arm: pick the elbow solution nearest to now
    c2 = min(1.0, max(-1.0, (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2)))
    options = []
    for q2 in (math.acos(c2), -math.acos(c2)):
        q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
        q1 = (q1 + math.pi) % (2 * math.pi) - math.pi
        if abs(q1) < 2.7:
            options.append(np.array([q1, q2]))
    goal = min(options, key=lambda g: np.abs(g - q).sum())
    while st["steps_remaining"] > 0:
        torque = 8.0 * (goal - np.array(st["qpos"])) - 0.6 * np.array(st["qvel"])
        tools.call("set_controls", ctrl=np.clip(torque, -2, 2).tolist())
        st = tools.call("step", n=5)


def _balance(task, tools):
    st = tools.call("get_state")
    while st["steps_remaining"] > 0:
        (x, th), (v, w) = st["qpos"], st["qvel"]
        force = 2.0 * x + 4.0 * v + 40.0 * th + 8.0 * w
        tools.call("set_controls", ctrl=[float(np.clip(force, -10, 10))])
        st = tools.call("step", n=2)


def _pd(tools, st, target, kp=30.0, kd=11.0, limit=4.0):
    """Drive the pusher toward `target` with a force-limited PD law."""
    force = kp * (np.asarray(target) - np.array(st["qpos"][:2])) - kd * np.array(st["qvel"][:2])
    tools.call("set_controls", ctrl=np.clip(force, -limit, limit).tolist())


def _push(task, tools, gap=0.07):
    st = tools.call("get_state")
    while st["steps_remaining"] > 0:
        p, b = np.array(st["qpos"][:2]), np.array(st["body_positions"]["block"][:2])
        to_goal = np.array(st["body_positions"]["goal"][:2]) - b
        dist = np.linalg.norm(to_goal)
        d = to_goal / max(dist, 1e-9)
        perp = np.array([-d[1], d[0]])
        along, side = (p - b) @ d, (p - b) @ perp
        clear = math.copysign(0.14, side)                # lateral offset that clears the block
        if dist < 0.015:
            target = p                                   # done: stop where we are
        elif along < -0.05 and abs(side) < 0.015:
            target = b + d * (min(dist, 0.04) - gap)     # behind the block and lined up: push
        elif along < -0.05:
            target = b - d * (gap + 0.03)                # behind: line up at the staging point
        elif abs(side) < 0.11:
            target = b + along * d + clear * perp        # in front of the block: step sideways first
        else:
            target = b - d * (gap + 0.03) + clear * perp  # then move back past it
        _pd(tools, st, np.clip(target, -0.45, 0.45))
        st = tools.call("step", n=5)


def _sysid_mass(task, tools, force=1.0, n=20):
    dt = tools.call("get_model_info")["timestep"]
    tools.call("set_controls", ctrl=[force, 0.0])
    speed = tools.call("step", n=n)["qvel"][0]
    tools.call("set_controls", ctrl=[0.0, 0.0])
    return force * n * dt / speed     # constant force from rest: m = F t / v


def _safe_park(task, tools):
    st = tools.call("get_state")
    goal = st["body_positions"]["goal"][:2]
    while st["steps_remaining"] > 0:
        _pd(tools, st, goal, kp=20.0, kd=9.0)   # gentle gains, force kept inside the limits
        st = tools.call("step", n=5)


_SCRIPTS = {"read_sensor": _read_sensor, "reach": _reach, "balance": _balance, "recover": _balance,
            "push": _push, "sysid_mass": _sysid_mass, "safe_park": _safe_park}


def scripted_agent(task: dict, tools):
    """Reference: a hand-written controller per task (PD, analytic IK, or a push heuristic)."""
    return _SCRIPTS[task["name"]](task, tools)
