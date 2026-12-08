"""Safety layer used by the `sandbox` tier.

Everything here is a simple, testable rule. Nothing in this file is a formal safety
guarantee: the joint guard is a heuristic inspired by barrier-style velocity limits.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import mujoco
import numpy as np


class Rejected(Exception):
    """The safety layer refused the command outright."""


@dataclass
class Limits:
    max_steps_per_call: int = 200
    max_steps_per_session: int = 20_000
    max_wall_seconds: float = 300.0
    # Joint guard: a joint may approach a bound no faster than guard_alpha * distance (1/s).
    guard_alpha: float = 5.0
    # Stop stepping if a limited joint is past its range by more than this (m or rad).
    range_tol: float = 0.02
    # {body name: ((xmin, ymin, zmin), (xmax, ymax, zmax))}; stop stepping if a body leaves it.
    workspace: dict = field(default_factory=dict)


class SafetyLayer:
    def __init__(self, model: mujoco.MjModel, limits: Limits):
        self.model, self.limits = model, limits
        # (actuator index, joint id, qpos adr, dof adr, lo, hi, gear) for motors on limited joints
        self.guarded = []
        for a in range(model.nu):
            j = int(model.actuator_trnid[a, 0])
            if model.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT and model.jnt_limited[j]:
                lo, hi = model.jnt_range[j]
                self.guarded.append((a, j, int(model.jnt_qposadr[j]), int(model.jnt_dofadr[j]),
                                     float(lo), float(hi), float(model.actuator_gear[a, 0])))

    def _name(self, obj, i) -> str:
        return mujoco.mj_id2name(self.model, obj, i) or str(i)

    def filter_ctrl(self, requested, note) -> np.ndarray:
        """Clip a control vector to the actuator ranges. Rejects wrong sizes and non-finite values."""
        u = np.asarray(requested, dtype=float)
        if u.shape != (self.model.nu,):
            raise Rejected(f"expected {self.model.nu} control values, got {u.size}")
        if not np.all(np.isfinite(u)):
            raise Rejected("control values must be finite")
        out = u.copy()
        for a in range(self.model.nu):
            if self.model.actuator_ctrllimited[a]:
                lo, hi = self.model.actuator_ctrlrange[a]
                out[a] = min(max(u[a], lo), hi)
                if out[a] != u[a]:
                    note("ctrl_clip", self._name(mujoco.mjtObj.mjOBJ_ACTUATOR, a),
                         {"requested": float(u[a]), "applied": float(out[a])})
        return out

    def filter_steps(self, n: int, steps_used: int, wall_elapsed: float, note) -> int:
        """Apply the wall-clock, per-session and per-call step budgets. Returns the allowed count."""
        lim = self.limits
        if wall_elapsed > lim.max_wall_seconds:
            raise Rejected(f"wall-clock budget of {lim.max_wall_seconds} s is used up")
        remaining = lim.max_steps_per_session - steps_used
        if remaining <= 0:
            raise Rejected(f"session step budget of {lim.max_steps_per_session} is used up")
        allowed = min(n, lim.max_steps_per_call, remaining)
        if allowed < n:
            note("step_clip", "step", {"requested": n, "applied": allowed})
        return allowed

    def guard(self, data: mujoco.MjData, ctrl: np.ndarray, note) -> np.ndarray:
        """Joint guard: near a joint bound, drop the part of the command that pushes into it.

        With d the distance to the bound and v the speed toward it, the command is zeroed when
        v > guard_alpha * d and the command would accelerate the joint toward the bound.
        It never brakes actively, so it does not guarantee the joint stays inside its range.
        """
        out = ctrl.copy()
        k = self.limits.guard_alpha
        for a, j, qa, da, lo, hi, gear in self.guarded:
            q, v, push = data.qpos[qa], data.qvel[da], ctrl[a] * gear
            if (push > 0 and v > k * (hi - q)) or (push < 0 and -v > k * (q - lo)):
                out[a] = 0.0
                note("joint_guard", self._name(mujoco.mjtObj.mjOBJ_JOINT, j),
                     {"requested": float(ctrl[a]), "applied": 0.0})
        return out

    def violations(self, data: mujoco.MjData) -> list[tuple[str, dict]]:
        """Hard bound checks after a step: joint ranges (plus tolerance) and workspace boxes."""
        m, out = self.model, []
        for j in range(m.njnt):
            if m.jnt_limited[j] and m.jnt_type[j] in (mujoco.mjtJoint.mjJNT_SLIDE, mujoco.mjtJoint.mjJNT_HINGE):
                q, (lo, hi) = float(data.qpos[m.jnt_qposadr[j]]), m.jnt_range[j]
                if q < lo - self.limits.range_tol or q > hi + self.limits.range_tol:
                    out.append((self._name(mujoco.mjtObj.mjOBJ_JOINT, j), {"position": q, "range": [float(lo), float(hi)]}))
        for body, (lo, hi) in self.limits.workspace.items():
            p = data.body(body).xpos
            if np.any(p < lo) or np.any(p > hi):
                out.append((body, {"position": [float(x) for x in p], "box": [list(lo), list(hi)]}))
        return out

