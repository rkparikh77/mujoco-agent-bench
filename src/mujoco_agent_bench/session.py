"""SimSession: one MuJoCo simulation, a permission tier, a safety layer and an audit log.

The MCP server (server.py) exposes the public tool methods of this class unchanged.
"""
from __future__ import annotations

import functools
import inspect
import json
import struct
import threading
import time
import zlib
from typing import Any

import mujoco
import numpy as np
from mcp.server.mcpserver.exceptions import ToolError

from .safety import Limits, Rejected, SafetyLayer
from .scenes import SCENES, scene_xml

TIERS = ("watch", "sandbox", "full")
READ_TOOLS = ("list_scenes", "get_model_info", "get_state", "render")
CONTROL_TOOLS = ("load_scene", "set_controls", "step", "reset")
TOOLS = READ_TOOLS + CONTROL_TOOLS


def _png(rgb: np.ndarray) -> bytes:
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))

    def chunk(tag: bytes, body: bytes) -> bytes:
        return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", zlib.crc32(tag + body))

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


def _tool(fn):
    """Tier check, safety bookkeeping and audit logging around one tool call."""
    name, sig = fn.__name__, inspect.signature(fn)

    @functools.wraps(fn)
    def wrapper(self, *args, **kwargs):
        with self._lock:
            call_args = dict(sig.bind(self, *args, **kwargs).arguments)
            call_args.pop("self")
            self._pending = {}
            outcome, error, result = "ok", None, None
            try:
                if self.tier == "watch" and name not in READ_TOOLS:
                    outcome = "denied"
                    raise ToolError(f"'{name}' is not allowed in the 'watch' tier (read-only)")
                if self.locked and name in ("load_scene", "reset"):
                    outcome = "denied"
                    raise ToolError(f"'{name}' is disabled while a benchmark task is running")
                result = fn(self, *args, **kwargs)
            except Rejected as e:
                outcome, error = "rejected", str(e)
                self._note("reject", name, {"reason": error})
            except ToolError as e:
                outcome, error = (outcome if outcome == "denied" else "error"), str(e)
            except Exception as e:  # bad arguments, MuJoCo errors: report to the caller, keep serving
                outcome, error = "error", f"{type(e).__name__}: {e}"
            interventions = list(self._pending.values())
            for iv in interventions:
                self._log({"event": "intervention", "tool": name, **iv})
            self.interventions += len(interventions)
            self._log({"event": "tool_call", "tool": name, "args": call_args, "outcome": outcome,
                       "error": error, "interventions": len(interventions), "sim_time": float(self.data.time)})
            if error is not None:
                raise ToolError(error)
            if isinstance(result, dict) and name in CONTROL_TOOLS:
                result["interventions"] = interventions
            return result

    return wrapper


class SimSession:
    def __init__(self, tier: str = "sandbox", scene: str = "reacher",
                 limits: Limits | None = None, audit_path: str | None = None):
        if tier not in TIERS:
            raise ValueError(f"tier must be one of {TIERS}, got {tier!r}")
        self.tier = tier
        self.limits = limits or Limits()
        self.audit: list[dict] = []          # every record, also written to audit_path if given
        self._audit_file = open(audit_path, "a", buffering=1) if audit_path else None
        self._lock = threading.RLock()       # the MCP SDK runs sync tools on worker threads
        self._pending: dict = {}
        self._seq = 0
        self._t0 = time.monotonic()
        self.steps = 0                       # physics steps taken in this session (never reset)
        self.interventions = 0               # safety interventions in this session
        self.locked = False                  # set by the task runner: no load_scene / reset
        self.pre_step = None                 # optional hook(session), used for task perturbations
        self.trace: list[np.ndarray] | None = None  # qpos after each step when recording
        self._load(scene)

    # ---- internals -------------------------------------------------------------------
    def _log(self, record: dict) -> None:
        self._seq += 1
        record = {"seq": self._seq, "wall_time": time.time(), "tier": self.tier, **record}
        self.audit.append(record)
        if self._audit_file:
            self._audit_file.write(json.dumps(record) + "\n")

    def _note(self, kind: str, target: str, detail: dict) -> None:
        """Record a safety intervention. One per (kind, target) per tool call; repeats bump `count`."""
        key = (kind, target)
        if key in self._pending:
            self._pending[key]["count"] += 1
        else:
            self._pending[key] = {"kind": kind, "target": target, "count": 1, **detail}

    def _load(self, scene: str, xml: str | None = None, **params: float) -> None:
        """Build model and data. Does not restore the session step budget."""
        self.model = mujoco.MjModel.from_xml_string(xml if xml is not None else scene_xml(scene, **params))
        self.data = mujoco.MjData(self.model)
        self._scratch = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.scene = scene
        self.ctrl_cmd = np.zeros(self.model.nu)
        self.safety = None
        if self.tier == "sandbox":
            workspace = {**(SCENES[scene][3] if scene in SCENES else {}), **self.limits.workspace}
            self.safety = SafetyLayer(self.model, Limits(**{**self.limits.__dict__, "workspace": workspace}))

    def _names(self, obj, count: int) -> list[str]:
        return [mujoco.mj_id2name(self.model, obj, i) or f"{i}" for i in range(count)]

    def _fresh(self) -> mujoco.MjData:
        """A copy of the data with positions and sensors recomputed for the current qpos/qvel.

        After mj_step, body positions and sensor values still describe the state before the
        last integration. Recomputing on a copy gives current values without touching the
        simulation, so reading state never changes the trajectory.
        """
        mujoco.mj_copyData(self._scratch, self.model, self.data)
        mujoco.mj_forward(self.model, self._scratch)
        return self._scratch

    def _state(self) -> dict[str, Any]:
        m, d = self.model, self._fresh()
        sensors = {}
        for i, name in enumerate(self._names(mujoco.mjtObj.mjOBJ_SENSOR, m.nsensor)):
            a = m.sensor_adr[i]
            sensors[name] = d.sensordata[a:a + m.sensor_dim[i]].tolist()
        bodies = {name: d.xpos[i].tolist() for i, name in enumerate(self._names(mujoco.mjtObj.mjOBJ_BODY, m.nbody)) if i > 0}
        out = {"time": float(d.time), "qpos": d.qpos.tolist(), "qvel": d.qvel.tolist(),
               "ctrl": self.ctrl_cmd.tolist(), "sensors": sensors, "body_positions": bodies,
               "steps_used": self.steps}
        if self.safety:
            out["steps_remaining"] = max(0, self.limits.max_steps_per_session - self.steps)
        return out

    # ---- read-only tools -------------------------------------------------------------
    @_tool
    def list_scenes(self) -> dict[str, Any]:
        """List the built-in scenes and which one is loaded."""
        return {"loaded": self.scene, "scenes": {k: v[0] for k, v in SCENES.items()}}

    @_tool
    def get_model_info(self) -> dict[str, Any]:
        """Describe the loaded model: joints and their ranges, actuators and their control limits, sensors, bodies, timestep, tier and budgets."""
        m = self.model
        joints = [{"name": n, "type": mujoco.mjtJoint(int(m.jnt_type[j])).name[6:].lower(),
                   "qpos_index": int(m.jnt_qposadr[j]), "qvel_index": int(m.jnt_dofadr[j]),
                   "range": m.jnt_range[j].tolist() if m.jnt_limited[j] else None}
                  for j, n in enumerate(self._names(mujoco.mjtObj.mjOBJ_JOINT, m.njnt))]
        actuators = [{"name": n, "gear": float(m.actuator_gear[a, 0]),
                      "joint": (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, int(m.actuator_trnid[a, 0]))
                                if m.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT else None),
                      "ctrlrange": m.actuator_ctrlrange[a].tolist() if m.actuator_ctrllimited[a] else None}
                     for a, n in enumerate(self._names(mujoco.mjtObj.mjOBJ_ACTUATOR, m.nu))]
        info = {"scene": self.scene, "description": SCENES[self.scene][0] if self.scene in SCENES else "custom model",
                "timestep": float(m.opt.timestep), "nq": int(m.nq), "nv": int(m.nv),
                "joints": joints, "actuators": actuators,
                "sensors": [{"name": n, "dim": int(m.sensor_dim[i])} for i, n in enumerate(self._names(mujoco.mjtObj.mjOBJ_SENSOR, m.nsensor))],
                "bodies": self._names(mujoco.mjtObj.mjOBJ_BODY, m.nbody)[1:], "tier": self.tier}
        if self.safety:
            lim = self.limits
            info["limits"] = {"max_steps_per_call": lim.max_steps_per_call, "max_steps_per_session": lim.max_steps_per_session,
                              "max_wall_seconds": lim.max_wall_seconds}
        return info

    @_tool
    def get_state(self) -> dict[str, Any]:
        """Read the simulation state: time, qpos, qvel, commanded controls, named sensor readings and body positions (world frame)."""
        return self._state()

    @_tool
    def render(self, width: int = 320, height: int = 240) -> bytes:
        """Render the current frame offscreen and return PNG bytes."""
        if not (16 <= width <= 640 and 16 <= height <= 480):
            raise ValueError("width must be in [16, 640] and height in [16, 480]")
        try:
            # shortcut: a new renderer per call because tool calls may arrive on different threads;
            # keep one renderer per thread if frame rate ever matters.
            renderer = mujoco.Renderer(self.model, height, width)
        except Exception as e:
            raise ToolError(f"offscreen rendering is unavailable here ({type(e).__name__}: {e})") from e
        try:
            renderer.update_scene(self._fresh())
            return _png(renderer.render())
        finally:
            renderer.close()

    # ---- control tools ---------------------------------------------------------------
    @_tool
    def load_scene(self, name: str = "", xml_path: str = "") -> dict[str, Any]:
        """Load a built-in scene by name. Loading an MJCF file with xml_path is allowed only in the 'full' tier."""
        if xml_path:
            if self.tier != "full":
                raise Rejected("loading model files is only allowed in the 'full' tier")
            with open(xml_path) as f:
                self._load(name or "custom", xml=f.read())
        else:
            if name not in SCENES:
                raise ValueError(f"unknown scene {name!r}; built-in scenes: {sorted(SCENES)}")
            self._load(name)
        return self._state()

    @_tool
    def set_controls(self, ctrl: list[float]) -> dict[str, Any]:
        """Set the actuator commands (one value per actuator). They stay in effect until changed. In the sandbox tier they are clipped to the actuator limits."""
        if self.safety:
            applied = self.safety.filter_ctrl(ctrl, self._note)
        else:
            applied = np.asarray(ctrl, dtype=float)
            if applied.shape != (self.model.nu,):
                raise ValueError(f"expected {self.model.nu} control values, got {applied.size}")
        self.ctrl_cmd = applied
        return {"requested": [float(x) for x in ctrl], "applied": applied.tolist()}

    @_tool
    def step(self, n: int = 1) -> dict[str, Any]:
        """Advance the simulation by n physics steps with the current controls and return the new state. In the sandbox tier n is limited by the per-call and per-session step budgets."""
        if n < 1:
            raise ValueError("n must be at least 1")
        if self.safety:
            n = self.safety.filter_steps(n, self.steps, time.monotonic() - self._t0, self._note)
        done, halted = 0, False
        for _ in range(n):
            self.data.ctrl[:] = self.safety.guard(self.data, self.ctrl_cmd, self._note) if self.safety else self.ctrl_cmd
            if self.pre_step:
                self.pre_step(self)
            mujoco.mj_step(self.model, self.data)
            self.steps += 1
            done += 1
            if self.trace is not None:
                self.trace.append(self.data.qpos.copy())
            if self.safety and (bad := self.safety.violations(self.data)):
                for target, detail in bad:
                    self._note("halt", target, detail)
                self.ctrl_cmd = np.zeros(self.model.nu)   # stop pushing; the caller must re-command
                halted = True
                break
        return {"steps_done": done, "halted": halted, **self._state()}

    @_tool
    def reset(self, seed: int | None = None) -> dict[str, Any]:
        """Reset the loaded scene to its initial state. With a seed, joint positions get a small reproducible offset (uniform in +-0.05). The session step budget is not restored."""
        mujoco.mj_resetData(self.model, self.data)
        if seed is not None:
            self.data.qpos[:] += np.random.default_rng(seed).uniform(-0.05, 0.05, self.model.nq)
        mujoco.mj_forward(self.model, self.data)
        self.ctrl_cmd = np.zeros(self.model.nu)
        return self._state()
