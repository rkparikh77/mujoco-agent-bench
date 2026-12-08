"""Run agents on the task suite through the MCP server and report success rates.

An agent is any callable `agent(task: dict, tools: Tools) -> answer`. It may call
`tools.call(name, **arguments)` as often as it likes (within the task's budgets) and
returns a number for tasks that ask for one (anything else is ignored).
"""
from __future__ import annotations

import base64
import json
import math
import statistics
from typing import Any, Callable

from anyio.from_thread import start_blocking_portal
from mcp import Client

from .safety import Limits
from .server import build_server
from .session import SimSession
from .tasks import TASKS, Task

Agent = Callable[[dict, "Tools"], Any]


def wilson(k: int, n: int, z: float = 1.959963984540054) -> tuple[float, float]:
    """Wilson score interval for k successes out of n trials (95% by default)."""
    if n == 0:
        return (0.0, 1.0)
    p = k / n
    centre = p + z * z / (2 * n)
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    denom = 1 + z * z / n
    return (max(0.0, (centre - half) / denom), min(1.0, (centre + half) / denom))


class Tools:
    """Blocking view of an MCP client session, so agents can be plain synchronous code."""

    def __init__(self, portal, client: Client):
        self._portal, self._client = portal, client

    def list(self) -> list[dict]:
        """Tool names, descriptions and JSON input schemas (what an LLM would be shown)."""
        tools = self._portal.call(self._client.list_tools).tools
        return [{"name": t.name, "description": t.description, "input_schema": t.input_schema} for t in tools]

    def call(self, tool: str, /, **arguments) -> dict:
        """Call a tool. Returns its result as a dict, or {"error": message} if it failed."""
        r = self._portal.call(self._client.call_tool, tool, arguments)
        first = r.content[0] if r.content else None
        if r.is_error:
            return {"error": getattr(first, "text", "tool error")}
        if r.structured_content is not None:
            return r.structured_content
        if getattr(first, "type", "") == "image":
            return {"image_png": base64.b64decode(first.data)}
        return json.loads(first.text)


def run_episode(task: Task, seed: int, agent: Agent, audit_path: str | None = None) -> dict:
    """One task, one seed, one agent, through a fresh sandbox-tier server."""
    import numpy as np

    session = SimSession("sandbox", limits=Limits(max_steps_per_session=task.step_budget, max_wall_seconds=600.0),
                         audit_path=audit_path)
    ctx = task.setup(session, np.random.default_rng(seed))
    ctx.setdefault("max_interventions", task.max_interventions)
    session.locked, session.trace = True, []
    # The brief's seed is for the agent's own randomness. It is not the setup seed: handing that
    # over would let an agent replay the generator and read off the hidden values.
    brief = {"name": task.name, "instruction": task.instruction.format(**ctx), "step_budget": task.step_budget,
             "seed": int(np.random.SeedSequence([seed, 0xA6E27]).generate_state(1)[0])}
    answer, error = None, None
    with start_blocking_portal() as portal:
        with portal.wrap_async_context_manager(Client(build_server(session))) as client:
            try:
                answer = agent(brief, Tools(portal, client))
            except Exception as e:  # a crashing agent fails the episode, not the whole run
                error = f"{type(e).__name__}: {e}"
    success, metric = task.score(session, ctx, answer)
    if task.max_interventions is not None:
        success = success and session.interventions <= task.max_interventions
    tool_calls = sum(r["event"] == "tool_call" for r in session.audit)
    return {"seed": seed, "success": bool(success), "metric": metric, "interventions": session.interventions,
            "steps": session.steps, "tool_calls": tool_calls,
            "answer": answer if isinstance(answer, (int, float)) else None,
            "extra": task.extra(session) if task.extra else {},
            "final_qpos": session.data.qpos.tolist(), "agent_error": error}


def run_suite(agents: dict[str, Agent], tasks: list[Task] = TASKS, seeds=None, audit_dir: str | None = None) -> dict:
    out: dict = {"tasks": {t.name: {"instruction": t.instruction, "step_budget": t.step_budget,
                                    "criterion": t.criterion, "metric": t.metric} for t in tasks},
                 "agents": {}}
    for agent_name, agent in agents.items():
        per_task = {}
        for t in tasks:
            eps = [run_episode(t, s, agent, f"{audit_dir}/{agent_name}_{t.name}_{s}.jsonl" if audit_dir else None)
                   for s in (seeds if seeds is not None else t.seeds)]
            k, n = sum(e["success"] for e in eps), len(eps)
            def med(f):
                return statistics.median(f(e) for e in eps)

            per_task[t.name] = {"successes": k, "episodes": n, "rate": k / n, "wilson95": list(wilson(k, n)),
                                "median_metric": med(lambda e: e["metric"]),
                                "median_extra": {key: med(lambda e: e["extra"][key]) for key in eps[0]["extra"]},
                                "median_steps": med(lambda e: e["steps"]),
                                "median_tool_calls": med(lambda e: e["tool_calls"]),
                                "mean_interventions": sum(e["interventions"] for e in eps) / n,
                                "results": eps}
        out["agents"][agent_name] = per_task
    return out


def to_markdown(results: dict) -> str:
    lines = ["| Task | Agent | Success | Wilson 95% interval | Median metric | Median steps | Median tool calls "
             "| Mean safety interventions |", "|---|---|---|---|---|---|---|---|"]
    for task, meta in results["tasks"].items():
        for agent, per_task in results["agents"].items():
            r = per_task[task]
            lo, hi = r["wilson95"]
            metric = "; ".join([f"{r['median_metric']:.3g} {meta['metric']}"]
                               + [f"{v:.3g} {k}" for k, v in r.get("median_extra", {}).items()])
            lines.append(f"| {task} | {agent} | {r['successes']}/{r['episodes']} | {lo:.2f} to {hi:.2f} | {metric} | "
                         f"{r['median_steps']:g} | {r['median_tool_calls']:g} | {r['mean_interventions']:.1f} |")
    return "\n".join(lines) + "\n"
