"""Command line: `mujoco-agent-bench serve` (MCP server on stdio) and `mujoco-agent-bench run` (task suite)."""
from __future__ import annotations

import argparse
import importlib
import json
import os
import sys
import time

from .agents import degraded, noop_agent, random_agent, scripted_agent
from .runner import run_suite, to_markdown
from .safety import Limits
from .scenes import SCENES
from .server import build_server
from .session import TIERS, SimSession
from .tasks import TASKS

NOISY_SIGMA, SLOW_HOLD = 0.2, 4   # levels shown in the main table; examples/baseline_sweep.py runs the others
BUILTIN = {"random": random_agent, "noop": noop_agent, "scripted_noisy": degraded(sigma=NOISY_SIGMA),
           "scripted_slow": degraded(hold=SLOW_HOLD), "scripted": scripted_agent}


def _named_agent(spec: str):
    return spec, _agent(spec)


def _agent(spec: str):
    if spec in BUILTIN:
        return BUILTIN[spec]
    module, _, attr = spec.partition(":")   # "package.module:function"
    try:
        return getattr(importlib.import_module(module), attr)
    except (ImportError, AttributeError, ValueError) as e:
        raise argparse.ArgumentTypeError(f"unknown agent {spec!r}: use one of {sorted(BUILTIN)} "
                                         f"or 'package.module:function' ({type(e).__name__}: {e})") from e


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(prog="mujoco-agent-bench", description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    serve = sub.add_parser("serve", help="run the reference MCP server on stdio")
    serve.add_argument("--tier", choices=TIERS, default="sandbox")
    serve.add_argument("--scene", choices=sorted(SCENES), default="reacher")
    serve.add_argument("--audit-log", default="mujoco_agent_bench_audit.jsonl", help="JSON Lines audit log path")
    serve.add_argument("--max-session-steps", type=int, default=Limits.max_steps_per_session,
                       help="sandbox tier: physics steps allowed before the server must be restarted")
    serve.add_argument("--max-wall-seconds", type=float, default=Limits.max_wall_seconds,
                       help="sandbox tier: seconds after server start during which stepping is allowed")
    run = sub.add_parser("run", help="run agents on the task suite and write results")
    run.add_argument("--agents", nargs="+", default=None, type=_named_agent,
                     help=f"any of {', '.join(BUILTIN)}, or 'package.module:function' (default: all built-in agents)")
    run.add_argument("--seeds", type=int, default=None, help="use seeds 0 to N-1 instead of each task's default seeds")
    run.add_argument("--tasks", nargs="+", default=None, choices=[t.name for t in TASKS])
    run.add_argument("--out", default="results", help="directory for results.json and results.md")
    run.add_argument("--audit-dir", default=None, help="also write one audit log per episode here")
    args = parser.parse_args(argv)

    if args.command == "serve":
        limits = Limits(max_steps_per_session=args.max_session_steps, max_wall_seconds=args.max_wall_seconds)
        build_server(SimSession(args.tier, args.scene, limits, args.audit_log)).run("stdio")
        return
    for d in (args.out, args.audit_dir):
        if d:
            os.makedirs(d, exist_ok=True)
    tasks = [t for t in TASKS if args.tasks is None or t.name in args.tasks]
    started = time.monotonic()
    results = run_suite(dict(args.agents or BUILTIN), tasks, range(args.seeds) if args.seeds else None, audit_dir=args.audit_dir)
    table = to_markdown(results)
    with open(os.path.join(args.out, "results.json"), "w") as f:
        # infinite scores (no usable answer, empty trace) become null: Infinity is not valid JSON
        json.dump(json.loads(json.dumps(results), parse_constant=lambda _: None), f, indent=1, allow_nan=False)
    with open(os.path.join(args.out, "results.md"), "w") as f:
        f.write(table)
    print(table)
    print(f"{time.monotonic() - started:.0f} s", file=sys.stderr)


if __name__ == "__main__":
    main()
