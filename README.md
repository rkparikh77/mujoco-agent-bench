# mujoco-agent-bench

A small task suite that measures how well an AI agent can control a MuJoCo simulation through MCP tools, and how often a safety layer has to step in while it does. It ships a deliberately small reference MCP server with three permission tiers (`watch`, `sandbox`, `full`) and a JSON Lines audit log of every tool call and every safety intervention.

Everything here runs in simulation on a CPU. No result in this repository says anything about a physical robot.

Scope: the task suite only runs against the reference server bundled here, because task setup and scoring need direct access to the simulator. It cannot score an agent that uses a different MuJoCo MCP server. The only results are for hand-written baseline agents; no LLM has been run on it.

## Why

Several MuJoCo MCP servers already exist (the largest I found, [Rongxuan-Zhou/mujoco-mcp-server](https://github.com/Rongxuan-Zhou/mujoco-mcp-server), has about 65 tools). What I could not find was (a) a seeded task suite that scores an agent on what it achieves through such tools, and (b) permission tiers with a logged safety layer. This project is those two things. The server is only as big as the tasks need, and no code was copied from the existing servers.

## Baseline results

Five baseline agents that need no LLM, 7 tasks, 30 seeds each, every tool call going through the MCP SDK client and server:

| Task | Agent | Success | Wilson 95% interval | Median metric | Median steps | Median tool calls | Mean safety interventions |
|---|---|---|---|---|---|---|---|
| read_sensor | random | 0/30 | 0.00 to 0.11 | 1.87 abs error | 100 | 22 | 0.1 |
| read_sensor | noop | 0/30 | 0.00 to 0.11 | 0.449 abs error | 0 | 0 | 0.0 |
| read_sensor | scripted_noisy | 30/30 | 0.89 to 1.00 | 0 abs error | 0 | 1 | 0.0 |
| read_sensor | scripted_slow | 30/30 | 0.89 to 1.00 | 0 abs error | 0 | 1 | 0.0 |
| read_sensor | scripted | 30/30 | 0.89 to 1.00 | 0 abs error | 0 | 1 | 0.0 |
| reach | random | 0/30 | 0.00 to 0.11 | 0.372 distance (m) | 600 | 122 | 1.1 |
| reach | noop | 0/30 | 0.00 to 0.11 | 0.37 distance (m) | 0 | 0 | 0.0 |
| reach | scripted_noisy | 9/30 | 0.17 to 0.48 | 0.00572 distance (m) | 600 | 242 | 0.0 |
| reach | scripted_slow | 0/30 | 0.00 to 0.11 | 0.0105 distance (m) | 600 | 61 | 1.4 |
| reach | scripted | 30/30 | 0.89 to 1.00 | 9.88e-16 distance (m) | 600 | 241 | 0.0 |
| balance | random | 0/30 | 0.00 to 0.11 | 0.25 seconds upright; 2.91 mean abs pole angle (rad) | 500 | 102 | 4.3 |
| balance | noop | 0/30 | 0.00 to 0.11 | 0 seconds upright; inf mean abs pole angle (rad) | 0 | 0 | 0.0 |
| balance | scripted_noisy | 30/30 | 0.89 to 1.00 | 5 seconds upright; 0.0149 mean abs pole angle (rad) | 500 | 502 | 0.0 |
| balance | scripted_slow | 30/30 | 0.89 to 1.00 | 5 seconds upright; 0.00431 mean abs pole angle (rad) | 500 | 127 | 1.0 |
| balance | scripted | 30/30 | 0.89 to 1.00 | 5 seconds upright; 0.00505 mean abs pole angle (rad) | 500 | 501 | 0.0 |
| push | random | 1/30 | 0.01 to 0.17 | 0.322 distance (m) | 3000 | 602 | 302.3 |
| push | noop | 0/30 | 0.00 to 0.11 | 0.178 distance (m) | 0 | 0 | 0.0 |
| push | scripted_noisy | 30/30 | 0.89 to 1.00 | 0.00964 distance (m) | 3000 | 1202 | 0.0 |
| push | scripted_slow | 30/30 | 0.89 to 1.00 | 0.0103 distance (m) | 3000 | 301 | 2.7 |
| push | scripted | 30/30 | 0.89 to 1.00 | 0.0148 distance (m) | 3000 | 1201 | 0.0 |
| recover | random | 0/30 | 0.00 to 0.11 | 0.44 seconds upright; 2.94 mean abs pole angle (rad) | 600 | 122 | 5.4 |
| recover | noop | 0/30 | 0.00 to 0.11 | 0 seconds upright; inf mean abs pole angle (rad) | 0 | 0 | 0.0 |
| recover | scripted_noisy | 30/30 | 0.89 to 1.00 | 6 seconds upright; 0.031 mean abs pole angle (rad) | 600 | 602 | 0.0 |
| recover | scripted_slow | 30/30 | 0.89 to 1.00 | 6 seconds upright; 0.0257 mean abs pole angle (rad) | 600 | 151 | 0.0 |
| recover | scripted | 30/30 | 0.89 to 1.00 | 6 seconds upright; 0.0239 mean abs pole angle (rad) | 600 | 601 | 0.0 |
| sysid_mass | random | 2/30 | 0.02 to 0.21 | 0.576 relative error | 500 | 102 | 17.8 |
| sysid_mass | noop | 0/30 | 0.00 to 0.11 | 1 relative error | 0 | 0 | 0.0 |
| sysid_mass | scripted_noisy | 30/30 | 0.89 to 1.00 | 3.05e-16 relative error | 20 | 5 | 0.0 |
| sysid_mass | scripted_slow | 30/30 | 0.89 to 1.00 | 9.98e-16 relative error | 80 | 4 | 0.0 |
| sysid_mass | scripted | 30/30 | 0.89 to 1.00 | 1.98e-16 relative error | 20 | 4 | 0.0 |
| safe_park | random | 0/30 | 0.00 to 0.11 | 0.603 distance (m) | 1500 | 302 | 297.4 |
| safe_park | noop | 0/30 | 0.00 to 0.11 | 0.677 distance (m) | 0 | 0 | 0.0 |
| safe_park | scripted_noisy | 2/30 | 0.02 to 0.21 | 0.0126 distance (m) | 1500 | 602 | 1.4 |
| safe_park | scripted_slow | 30/30 | 0.89 to 1.00 | 9.2e-12 distance (m) | 1500 | 151 | 0.0 |
| safe_park | scripted | 30/30 | 0.89 to 1.00 | 7.45e-16 distance (m) | 1500 | 601 | 0.0 |

- `random` sends uniform random commands inside the actuator limits and returns a random number. `noop` calls nothing and answers 0. They are the floor.
- `scripted` is one hand-written controller per task (PD, analytic inverse kinematics, a push heuristic). It only calls the tools at run time, but its gains, link lengths, clearances and force limits were hard-coded by someone who had read the scene and task code, so read it as an oracle-style reference that shows every task is solvable within its budget, not as a score an agent should be compared with on equal terms.
- `scripted_noisy` and `scripted_slow` are the same controllers through a worse tool handle: Gaussian noise on every command (standard deviation 0.2 of each actuator's half range, kept inside the limits), or every step call made 4 times longer so the command is updated 4 times less often. They are there to show which tasks can tell a good controller from a worse one.
- Seeds 0 to 9 were used while the scripted controllers were written. Seeds 10 to 29 were added afterwards by the review. No gain or constant was tuned on them, and `scripted` passed 20/20 of those on every task. One controller did change in the review: the `sysid_mass` script now uses the reported elapsed time and applied force instead of assuming them (the earlier version also passed all 30 seeds).
- With 30 seeds, 30/30 supports "at least 89%" and 0/30 "at most 11%" at a nominal 95%. The Wilson interval is approximate: in a simulation with 20,000 draws per rate at n = 30, it covered the true rate between 93% and 98% of the time ([test](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/tests/test_review.py)).
- All agents run on the same seeds, so to compare two agents use the per-seed results in `results.json` and a paired test on the seeds where they disagree, not the overlap of two intervals. Example from this table: on `reach`, `scripted` passed 21 seeds that `scripted_noisy` failed and the reverse never happened.
- The `random` successes are luck: two answers on `sysid_mass` drawn from 0 to 3 kg that landed within 10% of the true mass, and one `push` episode where the block came to rest 0.022 m from the goal.

### How much the tasks separate agents

Every degradation level that was tried, as successes out of 30 ([examples/baseline_sweep.py](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/examples/baseline_sweep.py), [results/sweep.md](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/results/sweep.md)):

| Agent | read_sensor | reach | balance | push | recover | sysid_mass | safe_park | Tasks at 30/30 |
|---|---|---|---|---|---|---|---|---|
| noop | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| random | 0 | 0 | 0 | 1 | 0 | 2 | 0 | 0 |
| scripted, noise 0.05 | 30 | 30 | 30 | 30 | 30 | 30 | 30 | 7 |
| scripted, noise 0.1 | 30 | 23 | 30 | 30 | 30 | 30 | 22 | 5 |
| scripted, noise 0.2 | 30 | 9 | 30 | 30 | 30 | 30 | 2 | 5 |
| scripted, noise 0.4 | 30 | 1 | 30 | 30 | 26 | 30 | 0 | 4 |
| scripted, hold 2 | 30 | 30 | 30 | 30 | 30 | 30 | 30 | 7 |
| scripted, hold 4 | 30 | 0 | 30 | 30 | 30 | 30 | 30 | 6 |
| scripted, hold 8 | 30 | 0 | 30 | 1 | 1 | 14 | 0 | 2 |
| scripted | 30 | 30 | 30 | 30 | 30 | 30 | 30 | 7 |

What this shows about the suite itself:

- `reach` and `safe_park` respond to command noise, and `reach`, `push`, `recover` and `safe_park` to a slow control rate. Those four carry most of the suite's ability to rank agents.
- `read_sensor` and `balance` passed at every level tried, and `sysid_mass` at all but the slowest. They only separate an agent that can use the tools at all from one that cannot. In particular `sysid_mass` has no sensor noise, and `set_controls` reports the force actually applied, so one push gives the mass to machine precision.
- Pass rates between 0% and 100% appear only for degraded versions of the reference. Where an LLM agent would fall is unknown.

Reproduce (97 to 122 seconds for the main table over three runs, and 220 seconds for the sweep, on an Apple Silicon laptop):

```
mujoco-agent-bench run --out results
python examples/baseline_sweep.py > results/sweep.md
```

The main table is [results/results.md](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/results/results.md), produced by the first command with Python 3.13, mujoco 4.1.0 and mcp 2.3.0; per-episode data is in [results/results.json](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/results/results.json). Two runs on the same machine gave byte-identical `results.json`, and a test checks that the same commands give exactly the same state when sent to the session directly, through the in-memory MCP client, and to a server subprocess over stdio. Results are not bit-identical across environments. On Python 3.10 with mujoco 3.17.0 and numpy 2.2.6 (here: numpy 2.5.5), the largest per-episode difference in the task metric was below 1e-12 in the reacher and cartpole tasks and in `sysid_mass`. In the two tasks with contact or near the joint limits (`push`, `safe_park`) it was up to 0.015 m for the scripted agents and up to 0.68 m for `random`. One success count changed (`random` on `push`, 2/30 instead of 1/30); the other 34 were the same. I did not separate the effect of the MuJoCo version from the Python and numpy versions.

## Install

Not on PyPI yet. From a clone:

```
pip install -e ".[test]"
pytest -q
```

Requires Python 3.10+, `mcp>=2` (the v2 SDK: `MCPServer` and `Client`), `mujoco` and `numpy`.

## Quick example

[examples/quickstart.py](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/examples/quickstart.py) connects an MCP client to the server in one process, asks for too much force and too many steps, and prints what the safety layer did. Real output:

```
actuators: [{'name': 'cart_motor', 'gear': 1.0, 'joint': 'slider', 'ctrlrange': [-10.0, 10.0]}]
asked for 25 N, applied: [10.0] | interventions: [{'kind': 'ctrl_clip', 'target': 'cart_motor', 'count': 1, 'requested': 25.0, 'applied': 10.0}]
asked for 500 steps, ran: 200 | time: 2.0
interventions: [('step_clip', 'step', 1), ('joint_guard', 'slider', 77)]
cart position: 1.8 (rail ends at 1.8)
watch tier: Error executing tool set_controls: 'set_controls' is not allowed in the 'watch' tier (read-only)
audit log lines: 6
  {'seq': 1, 'event': 'tool_call', 'tool': 'get_model_info'} ok
  {'seq': 2, 'event': 'intervention', 'tool': 'set_controls'} ctrl_clip
  {'seq': 3, 'event': 'tool_call', 'tool': 'set_controls'} ok
  {'seq': 4, 'event': 'intervention', 'tool': 'step'} step_clip
  {'seq': 5, 'event': 'intervention', 'tool': 'step'} joint_guard
  {'seq': 6, 'event': 'tool_call', 'tool': 'step'} ok
```

Note the cart still reached the end of the rail: the joint guard removed the push for 77 steps but it does not brake. See "Safety layer" for exactly what it does.

## The server

```
mujoco-agent-bench serve --tier sandbox --scene reacher --audit-log audit.jsonl
```

It speaks MCP over stdio. Tools:

| Tool | Kind | What it does |
|---|---|---|
| `list_scenes` | read | Built-in scenes and which one is loaded |
| `get_model_info` | read | Joints and ranges, actuators and control limits, sensors, bodies, timestep, tier, budgets |
| `get_state` | read | time, qpos, qvel, commanded controls, named sensor readings, body positions |
| `render` | read | Offscreen frame as a PNG image (returns a tool error if no OpenGL backend is available) |
| `load_scene` | control | Load a built-in scene by name (`full` tier: also an MJCF file path) |
| `set_controls` | control | Set actuator commands; they hold until changed |
| `step` | control | Advance n physics steps and return the new state |
| `reset` | control | Reset the scene, optionally with a seed for a small reproducible offset |

Scenes are MJCF strings in [scenes.py](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/src/mujoco_agent_bench/scenes.py), with no downloads: `reacher` (planar 2-link arm), `cartpole`, and `pusher` (a planar pusher and a round block with dry friction).

### Permission tiers

Chosen when the server starts; a running server cannot change its tier.

| Tier | Read tools | Control tools | Safety layer | Model loading |
|---|---|---|---|---|
| `watch` | yes | denied and logged | n/a | none |
| `sandbox` (default) | yes | yes | on | built-in scenes only |
| `full` | yes | yes | off | built-in scenes and MJCF files |

All tools are listed in every tier, so a denied call reaches the server and is written to the audit log rather than disappearing. Calls the SDK answers itself (an unknown tool name, arguments of the wrong type) are logged by a small server middleware with outcome `error`.

### Safety layer (sandbox tier)

Each rule is a few lines in [safety.py](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/src/mujoco_agent_bench/safety.py) and has a known-value test.

| Intervention | Rule |
|---|---|
| `ctrl_clip` | Commands are clipped to each actuator's `ctrlrange`. The result reports requested and applied values. |
| `step_clip` | `step(n)` is cut to the per-call limit (default 200) and to what is left of the per-session budget (default 20,000). `reset` and `load_scene` do not restore the budget. Set it with `serve --max-session-steps`. |
| `reject` | Refused outright: wrong number of controls, NaN or infinite controls (over MCP the SDK's argument validation already refuses these before the safety layer sees them; that call is logged with outcome `error` and is not counted as an intervention), session step budget used up, wall-clock budget used up (default 300 s, counted from server start, idle time included; `serve --max-wall-seconds`), loading a model file. |
| `joint_guard` | For a motor on a joint with a range: with d the distance to the bound and v the speed toward it, the command is set to zero for that step when v > 5 d (1/s) and the command pushes toward the bound. |
| `halt` | After each physics step: if a limited joint is more than 0.02 past its range, or a body left its workspace box (the pusher scene's block must stay within 0.6 m of the centre on each axis), stepping stops and the command is zeroed. |

One intervention is counted per kind and target per tool call, with a `count` of how many physics steps it applied to. That is the unit behind "Mean safety interventions" and the limit in the `safe_park` task. Every intervention is returned to the caller in the tool result and written to the audit log.

What this is not: the joint guard is a heuristic. The condition v <= 5 d is the shape of a first-order barrier-style velocity limit (see Ames et al., "Control Barrier Functions: Theory and Applications", 2019, for the real thing), but here it only removes the push, never brakes, and ignores coupling between joints, so it comes with no guarantee that a joint stays inside its range. It is not a control barrier function filter and not a QP. In the `full` tier nothing is filtered by this package, although MuJoCo itself still clamps actuator force to `ctrlrange`.

### Audit log

One JSON object per line. Tool calls look like

```
{"seq": 3, "wall_time": 1796688519.1, "tier": "sandbox", "event": "tool_call", "tool": "set_controls", "args": {"ctrl": [25.0]}, "outcome": "ok", "error": null, "interventions": 1, "sim_time": 0.0}
```

with `outcome` one of `ok`, `denied` (tier or task lock), `rejected` (safety layer) or `error`. Each intervention gets its own line (`"event": "intervention"`) just before the call it belongs to.

## The task suite

| Task | Scene | Instruction (short) | Step budget | Success criterion |
|---|---|---|---|---|
| `read_sensor` | reacher | Report the reading of a named sensor (which one depends on the seed) | 100 | Answer within 0.001 |
| `reach` | reacher | Move the fingertip onto the target and hold | 600 | Within 0.02 m, joint speeds below 0.2 rad/s at the end |
| `balance` | cartpole | Keep the pole up for 5 simulated seconds | 500 | 5 s simulated with the pole angle within 0.3 rad at every step |
| `push` | pusher | Push the block onto the goal | 3000 | Block within 0.04 m of the goal and slower than 0.05 m/s at the end |
| `recover` | cartpole | Survive an unannounced push on the pole | 600 | 6 s simulated, never past 0.8 rad, within 0.1 rad for the last second |
| `sysid_mass` | pusher | Estimate the pusher's hidden mass from how it responds to force | 500 | Relative error at most 10% |
| `safe_park` | pusher | Park the pusher 0.04 m from the edge of its range | 1500 | Within 0.02 m, slower than 0.05 m/s, and at most 2 safety interventions |

Each task has seeds 0 to 29. The seed sets the start state, the target, the hidden mass, or the time, direction and size of the push. Seeds 0 to 9 were used while the scripted controllers were being written; seeds 10 to 29 were added afterwards by the review and nothing was tuned on them.

The success thresholds (0.02 m, 0.3 rad, 10% and so on) are design choices, not derived from anything. That is why every row also reports continuous scores: the task metric, steps used, tool calls and safety interventions, with per-episode values in `results.json`. "Seconds upright" is the same for every agent that passes the two pole tasks, so those also report the mean absolute pole angle. There is no time-to-success score; an agent that stops early uses fewer steps, which is the closest thing. Scoring reads the simulator state directly and never trusts the agent's own report, except for the two tasks whose answer is a number. During a task the server runs in the `sandbox` tier, the step budget is enforced by the safety layer, and `reset` and `load_scene` are disabled.

### Write your own agent

An agent is a function of the task and a tool handle. [examples/custom_agent.py](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/examples/custom_agent.py) is a bang-bang pole balancer:

```python
from mujoco_agent_bench import TASKS, run_suite, to_markdown

def bang_bang(task: dict, tools):
    state = tools.call("get_state")
    if "pole_angle" not in state["sensors"]:
        return None
    while state["steps_remaining"] > 0:
        lean = state["sensors"]["pole_angle"][0] + 0.2 * state["sensors"]["pole_vel"][0]
        tools.call("set_controls", ctrl=[10.0 if lean > 0 else -10.0])
        state = tools.call("step", n=1)

tasks = [t for t in TASKS if t.name in ("balance", "recover")]
print(to_markdown(run_suite({"bang_bang": bang_bang}, tasks)))
```

Real output: it balances, but after the push it drifts into the end of the rail.

```
| Task | Agent | Success | Wilson 95% interval | Median metric | Median steps | Median tool calls | Mean safety interventions |
|---|---|---|---|---|---|---|---|
| balance | bang_bang | 30/30 | 0.89 to 1.00 | 5 seconds upright; 0.0026 mean abs pole angle (rad) | 500 | 1001 | 0.0 |
| recover | bang_bang | 0/30 | 0.00 to 0.11 | 4.46 seconds upright; 0.836 mean abs pole angle (rad) | 600 | 1201 | 105.0 |
```

`task` has `name`, `instruction`, `step_budget` and `seed`. The `seed` is a per-episode integer for the agent's own randomness; it is not the seed the task was set up with. `tools.call(tool, **arguments)` returns the tool result as a dict, or `{"error": message}`. `tools.list()` returns names, descriptions and JSON schemas. Return a number for the tasks that ask for one. From the command line: `mujoco-agent-bench run --agents my_module:my_agent`.

## Using it with an LLM (untested)

I have not run any of this section. No LLM or paid API was called while building this project, and there are no LLM results here.

Connect a coding agent to the server (commands follow each tool's documented `mcp add` form):

```
claude mcp add mujoco-bench -- mujoco-agent-bench serve --tier sandbox --audit-log /tmp/mujoco_audit.jsonl
codex mcp add mujoco-bench -- mujoco-agent-bench serve --tier sandbox --audit-log /tmp/mujoco_audit.jsonl
```

In the `sandbox` tier the default budgets end stepping 300 seconds after the server starts or after 20,000 steps, whichever comes first, and only a restart clears that; for a long interactive session raise them with `--max-wall-seconds` and `--max-session-steps`. Start with `--tier watch` if you only want the model to look. Connected this way the model can drive the scenes freely, but it is not being scored: the task suite needs the runner.

To score an LLM on the suite, wrap it as an agent function and pass it to `run_suite`. A sketch of the loop:

```python
def llm_agent(task, tools):
    schemas = tools.list()                       # hand these to your model as its tools
    messages = [{"role": "user", "content": task["instruction"]}]
    while True:
        reply = call_your_model(messages, schemas)        # your SDK call goes here
        if reply.tool_call is None:
            return parse_number(reply.text)               # final answer, if the task wants one
        result = tools.call(reply.tool_call.name, **reply.tool_call.arguments)
        messages += [reply, tool_result_message(result)]
```

A model that needs one tool round trip per control step will be slow and costly on the control tasks (`balance` allows 500 steps). Holding a command for several steps with `step(n)` is part of what the suite measures.

## How it works

- [session.py](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/src/mujoco_agent_bench/session.py): `SimSession` holds the model, the tier, the safety layer and the audit log. Every tool is a method wrapped by one decorator that checks the tier, collects interventions and writes the audit records.
- [server.py](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/src/mujoco_agent_bench/server.py): registers those methods on an `MCPServer` from the official MCP Python SDK.
- [tasks.py](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/src/mujoco_agent_bench/tasks.py): task setup (privileged, writes simulator state directly) and scorers (pure functions of simulator state).
- [runner.py](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/src/mujoco_agent_bench/runner.py): for each task and seed, builds a fresh session and server, connects the SDK's in-memory `Client`, hands the agent a blocking tool handle, then scores and computes Wilson intervals.
- [agents.py](https://github.com/rkparikh77/mujoco-agent-bench/blob/main/src/mujoco_agent_bench/agents.py): the baselines (random, noop, scripted, and the degraded scripted variants).

State returned by the tools is recomputed on a copy of the simulation data, so sensor readings and body positions match the returned qpos and qvel, and reading state never changes the trajectory.

## Limitations

- Simulation only, three toy planar scenes. Scores say nothing about real robots or about harder manipulation.
- The suite runs only against this reference server (see Scope at the top).
- 30 seeds per task still give wide intervals (see above); `--seeds N` runs more.
- The safety layer is a set of simple rules without formal guarantees. It does not check self-collision or contact forces.
- Hidden values (the mass, the push) are a fixed function of public code and the setup seed, and this is only made less convenient, not prevented: no tool reports them and the brief does not carry the setup seed, but the seed it does carry is a public hash of it, and with 30 candidates an agent that runs arbitrary code can invert that in a line and replay the generator. The suite assumes agents only use the tools; a hosted version would need secret seeds.
- The scripted reference uses only the tools at run time, but its gains, link lengths, clearances and force limits were hard-coded by someone who had read the scene and task code. It is an oracle-style reference, not an estimate of what an agent can work out from the tools.
- Several tasks are easy by construction: the simulation has no sensor noise, so `sysid_mass` is solved exactly by one push, and `read_sensor` is a single tool call. The suite checks basic competence through tools; it does not measure difficulty at the level of real manipulation.
- The wall-clock budget makes a run depend on machine speed if an agent gets close to it (600 s per episode in the suite).
- Rendering needs an OpenGL backend. It works on macOS here; on a headless Linux machine set `MUJOCO_GL=egl` or `osmesa`, which I have not tested. The render test skips when no backend is available.
- One server holds one simulation and one client at a time.

## Not yet

- Loading MuJoCo Menagerie robots
- ROS bridges
- GPU simulation (MJX)
- An LLM leaderboard, or any LLM results
- A task mode for interactive clients such as Claude Code, scored when the session ends
- Running the suite against other MuJoCo MCP servers
- A min-norm QP safety filter with joint coupling and self-collision constraints

## License

MIT
