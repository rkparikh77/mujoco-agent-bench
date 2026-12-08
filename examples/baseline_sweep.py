"""Every degradation level of the scripted reference that was tried, not only the two in the main table.

    python examples/baseline_sweep.py > results/sweep.md

Prints successes out of 30 seeds per task. `noise s` adds Gaussian noise with standard deviation
s times each actuator's half range to every command (kept inside the limits); `hold k` makes every
step call k times longer, so the controller updates its command k times less often.
"""
from mujoco_agent_bench import TASKS, degraded, noop_agent, random_agent, run_suite, scripted_agent

agents = {"noop": noop_agent, "random": random_agent,
          **{f"scripted, noise {s}": degraded(sigma=s) for s in (0.05, 0.1, 0.2, 0.4)},
          **{f"scripted, hold {k}": degraded(hold=k) for k in (2, 4, 8)},
          "scripted": scripted_agent}
results = run_suite(agents)["agents"]
print("| Agent | " + " | ".join(t.name for t in TASKS) + " | Tasks at 30/30 |")
print("|---|" + "---|" * (len(TASKS) + 1))
for name, per_task in results.items():
    wins = [per_task[t.name]["successes"] for t in TASKS]
    print(f"| {name} | " + " | ".join(map(str, wins)) + f" | {sum(w == 30 for w in wins)} |")
