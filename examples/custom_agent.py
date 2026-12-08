"""Write your own agent: a function of (task, tools). This one is a bang-bang pole balancer.

Run: python examples/custom_agent.py
"""
from mujoco_agent_bench import TASKS, run_suite, to_markdown


def bang_bang(task: dict, tools):
    """Push the cart toward the side the pole is leaning to, at full force."""
    state = tools.call("get_state")
    if "pole_angle" not in state["sensors"]:
        return None                                   # not a cart-pole task: give up
    while state["steps_remaining"] > 0:
        lean = state["sensors"]["pole_angle"][0] + 0.2 * state["sensors"]["pole_vel"][0]
        tools.call("set_controls", ctrl=[10.0 if lean > 0 else -10.0])
        state = tools.call("step", n=1)


if __name__ == "__main__":
    tasks = [t for t in TASKS if t.name in ("balance", "recover")]
    print(to_markdown(run_suite({"bang_bang": bang_bang}, tasks)))
