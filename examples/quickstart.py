"""Talk to the reference server through the MCP SDK, in one process.

Run: python examples/quickstart.py
"""
import anyio
from mcp import Client

from mujoco_agent_bench import SimSession, build_server


async def main() -> None:
    session = SimSession(tier="sandbox", scene="cartpole", audit_path="quickstart_audit.jsonl")
    async with Client(build_server(session)) as client:
        info = (await client.call_tool("get_model_info", {})).structured_content
        print("actuators:", info["actuators"])

        r = (await client.call_tool("set_controls", {"ctrl": [25.0]})).structured_content
        print("asked for 25 N, applied:", r["applied"], "| interventions:", r["interventions"])

        state = (await client.call_tool("step", {"n": 500})).structured_content
        print("asked for 500 steps, ran:", state["steps_done"], "| time:", round(state["time"], 2))
        print("interventions:", [(i["kind"], i["target"], i["count"]) for i in state["interventions"]])
        print("cart position:", round(state["sensors"]["cart_pos"][0], 3), "(rail ends at 1.8)")

    watcher = SimSession(tier="watch", scene="cartpole")
    async with Client(build_server(watcher)) as client:
        denied = await client.call_tool("set_controls", {"ctrl": [1.0]})
        print("watch tier:", denied.content[0].text)

    print("audit log lines:", len(session.audit))
    for record in session.audit:
        print(" ", {k: record[k] for k in ("seq", "event", "tool") if k in record}, record.get("kind", record.get("outcome")))


anyio.run(main)
