"""Client-server round trips through the official MCP SDK: in memory, and over stdio."""
import json
import sys

import anyio
import mujoco
import pytest
from mcp import Client, StdioServerParameters

from mujoco_agent_bench import SimSession, build_server
from mujoco_agent_bench.cli import main
from mujoco_agent_bench.session import TOOLS


def _can_render() -> bool:
    try:
        mujoco.Renderer(mujoco.MjModel.from_xml_string("<mujoco/>"), 16, 16).close()
        return True
    except Exception:
        return False


def test_in_process_round_trip():
    session = SimSession("sandbox", "cartpole")

    async def go():
        async with Client(build_server(session)) as client:
            tools = (await client.list_tools()).tools
            assert sorted(t.name for t in tools) == sorted(TOOLS)
            assert all(t.description for t in tools)
            step_schema = next(t for t in tools if t.name == "step").input_schema
            assert step_schema["properties"]["n"]["type"] == "integer"

            info = (await client.call_tool("get_model_info", {})).structured_content
            assert info["scene"] == "cartpole" and info["tier"] == "sandbox" and info["timestep"] == 0.01
            assert info["actuators"] == [{"name": "cart_motor", "gear": 1.0, "joint": "slider", "ctrlrange": [-10.0, 10.0]}]

            r = await client.call_tool("set_controls", {"ctrl": [25.0]})
            assert not r.is_error and r.structured_content["applied"] == [10.0]
            assert r.structured_content["interventions"][0]["kind"] == "ctrl_clip"
            state = (await client.call_tool("step", {"n": 10})).structured_content
            assert state["steps_done"] == 10 and state["time"] == pytest.approx(0.1)
            assert state["qpos"] == session.data.qpos.tolist() and state["qpos"][0] > 0   # pushed to +x
            assert set(state["sensors"]) == {"cart_pos", "cart_vel", "pole_angle", "pole_vel"}
            assert set(state["body_positions"]) == {"cart", "pole"}

            bad = await client.call_tool("step", {"n": "many"})          # rejected by the SDK's schema check
            assert bad.is_error
            assert (await client.call_tool("no_such_tool", {"x": 1})).is_error
            wrong = await client.call_tool("set_controls", {"ctrl": [1.0, 2.0]})
            assert wrong.is_error and "expected 1 control values" in wrong.content[0].text
            switched = await client.call_tool("load_scene", {"name": "pusher"})
            assert len(switched.structured_content["qpos"]) == 4

    anyio.run(go)
    calls = [r for r in session.audit if r["event"] == "tool_call"]
    assert [(r["tool"], r["outcome"]) for r in calls] == [
        ("get_model_info", "ok"), ("set_controls", "ok"), ("step", "ok"), ("step", "error"),
        ("no_such_tool", "error"), ("set_controls", "rejected"), ("load_scene", "ok")]
    assert calls[3]["args"] == {"n": "many"} and calls[3]["error"].startswith("not dispatched")
    assert session.steps == 10                                           # the bad calls changed nothing


def test_watch_tier_over_mcp_cannot_control():
    session = SimSession("watch", "reacher")

    async def go():
        async with Client(build_server(session)) as client:
            for tool, args in [("set_controls", {"ctrl": [1.0, 1.0]}), ("step", {"n": 1}), ("reset", {})]:
                r = await client.call_tool(tool, args)
                assert r.is_error and "watch" in r.content[0].text
            return (await client.call_tool("get_state", {})).structured_content

    state = anyio.run(go)
    assert state["time"] == 0.0 and state["ctrl"] == [0.0, 0.0]
    assert [r["outcome"] for r in session.audit] == ["denied", "denied", "denied", "ok"]


@pytest.mark.skipif(not _can_render(), reason="offscreen rendering unavailable on this machine")
def test_render_returns_a_png_image():
    async def go():
        async with Client(build_server(SimSession("watch", "pusher"))) as client:
            return await client.call_tool("render", {"width": 160, "height": 120})

    r = anyio.run(go)
    assert not r.is_error and r.content[0].type == "image" and r.content[0].mime_type == "image/png"
    import base64
    png = base64.b64decode(r.content[0].data)
    assert png[:8] == b"\x89PNG\r\n\x1a\n" and int.from_bytes(png[16:20], "big") == 160 and int.from_bytes(png[20:24], "big") == 120


def test_render_rejects_bad_size():
    from mcp.server.mcpserver.exceptions import ToolError
    with pytest.raises(ToolError, match="width"):
        SimSession("watch").render(width=4000)


@pytest.mark.parametrize("tier,outcome", [("watch", "denied"), ("sandbox", "ok")])
def test_stdio_server_round_trip_writes_the_audit_log(tmp_path, tier, outcome):
    log = tmp_path / "audit.jsonl"
    params = StdioServerParameters(command=sys.executable, args=[
        "-m", "mujoco_agent_bench.cli", "serve", "--tier", tier, "--scene", "cartpole", "--audit-log", str(log), "--max-session-steps", "3"])

    async def go():
        async with Client(params) as client:
            state = (await client.call_tool("get_state", {})).structured_content
            stepped = await client.call_tool("step", {"n": 5})
            return state, stepped

    state, stepped = anyio.run(go)
    assert state["qpos"] == [0.0, 0.0]
    records = [json.loads(line) for line in log.read_text().splitlines() if '"tool_call"' in line]
    assert [(r["tool"], r["outcome"], r["tier"]) for r in records] == [("get_state", "ok", tier), ("step", outcome, tier)]
    if tier == "sandbox":
        assert stepped.structured_content["steps_done"] == 3      # --max-session-steps reached the safety layer
    else:
        assert stepped.is_error


def test_cli_run_writes_results(tmp_path, capsys):
    main(["run", "--agents", "scripted", "--tasks", "read_sensor", "sysid_mass", "--out", str(tmp_path),
          "--audit-dir", str(tmp_path / "audit")])
    results = json.loads((tmp_path / "results.json").read_text())
    assert results["agents"]["scripted"]["sysid_mass"]["successes"] == 10
    assert "| read_sensor | scripted | 10/10 |" in (tmp_path / "results.md").read_text()
    assert "| sysid_mass | scripted | 10/10 |" in capsys.readouterr().out
    assert len(list((tmp_path / "audit").iterdir())) == 20
