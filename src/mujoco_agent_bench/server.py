"""Reference MCP server: exposes a SimSession's tools over the official MCP Python SDK."""
from __future__ import annotations

from mcp.server import MCPServer
from mcp.server.mcpserver import Image

from .session import TOOLS, SimSession


def build_server(session: SimSession) -> MCPServer:
    """All tools are registered in every tier; the session denies and logs what the tier forbids."""
    async def audit_unreached(ctx, call_next):
        """Log tool calls the SDK answers itself (unknown tool, arguments of the wrong type)."""
        if ctx.method != "tools/call":
            return await call_next(ctx)
        before = session._seq
        try:
            return await call_next(ctx)
        finally:
            if session._seq == before:   # no session tool ran, so nothing was logged yet
                params = ctx.params or {}
                session._log({"event": "tool_call", "tool": params.get("name"), "args": params.get("arguments"),
                              "outcome": "error", "error": "not dispatched: unknown tool or invalid arguments",
                              "interventions": 0, "sim_time": float(session.data.time)})

    server = MCPServer(
        "mujoco-agent-bench",
        middleware=[audit_unreached],
        instructions=(f"MuJoCo simulation, permission tier '{session.tier}'. Call get_model_info first. "
                      "Typical loop: set_controls, step, read the returned state."),
    )
    for name in TOOLS:
        if name != "render":
            server.add_tool(getattr(session, name))

    def render(width: int = 320, height: int = 240) -> Image:
        """Render the current frame offscreen and return it as a PNG image."""
        return Image(data=session.render(width, height), format="png")

    server.add_tool(render)
    return server
