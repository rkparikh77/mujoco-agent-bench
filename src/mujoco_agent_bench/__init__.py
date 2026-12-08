"""Agent-evaluation task suite for MuJoCo through MCP, with permission tiers and a logged safety layer."""
from .agents import degraded, noop_agent, random_agent, scripted_agent
from .runner import Tools, run_episode, run_suite, to_markdown, wilson
from .safety import Limits, SafetyLayer
from .server import build_server
from .session import SimSession
from .tasks import TASKS, Task

__version__ = "0.1.0"
__all__ = ["SimSession", "Limits", "SafetyLayer", "build_server", "TASKS", "Task", "Tools", "run_episode",
           "run_suite", "to_markdown", "wilson", "random_agent", "scripted_agent", "noop_agent", "degraded"]
