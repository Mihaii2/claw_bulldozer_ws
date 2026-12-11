"""MCP server for the bulldozer robot (stdio). Any MCP client can use it.

It holds no robot logic: every tool forwards to the cockpit's agent gateway
(POST /api/agent/call/<tool>), which enforces permissions, approvals and logging.
Run with the agent venv (needs only the `mcp` package):
    .venv-agent/bin/python src/bulldozer/bulldozer/agent/mcp_server.py
Environment:
    BULLDOZER_URL               cockpit address (default http://127.0.0.1:5000)
    BULLDOZER_AGENT_TOKEN_FILE  token file (default ~/.config/bulldozer/agent_token)
    BULLDOZER_AGENT_NAME        name shown in the cockpit trace (default: the MCP client's name)
"""
import base64
import json
import os
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

from mcp.server import MCPServer
from mcp.server.mcpserver import Context, Image
from mcp.server.mcpserver.exceptions import ToolError
from mcp.types import ToolAnnotations

URL = os.environ.get('BULLDOZER_URL', 'http://127.0.0.1:5000').rstrip('/')
TOKEN_FILE = Path(os.environ.get('BULLDOZER_AGENT_TOKEN_FILE', Path.home() / '.config/bulldozer/agent_token'))
HTTP_TIMEOUT_S = 200  # above the gateway's max wait (agent.json max_wait_s)

INSTRUCTIONS = """You control a small 4-wheel skid-steer bulldozer robot with a lift arm, a tilting cup
(bucket) and a top claw. A phone camera looks forward and down over the cup; a second camera
is mounted on the claw. You act only through skills: call list_skills to see them, run_skill
to use one. Skills do the real-time control and safety; you choose what to do next from their
results and from look(). There is no wheel odometry: check progress with look().
A human operator watches every call, usually approves each step in the cockpit (run_skill
then waits for them), and can stop anything. Always give a short, honest reason. If unsure,
ask_operator. Typical task: look(prompt=...) -> search -> approach -> pickup -> look(camera="claw")."""

mcp = MCPServer('bulldozer', instructions=INSTRUCTIONS)
# Results are images + JSON text, not a structured schema.
READ = dict(structured_output=False, annotations=ToolAnnotations(readOnlyHint=True))
ACT = dict(structured_output=False, annotations=ToolAnnotations(readOnlyHint=False, destructiveHint=False))


def _agent_name(ctx: Context | None) -> str:
    name = os.environ.get('BULLDOZER_AGENT_NAME')
    if name:
        return name
    try:
        info = ctx.session.client_params.client_info
        return f'{info.name} {info.version}'.strip() if info and info.name else 'mcp-client'
    except AttributeError:
        return 'mcp-client'


def _call(ctx: Context | None, tool: str, arguments: dict) -> dict:
    try:
        token = TOKEN_FILE.read_text().strip()
    except OSError:
        raise ToolError(f'No agent token at {TOKEN_FILE}: start the cockpit (./run.sh) once first') from None
    body = json.dumps({'agent': _agent_name(ctx), 'arguments': {k: v for k, v in arguments.items() if v is not None}})
    request = urllib.request.Request(f'{URL}/api/agent/call/{tool}', data=body.encode(), method='POST',
                                     headers={'Content-Type': 'application/json', 'Authorization': f'Bearer {token}'})
    try:
        with urllib.request.urlopen(request, timeout=HTTP_TIMEOUT_S) as response:
            return json.loads(response.read())
    except urllib.error.HTTPError as exc:
        try:
            detail = json.loads(exc.read()).get('detail', exc.reason)
        except ValueError:
            detail = exc.reason
        raise ToolError(str(detail)) from None
    except (urllib.error.URLError, TimeoutError, ConnectionError) as exc:
        raise ToolError(f'Cockpit not reachable at {URL} ({exc}). Is ./run.sh running?') from None


def _content(result: dict) -> list[Any]:
    """Images exactly as the cockpit returned them, then the JSON output as text."""
    parts: list[Any] = [Image(data=base64.b64decode(i['jpeg_base64']), format='jpeg') for i in result['images']]
    parts.append(json.dumps(result['output'], indent=1))
    return parts


@mcp.tool(**READ)
def get_robot_state(ctx: Context) -> list[Any]:
    """Current robot state: connection, front ToF distance, arm/cup/claw/phone-tilt positions,
    camera health, agent access settings and the running skill (if any)."""
    return _content(_call(ctx, 'get_robot_state', {}))


@mcp.tool(**READ)
def look(ctx: Context, camera: str = 'phone', prompt: str | None = None, confidence: float | None = None) -> list[Any]:
    """Get the latest camera image ('phone' looks ahead over the cup, 'claw' is on the claw),
    with detection boxes. Give prompt (e.g. 'blue bottle') to run the open-vocabulary
    detector for that object first; confidence 0.05-0.95 (default from the robot config)."""
    return _content(_call(ctx, 'look', {'camera': camera, 'prompt': prompt, 'confidence': confidence}))


@mcp.tool(**READ)
def list_skills(ctx: Context) -> list[Any]:
    """Skills you may run: name, description and parameter JSON schema for each."""
    return _content(_call(ctx, 'list_skills', {}))


@mcp.tool(**ACT)
def run_skill(ctx: Context, name: str, reason: str, params: dict | None = None, wait_s: float = 45) -> list[Any]:
    """Start a skill and wait up to wait_s seconds for it to finish. reason: one or two
    sentences on why, shown to the operator. Returns state 'succeeded'/'failed'/'cancelled'
    with a result reason, or 'running' (then call wait_for_skill). The operator may need to
    approve each step, which takes time."""
    return _content(_call(ctx, 'run_skill', {'name': name, 'reason': reason, 'params': params or {}, 'wait_s': wait_s}))


@mcp.tool(**READ)
def wait_for_skill(ctx: Context, wait_s: float = 45) -> list[Any]:
    """Keep waiting (up to wait_s seconds) for the running skill to finish."""
    return _content(_call(ctx, 'wait_for_skill', {'wait_s': wait_s}))


@mcp.tool(**READ)
def get_skill_status(ctx: Context) -> list[Any]:
    """Status of the current or last skill, without waiting."""
    return _content(_call(ctx, 'get_skill_status', {}))


@mcp.tool(**ACT)
def stop_skill(ctx: Context, reason: str) -> list[Any]:
    """Stop the running skill immediately (the robot brakes)."""
    return _content(_call(ctx, 'stop_skill', {'reason': reason}))


@mcp.tool(**READ)
def ask_operator(ctx: Context, question: str, wait_s: float = 60) -> list[Any]:
    """Ask the human operator a question in the cockpit and wait up to wait_s seconds for the
    typed answer. If no answer yet, ask the same question again to keep waiting."""
    return _content(_call(ctx, 'ask_operator', {'question': question, 'wait_s': wait_s}))


if __name__ == '__main__':
    mcp.run()
