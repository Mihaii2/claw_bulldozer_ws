# LLM agents (MCP)

Any MCP-capable agent (Kiro, VS Code + GitHub Copilot agent mode, Claude Code, Cursor,
Antigravity, ...) can drive the robot through its skills. The model choice is the agent
app's: whatever model you pick there is the one deciding.

```
agent app ──MCP stdio──> mcp_server.sh ──HTTP, localhost + token──> cockpit gateway ──> skills ──> robot
```

The MCP server (`bulldozer/agent/mcp_server.py`) has no robot logic. The cockpit gateway
(`bulldozer/agent/gateway.py`) enforces everything:

- **Agent access** is off until you tick *Allow agent access* in the cockpit Agent card.
  Turning it off stops a skill the agent started.
- Agents can only run skills listed in `config/agent.json` (`allowed_skills`), with each
  skill's own limits. No raw motor commands, approvals, mode changes or ToF limit.
- Skills start in **Approve each step** mode: you press Space in the cockpit for each step.
  *Allow Auto* lets agent-started skills run without approvals.
- Your STOP, Esc and manual keys cancel the skill as always; the agent is told why.
- Only local connections with the token (`~/.config/bulldozer/agent_token`, created on
  the first cockpit start, mode 600) can call the agent API.

## Tools the agent gets

| Tool | Does |
|---|---|
| `get_robot_state` | ToF, joint positions, camera health, access settings, running skill |
| `look(camera, prompt?, confidence?)` | Latest `phone` or `claw` image + detection boxes; a prompt runs the open-vocabulary detector for that object |
| `list_skills` | Allowed skills with descriptions and parameter schemas |
| `run_skill(name, reason, params, wait_s=45)` | Start a skill and wait for its result (or `running` → `wait_for_skill`) |
| `wait_for_skill`, `get_skill_status`, `stop_skill(reason)` | Follow or stop the running skill |
| `ask_operator(question)` | Question appears in the Agent card; waits for your typed answer |

`run_skill` waits at most 45 s per call by default (MCP clients often time out tool calls
at about 60 s); with approvals it may return `running` with the step waiting for you, and
the agent calls `wait_for_skill` to continue.

## Transparency

Every tool call is written to `agent_sessions/<UTC time>_<agent>/events.jsonl` with the
exact input (including the required `reason`), the exact output, every image as a JPEG
file, `think_s` (time from the previous answer to this call: the agent and model working)
and `duration_s` (cockpit time, including waiting for your approvals). Your answers and
access changes are in the same file. The Agent card shows the live log; **Open full trace**
shows every call with inputs, outputs and images, for live or past sessions.

Not visible: the agent app's own system prompt, conversation and hidden reasoning. They
never reach the robot side.

## Setup

```bash
python3 -m venv .venv-agent
.venv-agent/bin/pip install -r src/bulldozer/requirements-agent.txt
./run.sh   # cockpit must be running; creates the token on first start
```

The agent venv is separate on purpose: the MCP SDK needs newer pydantic/starlette than
the cockpit's system FastAPI. The MCP server only needs `mcp` and the Python standard library.

Register `mcp_server.sh` (absolute path) as a stdio MCP server in your agent app:

- **Kiro**: `.kiro/settings/mcp.json`
  ```json
  {"mcpServers": {"bulldozer": {"command": "/home/mihai/ROS_projects/bulldozer_claw_ws/mcp_server.sh", "args": []}}}
  ```
- **VS Code + Copilot (agent mode)**: `.vscode/mcp.json`
  ```json
  {"servers": {"bulldozer": {"type": "stdio", "command": "${workspaceFolder}/mcp_server.sh"}}}
  ```
- **Claude Code**: `claude mcp add bulldozer -- /home/mihai/ROS_projects/bulldozer_claw_ws/mcp_server.sh`
- **Others** (Cursor, Antigravity, ...): add a stdio server with the same command in the
  app's MCP settings (most use the `mcpServers` format shown for Kiro).

Optional environment: `BULLDOZER_URL` (default `http://127.0.0.1:5000`),
`BULLDOZER_AGENT_NAME` (name in the trace; default is the MCP client's own name),
`BULLDOZER_AGENT_TOKEN_FILE`.

Then: tick *Allow agent access*, and ask the agent e.g. "Find the blue bottle and pick it up."
