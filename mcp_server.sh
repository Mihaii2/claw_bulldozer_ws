#!/usr/bin/env bash
# Launch the bulldozer MCP server (stdio) for an MCP client (Kiro, VS Code Copilot, Claude Code, ...).
# One-time setup:  python3 -m venv .venv-agent && .venv-agent/bin/pip install -r src/bulldozer/requirements-agent.txt
DIR="$(cd "$(dirname "$0")" && pwd)"
exec "$DIR/.venv-agent/bin/python" "$DIR/src/bulldozer/bulldozer/agent/mcp_server.py" "$@"
