"""Tiny MCP client helper for the end-to-end tests."""

import json
import os

import anyio
import mcp

URL = f"http://127.0.0.1:{os.environ.get('REBOT_MCP_PORT', '8081')}/mcp"


def result_json(r):
    if r.structured_content:
        sc = r.structured_content
        return sc.get("result", sc) if isinstance(sc, dict) and set(sc) == {"result"} else sc
    for c in r.content:
        if getattr(c, "text", None):
            try:
                return json.loads(c.text)
            except ValueError:
                return {"text": c.text}
    return {}


class Session:
    """Synchronous wrapper: one call per anyio.run (simple, fine for tests)."""

    def __init__(self, url=URL):
        self.url = url

    def call(self, tool, timeout=120, **args):
        async def go():
            async with mcp.Client(self.url, read_timeout_seconds=timeout) as c:
                r = await c.call_tool(tool, args)
                if r.is_error:
                    return {"ok": False, "error": " ".join(getattr(x, "text", "") for x in r.content)}
                return result_json(r)
        return anyio.run(go)

    def tools(self):
        async def go():
            async with mcp.Client(self.url) as c:
                return [t.name for t in (await c.list_tools()).tools]
        return anyio.run(go)
