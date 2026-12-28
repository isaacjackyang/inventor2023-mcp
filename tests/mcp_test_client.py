"""Shared stdio client for the Inventor MCP acceptance tests."""

import hashlib
import json
import subprocess
import tomllib
from contextlib import contextmanager
from pathlib import Path


@contextmanager
def client(exe, *, env=None, stderr=None, shutdown_timeout=15):
    with subprocess.Popen(
        [exe],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        encoding="utf8",
        env=env,
        stderr=stderr,
    ) as p:
        seq = 0

        def rpc(method, params):
            nonlocal seq
            seq += 1
            p.stdin.write(
                json.dumps(dict(jsonrpc="2.0", id=seq, method=method, params=params))
                + "\n"
            )
            p.stdin.flush()
            reply = json.loads(p.stdout.readline())
            assert reply["id"] == seq and "result" in reply, reply
            return reply["result"]

        try:
            info = rpc(
                "initialize",
                dict(
                    protocolVersion="2025-06-18",
                    capabilities={},
                    clientInfo=dict(name="drawing-check", version="1"),
                ),
            )
            assert (
                info["serverInfo"]["version"]
                == tomllib.loads(
                    (Path(__file__).resolve().parents[1] / "Cargo.toml").read_text(
                        "utf-8-sig"
                    )
                )["package"]["version"]
            )
            p.stdin.write('{"jsonrpc":"2.0","method":"notifications/initialized"}\n')
            p.stdin.flush()
            tools = {
                t["name"]: t["inputSchema"] for t in rpc("tools/list", {})["tools"]
            }
            yield rpc, tools
        finally:
            p.stdin.close()
            p.wait(timeout=shutdown_timeout)
        assert p.returncode == 0


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def request(rpc):
    def call(tool, args=None, reject=False):
        response = rpc(
            "tools/call", dict(name="inventor_" + tool, arguments=args or {})
        )
        text = response["content"][0]["text"]
        if reject:
            assert response.get("isError"), (tool, text[:600])
            return
        assert not response.get("isError"), (tool, text[:950])
        return json.loads(text)

    return call
