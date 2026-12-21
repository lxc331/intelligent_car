#!/usr/bin/env python3
"""OpenAI-compatible chat-completions mock for CarPilot offline E2E tests.

    python tools/mock_ai_server.py
    # In the app: provider=Custom, base URL http://10.0.2.2:8089/v1
    #             model=mock-robot, API key=any non-empty test key

The mock returns the same JSON-only plan contract as a real model. Special
command substrings for exercising the UI: "slow" (6-second move), "badplan"
(overspeed and must be rejected by the app validator).
This is a development aid only; it never contacts a real AI provider.
"""

from __future__ import annotations

import argparse
import json
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


ARGUMENTS = None


def choose_plan(payload: dict) -> tuple[str, dict]:
    messages = payload.get("messages") or []
    user_text = next((m.get("content", "") for m in reversed(messages) if m.get("role") == "user"), "")
    command_line = user_text.split("车辆遥测快照", 1)[0].lower()
    if "badplan" in command_line:
        return "badplan", {
            "response": "模拟模型返回了一个超速计划，App 应当拒绝。",
            "actions": [{"type": "move", "vx": 0.9, "seconds": 1.0}],
        }
    if "slow" in command_line:
        return "slow", {
            "response": "已规划一段慢速直行测试，6 秒后停车。",
            "actions": [
                {"type": "move", "vx": 0.06, "vy": 0.0, "wz": 0.0, "seconds": 6.0},
                {"type": "stop"},
            ],
        }
    return "default", {
        "response": "已规划：短暂前进，然后调整云台俯仰并半开夹爪，最后停车。",
        "actions": [
            {"type": "move", "vx": 0.06, "vy": 0.0, "wz": 0.0, "seconds": 1.0},
            {"type": "servo", "targets": {"pitch": 1300, "gripper": 1750}, "duration": 0.8},
            {"type": "stop"},
        ],
    }


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt: str, *args) -> None:
        return

    def _send_json(self, document: dict, status: int = 200) -> None:
        body = json.dumps(document, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        if self.path == "/health":
            self._send_json({"ok": True, "service": "carpilot-mock-ai"})
        elif self.path == "/mock/requests":
            self._send_json({"count": len(REQUESTS), "requests": REQUESTS[-20:]})
        else:
            self._send_json({"error": "not found"}, 404)

    def do_POST(self) -> None:
        path = self.path.split("?", 1)[0].rstrip("/")
        if not path.endswith("/chat/completions"):
            self._send_json({"error": {"message": "use /v1/chat/completions"}}, 404)
            return
        length = int(self.headers.get("Content-Length", "0"))
        try:
            payload = json.loads(self.rfile.read(length))
        except Exception:
            self._send_json({"error": {"message": "invalid json"}}, 400)
            return
        mode, plan = choose_plan(payload)
        content = json.dumps(plan, ensure_ascii=False)
        REQUESTS.append({
            "time": round(time.time(), 3),
            "path": self.path,
            "authorization": self.headers.get("Authorization", ""),
            "model": payload.get("model"),
            "stream": payload.get("stream"),
            "max_tokens": payload.get("max_tokens"),
            "temperature": payload.get("temperature"),
            "mode": mode,
            "messages_count": len(payload.get("messages") or []),
            "user_text": next((m.get("content", "") for m in reversed(payload.get("messages") or []) if m.get("role") == "user"), ""),
        })
        print(f"[AI] mode={mode} model={payload.get('model')} authorization={'present' if self.headers.get('Authorization') else 'missing'}", flush=True)
        self._send_json({
            "id": "chatcmpl-carpilot-mock",
            "object": "chat.completion",
            "created": int(time.time()),
            "model": payload.get("model") or "mock-robot",
            "choices": [{
                "index": 0,
                "message": {"role": "assistant", "content": content},
                "finish_reason": "stop",
            }],
            "usage": {"prompt_tokens": 100, "completion_tokens": 60, "total_tokens": 160},
        })


REQUESTS = []


def main() -> None:
    global ARGUMENTS
    parser = argparse.ArgumentParser(description="CarPilot offline OpenAI-compatible mock server")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8089)
    ARGUMENTS = parser.parse_args()
    httpd = ThreadingHTTPServer((ARGUMENTS.host, ARGUMENTS.port), Handler)
    print(f"[AI] mock chat-completions server on http://0.0.0.0:{ARGUMENTS.port}/v1", flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("mock AI server stopped", flush=True)
    finally:
        httpd.server_close()


if __name__ == "__main__":
    main()
