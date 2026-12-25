"""The Claude path, run through the real SDK against a local stand-in for the API (no network, no key)."""
import copy
import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

import pytest

from roboforge import ai, templates

PNG = "data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg=="


def sse(text, stop="end_turn"):
    evs = [{"type": "message_start", "message": {"id": "msg_1", "type": "message", "role": "assistant", "model": ai.MODEL_ID, "content": [],
                                                 "stop_reason": None, "stop_sequence": None, "usage": {"input_tokens": 10, "output_tokens": 1}}},
           {"type": "content_block_start", "index": 0, "content_block": {"type": "thinking", "thinking": "", "signature": ""}},
           {"type": "content_block_delta", "index": 0, "delta": {"type": "thinking_delta", "thinking": "two wheels"}},
           {"type": "content_block_delta", "index": 0, "delta": {"type": "signature_delta", "signature": "sig"}},
           {"type": "content_block_stop", "index": 0},
           {"type": "content_block_start", "index": 1, "content_block": {"type": "text", "text": ""}}]
    evs += [{"type": "content_block_delta", "index": 1, "delta": {"type": "text_delta", "text": text[i:i + 700]}} for i in range(0, len(text), 700)]
    evs += [{"type": "content_block_stop", "index": 1},
            {"type": "message_delta", "delta": {"stop_reason": stop, "stop_sequence": None}, "usage": {"output_tokens": 50}},
            {"type": "message_stop"}]
    return "".join(f"event: {e['type']}\ndata: {json.dumps(e)}\n\n" for e in evs).encode()


@pytest.fixture
def api(monkeypatch):
    seen, replies = [], []

    class H(BaseHTTPRequestHandler):
        def do_POST(self):
            seen.append(({k.lower(): v for k, v in self.headers.items()}, json.loads(self.rfile.read(int(self.headers["Content-Length"])))))
            code, body, ctype = replies.pop(0)
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass

    srv = HTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    monkeypatch.setenv("ANTHROPIC_BASE_URL", f"http://127.0.0.1:{srv.server_port}")
    monkeypatch.setenv("ANTHROPIC_API_KEY", "test-key")
    yield seen, lambda text, stop="end_turn": replies.append((200, sse(text, stop), "text/event-stream")), replies
    srv.shutdown()


def reply(model):
    return "- two-wheel robot\n```json\n" + json.dumps(model) + "\n```"


def test_photo_becomes_model(api):
    seen, say, _ = api
    say(reply(templates.make("diff_drive")))
    evs = list(ai.generate("40 cm long", [PNG]))
    assert evs[-1]["type"] == "done" and evs[-1]["source"] == "claude"
    assert len(evs[-1]["model"]["joints"]) == 2 and "two-wheel" in evs[-1]["notes"]
    assert any(e["type"] == "thinking" and e["text"] for e in evs)
    head, body = seen[0]
    assert "test-key" in head.get("authorization", "") + head.get("x-api-key", "")  # depends on the SDK version
    img = body["messages"][0]["content"][0]
    assert img["source"]["media_type"] == "image/png" and img["source"]["data"] in PNG
    assert "budget_tokens" not in json.dumps(body["thinking"])


def test_invalid_model_is_sent_back_once_for_repair(api):
    seen, say, _ = api
    good = templates.make("diff_drive")
    bad = copy.deepcopy(good)
    bad["joints"][0]["parent"] = "no_such_link"
    say(reply(bad))
    say(reply(good))
    evs = list(ai.generate("robot"))
    assert evs[-1]["type"] == "done" and not [i for i in evs[-1]["issues"] if i["level"] == "error"]
    assert len(seen) == 2 and "no_such_link" in seen[1][1]["messages"][-1]["content"]


@pytest.mark.parametrize("stop,word", [("refusal", "declined"), ("max_tokens", "too large")])
def test_stops_are_reported(api, stop, word):
    api[1]("partial", stop)
    evs = list(ai.generate("robot"))
    assert evs[-1]["type"] == "error" and word in evs[-1]["message"]


def test_rejected_key_falls_back_but_never_fakes_a_photo(api):
    bad = (401, json.dumps({"type": "error", "error": {"type": "authentication_error", "message": "invalid x-api-key"}}).encode(), "application/json")
    api[2].append(bad)
    evs = list(ai.generate("quadruped"))
    assert evs[-1]["source"] == "offline" and any("credentials" in e.get("message", "") for e in evs)
    api[2].append(bad)
    evs = list(ai.generate("", [PNG]))
    assert evs[-1]["type"] == "error" and "photos" in evs[-1]["message"]
