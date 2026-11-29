"""Offline HTTP viewer bridge. Robot data arrives through external TCP only."""
import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import threading
import time

from client import Connection, load_robot

ROOT = Path(__file__).resolve().parents[1]


class Bridge:
    def __init__(self, port):
        self.port = port
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.state = {"connected": False, "model": None, "world": None, "joints": None, "fsm": None}

    def monitor(self):
        while not self.stop.is_set():
            try:
                with Connection(self.port) as connection:
                    for topic in ("/xform_world", "/joint_states", "/fsm/status"):
                        connection.send({"op": "subscribe", "topic": topic, "type": "viewer"})
                    mapping = {"/xform_world": "world", "/joint_states": "joints", "/fsm/status": "fsm"}
                    with self.lock:
                        self.state["connected"] = True
                    model_time = 0
                    while not self.stop.is_set():
                        now = time.monotonic()
                        if now-model_time > .5:
                            with Connection(self.port) as rpc:
                                model = rpc.call("/viewer/model", {})
                            with self.lock:
                                self.state["model"] = model["values"] if model["result"] else None
                            model_time = now
                        reply = connection.receive()
                        if reply.get("op") == "publish" and reply.get("topic") in mapping:
                            with self.lock:
                                self.state[mapping[reply["topic"]]] = reply["msg"]
                                self.state["updated"] = time.time()
            except (OSError, ValueError):
                with self.lock:
                    self.state.update(connected=False, model=None, world=None, joints=None, fsm=None)
                self.stop.wait(.5)


def handler(bridge):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, data, status=200, content_type="application/json"):
            body = data if isinstance(data, bytes) else json.dumps(data, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/api/state":
                with bridge.lock:
                    self.reply(bridge.state)
            elif self.path in ("/", "/viewer.js", "/style.css"):
                name = {"/": "index.html", "/viewer.js": "viewer.js", "/style.css": "style.css"}[self.path]
                kind = {"index.html": "text/html; charset=utf-8", "viewer.js": "text/javascript", "style.css": "text/css"}[name]
                self.reply((ROOT/"viewer"/name).read_bytes(), content_type=kind)
            else:
                self.reply({"error": "not found"}, 404)

        def do_POST(self):
            try:
                if self.headers.get("Origin") not in (None, "http://"+self.headers.get("Host", "")):
                    raise ValueError("request must come from this viewer")
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 4*1024*1024:
                    raise ValueError("invalid request size")
                data = json.loads(self.rfile.read(length))
                with Connection(bridge.port) as connection:
                    if self.path == "/api/robot":
                        result = {"values": load_robot(connection, data["text"]), "result": True}
                    elif self.path == "/api/service":
                        allowed = {"/fsm/"+n for n in ("update_logic", "get_logic", "set_running", "fire_transition", "save_to_file", "load_from_file", "list_saved")}
                        allowed.add("/joint_state_publisher/reset")
                        if data["service"] not in allowed:
                            raise ValueError("unsupported viewer service")
                        result = connection.call(data["service"], data.get("args", {}))
                    elif self.path == "/api/publish" and data["topic"] in ("/joint_trajectory", "/global_pose"):
                        connection.send({"op": "publish", "topic": data["topic"], "msg": data["msg"]})
                        result = {"result": True, "values": {}}
                    else:
                        raise ValueError("unknown endpoint")
                self.reply(result)
            except (OSError, ValueError, TypeError, KeyError, TimeoutError) as error:
                self.reply({"result": False, "status": str(error)}, 400)
    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8080, help="viewer HTTP port")
    parser.add_argument("--runtime-port", type=int, default=9095)
    args = parser.parse_args()
    bridge = Bridge(args.runtime_port)
    worker = threading.Thread(target=bridge.monitor, daemon=True)
    worker.start()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler(bridge))
    print("Open http://127.0.0.1:%d in your browser" % args.port, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.stop.set()
        server.server_close()


if __name__ == "__main__":
    main()
