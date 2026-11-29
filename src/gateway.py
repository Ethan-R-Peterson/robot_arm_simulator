"""Project 1 TCP/JSON publish/subscribe and service routing, adapted for FK.

Each client has one writer and an output queue. Concurrent publishers cannot
interleave JSON bytes, and a slow subscriber cannot block the other clients.
Local node callbacks and services use the same bus as external connections.
"""
from collections import defaultdict
import json
import queue
import socket
import threading
import time
import uuid

HOST, PORT = "127.0.0.1", 9095
MAX_LINE = 4 * 1024 * 1024


class Client:
    def __init__(self, gateway, connection):
        self.gateway = gateway
        self.connection = connection
        self.outbox = queue.Queue(maxsize=128)
        self.closed = threading.Event()
        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def send(self, message):
        if self.closed.is_set():
            return
        data = (json.dumps(message, separators=(",", ":"), allow_nan=False)
                + "\n").encode("utf-8")
        try:
            self.outbox.put_nowait(data)
        except queue.Full:
            self.close()

    def close(self):
        if not self.closed.is_set():
            self.closed.set()
            try:
                self.connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self.connection.close()

    def write(self):
        try:
            while not self.closed.is_set():
                try:
                    data = self.outbox.get(timeout=0.2)
                except queue.Empty:
                    continue
                self.connection.sendall(data)
        except OSError:
            pass
        finally:
            self.close()

    def read(self):
        threading.Thread(target=self.write, daemon=True).start()
        try:
            with self.connection.makefile("rb") as stream:
                while not self.closed.is_set():
                    # Buffered readline grows to the actual newline; it is not
                    # limited by recv packet sizes or a 64 KiB fixed buffer.
                    line = stream.readline(MAX_LINE + 1)
                    if not line:
                        break
                    if len(line) > MAX_LINE:
                        break
                    if not line.strip():
                        continue
                    try:
                        message = json.loads(line, parse_constant=reject_constant)
                        if not isinstance(message, dict):
                            raise ValueError("expected JSON object")
                        self.gateway.dispatch(self, message)
                    except (ValueError, TypeError, KeyError, UnicodeError) as error:
                        self.gateway.status(self, {}, "error", str(error))
        except OSError:
            pass
        finally:
            self.close()
            self.gateway.remove(self)


def reject_constant(value):
    raise ValueError("non-finite JSON number: " + value)


class Gateway:
    def __init__(self):
        self.lock = threading.RLock()
        self.subscribers = defaultdict(set)
        self.publishers = defaultdict(set)
        self.callbacks = defaultdict(list)
        self.local_services = {}
        self.providers = {}
        self.pending = {}
        self.clients = set()

    def subscribe_local(self, topic, callback):
        self.callbacks[topic].append(callback)

    def call_local(self, service, args):
        """In-process service ABI: values, result, status (no socket hop)."""
        with self.lock:
            return self.local_services[service](args)

    def publish(self, topic, message):
        with self.lock:
            for callback in self.callbacks.get(topic, ()):
                callback(message)
            envelope = {"op": "publish", "topic": topic, "msg": message}
            for client in tuple(self.subscribers.get(topic, ())):
                client.send(envelope)

    @staticmethod
    def status(client, request, level, message):
        response = {"op": "status", "level": level, "msg": message}
        if "id" in request:
            response["id"] = request["id"]
        client.send(response)

    @staticmethod
    def response(client, service, identifier, values, result, status=""):
        client.send({"op": "service_response", "service": service,
                     "id": identifier, "values": values,
                     "result": result, "status": status})

    def dispatch(self, client, request):
        op = request.get("op")
        with self.lock:
            if op in ("advertise", "unadvertise", "subscribe", "unsubscribe", "publish"):
                topic = request.get("topic")
                if not isinstance(topic, str) or not topic:
                    self.status(client, request, "error", "missing topic")
                    return
                if op == "advertise":
                    self.publishers[topic].add(client)
                elif op == "unadvertise":
                    self.publishers[topic].discard(client)
                elif op == "subscribe":
                    self.subscribers[topic].add(client)
                    self.status(client, request, "info", "subscribed to " + topic)
                elif op == "unsubscribe":
                    self.subscribers[topic].discard(client)
                elif "msg" in request:
                    self.publish(topic, request["msg"])
                else:
                    self.status(client, request, "error", "missing msg")
            elif op in ("advertise_service", "unadvertise_service", "call_service", "service_response"):
                service = request.get("service")
                if not isinstance(service, str) or not service:
                    self.status(client, request, "error", "missing service")
                    return
                if op == "advertise_service":
                    self.providers[service] = client
                    self.status(client, request, "info", "advertised service " + service)
                elif op == "unadvertise_service":
                    if self.providers.get(service) is client:
                        del self.providers[service]
                elif op == "call_service":
                    if "id" not in request or "args" not in request:
                        self.status(client, request, "error", "missing id or args")
                        return
                    identifier, args = request["id"], request["args"]
                    if service in self.local_services:
                        values, result, status = self.call_local(service, args)
                        self.response(client, service, identifier, values, result, status)
                    elif service in self.providers:
                        provider = self.providers[service]
                        token = uuid.uuid4().hex
                        self.pending[token] = (provider, client, identifier, service, time.monotonic()+5)
                        provider.send({"op": "call_service", "service": service,
                                       "id": token, "args": args})
                    else:
                        self.response(client, service, identifier, {}, False, "missing provider")
                else:
                    token = request.get("id")
                    pending = self.pending.get(token) if isinstance(token, str) else None
                    if pending and pending[0] is client and pending[3] == service:
                        del self.pending[token]
                        self.response(pending[1], service, pending[2], request.get("values", {}),
                                      request.get("result", False), request.get("status", ""))
            else:
                self.status(client, request, "error", "unknown op")

    def expire_calls(self):
        with self.lock:
            now = time.monotonic()
            for token, pending in tuple(self.pending.items()):
                if pending[4] <= now:
                    del self.pending[token]
                    self.response(pending[1], pending[3], pending[2], {}, False, "service timeout")

    def remove(self, client):
        with self.lock:
            self.clients.discard(client)
            for subscriptions in (self.subscribers, self.publishers):
                for topic in list(subscriptions):
                    subscriptions[topic].discard(client)
                    if not subscriptions[topic]:
                        del subscriptions[topic]
            for service, provider in tuple(self.providers.items()):
                if provider is client:
                    del self.providers[service]
            for token, pending in tuple(self.pending.items()):
                if pending[0] is client or pending[1] is client:
                    del self.pending[token]
                    if pending[0] is client and pending[1] is not client:
                        self.response(pending[1], pending[3], pending[2], {}, False,
                                      "provider disconnected")

    def serve(self, port=PORT):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((HOST, port))
            server.listen()
            print("listening on %s:%s" % (HOST, port), flush=True)
            try:
                while True:
                    connection, _ = server.accept()
                    client = Client(self, connection)
                    with self.lock:
                        self.clients.add(client)
                    threading.Thread(target=client.read, daemon=True).start()
            finally:
                with self.lock:
                    for client in tuple(self.clients):
                        client.close()
