"""External TCP client used by the CLI and the browser viewer bridge."""
import json
import socket
import time
import uuid


class Connection:
    # Simple TCP client that sends and receives JSON messages to/from the http://127.0.0.1:9095 server. 
    # It provides methods to send messages, receive responses, and call services on the server. 
    def __init__(self, port=9095):
        self.socket = socket.create_connection(("127.0.0.1", port), timeout=5)
        self.stream = self.socket.makefile("rb")

    def send(self, message):
        self.socket.sendall((json.dumps(message, allow_nan=False)+"\n").encode("utf-8"))

    def receive(self):
        line = self.stream.readline()
        if not line:
            raise ConnectionError("runtime disconnected")
        return json.loads(line)

    def call(self, service, args):
        identifier = uuid.uuid4().hex
        self.send({"op": "call_service", "service": service, "id": identifier, "args": args})
        while True:
            reply = self.receive()
            if reply.get("op") == "service_response" and reply.get("id") == identifier:
                return reply

    def close(self):
        self.stream.close()
        self.socket.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

# Load the robot description into the parameter server, which is used by the robot_state_publisher node. Robot description is in URDF format, which is an XML format used by ROS.
def load_robot(connection, text):
    result = connection.call("/param_server/set_param", {"name": "robot_description", "value": text})
    if not result["result"]:
        raise ValueError(result["status"])
    version = result["values"]["version"]
    deadline = time.monotonic()+3
    while time.monotonic() < deadline:
        reply = connection.call("/param_server/get_param", {"name": "/robot_state_publisher/description_status"})
        status = reply["values"].get("value")
        if status and status["version"] >= version:
            if not status["accepted"]:
                raise ValueError(status["error"])
            return status
        time.sleep(.05)
    raise TimeoutError("robot description was not processed")
