"""The three graded nodes, sharing an in-process gateway and service bus."""
import xml.etree.ElementTree as ET

from robot import parse_description
from transforms import IDENTITY, compose, matrix, motion, read_transform, wire_transform

SET_PARAM = "/param_server/set_param"
GET_PARAM = "/param_server/get_param"
DESCRIPTION_STATUS = "/robot_state_publisher/description_status"
ZERO_STAMP = {"sec": 0, "nanosec": 0}


class ParameterServer:
    def __init__(self, bus):
        self.parameters = {}
        # Assign service methods to service names in the bus's local_services dictionary, allowing other nodes to call these services.
        bus.local_services[SET_PARAM] = self.set_param
        bus.local_services[GET_PARAM] = self.get_param
    
    def set_param(self, args):
        if not isinstance(args, dict) or not isinstance(args.get("name"), str):
            return {}, False, "name must be a string"
        name = args["name"]
        version = self.parameters.get(name, (None, 0))[1] + 1
        self.parameters[name] = (args.get("value"), version)
        return {"version": version}, True, ""

    def get_param(self, args):
        if not isinstance(args, dict) or not isinstance(args.get("name"), str):
            return {"value": None, "version": 0}, False, "name must be a string"
        name = args["name"]
        value, version = self.parameters.get(name, (None, 0))
        return {"value": value, "version": version}, version > 0, "" if version else "parameter not set"


class RobotStatePublisher:
    def __init__(self, bus):
        self.bus = bus
        self.robot = None
        self.seen_version = self.loaded_version = 0
        self.positions = {}
        self.stamp = ZERO_STAMP
        bus.subscribe_local("/joint_states", self.joint_states)

    # Store joint positions + timestaps received from the /joint_states topic, which is published by the joint_state_publisher node in choreography.py.
    # E.g. {"name": ["shoulder", "elbow"], "position": [0.5, -0.3]}  -->  self.positions = {"shoulder": 0.5, "elbow": -0.3} 

    def joint_states(self, message):
        if not isinstance(message, dict):
            return
        self.positions = dict(zip(message.get("name", []), message.get("position", [])))
        self.stamp = message.get("header", {}).get("stamp", ZERO_STAMP)

    def update_description(self):

        # Read URDF robot description from the parameter server, which is set by the load_robot function in client.py. 
        values, found, _ = self.bus.call_local(GET_PARAM, {"name": "robot_description"})
        version = values["version"]

        if not found or version == self.seen_version:
            return
        error = ""
        try:
            # Parse the URDF robot description into a Robot object, which contains the robot's links and joints.
            # parse_description() defined in robot.py.
            robot = parse_description(values["value"])
            
        except (ValueError, ET.ParseError) as exception:
            error = str(exception)
        else:
            # if no exception, publish robot description status to parameter server, which is used by the viewer to display the robot model.
            self.robot = robot
            self.loaded_version = version
            self.positions = {}
            self.stamp = ZERO_STAMP
        self.seen_version = version
        self.bus.call_local(SET_PARAM, {
            "name": DESCRIPTION_STATUS, 
            "value": {
                "version": version, "accepted": not bool(error), "error": error,
                "loaded_version": self.loaded_version,
                "root_link": self.robot.root if self.robot else ""
            }
        })

    def tick(self):
        self.update_description()
        if self.robot is None:
            return
        entries = []
        for joint in self.robot.joints:

            # Combine the joint's origin transform with the motion transform based on the joint's current position.
            local = compose(joint.origin, motion(joint.kind, joint.axis,
                                                self.positions.get(joint.name, 0.0)))
            
            # Each result formatted into a transform message and published to the /tf topic, which is used by the RobotWorldStatePublisher node to compute the robot's global pose.
            entries.append({"header": {"stamp": self.stamp, "frame_id": joint.parent},
                            "child_frame_id": joint.child, "transform": wire_transform(local)})
        self.bus.publish("/tf", {"transforms": entries})


class RobotWorldStatePublisher:
    def __init__(self, bus, state_publisher):
        self.bus = bus
        self.state_publisher = state_publisher
        self.edges = None
        self.global_pose = IDENTITY
        bus.subscribe_local("/tf", self.receive_tf)
        bus.subscribe_local("/global_pose", self.receive_pose)

    def receive_tf(self, message):
        if isinstance(message, dict) and isinstance(message.get("transforms"), list):
            self.edges = message["transforms"]

    def receive_pose(self, message):
        if isinstance(message, dict):
            self.global_pose = (tuple(message["position"][k] for k in "xyz"),
                                tuple(message["orientation"][k] for k in "xyzw"))

    def tick(self):
        if self.edges is None:
            return
        adjacency, children = {}, set()
        for edge in self.edges:
            parent, child = edge["header"]["frame_id"], edge["child_frame_id"]
            adjacency.setdefault(parent, []).append((child, read_transform(edge["transform"])))
            children.add(child)
        roots = set(adjacency) - children
        stamp = self.edges[0]["header"]["stamp"] if self.edges else self.state_publisher.stamp
        if not self.edges:
            # The spec leaves jointless robots unspecified on /xform_world;
            # use the accepted model solely to name that otherwise absent root.
            robot = self.state_publisher.robot
            if robot is None:
                return
            roots = {robot.root}
        if len(roots) != 1:
            return
        stack, visited, entries = [(roots.pop(), self.global_pose)], set(), []
        while stack:
            link, transform = stack.pop()
            if link in visited:
                return
            visited.add(link)
            entries.append({"header": {"stamp": stamp, "frame_id": "global_frame"},
                            "child_frame_id": link, "matrix": matrix(transform)})
            for child, local in adjacency.get(link, ()):
                stack.append((child, compose(transform, local)))
        if self.edges and visited != set(adjacency) | children:
            return
        self.bus.publish("/xform_world", {"transforms": entries})
