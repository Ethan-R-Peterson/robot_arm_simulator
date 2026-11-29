"""Recommended joint servo and table-driven choreography nodes."""
import copy
import json
import math
from pathlib import Path
import re
import time
import xml.etree.ElementTree as ET

from nodes import GET_PARAM
from robot import parse_description


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def named_positions(names, positions):
    if (not isinstance(names, list) or not isinstance(positions, list)
            or len(names) != len(positions) or any(not isinstance(n, str) for n in names)
            or any(not finite(p) for p in positions) or len(set(names)) != len(names)):
        raise ValueError("joint_names and positions must be matching lists of unique names and finite numbers")
    return dict(zip(names, positions))


class JointStatePublisher:
    def __init__(self, bus):
        self.bus = bus
        self.robot = None
        self.version = 0
        self.positions = {}
        self.setpoints = {}
        bus.subscribe_local("/joint_trajectory", self.trajectory)
        bus.local_services["/joint_state_publisher/reset"] = self.reset

    @staticmethod
    def clamp(joint, value):
        if joint.kind == "continuous":
            return value
        return min(joint.upper, max(joint.lower, value))

    def trajectory(self, message):
        try:
            points = message["points"]
            target = named_positions(message["joint_names"], points[-1]["positions"])
        except (KeyError, IndexError, TypeError, ValueError):
            return
        # Retain targets even for a robot that hasn't been loaded yet.
        self.setpoints.update(target)

    def update_description(self):
        values, found, _ = self.bus.call_local(GET_PARAM, {"name": "robot_description"})
        if not found or values["version"] == self.version:
            return
        self.version = values["version"]
        try:
            robot = parse_description(values["value"])
        except (ValueError, ET.ParseError):
            return
        self.robot = robot
        self.positions = {j.name: self.clamp(j, self.positions.get(j.name, 0.0))
                          for j in robot.joints if j.kind != "fixed"}

    def reset(self, args):
        self.update_description()
        if self.robot is None:
            return {}, False, "no robot loaded"
        for joint in self.robot.joints:
            if joint.kind != "fixed":
                value = 0.0 if joint.kind == "continuous" else (joint.lower+joint.upper)/2
                self.positions[joint.name] = self.setpoints[joint.name] = value
        self.publish()
        return {"positions": dict(self.positions)}, True, ""

    def publish(self):
        now = time.time_ns()
        self.bus.publish("/joint_states", {
            "header": {"stamp": {"sec": now//1000000000, "nanosec": now%1000000000}, "frame_id": ""},
            "name": list(self.positions), "position": list(self.positions.values()),
            "velocity": [], "effort": []})

    def tick(self, dt):
        self.update_description()
        if self.robot is None:
            return
        for joint in self.robot.joints:
            if joint.kind == "fixed":
                continue
            current = self.positions[joint.name]
            target = self.clamp(joint, self.setpoints.get(joint.name, current))
            # Exponential proportional servo, capped by URDF velocity. This
            # stays stable for variable dt and produces visible smooth motion.
            step = (target-current) * (1-math.exp(-6*dt))
            max_step = joint.velocity * dt
            self.positions[joint.name] = self.clamp(joint, current+max(-max_step, min(max_step, step)))
        self.publish()


def validate_logic(document):
    if not isinstance(document, dict) or not isinstance(document.get("states"), list) or not document["states"]:
        raise ValueError("logic needs a nonempty states list")
    states = {}
    for state in document["states"]:
        if not isinstance(state, dict) or not isinstance(state.get("name"), str) or not state["name"]:
            raise ValueError("each state needs a name")
        if state["name"] in states:
            raise ValueError("duplicate state name")
        target = state.get("target", {})
        if not isinstance(target, dict):
            raise ValueError("target must be an object")
        named_positions(target.get("joint_names"), target.get("positions"))
        epsilon = state.get("epsilon", .02)
        if not finite(epsilon) or epsilon < 0:
            raise ValueError("epsilon must be a nonnegative number")
        hold = state.get("hold_seconds", 0)
        if not finite(hold) or hold < 0:
            raise ValueError("hold_seconds must be a nonnegative number")
        transitions = state.get("transitions", [])
        if not isinstance(transitions, list):
            raise ValueError("transitions must be a list")
        transition_names = set()
        for transition in transitions:
            if (not isinstance(transition, dict) or not isinstance(transition.get("name"), str)
                    or not transition["name"] or not isinstance(transition.get("next_state"), str)):
                raise ValueError("transition needs name and next_state")
            if transition["name"] in transition_names:
                raise ValueError("duplicate transition name")
            transition_names.add(transition["name"])
        if "on_arrival" in state and state["on_arrival"] not in transition_names:
            raise ValueError("on_arrival must name a transition in its state")
        states[state["name"]] = state
    if document.get("initial_state") not in states:
        raise ValueError("initial_state must name a state")
    for state in states.values():
        if any(t["next_state"] not in states for t in state.get("transitions", [])):
            raise ValueError("transition references missing state")
    return states


class FiniteStateMachine:
    def __init__(self, bus, directory):
        self.bus = bus
        self.directory = Path(directory)
        self.logic = {"initial_state": None, "states": []}
        self.states = {}
        self.current = self.last_transition = None
        self.running = False
        self.entered = time.monotonic()
        self.arrived = None
        self.joint_positions = {}
        self.feedback_serial = self.entry_serial = 0
        bus.subscribe_local("/joint_states", self.feedback)
        for name in ("update_logic", "get_logic", "set_running", "fire_transition",
                     "save_to_file", "load_from_file", "list_saved"):
            handler = getattr(self, name)
            bus.local_services["/fsm/"+name] = self.guard(handler)

    @staticmethod
    def guard(handler):
        def call(args):
            try:
                if not isinstance(args, dict):
                    raise ValueError("request must be an object")
                return handler(args)
            except (ValueError, TypeError, KeyError, OSError) as error:
                return {}, False, str(error)
        return call

    def feedback(self, message):
        try:
            self.joint_positions = named_positions(message["name"], message["position"])
        except (TypeError, KeyError, ValueError):
            return
        self.feedback_serial += 1

    def enter(self, name, transition=None):
        self.current = name
        self.last_transition = transition
        self.entered = time.monotonic()
        self.arrived = None
        self.entry_serial = self.feedback_serial
        target = self.states[name]["target"]
        self.bus.publish("/joint_trajectory", {"joint_names": target["joint_names"],
            "points": [{"positions": target["positions"], "velocities": [], "accelerations": [],
                        "time_from_start": {"sec": 0, "nanosec": 0}}]})

    def update_logic(self, args):
        states = validate_logic(args)
        # Swap only after the entire new table has passed validation.
        self.logic = copy.deepcopy({"initial_state": args["initial_state"], "states": args["states"]})
        self.states = {s["name"]: s for s in self.logic["states"]}
        self.running = True
        self.enter(self.logic["initial_state"])
        return {"current_state": self.current}, True, ""

    def get_logic(self, args):
        return copy.deepcopy(self.logic), True, ""

    def set_running(self, args):
        if not isinstance(args, dict):
            raise ValueError("request must be an object")
        if "data" in args:
            if not isinstance(args["data"], bool):
                raise ValueError("data must be boolean")
            if args["data"] and not self.states:
                raise ValueError("load a choreography first")
            if args["data"] and not self.running:
                self.enter(self.current, self.last_transition)
            self.running = args["data"]
        return {"running": self.running}, True, ""

    def fire_transition(self, args):
        if not self.running:
            raise ValueError("FSM is stopped")
        name = args.get("transition")
        for transition in self.states[self.current].get("transitions", []):
            if transition["name"] == name:
                self.enter(transition["next_state"], name)
                return {"current_state": self.current}, True, ""
        raise ValueError("transition is not available in the current state")

    def path(self, args):
        identifier = args.get("identifier")
        if not isinstance(identifier, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", identifier):
            raise ValueError("identifier must use 1–64 letters, digits, underscores, or hyphens")
        return self.directory / (identifier+".json")

    def save_to_file(self, args):
        path = self.path(args)
        document = {"initial_state": args.get("initial_state"), "states": args.get("states", [])}
        self.directory.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(".json.tmp")
        temporary.write_text(json.dumps(document, indent=2, allow_nan=False)+"\n", encoding="utf-8")
        temporary.replace(path)
        return {"path": str(path)}, True, ""

    def load_from_file(self, args):
        document = json.loads(self.path(args).read_text(encoding="utf-8"))
        return {"initial_state": document["initial_state"], "states": document["states"]}, True, ""

    def list_saved(self, args):
        identifiers = sorted(p.stem for p in self.directory.glob("*.json")
                             if re.fullmatch(r"[A-Za-z0-9_-]{1,64}", p.stem))
        return {"identifiers": identifiers}, True, ""

    def tick(self):
        if self.running and self.current and self.feedback_serial > self.entry_serial:
            state = self.states[self.current]
            target = dict(zip(state["target"]["joint_names"], state["target"]["positions"]))
            within = all(n in self.joint_positions and abs(self.joint_positions[n]-p) <= state.get("epsilon", .02)
                         for n, p in target.items())
            if within:
                if self.arrived is None:
                    self.arrived = time.monotonic()
                if "on_arrival" in state and time.monotonic()-self.arrived >= state.get("hold_seconds", 0):
                    self.fire_transition({"transition": state["on_arrival"]})
            else:
                self.arrived = None
        self.bus.publish("/fsm/status", {"current_state": self.current,
            "time_in_state": time.monotonic()-self.entered, "last_transition": self.last_transition,
            "running": self.running})
