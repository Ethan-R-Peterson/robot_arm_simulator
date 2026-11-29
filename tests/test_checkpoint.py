"""Black-box checkpoint checks plus focused URDF validation cases."""
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import time
import unittest
import xml.etree.ElementTree as ET

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))
from robot import parse_description
from transforms import compose, from_rpy, matrix

TEST_PORT = 9095


def reference_origin(xyz, rpy):
    # Independent matrix formulation of Rz(yaw) Ry(pitch) Rx(roll).
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr, xyz[0]],
            [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr, xyz[1]],
            [-sp, cp*sr, cp*cr, xyz[2]], [0, 0, 0, 1]]


class TransformTests(unittest.TestCase):
    def test_rpy_and_composition_against_matrix_formula(self):
        first = ((1.2, -.4, 2.1), (.7, -1.1, 2.2))
        second = ((-.8, 2.3, .5), (-.6, .9, -1.3))
        a, b = reference_origin(*first), reference_origin(*second)
        expected = [[sum(a[r][k]*b[k][c] for k in range(4))
                     for c in range(4)] for r in range(4)]
        actual = matrix(compose(from_rpy(*first), from_rpy(*second)))
        for c in range(4):
            for r in range(4):
                self.assertAlmostEqual(actual[4*c+r], expected[r][c], places=12)

ARM = '''<robot name="arm">
  <link name="tip"/><link name="base"/><link name="middle"/>
  <joint name="hinge" type="revolute">
    <parent link="base"/><child link="middle"/>
    <origin xyz="1 2 3" rpy="0 0 1.5707963267948966"/>
    <axis xyz="0 0 2"/><limit lower="-3" upper="3"/>
  </joint>
  <joint name="slide" type="prismatic">
    <parent link="middle"/><child link="tip"/>
    <origin xyz="2 0 0"/><axis xyz="2 0 0"/><limit/>
  </joint>
</robot>'''


class ValidationTests(unittest.TestCase):
    def test_real_xml_and_defaults(self):
        text = ''' \n<?xml version="1.0" encoding="UTF-8"?>
        <?tool ignored?><robot xmlns="urn:robot" xmlns:xacro="urn:xacro">
          <!-- <joint name="not_real"> -->
          <joint name="mount" type="fixed"><parent link="A&amp;B"/>
            <child link="C"/><origin xyz=" +1&#9;.25&#10;-2E+0 "/>
            <axis xyz="0 0 0"/><limit lower="not_a_number"/></joint>
          <link name="A&amp;B"><visual><geometry>
            <mesh filename="package://robot/mesh"/></geometry></visual></link>
          <link name="&#x43;"/>
          <gazebo><![CDATA[<not XML>]]><joint/></gazebo>
          <transmission><joint name="hollow"/></transmission>
        </robot>'''
        robot = parse_description(text)
        self.assertEqual(robot.root, "A&B")
        self.assertEqual(robot.joints[0].origin[0], (1, .25, -2))
        self.assertEqual(parse_description('<robot><link name="solo"/></robot>').joints, ())
        self.assertEqual(parse_description(ARM).root, "base")

    def test_required_rejections(self):
        invalid = [None, 123, {}, "", " ", "<robot>", "<other/>", "<robot/>",
                   '<robot><link/></robot>', '<robot><link name="a"/><link name="b"/></robot>']
        for old, new in [
            ('name="hinge"', ''), ('type="revolute"', ''),
            ('type="revolute"', 'type="floating"'),
            ('<parent link="base"/>', ''), ('<child link="middle"/>', '<child/>'),
            ('link="base"', 'link="missing"'),
            ('<limit lower="-3" upper="3"/>', ''),
            ('lower="-3"', 'lower="two"'), ('upper="3"', 'upper="1_000"'),
            ('xyz="0 0 2"', 'xyz="0,0,1"'), ('xyz="0 0 2"', 'xyz="1 2"'),
            ('xyz="1 2 3"', 'xyz=""'), ('rpy="0 0 1.5707963267948966"', 'rpy="x 0 0"'),
        ]:
            invalid.append(ARM.replace(old, new))
        for shape in ['<box/>', '<box size="1 2"/>', '<sphere/>',
                      '<sphere radius="two"/>', '<cylinder radius="1"/>',
                      '<mesh/>', '<mesh filename="x" scale="1 2"/>', '<capsule/>', '']:
            invalid.append('<robot><link name="base"><visual><geometry>' + shape
                           + '</geometry></visual></link></robot>')
        invalid.append('<robot><link name="base"><visual/></link></robot>')
        for text in invalid:
            with self.subTest(text=text):
                with self.assertRaises((ValueError, ET.ParseError)):
                    parse_description(text)

    def test_deep_tree_and_disconnected_cycle(self):
        depth = 1200
        links = ''.join('<link name="l%d"/>' % i for i in range(depth))
        joints = ''.join('<joint name="j%d" type="fixed"><parent link="l%d"/>'
                         '<child link="l%d"/></joint>' % (i, i-1, i) for i in range(1, depth))
        self.assertEqual(len(parse_description('<robot>'+links+joints+'</robot>').joints), depth-1)
        with self.assertRaises(ValueError):
            parse_description('''<robot><link name="root"/><link name="a"/><link name="b"/>
                <joint name="one" type="fixed"><parent link="a"/><child link="b"/></joint>
                <joint name="two" type="fixed"><parent link="b"/><child link="a"/></joint></robot>''')


class WireClient:
    def __init__(self):
        self.connection = socket.create_connection(("127.0.0.1", TEST_PORT), timeout=4)
        self.stream = self.connection.makefile("rb")
        self.counter = 0

    def close(self):
        self.stream.close()
        self.connection.close()

    def send(self, message):
        self.connection.sendall((json.dumps(message)+"\n").encode())

    def until(self, predicate):
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            line = self.stream.readline()
            if not line:
                raise AssertionError("gateway disconnected")
            response = json.loads(line)
            if predicate(response):
                return response
        raise AssertionError("expected response not received")

    def call(self, service, args):
        self.counter += 1
        identifier = {"request": self.counter}  # IDs are opaque JSON values.
        self.send({"op": "call_service", "service": service, "id": identifier, "args": args})
        return self.until(lambda m: m.get("op") == "service_response" and m.get("id") == identifier)

    def subscribe(self, topic):
        self.send({"op": "subscribe", "topic": topic, "type": "test", "id": topic})
        self.until(lambda m: m.get("op") == "status" and m.get("id") == topic)

    def topic(self, topic, predicate=lambda m: True):
        return self.until(lambda m: m.get("op") == "publish" and m.get("topic") == topic
                          and predicate(m["msg"]))["msg"]

    def load(self, text, accepted=True):
        response = self.call("/param_server/set_param", {"name": "robot_description", "value": text})
        assert response["result"]
        version = response["values"]["version"]
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            status = self.call("/param_server/get_param", {"name": "/robot_state_publisher/description_status"})
            value = status["values"]["value"]
            if status["result"] and value["version"] >= version:
                assert value["accepted"] is accepted, value
                return value
            time.sleep(.02)
        raise AssertionError("description pickup took longer than 2 seconds")


class RuntimeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        global TEST_PORT
        # Select an unused port so checks never disturb a user's runtime.
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            TEST_PORT = probe.getsockname()[1]
        cls.process = subprocess.Popen([sys.executable, "src/main.py", "--port", str(TEST_PORT)], cwd=PROJECT,
                                       stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            try:
                client = WireClient()
                client.close()
                return
            except OSError:
                if cls.process.poll() is not None:
                    raise RuntimeError(cls.process.communicate())
                time.sleep(.02)
        cls.process.terminate()
        raise RuntimeError("runtime failed to start")

    @classmethod
    def tearDownClass(cls):
        cls.process.terminate()
        stdout, stderr = cls.process.communicate(timeout=5)
        if stderr:
            raise AssertionError(stderr.decode())

    def setUp(self):
        self.client = WireClient()

    def tearDown(self):
        self.client.close()

    def test_parameter_versions_and_rejections(self):
        c = self.client
        for args in [{}, {"name": None}, {"name": 3}, []]:
            for service in ["set_param", "get_param"]:
                response = c.call("/param_server/" + service, args)
                self.assertFalse(response["result"])
                self.assertTrue(response["status"])
        missing = c.call("/param_server/get_param", {"name": "never_set"})
        self.assertEqual(missing["values"], {"value": None, "version": 0})
        self.assertFalse(missing["result"])
        value = {"list": [None, True, "é", {"x": 42}]}
        for version in (1, 2):
            response = c.call("/param_server/set_param", {"name": "test_value", "value": value})
            self.assertEqual(response["values"]["version"], version)
        self.assertEqual(c.call("/param_server/get_param", {"name": "test_value"})["values"],
                         {"value": value, "version": 2})
        self.assertEqual(c.call("/param_server/set_param", {"name": "other"})["values"]["version"], 1)
        self.assertIsNone(c.call("/param_server/get_param", {"name": "other"})["values"]["value"])

    def test_fk_rejection_reload_motion_and_late_subscriber(self):
        c = self.client
        status = c.load(ARM)
        self.assertEqual(status["root_link"], "base")
        self.assertEqual(status["loaded_version"], status["version"])
        c.subscribe("/tf")
        c.subscribe("/xform_world")
        tf = c.topic("/tf")
        self.assertEqual(len(tf["transforms"]), 2)
        hinge = next(e for e in tf["transforms"] if e["child_frame_id"] == "middle")
        self.assertAlmostEqual(hinge["transform"]["rotation"]["z"], math.sqrt(.5))
        world = c.topic("/xform_world")
        entries = {e["child_frame_id"]: e for e in world["transforms"]}
        self.assertEqual(set(entries), {"base", "middle", "tip"})
        for actual, expected in zip(entries["tip"]["matrix"][12:15], [1, 4, 3]):
            self.assertAlmostEqual(actual, expected)
        for index in [3, 7, 11]:
            self.assertEqual(entries["tip"]["matrix"][index], 0)
        self.assertEqual(entries["tip"]["matrix"][15], 1)
        rejected = c.load(ARM.replace('<limit/>', ''), accepted=False)
        self.assertEqual(rejected["loaded_version"], status["version"])
        self.assertTrue(rejected["error"])
        self.assertEqual(len(c.topic("/tf")["transforms"]), 2)
        stamp = {"sec": 17, "nanosec": 42}
        c.send({"op": "publish", "topic": "/joint_states", "msg": {
            "header": {"stamp": stamp}, "name": ["slide", "unknown"], "position": [.7, 100]}})
        tf = c.topic("/tf", lambda m: m["transforms"][0]["header"]["stamp"] == stamp)
        slide = next(e for e in tf["transforms"] if e["child_frame_id"] == "tip")
        self.assertAlmostEqual(slide["transform"]["translation"]["x"], 3.4)
        c.send({"op": "publish", "topic": "/global_pose", "msg": {
            "position": {"x": 10, "y": 0, "z": 0},
            "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}})
        world = c.topic("/xform_world", lambda m: any(
            e["child_frame_id"] == "tip" and abs(e["matrix"][12]-11) < 1e-8
            and abs(e["matrix"][13]-5.4) < 1e-8 for e in m["transforms"]))
        self.assertTrue(all(e["header"]["stamp"] == stamp for e in world["transforms"]))
        c.send({"op": "publish", "topic": "/global_pose", "msg": {
            "position": {"x": 0, "y": 0, "z": 0},
            "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}})
        c.load('<robot><link name="new_root"/><link name="new_child"/>'
               '<joint name="fixed" type="fixed"><parent link="new_root"/>'
               '<child link="new_child"/></joint></robot>')
        world = c.topic("/xform_world", lambda m: {e["child_frame_id"] for e in m["transforms"]}
                        == {"new_root", "new_child"})
        self.assertEqual(len(world["transforms"]), 2)

    def test_large_description_and_jointless_robot(self):
        c = self.client
        text = '<robot><link name="single"/><gazebo>' + 'x'*990000 + '</gazebo></robot>'
        self.assertLess(len(json.dumps({"op": "call_service", "service": "/param_server/set_param",
                                       "id": 1, "args": {"name": "robot_description", "value": text}})), 1048576)
        c.load(text)
        self.assertEqual(c.call("/param_server/get_param", {"name": "robot_description"})["values"]["value"], text)
        c.subscribe("/tf")
        self.assertEqual(c.topic("/tf"), {"transforms": []})
        c.subscribe("/xform_world")
        self.assertEqual(c.topic("/xform_world")["transforms"][0]["child_frame_id"], "single")

    def test_rotated_global_pose_and_joint_state_replacement(self):
        c = self.client
        c.load(ARM)
        c.subscribe("/tf")
        c.subscribe("/xform_world")
        stamp = {"sec": 30, "nanosec": 4}
        c.send({"op": "publish", "topic": "/joint_states", "msg": {
            "header": {"stamp": stamp}, "name": ["hinge", "slide"], "position": [.4, .5]}})
        c.topic("/tf", lambda m: m["transforms"][0]["header"]["stamp"] == stamp)
        replacement_stamp = {"sec": 31, "nanosec": 5}
        c.send({"op": "publish", "topic": "/joint_states", "msg": {
            "header": {"stamp": replacement_stamp}, "name": ["slide"], "position": [0]}})
        c.topic("/tf", lambda m: m["transforms"][0]["header"]["stamp"] == replacement_stamp)
        c.send({"op": "publish", "topic": "/global_pose", "msg": {
            "position": {"x": 10, "y": 20, "z": 30},
            "orientation": {"x": 0, "y": 0, "z": math.sqrt(.5), "w": math.sqrt(.5)}}})
        world = c.topic("/xform_world", lambda m: any(
            e["child_frame_id"] == "tip" and abs(e["matrix"][12]-6) < 1e-8
            and abs(e["matrix"][13]-21) < 1e-8 for e in m["transforms"]))
        tip = next(e for e in world["transforms"] if e["child_frame_id"] == "tip")
        self.assertAlmostEqual(tip["matrix"][14], 33)
        self.assertAlmostEqual(tip["matrix"][0], -1)
        self.assertAlmostEqual(tip["matrix"][5], -1)
        c.send({"op": "publish", "topic": "/global_pose", "msg": {
            "position": {"x": 0, "y": 0, "z": 0},
            "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}})

    def test_malformed_request_does_not_break_gateway(self):
        c = self.client
        for raw in [b'{broken\n', b'[]\n', b'{"op":"unknown","id":"bad"}\n']:
            c.connection.sendall(raw)
            c.until(lambda m: m.get("op") == "status" and m.get("level") == "error")
        self.assertTrue(c.call("/param_server/set_param", {"name": "after_error", "value": 1})["result"])

    def test_generic_service_routing_and_disconnect(self):
        provider = WireClient()
        try:
            provider.send({"op": "advertise_service", "service": "/echo", "type": "test", "id": "ad"})
            provider.until(lambda m: m.get("id") == "ad")
            c = self.client
            c.send({"op": "call_service", "service": "/echo", "id": [1, 2], "args": "payload"})
            forwarded = provider.until(lambda m: m.get("op") == "call_service")
            provider.send({"op": "service_response", "service": "/echo", "id": forwarded["id"],
                           "values": {"echo": forwarded["args"]}, "result": True, "status": ""})
            response = c.until(lambda m: m.get("op") == "service_response")
            self.assertEqual(response["id"], [1, 2])
            self.assertEqual(response["values"], {"echo": "payload"})
            c.send({"op": "call_service", "service": "/echo", "id": "disconnect", "args": {}})
            provider.until(lambda m: m.get("op") == "call_service")
            provider.close()
            response = c.until(lambda m: m.get("id") == "disconnect")
            self.assertFalse(response["result"])
        finally:
            provider.close()


if __name__ == "__main__":
    unittest.main()
