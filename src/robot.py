"""Validate a complete URDF before constructing an immutable kinematic tree."""
from dataclasses import dataclass
import math
import re
import xml.etree.ElementTree as ET

from transforms import from_rpy

DECIMAL = re.compile(r"[+-]?([0-9]+(\.[0-9]*)?|\.[0-9]+)([eE][+-]?[0-9]+)?")


def number(text):
    if not DECIMAL.fullmatch(text):
        raise ValueError("invalid numeric literal: " + text)
    value = float(text)
    if not math.isfinite(value):
        raise ValueError("non-finite number")
    return value


def vector(element, key, default=None):
    text = element.get(key) if element is not None else None
    if text is None:
        if default is None:
            raise ValueError("missing " + key)
        return default
    values = text.split()
    if len(values) != 3:
        raise ValueError(key + " must contain exactly three numbers")
    return tuple(number(v) for v in values)


def origin(element):
    return from_rpy(vector(element, "xyz", (0., 0., 0.)),
                    vector(element, "rpy", (0., 0., 0.)))


def required(element, key):
    if element is None or element.get(key) is None:
        raise ValueError("missing " + key + " attribute")
    return element.get(key)


def validate_visual(link):
    visual = link.find("visual")
    if visual is None:
        return
    origin(visual.find("origin"))
    geometry = visual.find("geometry")
    if geometry is None or not len(geometry):
        raise ValueError("visual requires geometry")
    shape = geometry[0]
    if shape.tag == "box":
        vector(shape, "size")
    elif shape.tag == "cylinder":
        number(required(shape, "radius"))
        number(required(shape, "length"))
    elif shape.tag == "sphere":
        number(required(shape, "radius"))
    elif shape.tag == "mesh":
        required(shape, "filename")
        vector(shape, "scale", (1., 1., 1.))
    else:
        raise ValueError("unsupported visual geometry: " + shape.tag)


@dataclass(frozen=True)
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    origin: tuple
    axis: tuple
    lower: float = -math.inf
    upper: float = math.inf
    velocity: float = 1.0


@dataclass(frozen=True)
class Robot:
    links: tuple
    joints: tuple
    root: str
    visuals: dict = None
    extensions: dict = None


def optional_number(element, attribute, default):
    """Display/servo metadata must not add restrictions to valid URDF input."""
    try:
        return number(element.get(attribute))
    except (AttributeError, TypeError, ValueError):
        return default


def visual_data(link, materials):
    visual = link.find("visual")
    if visual is None:
        return None
    shape = visual.find("geometry")[0]
    data = {"kind": shape.tag, "origin": origin(visual.find("origin")),
            "color": [0.35, 0.65, 0.85, 1.0]}
    if shape.tag == "box":
        data["size"] = vector(shape, "size")
    elif shape.tag in ("cylinder", "sphere"):
        data["radius"] = number(shape.get("radius"))
        if shape.tag == "cylinder":
            data["length"] = number(shape.get("length"))
    else:
        data.update(filename=shape.get("filename"), scale=vector(shape, "scale", (1., 1., 1.)))
    material = visual.find("material")
    if material is not None:
        color = material.find("color")
        if color is None:
            material = materials.get(material.get("name"))
            color = material.find("color") if material is not None else None
        try:
            rgba = [number(token) for token in color.get("rgba").split()]
            if len(rgba) == 4:
                data["color"] = rgba
        except (AttributeError, TypeError, ValueError):
            pass
    return data


def xml_data(element):
    """Retain collision/inertial extensions without validating their content."""
    result = {"tag": element.tag, "attributes": dict(element.attrib),
              "text": element.text or "", "children": []}
    stack = [(element, result)]
    while stack:
        current, data = stack.pop()
        for child in current:
            entry = {"tag": child.tag, "attributes": dict(child.attrib),
                     "text": child.text or "", "children": []}
            data["children"].append(entry)
            stack.append((child, entry))
    return result


def parse_description(text):
    if not isinstance(text, str) or not text.strip():
        raise ValueError("robot_description must be nonempty XML text")
    # The contract allows whitespace before an XML declaration. ElementTree
    # requires the declaration to be first, so remove only leading whitespace.
    root = ET.fromstring(text.lstrip())
    # A default namespace is allowed on a flat URDF; do not interpret elements
    # from other namespaces (for example unexpanded xacro) as robot elements.
    namespace = root.tag.split("}")[0] + "}" if root.tag.startswith("{") else ""
    if namespace:
        for element in root.iter():
            if element.tag.startswith(namespace):
                element.tag = element.tag[len(namespace):]
    if root.tag != "robot":
        raise ValueError("root element must be robot")
    links, visuals, extensions = [], {}, {}
    materials = {e.get("name"): e for e in root.findall("material")}
    for link in root.findall("link"):
        name = required(link, "name")
        if name in links:
            raise ValueError("duplicate link name")
        validate_visual(link)
        visuals[name] = visual_data(link, materials)
        extensions[name] = {"collision": [xml_data(e) for e in link.findall("collision")],
                            "inertial": [xml_data(e) for e in link.findall("inertial")]}
        links.append(name)
    if not links:
        raise ValueError("robot needs at least one link")
    link_names = set(links)
    children, names, joints = set(), set(), []
    for element in root.findall("joint"):
        name = required(element, "name")
        kind = required(element, "type")
        if kind not in ("fixed", "continuous", "revolute", "prismatic"):
            raise ValueError("unsupported joint type: " + kind)
        parent = required(element.find("parent"), "link")
        child = required(element.find("child"), "link")
        if parent not in link_names or child not in link_names:
            raise ValueError("joint references an unknown link")
        if name in names or child in children or parent == child:
            raise ValueError("duplicate joint, multiple parents, or self-cycle")
        transform = origin(element.find("origin"))
        axis = vector(element.find("axis"), "xyz", (1., 0., 0.))
        if kind != "fixed" and math.hypot(*axis) == 0:
            raise ValueError("movable joint axis is zero")
        lower, upper = -math.inf, math.inf
        limit = element.find("limit")
        if kind in ("revolute", "prismatic"):
            limit = element.find("limit")
            if limit is None:
                raise ValueError("joint requires limit")
            lower = number(limit.get("lower", "0"))
            upper = number(limit.get("upper", "0"))
        names.add(name)
        children.add(child)
        velocity = optional_number(limit, "velocity", .15 if kind == "prismatic" else 1.2)
        if velocity <= 0:
            velocity = .15 if kind == "prismatic" else 1.2
        joints.append(Joint(name, kind, parent, child, transform, axis, lower, upper, velocity))
    roots = link_names - children
    if len(roots) != 1:
        raise ValueError("robot must have exactly one root")
    root_name = roots.pop()
    adjacency = {name: [] for name in links}
    for joint in joints:
        adjacency[joint.parent].append(joint)
    # Iterative traversal handles deep robots without recursion limits and
    # ensures disconnected cycles cannot leave traversal hanging.
    visited, stack, ordered = set(), [root_name], []
    while stack:
        name = stack.pop()
        if name in visited:
            raise ValueError("kinematic cycle")
        visited.add(name)
        for joint in adjacency[name]:
            ordered.append(joint)
            stack.append(joint.child)
    if visited != link_names:
        raise ValueError("disconnected links or kinematic cycle")
    return Robot(tuple(links), tuple(ordered), root_name, visuals, extensions)
