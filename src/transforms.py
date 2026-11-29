"""Rigid transforms, implemented directly without a kinematics library.

Internally use (translation, quaternion), with quaternion order x, y, z, w.
"""
import math

IDENTITY = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def unit(q):
    norm = math.hypot(*q)
    return tuple(v / norm for v in q)


def multiply(a, b):
    x, y, z, w = a
    X, Y, Z, W = b
    return unit((w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
                 w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z))


def rotation(q):
    x, y, z, w = q
    return ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
            (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
            (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))


def compose(a, b):
    t, q = a
    u, p = b
    r = rotation(q)
    return (tuple(t[i] + sum(r[i][j]*u[j] for j in range(3))
                  for i in range(3)), multiply(q, p))


def from_rpy(xyz, rpy):
    r, p, y = (v/2 for v in rpy)
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return (xyz, unit((sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                       cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)))


def motion(kind, axis, position):
    if kind == "fixed" or position == 0:
        return IDENTITY
    if kind == "prismatic":
        return (tuple(position*v for v in axis), IDENTITY[1])
    normalized = tuple(v / math.hypot(*axis) for v in axis)
    scale = math.sin(position/2)
    return ((0.0, 0.0, 0.0), tuple(v*scale for v in normalized) + (math.cos(position/2),))


def matrix(transform):
    t, q = transform
    r = rotation(q)
    return [r[row][col] if row < 3 else 0.0
            for col in range(3) for row in range(4)] + list(t) + [1.0]


def wire_transform(transform):
    t, q = transform
    return {"translation": dict(zip("xyz", t)), "rotation": dict(zip("xyzw", q))}


def read_transform(value):
    return (tuple(value["translation"][k] for k in "xyz"),
            tuple(value["rotation"][k] for k in "xyzw"))
