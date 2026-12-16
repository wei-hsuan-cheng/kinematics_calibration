"""The calibrated arm as a chain of joints: URDF in, forward kinematics, URDF out (numpy only, also runs in ROS's Python).

The chain goes from `base` (default: the parent link of the first moving joint) to the flange, plus the sphere
centre: `ball_link`, fixed to the flange by `ball_joint`. Everything else of the robot (a second arm, a head,
the fingers) is ignored, so the URDF may hold more than the calibrated arm.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

BALL_LINK, BALL_JOINT = "ball_link", "ball_joint"
MOVING = ("revolute", "continuous", "prismatic")


class ChainError(RuntimeError):
    pass


def rpy_matrix(rpy) -> np.ndarray:
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_rotations(axis, q) -> np.ndarray:
    """Rotation matrices (N, 3, 3) about a unit axis (Rodrigues)."""
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    q = np.asarray(q)[:, None, None]
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * (K @ K)


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray          # x y z roll pitch yaw
    axis: np.ndarray
    lower: float = -np.pi
    upper: float = np.pi

    @property
    def moving(self) -> bool:
        return self.type in MOVING


def floats(element, key, default):
    return [float(v) for v in (element.get(key, default) if element is not None else default).split()]


def read_joints(urdf) -> dict[str, Joint]:
    """Kinematic joints by child link (direct children of <robot>, not the ros2_control <joint> tags)."""
    out = {}
    for j in ET.parse(urdf).getroot().findall("joint"):
        origin, axis, limit = j.find("origin"), j.find("axis"), j.find("limit")
        a = np.array(floats(axis, "xyz", "1 0 0"))
        kind = j.get("type")
        lower, upper = -np.pi, np.pi
        if limit is not None and kind != "continuous":
            lower, upper = float(limit.get("lower", 0)), float(limit.get("upper", 0))
        child = j.find("child").get("link")
        if j.find("mimic") is not None:
            kind = "mimic"
        out[child] = Joint(j.get("name"), kind, j.find("parent").get("link"), child,
                           np.array(floats(origin, "xyz", "0 0 0") + floats(origin, "rpy", "0 0 0")),
                           a / (np.linalg.norm(a) or 1.0), lower, upper)
    return out


class Chain:
    """joints: base -> flange, then ball_joint. q: one value per moving joint, in chain order."""

    def __init__(self, joints: list[Joint]):
        self.joints = joints
        self.moving = [j for j in joints if j.moving]
        self.names = [j.name for j in self.moving]
        self.n = len(self.moving)
        self.base, self.flange = joints[0].parent, joints[-1].parent
        self.origins = {j.name: j.origin.copy() for j in joints}

    @classmethod
    def from_urdf(cls, urdf, flange=None, sphere=None, base=None) -> "Chain":
        """sphere: ball_link's xyz [m] in the flange frame; None: the URDF's own ball_link."""
        by_child = read_joints(urdf)
        own = by_child.pop(BALL_LINK, None)
        if flange is None:
            if own is None:
                raise ChainError(f"{urdf}: give robot.flange, the link that holds the sphere")
            flange = own.parent
        if sphere is None:
            if own is None or own.parent != flange:
                raise ChainError(f"{urdf}: give sphere.xyz, the sphere centre in the {flange} frame [m]")
            sphere = own.origin[:3]
        links = {j.parent for j in by_child.values()} | set(by_child)
        if flange not in links:
            raise ChainError(f"{urdf}: no link {flange!r} (robot.flange); links: {', '.join(sorted(links))}")
        chain, link = [], flange
        while link in by_child and link != base:
            chain.insert(0, by_child[link])
            link = by_child[link].parent
        if base is not None and link != base:
            raise ChainError(f"{urdf}: {base!r} (robot.base) is not above {flange!r}")
        while base is None and chain and not chain[0].moving and chain[0].type == "fixed":
            chain.pop(0)                                    # default base: where the first moving joint starts
        bad = [f"{j.name} ({j.type})" for j in chain if not j.moving and j.type != "fixed"]
        if bad:
            raise ChainError(f"{urdf}: joints between base and flange that cannot be calibrated: {', '.join(bad)}")
        if not any(j.moving for j in chain):
            raise ChainError(f"{urdf}: no moving joint above {flange!r}")
        ball = Joint(BALL_JOINT, "fixed", flange, BALL_LINK, np.r_[np.array(sphere, float), 0, 0, 0], np.array([1.0, 0, 0]))
        return cls(chain + [ball])

    @property
    def lower(self):
        return np.array([j.lower for j in self.moving])

    @property
    def upper(self):
        return np.array([j.upper for j in self.moving])

    def frames(self, Q, origins=None):
        """(R, p) after every joint for the configurations Q (N, n): lists of (N, 3, 3) and (N, 3), in the base frame."""
        Q = np.atleast_2d(np.asarray(Q, float))
        o = self.origins if origins is None else {**self.origins, **origins}
        R, p = np.broadcast_to(np.eye(3), (len(Q), 3, 3)), np.zeros((len(Q), 3))
        Rs, ps, k = [], [], 0
        for j in self.joints:
            x = o[j.name]
            p = p + R @ np.asarray(x[:3], float)
            R = R @ rpy_matrix(x[3:])
            if j.moving:
                if j.type == "prismatic":
                    p = p + np.einsum("nij,nj->ni", R, Q[:, k, None] * j.axis)
                else:
                    R = R @ axis_rotations(j.axis, Q[:, k])
                k += 1
            Rs.append(R)
            ps.append(p)
        return Rs, ps

    def sphere(self, Q, origins=None) -> np.ndarray:
        """Predicted sphere centre (N, 3) [m] in the base frame."""
        return self.frames(Q, origins)[1][-1]

    def skeleton(self, q, origins=None) -> np.ndarray:
        """Joint positions of one configuration, base to sphere (for plots)."""
        return np.vstack([np.zeros(3)] + [p[0] for p in self.frames(q, origins)[1]])

    def write(self, path, origins=None):
        """The chain alone as a URDF without meshes: the model the optimizer works on."""
        o = self.origins if origins is None else {**self.origins, **origins}
        robot = ET.Element("robot", name="calibrated_arm")
        for link in [self.base] + [j.child for j in self.joints]:
            ET.SubElement(robot, "link", name=link)
        for j in self.joints:
            e = ET.SubElement(robot, "joint", name=j.name, type=j.type)
            x = [repr(float(v)) for v in o[j.name]]
            ET.SubElement(e, "origin", xyz=" ".join(x[:3]), rpy=" ".join(x[3:]))
            ET.SubElement(e, "parent", link=j.parent)
            ET.SubElement(e, "child", link=j.child)
            if j.moving:
                ET.SubElement(e, "axis", xyz=" ".join(repr(float(v)) for v in j.axis))
                ET.SubElement(e, "limit", lower=repr(j.lower), upper=repr(j.upper), effort="0", velocity="0")
        ET.indent(robot)
        ET.ElementTree(robot).write(path, xml_declaration=True, encoding="utf-8")
        return Path(path)


def write_calibrated(urdf, out, origins: dict):
    """The robot's own URDF with the calibrated joint origins; everything else is kept (the sphere is not added)."""
    from lxml import etree              # keeps comments and the text around <robot>
    tree = etree.parse(str(urdf))
    for j in tree.getroot().findall("joint"):
        if j.get("name") in origins:
            x = [f"{v:.12g}" for v in origins[j.get("name")]]
            o = j.find("origin")
            if o is None:
                o = etree.SubElement(j, "origin")
            o.set("xyz", " ".join(x[:3]))
            o.set("rpy", " ".join(x[3:]))
    tree.write(str(out), xml_declaration=True, encoding="utf-8")
