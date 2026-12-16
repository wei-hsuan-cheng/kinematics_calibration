"""Robot configs and sessions of the scripted calibration (scripts/*.sh). Only numpy and yaml: also runs in ROS's Python.

A robot folder holds robot.yaml and, usually, the URDF it names (config/robot_template.yaml lists every key).
One calibration is one session folder, <robot folder>/runs/cal_<YYYYMMDD>[_N]:

    model/arm.urdf                       the arm cut out of the URDF, with the sphere (nominal)
    recordings/<position>/hole_{0,1}.csv record.sh: joint angles [rad] with the sphere in socket 0 / 1
    validation/<position>/hole_{0,1}.csv optional: points never used in the fit (else a part of each recording)
    result[_TAG]/  report[_TAG]/         calibrate.sh

new_session.sh makes its session the current one (<repo>/.session.json, not in git; relative paths, so it is the
same session on the host and in a container).

    session.py [--robot DIR] [--session NAME] env     shell exports of the session
    session.py [--robot DIR] new [--import DIR]       start a session (and copy recordings into it)
"""

from __future__ import annotations

import argparse
import copy
import datetime
import json
import os
import re
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml

from calibrate_fk.chain import Chain, ChainError

REPO = Path(__file__).resolve().parents[1]
POINTER = REPO / ".session.json"
SOCKETS = ("hole_0.csv", "hole_1.csv")
DEFAULTS = {
    "robot": {"urdf": None, "flange": None, "base": None, "title": None},
    "sphere": {"xyz": None},
    "tool": {"socket_distance": 0.05},
    "record": {"topic": "/joint_states", "points_per_socket": 20},
    "calibrate": {"extra_joints": [], "regularizer": 1e-4, "validation_fraction": 0.2, "validation_points": 5, "seed": 0},
}


class SessionError(RuntimeError):
    pass


def expand(p) -> Path:
    return Path(os.path.expandvars(os.path.expanduser(str(p))))


def rel(p: Path) -> str:
    """Relative to the repository where possible."""
    p = Path(p).resolve()
    return str(p.relative_to(REPO)) if p.is_relative_to(REPO) else str(p)


# ----------------------------------------------------------------------------- robot

class Robot:
    def __init__(self, path: Path):
        self.path = Path(path).resolve()
        self.folder = self.path.parent
        raw = yaml.safe_load(self.path.read_text()) or {}
        self.cfg = copy.deepcopy(DEFAULTS)
        for section, values in raw.items():
            if section not in DEFAULTS:
                raise SessionError(f"{path}: unknown section {section!r}; known: {', '.join(DEFAULTS)}")
            for key, value in (values or {}).items():
                if key not in DEFAULTS[section]:
                    raise SessionError(f"{path}: unknown key {section}.{key}; known: {', '.join(DEFAULTS[section])}")
                self.cfg[section][key] = value
        if not self.cfg["robot"]["urdf"]:
            raise SessionError(f"{path}: robot.urdf is required")
        urdf = expand(self.cfg["robot"]["urdf"])
        self.urdf = urdf if urdf.is_absolute() else self.folder / urdf
        if not self.urdf.is_file():
            raise SessionError(f"{path}: robot.urdf {self.urdf} not found")
        self.title = self.cfg["robot"]["title"] or self.folder.name.replace("_", " ")
        self.distance = float(self.cfg["tool"]["socket_distance"])
        if not 0.01 < self.distance < 1.0:
            raise SessionError(f"{path}: tool.socket_distance is in metres, got {self.distance}")
        xyz = self.cfg["sphere"]["xyz"]
        if xyz is not None and (len(xyz) != 3 or max(abs(float(v)) for v in xyz) > 1.0):
            raise SessionError(f"{path}: sphere.xyz is three numbers in metres, got {xyz}")

    def chain(self) -> Chain:
        r = self.cfg["robot"]
        try:
            c = Chain.from_urdf(self.urdf, r["flange"], self.cfg["sphere"]["xyz"], r["base"])
        except ChainError as e:
            raise SessionError(str(e)) from None
        missing = [j for j in self.cfg["calibrate"]["extra_joints"] if j not in c.origins]
        if missing:
            raise SessionError(f"{self.path}: calibrate.extra_joints not between base and flange: {missing}")
        return c

    def calibrated_joints(self, chain: Chain) -> list[str]:
        """Joints whose origin is optimized, base to flange: the moving ones, extra_joints and the sphere."""
        extra = self.cfg["calibrate"]["extra_joints"]
        return [j.name for j in chain.joints if j.moving or j.name in extra or j is chain.joints[-1]]


def robots() -> list[Path]:
    return sorted(p for p in (REPO / "robots").glob("**/robot.yaml") if "runs" not in p.relative_to(REPO).parts)


def pointer() -> dict:
    try:
        return json.loads(POINTER.read_text())
    except (OSError, ValueError):
        return {}


def find_robot(arg=None) -> Robot:
    """--robot, the current session's robot, or the only robots/**/robot.yaml."""
    current = pointer().get("robot")
    for source in (expand(arg) if arg else None, REPO / current if current else None):
        if source is not None:
            p = source / "robot.yaml" if source.is_dir() else source
            if not p.is_file():
                raise SessionError(f"no robot config {p}")
            return Robot(p)
    found = robots()
    if len(found) == 1:
        return Robot(found[0])
    listed = "\n  ".join(rel(p.parent) for p in found) or "(none)"
    raise SessionError(f"which robot? give --robot <folder>; robot folders:\n  {listed}")


# ----------------------------------------------------------------------------- session

def find_session(robot: Robot, arg=None) -> Path:
    if arg:
        p = expand(arg)
        p = p if p.is_absolute() or p.is_dir() else robot.folder / "runs" / p
        if not p.is_dir():
            raise SessionError(f"no session folder {p}")
        return p.resolve()
    ptr = pointer()
    if ptr.get("session") and (REPO / ptr["robot"]).resolve() == robot.path and (REPO / ptr["session"]).is_dir():
        return (REPO / ptr["session"]).resolve()
    raise SessionError("no current session for this robot: run new_session.sh first (or give --session)")


def remember(robot: Robot, session: Path):
    try:
        POINTER.write_text(json.dumps({"robot": rel(robot.path), "session": rel(session)}, indent=2) + "\n")
    except OSError as e:
        print(f"warning: cannot write {POINTER} ({e.strerror}): give --session {session.name} to the next scripts",
              file=sys.stderr)


def new_session(robot: Robot, recordings=None, today=None) -> Path:
    """A new session folder with the nominal model; recordings: copy an existing data folder into it."""
    chain = robot.chain()
    source = import_source(recordings, chain) if recordings else []
    base = robot.folder / "runs" / f"cal_{(today or datetime.date.today()):%Y%m%d}"
    path, n = base, 1
    while path.exists():
        n += 1
        path = Path(f"{base}_{n}")
    (path / "model").mkdir(parents=True)
    (path / "recordings").mkdir()
    chain.write(path / "model" / "arm.urdf")
    for src, dst in source:
        (path / dst).mkdir(parents=True)
        for f in SOCKETS:
            shutil.copyfile(src / f, path / dst / f)
    return path


def import_source(folder, chain: Chain) -> list[tuple[Path, str]]:
    """(source, destination) of <folder>/<position>, or <folder>/{train,val}/<position>."""
    folder = expand(folder)
    split = {"train": "recordings", "val": "validation"}
    roots = {folder / k: v for k, v in split.items() if (folder / k).is_dir()} or {folder: "recordings"}
    out = [(p, f"{dst}/{p.name}") for root, dst in roots.items() for p in positions(root)]
    if not any(dst.startswith("recordings") for _, dst in out):
        raise SessionError(f"no recordings (<position>/{SOCKETS[0]} and {SOCKETS[1]}) in {folder}")
    for p, _ in out:
        read_position(p, chain)
    return out


def positions(root: Path) -> list[Path]:
    """Tool positions with at least one recorded socket."""
    return sorted(p for p in root.iterdir() if p.is_dir() and any((p / f).is_file() for f in SOCKETS)) if root.is_dir() else []


def position_name(name: str) -> str:
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", name):
        raise SessionError(f"position name {name!r}: use letters, digits, _ and - (e.g. front, left_high)")
    return name


def read_csv(path: Path, chain: Chain) -> np.ndarray:
    """(N, n) joint angles in chain order. With a '#joint,joint' header the columns are matched by name."""
    with open(path) as f:
        first = f.readline().strip()
    data = np.loadtxt(path, delimiter=",", comments="#", ndmin=2)
    if not data.size:
        return np.zeros((0, chain.n))
    if first.startswith("#") and len(first) > 1:
        names = [n.strip() for n in first[1:].split(",")]
        missing = [n for n in chain.names if n not in names]
        if missing:
            raise SessionError(f"{path}: joints {missing} of the URDF are not in the recording ({names})")
        if len(names) != data.shape[1]:
            raise SessionError(f"{path}: {len(names)} names for {data.shape[1]} columns")
        data = data[:, [names.index(n) for n in chain.names]]
    elif data.shape[1] != chain.n:
        raise SessionError(f"{path}: {data.shape[1]} columns and no header, the arm has {chain.n} joints")
    if not np.isfinite(data).all():
        raise SessionError(f"{path}: not a number in the data")
    return data


def read_position(folder: Path, chain: Chain) -> tuple[np.ndarray, np.ndarray]:
    for f in SOCKETS:
        if not (folder / f).is_file():
            raise SessionError(f"{folder}: no {f}; both sockets must be recorded at every tool position")
    return tuple(read_csv(folder / f, chain) for f in SOCKETS)


def sh(s) -> str:
    return "'" + str(s).replace("'", "'\\''") + "'"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", help="robot folder or robot.yaml (default: the current session's, or the only one)")
    ap.add_argument("--session", help="session folder, or its name under <robot>/runs (default: the current one)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("env")
    n = sub.add_parser("new")
    n.add_argument("--import", dest="recordings", help="copy these recordings into the session")
    a = ap.parse_args(argv)
    try:
        robot = find_robot(a.robot)
        if a.cmd == "new":
            session = new_session(robot, a.recordings)
            remember(robot, session)
            chain = robot.chain()
            fixed = [j.name for j in chain.joints[:-1] if not j.moving and j.name not in robot.cfg["calibrate"]["extra_joints"]]
            print(f"== robot:    {robot.title}  ({rel(robot.urdf)})")
            print(f"== arm:      {chain.base} -> {chain.flange}, {chain.n} joints: {', '.join(chain.names)}")
            if fixed:
                print(f"             kept as in the URDF: {', '.join(fixed)}")
            print(f"== sphere:   {chain.origins['ball_joint'][:3].tolist()} m from {chain.flange} (rough; it is calibrated)")
            print(f"== tool:     sockets {robot.distance * 1e3:g} mm apart")
            print(f"== session:  {rel(session)}   (now the current session)")
            for kind in ("recordings", "validation"):
                for p in positions(session / kind):
                    a0, a1 = read_position(p, chain)
                    print(f"             {kind}/{p.name}: {len(a0)} + {len(a1)} points")
        else:
            session = find_session(robot, a.session)
            if a.session:
                remember(robot, session)
            for k, v in {"ROBOT": robot.path, "SESSION": session}.items():
                print(f"export {k}={sh(v)}")
    except (SessionError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
