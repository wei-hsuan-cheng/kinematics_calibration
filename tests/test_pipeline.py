"""The scripted calibration (docs/pipeline.md) without a robot and without ROS: pytest tests/ in the calibration venv."""
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import yaml
import yourdfpy

from calibrate_fk import calibration as C
from calibrate_fk import session as S
from calibrate_fk import simulation
from calibrate_fk.chain import Chain, ChainError, write_calibrated
from calibrate_fk.live_checks import LiveChecks, still
from calibrate_fk.report import make_report

REPO = Path(__file__).resolve().parents[1]
PANDA = REPO / "urdf" / "panda.urdf"


def robot(folder, **sections):
    folder.mkdir(parents=True, exist_ok=True)
    cfg = {"robot": {"urdf": str(PANDA), "flange": "panda_hand_tcp"}, "sphere": {"xyz": [0, 0, 0.04]}}
    for k, v in sections.items():
        cfg.setdefault(k, {}).update(v)
    (folder / "robot.yaml").write_text(yaml.safe_dump(cfg))
    return folder / "robot.yaml"


@pytest.fixture(autouse=True)
def pointer(tmp_path, monkeypatch):
    monkeypatch.setattr(S, "POINTER", tmp_path / ".session.json")


@pytest.fixture(scope="module")
def calibrated(tmp_path_factory):
    """A simulated session of two tool positions, calibrated."""
    folder = tmp_path_factory.mktemp("arm")
    rb = S.Robot(robot(folder))
    session = S.new_session(rb)
    for p in ("front", "left"):
        (session / "recordings" / p).mkdir()
        for f, q in zip(S.SOCKETS, simulation.record(session, p, 20)):
            np.savetxt(session / "recordings" / p / f, q, delimiter=",", header=",".join(rb.chain().names), comments="#")
    return rb, session, C.calibrate(session, rb, session / "result", log=lambda *_: None)


# ----------------------------------------------------------------------------- model

def test_forward_kinematics_matches_yourdfpy():
    chain, model = Chain.from_urdf(PANDA), yourdfpy.URDF.load(str(PANDA), load_meshes=False)
    rng = np.random.default_rng(0)
    for _ in range(5):
        q = rng.uniform(chain.lower, chain.upper)
        model.update_cfg({**dict.fromkeys(model.actuated_joint_names, 0.0), **dict(zip(chain.names, q))})
        assert np.allclose(chain.sphere(q)[0], model.get_transform("ball_link", chain.base)[:3, 3], atol=1e-9)


def test_only_the_arm_is_cut_out_and_the_sphere_is_added(tmp_path):
    """Second arm, fingers and ros2_control joints are ignored; only base -> flange is kept."""
    (tmp_path / "two.urdf").write_text("""<robot name="r"><link name="world"/><link name="b"/><link name="l1"/><link name="l2"/>
      <link name="tool"/><link name="other"/>
      <joint name="mount" type="fixed"><origin xyz="1 2 3"/><parent link="world"/><child link="b"/></joint>
      <joint name="a1" type="revolute"><origin xyz="0 0 0.1"/><axis xyz="0 0 1"/><parent link="b"/><child link="l1"/><limit lower="-1" upper="1"/></joint>
      <joint name="a2" type="continuous"><origin xyz="0.3 0 0"/><axis xyz="0 1 0"/><parent link="l1"/><child link="l2"/></joint>
      <joint name="end" type="fixed"><parent link="l2"/><child link="tool"/></joint>
      <joint name="c1" type="revolute"><parent link="world"/><child link="other"/><limit lower="-1" upper="1"/></joint>
      <ros2_control><joint name="a1"/></ros2_control></robot>""")
    c = Chain.from_urdf(tmp_path / "two.urdf", "tool", [0, 0, 0.05])
    assert c.names == ["a1", "a2"] and c.base == "b" and [j.name for j in c.joints] == ["a1", "a2", "end", "ball_joint"]
    assert np.allclose(c.sphere([0, 0]), [[0.3, 0, 0.15]])
    again = Chain.from_urdf(c.write(tmp_path / "arm.urdf"))
    assert np.allclose(again.sphere([0.3, -0.4]), c.sphere([0.3, -0.4]))
    with pytest.raises(ChainError, match="no link 'nope'"):
        Chain.from_urdf(tmp_path / "two.urdf", "nope", [0, 0, 0])
    with pytest.raises(ChainError, match="sphere.xyz"):
        Chain.from_urdf(tmp_path / "two.urdf", "tool")


def test_calibrated_urdf_changes_only_the_origins(tmp_path):
    write_calibrated(PANDA, tmp_path / "c.urdf", {"panda_joint3": np.arange(6) / 10})
    a, b = (ET.parse(f).getroot() for f in (PANDA, tmp_path / "c.urdf"))
    changed = [x.get("name") for x, y in zip(a, b) if ET.tostring(x) != ET.tostring(y)]
    assert len(a) == len(b) and changed == ["panda_joint3"]
    assert PANDA.read_text().count("<!--") == (tmp_path / "c.urdf").read_text().count("<!--")


# ----------------------------------------------------------------------------- config and session

def test_config_mistakes_are_named(tmp_path):
    for bad, message in (({"robot": {"flnage": "x"}}, "robot.flnage"), ({"tool": {"socket_distance": 50}}, "metres"),
                         ({"sphere": {"xyz": [0, 0, 40]}}, "metres"), ({"robot": {"urdf": "no.urdf"}}, "not found")):
        with pytest.raises(S.SessionError, match=message):
            S.Robot(robot(tmp_path / "a", **bad))


def test_session_numbering_and_pointer(tmp_path):
    rb = S.Robot(robot(tmp_path / "arm"))
    a, b = S.new_session(rb), S.new_session(rb)
    assert b.name == a.name + "_2"
    with pytest.raises(S.SessionError, match="new_session.sh"):
        S.find_session(rb)
    S.remember(rb, a)
    assert S.find_session(S.find_robot()) == a and S.find_session(rb, b.name) == b


def test_columns_are_matched_by_name(tmp_path):
    chain = Chain.from_urdf(PANDA)
    q = np.arange(14.0).reshape(2, 7)
    np.savetxt(tmp_path / "r.csv", np.c_[np.ones(2), q[:, ::-1]], delimiter=",", header=",".join(["finger"] + chain.names[::-1]), comments="#")
    assert np.allclose(S.read_csv(tmp_path / "r.csv", chain), q)
    np.savetxt(tmp_path / "r.csv", q[:, :6], delimiter=",", header=",".join(chain.names[:6]), comments="#")
    with pytest.raises(S.SessionError, match="panda_joint7"):
        S.read_csv(tmp_path / "r.csv", chain)
    np.savetxt(tmp_path / "r.csv", q, delimiter=",")                 # an old recording without header: no row is lost
    assert len(S.read_csv(tmp_path / "r.csv", chain)) == 2


def test_split_is_disjoint_and_repeatable():
    a, b = C.split_points(25, 0.2, 5, np.random.default_rng(3))
    assert len(b) == 5 and sorted([*a, *b]) == list(range(25))
    assert np.array_equal(b, C.split_points(25, 0.2, 5, np.random.default_rng(3))[1])
    assert len(C.split_points(9, 0.2, 5, np.random.default_rng(3))[1]) == 0


# ----------------------------------------------------------------------------- checks while recording

def test_live_checks(calibrated):
    rb, session, _ = calibrated
    chain = rb.chain()
    d = S.read_position(session / "recordings" / "front", chain)
    c = LiveChecks(chain, rb.distance)
    assert c.new_point(d[0][0], 0, [[], []]) == []
    assert c.new_point(d[0][6], 0, [d[0][:5], d[1][:5]]) == [] and c.new_point(d[1][6], 1, [d[0][:5], []]) == []
    for point, socket, data, text in (
            (d[1][6], 0, [d[0][:5], d[1][:5]], "looks like it is in socket 1"),
            (d[1][6], 0, [d[0][:5], []], "in socket 1 (press s)"),
            (d[0][4] + 0.01, 0, [d[0][:5], []], "almost the same pose as point 5"),
            (d[0][6], 1, [d[0][:5], []], "looks like it is in socket 0"),
            (chain.upper + 1, 0, [[], []], "outside the URDF's limits")):
        assert any(text in w for w in c.new_point(point, socket, data)), text
    assert "20/20 | socket 1: 20/20" in c.progress(d) and "enough" in c.progress(d)
    assert still([d[0][0]] * 5) and not still([d[0][0], d[0][0] + 0.01])


# ----------------------------------------------------------------------------- calibration

def test_simulated_arm_is_recovered(calibrated):
    _, session, r = calibrated
    s = r["simulation"]
    assert s["nominal_mm"] > 1.5 and s["calibrated_mm"] < 0.35
    assert r["calibrated"]["mean"]["held_out"] < 0.3 and r["unseen_mean"] < 1.0
    assert not r["suspicious"]
    assert max(r["determination"]["panda_joint1"]) < 0.1            # the base mount cannot be seen
    assert json.loads((session / "result" / "result.json").read_text())["calibrated_joints"][-1] == "ball_joint"


def test_result_files_agree(calibrated):
    """calibrated.urdf = nominal URDF + kinematic_params.yaml = the fitted origins; no sphere added to the robot."""
    rb, session, r = calibrated
    full = Chain.from_urdf(session / "result" / "calibrated.urdf", "panda_hand_tcp", r["origins"]["ball_joint"][:3])
    arm, nominal = Chain.from_urdf(session / "result" / "arm.urdf"), rb.chain()
    delta = yaml.safe_load((session / "result" / "kinematic_params.yaml").read_text())["joints"]
    moved = {j: nominal.origins[j] + np.r_[d["dxyz_m"], d["drpy_rad"]] for j, d in delta.items()}
    Q = np.random.default_rng(0).uniform(nominal.lower, nominal.upper, (20, 7))
    assert np.allclose(full.sphere(Q), arm.sphere(Q), atol=1e-8) and np.allclose(nominal.sphere(Q, moved), arm.sphere(Q), atol=1e-8)


def test_a_bad_point_is_reported(calibrated, tmp_path):
    rb, session, r = calibrated
    chain = Chain.from_urdf(session / "model" / "arm.urdf")
    train, _, rows = C.load_data(session, rb, chain)
    train["front"][1][2] += 0.03
    s = C.suspicious(C.score(chain, train, {j: np.array(v) for j, v in r["origins"].items()}, rb.distance), rows)
    assert s and s[0]["position"] == "front" and s[0]["socket"] == 1 and s[0]["point"] == rows["front"][1]["train"][2] + 1


# ----------------------------------------------------------------------------- report

def test_report(calibrated, tmp_path):
    _, session, _ = calibrated
    out = session / "report"
    files = make_report(session, session / "result", out)
    md = (out / "REPORT.md").read_text()
    for link in re.findall(r"\]\(([^)]+)\)", md):
        assert (out / link).exists(), link
    assert "nan" not in md and "None" not in md
    if len(files) == 2:
        from pptx import Presentation
        prs = Presentation(out / "SLIDES.pptx")
        assert len(prs.slides) == 17
        for s in prs.slides:
            for x in s.shapes:
                assert x.left >= 0 and x.top >= 0 and x.left + x.width <= prs.slide_width and x.top + x.height <= prs.slide_height, x.name
