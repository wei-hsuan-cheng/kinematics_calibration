"""Fit, checks and scores of one session: model/arm.urdf + recordings/ -> result/ (no ROS).

    result/calibrated.urdf          the robot's own URDF with the calibrated joint origins
    result/kinematic_params.yaml    the change of every joint origin (calibrated - nominal)
    result/arm.urdf                 the calibrated arm alone, with the sphere
    result/result.json              every number of the report

The fit is ParameterOptimizer (the MUKCa objective: spread per socket, socket distance, regularizer). Each recording
is split at random into training points and a few held-out points. A held-out point is scored against the socket
centre of the training points, so it is a real prediction: nothing of it was used.
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import sys
from datetime import date
from pathlib import Path

import numpy as np

from calibrate_fk import session as S
from calibrate_fk.chain import Chain, write_calibrated

PARAMS = ("x", "y", "z", "roll", "pitch", "yaw")
MIN_POINTS = 4                 # per socket: below this a position cannot be used
OUTLIER = 4.0                  # x the robust spread (and at least 1 mm): points listed as suspicious


# ----------------------------------------------------------------------------- data

def split_points(n: int, fraction: float, most: int, rng) -> tuple[np.ndarray, np.ndarray]:
    """(training, held-out) row numbers of n points; no held-out points from fewer than 10."""
    k = min(int(most), int(round(fraction * n))) if n >= 10 else 0
    held = np.sort(rng.choice(n, k, replace=False)) if k else np.array([], int)
    return np.setdiff1d(np.arange(n), held), held


def load_data(session: Path, robot: S.Robot, chain: Chain):
    """{position: [socket 0, socket 1]} for training and held out, and the row numbers of both."""
    c = robot.cfg["calibrate"]
    train, held, rows = {}, {}, {}
    for folder in S.positions(session / "recordings"):
        name, data = folder.name, S.read_position(folder, chain)
        if min(len(d) for d in data) < MIN_POINTS:
            raise S.SessionError(f"{S.rel(folder)}: {len(data[0])} + {len(data[1])} points; at least {MIN_POINTS} per "
                                 "socket are needed (record more, or remove the folder)")
        extra = session / "validation" / name
        if extra.is_dir():
            train[name], held[name] = list(data), list(S.read_position(extra, chain))
            rows[name] = None
            continue
        seed = [int(c["seed"]), sum(map(ord, name))]
        rng = np.random.default_rng(seed)
        parts = [split_points(len(d), float(c["validation_fraction"]), c["validation_points"], rng) for d in data]
        train[name] = [d[a] for d, (a, _) in zip(data, parts)]
        if all(len(b) for _, b in parts):
            held[name] = [d[b] for d, (_, b) in zip(data, parts)]
        else:
            train[name] = list(data)
            parts = [(np.arange(len(d)), np.array([], int)) for d in data]
        rows[name] = [{"train": a.tolist(), "held_out": b.tolist()} for a, b in parts]
    if not train:
        raise S.SessionError(f"no recordings in {S.rel(session / 'recordings')}: run record.sh first")
    return train, held, rows


# ----------------------------------------------------------------------------- fit

def fit(chain: Chain, model: Path, joints: list[str], data: dict, distance: float, regularizer: float, tmp: Path):
    """Calibrated origins {joint: x y z r p y}, and those of every iteration."""
    from calibrate_fk.parameter_optimizer import ParameterOptimizer

    class Optimizer(ParameterOptimizer):
        def save_intermediate_solution(self, solution, parameter_list, i):
            steps.append({j: [solution[6 * k + m] for m in range(6)] for k, j in enumerate(joints)})

    steps: list[dict] = []
    tmp.mkdir(parents=True, exist_ok=True)
    with contextlib.redirect_stdout(io.StringIO()):
        o = Optimizer(str(tmp))
        o.set_offset_distance(distance)
        o.set_regulizer_weight(regularizer)
        o.load_model(str(model))
        o.data = {k: [np.asarray(v) for v in d] for k, d in data.items()}
        o.create_symbolic_fk(chain.base, "ball_link")
        o.select_parameters(selected_parameters=joints)
        o.optimize(saving_steps=True)
    origins = {j: np.array([o.best_params[j][p] for p in PARAMS], float) for j in joints}
    if not all(np.isfinite(v).all() for v in origins.values()):
        raise S.SessionError("the fit did not converge: check the recordings and sphere.xyz")
    return origins, [{j: np.array(v, float) for j, v in s.items()} for s in steps]


# ----------------------------------------------------------------------------- scores

def score(chain, data, origins, distance, centres=None) -> dict:
    """Per position, in mm. centres: socket centres of other points (held-out data); default: the points' own mean."""
    out = {}
    for name, sockets in data.items():
        x = [chain.sphere(q, origins) * 1e3 for q in sockets]
        c = [v.mean(axis=0) for v in x] if centres is None else [np.array(v) for v in centres[name]["centres"]]
        r = [np.linalg.norm(v - m, axis=1) for v, m in zip(x, c)]
        every = np.concatenate(r)
        d = float(np.linalg.norm(c[0] - c[1]))
        out[name] = {"n": [len(v) for v in r], "mae": float(every.mean()), "sigma": float(np.sqrt((every ** 2).mean())),
                     "max": float(every.max()), "distance": d, "epsilon": d - distance * 1e3,
                     "centres": [m.tolist() for m in c], "errors": [v.tolist() for v in r]}
    return out


def mean(scores: dict, key="mae"):
    """Mean over the tool positions (each counts the same, as in the fit)."""
    return float(np.mean([abs(s[key]) for s in scores.values()])) if scores else None


def suspicious(scores: dict, rows: dict) -> list[dict]:
    """Training points far outside the spread of their own socket, after calibration."""
    out = []
    every = np.concatenate([e for s in scores.values() for e in s["errors"]])
    limit = max(1.0, OUTLIER * float(np.median(every)))
    for name, s in scores.items():
        for k, errors in enumerate(s["errors"]):
            for i, e in enumerate(errors):
                if e > limit:
                    row = rows[name][k]["train"][i] if rows.get(name) else i
                    out.append({"position": name, "socket": k, "point": int(row) + 1, "error_mm": e})
    return sorted(out, key=lambda p: -p["error_mm"])


def determination(chain, joints, data, origins, distance, regularizer) -> dict:
    """How much of each origin value the data sets: 1 = the data alone, 0 = it stays at the nominal value.

    Diagonal of the resolution matrix (H + L)^-1 H at the solution, H: curvature of the data terms of the objective,
    L: of the regularizer (none on the sphere, as in the fit). The sphere's rpy moves nothing and is left out.
    """
    names = [(j, i) for j in joints for i in range(3 if j == "ball_joint" else 6)]
    step = 1e-6

    def jac(Q):
        J = np.empty((len(Q), 3, len(names)))
        for c, (j, i) in enumerate(names):
            hi, lo = np.array(origins[j], float), np.array(origins[j], float)
            hi[i] += step
            lo[i] -= step
            J[:, :, c] = (chain.sphere(Q, {**origins, j: hi}) - chain.sphere(Q, {**origins, j: lo})) / (2 * step)
        return J

    H = np.zeros((len(names),) * 2)
    for sockets in data.values():
        J = [jac(q) for q in sockets]
        x = [chain.sphere(q, origins).mean(axis=0) for q in sockets]
        total = sum(len(q) for q in sockets)
        for k in J:
            c = (k - k.mean(axis=0)).reshape(-1, len(names))
            H += c.T @ c / total
        u = (x[0] - x[1]) / np.linalg.norm(x[0] - x[1])
        g = u @ (J[0].mean(axis=0) - J[1].mean(axis=0))
        H += np.outer(g, g)
    L = np.diag([0.0 if j == "ball_joint" else len(data) * regularizer for j, _ in names])
    R = np.diag(np.linalg.pinv(H + L, rcond=1e-12) @ H)
    out = {j: [None] * 6 for j in joints}
    for (j, i), r in zip(names, R):
        out[j][i] = float(np.clip(r, 0, 1))
    return out


# ----------------------------------------------------------------------------- everything

def calibrate(session: Path, robot: S.Robot, out: Path, log=print) -> dict:
    sys.path.insert(0, str(S.REPO / "scripts"))
    from compute_delta_params import write_delta_params

    model = session / "model" / "arm.urdf"
    chain = Chain.from_urdf(model)
    joints, c = robot.calibrated_joints(robot.chain()), robot.cfg["calibrate"]
    reg = float(c["regularizer"])
    train, held, rows = load_data(session, robot, chain)
    log(f"== {len(train)} tool position(s), {sum(len(q) for s in train.values() for q in s)} training points, "
        f"{sum(len(q) for s in held.values() for q in s)} held out")
    log("== fit")
    origins, steps = fit(chain, model, joints, train, robot.distance, reg, out / "tmp")

    nominal = {"train": score(chain, train, None, robot.distance)}
    final = {"train": score(chain, train, origins, robot.distance)}
    nominal["held_out"] = score(chain, held, None, robot.distance, nominal["train"])
    final["held_out"] = score(chain, held, origins, robot.distance, final["train"])
    curve = []
    for s in steps:
        t = score(chain, train, s, robot.distance)
        curve.append({"train": mean(t), "epsilon": mean(t, "epsilon"),
                      "held_out": mean(score(chain, held, s, robot.distance, t))})

    unseen = {}
    if len(train) > 1:
        for name in train:
            log(f"== fit without {name}, then predict it")
            o, _ = fit(chain, model, joints, {k: v for k, v in train.items() if k != name}, robot.distance, reg, out / "tmp")
            unseen[name] = score(chain, {name: train[name]}, o, robot.distance)[name]

    chain.write(out / "arm.urdf", origins)
    # the sphere belongs to the calibration, not to the robot: only the robot's joints go into its URDF
    write_calibrated(robot.urdf, out / "calibrated.urdf", {j: v for j, v in origins.items() if j != "ball_joint"})
    _, deltas = write_delta_params(str(out), str(model), joints)
    for f in (out / "tmp").iterdir():
        f.unlink()
    (out / "tmp").rmdir()

    for d in (nominal, final):
        d["mean"] = {"train": mean(d["train"]), "held_out": mean(d["held_out"]), "epsilon": mean(d["train"], "epsilon")}
    result = {
        "date": date.today().isoformat(), "session": session.name, "robot": robot.title, "urdf": S.rel(robot.urdf),
        "base": chain.base, "flange": chain.flange, "joints": chain.names, "calibrated_joints": joints,
        "socket_distance_mm": robot.distance * 1e3, "regularizer": reg, "iterations": len(steps) - 1,
        "split": rows, "nominal": nominal, "calibrated": final, "curve": curve,
        "unseen_position": unseen, "unseen_mean": mean(unseen), "suspicious": suspicious(final["train"], rows),
        "determination": determination(chain, joints, train, origins, robot.distance, reg),
        "origins": {j: v.tolist() for j, v in origins.items()},
        "deltas": {j: {k: d[k] for k in ("type", "dxyz_mm", "dpos_norm_mm", "rot_deg", "drot_norm_deg")} for j, d in deltas.items()},
        "warnings": [],
    }
    truth = session / "simulation" / "true_arm.urdf"
    if truth.is_file():
        from calibrate_fk.simulation import compare
        result["simulation"] = compare(chain, origins, Chain.from_urdf(truth), train)
    result["warnings"] = warnings(result, robot)
    (out / "result.json").write_text(json.dumps(result, indent=1) + "\n")
    return result


def warnings(r: dict, robot: S.Robot) -> list[str]:
    n, c, out = r["nominal"], r["calibrated"], []
    few = [f"{k} ({a} + {b})" for k, (a, b) in ((k, s["n"]) for k, s in c["train"].items()) if min(a, b) < 15]
    if few:
        out.append(f"Few training points (socket 0 + 1): {', '.join(few)}. About 20 per socket are recommended.")
    if len(c["train"]) == 1:
        out.append("Only one tool position: nothing shows how the calibration does elsewhere. Record at least one more.")
    if not c["held_out"]:
        out.append("No held-out points (fewer than 10 per socket): the errors are those of the fit itself.")
    elif c["mean"]["held_out"] > 1.5 * c["mean"]["train"] + 0.05:
        out.append(f"Held-out error {c['mean']['held_out']:.2f} mm against {c['mean']['train']:.2f} mm in training: overfitting, "
                   "record more and more varied poses.")
    if c["mean"]["train"] >= n["mean"]["train"]:
        out.append("The calibrated model is not better than the nominal one: do not use it.")
    worse = [k for k, s in r["unseen_position"].items() if s["mae"] > n["train"][k]["mae"]]
    if worse:
        out.append(f"Worse than the nominal model at positions left out of the fit: {', '.join(worse)}. Use it only near "
                   "the recorded positions.")
    if r["iterations"] >= 30:
        out.append("The fit stopped at its iteration limit (30).")
    big = [f"{j} {d['dpos_norm_mm']:.0f} mm / {d['drot_norm_deg']:.1f}°" for j, d in r["deltas"].items()
           if j != "ball_joint" and (d["dpos_norm_mm"] > 10 or d["drot_norm_deg"] > 3)]
    if big:
        out.append(f"Very large changes: {', '.join(big)}. Check the URDF, the joint order and the recordings.")
    if r["suspicious"]:
        s = r["suspicious"][0]
        out.append(f"{len(r['suspicious'])} point(s) far from the rest of their socket, the worst {s['error_mm']:.1f} mm "
                   f"({s['position']}, socket {s['socket']}, point {s['point']}): sphere not seated? Remove the row from "
                   "the CSV and calibrate again with --tag.")
    return out


def summary(r: dict) -> str:
    n, c = r["nominal"]["mean"], r["calibrated"]["mean"]
    rows = [("", "nominal", "calibrated"), ("training points", n["train"], c["train"])]
    if c["held_out"] is not None:
        rows.append(("held-out points", n["held_out"], c["held_out"]))
    if r["unseen_mean"] is not None:
        rows.append(("positions left out of the fit", n["train"], r["unseen_mean"]))
    rows.append(("socket distance error", n["epsilon"], c["epsilon"]))
    lines = ["mean position error [mm]"]
    for a, b, d in rows:
        lines.append(f"  {a:<30} {b if isinstance(b, str) else f'{b:.2f}':>9} {d if isinstance(d, str) else f'{d:.2f}':>11}")
    if "simulation" in r:
        s = r["simulation"]
        lines.append(f"  {'against the simulated truth':<30} {s['nominal_mm']:>9.2f} {s['calibrated_mm']:>11.2f}")
    return "\n".join(lines + [f"warning: {w}" for w in r["warnings"]])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", required=True)
    ap.add_argument("--session", required=True)
    ap.add_argument("--out", required=True, help="new result folder")
    a = ap.parse_args(argv)
    out = Path(a.out)
    try:
        if out.exists():
            raise S.SessionError(f"{out} exists")
        r = calibrate(Path(a.session).resolve(), S.find_robot(a.robot), out)
    except S.SessionError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    print(summary(r))
    return 0


if __name__ == "__main__":
    sys.exit(main())
