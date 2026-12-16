"""Recordings of a simulated arm whose errors are known: tests the whole pipeline without a robot (numpy only).

The simulated arm is the nominal one with random errors on every joint origin and on the sphere (<session>/simulation/
true_arm.urdf). A recording puts its sphere into the two sockets from many postures, with encoder noise, as a person
would: the tool stays within a cone around one direction and the joints stay inside their limits.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from calibrate_fk.chain import Chain

ERROR_M, ERROR_RAD = 1.0e-3, np.radians(0.25)      # standard deviation of the joint origins' errors
SPHERE_M = 3.0e-3                                  # ... of the sphere mount
NOISE_RAD = np.radians(0.01)                       # encoder noise
SEATING_M = 5.0e-5                                 # how exactly the sphere sits in the socket
CONE = np.radians(50.0)


def true_arm(session: Path) -> Chain:
    path = Path(session) / "simulation" / "true_arm.urdf"
    nominal = Chain.from_urdf(Path(session) / "model" / "arm.urdf")
    if not path.exists():
        rng = np.random.default_rng(1)
        origins = {}
        for j in nominal.joints:
            if j.moving:
                origins[j.name] = j.origin + np.r_[rng.normal(0, ERROR_M, 3), rng.normal(0, ERROR_RAD, 3)]
            elif j is nominal.joints[-1]:
                origins[j.name] = j.origin + np.r_[rng.normal(0, SPHERE_M, 3), 0, 0, 0]
        path.parent.mkdir(exist_ok=True)
        nominal.write(path, origins)
    return Chain.from_urdf(path)


def reach(chain: Chain, q, target, rounds=60):
    """Joint angles near q with the sphere at target (damped least squares), or None."""
    q = q.copy()
    for _ in range(rounds):
        x = chain.sphere(q)[0]
        e = target - x
        if np.linalg.norm(e) < 1e-9:
            break
        J = (chain.sphere(q + 1e-6 * np.eye(chain.n)) - x).T / 1e-6
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-8 * np.eye(3), e)
        q = q + dq * min(1.0, 0.3 / (np.abs(dq).max() + 1e-12))
    ok = np.linalg.norm(target - chain.sphere(q)[0]) < 1e-7 and (q > chain.lower).all() and (q < chain.upper).all()
    return q if ok else None


def tool_axis(chain: Chain, q) -> np.ndarray:
    """Direction from the flange to the sphere."""
    _, p = chain.frames(q)
    v = p[-1][0] - p[-2][0]
    return v / (np.linalg.norm(v) or 1.0)


def record(session: Path, position: str, points: int, distance=0.05):
    """[socket 0, socket 1]: `points` joint configurations each, at a tool position that depends on its name."""
    chain = true_arm(session)
    seed = [sum(ord(c) * 31 ** i for i, c in enumerate(position)) % 2 ** 32]
    rng = np.random.default_rng(seed)
    low, high = np.maximum(chain.lower, -np.pi) + 0.1, np.minimum(chain.upper, np.pi) - 0.1
    mid, half = (low + high) / 2, (high - low) / 2
    for _ in range(200):                                    # tool positions until both sockets are easy to reach
        start = mid + 0.5 * half * rng.uniform(-1, 1, chain.n)
        axis, centre = tool_axis(chain, start), chain.sphere(start)[0]
        across = np.cross(axis, rng.normal(size=3))
        across *= distance / 2 / np.linalg.norm(across)
        out = []
        for target in (centre - across, centre + across):
            found = []
            for _ in range(30 * points):
                q = reach(chain, start + half * rng.normal(0, 0.35, chain.n), target + rng.normal(0, SEATING_M, 3))
                if q is not None and tool_axis(chain, q) @ axis > np.cos(CONE):
                    found.append(q + rng.normal(0, NOISE_RAD, chain.n))
                if len(found) == points:
                    break
            if len(found) < points:
                break
            out.append(np.array(found))
        if len(out) == 2:
            return out
    raise RuntimeError("no reachable simulated tool position found: check the URDF's joint limits")


def compare(nominal: Chain, origins, truth: Chain, data) -> dict:
    """Sphere position error against the true arm [mm], at new poses around the recorded ones, up to where the base is
    mounted (the recordings cannot show that: the tool's place on the table is unknown)."""
    rng = np.random.default_rng(2)
    Q = np.vstack([q for s in data.values() for q in s])
    Q = Q[rng.integers(len(Q), size=1000)] + rng.normal(0, 0.2, (1000, nominal.n))
    Q = np.clip(Q, nominal.lower, nominal.upper)
    X = truth.sphere(Q)

    def error(Y):
        a, b = Y - Y.mean(axis=0), X - X.mean(axis=0)
        U, _, Vt = np.linalg.svd(a.T @ b)
        R = Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
        return float(np.linalg.norm(a @ R.T - b, axis=1).mean() * 1e3)

    return {"nominal_mm": error(nominal.sphere(Q)), "calibrated_mm": error(nominal.sphere(Q, origins)), "poses": len(Q)}
