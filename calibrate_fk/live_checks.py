"""Checks of a new point while the robot is still there (numpy only). They warn, they never refuse a point.

The nominal URDF is a few mm off, the sockets are ~50 mm apart: enough to see a point saved under the wrong socket,
a sphere that was not seated, or a tool that moved.
"""

from __future__ import annotations

import numpy as np

SAME_POSE = np.radians(5.0)       # every joint within this of an earlier point: no new information
SMALL_RANGE = np.radians(20.0)    # a joint that moved less than this over the whole position
STILL = np.radians(0.1)           # largest joint motion during the last half second


class LiveChecks:
    def __init__(self, chain, distance=0.05, target=20):
        self.chain, self.distance, self.target = chain, distance, target

    def new_point(self, q, socket: int, data) -> list[str]:
        """Warnings for the point q before it is added. data: the points so far, [socket 0, socket 1]."""
        q = np.asarray(q, float)
        mine, other = (np.asarray(data[s], float).reshape(-1, self.chain.n) for s in (socket, 1 - socket))
        out = []
        low, high = self.chain.lower, self.chain.upper
        outside = [f"J{i + 1}" for i in range(self.chain.n) if not low[i] - 0.02 <= q[i] <= high[i] + 0.02]
        if outside:
            out.append(f"{', '.join(outside)} outside the URDF's limits: is the joint order right?")
        if len(mine):
            near = np.abs(mine - q).max(axis=1)
            if near.min() < SAME_POSE:
                out.append(f"almost the same pose as point {int(near.argmin()) + 1} (every joint within "
                           f"{np.degrees(near.min()):.1f}°): change the arm's posture more")
        x = self.chain.sphere(q)[0]
        to = [np.linalg.norm(x - np.median(self.chain.sphere(d), axis=0)) if len(d) else None for d in (mine, other)]
        limit = self.distance / 2
        if to[1] is not None and to[1] < limit and (to[0] is None or to[1] < to[0]):
            out.append(f"the sphere looks like it is in socket {1 - socket}, not {socket} "
                       f"({to[1] * 1e3:.0f} mm from the middle of socket {1 - socket}'s points): press s?")
        elif to[0] is not None and to[0] > limit:
            swapped = to[1] is None and abs(to[0] - self.distance) < limit
            out.append(f"{to[0] * 1e3:.0f} mm from the other points of socket {socket}: "
                       + (f"sphere in socket {1 - socket} (press s)? " if swapped else "") + "sphere seated? tool moved?")
        elif to[0] is None and to[1] is not None and abs(to[1] - self.distance) > limit:
            out.append(f"{to[1] * 1e3:.0f} mm from socket {1 - socket}, expected about {self.distance * 1e3:.0f}: tool moved?")
        return out

    def progress(self, data) -> str:
        """One line: points still missing and joints that hardly moved."""
        counts = [len(d) for d in data]
        text = " | ".join(f"socket {s}: {c}/{self.target}" for s, c in enumerate(counts))
        Q = np.vstack([np.asarray(d, float).reshape(-1, self.chain.n) for d in data])
        if len(Q) >= 5:
            lazy = [f"J{i + 1}" for i in np.flatnonzero(np.ptp(Q, axis=0) < SMALL_RANGE)]
            if lazy:
                text += f" | moved less than {np.degrees(SMALL_RANGE):.0f}° so far: {', '.join(lazy)}"
        if min(counts) >= self.target:
            text += " | enough points: q to save, or keep going"
        return text


def still(samples) -> bool:
    """samples: the joint angles of the last half second."""
    s = np.asarray(samples, float)
    return len(s) < 2 or float(np.ptp(s, axis=0).max()) < STILL
