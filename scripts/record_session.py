#!/usr/bin/env python3
"""Recorder of record.sh: the calibration_tools recorder with live checks, saving after every point (ROS 2's Python).

Runs from the repository: calibration_tools does not have to be built.
"""
import argparse
import os
import sys
import time
from collections import deque
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO), str(REPO / "ros2" / "calibration_tools")]
from calibrate_fk import live_checks  # noqa: E402
from calibrate_fk import session as S  # noqa: E402
from calibrate_fk.chain import Chain  # noqa: E402


def simulated(folder: Path, session: Path, points: int, robot, chain):
    import numpy as np
    from calibrate_fk.simulation import record
    if any((folder / f).exists() for f in S.SOCKETS):
        raise S.SessionError(f"{S.rel(folder)} exists: use another --position")
    folder.mkdir(parents=True)
    for f, q in zip(S.SOCKETS, record(session, folder.name, points, robot.distance)):
        np.savetxt(folder / f, q, delimiter=",", header=",".join(chain.names), comments="#")
    print(f"== simulated {points} + {points} points -> {S.rel(folder)}")


def run(folder: Path, robot, chain):
    import numpy as np
    import rclpy
    from calibration_tools.joint_state_recorder import JointStatesRecorder

    class Recorder(JointStatesRecorder):
        def __init__(self, *a, **kw):
            self._recent = deque()
            self._last = None
            self._checks = live_checks.LiveChecks(chain, robot.distance, int(robot.cfg["record"]["points_per_socket"]))
            super().__init__(*a, **kw)

        def joint_states_callback(self, msg):
            before = self._positions
            super().joint_states_callback(msg)
            if self._positions is before:
                return                                      # a message without all the arm's joints
            now = time.monotonic()
            self._last = now
            self._recent.append((now, self._positions))
            while now - self._recent[0][0] > 0.5:
                self._recent.popleft()

        def on_press(self, char):
            if char == "a" and self._last is not None:
                if time.monotonic() - self._last > 1.0:
                    self.get_logger().error("no joint states for more than a second: point NOT added")
                    return
                data = [self._data["hole_0"], self._data["hole_1"]]
                found = self._checks.new_point(self._positions, self._active_hole, data)
                if not live_checks.still([q for _, q in list(self._recent)]):
                    found.append("the arm was still moving")
                super().on_press(char)
                for w in found:
                    self.get_logger().warn(f"CHECK THIS POINT (d deletes it): {w}")
            else:
                super().on_press(char)
            if char in ("a", "d"):
                self.save_data()                            # nothing is lost if the terminal closes

        def save_data(self):
            for name, data in self._data.items():
                path = os.path.join(self._folder_name, f"{name}.csv")
                if data:
                    np.savetxt(path, np.array(data), delimiter=",", header=",".join(self._joint_names), comments="#")
                elif os.path.exists(path):
                    os.remove(path)

        def print_status(self):
            super().print_status()
            self.log(self._checks.progress([self._data["hole_0"], self._data["hole_1"]]))

    rclpy.init(args=[])
    node = Recorder(robot.cfg["record"]["topic"], str(folder), chain.names, "terminal")
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        counts = [len(d) for d in node._data.values()]
        node.destroy_node()
        rclpy.try_shutdown()
    print(f"== {counts[0]} + {counts[1]} points in {S.rel(folder)}")
    if not any(counts) and not any(folder.iterdir()):
        folder.rmdir()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--robot", required=True)
    ap.add_argument("--session", required=True)
    ap.add_argument("--position", required=True)
    ap.add_argument("--validation", action="store_true")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--points", type=int, default=25)
    a = ap.parse_args()
    try:
        robot, session = S.find_robot(a.robot), Path(a.session)
        chain = Chain.from_urdf(session / "model" / "arm.urdf")
        folder = session / ("validation" if a.validation else "recordings") / S.position_name(a.position)
        if a.sim != (session / "simulation").is_dir() and S.positions(session / "recordings"):
            raise S.SessionError("simulated and real recordings cannot be mixed in one session: run new_session.sh")
        if a.sim:
            simulated(folder, session, a.points, robot, chain)
        else:
            if not os.access(next(p for p in [folder, *folder.parents] if p.exists()), os.W_OK):
                raise S.SessionError(f"{S.rel(folder)} is not writable by this user (README: Troubleshooting)")
            run(folder, robot, chain)
    except (S.SessionError, RuntimeError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
