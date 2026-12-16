# Pipeline: three scripts

From the robot's URDF to a calibrated URDF, a report and slides. Run the scripts from any folder: they find the repository, the Python venv, ROS and the current session by themselves. Every script has `--help`.

## Once per machine

```bash
cd <kinematics_calibration>
sudo apt install python3-venv
python3 -m venv ~/.venvs/mukca                      # Python 3.10
~/.venvs/mukca/bin/pip install -e . python-pptx     # python-pptx: for the slides
```

No `colcon build` is needed. Recording on a real robot also needs ROS 2 in `/opt/ros`.

## Once per robot

Create `robots/<robot>/<arm>/robot.yaml` from [`config/robot_template.yaml`](../config/robot_template.yaml). The main keys:

```yaml
robot:
  urdf: my_arm.urdf       # may hold more than the arm
  flange: tool0           # link the sphere is mounted on
sphere:
  xyz: [0, 0, 0.04]       # sphere centre in the flange frame [m], roughly
tool:
  socket_distance: 0.05   # between the two socket centres [m], measured with a caliper (default 0.05)
```

- The arm is cut out of the URDF (first moving joint to `flange`) and the sphere is added to that copy. Your URDF is not changed.
- `sphere.xyz` may be a few cm off: it is calibrated too.
- `tool.socket_distance` is **not** calibrated. It sets the scale of the result, so measure the printed tool: 1 % wrong here makes the calibrated arm about 1 % too long or too short, and the errors in the report do not show it.

## Once per calibration

```bash
cd <kinematics_calibration>

# 1. Start a session (no robot needed)
scripts/new_session.sh --robot robots/<robot>/<arm>

# 2. Record, with the robot in hand guiding; move the tool and repeat, 3 or more places spread over the workspace
scripts/record.sh --position front
scripts/record.sh --position left
scripts/record.sh --position right_high

# 3. Calibrate, write the report and slides (no robot needed)
scripts/calibrate.sh
```

**Without a robot**, to try it: add `--sim` in step 2. It records a simulated arm with known errors, and the report then compares the result with the truth.

**While recording** (keys, without Enter):

| Key | Action |
|---|---|
| `a` | add a point: sphere seated, arm still |
| `s` | switch socket |
| `d` | delete the last point |
| `q` | quit (every point is saved at once) |

- About 20 points per socket, with postures as different as possible.
- Each point is checked against the URDF. A warning `CHECK THIS POINT` means: wrong socket, sphere not seated, tool moved, arm still moving, or almost the same posture as before. `d` deletes the point.
- Use a new `--position` name whenever the tool moves. The same name continues a recording.

**Different environments** (e.g. ROS in a container, the venv on the host): step 2 needs ROS 2 only, steps 1 and 3 the venv only. The current session is the same in both, as long as both see the repository.

## Options

| | |
|---|---|
| `--session NAME` | Steps 2 and 3: another session of the robot |
| `--robot DIR` | Any script: another robot (default: the current session's, or the only one) |
| `--import DIR` | Step 1: start from existing recordings, `<DIR>/<position>/` or `<DIR>/{train,val}/<position>/` |
| `--validation` | Step 2: extra points that are only used for checking |
| `--tag NAME` | Step 3: calibrate again into `result_NAME`, `report_NAME` |
| `KC_PY` | Environment: the calibration Python (default `~/.venvs/mukca/bin/python`) |

## Session folder

```
runs/cal_<date>/
├── model/arm.urdf                        nominal arm with the sphere
├── recordings/<position>/hole_{0,1}.csv  joint angles per socket
├── validation/<position>/                only with --validation or imported val/
├── result/
│   ├── calibrated.urdf                   your URDF with the calibrated joint origins
│   ├── kinematic_params.yaml             change of every origin (same format as compute_delta_params.py)
│   └── arm.urdf, result.json             calibrated arm with the sphere; all numbers of the report
└── report/                               REPORT.md, SLIDES.pptx, figures/
```

## What the errors mean

| In the report | |
|---|---|
| Calibrated | Mean distance of the predicted sphere positions to their socket centre, on the points of the fit |
| Held out | The same for points kept out of the fit: a random fifth of each recording, at most 5 per socket |
| Not in the fit | The calibration repeated without one tool position, then used to predict it: the error to expect elsewhere |

Not visible in this method: where the arm's base is mounted, and the orientation of the flange. The fit itself is the same as [`run_optimizer.py`](../scripts/run_optimizer.py), which still works on `data/` as before.

Example: [`robots/panda/panda_3/runs/cal_20261216`](../robots/panda/panda_3/runs/cal_20261216/report/REPORT.md), from the recordings in `data/panda_3`:

```bash
scripts/new_session.sh --robot robots/panda/panda_3 --import data/panda_3
scripts/calibrate.sh
```

## Tests

```bash
~/.venvs/mukca/bin/pip install pytest
env -u PYTHONPATH ~/.venvs/mukca/bin/python -m pytest tests
```
