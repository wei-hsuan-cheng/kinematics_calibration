# Sourced by the pipeline scripts (new_session.sh, record.sh, calibrate.sh). Nothing has to be exported by hand:
#   - KC, the repository: from the script's location.
#   - The calibration Python: $KC_PY if set, else ~/.venvs/mukca/bin/python, without ROS's PYTHONPATH.
#   - ROS (recording only): /opt/ros/$ROS_DISTRO, or the installed one. No workspace has to be built.
#   - The robot and the session: calibrate_fk/session.py (the current session is in $KC/.session.json).

KC=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
KC_PY=${KC_PY:-"$HOME/.venvs/mukca/bin/python"}

die() { echo "error: $*" >&2; exit 2; }
say() { echo "== $*"; }

# the calibration Python (word-split on purpose: KC_PY may hold 'env ... python')
py() {
  # shellcheck disable=SC2086
  env -u PYTHONPATH -u LD_LIBRARY_PATH MPLBACKEND=Agg $KC_PY "$@"
}

check_py() {
  py -c "import casadi, yourdfpy, forwardkinematics, lxml, matplotlib" 2>/dev/null \
    || die "the calibration Python does not work: '$KC_PY' (README: Installation; or set KC_PY)"
}

# session.py <args> needs only numpy and yaml: the calibration Python, or the system's
session() {
  if [ -x "${KC_PY%% *}" ]; then py "$KC/scripts/session.py" ${ROBOT_ARG:+--robot "$ROBOT_ARG"} ${SESSION_ARG:+--session "$SESSION_ARG"} "$@"
  else python3 "$KC/scripts/session.py" ${ROBOT_ARG:+--robot "$ROBOT_ARG"} ${SESSION_ARG:+--session "$SESSION_ARG"} "$@"; fi
}

load_session() {          # exports ROBOT (robot.yaml) and SESSION (folder)
  local out
  out=$(session env) || exit 2
  eval "$out"
}

parse_common() {          # sets ROBOT_ARG, SESSION_ARG; returns the rest in ARGS
  ROBOT_ARG=""; SESSION_ARG=""; ARGS=()
  while [ $# -gt 0 ]; do
    case $1 in
      --robot) ROBOT_ARG=${2:-}; [ -n "$ROBOT_ARG" ] || die "--robot needs a folder"; shift 2 ;;
      --session) SESSION_ARG=${2:-}; [ -n "$SESSION_ARG" ] || die "--session needs a folder or name"; shift 2 ;;
      *) ARGS+=("$1"); shift ;;
    esac
  done
}

need_ros() {
  if ! python3 -c "import rclpy, sensor_msgs" 2>/dev/null; then
    local s=/opt/ros/${ROS_DISTRO:-}/setup.bash
    [ -f "$s" ] || s=$(ls /opt/ros/*/setup.bash 2>/dev/null | tail -1)
    [ -n "$s" ] && [ -f "$s" ] || die "ROS 2 not found in /opt/ros: run this where the robot's joint states are visible"
    set +u
    # shellcheck disable=SC1090
    . "$s"
    set -u
  fi
  python3 -c "import rclpy, sensor_msgs, numpy, yaml" || die "ROS 2's Python lacks rclpy, sensor_msgs, numpy or yaml"
}

usage_from() {            # print the header comment of a script (its usage)
  sed -n '2,/^[^#]/p' "$1" | sed '$d' | sed 's/^# \{0,1\}//'
}
