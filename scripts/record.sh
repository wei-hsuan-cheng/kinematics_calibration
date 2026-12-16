#!/usr/bin/env bash
# Step 2: record one place of the tool, by hand guiding. Repeat for every place (3 or more, spread over the workspace).
#
#   record.sh --position NAME [--validation] [--sim [--points N]] [--session NAME]
#     --position NAME   any name for this place of the tool, e.g. front, left_high. Use a new one whenever the tool
#                       moves; the same name continues an earlier recording (tool not moved since)
#     --validation      extra points for checking only, never used in the fit (default: a part of each recording)
#     --sim             no robot: recordings of a simulated arm with known errors (N points per socket, default 25)
#
# The robot must publish its joint states and be movable by hand. Keys, without Enter:
#   a  add a point (sphere seated, arm still)      s  switch socket      d  delete the last point      q  quit
# About 20 points per socket, with postures as different as possible. Each point is checked against the URDF at once
# (wrong socket, sphere not seated, tool moved, same posture as before) and saved at once.
set -eu
. "$(dirname "$0")/lib/common.sh"

parse_common "$@"
POSITION=""; OPTS=(); SIM=0
set -- "${ARGS[@]+"${ARGS[@]}"}"
while [ $# -gt 0 ]; do
  case $1 in
    --position) POSITION=${2:-}; [ -n "$POSITION" ] || die "--position needs a name"; shift 2 ;;
    --points) [ -n "${2:-}" ] || die "--points needs a number"; OPTS+=(--points "$2"); shift 2 ;;
    --validation) OPTS+=(--validation); shift ;;
    --sim) SIM=1; OPTS+=(--sim); shift ;;
    -h|--help) usage_from "$0"; exit 0 ;;
    *) die "unknown argument: $1 (--help)" ;;
  esac
done
[ -n "$POSITION" ] || die "--position NAME is required (--help)"
load_session
say "session: ${SESSION#"$KC"/}"
if [ "$SIM" = 1 ]; then
  check_py
  py "$KC/scripts/record_session.py" --robot "$ROBOT" --session "$SESSION" --position "$POSITION" "${OPTS[@]}"
else
  need_ros
  python3 "$KC/scripts/record_session.py" --robot "$ROBOT" --session "$SESSION" --position "$POSITION" "${OPTS[@]+"${OPTS[@]}"}"
fi
say "next: move the tool and run record.sh with a new --position, or calibrate.sh"
