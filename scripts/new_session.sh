#!/usr/bin/env bash
# Step 1: start a calibration session from the robot's URDF (no robot, no ROS).
#
#   new_session.sh [--robot DIR] [--import DIR]
#     --robot DIR    robot folder with robot.yaml (default: the current session's, or the only one)
#     --import DIR   start from existing recordings: <DIR>/<position>/hole_{0,1}.csv, or <DIR>/{train,val}/<position>/
#
# Cuts the arm out of the URDF (first moving joint -> robot.flange), adds the sphere, and makes
# <robot folder>/runs/cal_<date>[_N] the current session. The robot's own URDF is not changed.
set -eu
. "$(dirname "$0")/lib/common.sh"

parse_common "$@"
[ -z "$SESSION_ARG" ] || die "new_session.sh starts a new session: no --session"
IMPORT=()
set -- "${ARGS[@]+"${ARGS[@]}"}"
while [ $# -gt 0 ]; do
  case $1 in
    --import) [ -n "${2:-}" ] || die "--import needs a folder"; IMPORT=(--import "$2"); shift 2 ;;
    -h|--help) usage_from "$0"; exit 0 ;;
    *) die "unknown argument: $1 (--help)" ;;
  esac
done
session new "${IMPORT[@]+"${IMPORT[@]}"}"
if [ ${#IMPORT[@]} -gt 0 ]; then say "next: calibrate.sh"; else say "next: record.sh --position <name>, at several places of the tool"; fi
