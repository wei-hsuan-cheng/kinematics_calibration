#!/usr/bin/env bash
# Step 3: calibrate the session and write its report and slides (no robot, no ROS).
#
#   calibrate.sh [--tag NAME] [--session NAME]
#     --tag NAME   write result_NAME and report_NAME (keeps an earlier result)
#
#   result/   calibrated.urdf          the robot's URDF with the calibrated joint origins
#             kinematic_params.yaml    the change of every joint origin (calibrated - nominal)
#             arm.urdf, result.json    the calibrated arm with the sphere; every number of the report
#   report/   REPORT.md, SLIDES.pptx, figures/
# Nothing is overwritten: if a report exists the script stops and asks for --tag. Delete report/ to write it again.
set -eu
. "$(dirname "$0")/lib/common.sh"

parse_common "$@"
TAG=""
set -- "${ARGS[@]+"${ARGS[@]}"}"
while [ $# -gt 0 ]; do
  case $1 in
    --tag) [ -n "${2:-}" ] || die "--tag needs a name"; TAG=_$2; shift 2 ;;
    -h|--help) usage_from "$0"; exit 0 ;;
    *) die "unknown argument: $1 (--help)" ;;
  esac
done
check_py
load_session
RES=$SESSION/result$TAG; REP=$SESSION/report$TAG
[ ! -e "$REP" ] || die "$REP exists: keep it and run again with --tag NAME (e.g. --tag 2)"
say "session: ${SESSION#"$KC"/}"
if [ -f "$RES/result.json" ]; then
  say "${RES##*/} exists, only its report is written"
else
  [ ! -e "$RES" ] || die "$RES is incomplete (interrupted?): remove it, or run again with --tag NAME"
  py "$KC/scripts/calibrate.py" --robot "$ROBOT" --session "$SESSION" --out "$RES"
fi
say "report and slides"
py "$KC/scripts/make_report.py" --session "$SESSION" --result "$RES" --out "$REP"
echo
say "result: $RES/calibrated.urdf"
echo "           $RES/kinematic_params.yaml"
say "report: $REP/REPORT.md"
[ ! -f "$REP/SLIDES.pptx" ] || echo "           $REP/SLIDES.pptx"
