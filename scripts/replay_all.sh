#!/usr/bin/env bash
# replay_all.sh -- offline evaluation of an omega_sweep session (camera comparison).
#
# For every recording <session>/<camera>_w<omega>_t<trial>_<time>/ :
#   1. export_run: bag -> pop_odom.csv, chaser_odom.csv, setpoint.csv, events.csv, camera.csv
#   2. replay_launch.py for each front end -> replay_<frontend>/estimates.csv (+ replay.log)
# Already-done steps are skipped (use --force to redo). Runs unattended; real-time
# playback, so it takes about as long as the recordings x number of front ends.
#
# Usage
#   scripts/replay_all.sh ~/camera_compare/20261020                  # sparse + dense
#   scripts/replay_all.sh ~/camera_compare/20261020 --frontends sparse --force
#   scripts/replay_all.sh ~/camera_compare/20261020 --params-file ~/my_params.yaml
#
# Then: analysis/camera_compare.ipynb (Colab) on the session folder.
set -euo pipefail

SESSION=${1:?usage: replay_all.sh <session_dir> [--frontends "sparse dense"] [--force] [--params-file f]}
shift
FRONTENDS="sparse dense"
FORCE=0
PARAMS=""
while [ $# -gt 0 ]; do
    case "$1" in
        --frontends) FRONTENDS="$2"; shift 2 ;;
        --force) FORCE=1; shift ;;
        --params-file) PARAMS="$2"; shift 2 ;;
        *) echo "unknown option $1"; exit 1 ;;
    esac
done

runs=$(find "$SESSION" -mindepth 1 -maxdepth 1 -type d -exec test -f '{}/bag/metadata.yaml' ';' -print | sort)
[ -n "$runs" ] || { echo "no recordings (<run>/bag) in $SESSION"; exit 1; }
n=$(echo "$runs" | wc -l)
echo ":: $n recordings, front ends: $FRONTENDS"

i=0
for run in $runs; do
    i=$((i + 1))
    echo ":: [$i/$n] $(basename "$run")"
    if [ $FORCE = 1 ] || [ ! -f "$run/pop_odom.csv" ]; then
        ros2 run visual_pose_estimator export_run "$run"
    fi
    for fe in $FRONTENDS; do
        out="$run/replay_$fe"
        if [ $FORCE = 0 ] && [ -s "$out/estimates.csv" ]; then
            echo "   $fe: done, skipping"
            continue
        fi
        mkdir -p "$out"
        args=(bag:="$run/bag" frontend:="$fe" out_dir:="$out")
        [ -n "$PARAMS" ] && args+=(params_file:="$PARAMS")
        echo "   $fe: replaying ..."
        ros2 launch visual_pose_estimator replay_launch.py "${args[@]}" > "$out/replay.log" 2>&1 || true
        # Params actually used, next to the result
        cp "${PARAMS:-$(ros2 pkg prefix visual_pose_estimator)/share/visual_pose_estimator/config/params.yaml}" "$out/params.yaml"
        rows=$(($(wc -l < "$out/estimates.csv" 2>/dev/null || echo 1) - 1))
        echo "   $fe: $rows estimate rows"
    done
done
echo ":: done. Analyse with analysis/camera_compare.ipynb"
