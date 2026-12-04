#!/bin/bash
# install_px4_assets.sh -- copy the thesis sim assets (sim/px4/) into PX4-Autopilot.
# Called by install_deps.sh --sim. Run it again after editing anything in sim/px4/:
#
#   ./scripts/install_px4_assets.sh           # models (read at runtime) + airframes + dds_topics
#   ./scripts/install_px4_assets.sh --build   # + make px4_sitl_spacecraft (needed after
#                                             #   changing airframes/ or dds_topics.yaml)
#
# PX4 checkout: $PX4_Autopilot_Dir (default ~/PX4-Autopilot).

set -e

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
PX4_DIR="${PX4_Autopilot_Dir:-$HOME/PX4-Autopilot}"
WITH_BUILD=false
for arg in "$@"; do
    case "$arg" in
        --build)   WITH_BUILD=true ;;
        -h|--help) sed -n '2,9p' "$0"; exit 0 ;;
        *) echo "unknown option: $arg (see --help)"; exit 1 ;;
    esac
done
[ -d "$PX4_DIR" ] || { echo "PX4 not found: $PX4_DIR (set PX4_Autopilot_Dir)"; exit 1; }

ASSETS="$REPO_DIR/sim/px4"
AIRFRAMES="$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes"
MODELS="$PX4_DIR/Tools/simulation/gz/models"
DDS="$PX4_DIR/src/modules/uxrce_dds_client/dds_topics.yaml"

echo ":: sim/px4 -> $PX4_DIR"
cp "$ASSETS"/airframes/* "$AIRFRAMES/"
prev=70001_gz_atmos_dual
for af in 70002_gz_atmos_cam 70003_gz_rotating_cube; do
    grep -q "$af" "$AIRFRAMES/CMakeLists.txt" || \
        sed -i "s/^\(\s*\)$prev$/&\n\1$af/" "$AIRFRAMES/CMakeLists.txt"
    prev=$af
    grep -q "$af" "$AIRFRAMES/CMakeLists.txt" || { echo "could not register $af in $AIRFRAMES/CMakeLists.txt"; exit 1; }
done
cp -r "$ASSETS"/models/* "$MODELS/"
mkdir -p "$MODELS/rotating_cube/meshes"
cp "$MODELS/atmos_cam/meshes/atmos.glb" "$MODELS/rotating_cube/meshes/"
[ -f "$DDS.orig" ] || cp "$DDS" "$DDS.orig"
cp "$ASSETS/dds_topics.yaml" "$DDS"

if [ "$WITH_BUILD" = true ]; then
    echo ":: Building PX4 SITL (px4_sitl_spacecraft)"
    make -C "$PX4_DIR" px4_sitl_spacecraft
fi
echo ":: Done"
