#!/bin/bash
# install_deps.sh -- one-shot setup for visual_pose_estimator. Assumes ROS 2
# Humble (Ubuntu 22.04) is installed. Clone the repo into <ws>/src/ and run:
#
#   ./scripts/install_deps.sh              # base: tracking stack (camera, front/back end), colcon build
#   ./scripts/install_deps.sh --station    # base + tools: UI, eval chart, RViz, PlotJuggler
#   ./scripts/install_deps.sh --sim        # base + tools + simulator: Gazebo Harmonic, PX4 SITL, uXRCE-DDS agent
#   ./scripts/install_deps.sh --target     # target robot only: what trajectory_publisher_target needs, colcon build
#                                          # (no camera drivers, no TEASER++ / KISS-Matcher / gtsam)
#   ./scripts/install_deps.sh --no-kiss    # skip KISS-Matcher (only needed for frontend:=dense)
#   ./scripts/install_deps.sh --no-build   # install only, no colcon build
#   ./scripts/install_deps.sh --with-px4-msgs  # also clone px4_msgs (PX4_MSGS_REF) into <ws>/src
#
# px4_msgs: by default the one already on the machine is used (in <ws>/src, or a
# sourced workspace -- source it BEFORE running this); it must match the PX4
# firmware. Use --with-px4-msgs only when the machine has none.
#
# The chaser robot needs only base; a PC that runs tracking with a USB camera AND
# the simulator uses --sim (every layer includes the ones before it). The target
# robot uses --target, and only if this package moves it (thesis mission).
#
# px4_mpc (+ acados) is a prerequisite for moving either robot (mission,
# omega_sweep). It is not installed here; the script only checks for it.
#
# Environment overrides:
#   BUILD_DIR          where TEASER++ / KISS-Matcher are built   (default ~/deps_build)
#   PX4_Autopilot_Dir  existing PX4 checkout for --sim           (default ~/PX4-Autopilot, cloned if missing)
#   PX4_MSGS_REF       px4_msgs commit for --with-px4-msgs (default: the one used in the thesis)
#
# Safe to re-run: steps that are already done are skipped.

set -e

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
WS_DIR="$(cd "$REPO_DIR/../.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$HOME/deps_build}"
PX4_DIR="${PX4_Autopilot_Dir:-$HOME/PX4-Autopilot}"

# Versions the thesis ran with (PX4 firmware and px4_msgs must match).
PX4_REF="14e3a2da03cdad7bc600b063b0367dc8e3c26a06"
PX4_MSGS_REF="${PX4_MSGS_REF:-c718f287675e4d5ab0733896cad142042282c666}"
KISS_REF="42154f8"

WITH_STATION=false
WITH_SIM=false
WITH_KISS=true
WITH_BUILD=true
WITH_PX4_MSGS=false
WITH_TARGET=false
for arg in "$@"; do
    case "$arg" in
        --station)  WITH_STATION=true ;;
        --sim)      WITH_SIM=true; WITH_STATION=true ;;
        --no-kiss)  WITH_KISS=false ;;
        --no-build) WITH_BUILD=false ;;
        --with-px4-msgs) WITH_PX4_MSGS=true ;;
        --target)   WITH_TARGET=true ;;
        -h|--help)  sed -n '2,31p' "$0"; exit 0 ;;
        *) echo "unknown option: $arg (see --help)"; exit 1 ;;
    esac
done

if [ "$WITH_TARGET" = true ] && [ "$WITH_STATION" = true ]; then
    echo "--target is for the target robot only; don't combine it with --station / --sim"; exit 1
fi
if [ "$(basename "$(dirname "$REPO_DIR")")" != "src" ]; then
    echo "The repo must be cloned into <workspace>/src/ (found: $REPO_DIR)"; exit 1
fi
if [ ! -f /opt/ros/humble/setup.bash ]; then
    echo "ROS 2 Humble not found in /opt/ros/humble -- install it first"; exit 1
fi
# Keep an already sourced environment (e.g. a workspace providing px4_msgs).
[ -n "$ROS_DISTRO" ] || source /opt/ros/humble/setup.bash

has_py() { python3 -c "import $1" 2>/dev/null; }

echo ":: Workspace: $WS_DIR"

# px4_msgs must match the PX4 firmware, so by default the one already on this
# machine is used (checked first, before anything is installed).
if [ "$WITH_PX4_MSGS" = true ]; then
    if [ ! -d "$WS_DIR/src/px4_msgs" ]; then
        echo ":: px4_msgs ($PX4_MSGS_REF) -> $WS_DIR/src"
        git clone https://github.com/PX4/px4_msgs.git "$WS_DIR/src/px4_msgs"
        git -C "$WS_DIR/src/px4_msgs" checkout -q "$PX4_MSGS_REF"
    elif [ "$(git -C "$WS_DIR/src/px4_msgs" rev-parse HEAD)" != "$PX4_MSGS_REF" ]; then
        echo "   WARNING: existing src/px4_msgs is not at $PX4_MSGS_REF -- left untouched."
        echo "            It must match the PX4 firmware on your vehicles."
    fi
elif [ -d "$WS_DIR/src/px4_msgs" ]; then
    echo ":: px4_msgs: using $WS_DIR/src/px4_msgs"
elif ros2 pkg prefix px4_msgs > /dev/null 2>&1; then
    echo ":: px4_msgs: using the sourced one ($(ros2 pkg prefix px4_msgs))"
else
    echo "px4_msgs not found. Either source the workspace that has it (must match the"
    echo "PX4 firmware) and re-run, or re-run with --with-px4-msgs to clone the thesis"
    echo "version ($PX4_MSGS_REF) into $WS_DIR/src."
    exit 1
fi


# ---------------------------------------------------------------- base
echo ":: System packages"
sudo apt-get update
sudo apt-get install -y git python3-pip python3-rosdep python3-colcon-common-extensions
# Build tools for TEASER++ / KISS-Matcher (not needed on the target robot)
[ "$WITH_TARGET" = true ] || sudo apt-get install -y cmake build-essential libeigen3-dev libboost-all-dev python3-dev
python3 -m pip install --upgrade pip setuptools wheel

if [ "$WITH_TARGET" = false ]; then
echo ":: OAK-D udev rule (USB access without sudo)"
UDEV_RULE=/etc/udev/rules.d/80-movidius.rules
if [ ! -f "$UDEV_RULE" ]; then
    echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"' | sudo tee "$UDEV_RULE" > /dev/null
    sudo udevadm control --reload-rules && sudo udevadm trigger
fi

echo ":: Orbbec udev rule (Femto Bolt, camera:=bolt)"
UDEV_RULE_OB=/etc/udev/rules.d/99-obsensor-libusb.rules
if [ ! -f "$UDEV_RULE_OB" ]; then
    echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="2bc5", MODE="0666"' | sudo tee "$UDEV_RULE_OB" > /dev/null
    sudo udevadm control --reload-rules && sudo udevadm trigger
fi
fi

echo ":: ROS dependencies (rosdep)"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
rosdep install --from-paths "$REPO_DIR" --ignore-src -y --skip-keys px4_msgs

if [ "$WITH_TARGET" = true ]; then
    # trajectory_publisher_target + launch files: numpy, scipy, PyYAML (pinned as in requirements.txt)
    echo ":: Python packages (target robot: numpy, scipy, PyYAML)"
    python3 -m pip install $(grep -E '^(numpy|scipy|PyYAML)==' "$REPO_DIR/requirements.txt" | cut -d' ' -f1)
    WITH_KISS=false
else
echo ":: Python packages (requirements.txt)"
python3 -m pip install -r "$REPO_DIR/requirements.txt"

if has_py teaserpp_python; then
    echo ":: TEASER++ already installed"
else
    echo ":: TEASER++ Python bindings"
    mkdir -p "$BUILD_DIR" && cd "$BUILD_DIR"
    [ -d TEASER-plusplus ] || git clone https://github.com/MIT-SPARK/TEASER-plusplus.git
    cd TEASER-plusplus
    mkdir -p build && cd build
    cmake -DTEASERPP_PYTHON_VERSION="$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')" \
          -DBUILD_PYTHON_BINDINGS=ON ..
    make teaserpp_python -j"$(nproc)"
    cd .. && python3 -m pip install .
    has_py teaserpp_python && echo "   teaserpp_python OK"
fi

if [ "$WITH_KISS" = true ]; then
    if has_py kiss_matcher; then
        echo ":: KISS-Matcher already installed"
    else
        echo ":: KISS-Matcher ($KISS_REF)"
        mkdir -p "$BUILD_DIR" && cd "$BUILD_DIR"
        [ -d KISS-Matcher ] || git clone https://github.com/MIT-SPARK/KISS-Matcher.git
        cd KISS-Matcher
        git checkout -q "$KISS_REF"
        make deps
        cd cpp/kiss_matcher && mkdir -p build && cd build
        cmake .. -DCMAKE_BUILD_TYPE=Release
        make -j"$(nproc)"
        mkdir -p _deps/robin-build && touch _deps/robin-build/cmake_install.cmake
        sudo make install
        cd ../../..
        python3 -m pip install scikit-build-core ninja build
        python3 -m pip install ./python
        has_py kiss_matcher && echo "   kiss_matcher OK"
    fi
fi
fi   # end of: not --target

# ---------------------------------------------------------------- tools (--station)
if [ "$WITH_STATION" = true ]; then
    echo ":: Station packages"
    sudo apt-get install -y python3-pyqt5 python3-matplotlib \
                            ros-humble-rviz2 ros-humble-plotjuggler-ros
fi

# ---------------------------------------------------------------- simulator (--sim)
if [ "$WITH_SIM" = true ]; then
    echo ":: Gazebo Harmonic + ros_gz (OSRF repo)"
    if [ ! -f /etc/apt/sources.list.d/gazebo-stable.list ]; then
        sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
             -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
        echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
            | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
        sudo apt-get update
    fi
    sudo apt-get install -y gz-harmonic ros-humble-ros-gzharmonic

    echo ":: Micro XRCE-DDS agent"
    command -v micro-xrce-dds-agent > /dev/null || sudo snap install micro-xrce-dds-agent --edge

    echo ":: PX4-Autopilot ($PX4_DIR)"
    if [ ! -d "$PX4_DIR" ]; then
        git clone https://github.com/PX4/PX4-Autopilot.git "$PX4_DIR"
        git -C "$PX4_DIR" checkout -q "$PX4_REF"
        git -C "$PX4_DIR" submodule update --init --recursive
        bash "$PX4_DIR/Tools/setup/ubuntu.sh" --no-nuttx
    elif [ "$(git -C "$PX4_DIR" rev-parse HEAD)" != "$PX4_REF" ]; then
        echo "   WARNING: $PX4_DIR is not at $PX4_REF (thesis version) -- using it anyway."
    fi

    echo ":: Thesis sim assets -> PX4 (sim/px4/) + PX4 SITL build"
    PX4_Autopilot_Dir="$PX4_DIR" "$REPO_DIR/scripts/install_px4_assets.sh" --build

    grep -q PX4_Autopilot_Dir ~/.bashrc || echo "export PX4_Autopilot_Dir=$PX4_DIR" >> ~/.bashrc
fi

# ---------------------------------------------------------------- build
if [ "$WITH_BUILD" = true ]; then
    echo ":: colcon build"
    cd "$WS_DIR"
    colcon build --packages-up-to visual_pose_estimator
fi

# px4_mpc: prerequisite for moving the robots (mission, omega_sweep), not installed here.
if ! ros2 pkg prefix px4_mpc > /dev/null 2>&1 && ! ls "$WS_DIR"/src/*/px4_mpc/package.xml "$WS_DIR"/src/px4_mpc/package.xml > /dev/null 2>&1; then
    echo "   NOTE: px4_mpc not found. It is needed to move the robots (thesis mission, omega_sweep),"
    echo "         not for tracking. See docs/QUICKSTART.md, \"px4_mpc (to move the robots)\"."
    [ "$WITH_TARGET" = true ] && echo "         On the target robot it is the main reason for this install."
fi

echo ":: Done. In every new terminal:  source $WS_DIR/install/setup.bash"
[ "$WITH_SIM" = true ] && echo "   (PX4_Autopilot_Dir was added to ~/.bashrc -- open a new terminal)"
exit 0
