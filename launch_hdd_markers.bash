#!/usr/bin/env bash
# Use this checkout's rack generator and individual textures even with an older install.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
source /opt/ros/humble/setup.bash
if [[ -f .amr_install/local_setup.bash ]]; then
    source .amr_install/local_setup.bash
fi
source install/local_setup.bash
export PYTHONPATH="$PWD/src/Dell_description${PYTHONPATH:+:$PYTHONPATH}"
export HDD_ARUCO_DIR="$PWD/src/Dell_description/materials/aruco"
exec ros2 launch datacenter_amr_description maintenance_scene.launch.py \
    hdd_demo:=true gui:=true rviz:=false "$@"
