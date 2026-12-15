#!/usr/bin/env bash
# Run from any directory with bash. No sudo and no package installation.
set -eo pipefail
cd -- "$(dirname -- "$0")"
if [[ ! -r /opt/ros/humble/setup.bash ]]; then
    echo "Expected ROS 2 Humble at /opt/ros/humble. See README.md." >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
if ! command -v colcon >/dev/null; then
    echo "Missing colcon. Install python3-colcon-common-extensions." >&2
    exit 1
fi
python3 -c 'import rclpy, numpy, launch_ros, nav_msgs.msg, visualization_msgs.msg, geometry_msgs.msg, std_msgs.msg; from numpy.lib.stride_tricks import sliding_window_view' || {
    echo "Check the Ubuntu dependencies in README.md and use the system Python." >&2
    exit 1
}
if [[ $# == 0 ]]; then
    set -- g1
fi
mode="$1"
shift
case "$mode" in
    g1|g2|check|benchmark) ;;
    *) echo "Usage: bash run.sh {g1|g2|check|benchmark} [extra arguments]" >&2; exit 2 ;;
esac
colcon build --packages-select land_air_ground
source install/setup.bash
case "$mode" in
    check) exec python3 ros_check.py ;;
    benchmark) exec ros2 run land_air_ground benchmark "$@" ;;
    *) exec ros2 launch land_air_ground ground.launch.py scenario:="$mode" "$@" ;;
esac
