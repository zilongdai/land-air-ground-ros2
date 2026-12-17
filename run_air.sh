#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select land_air_flight
source install/setup.bash
case "${1:-g3}" in
  g3|g4) ros2 launch land_air_flight flight.launch.py scenario:="${1:-g3}" output_dir:="air_results/${1:-g3}" "${@:2}" ;;
  benchmark) ros2 run land_air_flight benchmark --repeat 10 --output air_results/benchmark "${@:2}" ;;
  *) echo "Usage: bash run_air.sh [g3|g4|benchmark]"; exit 2 ;;
esac
