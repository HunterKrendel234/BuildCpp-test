#!/usr/bin/env bash
set -eo pipefail
test "$(uname -m)" = aarch64
test "$(dpkg --print-architecture)" = arm64
test "$(ls /sys/class/net)" = lo
test -z "$(ls -A install)"
export PYTHONDONTWRITEBYTECODE=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
source /opt/ros/jazzy/setup.bash
colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
export CYCLONEDDS_URI="file://$PWD/install/clover_bringup/share/clover_bringup/config/cyclonedds.xml"
test -f "${CYCLONEDDS_URI#file://}"
export ROS_DOMAIN_ID=57
failed=0
stage() {
  echo "Running $*"
  if "$@"; then
    echo "Running checks passed for $*"
  else
    echo "FAILED $*"
    failed=1
  fi
}
stage colcon test --return-code-on-test-failure --executor sequential
stage colcon test-result --verbose
for package in clover_bringup clover_peripherals clover_compat clover_show clover_web; do
  # Show tests intentionally remove the ament index to exercise the source fallback.
  # The ROS graph tests below import the installed packages.
  PYTHONPATH="$PWD/src/$package:$PYTHONPATH" stage python3 -B -m unittest discover -s "src/$package/tests"
done
stage python3 -B /ci/check_legacy_flight.py
(
  failed=0
  ROS_DOMAIN_ID=73 stage python3 -B /bench/check_show_ros.py
  ROS_DOMAIN_ID=74 stage python3 -B /bench/check_vision_ros.py
  exit "$failed"
) &
extra=$!
ROS_DOMAIN_ID=70 stage python3 -B /bench/check_examples_ros.py flight.py
ROS_DOMAIN_ID=71 stage python3 -B /bench/check_examples_ros.py flight_marker.py
ROS_DOMAIN_ID=72 stage python3 -B /bench/check_examples_ros.py navigate_wait.py
wait "$extra" || failed=1
tests=src/clover_bringup/tests
ROS_DOMAIN_ID=61 stage python3 -B "$tests/check_height.py" --stock
ROS_DOMAIN_ID=62 stage python3 -B "$tests/check_height.py"
ROS_DOMAIN_ID=63 stage python3 -B "$tests/check_offboard.py"
ROS_DOMAIN_ID=64 stage python3 -B "$tests/check_graph.py"
ROS_DOMAIN_ID=65 stage python3 -B "$tests/check_graph.py" --pose-cov
ROS_DOMAIN_ID=66 stage python3 -B "$tests/check_graph.py" --mavros
ROS_DOMAIN_ID=80 stage timeout 50s python3 -uB /bench/check_profile_launch.py clover.launch.py
ROS_DOMAIN_ID=81 stage timeout 50s python3 -uB /bench/check_profile_launch.py pixracer_test.launch.py
for pair in 78:baseline 75:hold 76:example 77:show 79:wire; do
  ROS_DOMAIN_ID="${pair%:*}" stage timeout 75s python3 -uB /bench/check_takeoff_ros.py "${pair#*:}"
done
exit "$failed"
