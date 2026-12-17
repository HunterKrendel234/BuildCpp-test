#!/usr/bin/env bash
# Offline, host-side EKF and HeightGuard experiment.
set -euo pipefail

if [[ $# != 3 ]]; then
    echo "Usage: bash build.sh PX4_SOURCE CLOVER_CORE_SRC NEW_OUTPUT_DIRECTORY" >&2
    exit 2
fi
here=$(cd -- "$(dirname -- "$0")" && pwd)
px4=$(cd -- "$1" && pwd)
core=$(cd -- "$2" && pwd)
mkdir -- "$3"
out=$(cd -- "$3" && pwd)
mkdir -- "$out/obj"
cd -- "$px4"

flags=(
    -std=c++20 -O1 -UNDEBUG -fno-associative-math -ffp-contract=off
    -ffunction-sections -fdata-sections
    -D__EXPORT= -D__PX4_POSIX '-DMODULE_NAME="EKF2"'
    -Iplatforms/posix/include -Iplatforms/common/include
    -Isrc -Isrc/lib -Isrc/lib/matrix
    -Isrc/modules/ekf2 -Isrc/modules/ekf2/EKF
    -Isrc/modules/ekf2/test -Isrc/modules/ekf2/test/sensor_simulator
)
sources=(
    src/modules/ekf2/EKF/{EKFGSF_yaw,airspeed_fusion,baro_bias_estimator,control,covariance,drag_fusion}.cpp
    src/modules/ekf2/EKF/{ekf,ekf_helper,estimator_interface,fake_pos_control,gps_checks,gps_control}.cpp
    src/modules/ekf2/EKF/{gps_fusion,gps_yaw_fusion,height_fusion,imu_down_sampler,mag_control,mag_fusion}.cpp
    src/modules/ekf2/EKF/{optflow_fusion,range_finder_consistency_check,sensor_range_finder}.cpp
    src/modules/ekf2/EKF/{sideslip_fusion,terrain_estimator,utils,vel_pos_fusion,zero_velocity_update}.cpp
    src/modules/ekf2/test/sensor_simulator/{airspeed,baro,flow,gps,imu,mag,range_finder,sensor,sensor_simulator,vio}.cpp
    src/lib/geo/geo.cpp
    src/lib/world_magnetic_model/geo_mag_declination.cpp
    src/lib/motion_planning/VelocitySmoothing.cpp
)
[[ ${#sources[@]} == 39 ]]

objects=()
pids=()
finish_batch() {
    local pid failed=0
    for pid in "${pids[@]}"; do
        wait "$pid" || failed=1
    done
    pids=()
    return "$failed"
}
for file in "${sources[@]}"; do
    extra=()
    if [[ $file == */sensor_simulator.cpp ]]; then
        extra=(-Dsystem_exit=exit)
    fi
    name=${file##*/}
    object="$out/obj/${name%.cpp}.o"
    objects+=("$object")
    g++ "${flags[@]}" "${extra[@]}" -c "$file" -o "$object" &
    pids+=("$!")
    if (( ${#pids[@]} == 3 )); then
        finish_batch
    fi
done
finish_batch
g++ "${flags[@]}" -I"$core" "$here/main.cpp" "${objects[@]}" -Wl,--gc-sections -o "$out/model"
g++ "${flags[@]}" -I"$core" -I"$here/host" "$here/plant.cpp" "${objects[@]}" -Wl,--gc-sections -o "$out/plant"
cd -- "$out"
"$out/model" | tee "$out/model.csv"

failure=0
./plant --baseline || failure=$?
test "$failure" = 42
./plant --baseline 3000 120
for start in 3000 14000; do
    for scenario in rise pause drop freeze ramp ramp-pause ramp-stop; do
        echo "Running plant $scenario at $start ms"
        ./plant "--$scenario" "$start" > "$scenario-$start.csv"
    done
done
