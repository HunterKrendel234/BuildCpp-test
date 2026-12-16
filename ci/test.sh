#!/usr/bin/env bash
# Run inside the disposable ARM64 build container, after dependency setup.
set -eo pipefail
cd /src
interfaces=(/sys/class/net/*)
[[ ${#interfaces[@]} == 1 && ${interfaces[0]} == /sys/class/net/lo ]]
[[ $(uname -m) == aarch64 && $(dpkg --print-architecture) == arm64 ]]
[[ ! -e ws/build && ! -e ws/install && ! -e ws/log ]]
unset PYTHONOPTIMIZE
export PYTHONDONTWRITEBYTECODE=1
logfile=$(mktemp)
trap 'rm -f -- "$logfile"' EXIT

# Preserve exit status. Only summaries and selected diagnostics leave the container.
stage() {
    local name=$1 status=0
    shift
    echo "Running $name"
    "$@" >"$logfile" 2>&1 || status=$?
    python3 -B - "$logfile" "$status" <<'PY'
from collections import deque
import re
import sys

failure = int(sys.argv[2])
diagnostics = deque(maxlen=32)
for raw in open(sys.argv[1], errors="replace"):
    line = re.sub(r"\x1b\[[0-9;]*m", "", raw).strip()
    if re.fullmatch(r"(?:Summary: )?\d+ tests?, \d+ errors?, \d+ failures?, \d+ skipped"
                    r"|Ran \d+ tests? in [0-9.]+s", line):
        print(line)
    if re.fullmatch(r"Image before calibration: [01], calibration before next image: 1", line):
        print("Running order comparison -", line)
    if re.fullmatch(r"max_fps=[0-9]+, debug_fps=[0-9]+, measured [0-9.]+ and [0-9.]+ Hz", line):
        print(line)
    if not failure:
        continue
    frame = re.search(r'File "(?:[^"]*/)?([\w.-]+\.py)", line (\d+)', line)
    if frame:
        diagnostics.append(f"{frame[1]} at line {frame[2]}")
    elif re.search(r"error|failed|failure|^fail:|exception|SC\d{4}|undefined reference|not found|killed|expected|invalid",
                   line, re.I):
        if not re.search(r"\d+(?:\.\d+){3}|(?:[0-9a-f]{1,4}:){3}|://|@|/home/|password|token|"
                         r"ssh|secret|credential|github_pat_|gh[pousr]_|private.key|psk|ssid", line, re.I):
            diagnostics.append(line[:240])
for diagnostic in diagnostics:
    print("  diagnostic -", diagnostic)
if failure:
    print("Command exit code", failure)
PY
    return "$status"
}

scripts=(image_builder/*.sh system/clover-growroot system/clover-show system/bin/* tools/rmw-cyclonedds-backport/*.sh)
for script in "${scripts[@]}" /ci/*.sh; do
    stage "syntax $script" bash -n "$script"
done
stage ShellCheck shellcheck "${scripts[@]}"
stage "Python and YAML" python3 -B - <<'PY'
from pathlib import Path
import yaml

for root in (Path("ws/src"), Path("/ci"), Path("system")):
    for path in root.rglob("*.py"):
        compile(path.read_bytes(), str(path), "exec")
for config in [*Path("ws/src/clover_bringup/config").glob("*.yaml"), Path("system/etc/clover/autocalib.yaml")]:
    yaml.safe_load(config.read_text(encoding="utf-8"))
workflow = yaml.load(Path(".github/workflows/build-image.yml").read_text(), Loader=yaml.BaseLoader)
assert workflow["on"]["workflow_dispatch"]["inputs"]["release_tag"]["required"] == "true"
assert workflow["on"]["push"]["tags"] == ["v*"]
assert workflow["permissions"]["contents"] == "write"
PY
for asset in assets/app.js docs-new/docs.js docs-new/docs-search.js; do
    stage "$asset" node --check "ws/src/clover_web/www/$asset"
done
stage "offline dashboard" node ws/src/clover_web/tests/check_offline_assets.js

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
cd ws
export CFLAGS="-ffile-prefix-map=/src/=./" CXXFLAGS="-ffile-prefix-map=/src/=./"
export CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2
# Construct the reviewed RC2 workspace separately from experimental changes.
# No experimental prefix has been sourced here. The production overlay is
# built and tested separately below, including all camera regressions.
transfer="$(mktemp -d)/ws"
mkdir "$transfer"
cp -R /src/system "$transfer/../system"
(
    cd "$transfer"
    cp -R /src/ws/src .
    cp /src/baseline/vpe_publisher_node.cpp src/clover_core/src/
    rm src/clover_bringup/tests/check_vpe_alignment.py
    # Also validate the software-only transfer independently of a hardware
    # decision on the first frame. The camera suite below remains mandatory.
    rm src/clover_bringup/tests/check_aruco_start.py
    cp /src/previous/verified.cpp src/aruco_pose/src/aruco_components.cpp
    (
        stage "Software-only transfer with the previously verified detector" colcon build --executor sequential \
            --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
        source install/setup.bash
        export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=49
        export CYCLONEDDS_URI="file://$PWD/install/clover_bringup/share/clover_bringup/config/cyclonedds.xml"
        stage "Software-only transfer colcon" colcon test --executor sequential --return-code-on-test-failure
        stage "Software-only transfer results" colcon test-result --verbose
        for package in clover_bringup clover_compat clover_peripherals clover_show clover_web; do
            PYTHONPATH="$PWD/src/$package:$PYTHONPATH" stage "Software-only transfer $package" \
                python3 -B -m unittest discover -s "src/$package/tests"
            grep -Eq '^Ran [1-9][0-9]* tests? in ' "$logfile"
            if grep -q '^OK (skipped=' "$logfile"; then exit 1; fi
        done
        stage "Software-only transfer v0.24 examples" python3 -B /ci/check_legacy_flight.py
        stage "Software-only transfer Show integration" python3 -B src/clover_bringup/tests/check_offboard.py
        ROS_DOMAIN_ID=48 stage "Software-only detector order" python3 -B /ci/check_fps.py --observe-order
    )
    cp /ci/candidate/aruco_components.cpp src/aruco_pose/src/
    cp /src/ws/src/clover_bringup/tests/check_aruco_start.py src/clover_bringup/tests/
    sha256sum --strict -c - <<'HASHES'
69e0a2541b3f29027391a8edc712fa0d6619ca99a9d09891d8ae3b66ed904802  src/aruco_pose/src/aruco_components.cpp
028dde75945143c6ae463b0357c2cffe07ba0c46f724a60c9bf9ca7a4671c567  src/clover_bringup/tests/check_aruco_start.py
e8db3fc2034863acceff24efe4c3583308e6c62082ce905205c183ba329aac7c  src/clover_bringup/tests/check_aruco_fps.py
48bf53dbbb07317381637cc5edcab247909141df0657e57725629ea98f4a7760  src/clover_peripherals/clover_peripherals/selfcheck.py
0962c8cfc7ebde48e54a13447a6d88ef42848351107ae4721e87ae99d75433c8  src/clover_peripherals/tests/test_selfcheck.py
eb36261d35262c9fa73904c311be50da1b4a58cce52b6137b169bc9ecc7503ae  src/clover_show/clover_show/client.py
e202ef6030d271e067b296282e18e18b2b76e82ed9948e34a679fc5dba65dc21  src/clover_show/tests/test_telemetry_transport.py
d0723c8080d3d9cc860e09404255d3d4422820373d4483dada36fd08d200d06d  src/clover_core/src/vpe_publisher_node.cpp
b1c4045d8fc9901c7d4b29d2f3a1b77c0616bae2d9cb0c1a0124b65d8dfc4930  src/clover_compat/rospy/__init__.py
fddf26da3617c5a3cf0043e155a2d736738e76c941854fcdc66da720f97148e9  src/clover_compat/clover_compat_runtime/_runtime.py
c704d1aadcf035db810b201bfefcff13f07ce36b29f0d858e99569be26f58720  src/clover_compat/tests/test_private_parameters.py
4f0d721ce80863260b4a34ff541545b8b7f0399d77fb5287257e9e82b8a132c4  src/clover_compat/clever/__init__.py
744dd7f153af2a0c3c4d2a4a0cc814f3635ca8463d7fa6d65089aeccbeebfb94  src/clover_compat/clever/srv.py
c1eecdcaf18a6ef7be270ea83184b1280896ae8475052b6e6185a447457190ad  src/clover_compat/tests/check_private_names.py
8aefeda56a65a5e38a19572f7029ce97d91f9906dc77379004537f7d86b1f678  src/clover_compat/package.xml
1680db84930e366ec7a16e9e13aa7b5f343e1160826ac544d785f02ee3f2112d  src/clover_compat/tests/test_legacy_names.py
HASHES
    stage "RC2 with diagnostic, rate, Python and Show updates" colcon build --executor sequential \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
    source install/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=81
    export CYCLONEDDS_URI="file://$PWD/install/clover_bringup/share/clover_bringup/config/cyclonedds.xml"
    stage "Check isolated installed modules" python3 -B - <<'PY'
from pathlib import Path
from ament_index_python.packages import get_package_prefix
from clover_peripherals import selfcheck
for pkg in ("aruco_pose", "clover_peripherals", "clover_compat", "clover_show", "clover_core"):
    assert Path(get_package_prefix(pkg)) == Path.cwd() / "install" / pkg
installed = Path(selfcheck.__file__)
assert installed.resolve().is_relative_to(Path.cwd() / "install/clover_peripherals")
assert installed.read_bytes() == Path("src/clover_peripherals/clover_peripherals/selfcheck.py").read_bytes()
import rospy
import clever.srv
import clover.srv
from clover_compat_runtime import _runtime
for module, relative in [(rospy, "rospy/__init__.py"), (clever.srv, "clever/srv.py"),
                         (_runtime, "clover_compat_runtime/_runtime.py")]:
    path = Path(module.__file__).resolve()
    assert path.is_relative_to(Path.cwd() / "install/clover_compat")
    assert path.read_bytes() == (Path("src/clover_compat") / relative).read_bytes()
assert clever.srv.GetTelemetry is clover.srv.GetTelemetry
from importlib.util import find_spec
path = Path(find_spec("clover_show.client").origin).resolve()
assert path.is_relative_to(Path.cwd() / "install/clover_show")
assert path.read_bytes() == Path("src/clover_show/clover_show/client.py").read_bytes()
PY
    stage "Isolated colcon tests" colcon test --executor sequential --return-code-on-test-failure
    stage "Isolated test result" colcon test-result --verbose
    for package in clover_bringup clover_compat clover_peripherals clover_show clover_web; do
        PYTHONPATH="$PWD/src/$package:$PYTHONPATH" stage "Isolated $package" \
            python3 -B -m unittest discover -s "src/$package/tests"
        grep -Eq '^Ran [1-9][0-9]* tests? in ' "$logfile"
        if grep -q '^OK (skipped=' "$logfile"; then exit 1; fi
    done
    tests=src/clover_bringup/tests
    ROS_DOMAIN_ID=99 stage "Isolated private names" python3 -B src/clover_compat/tests/check_private_names.py
    stage "Isolated legacy service contracts and three public examples" python3 -B /ci/check_legacy_flight.py
    PYTHONPATH="$PWD/src/clover_show:$PYTHONPATH" stage "Isolated Show transport" \
        python3 -B -m unittest discover -s src/clover_show/tests -p test_telemetry_transport.py
    # Prove both failures in the original VPE component, without a flight controller.
    original_alignment() {
        local scenario=$1 message=$2
        if stage "Reproduce VPE $scenario" python3 -B \
            /src/ws/src/clover_bringup/tests/check_vpe_alignment.py "$scenario"; then
            echo "Original VPE did not exhibit the expected problem"
            exit 1
        fi
        grep -Fq "AssertionError: $message" "$logfile" || exit 1
    }
    ROS_DOMAIN_ID=105 original_alignment anchors "VPE confirmed inconsistent local anchors"
    ROS_DOMAIN_ID=106 original_alignment step "VPE forwarded inconsistent relative motion"
    ROS_DOMAIN_ID=97 stage "Isolated live detector rates" python3 -B "$tests/check_aruco_fps.py"
    ROS_DOMAIN_ID=102 stage "Transfer detector callback order" python3 -B /ci/check_fps.py --observe-order
    ROS_DOMAIN_ID=107 stage "Transfer first capture" python3 -B "$tests/check_aruco_start.py"
    ROS_DOMAIN_ID=108 stage "Transfer pending expiry" python3 -B /ci/check_fps.py --expired
    ROS_DOMAIN_ID=109 stage "Transfer disable" python3 -B /ci/check_fps.py --disable-pending --late-info
    ROS_DOMAIN_ID=110 stage "Transfer repeat" python3 -B /ci/check_fps.py --repeat-image --late-info
    ROS_DOMAIN_ID=98 stage "Isolated camera" python3 -B "$tests/check_camera.py"
    ROS_DOMAIN_ID=82 stage "Isolated RC2 graph" python3 -B "$tests/check_graph.py"
    ROS_DOMAIN_ID=83 stage "Isolated RC2 covariance" python3 -B "$tests/check_graph.py" --pose-cov
    ROS_DOMAIN_ID=84 stage "Isolated RC2 MAVROS" python3 -B "$tests/check_graph.py" --mavros
    ROS_DOMAIN_ID=85 stage "Isolated RC2 Show" python3 -B "$tests/check_offboard.py"
    ROS_DOMAIN_ID=86 stage "Isolated RC2 clock" python3 -B "$tests/check_vision_clock.py"
)
stage "Release workspace" colcon build --executor sequential --event-handlers console_direct+ \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
# shellcheck disable=SC1091
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=57
export CYCLONEDDS_URI="file://$PWD/install/clover_bringup/share/clover_bringup/config/cyclonedds.xml"
test -f "${CYCLONEDDS_URI#file://}"

# Prove the new tests catch the intended failure on the unmodified RC2.
# Build a separate unmodified detector for the negative controls.
(
    cd "$(mktemp -d)"
    stage "Stock RC2 detector control" colcon build --base-paths /src/baseline/aruco_pose \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
    # shellcheck disable=SC1091
    source install/local_setup.bash
    export PYTHONPATH="/src/baseline/clover_peripherals:$PYTHONPATH"
    python3 -B - <<'PY'
from ament_index_python.packages import get_package_prefix
from clover_peripherals import selfcheck
from pathlib import Path
assert Path(get_package_prefix("aruco_pose")) == Path.cwd() / "install/aruco_pose"
assert selfcheck.__file__.startswith("/src/baseline/")
PY
    reproduce() {
        local expected=$1
        shift
        if stage "Reproduce RC2: $expected" "$@"; then
            echo "Regression was not reproduced"
            exit 1
        fi
        grep -Fq "$expected" "$logfile" || exit 1
    }
    reproduce '12.0 is not None' python3 -B -m unittest discover \
        -s /src/ws/src/clover_peripherals/tests -p test_selfcheck.py -k battery
    PYTHONPATH=/src/baseline/clover_compat reproduce "No module named 'clever'" python3 -B -c 'import clever.srv'
    PYTHONPATH="/src/baseline/clover_compat:$PYTHONPATH" \
        reproduce 'AssertionError: Private parameter did not resolve under the running node' \
        python3 -B -m unittest discover -s /src/ws/src/clover_compat/tests \
        -p test_private_parameters.py -k test_private_parameter_namespace
    PYTHONPATH="/src/baseline/clover_compat:$PYTHONPATH" \
        reproduce 'AssertionError: Camera queue_size ignored before publisher discovery' \
        python3 -B -m unittest discover -s /src/ws/src/clover_compat/tests \
        -p test_legacy_names.py -k test_camera_queue_before_discovery
    PYTHONPATH="/src/baseline/clover_compat:$PYTHONPATH" ROS_DOMAIN_ID=100 \
        reproduce 'AssertionError: ROS 1 private topic did not resolve under the running node' \
        python3 -B /src/ws/src/clover_compat/tests/check_private_names.py
    PYTHONPATH="/src/baseline/clover_show:$PYTHONPATH" \
        reproduce 'AssertionError: Background telemetry blocked the registration response' \
        python3 -B -m unittest discover -s /src/ws/src/clover_show/tests \
        -p test_telemetry_transport.py -k test_registration_during_background_sample
    PYTHONPATH="/src/show-before-disconnect:$PYTHONPATH" \
        reproduce 'AssertionError: Reader dispatched a buffered request after disconnect' \
        python3 -B -m unittest discover -s /src/ws/src/clover_show/tests \
        -p test_telemetry_transport.py -k test_disconnect_discards_buffered_request
    ROS_DOMAIN_ID=103 stage "Stock detector callback order" python3 -B /ci/check_fps.py --observe-order
    ROS_DOMAIN_ID=66 reproduce 'Lost first image before matching CameraInfo' python3 -B /ci/check_fps.py
    ROS_DOMAIN_ID=67 reproduce 'cadence mismatch at 30 Hz' python3 -B /src/ws/src/clover_bringup/tests/check_aruco_fps.py
    ROS_DOMAIN_ID=68 reproduce 'Published a contradictory map frame' python3 -B /ci/check_geometry.py
    ROS_DOMAIN_ID=69 reproduce 'AssertionError: Published a corner behind the camera after tilt correction' \
        python3 -B /ci/check_geometry.py --tilt-only
    ROS_DOMAIN_ID=70 reproduce 'AssertionError: Delayed markers lost the capture-time IMU on both outputs' \
        python3 -B /ci/check_geometry.py --imu-only
    ROS_DOMAIN_ID=46 reproduce 'AssertionError: Single-marker map published without a usable vertical' \
        python3 -B /ci/check_geometry.py --single-only
    cd "$(mktemp -d)"
    stage "Previous detector control" colcon build --base-paths /src/previous/aruco_pose \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
    source install/local_setup.bash
    test "$(ros2 pkg prefix aruco_pose)" = "$PWD/install/aruco_pose"
    ROS_DOMAIN_ID=76 reproduce 'AssertionError: Older CameraInfo consumed pending image' \
        python3 -B /ci/check_fps.py --late-info
    ROS_DOMAIN_ID=87 reproduce 'AssertionError: Pending image survived disable' \
        python3 -B /ci/check_fps.py --disable-pending
    ROS_DOMAIN_ID=88 reproduce 'AssertionError: Repeated image produced duplicate detection' \
        python3 -B /ci/check_fps.py --repeat-image
    ROS_DOMAIN_ID=93 reproduce 'AssertionError: Removed marker retained old map length' \
        python3 -B /ci/check_mobile.py
    ROS_DOMAIN_ID=94 reproduce 'AssertionError: Rejected three consistent markers with one wrong known ID' \
        python3 -B /ci/check_geometry.py --consensus-only
)

failed=0
stage "colcon test" colcon test --executor sequential --return-code-on-test-failure \
    --event-handlers console_direct+ || failed=1
stage "colcon test-result" colcon test-result --verbose || failed=1
# Verify discovery explicitly across different colcon Python test backends.
for package in clover_bringup clover_compat clover_peripherals clover_show clover_web; do
    # The Show mocks intentionally remove ament lookup to test the source fallback.
    # Exercise it from the package tree. The installed client runs in check_offboard.
    PYTHONPATH="$PWD/src/$package:$PYTHONPATH" stage "$package unit tests" \
        python3 -B -m unittest discover -s "src/$package/tests" || failed=1
    if ! grep -Eq '^Ran [1-9][0-9]* tests? in ' "$logfile" || grep -q '^OK (skipped=' "$logfile"; then
        echo "Missing or skipped tests in $package"
        failed=1
    fi
done

tests=src/clover_bringup/tests
ROS_DOMAIN_ID=101 stage "Private names with ROS 2 endpoints" python3 -B src/clover_compat/tests/check_private_names.py || failed=1
stage "Legacy service contracts and three public examples in memory" python3 -B /ci/check_legacy_flight.py || failed=1
domain=50
for scenario in anchors step origin disabled unpaired; do
    ROS_DOMAIN_ID=$domain stage "VPE alignment $scenario" python3 -B "$tests/check_vpe_alignment.py" "$scenario" || failed=1
    domain=$((domain + 1))
done
PYTHONPATH="$PWD/src/clover_show:$PYTHONPATH" stage "Background telemetry and registration" \
    python3 -B -m unittest discover -s src/clover_show/tests -p test_telemetry_transport.py || failed=1
ROS_DOMAIN_ID=58 stage "graph and Flow" python3 -B "$tests/check_graph.py" || failed=1
ROS_DOMAIN_ID=59 stage "graph with covariance" python3 -B "$tests/check_graph.py" --pose-cov || failed=1
ROS_DOMAIN_ID=60 stage "camera" python3 -B "$tests/check_camera.py" || failed=1
ROS_DOMAIN_ID=61 stage "MAVROS loopback" python3 -B "$tests/check_graph.py" --mavros || failed=1
ROS_DOMAIN_ID=62 stage "OFFBOARD and Show" python3 -B "$tests/check_offboard.py" || failed=1
ROS_DOMAIN_ID=63 stage "vision clock" python3 -B "$tests/check_vision_clock.py" || failed=1
ROS_DOMAIN_ID=71 stage "detector cadence and first frame" python3 -B /ci/check_fps.py || failed=1
ROS_DOMAIN_ID=104 stage "Experimental detector callback order" python3 -B /ci/check_fps.py --observe-order || failed=1
ROS_DOMAIN_ID=107 stage "Experimental first capture" python3 -B "$tests/check_aruco_start.py" || failed=1
ROS_DOMAIN_ID=72 stage "map consistency and recovery" python3 -B /ci/check_geometry.py || failed=1
ROS_DOMAIN_ID=74 stage "corner depth after tilt correction" python3 -B /ci/check_geometry.py --tilt-only || failed=1
ROS_DOMAIN_ID=75 stage "capture-time IMU and reset" python3 -B /ci/check_geometry.py --imu-only || failed=1
ROS_DOMAIN_ID=47 stage "Single known square before and after vertical loss" python3 -B /ci/check_geometry.py --single-only || failed=1
ROS_DOMAIN_ID=77 stage "earlier calibration before matching stamp" python3 -B /ci/check_fps.py --late-info || failed=1
ROS_DOMAIN_ID=78 stage "new image replaces pending frame" python3 -B /ci/check_fps.py --superseded || failed=1
ROS_DOMAIN_ID=79 stage "pending image expiry" python3 -B /ci/check_fps.py --expired || failed=1
ROS_DOMAIN_ID=89 stage "disable discards pending frame" python3 -B /ci/check_fps.py --disable-pending || failed=1
ROS_DOMAIN_ID=90 stage "consecutive duplicate and clock reset" python3 -B /ci/check_fps.py --repeat-image || failed=1
ROS_DOMAIN_ID=91 stage "disable after late calibration" python3 -B /ci/check_fps.py --disable-pending --late-info || failed=1
ROS_DOMAIN_ID=92 stage "duplicate after late calibration" python3 -B /ci/check_fps.py --repeat-image --late-info || failed=1
ROS_DOMAIN_ID=95 stage "unmapped markers and map replacement" python3 -B /ci/check_mobile.py || failed=1
ROS_DOMAIN_ID=96 stage "map consensus and ambiguous markers" python3 -B /ci/check_geometry.py --consensus-only || failed=1
test "$failed" -eq 0
for package in clover_msgs clover_core aruco_pose clover_peripherals clover_compat; do
    install -m 0644 /src/LICENSE "install/$package/share/$package/LICENSE"
done
stage "package RC2 update" python3 -B /ci/pack.py
