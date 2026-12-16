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
    if not failure:
        continue
    frame = re.search(r'File "(?:[^"]*/)?([\w.-]+\.py)", line (\d+)', line)
    if frame:
        diagnostics.append(f"{frame[1]} at line {frame[2]}")
    elif re.search(r"error|failed|failure|^fail:|exception|SC\d{4}|undefined reference|not found|killed",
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
stage "Release workspace" colcon build --executor sequential --event-handlers console_direct+ \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
# shellcheck disable=SC1091
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=57
export CYCLONEDDS_URI="file://$PWD/install/clover_bringup/share/clover_bringup/config/cyclonedds.xml"
test -f "${CYCLONEDDS_URI#file://}"

failed=0
stage "colcon test" colcon test --executor sequential --return-code-on-test-failure \
    --event-handlers console_direct+ || failed=1
stage "colcon test-result" colcon test-result --verbose || failed=1
# Verify discovery explicitly across different colcon Python test backends.
for package in clover_bringup clover_compat clover_peripherals clover_show clover_web; do
    stage "$package unit tests" python3 -B -m unittest discover -s "src/$package/tests" || failed=1
    if ! grep -Eq '^Ran [1-9][0-9]* tests? in ' "$logfile" || grep -q '^OK (skipped=' "$logfile"; then
        echo "Missing or skipped tests in $package"
        failed=1
    fi
done

tests=src/clover_bringup/tests
ROS_DOMAIN_ID=58 stage "graph and Flow" python3 -B "$tests/check_graph.py" || failed=1
ROS_DOMAIN_ID=59 stage "graph with covariance" python3 -B "$tests/check_graph.py" --pose-cov || failed=1
ROS_DOMAIN_ID=60 stage "camera" python3 -B "$tests/check_camera.py" || failed=1
ROS_DOMAIN_ID=61 stage "MAVROS loopback" python3 -B "$tests/check_graph.py" --mavros || failed=1
ROS_DOMAIN_ID=62 stage "OFFBOARD and Show" python3 -B "$tests/check_offboard.py" || failed=1
ROS_DOMAIN_ID=63 stage "vision clock" python3 -B "$tests/check_vision_clock.py" || failed=1
if [[ -f /ci/check_fps.py ]]; then
    ROS_DOMAIN_ID=71 stage "detector cadence" python3 -B /ci/check_fps.py || failed=1
fi
test "$failed" -eq 0
stage "package RC2 update" python3 -B /ci/pack.py
