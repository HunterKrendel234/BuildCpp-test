#!/usr/bin/env bash
set -euo pipefail
test "$(uname -m)" = aarch64
. /etc/os-release
test "$ID:$VERSION_ID" = ubuntu:24.04
test "$(git rev-parse HEAD)" = "$GITHUB_SHA"
upstream=3021fa819b061b7ed5794aa458fbb4238d63f946
archive="$RUNNER_TEMP/rc3.tar.gz"
src="$RUNNER_TEMP/rc3"
curl -fsS --retry 3 "https://codeload.github.com/HunterKrendel234/CloverOS/tar.gz/$upstream" -o "$archive"
echo "980daaa750fdab37b414d52927ddfa82a6555046ab945b6f13ba997268b1c7ec  $archive" | sha256sum --strict --status -c -
mkdir "$src" "$RUNNER_TEMP/out"
# Only public upstream paths used by the build and offline compatibility checks.
paths=('ws/src/*' 'system/bin/*' system/clover-growroot system/clover-show system/clover-wifi-manager.py
       system/etc/clover/autocalib.yaml 'image_builder/*.sh' 'tools/rmw-cyclonedds-backport/*'
       .github/workflows/build-image.yml)
for i in "${!paths[@]}"; do paths[$i]="CloverOS-$upstream/${paths[$i]}"; done
tar -xzf "$archive" -C "$src" --strip-components=1 --wildcards "${paths[@]}"
rm -- "$archive"
# Use only hash-pinned public examples in the disposable test environment.
mkdir "$src/examples024"
(
  cd "$src/examples024"
  for sample in flight.py flight_marker.py navigate_wait.py; do
    curl -fsS --retry 3 "https://raw.githubusercontent.com/CopterExpress/clover/v0.24/clover/examples/$sample" -o "$sample"
  done
  sha256sum --strict --status -c - <<'SAMPLES'
309fd36f8472d55a5b9176d124c27cf690775556eae1c2b31cce496c9f2cf67d  flight.py
f00e4725799a8dba6c8888123e11a7e509b88aa84b34d66d664a43df0b27e4eb  flight_marker.py
a9ac34628f285ceb73d55b69bfe53a9fd53e6ff068820a85952c5ee40f7e6390  navigate_wait.py
SAMPLES
)

mkdir "$RUNNER_TEMP/deps"
cd "$src"
# Preserve the original RC3 negative control on the current RC4 workspace.
stock=ws/src/clover_core/src/stock_node.cpp
curl -fsS --retry 3 "https://raw.githubusercontent.com/HunterKrendel234/CloverOS/db6a63ecf729d6d3541a88c4e733158b6d507bb9/ws/src/clover_core/src/simple_offboard_node.cpp" -o "$stock"
echo "ff95a3ee4c684d56ebcacd9066064a7e050cc4df83d32bb454c7f70886782448  $stock" | sha256sum --strict --status -c -
cp -R "$GITHUB_WORKSPACE/rc3/ws/src/." ws/src/
cmake=ws/src/clover_core/CMakeLists.txt
sed -n '/^add_executable(simple_offboard /,/^install(TARGETS simple_offboard /p' "$cmake" |
  sed 's/simple_offboard_node.cpp/stock_node.cpp/;s/simple_offboard/stock_offboard/g' > stock.cmake
cat stock.cmake >> "$cmake"
cp --parents ws/src/*/package.xml "$RUNNER_TEMP/deps"
cp tools/rmw-cyclonedds-backport/install-deb.sh "$RUNNER_TEMP/deps/"

# With all container capabilities dropped, allow only the disposable build outputs.
mkdir ws/{log,build,install}
chmod a+w ws/{log,build,install}
