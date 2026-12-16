#!/usr/bin/env bash
set -euo pipefail
test "$(uname -m)" = aarch64
. /etc/os-release
test "$ID:$VERSION_ID" = ubuntu:24.04
test "$(git rev-parse HEAD)" = "$GITHUB_SHA"
upstream=0bea67c2a5d84004eafb64fa09370d3c4a4d082c
db="$RUNNER_TEMP/base.git"
src="$RUNNER_TEMP/rc2"
git init --bare -q "$db"
git -C "$db" fetch --no-tags --quiet --depth=1 https://github.com/HunterKrendel234/CloverOS.git "$upstream"
test "$(git -C "$db" rev-parse FETCH_HEAD)" = "$upstream"
test "$(git -C "$db" rev-parse 'FETCH_HEAD^{tree}')" = 0d1f916b0331edd9c3e7ebd8d189c05c6434fba6
mkdir "$src" "$RUNNER_TEMP/out"
# Only public upstream paths used by the build and offline compatibility checks.
git -C "$db" archive "$upstream" -- ws/src system/bin system/clover-growroot system/clover-show \
  system/clover-wifi-manager.py system/etc/clover/autocalib.yaml 'image_builder/*.sh' \
  tools/rmw-cyclonedds-backport .github/workflows/build-image.yml | tar -xf - -C "$src"
mkdir "$src/baseline"
cp -r "$src/ws/src/aruco_pose" "$src/ws/src/clover_peripherals" "$src/baseline/"
install -m 0644 LICENSE "$src/LICENSE"
for path in ws/src/aruco_pose/src/aruco_components.cpp \
            ws/src/clover_peripherals/clover_peripherals/selfcheck.py \
            ws/src/clover_peripherals/tests/test_selfcheck.py; do
  if [[ -f $path ]]; then
    test ! -L "$path"
    install -m 0644 "$path" "$src/$path"
  fi
done
# Only the small public synthetic four-marker fixture is used in this job.
find "$src/ws/src/clover_bringup/maps" -type f ! -name map.txt -delete
test -f "$src/ws/src/clover_bringup/maps/map.txt"
mkdir -p "$RUNNER_TEMP/deps"
cd "$src"
cp --parents ws/src/*/package.xml "$RUNNER_TEMP/deps"
cp tools/rmw-cyclonedds-backport/install-deb.sh "$RUNNER_TEMP/deps/"
