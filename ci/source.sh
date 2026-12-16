#!/usr/bin/env bash
set -euo pipefail
test "$(uname -m)" = aarch64
. /etc/os-release
test "$ID:$VERSION_ID" = ubuntu:24.04
test "$(git rev-parse HEAD)" = "$GITHUB_SHA"
upstream=0bea67c2a5d84004eafb64fa09370d3c4a4d082c
archive="$RUNNER_TEMP/rc2.tar.gz"
src="$RUNNER_TEMP/rc2"
curl -fsS --retry 3 "https://codeload.github.com/HunterKrendel234/CloverOS/tar.gz/$upstream" -o "$archive"
echo "6dcb2eae51b4cfd307f27158a8063f58f3204393bb3ddfda36922ea0d0fea864  $archive" | sha256sum --strict --status -c -
mkdir "$src" "$RUNNER_TEMP/out"
# Only public upstream paths used by the build and offline compatibility checks.
paths=('ws/src/*' 'system/bin/*' system/clover-growroot system/clover-show system/clover-wifi-manager.py
       system/etc/clover/autocalib.yaml 'image_builder/*.sh' 'tools/rmw-cyclonedds-backport/*'
       .github/workflows/build-image.yml)
for i in "${!paths[@]}"; do paths[$i]="CloverOS-$upstream/${paths[$i]}"; done
tar -xzf "$archive" -C "$src" --strip-components=1 --wildcards "${paths[@]}"
rm -- "$archive"
mkdir "$src/baseline"
cp -r "$src/ws/src/aruco_pose" "$src/ws/src/clover_peripherals" "$src/baseline/"
mkdir "$src/previous"
cp -r "$src/baseline/aruco_pose" "$src/previous/"
previous=d187b5bb5e45283cf84266739223369004269137
detector=ws/src/aruco_pose/src/aruco_components.cpp
old="$src/previous/aruco_pose/src/aruco_components.cpp"
curl -fsS --retry 3 "https://raw.githubusercontent.com/HunterKrendel234/BuildCpp-test/$previous/$detector" -o "$old"
echo "bbb3829a98dd6911948e5cab6f2b881ec1503f3f0e8ef2a8b10523bf2e134910  $old" | sha256sum --strict --status -c -
install -m 0644 LICENSE "$src/LICENSE"
for path in ws/src/aruco_pose/src/aruco_components.cpp \
            ws/src/clover_bringup/tests/check_aruco_fps.py \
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
