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
cp -r "$src/ws/src/clover_compat" "$src/ws/src/clover_show" "$src/baseline/"
cp "$src/ws/src/clover_core/src/vpe_publisher_node.cpp" "$src/baseline/"
transport="$src/ws/src/clover_show/clover_show/client.py"
echo "b1c2df3b3812b190eae4eb90e4009a4062e0cbc40d08e8141eac549597033055  $transport" | sha256sum --strict -c -
patch --batch --forward --fuzz=0 "$transport" < ci/show-transport.patch
echo "d35c3542338d247cca471a35e7e9b17fe4859565076ca3c8371cfa46be508078  $transport" | sha256sum --strict -c -
mkdir "$src/show-before-disconnect"
cp -r "$src/ws/src/clover_show/"{clover_show,config} "$src/show-before-disconnect/"
patch --batch --forward --fuzz=0 "$transport" < ci/show-disconnect.patch
echo "eb36261d35262c9fa73904c311be50da1b4a58cce52b6137b169bc9ecc7503ae  $transport" | sha256sum --strict -c -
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
mkdir "$src/previous"
cp -r "$src/baseline/aruco_pose" "$src/previous/"
previous=d187b5bb5e45283cf84266739223369004269137
verified=bf432c0a05cce0e31e63786e213f94fe2799e8ca
curl -fsS --retry 3 "https://raw.githubusercontent.com/HunterKrendel234/BuildCpp-test/$verified/ci/candidate/aruco_components.cpp" -o "$src/previous/verified.cpp"
echo "c7060dc1e261666401f51b37d37b53659fbaac5773148c92b2b5bf3011e9ffd2  $src/previous/verified.cpp" | sha256sum --strict -c -
detector=ws/src/aruco_pose/src/aruco_components.cpp
old="$src/previous/aruco_pose/src/aruco_components.cpp"
curl -fsS --retry 3 "https://raw.githubusercontent.com/HunterKrendel234/BuildCpp-test/$previous/$detector" -o "$old"
echo "bbb3829a98dd6911948e5cab6f2b881ec1503f3f0e8ef2a8b10523bf2e134910  $old" | sha256sum --strict --status -c -
install -m 0644 LICENSE "$src/LICENSE"
for path in ws/src/aruco_pose/src/aruco_components.cpp \
            ws/src/clover_bringup/tests/check_aruco_fps.py \
            ws/src/clover_bringup/tests/check_aruco_start.py \
            ws/src/clover_bringup/tests/check_vpe_alignment.py \
            ws/src/clover_core/src/vpe_publisher_node.cpp \
            ws/src/clover_compat/package.xml \
            ws/src/clover_compat/rospy/__init__.py \
            ws/src/clover_compat/clover_compat_runtime/_runtime.py \
            ws/src/clover_compat/tests/test_private_parameters.py \
            ws/src/clover_compat/clever/__init__.py \
            ws/src/clover_compat/clever/srv.py \
            ws/src/clover_compat/tests/check_private_names.py \
            ws/src/clover_compat/tests/test_legacy_names.py \
            ws/src/clover_show/tests/test_telemetry_transport.py \
            ws/src/clover_peripherals/clover_peripherals/selfcheck.py \
            ws/src/clover_peripherals/tests/test_selfcheck.py; do
  if [[ -f $path ]]; then
    test ! -L "$path"
    mkdir -p "$(dirname "$src/$path")"
    install -m 0644 "$path" "$src/$path"
  fi
done
# Only the small public synthetic four-marker fixture is used in this job.
find "$src/ws/src/clover_bringup/maps" -type f ! -name map.txt -delete
test -f "$src/ws/src/clover_bringup/maps/map.txt"
mkdir -p "$RUNNER_TEMP/deps"
for license in BSD Apache; do
  curl -fsS --retry 3 "https://raw.githubusercontent.com/ros-perception/vision_opencv/4.1.0/LICENSE-$license" \
    -o "$RUNNER_TEMP/deps/LICENSE-$license"
done
(
  cd "$RUNNER_TEMP/deps"
  sha256sum --strict -c - <<'LICENSES'
1b1e5ebcad699924203feced7205a4bbdf4f153d34065a19a8a4e107cf1e154b  LICENSE-BSD
c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4  LICENSE-Apache
LICENSES
)
cd "$src"
cp --parents ws/src/*/package.xml "$RUNNER_TEMP/deps"
cp tools/rmw-cyclonedds-backport/install-deb.sh "$RUNNER_TEMP/deps/"
