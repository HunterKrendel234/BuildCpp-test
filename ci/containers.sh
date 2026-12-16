#!/usr/bin/env bash
set -euo pipefail
src="$RUNNER_TEMP/rc2"
deps="$RUNNER_TEMP/deps"
out="$RUNNER_TEMP/out"
image=rc2-jazzy:bench
run=(docker run --rm --init --network none --cap-drop ALL --security-opt no-new-privileges
     -e GITHUB_SHA -e GITHUB_RUN_ID -e GITHUB_RUN_ATTEMPT -e GITHUB_REPOSITORY
     -v "$PWD/ci:/ci:ro")
# Only synthetic test output reaches the job. Do not retain runtime or build logs.
filter_output() {
  sed -Eu -e 's/([0-9]{1,3}\.){3}[0-9]{1,3}/[address]/g' \
    -e '/(password|private key|authorization:|access[_ -]?token|secret|passwd|serial number)/Id'
}
case "$1" in
  prepare)
    docker buildx build --platform linux/arm64 --output "type=local,dest=$deps/rmw" \
      "$src/tools/rmw-cyclonedds-backport" 2>&1 | filter_output
    docker build -f ci/Dockerfile -t "$image" "$deps" 2>&1 | filter_output
    ;;
  test)
    chmod a+w "$src/ws" "$out"
    "${run[@]}" -v "$src:/src" -v "$out:/out" -w /src "$image" bash /ci/test.sh 2>&1 | filter_output
    ;;
  verify)
    "${run[@]}" -v "$out:/out:ro" \
      -v "$PWD/ws/src/clover_compat/tests/test_legacy_names.py:/checks/test_legacy_names.py:ro" \
      "$image" bash /ci/verify.sh 2>&1 | filter_output
    ;;
  *) exit 2 ;;
esac
