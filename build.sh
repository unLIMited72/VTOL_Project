#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
export FINAL_BUILD_ONLY=1
source "$ROOT/scripts/environment.sh"
# A relocated workspace gets a new CMake cache; never reuse absolute old caches.
BUILD_KEY=$(printf '%s' "$ROOT" | sha256sum | cut -c1-12)
colcon --log-base "$ROOT/.runtime/build_logs" build --base-paths "$ROOT/ros2_ws/src" \
  --build-base "$ROOT/.runtime/build_$BUILD_KEY" --install-base "$ROOT/ros2_ws/install" \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
printf '%s\n' "$ROOT" > "$ROOT/ros2_ws/install/.workspace-root"
unset FINAL_BUILD_ONLY
"$ROOT/run.sh" check
