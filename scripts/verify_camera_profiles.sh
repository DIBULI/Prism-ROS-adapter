#!/usr/bin/env bash
# Run only inside the isolated ROS test container, with its workspace sourced.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
temp="$(mktemp -d)"
core=""
cleanup_camera_test() {
  if [[ -n "$core" ]]; then
    kill -INT "$core" 2>/dev/null || true
    wait "$core" || true
  fi
  rm -rf -- "$temp"
}
trap cleanup_camera_test EXIT
g++ -std=c++17 -O2 -I"$root/common/include" "$root/common/tests/mono_image_test.cpp" \
    "$root/common/src/mono_image.cpp" -ljpeg -o "$temp/make-fixtures"
"$temp/make-fixtures" "$temp"
if [[ "$ROS_VERSION" == 1 ]]; then
  export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
  roscore >"$temp/roscore.log" 2>&1 &
  core=$!
  for i in {1..40}; do
    if rosparam list >/dev/null 2>&1; then break; fi
    sleep 0.25
  done
  rosparam list >/dev/null || { cat "$temp/roscore.log"; exit 1; }
else
  export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=138
fi
for profile in mono color; do
  timeout 90 python3 -Bu "$root/scripts/verify_mono_ros.py" "$1" "$temp" "$profile"
done
