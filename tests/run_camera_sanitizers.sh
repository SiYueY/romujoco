#!/usr/bin/env bash
set -euo pipefail
build_directory=$(realpath "${1:?configured Clang ASan/UBSan build required}")
fixture=$(realpath "${2:?native binary serialization of tests/fixtures/camera.xml required}")
export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1:external_symbolizer_path=/usr/bin/llvm-symbolizer-14
export UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=softpipe
unset LSAN_OPTIONS
driver=/usr/lib/x86_64-linux-gnu/dri/swrast_dri.so
# This isolates the actual capture/Native component paths. The equivalent XML
# compile still hits the separately retained upstream zero-DOF UBSan release
# gate; binary input does not close that gate or qualify the complete loader.
# The final Native+Camera zero-DOF physics step also reproduces the upstream
# mju_copy(null,...,0) gate. Keep checks enabled and retain its nonzero result.
env -u DISPLAY LD_PRELOAD="$driver" setarch x86_64 -R "$build_directory/camera_test" "$fixture"
setarch x86_64 -R xvfb-run -a env LD_PRELOAD="$driver" "$build_directory/camera_context_test" "$fixture"
env -u DISPLAY LD_PRELOAD="$driver" setarch x86_64 -R "$build_directory/camera_capture" \
  "$fixture" perspective "$build_directory/camera-asan.ppm"
if [[ -x "$build_directory/native_camera_test" ]]; then
  setarch x86_64 -R xvfb-run -a env LD_PRELOAD="$driver" "$build_directory/native_camera_test" "$fixture"
fi
