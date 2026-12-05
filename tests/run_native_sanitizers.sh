#!/usr/bin/env bash
set -euo pipefail
build_directory=$(realpath "${1:?configured Clang ASan build required}")
g1_model=$(realpath "${2:?fixed G1 scene.xml required}")
source_root=$(cd -- "$(dirname -- "$0")/.." && pwd)
driver=/usr/lib/x86_64-linux-gnu/dri/swrast_dri.so
export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1:external_symbolizer_path=/usr/bin/llvm-symbolizer-14
export UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=softpipe
unset LSAN_OPTIONS
# LLVM 14's shadow mapping requires a stable address layout on this host.
# Keep Mesa loaded so its display-list process caches retain their owning module
# through leak checking. No sanitizer check or suppression is disabled/installed.
for mode in normal early timeout; do
  setarch x86_64 -R xvfb-run -a env LD_PRELOAD="$driver" \
    "$build_directory/native_test" "$source_root/tests/fixtures/slide.xml" "$mode"
done
setarch x86_64 -R xvfb-run -a -s '-screen 0 1024x768x24' env LD_PRELOAD="$driver" \
  "$build_directory/native_ui_test" "$source_root/tests/fixtures/native.xml" "$build_directory/native-asan-ui.png"
setarch x86_64 -R xvfb-run -a -s '-screen 0 1024x768x24' env LD_PRELOAD="$driver" \
  "$build_directory/g1_simulate" "$g1_model" --steps 200
