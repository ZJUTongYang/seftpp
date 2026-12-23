#!/bin/bash
# Builds the planner from copies of the upstream sources; the tracked files are not changed.
#   normal / improved       : as released, USE_IMPROVED_NODE_EXPANSION false / true
#   fixed_normal / _improved: the same without `static` on the triangle in Map::straightenATwoSegmentCurve
set -euo pipefail
src=$1 out=$2
mkdir -p "$out/bin"
for variant in normal improved fixed_normal fixed_improved; do
  dir="$out/src_$variant"
  cp -r "$src/cpp" "$dir"
  # CMakeLists.txt names the deleted solver.cpp and leaves out the new sparsity.cpp
  sed -i 's#./src/solver.cpp#./src/sparsity.cpp#' "$dir/CMakeLists.txt"
  case $variant in *improved)
    sed -i 's/USE_IMPROVED_NODE_EXPANSION false/USE_IMPROVED_NODE_EXPANSION true/' "$dir/include/sparsity.h"
    grep -q 'USE_IMPROVED_NODE_EXPANSION true' "$dir/include/sparsity.h" ;;
  esac
  case $variant in fixed_*)
    sed -i -E 's/static (double tri(_x|_y)?\[)/\1/' "$dir/src/map.cpp"
    test "$(diff "$src/cpp/src/map.cpp" "$dir/src/map.cpp" | grep -c '^>')" = 3 ;;
  esac
  cp "$src/docker/bench.cpp" "$dir/src/bench.cpp"
  printf 'add_executable(bench ./src/bench.cpp)\ntarget_link_libraries(bench seftpp_lib ${OpenCV_LIBS})\n' >> "$dir/CMakeLists.txt"
  cmake -S "$dir" -B "$dir/build" -DCMAKE_CXX_FLAGS="-include cmath"  # map.h lacks the include
  cmake --build "$dir/build" -j2
  cp "$dir/build/bench" "$out/bin/bench_$variant"
  cp "$dir/build/seftpp_main" "$out/bin/seftpp_main_$variant"
done
