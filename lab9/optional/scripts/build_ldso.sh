#!/usr/bin/env bash
# Build the pinned optional LDSO with existing isolated Lab9 dependencies.
set -euo pipefail
pkg_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
vnav_dir=${VNAV_ROOT:-/root/autodl-tmp/vnav2023}
source_dir="$vnav_dir/third_party/lab9/ldso/LDSO-code"
orb_prefix="$vnav_dir/lab9/prefixes/orbslam"
kimera_prefix="$vnav_dir/lab9/prefixes/kimera"
build_dir="$vnav_dir/lab9/build/optional-ldso"
patch_file="$pkg_dir/patches/001_compat_and_run_evidence.patch"
pinned_commit=9b0c48cfd3b3ee95a8dbf1aef2371ed4fca6f81a
if [ ! -d "$source_dir/.git" ]; then
  mkdir -p "$(dirname "$source_dir")"
  git -c http.version=HTTP/1.1 clone --filter=blob:none --no-checkout https://github.com/tum-vision/LDSO.git "$source_dir"
  git -C "$source_dir" sparse-checkout init --cone
  git -C "$source_dir" sparse-checkout set cmake examples include src thirdparty
  git -c http.version=HTTP/1.1 -C "$source_dir" checkout "$pinned_commit"
fi
[ "$(git -C "$source_dir" rev-parse HEAD)" = "$pinned_commit" ]
if ! git -C "$source_dir" apply --reverse --check "$patch_file" 2>/dev/null; then
  git -C "$source_dir" apply --check "$patch_file"
  git -C "$source_dir" apply "$patch_file"
fi
cmake -S "$source_dir/thirdparty/g2o" -B "$build_dir/g2o" -DEIGEN3_INCLUDE_DIR="$orb_prefix/include/eigen3"
cmake --build "$build_dir/g2o" -j4
cmake -S "$source_dir/thirdparty/DBoW3" -B "$source_dir/thirdparty/DBoW3/build" -DOpenCV_DIR="$orb_prefix/lib/cmake/opencv4"
cmake --build "$source_dir/thirdparty/DBoW3/build" -j4
cmake -S "$source_dir" -B "$build_dir/ldso" -DEIGEN3_INCLUDE_DIR="$orb_prefix/include/eigen3" -DOpenCV_DIR="$orb_prefix/lib/cmake/opencv4" -DPangolin_DIR="$orb_prefix/lib/cmake/Pangolin" -DGLOG_INCLUDE_DIR="$kimera_prefix/include" -DGLOG_LIBRARY="$kimera_prefix/lib/libglog.so"
cmake --build "$build_dir/ldso" --target run_dso_euroc -j4
g++ -std=c++11 "$pkg_dir/scripts/convert_vocab.cc" -I "$source_dir/thirdparty/DBoW3/src" -I "$orb_prefix/include/opencv4" -L "$source_dir/thirdparty/DBoW3/build/src" -lDBoW3 -Wl,-rpath,"$source_dir/thirdparty/DBoW3/build/src" -o "$build_dir/convert_vocab"
mkdir -p "$vnav_dir/lab9/assets/ldso"
vocab_file="$vnav_dir/lab9/assets/ldso/orbvoc.dbow3"
if [ ! -f "$vocab_file" ]; then
  "$build_dir/convert_vocab" "$vnav_dir/third_party/lab9/orbslam/ORB_SLAM3/Vocabulary/ORBvoc.txt" "$vocab_file"
fi
[ "$(git hash-object "$vocab_file")" = 04c01796f522839d953ad9c0a2aece8a5d5fd5b2 ]
printf 'LDSO build ready. Vocabulary: %s\n' "$vocab_file"
