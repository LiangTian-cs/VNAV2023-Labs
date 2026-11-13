#!/usr/bin/env bash
set -eo pipefail
source /root/autodl-tmp/vnav2023/scripts/activate_lab6.sh
HERE="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$HERE/build"
c++ -std=c++14 -O2 -I"$VNAV_ENV/include/eigen3" -I"$HERE/lab5_frontend" \
 "$HERE/shared_frontend.cpp" "$HERE/lab5_frontend/sift_solution.cpp" \
 -o "$HERE/build/shared_frontend" $(pkg-config --cflags --libs roscpp cv_bridge message_filters opengv opencv4) \
 -Wl,-rpath,"$VNAV_WS/devel/.private/opengv/lib" -Wl,-rpath,"$VNAV_ENV/lib"
