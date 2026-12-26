#!/bin/bash
set -eo pipefail
source /root/autodl-tmp/vnav2023/scripts/activate_lab5.sh
cd "$(dirname "$0")"
src=${OPENCV_XFEATURES_SRC:-/root/autodl-tmp/vnav2023/audit/lab5/ws/build/opencv3_catkin/opencv3_contrib_src/modules/xfeatures2d/src}
sha256sum -c - <<EOF
e6834ebc135ab43b0f8a4d79236c1892d7d48c4ea54392380e62366123024430  $src/surf.cpp
a8a16636e8d0365b73a39baaf4194c7523f1533c888ef2bcfc52b2b7713dde86  $src/surf.hpp
EOF
cat "$src/surf.cpp" surf_entry.inc | c++ -O2 -fPIC -std=c++17 -shared -I. -I"$src" -x c++ - -I"$VNAV_ENV/include/opencv4" -L"$VNAV_ENV/lib" -Wl,-rpath,"$VNAV_ENV/lib" -lopencv_xfeatures2d -lopencv_core -lopencv_imgproc -lopencv_features2d -o surf.so
