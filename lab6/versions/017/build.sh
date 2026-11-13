#!/usr/bin/env bash
set -eo pipefail
source /root/autodl-tmp/vnav2023/scripts/activate_lab6.sh
HERE="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$HERE/workspace/src"
if [[ ! -e "$HERE/workspace/src/lab_6" ]]; then
  ln -s ../../lab_6 "$HERE/workspace/src/lab_6"
fi
cd "$HERE/workspace"
catkin config --extend "$VNAV_WS/devel" --cmake-args -DCMAKE_BUILD_TYPE=Release
catkin build lab_6 --no-deps -j4 -p1
