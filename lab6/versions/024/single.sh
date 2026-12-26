set -eo pipefail
source /root/autodl-tmp/vnav2023/scripts/activate_lab6.sh
d=lab6/versions/024
c++ -std=c++14 -O2 -shared -fPIC -I"$VNAV_ENV/include/eigen3" "$d/single.cpp" -o "$d/single.so" $(pkg-config --cflags --libs opengv) -Wl,-rpath,"$VNAV_WS/devel/.private/opengv/lib" -Wl,-rpath,"$VNAV_ENV/lib"
python -u "$d/single.py"
