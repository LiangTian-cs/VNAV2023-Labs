#!/usr/bin/env bash
set -eo pipefail
source /root/autodl-tmp/vnav2023/scripts/activate_lab6.sh
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/workspace/devel/setup.bash"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -u "$HERE/evaluate_office_ros.py" "$@"
