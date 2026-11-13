#!/usr/bin/env bash
set -eo pipefail
source /root/autodl-tmp/vnav2023/scripts/activate_lab6.sh
export DISPLAY="${DISPLAY:-:99}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
HERE="$(cd "$(dirname "$0")" && pwd)"
exec python -u "$HERE/demo_viewer.py" "$@"
