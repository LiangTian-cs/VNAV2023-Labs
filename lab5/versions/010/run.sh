#!/bin/bash
set -eo pipefail
source /root/autodl-tmp/vnav2023/scripts/activate_lab5.sh
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
python -u compare.py "$1"
