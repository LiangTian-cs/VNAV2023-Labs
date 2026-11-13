#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
exec bash "$HERE/versions/019/run_demo.sh" "$@"
