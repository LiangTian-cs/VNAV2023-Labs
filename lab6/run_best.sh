#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
exec bash "$HERE/versions/015/run.sh" --limit 0 "$@"
