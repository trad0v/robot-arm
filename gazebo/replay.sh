#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
source ./env.bash
exec /usr/bin/python3 replay.py "$@"
