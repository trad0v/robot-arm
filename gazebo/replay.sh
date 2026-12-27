#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
source ./env.bash
# After a pick the hand still holds the part, and the next replay would begin by dropping it.
# So put it back first, to its place in arm.sdf. If no simulation is running, replay.py says so.
gz service -s /world/bench/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
    --req 'name: "test_piece", position: {x: 0.25, y: 0.05, z: 0.01755}' > /dev/null 2>&1 || true
exec /usr/bin/python3 replay.py "$@"
