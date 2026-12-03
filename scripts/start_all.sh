#!/usr/bin/env bash
# Full hardware/voice/navigation/vision stack, idle until explicitly requested.
set -euo pipefail
ROBOT_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "$ROBOT_PROJECT_ROOT/scripts/robot.sh" start --motor --foxglove --restart "$@"
