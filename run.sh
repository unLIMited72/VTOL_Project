#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$ROOT/scripts/environment.sh"
case "${1:-e2e}" in
  e2e|check|--check|gui)
    export VTOL_WORLD_FILE="$(python3 "$ROOT/scripts/prepare_gazebo.py")"
    python3 "$ROOT/scripts/check_runtime.py"
    case "${1:-e2e}" in
      check|--check) exit 0 ;;
      gui) exec ros2 run test_gcs gcs_2d_map_node ;;
    esac
    exec python3 "$ROOT/scripts/manager.py" run e2e ;;
  status|stop) exec python3 "$ROOT/scripts/manager.py" "$1" ;;
  *) echo 'Usage: ./run.sh [e2e|check|gui|status|stop]' >&2; exit 2 ;;
esac
