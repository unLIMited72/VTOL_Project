#!/usr/bin/env bash
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
export PROJECT_ROOT
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
unset BASH_ENV ENV PYTHONHOME V7_OVERLAY ROS_PACKAGE_PATH
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export ROS_DOMAIN_ID=25 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export VTOL_TERRAIN_PROFILE=alpine VTOL_FIXED_SCAN=1
source "$PROJECT_ROOT/config/fixed_e2e.env"
source /opt/ros/humble/setup.bash
if [[ ${FINAL_BUILD_ONLY:-0} != 1 ]]; then
  if [[ ! -f "$PROJECT_ROOT/ros2_ws/install/setup.bash" ]]; then
    echo 'ROS2 install missing. Run ./build.sh first.' >&2; return 1
  fi
  if [[ ! -f "$PROJECT_ROOT/ros2_ws/install/.workspace-root" ]] || [[ "$(cat "$PROJECT_ROOT/ros2_ws/install/.workspace-root")" != "$PROJECT_ROOT" ]]; then
    echo 'Workspace location changed. Run ./build.sh to rebuild for this location.' >&2; return 1
  fi
  source "$PROJECT_ROOT/ros2_ws/install/local_setup.bash"
fi
export VTOL_GAZEBO_ROOT="$PROJECT_ROOT/gazebo"
export GZ_SIM_RESOURCE_PATH="$PROJECT_ROOT/gazebo:$PROJECT_ROOT/gazebo/models"
export GZ_SIM_SYSTEM_PLUGIN_PATH=/usr/lib/x86_64-linux-gnu/gz-sim-8/plugins
unset IGN_GAZEBO_RESOURCE_PATH GAZEBO_MODEL_PATH GAZEBO_RESOURCE_PATH
export ROS_LOG_DIR="$PROJECT_ROOT/logs/ros" ROS_HOME="$PROJECT_ROOT/.runtime/ros"
export GZ_HOMEDIR="$PROJECT_ROOT/.runtime/gz" XDG_CACHE_HOME="$PROJECT_ROOT/.runtime/cache"
export TMPDIR="$PROJECT_ROOT/.runtime/tmp" PYTHONDONTWRITEBYTECODE=1
export WAIT_TIMEOUT_S=${WAIT_TIMEOUT_S:-120}
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME" "$GZ_HOMEDIR" "$XDG_CACHE_HOME" "$TMPDIR"
