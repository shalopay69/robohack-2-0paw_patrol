#!/bin/bash
set -e
: "${ROS_DOMAIN_ID:?Set the team ROS_DOMAIN_ID}"
source /opt/ros/humble/install/setup.bash
if [[ -f /opt/cyclonedds_ws/install/local_setup.bash ]]; then
  source /opt/cyclonedds_ws/install/local_setup.bash
fi
source /opt/side-camera/local_setup.bash
source /opt/task2-dds.sh
export LD_LIBRARY_PATH="/opt/UnitreecameraSDK/lib/arm64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec ros2 run paw_patrol_side_camera side_camera "$@"
