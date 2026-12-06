#!/bin/bash
set -e
: "${ROS_DOMAIN_ID:?Set the team ROS_DOMAIN_ID}"
source /opt/ros/humble/setup.bash
source /opt/ldlidar/local_setup.bash
source /opt/task2-dds.sh
export PYTHONPATH="/opt/task2:/opt/task2-python${PYTHONPATH:+:$PYTHONPATH}"
export OPENBLAS_NUM_THREADS=1
case "$1" in
    launch)
        shift
        exec ros2 launch /opt/task2/onsite/task2.launch.py "$@"
        ;;
    record)
        shift
        exec python3 -m onsite.task2_record "$@"
        ;;
    *)
        exec "$@"
        ;;
esac
