ARG BASE_IMAGE
FROM ${BASE_IMAGE}
RUN test "$(uname -m)" = aarch64 && python3 -c 'import sys; assert sys.version_info[:2] == (3, 10)' \
    && python3 -m pip install --no-cache-dir https://github.com/Urika000/free-dog-unitree-safety/releases/download/v0.1.0-beta.3/free_dog_unitree_safety-0.1.0b3-cp310-cp310-linux_aarch64.whl \
    && /bin/bash -c 'source /opt/ros/humble/setup.bash && python3 -c "import rclpy, robot_interface; from ucl.go1 import Go1Client; from sensor_msgs.msg import Imu, JointState"'
COPY onsite/telemetry.py /opt/onsite/telemetry.py
ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && exec python3 /opt/onsite/telemetry.py \"$@\"", "--"]
