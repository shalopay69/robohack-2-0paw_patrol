#!/usr/bin/env bash
set -euo pipefail

world=$(realpath "${1:?Usage: bash onsite/run_arena.sh generated.world}")
[[ -f "$world" ]]
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
sim_image=${SIM_IMAGE:-registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0}
participant_image=${PARTICIPANT_IMAGE:-go1-participant:t5-local}
sim_name="go1-arena-sim-$$"
nav_name="go1-arena-nav-$$"
domain=166
dds_path=/home/ros/ros2_custom_config_setup/cyclonedds_local.xml
sim_id=
nav_id=

cleanup() {
    if [[ -n "$nav_id" ]]; then docker rm -f "$nav_id" >/dev/null 2>&1 || true; fi
    if [[ -n "$sim_id" ]]; then docker rm -f "$sim_id" >/dev/null 2>&1 || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

docker image inspect "$sim_image" "$participant_image" >/dev/null
sim_id=$(docker run --pull=never -d --name "$sim_name" --network none \
    -e ROS_DOMAIN_ID="$domain" -e ROS_LOCALHOST_ONLY=0 \
    -e GO1_DDS_LOCAL=1 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    -e CYCLONEDDS_URI="file://$dds_path" \
    --mount "type=bind,src=$world,dst=/practice.world,readonly" \
    "$sim_image" ros2 launch go1_simulation go1_simulation.launch.py \
    world:=/practice.world world_init_x:=0.50 world_init_y:=2.40 world_init_heading:=0.0 \
    gui:=false lockstep:=true lidar:=true rgbd_camera:=true unitree_cameras:=true)

if ! docker exec "$sim_id" /bin/bash -c '
    source /etc/go1_sim_env.sh
    timeout 160s ros2 topic echo --once --qos-durability transient_local /go1_ready std_msgs/msg/Bool
' | grep '^data: true' >/dev/null; then
    docker logs --tail 80 "$sim_id" >&2
    exit 1
fi

dds=$(docker exec "$sim_id" cat "$dds_path")
nav_id=$(docker run --pull=never -d --name "$nav_name" --network "container:$sim_id" \
    -e ROS_DOMAIN_ID="$domain" -e ROS_LOCALHOST_ONLY=0 \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e CYCLONEDDS_URI="$dds" \
    --mount "type=bind,src=$root/tests,dst=/practice-tests,readonly" \
    "$participant_image" T5)

printf 'Simulation ready. Run this in another terminal for the start-to-bowl test:\n'
printf 'docker exec %s /bin/bash -c %s\n' "$nav_name" \
    "'source /opt/ros/humble/setup.bash; exec python3 /practice-tests/check_t5_course.py --x 8.15 --y -1.75 --sim-limit 1200'"
printf 'Ctrl+C stops the arena. Simulator logs: docker logs -f %s\n' "$sim_name"
while [[ $(docker inspect -f '{{.State.Running}}' "$sim_id") == true ]] &&
      [[ $(docker inspect -f '{{.State.Running}}' "$nav_id") == true ]]; do
    sleep 2
done
docker logs --tail 80 "$sim_id" >&2
docker logs --tail 80 "$nav_id" >&2
exit 1
