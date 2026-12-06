#!/usr/bin/env bash
(
set -euo pipefail
cd "$HOME/pow_patrol"

sensors=paw-task2
sdk=paw-task2-survey-sdk
run="go1-task2-pult-survey-$(date -u +%Y%m%d-%H%M%SZ)-$$"
out="$PWD/bags/$run"
bag="$out/sensor-bag"
inside="/bags/$run"

if docker ps --format '{{.Names}}' | grep -Eq '^(team1-go1-head|paw-task2-mapping|paw-task2-survey-sdk)$'; then
    printf '%s\n' 'На Go1 запущен другой сеанс. Сначала останови робот и закончи тот сеанс.' >&2
    exit 1
fi

test -r "$PWD/record_task1_highstate.py"
docker inspect --format '{{json .Config.Cmd}}' "$sensors" | grep -Fq '"mode:=sensors"'
if ! docker ps --format '{{.Names}}' | grep -Fxq "$sensors"; then
    docker start "$sensors" >/dev/null
fi
mkdir -p "$out"

sensor_ros() {
    docker exec "$sensors" /task2-entrypoint "$@"
}

cleanup() {
    if [[ -s "$out/recorder.pid" ]]; then
        sensor_ros bash -c 'kill -INT "$(cat "$1")" 2>/dev/null || true' \
            bash "$inside/recorder.pid" || true
    fi
    for _ in {1..20}; do
        [[ -s "$bag/metadata.yaml" ]] && break
        sleep .25
    done
    if [[ -s "$bag/metadata.yaml" ]]; then
        sensor_ros timeout 8 ros2 bag info "$inside/sensor-bag" > "$out/bag-info.txt" || true
        tar --exclude=recorder.pid -C "$PWD/bags" -czf "$out.tar.gz" "$run"
        printf 'Архив: %s.tar.gz\n' "$out"
    else
        printf 'Файлы записи: %s\n' "$out"
    fi
}
trap cleanup EXIT
trap 'exit 130' INT

sensor_ros timeout 12 ros2 service call /go1_t5_aruco/reset std_srvs/srv/Trigger '{}' \
    > "$out/aruco-reset.log"
grep -q 'success=True' "$out/aruco-reset.log"

docker exec -d "$sensors" /task2-entrypoint bash -c '
    echo $$ > "$1"
    exec ros2 bag record -s sqlite3 --max-cache-size 0 -o "$2" \
        /scan /tf_static /camera/color/image_raw/compressed /camera/color/camera_info \
        /left_camera/image/compressed /right_camera/image/compressed \
        /aruco/detections /aruco/unique_ids
' bash "$inside/recorder.pid" "$inside/sensor-bag"

printf '%s\n' 'Проверяю запись лидара и JPEG перед стартом.'
python3 - "$bag/sensor-bag_0.db3" <<'PY'
import sqlite3
import sys
import time

front = "/camera/color/image_raw/compressed"
side = ("/left_camera/image/compressed", "/right_camera/image/compressed")
deadline = time.monotonic() + 15
while time.monotonic() < deadline:
    try:
        with sqlite3.connect("file:" + sys.argv[1] + "?mode=ro", uri=True) as db:
            counts = dict(db.execute("""
                SELECT topics.name, COUNT(messages.id)
                FROM topics LEFT JOIN messages ON messages.topic_id = topics.id
                GROUP BY topics.id
            """))
        if counts.get("/scan", 0) >= 5 and counts.get(front, 0) >= 5:
            print("Лидар и RealSense пишутся. Боковые кадры:",
                  ", ".join("{}={}".format(t, counts.get(t, 0)) for t in side))
            break
    except sqlite3.Error:
        pass
    time.sleep(.25)
else:
    sys.exit("СТАРТА НЕТ: в ROS bag не поступают лидар и передняя камера.")
PY

printf '%s\n' 'Дождись МОЖНО НАЧИНАТЬ. Веди Go1 штатным пультом. После остановки нажми Enter.'
docker run --rm -it --name "$sdk" --network host \
    -v "$PWD/record_task1_highstate.py:/record.py:ro" -v "$out:/capture" \
    --entrypoint python3 go1-onsite-telemetry -u /record.py \
    --manual-pass --until-enter --enable-motion --output /capture/highstate.jsonl \
    | tee "$out/highstate.log"

sensor_ros timeout 6 ros2 topic echo /aruco/unique_ids --once \
    --qos-durability transient_local | tee "$out/aruco.yaml" || true
)
