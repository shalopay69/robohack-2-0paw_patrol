# Задание №2 на физическом Go1

Головной Jetson ведёт LD19, RealSense, HighCmd FreeDog, одометрию Т4, SLAM,
AMCL и Nav2. Оба бортовых Jetson публикуют JPEG через один и тот же образ
UnitreeCameraSDK с разными параметрами. Ноутбук принимает данные для RViz2.
Параметры симуляционного запуска Т5 остаются доступны через обычный `T5`.

## Сборка ARM64

Выполняйте из корня проекта на машине с доступом к базовому образу организаторов,
репозиториям пакетов ROS 2 Humble и GitHub. Все три образа рассчитаны на ARM64.
Для зачёта присвойте им теги в командном пространстве Harbor. Образ боковой
камеры используется на обоих модулях.

```bash
BASE=registry.cookcloud.ru/base_images/ros2-base-humble-arm64:v1.0.1
docker build --platform linux/arm64 --build-arg BASE_IMAGE="$BASE" \
  -f onsite/Dockerfile -t go1-onsite-telemetry:latest .
docker build --platform linux/arm64 -f onsite/task2.Dockerfile -t paw-patrol/go1-task2:1 .
docker build --platform linux/arm64 --build-arg BASE_IMAGE="$BASE" \
  -f onsite/side-camera.Dockerfile -t paw-patrol/go1-side-camera:1 .
```

Для сети сохраняйте один командный `ROS_DOMAIN_ID`. На головном Jetson
проверяли `88`, а адрес `eth0` был `192.168.123.200`. Если VLAN режет multicast,
укажите в `DDS_PEERS` через запятую адреса других узлов, видимые через выбранные
интерфейсы. Включайте только интерфейсы, существующие на конкретном хосте.

## Датчики

Проверяйте на выделенном команде роботе. Пример для `dog_hat`.

```bash
export ROS_DOMAIN_ID=88
mkdir -p "$PWD/maps" "$PWD/bags"
docker run --rm --name paw-task2 --network host \
  -e ROS_DOMAIN_ID -e DDS_INTERFACES=eth0,wlan0 \
  --device /dev/ttyUSB0 --device /dev/video0 --device /dev/video1 --device /dev/video2 \
  --mount type=bind,src=/dev/bus/usb,dst=/dev/bus/usb \
  --device-cgroup-rule 'c 189:* rmw' \
  -v "$PWD/maps:/maps" -v "$PWD/bags:/bags" \
  paw-patrol/go1-task2:1 launch mode:=sensors lidar_port:=/dev/ttyUSB0
```

Перед выездом проверьте реальное имя последовательного порта, модель LD19 и
направление сканирования. `lidar_xyz` задаёт измеренный в метрах перенос
`trunk → base_scan`. Значение по умолчанию взято из симуляционного URDF.
Номера `/dev/video*` передавайте по фактическим устройствам D435.
Запуск `mode:=sensors` предназначен для проверки лидара и камер на месте.

На каждом из двух бортовых Jetson запустите соответствующий драйвер.
`device_index` выбирайте по местному номеру камеры и сверяйте сторону по кадру.

```bash
export ROS_DOMAIN_ID=88
SIDE=left
CAM_ID=0
docker run --rm --network host -e ROS_DOMAIN_ID -e DDS_INTERFACES=eth0 \
  -e DDS_PEERS=192.168.123.200 --device "/dev/video$CAM_ID" \
  paw-patrol/go1-side-camera:1 --ros-args \
  -r "__node:=go1_${SIDE}_camera" -p "side:=$SIDE" -p "device_index:=$CAM_ID"
```

На втором Jetson задайте `SIDE=right` и его `CAM_ID`. Бортовые камеры
публикуют `/left_camera/image/compressed` и `/right_camera/image/compressed`.
D435 публикует `/camera/color/image_raw/compressed`. Проверьте согласованность
часов всех трёх Jetson и появление реальных сообщений.

## Карта и проход

1. Повторите запуск головного образа с `launch mode:=mapping enable_motion:=true`
   в выделенный слот. Мост принимает `/cmd_vel`, передаёт команды штатной
   походке через FreeDog и публикует `/imu/data`. Движение разрешается при
   свежих командах, HighState и сканах. Во время ручного картирования используйте
   один источник `/cmd_vel`.
2. Сохраните карту командой
   `docker exec paw-task2 /task2-entrypoint ros2 run nav2_map_server map_saver_cli -f /maps/arena`.
3. Перезапустите головной образ с
   `launch mode:=navigation map_yaml:=/maps/arena.yaml enable_motion:=true`.
   AMCL использует сохранённую карту и начальную оценку из **2D Pose Estimate**.
   Чтобы автоматически обследовать середину, до попытки передайте
   `inspection_poses` как JSON-массив троек `[x,y,yaw]` в системе `map`.
   Координаты берутся с физической карты. Nav2 посетит их по одному запросу
   конечной цели, затем доведёт робота до этой цели.
4. Очистите список меток перед попыткой и запустите запись **до подачи цели**.

```bash
docker exec paw-task2 /task2-entrypoint ros2 service call /go1_t5_aruco/reset std_srvs/srv/Trigger '{}'
docker exec -it paw-task2 /task2-entrypoint record "/bags/task2-$(date +%Y%m%d-%H%M%S)"
```

5. Подайте одну конечную цель с ориентацией из RViz2. Когда робот остановится,
   завершите запись через Ctrl+C. Сохраните итоговый список меток из
   `/aruco/unique_ids` и проверьте число сообщений командой `ros2 bag info`.

Bag содержит `/cmd_vel`, `/tf`, `/tf_static`, `/odom`, `/imu/data`, `/scan`,
`/map`, `/t5_nav2/plan`, обе карты стоимости в `/t5_nav2`, три JPEG-потока
и оба топика ArUco. Этот каталог предназначен для сдачи в Nextcloud.

## Пульт наблюдения

На ноутбуке с ROS 2 Humble, Nav2 RViz plugins и OpenCV.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=88
source onsite/task2_dds.sh
python3 -m onsite.task2_view
```

В другом терминале того же домена и RMW откройте
`rviz2 -d onsite/task2.rviz`. Локальный декодер показывает три камеры через
`/task2_view/*`, а в зачётный bag идут исходные сжатые потоки.
