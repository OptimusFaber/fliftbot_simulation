> Архив подробных сценариев. Актуальная точка входа — `../sim.sh`; границы
> пакетов и быстрый старт описаны в основном README.

# Flifltbot в Gazebo

Каталог содержит только симуляционный контур: запуск Gazebo, ROS↔Gazebo
bridge, проверку симуляции, запись датчиков и воспроизведение траекторий.

## Подготовка

```bash
./fliftbot_simulation/scripts/simulator/build.sh
```

Стереопара отключена; в стандартной симуляции работает только верхняя камера.

## Базовый запуск

Откройте отдельные терминалы:

```bash
# Терминал 1: симулятор и мир
./fliftbot_simulation/scripts/simulator/gazebo.sh warehouse 2d

# Терминал 2: ROS↔Gazebo bridge, TF и контроллер приводов
./fliftbot_simulation/scripts/simulator/bridges.sh

# Терминал 3: управление
./fliftbot_simulation/scripts/simulator/teleop.sh
```

Основные карты: `warehouse`, `room`, `bs`; для проверок есть
`test_polygon`. Калибровочные `loader_polygon` и `wheel_calibration`
доступны как экспериментальные миры. Верхний лидар — `2d`, `dephan` или
`pandar`.
Все карты хранятся по одному формату в [`simulation/maps`](../simulation/maps/README.md).
Частоты верхнего лидара и публикуемой encoder-одометрии выбираются при запуске
эксперимента (`10` или `20` Гц; DePHAN также `25` Гц):
(по умолчанию 10 Гц), например:

```bash
./fliftbot_simulation/scripts/simulator/gazebo.sh room 2d \
  --lidar-rate 20 --odom-rate 20
```

`gazebo.sh` сохраняет обе частоты в `ros-data/.runtime/simulation.env`, а
`bridges.sh` автоматически передаёт `ODOM_RATE` узлу
`rear_pivot_cmd_vel`. Внутреннее состояние интегрируется по каждому
`/joint_state`, но `/wheel_odometry` и `/wheel_encoder_odom` публикуются только
с выбранной частотой. Поэтому Cartographer получает 10 или 20 Гц, а не частоту
физического шага Gazebo (обычно 1000 Гц).

Для Pandar используется 900 горизонтальных отсчётов (0.4°) при 10 и 20 Гц.
Это осознанное ограничение симуляции: 1800×40 лучей сильно замедляли физику
в детальном мире `bs`. Таблица неравномерных вертикальных каналов Pandar40P
хранится в `simulation/models/flifltbot/pandar40p_calibration.json`. Для
сопоставления с реальной записью `room_pandar_run_130755` используйте 10 Гц:
реальный горизонт содержит около 1750 уникальных азимутов с шагом 0.2°
(около 3500 сохранённых точек из-за dual return). Gazebo выдаёт один return,
поэтому эквивалентная плотность симуляции — 1800 точек. Равномерная
вертикальная сетка симулятора содержит точный канал 0°; это соответствует
реальному горизонтальному каналу 13 (примерно −0.052°).

DePHAN M360 запускается отдельным профилем:

```bash
./fliftbot_simulation/scripts/simulator/gazebo.sh room dephan --lidar-rate 25
```

Профиль воспроизводит один горизонтальный слой: 2300 отсчётов на
360°, дальность 150 м. Точка выхода лучей в body frame:
`(x=1.37, y=+0.315, z=2.04)` м. Верхняя камера стоит на
`(x=1.08, y=-0.281, z=1.275)` м, то есть с противоположной стороны `Oy`.

## Replay реального GT-маршрута `room`

В пакет включён готовый трек из записи реального робота
`2026-09-01 18:28:26`: `data/real_room/nav_from_13801_enc.jsonl`.
В нём сохранены координаты `nav_x/nav_y/nav_dgr` (переведённые в систему
`real_room`) и feed-forward `enc_v/enc_dgr`; исходные видео, LiDAR и logger
для запуска replay не требуются.

Все найденные файлы траекторий собраны локально в `data/trajectories/`.
Телеметрические `encoder*.jsonl` и `odom*.jsonl` намеренно не дублируются:
это логи датчиков, а не траектории для replay.

Откройте три терминала из корня workspace:

```bash
# 1. Карта room и физическая модель робота
./fliftbot_simulation/scripts/simulator/gazebo.sh room 2d

# 2. ROS↔Gazebo bridge, odom/TF и контроллеры приводов
./fliftbot_simulation/scripts/simulator/bridges.sh

# 3. Replay GT (скорость из enc_v, безопасное слежение и докирование)
./fliftbot_simulation/scripts/mapping/replay_real_gt.sh
```

Скрипт перед стартом проверяет, что активна именно карта `room`, ставит робота
в начало трека и останавливает replay при уходе более чем на 0.35 м или при
заклинивании. Для другого совместимого JSONL можно передать путь первым
аргументом:

```bash
./fliftbot_simulation/scripts/mapping/replay_real_gt.sh /path/to/track.jsonl
```

Для экспериментов со сглаженным рулением есть отдельная версия, которая не
изменяет и не заменяет стабильный replay выше:

```bash
./fliftbot_simulation/scripts/mapping/replay_real_gt_fixed.sh
```

Она использует тот же GT-трек, dock-логику и ограничения безопасности.
Рулевая команда во время движения проходит через low-pass, deadband, подтверждение
смены стороны поворота и ограничитель скорости изменения угла. Неподвижный
разворот делается одним направлением сразу к конечному `nav_dgr` всего
неподвижного блока, поэтому промежуточные углы не вызывают короткого
обратного движения.
Скорость задаётся плавным пространственным профилем: до 0.45 м/с на прямой и
около 0.19 м/с на крутом повороте. В логах видны `smooth=1` и `vprof=...`.
Для движения мишень выбирается на 0.85 м вперёд по треку, а поперечная поправка
ограничена: fixed-replay не пытается отыграть каждую сантиметровую ошибку GT.

## Карта и запись

### Единая запись LiDAR, колеса и верхней камеры

После запуска Gazebo и `bridges.sh`:

```bash
# По умолчанию: колесо 20 Гц, камера 10 Гц; остановка Ctrl+C
./fliftbot_simulation/scripts/mapping/record_simulation_dataset.sh

# Явные частоты
./fliftbot_simulation/scripts/mapping/record_simulation_dataset.sh 20 10

# WHEEL_HZ CAMERA_HZ OUTPUT_DIR DURATION_S
./fliftbot_simulation/scripts/mapping/record_simulation_dataset.sh 20 10 /tmp/sim_run 60
```

Скрипт не читает `/odom` и `/cmd_vel`. Скорость и угол берутся из
`/wheel_odometry`, который формируется из измеренных Gazebo
`drive_wheel_joint.velocity` и `drive_steering_joint.position`.

Результат:

```text
ros-data/recordings/sim/YYYYMMDD/HHMMSS_LIDAR_SCENE/
├── recording_manifest.json
├── lidar/
│   ├── horizon/*.npz
│   ├── encoder.jsonl
│   ├── odom.json
│   └── lidar.config
└── camera/
    ├── nav_video.mp4
    ├── frame_timestamps.csv
    ├── wheel_encoder_data.csv
    ├── camera.json
    ├── camera_position.txt
    └── recording_metadata.json
```

`camera.json` вычисляется из фактических `width`, `height` и
`horizontal_fov` модели SDF. Текущая Gazebo-камера идеальная,
поэтому Brown-коэффициенты `k1..k3`, `p1`, `p2` равны нулю.
`camera_position.txt` также формируется из SDF: первая строка —
`x y z` в сантиметрах, вторая — `roll pitch yaw` в радианах.
Все timestamps — единое ROS/Gazebo simulation time из header сообщений.
`lidar/odom.json` — отдельный JSON с ground-truth pose, quaternion,
`roll/pitch/yaw` и velocities. Он заполняется только сообщениями
`nav_msgs/Odometry` из `/odom`; колёсные данные по-прежнему пишутся отдельно
в `encoder.jsonl` и `camera/wheel_encoder_data.csv`.

```bash
# Запись создаст:
# ../ros-data/recordings/sim/YYYYMMDD/HHMMSS_pandar40p_warehouse/
./fliftbot_simulation/scripts/mapping/drive_and_map.sh

# После остановки передайте полученный run-каталог:
./fliftbot_simulation/scripts/mapping/save_map.sh \
  ../ros-data/recordings/sim/YYYYMMDD/HHMMSS_pandar40p_warehouse
```

Для длинного прохода с повторными посещениями рядов используйте submap-метод:

```bash
./tools/fliftbot_lidar_nav_archive/20261030/legacy_mapping/scripts/mapping/map_build.sh \
  --run-dir ../ros-data/recordings/sim/YYYYMMDD/HHMMSS_pandar40p_warehouse \
  --method submap --source sim --cameras up
```

Он использует только `enc_v`, `enc_dgr` и LiDAR: маршрут делится
по пройденному расстоянию на локальные карты длиной 20 м с перекрытием 6 м.
Абсолютные координаты `/odom` в построение не передаются.

Во время записи энкодер сохраняется независимо от кадров LiDAR: `encoder.jsonl`
содержит измеренную скорость и угол колеса. Ground-truth `/odom` пишется
отдельно в `odom.json` и не используется для построения карты.

`drive_and_map.sh` запускает SLAM, RViz и запись лидаров/одометрии. Для быстрой
проверки транспорта и топиков используйте:

```bash
./fliftbot_simulation/scripts/tests/check.sh
```

## Cartographer 2D

Основной интерактивный pipeline этого пакета использует `slam_toolbox`. Профиль
Cartographer не дублируется здесь: он находится в архиве прежнего `fliftbot_mapping`
(`config/cartographer/fliftbot_2d.lua` и launch
`cartographer_mapping.launch.py`). Для запуска на живом симуляторе сначала
поднимите Gazebo и bridge как выше, затем выполните:

```bash
source /opt/ros/humble/setup.bash
source ./install/setup.bash
ros2 launch flifltbot cartographer_mapping.launch.py \
  use_sim_time:=true scan_topic:=/lidar_top/scan \
  odom_topic:=/wheel_encoder_odom
```

`/wheel_encoder_odom` — интегрированная по измеренным `joint_state` одометрия,
которую публикует `rear_pivot_cmd_vel`; `/odom` из Gazebo является только GT и
для Cartographer не используется. При необходимости проверьте наличие
зависимости `ros2 pkg prefix cartographer_ros`. Если пакет не установлен,
используйте штатный `drive_and_map.sh`/`slam_toolbox` или установите
`cartographer_ros` в ROS-дистрибутиве. Перед запуском полезно проверить:

```bash
ros2 topic echo /lidar_top/scan --once
ros2 topic echo /wheel_encoder_odom --once
ros2 topic echo /tf --once
```

Запись NPZ/энкодера и запуск Cartographer — независимые режимы: для сохранения
данных добавьте отдельным терминалом `collect_lidars.sh OUTPUT_DIR` либо
используйте `drive_and_map.sh`. Уже записанные JSONL/NPZ не превращаются
автоматически в ROS topics; для offline-файлов используйте pipeline
`fliftbot_mapping` или отдельный replay/conversion node.

## Основные каталоги

- `simulation/maps/<map_id>/manifest.yaml` и `world.sdf` — единый каталог карт Gazebo;
- `simulation/experiments/worlds` — калибровочные миры, не являющиеся картами;
- `simulation/models/flifltbot` — актуальная модель робота; верхний лидар
  выбирается между `lidar_top_2d.inc.sdf` и `lidar_top_pandar.inc.sdf`, нижние
  лидары 4A/4B остаются установленными в модели;
- `simulation/models` — модели паллет и окружения; `legacy/` и `snapshots/`
  оставлены только для воспроизводимости старых экспериментов;
- `simulation/launch` — launch-файлы с `use_sim_time=true`;
- `simulation/config/sim` — параметры SLAM и RViz-профили;
- `simulation/config/common` — общие паллеты, камеры и точки маршрутов;
- `data/trajectories` — входные JSONL-треки replay, `data/real_room` —
  канонический трек комнаты `real_room`;
- `scripts/mapping` — все команды запуска и записи симуляции;
- `scripts/simulator` — Gazebo, bridge, teleop и просмотр сенсоров;
- `../ros-data/recordings/sim` — исходные записи;
- `../ros-data/results/sim` — карты и результаты обработки.

Верхний 2D-лидар и Pandar включаются только через
`scripts/simulator/gazebo.sh`; не редактируйте сгенерированные
`simulation/models/.runtime/*` вручную. После смены мира/лидара перезапустите
Gazebo и bridge, чтобы `/clock`, topics и метаданные записи соответствовали
одной конфигурации.

Постобработка записи и построение глобальной карты выполняются соседним
`fliftbot_mapping`. Базовая симуляция больше не зависит от него; старые команды постобработки
в этом документе требуют отдельно установленного `fliftbot_mapping`.

## Торможение и задний ход

`/cmd_vel.linear.x = 0` означает торможение до нуля. Контроллер ограничивает
скорость параметром `deceleration_mps2`, не пересекает ноль и поэтому при
остановке или timeout команды не включает обратное вращение ведущего колеса.
Отрицательная скорость возможна только по явной команде
`/cmd_vel.linear.x < 0`: при смене направления контроллер сначала выдаёт
ровно нулевую скорость и лишь на следующем цикле начинает задний ход.

## Калибровка колёсной модели относительно Gazebo GT

Модель перемещается физическим ведущим колесом: `drive_steering_joint` задаёт
угол, `drive_wheel_joint` вращает колесо с контактом с полом.
`/wheel_odometry` формируется из измеренных position/velocity этих joint в
`/joint_state`, а не из `/cmd_vel`. Остановка самого колеса отражается в
симуляционном `enc_v/enc_dgr`; при буксовании энкодер, как и реальный датчик
вращения, продолжит показывать вращение. Расхождение с фактическим `/odom`
проверяется серией воспроизводимых манёвров.

Параметры модели соответствуют реальному роботу: диаметр ведущего рулевого
колеса 0.23 м, wheelbase 1.41 м, разгон 2 м/с², торможение 2.3 м/с² и
максимальная скорость изменения угла руля 60°/с. Соглашение production `src`:
`body_vx=-enc_v`, `enc_dgr=0` — колесо прямо, положительный угол — влево.

В отдельных терминалах запустите Gazebo и bridges:

```bash
./fliftbot_simulation/scripts/simulator/gazebo.sh warehouse 2d
./fliftbot_simulation/scripts/simulator/bridges.sh
```

Затем:

```bash
./fliftbot_simulation/scripts/tests/wheel_odometry_experiment.sh
```

Эксперимент выполняет проезд 5 м вперёд, 5 м назад и прямые/обратные дуги
длиной 2 м с `enc_dgr = ±15°, ±30°, ±45°, ±60°`. В `summary.json` сохраняются относительные
перемещения локальной интеграции `enc_v/enc_dgr`, GT `/odom`, ошибка позиции и
yaw. `/odom` не управляет движением и используется только при формировании
отчёта. Полные синхронизированные ряды находятся в `samples.jsonl`.

### Склад из видео

`./fliftbot_simulation/scripts/simulator/gazebo.sh bs pandar`

Склад 66 × 30 м по трём видео из `videos/` и плану коллеги: туалет,
12 сушилок, 6 буферов, статичные машины, колонны,
стеллажи, бумажные рулоны и плотные штабели палет с втулками в конце.
Начало съёмки и Fliftbot: (6, 9). Неподтверждённые детали отмечены в описании.
Просмотр без робота:
`./fliftbot_simulation/scripts/simulator/view_bs.sh`.
Описание, принятые размеры и план: [bs](../simulation/reference/bs/README.md).


Актуальный связанный pipeline: [simulation → map build → localization](../../fliftbot_lidar_nav/docs/pipeline.md).
Команды старого mapping выше являются историческими; рабочий mapper — fliftbot_map_build.
