# fliftbot_sim

Единый каталог симуляции Fliftbot: Gazebo Fortress, модель робота, все миры,
ROS↔Gazebo bridge, управление, replay и синхронная запись датчиков.
Базовый запуск самодостаточен: соседние проекты и локальный Fuel-кэш не нужны.

| Каталог | Ответственность |
|---|---|
| `fliftbot_sim` | Робот в симуляции, миры, датчики, teleop, replay и симуляционные записи |
| `fliftbot_map_build` | Офлайн-построение карты из записей |
| `fliftbot_lidar_nav` | Локализация по готовой карте, ROS/CSV/ContinuousNav |
| `DePHAN_LiDAR` | Драйвер и запись физического DePHAN |

`fliftbot_sim` — сохранённое имя установленного ROS-пакета. Физическая запись
и live-локализация остаются в соответствующих драйверах и проектах.

## Установка и запуск

Проверенная среда: Ubuntu 22.04, ROS 2 Humble, Ignition Gazebo Fortress,
системный Python 3.10 (`/usr/bin/python3`). GPU-датчикам нужен работающий
рендеринг и драйвер, включая запуск сервера через `--headless`.

Клонируйте репозиторий как `WORKSPACE/fliftbot_sim`. Сборочные каталоги
создаются рядом: `WORKSPACE/{build,install,log}`.

```bash
cd WORKSPACE/fliftbot_simulation
source /opt/ros/humble/setup.bash
# rosdep должен быть установлен и инициализирован в системе
rosdep install --from-paths . --ignore-src -r -y --rosdistro humble
./sim.sh build
./sim.sh verify

# Терминал 1: мир, робот, bridge и контроллеры одной командой
./sim.sh up room dephan --lidar-rate 25 --odom-rate 20

# Терминал 2: управление
./sim.sh teleop

# Терминал 3: проверка живых датчиков
./sim.sh check
```

`up` ждёт как минимум двух разных simulation timestamps на `/clock`, `/odom`,
`/lidar_top/scan`, `/camera_up/image`, `/wheel_odometry` и `/wheel_encoder_odom`.
При ошибке возвращает ненулевой код и путь к логам. Ctrl+C завершает запущенные
им процессы Gazebo и ROS. Повторный `up` для того же каталога данных отклоняется.

```bash
./sim.sh up warehouse 2d
./sim.sh up bs pandar --headless
./sim.sh up test_polygon 2d --headless --duration 5
./sim.sh maps
./sim.sh help
```

`--duration` у `up` задаёт секунды **wall time после готовности** для smoke-проверки.
Частоты лидара: 10/20 Гц; 25 Гц только для DePHAN. Колёсная одометрия: 10/20 Гц.
По умолчанию: `warehouse`, `2d`, лидар 10 Гц, одометрия 20 Гц.

Прежние команды `scripts/simulator/{gazebo,bridges,teleop}.sh` сохранены для
раздельного запуска. После смены мира или лидара перезапустите симуляцию и bridge.

## Все карты и данные

| Мир | Назначение | Файл |
|---|---|---|
| `warehouse` | Склад с моделями OpenRobotics/MovAi | `simulation/maps/warehouse/world.sdf` |
| `room` | Измеренная комната; alias `real_room` | `simulation/maps/room/world.sdf` |
| `bs` | Исправленная карта BS, 12 открытых печей, 6 стоек и 155 меток | `simulation/maps/bs/world.sdf` |
| `tver_agro` | Тверь-Агро, карта по плану и видео с измеренными потолочными метками | `simulation/maps/tver_agro/world.sdf` |
| `test_polygon` | Тестовый полигон | `simulation/maps/test_polygon/world.sdf` |
| `loader_polygon` | Калибровочный мир | `simulation/experiments/worlds/loader_polygon.sdf` |
| `wheel_calibration` | Проверка колёсной модели | `simulation/experiments/worlds/wheel_calibration.sdf` |

Запуск карты: `./sim.sh gazebo tver_agro 2d`. Её координатный ноль находится в
центре плана; X направлен вправо, Y вверх. 64 потолочные метки добавлены по
измеренным координатам из `simulation/maps/tver_agro/markers_labels2coords.json`
(x/y/h в сантиметрах). Их процедурные визуальные текстуры предназначены для
симуляции и не являются восстановленными оригинальными кодами.

Миры, локальные модели, meshes, текстуры и трек для replay включены в пакет.
Шесть моделей из Fuel включены обычными файлами;
абсолютных ссылок на `~/.ignition` нет. Источники перечислены в
[`THIRD_PARTY.md`](THIRD_PARTY.md). Подробный каталог —
[`simulation/maps/README.md`](simulation/maps/README.md).

155 меток и их коды, координаты и высоты сохранены в
`simulation/config/bs_markers.yaml`; новая сцена сохраняет их позиции.
Исправленный план BS взят из `bs_corrected_current_map.zip`; превью сохранено в
[`simulation/maps/bs/previews/plan.png`](simulation/maps/bs/previews/plan.png).
Высоты меток — 7.08 м, 3.7 м и 2.75 м по группам из ТЗ.

Сырые записи и результаты других проектов остаются в `../ros-data`;
они не являются мирами Gazebo и не включаются в Git.
Утверждённых Nav2-карт в `simulation/maps/*/navigation` сейчас нет.

## Запись и replay

После `up`, в другом терминале:

```bash
# WHEEL_HZ CAMERA_HZ [OUTPUT_DIR [DURATION_S]]
./sim.sh record 20 10 /tmp/sim_run 10

# Для room: готовый GT-трек включён в репозиторий
./sim.sh replay
```

Запись: `lidar/horizon/*.npz`, `lidar/encoder.jsonl`, `lidar/odom.json`,
`lidar/lidar.config`; `camera/nav_video.mp4`, timestamps, колёсные данные и
калибровка; общий `recording_manifest.json`. Длительность записи измеряется
в **simulation time**. Колёсные данные берутся из измеренных joint state,
GT `/odom` сохраняется отдельно.

По умолчанию: `../ros-data/recordings/sim/YYYYMMDD/HHMMSS_LIDAR_SCENE`.
Переопределение для всех команд: `export ROS_DATA_ROOT=/path/to/ros-data`.
Логи `up` и активный профиль: `$ROS_DATA_ROOT/.runtime/`.

Симуляционные NPZ/JSONL передаются в `fliftbot_map_build` через
`src/map_build/import_sim_recording.py`. Новые записи также содержат
component-config LiDAR и `lidar/liftbot.config` с wheelbase и соглашением руля.
GT `/odom` остаётся отдельным файлом и при импорте исключается.

Готовый deploy-каталог mapper принимает `fliftbot_lidar_nav/nav.sh`:
`check-map`, `localize-recording` для NPZ и `sim` для live-топиков симулятора.
Live-локализация использует измеренную `/wheel_encoder_odom`, `/lidar_top/scan`,
`/clock` и собственное TF-дерево; глобальный `/odom` симулятора не используется.
Полные команды: **[simulation → map build → localization](../fliftbot_lidar_nav/docs/pipeline.md)**.

## Проверки и GitHub

```bash
./sim.sh verify
./sim.sh build
./sim.sh up room dephan --headless --lidar-rate 25 --duration 3
```

`verify` проверяет контрольные суммы миров, моделей и трека,
локальные URI и COLLADA-текстуры, Python/Bash-синтаксис, установку ресурсов
через setuptools и регрессионные тесты кинематики, торможения, replay и датчиков.
Тот же offline-набор выполняется GitHub Actions. Для него достаточно
`python3-{numpy,yaml,opencv,pytest,setuptools}`; ROS не требуется.

Сборочные выходы, runtime-модели, видео новых запусков и записи исключены
через `.gitignore`. Репозиторий публикуется отдельно от общего workspace;
`origin` настроен на `OptimusFaber/fliftbot_simulation`.
