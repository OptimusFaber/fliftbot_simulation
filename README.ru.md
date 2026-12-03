# fliftbot_sim

[English](README.md) | Русский

Пакет запускает симуляцию Fliftbot в Gazebo Fortress: модель робота, карты, датчики, управление, replay и запись синхронных данных.

![Геометрия робота из актуальной модели Gazebo SDF](preview/robot_geometry_from_sdf.png)

| Каталог | Назначение |
|---|---|
| `fliftbot_sim` | Симуляция робота, миры, датчики, teleop, replay и записи |
| `fliftbot_map_build` | Построение карт по записям |
| `fliftbot_lidar_nav` | Локализация по готовой карте |
| `DePHAN_LiDAR` | Драйвер и запись физического DePHAN |

## Установка и запуск

Проверенная среда: Ubuntu 22.04, ROS 2 Humble, Ignition Gazebo Fortress, системный Python 3.10 (`/usr/bin/python3`).

```bash
cd WORKSPACE/fliftbot_sim
source /opt/ros/humble/setup.bash
rosdep install --from-paths . --ignore-src -r -y --rosdistro humble
./sim.sh build

# Запустить измеренную карту BS с верхним лидаром Pandar
./sim.sh up bs pandar --headless

# Второй терминал: управление и проверка датчиков
./sim.sh teleop
./sim.sh check
```

`up` запускает мир, модель, ROS↔Gazebo bridge и контроллеры. Он ждёт сообщения `/clock`, `/odom`, нижних лидаров, камеры и колёсной одометрии; при ошибке выводит путь к логам. Ctrl+C завершает запущенные им процессы.

Другие примеры:

```bash
./sim.sh up warehouse rplidar_old
./sim.sh up bs_new rplidar
./sim.sh up room dephan_stick --lidar-rate 25
./sim.sh up test_polygon none --headless --duration 5
./sim.sh maps
./sim.sh help
```

`--duration` задаёт секунды реального времени после готовности. DePHAN поддерживает частоту 10/20/25 Гц, другие верхние лидары — 10/20 Гц. Камера и два нижних лидара включены во всех конфигурациях.

## Карты

| Имя запуска | Сцена | Описание |
|---|---|---|
| `bs` | [`simulation/maps/bs/world.sdf`](simulation/maps/bs/world.sdf) | Актуальная измеренная модель BS, 84 метки |
| `bs_new` | [`simulation/maps/bs_new/world.sdf`](simulation/maps/bs_new/world.sdf) | Новая карта BS Hybrid v2 с намоточным станком |
| `bs_v21` | [`simulation/maps/bs_v21/world.sdf`](simulation/maps/bs_v21/world.sdf) | Намоточный станок и свободный северо-западный выход, 84 метки |
| `bs_legacy` | [`simulation/maps/bs_legacy/world.sdf`](simulation/maps/bs_legacy/world.sdf) | Прежняя реконструкция BS из видео |
| `bs_new_workcell` | [`simulation/maps/bs_new_workcell/world.sdf`](simulation/maps/bs_new_workcell/world.sdf) | Версия с производственным участком |
| `warehouse` | `simulation/maps/warehouse/world.sdf` | Склад OpenRobotics |
| `room` | `simulation/maps/room/world.sdf` | Измеренная комната; `real_room` — совместимый alias |
| `tver_agro` | `simulation/maps/tver_agro/world.sdf` | Сцена Тверь-Агро с измеренными метками |
| `test_polygon` | `simulation/maps/test_polygon/world.sdf` | Тестовый полигон |

Карта `bs_new` запускается отдельно от измеренной карты `bs` и содержит новую геометрию BS Hybrid v2.

![Сцена склада BS в Gazebo](simulation/maps/bs/preview_v6.png)


Подробные превью и сведения о картах: [`simulation/maps/README.md`](simulation/maps/README.md). Источники внешних моделей перечислены в [`THIRD_PARTY.md`](THIRD_PARTY.md).

## Запись и replay

```bash
# WHEEL_HZ CAMERA_HZ [OUTPUT_DIR [DURATION_S]]
./sim.sh record 20 10 /tmp/sim_run 10

# Воспроизвести встроенную траекторию комнаты
./sim.sh replay
```

По умолчанию записи сохраняются в `../ros-data/recordings/sim/YYYYMMDD/HHMMSS_<lidar>_<scene>`. Формат включает lidar NPZ/JSONL, камеру, timestamps, колёсные данные, калибровку и `recording_manifest.json`. Время длительности — simulation time; GT `/odom` сохраняется отдельно.

`ROS_DATA_ROOT` меняет каталог записей и результатов; логи и состояние запуска находятся в `$ROS_DATA_ROOT/.runtime/`.

Данные симуляции можно импортировать в `fliftbot_map_build` через `src/map_build/import_sim_recording.py`. Полный путь от симуляции до локализации описан в [pipeline guide](../fliftbot_lidar_nav/docs/pipeline.md).
