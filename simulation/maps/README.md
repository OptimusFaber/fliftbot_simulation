# Карты симулятора

Все миры Gazebo и локальные модели находятся в этом каталоге. Вызов `./sim.sh up <имя>` выбирает сцену из таблицы ниже.

## Основные карты

| Карта | Превью | Назначение |
|---|---|---|
| BS (`bs`) | ![BS, вид Gazebo](bs/preview_v6.png) | Актуальная измеренная модель склада, 84 метки |
| BS v21 (`bs_v21`) | — | Вариант с новым намоточным станком и освобождённым северо-западным выходом, 84 метки |
| Room | ![Комната](room/previews/scene.png) | Измеренная комната для replay и тестов |
| Warehouse | ![Склад](warehouse/previews/top_scene.png) | Складская сцена OpenRobotics |
| Test polygon | ![Тестовый полигон](test_polygon/previews/scene.png) | Небольшая тестовая площадка |

`bs` — актуальная измеренная карта BS. `bs_new` — отдельная карта BS Hybrid v2 с новым намоточным станком. Старая реконструкция хранится отдельно и запускается как `bs_legacy`. Вариант `bs_new_workcell` основан на измеренной карте и добавляет производственный участок.

Другие превью BS: [вид сверху](bs/bs_new_top_view_metric.png), [сопоставление с реальными данными](bs/bs_new_vs_real_84_overlay.png), [положение по LiDAR](bs/bs_new_on_20261112_lidar.png).

## Запуск

```bash
./sim.sh up bs pandar
./sim.sh up bs_v21 pandar
./sim.sh up bs_legacy none
./sim.sh up room dephan_stick
./sim.sh up tver_agro rplidar_old
./sim.sh up test_polygon none --duration 5
```

Для `real_room` используется совместимое имя карты `room`. Сырые записи и результаты экспериментов хранятся отдельно в `../ros-data/recordings` и `../ros-data/results`.
