# Карты симулятора

Все миры Gazebo и локальные модели находятся в этом каталоге. Вызов `./sim.sh up <имя>` выбирает сцену из таблицы ниже.

## Основные карты

| Карта | Превью | Назначение |
|---|---|---|
| BS (`bs`) | ![BS](bs/map_preview.png) | BS Hybrid v4.1 clean OBJ, 84 метки |
| Room | ![Комната](room/previews/scene.png) | Измеренная комната для replay и тестов |
| Warehouse | ![Склад](warehouse/previews/top_scene.png) | Складская сцена OpenRobotics |
| Test polygon | ![Тестовый полигон](test_polygon/previews/scene.png) | Небольшая тестовая площадка |

`bs` импортирована из `BS_Hybrid_v4_1_clean_OBJ_Gazebo.zip`.


## Запуск

```bash
./sim.sh up bs pandar
./sim.sh up room dephan_stick
./sim.sh up tver_agro rplidar_old
./sim.sh up test_polygon none --duration 5
```

Для `real_room` используется совместимое имя карты `room`. Сырые записи и результаты экспериментов хранятся отдельно в `../ros-data/recordings` и `../ros-data/results`.
