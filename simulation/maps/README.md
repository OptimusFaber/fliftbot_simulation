# Карты симулятора

Это единая точка хранения карт `fliftbot_sim`. Каждая карта имеет одинаковую
структуру:

```text
maps/<map_id>/
├── manifest.yaml       # id, название, тип и entrypoint
├── world.sdf          # мир Gazebo
└── navigation/        # опциональная утверждённая Nav2-карта
    ├── map.yaml       # стандартные metadata nav2_map_server
    └── map.pgm        # occupancy grid, указанный в map.yaml
```

Канонические `map_id`: `warehouse`, `room`, `bs`, `test_polygon`.
`real_room` принимается скриптом запуска только как обратно-совместимый alias.
Миры, которые не являются картами, лежат в `../experiments/worlds/`.
Сырые записи и все варианты SLAM не копируются сюда: они остаются в
`../../../ros-data/recordings` и `../../../ros-data/results`. В `navigation/` попадает только
явно выбранная как основная карта навигации.

Запуск:

```bash
./fliftbot_simulation/scripts/simulator/gazebo.sh --map warehouse --lidar 2d
./fliftbot_simulation/scripts/simulator/gazebo.sh --map room --lidar pandar
./fliftbot_simulation/scripts/simulator/gazebo.sh --map bs --lidar pandar
./fliftbot_simulation/scripts/simulator/gazebo.sh --map test_polygon --lidar 2d
```
