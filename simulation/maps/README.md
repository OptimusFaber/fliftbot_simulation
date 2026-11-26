# Карты симулятора

Это единая точка хранения карт `fliftbot_sim`. Каждая карта имеет одинаковую
структуру:

```text
maps/<map_id>/
├── manifest.yaml       # id, название, тип и entrypoint
├── world.sdf          # мир Gazebo
├── previews/          # виды карты и сцены
└── navigation/        # опциональная утверждённая Nav2-карта
    ├── map.yaml       # стандартные metadata nav2_map_server
    └── map.pgm        # occupancy grid, указанный в map.yaml
```

Канонические `map_id`: `warehouse`, `room`, `bs`, `tver_agro`, `test_polygon`.
`real_room` принимается скриптом запуска только как обратно-совместимый alias.
Миры, которые не являются картами, лежат в `../experiments/worlds/`.
Сырые записи и все варианты SLAM не копируются сюда: они остаются в
`../../../ros-data/recordings` и `../../../ros-data/results`. В `navigation/` попадает только
явно выбранная как основная карта навигации.

`bs` содержит исправленную карту: 12 открытых печей, уточнённые стойла
и 155 меток.

| Карта | Вид сверху | Вид сверху с метками | Вид сцены |
|---|---|---|---|
| BS | [Gazebo](bs/previews/top_scene.png) · [план](bs/previews/plan.png) | [155 меток](bs/previews/top_markers.png) | [Gazebo](bs/previews/scene.png) |
| Тверь-Агро | [Gazebo](tver_agro/previews/top_scene.png) | [64 метки](tver_agro/previews/top_markers.png) | [Gazebo](tver_agro/previews/scene.png) |
| Room | [Gazebo](room/previews/top_scene.png) | — | [Gazebo](room/previews/scene.png) |
| Warehouse | [Gazebo](warehouse/previews/top_scene.png) | — | [Gazebo](warehouse/previews/scene.png) |
| Test polygon | [Gazebo](test_polygon/previews/top_scene.png) | — | [Gazebo](test_polygon/previews/scene.png) |

Кадры Gazebo сняты статическими камерами без управляемого робота. В виде BS
сверху крыша временно скрыта для обзора. Планы меток построены по координатам
SDF; на плане Тверь-Агро указаны внутренние идентификаторы, а цвета BS обозначают
высоту. Наложение на рисунок плана BS приблизительное.

Запуск:

```bash
./fliftbot_simulation/scripts/simulator/gazebo.sh --map warehouse --lidar 2d
./fliftbot_simulation/scripts/simulator/gazebo.sh --map room --lidar pandar
./fliftbot_simulation/scripts/simulator/gazebo.sh --map bs --lidar pandar
./fliftbot_simulation/scripts/simulator/gazebo.sh --map tver_agro --lidar 2d
./fliftbot_simulation/scripts/simulator/gazebo.sh --map test_polygon --lidar 2d
```
