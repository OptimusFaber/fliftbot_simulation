# Источники включённых ресурсов

Исходный Python/ROS-пакет объявляет MIT в `package.xml`. Это не меняет условия
сторонних ресурсов. Авторство моделей сохранено в их `model.config`.

| Локальная модель | Источник Fuel | Версия кэша |
|---|---|---|
| `warehouse` | https://fuel.gazebosim.org/1.0/OpenRobotics/models/warehouse | 5 |
| `cart_model_2` | https://fuel.gazebosim.org/1.0/MovAi/models/cart_model_2 | 2 |
| `pallet_box_mobile` | https://fuel.gazebosim.org/1.0/MovAi/models/pallet_box_mobile | 3 |
| `shelf_big` | https://fuel.gazebosim.org/1.0/MovAi/models/shelf_big | 2 |
| `shelf` | https://fuel.gazebosim.org/1.0/MovAi/models/shelf | 1 |
| `tugbot-charging-station` | https://fuel.gazebosim.org/1.0/MovAi/models/tugbot-charging-station | 2 |

Во всех шести `model.config` автор указан как Filipe Almeida (Mov.Ai).
`pallet_box_mobile` также использует `pallet.dae` и `Bois_palette.jpg` из
https://fuel.ignitionrobotics.org/1.0/MovAi/models/pallet (версия 2).
Их содержимое сохранено; сетевые URI в SDF заменены локальными путями.

`src/fliftbot_sim/support` — snapshot утилит прежнего
`fliftbot_mapping/src/flifltbot`: геометрия робота и комнаты, формат NPZ,
размещение записей и выбор источника. Пространство имён изменено для автономной
сборки. Константы геометрии и формат записи сохранены.

`scripts/simulator/tools/navigation_labels/{creator,hamming}.py` — существующий
генератор меток из `BitBucket/fliftbot_navigation/navigation_labels` этого
workspace, включённый для автономной генерации BS.
