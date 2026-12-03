Карта склада BS — переносимый комплект для Gazebo

В комплект входит актуальный world.sdf с расстановкой объектов и 84 метками, включая текстуры/геометрию меток, локальные меши карты и модель робота flifltbot.

Запуск (Linux, Ignition Gazebo Fortress):
  1. Распакуйте архив.
  2. Перейдите в каталог BS_map_bs_portable.
  3. Выполните: ./OPEN_MAP.sh

Скрипт добавляет локальный каталог models в пути поиска моделей и запускает world.sdf. Если у файла потерялся executable-bit: bash OPEN_MAP.sh.

Нужна установленная совместимая версия Ignition Gazebo (Fortress; в world используются ignition-gazebo system plugins). Архив включает геометрию/модель робота, но не устанавливает сам Gazebo, ROS 2 или бинарные плагины системы.

Метки: исходные координаты — labels2coords.json; соответствие кодов маркеров — marker_code_mapping.json. Материалы и PNG-текстуры меток находятся в models/bs_new_metric_assets/meshes/marker_quads/.
