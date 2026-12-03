# Сравнение нижней лидарной одометрии

Одна запись двух LaserScan и `/odom` воспроизводится офлайн всеми методами.
GT интерполируется к времени пары сканов и используется только для оценки.
Общий ноль задаётся первой парой. Подгонка масштаба, поворота или траектории
по GT не выполняется. Входные пары расходятся по времени не более чем на 2 мс.

Методы:

- `rough`: существующий RoughLidarMapper из fliftbot_data_collect/live_mapping.py.
- `icp_scan_to_scan`: собственный ICP «точка–линия», предыдущий скан.
- `icp_local_10_scans`: тот же ICP с последними десятью сканами.
- `rf2o_left`, `rf2o_right`: архивная реализация MAPIR RF2O, каждый сканер отдельно.
- `rf2o_dual_experimental`: усреднение приращений RF2O в кадре робота.
  Это экспериментальное объединение двух коррелированных оценок,
  не штатный многолидарный RF2O и не статистически оптимальное слияние.

ICP — наша реализация, не библиотека CSM. Обработка объединённых точек
сохраняет реальные смещения обоих датчиков. RF2O работает с исходными
полярными сканами и установленными позами датчиков. У всех отфильтрованы
возвраты с корпуса. ICP и rough дополнительно получают одинаковое
пространственное прореживание до 4 см.

Реализация RF2O берётся из существующего архива workspace:
`tools/fliftbot_lidar_nav_archive/20261030/legacy_mapping/src/flifltbot/common/vendor/rf2o_laser_odometry`.
Её исходники и лицензия не меняются; C++ обёртка передаёт время скана и
пишет позу. Для сборки нужны ROS Humble, Eigen, CMake. Для Python нужны
системные numpy, scipy и matplotlib.

Запуск из каталога fliftbot_sim, терминал 1:

```bash
./sim.sh up room none
```

Терминал 2 — пассивная запись ручного заезда (в новом каталоге):

```bash
./scripts/lidar_benchmark/bench.sh record --binary-output ../ros-data/results/sim/my_lower_run/lidar_scans.bin --gt-output ../ros-data/results/sim/my_lower_run/gt_trajectory.csv --duration 120
```

Терминал 3 — управление:

```bash
./sim.sh teleop
```

Вместо teleop можно явно выбрать встроенный тестовый маршрут:

```bash
./scripts/lidar_benchmark/bench.sh record --binary-output ../ros-data/results/sim/my_auto_run/lidar_scans.bin --gt-output ../ros-data/results/sim/my_auto_run/gt_trajectory.csv --duration 42 --drive
```

`--drive` запускает короткий тест прямого/обратного хода и поворотов в room.
Для более длинного маршрута используйте `--scenario long --duration 78`.
При завершении издатель отправляет остановку и уничтожается. Не запускать
его одновременно с teleop. Без `--drive` запись полностью пассивна.

Сравнение после окончания записи, симулятор уже не нужен:

```bash
./scripts/lidar_benchmark/bench.sh compare ../ros-data/results/sim/my_lower_run/lidar_scans.bin --output ../ros-data/results/sim/my_lower_run/report
```

Команда сама собирает RF2O при первом запуске. Результаты: comparison.png,
summary.json, отдельные CSV с позами/ошибками всех методов,
icp_diagnostics.csv и логи RF2O. Время обработки — офлайн; RF2O включает
запуск процесса. Качество на одном коротком заезде не доказывает
устойчивость в длинных коридорах, среди людей или при потере видимости.

Исходный benchmark 2026-11-27:
`../ros-data/results/sim/lower_benchmark_20261127/run.jsonl` (legacy JSONL; new recordings use the binary format).

## Серия маршрутов BS

После запуска `./sim.sh up bs none --headless`:

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 /usr/bin/python3 scripts/lidar_benchmark/bs_suite.py --output ../ros-data/results/sim/bs_new_suite
```

Это активный тестовый водитель. Между маршрутами он устанавливает модель
в стартовую позу через `/world/bs/set_pose`, затем записывает фактическое
движение. Начальные 3 секунды стабилизации исключаются из сравнения.
Положение `/odom` используется водителем для выполнения маршрута,
но не подаётся ни в один алгоритм оценки лидарного движения.
В узких проходах возврат выполняется задним ходом. Шесть сценариев:
проход у оборудования, центральный проход, северный проход,
прямоугольник, зигзаг и полный оборот в обе стороны.

Запись `route.json` содержит достижение точек и итог `complete`, `stalled`
или `timeout`. Неуспешный тест нельзя называть пройденным маршрутом.
Для частичного запуска есть `--routes 04_rectangle 06_full_rotations`.
Запускайте водителя отдельно от teleop и других издателей `/cmd_vel`.

В другом терминале сравнение может обрабатывать завершённые записи:

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 /usr/bin/python3 scripts/lidar_benchmark/compare_bs_suite.py --suite ../ros-data/results/sim/bs_new_suite --wait
```

Для итоговых графиков `summarize_bs_suite.py` принимает `--suite` и
`--obstacles` (JSON с полигонами проекции коллизий сцены для фонового плана).
Алгоритмы не используют эти полигоны.
