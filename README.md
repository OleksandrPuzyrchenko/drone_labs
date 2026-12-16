# Курсовий проєкт: Автономне керування БПЛА у лабіринті (Варіант 18)

Система автономного польоту БПЛА у **Ignition Gazebo + ArduPilot SITL + ROS 2 Humble** на базі лабіринту з **Gazebo Fuel (`maze_model_rs`)**, із 2D LiDAR картографуванням, плануванням маршруту **Dijkstra (8-зв'язна сітка)**, налаштовуваним згладжуванням, обходом статичної перешкоди та автоматичним випадковим спавном динамічної перешкоди під час польоту.

---

## 1. Параметри Варіанта 18 та лабіринт

- **Карта лабіринту:** модель Gazebo Fuel `ahmetraufoktay/models/maze_model_rs/3` ([models/maze_fuel/model.sdf](src/fpv_course_project/models/maze_fuel/model.sdf)):
  - Повернута на `+90°` (`pose: -2.21 -6.57 0 0 0 1.5707963`), щоб і `S → P1`, і `P1 → P2` обходили внутрішні стіни лабіринту, а `P2 → P3 → P4 → P5` проходили в центральній частині лабіринту.
  - Масштабована рівномірно у `1.5×`, оскільки в оригінальному масштабі (`1.0×`) стіни мали висоту лише `1.48 м` та вузькі коридори `1.4–1.8 м` для наземного робота. При `1.5×` висота стін становить **`2.22 м`** (висота польоту `1.1 м`, LiDAR на `1.18 м` — рівно по середині висоти стін), ширина коридорів `1.93–2.7 м`, а **усі 5 оригінальних точок R04 мають запас `>= 0.72 м` до стін** без потреби зміщувати координати.
- **Маршрут R04:** `(5.8; 0.8) → (8.2; 0.2) → (7.0; -0.8) → (5.2; -0.1) → (4.0; 0.8)` (`x_target = x0 - Δx`, `y_target = y0 - Δy`)
- **Алгоритм планування (D):** Dijkstra, 8-зв'язна сітка (`h(n) = 0`, орт. `1`, діаг. `√2`, заборона corner-cutting)
- **Безпечний відступ:** `0.50 м` | **Гранична швидкість:** `0.70 м/с` | **Допуск точки:** `0.20 м`
- **Досліджуваний параметр:** згладжування маршруту (`none`, `one_iteration`, `until_converged`)

---

## 2. ООП-архітектура

| Файл | Клас / Відповідальність |
|---|---|
| `geometry.py` | Базові структури `Point2D`, `GridCell`, `Pose3D`, `VelocityCommand` та 2D-геометрія |
| `flight_state.py` | `FlightState(Enum)` — стани скінченного автомата місії |
| `grid_map.py` | `GridMap` — перетворення координат (фор. 5–6), інфляція `0.5 м`, supercover LOS |
| `raycasting_mapper.py` | `RaycastingMapper` — 2D log-odds LiDAR картографування (SLAM) |
| `planner.py` | `BasePlanner` та `DijkstraPlanner` (алгоритм D) |
| `path_smoother.py` | `PathSmoother` — 3 режими згладжування маршруту (Варіант 18) |
| `mission_manager.py` | `MissionManager` — маршрут R04, формули (3)–(4), похибка (фор. 8) |
| `path_follower.py` | `PathFollower` — рух за шляхом `<= 0.7 м/с`, гальмування на поворотах і біля точок |
| `obstacle_monitor.py` | `ObstacleMonitor` — контроль LiDAR (FR-10) та оновленої карти |
| `safety_monitor.py` | `SafetyMonitor` — усі 7 перевірок помилок і тайм-аутів з п. 8.5 |
| `dynamic_obstacle_spawner.py` | `DynamicObstacleSelector` + `GazeboObstacleSpawner` — автоматичний випадковий спавн перешкоди на дослідженому шляху дрона (не на стіні, не на дроні, не на точці, без перекриття всіх проходів) |
| `mission_logger.py` | `MissionLogger` — збір усіх 12 метрик Таблиці 7 (JSON + CSV + звіт) |
| `mapper_node.py` | `MapperNode` — ROS 2 вузол `/map` та TF (`map → odom → base_link → lidar_link`) |
| `mission_node.py` | `MissionNode` — головний ROS 2 вузол координації місії |

---

## 3. Вимоги, складання та автоматизовані модульні тести

**Системні вимоги:** Ubuntu 22.04, ROS 2 Humble (`ros_gz_bridge`, `tf2_ros`, `rviz2`), Ignition Gazebo Fortress (`ign-gazebo6`), ArduPilot SITL (`~/ardupilot`) + `ardupilot_gazebo` (`~/ardupilot_gazebo`), `MicroXRCEAgent`, Python 3.10+ (`PyYAML`, `matplotlib`, `pytest`, `pytest-cov`).

> Якщо репозиторій склоновано на нову машину, переконайтеся, що `ardupilot_msgs` підключено в `src/`:
> `ln -s "${ARDUPILOT_DIR:-$HOME/ardupilot}/Tools/ros2/ardupilot_msgs" src/ardupilot_msgs`

```bash
cd ~/fpv_labs
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select ardupilot_msgs fpv_course_project
source install/setup.bash

# Автоматизовані модульні тести + покриття коду (без симулятора):
./scripts/run_tests.sh
```

### Перевірка готовності інфраструктури (сценарій T1)
```bash
# Після запуску ./scripts/start_course_sim.sh maze (через 15–20 с):
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 topic list | grep -E "odometry|scan|/ap/v1/status"
ros2 service list | grep -E "prearm_check|mode_switch|arm_motors|takeoff"
ign service -l | grep course_project_world/create
```

---

## 4. Два польоти для відео

### Відео — Політ 1: Проходження лабіринту R04 (без додаткових перешкод)
```bash
# Термінал 1 (чистий Fuel-лабіринт course_fuel_maze.sdf):
./scripts/start_course_sim.sh maze

# Термінал 2 (після запуску Gazebo та EKF):
./scripts/run_mission.sh scenario_name:=Flight1_maze_only

# Термінал 3 (RViz2 для наочності карти й шляху):
source /opt/ros/humble/setup.bash && DISPLAY="${DISPLAY:-:0}" rviz2 -d ~/fpv_labs/src/fpv_course_project/config/mission_view.rviz
```

### Відео — Політ 2: Лабіринт + статична перешкода + авто-спавн динамічної перешкоди
```bash
./scripts/stop_course_sim.sh

# Термінал 1 (Fuel-лабіринт + помаранчева статична перешкода в (0.65, 1.05)):
./scripts/start_course_sim.sh obstacles

# Термінал 2 (червона динамічна перешкода спавниться сама у випадковій валідній точці на шляху):
./scripts/run_mission.sh scenario_name:=Flight2_static_and_dynamic auto_spawn_dynamic_obstacle:=true
```

---

## 5. Експерименти T5 (дослідження згладжування) і ручний спавн

```bash
# Перед кожним запуском перезапускати симулятор: ./scripts/start_course_sim.sh obstacles
./scripts/run_mission.sh smoothing_mode:=none scenario_name:=T5_none
./scripts/run_mission.sh smoothing_mode:=one_iteration scenario_name:=T5_one_iter
./scripts/run_mission.sh smoothing_mode:=until_converged scenario_name:=T5_converged

# Таблиця (Markdown) + графіки (PNG) для пояснювальної записки:
python3 scripts/analyze_experiments.py results/

# Ручний спавн перешкоди:
./scripts/spawn_obstacle.sh -3.15 -2.21 dynamic_defense_1 0.50 0.50 2.3

# Зупинка симулятора:
./scripts/stop_course_sim.sh
```

---


## 6. Використані джерела та запозичення

- **Лабіринт (`models/maze_fuel/media/maze.dae`):** модель Gazebo Fuel [`ahmetraufoktay/models/maze_model_rs/3`](https://fuel.gazebosim.org/1.0/ahmetraufoktay/models/maze_model_rs/3), локально збережена та масштабована `1.5×`.
- **Модель БПЛА (`models/iris_with_lidar`):** адаптація `iris_with_standoffs` з [`ArduPilot/ardupilot_gazebo`](https://github.com/ArduPilot/ardupilot_gazebo) з доданими 2D LiDAR (`gpu_lidar`) та `OdometryPublisher`.
- **Інтерфейс до польотного контролера:** [`ardupilot_msgs` / ArduPilot ROS 2 DDS](https://ardupilot.org/dev/docs/ros2.html).
- Алгоритм Дейкстри, побудова карти за променями LiDAR (Bresenham, log-odds) та згладжування шляху реалізовані самостійно.


## 6. Використані джерела та запозичення

- **Лабіринт (`models/maze_fuel/media/maze.dae`):** модель Gazebo Fuel [`ahmetraufoktay/models/maze_model_rs/3`](https://fuel.gazebosim.org/1.0/ahmetraufoktay/models/maze_model_rs/3), локально збережена та масштабована `1.5×`.
- **Модель БПЛА (`models/iris_with_lidar`):** адаптація `iris_with_standoffs` з [`ArduPilot/ardupilot_gazebo`](https://github.com/ArduPilot/ardupilot_gazebo) з доданими 2D LiDAR (`gpu_lidar`) та `OdometryPublisher`.
- **Інтерфейс до польотного контролера:** [`ardupilot_msgs` / ArduPilot ROS 2 DDS](https://ardupilot.org/dev/docs/ros2.html).