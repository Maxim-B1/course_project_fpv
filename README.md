# Автономна місія БПЛА: варіант 27

Курсовий проєкт «Програмно-апаратне забезпечення систем рухомих об'єктів». Дрон у Gazebo злітає, будує карту за 2D LiDAR, проходить маршрут R13 за алгоритмом Weighted A*, об'їжджає перешкоди, що з'явилися в польоті, і сідає.

| Параметр варіанта | Значення |
|---|---|
| Маршрут | R13: (4,6; 0,8) → (7,0; -0,4) → (8,2; -1,1) → (6,4; 0,5) → (4,6; 1,4) |
| Алгоритм | C: Weighted A*, 8 сусідів, діагональна евристика, вага 1,5 |
| Безпечний відступ / швидкість | 0,8 м / 0,7 м/с |
| Досліджуваний параметр | безпечний відступ: 0,7; 0,8; 0,9 м |

Усі польоти виконуються лише в симуляторі.

## Вимоги

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic
- пакети `ros-jazzy-ros-gz`, `ros-jazzy-slam-toolbox`, `ros-jazzy-rviz2`
- [ArduPilot](https://github.com/ArduPilot/ardupilot), зібраний для SITL: `./waf configure --board sitl && ./waf copter`
- [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo), зібраний у каталозі `build`
- Python: `pymavlink`, `numpy`, `PyYAML`, `opencv-python`, `matplotlib`, `pytest`, `pytest-cov`

ArduPilot та ardupilot_gazebo очікуються в `~/ardupilot` і `~/ardupilot_gazebo`. Інші шляхи задаються змінними `ARDUPILOT_DIR` та `ARDUPILOT_GAZEBO_DIR`.

## Складання, запуск, зупинка

```bash
scripts/build.sh
scripts/run.sh T2                  # з вікном Gazebo
scripts/run.sh T4 rviz:=true       # додатково RViz
scripts/run.sh T5 gui:=false safe_distance:=0.9
scripts/stop.sh                    # або Ctrl+C
```

Після посадки система завершується сама.

| Сценарій | Зміст |
|---|---|
| T1 | перевірка готовності тем, сервісів і TF без зльоту |
| T2 | маршрут без додаткових перешкод |
| T3 | перешкоду створено до зльоту |
| T4 | перешкода з'являється в польоті |
| T5 | перешкода як у T3, змінюється `safe_distance` |

Перешкода в довільному місці під час польоту (координати світу Gazebo, старт дрона (0; 1,5)):

```bash
source install/setup.bash
ros2 run uav_mission add_obstacle 2.6 1.1
```

## Перевірка

```bash
scripts/test.sh                    # модульні тести з покриттям, симулятор не потрібен
scripts/experiments.sh 3           # T1-T4 і T5 по 3 повтори, потім таблиця та графіки
python3 scripts/analyze.py         # лише таблиця та графіки
```

Результати: `results/experiments.csv`, `results/summary_T5.csv`, `results/figures/`. Журнали кожного запуску (події, телеметрія, карта, шляхи) лежать у `results/runs/` і в репозиторій не потрапляють.

## Структура

| Модуль `src/uav_mission/uav_mission/` | Відповідальність |
|---|---|
| `autopilot_bridge.py`, `mavlink_client.py` | MAVLink ↔ ROS 2: `/odom`, TF, сервіси `/autopilot/*`, `/cmd_vel` |
| `mission_node.py` | вузол місії: теми, сервіси, TF |
| `mission_controller.py` | автомат станів, без залежності від ROS |
| `planner.py`, `smoothing.py`, `grid_map.py` | планування, згладжування, карта |
| `path_follower.py` | команди швидкості |
| `safety_monitor.py` | LiDAR, застарілі дані, блокування шляху |
| `metrics.py`, `run_recorder.py` | показники та журнали |
| `obstacle_spawner.py` | перешкоди сценаріїв |
| `snapshot_recorder.py` | знімки оглядової камери |

Параметри: `src/uav_mission/config/mission.yaml`. Новий маршрут чи сценарій додається там, без зміни коду. Алгоритм вибирається кодом A-D, новий реєструється в `ALGORITHMS` у `planner.py`.

## Знаки осей

У методичці x = x0 - Δx, y = y0 - Δy. Тут карта має орієнтацію ENU, а дрон стартує в (0; 1,5) і дивиться вздовж +x, де й лежить коридор; позаду нього стіна. Тому `axis_signs: [1, -1]`: x = x0 + Δx, y = y0 - Δy. Для іншого старту знаки змінюються в конфігурації.

## Запозичене

- модель дрона: `iris_with_gimbal` з ardupilot_gazebo (LGPL-3.0), підвіс замінено на LiDAR;
- світ `course_maze.sdf`: лабіринт із матеріалів курсу, додано дрон та оглядову камеру;
- `config/slam.yaml`: типова конфігурація slam_toolbox зі зміненими дальністю LiDAR і частотою додавання сканів.
