# Автономна навігація БпЛА в Gazebo Sim (ArduPilot SITL + ROS 2)

Курсовий проєкт з дисципліни «Програмно-апаратне забезпечення систем рухомих об'єктів».
Система автоматично злітає, будує 2D-карту за LiDAR (SLAM), планує шлях алгоритмом A\*,
проходить маршрут із п'яти контрольних точок, перебудовує шлях після появи нової
перешкоди та виконує автоматичну посадку. Усі польоти виконуються лише в симуляції.

## Індивідуальний варіант 50

| Параметр | Значення |
|---|---|
| Базовий маршрут | R08: (5,8; 1,4) → (8,2; 0,5) → (7,0; −0,4) → (5,2; −1,1) → (4,0; −0,1) |
| Алгоритм | B: A\*, діагональна евристика, 8 сусідів, вага h = 1,0 |
| Безпечний відступ | 0,5 м |
| Гранична швидкість | 0,7 м/с |
| Допуск досягнення точки | 0,20 м |
| Згладжування | до припинення змін |
| Досліджуваний параметр | базовий безпечний відступ: 0,4 / 0,5 / 0,6 м |

Абсолютні цілі: `x_target = x0 − Δx`, `y_target = y0 − Δy` (формули 3 і 4 методички).

## Вимоги

- Ubuntu 22.04 (у тому числі WSL2) з ROS 2 Humble;
- Gazebo Harmonic і ArduPilot SITL з пакетами `ardupilot_gz` (робочий простір `~/ardu_ws`,
  змінна `ARDU_WS`); див. https://ardupilot.org/dev/docs/ros2-gazebo.html;
- `ros-humble-slam-toolbox`;
- Python 3.10, `numpy`, `pyyaml`, `pytest`, `pytest-cov`, `matplotlib` (для аналізу).

## Структура

```
src/uav_nav/
  uav_nav/core/    чиста логіка без ROS: карта, планувальники, шлях, безпека, метрики
  uav_nav/ros/     обгортки: поза (TF), сервіси ArduPilot, теми
  uav_nav/nodes/   вузли: mission_manager, planner_node, path_follower, safety_monitor,
                   pose_publisher, metrics_logger, obstacle_injector
  config/          params.yaml, slam.yaml, route_R08.yaml, scenarios/*.yaml
  launch/          sim.launch.py (Gazebo + SITL), mission.launch.py (SLAM + вузли)
  worlds/arena.sdf власний світ
  test/            модульні тести
scripts/           збирання, запуск, зупинка, тести, експерименти, аналіз
```

## Збирання

```bash
bash scripts/build.sh          # build/install/log створюються в ~/uav_nav_ws, не в репозиторії
```

## Запуск

Термінал 1 — інфраструктура (Gazebo, SITL, DDS-агент); зачекайте 1–2 хв:

```bash
bash scripts/run_sim.sh                 # без вікна Gazebo
bash scripts/run_sim.sh gui:=true       # з вікном Gazebo (WSLg)
bash scripts/wait_ready.sh              # (за потреби) дочекатися готовності
```

Термінал 2 — місія:

```bash
bash scripts/run_mission.sh                        # Т2: маршрут без додаткової перешкоди
bash scripts/run_mission.sh scenario:=t3_static    # Т3: статична перешкода до зльоту
bash scripts/run_mission.sh scenario:=t4_dynamic   # Т4: перешкода після початку польоту
# власні координати перешкоди:
bash scripts/run_mission.sh scenario:=t4_dynamic obstacle_x:=-4.5 obstacle_y:=-1.2
```

Місія завершується сама (посадка або безпечне завершення); результати зберігаються в
`~/uav_nav_runs/<запуск>_<час>/`: `summary.json`, `telemetry.csv`, `events.log`,
`paths.json`, `map.npz`.

Усі параметри (маршрут, швидкість, допуски, відступ, тайм-аути, алгоритм, згладжування)
задаються в `src/uav_nav/config/params.yaml` без зміни коду. Тимчасове перекриття:
`bash scripts/run_mission.sh extra_params:=/шлях/override.yaml`.
Алгоритм змінюється параметром `planner_node.variant` (A, B, C, D за таблицею 10).

## Зупинка

```bash
bash scripts/stop_sim.sh
```

## Перевірка (модульні тести)

```bash
bash scripts/run_tests.sh      # одна команда; ROS і симулятор не потрібні
```

Виводиться звіт покриття `uav_nav.core` (логіка планування, карти, шляху, безпеки, метрик).

## Експерименти та аналіз

```bash
bash scripts/run_experiments.sh 2       # Т2, Т3 та Т4 з відступом 0,4/0,5/0,6 м × 2 повтори
python3 scripts/analyze_results.py      # таблиці та графіки за результатами серії
```

Один запуск (`scripts/run_experiment.sh`) перезапускає симуляцію, виконує місію й зберігає
показники з таблиці 7 методички.

## Архітектура коротко

`pose_publisher` перетворює TF map→base_link на позу. `mission_manager` (автомат станів)
публікує ціль → `planner_node` будує шлях за картою `slam_toolbox` і перебудовує його, якщо нова карта блокує шлях → `path_follower` формує
команди швидкості `/ap/v1/cmd_vel`, зупиняється перед перешкодою за LiDAR і фіксує
досягнення точки → `safety_monitor` стежить за LiDAR, одометрією та arm → `metrics_logger`
записує показники. Алгоритми планування підключаються через реєстр
(`core/planners.py`), тож заміна алгоритму не змінює менеджера й виконавця.

## Джерела та запозичення

- Gazebo-світ `arena.sdf` використовує набір плагінів зі світів пакета `ardupilot_gz`
  (https://github.com/ArduPilot/ardupilot_gz).
- Робота з сервісами ArduPilot (`/ap/v1/*`) спирається на документацію ArduPilot DDS
  (https://ardupilot.org/dev/docs/ros2.html).
- SLAM: `slam_toolbox` (https://github.com/SteveMacenski/slam_toolbox).
- Алгоритми A\*, Dijkstra, Bresenham — за стандартними описами.
