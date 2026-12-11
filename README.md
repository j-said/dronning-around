# Лабораторна робота

Середовище розгорнуте в Docker, бо ROS 2 Jazzy потребує Ubuntu 24.04.

| Компонент      | Версія                                                                       |
| -------------- | ---------------------------------------------------------------------------- |
| Образ          | Ubuntu 24.04.4 LTS (`osrf/ros:jazzy-desktop`), тег `fpv-lab2:jazzy-harmonic` |
| ROS 2          | Jazzy                                                                        |
| Gazebo Sim     | Harmonic (gz-sim 8.15.0, пакунки `ros-jazzy-gz-*-vendor`)                    |
| ArduPilot SITL | гілка `master`, зібраний з DDS у `/opt/ardu_ws`                              |
| Python         | 3.12.3                                                                       |
| Mesa           | 25.2.8 (штатна з Ubuntu 24.04)                                               |

## Структура

```
Makefile                   точка входу: `make help`
scripts/lib.sh             бібліотека bash-функцій, які викликає make
docker/Dockerfile          образ (GPU через /dev/dri)
docker/ros2_gz_jazzy.repos репозиторії робочого простору ArduPilot для Jazzy
docker-compose.yml         опис контейнера
fpv_lib/fpv/               бібліотека польотів (пакет fpv, звичайні модулі Python без colcon)
  drone.py                   єдиний вузол: зв'язок з ArduPilot і Gazebo, виконання місії по кроках
  links/                     зовнішні канали, що передаються в Drone ззовні
    link.py                    шов Link: attach(node), poll(), close()
    mavlink.py                 MAVLink: місії, параметри (чого немає в DDS-інтерфейсі ArduPilot)
    map.py                     /map -> сітка, /planned_path для RViz
    flight_log.py              трек і події польоту в CSV
    scan.py                    /scan для LiDAR-захисту
  planning/                  сітка, карта вартостей, A*/Weighted A*/Dijkstra, скорочення шляху, планувальник
  navigation/                navigator.py: стани польоту маршрутом, зупинки, перепланування;
                             safety.py: Guard — зупинка за LiDAR з урахуванням гальмівного шляху;
                             geometry.py: відрізки й точки шляху
  handlers.py                бібліотека обробників кроків (arm, зліт, політ до точки, посадка, місія...)
  missions/                  фази місій (prepare, takeoff, wait, fly_to, follow_route, landing,
                             auto_mission) і chain
  frames.py                  зміщення в системі завдання -> точка в системі /odometry
fpv_lib/tests/             модульні тести бібліотеки (make test)
fpv_labs/src/              лабораторні: місії, зібрані з фаз бібліотеки
  lab_2/                     ланцюжок фаз із параметрами варіанта 21
  lab_7/                     flight.py (місія AUTO), analysis.py і qgc_analysis.py (таблиця 7.4 і графіки
                             з .csv і .tlog QGroundControl)
coursework/                курсовий проєкт, варіант 21
  config/                    variant_21.yaml (маршрут R07, параметри, світ і точка старту), slam_toolbox.yaml
  launch/course.launch.py    лабіринт iris_maze, iris з 2D LiDAR, SITL, slam_toolbox, RViz
  src/course/support/        варіант, стіни світу, перешкоди, графіки, шляхи до результатів
  src/course/tools/          map_snapshot, plan_preview, fly_route, obstacle (make run course/tools/...)
logs/                      журнали симуляції та вузлів
logs/course/               знімки карти та результати курсової
logs/lab_7/                журнали QGroundControl (.tlog, .csv) і результати аналізу
```

## Команди

| Команда                 | Призначення                                                                                     |
| ----------------------- | ----------------------------------------------------------------------------------------------- |
| `make help`             | довідка                                                                                         |
| `make image`            | зібрати Docker-образ (перший раз ~15–20 хв)                                                     |
| `make start [ARGS=...]` | запустити Gazebo, SITL, micro-ROS agent і дочекатися готовності до arm                          |
| `make stop`             | зупинити все й видалити контейнер                                                               |
| `QGC=1`                 | до `start`: ще й запустити QGroundControl; до `stop`: закрити його й зберегти `.tlog`           |
| `make shell`            | термінал у контейнері з підключеним середовищем ROS 2                                           |
| `make run <шлях> [ARGS=...]` | запустити місію, напр. `make run lab_2/go_to`; шлях відносно `fpv_labs/src` або `coursework/src`, `ARGS` — її аргументи, журнал — у `logs/` |
| `make test [ARGS=...]`  | модульні тести `fpv_lib/tests` і `coursework/tests` з покриттям; `ARGS` передається в pytest   |
| `make course [ARGS=...]`| середовище курсової і карта SLAM `/map`; `ARGS="rviz:=false gui:=false"` — без вікон              |
| `make run course/tools/map_snapshot` | перевірка карти: збіг зі стінами світу, `map -> odom`, PNG у `logs/course/`              |
| `make run course/tools/plan_preview` | план маршруту на поточній карті без польоту: показники по ділянках, PNG, `/planned_path` у RViz |
| `make run course/tools/fly_route` | політ маршрутом варіанта з переплануванням за `/map`; трек і події — CSV у `logs/course/` |
| `make run course/tools/obstacle ARGS=...` | перешкода в Gazebo: `spawn X Y` (Т3), `ahead D [--leg N]` — на `/planned_path` за D м попереду дрона, коли той летить до точки N (Т4), `remove` |
| `make logs`             | стежити за останнім журналом симуляції                                                          |

Функції з `scripts/lib.sh` можна викликати й напряму (`scripts/lib.sh start rviz:=false`)
або підключити у власний скрипт через `source scripts/lib.sh`.

## Запуск

```bash
make image                    # один раз
make start ARGS=rviz:=false   # без rviz:=false відкриється ще й RViz
make run lab_2/plain_start    # зліт на 2 м, зависання 30 с, посадка
make start ARGS=rviz:=false   # перед кожним польотом — чистий старт
make run lab_2/go_to          # політ до точки варіанта й посадка
make stop
```

Лабораторна 7 (QGroundControl-x86_64.AppImage з docs.qgroundcontrol.com лежить у корені репозиторію):

```bash
make start ARGS=rviz:=false QGC=1   # симуляція + QGroundControl
make run lab_7/flight               # місія AUTO: зліт 50 м -> ціль -> посадка
make stop QGC=1                     # QGC зберігає .tlog у logs/lab_7/Telemetry
make run lab_7/analysis             # таблиця 7.4 і графіки в logs/lab_7/analysis
```

Перевірка вручну в `make shell`:

```bash
ros2 node list
ros2 topic list            # /ap/v1/status, /odometry, ...
ros2 service list | grep /ap/
ros2 topic echo --once /odometry --field pose.pose.position
```
