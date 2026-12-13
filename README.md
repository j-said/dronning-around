# Лабораторні 2, 7 і курсовий проєкт (варіант 21)

Політ квадрокоптера iris в ArduPilot SITL + Gazebo Harmonic + ROS 2 Jazzy.
Усе працює в Docker, бо ROS 2 Jazzy потребує Ubuntu 24.04. На хості потрібні лише
Docker з Compose, `make` і X-сервер для вікон Gazebo, RViz і QGroundControl.

| Компонент      | Версія                                                                       |
| -------------- | ---------------------------------------------------------------------------- |
| Образ          | Ubuntu 24.04.4 LTS (`osrf/ros:jazzy-desktop`), тег `fpv-lab2:jazzy-harmonic` |
| ROS 2          | Jazzy                                                                        |
| Gazebo Sim     | Harmonic (gz-sim 8.15.0, пакунки `ros-jazzy-gz-*-vendor`)                    |
| ArduPilot SITL | гілка `master`, зібраний з DDS у `/opt/ardu_ws`                              |
| Python         | 3.12.3                                                                       |
| Mesa           | 25.2.8 (штатна з Ubuntu 24.04)                                               |

## Швидкий старт

```bash
make image        # один раз, ~15–20 хв
make lab2-goto    # лаб. 2: політ до точки варіанта
make course-fly   # курсова: політ маршрутом R07 у лабіринті
make stop
```

| Сценарій                       | Що робить                                                        | Результат                                     |
| ------------------------------ | ---------------------------------------------------------------- | --------------------------------------------- |
| `make lab2-hover`              | зліт на 2 м, зависання 10 с, посадка                             | журнал `logs/lab_2.plain_start_*.log`         |
| `make lab2-goto`               | зліт, політ на (+7.0, −0.4) м від старту, посадка                | журнал `logs/lab_2.go_to_*.log`               |
| `make lab7`                    | QGroundControl, місія AUTO (зліт 50 м → точка → посадка), аналіз | таблиця 7.4 і графіки в `logs/lab_7/analysis` |
| `make course-map`              | перевірка карти SLAM                                             | `logs/course/map_*.png`                       |
| `make course-plan`             | план маршруту на поточній карті без польоту                      | `plan_*.png`, `/planned_path` до Ctrl+C       |
| `make course-fly`              | Т2: політ маршрутом без додаткових перешкод                      | `logs/course/flight_*.csv`, `events_*.csv`    |
| `make course-static-obstacle`  | Т3: перешкода (0.6 м) у (3.4, 0.45) до зльоту                    | те саме, обхідний маршрут                     |
| `make course-dynamic-obstacle` | Т4: перешкода з'являється на шляху до P2 за 1.5 м перед дроном   | те саме, події `blocked` → `replanned`        |
| `make course-no-path`          | перешкода на P3: шляху немає 15 с → аварійна посадка             | подія `failed`, місія FAILED                  |

## Базові команди

| Команда                      | Призначення                                                                          |
| ---------------------------- | ------------------------------------------------------------------------------------ |
| `make help`                  | довідка з усіма цілями і змінними                                                    |
| `make image [ARGS=...]`      | зібрати Docker-образ; `ARGS` передається в `docker compose build`                    |
| `make start [ARGS=...]`      | світ лабораторних (`iris_maze`), SITL, micro-ROS agent; чекає готовності до arm      |
| `make course [ARGS=...]`     | середовище курсової: лабіринт, iris з 2D LiDAR, SITL, slam_toolbox; чекає `/map`     |
| `make run <шлях> [ARGS=...]` | запустити місію чи інструмент; `ARGS` — його аргументи                               |
| `make stop`                  | зупинити все й видалити контейнер                                                    |
| `make shell`                 | термінал у контейнері з підключеним ROS 2                                            |
| `make logs`                  | стежити за журналом симуляції                                                        |
| `make test [ARGS=...]`       | модульні тести `fpv_lib/tests` і `coursework/tests` з покриттям; `ARGS` — для pytest |
| `make pydeps`                | скопіювати пакети ROS 2 з образу в `.pydeps/` для підказок у редакторі               |

Змінні: `ARGS` (див. вище), `VIEW=1` (вікна для готових сценаріїв),
`QGC=1` (до `start` — запустити QGroundControl, до `stop` — закрити й зберегти `.tlog`),
`LAUNCH_FILE` (launch-файл для `start`: назва з `ardupilot_gz_bringup` або шлях від кореня).

`make run` шукає місію у `fpv_labs/src`, потім у `coursework/src`: `lab_2/go_to`,
`course/tools/fly_route`, а також повний шлях до `.py`. Вивід дублюється в
`logs/<модуль>_<час>.log`. Перед кожним польотом потрібна чиста симуляція
(`make stop` і знову `make start`/`make course`): після посадки дрон уже не на старті.

Функції `scripts/lib.sh` можна викликати й напряму (`scripts/lib.sh course_dynamic_obstacle`)
або підключити у власний скрипт через `source scripts/lib.sh`.

## Лабораторна 2

```bash
make start                    # Gazebo + SITL; ARGS=rviz:=false - без RViz
make run lab_2/plain_start    # зліт на 2 м, зависання, посадка
make stop && make start       # чистий старт перед наступним польотом
make run lab_2/go_to          # політ до точки варіанта й посадка
make stop
```

Параметри варіанта (висота, зміщення цілі) — константи на початку
`fpv_labs/src/lab_2/*.py`.

## Лабораторна 7

Потрібен `QGroundControl-x86_64.AppImage` (docs.qgroundcontrol.com) у корені репозиторію.
У налаштуваннях QGroundControl (General) один раз: шлях збереження застосунку
(Application Load/Save Path) — `<репозиторій>/logs/lab_7`, увімкнути збереження журналу
телеметрії (.tlog) і CSV-журналу телеметрії.

```bash
make start QGC=1              # симуляція + QGroundControl
make run lab_7/flight         # місія AUTO через MAVLink: зліт 50 м -> ціль -> посадка
make stop QGC=1               # QGC закривається і зберігає .tlog у logs/lab_7/Telemetry
make run lab_7/analysis       # таблиця 7.4 і графіки в logs/lab_7/analysis
```

Або все разом: `make lab7`.

## Курсовий проєкт

Параметри варіанта — у `coursework/config/variant_21.yaml`: маршрут R07 (зміщення
від старту), алгоритм C (Weighted A*, діагональна евристика, 8 сусідів, w = 1.5),
безпечний відступ 0.6 м, швидкість 0.5 м/с, допуск точки 0.20 м (досліджуваний
параметр: 0.10 / 0.20 / 0.40), висота 1.5 м, критична відстань LiDAR 0.4 м,
тайм-аут без шляху 15 с. Файл перевіряється під час завантаження: неприпустимі
значення дають помилку з поясненням.

### Середовище

```bash
make course                              # з Gazebo і RViz
make course ARGS="rviz:=false gui:=false" # без вікон
```

Запускає світ `maze` (`coursework/launch/course.launch.py`), iris з 2D LiDAR (`/scan`),
SITL, slam_toolbox (`/map`, TF `map -> odom`) і RViz з картою, сканом і `/planned_path`.

### Інструменти (`make run course/tools/<назва> [ARGS=...]`)

| Інструмент     | Що робить                                                                                                                                                                                                           |
| -------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `map_snapshot` | чекає `/map` і TF, порівнює карту зі стінами світу, перевіряє `map -> odom`; `logs/course/map_*.png`                                                                                                                |
| `plan_preview` | планує весь маршрут на поточній карті без польоту: довжина, розгорнуті клітини, переходи, повороти, час по кожній ділянці; `logs/course/plan_*.png`, `/planned_path` у RViz до Ctrl+C; `ARGS=--once` — одразу вийти |
| `fly_route`    | зліт, політ маршрутом з переплануванням, посадка (див. нижче)                                                                                                                                                       |
| `obstacle`     | коробки-перешкоди в Gazebo; нова з тим самим `--name` замінює стару                                                                                                                                                 |

`obstacle`:

```bash
make run course/tools/obstacle ARGS="spawn 3.4 0.45"          # у точці світу (x, y), для Т3
make run course/tools/obstacle ARGS="ahead 1.5 --leg 2"       # на /planned_path за 1.5 м перед дроном,
                                                              # коли той летить до P2 (Т4; запускати
                                                              # в другому терміналі до або під час польоту)
make run course/tools/obstacle ARGS="ahead 1.0 --size 0.4"    # одразу, менша коробка
make run course/tools/obstacle ARGS="spawn 5.0 2.1 --name b"  # ще одна, поряд із попередньою
make run course/tools/obstacle ARGS="remove --name b"         # прибрати одну
make run course/tools/obstacle ARGS=remove                    # прибрати всі
```

`ahead` відмовляється ставити перешкоду ближче ніж розмір/2 + 0.5 м до дрона чи точки
маршруту — за вимогою методички вона не має накривати дрон чи ціль.

### Політ (`fly_route`)

Зліт на 1.5 м, пауза для SLAM, далі для кожної точки P1…P5:

1. план від поточної позиції до точки на свіжій карті `/map`;
2. політ уздовж шляху (pure pursuit, швидкість ≤ 0.5 м/с, сповільнення перед точкою);
3. на кожному оновленні карти шлях перевіряється; якщо його перекрито або LiDAR бачить
   перешкоду попереду ближче за критичну відстань + гальмівний шлях — зупинка, потім
   новий план з поточної позиції;
4. у точці (у межах допуску) — зупинка, запис похибки, наступна точка;
5. якщо шляху немає довше за тайм-аут або зникли `/map`, TF чи `/scan` — аварійна посадка.

Результати в `logs/course/` (координати — у системі `map`):

| Файл               | Колонки                                                                                                                                                                                                         |
| ------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `flight_<час>.csv` | кожен такт: `time, x, y, z, speed, goal, mode, target_x, target_y, lidar_min`                                                                                                                                   |
| `events_<час>.csv` | події `planned`, `replanned`, `blocked`, `no path`, `reached`, `failed`: позиція, точка, причина, довжина плану, розгорнуті клітини, діагональні й прямі переходи, повороти, час планування (мс), похибка точки |

### Сценарії перевірки

| Код | Як запустити                                                       | Критерій успіху                                     |
| --- | ------------------------------------------------------------------ | --------------------------------------------------- |
| Т1  | `make course`, `make course-map`, перевірки в `make shell` (нижче) | теми, сервіси, TF є; карта збігається зі стінами    |
| Т2  | `make course-fly`                                                  | усі точки `reached`, посадка                        |
| Т3  | `make course-static-obstacle`                                      | план обходить перешкоду, усі точки досягнуто        |
| Т4  | `make course-dynamic-obstacle`                                     | `blocked` → зупинка → `replanned`, місію продовжено |
| —   | `make course-no-path`                                              | `no path` 15 с → `failed`, аварійна посадка         |

## Перевірка вручну (`make shell`)

```bash
ros2 node list
ros2 topic list                             # /ap/v1/status, /odometry, /scan, /map, ...
ros2 service list | grep /ap/
ros2 topic echo --once /odometry --field pose.pose.position
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo map odom          # лише для курсової
gz model --list                             # моделі у світі, зокрема obstacle
```

## Розробка

```bash
make test                                   # модульні тести без симуляції
make test ARGS="-k navigator -q"
make pydeps                                 # пакети ROS 2 для редактора
uvx ruff check . && uvx ruff format --check .
npx -y pyright@1.1.390                      # strict, конфіг у pyrightconfig.json
```

Нова місія — це файл у `fpv_labs/src/<лаб>/` або `coursework/src/course/tools/`, що
збирає фази `fpv.missions` через `chain` і викликає `fpv.drone.run`:

```python
from fpv.drone import run
from fpv.missions.chain import chain
from fpv.missions.landing import landing
from fpv.missions.takeoff import takeoff
from fpv.missions.wait import wait

if __name__ == "__main__":
    raise SystemExit(run("hover", chain(takeoff(2.0), wait(10.0), landing())))
```

## Структура

```
Makefile                   точка входу: `make help`
scripts/lib.sh             функції, які викликає make, і готові сценарії
docker/Dockerfile          образ (GPU через /dev/dri)
docker/ros2_gz_jazzy.repos репозиторії робочого простору ArduPilot для Jazzy
docker-compose.yml         опис контейнера
fpv_lib/fpv/               бібліотека польотів (пакет fpv, звичайні модулі Python без colcon)
  drone.py                   єдиний вузол: зв'язок з ArduPilot і Gazebo, виконання місії по кроках
  links/                     зовнішні канали, що передаються в Drone ззовні
    link.py                    шов Link: attach(node), poll(), close()
    mavlink.py                 MAVLink: місії, параметри (чого немає в DDS-інтерфейсі ArduPilot)
    map.py                     /map -> сітка, TF map -> odom, /planned_path для RViz
    scan.py                    /scan для LiDAR-захисту
    flight_log.py              трек і події польоту в CSV
  planning/                  сітка, карта вартостей, A*/Weighted A*/Dijkstra, скорочення шляху, планувальник
  navigation/                navigator.py: стани польоту маршрутом, зупинки, перепланування;
                             safety.py: Guard — зупинка за LiDAR з урахуванням гальмівного шляху;
                             geometry.py: відрізки й точки шляху
  handlers.py                обробники кроків (arm, зліт, політ до точки, посадка, місія...)
  missions/                  фази місій (prepare, takeoff, wait, fly_to, follow_route, landing,
                             auto_mission) і chain
  frames.py                  системи координат: зміщення завдання, map <-> odom, кут курсу
fpv_lib/tests/             модульні тести бібліотеки
fpv_labs/src/              лабораторні: місії, зібрані з фаз бібліотеки
  lab_2/                     plain_start, go_to (варіант 21)
  lab_7/                     flight.py (місія AUTO), analysis.py і qgc_analysis.py (таблиця 7.4 і графіки
                             з .csv і .tlog QGroundControl)
coursework/                курсовий проєкт, варіант 21
  config/                    variant_21.yaml, slam_toolbox.yaml
  launch/course.launch.py    лабіринт, iris з 2D LiDAR, SITL, slam_toolbox, RViz
  src/course/support/        варіант, стіни світу, перешкоди, графіки, шляхи до результатів
  src/course/tools/          map_snapshot, plan_preview, fly_route, obstacle
  tests/                     модульні тести курсової
logs/                      журнали симуляції та місій
logs/course/               карти, плани, треки й події курсової
logs/lab_7/                журнали QGroundControl (.tlog, .csv) і результати аналізу
```
