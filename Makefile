.DEFAULT_GOAL := help
.PHONY: help image start course stop shell run test logs pydeps \
        lab2-hover lab2-goto lab7 \
        course-map course-plan course-fly course-static-obstacle course-dynamic-obstacle course-no-path

LAB  := scripts/lib.sh
ARGS ?=

# `make run <шлях>`: усе після run - шлях до місії, а не окрема ціль
ifeq (run,$(firstword $(MAKECMDGOALS)))
  PART := $(wordlist 2,$(words $(MAKECMDGOALS)),$(MAKECMDGOALS))
  $(eval $(PART):;@:)
endif

define HELP_HEADER
Використання: make <ціль> [ЗМІННА=значення]
               make run <шлях до місії>

Цілі:
endef

define HELP_FOOTER

Змінні:
  ARGS         аргументи: ros2 launch для start і course, місії для run,
               docker compose build для image, pytest для test
  VIEW         1: готові сценарії відкривають RViz, курсова ще й Gazebo
               (типово без них; лабораторні завжди показують Gazebo)
  LAUNCH_FILE  launch-файл для start: назва з ardupilot_gz_bringup
               (типово iris_maze.launch.py) або шлях від кореня репозиторію
  QGC          1: start також запускає QGroundControl, stop закриває його
               і переносить .tlog у logs/lab_7/Telemetry

Приклади:
  make lab2-goto VIEW=1
  make course-dynamic-obstacle
  make start ARGS=rviz:=false QGC=1
  make run lab_2/go_to
  make course ARGS="rviz:=false gui:=false"
  make run course/tools/obstacle ARGS="ahead 1.5 --leg 2"
endef
export HELP_HEADER HELP_FOOTER

help: ## показати цю довідку
	@echo "$$HELP_HEADER"
	@grep -hE '^[a-zA-Z][a-zA-Z0-9_-]*:.*## ' $(MAKEFILE_LIST) \
	  | awk 'BEGIN{FS = ":.*## "}{printf "  \033[36m%-24s\033[0m %s\n", $$1, $$2}'
	@echo "$$HELP_FOOTER"

image: ## зібрати Docker-образ (перший раз ~15–20 хв)
	@$(LAB) image $(ARGS)

start: ## запустити Gazebo + SITL + micro-ROS agent і дочекатися готовності до arm
	@$(LAB) start $(ARGS)

course: ## середовище курсової: лабіринт, iris з 2D LiDAR, SITL, slam_toolbox (/map)
	@$(LAB) course $(ARGS)

stop: ## зупинити симуляцію і видалити контейнер
	@$(LAB) stop

shell: ## термінал у контейнері із середовищем ROS 2
	@$(LAB) shell

run: ## запустити місію з fpv_labs/src або coursework/src, журнал у logs/; ARGS - її аргументи
	@$(LAB) run $(PART) $(ARGS)

test: ## модульні тести fpv і курсової (без симуляції), ARGS - аргументи pytest
	@$(LAB) test $(ARGS)

logs: ## стежити за останнім журналом симуляції
	@$(LAB) logs

pydeps: ## скопіювати Python-пакети ROS 2 з образу в .pydeps/ для редактора
	@$(LAB) pydeps

# --- Готові сценарії: чиста симуляція і місія; симуляція лишається, make stop - зупинити

lab2-hover: ## лаб. 2: зліт на 2 м, зависання, посадка
	@$(LAB) lab2_hover

lab2-goto: ## лаб. 2: політ до точки варіанта й посадка
	@$(LAB) lab2_goto

lab7: ## лаб. 7: QGroundControl, місія AUTO, аналіз .tlog/.csv у logs/lab_7/analysis
	@$(LAB) lab7

course-map: ## курсова: перевірка карти SLAM, PNG у logs/course
	@$(LAB) course_map

course-plan: ## курсова: план маршруту без польоту, PNG і /planned_path
	@$(LAB) course_plan

course-fly: ## курсова, Т2: політ маршрутом варіанта
	@$(LAB) course_fly

course-static-obstacle: ## курсова, Т3: статична перешкода до зльоту
	@$(LAB) course_static_obstacle

course-dynamic-obstacle: ## курсова, Т4: перешкода на шляху до P2 під час польоту
	@$(LAB) course_dynamic_obstacle

course-no-path: ## курсова: ціль P3 перекрита, аварійна посадка
	@$(LAB) course_no_path
