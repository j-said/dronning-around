.DEFAULT_GOAL := help
.PHONY: help image start course stop shell run test logs pydeps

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
  ARGS         аргументи ros2 launch для start і course, docker compose build для image
               або pytest для test
  LAUNCH_FILE  launch-файл для start: назва з ardupilot_gz_bringup
               (типово iris_maze.launch.py) або шлях від кореня репозиторію
  QGC          1: start також запускає QGroundControl, stop закриває його
               і переносить .tlog у logs/lab_7/Telemetry

Приклади:
  make start ARGS=rviz:=false
  make start ARGS=rviz:=false QGC=1
  make stop QGC=1
  make run lab_2/plain_start
  make run lab_2/go_to
  make course ARGS="rviz:=false gui:=false"
  make run course/tools/map_snapshot
  make run course/tools/plan_preview
  make run course/tools/fly_route
  make run course/tools/obstacle ARGS="spawn 3.4 0.45"
endef
export HELP_HEADER HELP_FOOTER

help: ## показати цю довідку
	@echo "$$HELP_HEADER"
	@grep -hE '^[a-zA-Z][a-zA-Z0-9_-]*:.*## ' $(MAKEFILE_LIST) \
	  | sort \
	  | awk 'BEGIN{FS = ":.*## "}{printf "  \033[36m%-12s\033[0m %s\n", $$1, $$2}'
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
