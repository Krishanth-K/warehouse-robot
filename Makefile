PKG_DIR := $(patsubst %/,%,$(dir $(abspath $(lastword $(MAKEFILE_LIST)))))
WORKSPACE_DIR ?= $(if $(wildcard $(PKG_DIR)/../../install/setup.bash),$(abspath $(PKG_DIR)/../..),$(if $(wildcard $(PKG_DIR)/../../src/startover),$(abspath $(PKG_DIR)/../..),.))
WORLD ?= two_aisle.world
SKIP_TESTS ?= 0
SITE_MAP ?= site_map
ROBOT_HOST ?= ubuntu@10.187.40.102
# jazzy on the PC, humble on the robot (taken from the sourced environment)
ROS_DISTRO ?= jazzy
ROBOT_WS ?= startover_ws
SCENARIO ?= s2_emergency_derogation
SCENARIO_SEC ?= 260
HEADLESS ?= 0
HEADLESS_ARG := $(if $(filter 1 true,$(HEADLESS)),headless:=true,headless:=false)

.PHONY: all build ontology test monitor ui ontology-ui sim rviz slam nav clean-sim map-save teleop scenario metrics robot robot-demo robot-check robot-stop robot-setup deploy real-bringup real-slam real-map-save real-mask real-nav real-demo

all: build clean-sim
	@echo "Launching simulation and RViz with $(WORLD)..."
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && \
		ros2 launch startover launch_sim.launch.py world:=$(WORKSPACE_DIR)/install/startover/share/startover/worlds/$(WORLD)"

# The TBox (TLO, NEP, EWHR) is always the original in ontology/ (source of truth,
# never edited). Only the M0 (ABox) can be switched:
#   ontology/working/  experimental M0 the current code needs (default)
#   ontology/          the original M0
# Override with: make ontology M0_DIR=$(PWD)/ontology
TBOX_DIR ?= $(PKG_DIR)/ontology
M0_DIR ?= $(PKG_DIR)/ontology/working

ontology:
	@echo "Downloading robot.jar if missing..."
	@wget -qnc -O $(PKG_DIR)/ontology/robot.jar https://github.com/ontodev/robot/releases/latest/download/robot.jar || true
	@echo "Merging TBox and ABox from $(M0_DIR) into EWHR_integrated_new.owl..."
	@java -jar $(PKG_DIR)/ontology/robot.jar merge \
	  --catalog $(M0_DIR)/catalog-v001.xml \
	  --input $(TBOX_DIR)/ERAS-TLO-owl-manchester-axioms.owl \
	  --input $(TBOX_DIR)/ERAS-NEP-owl-manchester-axioms.owl \
	  --input $(TBOX_DIR)/ERAS-EWHR-owl-manchester-axioms2.owl \
	  --input $(M0_DIR)/ERAS-EWHR-M0-instance-model.owl \
	  --output $(PKG_DIR)/ontology/EWHR_integrated_new.owl

build: ontology
	@if [ -d "$(WORKSPACE_DIR)/src/startover" ]; then \
		cd "$(WORKSPACE_DIR)" && bash -c "source /opt/ros/$(ROS_DISTRO)/setup.bash && colcon build --packages-select startover --symlink-install"; \
	else \
		cd "$(WORKSPACE_DIR)" && bash -c "source /opt/ros/$(ROS_DISTRO)/setup.bash && colcon build --base-paths . turtlebot3 turtlebot3_simulations --symlink-install"; \
	fi
	@if [ "$(SKIP_TESTS)" != "1" ]; then \
		$(MAKE) test; \
	fi

test:
	@echo "Running startover test suite..."
	@if [ -d "$(WORKSPACE_DIR)/src/startover" ]; then \
		cd "$(WORKSPACE_DIR)" && bash -c "source /opt/ros/$(ROS_DISTRO)/setup.bash && ([ -f install/setup.bash ] && source install/setup.bash || true) && colcon test --packages-select startover --return-code-on-test-failure --event-handlers console_direct+ && colcon test-result --test-result-base build/startover --verbose"; \
	else \
		cd "$(WORKSPACE_DIR)" && bash -c "source /opt/ros/$(ROS_DISTRO)/setup.bash && ([ -f install/setup.bash ] && source install/setup.bash || true) && colcon test --base-paths . --packages-select startover --return-code-on-test-failure --event-handlers console_direct+ && colcon test-result --test-result-base build/startover --verbose"; \
	fi

clean-sim:
	@echo "Stopping this project's simulation/navigation processes (targeted, safe)..."
	@bash $(PKG_DIR)/scripts/stop_sim.sh

sim: clean-sim
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover launch_sim.launch.py world:=$(WORKSPACE_DIR)/install/startover/share/startover/worlds/$(WORLD) $(HEADLESS_ARG)"

rviz:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover view_robot.launch.py"

slam:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover slam.launch.py"

nav:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover navigation.launch.py"

map-save:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 run nav2_map_server map_saver_cli -f $(PKG_DIR)/maps/warehouse_map --ros-args -p use_sim_time:=true"

teleop:
	bash -c "export TURTLEBOT3_MODEL=burger && source /opt/ros/$(ROS_DISTRO)/setup.bash && ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r /cmd_vel:=/cmd_vel_teleop"

ontology-ui:
	bash -c "source /opt/ros/$(ROS_DISTRO)/setup.bash && source $(WORKSPACE_DIR)/install/setup.bash && ros2 run startover ontology_ui_server"

monitor:
	python3 $(PKG_DIR)/scripts/monitor.py

ui:
	@echo "Opening read-only dashboard at http://localhost:8080..."
	@xdg-open http://localhost:8080 2>/dev/null || echo "Open http://localhost:8080 in your browser."

# ── Demo scenarios (ROADMAP Phase 11): headless sim + Nav2 + timed events ──
scenario:
	SUMMARY_LINES=80 bash $(PKG_DIR)/scripts/sim_check.sh $(SCENARIO_SEC) 1 $(PKG_DIR)/scenarios/$(SCENARIO).events

# Norm-compliance metrics of the newest run log (~/.ros/ewhr_runs), or RUNS="a.jsonl b.jsonl"
metrics:
	python3 $(PKG_DIR)/scripts/run_metrics.py $(RUNS)

# ── Humble robot (docs/real_robot_runbook.md) ──
# One command does it all: copy the code, build on the robot, start the driver, drive.
#   make robot         deploy + driver + keyboard teleop (Q / Ctrl+C stops everything)
#   make robot-demo    deploy + driver + Nav2 + ontology (refuses until the site is calibrated)
#   make robot-check   deploy + start the driver, test LiDAR/motors, stop (no movement)
#   make robot-stop    stop anything left running on the robot
# Different robot address: make robot ROBOT_HOST=ubuntu@<ip>
robot: ontology
	bash $(PKG_DIR)/scripts/deploy_robot.sh go "$(ROBOT_HOST)" "$(ROBOT_WS)" teleop

robot-demo: ontology
	bash $(PKG_DIR)/scripts/deploy_robot.sh go "$(ROBOT_HOST)" "$(ROBOT_WS)" demo

robot-check: ontology
	bash $(PKG_DIR)/scripts/deploy_robot.sh go "$(ROBOT_HOST)" "$(ROBOT_WS)" check

robot-stop:
	bash $(PKG_DIR)/scripts/deploy_robot.sh stop "$(ROBOT_HOST)" "$(ROBOT_WS)"

# usage: make robot-setup|deploy ROBOT_HOST=ubuntu@<robot-ip>
robot-setup: ontology
	bash $(PKG_DIR)/scripts/deploy_robot.sh setup "$(ROBOT_HOST)" "$(ROBOT_WS)"

deploy: ontology
	bash $(PKG_DIR)/scripts/deploy_robot.sh deploy "$(ROBOT_HOST)" "$(ROBOT_WS)"

# ── Real TurtleBot3 Burger (ROADMAP Phases 10/14, see docs/real_robot_runbook.md) ──
real-bringup:
	@if [ -n "$(ROBOT_HOST)" ]; then \
		ssh -t $(ROBOT_HOST) "bash -lc 'export TURTLEBOT3_MODEL=burger; ros2 launch turtlebot3_bringup robot.launch.py'"; \
	else \
		echo "On the robot (Raspberry Pi) run:  export TURTLEBOT3_MODEL=burger && ros2 launch turtlebot3_bringup robot.launch.py"; \
		echo "(or: make real-bringup ROBOT_HOST=ubuntu@<robot-ip>)"; \
	fi

real-slam:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover slam.launch.py use_sim_time:=false"

real-map-save:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 run nav2_map_server map_saver_cli -f $(PKG_DIR)/maps/$(SITE_MAP) --ros-args -p use_sim_time:=false"

# usage: make real-mask POLY="x1,y1 x2,y2 x3,y3 x4,y4"
real-mask:
	python3 $(PKG_DIR)/scripts/make_keepout_mask.py $(PKG_DIR)/maps/$(SITE_MAP).yaml "$(POLY)" --out $(PKG_DIR)/maps/$(SITE_MAP)_keepout

real-nav:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover navigation.launch.py use_sim_time:=false map:=$(PKG_DIR)/maps/$(SITE_MAP).yaml keepout_mask:=$(PKG_DIR)/maps/$(SITE_MAP)_keepout.yaml"

real-demo:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover real_robot.launch.py"
