PKG_DIR := $(patsubst %/,%,$(dir $(abspath $(lastword $(MAKEFILE_LIST)))))
WORKSPACE_DIR ?= $(if $(wildcard $(PKG_DIR)/../../install/setup.bash),$(abspath $(PKG_DIR)/../..),$(if $(wildcard $(PKG_DIR)/../../src/startover),$(abspath $(PKG_DIR)/../..),.))
WORLD ?= warehouse.world
SKIP_TESTS ?= 0
HEADLESS ?= 0
HEADLESS_ARG := $(if $(filter 1 true,$(HEADLESS)),headless:=true,headless:=false)

.PHONY: all build ontology test monitor ui ontology-ui sim rviz slam nav clean-sim map-save teleop

all: build clean-sim
	@echo "Launching simulation and RViz with $(WORLD)..."
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && \
		ros2 launch startover launch_sim.launch.py world:=$(WORKSPACE_DIR)/install/startover/share/startover/worlds/$(WORLD)"

ontology:
	@echo "Downloading robot.jar if missing..."
	@wget -qnc -O $(PKG_DIR)/ontology/robot.jar https://github.com/ontodev/robot/releases/latest/download/robot.jar || true
	@echo "Merging TBox and ABox into EWHR_integrated_new.owl..."
	@java -jar $(PKG_DIR)/ontology/robot.jar merge \
	  --input $(PKG_DIR)/ontology/ERAS-TLO-owl-manchester-axioms.owl \
	  --input $(PKG_DIR)/ontology/ERAS-NEP-owl-manchester-axioms.owl \
	  --input $(PKG_DIR)/ontology/ERAS-EWHR-owl-manchester-axioms2.owl \
	  --input $(PKG_DIR)/ontology/ERAS-EWHR-M0-instance-model.owl \
	  --output $(PKG_DIR)/ontology/EWHR_integrated_new.owl

build: ontology
	@if [ -d "$(WORKSPACE_DIR)/src/startover" ]; then \
		cd "$(WORKSPACE_DIR)" && bash -c "source /opt/ros/jazzy/setup.bash && colcon build --packages-select startover --symlink-install"; \
	else \
		cd "$(WORKSPACE_DIR)" && bash -c "source /opt/ros/jazzy/setup.bash && colcon build --base-paths . turtlebot3 turtlebot3_simulations --symlink-install"; \
	fi
	@if [ "$(SKIP_TESTS)" != "1" ]; then \
		$(MAKE) test; \
	fi

test:
	@echo "Running startover test suite..."
	@if [ -d "$(WORKSPACE_DIR)/src/startover" ]; then \
		cd "$(WORKSPACE_DIR)" && bash -c "source /opt/ros/jazzy/setup.bash && ([ -f install/setup.bash ] && source install/setup.bash || true) && colcon test --packages-select startover --return-code-on-test-failure --event-handlers console_direct+ && colcon test-result --test-result-base build/startover --verbose"; \
	else \
		cd "$(WORKSPACE_DIR)" && bash -c "source /opt/ros/jazzy/setup.bash && ([ -f install/setup.bash ] && source install/setup.bash || true) && colcon test --base-paths . --packages-select startover --return-code-on-test-failure --event-handlers console_direct+ && colcon test-result --test-result-base build/startover --verbose"; \
	fi

clean-sim:
	@echo "Cleaning up any stale simulation processes..."
	killall -9 gz rviz2 parameter_bridge robot_state_publisher ruby python3 \
		map_server amcl lifecycle_manager controller_server smoother_server \
		planner_server route_server behavior_server bt_navigator \
		waypoint_follower velocity_smoother collision_monitor opennav_docking \
		async_slam_toolbox_node 2>/dev/null || true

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
	bash -c "export TURTLEBOT3_MODEL=burger && source /opt/ros/jazzy/setup.bash && ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r /cmd_vel:=/cmd_vel_teleop"

ontology-ui:
	bash -c "source /opt/ros/jazzy/setup.bash && source $(WORKSPACE_DIR)/install/setup.bash && ros2 run startover ontology_ui_server"

monitor:
	python3 $(PKG_DIR)/scripts/monitor.py

ui:
	@echo "Opening read-only dashboard at http://localhost:8080..."
	@xdg-open http://localhost:8080 2>/dev/null || echo "Open http://localhost:8080 in your browser."
