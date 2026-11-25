PKG_DIR := $(patsubst %/,%,$(dir $(abspath $(lastword $(MAKEFILE_LIST)))))
WORKSPACE_DIR ?= $(if $(wildcard $(PKG_DIR)/../../install/setup.bash),$(abspath $(PKG_DIR)/../..),$(if $(wildcard $(PKG_DIR)/../../src/startover),$(abspath $(PKG_DIR)/../..),.))
WORLD ?= warehouse.world

.PHONY: all build ontology sim rviz slam nav clean-sim map-save teleop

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
		cd "$(WORKSPACE_DIR)" && colcon build --packages-select startover --symlink-install; \
	else \
		cd "$(WORKSPACE_DIR)" && colcon build --base-paths . turtlebot3 turtlebot3_simulations --symlink-install; \
	fi

clean-sim:
	@echo "Cleaning up any stale simulation processes..."
	killall -9 gz rviz2 parameter_bridge robot_state_publisher ruby python3 2>/dev/null || true

sim: clean-sim
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover launch_sim.launch.py world:=$(WORKSPACE_DIR)/install/startover/share/startover/worlds/$(WORLD)"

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
