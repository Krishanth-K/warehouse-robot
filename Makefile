WORKSPACE_DIR = .
WORLD ?= warehouse.world

.PHONY: all build ontology sim rviz slam nav clean-sim map-save ui log-ontology teleop autopilot

all: build clean-sim
	@echo "Launching simulation and RViz with $(WORLD)..."
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && \
		ros2 launch startover launch_sim.launch.py world:=$(WORKSPACE_DIR)/install/startover/share/startover/worlds/$(WORLD)"

ontology:
	@echo "Downloading robot.jar if missing..."
	@wget -qnc -O ontology/robot.jar https://github.com/ontodev/robot/releases/latest/download/robot.jar || true
	@echo "Merging TBox and ABox into EWHR_integrated_new.owl..."
	@java -jar ontology/robot.jar merge \
	  --input ontology/ERAS-TLO-owl-manchester-axioms.owl \
	  --input ontology/ERAS-NEP-owl-manchester-axioms.owl \
	  --input ontology/ERAS-EWHR-owl-manchester-axioms2.owl \
	  --input ontology/ERAS-EWHR-M0-instance-model.owl \
	  --output ontology/EWHR_integrated_new.owl

build: ontology
	cd $(WORKSPACE_DIR) && colcon build --base-paths . turtlebot3 turtlebot3_simulations --symlink-install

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
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 run nav2_map_server map_saver_cli -f $(WORKSPACE_DIR)/maps/warehouse_map --ros-args -p use_sim_time:=true"

ui:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 run startover ontology_ui_server"

log-ontology:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 run startover ontology_logging_node"

teleop:
	bash -c "export TURTLEBOT3_MODEL=burger && source /opt/ros/jazzy/setup.bash && ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r /cmd_vel:=/cmd_vel_teleop"

autopilot:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 run startover autopilot"
