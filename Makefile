WORKSPACE_DIR = .
WORLD ?= warehouse.world

.PHONY: all build ontology sim rviz slam nav clean-sim

all: build clean-sim
	@echo "Launching simulation and RViz with $(WORLD)..."
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && \
		ros2 launch startover launch_sim.launch.py world:=$(WORKSPACE_DIR)/install/startover/share/startover/worlds/$(WORLD)"

ontology:
	@echo "Downloading robot.jar if missing..."
	@wget -qnc -O ontology/robot.jar https://github.com/ontodev/robot/releases/latest/download/robot.jar || true
	@echo "Converting TBox to owlxml..."
	@java -jar ontology/robot.jar convert -i ontology/ERAS-EWHR-owl-manchester-axioms2.owl -o ontology/ERAS-EWHR-owl-manchester-axioms2.owlxml -f owl
	@echo "Converting ABox to owlxml..."
	@java -jar ontology/robot.jar convert -i ontology/ERAS-EWHR-M0-instance-model.owl -o ontology/ERAS-EWHR-M0-instance-model.owlxml -f owl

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
