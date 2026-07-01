WORKSPACE_DIR = ../..
WORLD ?= warehouse.world

.PHONY: all build sim rviz slam nav

all: build
	@echo "Launching simulation and RViz with $(WORLD)..."
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && \
		ros2 launch startover launch_sim.launch.py world:=$(WORKSPACE_DIR)/install/startover/share/startover/worlds/$(WORLD) & \
		sleep 5 && \
		source $(WORKSPACE_DIR)/install/setup.bash && \
		ros2 launch startover view_robot.launch.py & \
		wait"

build:
	cd $(WORKSPACE_DIR) && colcon build --packages-select startover --symlink-install

sim:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover launch_sim.launch.py world:=$(WORKSPACE_DIR)/install/startover/share/startover/worlds/$(WORLD)"

rviz:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover view_robot.launch.py"

slam:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover slam.launch.py"

nav:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover navigation.launch.py"
