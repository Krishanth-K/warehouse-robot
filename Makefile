WORKSPACE_DIR = .
WORLD ?= warehouse.world

.PHONY: all build ontology sim rviz slam nav clean-sim map-save \
       log-ontology live-ontology graph-ontology log-mission test-robot-movement \
       real-map real-map-save real-nav real-stop panel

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

# Keyboard driving. First stops the nodes that would move the sim robot on its own:
# ontology_node sends Nav2 goals, and cmd_vel_filter_node forwards Nav2 velocities
# to /cmd_vel. Restart the sim to get them back.
# The [n] stops pkill from matching make's own shell.
test-robot-movement:
	@pkill -f 'lib/startover/(ontology|cmd_vel_filter)_[n]ode' && echo "Stopped autonomous driving nodes." || echo "No autonomous driving nodes running."
	@bash -c "source /opt/ros/$${ROS_DISTRO:-jazzy}/setup.bash && python3 scripts/keyboard_drive.py"

# ── Real robot ──────────────────────────────────────────────────────
# Needs turtlebot3_bringup running on the robot. ROS_DOMAIN_ID must match the
# robot's (30 in its ~/.bashrc).
ROBOT_DOMAIN_ID ?= 30

# SLAM + RViz on the laptop. Drive the robot with teleop on the robot itself.
real-map:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && export ROS_DOMAIN_ID=$(ROBOT_DOMAIN_ID) && \
		ros2 launch startover real_robot_slam.launch.py"

# Run in a second terminal while real-map is still running.
real-map-save:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && export ROS_DOMAIN_ID=$(ROBOT_DOMAIN_ID) && \
		ros2 run nav2_map_server map_saver_cli -f $(WORKSPACE_DIR)/maps/real_map"

# Nav2 on the saved map. In RViz: "2D Pose Estimate" first, then "Nav2 Goal".
# Stop real-map first: SLAM and AMCL would both publish map -> odom.
real-nav:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && export ROS_DOMAIN_ID=$(ROBOT_DOMAIN_ID) && \
		ros2 launch startover real_robot_nav.launch.py map:=$(abspath $(WORKSPACE_DIR))/maps/real_map.yaml"

# Emergency stop: halt Nav2's current goal and send zero velocity.
real-stop:
	-@pkill -INT -f "[r]eal_robot_nav.launch.py"
	@bash -c "source /opt/ros/$${ROS_DISTRO:-jazzy}/setup.bash && export ROS_DOMAIN_ID=$(ROBOT_DOMAIN_ID) && \
		ros2 topic pub --times 5 --rate 10 /cmd_vel geometry_msgs/msg/Twist '{}' > /dev/null && echo 'Stop sent.'"

# ── Ontology Observability ──────────────────────────────────────────

log-ontology: ontology
	@echo "Dumping ontology decision graph..."
	@python3 scripts/log_ontology.py

live-ontology:
	@echo "Starting live ontology monitor (Ctrl+C to stop)..."
	@bash -c "source $(WORKSPACE_DIR)/install/setup.bash && python3 scripts/live_ontology_monitor.py"

graph-ontology: ontology
	@echo "Generating ontology decision graph SVG..."
	@python3 scripts/export_ontology_graph.py

log-mission:
	@echo "=== Mission Event Log ==="
	@if [ -f ~/.ros/ontology_mission.jsonl ]; then \
		cat ~/.ros/ontology_mission.jsonl | python3 -c "import sys,json; [print(json.dumps(json.loads(l),indent=2)) for l in sys.stdin]"; \
	else \
		echo "No mission log found at ~/.ros/ontology_mission.jsonl"; \
		echo "Run the ontology node first to generate events."; \
	fi

# Browser control panel (http://localhost:8080): inject human / zone-path facts,
# send Nav2 goals. Decisions still come from ontology_node. Needs `make build`.
panel:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 run startover control_panel_node"
