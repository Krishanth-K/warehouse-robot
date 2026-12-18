PKG_DIR := $(patsubst %/,%,$(dir $(abspath $(lastword $(MAKEFILE_LIST)))))
WORKSPACE_DIR ?= $(if $(wildcard $(PKG_DIR)/../../install/setup.bash),$(abspath $(PKG_DIR)/../..),$(if $(wildcard $(PKG_DIR)/../../src/startover),$(abspath $(PKG_DIR)/../..),.))
WORLD ?= two_aisle.world
SKIP_TESTS ?= 0
MAP ?= site_map
SITE_MAP ?= $(MAP)
ROBOT_HOST ?= ubuntu@10.187.40.102
# jazzy on the PC, humble on the robot (taken from the sourced environment)
ROS_DISTRO ?= jazzy
ROBOT_WS ?= startover_ws
# the robot's TurtleBot3 driver workspace (Humble)
TB3_WS ?= $(HOME)/turtlebot3_ws
SCENARIO ?= s2_emergency_derogation
SCENARIO_SEC ?= 260
HEADLESS ?= 0
HEADLESS_ARG := $(if $(filter 1 true,$(HEADLESS)),headless:=true,headless:=false)

.PHONY: all build ontology test monitor ui ontology-ui sim rviz slam nav clean-sim map-save teleop scenario metrics deploy real real-bringup real-teleop real-map-save real-maps map maps navigate view real-slam real-mask real-nav real-demo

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

# ── Send the code to the Humble robot (see docs/humble_robot_deploy.md) ──
# make deploy                              copy the project to the robot and build it there
# make deploy ROBOT_HOST=ubuntu@<new-ip>   if the robot's address changed
deploy: ontology
	bash $(PKG_DIR)/scripts/deploy_robot.sh "$(ROBOT_HOST)" "$(ROBOT_WS)"

# ── Real TurtleBot3 Burger (ROADMAP Phases 10/14, see docs/real_robot_runbook.md) ──
# make real: run ON THE ROBOT. The TurtleBot3 driver + LiDAR, i.e.
#   ros2 launch turtlebot3_bringup robot.launch.py
# Ctrl+C stops it. Override: make real ROS_DOMAIN_ID=.. TURTLEBOT3_MODEL=.. LDS_MODEL=..
real:
	@bash -c "source /opt/ros/$(ROS_DISTRO)/setup.bash && source $(TB3_WS)/install/setup.bash && \
		export ROS_DOMAIN_ID=$${ROS_DOMAIN_ID:-30} TURTLEBOT3_MODEL=$${TURTLEBOT3_MODEL:-burger} LDS_MODEL=$${LDS_MODEL:-LDS-03} && \
		echo \"Starting robot driver (domain $$ROS_DOMAIN_ID, $$TURTLEBOT3_MODEL, $$LDS_MODEL)\" && \
		exec ros2 launch turtlebot3_bringup robot.launch.py"

# From the PC: the same, over ssh (needs the code deployed first: make deploy)
real-bringup:
	ssh -t $(ROBOT_HOST) "cd ~/$(ROBOT_WS)/src/startover && make real"

real-slam:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover slam.launch.py use_sim_time:=false"

# ── Driving the robot from the laptop (docs/humble_robot_deploy.md) ──
# Everything runs ON THE ROBOT; the laptop only types keys and shows the live window.
# One ssh connection is reused, so the password is asked once.
SSH_OPTS := -o ControlMaster=auto -o ControlPath=/tmp/startover-robot-%C -o ControlPersist=120
ROBOT_IP := $(lastword $(subst @, ,$(ROBOT_HOST)))
VIEW_URL := http://$(ROBOT_IP):8082
ONTOLOGY ?= 0
TELEOP ?= 1
SESSION := cd ~/$(ROBOT_WS)/src/startover && MAP=$(MAP) ONTOLOGY=$(ONTOLOGY) TELEOP=$(TELEOP) bash scripts/robot_session.sh
# Opens the live window once the robot's server answers (it starts ~15 s after the command).
OPEN_VIEW = (for i in $$(seq 90); do curl -sf -m 1 -o /dev/null $(VIEW_URL)/live_view.html && break; sleep 1; done; \
	xdg-open $(VIEW_URL) >/dev/null 2>&1 || echo "Open $(VIEW_URL) in a browser") &

# make map [MAP=name]: map the room. SLAM + live window + keyboard teleop.
#   Drive with W/S/A/D; press Q when the map looks complete and it asks to save it as MAP.
#   The map stays on the robot and is copied here to real_maps/.
map:
	@$(OPEN_VIEW)
	-ssh -t $(SSH_OPTS) $(ROBOT_HOST) "$(SESSION) map"
	@$(MAKE) --no-print-directory real-maps

# make navigate [MAP=name] [ONTOLOGY=1]: start robot navigation on a saved map.
#   In the live window: 'Set start pose', then 'Send goal'. The keyboard overrides Nav2. Q stops it.
navigate:
	@$(OPEN_VIEW)
	ssh -t $(SSH_OPTS) $(ROBOT_HOST) "$(SESSION) navigate"

# make real-teleop: only the keyboard (the driver or a session must be running). It overrides
# navigation while a key is held.  make view: only the live window.
real-teleop:
	ssh -t $(SSH_OPTS) $(ROBOT_HOST) "$(SESSION) teleop"

view:
	@$(OPEN_VIEW)
	ssh -t $(SSH_OPTS) $(ROBOT_HOST) "$(SESSION) view"

# Save the map of a session that is still running, from another terminal (the old map with
# the same name is kept on the robot as name.<date>), then copy the maps here.
real-map-save:
	ssh $(SSH_OPTS) $(ROBOT_HOST) "$(SESSION) save"
	@$(MAKE) --no-print-directory real-maps

# Copy the robot's saved maps to real_maps/ here (backup, and for git). Nothing is deleted.
real-maps:
	@mkdir -p $(PKG_DIR)/real_maps
	@rsync -a -e "ssh $(SSH_OPTS)" $(ROBOT_HOST):$(ROBOT_WS)/real_maps/ $(PKG_DIR)/real_maps/ \
		&& echo "Maps copied to $(PKG_DIR)/real_maps/" || echo "(could not copy the maps from the robot)"

# List the saved maps (the copies in real_maps/).
maps:
	@ls $(PKG_DIR)/real_maps/*.yaml >/dev/null 2>&1 && ls $(PKG_DIR)/real_maps/*.yaml | grep -v keepout | sed 's|.*/||; s|\.yaml$$||' || echo "No saved maps yet: make map"

# usage: make real-mask POLY="x1,y1 x2,y2 x3,y3 x4,y4"
real-mask:
	python3 $(PKG_DIR)/scripts/make_keepout_mask.py $(PKG_DIR)/maps/$(SITE_MAP).yaml "$(POLY)" --out $(PKG_DIR)/maps/$(SITE_MAP)_keepout

real-nav:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover navigation.launch.py use_sim_time:=false map:=$(PKG_DIR)/maps/$(SITE_MAP).yaml keepout_mask:=$(PKG_DIR)/maps/$(SITE_MAP)_keepout.yaml"

real-demo:
	bash -c "source $(WORKSPACE_DIR)/install/setup.bash && ros2 launch startover real_robot.launch.py"
