# Makefile — convenience wrapper for the Nexa exoskeleton ROS 2 (Jazzy) workspace.
#
#   make            # list all targets
#   make build      # colcon build the whole workspace
#   make run        # launch the full robot app
#
# NOTE: each recipe sources ROS in its own shell; that sourcing does NOT leak
# into your interactive shell. To get `ros2` on your own prompt, run:
#   source /opt/ros/jazzy/setup.bash && source install/setup.bash
#
# Overridable vars:  make run ROS_DISTRO=humble    make can-up CAN_IF=can1

SHELL       := /bin/bash
ROS_DISTRO  ?= jazzy
ROS_SETUP   := /opt/ros/$(ROS_DISTRO)/setup.bash
WS_SETUP    := install/setup.bash
CAN_IF      ?= can0
CAN_BITRATE ?= 1000000
REMOTE      ?= robot-host

# Source ROS base + (if the workspace is already built) its install overlay.
SRC = source $(ROS_SETUP) && if [ -f $(WS_SETUP) ]; then source $(WS_SETUP); fi

.DEFAULT_GOAL := help
.PHONY: help build msgs pkg clean rebuild run sim websocket datagather \
        motor canread control lmr can-up can-down topics sync-check

help: ## Show this help
	@echo "Nexa exoskeleton workspace — targets:"
	@grep -E '^[a-zA-Z_-]+:.*?## .*$$' $(MAKEFILE_LIST) \
	  | awk 'BEGIN{FS=":.*?## "}{printf "  \033[36m%-12s\033[0m %s\n", $$1, $$2}'

## --- build ---------------------------------------------------------------
build: ## Build the whole workspace (colcon build)
	@source $(ROS_SETUP) && colcon build

msgs: ## Build only the custom interfaces (tutorial_interfaces)
	@source $(ROS_SETUP) && colcon build --packages-select tutorial_interfaces

pkg: ## Build only the node package (my_cpp_py_pkg)
	@source $(ROS_SETUP) && colcon build --packages-select my_cpp_py_pkg

clean: ## Remove build/ install/ log/ (generated dirs)
	rm -rf build install log

rebuild: clean build ## Clean, then build from scratch

## --- run -----------------------------------------------------------------
run: ## Launch the full robot app (motor + CAN read + control + LMR)
	@$(SRC) && ros2 launch nexa_robot_bringup nexa_app.launch.py

sim: ## Replay a recorded CSV as CANdata (no hardware needed)
	@$(SRC) && ros2 run my_cpp_py_pkg sensors_read_simulator.py

websocket: ## Run the WebSocket GUI / telemetry server
	@$(SRC) && ros2 run my_cpp_py_pkg websocket_server.py

datagather: ## Run the CSV data-logging node
	@$(SRC) && ros2 run my_cpp_py_pkg DataGather_node.py

motor: ## Run only the motor node (needs CAN + sudo)
	@$(SRC) && ros2 run my_cpp_py_pkg motor_executable

canread: ## Run only the CAN sensor-reader node
	@$(SRC) && ros2 run my_cpp_py_pkg canread_executable

control: ## Run only the web-tunable controller node
	@$(SRC) && ros2 run my_cpp_py_pkg Control_node_web.py

lmr: ## Run only the locomotion-mode-recognition (state) node
	@$(SRC) && ros2 run my_cpp_py_pkg LMR_node_flag.py

## --- helpers -------------------------------------------------------------
can-up: ## Bring the CAN interface up (can0 @ 1 Mbps)
	sudo ip link set $(CAN_IF) down 2>/dev/null || true
	sudo ip link set $(CAN_IF) up type can bitrate $(CAN_BITRATE)
	@echo "$(CAN_IF) up at $(CAN_BITRATE) bps"

can-down: ## Bring the CAN interface down
	sudo ip link set $(CAN_IF) down

topics: ## List active ROS topics
	@$(SRC) && ros2 topic list

sync-check: ## Compare src/ checksums against the other machine (REMOTE=robot-host)
	@diff <(find src -type f -exec md5sum {} \; | sort -k2) \
	      <(ssh $(REMOTE) 'cd ~/ros2_ws && find src -type f -exec md5sum {} \;' | sort -k2) \
	  && echo "src/ IDENTICAL with $(REMOTE)" || echo "src/ DIFFERS from $(REMOTE)"
