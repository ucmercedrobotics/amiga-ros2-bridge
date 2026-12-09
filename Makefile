IMAGE:=ghcr.io/ucmercedrobotics/amiga-ros2-bridge
WORKSPACE:=amiga-ros2-bridge
NOVNC:=ghcr.io/ucmercedrobotics/docker-novnc
BASE_IMAGE=ghcr.io/ucmercedrobotics/ros2-kortex-control:${IMAGE_TAG}
MACHINE_NAME?=agx

PORT:=12346
LORA_PORT?=/dev/ttyUSB0
LORA_ROBOTS?=robot1,robot2,robot3
# This robot's fleet-unique coordination ID, 1..255. Two robots sharing one
# silently dedup each other's traffic away, so it has no safe default and is
# meant to be overridden per robot.
NODE_ID?=1
PAYLOAD:=true

AGENT_MODEL?=hosted_vllm/openai/gpt-oss-120b
AGENT_API_BASE?=http://100.88.70.65:8000/v1
VLM_URL?=http://100.88.70.65:8001/v1/chat/completions
ARCH := $(shell uname -m)
PLATFORM := linux/amd64
ARCH_TAG:=amd64
CUDA_MOUNT:=

# Select the build platform/tag purely from the CPU architecture.
ifneq (,$(filter $(ARCH),arm64 aarch64))
	PLATFORM := linux/arm64/v8
	ARCH_TAG:=arm64
endif

OS := $(shell uname -s)
IS_JETSON := $(shell test -f /etc/nv_tegra_release && echo 1)
HAS_NVIDIA_GPU := $(shell command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi -L >/dev/null 2>&1 && echo 1)
NVIDIA_INJECTS := $(shell nvidia-container-cli info >/dev/null 2>&1 && echo 1)
IN_CONTAINER := $(shell test -f /.dockerenv && echo 1)

ifeq ($(IN_CONTAINER),1)
else ifeq ($(OS),Darwin)
	# No GPU passthrough on Docker Desktop; nothing to add.
else ifeq ($(IS_JETSON),1)
ifeq ($(NVIDIA_INJECTS),1)
	IMAGE_VARIANT := thor
	CUDA_MOUNT := --runtime=nvidia --gpus all
else
	IMAGE_VARIANT := jetson
	CUDA_HOST_PATH := $(shell readlink -f /usr/local/cuda 2>/dev/null)
ifeq (,$(wildcard $(CUDA_HOST_PATH)/targets/*/lib/libcudart.so))
	CUDA_HOST_PATH := $(shell ls -d /usr/local/cuda-*.* 2>/dev/null | sort -V | tail -1)
endif
ifeq (,$(CUDA_HOST_PATH))
	CUDA_MOUNT := --runtime=nvidia
$(warning No CUDA toolkit found under /usr/local -- CUDA nodes will not run.)
else
	CUDA_MOUNT := --runtime=nvidia \
		-v $(CUDA_HOST_PATH):/usr/local/cuda:ro \
		-v /usr/lib/aarch64-linux-gnu:/usr/lib/aarch64-linux-gnu-host:ro \
		-e LD_LIBRARY_PATH=/usr/local/cuda/lib64:/usr/local/cuda/targets/aarch64-linux/lib/:/usr/lib/aarch64-linux-gnu-host/openblas-pthread:/usr/lib/aarch64-linux-gnu-host/:/usr/lib/aarch64-linux-gnu-host/nvidia
endif
endif
else ifeq ($(HAS_NVIDIA_GPU),1)
	CUDA_MOUNT := --gpus all
endif

# Thor and JetPack 6 boards are both arm64, but an image built for one cannot
# run on the other (CUDA 13/sm_110 vs CUDA 12.6), so the GPU variant is part of
# the tag instead of the architecture alone. This has to match the tag the
# base image was published under.
IMAGE_TAG := $(ARCH_TAG)
ifneq (,$(IMAGE_VARIANT))
IMAGE_TAG := $(ARCH_TAG)-$(IMAGE_VARIANT)
endif

repo-init:
	python3 -m pip install pre-commit && \
	pre-commit install

shell:
	CONTAINER_PS=$(shell docker ps -q --filter ancestor=${IMAGE}:${IMAGE_TAG} --filter status=running | head -n1) && \
	docker exec -it $${CONTAINER_PS} bash

manifest:
	mkdir -p manifests
	rsync -av --include '*/' --include 'package.xml' --exclude '*' amiga* manifests/

build-image: manifest
	docker build --platform ${PLATFORM} . -t ${IMAGE}:${IMAGE_TAG} --target base --build-arg BASE_IMAGE=${BASE_IMAGE}

vnc:
	docker run -d --rm --net=host \
	--name=novnc \
	${NOVNC}

udev:
	cp udev/99-ucm.rules /etc/udev/rules.d && \
	udevadm control --reload-rules && \
	udevadm trigger

bash: udev
	docker run -it --rm \
	--name=amiga-demo \
	--net=host \
	--privileged \
	${CUDA_MOUNT} \
	--env="DISPLAY=:2" \
	-v .:/${WORKSPACE}:Z \
	-v /${WORKSPACE}/manifests \
	-v ~/.ssh:/root/.ssh:ro \
	-v /dev/:/dev/ \
	-e FASTDDS_DEFAULT_PROFILE_FILE=file:///${WORKSPACE}/dds/${MACHINE_NAME}.xml \
	-e AGENT_MODEL=${AGENT_MODEL} \
	-e AGENT_API_BASE=${AGENT_API_BASE} \
	-e VLM_URL=${VLM_URL} \
	${IMAGE}:${IMAGE_TAG} bash

deps:
	rosdep install --from-paths . --ignore-src -r -y

clean:
	rm -rf build/ install/ log/

bringup:
	ros2 launch amiga_bringup brain_bringup.launch.py

amiga-streams:
	ros2 launch amiga_ros2_bridge amiga_streams.launch.py

twist:
	ros2 launch amiga_ros2_bridge twist_control.launch.py

joy:
	ros2 launch amiga_ros2_teleop joy.launch.py

foxglove:
	ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8766

lora:
	ros2 launch amiga_lora lora_bridge.launch.py serial_port:=${LORA_PORT}

lora-sim:
	ros2 launch amiga_lora lora_sim.launch.py robots:=${LORA_ROBOTS}

coordinator:
	ros2 launch amiga_ros2_coordinator coordinator.launch.py \
		node_id:=${NODE_ID}

# Exactly what .github/workflows/ci.yml runs, in the same image, so a red build
# can be reproduced without pushing. Not the dev image: that one is 14-25 GB
# and no GitHub-hosted runner has the disk for it, so CI uses stock ros-base
# (~1 GB) and rosdep-installs only what scripts/ci/packages.txt declares.
# Output goes to build/ci and install/ci to leave a full workspace build alone.
# The named volume is the local stand-in for the workflow's cache: it keeps the
# BehaviorTree.ROS2 underlay across runs so only the first one pays for it.
CI_IMAGE:=ros:humble-ros-base
CI_RUN=docker run --rm -v $(CURDIR):/${WORKSPACE}:Z -w /${WORKSPACE} \
	-v amiga-ci-underlay:/opt/underlay_ws \
	-e BUILD_BASE=build/ci -e INSTALL_BASE=install/ci

ci-test:
	${CI_RUN} ${CI_IMAGE} ./scripts/ci/run_tests.sh

# The ament copyright/flake8/pep257 checks CI reports but does not gate on.
ci-lint:
	${CI_RUN} -e LINTERS=only ${CI_IMAGE} ./scripts/ci/run_tests.sh

oakd:
	ros2 launch amiga_ros2_oakd amiga_cameras.launch.py

# The model every agent reasons with, as one service (/llm/ask). Model and
# endpoint come from AGENT_MODEL / AGENT_API_BASE above.
LLM_QUESTION ?= Say hello in five words.
llm:
	ros2 run amiga_llm_bridge llm_server --ros-args \
		-p model:=${AGENT_MODEL} \
		-p api_base:=${AGENT_API_BASE}

llm-ask:
	ros2 service call /llm/ask amiga_llm_interfaces/srv/LlmAsk "{system: 'You are a helpful assistant.', user: '${LLM_QUESTION}'}"

VLM_IMAGE_TOPIC ?= /oak0/rgb/image_raw
# VLM_URL is defined once at the top of this file, with the other two model
# endpoints. It used to be declared here as well, defaulting to localhost --
# but a second `?=` on a variable the top already set is dead: the first
# assignment wins and this one silently does nothing. Point it somewhere else
# per invocation instead:
#
#     VLM_URL=http://localhost:8001/v1/chat/completions make vlm
VLM_QUESTION ?= Describe what you see.
vlm:
	ros2 run amiga_vlm_bridge vlm_server --ros-args \
		-p image_topic:=${VLM_IMAGE_TOPIC} \
		-p vlm_url:=${VLM_URL} \
		-p system_prompt:="You are a helpful assistant describing a farm robot's camera view."

vlm-ask:
	ros2 service call /vlm/ask amiga_vlm_interfaces/srv/VlmAsk "{question: '${VLM_QUESTION}'}"

description:
	ros2 launch amiga_ros2_description urdf.launch.py

localization:
	ros2 launch amiga_localization bringup.launch.py

mission-interface:
	ros2 run amiga_ros2_behavior_tree bt_runner --ros-args -p mission_port:=${PORT} -p mission_payload_length_included:=${PAYLOAD}

amiga:
	./scripts/bringup_amiga_tmux.sh

ROBOT_COUNT ?= 3
PERSON ?= 20
sim:
	ros2 launch amiga_ros2_gazebo sim_bringup.launch.py \
		robot_count:=$(ROBOT_COUNT) \
		spawn_person:=$(PERSON)

# Spreading factor of the simulated radio, 6..12. Time on air doubles per step,
# so this is the dial on how much coordination traffic the fleet can sustain.
LORA_SF ?= 7
# Set COORDINATION=false to bring up the robots without the radio layer.
COORDINATION ?= true
# AGENTS=true adds a full LLM stack per robot (world state, arbiter, mission
# planner, triage, note). Needs AGENT_MODEL/AGENT_API_BASE set -- see
# amiga_shedding_agents/README.md. It also switches the coordinators over to asking
# those agents instead of their local stubs.
AGENTS ?= false
# VLM=true gives each robot a vlm_server, so its triage agent can ask what the
# camera sees. Needs AGENTS=true, since triage is the only caller, and a vision
# model on VLM_URL -- a different model and endpoint from AGENT_API_BASE, which
# stays pointed at the agents' reasoning model.
VLM ?= false

# The simulated task-shedding fleet: `sim` plus a radio, a coordinator and,
# with AGENTS=true, the agents, per robot.
fleet-sim:
	ros2 launch amiga_shedding_bringup fleet_sim.launch.py \
		robot_count:=$(ROBOT_COUNT) \
		launch_coordination:=$(COORDINATION) \
		launch_agents:=$(AGENTS) \
		launch_vlm:=$(VLM) \
		vlm_url:=$(VLM_URL) \
		spawn_person:=$(PERSON) \
		lora_spreading_factor:=$(LORA_SF)

# One command, one working demo: a simulated fleet, a real LLM behind both
# reasoning points, and a real BT failure. Every robot runs a real mission with
# real GPS/orchard data (the checked-in examples/*.bin payloads) and the full
# 144-tree orchard; all the trees exist. What is broken is one robot's depth
# camera, so it drives to its trees perfectly well and aborts for real only
# when it tries to SAMPLE one -- the same "No point cloud available." the real
# segmentation node logs. That fault is this robot's alone, so the work it
# sheds is work a peer with a working camera can actually take, which is what
# drives the pipeline: local LLM repair, arbiter rejection, budget exhausted,
# triage escalation, a real auction among the still-healthy robots, and the
# winner's LLM splicing the absorbed task into its own plan.
# Nothing is hand-injected on a topic or service; see experiments/demo_llm_auction.sh
# for the full explanation, the tmux layout, and why the fault has to be a
# camera rather than a missing tree.
# Needs AGENT_MODEL / AGENT_API_BASE set first (amiga_shedding_agents/README.md).
llm-demo:
	./experiments/demo_llm_auction.sh

vlm-demo:
	./experiments/demo_vlm_human.sh

truck-demo:
	OBSTRUCTION=truck ./experiments/demo_vlm_human.sh

harvest-demo:
	MISSION=harvest OBSTRUCTION=none ./experiments/demo_vlm_human.sh

blinded-demo:
	BLINDED=1 OBSTRUCTION=none ./experiments/demo_vlm_human.sh

missing-tree-demo:
	./experiments/demo_missing_tree.sh

stuck-robot-demo:
	./experiments/demo_stuck_robot.sh

opportunistic-tree-demo:
	./experiments/demo_opportunistic_tree.sh

vlm-demo-stop:
	./experiments/demo_vlm_human.sh stop

# Ends a run completely. `tmux kill-session` alone does not: ros_gz_sim's
# `ign gazebo` server outlives the launch that started it, and the orphans
# accumulate until they starve the next run's Nav2 into never activating.
llm-demo-stop:
	./experiments/demo_llm_auction.sh stop

kortex-home:
	ros2 topic pub /joint_trajectory_controller/joint_trajectory trajectory_msgs/JointTrajectory "{ \
	joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6], \
	points: [ \
	{ positions: [0.0, -0.785398, -2.0, 0.0, -0.436332, 1.5708], time_from_start: { sec: 10 } }, \
	] \
	}" -1
