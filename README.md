# FarmNG Amiga ROS2 Bridge
[![github](https://img.shields.io/badge/GitHub-ucmercedrobotics-181717.svg?style=flat&logo=github)](https://github.com/ucmercedrobotics)
[![website](https://img.shields.io/badge/Website-UCMRobotics-5087B2.svg?style=flat&logo=telegram)](https://robotics.ucmerced.edu/)
[![python](https://img.shields.io/badge/Python-3.10.12-3776AB.svg?style=flat&logo=python&logoColor=white)](https://www.python.org)
[![pre-commits](https://img.shields.io/badge/pre--commit-enabled-brightgreen?logo=pre-commit&logoColor=white)](https://github.com/pre-commit/pre-commit)
[![Code style: black](https://img.shields.io/badge/code%20style-black-000000.svg)](https://github.com/psf/black)
<!-- TODO: work to enable mypy -->
<!-- [![Checked with mypy](http://www.mypy-lang.org/static/mypy_badge.svg)](http://mypy-lang.org/) -->
<!-- TODO: work to enable pydocstyle -->
<!-- [![pydocstyle](https://img.shields.io/badge/pydocstyle-enabled-AD4CD3)](http://www.pydocstyle.org/en/stable/) -->

<!-- [![arXiv](https://img.shields.io/badge/arXiv-2409.04653-b31b1b.svg)](https://arxiv.org/abs/2409.04653) -->

## Overview

A ROS2 Humble bridge to the [Amiga gRPC services](https://github.com/farm-ng/farm-ng-amiga):
it streams data from the Amiga brain and controls the Amiga through its vehicle
control APIs. It requires Amiga OS `v2.3.x`.

> [!Note]
> For a ROS Noetic bridge, see [farm-ng/amiga-ros-bridge](https://github.com/farm-ng/amiga-ros-bridge)
> (Amiga OS `v2.3.x`) or [farm-ng/amiga-ros-bridge-v1](https://github.com/farm-ng/amiga-ros-bridge-v1)
> (Amiga OS `v1.x`).

Everything runs in Docker, on your own machine or on the Amiga. The container
talks to the Amiga over Tailscale using gRPC, like farm-ng's
[ADK Brain examples](https://amiga.farm-ng.com/docs/examples/examples-index#brain-adk-examples).

This repo is a collaboration between [farm-ng](https://www.github.com/orgs/farm-ng) and
[Robotics@UC Merced](https://github.com/ucmercedrobotics), but it is **NOT** an
official farm-ng release, so we can't guarantee support or long-term
compatibility. Questions and PRs are welcome:
[open an issue](https://github.com/ucmercedrobotics/amiga-ros2-bridge/issues/new).

## Installation

1. Clone the repo, its submodules, and the nav stack's dependencies:
```bash
git clone https://github.com/ucmercedrobotics/amiga-ros2-bridge.git
cd amiga-ros2-bridge
git submodule update --init --recursive
(cd amiga-ros2-nav && vcs import < nav.repos)
```

2. Import the optional repos you need into `external/`:
```bash
make deps-arm            # Kinova arm (ros2-kortex-control)
make deps-sim            # Gazebo simulation (amiga-ros2-sim)
make deps-coordination   # fleet coordination and its experiments (amiga-ros2-coordination)
make deps-all            # all three
```
Do this before building the image: the image installs the dependencies of
every package in `external/`, and `colcon build` builds them with the rest of
the workspace. Without the arm, the behavior tree builds without `SampleLeaf`,
`HarvestFruit` and `MoveArmToPosition`.

3. Build the image:
```bash
make build-image
```

4. Optional, for GUIs: run noVNC on the same machine as the bridge, then open
`http://localhost:8080/vnc.html` (or `http://{IP}:8080/vnc.html` if remote):
```bash
make vnc
```

## Running

You need Tailscale and [access to your Brain](https://amiga.farm-ng.com/docs/ssh/)
from farm-ng's [support team](mailto:support@farm-ng.com).

1. Set your Brain's address as each `host` in
`amiga_bridge/include/service_config.json`, and keep only the
[services](https://amiga.farm-ng.com/docs/concepts/system_overview/) you want:
```json
{
    "configs": [
        {
            "name": "canbus",
            "port": 6001,
            "host": "000.000.000.000"
        },
        ...
```

2. Start the container and build:
```bash
make bash          # starts the container, in /amiga-ros2-bridge
colcon build
source install/setup.bash
```
Open more shells in the same container with `make shell`.

3. Expose the Amiga's gRPC streams as ROS2 topics:
```bash
make amiga-streams
```

4. Drive it. `make twist` converts `/cmd_vel` into Amiga CAN bus commands, and
`make joy` drives from a controller on `/dev/input/js0` (usually a PS4
controller paired with `bluetoothctl`). Switch the dashboard to auto control
first:

![dashboard in auto page](https://github.com/farm-ng/amiga-dev-kit/assets/133177230/9a8dcddf-cb5d-4e3c-95e0-0224f521ae6d)

> ⚠️ Make sure it is safe to move the robot without physically controlling it! ⚠️

### Full autonomy stack

`make bringup` launches the bridge, Oak-D cameras, URDF, localization and Nav2.
`make amiga` asks which parts to start (arm, CAN bus, Nav2 and the behavior
tree) and runs each node in its own tmux window, for debugging.

Some services, such as the Oak-D cameras, need exclusive use of the hardware.
Stop the Amiga's default drivers with `bash ./scripts/stop_amiga_services.sh`.

## Packages

- `amiga_bridge`: the gRPC bridge (`make amiga-streams`, `make twist`).
- `amiga_teleop`: joystick teleop (`make joy`).
- `amiga_oakd`: Oak-D drivers with IMU (`make oakd`); cameras are configured in `amiga_oakd/config/amiga_cameras.yaml`.
- `amiga_description`: the URDF (`make description`).
- `amiga-ros2-nav`: localization and Nav2, for UBlox RTK or the Amiga's RTK over IP (`make localization`). See its [README](amiga-ros2-nav/README.md).
- `amiga_behavior_tree`: runs [BT.CPP](https://www.behaviortree.dev/) XML missions (`make mission-interface`). See its [README](amiga_behavior_tree/README.md).
- `amiga_bt_replanning`: repairs a running mission with an LLM, checked against the mission schema. See its [README](amiga_bt_replanning/README.md).
- `amiga_llm`: an LLM behind one service, `/llm/ask` (`make llm`, `make llm-ask`).
- `amiga_vlm`: a VLM over a camera topic (`make vlm`, `make vlm-ask`). See its [README](amiga_vlm/README.md).
- `amiga_lora`: LoRa radio transport between robots (`make lora`, or `make lora-sim` without radios). See its [README](amiga_lora/README.md).
- `amiga_interfaces`: shared messages and services.

Related repos:
- [gpt-mission-planner](https://github.com/ucmercedrobotics/gpt-mission-planner): our LLM mission planner; its plans run on `amiga_behavior_tree`.
- [ros2-kortex-control](https://github.com/ucmercedrobotics/ros2-kortex-control): the Kinova arm (`make deps-arm`).
- [amiga-ros2-sim](https://github.com/ucmercedrobotics/amiga-ros2-sim): Gazebo simulation of this stack (`make deps-sim`).
- [amiga-ros2-coordination](https://github.com/ucmercedrobotics/amiga-ros2-coordination): fleet coordination, its fleet simulation and its experiments (`make deps-coordination`).

Foxglove: `make foxglove` serves on port `8766`, because farm-ng's bridge uses `8765`.

## Development

`make repo-init` installs the pre-commit hooks. To reproduce CI locally, in the same image:
```bash
make ci-test   # what gates main
make ci-lint   # ament copyright/flake8/pep257, advisory
```
The ament linters are advisory until the packages in `scripts/ci/packages.txt`
pass them; then set `LINTERS=include` on the build step in `ci.yml` and drop
the advisory step.
