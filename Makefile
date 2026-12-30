# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
# One-word command center for HEXAPOD_SIMULATION_SICK_SLAM (Linux / WSL2 / macOS)
.PHONY: help check setup setup-deps test rviz gazebo slam mujoco mujoco-seated mujoco-rl rl-eval \
        isaac warehouse army-forest army-extreme factory matlab \
        docker-melodic docker-noetic docker-humble docker-jazzy docker-2026 docker-2027 docker-mujoco

SHELL := /usr/bin/env bash

help:
	@echo "HEXAPOD_SIMULATION_SICK_SLAM — Make Targets"
	@echo "  make check          Audit OS, ROS distros, Docker, Conda, uv, GPU, Isaac Sim, MATLAB"
	@echo "  make test           Run automated integrity, mesh, map, parity & kinematics test suite"
	@echo "  make setup          Build detected ROS workspace + isolated MuJoCo venv"
	@echo "  make setup-deps     Same as setup + install missing Ubuntu apt deps"
	@echo "  make rviz           Launch RViz (ROS 1) or RViz2 (ROS 2) isolated"
	@echo "  make gazebo         Launch Gazebo Classic or Modern Gazebo (ros_gz)"
	@echo "  make slam           Launch SICK SLAM Arena + SLAM Toolbox + RViz/RViz2"
	@echo "  make mujoco         Launch MuJoCo 3D IMU-stabilized showcase"
	@echo "  make mujoco-seated  Launch 12 zero-load seated gestures on 11 spikes"
	@echo "  make mujoco-rl      Run pretrained 1.5M-step PPO policy live"
	@echo "  make rl-eval        Benchmark all 9 RL evaluation modes"
	@echo "  make isaac          Launch NVIDIA Isaac Sim standalone walker"
	@echo "  make warehouse      Run Isaac Sim Digital Twin Warehouse autonomy"
	@echo "  make army-forest    Run Isaac Sim Army Forest grassy terrain recon"
	@echo "  make army-extreme   Run Isaac Sim EXTREME off-road proving ground"
	@echo "  make factory        Run offline procedural 3D factory autonomy"
	@echo "  make matlab         Launch MATLAB cleanly (libstdc++ isolation)"
	@echo "  make docker-noetic  | docker-melodic | docker-humble | docker-jazzy"
	@echo "  make docker-2026    (Lyrical LTS) | docker-2027 (Rolling/Makoa preview) | docker-mujoco"

check:
	@bash scripts/setup_auto.sh --check-only

test:
	@python3 -m unittest discover -s tests -v

setup:
	@bash scripts/setup_auto.sh

setup-deps:
	@bash scripts/setup_auto.sh --install-deps

rviz:
	@bash scripts/launch_rviz.sh

gazebo:
	@bash scripts/launch_gazebo.sh

slam:
	@bash scripts/launch_slam.sh

mujoco:
	@bash scripts/launch_mujoco.sh showcase

mujoco-seated:
	@bash scripts/launch_mujoco.sh seated

mujoco-rl:
	@bash scripts/launch_mujoco.sh rl

rl-eval:
	@bash scripts/launch_mujoco.sh eval

isaac:
	@bash scripts/launch_isaac.sh --mode walk --gait wave

warehouse:
	@bash isaac_sim/hexapod_isaac_factory/launch_dtw_warehouse.sh

army-forest:
	@bash isaac_sim/hexapod_isaac_factory/launch_army_forest.sh

army-extreme:
	@bash isaac_sim/hexapod_isaac_factory/launch_army_extreme.sh

factory:
	@bash isaac_sim/hexapod_isaac_factory/launch_factory_live.sh

matlab:
	@bash -c 'source scripts/env_isolate.sh matlab && matlab -desktop -sd "$(CURDIR)/matlab"'

docker-melodic:
	@docker compose -f docker/docker-compose.yml run --rm melodic

docker-noetic:
	@docker compose -f docker/docker-compose.yml run --rm noetic

docker-humble:
	@docker compose -f docker/docker-compose.yml run --rm humble

docker-jazzy:
	@docker compose -f docker/docker-compose.yml run --rm jazzy

docker-2026:
	@docker compose -f docker/docker-compose.yml run --rm ros2_2026

docker-2027:
	@docker compose -f docker/docker-compose.yml run --rm ros2_2027

docker-mujoco:
	@docker compose -f docker/docker-compose.yml run --rm mujoco
