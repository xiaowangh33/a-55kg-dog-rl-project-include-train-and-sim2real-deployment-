# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

PACE (Precise Adaptation through Continuous Evolution) is an Isaac Lab extension for sim-to-real transfer of legged robots. It estimates actuator/joint dynamics parameters from measured data using CMA-ES optimization, then applies them to improve simulation fidelity.

## Commands

```bash
# Install PACE in editable mode (requires Isaac Lab conda env)
python -m pip install -e source/pace_sim2real

# Pre-commit checks (black --line-length 120, flake8, isort)
pre-commit run --all-files

# Build docs (Material for MkDocs)
mkdocs build

# Data collection — chirp excitation trajectory
python scripts/pace/data_collection.py --task Isaac-Pace-Anymal-D-v0 --num_envs 1

# Parameter fitting via CMA-ES (needs data/ from collection step)
python scripts/pace/fit.py --task Isaac-Pace-Anymal-D-v0 --num_envs 4096 --headless

# Visualize fitting results
python scripts/pace/plot_trajectory.py --robot_name anymal_d_sim --plot_trajectory

# Smoke test MyDog URDF-based robot
python scripts/pace/smoke_test_mydog.py --task Isaac-Pace-MyDog-v0

# RL training / playback (RSL-RL, requires Isaac Lab RL stack)
python scripts/rsl_rl/train.py --task <task-name>
python scripts/rsl_rl/play.py --task <task-name>
```

Additional utility scripts:
```bash
python scripts/list_envs.py           # List all registered Gym environments
python scripts/random_agent.py --task <task-name>   # Run random-action agent
python scripts/zero_agent.py --task <task-name>     # Run zero-action agent

# Real-robot chirp collection (MyDog hardware via shared memory)
python scripts/pace/pace_chirp_collect.py --preflight-only         # Safety preflight only
python scripts/pace/pace_chirp_collect.py --enable-real-run        # Real-robot collection
python scripts/pace/pace_chirp_collect.py --simulation             # Simulation collection (same as data_collection.py)
python scripts/pace/pace_chirp_collect.py --print-limits           # Print joint limits and order mapping
```

All scripts accept `--headless`, `--device cuda:N`, `--num_envs`. Run with `--help` for full args.

## Architecture

PACE is an Isaac Lab extension (`source/pace_sim2real/pace_sim2real/`). The package is registered via `source/pace_sim2real/config/extension.toml` and depends on `isaaclab`, `isaaclab_assets`, `isaaclab_mimic`, `isaaclab_tasks`, and `isaaclab_rl`. Additional Python deps: `psutil`, `cmaes`.

Public API (`from pace_sim2real import ...`): `PaceCfg`, `PaceSim2realEnvCfg`, `PaceSim2realSceneCfg`, `CMAESOptimizer`. Register tasks by importing `pace_sim2real.tasks`.

### Layers

```
pace_sim2real/
├── optim/              # CMA-ES optimizer
│   └── cma_es.py       #   CMAESOptimizer — population-based parameter search using cmaes library
├── tasks/manager_based/pace/
│   ├── pace_sim2real_env_cfg.py  # Base env: PaceSim2realEnvCfg, PaceCfg, PaceSim2realSceneCfg
│   ├── anymal_pace_env_cfg.py    # ANYmal D robot config (USD-based articulation)
│   ├── mydog_pace_env_cfg.py     # MyDog robot config (URDF-based articulation)
│   ├── agents/rsl_rl_ppo_cfg.py  # PPO runner config stub
│   ├── mdp/                      # MDP terms (rewards, observations — reuse isaaclab.envs.mdp)
│   └── __init__.py               # Gym env registration (Template-Pace-Sim2real-v0, Isaac-Pace-Anymal-D-v0, Isaac-Pace-MyDog-v0)
├── utils/
│   ├── pace_actuator.py     # PaceDCMotor — DCMotor subclass with encoder bias + action delay
│   ├── pace_actuator_cfg.py # PaceDCMotorCfg — config for above
│   └── paths.py             # project_root() — finds repo root via .project-root marker or .git
└── assets/mydog/urdf/       # URDF + meshes for MyDog
```

### Robot config pattern

Each robot defines three `@configclass` dataclasses inheriting from the base:

1. **`<Robot>PaceCfg(PaceCfg)`** — parameter bounds, joint order, data directory. All robots optimize 49 parameters: 12 armature + 12 viscous damping + 12 Coulomb friction + 12 encoder bias + 1 global delay.
2. **`<Robot>PaceSceneCfg(PaceSim2realSceneCfg)`** — articulation definition (USD or URDF), actuator config, spawn pose.
3. **`<Robot>PaceEnvCfg(PaceSim2realEnvCfg)`** — composes scene + pace cfg, sets sim dt/decimation.

### URDF assets

MyDog URDF/STL files live in two places:
- `mydog_description/` at repo root — the canonical URDF (`dog_4.3.urdf`), MuJoCo XML, and STL meshes
- `source/pace_sim2real/pace_sim2real/assets/mydog/urdf/` — copy used at runtime by `MyDogPaceSceneCfg`

### Joint order convention

Two orderings coexist — both use the same 12 joint names but in different sequences:
- **Deployment order** (C++ hardware code): leg-grouped — `FL_HipX, FL_HipY, FL_Knee, FR_HipX, FR_HipY, FR_Knee, ...`
- **Isaac/PACE order** (sim/fitting): type-grouped — all `HipX`, then all `HipY`, then all `Knee`

The mapping is hardcoded in `pace_chirp_collect.py` (`DEPLOY_JOINT_ORDER` / `ISAAC_JOINT_ORDER`) and `mydog_pace_env_cfg.py` (`MYDOG_JOINT_ORDER`). Data saved to `chirp_data.pt` is always in Isaac order.

### Workflow

1. `data_collection.py` (or `pace_chirp_collect.py --simulation`) — sends a chirp trajectory to the simulated robot, records joint positions → `data/<robot>/chirp_data.pt`
2. `pace_chirp_collect.py --enable-real-run` — real-robot counterpart: writes joint commands via shared memory (`/dev/shm`), runs a safety preflight check against encoder hard limits and URDF joint limits before moving the robot
3. `fit.py` — loads data, runs CMA-ES across `num_envs` parallel simulation envs. Each env uses different sampled parameters. Accumulates position errors, evolves population, logs to `logs/pace/<robot>/`
4. `plot_trajectory.py` — visualizes fitted trajectories and optimization score curves from logged data

### `PaceDCMotor`

Extends Isaac Lab's `DCMotor` with two additions critical for sim-to-real:
- **Encoder bias**: controller operates on `joint_pos - encoder_bias` instead of true joint position
- **Action delay**: torque commands go through a `DelayBuffer` with configurable per-env time lag

## Code style

- Black formatter at 120 chars (`--line-length 120`)
- isort with `--profile black`
- flake8 with google docstring convention, max complexity 30
- Python >= 3.10 (pyupgrade `--py310-plus`)
- License: Apache 2.0, with header insertion via pre-commit

## Key constraints

- Requires Isaac Sim 5.0+ for full physics fidelity (joint viscous friction, armature)
- No USD files in repo — robots are either from `isaaclab_assets` (USD-based like ANYmal) or URDF (MyDog)
- No test suite — `tests/` is in `.gitignore`; smoke-test scripts exist under `scripts/pace/`
- `data/` and `logs/` are git-ignored
