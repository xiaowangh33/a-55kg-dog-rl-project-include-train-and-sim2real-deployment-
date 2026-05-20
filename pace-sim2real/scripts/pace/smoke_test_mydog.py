# Smoke test for Isaac-Pace-MyDog-v0 environment
# Verifies that the task can be instantiated without running fitting.

"""Launch Isaac Sim Simulator first."""
import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Smoke test for MyDog PACE environment.")
parser.add_argument("--num_envs", type=int, default=1, help="Number of environments.")
parser.add_argument("--task", type=str, default="Isaac-Pace-MyDog-v0", help="Task name.")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

"""Rest everything follows."""
import gymnasium as gym
import torch

import isaaclab_tasks  # noqa: F401
from isaaclab_tasks.utils import parse_env_cfg

import pace_sim2real.tasks  # noqa: F401 — registers Isaac-Pace-MyDog-v0


def main():
    # Check if the task is registered
    if args_cli.task not in gym.envs.registry:
        print(f"ERROR: Task '{args_cli.task}' not found in gym registry.")
        # List all Pace/MyDog tasks
        for tid in sorted(gym.envs.registry.keys()):
            if "Pace" in tid or "MyDog" in tid or "pace" in tid.lower() or "mydog" in tid.lower():
                print(f"  Available: {tid}")
        return

    print(f"[OK] Task '{args_cli.task}' found in registry.")

    # Parse the config
    env_cfg = parse_env_cfg(args_cli.task, device=args_cli.device, num_envs=args_cli.num_envs)
    print(f"[OK] Config parsed. Robot: {env_cfg.sim2real.robot_name}")
    print(f"[OK] Joint order: {env_cfg.sim2real.joint_order}")
    print(f"[OK] Bounds params shape: {env_cfg.sim2real.bounds_params.shape}")
    print(f"[OK] Data dir: {env_cfg.sim2real.data_dir}")

    # Create environment
    env = gym.make(args_cli.task, cfg=env_cfg)
    print(f"[OK] Environment created.")
    print(f"[INFO] Observation space: {env.observation_space}")
    print(f"[INFO] Action space: {env.action_space}")

    # Get articulation object and print joint names
    articulation = env.unwrapped.scene["robot"]
    print(f"\n[ROBOT INFO]")
    print(f"  Number of joints: {articulation.num_joints}")
    print(f"  Joint names (order as parsed by Isaac Lab):")
    for i, name in enumerate(articulation.joint_names):
        print(f"    [{i}] {name}")

    # Verify all 12 expected joints are found
    expected = env_cfg.sim2real.joint_order
    actual = articulation.joint_names
    print(f"\n[JOINT ORDER VERIFICATION]")
    print(f"  Expected order (Isaac training):")
    for i, name in enumerate(expected):
        found = "OK" if name in actual else "MISSING"
        print(f"    [{i}] {name} — {found}")

    missing = [n for n in expected if n not in actual]
    extra = [n for n in actual if "Hip" in n or "Knee" in n]
    if missing:
        print(f"\n  WARNING: Missing joints: {missing}")
    else:
        print(f"\n  All 12 expected joints found.")

    print(f"\n  Actuator joints found: {extra}")

    # Simple reset test
    obs, _ = env.reset()
    print(f"\n[SMOKE TEST PASSED] Environment reset OK. Observation shape: {obs['policy']['joint_pos'].shape}")

    env.close()
    print("Environment closed.")


if __name__ == "__main__":
    main()
    simulation_app.close()
