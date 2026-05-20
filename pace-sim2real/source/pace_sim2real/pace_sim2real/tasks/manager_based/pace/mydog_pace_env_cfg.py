# (c) 2025 ETH Zurich, Robotic Systems Lab / extended for MyDog robot
# Licensed under the Apache License 2.0

import torch
import os

from isaaclab.utils import configclass
from isaaclab.assets import ArticulationCfg
import isaaclab.sim as sim_utils

from pace_sim2real.utils import PaceDCMotorCfg
from pace_sim2real import PaceSim2realEnvCfg, PaceSim2realSceneCfg, PaceCfg

# ---------- URDF path ----------
_MYDOG_ASSET_DIR = os.path.dirname(os.path.realpath(__file__)) + "/../../../assets/mydog"
MYDOG_URDF_PATH = os.path.join(_MYDOG_ASSET_DIR, "urdf", "dog_4.3.urdf")

# ---------- joint order (Isaac training order: grouped by type) ----------
MYDOG_JOINT_ORDER = [
    "FL_HipX_joint", "FR_HipX_joint", "HL_HipX_joint", "HR_HipX_joint",
    "FL_HipY_joint", "FR_HipY_joint", "HL_HipY_joint", "HR_HipY_joint",
    "FL_Knee_joint", "FR_Knee_joint", "HL_Knee_joint", "HR_Knee_joint",
]

# ---------- MyDog Actuator ----------
# PaceDCMotorCfg extends DCMotorCfg with encoder_bias and max_delay fields.
# Stiffness/damping here are the SIMULATION defaults (overridden per-experiment by fit data).
# The joint_names_expr uses regex to match all 12 revolute joints.
MYDOG_PACE_ACTUATOR_CFG = PaceDCMotorCfg(
    joint_names_expr=[".*HipX_joint", ".*HipY_joint", ".*Knee_joint"],
    saturation_effort=200.0,   # higher than ANYmal because rated torques: HipX/Y=84Nm, Knee=180Nm
    effort_limit=150.0,        # conservative effort limit
    velocity_limit=18.0,       # rad/s, from URDF joint limits
    stiffness={".*": 120.0},    # default Kp (N·m/rad) — override via PaceDCMotor programmatically in fit script
    damping={".*": 2.2},       # default Kd (N·m·s/rad) — override via PaceDCMotor programmatically in fit script
    encoder_bias={".*": 0.0},  # encoder bias in radians (fitted)
    friction={".*": 0.0},      # static (Coulomb) friction coefficient (Nm), to be fitted
    dynamic_friction={".*": 0.0},  # dynamic friction coefficient (Nm), modeled same as Coulomb if equal
    viscous_friction={".*": 0.0},  # viscous friction coefficient (Nm·s/rad), to be fitted
    max_delay=20,              # max delay in simulation steps (400Hz → 50ms max)
)


# ---------- MyDog Articulation (URDF-based, no pre-made USD) ----------
MYDOG_ARTICULATION_CFG = ArticulationCfg(
    spawn=sim_utils.UrdfFileCfg(
        asset_path=MYDOG_URDF_PATH,
        fix_base=True,                       # fixed-base identification (robot mounted to ground)
        activate_contact_sensors=False,
        joint_drive=sim_utils.UrdfFileCfg.JointDriveCfg(
            gains=sim_utils.UrdfFileCfg.JointDriveCfg.PDGainsCfg(
                stiffness={".*": 80.0},     # default Kp, overridden by actuator config
            ),
        ),
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            retain_accelerations=False,
            linear_damping=0.0,
            angular_damping=0.0,
            max_linear_velocity=1000.0,
            max_angular_velocity=1000.0,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=True,
            solver_position_iteration_count=4,
            solver_velocity_iteration_count=0,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.6),
        joint_pos={
            ".*HipX_joint": 0.0,
            ".*HipY_joint": -0.8,
            ".*Knee_joint": 1.2,
        },
    ),
    actuators={"legs": MYDOG_PACE_ACTUATOR_CFG},
)


# ---------- PACE parameter config for MyDog ----------
@configclass
class MyDogPaceCfg(PaceCfg):
    """Pace configuration for MyDog 12-DoF MIT-style quadruped robot.

    Optimizes 49 parameters:
        - armature (12)
        - viscous damping (12)
        - Coulomb friction (12)
        - encoder bias (12)
        - global delay (1)

    To switch Kp/Kd for data collection groups, change the ``stiffness`` and ``damping``
    in MYDOG_PACE_ACTUATOR_CFG or override them in the fit script.
    """

    robot_name: str = "mydog"
    # Default data_dir — change this per Kp group (e.g. "mydog/kp_80/chirp_data.pt")
    data_dir: str = "mydog/kp_120/chirp_data.pt"
    bounds_params: torch.Tensor = torch.zeros((49, 2))
    joint_order: list[str] = MYDOG_JOINT_ORDER

    def __post_init__(self):
        # armature bounds: [1e-5, 2.0] kg·m²
        self.bounds_params[:12, 0] = 1e-5
        self.bounds_params[:12, 1] = 2.0
        # viscous damping bounds: [0.0, 15.0] N·m·s/rad
        self.bounds_params[12:24, 0] = 0.0
        self.bounds_params[12:24, 1] = 15.0
        # Coulomb friction bounds: [0.0, 3.5] N·m
        self.bounds_params[24:36, 0] = 0.0
        self.bounds_params[24:36, 1] = 3.5
        # encoder bias bounds: [-0.25, 0.25] rad
        self.bounds_params[36:48, 0] = -0.25
        self.bounds_params[36:48, 1] = 0.25
        # global time delay bounds: [0, 20] simulation steps
        self.bounds_params[48, 0] = 0.0
        self.bounds_params[48, 1] = 20.0


# ---------- Scene config ----------
@configclass
class MyDogPaceSceneCfg(PaceSim2realSceneCfg):
    """Scene configuration for MyDog robot in PACE Sim2Real environment."""

    robot: ArticulationCfg = MYDOG_ARTICULATION_CFG.replace(
        prim_path="{ENV_REGEX_NS}/Robot",
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 0.6),
            joint_pos={
                ".*HipX_joint": 0.0,
                ".*HipY_joint": -0.8,
                ".*Knee_joint": 1.2,
            },
        ),
        actuators={"legs": MYDOG_PACE_ACTUATOR_CFG},
    )


# ---------- Full environment config ----------
@configclass
class MyDogPaceEnvCfg(PaceSim2realEnvCfg):
    """Environment configuration for MyDog PACE sim2real task."""

    scene: MyDogPaceSceneCfg = MyDogPaceSceneCfg()
    sim2real: PaceCfg = MyDogPaceCfg()

    def __post_init__(self):
        super().__post_init__()
        # 400 Hz simulation / control (same as ANYmal example)
        self.sim.dt = 0.0025
        self.decimation = 1
