# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
NVIDIA Isaac Lab Articulation & Parallel GPU RL Environment Configuration
for HEXAPOD_SIMULATION_SICK_SLAM (18-DOF REV 3.0 Hexapod).

Matches exact MuJoCo & CAD specifications so policies trained across
4,096 parallel GPU environments transfer identically to MuJoCo & Gazebo:
  - 18x RDS3115 MG actuators (1.471 N*m, 6.28 rad/s, kp=25.0, kd=1.2)
  - 270 deg tibia stroke (+-135 deg)
  - 4.50 kg field mass
  - mu = 1.8 rubber ball shoes
"""

from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
USD_PATH = str(REPO_ROOT / "isaac_sim" / "assets" / "hexapod_rev3.usd")

# Safe reference dictionary (works even without Isaac Lab installed for inspection!)
HEXAPOD_SPECS = {
    "usd_path": USD_PATH,
    "num_dof": 18,
    "mass_kg_field": 4.50,
    "mass_kg_cad": 3.222,
    "effort_limit_nm": 1.471,
    "velocity_limit_rad_s": 6.28,
    "stiffness_kp": 25.0,
    "damping_kd": 1.2,
    "foot_friction": 1.8,
    "stand_height_m": 0.1869,
    "sit_height_m": 0.0819,
    "stand_joint_pos": {
        ".*_coxa_joint": 0.0,
        ".*_femur_joint": 0.436332,   # +25 deg
        ".*_tibia_joint": 1.134464,   # +65 deg
    },
    "sit_joint_pos": {
        ".*_coxa_joint": 0.0,
        ".*_femur_joint": -1.057670,  # -60.6 deg (11 spikes flush!)
        ".*_tibia_joint": 2.356194,   # +135.0 deg
    },
}


def build_isaaclab_articulation_cfg():
    """Return an Isaac Lab ArticulationCfg when isaaclab is installed."""
    import isaaclab.sim as sim_utils
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.assets import ArticulationCfg

    return ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=sim_utils.UsdFileCfg(
            usd_path=USD_PATH,
            activate_contact_sensors=True,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                linear_damping=0.0,
                angular_damping=0.0,
                max_depenetration_velocity=1.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=0,
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, HEXAPOD_SPECS["stand_height_m"]),
            joint_pos=HEXAPOD_SPECS["stand_joint_pos"],
        ),
        actuators={
            "rds3115_mg_servos": ImplicitActuatorCfg(
                joint_names_expr=[".*_coxa_joint", ".*_femur_joint", ".*_tibia_joint"],
                effort_limit_sim=HEXAPOD_SPECS["effort_limit_nm"],
                velocity_limit_sim=HEXAPOD_SPECS["velocity_limit_rad_s"],
                stiffness=HEXAPOD_SPECS["stiffness_kp"],
                damping=HEXAPOD_SPECS["damping_kd"],
            ),
        },
    )
