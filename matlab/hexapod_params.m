function p = hexapod_params()
% SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
% SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
%HEXAPOD_PARAMS Single source of truth for the 18-DOF Hexapod REV 3.0 in MATLAB.
%   Matches mujoco_rl/hardware_params.py and mujoco_rl/sit_stand_controller.py
%   verbatim so kinematics, URDF, MuJoCo, Gazebo, Isaac Sim, and MATLAB agree.
%
%   Usage:
%     p = hexapod_params();

    this_dir = fileparts(mfilename('fullpath'));
    p.repo_root = fileparts(this_dir);
    p.urdf_path = fullfile(p.repo_root, 'ros1_ws', 'src', ...
        'hexapod_spider_description', 'urdf', 'hexapod_spider_description.urdf');
    p.meshes_dir = fullfile(p.repo_root, 'ros1_ws', 'src', ...
        'hexapod_spider_description', 'meshes');
    p.isaac_maps_dir = fullfile(p.repo_root, 'isaac_sim', 'hexapod_isaac_factory', 'maps');
    p.ros1_maps_dir = fullfile(p.repo_root, 'ros1_ws', 'src', 'hexapod_slam_sim', 'maps');

    % Ordered legs & joint names (18 DOF)
    p.legs = {'fl', 'ml', 'rl', 'fr', 'mr', 'rr'};
    p.joint_names = cell(1, 18);
    idx = 1;
    for i = 1:numel(p.legs)
        leg = p.legs{i};
        p.joint_names{idx} = [leg '_coxa_joint'];  idx = idx + 1;
        p.joint_names{idx} = [leg '_femur_joint']; idx = idx + 1;
        p.joint_names{idx} = [leg '_tibia_joint']; idx = idx + 1;
    end

    % REV 3.0 link lengths (meters)
    p.coxa_length_m        = 0.03400;
    p.femur_length_m       = 0.08940;
    p.tibia_length_m       = 0.11658;
    p.foot_ball_radius_m   = 0.03250;
    p.tibia_outer_length_m = p.tibia_length_m + p.foot_ball_radius_m; % 0.14908 m

    % Exact keyframe heights (REP-103 Z-up, meters)
    p.base_spike_height_m   = 0.08190;  % 11 coplanar landing spikes flush on Z=0
    p.stand_height_m        = 0.18690;  % femur=+25 deg, tibia=+65 deg (0 deg vertical tibia)
    p.stand_urdf_origin_z_m = 0.188862; % base_footprint -> base_link z in URDF
    p.lidar_offset_z_m      = 0.188755; % base_link -> lidar_link z
    p.imu_offset_z_m        = 0.025000; % base_link -> imu_link z

    % Mounting azimuths (deg, REV 3.0 URDF yaw)
    p.leg_mount_yaw_deg = [45, 90, 135, -45, -90, -135];

    % Masses & actuators (RDS3115 MG)
    p.cad_total_mass_kg          = 3.221743;
    p.cad_base_mass_kg           = 2.064031;
    p.field_total_mass_kg        = 4.50;   % chassis + LiPo + SICK MultiScan 100
    p.servo_effort_limit_nm      = 1.471;  % 15 kg*cm stall
    p.servo_velocity_limit_rad_s = 6.280;

    % Electro-thermal winding model
    p.thermal_r_armature_ohm = 1.58;
    p.thermal_kt_nm_per_a    = 0.996;
    p.thermal_r_th_c_per_w   = 8.85;
    p.thermal_c_th_j_per_c   = 14.5;

    % CAD / true 270-deg tibia servo limits (rad)
    p.cad_lower = repmat(deg2rad([-20.0, -75.0, -135.0]), 1, 6);
    p.cad_upper = repmat(deg2rad([ 20.0,  75.0,  135.0]), 1, 6);

    % Calibrated poses (all 11 spikes flush on Z=0 / vertical 0 deg tibia stand)
    p.sit_pose_rad   = repmat(deg2rad([0.0, -60.6, 135.0]), 1, 6);
    p.stand_pose_rad = repmat(deg2rad([0.0,  25.0,  65.0]), 1, 6);

    % Wave gait offsets (beta = 5/6 stance, 1/6 swing)
    p.wave_offsets = [0, 4, 2, 3, 1, 5] / 6.0; % fl, ml, rl, fr, mr, rr
end
