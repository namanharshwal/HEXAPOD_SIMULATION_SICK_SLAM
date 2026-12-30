function robot = load_hexapod_urdf(show_poses)
% SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
% SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
%LOAD_HEXAPOD_URDF Import the 18-DOF Hexapod REV 3.0 URDF into Robotics System Toolbox.
%   Rewrites package://hexapod_spider_description/meshes URIs to absolute paths in a
%   temporary URDF so MATLAB loads all 69 STL meshes cleanly with ZERO ROS dependency!
%
%   Requires: Robotics System Toolbox (importrobot / rigidBodyTree).
%   Usage:
%     robot = load_hexapod_urdf();       % imports and plots stand + sit poses
%     robot = load_hexapod_urdf(false);  % imports only (no figure)

    if nargin < 1
        show_poses = true;
    end

    if exist('importrobot', 'file') ~= 2
        error(['Robotics System Toolbox (importrobot) is required. ' ...
               'Install it from MATLAB Add-On Explorer, or run hexapod_kinematics_demo.m (pure MATLAB).']);
    end

    p = hexapod_params();
    if ~isfile(p.urdf_path)
        error('URDF not found at: %s', p.urdf_path);
    end

    % Rewrite package:// mesh URIs to absolute file paths for standalone MATLAB import
    raw_urdf = fileread(p.urdf_path);
    meshes_uri = strrep(p.meshes_dir, '\', '/');
    patched_urdf = strrep(raw_urdf, ...
        'package://hexapod_spider_description/meshes', meshes_uri);

    tmp_urdf = fullfile(tempdir, 'hexapod_spider_rev3_matlab.urdf');
    fid = fopen(tmp_urdf, 'w');
    if fid == -1
        error('Failed to write temporary URDF: %s', tmp_urdf);
    end
    fwrite(fid, patched_urdf, 'char');
    fclose(fid);

    robot = importrobot(tmp_urdf, 'DataFormat', 'row');
    robot.Gravity = [0 0 -9.81];

    fprintf('[MATLAB] Loaded %s (%d bodies, %d DOF)\n', ...
        robot.BaseName, numel(robot.Bodies), numel(homeConfiguration(robot)));

    % Map joint names in Robotics System Toolbox order to REV 3.0 poses
    q_sit   = map_pose_to_rbt(robot, p.joint_names, p.sit_pose_rad);
    q_stand = map_pose_to_rbt(robot, p.joint_names, p.stand_pose_rad);

    if show_poses
        figure('Name', 'Hexapod REV 3.0 URDF - Sit vs Stand (MATLAB)', ...
               'Color', 'w', 'Position', [80 80 1240 540]);

        subplot(1, 2, 1);
        show(robot, q_stand, 'PreservePlot', false, 'Frames', 'off');
        title('Upright Stand (femur +25 deg, tibia +65 deg -> 0 deg vert)');
        view(135, 22); axis equal; grid on;

        subplot(1, 2, 2);
        show(robot, q_sit, 'PreservePlot', false, 'Frames', 'off');
        title('Flush Seated on 11 Spikes (femur -60.6 deg, tibia +135 deg)');
        view(135, 22); axis equal; grid on;
    end
end

function q_row = map_pose_to_rbt(robot, target_names, target_vals)
    q_row = homeConfiguration(robot);
    j_idx = 0;
    for i = 1:numel(robot.Bodies)
        jnt = robot.Bodies{i}.Joint;
        if ~strcmp(jnt.Type, 'fixed')
            j_idx = j_idx + 1;
            hit = find(strcmp(target_names, jnt.Name), 1);
            if ~isempty(hit)
                q_row(j_idx) = target_vals(hit);
            end
        end
    end
end
