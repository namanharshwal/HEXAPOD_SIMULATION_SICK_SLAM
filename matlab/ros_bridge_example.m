% SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
% SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
%% ROS_BRIDGE_EXAMPLE Connect MATLAB ROS Toolbox to Hexapod Simulation (ROS 1 & ROS 2)
% Requires: ROS Toolbox (MATLAB R2021a-R2026b+).
% Run in a clean shell prepared by:
%   source scripts/env_isolate.sh matlab
%
% Supports BOTH:
%   - mode = 'ros2'  (Ubuntu 22.04 Humble / 24.04 Jazzy / 26.04 Lyrical / 2027 Rolling)
%   - mode = 'ros1'  (Ubuntu 18.04 Melodic / 20.04 Noetic / Conda RoboStack)

mode = 'ros2';      % change to 'ros1' for Melodic / Noetic
domain_id = 42;     % must match ROS_DOMAIN_ID in your ROS 2 sim terminal!
listen_sec = 5.0;

if strcmpi(mode, 'ros2')
    if exist('ros2node', 'file') ~= 2
        error('ROS Toolbox (ros2node) is not installed.');
    end
    setenv('ROS_DOMAIN_ID', num2str(domain_id));
    node = ros2node('/hexapod_matlab_monitor');
    fprintf('[MATLAB ROS 2] Node ready on ROS_DOMAIN_ID=%d\n', domain_id);
    disp('Active topics:');
    disp(ros2('topic', 'list', 'DomainID', domain_id));

    sub_js   = ros2subscriber(node, '/joint_states', 'sensor_msgs/JointState');
    sub_scan = ros2subscriber(node, '/scan', 'sensor_msgs/LaserScan');
    sub_imu  = ros2subscriber(node, '/imu/data', 'sensor_msgs/Imu');

    fprintf('[MATLAB ROS 2] Waiting up to %.1f s for /joint_states...\n', listen_sec);
    msg_js = receive(sub_js, listen_sec);
    fprintf('  Received %d joints; first = %s (%.3f rad)\n', ...
        numel(msg_js.name), msg_js.name{1}, msg_js.position(1));

    msg_scan = receive(sub_scan, listen_sec);
    fprintf('  Received /scan with %d beams (range_max = %.2f m)\n', ...
        numel(msg_scan.ranges), msg_scan.range_max);

    msg_imu = receive(sub_imu, listen_sec);
    fprintf('  Received /imu/data quat = [%.3f %.3f %.3f %.3f]\n', ...
        msg_imu.orientation.w, msg_imu.orientation.x, ...
        msg_imu.orientation.y, msg_imu.orientation.z);

    clear sub_js sub_scan sub_imu node;
else
    if exist('rosinit', 'file') ~= 2
        error('ROS Toolbox (rosinit) is not installed.');
    end
    rosinit('http://127.0.0.1:11311');
    sub_js = rossubscriber('/joint_states', 'sensor_msgs/JointState');
    msg_js = receive(sub_js, listen_sec);
    fprintf('[MATLAB ROS 1] Received %d joints from ROS master.\n', numel(msg_js.Name));
    rosshutdown;
end
