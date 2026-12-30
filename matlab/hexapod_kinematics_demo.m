function results = hexapod_kinematics_demo(animate)
% SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
% SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
%HEXAPOD_KINEMATICS_DEMO Pure-MATLAB Z-axis perpendicular-tibia IK & torque demo.
%   Works in base MATLAB (R2021a-R2026b+) with NO extra toolboxes required!
%   Computes the exact REV 3.0 quintic minimum-jerk sit-to-stand trajectory,
%   verifies 0.00 deg vertical tibia alignment, and estimates static holding
%   torque + Joule heat power across the 4.50 kg field chassis.
%
%   Usage:
%     results = hexapod_kinematics_demo();       % plots + returns struct
%     results = hexapod_kinematics_demo(false);  % compute without figure

    if nargin < 1
        animate = true;
    end

    p = hexapod_params();
    t = linspace(0, 4.0, 201);  % 4.0 s smooth sit -> stand trajectory
    s = quintic_scurve(t / t(end));
    z_traj = p.base_spike_height_m + s * (p.stand_height_m - p.base_spike_height_m);

    fem_deg = zeros(size(t));
    tib_deg = zeros(size(t));
    tib_tilt_deg = zeros(size(t));
    tau_femur_nm = zeros(size(t));
    p_joule_w = zeros(size(t));

    leg_load_n = (p.field_total_mass_kg * 9.81) / 6.0;  % equal 6-leg stance share

    for k = 1:numel(t)
        [fem, tib] = z_to_vertical_tibia_ik(z_traj(k), p);
        fem_deg(k) = rad2deg(fem);
        tib_deg(k) = rad2deg(tib);
        tib_tilt_deg(k) = abs(90.0 - (fem_deg(k) + tib_deg(k)));

        % Horizontal lever arm from femur axis to vertical tibia foot contact (m)
        r_fem = p.femur_length_m * cos(fem);
        r_tib = p.tibia_outer_length_m * cos(fem + tib);
        tau_fem = leg_load_n * abs(r_fem + r_tib);
        tau_tib = leg_load_n * abs(r_tib);

        tau_femur_nm(k) = tau_fem;
        % 6-leg Joule heating estimate: P = sum((tau/Kt)^2 * Ra)
        p_joule_w(k) = 6.0 * ( ...
            (tau_fem / p.thermal_kt_nm_per_a)^2 + ...
            (tau_tib / p.thermal_kt_nm_per_a)^2 ) * p.thermal_r_armature_ohm;
    end

    results.time_s        = t;
    results.z_m           = z_traj;
    results.femur_deg     = fem_deg;
    results.tibia_deg     = tib_deg;
    results.tibia_tilt_deg = tib_tilt_deg;
    results.tau_femur_nm  = tau_femur_nm;
    results.p_joule_w     = p_joule_w;

    fprintf('[MATLAB] Sit->Stand IK complete: Z = %.1f -> %.1f mm\n', ...
        z_traj(1)*1000, z_traj(end)*1000);
    fprintf('[MATLAB] Stand pose: femur = %+6.2f deg, tibia = %+6.2f deg, tilt = %.3f deg\n', ...
        fem_deg(end), tib_deg(end), tib_tilt_deg(end));
    fprintf('[MATLAB] Peak femur torque (6-leg static): %.3f N*m / %.3f N*m stall\n', ...
        max(tau_femur_nm), p.servo_effort_limit_nm);
    fprintf('[MATLAB] Stand Joule heat power: %.2f W (avg over sweep: %.2f W)\n', ...
        p_joule_w(end), mean(p_joule_w));

    if animate
        figure('Name', 'Hexapod REV 3.0 Z-Axis IK & Thermal Profile', ...
               'Color', 'w', 'Position', [100 80 1120 680]);

        subplot(2, 2, 1);
        plot(t, z_traj * 1000, 'LineWidth', 2.0, 'Color', [0.05 0.45 0.85]);
        grid on; xlabel('Time (s)'); ylabel('Chassis Height Z (mm)');
        title('Quintic S-Curve Z-Axis Lift (Zero-Shock Start/Stop)');

        subplot(2, 2, 2);
        plot(t, fem_deg, 'LineWidth', 2.0, 'DisplayName', 'Femur (deg)'); hold on;
        plot(t, tib_deg, 'LineWidth', 2.0, 'DisplayName', 'Tibia (deg, 270° servo)');
        plot(t, tib_tilt_deg, '--', 'LineWidth', 1.6, 'DisplayName', 'Tibia Tilt from Vertical');
        grid on; legend('Location', 'best');
        xlabel('Time (s)'); ylabel('Angle (deg)');
        title('Perpendicular-Tibia Joint Trajectory');

        subplot(2, 2, 3);
        plot(t, tau_femur_nm, 'LineWidth', 2.0, 'Color', [0.85 0.33 0.10], ...
             'DisplayName', 'Static Femur Torque'); hold on;
        yline(p.servo_effort_limit_nm, 'r--', 'LineWidth', 1.5, ...
              'DisplayName', 'RDS3115 Stall (1.471 N·m)');
        grid on; legend('Location', 'best');
        xlabel('Time (s)'); ylabel('Torque (N·m)');
        title('Femur Torque Margin (4.50 kg Field Load)');

        subplot(2, 2, 4);
        plot(t, p_joule_w, 'LineWidth', 2.0, 'Color', [0.47 0.67 0.19]);
        grid on; xlabel('Time (s)'); ylabel('Power (W)');
        title('Total 18-Servo Static Joule Heat Estimate');
    end
end

function s = quintic_scurve(u)
    u = max(0.0, min(1.0, u));
    s = u.^3 .* (10.0 + u .* (-15.0 + 6.0 .* u));
end

function [femur, tibia] = z_to_vertical_tibia_ik(z_m, p)
    z = max(p.base_spike_height_m, min(0.218, z_m));
    tibia_max = deg2rad(135.0);
    sin_fem = max(-1.0, min(1.0, (z - p.tibia_outer_length_m) / p.femur_length_m));
    fem_v = asin(sin_fem);
    tib_v = 0.5 * pi - fem_v;

    if tib_v <= tibia_max + 1e-6
        femur = fem_v;
        tibia = tib_v;
    else
        tibia = tibia_max;
        a = p.femur_length_m + p.tibia_outer_length_m * cos(tibia);
        b = p.tibia_outer_length_m * sin(tibia);
        r = hypot(a, b);
        phi = atan2(b, a);
        femur = asin(max(-1.0, min(1.0, z / r))) - phi;
    end
end
