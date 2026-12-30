function [map_img, resolution, origin, pts_xyz] = load_maps_and_astar_demo(map_name)
% SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
% SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
%LOAD_MAPS_AND_ASTAR_DEMO Load saved Hexapod 2D PGM/YAML map & 3D PLY cloud in MATLAB.
%   Works in BASE MATLAB (no toolboxes required!). If Navigation Toolbox is
%   installed, also creates a binaryOccupancyMap and plots a sample A* route
%   between two free interior cells.
%
%   Supported map_name values:
%     'small_warehouse' (default), 'factory', 'warehouse_forklifts',
%     'office', 'hospital', 'army_forest', 'army_extreme',
%     'lab_505_marik_center', 'room_404_hostel_shivaji'
%
%   Usage:
%     load_maps_and_astar_demo();
%     load_maps_and_astar_demo('army_extreme');
%     load_maps_and_astar_demo('lab_505_marik_center');

    if nargin < 1 || isempty(map_name)
        map_name = 'small_warehouse';
    end

    p = hexapod_params();
    if ismember(map_name, {'lab_505_marik_center', 'room_404_hostel_shivaji'})
        base_dir = p.ros1_maps_dir;
        yaml_file = fullfile(base_dir, [map_name '.yaml']);
        ply_file = '';
    else
        base_dir = p.isaac_maps_dir;
        yaml_file = fullfile(base_dir, [map_name '_map.yaml']);
        ply_file = fullfile(base_dir, [map_name '_pointcloud_3d.ply']);
    end

    if ~isfile(yaml_file)
        error('Map YAML not found: %s', yaml_file);
    end

    [pgm_name, resolution, origin] = parse_map_yaml(yaml_file);
    pgm_file = fullfile(base_dir, pgm_name);
    map_img = imread(pgm_file);

    pts_xyz = zeros(0, 3);
    pts_rgb = zeros(0, 3);
    if ~isempty(ply_file) && isfile(ply_file)
        [pts_xyz, pts_rgb] = read_ascii_ply_xyzrgb(ply_file);
    end

    fprintf('[MATLAB] Loaded %s: %dx%d px @ %.3f m/px, origin=[%.2f, %.2f], %d 3D points\n', ...
        map_name, size(map_img, 2), size(map_img, 1), resolution, origin(1), origin(2), size(pts_xyz, 1));

    figure('Name', ['Hexapod Map + 3D Cloud: ' map_name], ...
           'Color', 'w', 'Position', [80 80 1240 540]);

    % Panel 1: 2D Occupancy Grid (+ optional Navigation Toolbox A*)
    if ~isempty(pts_xyz)
        subplot(1, 2, 1);
    end
    occ_norm = double(map_img) / 255.0;
    [h, w] = size(occ_norm);
    x_vec = origin(1) + (0:w-1) * resolution;
    y_vec = origin(2) + (0:h-1) * resolution;
    imagesc(x_vec, y_vec, flipud(occ_norm));
    colormap(gca, gray); set(gca, 'YDir', 'normal'); axis image; hold on;
    xlabel('X (m)'); ylabel('Y (m)');
    title(sprintf('2D Occupancy Grid: %s (%.2f m/px)', strrep(map_name, '_', '\_'), resolution));

    % Optional A* path using Navigation Toolbox if available
    if exist('binaryOccupancyMap', 'file') == 2 && exist('plannerAStarGrid', 'file') == 2
        occ_bin = flipud(occ_norm < 0.35);
        bmap = binaryOccupancyMap(occ_bin, 1.0 / resolution);
        bmap.GridLocationInWorld = [origin(1), origin(2)];
        inflate(bmap, 0.25);

        [free_r, free_c] = find(~occupancyMatrix(bmap));
        if numel(free_r) > 20
            s_idx = max(1, round(0.15 * numel(free_r)));
            g_idx = min(numel(free_r), round(0.85 * numel(free_r)));
            start_rc = [free_r(s_idx), free_c(s_idx)];
            goal_rc  = [free_r(g_idx), free_c(g_idx)];
            planner = plannerAStarGrid(bmap);
            path_rc = plan(planner, start_rc, goal_rc);
            if ~isempty(path_rc)
                path_xy = grid2world(bmap, path_rc);
                plot(path_xy(:, 1), path_xy(:, 2), 'c-', 'LineWidth', 2.0, 'DisplayName', 'A* Path');
                plot(path_xy(1, 1), path_xy(1, 2), 'go', 'MarkerFaceColor', 'g', 'DisplayName', 'Start');
                plot(path_xy(end, 1), path_xy(end, 2), 'rs', 'MarkerFaceColor', 'r', 'DisplayName', 'Goal');
                legend('Location', 'best');
            end
        end
    end

    % Panel 2: 3D Height-Colored Point Cloud
    if ~isempty(pts_xyz)
        subplot(1, 2, 2);
        scatter3(pts_xyz(:, 1), pts_xyz(:, 2), pts_xyz(:, 3), 6, pts_rgb, 'filled');
        axis equal; grid on; view(135, 32);
        xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
        title(sprintf('3D Point Cloud (%d vertices)', size(pts_xyz, 1)));
    end
end

function [pgm_name, res, origin] = parse_map_yaml(yaml_file)
    txt = fileread(yaml_file);
    pgm_tok = regexp(txt, 'image:\s*(\S+)', 'tokens', 'once');
    res_tok = regexp(txt, 'resolution:\s*([0-9eE+\-\.]+)', 'tokens', 'once');
    ori_tok = regexp(txt, 'origin:\s*\[\s*([0-9eE+\-\.]+)\s*,\s*([0-9eE+\-\.]+)', 'tokens', 'once');
    pgm_name = pgm_tok{1};
    res = str2double(res_tok{1});
    origin = [str2double(ori_tok{1}), str2double(ori_tok{2})];
end

function [xyz, rgb] = read_ascii_ply_xyzrgb(ply_file)
    fid = fopen(ply_file, 'r');
    if fid == -1
        error('Cannot open PLY file: %s', ply_file);
    end
    n_verts = 0;
    while true
        line = fgetl(fid);
        if ~ischar(line)
            fclose(fid);
            error('Invalid PLY header: %s', ply_file);
        end
        if startsWith(line, 'element vertex ')
            n_verts = str2double(strtrim(extractAfter(line, 'element vertex ')));
        elseif strcmp(strtrim(line), 'end_header')
            break;
        end
    end
    raw = fscanf(fid, '%f %f %f %f %f %f', [6, n_verts])';
    fclose(fid);
    xyz = raw(:, 1:3);
    rgb = max(0.0, min(1.0, raw(:, 4:6) / 255.0));
end
