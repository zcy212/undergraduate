% Compare_Vel.m  Unified comparison for legacy filters and Vel-family filters.

script_dir = fileparts(mfilename('fullpath'));
addpath(script_dir);

data_candidates = { ...
    fullfile(script_dir, 'Data', '0.2'), ...
    fullfile(fileparts(script_dir), '..', 'DATA', '0.2')};
data_path = '';
for idx = 1:numel(data_candidates)
    candidate = data_candidates{idx};
    if isfolder(candidate)
        data_path = candidate;
        break;
    end
end
if isempty(data_path)
    error('Compare_Vel:MissingData', ...
        'Expected dataset folder not found. Checked: %s', strjoin(data_candidates, ', '));
end
thesis_dir = fullfile(script_dir, 'zcy_undergraduate_thesis');
image_dir = fullfile(thesis_dir, 'images');
table_dir = fullfile(thesis_dir, 'tables');

% Legacy Compare.m parameter sets (39D prior, 24D measurement).
tau2p_old = ones(39,1);
tau2r_old = ones(24,1);
lambdap_old = ones(39,1);
lambdar_old = ones(24,1);
rhor_old = ones(24,1);
nu_r_old = 1e10 * ones(24, 1);
rhop1_old = ones(39 - 24, 1);

rhop_eskf = [rhop1_old; ones(12,1); ones(12,1)];
nu_p_eskf = [1e10 * ones(39 - 24,1); 1e10 * ones(12,1); 1e10 * ones(12,1)];
params_eskf = struct('tau2p', tau2p_old, 'tau2r', tau2r_old, ...
    'lambdap', lambdap_old, 'lambdar', lambdar_old, ...
    'rhop', rhop_eskf, 'rhor', rhor_old, 'nu_p', nu_p_eskf, 'nu_r', nu_r_old);

rhop_mkc = [rhop1_old; ones(12,1); ones(12,1)];
nu_p_mkc = [1e10 * ones(39 - 24,1); ones(12,1); ones(12,1)];
params_mkc = struct('tau2p', tau2p_old, 'tau2r', tau2r_old, ...
    'lambdap', lambdap_old, 'lambdar', lambdar_old, ...
    'rhop', rhop_mkc, 'rhor', rhor_old, 'nu_p', nu_p_mkc, 'nu_r', nu_r_old);

rhop_vb = [rhop1_old; 0.8 * ones(12,1); 0.995 * ones(12,1)];
nu_p_vb = [1e10 * ones(39 - 24,1); ones(12,1); ones(12,1)];
params_vb = struct('tau2p', tau2p_old, 'tau2r', tau2r_old, ...
    'lambdap', lambdap_old, 'lambdar', lambdar_old, ...
    'rhop', rhop_vb, 'rhor', rhor_old, 'nu_p', nu_p_vb, 'nu_r', nu_r_old);

% Vel-family parameter sets (27D prior, 12D measurement).
tau2p_vel = ones(27,1);
tau2r_vel = ones(12,1);
lambdap_vel = ones(27,1);
lambdar_vel = ones(12,1);
rhop_vel = [ones(15,1); 0.9 * ones(12,1)];
nu_p_vel = [1e10 * ones(15,1); 10 * ones(12,1)];
rhop_liekf = [ones(15,1); 0.935 * ones(12,1)];
nu_p_liekf = [1e10 * ones(15,1); ones(12,1)];

params_eskf_vel = struct('tau2p', tau2p_vel, 'tau2r', tau2r_vel, ...
    'lambdap', lambdap_vel, 'lambdar', lambdar_vel, ...
    'rhop', rhop_vel, 'rhor', ones(12,1), ...
    'nu_p', nu_p_vel, 'nu_r', 1e10 * ones(12,1));

params_ikf = struct('tau2p', tau2p_vel, 'tau2r', tau2r_vel, ...
    'lambdap', lambdap_vel, 'lambdar', lambdar_vel, ...
    'rhop', rhop_liekf, 'rhor', ones(12,1), ...
    'nu_p', nu_p_liekf, 'nu_r', 1e10 * ones(12,1), ...
    'enable_prior_vb', false, 'enable_meas_vb', false);

params_ikf_mkc = struct('nu_foot', 1, 'tau2_foot', 1, 'cx_min', 0);

params_liekf_prior = struct('tau2p', tau2p_vel, 'tau2r', tau2r_vel, ...
    'lambdap', lambdap_vel, 'lambdar', lambdar_vel, ...
    'rhop', rhop_liekf, 'rhor', ones(12,1), ...
    'nu_p', nu_p_liekf, 'nu_r', 1e10 * ones(12,1), ...
    'enable_prior_vb', true, 'enable_meas_vb', false);

params_liekf_meas = struct('tau2p', tau2p_vel, 'tau2r', tau2r_vel, ...
    'lambdap', lambdap_vel, 'lambdar', lambdar_vel, ...
    'rhop', rhop_liekf, 'rhor', 0.95 * ones(12,1), ...
    'nu_p', nu_p_liekf, 'nu_r', 50 * ones(12,1), ...
    'enable_prior_vb', false, 'enable_meas_vb', true);

params_liekf_dual = struct('tau2p', tau2p_vel, 'tau2r', tau2r_vel, ...
    'lambdap', lambdap_vel, 'lambdar', lambdar_vel, ...
    'rhop', rhop_liekf, 'rhor', 0.95 * ones(12,1), ...
    'nu_p', nu_p_liekf, 'nu_r', 50 * ones(12,1), ...
    'enable_prior_vb', true, 'enable_meas_vb', true);

fprintf('===== Dataset: %s =====\n\n', data_path);

fprintf('Running ESKF_Fun ...\n');
[pose_eskf, pos_rmse_eskf, vel_rmse_eskf, att_rmse_eskf] = ESKF_Fun(data_path, params_eskf);

fprintf('Running ESKF_MKC_Fun ...\n');
[pose_mkc, pos_rmse_mkc, vel_rmse_mkc, att_rmse_mkc] = ESKF_MKC_Fun(data_path, params_mkc);

fprintf('Running ESKF_VB_Fun ...\n');
[pose_vb, pos_rmse_vb, vel_rmse_vb, att_rmse_vb] = ESKF_VB_Fun(data_path, params_vb);

fprintf('Running ESKF_Vel_Fun ...\n');
[pose_eskf_vel, pos_rmse_eskf_vel, vel_rmse_eskf_vel, att_rmse_eskf_vel] = ...
    ESKF_Vel_Fun(data_path, params_eskf_vel);

fprintf('Running IKF_Fun ...\n');
[pose_ikf, pos_rmse_ikf, vel_rmse_ikf, att_rmse_ikf] = ...
    IKF_Fun(data_path, params_ikf);

fprintf('Running IKF_MKC_Fun ...\n');
[pose_ikf_mkc, pos_rmse_ikf_mkc, vel_rmse_ikf_mkc, att_rmse_ikf_mkc] = ...
    IKF_MKC_Fun(data_path, params_ikf_mkc);

fprintf('Running LIEKF_Vel_Fun (prior-only VB) ...\n');
[pose_liekf_prior, pos_rmse_liekf_prior, vel_rmse_liekf_prior, att_rmse_liekf_prior] = ...
    LIEKF_Vel_Fun(data_path, params_liekf_prior);

fprintf('Running LIEKF_Vel_Fun (measurement-only VB) ...\n');
[pose_liekf_meas, pos_rmse_liekf_meas, vel_rmse_liekf_meas, att_rmse_liekf_meas] = ...
    LIEKF_Vel_Fun(data_path, params_liekf_meas);

fprintf('Running LIEKF_Vel_Fun (dual-side VB) ...\n');
[pose_liekf_dual, pos_rmse_liekf_dual, vel_rmse_liekf_dual, att_rmse_liekf_dual] = ...
    LIEKF_Vel_Fun(data_path, params_liekf_dual);

legacy_results = [ ...
    make_result('ESKF', pose_eskf, pos_rmse_eskf, vel_rmse_eskf, att_rmse_eskf), ...
    make_result('ESKF_MKC', pose_mkc, pos_rmse_mkc, vel_rmse_mkc, att_rmse_mkc), ...
    make_result('ESKF_VB', pose_vb, pos_rmse_vb, vel_rmse_vb, att_rmse_vb)];

vel_results = [ ...
    make_result('ESKF_Vel', pose_eskf_vel, pos_rmse_eskf_vel, vel_rmse_eskf_vel, att_rmse_eskf_vel), ...
    make_result('IKF', pose_ikf, pos_rmse_ikf, vel_rmse_ikf, att_rmse_ikf), ...
    make_result('IKF_MKC', pose_ikf_mkc, pos_rmse_ikf_mkc, vel_rmse_ikf_mkc, att_rmse_ikf_mkc), ...
    make_result('LIEKF_Vel_PriorVB', pose_liekf_prior, pos_rmse_liekf_prior, vel_rmse_liekf_prior, att_rmse_liekf_prior), ...
    make_result('LIEKF_Vel_MeasVB', pose_liekf_meas, pos_rmse_liekf_meas, vel_rmse_liekf_meas, att_rmse_liekf_meas), ...
    make_result('LIEKF_Vel_DualVB', pose_liekf_dual, pos_rmse_liekf_dual, vel_rmse_liekf_dual, att_rmse_liekf_dual)];

all_results = [legacy_results, vel_results];

print_group_tables('Legacy Algorithms', legacy_results);
print_group_tables('Vel Algorithms', vel_results);
print_group_tables('All Algorithms', all_results);
save_chapter4_artifacts(image_dir, table_dir, all_results, vel_results, data_path);

fprintf('\n===== Unified compare finished =====\n');

function result = make_result(name, pose, pos_rmse, vel_rmse, att_rmse)
result = struct('name', name, 'pose', pose, ...
    'pos_rmse', pos_rmse(:), 'vel_rmse', vel_rmse(:), 'att_rmse', att_rmse(:));
end

function save_chapter4_artifacts(image_dir, table_dir, all_results, vel_results, data_path)
if ~isfolder(image_dir)
    mkdir(image_dir);
end
if ~isfolder(table_dir)
    mkdir(table_dir);
end

write_rmse_summary(fullfile(table_dir, 'chapter4_rmse_summary.tex'), all_results);

gt_path = fullfile(data_path, 'gazebo_path.xlsx');
if ~isfile(gt_path), gt_path = fullfile(data_path, 'gazebo_path.xls'); end
ground_truth_data = read_spreadsheet(gt_path);

t = vel_results(1).pose.t;
num_steps = min(numel(t), size(ground_truth_data, 1));
t = t(1:num_steps);
p_true = ground_truth_data(1:num_steps, 2:4)';

selected_names = {'ESKF_Vel', 'IKF', 'IKF_MKC', 'LIEKF_Vel_PriorVB', ...
    'LIEKF_Vel_MeasVB', 'LIEKF_Vel_DualVB'};
selected = select_results(vel_results, selected_names);

fig = figure('Visible', 'off', 'Position', [100, 100, 760, 520]);
plot(p_true(1,:), p_true(2,:), 'k-', 'LineWidth', 2.0); hold on;
for idx = 1:numel(selected)
    p_est = selected(idx).pose.p(:, 1:num_steps);
    plot(p_est(1,:), p_est(2,:), 'LineWidth', 1.2);
end
grid on; axis equal;
xlabel('x / m'); ylabel('y / m');
legend_entries = [{'Ground truth'}, {selected.name}];
legend(legend_entries, 'Interpreter', 'none', 'Location', 'best');
title('Base XY trajectory');
save_figure_pair(fig, image_dir, 'chapter4_xy_trajectory');
close(fig);

fig = figure('Visible', 'off', 'Position', [100, 100, 760, 520]);
for idx = 1:numel(selected)
    p_est = selected(idx).pose.p(:, 1:num_steps);
    err_norm = sqrt(sum((p_est - p_true).^2, 1));
    plot(t, err_norm, 'LineWidth', 1.2); hold on;
end
grid on;
xlabel('t / s'); ylabel('position error norm / m');
legend({selected.name}, 'Interpreter', 'none', 'Location', 'best');
title('Base position error norm');
save_figure_pair(fig, image_dir, 'chapter4_position_error_norm');
close(fig);

fprintf('Saved Chapter 4 artifacts to:\n  %s\n  %s\n', image_dir, table_dir);
end

function selected = select_results(results, names)
selected = repmat(results(1), 1, 0);
for name_idx = 1:numel(names)
    for result_idx = 1:numel(results)
        if strcmp(results(result_idx).name, names{name_idx})
            selected(end + 1) = results(result_idx); %#ok<AGROW>
            break;
        end
    end
end
end

function write_rmse_summary(filepath, results)
fid = fopen(filepath, 'w');
if fid < 0
    error('Compare_Vel:TableWriteFailed', 'Cannot write %s', filepath);
end
cleanup = onCleanup(@() fclose(fid));

fprintf(fid, '%% Auto-generated by Compare_Vel.m. Do not edit by hand.\n');
fprintf(fid, '\\begin{table}[htbp]\n');
fprintf(fid, '    \\centering\n');
fprintf(fid, '    \\caption{不同算法的基座状态估计 RMSE 对比}\\label{tab:chap4_rmse_summary}\n');
fprintf(fid, '    \\begin{tabular}{lccc}\\toprule\n');
fprintf(fid, '        算法 & 位置 RMSE/m & 速度 RMSE/(m\\,/s) & 姿态 RMSE/rad \\\\ \\midrule\n');
for idx = 1:numel(results)
    pos_norm = sqrt(sum(results(idx).pos_rmse.^2));
    vel_norm = sqrt(sum(results(idx).vel_rmse.^2));
    att_norm = sqrt(sum(results(idx).att_rmse.^2));
    fprintf(fid, '        %s & %.4f & %.4f & %.4f \\\\\n', ...
        latex_escape(results(idx).name), pos_norm, vel_norm, att_norm);
end
fprintf(fid, '        \\bottomrule\n');
fprintf(fid, '    \\end{tabular}\n');
fprintf(fid, '\\end{table}\n');
end

function text_out = latex_escape(text_in)
text_out = strrep(text_in, '_', '\_');
end

function save_figure_pair(fig, image_dir, basename)
pdf_path = fullfile(image_dir, [basename, '.pdf']);
png_path = fullfile(image_dir, [basename, '.png']);
try
    exportgraphics(fig, pdf_path, 'ContentType', 'vector');
    exportgraphics(fig, png_path, 'Resolution', 220);
catch
    print(fig, pdf_path, '-dpdf', '-painters');
    print(fig, png_path, '-dpng', '-r220');
end
end

function print_group_tables(group_name, results)
fprintf('\n');
fprintf('===== %s =====\n', group_name);
print_metric_table('Base Position RMSE (m)', results, 'pos_rmse', ...
    'RMSE_x', 'RMSE_y', 'RMSE_z', 'norm');
print_metric_table('Base Velocity RMSE (m/s)', results, 'vel_rmse', ...
    'RMSE_x', 'RMSE_y', 'RMSE_z', 'norm');
print_metric_table('Attitude RMSE (rad)', results, 'att_rmse', ...
    'RMSE_roll', 'RMSE_pitch', 'RMSE_yaw', 'norm(rad)');
end

function print_metric_table(title_text, results, field_name, col1, col2, col3, col4)
fprintf('\n');
fprintf('========== %s ==========\n', title_text);
fprintf('%-20s   %-10s   %-10s   %-10s   %-10s\n', 'Algorithm', col1, col2, col3, col4);
fprintf('%s\n', repmat('-', 1, 72));
for idx = 1:numel(results)
    values = results(idx).(field_name);
    value_norm = sqrt(sum(values.^2));
    fprintf('%-20s   %.4f       %.4f       %.4f       %.4f\n', ...
        results(idx).name, values(1), values(2), values(3), value_norm);
end
end
