clear; clc; close all;
% Add local src folder to MATLAB path (ESKF_VB/src)
script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, 'src'));

% ---------- ESKF_Vel: 状态中无足端速度，足端位置预测采用 rolling 模型 ----------
% 摆动态 fv=0，支撑态 fv = R * (skew(omega) * foot_radius_vector)
% Data path: parent folder's DATA/0.2
data_path = 'C:\Users\zzzcy\Nutstore\1\四足定位\四足数据集\0.2\';  % modify to switch dataset
try
    imu_path = fullfile(data_path, 'imu.xlsx');
    if ~isfile(imu_path), imu_path = fullfile(data_path, 'imu.xls'); end
    imu_data = read_spreadsheet(imu_path);
    [data_folder,~,~] = fileparts(imu_path);
    gt_path = fullfile(data_path, 'gazebo_path.xlsx');
    if ~isfile(gt_path), gt_path = fullfile(data_path, 'gazebo_path.xls'); end
    ground_truth_data = read_spreadsheet(gt_path);
    leg_path = fullfile(data_path, 'leg_data.xlsx');
    if ~isfile(leg_path), leg_path = fullfile(data_path, 'leg_data.xls'); end
    leg_data = read_spreadsheet(leg_path);
    lf_path = fullfile(data_path, 'gazebo_LF_FOOT.xlsx');
    if ~isfile(lf_path), lf_path = fullfile(data_path, 'gazebo_LF_FOOT.xls'); end
    LF = read_spreadsheet(lf_path);
    rf_path = fullfile(data_path, 'gazebo_RF_FOOT.xlsx');
    if ~isfile(rf_path), rf_path = fullfile(data_path, 'gazebo_RF_FOOT.xls'); end
    RF = read_spreadsheet(rf_path);
    lh_path = fullfile(data_path, 'gazebo_LH_FOOT.xlsx');
    if ~isfile(lh_path), lh_path = fullfile(data_path, 'gazebo_LH_FOOT.xls'); end
    LH = read_spreadsheet(lh_path);
    rh_path = fullfile(data_path, 'gazebo_RH_FOOT.xlsx');
    if ~isfile(rh_path), rh_path = fullfile(data_path, 'gazebo_RH_FOOT.xls'); end
    RH = read_spreadsheet(rh_path);
    disp('Loaded Excel files.');
catch e
    disp(['Excel files not found or error reading them. Error: ', e.message]);
    try
        load('data.mat');
        disp('Loaded .mat file.');
    catch e2
        error('Cannot load data files.');
    end
end
disp(['leg_data columns: ', num2str(size(leg_data, 2))]);

% Data extraction
acce_ = transpose(imu_data(:, 2:4));
gyro_ = transpose(imu_data(:, 5:7));
position_true = ground_truth_data(:, 2:4)';
R_true_quat = ground_truth_data(:, 5:8)';
velocity_true = ground_truth_data(:, 9:11)';

num_rows = min([size(imu_data,1), size(ground_truth_data,1), size(leg_data,1)]);

d0_measure_pos = leg_data(:, 2:4)';
d1_measure_pos = leg_data(:, 15:17)';
d2_measure_pos = leg_data(:, 28:30)';
d3_measure_pos = leg_data(:, 41:43)';

d0_omega = leg_data(:, 8:10)';
d1_omega = leg_data(:, 21:23)';
d2_omega = leg_data(:, 34:36)';
d3_omega = leg_data(:, 47:49)';

contact_0_raw = leg_data(:, 14)';
contact_1_raw = leg_data(:, 27)';
contact_2_raw = leg_data(:, 40)';
contact_3_raw = leg_data(:, 53)';

stance_confirmation_samples = [0, 0, 0];
if isscalar(stance_confirmation_samples)
    stance_confirmation_samples = stance_confirmation_samples * [1; 1; 1];
end
contact_0 = apply_stance_filter_xyz(contact_0_raw, stance_confirmation_samples);
contact_1 = apply_stance_filter_xyz(contact_1_raw, stance_confirmation_samples);
contact_2 = apply_stance_filter_xyz(contact_2_raw, stance_confirmation_samples);
contact_3 = apply_stance_filter_xyz(contact_3_raw, stance_confirmation_samples);

d0_true = LF(:,2:4)';
d1_true = RF(:,2:4)';
d2_true = LH(:,2:4)';
d3_true = RH(:,2:4)';

d0_v_true = LF(:,9:11)';
d1_v_true = RF(:,9:11)';
d2_v_true = LH(:,9:11)';
d3_v_true = RH(:,9:11)';

foot_radius = 0.0265;

%% ---------- Noise parameters ----------
noise_scale = 0.0001;
gyro_noise_std = 0.002 * ones(3,1);
gyro_bias_noise_std = 0.001 * ones(3,1);
accel_noise_std = 0.04 * ones(3,1);
accel_bias_noise_std = 0.001 * ones(3,1);
contact_noise_std = 0.05 * ones(3,1) * 0.5;
encoder_noise_std = deg2rad(0.8) * ones(3,1);

base_pose_std = [0.01 * ones(3,1); 0.01 * ones(3,1)];
base_velocity_std = 0.01 * ones(3,1);
contact_position_std = 0.1 * ones(3,1);
gyro_bias_std = 0.01 * ones(3,1);
accel_bias_std = 0.1 * ones(3,1);
forward_kinematics_std = 0.06 * ones(3,1);

Qg = diag(gyro_noise_std.^2) * noise_scale;
Qbg = diag(gyro_bias_noise_std.^2) * noise_scale;
Qa = diag(accel_noise_std.^2) * noise_scale;
Qba = diag(accel_bias_noise_std.^2) * noise_scale;
Qco = diag(contact_noise_std.^2) * noise_scale;
Qe = diag(encoder_noise_std.^2) * noise_scale;
Np = diag(forward_kinematics_std.^2) * noise_scale;

%% ---------- VB parameters (27 维状态：无足端速度) ----------
tau2p = ones(27,1);
tau2r = ones(24,1);
lambdap = ones(27,1);
lambdar = ones(24,1);

rhop1 = ones(15, 1);   % base: rot(3)+p(3)+v(3)+ba(3)+bg(3)
rhop2 = 0.9*ones(12, 1);   % foot positions: d0,d1,d2,d3
rhop = [rhop1; rhop2];
rhor = ones(24,1);
nu_p1 = 1e10 * ones(15, 1);
nu_p2 = 10 * ones(12, 1);
nu_p = [nu_p1; nu_p2];
nu_r = 1e10 * ones(24, 1);

dt = 0.001;
end_time = 37.0;
time = 0:dt:end_time;
num_steps = min([length(time), size(acce_,2), size(gyro_,2), size(position_true,2), num_rows]);
fprintf('num_steps = %d\n', num_steps);

EP = zeros(num_steps, 27);
CX = zeros(num_steps, 27);
lambdap_history = zeros(num_steps, 27);
nu_p_history = zeros(num_steps, 27);

% ---------- Initial state (无 fv) ----------
init_quat = R_true_quat(:, 1);
R_init = quaternion_to_rotation_matrix(init_quat);
p_ = position_true(:, 1) - [0.0; 0.0; 0.0];
v_ = zeros(3,1);
R_ = R_init;
ba_ = ones(3,1) * 3.552e-04;
bg_ = ones(3,1) * 1.655e-05;
gravity = [0.0; 0.0; -9.8];
d0 = zeros(3,1);
d1 = zeros(3,1);
d2 = zeros(3,1);
d3 = zeros(3,1);

p_history_1 = zeros(3, num_steps);
v_history_1 = zeros(3, num_steps);
o_history_1 = zeros(3, num_steps);
q_history_1 = zeros(4, num_steps);
d0_history_raw = zeros(3, num_steps);
d1_history_raw = zeros(3, num_steps);
d2_history_raw = zeros(3, num_steps);
d3_history_raw = zeros(3, num_steps);
% 用于绘图的 fv（由 rolling 公式计算，非状态量）
foot_radius_vector = [foot_radius; foot_radius; foot_radius];
fv0_history = zeros(3, num_steps);
fv1_history = zeros(3, num_steps);
fv2_history = zeros(3, num_steps);
fv3_history = zeros(3, num_steps);

o_true = zeros(3, num_steps);
position_true_resampled = position_true(:, 1:num_steps);
velocity_true_resampled = velocity_true(:, 1:num_steps);
R_true_resampled = R_true_quat(:, 1:num_steps);
time_plot = (0:num_steps-1) * dt;

% Initial covariance (27x27，无足端速度)
P0 = blkdiag(diag(base_pose_std(1:3).^2), ...
        diag(base_pose_std(4:6).^2), ...
        diag(base_velocity_std.^2), ...
        diag(accel_bias_std.^2), ...
        diag(gyro_bias_std.^2), ...
        diag(contact_position_std.^2), ...
        diag(contact_position_std.^2), ...
        diag(contact_position_std.^2), ...
        diag(contact_position_std.^2) ...
    ) * noise_scale;

% ===== ESKF_Vel main loop =====
[X, theta] = construct_state_Vel(R_, v_, p_, d0, d1, d2, d3, ba_, bg_);
P = P0;
tic;
for i = 1:num_steps
    [X_pred, theta_pred, P_pred, F] = predict_state_rolling_Vel(X, theta, P, gyro_, acce_, dt, gravity, i, ...
        contact_0, contact_1, contact_2, contact_3, ...
        d0_omega, d1_omega, d2_omega, d3_omega, foot_radius, ...
        Qg, Qa, Qco, Qbg, Qba, d0_v_true, d1_v_true, d2_v_true, d3_v_true);

    [X, theta, P, tau2p, tau2r, lambdap, lambdar, nu_p, nu_r, EP_row, CX_row] = update_state_forwardkinematics_rolling_VB_Vel( ...
        X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, ...
        d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, ...
        i, Qe, Np, tau2p, tau2r, lambdap, lambdar, rhop, rhor, nu_p, nu_r);

    EP(i, :) = EP_row;
    CX(i, :) = CX_row;
    lambdap_history(i, :) = lambdap(:)';
    nu_p_history(i, :) = nu_p(:)';

    % Store results
    v_history_1(:, i) = X(1:3, 4);
    p_history_1(:, i) = X(1:3, 5) + [0.0; 0.0; 0.0];
    o_history_1(:, i) = rotation_matrix_to_euler_angles(X(1:3, 1:3));
    q_history_1(:, i) = rotation_matrix_to_quaternion(X(1:3, 1:3));
    o_true(:, i) = quaternion_to_euler_angles(R_true_resampled(1:4, i));
    d0_history_raw(:, i) = X(:, 6);
    d1_history_raw(:, i) = X(:, 7);
    d2_history_raw(:, i) = X(:, 8);
    d3_history_raw(:, i) = X(:, 9);

    % 为绘图计算 fv（由 rolling 公式，非状态）
    R_cur = X(1:3, 1:3);
    c0 = contact_0(i) > 0.5; c1 = contact_1(i) > 0.5;
    c2 = contact_2(i) > 0.5; c3 = contact_3(i) > 0.5;
    fv0_history(:, i) = c0 * (R_cur * (skew(d0_omega(:, i)) * foot_radius_vector));
    fv1_history(:, i) = c1 * (R_cur * (skew(d1_omega(:, i)) * foot_radius_vector));
    fv2_history(:, i) = c2 * (R_cur * (skew(d2_omega(:, i)) * foot_radius_vector));
    fv3_history(:, i) = c3 * (R_cur * (skew(d3_omega(:, i)) * foot_radius_vector));
end
t_loop = toc;

t_used = time(1:num_steps);
c0_used = contact_0(1:num_steps);
c1_used = contact_1(1:num_steps);
c2_used = contact_2(1:num_steps);
c3_used = contact_3(1:num_steps);

rmse_before = compute_rmse(p_history_1(:, 1:num_steps), position_true_resampled(:, 1:num_steps));
fprintf('=== Main loop time (ESKF_Vel): %.2f s ===\n', t_loop);
fprintf('=== Base position RMSE (ESKF_Vel) ===\n');
fprintf('RMSE_x = %.4f m, RMSE_y = %.4f m, RMSE_z = %.4f m\n', rmse_before(1), rmse_before(2), rmse_before(3));

plot_results(t_used, p_history_1(:, 1:num_steps), position_true_resampled(:, 1:num_steps), ...
    o_history_1(:, 1:num_steps), o_true(:, 1:num_steps));

% VB diagnostics
figure('Position', [100, 100, 1200, 800]);
ax1 = subplot(2, 1, 1);
plot(t_used, EP(:, 16:18), 'LineWidth', 1); hold on;
shade_contact(ax1, c0_used, t_used, [0.2 0.7 0.2], 0.08);
shade_contact(ax1, c1_used, t_used, [0.2 0.4 0.9], 0.08);
shade_contact(ax1, c2_used, t_used, [1 0.6 0], 0.08);
shade_contact(ax1, c3_used, t_used, [0.9 0.2 0.2], 0.08);
legend('EP d0_x', 'EP d0_y', 'EP d0_z', 'Location', 'best');
title('EP (position d0) vs Time'); xlabel('Time (s)'); grid on;
ax2 = subplot(2, 1, 2);
plot(t_used, CX(:, 16:18), 'LineWidth', 1); hold on;
shade_contact(ax2, c0_used, t_used, [0.2 0.7 0.2], 0.08);
shade_contact(ax2, c1_used, t_used, [0.2 0.4 0.9], 0.08);
shade_contact(ax2, c2_used, t_used, [1 0.6 0], 0.08);
shade_contact(ax2, c3_used, t_used, [0.9 0.2 0.2], 0.08);
legend('CX d0_x', 'CX d0_y', 'CX d0_z', 'Location', 'best');
title('CX vs Time'); xlabel('Time (s)'); grid on;
sgtitle('ESKF_Vel: position EP and CX (shaded: stance)');
linkaxes([ax1, ax2], 'x')

plot_foot_position_and_velocity(t_used, d0_history_raw, d1_history_raw, d2_history_raw, d3_history_raw, ...
    fv0_history, fv1_history, fv2_history, fv3_history, ...
    d0_true, d1_true, d2_true, d3_true, d0_v_true, d1_v_true, d2_v_true, d3_v_true, ...
    c0_used, c1_used, c2_used, c3_used, num_steps);

plot_foot_position_error(t_used, p_history_1, v_history_1, position_true_resampled, velocity_true_resampled, ...
    c0_used, num_steps);
