clear; clc; close all;
% Add local src folder to MATLAB path (ESKF_VB/src)
script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, 'src'));

% ---------- Single-model ESKF (equivalent to IMM with only model 1 - rolling) ----------
% Data path: parent folder's DATA/0.2
 data_path = 'D:\坚果云\Kalman&Learning\四足定位\四足定位\四足调试-lsl1\DATA\0.2\';  % modify to switch dataset
%data_path = 'D:\坚果云\Kalman&Learning\四足定位\四足定位\四足数据集\flat ground\1.1\';

try
    % 支持 .xlsx 或同名 .xls，并用 read_spreadsheet 兼容“假 .xls”文本表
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

d0_measure_speed = leg_data(:, 5:7)';
d1_measure_speed = leg_data(:, 18:20)';
d2_measure_speed = leg_data(:, 31:33)';
d3_measure_speed = leg_data(:, 44:46)';

d0_omega = leg_data(:, 8:10)';
d1_omega = leg_data(:, 21:23)';
d2_omega = leg_data(:, 34:36)';
d3_omega = leg_data(:, 47:49)';

d0_force = leg_data(:, 11:13)';
d1_force = leg_data(:, 24:26)';
d2_force = leg_data(:, 37:39)';
d3_force = leg_data(:, 50:52)';

contact_0_raw = leg_data(:, 14)';
contact_1_raw = leg_data(:, 27)';
contact_2_raw = leg_data(:, 40)';
contact_3_raw = leg_data(:, 53)';

%%
% ---------- 支撑态判别：更保守策略（x,y,z轴可设不同确认采样数） ----------
% 仅当原始接触信号连续为1（>0.5）在x,y,z各轴分别达到对应确认采样数后，才判定为支撑态(1)
stance_confirmation_samples = [0, 0, 0];  % 可调：[n_x, n_y, n_z] 各轴支撑态确认所需连续采样数，标量则三轴相同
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
foot_mass = 0.06;

%% ---------- Noise parameters ----------
noise_scale =0.0001;  % 过程噪声和测量噪声整体缩放因子 (可调，1.0=不变)
gyro_noise_std = 0.002 * ones(3,1);
gyro_bias_noise_std = 0.001 * ones(3,1);
accel_noise_std = 0.04 * ones(3,1);
accel_bias_noise_std = 0.001 * ones(3,1);
contact_noise_std = 0.05 * ones(3,1) *0.5;
encoder_noise_std = deg2rad(0.8) * ones(3,1);
foot_vel_noise_std = 0.1 * ones(3,1);

base_pose_std = [0.01 * ones(3,1); 0.01 * ones(3,1)];
base_velocity_std = 0.01 * ones(3,1);
contact_position_std = 0.1 * ones(3,1);
contact_foot_velocity_std = 0.1 * ones(3,1);
gyro_bias_std = 0.01 * ones(3,1);
accel_bias_std = 0.1 * ones(3,1);
forward_kinematics_std = 0.06 * ones(3,1);
foot_velocity = 0.0001 * ones(3,1)*10;
foot_contact_velocity = 0.001 * ones(3,1);

Qg = diag(gyro_noise_std.^2) * noise_scale;
Qbg = diag(gyro_bias_noise_std.^2) * noise_scale;
Qa = diag(accel_noise_std.^2) * noise_scale;
Qba = diag(accel_bias_noise_std.^2) * noise_scale;
Qco = diag(contact_noise_std.^2) * noise_scale;
Qe = diag(encoder_noise_std.^2) * noise_scale;
Np = diag(forward_kinematics_std.^2) * noise_scale;
Qfv = diag(foot_vel_noise_std.^2) * noise_scale;
Rfv = diag(foot_velocity.^2) * noise_scale;
Rcv = diag(foot_contact_velocity.^2) * noise_scale; 


%% ---------- VB (Variational Bayesian) parameters ----------
tau2p = ones(39,1);
tau2r = ones(24,1);
lambdap = ones(39,1);
lambdar = ones(24,1);

rhop1 = ones(39-24, 1);
rhop2 = ones(12, 1);
rhop3 = ones(12, 1);
rhop = [rhop1; rhop2; rhop3];
rhor = ones(24,1);
nu_p1 = 1e10 * ones(39-24, 1);
nu_p2 = 1e10 * ones(12, 1); % foot p
nu_p3 = 1e10 * ones(12, 1);  % foot v
nu_p = [nu_p1;nu_p2;nu_p3];
nu_r = 1e10 * ones(24, 1);

%
dt = 0.001;
end_time = 37.0;
time = 0:dt:end_time;
num_steps = min([length(time), size(acce_,2), size(gyro_,2), size(position_true,2), num_rows]);
fprintf('num_steps = %d\n', num_steps);

xe = zeros(4, num_steps);
EP = zeros(num_steps, 39);
CX = zeros(num_steps, 39);
lambdap_history = zeros(num_steps, 39);
nu_p_history = zeros(num_steps, 39);

% ---------- Initial state ----------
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
fv0 = zeros(3,1);
fv1 = zeros(3,1);
fv2 = zeros(3,1);
fv3 = zeros(3,1);

% History buffers
p_history_1 = zeros(3, num_steps);
v_history_1 = zeros(3, num_steps);
o_history_1 = zeros(3, num_steps);
q_history_1 = zeros(4, num_steps);
d0_history_raw = zeros(3, num_steps);
d1_history_raw = zeros(3, num_steps);
d2_history_raw = zeros(3, num_steps);
d3_history_raw = zeros(3, num_steps);
fv0_history_raw = zeros(3, num_steps);
fv1_history_raw = zeros(3, num_steps);
fv2_history_raw = zeros(3, num_steps);
fv3_history_raw = zeros(3, num_steps);
o_true = zeros(3, num_steps);
position_true_resampled = position_true(:, 1:num_steps);
R_true_resampled = R_true_quat(:, 1:num_steps);
time_plot = (0:num_steps-1) * dt;

% Initial covariance（与 noise_scale 同步缩放，使整体缩放时状态估计更一致）
P0 = blkdiag(diag(base_pose_std(1:3).^2), ...
        diag(base_pose_std(4:6).^2), ...
        diag(base_velocity_std.^2), ...
        diag(gyro_bias_std.^2), ...
        diag(accel_bias_std.^2), ...
        diag(contact_position_std.^2), ...
        diag(contact_position_std.^2), ...
        diag(contact_position_std.^2), ...
        diag(contact_position_std.^2), ...
        diag(contact_foot_velocity_std.^2), ...
        diag(contact_foot_velocity_std.^2), ...
        diag(contact_foot_velocity_std.^2), ...
        diag(contact_foot_velocity_std.^2) ...
        ) * noise_scale;


% ===== Single-model ESKF main loop with VB update (equivalent to IMM model 1 + VB) =====
[X, theta] = construct_state(R_, v_, p_, d0, d1, d2, d3, fv0, fv1, fv2, fv3, ba_, bg_);
P = P0;
tic;
for i = 1:num_steps
    % Prediction (model 1 - rolling)
    [X_pred, theta_pred, P_pred, F] = predict_state_rolling(X, theta, P, gyro_, acce_, dt, gravity, i, ...
        contact_0, contact_1, contact_2, contact_3, Qg, Qa, Qco, Qfv, Qbg, Qba);
    % VB Update (forward kinematics + Variational Bayesian noise estimation)
    [X, theta, P, tau2p, tau2r, lambdap, lambdar, nu_p, nu_r, EP_row, CX_row] = update_state_forwardkinematics_rolling_VB( ...
        X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, ...
        d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, ...
        d0_omega, d1_omega, d2_omega, d3_omega, foot_radius, ...
        i, Qe, Np, Rcv, tau2p, tau2r, lambdap, lambdar, rhop, rhor, nu_p, nu_r);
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
    fv0_history_raw(:, i) = X(:,10);
    fv1_history_raw(:, i) = X(:,11);
    fv2_history_raw(:, i) = X(:,12);
    fv3_history_raw(:, i) = X(:,13);
end
t_loop_vb = toc;

t_used = time(1:num_steps);
c0_used = contact_0(1:num_steps);
c1_used = contact_1(1:num_steps);
c2_used = contact_2(1:num_steps);
c3_used = contact_3(1:num_steps);

% ---------- RMSE ----------
rmse_before = compute_rmse(p_history_1(:, 1:num_steps), position_true_resampled(:, 1:num_steps));
fprintf('=== Main loop time (ESKF): %.2f s ===\n', t_loop_vb);
fprintf('=== Base position RMSE (ESKF with VB - rolling model) ===\n');
fprintf('RMSE_x = %.4f m, RMSE_y = %.4f m, RMSE_z = %.4f m\n', rmse_before(1), rmse_before(2), rmse_before(3));

% ---------- Plotting ----------
plot_results(t_used, p_history_1(:, 1:num_steps), position_true_resampled(:, 1:num_steps), ...
    o_history_1(:, 1:num_steps), o_true(:, 1:num_steps));

% VB diagnostics: EP and CX vs time
% State order: rot(1-3), p(4-6), v(7-9), ba(10-12), bg(13-15), d0(16-18), d1(19-21), d2(22-24), d3(25-27), fv0-3(28-39)
% Shading: stance (contact=1) for each leg - Leg0 green, Leg1 blue, Leg2 orange, Leg3 red
figure('Position', [100, 100, 1200, 800]);
ax1 = subplot(2, 1, 1);
plot(t_used, EP(:, 16:18), 'LineWidth', 1); hold on;
shade_contact(ax1, c0_used, t_used, [0.2 0.7 0.2], 0.08);  % Leg0 stance - green
shade_contact(ax1, c1_used, t_used, [0.2 0.4 0.9], 0.08);  % Leg1 stance - blue
shade_contact(ax1, c2_used, t_used, [1 0.6 0], 0.08);      % Leg2 stance - orange
shade_contact(ax1, c3_used, t_used, [0.9 0.2 0.2], 0.08);  % Leg3 stance - red
legend('EP p_x', 'EP p_y', 'EP p_z', 'Location', 'best');
title('EP (state innovation) vs Time'); xlabel('Time (s)'); grid on;
ax2 = subplot(2, 1, 2);
plot(t_used, CX(:, 16:18), 'LineWidth', 1); hold on;
shade_contact(ax2, c0_used, t_used, [0.2 0.7 0.2], 0.08);
shade_contact(ax2, c1_used, t_used, [0.2 0.4 0.9], 0.08);
shade_contact(ax2, c2_used, t_used, [1 0.6 0], 0.08);
shade_contact(ax2, c3_used, t_used, [0.9 0.2 0.2], 0.08);
legend('CX p_x', 'CX p_y', 'CX p_z', 'Location', 'best');
title('CX (precision scaling) vs Time'); xlabel('Time (s)'); grid on;
sgtitle('position: EP and CX over time (shaded: Leg0 green, Leg1 blue, Leg2 orange, Leg3 red = stance)');
linkaxes([ax1, ax2], 'x')


figure('Position', [100, 100, 1200, 800]);
ax1 = subplot(2, 1, 1);
plot(t_used, EP(:, 28:30), 'LineWidth', 1); hold on;
shade_contact(ax1, c0_used, t_used, [0.2 0.7 0.2], 0.08);  % Leg0 stance - green
shade_contact(ax1, c1_used, t_used, [0.2 0.4 0.9], 0.08);  % Leg1 stance - blue
shade_contact(ax1, c2_used, t_used, [1 0.6 0], 0.08);      % Leg2 stance - orange
shade_contact(ax1, c3_used, t_used, [0.9 0.2 0.2], 0.08);  % Leg3 stance - red
legend('EP p_x', 'EP p_y', 'EP p_z', 'Location', 'best');
title('velocity (state innovation) vs Time'); xlabel('Time (s)'); grid on;
ax2 = subplot(2, 1, 2);
plot(t_used, CX(:, 28:30), 'LineWidth', 1); hold on;
shade_contact(ax2, c0_used, t_used, [0.2 0.7 0.2], 0.08);
shade_contact(ax2, c1_used, t_used, [0.2 0.4 0.9], 0.08);
shade_contact(ax2, c2_used, t_used, [1 0.6 0], 0.08);
shade_contact(ax2, c3_used, t_used, [0.9 0.2 0.2], 0.08);
legend('CX p_x', 'CX p_y', 'CX p_z', 'Location', 'best');
title('CX (precision scaling) vs Time'); xlabel('Time (s)'); grid on;
sgtitle('velocity: EP and CX over time (shaded: Leg0 green, Leg1 blue, Leg2 orange, Leg3 red = stance)');
linkaxes([ax1, ax2], 'x')

% VB: lambdap vs time (state order: rot(1-3), p(4-6), v(7-9), ba(10-12), bg(13-15), d0(16-18), d1(19-21), d2(22-24), d3(25-27), fv0-3(28-39))
figure('Position', [100, 100, 1200, 800]);
ax1 = subplot(2, 1, 1);
plot(t_used, lambdap_history(:, 16:18), 'LineWidth', 1); hold on;
shade_contact(ax1, c0_used, t_used, [0.2 0.7 0.2], 0.08);
shade_contact(ax1, c1_used, t_used, [0.2 0.4 0.9], 0.08);
shade_contact(ax1, c2_used, t_used, [1 0.6 0], 0.08);
shade_contact(ax1, c3_used, t_used, [0.9 0.2 0.2], 0.08);
legend('\lambda_p d0_x', '\lambda_p d0_y', '\lambda_p d0_z', 'Location', 'best');
title('lambdap (position d0) vs Time'); xlabel('Time (s)'); grid on;
ax2 = subplot(2, 1, 2);
plot(t_used, lambdap_history(:, 28:30), 'LineWidth', 1); hold on;
shade_contact(ax2, c0_used, t_used, [0.2 0.7 0.2], 0.08);
shade_contact(ax2, c1_used, t_used, [0.2 0.4 0.9], 0.08);
shade_contact(ax2, c2_used, t_used, [1 0.6 0], 0.08);
shade_contact(ax2, c3_used, t_used, [0.9 0.2 0.2], 0.08);
legend('\lambda_p fv0_x', '\lambda_p fv0_y', '\lambda_p fv0_z', 'Location', 'best');
title('lambdap (velocity fv0) vs Time'); xlabel('Time (s)'); grid on;
sgtitle('lambdap over time (shaded: Leg0 green, Leg1 blue, Leg2 orange, Leg3 red = stance)');
linkaxes([ax1, ax2], 'x')

% VB: nu_p vs time
figure('Position', [100, 100, 1200, 800]);
ax1 = subplot(2, 1, 1);
plot(t_used, nu_p_history(:, 16:18), 'LineWidth', 1); hold on;
shade_contact(ax1, c0_used, t_used, [0.2 0.7 0.2], 0.08);
shade_contact(ax1, c1_used, t_used, [0.2 0.4 0.9], 0.08);
shade_contact(ax1, c2_used, t_used, [1 0.6 0], 0.08);
shade_contact(ax1, c3_used, t_used, [0.9 0.2 0.2], 0.08);
legend('\nu_p d0_x', '\nu_p d0_y', '\nu_p d0_z', 'Location', 'best');
title('nu\_p (position d0) vs Time'); xlabel('Time (s)'); grid on;
ax2 = subplot(2, 1, 2);
plot(t_used, nu_p_history(:, 28:30), 'LineWidth', 1); hold on;
shade_contact(ax2, c0_used, t_used, [0.2 0.7 0.2], 0.08);
shade_contact(ax2, c1_used, t_used, [0.2 0.4 0.9], 0.08);
shade_contact(ax2, c2_used, t_used, [1 0.6 0], 0.08);
shade_contact(ax2, c3_used, t_used, [0.9 0.2 0.2], 0.08);
legend('\nu_p fv0_x', '\nu_p fv0_y', '\nu_p fv0_z', 'Location', 'best');
title('nu\_p (velocity fv0) vs Time'); xlabel('Time (s)'); grid on;
sgtitle('nu\_p over time (shaded: Leg0 green, Leg1 blue, Leg2 orange, Leg3 red = stance)');
linkaxes([ax1, ax2], 'x')

% plot_angular_velocities(time_plot, LF(1:num_steps,9:11)', RF(1:num_steps,9:11)', LH(1:num_steps,9:11)', RH(1:num_steps,9:11)', ...
%     c0_used, c1_used, c2_used, c3_used, num_steps);
plot_foot_position_and_velocity(t_used, d0_history_raw, d1_history_raw, d2_history_raw, d3_history_raw, ...
    fv0_history_raw, fv1_history_raw, fv2_history_raw, fv3_history_raw, ...
    d0_true, d1_true, d2_true, d3_true, d0_v_true, d1_v_true, d2_v_true, d3_v_true, ...
    c0_used, c1_used, c2_used, c3_used, num_steps);


% save EP.mat EP
