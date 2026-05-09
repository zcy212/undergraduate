function [pose, pos_rmse, vel_rmse, att_rmse] = ESKF_VB_Fun(data_path, vb_params)
% ESKF_VB_Fun  Single-model ESKF with VB (Variational Bayesian) update.
%   [pose, pos_rmse, vel_rmse, att_rmse] = ESKF_VB_Fun(data_path, vb_params)
%   data_path: 数据集路径（包含 imu.xlsx, gazebo_path.xlsx, leg_data.xlsx 等）
%   vb_params: 可选，VB 参数结构体 (tau2p, tau2r, lambdap, lambdar, rhop, rhor, nu_p, nu_r)；不传则用默认
%   pose: 结构体，pose.t 时间, pose.p 基座位置(3 x N), pose.q 四元数(4 x N)
%   pos_rmse: 基座位置 RMSE (3 x 1), 单位 m
%   vel_rmse: 基座速度 RMSE (3 x 1), 单位 m/s
%   att_rmse: 姿态欧拉角 RMSE (3 x 1), 单位 rad (roll, pitch, yaw)

fun_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(fun_dir, 'src'));

try
    % 支持 .xlsx 或同名 .xls
    imu_path = fullfile(data_path, 'imu.xlsx');
    if ~isfile(imu_path), imu_path = fullfile(data_path, 'imu.xls'); end
    imu_data = read_spreadsheet(imu_path);
    gt_path = fullfile(data_path, 'gazebo_path.xlsx');
    if ~isfile(gt_path), gt_path = fullfile(data_path, 'gazebo_path.xls'); end
    ground_truth_data = read_spreadsheet(gt_path);
    leg_path = fullfile(data_path, 'leg_data.xlsx');
    if ~isfile(leg_path), leg_path = fullfile(data_path, 'leg_data.xls'); end
    leg_data = read_spreadsheet(leg_path);
catch e
    try
        load(fullfile(data_path, 'data.mat'));
    catch e2
        error('ESKF_VB_Fun:LoadFailed', 'Cannot load data: %s', e.message);
    end
end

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

foot_radius = 0.0265;

noise_scale = 0.0001;
gyro_noise_std = 0.002 * ones(3,1);
gyro_bias_noise_std = 0.001 * ones(3,1);
accel_noise_std = 0.04 * ones(3,1);
accel_bias_noise_std = 0.001 * ones(3,1);
contact_noise_std = 0.05 * ones(3,1) * 0.5;
encoder_noise_std = deg2rad(0.8) * ones(3,1);
foot_vel_noise_std = 0.1 * ones(3,1);
base_pose_std = [0.01 * ones(3,1); 0.01 * ones(3,1)];
base_velocity_std = 0.01 * ones(3,1);
contact_position_std = 0.1 * ones(3,1);
contact_foot_velocity_std = 0.1 * ones(3,1);
gyro_bias_std = 0.01 * ones(3,1);
accel_bias_std = 0.1 * ones(3,1);
forward_kinematics_std = 0.06 * ones(3,1);
foot_velocity = 0.0001 * ones(3,1) * 10;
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

% VB parameters：由 vb_params 传入或使用默认 (ESKF_VB)
if nargin >= 2 && ~isempty(vb_params)
    tau2p = vb_params.tau2p;
    tau2r = vb_params.tau2r;
    lambdap = vb_params.lambdap;
    lambdar = vb_params.lambdar;
    rhop = vb_params.rhop;
    rhor = vb_params.rhor;
    nu_p = vb_params.nu_p;
    nu_r = vb_params.nu_r;
else
    tau2p = ones(39,1);
    tau2r = ones(24,1);
    lambdap = ones(39,1);
    lambdar = ones(24,1);
    rhop1 = ones(39-24, 1);
    rhop2 = 0.8 * ones(12, 1);
    rhop3 = 0.995 * ones(12, 1);
    rhop = [rhop1; rhop2; rhop3];
    rhor = ones(24,1);
    nu_p1 = 1e10 * ones(39-24, 1);
    nu_p2 = 1 * ones(12, 1);
    nu_p3 = 1 * ones(12, 1);
    nu_p = [nu_p1; nu_p2; nu_p3];
    nu_r = 1e10 * ones(24, 1);
end

dt = 0.001;
end_time = 37.0;
time = 0:dt:end_time;
num_steps = min([length(time), size(acce_,2), size(gyro_,2), size(position_true,2), num_rows]);

p_history_1 = zeros(3, num_steps);
v_history_1 = zeros(3, num_steps);
q_history_1 = zeros(4, num_steps);
o_history_1 = zeros(3, num_steps);
position_true_resampled = position_true(:, 1:num_steps);
R_true_resampled = R_true_quat(:, 1:num_steps);
velocity_true_resampled = velocity_true(:, 1:num_steps);
time_plot = (0:num_steps-1) * dt;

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

[X, theta] = construct_state(R_, v_, p_, d0, d1, d2, d3, fv0, fv1, fv2, fv3, ba_, bg_);
P = P0;

for i = 1:num_steps
    [X_pred, theta_pred, P_pred, ~] = predict_state_rolling(X, theta, P, gyro_, acce_, dt, gravity, i, ...
        contact_0, contact_1, contact_2, contact_3, Qg, Qa, Qco, Qfv, Qbg, Qba);
    [X, theta, P, tau2p, tau2r, lambdap, lambdar, nu_p, nu_r, ~, ~] = update_state_forwardkinematics_rolling_VB( ...
        X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, ...
        d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, ...
        d0_omega, d1_omega, d2_omega, d3_omega, foot_radius, ...
        i, Qe, Np, Rcv, tau2p, tau2r, lambdap, lambdar, rhop, rhor, nu_p, nu_r);
    v_history_1(:, i) = X(1:3, 4);
    p_history_1(:, i) = X(1:3, 5) + [0.0; 0.0; 0.0];
    q_history_1(:, i) = rotation_matrix_to_quaternion(X(1:3, 1:3));
    o_history_1(:, i) = rotation_matrix_to_euler_angles(X(1:3, 1:3));
end
o_true = zeros(3, num_steps);
for i = 1:num_steps
    o_true(:, i) = quaternion_to_euler_angles(R_true_resampled(:, i));
end

pos_rmse = compute_rmse(p_history_1(:, 1:num_steps), position_true_resampled(:, 1:num_steps));
vel_rmse = compute_rmse(v_history_1(:, 1:num_steps), velocity_true_resampled(:, 1:num_steps));
att_rmse = compute_angle_rmse_wrapped(o_history_1, o_true);

pose = struct('t', time_plot, 'p', p_history_1, 'q', q_history_1);

end
