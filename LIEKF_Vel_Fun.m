function [pose, pos_rmse, vel_rmse, att_rmse] = LIEKF_Vel_Fun(data_path, vb_params)
% LIEKF_Vel_Fun  Left-invariant ESKF_Vel variant with configurable VB scope.
%   [pose, pos_rmse, vel_rmse, att_rmse] = LIEKF_Vel_Fun(data_path, vb_params)
%   Use vb_params.enable_prior_vb and vb_params.enable_meas_vb to select
%   standard LIEKF, prior-side VB, measurement-side VB, or dual-side VB.

fun_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(fun_dir, 'src'));

if nargin < 1 || isempty(data_path)
    data_path = fullfile(fun_dir, 'Data', '0.2');
end

try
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
        fallback_path = fullfile(data_path, 'data.mat');
        if ~isfile(fallback_path)
            fallback_path = fullfile(fun_dir, 'data.mat');
        end
        fallback_data = load(fallback_path);
        required_vars = {'imu_data', 'ground_truth_data', 'leg_data'};
        missing_mask = ~isfield(fallback_data, required_vars);
        if any(missing_mask)
            missing_vars = strjoin(required_vars(missing_mask), ', ');
            error('LIEKF_Vel_Fun:InvalidFallbackData', ...
                'Fallback data.mat is missing required variables: %s.', missing_vars);
        end

        imu_data = fallback_data.imu_data;
        ground_truth_data = fallback_data.ground_truth_data;
        leg_data = fallback_data.leg_data;
    catch load_err
        error('LIEKF_Vel_Fun:LoadFailed', ...
            'Cannot load usable data from Excel or fallback data.mat: %s / %s', ...
            e.message, load_err.message);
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

stance_confirmation_samples = [0; 0; 0];
contact_0 = apply_stance_filter_xyz(contact_0_raw, stance_confirmation_samples);
contact_1 = apply_stance_filter_xyz(contact_1_raw, stance_confirmation_samples);
contact_2 = apply_stance_filter_xyz(contact_2_raw, stance_confirmation_samples);
contact_3 = apply_stance_filter_xyz(contact_3_raw, stance_confirmation_samples);

foot_radius = 0.0265;
state_dim = 27;
meas_dim = 12;
base_state_dim = 15;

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

enable_prior_vb = true;
enable_meas_vb = false;
tau2p = ones(state_dim,1);
tau2r = ones(meas_dim,1);
lambdap = ones(state_dim,1);
lambdar = ones(meas_dim,1);
rhop = [ones(base_state_dim,1); 0.935 * ones(12,1)];
rhor = ones(meas_dim,1);
nu_p = [1e10 * ones(base_state_dim,1); ones(12,1)];
nu_r = 1e10 * ones(meas_dim,1);

if nargin >= 2 && ~isempty(vb_params)
    if isfield(vb_params, 'tau2p') && ~isempty(vb_params.tau2p), tau2p = vb_params.tau2p(:); end
    if isfield(vb_params, 'tau2r') && ~isempty(vb_params.tau2r), tau2r = vb_params.tau2r(:); end
    if isfield(vb_params, 'lambdap') && ~isempty(vb_params.lambdap), lambdap = vb_params.lambdap(:); end
    if isfield(vb_params, 'lambdar') && ~isempty(vb_params.lambdar), lambdar = vb_params.lambdar(:); end
    if isfield(vb_params, 'rhop') && ~isempty(vb_params.rhop), rhop = vb_params.rhop(:); end
    if isfield(vb_params, 'rhor') && ~isempty(vb_params.rhor), rhor = vb_params.rhor(:); end
    if isfield(vb_params, 'nu_p') && ~isempty(vb_params.nu_p), nu_p = vb_params.nu_p(:); end
    if isfield(vb_params, 'nu_r') && ~isempty(vb_params.nu_r), nu_r = vb_params.nu_r(:); end
    if isfield(vb_params, 'enable_meas_vb') && ~isempty(vb_params.enable_meas_vb)
        enable_meas_vb = logical(vb_params.enable_meas_vb(1));
    end
    if isfield(vb_params, 'enable_prior_vb') && ~isempty(vb_params.enable_prior_vb)
        enable_prior_vb = logical(vb_params.enable_prior_vb(1));
    end
end

assert(numel(tau2p) == state_dim && numel(lambdap) == state_dim && ...
    numel(rhop) == state_dim && numel(nu_p) == state_dim, ...
    'LIEKF_Vel_Fun:PriorVBSize', 'Prior-side VB hyperparameters must all be 27x1.');
assert(numel(tau2r) == meas_dim && numel(lambdar) == meas_dim && ...
    numel(rhor) == meas_dim && numel(nu_r) == meas_dim, ...
    'LIEKF_Vel_Fun:MeasVBSize', 'Measurement-side VB hyperparameters must all be 12x1.');

dt = 0.001;
end_time = 37.0;
time = 0:dt:end_time;
num_steps = min([length(time), size(acce_,2), size(gyro_,2), size(position_true,2), num_rows]);
if num_steps < 1
    error('LIEKF_Vel_Fun:NoSamples', 'No valid samples were found for the main loop.');
end

p_history_1 = zeros(3, num_steps);
v_history_1 = zeros(3, num_steps);
q_history_1 = zeros(4, num_steps);
o_history_1 = zeros(3, num_steps);
o_true = zeros(3, num_steps);

position_true_resampled = position_true(:, 1:num_steps);
velocity_true_resampled = velocity_true(:, 1:num_steps);
R_true_resampled = R_true_quat(:, 1:num_steps);
time_plot = (0:num_steps - 1) * dt;

init_quat = R_true_quat(:, 1);
R_init = quaternion_to_rotation_matrix(init_quat);
p_ = position_true(:, 1);
v_ = zeros(3,1);
R_ = R_init;
ba_ = ones(3,1) * 3.552e-04;
bg_ = ones(3,1) * 1.655e-05;
gravity = [0.0; 0.0; -9.8];
d0 = zeros(3,1);
d1 = zeros(3,1);
d2 = zeros(3,1);
d3 = zeros(3,1);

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

[X, theta] = construct_state_Vel(R_, v_, p_, d0, d1, d2, d3, ba_, bg_);
P = P0;

for i = 1:num_steps
    [X_pred, theta_pred, P_pred] = predict_state_liekf_vel(X, theta, P, gyro_, acce_, dt, gravity, i, ...
        contact_0, contact_1, contact_2, contact_3, ...
        d0_omega, d1_omega, d2_omega, d3_omega, foot_radius, ...
        Qg, Qa, Qco, Qbg, Qba);

    [X, theta, P, tau2p, tau2r, lambdap, lambdar, nu_p, nu_r] = ...
        update_state_forwardkinematics_rolling_VB_liekf_vel( ...
        X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, ...
        d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, ...
        i, Qe, Np, tau2p, tau2r, lambdap, lambdar, rhop, rhor, nu_p, nu_r, ...
        enable_meas_vb, enable_prior_vb);

    v_history_1(:, i) = X(1:3, 4);
    p_history_1(:, i) = X(1:3, 5);
    q_history_1(:, i) = rotation_matrix_to_quaternion(X(1:3, 1:3));
    o_history_1(:, i) = rotation_matrix_to_euler_angles(X(1:3, 1:3));
    o_true(:, i) = quaternion_to_euler_angles(R_true_resampled(1:4, i));
end

pos_rmse = compute_rmse(p_history_1, position_true_resampled);
vel_rmse = compute_rmse(v_history_1, velocity_true_resampled);
att_rmse = compute_angle_rmse_wrapped(o_history_1, o_true);

pose = struct('t', time_plot, 'p', p_history_1, 'q', q_history_1);
end
