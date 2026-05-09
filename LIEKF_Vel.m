clear; clc; close all;
% Add local src folder to MATLAB path (ESKF_VB/src)
script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, 'src'));

enable_prior_vb = true;
enable_meas_vb = false;

% ---------- LIEKF_Vel: left-invariant IEKF + prior-side VB ----------
% State does not include explicit foot velocity; foot position prediction
% still uses the rolling model.
data_path = 'C:\Users\zzzcy\Nutstore\1\閸ユ稖鍐荤€规矮缍匼閸ユ稖鍐婚弫鐗堝祦闂嗗摫0.2\';  % modify to switch dataset
legacy_data_path = data_path;
local_data_path = fullfile(script_dir, 'Data', '0.2');
if isfolder(local_data_path)
    data_path = local_data_path;
else
    data_path = legacy_data_path;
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
        fallback_data = load(fullfile(script_dir, 'data.mat'));
        required_vars = {'imu_data', 'ground_truth_data', 'leg_data', 'LF', 'RF', 'LH', 'RH'};
        missing_mask = ~isfield(fallback_data, required_vars);
        if any(missing_mask)
            missing_vars = strjoin(required_vars(missing_mask), ', ');
            error('LIEKF_Vel:InvalidFallbackData', ...
                'Fallback data.mat is missing required variables: %s.', missing_vars);
        end

        imu_data = fallback_data.imu_data;
        ground_truth_data = fallback_data.ground_truth_data;
        leg_data = fallback_data.leg_data;
        LF = fallback_data.LF;
        RF = fallback_data.RF;
        LH = fallback_data.LH;
        RH = fallback_data.RH;
        disp('Loaded .mat file with required variables.');
    catch load_err
        error('LIEKF_Vel:DataLoadFailed', ...
            'Cannot load usable data from Excel or fallback data.mat: %s', load_err.message);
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

stance_confirmation_samples = 0;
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
state_dim = 27;
meas_dim = 12;
base_state_dim = 15;
foot0_state_idx = 16:18;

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

%% ---------- VB parameters (27D prior, 12D measurement) ----------
tau2p = ones(state_dim,1);
tau2r = ones(meas_dim,1);
lambdap = ones(state_dim,1);
lambdar = ones(meas_dim,1);

rhop1 = ones(base_state_dim, 1);
rhop2 = 0.935 * ones(12, 1);
rhop = [rhop1; rhop2];
rhor = ones(meas_dim,1);

nu_p1 = 1e10 * ones(base_state_dim, 1);
nu_p2 = ones(12, 1);
nu_p = [nu_p1; nu_p2];
nu_r = 1e10 * ones(meas_dim, 1);

dt = 0.001;
end_time = 37.0;
time = 0:dt:end_time;
num_steps = min([length(time), size(acce_,2), size(gyro_,2), size(position_true,2), num_rows]);
if num_steps < 1
    error('LIEKF_Vel:NoSamples', 'No valid samples were found for the main loop.');
end
fprintf('num_steps = %d\n', num_steps);

assert(numel(tau2p) == state_dim && numel(lambdap) == state_dim && numel(nu_p) == state_dim, ...
    'LIEKF_Vel:PriorVBSize', 'Prior-side VB hyperparameters must all be 27x1.');
assert(numel(tau2r) == meas_dim && numel(lambdar) == meas_dim && numel(nu_r) == meas_dim, ...
    'LIEKF_Vel:MeasVBSize', 'Measurement-side VB hyperparameters must all be 12x1.');

EP = zeros(num_steps, state_dim);
CX = zeros(num_steps, state_dim);
lambdap_history = zeros(num_steps, state_dim);
nu_p_history = zeros(num_steps, state_dim);

% ---------- Initial state ----------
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

p_history_1 = zeros(3, num_steps);
v_history_1 = zeros(3, num_steps);
o_history_1 = zeros(3, num_steps);
d0_history_raw = zeros(3, num_steps);
d1_history_raw = zeros(3, num_steps);
d2_history_raw = zeros(3, num_steps);
d3_history_raw = zeros(3, num_steps);
foot_radius_vector = [foot_radius; foot_radius; foot_radius];
fv0_history = zeros(3, num_steps);
fv1_history = zeros(3, num_steps);
fv2_history = zeros(3, num_steps);
fv3_history = zeros(3, num_steps);

o_true = zeros(3, num_steps);
position_true_resampled = position_true(:, 1:num_steps);
velocity_true_resampled = velocity_true(:, 1:num_steps);
R_true_resampled = R_true_quat(:, 1:num_steps);

% Initial covariance follows the new error-state order:
% rot(3), p(3), v(3), ba(3), bg(3), d0:d3(12)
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
assert(isequal(size(P0), [state_dim, state_dim]), ...
    'LIEKF_Vel:CovarianceSize', 'Initial covariance must be 27x27.');

% ===== LIEKF_Vel main loop =====
[X, theta] = construct_state_Vel(R_, v_, p_, d0, d1, d2, d3, ba_, bg_);
P = P0;
tic;
for i = 1:num_steps
    [X_pred, theta_pred, P_pred] = predict_state_liekf_vel(X, theta, P, gyro_, acce_, dt, gravity, i, ...
        contact_0, contact_1, contact_2, contact_3, ...
        d0_omega, d1_omega, d2_omega, d3_omega, foot_radius, ...
        Qg, Qa, Qco, Qbg, Qba);

    [X, theta, P, tau2p, tau2r, lambdap, lambdar, nu_p, nu_r, EP_row, CX_row] = ...
        update_state_forwardkinematics_rolling_VB_liekf_vel( ...
        X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, ...
        d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, ...
        i, Qe, Np, tau2p, tau2r, lambdap, lambdar, rhop, rhor, nu_p, nu_r, ...
        enable_meas_vb, enable_prior_vb);

    EP(i, :) = EP_row;
    CX(i, :) = CX_row;
    lambdap_history(i, :) = lambdap(:)';
    nu_p_history(i, :) = nu_p(:)';

    % Store results
    v_history_1(:, i) = X(1:3, 4);
    p_history_1(:, i) = X(1:3, 5);
    o_history_1(:, i) = rotation_matrix_to_euler_angles(X(1:3, 1:3));
    o_true(:, i) = quaternion_to_euler_angles(R_true_resampled(1:4, i));
    d0_history_raw(:, i) = X(:, 6);
    d1_history_raw(:, i) = X(:, 7);
    d2_history_raw(:, i) = X(:, 8);
    d3_history_raw(:, i) = X(:, 9);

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
fprintf('=== Main loop time (LIEKF_Vel): %.2f s ===\n', t_loop);
fprintf('=== Base position RMSE (LIEKF_Vel) ===\n');
fprintf('RMSE_x = %.4f m, RMSE_y = %.4f m, RMSE_z = %.4f m\n', rmse_before(1), rmse_before(2), rmse_before(3));

plot_results(t_used, p_history_1(:, 1:num_steps), position_true_resampled(:, 1:num_steps), ...
    o_history_1(:, 1:num_steps), o_true(:, 1:num_steps));

% VB diagnostics
figure('Position', [100, 100, 1200, 800]);
ax1 = subplot(2, 1, 1);
plot(t_used, EP(:, foot0_state_idx), 'LineWidth', 1); hold on;
shade_contact(ax1, c0_used, t_used, [0.2 0.7 0.2], 0.08);
shade_contact(ax1, c1_used, t_used, [0.2 0.4 0.9], 0.08);
shade_contact(ax1, c2_used, t_used, [1 0.6 0], 0.08);
shade_contact(ax1, c3_used, t_used, [0.9 0.2 0.2], 0.08);
legend('EP d0_x', 'EP d0_y', 'EP d0_z', 'Location', 'best');
title('Prior Whitened Error EP (d0) vs Time'); xlabel('Time (s)'); grid on;
ax2 = subplot(2, 1, 2);
plot(t_used, CX(:, foot0_state_idx), 'LineWidth', 1); hold on;
shade_contact(ax2, c0_used, t_used, [0.2 0.7 0.2], 0.08);
shade_contact(ax2, c1_used, t_used, [0.2 0.4 0.9], 0.08);
shade_contact(ax2, c2_used, t_used, [1 0.6 0], 0.08);
shade_contact(ax2, c3_used, t_used, [0.9 0.2 0.2], 0.08);
legend('CX d0_x', 'CX d0_y', 'CX d0_z', 'Location', 'best');
title('Prior VB Weight CX (d0) vs Time'); xlabel('Time (s)'); grid on;
sgtitle('LIEKF\_Vel: prior-side VB diagnostics (shaded: stance)');
linkaxes([ax1, ax2], 'x')

plot_foot_position_and_velocity(t_used, d0_history_raw, d1_history_raw, d2_history_raw, d3_history_raw, ...
    fv0_history, fv1_history, fv2_history, fv3_history, ...
    d0_true, d1_true, d2_true, d3_true, d0_v_true, d1_v_true, d2_v_true, d3_v_true, ...
    c0_used, c1_used, c2_used, c3_used, num_steps);

plot_foot_position_error(t_used, p_history_1, v_history_1, position_true_resampled, velocity_true_resampled, ...
    c0_used, num_steps);
