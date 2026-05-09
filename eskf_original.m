clear; clc; close all;
% ---------- Single-model ESKF (equivalent to IMM with only model 1 - rolling) ----------
%data_path = 'D:\坚果云\Kalman&Learning\四足定位\四足定位\四足调试-lsl1\DATA\0.2\';  % modify to switch dataset, e.g. 'slippery/x'
data_path = 'D:\坚果云\Kalman&Learning\四足定位\四足定位\四足数据集\flat ground\1.1\';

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

contact_0 = leg_data(:, 14)';
contact_1 = leg_data(:, 27)';
contact_2 = leg_data(:, 40)';
contact_3 = leg_data(:, 53)';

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

% ---------- Noise parameters ----------
gyro_noise_std = 0.002 * ones(3,1);
gyro_bias_noise_std = 0.001 * ones(3,1);
accel_noise_std = 0.04 * ones(3,1);
accel_bias_noise_std = 0.001 * ones(3,1);
contact_noise_std = 0.05 * ones(3,1);
encoder_noise_std = deg2rad(0.8) * ones(3,1);
foot_vel_noise_std = 0.001 * ones(3,1);

base_pose_std = [0.01 * ones(3,1); 0.01 * ones(3,1)];
base_velocity_std = 0.1 * ones(3,1);
contact_position_std = 1.0 * ones(3,1);
contact_foot_velocity_std = 0.1 * ones(3,1);
gyro_bias_std = 0.01 * ones(3,1);
accel_bias_std = 0.1 * ones(3,1);
forward_kinematics_std = 0.06 * ones(3,1);
foot_velocity = 0.0001 * ones(3,1);
foot_contact_velocity = 0.001 * ones(3,1);

Qg = diag(gyro_noise_std.^2);
Qbg = diag(gyro_bias_noise_std.^2);
Qa = diag(accel_noise_std.^2);
Qba = diag(accel_bias_noise_std.^2);
Qco = diag(contact_noise_std.^2);
Qe = diag(encoder_noise_std.^2);
Np = diag(forward_kinematics_std.^2);
Qfv = diag(foot_vel_noise_std.^2);
Rfv = diag(foot_velocity.^2);
Rcv = diag(foot_contact_velocity.^2);

dt = 0.001;
end_time = 37.0;
time = 0:dt:end_time;
num_steps = min([length(time), size(acce_,2), size(gyro_,2), size(position_true,2), num_rows]);
fprintf('num_steps = %d\n', num_steps);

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

% Initial covariance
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
        );

% ===== Single-model ESKF main loop (equivalent to IMM model 1 only) =====
[X, theta] = construct_state(R_, v_, p_, d0, d1, d2, d3, fv0, fv1, fv2, fv3, ba_, bg_);
P = P0;
tic;
for i = 1:num_steps
    % Prediction (model 1 - rolling)
    [X_pred, theta_pred, P_pred, F] = predict_state_rolling(X, theta, P, gyro_, acce_, dt, gravity, i, ...
        contact_0, contact_1, contact_2, contact_3, Qg, Qa, Qco, Qfv, Qbg, Qba);

    % Update (forward kinematics)
    [X, theta, P, ~] = update_state_forwardkinematics_rolling(X_pred, theta_pred, P_pred, ...
        contact_0, contact_1, contact_2, contact_3, gyro_, ...
        d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, ...
        d0_measure_speed, d1_measure_speed, d2_measure_speed, d3_measure_speed, ...
        d0_omega, d1_omega, d2_omega, d3_omega, foot_radius, ...
        i, Qe, Np, Rfv, Rcv, F);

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
t_loop_eskf1 = toc;

t_used = time(1:num_steps);
c0_used = contact_0(1:num_steps);
c1_used = contact_1(1:num_steps);
c2_used = contact_2(1:num_steps);
c3_used = contact_3(1:num_steps);

% ---------- RMSE ----------
rmse_before = compute_rmse(p_history_1(:, 1:num_steps), position_true_resampled(:, 1:num_steps));
fprintf('=== Main loop time (eskf1): %.2f s ===\n', t_loop_eskf1);
fprintf('=== Base position RMSE (Single ESKF - rolling model) ===\n');
fprintf('RMSE_x = %.4f m, RMSE_y = %.4f m, RMSE_z = %.4f m\n', rmse_before(1), rmse_before(2), rmse_before(3));

% ---------- Plotting ----------
plot_results(t_used, p_history_1(:, 1:num_steps), position_true_resampled(:, 1:num_steps), ...
    o_history_1(:, 1:num_steps), o_true(:, 1:num_steps));

out_file = fullfile(data_folder, 'ESKF_PO.txt');
t_save = time_plot(:);
p_save = p_history_1(:,1:num_steps)';
q_save = q_history_1(:,1:num_steps)';
out_mat = [t_save, p_save, q_save];
writematrix(out_mat, out_file, 'Delimiter','space');
fprintf('Saved pose to: %s\n', out_file);

plot_angular_velocities(time_plot, LF(1:num_steps,9:11)', RF(1:num_steps,9:11)', LH(1:num_steps,9:11)', RH(1:num_steps,9:11)', ...
    c0_used, c1_used, c2_used, c3_used, num_steps);
plot_foot_position_and_velocity(t_used, d0_history_raw, d1_history_raw, d2_history_raw, d3_history_raw, ...
    fv0_history_raw, fv1_history_raw, fv2_history_raw, fv3_history_raw, ...
    d0_true, d1_true, d2_true, d3_true, d0_v_true, d1_v_true, d2_v_true, d3_v_true, ...
    c0_used, c1_used, c2_used, c3_used, num_steps);

% ======================= Helper functions =======================

function [X_pred, theta_pred, P_pred, F] = predict_state_rolling(X, theta, P, gyro_, acce_, dt, gravity, i, contact_0, contact_1, contact_2, contact_3, ...
                                                        Qg, Qa, Qco, Qfv, Qbg, Qba)
    [R_, v_, p_, d0, d1, d2, d3, fv0, fv1, fv2, fv3, ba_, bg_] = separate_state(X, theta);

    tmp_acce = acce_(:, i);
    omega = gyro_(:, i);
    R_pred = R_ * expm(skew((omega - bg_) * dt));
    v_pred = v_ + gravity * dt + R_ * (tmp_acce - ba_) * dt;
    p_pred = p_ + v_ * dt + 0.5 * gravity * (dt^2) + 0.5 * R_ * (tmp_acce - ba_) * (dt^2);
    bg_pred = bg_;
    ba_pred = ba_;
    fv0_pred = fv0;
    fv1_pred = fv1;
    fv2_pred = fv2;
    fv3_pred = fv3;
    d0_pred = d0 + fv0_pred * dt;
    d1_pred = d1 + fv1_pred * dt;
    d2_pred = d2 + fv2_pred * dt;
    d3_pred = d3 + fv3_pred * dt;

    Q = blkdiag(Qg, zeros(3), Qa, Qba, Qbg, ...
                (Qco + (1e4*eye(3))*(1 - contact_0(i))), ...
                (Qco + (1e4*eye(3))*(1 - contact_1(i))), ...
                (Qco + (1e4*eye(3))*(1 - contact_2(i))), ...
                (Qco + (1e4*eye(3))*(1 - contact_3(i))), ...
                (Qfv + (1e4*eye(3))*(1 - contact_0(i))), ...
                (Qfv + (1e4*eye(3))*(1 - contact_1(i))), ...
                (Qfv + (1e4*eye(3))*(1 - contact_2(i))), ...
                (Qfv + (1e4*eye(3))*(1 - contact_3(i))) ...
    );

    F11 = expm(-skew((omega - bg_) * dt));
    F15 = -eye(3) * dt;
    F31 = -R_pred * skew(tmp_acce - ba_) * dt;
    F34 = -R_pred * dt;
    I3 = eye(3);
    Z3 = zeros(3);
    F = [F11, Z3,  Z3,  Z3,  F15,   Z3, Z3, Z3, Z3,       Z3,    Z3,    Z3,    Z3;
         Z3,  I3,  I3*dt, Z3, Z3,   Z3, Z3, Z3, Z3,       Z3,    Z3,    Z3,    Z3;
         F31, Z3,  I3,  F34, Z3,    Z3, Z3, Z3, Z3,       Z3,    Z3,    Z3,    Z3;
         Z3,  Z3,  Z3,  I3,  Z3,    Z3, Z3, Z3, Z3,       Z3,    Z3,    Z3,    Z3;
         Z3,  Z3,  Z3,  Z3,  I3,    Z3, Z3, Z3, Z3,       Z3,    Z3,    Z3,    Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    I3, Z3, Z3, Z3,       I3*dt, Z3,    Z3,    Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, I3, Z3, Z3,       Z3,    I3*dt, Z3,    Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, I3, Z3,       Z3,    Z3,    I3*dt, Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, Z3, I3,       Z3,    Z3,    Z3,    I3*dt;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, Z3, Z3,       I3,    Z3,    Z3,    Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, Z3, Z3,       Z3,    I3,    Z3,    Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, Z3, Z3,       Z3,    Z3,    I3,    Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, Z3, Z3,       Z3,    Z3,    Z3,    I3];

    P_pred = F * P * F' + Q;
    [X_pred, theta_pred] = construct_state(R_pred, v_pred, p_pred, d0_pred, d1_pred, d2_pred, d3_pred, ...
                                           fv0_pred, fv1_pred, fv2_pred, fv3_pred, ba_pred, bg_pred);
end

function [X_update, theta_update, P_update, likelihood] = update_state(X_pred, theta_pred, P_pred, Y, H, N, F, i)
    S = H * P_pred * H' + N;
    S = 0.5 * (S + S') + 1e-9 * eye(size(S,1));
    K = (P_pred * H') / S;
    delta = K * Y;
    delta = reshape(delta, [], 1);
    [X_update, theta_update] = plus_state(X_pred, theta_pred, delta);
    I = eye(size(P_pred,1));
    P_update = (I - K * H) * P_pred * (I - K * H)' + K * N * K';
    m = length(Y);
    log_likelihood = -0.5 * (Y' / S * Y) -0.5 * log(det(S)) -0.5 * m * log(2*pi);
    likelihood = exp(log_likelihood);
end

function [Xr_update, thetar_update, Pr_update, Lr] = update_state_forwardkinematics_rolling(X_pred, theta_pred, P_pred, ...
                                                                           contact_0, contact_1, contact_2, contact_3, gyro_, ...
                                                                           d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, ...
                                                                           d0_measure_vel, d1_measure_vel, d2_measure_vel, d3_measure_vel, ...
                                                                           d0_omega, d1_omega, d2_omega, d3_omega, foot_radius, ...
                                                                           i, Qe, Np, Rfv, Rcv, F)
    [R_pred, v_pred, p_pred, d0, d1, d2, d3, fv0_pred, fv1_pred, fv2_pred, fv3_pred, ba_, bg_] = separate_state(X_pred, theta_pred);
    foot_radius_vector = [foot_radius; foot_radius; foot_radius];

    d0_fx = R_pred' * (d0 - p_pred);
    d1_fx = R_pred' * (d1 - p_pred);
    d2_fx = R_pred' * (d2 - p_pred);
    d3_fx = R_pred' * (d3 - p_pred);

    fv0_contact_measure = R_pred * (skew(d0_omega(:, i)) * foot_radius_vector);
    fv1_contact_measure = R_pred * (skew(d1_omega(:, i)) * foot_radius_vector);
    fv2_contact_measure = R_pred * (skew(d2_omega(:, i)) * foot_radius_vector);
    fv3_contact_measure = R_pred * (skew(d3_omega(:, i)) * foot_radius_vector);

    Y = [d0_measure_pos(:, i) - d0_fx; d1_measure_pos(:, i) - d1_fx;
         d2_measure_pos(:, i) - d2_fx; d3_measure_pos(:, i) - d3_fx;
         fv0_contact_measure - fv0_pred; fv1_contact_measure - fv1_pred;
         fv2_contact_measure - fv2_pred; fv3_contact_measure - fv3_pred];

    Z3 = zeros(3);
    I3 = eye(3);
    H = [skew(d0_fx),  -R_pred', Z3, Z3, Z3,  R_pred', Z3, Z3, Z3,  Z3, Z3, Z3, Z3;
         skew(d1_fx),  -R_pred', Z3, Z3, Z3,  Z3, R_pred', Z3, Z3,  Z3, Z3, Z3, Z3;
         skew(d2_fx),  -R_pred', Z3, Z3, Z3,  Z3, Z3, R_pred', Z3,  Z3, Z3, Z3, Z3;
         skew(d3_fx),  -R_pred', Z3, Z3, Z3,  Z3, Z3, Z3, R_pred',  Z3, Z3, Z3, Z3;
         Z3, Z3, Z3,   Z3, Z3,                Z3, Z3, Z3, Z3,       I3, Z3, Z3, Z3;
         Z3, Z3, Z3,   Z3, Z3,                Z3, Z3, Z3, Z3,       Z3, I3, Z3, Z3;
         Z3, Z3, Z3,   Z3, Z3,                Z3, Z3, Z3, Z3,       Z3, Z3, I3, Z3;
         Z3, Z3, Z3,   Z3, Z3,                Z3, Z3, Z3, Z3,       Z3, Z3, Z3, I3];

    N_block = blkdiag((Qe + Np), (Qe + Np), (Qe + Np), (Qe + Np), ...
        Rcv + (1e4*eye(3))*(1 - contact_0(i)), Rcv + (1e4*eye(3))*(1 - contact_1(i)), ...
        Rcv + (1e4*eye(3))*(1 - contact_2(i)), Rcv + (1e4*eye(3))*(1 - contact_3(i)));

    [Xr_update, thetar_update, Pr_update, Lr] = update_state(X_pred, theta_pred, P_pred, Y, H, N_block, F, i);
end

function [X_update, theta_update] = plus_state(X_pred, theta_pred, delta)
    delta = reshape(delta, [], 1);
    dR_vec = delta(1:3);
    dp = delta(4:6);
    dv = delta(7:9);
    dtheta = delta(10:15);
    d_d0 = delta(16:18);
    d_d1 = delta(19:21);
    d_d2 = delta(22:24);
    d_d3 = delta(25:27);
    d_fv0 = delta(28:30);
    d_fv1 = delta(31:33);
    d_fv2 = delta(34:36);
    d_fv3 = delta(37:39);

    [R_, v_, p_, d0, d1, d2, d3, fv0, fv1, fv2, fv3, ba_, bg_] = separate_state(X_pred, theta_pred);
    dR = exp_new(dR_vec);

    X_update = X_pred;
    X_update(:, 1:3) = R_ * dR;
    X_update(:, 4) = v_ + dv;
    X_update(:, 5) = p_ + dp;
    X_update(:, 6) = d0 + d_d0;
    X_update(:, 7) = d1 + d_d1;
    X_update(:, 8) = d2 + d_d2;
    X_update(:, 9) = d3 + d_d3;
    X_update(:, 10) = fv0 + d_fv0;
    X_update(:, 11) = fv1 + d_fv1;
    X_update(:, 12) = fv2 + d_fv2;
    X_update(:, 13) = fv3 + d_fv3;
    theta_update = theta_pred + dtheta;
end

function [X, theta] = construct_state(R_, v_, p_, d0, d1, d2, d3, fv0, fv1, fv2, fv3, ba_, bg_)
    X = zeros(3, 13);
    X(:, 1:3) = R_;
    X(:, 4) = v_;
    X(:, 5) = p_;
    X(:, 6) = d0;
    X(:, 7) = d1;
    X(:, 8) = d2;
    X(:, 9) = d3;
    X(:, 10) = fv0;
    X(:, 11) = fv1;
    X(:, 12) = fv2;
    X(:, 13) = fv3;
    theta = [ba_; bg_];
end

function [R_, v_, p_, d0, d1, d2, d3, fv0, fv1, fv2, fv3, ba_, bg_] = separate_state(X, theta)
    R_ = X(:, 1:3);
    v_ = X(:, 4);
    p_ = X(:, 5);
    d0 = X(:, 6);
    d1 = X(:, 7);
    d2 = X(:, 8);
    d3 = X(:, 9);
    fv0 = X(:, 10);
    fv1 = X(:, 11);
    fv2 = X(:, 12);
    fv3 = X(:, 13);
    ba_ = theta(1:3);
    bg_ = theta(4:6);
end

function rmse_xyz = compute_rmse(p_est, p_true)
    err = p_est - p_true;
    rmse_xyz = sqrt(mean(err.^2, 2));
end

function S = skew(v)
    S = [0, -v(3), v(2); v(3), 0, -v(1); -v(2), v(1), 0];
end

function exp_result = exp_new(v)
    N = (length(v)-3) / 3;
    Lg = zeros(N + 3);
    Lg(1:3, :) = [skew(v(1:3)), reshape(v(4:end), 3, [])];
    exp_result = expm(Lg);
end

function R = quaternion_to_rotation_matrix(quaternion)
    x = quaternion(1); y = quaternion(2); z = quaternion(3); w = quaternion(4);
    norm_q = sqrt(x^2 + y^2 + z^2 + w^2);
    x = x / norm_q; y = y / norm_q; z = z / norm_q; w = w / norm_q;
    R = [1 - 2*y^2 - 2*z^2, 2*x*y - 2*z*w, 2*x*z + 2*y*w;
         2*x*y + 2*z*w, 1 - 2*x^2 - 2*z^2, 2*y*z - 2*x*w;
         2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x^2 - 2*y^2];
end

function quaternion = rotation_matrix_to_quaternion(R)
    trace_R = trace(R);
    if trace_R > 0
        S = sqrt(trace_R + 1.0) * 2;
        w = 0.25 * S;
        x = (R(3,2) - R(2,3)) / S;
        y = (R(1,3) - R(3,1)) / S;
        z = (R(2,1) - R(1,2)) / S;
    elseif (R(1,1) > R(2,2)) && (R(1,1) > R(3,3))
        S = sqrt(1.0 + R(1,1) - R(2,2) - R(3,3)) * 2;
        w = (R(3,2) - R(2,3)) / S;
        x = 0.25 * S;
        y = (R(1,2) + R(2,1)) / S;
        z = (R(1,3) + R(3,1)) / S;
    elseif R(2,2) > R(3,3)
        S = sqrt(1.0 + R(2,2) - R(1,1) - R(3,3)) * 2;
        w = (R(1,3) - R(3,1)) / S;
        x = (R(1,2) + R(2,1)) / S;
        y = 0.25 * S;
        z = (R(2,3) + R(3,2)) / S;
    else
        S = sqrt(1.0 + R(3,3) - R(1,1) - R(2,2)) * 2;
        w = (R(2,1) - R(1,2)) / S;
        x = (R(1,3) + R(3,1)) / S;
        y = (R(2,3) + R(3,2)) / S;
        z = 0.25 * S;
    end
    quaternion = [x, y, z, w];
end

function euler_angles = rotation_matrix_to_euler_angles(rotation_matrix)
    euler_angles = transpose(rotm2eul(rotation_matrix, 'XYZ'));
    euler_angles = rad2deg(euler_angles);
    euler_angles = euler_angles(:);
end

function euler_angles = quaternion_to_euler_angles(quaternion)
    x = quaternion(1); y = quaternion(2); z = quaternion(3); w = quaternion(4);
    norm_q = sqrt(x^2 + y^2 + z^2 + w^2);
    x = x / norm_q; y = y / norm_q; z = z / norm_q; w = w / norm_q;
    sinr_cosp = 2 * (w * x + y * z);
    cosr_cosp = 1 - 2 * (x * x + y * y);
    roll = atan2(sinr_cosp, cosr_cosp);
    sinp = 2 * (w * y - z * x);
    if abs(sinp) >= 1
        pitch = sign(sinp) * pi / 2;
    else
        pitch = asin(sinp);
    end
    siny_cosp = 2 * (w * z + x * y);
    cosy_cosp = 1 - 2 * (y * y + z * z);
    yaw = atan2(siny_cosp, cosy_cosp);
    euler_angles = rad2deg([roll; pitch; yaw]);
end

function shade_contact(ax, contact_signal, time, color, alpha)
    if nargin < 4, color = 'green'; end
    if nargin < 5, alpha = 0.15; end
    in_contact = false;
    t_start = 0;
    hold(ax, 'on');
    for k = 1:length(contact_signal)
        if contact_signal(k) == 1 && ~in_contact
            in_contact = true;
            t_start = time(k);
        elseif contact_signal(k) == 0 && in_contact
            in_contact = false;
            area = fill(ax, [t_start, time(k), time(k), t_start], [ax.YLim(1), ax.YLim(1), ax.YLim(2), ax.YLim(2)], ...
                 color, 'FaceAlpha', alpha, 'EdgeColor', 'none');
            uistack(area, 'bottom');
        end
    end
    if in_contact
        area = fill(ax, [t_start, time(end), time(end), t_start], [ax.YLim(1), ax.YLim(1), ax.YLim(2), ax.YLim(2)], ...
             color, 'FaceAlpha', alpha, 'EdgeColor', 'none');
        uistack(area, 'bottom');
    end
    hold(ax, 'off');
end

function plot_results(time, p_before, p_true, o_before, o_true)
    figure('Position', [100, 100, 800, 600]);
    subplot(3, 2, 1);
    plot(time, p_before(1, :), 'b', 'LineWidth', 1.5, 'DisplayName', 'Est'); hold on;
    plot(time, p_true(1, :), 'r', 'LineWidth', 1.5, 'DisplayName', 'True');
    title('Position - X'); xlabel('Time (s)'); ylabel('X (m)'); legend; grid on;
    subplot(3, 2, 3);
    plot(time, p_before(2, :), 'b', 'LineWidth', 1.5, 'DisplayName', 'Est'); hold on;
    plot(time, p_true(2, :), 'r', 'LineWidth', 1.5, 'DisplayName', 'True');
    title('Position - Y'); xlabel('Time (s)'); ylabel('Y (m)'); legend; grid on;
    subplot(3, 2, 5);
    plot(time, p_before(3, :), 'b', 'LineWidth', 1.5, 'DisplayName', 'Est'); hold on;
    plot(time, p_true(3, :), 'r', 'LineWidth', 1.5, 'DisplayName', 'True');
    title('Position - Z'); xlabel('Time (s)'); ylabel('Z (m)'); legend; grid on;
    subplot(3, 2, 2);
    plot(time, o_before(1, :), 'b', 'LineWidth', 1.5, 'DisplayName', 'Est'); hold on;
    plot(time, o_true(1, :), 'r', 'LineWidth', 1.5, 'DisplayName', 'True');
    title('Roll'); xlabel('Time (s)'); ylabel('deg'); legend; grid on;
    subplot(3, 2, 4);
    plot(time, o_before(2, :), 'b', 'LineWidth', 1.5, 'DisplayName', 'Est'); hold on;
    plot(time, o_true(2, :), 'r', 'LineWidth', 1.5, 'DisplayName', 'True');
    title('Pitch'); xlabel('Time (s)'); ylabel('deg'); legend; grid on;
    subplot(3, 2, 6);
    plot(time, o_before(3, :), 'b', 'LineWidth', 1.5, 'DisplayName', 'Est'); hold on;
    plot(time, o_true(3, :), 'r', 'LineWidth', 1.5, 'DisplayName', 'True');
    title('Yaw'); xlabel('Time (s)'); ylabel('deg'); legend; grid on;
    figure;
    plot(p_true(1, :), p_true(2, :), 'r-', 'LineWidth', 1.5, 'DisplayName', 'True'); hold on;
    plot(p_before(1, :), p_before(2, :), 'b', 'LineWidth', 1.5, 'DisplayName', 'Est');
    title('2D Trajectory - XY Plane'); xlabel('X (m)'); ylabel('Y (m)');
    axis equal; grid on; legend;
end

function plot_angular_velocities(time_plot, d0_omega, d1_omega, d2_omega, d3_omega, c0_used, c1_used, c2_used, c3_used, num_steps)
    num_steps_used = min([num_steps, length(time_plot)]);
    time_plot_cut = time_plot(1:num_steps_used);
    d0_omega_cut = d0_omega(:, 1:num_steps_used);
    d1_omega_cut = d1_omega(:, 1:num_steps_used);
    d2_omega_cut = d2_omega(:, 1:num_steps_used);
    d3_omega_cut = d3_omega(:, 1:num_steps_used);
    c0_contact = (c0_used(1:num_steps_used) > 0.5);
    c1_contact = (c1_used(1:num_steps_used) > 0.5);
    c2_contact = (c2_used(1:num_steps_used) > 0.5);
    c3_contact = (c3_used(1:num_steps_used) > 0.5);
    figure('Position', [100, 100, 1400, 1000]);
    components = {'X', 'Y', 'Z'};
    colors = {'r', 'g', 'b'};
    subplot(2, 2, 1);
    for j = 1:3
        plot(time_plot_cut, d0_omega_cut(j, :), 'Color', colors{j}, 'LineWidth', 1.5); hold on;
    end
    title('Leg 0 Angular Velocity'); xlabel('Time (s)'); ylabel('rad/s');
    legend('AutoUpdate','off'); shade_contact(gca, c0_contact, time_plot_cut);
    subplot(2, 2, 2);
    for j = 1:3
        plot(time_plot_cut, d1_omega_cut(j, :), 'Color', colors{j}, 'LineWidth', 1.5); hold on;
    end
    title('Leg 1 Angular Velocity'); xlabel('Time (s)'); ylabel('rad/s');
    legend('AutoUpdate','off'); shade_contact(gca, c1_contact, time_plot_cut);
    subplot(2, 2, 3);
    for j = 1:3
        plot(time_plot_cut, d2_omega_cut(j, :), 'Color', colors{j}, 'LineWidth', 1.5); hold on;
    end
    title('Leg 2 Angular Velocity'); xlabel('Time (s)'); ylabel('rad/s');
    legend('AutoUpdate','off'); shade_contact(gca, c2_contact, time_plot_cut);
    subplot(2, 2, 4);
    for j = 1:3
        plot(time_plot_cut, d3_omega_cut(j, :), 'Color', colors{j}, 'LineWidth', 1.5); hold on;
    end
    title('Leg 3 Angular Velocity'); xlabel('Time (s)'); ylabel('rad/s');
    legend('AutoUpdate','off'); shade_contact(gca, c3_contact, time_plot_cut);
    sgtitle('Leg Angular Velocities (shaded when leg in contact)');
end

function plot_foot_position_and_velocity(t_used, d0_est, d1_est, d2_est, d3_est, fv0_est, fv1_est, fv2_est, fv3_est, ...
    d0_true, d1_true, d2_true, d3_true, d0_v_true, d1_v_true, d2_v_true, d3_v_true, c0_used, c1_used, c2_used, c3_used, num_steps)
    num_steps = min([num_steps, length(t_used), size(d0_est,2), size(d0_true,2), size(fv0_est,2), size(d0_v_true,2)]);
    t_cut = t_used(1:num_steps);
    d0_est_cut = d0_est(:, 1:num_steps);
    d1_est_cut = d1_est(:, 1:num_steps);
    d2_est_cut = d2_est(:, 1:num_steps);
    d3_est_cut = d3_est(:, 1:num_steps);
    fv0_est_cut = fv0_est(:, 1:num_steps);
    fv1_est_cut = fv1_est(:, 1:num_steps);
    fv2_est_cut = fv2_est(:, 1:num_steps);
    fv3_est_cut = fv3_est(:, 1:num_steps);
    d0_true_cut = d0_true(:, 1:num_steps);
    d1_true_cut = d1_true(:, 1:num_steps);
    d2_true_cut = d2_true(:, 1:num_steps);
    d3_true_cut = d3_true(:, 1:num_steps);
    d0_v_true_cut = d0_v_true(:, 1:num_steps);
    d1_v_true_cut = d1_v_true(:, 1:num_steps);
    d2_v_true_cut = d2_v_true(:, 1:num_steps);
    d3_v_true_cut = d3_v_true(:, 1:num_steps);
    c0_cut = c0_used(1:num_steps);
    c1_cut = c1_used(1:num_steps);
    c2_cut = c2_used(1:num_steps);
    c3_cut = c3_used(1:num_steps);
    figure('Position', [100, 100, 1400, 900]);
    sgtitle('Foot Position Estimation vs Ground Truth');
    legs_d = {d0_est_cut, d1_est_cut, d2_est_cut, d3_est_cut};
    legs_t = {d0_true_cut, d1_true_cut, d2_true_cut, d3_true_cut};
    legs_c = {c0_cut, c1_cut, c2_cut, c3_cut};
    coord_lab = 'XYZ';
    for leg = 1:4
        for coord = 1:3
            subplot(4, 3, (leg-1)*3 + coord);
            plot(t_cut, legs_d{leg}(coord,:), 'b-', 'LineWidth', 1.5); hold on;
            plot(t_cut, legs_t{leg}(coord,:), 'r-', 'LineWidth', 1.5);
            shade_contact(gca, legs_c{leg}, t_cut, 'green', 0.1);
            title(['Leg ', num2str(leg-1), ' - ', coord_lab(coord), ' Pos']);
            xlabel('Time (s)');
        end
    end
    figure('Position', [100, 100, 1400, 900]);
    sgtitle('Foot Velocity Estimation vs Ground Truth');
    legs_fv = {fv0_est_cut, fv1_est_cut, fv2_est_cut, fv3_est_cut};
    legs_vt = {d0_v_true_cut, d1_v_true_cut, d2_v_true_cut, d3_v_true_cut};
    for leg = 1:4
        for coord = 1:3
            subplot(4, 3, (leg-1)*3 + coord);
            plot(t_cut, legs_fv{leg}(coord,:), 'b-', 'LineWidth', 1.5); hold on;
            plot(t_cut, legs_vt{leg}(coord,:), 'r-', 'LineWidth', 1.5);
            shade_contact(gca, legs_c{leg}, t_cut, 'green', 0.1);
            title(['Leg ', num2str(leg-1), ' - V', coord_lab(coord)]);
            xlabel('Time (s)');
        end
    end
    fprintf('\n=== Foot Position RMSE ===\n');
    for leg = 1:4
        rmse = compute_rmse(legs_d{leg}, legs_t{leg});
        fprintf('Leg %d: X=%.4f, Y=%.4f, Z=%.4f m\n', leg-1, rmse(1), rmse(2), rmse(3));
    end
    fprintf('\n=== Foot Velocity RMSE ===\n');
    for leg = 1:4
        rmse = compute_rmse(legs_fv{leg}, legs_vt{leg});
        fprintf('Leg %d: Vx=%.4f, Vy=%.4f, Vz=%.4f m/s\n', leg-1, rmse(1), rmse(2), rmse(3));
    end
end
