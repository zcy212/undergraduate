% validate_liekf_vel_27.m
% Non-mutating numeric checks for the 27D ESKF_Vel/IKF/LIEKF_Vel comparison.

script_dir = fileparts(mfilename('fullpath'));
addpath(script_dir);
addpath(fullfile(script_dir, 'src'));

fprintf('===== 27D LIEKF finite-difference checks =====\n');
run_liekf_finite_difference_checks();

fprintf('\n===== 27D RMSE comparison =====\n');
data_path = fullfile(script_dir, 'Data', '0.2');
state_dim = 27;
meas_dim = 12;
base_state_dim = 15;

params_no_vb = struct( ...
    'tau2p', ones(state_dim, 1), ...
    'tau2r', ones(meas_dim, 1), ...
    'lambdap', ones(state_dim, 1), ...
    'lambdar', ones(meas_dim, 1), ...
    'rhop', ones(state_dim, 1), ...
    'rhor', ones(meas_dim, 1), ...
    'nu_p', 1e10 * ones(state_dim, 1), ...
    'nu_r', 1e10 * ones(meas_dim, 1), ...
    'enable_prior_vb', false, ...
    'enable_meas_vb', false);

params_eskf_prior_vb = struct( ...
    'tau2p', ones(state_dim, 1), ...
    'tau2r', ones(meas_dim, 1), ...
    'lambdap', ones(state_dim, 1), ...
    'lambdar', ones(meas_dim, 1), ...
    'rhop', [ones(base_state_dim, 1); 0.9 * ones(12, 1)], ...
    'rhor', ones(meas_dim, 1), ...
    'nu_p', [1e10 * ones(base_state_dim, 1); 10 * ones(12, 1)], ...
    'nu_r', 1e10 * ones(meas_dim, 1), ...
    'enable_prior_vb', true, ...
    'enable_meas_vb', false);

params_liekf_prior_vb = params_eskf_prior_vb;
params_liekf_prior_vb.rhop = [ones(base_state_dim, 1); 0.935 * ones(12, 1)];
params_liekf_prior_vb.nu_p = [1e10 * ones(base_state_dim, 1); ones(12, 1)];

params_liekf_meas_vb = params_liekf_prior_vb;
params_liekf_meas_vb.rhor = 0.95 * ones(meas_dim, 1);
params_liekf_meas_vb.nu_r = 50 * ones(meas_dim, 1);
params_liekf_meas_vb.enable_prior_vb = false;
params_liekf_meas_vb.enable_meas_vb = true;

params_liekf_dual_vb = params_liekf_prior_vb;
params_liekf_dual_vb.rhor = 0.999 * ones(meas_dim, 1);
params_liekf_dual_vb.nu_r = 50 * ones(meas_dim, 1);
params_liekf_dual_vb.enable_prior_vb = true;
params_liekf_dual_vb.enable_meas_vb = true;

[~, p_eskf_no, v_eskf_no, a_eskf_no] = ESKF_Vel_Fun(data_path, params_no_vb);
[~, p_eskf_vb, v_eskf_vb, a_eskf_vb] = ESKF_Vel_Fun(data_path, params_eskf_prior_vb);
[~, p_ikf, v_ikf, a_ikf] = IKF_Fun(data_path, params_no_vb);
[~, p_ikf_mkc, v_ikf_mkc, a_ikf_mkc] = IKF_MKC_Fun(data_path);
[~, p_liekf_vb, v_liekf_vb, a_liekf_vb] = LIEKF_Vel_Fun(data_path, params_liekf_prior_vb);
[~, p_liekf_meas, v_liekf_meas, a_liekf_meas] = LIEKF_Vel_Fun(data_path, params_liekf_meas_vb);
[~, p_liekf_dual, v_liekf_dual, a_liekf_dual] = LIEKF_Vel_Fun(data_path, params_liekf_dual_vb);

print_rmse_row('ESKF_Vel_NoVBLike', p_eskf_no, v_eskf_no, a_eskf_no);
print_rmse_row('ESKF_Vel_PriorVB', p_eskf_vb, v_eskf_vb, a_eskf_vb);
print_rmse_row('IKF', p_ikf, v_ikf, a_ikf);
print_rmse_row('IKF_MKC', p_ikf_mkc, v_ikf_mkc, a_ikf_mkc);
print_rmse_row('LIEKF_Vel_PriorVB', p_liekf_vb, v_liekf_vb, a_liekf_vb);
print_rmse_row('LIEKF_Vel_MeasVB', p_liekf_meas, v_liekf_meas, a_liekf_meas);
print_rmse_row('LIEKF_Vel_DualVB', p_liekf_dual, v_liekf_dual, a_liekf_dual);

function run_liekf_finite_difference_checks()
    rng(7);

    R = expm(skew([0.2; -0.1; 0.15]));
    v = [0.3; -0.2; 0.1];
    p = [1; 2; 0.5];
    d0 = p + R * [0.2; 0.1; -0.4];
    d1 = p + R * [-0.2; 0.15; -0.45];
    d2 = p + R * [0.25; -0.2; -0.5];
    d3 = p + R * [-0.25; -0.15; -0.55];
    ba = zeros(3, 1);
    bg = zeros(3, 1);

    [X, theta] = construct_state_Vel(R, v, p, d0, d1, d2, d3, ba, bg);

    d0_meas = [0.3; 0.2; -0.3];
    d1_meas = [-0.1; 0.1; -0.4];
    d2_meas = [0.2; -0.3; -0.5];
    d3_meas = [-0.3; -0.2; -0.4];
    Qe = eye(3) * 1e-6;
    Np = eye(3) * 1e-6;

    [~, r0, H, ~] = build_measurement_leftinv_vel( ...
        X, d0_meas, d1_meas, d2_meas, d3_meas, 1, Qe, Np);

    eps_fd = 1e-6;
    J_residual = zeros(12, 27);
    for k = 1:27
        delta = zeros(27, 1);
        delta(k) = eps_fd;
        [X_delta, theta_delta] = retract_state_leftinv_vel(X, theta, delta);
        [~, r_delta, ~, ~] = build_measurement_leftinv_vel( ...
            X_delta, d0_meas, d1_meas, d2_meas, d3_meas, 1, Qe, Np);
        J_residual(:, k) = (r_delta - r0) / eps_fd;
    end

    delta = randn(27, 1) * 1e-4;
    [X_delta, theta_delta] = retract_state_leftinv_vel(X, theta, delta);
    epsilon = log_error_leftinv_vel(X, theta, X_delta, theta_delta);
    reset_delta = randn(27, 1) * 1e-2;
    [X_reset, theta_reset] = retract_state_leftinv_vel(X, theta, reset_delta);
    J_reset_fd = zeros(27, 27);
    for k = 1:27
        delta_eps = zeros(27, 1);
        delta_eps(k) = eps_fd;
        [X_perturbed, theta_perturbed] = retract_state_leftinv_vel(X, theta, reset_delta + delta_eps);
        eta = log_error_leftinv_vel(X_reset, theta_reset, X_perturbed, theta_perturbed);
        J_reset_fd(:, k) = eta / eps_fd;
    end
    J_reset = reset_jacobian_leftinv_vel(reset_delta);

    jac_relerr = norm(J_residual - H, 'fro') / (norm(H, 'fro') + eps);
    jac_maxabs = max(abs(J_residual(:) - H(:)));
    retract_relerr = norm(epsilon - delta) / norm(delta);
    reset_relerr = norm(J_reset_fd - J_reset, 'fro') / (norm(J_reset_fd, 'fro') + eps);
    reset_maxabs = max(abs(J_reset_fd(:) - J_reset(:)));

    fprintf('residual_jacobian_relerr = %.6e, maxabs = %.6e\n', jac_relerr, jac_maxabs);
    fprintf('retract_log_relerr = %.6e\n', retract_relerr);
    fprintf('reset_jacobian_relerr = %.6e, maxabs = %.6e\n', reset_relerr, reset_maxabs);
end

function print_rmse_row(name, pos_rmse, vel_rmse, att_rmse)
    fprintf('%-22s pos %.6f  vel %.6f  att %.6f\n', ...
        name, norm(pos_rmse), norm(vel_rmse), norm(att_rmse));
end
