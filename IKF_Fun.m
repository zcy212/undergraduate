function [pose, pos_rmse, vel_rmse, att_rmse] = IKF_Fun(data_path, ikf_params)
% IKF_Fun  Standard left-invariant Kalman filter with VB disabled.
%   [pose, pos_rmse, vel_rmse, att_rmse] = IKF_Fun(data_path, ikf_params)
%   wraps the LIEKF_Vel platform and forces both prior-side and
%   measurement-side VB off. Legacy 39D ESKF_MKC VB parameters are ignored
%   because IKF uses the 27D left-invariant Vel state.

if nargin < 1
    data_path = [];
end
if nargin < 2 || isempty(ikf_params)
    ikf_params = struct();
end

state_dim = 27;
meas_dim = 12;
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

params_no_vb = copy_if_compatible(params_no_vb, ikf_params, 'tau2p', state_dim);
params_no_vb = copy_if_compatible(params_no_vb, ikf_params, 'tau2r', meas_dim);
params_no_vb = copy_if_compatible(params_no_vb, ikf_params, 'lambdap', state_dim);
params_no_vb = copy_if_compatible(params_no_vb, ikf_params, 'lambdar', meas_dim);
params_no_vb = copy_if_compatible(params_no_vb, ikf_params, 'rhop', state_dim);
params_no_vb = copy_if_compatible(params_no_vb, ikf_params, 'rhor', meas_dim);
params_no_vb = copy_if_compatible(params_no_vb, ikf_params, 'nu_p', state_dim);
params_no_vb = copy_if_compatible(params_no_vb, ikf_params, 'nu_r', meas_dim);
params_no_vb.enable_prior_vb = false;
params_no_vb.enable_meas_vb = false;

[pose, pos_rmse, vel_rmse, att_rmse] = LIEKF_Vel_Fun(data_path, params_no_vb);
end

function params = copy_if_compatible(params, source, field_name, expected_numel)
if isfield(source, field_name) && ~isempty(source.(field_name)) && numel(source.(field_name)) == expected_numel
    params.(field_name) = source.(field_name)(:);
end
end
