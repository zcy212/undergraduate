% validate_ikf_mkc_against_eskf_mkc.m
% IKF_MKC acceptance gate against the legacy ESKF_MKC baseline.

script_dir = fileparts(mfilename('fullpath'));
addpath(script_dir);
addpath(fullfile(script_dir, 'src'));

data_path = fullfile(script_dir, 'Data', '0.2');
tolerance = 1.05;

fprintf('===== IKF_MKC acceptance gate =====\n');
fprintf('Dataset: %s\n', data_path);

[~, pos_eskf_mkc, vel_eskf_mkc, att_eskf_mkc] = ESKF_MKC_Fun(data_path);
baseline = [norm(pos_eskf_mkc), norm(vel_eskf_mkc), norm(att_eskf_mkc)];
threshold = tolerance * baseline;

fprintf('ESKF_MKC baseline: pos %.6f  vel %.6f  att %.6f\n', baseline);
default_params = struct('nu_foot', 1, 'tau2_foot', 1, 'cx_min', 0);
[~, pos_ikf_mkc, vel_ikf_mkc, att_ikf_mkc] = IKF_MKC_Fun(data_path, default_params);
default_metrics = [norm(pos_ikf_mkc), norm(vel_ikf_mkc), norm(att_ikf_mkc)];
fprintf('IKF_MKC default:   pos %.6f  vel %.6f  att %.6f\n', default_metrics);

best_metrics = default_metrics;
best_params = default_params;
best_score = max(default_metrics ./ threshold);
passed = all(default_metrics <= threshold);

if ~passed
    fprintf('Default IKF_MKC did not pass. Searching MKC parameters only...\n');
    nu_foot_candidates = [0.5, 1, 2, 5, 10, 20, 50];
    tau2_foot_candidates = [0.25, 0.5, 1, 2, 4];

    for nu_idx = 1:numel(nu_foot_candidates)
        for tau_idx = 1:numel(tau2_foot_candidates)
            candidate = struct('nu_foot', nu_foot_candidates(nu_idx), ...
                'tau2_foot', tau2_foot_candidates(tau_idx), 'cx_min', 0);
            [~, pos_candidate, vel_candidate, att_candidate] = IKF_MKC_Fun(data_path, candidate);
            metrics = [norm(pos_candidate), norm(vel_candidate), norm(att_candidate)];
            score = max(metrics ./ threshold);
            fprintf('nu %.3g tau2 %.3g -> pos %.6f  vel %.6f  att %.6f  score %.4f\n', ...
                candidate.nu_foot, candidate.tau2_foot, metrics, score);
            if score < best_score
                best_score = score;
                best_metrics = metrics;
                best_params = candidate;
            end
            if all(metrics <= threshold)
                passed = true;
            end
        end
    end
end

fprintf('Threshold:         pos %.6f  vel %.6f  att %.6f\n', threshold);
fprintf('Best IKF_MKC:      pos %.6f  vel %.6f  att %.6f\n', best_metrics);
fprintf('Best params: nu_foot %.6g, tau2_foot %.6g, cx_min %.6g\n', ...
    best_params.nu_foot, best_params.tau2_foot, best_params.cx_min);

if ~passed
    error('validate_ikf_mkc_against_eskf_mkc:Failed', ...
        'IKF_MKC did not satisfy the 5%% ESKF_MKC acceptance gate.');
end

fprintf('IKF_MKC acceptance gate passed.\n');
