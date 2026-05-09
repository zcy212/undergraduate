clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
addpath(script_dir);

data_path = fullfile(script_dir, 'Data', '0.2');
if ~isfolder(data_path)
    data_path = [];
end

tic;
[~, pos_rmse, vel_rmse, att_rmse] = IKF_MKC_Fun(data_path);
t_loop = toc;

fprintf('=== Main loop time (IKF_MKC): %.2f s ===\n', t_loop);
fprintf('=== Base position RMSE (IKF_MKC) ===\n');
fprintf('RMSE_x = %.4f m, RMSE_y = %.4f m, RMSE_z = %.4f m, norm = %.4f m\n', ...
    pos_rmse(1), pos_rmse(2), pos_rmse(3), norm(pos_rmse));
fprintf('=== Base velocity RMSE (IKF_MKC) ===\n');
fprintf('RMSE_x = %.4f m/s, RMSE_y = %.4f m/s, RMSE_z = %.4f m/s, norm = %.4f m/s\n', ...
    vel_rmse(1), vel_rmse(2), vel_rmse(3), norm(vel_rmse));
fprintf('=== Attitude RMSE (IKF_MKC) ===\n');
fprintf('RMSE_roll = %.4f rad, RMSE_pitch = %.4f rad, RMSE_yaw = %.4f rad, norm = %.4f rad\n', ...
    att_rmse(1), att_rmse(2), att_rmse(3), norm(att_rmse));
