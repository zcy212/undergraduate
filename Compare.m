% Compare.m  调用 ESKF_VB_Fun / ESKF_MKC_Fun / ESKF_Fun，比较三种算法的位置、速度、姿态 RMSE（无可视化）
% 在 Compare 中构造 VB 参数结构体并传入三个 function

script_dir = fileparts(mfilename('fullpath'));
addpath(script_dir);

% 数据集路径（可修改为其他数据集）
data_path = fullfile(fileparts(script_dir), '..', 'DATA', '0.2');
if ~isfolder(data_path)
    %data_path = 'D:\坚果云\Kalman&Learning\四足定位\四足定位\四足调试-lsl1\DATA\0.2\';
    data_path = 'D:\坚果云\Kalman&Learning\四足定位\四足定位\四足数据集\flat ground\1.1\';

end

%% 构造 VB 参数结构体（与 ESKF_MKC_Fun 91-105 等一致），并分别定义三套参数
% 公共维度
tau2p = ones(39,1);
tau2r = ones(24,1);
lambdap = ones(39,1);
lambdar = ones(24,1);
rhor = ones(24,1);
nu_r = 1e10 * ones(24, 1);

rhop1 = ones(39-24, 1);
% ESKF baseline: rhop 全 1，nu_p 足端大
rhop_eskf = [rhop1; ones(12,1); ones(12,1)];
nu_p_eskf = [1e10*ones(39-24,1); 1e10*ones(12,1); 1e10*ones(12,1)];
params_eskf = struct('tau2p',tau2p,'tau2r',tau2r,'lambdap',lambdap,'lambdar',lambdar,'rhop',rhop_eskf,'rhor',rhor,'nu_p',nu_p_eskf,'nu_r',nu_r);

% ESKF_MKC: 91-105
rhop_mkc = [rhop1; ones(12,1); ones(12,1)];
nu_p_mkc = [1e10*ones(39-24,1); ones(12,1); ones(12,1)];
params_mkc = struct('tau2p',tau2p,'tau2r',tau2r,'lambdap',lambdap,'lambdar',lambdar,'rhop',rhop_mkc,'rhor',rhor,'nu_p',nu_p_mkc,'nu_r',nu_r);

% ESKF_VB: rhop2=0.8, rhop3=0.995, nu_p2=nu_p3=1
rhop_vb = [rhop1; 0.8*ones(12,1); 0.995*ones(12,1)];
nu_p_vb = [1e10*ones(39-24,1); ones(12,1); ones(12,1)];
params_vb = struct('tau2p',tau2p,'tau2r',tau2r,'lambdap',lambdap,'lambdar',lambdar,'rhop',rhop_vb,'rhor',rhor,'nu_p',nu_p_vb,'nu_r',nu_r);

fprintf('===== 数据集: %s =====\n\n', data_path);

% 1) ESKF (baseline)，传入 params_eskf
fprintf('运行 ESKF_Fun ...\n');
[pose_eskf, pos_rmse_eskf, vel_rmse_eskf, att_rmse_eskf] = ESKF_Fun(data_path, params_eskf);

% 2) ESKF_MKC，传入 params_mkc
fprintf('运行 ESKF_MKC_Fun ...\n');
[pose_mkc, pos_rmse_mkc, vel_rmse_mkc, att_rmse_mkc] = ESKF_MKC_Fun(data_path, params_mkc);

% 3) ESKF_VB，传入 params_vb
fprintf('运行 ESKF_VB_Fun ...\n');
[pose_vb, pos_rmse_vb, vel_rmse_vb, att_rmse_vb] = ESKF_VB_Fun(data_path, params_vb);

%% 打印 RMSE 比较
fprintf('\n');
fprintf('========== 基座位置 RMSE 比较 (m) ==========\n');
fprintf('%-12s   RMSE_x      RMSE_y      RMSE_z      norm\n', 'Algorithm');
fprintf('%s\n', repmat('-', 1, 55));
n_eskf = sqrt(sum(pos_rmse_eskf.^2));
n_mkc  = sqrt(sum(pos_rmse_mkc.^2));
n_vb   = sqrt(sum(pos_rmse_vb.^2));
fprintf('%-12s   %.4f      %.4f      %.4f      %.4f\n', 'ESKF',  pos_rmse_eskf(1), pos_rmse_eskf(2), pos_rmse_eskf(3), n_eskf);
fprintf('%-12s   %.4f      %.4f      %.4f      %.4f\n', 'ESKF_MKC', pos_rmse_mkc(1), pos_rmse_mkc(2), pos_rmse_mkc(3), n_mkc);
fprintf('%-12s   %.4f      %.4f      %.4f      %.4f\n', 'ESKF_VB',  pos_rmse_vb(1), pos_rmse_vb(2), pos_rmse_vb(3), n_vb);

fprintf('\n');
fprintf('========== 基座速度 RMSE 比较 (m/s) ==========\n');
fprintf('%-12s   RMSE_x      RMSE_y      RMSE_z      norm\n', 'Algorithm');
fprintf('%s\n', repmat('-', 1, 55));
vn_eskf = sqrt(sum(vel_rmse_eskf.^2));
vn_mkc  = sqrt(sum(vel_rmse_mkc.^2));
vn_vb   = sqrt(sum(vel_rmse_vb.^2));
fprintf('%-12s   %.4f      %.4f      %.4f      %.4f\n', 'ESKF',  vel_rmse_eskf(1), vel_rmse_eskf(2), vel_rmse_eskf(3), vn_eskf);
fprintf('%-12s   %.4f      %.4f      %.4f      %.4f\n', 'ESKF_MKC', vel_rmse_mkc(1), vel_rmse_mkc(2), vel_rmse_mkc(3), vn_mkc);
fprintf('%-12s   %.4f      %.4f      %.4f      %.4f\n', 'ESKF_VB',  vel_rmse_vb(1), vel_rmse_vb(2), vel_rmse_vb(3), vn_vb);

fprintf('\n');
fprintf('========== 姿态（欧拉角）RMSE 比较 (rad) ==========\n');
fprintf('%-12s   RMSE_roll   RMSE_pitch  RMSE_yaw    norm(rad)\n', 'Algorithm');
fprintf('%s\n', repmat('-', 1, 55));
an_eskf = sqrt(sum(att_rmse_eskf.^2));
an_mkc  = sqrt(sum(att_rmse_mkc.^2));
an_vb   = sqrt(sum(att_rmse_vb.^2));
fprintf('%-12s   %.4f      %.4f      %.4f      %.4f\n', 'ESKF',  att_rmse_eskf(1), att_rmse_eskf(2), att_rmse_eskf(3), an_eskf);
fprintf('%-12s   %.4f      %.4f      %.4f      %.4f\n', 'ESKF_MKC', att_rmse_mkc(1), att_rmse_mkc(2), att_rmse_mkc(3), an_mkc);
fprintf('%-12s   %.4f      %.4f      %.4f      %.4f\n', 'ESKF_VB',  att_rmse_vb(1), att_rmse_vb(2), att_rmse_vb(3), an_vb);

fprintf('\n===== 比较结束 =====\n');
