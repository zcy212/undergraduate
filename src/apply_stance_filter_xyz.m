function contact_out = apply_stance_filter_xyz(contact_raw, n_confirm_xyz)
% 支撑态保守滤波（x,y,z轴独立）：仅当原始接触在x,y,z各轴分别连续达标后，才输出支撑态(1)
% contact_raw: 原始接触信号 (0/1 或连续值)
% n_confirm_xyz: [n_x, n_y, n_z] 各轴支撑态确认所需连续采样数
% contact_out: 滤波后的接触信号 (0/1)，当x,y,z三轴均确认后才为1
n_confirm_xyz = n_confirm_xyz(:);
if length(n_confirm_xyz) < 3
    n_confirm_xyz = [n_confirm_xyz(:); repmat(n_confirm_xyz(1), 3 - length(n_confirm_xyz), 1)];
end
cx = apply_stance_filter(contact_raw, n_confirm_xyz(1));
cy = apply_stance_filter(contact_raw, n_confirm_xyz(2));
cz = apply_stance_filter(contact_raw, n_confirm_xyz(3));
contact_out = double(cx > 0.5 & cy > 0.5 & cz > 0.5);
