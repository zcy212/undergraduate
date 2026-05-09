function contact_out = apply_stance_filter(contact_raw, n_confirm)
% 支撑态保守滤波：仅当原始接触连续为1(>0.5)达到 n_confirm 个采样周期后，才输出支撑态(1)
% contact_raw: 原始接触信号 (0/1 或连续值)
% n_confirm: 支撑态确认所需连续采样数
% contact_out: 滤波后的接触信号 (0/1)
contact_out = zeros(size(contact_raw));
cnt = 0;
for i = 1:length(contact_raw)
    if contact_raw(i) > 0.5
        cnt = cnt + 1;
        if cnt >= n_confirm
            contact_out(i) = 1;
        end
    else
        cnt = 0;
    end
end
