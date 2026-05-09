function plot_foot_position_error(t_used, p_est, v_est, p_true, v_true, c0_used, num_steps)
    % 绘制基座位置和速度随时间变化的误差 (Est - True)
    num_steps = min([num_steps, length(t_used), size(p_est,2), size(p_true,2), size(v_est,2), size(v_true,2)]);
    t_cut = t_used(1:num_steps);
    p_est_cut = p_est(:, 1:num_steps);
    v_est_cut = v_est(:, 1:num_steps);
    p_true_cut = p_true(:, 1:num_steps);
    v_true_cut = v_true(:, 1:num_steps);
    c0_cut = c0_used(1:num_steps);

    % 基座位置误差、速度误差 (m, m/s)
    pos_err = p_est_cut - p_true_cut;
    vel_err = v_est_cut - v_true_cut;

    figure('Position', [100, 100, 1200, 600]);
    sgtitle('Base Position and Velocity Error vs Time (Est - True)');
    coord_lab = 'XYZ';

    % 基座位置误差
    ax_pos = gobjects(1, 3);
    for coord = 1:3
        ax_pos(coord) = subplot(2, 3, coord);
        plot(t_cut, pos_err(coord,:), 'b-', 'LineWidth', 1);
        hold on;
        plot(t_cut, zeros(1, num_steps), 'k--', 'LineWidth', 0.5);
        shade_contact(gca, c0_cut, t_cut, 'green', 0.1);
        ylabel('Error (m)');
        title(['Position ', coord_lab(coord), ' Error']);
        xlabel('Time (s)');
        grid on;
    end

    % 基座速度误差
    ax_vel = gobjects(1, 3);
    for coord = 1:3
        ax_vel(coord) = subplot(2, 3, 3 + coord);
        plot(t_cut, vel_err(coord,:), 'b-', 'LineWidth', 1);
        hold on;
        plot(t_cut, zeros(1, num_steps), 'k--', 'LineWidth', 0.5);
        shade_contact(gca, c0_cut, t_cut, 'green', 0.1);
        ylabel('Error (m/s)');
        title(['Velocity ', coord_lab(coord), ' Error']);
        xlabel('Time (s)');
        grid on;
    end

    linkaxes([ax_pos, ax_vel], 'x');

    fprintf('\n=== Base Position Error RMSE (m) ===\n');
    rmse_p = compute_rmse(p_est_cut, p_true_cut);
    fprintf('X=%.4f, Y=%.4f, Z=%.4f\n', rmse_p(1), rmse_p(2), rmse_p(3));
    fprintf('\n=== Base Velocity Error RMSE (m/s) ===\n');
    rmse_v = compute_rmse(v_est_cut, v_true_cut);
    fprintf('Vx=%.4f, Vy=%.4f, Vz=%.4f\n', rmse_v(1), rmse_v(2), rmse_v(3));
end
