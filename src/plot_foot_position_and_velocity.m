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
    figure('Position', [100, 100, 1200, 800]);
    sgtitle('Foot Position Estimation vs Ground Truth');
    legs_d = {d0_est_cut, d1_est_cut, d2_est_cut, d3_est_cut};
    legs_t = {d0_true_cut, d1_true_cut, d2_true_cut, d3_true_cut};
    legs_c = {c0_cut, c1_cut, c2_cut, c3_cut};
    legs_fv = {fv0_est_cut, fv1_est_cut, fv2_est_cut, fv3_est_cut};
    legs_vt = {d0_v_true_cut, d1_v_true_cut, d2_v_true_cut, d3_v_true_cut};
    % Velocity: only plot during contact (stance); set to NaN otherwise
    legs_fv_masked = cell(1, 4);
    legs_vt_masked = cell(1, 4);
    for leg = 1:4
        mask = (legs_c{leg} > 0.5);
        legs_fv_masked{leg} = legs_fv{leg};
        legs_fv_masked{leg}(:, ~mask) = NaN;
        legs_vt_masked{leg} = legs_vt{leg};
        legs_vt_masked{leg}(:, ~mask) = NaN;
    end
    coord_lab = 'XYZ';
    % Position: full curve; shade_contact shows stance regions
    ax_pos = gobjects(4, 3);
    for leg = 1:4
        for coord = 1:3
            ax_pos(leg, coord) = subplot(4, 3, (leg-1)*3 + coord);
            plot(t_cut, legs_d{leg}(coord,:), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Estimated'); hold on;
            plot(t_cut, legs_t{leg}(coord,:), 'r-', 'LineWidth', 1.5, 'DisplayName', 'Ground Truth');
            shade_contact(gca, legs_c{leg}, t_cut, 'green', 0.1);
            title(['Leg ', num2str(leg-1), ' - ', coord_lab(coord), ' Pos']);
            xlabel('Time (s)');
            if leg == 1 && coord == 1
                legend('Location', 'best');
            end
        end
    end
    linkaxes(ax_pos(:), 'x');
    figure('Position', [100, 100, 1200, 800]);
    sgtitle('Foot Velocity Estimation vs Ground Truth');
    ax_vel = gobjects(4, 3);
    for leg = 1:4
        for coord = 1:3
            ax_vel(leg, coord) = subplot(4, 3, (leg-1)*3 + coord);
            plot(t_cut, legs_fv_masked{leg}(coord,:), 'b-', 'LineWidth', 1.5); hold on;
            plot(t_cut, legs_vt_masked{leg}(coord,:), 'r-', 'LineWidth', 1.5);
            shade_contact(gca, legs_c{leg}, t_cut, 'green', 0.1);
            title(['Leg ', num2str(leg-1), ' - V', coord_lab(coord)]);
            xlabel('Time (s)');
        end
    end
    linkaxes(ax_vel(:), 'x');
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
