function [X_update, theta_update] = plus_state_Vel(X_pred, theta_pred, delta)
    delta = reshape(delta, [], 1);
    dR_vec = delta(1:3);
    dp = delta(4:6);
    dv = delta(7:9);
    dtheta = delta(10:15);
    d_d0 = delta(16:18);
    d_d1 = delta(19:21);
    d_d2 = delta(22:24);
    d_d3 = delta(25:27);

    [R_, v_, p_, d0, d1, d2, d3, ba_, bg_] = separate_state_Vel(X_pred, theta_pred);
    dR = exp_new(dR_vec);

    X_update = X_pred;
    X_update(:, 1:3) = R_ * dR;
    X_update(:, 4) = v_ + dv;
    X_update(:, 5) = p_ + dp;
    X_update(:, 6) = d0 + d_d0;
    X_update(:, 7) = d1 + d_d1;
    X_update(:, 8) = d2 + d_d2;
    X_update(:, 9) = d3 + d_d3;
    theta_update = theta_pred + dtheta;
end
