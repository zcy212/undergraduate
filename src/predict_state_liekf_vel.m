function [X_pred, theta_pred, P_pred] = predict_state_liekf_vel(X, theta, P, gyro_, acce_, dt, gravity, i, ...
        contact_0, contact_1, contact_2, contact_3, ...
        d0_omega, d1_omega, d2_omega, d3_omega, foot_radius, Qg, Qa, Qco, Qbg, Qba)

    [R_, v_, p_, d0, d1, d2, d3, ba_, bg_] = separate_state_Vel(X, theta);

    tmp_acce = acce_(:, i);
    omega_meas = gyro_(:, i);
    omega_body = omega_meas - bg_;
    specific_force = tmp_acce - ba_;

    R_pred = R_ * expm(skew(omega_body * dt));
    v_pred = v_ + gravity * dt + R_ * specific_force * dt;
    p_pred = p_ + v_ * dt + 0.5 * gravity * (dt^2) + 0.5 * R_ * specific_force * (dt^2);
    ba_pred = ba_;
    bg_pred = bg_;

    foot_radius_vector = [foot_radius; foot_radius; foot_radius];
    c0 = contact_0(i) > 0.5;
    c1 = contact_1(i) > 0.5;
    c2 = contact_2(i) > 0.5;
    c3 = contact_3(i) > 0.5;

    u0_body = c0 * (skew(d0_omega(:, i)) * foot_radius_vector);
    u1_body = c1 * (skew(d1_omega(:, i)) * foot_radius_vector);
    u2_body = c2 * (skew(d2_omega(:, i)) * foot_radius_vector);
    u3_body = c3 * (skew(d3_omega(:, i)) * foot_radius_vector);

    fv0_pred = R_pred * u0_body;
    fv1_pred = R_pred * u1_body;
    fv2_pred = R_pred * u2_body;
    fv3_pred = R_pred * u3_body;

    d0_pred = d0 + fv0_pred * dt;
    d1_pred = d1 + fv1_pred * dt;
    d2_pred = d2 + fv2_pred * dt;
    d3_pred = d3 + fv3_pred * dt;

    % Error-state order:
    % [rot(1:3), p(4:6), v(7:9), ba(10:12), bg(13:15), d0(16:18), d1(19:21), d2(22:24), d3(25:27)].
    % The translational invariant errors are body-frame quantities, so their
    % propagation includes the -skew(omega_body) terms below.
    A = zeros(27, 27);
    A(1:3, 1:3) = -skew(omega_body);
    A(1:3, 13:15) = -eye(3);

    A(4:6, 4:6) = -skew(omega_body);
    A(4:6, 7:9) = eye(3);

    A(7:9, 1:3) = -skew(specific_force);
    A(7:9, 7:9) = -skew(omega_body);
    A(7:9, 10:12) = -eye(3);

    A(16:18, 1:3) = -skew(u0_body);
    A(16:18, 16:18) = -skew(omega_body);
    A(19:21, 1:3) = -skew(u1_body);
    A(19:21, 19:21) = -skew(omega_body);
    A(22:24, 1:3) = -skew(u2_body);
    A(22:24, 22:24) = -skew(omega_body);
    A(25:27, 1:3) = -skew(u3_body);
    A(25:27, 25:27) = -skew(omega_body);

    F = eye(27) + A * dt;

    swing_relax = 1e4 * eye(3);
    Qd0 = Qco + double(~c0) * swing_relax;
    Qd1 = Qco + double(~c1) * swing_relax;
    Qd2 = Qco + double(~c2) * swing_relax;
    Qd3 = Qco + double(~c3) * swing_relax;

    % Process-noise block order matches the state order above:
    % gyro, position placeholder, accel, ba, bg, d0, d1, d2, d3.
    Q = blkdiag(Qg, zeros(3), Qa, Qba, Qbg, Qd0, Qd1, Qd2, Qd3);

    P_pred = F * P * F' + Q;
    P_pred = 0.5 * (P_pred + P_pred');

    [X_pred, theta_pred] = construct_state_Vel(R_pred, v_pred, p_pred, d0_pred, d1_pred, d2_pred, d3_pred, ba_pred, bg_pred);
end
