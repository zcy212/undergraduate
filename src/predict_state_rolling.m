function [X_pred, theta_pred, P_pred, F] = predict_state_rolling(X, theta, P, gyro_, acce_, dt, gravity, i, contact_0, contact_1, contact_2, contact_3, ...
                                                        Qg, Qa, Qco, Qfv, Qbg, Qba)
    [R_, v_, p_, d0, d1, d2, d3, fv0, fv1, fv2, fv3, ba_, bg_] = separate_state(X, theta);

    tmp_acce = acce_(:, i);
    omega = gyro_(:, i);
    R_pred = R_ * expm(skew((omega - bg_) * dt));
    v_pred = v_ + gravity * dt + R_ * (tmp_acce - ba_) * dt;
    p_pred = p_ + v_ * dt + 0.5 * gravity * (dt^2) + 0.5 * R_ * (tmp_acce - ba_) * (dt^2);
    bg_pred = bg_;
    ba_pred = ba_;
    fv0_pred = fv0;
    fv1_pred = fv1;
    fv2_pred = fv2;
    fv3_pred = fv3;
    d0_pred = d0 + fv0_pred * dt;
    d1_pred = d1 + fv1_pred * dt;
    d2_pred = d2 + fv2_pred * dt;
    d3_pred = d3 + fv3_pred * dt;

    Q = blkdiag(Qg, zeros(3), Qa, Qba, Qbg, ...
                (Qco + (1e4*eye(3))*(1 - contact_0(i))), ...
                (Qco + (1e4*eye(3))*(1 - contact_1(i))), ...
                (Qco + (1e4*eye(3))*(1 - contact_2(i))), ...
                (Qco + (1e4*eye(3))*(1 - contact_3(i))), ...
                (Qfv + (1e4*eye(3))*(1 - contact_0(i))), ...
                (Qfv + (1e4*eye(3))*(1 - contact_1(i))), ...
                (Qfv + (1e4*eye(3))*(1 - contact_2(i))), ...
                (Qfv + (1e4*eye(3))*(1 - contact_3(i))) ...
    );

    F11 = expm(-skew((omega - bg_) * dt));
    F15 = -eye(3) * dt;
    F31 = -R_pred * skew(tmp_acce - ba_) * dt;
    F34 = -R_pred * dt;
    I3 = eye(3);
    Z3 = zeros(3);
    F = [F11, Z3,  Z3,  Z3,  F15,   Z3, Z3, Z3, Z3,       Z3,    Z3,    Z3,    Z3;
         Z3,  I3,  I3*dt, Z3, Z3,   Z3, Z3, Z3, Z3,       Z3,    Z3,    Z3,    Z3;
         F31, Z3,  I3,  F34, Z3,    Z3, Z3, Z3, Z3,       Z3,    Z3,    Z3,    Z3;
         Z3,  Z3,  Z3,  I3,  Z3,    Z3, Z3, Z3, Z3,       Z3,    Z3,    Z3,    Z3;
         Z3,  Z3,  Z3,  Z3,  I3,    Z3, Z3, Z3, Z3,       Z3,    Z3,    Z3,    Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    I3, Z3, Z3, Z3,       I3*dt, Z3,    Z3,    Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, I3, Z3, Z3,       Z3,    I3*dt, Z3,    Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, I3, Z3,       Z3,    Z3,    I3*dt, Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, Z3, I3,       Z3,    Z3,    Z3,    I3*dt;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, Z3, Z3,       I3,    Z3,    Z3,    Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, Z3, Z3,       Z3,    I3,    Z3,    Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, Z3, Z3,       Z3,    Z3,    I3,    Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, Z3, Z3,       Z3,    Z3,    Z3,    I3];

    P_pred = F * P * F' + Q;
    [X_pred, theta_pred] = construct_state(R_pred, v_pred, p_pred, d0_pred, d1_pred, d2_pred, d3_pred, ...
                                           fv0_pred, fv1_pred, fv2_pred, fv3_pred, ba_pred, bg_pred);
end
