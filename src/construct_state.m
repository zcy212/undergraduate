function [X, theta] = construct_state(R_, v_, p_, d0, d1, d2, d3, fv0, fv1, fv2, fv3, ba_, bg_)
    X = zeros(3, 13);
    X(:, 1:3) = R_;
    X(:, 4) = v_;
    X(:, 5) = p_;
    X(:, 6) = d0;
    X(:, 7) = d1;
    X(:, 8) = d2;
    X(:, 9) = d3;
    X(:, 10) = fv0;
    X(:, 11) = fv1;
    X(:, 12) = fv2;
    X(:, 13) = fv3;
    theta = [ba_; bg_];
end
