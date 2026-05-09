function [X, theta] = construct_state_Vel(R_, v_, p_, d0, d1, d2, d3, ba_, bg_)
    X = zeros(3, 9);
    X(:, 1:3) = R_;
    X(:, 4) = v_;
    X(:, 5) = p_;
    X(:, 6) = d0;
    X(:, 7) = d1;
    X(:, 8) = d2;
    X(:, 9) = d3;
    theta = [ba_; bg_];
end
