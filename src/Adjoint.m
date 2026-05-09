function Adjx = Adjoint(X)

    N = size(X, 2) - 3;
    R = X(1:3, 1:3);
    R_cell = repmat({R}, 1, N + 1);
    Adjx = blkdiag(R_cell{:});
    for i = 1:N
        Adjx(1 + 3*i:3 + 3*i, 1:3) = skew(X(1:3, 3 + i))*R;
    end

end


