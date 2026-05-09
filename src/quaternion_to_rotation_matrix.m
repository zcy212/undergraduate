function R = quaternion_to_rotation_matrix(quaternion)
    x = quaternion(1); y = quaternion(2); z = quaternion(3); w = quaternion(4);
    norm_q = sqrt(x^2 + y^2 + z^2 + w^2);
    x = x / norm_q; y = y / norm_q; z = z / norm_q; w = w / norm_q;
    R = [1 - 2*y^2 - 2*z^2, 2*x*y - 2*z*w, 2*x*z + 2*y*w;
         2*x*y + 2*z*w, 1 - 2*x^2 - 2*z^2, 2*y*z - 2*x*w;
         2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x^2 - 2*y^2];
end
