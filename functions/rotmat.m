function R = rotmat(axis, angle)
    u = axis(:) / norm(axis);
    K = skew(u);
    R = eye(3) + sin(angle) * K + (1 - cos(angle)) * (K * K);
end
