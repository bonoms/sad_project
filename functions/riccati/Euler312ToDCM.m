function DCM = Euler312ToDCM(Euler312)
    c1 = cos(Euler312(1)); s1 = sin(Euler312(1));
    c2 = cos(Euler312(2)); s2 = sin(Euler312(2));
    c3 = cos(Euler312(3)); s3 = sin(Euler312(3));

    A11 = c1 * c3 - s1 * s3 * s2;
    A12 = s1 * c3 + c1 * s3 * s2;
    A13 = -c2 * s3;
    A21 = -s1 * c2;
    A22 = c1 * c2;
    A23 = s2;
    A31 = c1 * s3 + s1 * c3 * s2;
    A32 = s1 * s3 - c1 * c3 * s2;
    A33 = c2 * c3;

    DCM = [A11 A12 A13; A21 A22 A23; A31 A32 A33];
end