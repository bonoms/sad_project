function ORBIT = init_ORBIT(CONSTS)
    ORBIT.height = 800;
    ORBIT.sma = CONSTS.R_mean + ORBIT.height;
    ORBIT.ecc = 0.001;
    ORBIT.inc = deg2rad(80);
    ORBIT.raan = 0;
    ORBIT.aop = 0;
    ORBIT.ta0 = 0;
    ORBIT.n = sqrt(CONSTS.mu / ORBIT.sma^3);
    ORBIT.T = 2 * pi / ORBIT.n;
end