function CONSTS = init_CONSTS()
    CONSTS.mu = astroConstants(13);
    CONSTS.R_mean = astroConstants(23);
    CONSTS.f = astroConstants(43);
    CONSTS.R_eq = CONSTS.R_mean / (1 - CONSTS.f)^(1 / 3);
    CONSTS.omega = 7.29210e-05;
    CONSTS.H0 = 2.98059e-05;
    CONSTS.magn_tilt = deg2rad(11.5);
end