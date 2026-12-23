function r = get_position(t, ORBIT, mu)
    n = sqrt(mu / ORBIT.sma^3);
    ma0 = ta2ma(ORBIT.ta0, ORBIT.ecc);
    ma = wrapTo2Pi(ma0 + n * t);
    ta = ma2ta(ma, ORBIT.ecc);

    r_norm = ORBIT.sma * (1 - ORBIT.ecc^2) / (1 + ORBIT.ecc * cos(ta));

    c_inc = cos(ORBIT.inc); s_inc = sin(ORBIT.inc);
    c_raan = cos(ORBIT.raan); s_raan = sin(ORBIT.raan);
    c_aop = cos(ORBIT.aop); s_aop = sin(ORBIT.aop);
    c_ta = cos(ta); s_ta = sin(ta);

    r_rth = r_norm * [c_ta; s_ta; 0];

    R_raan = [c_raan, -s_raan, 0;
              s_raan,  c_raan, 0;
              0,       0,      1];
    R_inc  = [1,  0,      0;
              0,  c_inc, -s_inc;
              0,  s_inc,  c_inc];
    R_aop  = [c_aop, -s_aop, 0;
              s_aop,  c_aop, 0;
              0,      0,     1];

    r = R_raan * R_inc * R_aop * r_rth;
end


function ma = ta2ma(ta, ecc)
    ea = 2 * atan(sqrt((1 - ecc) / (1 + ecc)) * tan(ta / 2));
    ma = ea2ma(ea, ecc);
end

function ta = ma2ta(ma, ecc)
    ea = fzero(@(x) ea2ma(x, ecc) - ma, ma);
    ta = ea2ta(ea, ecc);
end

function ta = ea2ta(ea, ecc)
    ta = atan2(sqrt(1 - ecc^2) * sin(ea), cos(ea) - ecc);
end

function ma = ea2ma(ea, ecc)
    ma = ea - ecc * sin(ea);
end