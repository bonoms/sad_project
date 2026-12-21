function B = get_B_magn(t, r, CONSTS)
    c_t = cos(CONSTS.omega * t); s_t = sin(CONSTS.omega * t);
    c_a = cos(CONSTS.magn_tilt); s_a = sin(CONSTS.magn_tilt);
    m_hat = [c_t * s_a; s_t * s_a; c_a];

    r_norm = norm(r);
    r_hat = r / r_norm;

    B = (CONSTS.R_eq / r_norm)^3 * CONSTS.H0 * ...
        (3 * dot(m_hat, r_hat) * r_hat - m_hat);
end