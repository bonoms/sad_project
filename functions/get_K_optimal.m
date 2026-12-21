function [t_table, K_table] = get_K_optimal(t0, t1, A, B, Q, R, Set_Euler312, CONSTS, ORBIT)
    N_orbits = 5;
    tspan = [t1 + N_orbits * ORBIT.T t0];

    Set_A_BN = Euler312ToDCM(Set_Euler312);

    R_inv = inv(R);
    Svf = reshape(Q, 36, 1);

    get_B_eff_t = @(t) get_B_eff(t, B, Set_A_BN, CONSTS, ORBIT);

    prde = @(t, Sv) rhs_riccati(Sv, A, get_B_eff_t(t), Q, R_inv);
    opts = odeset('RelTol', 1e-7, 'AbsTol', 1e-9);
    Pv_sol = ode45(prde, tspan, Svf, opts);

    N_points = 1000;
    t_table = linspace(t0, t1, N_points);

    Pv_table = deval(Pv_sol, t_table);
    K_table = zeros(3, 6, N_points);
    for k = 1:N_points
        P = reshape(Pv_table(:, k), 6, 6);
        P = 0.5 * (P + P');
        B_eff = get_B_eff_t(t_table(k));
        K_table(:, :, k) = R \ (B_eff' * P);
    end
end

function B_eff = get_B_eff(t, B, Set_A_BN, CONSTS, ORBIT)
    r = get_position(t, ORBIT, CONSTS.mu);
    B_magn_N = get_B_magn(t, r, CONSTS);
    B_magn_B = Set_A_BN * B_magn_N;
    B_eff = B * (eye(3) - B_magn_B * B_magn_B' / norm(B_magn_B)^2);

end

function Pv_dot = rhs_riccati(Pv, A, B_eff, Q, R_inv)
    P = reshape(Pv, 6, 6);
    P_dot = -(A' * P + P * A + Q - P * B_eff * R_inv * B_eff' * P);
    Pv_dot = reshape(P_dot, 36, 1);
end