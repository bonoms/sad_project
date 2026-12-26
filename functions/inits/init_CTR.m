function CTR = init_CTR(MODEL, CONSTS, ORBIT, SC, ST, MT, INITIAL)
    % Detumbling
    CTR.STB.k = 1e6;
    CTR.STB.f_cutoff = 0.01;
    CTR.STB.omega_turnoff = ST.Max_Slew_Rate * 0.5;
    
    % Mapping matrix
    theta = INITIAL.target(2);
    psi = INITIAL.target(3);
    R1 = rotmat([1 0 0]', -theta);
    R2 = rotmat([0 1 0]', -psi);
    M_312 = [R2 * R1 * [0; 0; 1], R2 * [1; 0; 0], [0; 1; 0]];

    % Inertial pointing
    CTR.A = [zeros(3), inv(M_312);
             zeros(3), zeros(3)];
    CTR.B = [zeros(3);
             SC.I_inv];
    CTR.C = [eye(3), zeros(3)];
    CTR.D = zeros(3);
    
    euler_max = deg2rad(10);
    omega_max = deg2rad(1);
    torque_max = MT.m_max * 2e-6;
    
    CTR.Q = [eye(3) / euler_max^2, zeros(3); 
        zeros(3), eye(3) / omega_max^2];
    CTR.R = eye(3) / torque_max^2;
    
    [CTR.t_table, CTR.K_table] = get_K_optimal(0, MODEL.n_orbits * ORBIT.T, CTR.A, CTR.B, CTR.Q, CTR.R, INITIAL.target, CONSTS, ORBIT);
    
    F = CTR.B;
    W = eye(3) * 1e-11 * MODEL.fixedStep;
    V = diag(ST.Sigma.^2) * ST.Sample_Time;
    
    [~, L_T] = icare(CTR.A', CTR.C', F * W * F', V);
    CTR.L = L_T';
    
    omega_n = 0.0015;
    zeta = 1.0;
    CTR.SLEW.Kp = omega_n^2 * SC.I;
    CTR.SLEW.Kd = 2 * zeta * omega_n * SC.I;

    CTR.angle_in = deg2rad(20);
    CTR.angle_out = deg2rad(30);
    CTR.omega_in = deg2rad(0.2);
    CTR.omega_out = deg2rad(0.3);
end