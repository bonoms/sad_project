function CTR = init_CTR(MODEL, CONSTS, ORBIT, SC, ST, MT, INITIAL)
    % Permutation Matrix
    P_312 = [0 0 1;
             1 0 0;
             0 1 0];
    
    % Detumbling
    CTR.STB.k = 1e6;
    CTR.STB.f_cutoff = 0.01;
    CTR.STB.omega_turnoff = ST.Max_Slew_Rate * 0.5;
    
    % Inertial pointing
    CTR.A = [zeros(3), P_312;
        zeros(3), zeros(3)];
    CTR.B = [zeros(3);
        SC.I_inv];
    CTR.C = [eye(3), zeros(3)];
    CTR.D = zeros(3);
    
    euler_max = deg2rad(10);
    omega_max = deg2rad(0.1);
    torque_max = MT.m_max * 2e-5;
    
    CTR.Q = [eye(3) / euler_max^2, zeros(3); 
        zeros(3), eye(3) / omega_max^2];
    CTR.R = eye(3) / torque_max^2;
    
    [CTR.t_table, CTR.K_table] = get_K_optimal(0, MODEL.n_orbits * ORBIT.T, CTR.A, CTR.B, CTR.Q, CTR.R, INITIAL.target, CONSTS, ORBIT);
    
    F = CTR.B;
    W = eye(3) * 1e-15 * MODEL.fixedStep;
    V = diag(ST.Sigma.^2) * ST.Sample_Time;
    
    [~, L_T] = icare(CTR.A', CTR.C', F * W * F', V);
    CTR.L = L_T';
    
    % Slew Maneuver
    angle_ref = deg2rad(20);
    omega_ref = deg2rad(0.2);
    rho = 2000; % actuation penalty, lower means more control effort
    
    Q = [eye(3) / angle_ref^2, zeros(3);
         zeros(3), eye(3) / omega_ref^2];
    R = rho * eye(3) / torque_max^2;
    
    CTR.SLEW.K = lqr(CTR.A, CTR.B, Q, R);
    CTR.SLEW.Kp = CTR.SLEW.K(:, 1:3);
    CTR.SLEW.Kd = CTR.SLEW.K(:, 4:6);
    CTR.SLEW.omega_max = 0.5 * ST.Max_Slew_Rate;
    
    CTR.SLEW.Kv = -CTR.SLEW.Kd \ CTR.SLEW.Kp;

    CTR.angle_in = deg2rad(10);
    CTR.angle_out = deg2rad(15);
    CTR.omega_in = deg2rad(0.2);
    CTR.omega_out = deg2rad(0.3);
end