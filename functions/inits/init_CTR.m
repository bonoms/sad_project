function CTR = init_CTR(MODEL, CONSTS, ORBIT, SC, ST, MT)
    % Target Orientation
    CTR.Set_Euler312 = deg2rad([30 15 20])' * 0;
    
    % 312 Permutation Matrix
    P_312 = [0 0 1;
             1 0 0;
             0 1 0];
    
    % Detumbling
    CTR.STB.k = 1e6;
    CTR.STB.omega_Min = ST.Max_Slew_Rate;
    CTR.STB.f_cutoff = 0.05;
    
    % Slew Maneuver
    Kp = [5.70e-9; 1.02e-4; 7.11e-7];
    Kd = [1.76e-4; 3.36e-4; 2.45e-4];
    CTR.SLEW.K = [diag(Kp) * P_312', diag(Kd)];
    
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
    
    [CTR.t_table, CTR.K_table] = get_K_optimal(0, MODEL.n_orbits * ORBIT.T, CTR.A, CTR.B, CTR.Q, CTR.R, CTR.Set_Euler312, CONSTS, ORBIT);
    
    F = CTR.B;
    W = eye(3) * 1e-15 * MODEL.fixedStep;
    V = diag(ST.Sigma.^2) * ST.Sample_Time;
    
    [~, L_T] = icare(CTR.A', CTR.C', F * W * F', V);
    CTR.L = L_T';
end