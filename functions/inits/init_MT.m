function MT = init_MT()
    % Magnetic Torquer
    % Based on CubeSpace Gen2 CubeTorquer CR0006
    MT.m_max = 0.63;
    
    MT.SF = 2.5e-2 * 0;
    MT.SF_N = 0;
    MT.SF_A = 0;
    
    MT.A_misalign = skew(deg2rad(0.5) * randn(3, 1)) * 0 + eye(3, 3);
end