function SS = init_SS(MODEL, SC)
    % Sun Sensor
    G = 1361;
    eta = 0.25;
    k_pack = 0.8;

    SS.N_B = SC.N_B;
    SS.P_max = G * eta * k_pack * SC.Area;
    
    SS.SF      = 2e-2;
    SS.SF_N    = 0;
    SS.SF_A    = 0;
    
    SS.Bias     = 5e-3;
    
    SS.ctime    = 100;
    SS.D_wn     = 1e-2;   % white
    SS.D_b      = 5e-3;   % pink
    SS.D_rw     = 1e-4;   % brown
    
    SS.Sample_Time = 0.001;
    SS.Delay = floor(SS.Sample_Time / MODEL.fixedStep);
    SS.Hold = ceil(SS.Sample_Time / MODEL.fixedStep) * MODEL.fixedStep;
end