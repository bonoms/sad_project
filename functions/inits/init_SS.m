function SS = init_SS(MODEL, SC)
    % Sun Sensor
    G = 1361;
    eta = [0 0 0 0 0 0 0.25 0.25 0 0];
    k_pack = 0.8;
    
    SS.P_vec = G * SC.Area .* eta * k_pack;
    SS.P_max = sum(SS.P_vec);
    
    SS.SF      = 2e-2;
    SS.SF_N    = 0;
    SS.SF_A    = 0;
    
    SS.Bias     = 5e-3 * SS.P_max;
    
    SS.ctime    = 100;
    SS.D_wn     = 1e-2 * SS.P_max;   % white
    SS.D_b      = 5e-3 * SS.P_max;   % pink
    SS.D_rw     = 1e-4 * SS.P_max;   % brown
    
    SS.Sample_Time = 0.001;
    SS.Delay = floor(SS.Sample_Time / MODEL.fixedStep);
    SS.Hold = ceil(SS.Sample_Time / MODEL.fixedStep) * MODEL.fixedStep;
end