function MM = init_MM(MODEL)
    % Magnetometer
    % Based on PNI RM3100
    MM.SF   = 0;
    MM.SF_N = 5e-3;
    MM.SF_A = 0;
    
    MM.Bias = 8e-9 * randn(1, 3);
    MM.A_misalign = skew(deg2rad(0.5) * randn(3, 1)) + eye(3, 3);
    
    MM.ctime = 100;
    MM.D_wn  = 15e-9 * sqrt(2 * MODEL.fixedStep);
    MM.D_b   = 0;
    MM.D_rw  = 0;
    
    MM.Sat_High =  800e-6;
    MM.Sat_Low  = -800e-6;
    
    MM.Sample_Time = 1 / 37;
    MM.Delay = floor(MM.Sample_Time / MODEL.fixedStep);
    MM.Hold  = ceil(MM.Sample_Time / MODEL.fixedStep) * MODEL.fixedStep;
    MM.q     = 1 / 75 * 1e-6;
    
    MM.f_cutoff = 0.05;
end