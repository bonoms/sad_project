function ST = init_ST(MODEL)
    % Star Tracker
    % Based on CubeStar Gen 2
    ST.Sigma = deg2rad([0.2 0.2 0.6] / 3)';
    
    ST.Misalign = skew(1e-7 * randn(1, 3)) + eye(3, 3);
    ST.Error = skew(ST.Sigma .* randn(1, 3)) + eye(3, 3);
    ST.Bias = skew(deg2rad(0.0004) * randn(1, 3)) + eye(3, 3);

    ST.Sample_Time = 1;
    ST.Delay = floor(ST.Sample_Time / MODEL.fixedStep);
    ST.Hold = ceil(ST.Sample_Time / MODEL.fixedStep) * MODEL.fixedStep;
    
    ST.Max_Slew_Rate = deg2rad(0.3);
    ST.Min_Sun_Angle = deg2rad(50);
end