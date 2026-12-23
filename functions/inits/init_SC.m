function SC = init_SC()
    % Moment of inertia
    SC.I = diag([0.087 0.067 0.033]);
    SC.I_inv = inv(SC.I);
    
    % Flowing current
    SC.j_B = [0.01 0.05 0.01]' * 0;
    
    % Panels normals
    SC.N_B = [ 1  0  0;
              -1  0  0;
               0  1  0;
               0 -1  0;
               0  0  1;
               0  0 -1;
              -1  0  0;    % Solar Panel A
              -1  0  0;    % Solar Panel B
               1  0  0;    % Solar Panel A Backside
               1  0  0]';  % Solar Panel B Backside
    
    % Center of mass position
    SC.r_cm = [10 3 0]' * 1e-2;
    
    % Panel center points wrt geometric center
    r_geo = [ 15     0   0;
             -15     0   0;
               0    10   0;
               0   -10   0;
               0     0   5;
               0     0  -5;
             -15    25   0;              % Solar Panel A
             -15   -25   0;              % Solar Panel B
             -15    25   0;              % Solar Panel A Backside
             -15   -25   0]' * 1e-2;     % Solar Panel B Backside
    
    % Panel center points wrt center of mass
    SC.r_F = r_geo - SC.r_cm;
    
    % Panel areas
    SC.Area  = [2 2 3 3 6 6 3 3 3 3] * 1e-2;
    
    % Specular reflection coefficients
    SC.rho_s = [0 0 0 0 0.10 0.10 0.10 0.10 0 0];
    
    % Diffuse reflection coefficients
    SC.rho_d = [0 0 0 0 0.25 0.25 0.25 0.25 0 0];
end