function [CONSTS, ORBIT, SC, SS, ST, IMU, INITIAL] = initialize(fixedStep)

%% Physical Constants

CONSTS.mu_E = astroConstants(13);
CONSTS.R_E = astroConstants(23);

%% Spacecraft Orbital Parameters

% Keplerian elements
height = 2000;
ORBIT.sma = CONSTS.R_E + height;
ORBIT.ecc = 0.001;
ORBIT.inc = deg2rad(30);
ORBIT.raan = 0;
ORBIT.aop = 0;

ORBIT.n = sqrt(CONSTS.mu_E / ORBIT.sma^3);
ORBIT.T = 2 * pi / ORBIT.n;

%% Spacecraft Physical Parameters

% Moment of inertia
Ix = 0.087;
Iy = 0.067;
Iz = 0.033; 
SC.I = diag([Ix Iy Iz]);
SC.I_inv = inv(SC.I);

% Flowing current
SC.j_B = [0.01 0.05 0.01];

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
SC.r_cm = [10; 3; 0] * 1e-2;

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

% Target orientation
SC.Euler_Set = [0; 0; 0];
SC.ST_Scan_omega = deg2rad(0.15) * [1 0 0];
SC.SS_Signal_Threshold = 0.5;

%% SENSORS

% SUN SENSOR
G = 1361;
eta = [0 0 0 0 0 0 0.25 0.25 0 0];
packing = 0.8;

SS.P_vec = G * SC.Area .* eta * packing;
SS.P_max   = sum(SS.P_vec);
SS.k_scale = 2e-2;
SS.Bias    = 5e-3 * SS.P_max;  
SS.sigma_W     = 1e-2 * SS.P_max;   % white
SS.sigma_P     = 5e-3 * SS.P_max;   % pink
SS.sigma_B     = 1e-4 * SS.P_max;   % brown

% STAR TRACKER
% Based on CubeStar Gen 2
% all accuracies are given in the sense of rotation 

phi_mis = 1e-7; % given in 312 notation
theta_mis = 1e-7;
psi_mis = 1e-7;

ST.A_misalign = [1 phi_mis -theta_mis; % this should act also as any bias
                 -phi_mis 1 psi_mis;
                 phi_mis -psi_mis 1];

% Sensor star tracker bias matrix
sigma_bias = deg2rad(0.0004);

bias_1 = sigma_bias*randn();
bias_2 = sigma_bias*randn();
bias_3 = sigma_bias*randn();

ST.Bias = diag([bias_1, bias_2, bias_3]);  % pure stretching matrix


% Star tracker accuracy and tolerated slew rate
% phi theta are 0.02 and psi is 0.06
ST.Phi_Acc = deg2rad(0.2 / 3); % divided by 3 since it's reported as 3 sigma
ST.Theta_Acc = deg2rad(0.2 / 3);
ST.Psi_Acc = deg2rad(0.6 / 3); % defined as roll axis

ST.Max_Slew_Rate = deg2rad(0.3); % original of star sensor is 0.3


% Inertial Measurement Unit
% Based on Analog Devices ADIS16495-1
IMU.SF = 2e-3;
IMU.SF_N = 2e-3;
IMU.SF_A = 0;
IMU.Bias = deg2rad(0.07) * randn();
IMU.Sat_High = deg2rad(125);
IMU.Sat_Low = deg2rad(-125);
IMU.Delay = floor(1 / 4250 / fixedStep);
IMU.Hold = ceil(1 / 4250 / fixedStep) * fixedStep;
IMU.sigma_W = deg2rad(0.051);

e = deg2rad(0.25) * randn(3, 1);
IMU.A_misalign = [  1   -e(3)  e(2);
                   e(3)   1   -e(1);
                  -e(2)  e(1)   1  ];


%% Initial conditions

% True anomaly
INITIAL.ta = 0;

% Angular velocity
INITIAL.omega = deg2rad([1 1 1])' * 0;

% Attitude
INITIAL.euler = deg2rad([180 0 0])';

end