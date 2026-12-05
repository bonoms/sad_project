function [CONSTS, ORBIT, SC, SS, ST, IMU, CTR, INITIAL] = initialize(fixedStep)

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

SS.Delay = floor(0.1 / fixedStep);
SS.Hold = ceil(0.1 / fixedStep) * fixedStep;

% STAR TRACKER
% Based on CubeStar Gen 2

ST.A_misalign = skew(1e-7 * randn(1, 3));
ST.A_error = skew(deg2rad([0.2 0.2 0.6] / 3) .* randn(1, 3));

ST.Delay = floor(1 / fixedStep);
ST.Hold = ceil(1 / fixedStep) * fixedStep;

ST.Max_Slew_Rate = deg2rad(0.3);
ST.Sun_Size = deg2rad(90);


% Inertial Measurement Unit
% Based on Analog Devices ADIS16495-1

IMU.SF = 2e-3;
IMU.SF_N = 2e-3;
IMU.SF_A = 0;

IMU.Bias = deg2rad(0.07) * randn(1, 3);
IMU.A_misalign = skew(deg2rad(0.25) * randn(3, 1));

IMU.ctime = 100;                                        % Correlation time [s]
IMU.D_wn  = deg2rad(0.002);                             % Rate Noise Density [rad/s/sqrt(Hz)]
IMU.D_b   = deg2rad(0.8 / 3600) * 2 / sqrt(IMU.ctime);  % In-Run Bias Stability [rad/s^(3/2)]
IMU.D_rw  = 0;                                          % Rate Random Walk [rad/s^(3/2)]

IMU.Sat_High = deg2rad(125);
IMU.Sat_Low = deg2rad(-125);

IMU.Delay = floor(1 / 4250 / fixedStep);
IMU.Hold = ceil(1 / 4250 / fixedStep) * fixedStep;
IMU.q = deg2rad(1 / 10485760);

%% Control

% Detumble

CTR.detumble.k = 1e16;

% Repointing

% Target tracking


%% Initial conditions

% True anomaly
INITIAL.ta = 0;

% Angular velocity
INITIAL.omega = deg2rad([1 1 1])';

% Attitude
INITIAL.euler = deg2rad([180 0 0])';

end


function S = skew(v)
S = [  1   -v(3)  v(2);
      v(3)   1   -v(1);
     -v(2)  v(1)   1  ];
end