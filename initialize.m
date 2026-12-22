function [CONSTS, ORBIT, SC, SS, ST, MM, IMU, MT, CTR, INITIAL, TIME] = initialize(fixedStep, n_orbits, initalEuler, initialOmega, targetEuler)

%% Physical Constants

CONSTS.mu = astroConstants(13);
CONSTS.R_mean = astroConstants(23);
f = astroConstants(43);
CONSTS.R_eq = CONSTS.R_mean / (1 - f)^(1 / 3);
CONSTS.omega = 7.29210e-05;
CONSTS.H0 = 2.98059e-05;
CONSTS.magn_tilt = deg2rad(11.5);

%% Spacecraft Orbital Parameters

% Keplerian elements
height = 800;
ORBIT.sma = CONSTS.R_mean + height;
ORBIT.ecc = 0.001;
ORBIT.inc = deg2rad(80);
ORBIT.raan = 0;
ORBIT.aop = 0;
ORBIT.ta0 = deg2rad(0);
ORBIT.n = sqrt(CONSTS.mu / ORBIT.sma^3);
ORBIT.T = 2 * pi / ORBIT.n;

%% Spacecraft Physical Parameters

% Moment of inertia
Ix = 0.087;
Iy = 0.067;
Iz = 0.033; 
SC.I = diag([Ix Iy Iz]);
SC.I_inv = inv(SC.I);

% Flowing current
SC.j_B = 0*[0.01 0.05 0.01]/1000;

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

SS.Sample_Time = 0.001;
SS.Delay = floor(SS.Sample_Time / fixedStep);
SS.Hold = ceil(SS.Sample_Time / fixedStep) * fixedStep;

% STAR TRACKER
% Based on CubeStar Gen 2

ST.Sigma = deg2rad([0.2 0.2 0.6] / 3)';

ST.Bias = skew(deg2rad(0.0004) * randn(1, 3));
ST.A_misalign = skew(1e-7 * randn(1, 3)) + eye(3, 3);
ST.A_error = skew(ST.Sigma .* randn(1, 3)) + eye(3, 3);

ST.Sample_Time = 1;
ST.Delay = floor(ST.Sample_Time / fixedStep);
ST.Hold = ceil(ST.Sample_Time / fixedStep) * fixedStep;

ST.Max_Slew_Rate = deg2rad(0.3);
ST.Sun_Size = deg2rad(20);

% Magnetometer
% Based on PNI RM3100
MM.SF   = 0;
MM.SF_N = 5e-3;
MM.SF_A = 0;

MM.Bias = 8e-9 * randn(1, 3);
MM.A_misalign = skew(deg2rad(0.5) * randn(3, 1)) + eye(3, 3);

MM.ctime = 100;
MM.D_wn  = 15e-9 * sqrt(2 * fixedStep);
MM.D_b   = 0;
MM.D_rw  = 0;

MM.Sat_High =  800e-6;
MM.Sat_Low  = -800e-6;

MM.Sample_Time = 1 / 37;
MM.Delay = floor(MM.Sample_Time / fixedStep);
MM.Hold  = ceil(MM.Sample_Time / fixedStep) * fixedStep;
MM.q     = 1 / 75 * 1e-6;

MM.f_cutoff = 0.5;

% Inertial Measurement Unit
% Based on Analog Devices ADIS16495-1
IMU.SF = 2e-3;
IMU.SF_N = 2e-3;
IMU.SF_A = 0;

IMU.Bias = deg2rad(0.07) * randn(1, 3);
IMU.A_misalign = skew(deg2rad(0.25) * randn(3, 1)) + eye(3, 3);

IMU.ctime = 100;                                        % Correlation time [s]
IMU.D_wn  = deg2rad(0.002);                             % Rate Noise Density [rad/s/sqrt(Hz)]
IMU.D_b   = deg2rad(0.8 / 3600) * 2 / sqrt(IMU.ctime);  % In-Run Bias Stability [rad/s^(3/2)]
IMU.D_rw  = 0;                                          % Rate Random Walk [rad/s^(3/2)]

IMU.Sat_High = deg2rad(125);
IMU.Sat_Low = deg2rad(-125);

IMU.Sample_Time = 1 / 4250;
IMU.Delay = floor(IMU.Sample_Time / fixedStep);
IMU.Hold = ceil(IMU.Sample_Time / fixedStep) * fixedStep;
IMU.q = deg2rad(1 / 10485760);


%% Actuators

% Magnetic Torquer
% Based on CubeSpace Gen2 CubeTorquer CR0006
MT.m_max = 0.63;

MT.SF = 2.5e-2 * 0;
MT.SF_N = 0;
MT.SF_A = 0;

MT.A_misalign = skew(deg2rad(0.5) * randn(3, 1)) * 0 + eye(3, 3);


%% Control

% Target Orientation

CTR.Set_Euler312 = targetEuler;

% Permutation Matrix
P_312 = [0 0 1;
         1 0 0;
         0 1 0];

% Detumbling
CTR.STB.k = 1e6;
CTR.STB.omega_Min = ST.Max_Slew_Rate;
CTR.STB.f_cutoff = 0.01;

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

[CTR.t_table, CTR.K_table] = get_K_optimal(0, n_orbits * ORBIT.T, CTR.A, CTR.B, CTR.Q, CTR.R, CTR.Set_Euler312, CONSTS, ORBIT);

F = CTR.B;
W = eye(3) * 1e-15 * fixedStep;
V = diag(ST.Sigma.^2) * ST.Sample_Time;

[~, L_T] = icare(CTR.A', CTR.C', F * W * F', V);
CTR.L = L_T';

% Slew Maneuver

e_ref = deg2rad([20; 45; 30]);
omega_ref = deg2rad(0.2);
rho = 2000; % actuation penalty, lower means more control effort

Q = [diag(1./e_ref.^2), zeros(3);
     zeros(3), eye(3)/omega_ref^2];

R = rho * eye(3)/torque_max^2;

CTR.SLEW.K = lqr(CTR.A, CTR.B, Q, R);
CTR.SLEW.KP = CTR.SLEW.K(:, 1:3);
CTR.SLEW.KD = CTR.SLEW.K(:, 4:6);
CTR.SLEW.omega_max = 0.5 * ST.Max_Slew_Rate; % Safety margin below 0.3 deg/s

CTR.SLEW.Kv = -CTR.SLEW.KD\CTR.SLEW.KP;

%% Initial conditions



% Angular velocity
INITIAL.euler = initalEuler; 

% Attitude
INITIAL.omega = initialOmega;

%% Mission Time 
% https://aa.usno.navy.mil/faq/sun_approx

start = '2014-05-26T13:30-05:00'; % date and time of mission start (UTC)
TIME.epoch = datetime(start,'InputFormat','uuuu-MM-dd''T''HH:mmXXX','TimeZone','UTC');
D = juliandate(TIME.epoch) - 2451545.0; % Days since J2000
q = 280.459 + 0.98564736 * D; % Solar mean longitude [deg]
g = 357.529 + 0.98560028*D;% Mean anomaly of the Sun
TIME.lambda0 = deg2rad(mod(q + 1.915*sind(g) + 0.020*sind(2*g), 360)); % Solar ecliptic longitude [rad]


end


function S = skew(v)
S = [  0   -v(3)  v(2);
      v(3)   0   -v(1);
     -v(2)  v(1)   0  ];
end
