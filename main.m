%% TODO

% Verify noise levels for SS
% Measured angle in SS 180
% Verify set modes
% Add control
%   - De-tumbling (Lorenzo)
%       - IMU omega
%   - Non-linear pointing (Alessandro)
%       - IMU omega
%       - IMU Euler 312
%   - Linear pointing (Neha)
%       - IMU omega
%       - ST Euler 312
%   - Safe Mode (Misha)
%       - IMU omega
% Add dead reckoning to IMU (Misha)
% Add magnetorquer (Misha)


%% Initialization

clear;
close all;
clc;

ROOT = fileparts(mfilename('fullpath'));
addpath(ROOT, fullfile(ROOT, 'library'));
load_system(fullfile(ROOT, 'library', 'library.slx'));


%% Simulation

% Model Parameters
MODEL.fixedStep = 0.1;
MODEL.usePerts = 1;

% Model Initialization
[CONSTS, ORBIT, SC, SS, ST, IMU, INITIAL] = initialize(MODEL.fixedStep);


%% Simulink

MODEL.stopTime = ORBIT.T * 0.25;
MODEL.out = sim(fullfile(ROOT, 'aura_mission.slx'), ...
    "StopTime", "MODEL.stopTime", ...
    "SolverType", "Fixed-step", ...
    "Solver", "ode4", ...
    "FixedStep", "MODEL.fixedStep", ...
    "ReturnWorkspaceOutputs", "on");
