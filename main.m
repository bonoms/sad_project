%% TODO

% Verify set modes
% Add harmonics to B model
% Add control
%   - De-tumbling (Lorenzo)
%       - MM B measurements (B-dot method)
%   - Non-linear pointing (Alessandro)
%       - omega
%       - ST Euler 312
%   - Linear pointing (Neha)
%       - omega
%       - ST Euler 312
%   - Safe Mode (Misha)
%       - omega
% Add magnetorquer (Misha)


%% Console & Path

clear;
close all;
clc;

ROOT = fileparts(mfilename('fullpath'));
addpath(ROOT, fullfile(ROOT, 'library'));
load_system(fullfile(ROOT, 'library', 'library.slx'));


%% Initialization

% Model Parameters
MODEL.fixedStep = 0.05;
MODEL.usePerts = 0;

% Model Initialization
[CONSTS, ORBIT, SC, SS, ST, MM, IMU, MT, CTR, INITIAL] = initialize(MODEL.fixedStep);

%% Simulation

MODEL.stopTime = ORBIT.T * 0.25;
MODEL.out = sim(fullfile(ROOT, 'aura_mission.slx'), ...
    "StopTime", "MODEL.stopTime", ...
    "SolverType", "Fixed-step", ...
    "Solver", "ode4", ...
    "FixedStep", "MODEL.fixedStep", ...
    "ReturnWorkspaceOutputs", "on");
