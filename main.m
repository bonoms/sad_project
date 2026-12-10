%% TODO

% Add switch between modes (Alessandro)
% Add harmonics to B model (Lorenzo) 
% Add control
%   - Safe Mode (Misha)
%       - omega
% Optimal linear control (Neha)
% Use magnetorquer (Misha)
% Add annotations with formulas (Each ones)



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
