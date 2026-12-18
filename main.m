%% TODO

% Add switch between modes
% Optimal coefficient for linear control 
% Add annotations with formulas


%% Console & Path

clear;
close all;
clc;

ROOT = fileparts(mfilename('fullpath'));
addpath(ROOT, fullfile(ROOT, 'library'));
load_system(fullfile(ROOT, 'library', 'library.slx'));


%% Initialization

% Model Parameters
MODEL.fixedStep = 0.1;
MODEL.usePerts = 0;

% Model Initialization
[CONSTS, ORBIT, SC, SS, ST, MM, IMU, MT, CTR, INITIAL, TIME] = initialize(MODEL.fixedStep);

%% Simulation

MODEL.stopTime = ORBIT.T * 1.0;
MODEL.out = sim(fullfile(ROOT, 'aura_mission.slx'), ...
    "StopTime", "MODEL.stopTime", ...
    "SolverType", "Fixed-step", ...
    "Solver", "ode4", ...
    "FixedStep", "MODEL.fixedStep", ...
    "ReturnWorkspaceOutputs", "on");
