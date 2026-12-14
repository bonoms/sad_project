%% TODO

% Add switch between modes (Alessandro)
% Add harmonics to B model (Lorenzo) 
% Optimal linear control (Neha)
% Use magnetorquer (Misha)
% Add annotations with formulas (Each ones)
% Add rate transitions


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
MODEL.usePerts = 1;

% Model Initialization
[CONSTS, ORBIT, SC, SS, ST, MM, IMU, MT, CTR, INITIAL, TIME] = initialize(MODEL.fixedStep);

%% Simulation

MODEL.stopTime = ORBIT.T * 1;
MODEL.out = sim(fullfile(ROOT, 'aura_mission.slx'), ...
    "StopTime", "MODEL.stopTime", ...
    "SolverType", "Fixed-step", ...
    "Solver", "ode4", ...
    "FixedStep", "MODEL.fixedStep", ...
    "ReturnWorkspaceOutputs", "on");
