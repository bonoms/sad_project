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
addpath(ROOT, fullfile(ROOT, 'functions'));
load_system(fullfile(ROOT, 'library', 'library.slx'));


%% Initialization

% Model Parameters
MODEL.fixedStep = 0.1;
MODEL.usePerts = 1;
MODEL.n_orbits = 1;

% Model Initialization
[CONSTS, ORBIT, SC, SS, ST, MM, IMU, MT, CTR, INITIAL, TIME] = initialize(MODEL.fixedStep, MODEL.n_orbits);

%% Simulation
MODEL.stopTime = ORBIT.T * MODEL.n_orbits;
MODEL.out = sim(fullfile(ROOT, 'aura_mission.slx'), ...
    "StopTime", "MODEL.stopTime", ...
    "SolverType", "Fixed-step", ...
    "Solver", "ode4", ...
    "FixedStep", "MODEL.fixedStep", ...
    "ReturnWorkspaceOutputs", "on");
