%% TODO

% Add switch between modes
% Add annotations with formulas
% Perturbations (fix magnetic add aero)


%% Script

rng(44);

clear;
close all;
clc;

ROOT = fileparts(mfilename('fullpath'));
addpath(ROOT, fullfile(ROOT, 'library'));
addpath(ROOT, genpath(fullfile(ROOT, 'functions')));
load_system(fullfile(ROOT, 'library', 'library.slx'));

% Model Parameters
MODEL.fixedStep = 0.1;
MODEL.usePerts = 1;
MODEL.n_orbits = 10;

% Model Initialization
[CONSTS, ORBIT, SC, SENSORS, TORQUERS, CTR, INITIAL] = initialize(MODEL);

MODEL.stopTime = ORBIT.T * MODEL.n_orbits;
MODEL.out = sim(fullfile(ROOT, 'aura_mission.slx'), ...
    "StopTime", "MODEL.stopTime", ...
    "SolverType", "Fixed-step", ...
    "Solver", "ode4", ...
    "FixedStep", "MODEL.fixedStep", ...
    "ReturnWorkspaceOutputs", "on");
