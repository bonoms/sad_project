%% Console & Path

clear;
close all;
clc;

ROOT = fileparts(mfilename('fullpath'));
addpath(ROOT, fullfile(ROOT, 'library'));
addpath(ROOT, fullfile(ROOT, 'functions'));
load_system(fullfile(ROOT, 'library', 'library.slx'));


%% Initial Conditions

%%rng(42);

% Target attitude
targetEuler = deg2rad([95; 10; 0]);

% Initial attitude
initialEuler = deg2rad([-65; -1; 15]);


% Initial angular velocity
initialOmega = deg2rad([2.02 0.02 0.435]);

% Model Parameters
MODEL.fixedStep = 0.1;
MODEL.usePerts = 1;
MODEL.n_orbits = 3;

%% Initialization

% Model Initialization
[CONSTS, ORBIT, SC, SS, ST, MM, IMU, MT, CTR, INITIAL, TIME] = initialize(MODEL.fixedStep, MODEL.n_orbits, ...
    initialEuler, initialOmega, targetEuler);

%% Simulation
MODEL.stopTime = ORBIT.T * MODEL.n_orbits;
MODEL.out = sim(fullfile(ROOT, 'aura_mission.slx'), ...
    "StopTime", "MODEL.stopTime", ...
    "SolverType", "Fixed-step", ...
    "Solver", "ode4", ...
    "FixedStep", "MODEL.fixedStep", ...
    "ReturnWorkspaceOutputs", "on");
