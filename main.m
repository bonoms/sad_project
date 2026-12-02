%% TODO

% Single eclipse calculator block
% Verify noise levels for SS
% Noise in ST?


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
MODEL.usePerts = 0;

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
