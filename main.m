%% NMPC Autonomous Driving - MATLAB clean demo
% High-quality robust autonomous driving demo:
% - path following in Frenet-like road coordinates
% - static and dynamic obstacle avoidance
% - adaptive braking based on TTC
% - noisy GPS/IMU/wheel measurements
% - EKF state estimation
% - hard safety monitor and regression test
%
% Run from repository root:
%   main

clear; clc; close all;
addpath(genpath('src'));
addpath(genpath('scenarios'));

rng(7);
params = default_parameters();
scenario = urban_braking_scenario(params);

fprintf('Running safety-aware NMPC-style demo...\n');
log = run_closed_loop_simulation(params, scenario);

metrics = compute_safety_metrics(log, params, scenario);
fprintf('Minimum inflated clearance: %.2f m\n', metrics.minClearance);
fprintf('Minimum TTC: %.2f s\n', metrics.minTTC);
fprintf('Max lateral error: %.2f m\n', max(abs(log.ey)));

assert(metrics.minClearance > params.safety.required_clearance, ...
    'Safety test failed: obstacle clearance below required threshold.');

plot_overview(log, scenario, params, 'results/figures/overview.png');
plot_timeseries(log, params, 'results/figures/timeseries.png');
plot_estimation(log, 'results/figures/ekf_estimation.png');
animate_demo(log, scenario, params, 'results/videos/urban_nmpc_braking_demo.gif');

fprintf('Demo completed. Figures and GIF saved in results/.\n');
