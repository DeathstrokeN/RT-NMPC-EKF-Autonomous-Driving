% Regression test. Run from repository root.
clear; clc; addpath(genpath('src')); addpath(genpath('scenarios'));
p=default_parameters(); scenario=urban_braking_scenario(p);
log=run_closed_loop_simulation(p,scenario);
metrics=compute_safety_metrics(log,p,scenario);
fprintf('Minimum clearance = %.3f m\n',metrics.minClearance);
assert(metrics.minClearance > p.safety.required_clearance,'Collision or unsafe clearance detected.');
fprintf('PASS: no collision and clearance margin respected.\n');
