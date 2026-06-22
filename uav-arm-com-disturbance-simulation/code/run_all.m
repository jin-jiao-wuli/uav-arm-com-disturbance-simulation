clear; clc; close all;

projectRoot = fileparts(mfilename('fullpath'));
cd(projectRoot);
addpath(genpath(projectRoot));

if ~exist('results', 'dir')
    mkdir('results');
end

fprintf('\n[1] Checking URDF import...\n');
run('check_urdf_import.m');

fprintf('\n[2] Running CoM workspace scan...\n');
run('com_workspace_scan.m');

fprintf('\n[3] Extracting CoM results...\n');
run('extract_com_results.m');

fprintf('\n[4] Running spring unloading simulations...\n');
run('spring_unloading_sim.m');
run('spring_unloading_task_workspace.m');

fprintf('\n[5] Running attitude ablation...\n');
run('attitude_ablation_pitch.m');

fprintf('\n[6] Running speed boundary analysis...\n');
run('speed_boundary_analysis.m');

fprintf('\n[7] Running ESO bandwidth sensitivity...\n');
run('eso_bandwidth_sensitivity.m');
run('eso_bandwidth_sensitivity_extended.m');

fprintf('\n[8] Running Monte Carlo robustness analysis...\n');
run('monte_carlo_minimal.m');

fprintf('\n[9] Running actuator margin analysis...\n');
run('actuator_saturation_analysis.m');
run('actuator_motor_time_constant_scan.m');

fprintf('\n[10] Running system-level closed-loop simulation...\n');
run('system_attitude_actuator_closedloop.m');

fprintf('\nAll simulations completed. Results are saved in results/.\n');
