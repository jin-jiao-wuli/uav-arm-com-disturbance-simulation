# UAV-Arm Center-of-Mass Disturbance Simulation

This repository provides MATLAB scripts, URDF parameters, and CSV outputs for
reproducing the center-of-mass disturbance, attitude-control, actuator-margin,
Monte Carlo robustness, and system-level closed-loop simulations in the
manuscript.

## 1. Environment

- MATLAB: R2021b or later recommended
- Required toolboxes:
  - Robotics System Toolbox
  - Statistics and Machine Learning Toolbox
- Operating system used to prepare this package: Windows

Run all commands from the repository root. The MATLAB scripts use paths such as
`fullfile(pwd, 'urdf', ...)` and `fullfile('results', ...)`, so the current
working directory should be this repository root.

## 2. Repository Structure

- `*.m`: MATLAB scripts for each simulation experiment.
- `urdf/`: URDF model used for center-of-mass and inertia parameter extraction.
- `results/`: CSV output files corresponding to manuscript tables. Top-level
  CSV files are the main review/reproduction artifacts; subdirectories contain
  additional generated outputs from previous runs.
- `docs/`: parameter notes, reproduction guide, and table-to-script mapping.
- `figures/`: placeholder for exported manuscript figures when needed.

The scripts are intentionally kept in the repository root because several
existing scripts assume root-relative paths. This preserves the current
reproducible chain without a broad path refactor.

## 3. Run Order

Use `run_all.m` to execute the complete chain, or run the scripts manually in
the following order:

1. `check_urdf_import.m`
2. `com_workspace_scan.m`
3. `extract_com_results.m`
4. `spring_unloading_sim.m`
5. `spring_unloading_task_workspace.m`
6. `attitude_ablation_pitch.m`
7. `speed_boundary_analysis.m`
8. `eso_bandwidth_sensitivity.m`
9. `eso_bandwidth_sensitivity_extended.m`
10. `monte_carlo_minimal.m`
11. `actuator_saturation_analysis.m`
12. `actuator_motor_time_constant_scan.m`
13. `system_attitude_actuator_closedloop.m`

In MATLAB:

```matlab
run('run_all.m')
```

## 4. Random Seed

Monte Carlo simulations use:

```matlab
rng(1)
```

Each uncertainty level and speed condition uses `N = 200` independent samples.
The main Monte Carlo outputs are `mc_minimal_trial_results.csv`,
`mc_minimal_summary.csv`, `mc_minimal_pairwise_improvement.csv`, and
`mc_minimal_pairwise_summary.csv`.

## 5. Main Outputs

| Manuscript section | Script | Output CSV |
| --- | --- | --- |
| Workspace CoM scan | `com_workspace_scan.m` | `results/com_workspace_scan_with_base.csv` |
| Workspace key points | `extract_com_results.m` | `results/table_j1_deployment_key_points.csv` |
| Spring unloading | `spring_unloading_sim.m`, `spring_unloading_task_workspace.m` | `results/spring_unloading_metrics.csv`, `results/spring_fitted_parameters.csv` |
| Controller ablation | `attitude_ablation_pitch.m` | `results/attitude_ablation_metrics.csv` |
| Speed boundary | `speed_boundary_analysis.m` | `results/speed_boundary_control_metrics.csv`, `results/speed_boundary_disturbance_metrics.csv`, `results/simulation_thresholds.csv` |
| ESO bandwidth | `eso_bandwidth_sensitivity.m`, `eso_bandwidth_sensitivity_extended.m` | `results/eso_bandwidth_sensitivity_summary.csv`, `results/eso_bandwidth_sensitivity_extended_summary.csv` |
| Monte Carlo robustness | `monte_carlo_minimal.m` | `results/mc_minimal_trial_results.csv`, `results/mc_minimal_summary.csv`, `results/mc_minimal_pairwise_summary.csv` |
| Actuator margin | `actuator_saturation_analysis.m` | `results/actuator_static_workspace_summary.csv`, `results/actuator_dynamic_summary.csv` |
| Motor time constant | `actuator_motor_time_constant_scan.m` | `results/actuator_motor_time_constant_summary.csv` |
| System closed loop | `system_attitude_actuator_closedloop.m` | `results/system_closedloop_summary.csv` |

## 6. License and Citation

Code and documentation are released under the MIT License. If this repository
supports a publication or derivative work, cite it using `CITATION.cff`.
