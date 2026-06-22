# Reproduction Guide

## Overview

The reproducible chain starts from `urdf/uav_arm_clean.urdf`, scans the
workspace center-of-mass disturbance map, and then reuses
`results/com_workspace_scan_with_base.csv` in the controller, speed-boundary,
ESO-bandwidth, actuator, Monte Carlo, and closed-loop scripts.

Run MATLAB from the repository root:

```matlab
run('run_all.m')
```

## Dependency Chain

1. `check_urdf_import.m` verifies that `urdf/uav_arm_clean.urdf` can be loaded.
2. `com_workspace_scan.m` generates `results/com_workspace_scan_with_base.csv`.
3. `extract_com_results.m` extracts workspace key points from the CoM scan.
4. `spring_unloading_sim.m` and `spring_unloading_task_workspace.m` generate
   spring unloading summary tables.
5. `attitude_ablation_pitch.m` reads the CoM scan and compares PID, PID+FF,
   PID+ESO, and PID+FF+ESO attitude control.
6. `speed_boundary_analysis.m` reads the CoM scan and evaluates speed-dependent
   disturbance and control metrics.
7. `eso_bandwidth_sensitivity.m` and
   `eso_bandwidth_sensitivity_extended.m` evaluate ESO bandwidth sensitivity.
8. `monte_carlo_minimal.m` fixes `rng(1)`, uses `nTrials = 200`, and writes
   trial-level, summary, and pairwise tables.
9. `actuator_saturation_analysis.m` evaluates static and dynamic actuator
   margin using generated trajectory data.
10. `actuator_motor_time_constant_scan.m` evaluates motor time-constant effects.
11. `system_attitude_actuator_closedloop.m` produces system-level closed-loop
   summary and time-series CSV files.

## Notes

- Keep the current working directory at the repository root.
- Existing scripts write outputs to `results/`.
- Top-level `results/*.csv` files are the main manuscript table artifacts.
- Result subdirectories contain additional run products and figures from prior
  experiments.
