# Parameter Notes

This file summarizes the main reproducibility parameters encoded in the MATLAB
scripts. The scripts are the source of truth for exact numerical values.

## Model and Workspace

- URDF file: `urdf/uav_arm_clean.urdf`
- CoM map output: `results/com_workspace_scan_with_base.csv`
- Gravity constant in CoM scan: `g = 9.80665`
- Expected total mass check in CoM scan: `M_expected = 4.06482 kg`

## Minimal Attitude Model

- Attitude channel: pitch-axis minimal model
- Nominal inertia in attitude simulations: `Jy = 0.09 kg*m^2`
- Controller families:
  - `PID`
  - `PID_FF`
  - `PID_ESO`
  - `PID_FF_ESO`

## Monte Carlo Robustness

- Random seed: `rng(1)`
- Trials per uncertainty level and speed condition: `nTrials = 200`
- Main outputs:
  - `results/mc_minimal_trial_results.csv`
  - `results/mc_minimal_summary.csv`
  - `results/mc_minimal_pairwise_improvement.csv`
  - `results/mc_minimal_pairwise_summary.csv`

## Actuator and System-Level Studies

- Static actuator workspace summary:
  `results/actuator_static_workspace_summary.csv`
- Dynamic actuator summary:
  `results/actuator_dynamic_summary.csv`
- Motor time-constant summary:
  `results/actuator_motor_time_constant_summary.csv`
- System closed-loop summary:
  `results/system_closedloop_summary.csv`
