# Manuscript Table Mapping

| Manuscript content | MATLAB script | Primary CSV output |
| --- | --- | --- |
| URDF import check | `check_urdf_import.m` | Console verification |
| CoM workspace scan | `com_workspace_scan.m` | `results/com_workspace_scan_with_base.csv` |
| CoM key points | `extract_com_results.m` | `results/table_j1_deployment_key_points.csv` |
| Spring unloading parameters | `spring_unloading_sim.m` | `results/spring_fitted_parameters.csv` |
| Spring unloading workspace | `spring_unloading_task_workspace.m` | `results/spring_unloading_workspace.csv` |
| Controller ablation | `attitude_ablation_pitch.m` | `results/attitude_ablation_metrics.csv` |
| Speed disturbance boundary | `speed_boundary_analysis.m` | `results/speed_boundary_disturbance_metrics.csv` |
| Speed control boundary | `speed_boundary_analysis.m` | `results/speed_boundary_control_metrics.csv` |
| Simulation thresholds | `sim_thresholds.m`, `speed_boundary_analysis.m` | `results/simulation_thresholds.csv` |
| ESO bandwidth sensitivity | `eso_bandwidth_sensitivity.m` | `results/eso_bandwidth_sensitivity_summary.csv` |
| Extended ESO bandwidth sensitivity | `eso_bandwidth_sensitivity_extended.m` | `results/eso_bandwidth_sensitivity_extended_summary.csv` |
| Monte Carlo trial data | `monte_carlo_minimal.m` | `results/mc_minimal_trial_results.csv` |
| Monte Carlo summary | `monte_carlo_minimal.m` | `results/mc_minimal_summary.csv` |
| Monte Carlo pairwise statistics | `monte_carlo_minimal.m` | `results/mc_minimal_pairwise_summary.csv` |
| Actuator static workspace margin | `actuator_saturation_analysis.m` | `results/actuator_static_workspace_summary.csv` |
| Actuator dynamic margin | `actuator_saturation_analysis.m` | `results/actuator_dynamic_summary.csv` |
| Motor time-constant scan | `actuator_motor_time_constant_scan.m` | `results/actuator_motor_time_constant_summary.csv` |
| System-level closed loop | `system_attitude_actuator_closedloop.m` | `results/system_closedloop_summary.csv` |
