# Aerosonde Longitudinal SISO Control Project

This package contains the active four-state longitudinal Aerosonde SISO model, its H-infinity and MPC controllers, synchronized Simulink models, and five comparison cases. 


## MATLAB Environment

| Product | Version | Release |
|---|---:|---|
| MATLAB | 9.14.0.2206163 | R2023a |
| Simulink | 10.7 | R2023a |
| Control System Toolbox | 10.13 | R2023a |
| Robust Control Toolbox | 6.11.3 | R2023a |
| Model Predictive Control Toolbox | 8.1 | R2023a |
| Optimization Toolbox | 9.5 | R2023a |

## Active Project Files

```text
params/
  aerosonde_params.m
models/
  aerosonde_lon_nonlinear.m
  aerosonde_siso_hinf.slx
  aerosonde_siso_mpc.slx
controllers/
  design_hinf_siso.m
  design_mpc_siso.m
  hinf_siso.mat
  mpc_siso.mat
scripts/
  linearize_lon_siso.m
  build_simulink_siso.m
  run_five_cases.m
results/
  aerosonde_trim.mat
  aerosonde_lon_siso.mat
  lon_siso_validation.png
  hinf_tuning_comparison.png
  mpc_tuning_comparison.png
  simulink_siso_hinf.png
  simulink_siso_mpc.png
  case1_nominal.png
  case1_va_alpha.png
  case2_disturbance.png
  case3_uncertainty.png
  case4_actuator.png
  case5_noise.png
  summary_metrics.csv
```

### File responsibilities

- `params/aerosonde_params.m` — Defines the Aerosonde aerodynamic and physical parameter structure.
- `models/aerosonde_lon_nonlinear.m` — Four-state nonlinear longitudinal plant used for trimming, linearization, and simulation.
- `models/aerosonde_siso_hinf.slx` — Nonlinear closed-loop plant with the discrete H-infinity controller.
- `models/aerosonde_siso_mpc.slx` — The corresponding nonlinear closed-loop plant with the constrained MPC controller and QP status output.
- `controllers/design_hinf_siso.m` — Runs two H-infinity tuning attempts, selects the final controller, and saves `hinf_siso.mat`.
- `controllers/design_mpc_siso.m` — Runs two MPC settings, selects the final controller, and saves `mpc_siso.mat`.
- `controllers/hinf_siso.mat` — Final H-infinity controller and tuning results.
- `controllers/mpc_siso.mat` — Final MPC controller, discrete plant, sample time, and tuning results.
- `scripts/linearize_lon_siso.m` — Loads the trim, checks the nonlinear trim residual, computes the linear model, and generates its validation plot and MAT file.
- `scripts/build_simulink_siso.m` — Builds both Simulink models and exports their diagrams.
- `scripts/run_five_cases.m` — Runs the five matched H-infinity/MPC cases, checks safety and simulation data, and exports plots and metrics.
- `results/aerosonde_trim.mat` — Required trim input for the SISO workflow; preserve this file.
- `results/aerosonde_lon_siso.mat` — Linearized plant, trim data, Jacobians, and linear/nonlinear validation data.
- `results/lon_siso_validation.png` — Nonlinear and linear plant comparison for the elevator-step validation.
- `results/hinf_tuning_comparison.png` — H-infinity tuning responses and weighting-function comparisons.
- `results/mpc_tuning_comparison.png` — MPC tuning responses, actuator behavior, and solve-time comparison.
- `results/simulink_siso_hinf.png`, `results/simulink_siso_mpc.png` — Simulink block-diagram exports.
- `results/case1_nominal.png` through `results/case5_noise.png` — Four-panel comparison plots for each required case.
- `results/case1_va_alpha.png` — Case 1 airspeed and angle-of-attack safety plots.
- `results/summary_metrics.csv` — Ten controller/case metric rows used in the report table below.

Simulink-generated cache files such as `slprj/` and `*.slxc` are build artifacts and are not required deliverables. 

## Reproducing the Deliverables

Start MATLAB in the project root. The following two inputs must already be present: `params/aerosonde_params.m` and `results/aerosonde_trim.mat`. Run the scripts in this exact order; each stage writes the MAT files consumed by the next stage.

```matlab
run(fullfile('scripts','linearize_lon_siso.m'))
run(fullfile('controllers','design_hinf_siso.m'))
run(fullfile('controllers','design_mpc_siso.m'))
run(fullfile('scripts','build_simulink_siso.m'))
run(fullfile('scripts','run_five_cases.m'))
```

1. `linearize_lon_siso.m` writes `results/aerosonde_lon_siso.mat` and `results/lon_siso_validation.png`.
2. `design_hinf_siso.m` writes `controllers/hinf_siso.mat` and `results/hinf_tuning_comparison.png`.
3. `design_mpc_siso.m` writes `controllers/mpc_siso.mat` and `results/mpc_tuning_comparison.png`.
4. `build_simulink_siso.m` creates both `.slx` models and their diagram PNGs.
5. `run_five_cases.m` simulates both controllers for all five cases, then writes the six case plots and `results/summary_metrics.csv`.

## Five-Case Performance Summary

This table reproduces the complete contents of `results/summary_metrics.csv`. `SafetyPass` is `1` for pass and `0` for fail. `Overshoot_pct` is `NaN` for the disturbance-rejection case because it has no reference step. Case 2 settling time is measured after the gust ends; the other cases use the first reference step.

| Case | Controller | RMSE_deg | SettlingTime_2pct_s | Overshoot_pct | Peak_u_cmd_deg | Peak_u_act_deg | Peak_rate_deg_s | ControlEffort_du2_rad2s | Cmd_Mag_Violations | Cmd_Rate_Violations | Actuator_Rate_Violations | Actuator_Saturation_pct | QP_Infeasibility_Count | Min_Va_m_s | MaxAbsAlpha_deg | SafetyPass | WindupGap_deg |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Case 1 - Nominal Tracking | H-infinity | 0.963123253660278 | 1.74 | 0 | 8.22469226436918 | 8.22469226436918 | 23.263681848739 | 0.00165970065527075 | 0 | 0 | 0 | 0 | 0 | 23.6349474274425 | 6.63789581582148 | 1 | 0 |
| Case 1 - Nominal Tracking | MPC | 0.695371812094043 | 0.79 | 1.40513843509809 | 14.6035595818121 | 14.6035595818121 | 60.0000000000013 | 0.00620525082404509 | 0 | 5 | 0 | 0 | 0 | 23.626737351552 | 7.94057733893273 | 1 | 5.96354002774409e-15 |
| Case 2 - Disturbance Rejection | H-infinity | 1.46744621757519 | 7.575 | NaN | 8.1751550298382 | 8.1751550298382 | 5.57023321500545 | 0.00168425890043775 | 0 | 0 | 0 | 0 | 0 | 24.4649444400559 | 11.4363816056915 | 1 | 0 |
| Case 2 - Disturbance Rejection | MPC | 1.03709111671685 | 1.945 | NaN | 8.79234776188114 | 8.79234776188114 | 10.8873187510095 | 0.00167338739699509 | 0 | 0 | 0 | 0 | 0 | 24.6470665970822 | 11.4363816056915 | 1 | 0 |
| Case 3 - Model Uncertainty | H-infinity | 1.02599470622411 | 4.795 | 6.41327512363601 | 8.20649334080411 | 8.20649334080411 | 23.342963230872 | 0.00130317255175296 | 0 | 0 | 0 | 0 | 0 | 23.8299890395429 | 8.23698435387234 | 1 | 0 |
| Case 3 - Model Uncertainty | MPC | 0.755551950496249 | 3.275 | 14.7098742499725 | 14.5664299413732 | 14.5664299413732 | 60.0000000000013 | 0.00546187674765743 | 0 | 5 | 0 | 0 | 0 | 23.807839924999 | 9.04128486780995 | 1 | 6.75867869810997e-15 |
| Case 4 - Actuator Constraints | H-infinity | 3.36242654819189 | NaN | 0 | 10.7944911158383 | 10.7944911158383 | 60.0000000000002 | 0.00936313587609179 | 0 | 1 | 0 | 0 | 0 | 22.0350976123859 | 9.16783284823331 | 1 | 1.52813440818355 |
| Case 4 - Actuator Constraints | MPC | 2.94967440863385 | NaN | 1.22719604120224 | 18.2479265619764 | 18.2479265619764 | 60.0000000000013 | 0.027149473426436 | 0 | 13 | 0 | 0 | 0 | 21.9690726258183 | 11.7398590214269 | 1 | 1.38354128643663e-13 |
| Case 5 - Sensor Noise | H-infinity | 0.962987386111673 | 8.295 | 0.924669102291309 | 8.21876785488511 | 8.21876785488511 | 23.6452471999288 | 0.00169761082358967 | 0 | 0 | 0 | 0 | 0 | 23.6364210865978 | 6.60235849970639 | 1 | 0 |
| Case 5 - Sensor Noise | MPC | 0.698402836026456 | NaN | 3.56983478217297 | 14.2699142153473 | 14.2699142153473 | 60.0000000000013 | 0.00643383027567316 | 0 | 6 | 0 | 0 | 0 | 23.6279615264569 | 7.93707606699184 | 1 | 5.2479152244148e-14 |
