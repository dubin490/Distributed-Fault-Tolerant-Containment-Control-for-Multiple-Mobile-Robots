# Distributed Fault-Tolerant Containment Control for Multiple Mobile Robots

MATLAB/Simulink code for distributed containment control of nonholonomic wheeled mobile robots under simultaneous actuator and sensor faults, including the controller comparison and supplementary sampling-period analysis.
中文操作说明：[README_zh.md](README_zh.md).

## Requirements

- MATLAB and Simulink. The source experiments and package checks use **R2026a**; earlier releases have not been verified.
- The models use MATLAB Level-1 S-functions; no MEX compilation is required.
- MP4 export uses MATLAB `VideoWriter` with the `MPEG-4` profile, available on supported Windows/macOS systems. The source video export was checked on Windows.

## Experiments

| Experiment name | Folder | Sensing interval (s) |
|---|---|---:|
| `proposed` | `proposed/` | 0.012 |
| `qian_nominal` | `qian_nominal/` | 0.012 |
| `qian_ftc` | `qian_ftc/` | 0.012 |
| `sampling_0p001` | `sampling_comparison/Ts_0p001/` | 0.001 |
| `sampling_0p006` | `sampling_comparison/Ts_0p006/` | 0.006 |
| `sampling_0p016` | `sampling_comparison/Ts_0p016/` | 0.016 |

Each experiment retains its own `model.slx`, `controller_F1.m`–`controller_F4.m`,
`estimator_F1.m`–`estimator_F4.m`, `system_F1.m`–`system_F4.m`, and `leader.m`.
The `estimator_F*.m` files implement the distributed planner. The proposed
controller's parameter-update equations are inside `controller_F*.m`.
All experiments retain the sensor faults, actuator faults and slope disturbance used in the manuscript.
The three sampling experiments change only the sensing interval relative to the proposed method.

## Run one experiment

1. Download the repository and set MATLAB **Current Folder** to this README's folder.
2. Select an experiment; this opens the correct model without running it:

   ```matlab
   experiment = open_experiment("proposed");
   ```

3. Start the 0–50 s simulation explicitly and retain its output:

   ```matlab
   out = sim('model', 'ReturnWorkspaceOutputs', 'on');
   save_public_result(out, experiment.name);
   ```

4. Select `qian_nominal` or `qian_ftc` with `open_experiment` and repeat step 3.
   Save each run before changing experiments. There is no automatic batch simulation.

The saved solver settings are ode45, maximum step 0.001 s, relative tolerance
1e-5 and automatic absolute tolerance. The sensing period is separate from the
solver step. Parameters and initial conditions are specified in each experiment's `.m` files.

**Do not use `addpath(genpath(...))`.** The experiments contain identically named
functions and models. `open_experiment` selects one folder and checks the core
function paths. Save or close any other edited `model.slx` before switching.
Scope windows can be closed while retaining their data logging.

`save_public_result` writes `data/<experiment>/recorded_data.mat`, validates the
full 0–50 s logs, and saves the source snapshot beside the data. It refuses to
overwrite an existing result; move the old result folder before saving a new run.

## Figures and trajectory videos

After saving the three controller-comparison runs:

```matlab
% If starting a fresh MATLAB session, run this from the repository root:
addpath('plotting');
result = run_paper_figures;
run_trajectory_videos
```

Plots are exported as PDF into `plotting/output/`. Videos are exported into
`plotting/output/trajectory_videos/`. Each video shows historical trajectories,
right/left wheel commands and the global containment-target error, synchronized
over 0–50 s. These functions read saved data and do not run a simulation.
Edit `plotting/figure_config.m` to select other saved data files or visual settings.

## Sampling-period table

Run and save `sampling_0p001`, `sampling_0p006` and `sampling_0p016` using the same
commands above. Then call:

```matlab
summary = summarize_sampling;
```

This produces the supplementary table metrics over **0–5 s**: the maximum
containment-target RMSE across the four followers, the maximum wheel-command RMS,
and the maximum absolute wheel command. Results are saved under
`plotting/output/sampling_comparison/`. No additional sampling figure is required.

## Data, implementation and references

- Raw simulation logs and videos are not bundled in this code-only copy. Generate
  the logs using the instructions above. Existing paper metrics are included in
  `data/reference_metrics/` for comparison.
- [Implementation notes and references](docs/IMPLEMENTATION.md).
- [Source provenance and SHA-256 hashes](docs/source_manifest.json). Source paths
  are relative provenance labels, not runtime dependencies.
- [Packaging verification](docs/VERIFICATION.md).

No repository license has been selected yet. A license should be selected by the
authors before public release; no third-party paper PDFs or software toolboxes are included.
