# Packaging verification — 2026-10-21

This records preparation checks, not a new closed-loop experiment.

- The three main experiments' current core files were compared against the
  source snapshots accompanying the formal 50 s results: they matched.
- All **98 copied model/support files** match their originals byte-for-byte.
  SHA-256 values and relative source locations are in `source_manifest.json`.
- All six models were loaded in MATLAB/Simulink **R2026a** without running or
  updating the diagrams. Their 13 S-functions resolve to the selected experiment
  folder. Each model has four sensing holds that call `paper3_sampling_period()`.
- The 50 s stop time, ode45 solver, 0.001 s maximum step, 1e-5 relative tolerance,
  automatic absolute tolerance and state/time logging were checked.
- The new `open_experiment("qian_ftc")` entry point was exercised successfully;
  the model remained stopped and all four controller-command logging channels
  were enabled. The MATLAB folder/path were restored after this check.
- MATLAB Code Analyzer checked **110 `.m` files**. The four new helper functions
  have no reported messages. The copied research code retains its existing style
  warnings; it was not refactored during packaging.
- Text files and model XML were scanned for machine-specific absolute paths.
  S-function dependencies are included locally; no external model reference or
  data dictionary was found.
- The copied plotting functions are unchanged except for the data paths in
  `figure_config.m`. The supplementary summary helper uses the same time-window
  interpolation and integrated metrics as the formal sampling table.
- Large MAT files, generated videos, caches and historical backups are excluded.

The static product scanner returned several possible products for the legacy
S-function entry point; that output is not a minimal required-license list.
The supplied models use standard Simulink blocks and MATLAB S-functions.

**No simulation was started and no source model was saved during packaging.**
The new result-saving workflow has been checked structurally; a fresh simulation
using this public directory has not been run. Original recorded results are
represented by the small reference CSV files, not by newly generated data.
