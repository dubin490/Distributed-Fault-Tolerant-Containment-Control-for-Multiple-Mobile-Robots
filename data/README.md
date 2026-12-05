# Recorded data

This code-only package does not bundle large raw simulation logs. Generate them
with the root README commands. The three main plotting inputs are:

```
data/proposed/recorded_data.mat
data/qian_nominal/recorded_data.mat
data/qian_ftc/recorded_data.mat
```

The supplementary table uses `sampling_0p001`, `sampling_0p006` and
`sampling_0p016` in the same layout. Each MAT file contains `source` (the
explicit simulation logs) and `configuration` (the experiment identifier,
sensing period and controller state count).

`reference_metrics/` contains small CSV files from the original recorded
experiments. `controller_comparison.csv` includes both 0–50 s and 40–50 s
rows; use the 0–50 s rows for the manuscript's full-run tracking comparison.
`sampling_comparison.csv` uses 0–5 s, with D/A/B corresponding respectively
to 0.001/0.006/0.016 s. The plotting scripts calculate metrics from raw data;
they do not use these reference CSV files as simulation outputs.
