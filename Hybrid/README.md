# Furuta swing-up and hybrid Stateflow control

The hybrid model starts with the pendulum hanging down. An energy-based controller swings it up, then a Stateflow supervisor hands off to the selected upright controller once the arm and pendulum are within the capture region. The supervisor disables the voltage command on a fault and returns to swing-up if balance is lost within the simulation limits.

## Run the analytical simulation

Open MATLAB in the repository root. MATLAB, Simulink and Stateflow are required. The included `Furuta_Hybrid_Analytical.slx` was built and tested on R2024b. Open its **Supervisor** block to inspect the Stateflow chart.

To regenerate the model and run the suite in a temporary directory, close any open model named `Furuta_Hybrid_Analytical` and run:

```matlab
repoRoot = pwd;
addpath(fullfile(repoRoot, 'Hybrid'));
runDir = tempname;
mkdir(runDir);
modelFile = build_furuta_hybrid(runDir, 'analytical');
results = run_hybrid_tests(modelFile);
```

The suite saves a CSV summary, MAT logs and plots next to the generated model. The [MATLAB results](validation/analytical_summary.csv) show six passes. PID, pole placement, LQR and SAC captured at 4.575 s from hanging rest. Operator stop and emergency stop during swing-up both disabled the simulated motor command. The separate [Python check](independent_check.py) requires NumPy and writes its CSVs next to the script. Its [results](validation/independent_summary.csv) also show six passes.

Controller selection is `1` for PID, `2` for pole placement, `3` for LQR and `4` for SAC. The logged states are `0` idle, `1` swing-up, `2` stabilization and `3` safe stop. The simulation uses a 5 ms sample time and ±12 V command limit.

## Simscape variant

The builder can use the repository's unified Simscape plant with the original encoder, rate filter and PWM blocks. The source model requires Simulink R2025b or newer, with Simscape and Simscape Multibody. The hybrid Simscape variant remains unverified.

```matlab
sourceModel = fullfile(repoRoot, 'FinalHardwareAndSimulation (2)', ...
    'Furuta_Final_Unified', 'Furuta_Simulation.slx');
simscapeModel = build_furuta_hybrid(runDir, 'simscape', sourceModel);
simscapeResults = run_hybrid_tests(simscapeModel);
```

This package is for offline simulation. The stop tests check commanded voltage only. The simulation holds `Start` high, so releasing `Stop` can initiate another swing-up. A hardware implementation needs an explicit re-arm sequence and verified hardware limits and cutoff.
