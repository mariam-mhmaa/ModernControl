# Furuta performance benchmarking

Open Reports/Benchmarking_Report.html in a browser. The plots are embedded. Keep the directory structure intact to follow the links to vector PDFs, editable figures, tables and the workbook in outputs/Furuta_20261213. The project requirements are on page 4 of Project Description F26.pdf, section 4.7.

## What was tested

- MATLAB R2025b Update 7 with Simulink, Simscape, Simscape Multibody and Stateflow. Use the installed project toolboxes. The model contains its SAC policy, mesh data, constants, gains and supervisor. PostLoadFcn extracts meshes, InitFcn sets FurutaSACSelected to 0, and CloseFcn removes the temporary mesh path. Logged mode 5 and selected command verify SAC selection independently of that flag.
- Source version 1.31 in Backup_20261213_1630. SHA-256 4015CD237844E1F4196DED4E67BF5BBE87FCA3858057386FC988FF9CB35D464D. No autosave or earlier diagnostic model supplied the benchmark.
- Saved project version 1.32 with SAC still selected and both disturbance Step amplitudes zero. SHA-256 9F43AF31E71E88879044319B4AA20722834B5D728BD39A3A3BE4B74A9EB63CFB. The only intended project changes were the two defaults. A fresh 30 s run without overrides matched A1_SAC exactly. The backup retains 0.001 N m and the original companion script.
- Simulation success and control performance are distinct. All 64 matrix runs reached 30 s, 45 met the test criterion and 19 latched SAFE_STOP. A separate successful 65th run verified the saved default. The case-count denominator excludes that check.

## Reproduce

Open a fresh MATLAB R2025b session. Keep the working project and Performance_Benchmarking as sibling folders. Avoid opening either same-named reference or backup first. Run these commands in MATLAB.

```matlab
cd('C:\Users\user\OneDrive\Desktop\ModernControl\Performance_Benchmarking')
target = Run_All_Benchmarks;
```

The driver creates a new timestamped Replay directory. It uses explicit simulation inputs for selector, pulse amplitude and duration. Compile-time plant properties and derivative histories are changed only on the in-memory model in that session. They are read back, recompiled and restored between changes. Fast Restart resets each simulation and is turned off between scenario groups. The model is closed without saving. A final comparison uses the unmodified zero default. The driver regenerates MAT, traces, transitions, CSV tables, plots, checks and the default validation. The original evidence, HTML and workbook are dated snapshots. The driver combines the tested stages. The entire 64-run matrix was executed once in stages, not repeated again to test the wrapper.

To inspect a single run or reuse the metric routine from the delivered directory, run

```matlab
load('Results/Strong_Disturbance/C40_LQR.mat','out','meta')
[T,checks] = extractTrace(out,meta);
[performance,capture,effort] = Calculate_Performance_Metrics(T,meta);
disp(performance)
```

To review the stored plots, use openfig('Figures/FIG/04_Disturbance.fig') or Generate_Comparison_Plots in this directory. To regenerate individual groups use Generate_Comparison_Plots([3 4]). To analyze future experimental traces, map calibrated channels to T, preserve timestamps and units, align command and state transitions, and explicitly mark unavailable channels. The simulation audit assumes a 5 ms chart grid. Adapt that audit and duration calculations if sampling changes. Do not label missing measurements as zero. Use the same pulse, reference, timing, angular wrapping and observation windows for a hardware comparison.

## Run IDs and evidence

- A1 and A2 are separate nominal runs. B1 and B2 use 0.001 N m. C35 and C40 use 0.0035 and 0.004 N m. All pulses cover [10,10.1) s. Selectors are PID 1, PP 2, LQR 3 and SAC 4. Modes are selector plus one in stabilization.
- Mass, Inertia, Friction, Pend and Arm indicate the varied parameter. Lo and Hi mean minus and plus 10 percent for material properties or 5 degrees for initial angles. The material cases change the Inertia block (SID 47), not the massless STL visual. Mass changes scale all principal moments with mass. Inertia-only changes scale the principal moments at fixed mass. No center of mass shift was applied. Damping changes affect the arm joint (27), since B1 friction on the pendulum is zero. Initial targets are on blocks 27 and 45 with quantized histories on 24 and 25. Original physical and controller settings are in Evidence/Parameter_Snapshots/reference.mat. meta in each MAT records the source, solver, sampled period, applied overrides and controller selection. The backup preserves exact block gains and initialization expressions.
- Results holds native SimulationOutput objects with all clocks and synchronized 5 ms CSV traces for the 56 non-repeat cases. The eight repeat runs have complete MAT data and transition CSVs. Evidence/Mode_Transitions includes every mode, active-state or guard-fault change. Evidence/Verification/checks.csv records per-run trace checks. The final check is DefaultSAC.mat. The independent Python check recomputes the numerical indices, wrap equivalence modulo 360, torque, recovery, cutoff and workbook reconciliation. Raw solver peaks can differ slightly from the aligned CSV grid.
- Trace units are s, rad, rad/s, J, N m, volts and signed PWM counts, except fields suffixed _deg. Theta channels use the encoder, q and w channels are physical joint outputs. uFinal and u_hybrid are identical normalized commands. vLQRraw is the internal pre-limiter LQR result, even when inactive. request_V is 12 times the gated command upstream of the common limiter. vPreSat follows normalized clipping. vLimited feeds PWM. pwmInput_V adds signed dead-zone compensation. saturated is common or compensated clamp excess, rail is actual full PWM, and swingCap records operation at the 8 V swing limit. armRisk and predicted_deg are offline reconstructions verified against lost. No feedback was added.
- A row with NaN or n.a. has an undefined or inapplicable result. For example, capture did not occur, the response could not settle or no fault occurred. Failed_Windows isolates the error indices for unsuccessful tests. Numeric flags use 1 for true and 0 for false. Pulse metrics for nominal runs in All_Runs refer to the undisturbed 10 to 20 s interval. For runs that failed before handover these window values describe the system trajectory only. PulseResult identifies whether rejection was testable. PrePulseRetries refers to losses before 10 s. Reentries counts later attempts.
- Tables and MATLAB figures are the primary reproducible outputs. Report generation uses Python with pandas, NumPy and Pillow. The supplied workbook consolidates the frozen tables. Its builder uses Node with @oai/artifact-tool after bookdata.py. A replay can regenerate the data in its new folder without these optional tools. The one-time guarded Set_Zero_Default function was used in the desktop session and is not part of replay.

