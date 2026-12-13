# Limits of the conclusions

- All results come from the saved Simscape model in MATLAB R2025b. Hardware tests, plant identification and simulation versus experiment remain outstanding.
- Eight pairs repeated exactly under deterministic conditions. They do not measure variability from real disturbances or stochastic sensor noise.
- The 60 rad/s^2 projected braking estimate is empirical. Safety limits monitor encoder states and cannot prevent coasting beyond 90 degrees after shutdown.
- The mass test scales density at constant geometry. Inertia-only changes represent a different mass distribution. One factor changed per case. The 40 sensitivity runs included the pulse even when capture failed. No stabilized baseline was available to rank controllers in the four shared startup failures.
- Pulse outcomes apply to the tested direction, time, duration and magnitudes. No maximum recoverable disturbance was established.
- Correction rise and overshoot depend on a 2.16-degree initial error, quantization and sample timing. Settling uses finite observation windows.
- Voltage measures effort. Electrical energy consumption would require current or power.
- The exported workbook was independently checked against the tables. It was not tested in desktop Excel. The consolidated MATLAB replay wrapper was assembled from the tested stages and has not been rerun as a separate second campaign.
