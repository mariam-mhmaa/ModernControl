# Section 4.7 simulation findings

MATLAB R2025b completed 64 benchmark runs and one final verification. The 16 repeated nominal and standard trials all passed. Five of eight strong pulses recovered and 24 of 40 uncertainty trials passed. The 19 safety stops comprise 15 arm trips and four timeouts. The final zero-pulse SAC check also passed.

| Controller | Nominal settling (s) | Residual RMS (deg) | 0.001 N m peak (deg) | Recovery (s) | RMS voltage (V) | Strong recoveries |
|---|---:|---:|---:|---:|---:|---:|
| PID | 1.155 | 0.2344 | 5.40 | 1.700 | 1.0862 | 2/2 |
| Pole placement | 0.270 | 0.1760 | 4.23 | 0.335 | 0.8233 | 1/2 |
| LQR | 0.440 | 0.2181 | 3.33 | 0.410 | 1.5648 | 2/2 |
| SAC | 0.275 | 0.1925 | 4.32 | 0.355 | 0.8319 | 0/2 |

Settling uses a continuous one-degree band after the nominal handover at 2.740 s, with the observation ending at simulation time 10 s. Residual RMS uses 25 to 30 s. Pulse response and applied voltage use 10 to 20 s. Recovery starts at 10.1 s.

Pole placement achieved the fastest standard recovery at the lowest standard RMS voltage. LQR minimized peak error and ISE and led strong-pulse recovery. PID retained the smallest standard arm excursion and recovered both strong pulses. SAC nearly matched pole placement under small disturbances, then hit the arm limit after switching to swing-up in both strong tests.

All four passed six of ten sensitivity cases. The four unsuccessful cases never reached stabilization. This points to a shared swing-up limitation. No hardware comparison is available.
