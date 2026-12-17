# Fuzzy Logic vs. PID Control of a Physical Ball-and-Beam System

Design, hardware fabrication, and systematic experimental benchmarking of a standalone **7×7 Zero-Order Takagi–Sugeno Fuzzy Logic Controller (FLC)** against a classical **PID/PD** baseline on a custom 3D-printed ball-and-beam apparatus powered by an **Arduino Uno** at **100 Hz** (UTS — 49275 Neural Networks and Fuzzy Logic).

![Physical Ball-and-Beam Hardware Apparatus](media/hardware_rig.jpg)

## Live Hardware Trial Comparison
Both controllers were evaluated under identical physical constraints using an autonomous firmware state machine (`RESETTING → IDLE → RUNNING`) driving a standard table tennis ball from the proximal end to a fixed **20.0 cm** midpoint setpoint.

| Classical PID / PD Benchmark | 7×7 Takagi–Sugeno Fuzzy Logic Controller |
| :---: | :---: |
| ![PID Hardware Trial](media/pid_trial_demo.gif) | ![Fuzzy Logic Hardware Trial](media/fuzzy_trial_demo.gif) |

## Hardware & Signal Conditioning Architecture
- **Mechanical Plant:** 30 cm 3D-printed rigid beam (FDM, Bambu Lab A1) pivoting on a central axis with a standard table tennis ball rolling along the track.
- **Sensing & Acoustic Shielding:** **HC-SR04** ultrasonic sensor paired with a transparent cellophane wave-guiding tunnel to suppress multipath reflections on the low-cross-section ball.
- **State Estimation (`100 Hz` / `10 ms` loop):** 2nd-order **Tracking Differentiator** (`TD_R = 6.0`) followed by an exponential moving-average velocity smoother (`β = 0.11`), velocity saturation (`±12 cm/s`), and acceleration clamping (`15 cm/s²`).
- **Actuation & Linkage Compensation:** Rotary servo (`±30°` travel, slew-rate limited) compensated in software for nonlinear push-rod kinematics (`L = 9.0 cm`, `R = 3.0 cm`) via $\theta_{\text{servo}} = \arcsin\big((L/R)\sin(\theta_{\text{beam}})\big)$.

## Controller Designs
- **PID / PD Baseline:** Tuned iteratively on hardware using serial telemetry (`Kp = 0.278`, `Ki = 0.0`, `Kd = 0.45`). Any non-zero integral gain (`Ki > 0`) caused severe stiction-induced integrator windup and instability against the lightweight ball's static friction boundary, so integral action was removed.
- **7×7 Zero-Order Takagi–Sugeno FLC:** Maps position error (`[-10, 10] cm`) and ball velocity (`[-5, 5] cm/s`) across 7 linguistic sets (`NB, NM, NS, ZE, PS, PM, PB`) with saturating trapezoidal shoulders and a narrow zero-velocity band (`±0.5 cm/s`) to attenuate residual ultrasonic jitter. Uses product t-norm aggregation across all 49 crisp singleton rules (`-12°` to `+12°`) with weighted-average defuzzification and `0.9` global output scaling.

![Fuzzy Membership Functions and 7x7 Rule Base](media/fuzzy_membership_and_rules.png)

## Experimental Results (63 Valid PID Trials vs. 101 Valid FLC Trials)
Trials failing to satisfy the settling criterion (`|velocity| ≤ 1.5 cm/s` continuously for `3.0 s`) within `60 s` were automatically rejected by the firmware harness.

| Metric | PID / PD Baseline (63 trials) | 7×7 Takagi–Sugeno FLC (101 trials) | Advantage |
| :--- | :---: | :---: | :--- |
| **Mean Rise Time (10–90%)** | **1.680 s** | 2.515 s | PID (~33% faster) |
| **Mean Settling Time** | **3.076 s** | 4.669 s | PID (~34% faster) |
| **Mean Overshoot** | 5.47% | **2.29%** | FLC (~58% lower) |
| **Mean Final Error** | +0.490 cm | **-0.241 cm** | FLC (smaller bias) |
| **Mean Absolute Settled Error** | 0.493 cm | **0.420 cm** | FLC (~15% tighter) |

![PID vs FLC Multi-Trial Error Response](media/pid_vs_flc_response.png)

### Key Takeaways
- **Speed vs. Smoothness Trade-Off:** The linear PD baseline drove faster initial convergence, but derivative amplification of residual ultrasonic noise and fixed gains across nonlinear linkage/gravity regimes doubled its overshoot.
- **Robustness to Hardware Nonlinearities:** Acting as a discrete gain scheduler across the error–velocity state space, the standalone 7×7 FLC cut overshoot by **58%**, reduced absolute steady-state error by **15%**, and bypassed stiction-induced integrator windup without needing an inner dampening loop.

## Repository Contents
- `src/`
  - `ball_and_beam_controller.ino` — Arduino Uno 100 Hz closed-loop firmware (7×7 Takagi–Sugeno FLC, PID/PD benchmark, tracking differentiator, arcsine servo compensation, and automated trial evaluator)
  - `plot_controller_performance.m` — MATLAB script for smoothing and plotting logged trial error trajectories
  - `sample_fuzzy_trial.csv` — Sample logged serial trial (`Time, Error`) for testing the plotting script
- `media/` — Hardware rig photo, PID and FLC hardware trial GIFs, membership/rule visualisations, and multi-trial response plots
- `docs/` — Full IEEE-format technical report (`Ball_and_Beam_Fuzzy_PID_Report.pdf`)

## Tech Stack
- **Embedded & Control:** Arduino Uno (C++), Fuzzy Logic (Zero-Order Takagi–Sugeno), PID/PD Control, Tracking Differentiator
- **Hardware & Analysis:** HC-SR04 Ultrasonic Sensor, Rotary Servo, FDM 3D Printing (Bambu Lab A1), MATLAB
