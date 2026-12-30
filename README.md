# PSO tuning of a two-wheel balancing robot

[Türkçe](README.tr.md) · [MIT License](LICENSE) · [Scope](LICENSING.md) · [Saved results](MATLAB/Results/PSO_V22/all_runs.csv)

This offline MATLAB and Simulink project tunes a STEP-frequency PID controller for a two-wheel robot. The model uses the robot's CAD geometry and mass estimates. The three searches evaluated 7,936 candidates, including repeated points. **All three candidates completed the four short simulations. None completed the 20 s or push test.** The optimized gains have no physical test results.

![Saved MATLAB panel showing the +1 degree comparison](docs/panel.png)

## Run the saved comparison

The recorded runs used **MATLAB R2026b** on Windows. The [SLX model](MATLAB/Self_Balancing_Robot_V2.slx) was saved in **Simulink R2026b**. Use the same release for reproducibility. Other releases are unverified. Base MATLAB provides the custom PSO, numerical solver and UI. No Global Optimization, Optimization, Control System or Parallel Computing Toolbox is required. Simulink is needed for the model and cross-check only. The folder button uses Windows `winopen`. Panel labels are in Turkish.

1. Extract the complete package and select its `MATLAB` folder in MATLAB's Current Folder browser.
2. Enter `BASLA_PSO_V22` in the Command Window. This loads the saved MAT files and summary CSV without starting a new search.
3. Select a search, a scenario and a view. The default is PSO 2, +1° and **Açı ve hız komutu** (angle and ramped command). Orange shows the baseline PID, blue the optimized candidate. The dotted vertical line marks the first limit.
4. Select **MATLAB’a aktar** to refresh `PSO22` after changing the selection. The other views show integral and net STEP, an artificial reversal, and convergence. The last two depend on the search alone.

```matlab
disp(PSO22.G)                 % Gains and stored comparison
disp(PSO22.S)                 % Six scenarios, two profiles
T = run_simulation(PSO22.config);  % Fresh MATLAB simulation in memory
open_system('Self_Balancing_Robot_V2.slx')
```

Use **Seçili PSO senaryosunu Simulink’te çalıştır** to run the selected case with Simulink. It places the table in `PSO22_sim` and reports the maximum absolute difference from the saved MATLAB table. The wrapper passes the selected configuration as `BC` through [SimulationInput](https://www.mathworks.com/help/simulink/slref/simulink.simulationinput.html). The model's standalone Run button uses its stored configuration, which can differ from the panel selection.

## Mechanical model and parameters

The planar model assumes a rigid chassis, symmetric wheels, level ground and rolling without slip. Positive pitch is forward. The state is `[x, v, θ, ω]` in SI units. With forward and vertical centre-of-mass offsets `d, h`, define `X = d cos θ + h sin θ` and `Z = h cos θ − d sin θ`. The [mechanics](MATLAB/derive_robot_model.m) solve coupled translational and pitch accelerations. The total shaft torque τ drives the wheels and reacts on the body.

```text
M11 = mt + (Jw + G² Jr)/r²
M12 = M21 = m Z + Jr G(1−G)/r
M22 = Jb + m(d²+h²) − Jr + Jr(1−G)²
R = bv v + F0 tanh(v/vs)       B = ba(v/r − ω)
M [ẍ, θ̈]ᵀ = [m X ω² − R − B/r, m g X + B]ᵀ
            + G [1/r, −1]ᵀ τ + [F, 0.35 F cos θ]ᵀ
```

| Parameter | Model value | Basis |
|---|---:|---|
| Body m / total mt | 18.84839 / 21.61839 kg | Corrected CAD, including fixed battery tray |
| Wheel mass / radius r | 1.385 kg each / 0.100 m | Weighing and geometry |
| Height h / forward d | 0.135101 m / approximately 0 | CAD, relative to axle |
| Body pitch inertia Jb | 0.869185 kg m² | CAD estimate about the centre of mass, rotors locked |
| Both wheels Jw / both rotors Jr | 0.01271355 / 0.0009 kg m² | Geometry and pilot estimates |
| Drive ratio G / pulses per revolution N | 1 / 1600 | Direct-drive assumption and reported setting |
| Rolling bv, F0, vs / bearing ba | 1.5 N s/m, 0.18 N, 0.04 m/s / 0.012 N m s/rad | Pilot estimates |
| Motor torque scale / knee speed / lag | 3.2 N m per motor / 12 rad/s / 2 ms | Pilot estimates |

The [parameter ledger](MATLAB/robot_parameters.csv) records provenance and uncertainty. [robot_parameters.m](MATLAB/robot_parameters.m) uses `value_SI` first and falls back to `pilot_SI`. The approximate total weighing was 21.25 kg. The model uses the corrected CAD mass. Motor torque, friction, sensor position and delay remain uncertain.

![Signal flow reconstructed from the SLX root system](docs/block-diagram.png)

[v2_stage.m](MATLAB/v2_stage.m) advances mechanics with RK4 every 0.5 ms. The motor model quantizes the field angle, applies a first-order lag and limits torque using a speed-dependent envelope. A phase difference reaching π/2 raises a risk flag. [robot_v2_sfun.m](MATLAB/robot_v2_sfun.m) exposes the same stages to Simulink. The diagram is reconstructed from the SLX connections. Data Logging receives signals through Goto/From blocks.

## PID and parameter changes

At 200 Hz, a complementary filter combines accelerometer tilt and gyro rate. The controller uses estimated pitch minus reference in degrees. [speed_pid22.m](MATLAB/speed_pid22.m) computes `P = Kp e`, `D = Kd ωfiltered` and accumulates `Ki e Δt` into I. The integral is capped and updates that worsen saturation or ramp limiting are rejected. Near neutral, the controller clears I and requests zero. The sum is limited to ±1200 Hz and the ramp to 3000 Hz/s, or 15 Hz per nominal tick. The model checks 6° and 320 net STEP limits.

Change gains in memory using the order `[Kp, Ki, Kd, Icap, Dms]` in Hz/°, Hz/(° s), Hz s/°, Hz and ms. The following example changes Kp only. MATLAB uses decimal points.

```matlab
addpath('PSO_V22')
c = pso22_case('arti1',[10 777 2 223 97]);
c.p.bRoll = 1.8;          % Optional sensitivity study in N s/m
T = run_simulation(c);
plot(T.t,rad2deg(T.theta-T.reference))
```

For persistent changes edit a separate copy of the ledger. Keep related masses, centre of mass and inertias consistent. The PSO cost assumes the original limits and nominal conditions. Saved tables describe the original configuration.

## Search and objective

[pso22_run.m](MATLAB/PSO_V22/pso22_run.m) moves normalized particles in [0,1] using personal and global best positions. Inertia decreases from 0.85 to 0.40, with cognitive and social weights 1.55 and 1.65. Velocity is capped at ±0.22. The five bounds are `[20,360]` for Kp in run 1 (lower bound 5 thereafter), `[0,1000]`, `[0,25]`, `[0,300]` and `[0,100]`. Rounding increments are 1, 1, 0.1, 1 and 1.

[pso22_cost.m](MATLAB/PSO_V22/pso22_cost.m) evaluates +0.2°, +0.5° and +1° with a vectorized nominal model. Each case scores the actual simulated angle in degrees and command behaviour.

```text
R = 4 RMS + 1.5 overshoot + lastOutside/T + mean(|f|)/300
    + mean(|Δf|)/15 + 2 saturationFraction + 4 opposingFraction
    + 0.5 H + 25 phaseRisk + 100 earlyStop + 50 (T−endTime)/T
H = min(1, peakAbsoluteNetSTEP/320)
J = mean(R) + 0.5 max(R) + λ min(delaySeconds,1)
```

The last band violation uses ±0.25°. Saturation includes speed or ramp limiting. Opposition counts commands against P+D when its magnitude reaches 50 Hz. Runs 2 and 3 add `6 H²` to R. The reversal weights λ are 0, 8 and 60. Compare J only within a run. The [artificial reversal](MATLAB/PSO_V22/pso22_turn.m) measures time from angle zero crossing to sustained negative command.

![Recorded PSO 2 convergence](docs/convergence.png)

### Recompute in a disposable copy

These commands **overwrite results**. Copy the entire package outside the repository first and switch to that copy's `MATLAB` folder. The search writes history and MAT files. The check writes traces and summaries. The report refreshes all three runs. Use `false` instead of `true` for MATLAB-only checks, which leave the Simulink difference as NaN.

```matlab
addpath('PSO_V22')
for stage = 1:3
    pso22_run(2216 + stage, stage - 1);
    pso22_check(true, stage);
end
pso22_report();
```

## Recorded results and limitations

| Run | Seed | Particles × iterations | Search horizon | Kp / Ki / Kd / Icap / Dms | +1° long first limit | Push first limit |
|---|---:|---:|---:|---|---:|---:|
| 1 | 2217 | 64 × 28 | 5 s | 20 / 734 / 0.2 / 276 / 96 | 8.960 s | 1.230 s |
| 2 | 2218 | 80 × 32 | 12 s | 6 / 777 / 2 / 223 / 97 | 16.265 s | 1.095 s |
| 3 | 2219 | 112 × 32 | 20 s | 5 / 765 / 2.2 / 170 / 94 | 12.800 s | 1.025 s |

[Verification](MATLAB/PSO_V22/pso22_check.m) uses the full solver for four 5 s starts (+0.2°, +0.5°, ±1°), a 20 s +1° run and an 8 N push from 0.40 to 0.52 s at 0.35 m above the axle. The long runs reached the STEP limit and the pushes reached the angle limit. The vectorized search and full solver can diverge. Run 3 reached 20 s during search but hit the STEP limit at 12.8 s in verification.

For +1°, the baseline `[200 80 20 60 0]` reached 6° at 0.725 s. Over this **shared interval**, RMS fell from 2.577° to 0.813° with PSO 2. Its own 5 s RMS was 0.658° and it did not settle within ±0.25°. The recorded MATLAB–Simulink maximum absolute difference was zero for the short +1° case across both profiles in all three runs. This checks solver agreement only.

![Integral and net STEP from the long run](docs/long-run.png)

The PSO 2 long trace ends at 16.985 s after the first limit at 16.265 s. Use `active_s` for the first limit and `end_s` for the last sample. STEP and Hz are commands. The model does not measure wheel travel, motor speed or slip. The physical robot's baseline observations cannot establish the performance of the PSO gains.

## Source layout

- [Results](MATLAB/Results/PSO_V22/) holds run 1 in `ilk_arama`, run 2 in `ikinci_arama` and run 3 at the root. Each `comparison.mat` contains all 12 traces. CSV summaries and selected run 2 traces are included for inspection.
- [MATLAB](MATLAB/) contains one copy of the shared model, controller and SLX. The ESP32 V2.2 `Firmware.cpp` function `balanceStep` implements the corresponding PID in C++ with physical pulse counters. No firmware is needed.
- [PSO_V22](MATLAB/PSO_V22/) contains the custom search, verification and panel. The separate field-data demo, raw telemetry, V2.3 DRIVE, caches and course documents are outside this release.


## License

The original code, Simulink model and documentation are available under the [MIT License](LICENSE). See [license scope](LICENSING.md) for data and figures.
