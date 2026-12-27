B06 v1.9 — experimental Adaptive PI transient optimization
=========================================================
This release preserves the working v1.8 headless scheduling infrastructure.
Node 2 motor-control, live-sensor acquisition, CAN wire layout and existing
safety/commissioning checks are unchanged. The estimator (20 s excitation
history, covariance and readiness checks) is unchanged. Only the online
pole-placement design and explicit design-profile routing are new.

1. Install the folder can_ui_v19_optimized on both home Pis. Stop all previous
   applications. Retain appropriate ADS1115 input protection and common ground.
   Motor mechanically secured; remain present; independent power cutoff ready.
   Do not apply friction by hand. No additional calibration is requested.

   Pi 3 (Node 2), with both sensors:
   cd ~/can_ui_v19_optimized
   python3 -u node2_interactive.py --live-ads --ads-scale 6 --experimental-adaptive

   Pi 4 (Node 1), no GUI/VNC:
   cd ~/can_ui_v19_optimized
   python3 automated_test.py --design-profile v19 --order adaptive-first
   (Plan only; no CAN or motor access.)
   python3 -u automated_test.py --execute --design-profile v19 --order adaptive-first --log-dir ~/auto_v19_logs

   Adaptive runs first, followed by Fixed. Reverse order relative to prior v1.8
   physical trial to reduce confounding with warm-up. Two identical 140 s
   profiles, 30 s stationary cooldown, 5 s initial and final stationary checks.
   Same limits: 50 ms request / 150 ms target-report lateness, abort on violations
   or faults. Abort with Ctrl+C; use independent power cutoff for abnormal
   operation, unconfirmed STOP or software unresponsiveness. No unattended test.
   No new commands to Node 2. See README_V18.txt for underlying scheduler.

   Optional repeat for both controllers with --order fixed-first, or repeat the
   old adaptive design with --design-profile v18. Use a fresh matched run each
   time; the software automatically creates a unique run_* folder. The v18
   profile uses the unchanged v1.7/v1.8 pole design. Fixed PI is the same in both.
   GUI optional, separately from headless tests: node1_touch_ui_v19.py with the
   usual --live-control --experimental-adaptive flags; defaults to v19.

2. Results to send: entire Pi 4 run_* directory (6 files) and matching Pi 3
   node2_interactive_*.csv after stationary and Ctrl+C. The summary includes
   design_profile and run order; estimator rows identify the design method.
   Compare equal windows, distinguish pre-adaptation and post-adaptation,
   and use both trial orders/replicates before claiming general superiority.

3. Design: local model a=exp(-Ts/tau), b=K(1-a), Ts=.020 s. The v18 design
   chooses r1=exp(-2.8 Ts), r2=exp(-1.1 Ts/tau). New v19 design chooses
   r1=exp(-2.1 Ts), r2=exp(-1.375 Ts/tau). Gains computed for integral-before-
   output sampled PI: Kp=(a-r1*r2)/b; Ki=(1-r1)*(1-r2)/(b Ts).
   If nominal Kp exceeds 55e-6, choose r2=(a-b*55e-6)/r1 and recompute BOTH
   gains. Check feasible real poles, existing gain envelope, wire quantization
   and local model stability; no post-hoc gain clipping. The existing physical
   handoff still limits each applied change to 25%, verifies freshness, requires
   ACK plus gain telemetry, preserves the PWM boundary and retains STOP logic.
   This experimental cap is a design choice, not a certified stability limit.

4. Offline evidence from the Dec 27 v18 matched physical dataset:
   - Empirical PWM-to-speed fit on 12 Fixed transitions (3 s each); tested
     against 12 Adaptive transitions without refitting. Fit uses local baseline
     speed/duty at each transition, a first-order speed model with different
     accelerating/decelerating lags and existing 10 Hz feedback filter.
     K=20095.62 RPM/duty, tau_up=.26647 s, tau_down=.39062 s. Fixed training
     RMSE 67.25 RPM, Adaptive held-out measured-duty prediction 68.08 RPM.
     These are local effective dynamics, NOT independently identified physical
     motor constants. The model omits actual voltage/current/PWM nonlinearities.
   - 99 feasible alternative pole configurations evaluated on an illustrative
     972-case transition grid. v19 selected as a compromise with lower Ki,
     increased but bounded Kp, mean response under .5 s and reduced excursion.
     Fixed/v18/v19 mean simulated excursion = 39.09/85.93/37.99 RPM; mean 90%
     response = .650/.460/.484 s; tracking RMSE = 208.35/187.15/176.87 RPM.
     These are independent 5 s step simulations, not physical measurements.
     Worst simulated v19 excursion 107.28 RPM: mean is not a worst-case bound.
   - Matched replay of 6,995 Adaptive estimator records: unchanged 657 KF
     updates and 566 candidates, first candidate 21.00 s; 0 design-blocked.
     Baseline replay matched all recorded statuses and updated parameters.
     v19 Kp 43.55–49.83e-6; Ki 233.09–238.64e-6; both vary. Replay keeps
     original measured speed/duty, so cannot prove new closed-loop performance.
   - 41,250 illustrative linear model/candidate/filter/delay combinations:
     no unstable poles, maximum radius .97102. Not a nonlinear stability proof.
   - 3 seeded full virtual closed-loop runs per controller: v19 43/43
     confirmed applications each, no rejected proposals or invalid updates,
     no faults, STOP confirmed. Mean RMSE Fixed 136.58, v18 114.57,
     v19 116.00 RPM: a small regression against v18 on the earlier synthetic
     plant, but still below Fixed. This is a trade-off, not universal optimum.
   - All 155 software tests passed in development environment. Physical v19
     operation and timing are still untested. All parameters remain provisional
     because ADS calibration and independent armature-current identification
     have been postponed; supply current remains an explicit proxy.

5. Verification commands (no hardware):
   python3 -m unittest -v selftest_v19 selftest_v18 selftest_v17 selftest_v16 selftest_v15 selftest_live_ads selftest_v13 selftest_v12 selftest_v09 selftest_v08b selftest_pacing selftest_interactive selftest_monitor selftest_integration selftest_gain test_shadow
   Optional offline model investigation (requires pandas + scipy in addition to
   numpy, only on the analysis machine; not needed on Pis for normal operation):
   python3 validate_v19.py --motor node2_interactive_20261227_140905.csv --schedule test_schedule.csv --samples can_samples_20261227_140902_1366.csv --estimator estimator_20261227_140902_1366.csv --out replay_v19
   Source measurements not duplicated in release. Actual numerical results and
   full regression output in results_v19/. Older results are historical.
