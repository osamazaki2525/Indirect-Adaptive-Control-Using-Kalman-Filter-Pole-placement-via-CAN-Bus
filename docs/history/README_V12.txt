B06 — v1.2 in-process shadow estimator (software-only stage)

Install into a NEW directory ~/can_ui_v12 on Node 1. Node 2 continues to run the
validated v0.9 software, application version 1.4.0, CAN protocol 1. No wiring
changes. Keep the ADS1115 grounded in the existing configuration. Do not use the
synthetic estimates to operate the physical motor.

Node 1 dependency: python3-numpy, plus existing Tkinter and CAN dependencies.
No physical tests are requested at this stage. Commands for later commissioning:
  cd ~/can_ui_v12
  python3 -m unittest -v selftest_v12 selftest_v09 selftest_v08b selftest_pacing selftest_interactive selftest_monitor selftest_integration selftest_gain test_shadow
  DISPLAY=:1 python3 -u node1_touch_ui_v12.py --live-control --log-dir ~/ui_v12_logs
On Node 2, the existing v0.9 entry point is unchanged:
  cd ~/can_ui_v09
  python3 -u node2_interactive.py

New: complete CAN measurement groups feed a bounded 32-sample queue. A separate
worker consumes the groups, uses the existing 200 ms Kalman window, computes
candidate PI gains and records estimator_*.csv. The CAN receive and command
thread does not wait for estimator calculation or file writes. Queue overflow
clears queued history and resets the estimator. Stop, fault, session/mode/boot
change and stale inputs invalidate readiness. Stale candidates are suppressed.
The worker is only fed during matching, confirmed RUN sessions. Gain candidates
are diagnostic only, including candidates outside the v0.9 range. Independent
armature-current validity and motor-voltage validity are still required.
The estimator uses provisional home motor calibration, not university values.
No new commands, no new wire fields, no automatic gain transmission, and no
Adaptive START path are enabled. Fixed/Manual motor control remains as in v0.9.

UI: Control > GAINS > ESTIMATOR / SHADOW in Fixed or Adaptive selection. Displays
Ra, Ke, candidate Kp and Ki, readiness/reason, queue drops and update count.
Candidate fields only appear for a fresh accepted estimator update. Estimator
history is available in its separate CSV, not necessarily in every UI refresh.

Offline verification (no CAN socket, GPIO or motor):
  python3 verify_estimator.py --out new_replay
  python3 verify_estimator.py --recorded /path/to/can_frames_20261224_204337_4774.csv --out replay_with_recording
Use a new output directory for each run. Packaged results/ includes the synthetic
wire replay and recorded CAN frame replay performed on the development machine.
Replay tests codec and receiver + estimator; it does not simulate Linux scheduling,
actual bus timing, GPIO, or qualified physical sensors. Real recorded replay is
not a new motor test. Source measurements in the original recording remain
unqualified for electrical parameter estimation.

Postponed commissioning experiments — perform as one staged campaign only after
software implementation and with safe bench conditions:
1. Review v0.9 physical test logs/watchdog recovery; repeat if evidence missing.
2. Verify static sensor zero/reference checks and low-current resistance test
   (dc_resistance_v11.zip, reviewed wiring and resistor power ratings).
3. Qualify protected motor-voltage measurement under actual PWM (ADC pin limits,
   common-mode transients, averaging and calibration); verify actual armature
   current or validate a current proxy independently; never mark proxy independent.
4. Identify/confirm Ra, La, Ke, J and B separately for home and laboratory motor;
   verify command-to-speed dynamics and update model profile.
5. Live in-process shadow test, timing, queue drops, estimator convergence and
   invalid-data handling, with no automatic gain output.
6. Offline automatic gain CAN handoff and acknowledgement integration tests,
   then qualified bench commissioning under deliberately validated gain limits.
7. Fixed/Manual/Adaptive comparison under identical safe references and controlled
   disturbances; no hand-applied friction or unguarded rotating shafts.
8. Repeat on the two laboratory Pi 1B+ devices and collect submission evidence.

Limitations: 83 automated tests passed on the development host; no hardware
execution or timing guarantee. Actual online Adaptive PI remains disabled.
