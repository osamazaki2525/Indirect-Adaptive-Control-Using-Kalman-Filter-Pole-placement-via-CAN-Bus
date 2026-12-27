B06 — v1.8 automated, headless Fixed vs Adaptive tests
=====================================================
This release is a scheduling layer on top of the physically tested v1.7
control software. It does NOT retune PI, change the Kalman filter, alter the
Node 2 code, change the CAN protocol, or calibrate sensors. The UI remains
available for normal operation, but must NOT be running during this test.

1. Extract the package on both Pis, retaining the top-level directory.
   Stop the old controllers first. Establish suitable ADS input protection,
   secure the motor, keep clear of moving parts, and stay at the test bench
   with an independent motor power cutoff accessible. Automation removes
   button timing, not the need for supervision. Never apply hand friction.

2. On Pi 3:
   cd ~/can_ui_v18_auto_test
   python3 -u node2_interactive.py --live-ads --ads-scale 6 --experimental-adaptive

3. On Pi 4 (no DISPLAY or VNC required):
   cd ~/can_ui_v18_auto_test
   python3 automated_test.py
   This prints the plan without opening CAN. To start the actual experiment:
   python3 -u automated_test.py --execute --log-dir ~/auto_v18_logs
   It automatically initializes CAN at 500 kbit/s, waits for 5 continuous
   seconds of fresh disabled/zero-output/no-motion-reported/live-sensor
   telemetry and baseline gains, then STARTs Fixed PI. The encoder's lack
   of edges is not proof of physical standstill; inspect the motor yourself.
   Each mode starts a new session at baseline gains and a fresh estimator
   epoch. Fixed runs first, followed by confirmed STOP, at least 30 seconds
   of reported stationary operation with baseline gains, then Adaptive.
   After the second STOP, it checks stationary state for 5 seconds and exits.
   For a later order-balanced replicate use --order adaptive-first.

4. Timed reference profile in EACH mode:
   0:2000, 10:2500, 20:1500, 30:2500, 40:1500, 50:3000,
   60:2000, 75:2500, 85:1500, 95:2500, 105:1500, 115:3000,
   125:2000, 140:STOP. Times are seconds relative to the first observed
   target telemetry. Extended profile allows more opportunity for adaptation
   after the 81-second delay recorded in v1.7. No load or wiring changes.

5. Timing: monotonic absolute deadlines, approximately 5 ms runner polling;
   each scheduled target makes the existing socket worker send the command
   on its next cycle rather than waiting for its normal 100 ms heartbeat.
   The runner records planned time, request time, first observed matching
   target report time, Node 2 timestamp and sample sequence. Host and Node 2
   clocks are not synchronized. True physical reference timing can be
   reconstructed from the Node 2 log, not assumed from the planned times.
   Abort if request scheduling is >50 ms late, if matching target/STOP
   report is >150 ms late, or if confirmation, session, fault, or freshness
   checks fail. These are engineering acceptance limits, not guarantees.
   In Adaptive, block new gain proposals during the 1.6 s before a planned
   transition (existing 1.5 s gain-confirmation timeout plus margin) so
   a pending gain request cannot silently delay target changes. The
   estimator continues processing and previous applied gains are retained.
   If a pending request still prevents the transition, abort. No change to
   the normal UI behavior. These scheduling choices may affect gain count.

6. Ctrl+C on Pi 4 requests STOP and closes the backend. A fault or unexpected
   STOP aborts the entire test, not just one trial; no automatic restart.
   Use independent power cutoff immediately if motion is abnormal, STOP is
   unconfirmed, or the software is unresponsive. Node 2's existing watchdog,
   overspeed protection, duty limits, gain checks and physical emergency
   arrangements remain necessary. Normal operation uses both sensors.

7. At completion Node 1 prints the run directory and final state. Stop the
   Pi 3 application with Ctrl+C after confirming standstill to flush its CSV.
   Send the entire single run_* folder (or ZIP) from ~/auto_v18_logs on Pi 4:
   can_samples_*.csv, can_frames_*.csv, estimator_*.csv,
   adaptive_handoff_*.csv, test_schedule.csv, test_summary.json.
   Also send the matching node2_interactive_*.csv from Pi 3. No UI session
   log exists in headless mode. The same combined logs include both modes;
   distinguish them by session IDs in test_schedule.csv and Node 2 log.

8. Offline verification:
   python3 -m unittest -v selftest_v18 selftest_v17 selftest_v16 selftest_v15 selftest_live_ads selftest_v13 selftest_v12 selftest_v09 selftest_v08b selftest_pacing selftest_interactive selftest_monitor selftest_integration selftest_gain test_shadow
   146 tests passed in the development environment. The full planned profile
   also completed in emulated time with the real CAN codec/state machines
   and scripted speed, 26 scheduled transition/STOP confirmations. No
   hardware, real-time operating-system timing, or adaptive plant behavior
   was tested by that emulation. See results_v18/. Actual timing and
   comparative performance remain to be verified on your Raspberry Pis.
   The 30 s cooldown does not establish equal winding temperatures.
