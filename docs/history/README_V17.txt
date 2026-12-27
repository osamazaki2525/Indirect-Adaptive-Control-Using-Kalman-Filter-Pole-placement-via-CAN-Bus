B06 — v1.7 optimized experimental Adaptive PI
================================================
Based on the actual v1.6 ZIP and December 27 live experiment logs. No new
calibration or physical tests were performed. The live ADS1115, INA219 and
encoder remain active, with supply current explicitly an armature-current
proxy. All estimates remain provisional. Fixed and Manual PI output logic,
CAN layout/bitrate and Node 2 physical protections are unchanged. The Node 2
peer protocol/application handshake intentionally retains 1.6.1 (or 1.6.0
without experimental opt-in), because its gain acceptance policy is unchanged.
Install the new package on both Pis to keep the versions organized.

Changes on Node 1:
- Rolling excitation history 25 -> 100 blocks (5 -> 20 seconds). The 200 ms
  nonoverlapping blocks, minimum 10 blocks, normalized SVD excitation ratio
  threshold 0.045, Q/R, initial state/covariance and readiness thresholds
  remain unchanged. Old blocks only inform the excitation gate; they are
  not fed back into the Kalman filter as new observations. Invalid samples
  clear the history, and session/boot/worker discontinuities reset as before.
- Two distinct desired real sampled poles: r1=exp(-2.8*Ts),
  r2=exp(-1.1*Ts/tau); Ts=0.020 s. With a=exp(-Ts/tau), b=K*(1-a),
  Kp=(a-r1*r2)/b and Ki=(1-r1)*(1-r2)/(b*Ts). This avoids the constant
  minimum-Kp design of v1.6. Wn in the UI is the equivalent natural
  frequency (geometric mean of continuous pole rates), not a critical
  damping claim. A design outside the commissioning gain envelope or with
  invalid quantized poles is blocked. Values are not arbitrarily clamped.
- More informative estimator waiting reasons (history, excitation,
  covariance, next block). Retains strict latest-sample match and epoch,
  rate limits, staging, matching ACK and applied-gain confirmation.
- v1.7 live Interactive backend uses the optimized estimator and controller
  policy. Legacy default arguments of individual offline classes remain for
  reproducibility of earlier tests. The standalone v1.6 replay is unchanged
  by default; validate_v17.py runs both designs.

Validation: see results_v17/summary.json and unit_tests.txt. 136 tests OK.
The original v1.6 statuses/updates were reproduced on all recorded estimator
rows. For the Adaptive session only (6923 records), 76 -> 288 Kalman updates,
18 -> 165 candidates; first candidate delay 116.02 -> 65.82 s. The emulated
handoff on original recorded speed/duty yielded 3 -> 28 confirmations,
zero rejected proposals, zero software duty jumps, STOP confirmed. This is
not a predicted physical speed response. The same original measurements are
reused, including measurements produced under the original applied gains.
Three idealized synthetic trials (seeds 71/13/101) compare actual commissioning
state machines and codec using synthetic current as the supply-current proxy.
No physical GPIO or CAN opened. No new physical performance claim. The
illustrative linear grid checks 9000/11600/14000 RPM per duty, tau .09/.13/.17/.22
s, 10 Hz feedback LPF and 0/1/2 additional sample delays. It is not a measured
uncertainty bound and does not prove nonlinear or physical stability.

Install on BOTH Pis: extract directory can_ui_v17_optimized. Stop old apps.
Pi4 tests (NumPy required):
python3 -m unittest -v selftest_v17 selftest_v16 selftest_v15 selftest_live_ads selftest_v13 selftest_v12 selftest_v09 selftest_v08b selftest_pacing selftest_interactive selftest_monitor selftest_integration selftest_gain test_shadow
Pi4:
DISPLAY=:1 python3 -u node1_touch_ui_v17.py --live-control --experimental-adaptive --log-dir ~/ui_v17_logs
Pi3:
python3 -u node2_interactive.py --live-ads --ads-scale 6 --experimental-adaptive
Use established protected ADS inputs only. No wiring change. Secure motor,
keep clear of moving parts, accessible independent motor power cutoff. If
unexpected motion, sustained oscillation or fault: STOP and use cutoff if
needed. No mechanical friction by hand or tool. No threshold bypasses.

For fair A/B use identical stages and durations in Fixed and Adaptive, each
starting from disabled stationary state: 2000,2500,1500,2500,1500,3000 RPM
(10 s each), then 2000 RPM (15 s), then STOP. Proceed to each next stage only
if stable; STOP on abnormal behavior. Alternating speeds help retain useful
excitation; actual update timing is not guaranteed. Compare first confirmed
update latency, number of gain confirmations, settling, overshoot, speed RMSE,
steady-state error/noise and PWM activity. Keep baseline Fixed and Manual modes.
Send six CSV logs as in v1.6, ideally one complete separate application session
per mode. Reuse same supply, wiring and load (no deliberate hand disturbance).
Deferred calibration, independent motor parameter identification, university
Pi1B+ and final experimental validation remain on the postponed checklist.
