B06 v1.5 — discrete pole design using actual v1.4 live sensor data

This matched release preserves existing CAN codec, motor-side version 1.4.0,
50 Hz PI, 500 kbit/s bus, Fixed and Manual modes, and live ADS/INA path.
Only experimental live estimator candidates use the new design by default.
The qualified/synthetic legacy estimator remains available; virtual harness can
opt into the new design via run(scheduled=True). No physical adaptive start or
automatic gain transmission is enabled. No electrical calibration performed.

Model: y[k+1]=a*y[k]+b*u[k], a=exp(-0.02/tau), b=K*(1-a).
PI integrates the error before output, as in control_core.py. With desired
repeated discrete pole r, Kp=(a-r*r)/b and Ki=(1-r)^2/(b*Ts).
Choose r=min(exp(-4*Ts),sqrt(a-b*1e-5)), maintaining the inherited positive
Kp design floor by scheduling natural frequency, not by discarding gains.
Quantize to existing 1e-8 CAN fields. Invalid/infeasible designs are blocked.
This is a frozen local linear model, not proof of actual motor stability.

Install on both Pis: extract the directory can_ui_v15_pole_design.
Keep previous versions. Stop previous processes before starting new ones.
Install python3-numpy on Pi 4 for estimator (also on Pi 3 if running suite).
Test on Pi 4 from this directory:
python3 -m unittest -v selftest_v15 selftest_live_ads selftest_v13 selftest_v12 selftest_v09 selftest_v08b selftest_pacing selftest_interactive selftest_monitor selftest_integration selftest_gain test_shadow
Expected: 109 tests OK (observed on development host, not yet on Pis).
The results/ directory contains actual offline comparison and virtual results.
To reproduce the recorded comparison from the user's original files:
python3 replay_pole_design.py --estimator /path/to/estimator_20261227_101109_1981.csv --frames /path/to/can_frames_20261227_101109_1981.csv --out replay_pi4 --virtual
Raw logs are not duplicated in this archive.

Node 1:
DISPLAY=:1 python3 -u node1_touch_ui_v15.py --live-control --log-dir ~/ui_v15_logs
Node 2:
python3 -u node2_interactive.py --live-ads --ads-scale 6
Only use live ADS mode after suitable PWM input protection is established.
Keep existing protected wiring; see README_LIVE_ADS.txt. Stationary sanity
checks cannot establish transient protection. If protection is unknown or
inadequate, use motor-disconnected stationary tests only. Never connect motor
outputs directly to ADS; keep independent cutoff accessible and motor secured.
Do not apply friction by hand or tool. No gain application in this release.

Run Fixed PI speed stages, e.g. 0,1000,2000,3000,1500,2500,1000,STOP.
Allow 10 s at each nonzero stage. Open estimator page via GAINS.
EXP_CANDIDATE means experimental voltage + supply-current proxy; not applied.
Candidate rows appear only on eligible Kalman updates. COLLECTING during
steady speeds is normal. The new CSV fields design_wn_rad_s, design_pole,
legacy_kp, legacy_ki record design and comparison. Gain candidates are unsigned
and quantized, not guaranteed stable physically. The original sensor estimates
and current proxy are unchanged. No need to tune manual gains in this test.
Upload estimator, samples, frames, UI session and Node 2 CSV logs after STOP.
