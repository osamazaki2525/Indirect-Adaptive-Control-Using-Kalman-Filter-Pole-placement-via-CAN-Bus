B06 — v1.6 experimental physical adaptive PI commissioning
=========================================================
This release is derived from the user's v1.5 package. Both actual ADS1115
voltage and INA219 supply current remain active, plus encoder speed. No new
calibration or model parameter experiments were performed. Supply current is
still a proxy for armature current, and the physical model is provisional.

New path: the existing estimator worker exposes only a fresh experimental
candidate from the active boot/session/mode. The master verifies the sample
sequence/timestamp against the latest received complete group, current target
and measured operating conditions. The master calculates a staged gain pair
from the desired pole-placement pair and confirmed applied gains. Node 2
rechecks the gain envelope, relative step, sensor validity, interval and
operating conditions before using the existing bumpless retune at a 20 ms
control boundary. ACK and applied-gain report must agree. Neither the UI nor
manual gain requests can change gains in Adaptive mode. Fixed and Manual
retain their existing behavior. No synthetic data can enter the live path.

Physical commissioning is deliberately opt-in on BOTH nodes with
--experimental-adaptive. Enabled peers announce application version 1.6.1;
default fixed/manual-only peers announce 1.6.0. Do not mix package versions or
launch flags. Both nodes use CAN protocol v1, 500 kbit/s, control at 50 Hz.
The virtual unrestricted comparison remains separate and cannot actuate.

Physical envelope (experimental, NOT certified safe or validated stable):
Kp 0.000010–0.000060, Ki 0.000050–0.000340; max relative change 25% per
update, minimum one second on Node 2, master 1.05 seconds. Candidates outside
the envelope are not applied. Inside the envelope, a large change is staged
on successive fresh candidates; the intermediate applied pair is checked for
local model pole stability, and is not necessarily the exact pole-placement
pair. Startup always uses baseline gains (Kp=0.000030, Ki=0.000170). No
adaptation without a fresh matching eligible candidate, target confirmation,
valid speed and live electrical data, tracking error <=150 RPM and duty in
(1%,64%). Insufficient excitation: retain last applied gains. No automatic
restart. Existing 65% PWM cap, 3000 RPM command ceiling, 4000 RPM overspeed
threshold, watchdog 500 ms, sensor range and timing faults remain in place.
Worker error or unconfirmed gain application causes STOP. These are software
protections, not independent safety-rated protection.

Install on BOTH Pis: extract directory can_ui_v16_adaptive, stop old programs.
On Pi4 (and Pi3 if running the tests), install python3-numpy if missing.
Run from package directory:
python3 -m unittest -v selftest_v16 selftest_v15 selftest_live_ads selftest_v13 selftest_v12 selftest_v09 selftest_v08b selftest_pacing selftest_interactive selftest_monitor selftest_integration selftest_gain test_shadow
Observed 128 tests OK on development host. See results_v16/unit_tests.txt.

Pi4:
DISPLAY=:1 python3 -u node1_touch_ui_v16.py --live-control --experimental-adaptive --log-dir ~/ui_v16_logs
Pi3:
python3 -u node2_interactive.py --live-ads --ads-scale 6 --experimental-adaptive
Use only with suitable ADS input protection established. Do not energize an
unqualified PWM measurement connection. A stationary check does not verify
switching transients. Secure motor, keep independent motor supply cutoff
accessible, keep clear of the rotating shaft, never apply hand/tool friction.
No wiring change is required if the existing circuit is suitably protected.

First run Fixed at 2000 RPM for 10 s; STOP and confirm stationary. Select
Adaptive PI from GAINS; verify gain editing locked. START 2000 RPM. Check
candidate vs applied gains, then change to 2500 RPM. If stable, continue with
1500, 2500, 3000, 2000 RPM (10 s each), then STOP. If oscillation, unexpected
speed, fault, or unconfirmed STOP occurs, stop and use the independent cutoff
if needed. If no updates occur, send logs; do not bypass freshness/validity
or change limits. A baseline hold during COLLECTING is normal. After STOP,
Node 2 restores baseline and a new explicit START is required.

Logs: Pi4 estimator_*.csv, can_samples_*.csv, can_frames_*.csv,
ui_session_*.csv, adaptive_handoff_*.csv; Pi3 node2_interactive_*.csv.
adaptive_handoff records desired and staged wire integers (1e-8 scaling)
when scheduled; the CAN frame log confirms whether transmitted and ACKed.
Node 2 gain_applied_this_cycle and before/after PWM columns verify actual
software bumpless transfer. Upload all six logs.

Offline replay of actual recorded v1.5 sensor-derived candidates and samples:
python3 replay_commissioning.py --samples /path/to/can_samples_20261227_104804_2255.csv --estimator /path/to/estimator_20261227_104804_2255.csv --out replay_v16
results_v16 contains the observed replay outputs. 5863 samples and 106
candidates matched; 19 proposed/applied/confirmed, zero rejection, minimum
1.2 s between applied updates, zero simulated duty jump, STOP confirmed.
The replay emulates controller/session/ACK/report timing with in-memory
wire messages; recorded speed and duty are fixed-PI data, not a closed-loop
response to new gains. It cannot establish physical stability or real CAN
latency. Live worker scheduling and physical operation remain unverified.

Deferred: sensor calibration/protection qualification beyond prerequisite
safe electrical connection, independent Ra/La/Ke/J/B identification, model
refinement, final physical performance and Pi 1B+ validation.
