UI v0.9 / application 1.4.0 / CAN wire layout v1.0
===================================================
Use matching releases on BOTH Pi devices, in a NEW ~/can_ui_v09 folder.
Keep v0.8b unchanged as rollback. Stop old programs before starting.
No automatic motor operation on boot; CAN initializes at app startup at 500 kbit/s.
Only run the two v0.9 entry points below. Older modules remain dependencies or test fixtures.

Modes (0x101 operation 2, state 0x186 mode):
  0 Fixed PI: Kp=0.000030, Ki=0.000170. No remote gain changes.
  2 Manual PI: operator selects numeric gains, or presets A/B/C; applies while
    running with valid encoder feedback, stable target (error <=150 RPM at
    application) and non-saturated output (1% < duty < 64%). New session starts
    at baseline; STOP ends session, discards manual changes. Set manual gains
    after START. Mode selection only while disabled; selected mode takes
    effect on next START. Min interval 1 s, max relative change per gain 25%.
    Kp 0.000010..0.000060, Ki 0.000050..0.000340. Wire resolution 1e-8.
    Limits are experimental guardrails, NOT proof of stability across range.
  1 Adaptive PI: reserved for qualified estimator and pole placement.
    START and manual gain requests blocked on both nodes until implemented.
    No fake estimates or fallback masquerading as adaptive mode.
Wire layout unchanged; application semantics extended, mixed releases unsupported.
Mode distinction is application policy, not CAN authentication/security.
All active modes: 3000 RPM reference cap, 4000 RPM overspeed check, 65% PWM cap,
20 ms PI, 50 Hz telemetry, 1.5 ms nominal pacing in independent TX worker,
500 ms command watchdog. GUI speed graph and validity from v0.8b unchanged.
Optional startup trim remains CLI --startup-trim; leave off for gain tests.

1. Motor secured. Physical independent supply cutoff accessible. ADS1115 A0/A1
   still grounded, disconnected from motor. Disconnect and insulate motor leads
   with supply OFF for stationary diagnostics, then power driver for INA219.
   Do not touch rotating shaft or apply friction by hand/tool.
2. Both devices:
   cd ~/can_ui_v09
   python3 -m unittest -v selftest_v09 selftest_v08b selftest_pacing selftest_interactive selftest_monitor selftest_integration selftest_gain
   66 tests expected (offline, no real GPIO/CAN).
3. Node 1 first:
   DISPLAY=:1 python3 -u node1_touch_ui_v09.py --live-control --log-dir ~/ui_v09_logs
   Node 2 second:
   python3 -u node2_interactive.py
   With motor disabled, both in second terminals:
   python3 can_diagnostics.py --seconds 120
   New RX errors/overflows, drops or bus errors? Send diagnostics before motor operation.
4. If diagnostics pass, stop both apps, power driver off, safely reconnect motor,
   restart both. Open GAINS, select Fixed PI. Control -> 2000 RPM -> START.
   Confirm no editing in fixed, then STOP and wait for actual standstill.
   Choose Manual PI, Control -> 3000 RPM -> START. Wait 5 s; in GAINS enter
   Kp=0.000036 Ki=0.000200. APPLY GAINS; verify ACK and applied values.
   Wait 5 s, select preset A, APPLY GAINS, then STOP. Select Adaptive PI:
   confirm START and edits locked. Do not test range endpoints on hardware.
5. Fault page: tap state/fault box on Control or System menu -> Fault details.
   Only a watchdog-only fault (0x0001) may be reset in this version. The motor
   node requires zero output, >=0.5 s since last encoder edge, filtered speed
   <1 RPM, valid supply/ground reference/timing and reported ERROR-ACTIVE CAN.
   This is a conservative software estimate, not mechanical standstill proof.
   If no encoder edges were ever observed, or other faults are present, reset
   is rejected. Sensor exceptions or telemetry-worker failures still shut the
   process down; investigate, disconnect power, and explicitly restart.
   Confirmation requires a correlated reset ACK and new zero-output disabled
   status. Old session retired; no automatic restart. New explicit START.
6. Optional controlled watchdog test after all above succeeds, with independent
   cutoff ready: Fixed PI, 2000 RPM, steady unloaded. On Node 1 in second SSH
   terminal identify UI PID (pgrep -af node1_touch_ui_v09.py). Pause only the
   correct UI Python PID using kill -STOP PID; wait 2 seconds, verify zero PWM
   and physical coast-down on Node 2. Resume same process with kill -CONT PID.
   Do not confuse closing VNC with stopping the process. If output fails to
   disable, use physical cutoff immediately. Wait for actual standstill and
   fresh fault indication. Fault page -> RESET WATCHDOG -> CONFIRM RESET.
   Verify disabled, zero target/PWM, no movement until deliberate START.
   If reset fails or Node 2 exits, do not bypass; investigate and send logs.
7. Upload can_diag_*.txt (both), node2_interactive_*.csv, can_samples_*.csv,
   can_frames_*.csv, ui_session_*.csv and screenshots of GAINS and fault page.

Offline validation: 66 tests, including adapted prior manual-mode regression
fixtures and 10 new policy/reset tests. No physical motor or CAN tests performed.
No actual motor voltage or armature current available; estimator remains locked.
Fault history in UI includes observed changes, persisted in session event log;
CAN frame and controller CSVs capture underlying reports. OS shutdown remains
locked. Status error detail shows Node 1 cumulative and since first UI reading
RX/TX errors, Node 2 cumulative counters and receiver incomplete/gap counts.
For detailed overflow counters use can_diagnostics.py. Not safety-certified.
