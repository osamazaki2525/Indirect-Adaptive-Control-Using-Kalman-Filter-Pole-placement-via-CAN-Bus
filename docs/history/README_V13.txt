B06 — v1.3 virtual automatic gain handoff

This release continues software development without commissioning the motor.
The v1.2 estimator, UI, fixed/manual modes, sensor handling and physical
Adaptive lock are retained. The physical entry points still use Controller and
PersistentRemote with virtual_adaptive=False. There is NO command-line option
or UI option to enable physical automatic adaptation. No rewiring or Pi test is
requested. Use only the virtual harness for the new Adaptive path.

New in v1.3:
- Shared master/remote state machine supports an estimator-only proposal path
  in the offline virtual subclasses. Manual inputs cannot enter Adaptive.
- Fresh complete CAN measurement, matching sample timestamp/sequence, active
  boot/session/mode, confirmed target, qualified electrical validity, fresh
  applied-gain report and stable operating region required before proposing.
- Gain proposals are encoded on 0x110 using the actual 1e-8 scaling; the
  virtual adaptive path has no old v0.9 absolute/25% relative gain restriction.
  Positive representable gains only. Attempts spaced at least 1.05 s.
- Node 2's shared control-boundary retune checks and bumpless PI transfer
  remain active. ACK 0x185 and actual applied gain report 0x183 must match the
  proposal before the master reports confirmation. Timeout requests STOP.
- During invalid electrical data the virtual controller holds last applied
  gains; explicit STOP remains required and disables output. Fixed mode
  remains baseline, manual path unchanged.

Offline verification (Python 3 + NumPy; Tkinter needed for UI regression tests):
  python3 -m unittest -v selftest_v13 selftest_v12 selftest_v09 selftest_v08b selftest_pacing selftest_interactive selftest_monitor selftest_integration selftest_gain test_shadow
  python3 virtual_adaptive.py --out my_virtual_results

Results: v13_results/summary.json, adaptive.csv, fixed.csv, adaptive_events.csv.
Each experiment has 3550 samples (70 seconds scenario + one second STOP).
RMSE is calculated over 5 <= t < 70 seconds, excluding initial startup and
STOP. 46 proposals, 46 accepted and confirmed, no updates during invalid
measurements, zero malformed frames, STOP confirmed. 97 tests passed on the
development host. These are new synthetic closed-loop experiments, not Pi logs.

Important scope: virtual transport is in memory, calls the real wire codec,
receiver, master and remote logic, but schedules frames deterministically and
calls Shadow synchronously. It does NOT validate the in-process worker-to-live
handoff, real bus latency, actual actuator safety, hardware timing, or stability.
The live integration still needs a qualified electrical source, motor profile,
worker candidate freshness and epoch handoff, commissioning enable conditions,
validated gain limits and test evidence. Do not enable the virtual classes in
physical applications. The v0.9 gain range remains enforced on physical Manual
mode. A CAN frame is not authenticated; mode separation is software policy,
not security against an untrusted CAN participant. The idealized voltage model,
parameter steps, load disturbances and noise are inherited from adaptive_sim.py;
virtual runs are not directly comparable to the prior standalone simulations
because of the handshake, wire quantization and actual local retune conditions.

Deferred physical tests: see README_V12.txt, including resistance and inductance,
voltage/current qualification, parameter identification, live shadow checks,
controlled adaptive commissioning, reliability, Pi 1B+ validation. All remain
pending until the agreed final experimental campaign.
