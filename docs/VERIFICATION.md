# Verification and acceptance evidence

## Evidence levels

- **Offline v2.0:** regression suite, virtual CAN/plant simulation, CLI and GUI state/scene checks, GUI replay rendering and raw-log analysis. No physical CAN or GPIO access.
- **Home physical baseline:** v1.9 Adaptive-first and v1.9.1 Fixed-first, both on 27 December 2026. Data included under `data/evidence/` with their original CSV filenames and renamed copies of the schedule/summary files to make each folder self-contained.
- **Not verified:** v2.0 package on actual Pis, repeated timing-overload condition, sensor accuracy, independent armature current, formal 15-item acceptance and university motor/Pi 1B+ commissioning.

## Recomputed physical evidence

Both trials ran 7,001 active samples per mode. Full-profile RMSE includes every running sample; post-adaptation RMSE uses t >= 30 seconds from the Node 2 start confirmation. No anomalous readings removed. Gain confirmation requires staged pair, successful CAN ACK, applied CAN report and matching Node 2 log. Use `scripts.analyze_run` to reproduce the JSON files in `docs/verification/`.

| Metric | Adaptive-first v1.9 | Fixed-first v1.9.1 |
|---|---:|---:|
| Fixed full RMSE (RPM) | 195.91 | 198.88 |
| Adaptive full RMSE (RPM) | 182.45 | 180.06 |
| Fixed RMSE from 30 s (RPM) | 146.51 | 149.95 |
| Adaptive RMSE from 30 s (RPM) | 120.39 | 120.11 |
| First applied update (s) | 21.64 | 21.42 |
| Confirmed adaptive updates | 81/81 | 80/80 |
| Software PWM jump at handoff | 0 | 0 |
| Recorded missed slots / fault samples | 0 / 0 | 0 / 0 |
| Maximum control work before logging (ms) | 4.058 | 4.389 |
| Maximum schedule request lateness (ms) | 0.867 | 0.739 |
| Maximum target report lateness (ms) | 23.553 | 22.674 |
| Complete received groups | 16165 | 16112 |

These are two completed trials, not a population-wide performance guarantee. A previous v1.9 repetition aborted with fault bit 5, CAN pacing deadline exceeded; v1.9.1 was introduced before the second completed trial. No optional health message was skipped during that successful repeat, so the overload path still requires controlled verification. Motor-temperature equivalence is not proven. The recorded maximum work time excludes logging and asynchronous TX, not a full end-to-end deadline bound.

## Capability-level verification matrix

The approved final 15-requirement workbook was not available in the accessible files. These rows are capabilities and evidence, not invented TR numbers, and do not imply formal requirement compliance.

| Capability | Evidence | Status |
|---|---|---|
| Two nodes and CAN 500 kbit/s | home physical baseline recordings | demonstrated home |
| 50 Hz PI and live sensors | motor CSV, CAN groups | demonstrated home; provisional sensor accuracy |
| Fixed/Manual/Adaptive modes | original regression tests; prior Fixed/Manual and Adaptive physical trials | baseline demonstrated; final UI recheck pending |
| Online Ra/Ke and model | estimator CSV, replay and tests | functional; physical accuracy pending |
| Classical discrete pole placement | `test_release`, `selftest_v15`, `selftest_v19`; candidate records | offline and home functional |
| Gain application and bumpless transfer | ACK, gain report, motor log | 161/161 across the two included successful trials |
| Timed experiment and STOP | schedules, summaries and runner tests | demonstrated home baseline |
| Fault handling | state machine regressions and earlier observed timing abort | implemented; not safety-certified |
| GUI control and diagnostics | six offline renders, UI tests | offline verified; final Pi GUI recheck pending |
| Installation and log collection | scripts and CLI tests | offline verified; device install pending |
| University speed range, hardware, timing | commissioning record | pending |

## Final acceptance sequence on home hardware

1. Run the entire regression suite on Pi 4. Confirm all tests pass, plan-only prints profile and does not open CAN. Confirm dependency versions and motor wiring.
2. Start Node 2 from the final package, then Node 1 GUI. Verify stationary live measurements, peer version and no fault before START.
3. Run Fixed PI at 1500/2000 RPM, then STOP. Select Manual mode after confirmed STOP, start at 1500 RPM, apply a validated preset while stable, check applied telemetry, STOP. Select Adaptive after confirmed STOP, run the established profile or verify candidate/applied gains in GUI; STOP and verify stationary. No load or calibration tests needed for this smoke check.
4. Close GUI after STOP. Run the automated Fixed/Adaptive comparison using final v2.0. Record seven files. Keep independent cutoff accessible. Do not run both masters simultaneously. Abort on any fault or abnormal motion; verify actual stationary state and inspect logs before restarting.
5. Recompute final metrics and compare against included baseline. Record any timing misses, fault or unconfirmed STOP as a failure requiring investigation. The controller must not be presented as final university acceptance until the distinct hardware is commissioned and formal requirements mapped.

Full command log: `docs/verification/regression.txt`. Virtual results: `docs/verification/final_virtual/summary.json`. The historic design sweep and associated logs are retained for engineering traceability, not as fresh v2.0 experiments.
