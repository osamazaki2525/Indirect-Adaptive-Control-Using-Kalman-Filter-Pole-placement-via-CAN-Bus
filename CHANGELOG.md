# Changelog

## 2.0.0-home — 2026-12-27
- Reorganized exact v1.9.1 application modules into Node 1, Node 2, common, config, scripts, simulation and tests. Retained the optimized v19 gain law, 20 s excitation history, 20 ms loop, existing physical commissioning guard, 500 kbit/s wire protocol, and v1.9.1 optional health message policy.
- Removed obsolete physical motor test entry points; retained their required base classes and regression fixtures.
- Centralized frozen home parameters and documented a blocked university configuration. No motor or hardware behavior claimed for university.
- Added stable module launchers, explicit design selection in GUI, Node 2 log directory, dependency installation, repeatable offline verification, raw data/evidence and reproducible analysis.
- Replayed actual CAN data through GUI rendering; extended UI and release checks. Package itself awaits on-Pi acceptance.

## Earlier milestones
- v1.9.1: CAN timing resilience and fault diagnostics. Successful repeat with Fixed-first; no health skip needed in that run.
- v1.9: two-pole design with higher proportional correction and lower integral action. Kp design ceiling 5.5e-5.
- v1.8: timed Fixed/Adaptive test profiles, confirmed transitions, STOP and cooldown.
- v1.7: 20 s excitation history, variable two-pole gains.
- v1.6: first full physical adaptive gain handoff.
- v1.5: discrete PI pole placement.
- v1.4: live ADS1115 and INA219 provisional estimation.
- v1.3 and earlier: virtual adaptation, fixed/manual modes, CAN and UI integration.

Historical release notes in docs/history retain original commands and claims for provenance; use the v2.0 commands in README for this package.
