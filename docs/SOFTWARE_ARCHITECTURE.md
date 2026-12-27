# Software architecture

## Scope and flow

```mermaid
flowchart TD
  ADC[ADS1115 motor voltage] --> N2[Node 2 acquisition + 50 Hz PI]
  INA[INA219 supply V/I] --> N2
  ENC[Encoder] --> N2
  N2 --> DRIVER[L298N and DC motor]
  DRIVER --> ENC
  N2 --> TX[CAN telemetry worker]
  TX --> RX[Node 1 complete-group receiver]
  RX --> UI[UI and recording]
  RX --> KF[Estimator worker]
  KF --> MODEL[Local physical model]
  MODEL --> DESIGN[Discrete pole placement]
  DESIGN --> MASTER[Session, freshness and gain validation]
  MASTER -->|CAN gain proposal| N2
  N2 -->|ACK + actual gain telemetry| MASTER
```

Node 2 control loop runs on a monotonic 20 ms schedule. It reads the sensors and encoder, validates commands, computes PI, writes GPIO PWM, packages measurement groups and hands the transmission batch to the worker. The worker paces frames at 1.5 ms. The v1.9.1 patch makes only routine health messages optional. Critical telemetry, command acknowledgement, version and applied gain messages remain mandatory. Essential deadline violations latch a fault and shut off PWM. Linux is not a hard-real-time OS; the recorded timing values are not worst-case guarantees.

Node 1 reconstructs complete four-frame groups. The receiver rejects invalid frame layout and stale sequences. Estimation is offloaded to a bounded independent worker with epoch checks, freshness checks and queue invalidation. The GUI refreshes at 200 ms; the master maintains a UI lease and command watchdog. The automated test runner substitutes a monotonic test lease for manual GUI operations; it uses the same master controller. It does not write GPIO or bypass the gain-handoff protocol.

## Mode behavior

| Mode | Initial gains | Updates | Conditions |
|---|---|---|---|
| Fixed | baseline | none | matching disabled peer, explicit START |
| Manual | baseline | validated operator gain pair | running, stable target, within limits and step bound |
| Adaptive | baseline | fresh estimator candidates only | explicit opt-in both nodes, live provisional ADS/INA, matched epoch, readiness, valid range, fresh applied gain telemetry |

New sessions reset to baseline. Mode changes require stopped/disabled peer. Gain updates are paced at approximately one per second maximum, staged by at most 25% of current gain, acknowledged and independently confirmed through gain telemetry. On successful retune, integral state is changed to preserve the preceding duty command; integration is skipped at that boundary. Infeasible integral state rejects retune. Invalid or insufficient estimator excitation holds existing gains; stale mandatory CAN/state or a failed handoff can stop the controller. No automatic motor restart on a fault. Only qualified watchdog reset is supported in the current software; other faults require inspection and restart.

## Estimation and controller design

The provisional measurement model uses `Va ≈ Ra * Isupply + Ke * ω`, with angular velocity in rad/s. Independent armature current is not available; the experimental flag distinguishes this data. Armature current is transmitted unavailable, never falsely labelled as measured. The local model neglects armature inductance, assumes Kt = Ke in SI, and uses home effective B, J and PWM-voltage slope derived from previous tests. The normalized two-state Kalman filter averages blocks of ten samples (200 ms), checks a rolling 100-block (20 s) excitation history, and uses covariance readiness before producing candidates. It updates at most 5 Hz. No old observation is reintroduced as a new measurement.

The local first-order duty-to-speed model is `K/(τs+1)` where `K=(30/π)Kv Ke/(Ra B+Ke²)` and `τ=J Ra/(Ra B+Ke²)`. For sampling period Ts=0.02 s, `a=exp(-Ts/τ)` and `b=K(1-a)`. Desired discrete poles for v19 are `r1=exp(-2.1Ts)`, `r2=exp(-1.375Ts/τ)`. Then `Kp=(a-r1*r2)/b` and `Ki=(1-r1)*(1-r2)/(b*Ts)`. When Kp would exceed 5.5e-5, the fast pole is redesigned to meet the ceiling and both gains are recalculated. Values are quantized and checked against the commissioning envelope. These equations match the unsaturated local digital PI model, not the full nonlinear motor/driver dynamics. The v18 comparison design is selectable; v19 is the final default.

## Implementation map

- `node1.main` calls `node1.ui.touch_ui`, the Tkinter 480×320 display; `--demo` is nonphysical, `--live-monitor` is receive-only, `--live-control` sends commands.
- `node1.communication.interactive_backend` owns session state, command sequencing, gain validation and handoff; `live_monitor` and `measurement_groups` reconstruct sensor groups.
- `node1.estimation.motor_model`, `shadow`, `estimator_worker` provide model/filter and read-only candidates. `node1.control.discrete_pi` provides actual pole placement.
- `node2.main` calls `node2.motor_controller` with GPIO, acquisition, PI and telemetry worker. `node2.control.control_core` owns PI and encoder timing; `node2.sensors.electrical` reads registers; `sensor_live` flags provisional data.
- `node2.communication.persistent_remote` owns session, command, gain and fault handling; `telemetry_worker` and `cycle_pacing` implement paced TX deadlines.
- `common.can_protocol`, `can_init`, `mode_policy`, `health` provide shared wire schema, initialization, validation and diagnostics.
- `scripts.automated_test` owns the physical experiment profile. `scripts.analyze_run` reads saved logs only. `simulation` holds offline models/replays; it does not deploy gains to hardware.

## Protocol

Classical CAN, standard 11-bit identifiers, 500 kbit/s, 8-byte little-endian payloads. Application protocol v1 retained for compatibility. See `common/can_protocol.py: SCHEMA` for exact field layouts and units. Node 2 compatible peer tuple remains `(1,1,6,1)` with experimental commissioning or `(1,1,6,0)` otherwise; this is a protocol compatibility version, not the v2.0 release name.

| Identifier | Direction | Purpose |
|---|---|---|
| 0x080 | 1→2 | STOP request |
| 0x090 | 2→1 | Fault notification |
| 0x100 | 1→2 | Session, sequence, target, flags |
| 0x101 | 1→2 | Session/mode/reset/version request |
| 0x110 | 1→2 | Gain proposal, uint16 × 1e-8 |
| 0x180 | 2→1 | Speed, target, duty |
| 0x181 | 2→1 | Supply voltage/current, acquisition time |
| 0x182 | 2→1 | Motor voltage, armature current availability, raw speed |
| 0x183 | 2→1 | Applied gain pair |
| 0x184 | 2→1 | Sample sequence, timestamp, validity |
| 0x185 | 2→1 | Acknowledgement |
| 0x186 | 2→1 | State, session, fault mask |
| 0x200–0x206 | 2→1 | Health/version/counters; version mandatory |

The four measurement IDs 0x180/181/182/184 share a sequence counter. Validity bits 0 filtered speed, 1 supply V, 2 supply I, 3 motor V, 4 armature I, 5 raw speed, 6 timing, 7 independent armature, 8 qualified estimate, 9 provisional voltage. Invalid signed wire measurements use -32768. Version and boot ID are used to prevent stale peer/session mixing. One-way latency is not claimed without clock synchronization; ACK latency is a master-clock duration.

## GUI

`docs/gui/` contains six actual UI scene renders generated offline from the v1.9.1 recording. They are explicitly labelled replay, not photographs of the physical touchscreen. Current final UI was checked through state/scene tests and the render pipeline; Pi 4 live UI acceptance and Pi 1B+ physical touchscreen calibration remain to be done.
