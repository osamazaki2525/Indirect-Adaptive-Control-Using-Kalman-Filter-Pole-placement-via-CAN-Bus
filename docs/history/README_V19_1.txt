V1.9.1 — Timing resilience and diagnostics (Node 2 only)

Source: exact v1.9 ZIP. No changes to the adaptive algorithm, sensor configuration,
CAN bitrate, motor limits, 20 ms loop, 1.5 ms TX spacing, or Node 1 runner.
Reported failure: TX worker CAN pacing deadline exceeded, fault mask 32 (bit 5).
The failed run's CSVs were not available when this patch was made; the exact
frame and reason for the scheduling delay have not been established.

Health telemetry (0x200, 201, 202, 204, 205, 206) is best effort. It is deferred
if more than five mandatory frames are queued for a cycle, and omitted if the
worker cannot send it with 3 ms of extra margin before the existing enqueue
cutoff. No measurement, state, version, gain, or acknowledgement frame is made
optional. A critical deadline, late enqueue, worker backlog or TX exception
still stops the motor. Local CAN state monitoring is unchanged. No automatic
fault reset or restart is introduced. Health frames may be less frequent.

Node 2 adds health_tx_skips_total (worker-side omissions, not producer deferrals)
and writes node2_interactive_*_timing_fault.json on a timing exception. The JSON
is best-effort diagnostic information and is not independent proof of motor stop.

After independent power cutoff, verify the motor is stationary, inspect the
setup and retain the failed logs before restarting. Do not restart unattended.
Use only protected sensor wiring as before. Stop old processes on both Pis.
Pi 3:
  cd ~/can_ui_v19_1_timing
  python3 -u node2_interactive.py --live-ads --ads-scale 6 --experimental-adaptive
Pi 4 can use its existing v1.9 directory (identical master software):
  cd ~/can_ui_v19_optimized
  python3 -u automated_test.py --execute --design-profile v19 --order fixed-first --log-dir ~/auto_v19_1_logs

Run the same profile to isolate timing changes. If a fault occurs, cut power,
keep all run logs and the timing JSON, and investigate rather than bypassing it.
161 offline regression tests passed (including 6 new timing tests). No physical
hardware test was performed for this patch.
