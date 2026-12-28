# B06 — Indirect Adaptive Control Using Kalman Filter, Pole placement via CAN Bus

**Version 2.0.0 | final  software release candidate | 27 December 2026**

Two Raspberry Pis implement indirect adaptive speed control of a DC motor. Node 2 acquires live INA219 supply voltage/current, ADS1115 motor terminal voltage and encoder speed, runs a 50 Hz PI controller, and reports measurements over Classical CAN. Node 1 estimates effective electrical parameters, updates the local motor model, calculates PI gains with discrete pole placement and confirms automatic gain application.


## Quick start 

Extract the same archive on both devices, into `~/B06_Indirect_Adaptive_Control_v2.0`. Run commands from the repository root. Stop all previous controller processes first. Secure the motor, keep an independent motor power cutoff accessible, and supervise operation. The existing voltage measurement network must have suitable input protection for switching transients; a stationary ADC check does not establish that protection.

### Install dependencies, only if missing

```sh

bash scripts/install.sh node1

bash scripts/install.sh node2
```

These scripts install Debian/Raspberry Pi OS Lite packages only. They do not enable interfaces, edit boot overlays, install services or start the motor. The existing SPI1 CAN and I2C1 configuration must already work. Package availability depends on OS and architecture; the scripts were syntax-checked, not executed on your Pis.

### Offline verification on node 1 or a Linux development computer

```sh
bash scripts/run_tests.sh
python3 -m scripts.automated_test       # plan only, no CAN or motor access
python3 -m simulation.virtual_adaptive --out logs/virtual --design-profile v19
```

Expected: 167 tests. The full test suite is intended for Node 1 or development machines (NumPy needed). Optional numerical model refitting needs `requirements-dev.txt`.

### Node 2

```sh
cd ~/B06_Indirect_Adaptive_Control_v2.0
python3 -u -m node2.main --hardware-profile home \
  --live-ads --ads-scale 6 --experimental-adaptive \
  --log-dir ~/b06_final_logs
```

Expected startup banner: `B06 v2.0 Node 2 (v1.9.1 timing core) ready`. Node 2 initializes CAN at 500 kbit/s. Start with the motor stationary. Do not ignore electrical or timing faults.

### Node 1 : GUI

```sh
cd ~/B06_Indirect_Adaptive_Control_v2.0
DISPLAY=:1 python3 -u -m node1.main --hardware-profile home \
  --live-control --experimental-adaptive --design-profile v19 \
  --log-dir ~/b06_final_ui_logs
```

Use the already configured VNC display `:1`, or run from the local desktop without overriding DISPLAY. Control page: enter target and START; APPLY changes the target while running. GAINS selects Fixed / Manual / Adaptive while stopped. Estimator page shows candidate gains and effective parameters; GAINS shows actual applied gains independently. Manual editing is locked outside Manual mode. STOP is available on control, gains, estimator, data, status and fault pages. Closing only the VNC viewer is **not** a motor STOP. Confirm STOP in the controller before leaving. The GUI's live OS shutdown/restart functions remain locked; use the normal OS shutdown after confirmed motor stop.

### Alternative Node 1 — automatic physical comparison

Do not run the GUI at the same time. With Node 2 running as above:

```sh
python3 -u -m scripts.automated_test --hardware-profile home \
  --execute --design-profile v19 --order fixed-first \
  --log-dir ~/b06_final_auto_logs
```

Adaptive-first is also available. Each trial follows the same 140 s profile; 30 s stationary cooldown. Remain with the equipment. Ctrl+C requests an abort, and if STOP is unconfirmed use the independent cutoff. A fresh fault requires investigation rather than automatic restart. Upload six files from the Node 1 run directory plus the corresponding Node 2 motor CSV. For GUI tests send the UI session log instead of test schedule/summary.

## Repository map

```
node1/          Master entry point, UI, CAN session/monitor, estimation, pole placement
node2/          Motor entry point, PI and encoder, electrical acquisition, CAN worker
common/         Wire codec, CAN initialization, health, mode/gain validation
config/         Frozen home settings; non-deployable university commissioning record
scripts/        Dependency install, automatic test, analysis, GUI preview, test suite
simulation/     Virtual CAN loop, synthetic plant, replay and design validation
tests/         Offline regressions and fixture (no GPIO or physical CAN)
data/          Two matched physical trials and original home sensor recordings
docs/          Architecture, hardware, verification, limitations, historical notes
```

For full operation and architecture details see `docs/`. Reproduce the measured results:

```sh
python3 -m scripts.analyze_run data/evidence/v19_1_fixed_first
python3 -m scripts.analyze_run data/evidence/v19_adaptive_first
python3 -m scripts.render_gui_preview
``
