# Hardware and configuration

The two hardware profiles are not interchangeable. `config/home.py` contains frozen home commissioning settings actually used by the runtime. `config/university.json` is a separate, incomplete commissioning record, not a runnable profile. Public launchers reject `--hardware-profile university` before any CAN or GPIO access. Do not work around the gate by using the home profile on university equipment.

| Parameter | Home (tested baseline) | University (pending) |
|---|---|---|
| Node 1 | Pi 4, virtual 480×320 display | Pi 1B+, 3.5-inch resistive touchscreen |
| Node 2 | Pi 3 B+, GA25-371 geared motor | Pi 1B+, Mabuchi WRS-365SH |
| Encoder | single channel, 11 edges/internal revolution | LM393 optical, 20 pulses/rev provisional |
| CAN | existing MCP2515, SPI1, 500 kbit/s | Joy-it SBC-CAN01, verify SPI/IRQ and oscillator |
| Motor driver | L298N | L298N, verify wiring and supply |
| Target RPM | 1–3000; STOP is zero | desired max 4500, not qualified |
| Overspeed | 4000 RPM home limit | TBD after commissioning |
| PWM | 1 kHz, max 65% | TBD after commissioning |
| Supply | nominal 12 V; software range 6–13 V | verify |
| Electrical model | effective Ra 3.337619 Ω, Ke 0.013674 V·s/rad | prior bench Ra 15 Ω and La 6.5 mH provisional; other constants not identified |
| Baseline PI | Kp 3e-5, Ki 1.7e-4 | TBD; do not copy home gains |

## Existing home connections (reference, not new wiring instructions)

- BCM GPIO12 ENA (pin 32), GPIO23 IN1 (pin 16), GPIO24 IN2 (pin 18), encoder A GPIO22 (pin 15); encoder speed is internal motor speed, not gearbox output speed. Motor direction is fixed in the current application.
- INA219 0x40 on I2C1, nominal 0.1 Ω shunt, located in motor-driver supply path; ADS1115 0x48 differential A0–A1, nominal scale 6. Both I2C devices use 3.3 V-compatible signals and a common ground. Motor terminal measurement uses the previously established protected matched attenuation circuit. Do not connect motor outputs directly to ADS1115. Neither the 1N4007 alone nor stationary software range checks establish adequate PWM transient protection.
- Existing home SPI1 CAN wiring: BCM21 SCLK, BCM20 MOSI, BCM19 MISO, BCM16 CS2, BCM6 interrupt. Prior home overlay used `spi1-3cs` and `mcp2515,spi1-2,oscillator=8000000,interrupt=6,speed=500000`; verify exact board oscillator and OS overlay before use. `speed` in the overlay is SPI rate, not CAN bitrate. CAN termination at both ends, common reference, correct level conversion and proper module supply required. Do not blindly apply these overlay settings to the university board.
- A physical motor supply cutoff independent of the Raspberry Pi is required. The software has no qualified independent overcurrent protection or calibrated armature current. Existing gain and PWM constraints are commissioning limits, not safety certification.

## Outstanding hardware work

Check protected ADS input common-mode and transient levels, reference and divider calibration, shunt calibration, encoder scaling, physical Ra and La, Ke, inertia/friction, motor/driver PWM model, motor current limits, university wiring and power supplies, OS/Python dependencies, real-time margins and touchscreen orientation/calibration. This work was deliberately postponed during software integration. It is necessary before claiming final university hardware verification. No physical bench access was available when v2.0 was packaged.
