# Two-wheel self-balancing robot

[Wiring schematic](electrical/BalancingRobot.pdf) · [Chassis drawing](mechanical/Chassis.pdf) · [Hand-cut guide](mechanical/Hand-Cut-Chassis.pdf)

This prototype aims to keep a two-wheel chassis upright by adjusting wheel motion in response to measured tilt. The design pairs a TI Tiva C TM4C123G LaunchPad with an MPU6050 inertial sensor, a DRV8833 Mini dual motor driver and two N20 gearmotors with 43 mm wheels.

**Status** — Hardware design in progress. This snapshot contains the wiring and mechanical designs. It includes no control firmware, bench measurements or demonstration of closed-loop balance.

## Explore the design

- **Electrical** — Open [BalancingRobot.PrjPcb](electrical/BalancingRobot.PrjPcb) in Altium Designer alongside its SchDoc. The [pin table](electrical/Connections.csv) maps each module connection. See the [Rev A notes](electrical/README.txt) for validation limits, proposed components and open pins. The DRV8833 Mini EEP and ULT pads remain unverified and disconnected in this revision.
- **Mechanical** — The [frame](mechanical/Acrylic-frame.step) uses three acrylic decks. The [placement model](mechanical/Placement-envelopes.step) shows component clearances. The [drive](mechanical/Drive.dxf), [power](mechanical/Power.dxf) and [control](mechanical/Control.dxf) drawings describe the individual plates. The hand-cut guide is an alternative fabrication plan.
- **Planning** — The [original parts budget](planning/Original-BOM.xlsx) records early purchasing assumptions. It predates the current wheel and power design and is not an as-built parts list.

## Evidence to add

- [ ] Check the schematic against the assembled boards and record any pin changes.
- [ ] Add the CCS project and build instructions, including the TivaWare version.
- [ ] Capture an IMU tilt trace and compare commanded and observed direction for each motor.
- [ ] Document the controller, sampling rate and gains alongside repeatable balance trials and a video.
