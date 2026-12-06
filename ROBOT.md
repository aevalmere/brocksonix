# Robot: BIOBUZZ 2026-2027

Hardware reference for the team robot. Update it when the robot changes.

Items marked **TBD** are not decided or not yet measured. All dimensions are in mm unless noted.

## Game context (BIOBUZZ)

What matters for this robot, from the Competition Manual, version TU04 (2026-10-08). The field sizes were read in Section 9 at TU03 and checked against the official field CAD.

- **Scoring element:** POLLEN. Yellow polyethylene balls, about 2.8 in. (7.1 cm), not perfectly round, and sizes vary (9.8). This robot handles **POLLEN only** and does not handle NECTAR (3.6 in. red/blue balls).
- **Possession limit:** a robot may not control more than 4 scoring elements at once (G407). This robot stores at most 4, so it is at the limit by design.
- **Preload:** each robot starts the match touching 4 POLLEN (10.3.4).
- **HIVE:** in the center of the field. Each alliance's HIVE has 2 CELLS on a pivot 43.95 in. above the tiles. The upward-facing CELL opening is about 20 in. wide by 14 in. tall by 12 in. deep, with its bottom 53.5 in. and its top 65.6 in. above the tiles (Figure 9-10). The HIVE tips during the match, so which of the 2 CELLS faces up changes. Launching enough POLLEN into it tips the HIVE (20 pts in AUTO or TELEOP). Each CELL has a 4-tag AprilTag cluster (36h11, 3.25 in.) on its underside, facing down (9.6, 9.9).
- **FLOWERS:** 4 total, mounted on the perimeter wall, each staged with 4 POLLEN. POLLEN may only be removed through the Retrieval Opening at the bottom, about 3.55 in. tall by 3.57 in. deep (9.7, G418). Driving into a FLOWER and touching the POLLEN inside is allowed.
- **GARDEN:** 4 POLLEN staged in a line from each alliance's corner, touching the wall (red: the audience wall) (10.3.1).
- **Field:** the code uses Pedro Visualizer's 141.5 x 141.5 in., so visualizer points copy 1:1. The official field CAD is 141.17 in. between the wall rails, and the manual says about 144 (9.2). Below this robot's 12.74 in. height, the only things on the field are the HIVE frame's foot bars and legs and the 4 FLOWERS, including the brackets that hold them on top of the wall (11.44 to 11.84 in. up). Positions are in `TELEOP_PLAN.md`, "Field coordinates".
- **Size:** 18 x 18 x 18 in. (457 mm cube) at the start (R102). Once the match starts, it may expand to 18 x 24 in. (457 x 610 mm) and 29 in. (737 mm) tall, and the limit must be mechanical, not software (R105).
- **Actuator limit:** 8 motors and 8 servos max (R503; last season allowed 10 servos). This robot uses **8 motors** (at the limit) and **4 servos** (5 with the coax hood). We count the turret's CR servo as a servo.
- **Match:** 30 s AUTO, 8 s transition, 2:00 TELEOP (10.4). There is no named ENDGAME. The only 60 s marks are G426's limit on NECTAR, which this robot doesn't handle, and the field's 1:00 sound cue, "FLOWER Ownership Unlocked" (Table 9-1). The code has no match timer.

## Hardware summary

| Qty | Part | Device | Configuration name | Hub / port | Notes |
|-----|------|--------|--------------------|------------|-------|
| 4 | Drivetrain | goBILDA 6000 RPM bare motor, 10:105 reduction | `frontLeft`, `frontRight`, `backLeft`, `backRight` | Control Hub motor 0 `frontLeft`, 1 `frontRight`, 2 `backLeft`, 3 `backRight` | Mecanum, 104 mm GripForce wheels |
| 1 | Intake | goBILDA 6000 RPM bare motor, geared to about 4700 RPM | `intake` | TBD | Intake end of the rail, 38.1 mm wheels |
| 1 | Transfer | goBILDA 6000 RPM bare motor, 20:32 reduction | `transfer` | TBD | Door end of the rail, 48 mm wheels |
| 2 | Shooter | goBILDA 6000 RPM bare motor, with encoder | `shooterLeft`, `shooterRight` | TBD | Mechanically coupled, mounted opposite each other. The speed is read from `shooterLeft`'s encoder port |
| 1 | Turret | Axon servo (model TBD), CR mode | `turret` | TBD (hub servo port, 5 V) | Infinite rotation, 1:2 gearing (turret turns 2x per servo turn) |
| 1 | Turret encoder | East Loop Components ELC Encoder V2 | `turretEncoder` | TBD (analog port) | On the turret; analog absolute output used |
| 2 | Flower intake | SWYFT Slim servo | `flowerLeft`, `flowerRight` | TBD (hub servo port, 5 V) | Mounted opposite each other, mirrored |
| 1 | Door | SWYFT Slim servo | `door` | TBD (hub servo port, 5 V) | End of the rail, before the shooter. `Door.USE_CR` (off) switches the code to a CR servo run on time, for later (configure `door` as a Continuous Rotation Servo then) |
| 1 | Coax hood drive (optional) | CR servo, type TBD | `coax` | TBD (hub servo port, 5 V) | Turns a shaft through the turret that drives the hood (`CoaxHood`). Spinning with the turret servo keeps the hood still; spinning alone moves the hood. 74° of hood encoder travel from closed to open; the drive slips at the top. The robot runs without it |
| 1 | Hood encoder (coax turret) | Absolute encoder, analog output | `hoodEncoder` | TBD (analog port) | Tracks the hood by change (`HoodEncoder`, `CoaxHood`). Needed with `coax` |
| 2 | Rail break beams | Adafruit 3 mm IR break beam, configured as "Digital Device" | `beamSlot1`, `beamSlot3` | TBD (digital port) | `beamSlot1` at slot 1, `beamSlot3` at slot 3. No beam at slot 2: see Ball path and storage |
| 1 | Intake break beam | Adafruit 3 mm IR break beam, configured as "Digital Device" | `beamFull` | TBD (digital port) | Slot 4, trips only when all 4 are stored |
| 1 | Localization | goBILDA Pinpoint V2 | `pinpoint` | Control Hub I2C 1 | goBILDA 4-bar odometry pods |

**Motors:** 8 of 8 allowed (R503): 4 drive, intake, transfer, 2 shooter. Adding a motor means taking one out. **Servos:** 4 of 8 allowed (turret, door, 2 flower intake), 5 of 8 with the coax hood. The configuration names are the constants in `robot/hardware/HardwareNames.java`; the Driver Station configuration must use them exactly.

## Control system

- REV Control Hub plus REV Expansion Hub.
- All servos run straight off hub servo ports at 5 V. There is no servo power module.
- Port assignments: the drive motors and the Pinpoint are set (Pinpoint on I2C bus 1, since bus 0 is shared with the hub's own IMU). The rest are TBD.
- At events, only the Driver Station app may send data over the robot's Wi-Fi, so Panels stays off for the whole event (R704.D). How to check: `TUNING_GUIDE.md`, step 10.

## Dimensions

| Measurement | Value |
|-------------|-------|
| Height (CAD) | 323.5 (12.73597 in.), `FieldZones.ROBOT_HEIGHT` |
| Chassis width | 280 (CAD bottom view measures about 298 across the outer frame rails; check which one touches a wall) |
| Intake width | Same as the chassis, so it picks up POLLEN against a wall |
| Chassis length, including wedges | 318 |
| Wedge length (front only) | 27.19241 |
| Chassis length, without wedges | 290.80759 |
| Intake reach past the chassis front (CAD shows it is measured from the chassis front, not the wedge tips; about 31 past the wedge tips) | 57.55709 |
| Flower intake touchdown point past the front of the chassis (not the wedges) | 129.88894 |
| Turret position | Center of the chassis, wedges excluded: 145.4 behind the chassis front, 172.6 behind the wedge tips |
| Intake front to turret center (CAD) | about 203 |
| Flower intake touchdown to turret center | 275.3 |
| Overall length, flower intake down | 420.7 (limit 610) |
| Pinpoint pod offsets | see Localization (CAD estimate) |

## Mechanisms

### Drivetrain
- Mecanum, four goBILDA 6000 RPM bare motors.
- 10:105 reduction (10.5:1), so the wheels run about 571 RPM free speed.
- goBILDA 104 mm GripForce mecanum wheels.
- Free speed is about 3.1 m/s (10.2 ft/s) before losses.

### Localization
goBILDA Pinpoint V2 odometry computer with two goBILDA 4-bar odometry pods.

Pod positions from the turret center, measured off the CAD bottom view (scale 2.37 px/mm, checked against the 420.7 overall length, the 145.4 turret position and the 27 mm wedges). Accurate to a few mm. The bottom view is mirrored, so image right is robot left; if the CAD view wasn't mirrored, flip the left/right signs.

| Pod | Measures | Forward of center | Left of center |
|-----|----------|-------------------|----------------|
| Forward pod (X) | forward motion | -80 mm (-3.16 in.) | +64 mm (+2.54 in.) |
| Strafe pod (Y) | sideways motion | -39 mm (-1.55 in.) | -59 mm (-2.34 in.) |

In goBILDA's Pinpoint terms: X pod offset (forward pod, left positive) = **+2.54 in.**, Y pod offset (strafe pod, forward positive) = **-1.55 in.** Confirm with the PinpointTuner.

### Intake
A goBILDA 6000 RPM bare motor drives the intake end of the shared rail (slots 3 and 4) through gearing that gives about 4700 RPM at the 38.1 mm wheels. That is about 9.4 m/s surface speed at free RPM, matched to the transfer. At its furthest point the intake sits 57.55709 mm past the chassis front (about 31 mm past the wedge tips).

### Transfer
A goBILDA 6000 RPM bare motor drives the door end of the shared rail (slots 1 and 2) through a 20:32 reduction, giving 3750 RPM at the 48 mm wheels. That is about 9.4 m/s surface speed at free RPM, matched to the intake. It pushes balls into the shooter when the door opens.

### Door
SWYFT Slim servo at the end of the rail. Closed, it stops the slot 1 ball from reaching the shooter. Open, it lets balls feed into the shooter. Servo range is tuned on the robot.

### Shooter
- Two goBILDA 6000 RPM bare motors, mechanically coupled and mounted opposite each other, which is why they spin in opposite directions. Both have encoders.
- Two 72 mm shooter wheels, driven 1:1 (6000 RPM at most, about 22.6 m/s surface speed). The ball leaves at about 73% of that (`ShotTables.COAX_EXIT_SPEED`, worked out from the measured static-hood shots).
- 48 mm counter-roller geared off the same two motors to 9000 RPM (about 22.6 m/s surface speed, same as the wheel).
- Fixed launch angle for now (static hood). The coax hood pivots around the flywheel axle and is driven through the turret by a CR servo (`coax`, see Turret and the device table), so the launch angle can change. The code supports both: `Robot.HOOD` picks STATIC or COAX. Passing (firing from the wrong half, see `TELEOP_PLAN.md`) works with either hood.
- Full power is expected to be far more than needed, so the shooter should normally run well below its free speed.

### Turret
- Axon servo (model TBD) in continuous rotation (CR) mode, powered at 5 V from the hub.
- Current: an Axon MINI MK2 stalls at 3.2 A at 4.8 V, more than the hub's 2 A per pair of servo ports. Don't put another servo on the same port pair as the turret servo, or power it through a servo power module.
- Pulse range: no code sets a PWM range, so the turret servo gets the pulse range of the device type picked for its port in the Driver Station configuration. If the Axon's CR mode uses a narrower range than that port sends, the turret reaches full speed well before full power, and part of `Turret.MAX_POWER` (0.8) does nothing. Check in Turret Test manual mode (the stick is capped at `MAX_POWER` there too): if the turret stops getting faster past about half stick, check the configuration's device type and the Axon's own settings.
- 1:2 gearing: the turret turns 2 revolutions for every 1 servo revolution (geared up, not down).
- Rotation is infinite, so there are no hard stops and no cable wind-up limit.
- Center of rotation is the center of the chassis (wedges excluded).
- An East Loop Components ELC Encoder V2 sits on the turret and reads the turret's own angle, not the servo's. It has two outputs on one JST-PH 4-pin connector:
  - an absolute angle as analog voltage, 0 to 3.3 V
  - quadrature at 4000 CPR
- Only the analog output is wired, to a hub analog port. It gives the turret's absolute angle at power-on with no homing step, and that holds even though the turret rotates infinitely.

### Flower intake
- Two SWYFT Slim servos mounted opposite each other, so they turn in mirrored directions.
- Two positions: up (stowed) and down. Servo ranges are tuned on the robot.
- When down, it touches the ground 129.88894 mm past the front of the chassis (not the wedges), and the robot drives into a FLOWER's bottom Retrieval Opening to pull POLLEN out.

## Ball path and storage

All storage is one straight linear rail with wheels. It holds 4 POLLEN in a single line. The intake motor drives the intake end of the rail and the transfer motor drives the door end. The wheel sizes differ (38.1 mm intake, 48 mm transfer), but each motor is geared so both ends run at about the same surface speed (about 9.4 m/s at free RPM), so balls move along the rail without bunching or gapping.

```
 FLOWER / floor
       │
       ▼
 [flower intake] ──> ┌───────────── linear rail ─────────────┐ ──> |door| ──> [shooter] ──> HIVE CELL
   2 servos          │ slot 4    slot 3  │  slot 2    slot 1 │      servo     2 motors
                     │   intake motor    │  transfer motor   │
                     └───────────────────────────────────────┘
                  beams at slots 4, 3          beam at slot 1
```

Storage holds 4 POLLEN max (the G407 limit). Slots are numbered from the door back toward the intake:

| Slot | Location | Driven by | Sensor |
|------|----------|-----------|--------|
| 1 | Against the closed door (first ball to shoot) | Transfer motor | Beam `beamSlot1` |
| 2 | Behind slot 1, toward the intake | Transfer motor | None |
| 3 | Behind slot 2 | Intake motor | Beam `beamSlot3` |
| 4 | Intake end of the rail | Intake motor | Beam `beamFull` (trips and stays tripped only when all 4 are stored) |

Break beams are Adafruit 3 mm IR break beam sensors (separate emitter and receiver). The receiver output is open collector and connects to a hub digital port; each is a "Digital Device" in the Driver Station configuration. A blocked beam reads low, checked on the robot in Breakbeam Test (`Storage.BLOCKED_READS_LOW` = true). Breakbeam Test (moves nothing, needs only the beams) and Continuous Test show each beam live, in ball-travel order (slot 4, 3, 1), and "not configured" for one missing from the configuration; Breakbeam Test also counts blocks and times them, for checking by hand.

What three beams can tell: while collecting, balls stack from the door, so 0 balls blocks no beam, 1 or 2 block only slot 1 (they look the same), 3 block slots 1 and 3, and 4 block all three. `Storage` shows the count as 0, 1-2, 2-3 or 4. A ball resting at slot 2 with slot 1 clear (only while the rail is stopped) is not seen at all. A TeleOp burst needs a ball at slot 1 (`Storage.slot1Occupied()`), see `RUNDOWN.md`.

## Open hardware details (TBD)

- Hub and port assignment for every device
- Exact intake gear ratio (about 4700 RPM at the wheel)
- Pinpoint pod mounting offsets
- Coax hood CR servo type
- Turret Axon servo model (its stall current and CR pulse range, see Turret)
