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
- **Actuator limit:** 8 motors and 8 servos max (R503; last season allowed 10 servos). This robot uses **8 motors** (at the limit) and **4 servos** (2 turret, 2 flower intake). The door servo was removed in Dec 2026: `transfer2` now keeps the slot 1 ball out of the shooter.
- **Match:** 30 s AUTO, 8 s transition, 2:00 TELEOP (10.4). There is no named ENDGAME. The only 60 s marks are G426's limit on NECTAR, which this robot doesn't handle, and the field's 1:00 sound cue, "FLOWER Ownership Unlocked" (Table 9-1). The code has no match timer.

## Hardware summary

| Qty | Part | Device | Configuration name | Hub / port | Notes |
|-----|------|--------|--------------------|------------|-------|
| 4 | Drivetrain | goBILDA 6000 RPM bare motor, 10:105 reduction | `frontLeft`, `frontRight`, `backLeft`, `backRight` | Control Hub motor 0 `frontLeft`, 1 `frontRight`, 2 `backLeft`, 3 `backRight` | Mecanum, 104 mm GripForce wheels |
| 1 | Intake | goBILDA 6000 RPM bare motor, geared to about 4700 RPM | `intake` | TBD | Intake end of the rail, 38.1 mm wheels |
| 2 | Transfer | goBILDA 6000 RPM bare motor; `transfer` through a 20:32 reduction, `transfer2` 1:1 on a 72 mm wheel (the user, Dec 13 2026) | `transfer`, `transfer2` | TBD | Different jobs: `transfer` drives the shooter end of the rail (slots 1-2), 48 mm wheels; `transfer2` is the gate between slot 1 and the shooter (see Transfer). `Transfer.REVERSED`, `REVERSED_2` (true) |
| 1 | Shooter | goBILDA 6000 RPM bare motor, with encoder | `shooter` | TBD | One motor, belted to a 72 mm Rhino wheel (20:20, then 80:83, so the wheel turns at 80/83 of the motor); the speed is read from the motor's own encoder |
| 2 | Turret | Axon servo (model TBD), servo (positional) mode | `turret`, `turret2` | TBD (hub servo ports, 5 V) | Both turn the turret the same direction and get the same position. Limited travel (`Turret.minDeg()` to `maxDeg()`, about -19.4° to +435.5°) |
| 2 | Flower intake | SWYFT Slim servo | `flowerLeft`, `flowerRight` | TBD (hub servo port, 5 V) | Mounted opposite each other, mirrored |
| 2 | Rail break beams | Adafruit 3 mm IR break beam, configured as "Digital Device" | `beamSlot1`, `beamSlot3` | TBD (digital port) | `beamSlot1` at slot 1, `beamSlot3` at slot 3. No beam at slot 2: see Ball path and storage |
| 1 | Hive camera | Limelight 3A, on the turret, tilted up 32° (looks where the shooter aims), on the Control Hub's USB 3.0 port (scanned in as an Ethernet device) | `limelight` | USB 3.0 | Reads the AprilTags under our HIVE's cells to tell which cell is up (`HiveCamera`). Optional: the robot runs without it. Pipeline 0: AprilTag, 36h11, tag size 82.55 mm, no ID filter |
| 1 | Intake break beam | Adafruit 3 mm IR break beam, configured as "Digital Device" | `beamFull` | TBD (digital port) | Slot 4, trips only when all 4 are stored |
| 1 | Localization | goBILDA Pinpoint V2 | `pinpoint` | Control Hub I2C 1 | goBILDA 4-bar odometry pods |

**Motors:** 8 of 8 allowed (R503): 4 drive, intake, 2 transfer, shooter. Adding a motor means taking one out. **Servos:** 4 of 8 allowed (2 turret, 2 flower intake). The configuration names are the constants in `robot/hardware/HardwareNames.java`; the Driver Station configuration must use them exactly.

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
| Pinpoint pod offsets | see Localization (CAD, checked with PinpointTuner) |

## Mechanisms

### Drivetrain
- Mecanum, four goBILDA 6000 RPM bare motors.
- 10:105 reduction (10.5:1), so the wheels run about 571 RPM free speed.
- goBILDA 104 mm GripForce mecanum wheels.
- Free speed is about 3.1 m/s (10.2 ft/s) before losses.

### Localization
goBILDA Pinpoint V2 odometry computer with two goBILDA 4-bar odometry pods.

Pod positions from the turret center, measured off the CAD bottom view (scale 2.37 px/mm, checked against the 420.7 overall length, the 145.4 turret position and the 27 mm wedges). Accurate to a few mm. The bottom view is mirrored, so image right is robot left (PinpointTuner agrees on the signs).

| Pod | Measures | Forward of center | Left of center |
|-----|----------|-------------------|----------------|
| Forward pod (X) | forward motion | -80 mm (-3.16 in.) | +64 mm (+2.54 in.) |
| Strafe pod (Y) | sideways motion | -39 mm (-1.55 in.) | -59 mm (-2.34 in.) |

In goBILDA's Pinpoint terms: X pod offset (forward pod, left positive) = **+2.54 in.**, Y pod offset (strafe pod, forward positive) = **-1.55 in.** These are the values in `Constants.localizerConfig`. Two PinpointTuner runs (Dec 2026, robot turned by hand) gave x +0.96 / y -1.67 and x +2.37 / y -2.04: each matched the CAD within 0.2 in. on one axis, with hand drift spoiling the other, and both confirmed the pod directions (both REVERSED). The CAD values were kept.

### Intake
A goBILDA 6000 RPM bare motor drives the intake end of the shared rail (slots 3 and 4) through gearing that gives about 4700 RPM at the 38.1 mm wheels. That is about 9.4 m/s surface speed at free RPM, matched to the transfer. At its furthest point the intake sits 57.55709 mm past the chassis front (about 31 mm past the wedge tips).

### Transfer
Two goBILDA 6000 RPM bare motors, through a 20:32 reduction, giving 3750 RPM at the 48 mm wheels. That is about 9.4 m/s surface speed at free RPM, matched to the intake. They do different jobs:

- `transfer` drives the shooter end of the shared rail (slots 1 and 2): it collects balls up to slot 1, stops as soon as the slot 1 beam sees the first ball (`Transfer.SEAT_MS` 0, was 150 ms) and sits at 0 (no holding or backward power, Dec 11 2026), feeds a shot and reverses to unjam.
- `transfer2` is the gate between slot 1 and the shooter. It runs forward only while a shot feeds, which pushes the slot 1 ball into the wheel. At every other time after Start it runs backward at a low power, so the ball at slot 1 can't creep into the wheel. It is mounted the other way, so `Transfer.REVERSED_2` is true. It replaced the door servo (removed Dec 2026). Since Dec 13 2026 it can also run closed loop on its own encoder (goBILDA 6000 RPM motor, 1:1, 28 counts per turn, 72 mm wheel; `Transfer.T2_CLOSED_LOOP`, `T2_SHOOT_RPM`, gains `T2_KF`/`T2_KV`/`T2_KP`/`T2_KI`). Its wheel is a Rhino (72 mm) with a Gecko (72 mm) as the counter-roller, 2 mm compression on the ball (the user, Dec 13 2026). Autotune with no balls, Dec 13 2026: 0.30 power gives 294 RPM, 0.45 824, 0.60 1355, 0.75 2098, 0.90 2816.

### Shooter
- One goBILDA 6000 RPM bare motor (`shooter`), belted to the flywheel in two stages since Dec 10 2026: 20:20, then an 80-tooth pulley to an 83-tooth on the wheel shaft, so the wheel turns at 80/83 of the motor. The speed is read from the motor's built-in encoder, and every RPM in the code is motor RPM (3450 is about 3325 at the wheel). With the belt off, the wheel should spin about 10 s from a hand flick; at 2 to 3 s something is pinching the shaft, and it cost 500 RPM of top speed (Dec 10 2026). (The robot CAD draws a 20-tooth pulley on the motor and an 80-tooth on the wheel shaft; that is not what is on the robot.)
- Flywheel: one 72 mm goBILDA 3601 Rhino wheel (2.835 in.), with a metal disc on its shaft for extra weight. The disc is not in the CAD and its size is not measured yet.
- Topspin undershooter: the ball comes up through the turret ring, the flywheel is behind it and a fixed hood in front, so it leaves with topspin. The hood is part of the turret's printed gear piece. It squeezes the ball 0.08 in. (2 mm) against the wheel and ends in a straight 63° ramp.
- Release, from the robot CAD (`undrboyttt.step`, Dec 9 2026; the hood on the robot is printed from it): ball center 11.96 in. above the floor and 0.91 in. ahead of the turret axis along the shot, launch angle 63° above level. Three scored shots fitted with nosnarcfit put the real launch nearer 67° ± 2: not settled, a recorded shot between 30 and 36 in. would settle it. New shooter (CAD `Margtung save me.step`, Dec 12 2026): the hood is a ball-shaped groove around the wheel (ball squeezed 0.06 in.) that ends in a straight tube at 67°; the ball leaves the wheel 12.11 in. above the CAD's z = 0 (taken as the floor, not checked) and 1.24 in. ahead of the turret axis. Everything turning with the flywheel has 2662 g cm² of inertia, so each ball takes about 5 % of the wheel's speed (about 160 RPM at 3200). The CAD draws the motor on a 20:20 belt, 1:1 to the wheel; the first bullet's 80/83 is the old build and is not rechecked.
- POLLEN weighs 25.2 ± 0.2 g (weighed Dec 2026; AndyMark lists 24.9 g).
- Fixed launch angle: the RPM sets the range, from a distance table (`ShotTables.SHOT_RPM`) three rows measured on the field, the rest worked out from a flight model fitted to them. A shot at 28.4 in. (4100) bounced off the rim and out, so the table starts at 30 in. The closest recorded scoring shot is 39.9 in. Since the new shooter (Dec 11 2026) four rows are measured, 35.6 in. at 3925, 42.5 in. at 3200, 47.4 in. at 3250 and 68.1 in. at 3250 (Dec 11 and 12 2026); the old shots are dropped and the table runs 34 to 82 in., the other rows from the model (see `ShotTables`). Copper tape went in the shooter on Dec 12 2026, so the ball gets less spin and friction: only the 47.4 in. row is measured with it (it replaced 48.5 in. at 3100 from the autos' start pose, which now gets about 3245), and the other three need shooting again.
- Full power is expected to be far more than needed, so the shooter should normally run well below its free speed.

### Turret
- Two Axon servos (model TBD) in servo (positional) mode, `turret` and `turret2`, powered at 5 V from the hub. Both turn the turret the same direction and always get the same position (`Turret.TURRET2_OFFSET` lines them up if they fight; turret2 is mounted facing the other way, so `Turret.TURRET2_REVERSED` (true) mirrors its position). `Turret.TURRET1_ON` / `TURRET2_ON` (both true) cut one servo's signal, so the turret can run on the other one alone: in Turret Test to line the two up, and in a match while the pair is being fixed (the `TURRET_SERVO_OFF` warning shows).
- Current: an Axon MINI MK2 stalls at 3.2 A at 4.8 V, more than the hub's 2 A per pair of servo ports. Put the two turret servos on different port pairs, with nothing else on those pairs, or power them through a servo power module. The code reads the two ports: with both on one pair of the same hub, every turret screen shows a "!! Turret" line (`Turret.portProblem()`), and Turret Test's "Turret servos" line shows the ports. Turret Test shows each hub's battery current and 5 V reading ("Hub power", `HubPower`): a current that goes up and stays up while the turret holds still is a servo pushing against something (TUNING_GUIDE step 5). Turret Test's "Hub power" line shows what the hub's servo ports draw together (`HubPower.servoAmps()`), so a servo pushing at its limit can be seen.
- Signal loss: `Turret.TURRET1_ON` / `TURRET2_ON` and INIT only stop a servo's signal; its 5 V stays on. What an Axon does then is a setting in the servo itself (release, hold, or go to its middle; made with the Axon programmer). How ours are set is not recorded (TBD). Both must be set to release, or a servo that is "off" keeps pushing against the other one. The hand test is in TUNING_GUIDE step 5.
- Pulse range: no code sets a PWM range, so the servos get the pulse range of the device type picked for their ports in the Driver Station configuration. `Turret.DEG_PER_POSITION` is measured with that range (Turret Test, raw mode), so changing it means measuring again. Both ports must be the same servo type: with two types the same position is two different angles, and the servos push against each other harder the farther the turret turns (`Turret.pulseRangeProblem()`, on every turret screen).
- Calibration (Turret Test, raw mode). In the code since Dec 12 2026: `CENTER_POSITION` 0.08, `DEG_PER_POSITION` 90 / 0.186, `TURRET2_OFFSET` 0.02 with `TURRET2_REVERSED` true. The last five-point measurement is older (Dec 11 2026, new shooter): `turret` at 0.09 pointed back, 0.27 right, 0.47 out the front, 0.65 left, 0.83 back again (a straight line with 0.462 at the front and 0.186 per 90°, each point within about 4°). On Dec 12 the front was moved to 0.43 and then to 0.08, where that table has the back, and the five were not measured again: measure them (TUNING_GUIDE step 5). `TURRET2_OFFSET` is only right for the way the two servo gears are meshed, so find it again every time the turret has been apart.
- Servo range: above 0.98 the servo misbehaves, so neither servo is sent past `Turret.MAX_SERVO_POSITION` (0.98) or below `MIN_SERVO_POSITION` (0). The travel limits come from that: `Turret.minDeg()` / `maxDeg()`, the angles where both servos stay inside it, about -19.4° to +435.5° (455°, more than a turn, so every aim is reachable; inside the overlap it takes the way nearer to where it is). With the front at 0.08 the limits are 19° right of the front and 75° left of it, where the robot shoots, and an aim that passes a limit swings the turret a full turn the other way round (1.2 s at `TURRET_DEG_PER_SEC` 300). With the front in the middle of the travel they are behind the robot: `Turret.roomAroundFrontDeg()` is 75° now and would be about 227°. With a narrower range, a target in the gap shows `TURRET_LIMIT` until the robot turns. `Turret.FREE_MIN_POSITION` / `FREE_MAX_POSITION` (0 and 1: no limit) keep `turret` out of a tight end of the travel, one end each (the servo range above cuts both ends at once, since turret2 is mirrored).
- Center of rotation is the center of the chassis (wedges excluded).
- No sensor: the absolute encoder came off (Dec 2026). The code estimates the turret angle from what it sent the servos and how fast they turn it (`Turret.TURRET_DEG_PER_SEC`).

### Flower intake
- Two SWYFT Slim servos mounted opposite each other, so they turn in mirrored directions.
- Two positions: up (stowed) and down. Servo ranges are tuned on the robot.
- When down, it touches the ground 129.88894 mm past the front of the chassis (not the wedges), and the robot drives into a FLOWER's bottom Retrieval Opening to pull POLLEN out.

## Ball path and storage

All storage is one straight linear rail with wheels. It holds 4 POLLEN in a single line. The intake motor drives the intake end of the rail and `transfer` drives the shooter end and `transfer2` is the gate before the shooter. The wheel sizes differ (38.1 mm intake, 48 mm transfer), but each motor is geared so both ends run at about the same surface speed (about 9.4 m/s at free RPM), so balls move along the rail without bunching or gapping.

```
 FLOWER / floor
       │
       ▼
 [flower intake] ──> ┌───────────── linear rail ─────────────┐ ──> |transfer2| ──> [shooter] ──> HIVE CELL
   2 servos          │ slot 4    slot 3  │  slot 2    slot 1 │    gate motor    1 motor
                     │   intake motor    │  transfer motor   │
                     └───────────────────────────────────────┘
                  beams at slots 4, 3          beam at slot 1
```

Storage holds 4 POLLEN max (the G407 limit). Slots are numbered from the shooter end back toward the intake:

| Slot | Location | Driven by | Sensor |
|------|----------|-----------|--------|
| 1 | Against `transfer2` (first ball to shoot) | `transfer` motor, held back by `transfer2` | Beam `beamSlot1` |
| 2 | Behind slot 1, toward the intake | `transfer` motor | None |
| 3 | Behind slot 2 | Intake motor | Beam `beamSlot3` |
| 4 | Intake end of the rail | Intake motor | Beam `beamFull` (trips and stays tripped only when all 4 are stored) |

Break beams are Adafruit 3 mm IR break beam sensors (separate emitter and receiver). The receiver output is open collector and connects to a hub digital port; each is a "Digital Device" in the Driver Station configuration. A blocked beam reads low, checked on the robot in Breakbeam + Encoder Test (`Storage.BLOCKED_READS_LOW` = true). Breakbeam + Encoder Test (moves nothing, needs only the beams) and Continuous Test show each beam live, in ball-travel order (slot 4, 3, 1), and "not configured" for one missing from the configuration; Breakbeam + Encoder Test also counts blocks and times them, for checking by hand.

What three beams can tell: while collecting, balls stack from slot 1, so 0 balls blocks no beam, 1 or 2 block only slot 1 (they look the same), 3 block slots 1 and 3, and 4 block all three. `Storage` shows the count as 0, 1-2, 2-3 or 4. A ball resting at slot 2 with slot 1 clear (only while the rail is stopped) is not seen at all. A TeleOp burst needs a ball at slot 1 (`Storage.slot1Occupied()`), see `RUNDOWN.md`.

## Open hardware details (TBD)

- Hub and port assignment for every device
- Exact intake gear ratio (about 4700 RPM at the wheel)
- Turret Axon servo model (its stall current, see Turret)
- Turret servo model (the calibration and safe range are measured, see Turret above)
