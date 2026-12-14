# Robot rundown: TeleOp and auto commands

How the robot code runs. Part 2 follows Main TeleOp one loop at a time. Part 3 lists every command an autonomous can use. File paths are under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. Code is named by class and method (`Robot.update()`), never by line number, since line numbers change with every edit: search the file for the name. Buttons and warnings are in `TELEOP_PLAN.md`.

## 1. Overview

OpModes don't decide anything. Main TeleOp turns buttons into requests on `Robot`, like `robot.shootHeld = pad.right_bumper`. An auto schedules Ivy commands that set the same requests and wait on what `Robot` reports. `Robot.update()` runs once per loop and decides the rest: where the turret points, how fast the wheel spins, what the rail does and when `transfer2` feeds a ball into the shooter. TeleOp and auto share one brain, so a fix to aiming or firing helps both.

## 2. How TeleOp runs

### 2a. INIT

`MainTeleOp.runOpMode()` (`opmodes/teleop/MainTeleOp.java`), from the top:

1. `Scheduler.reset()` clears Ivy commands left over from the last OpMode.
2. `new Robot(hardwareMap)` builds the Pedro `Follower` with `Constants.create` (it throws a clear error while that still returns null), then every subsystem. Constructors only look up hardware and set motor modes, through `MotorSetup.configure`, which skips a mode or brake setting the hub already has (a mode change can tick the motor). Pedro's `Mecanum` still sets the drive motors itself. No motor power or servo position is sent in INIT (G304.H, G403).
3. `new Feedback(gamepad1, gamepad2)`: the warning and full-storage rumbles and the light go to driver 1, and the relocalize buzz goes to both.
4. `new AllianceSelector(gamepad1, gamepad2)` calls `RobotState.forgetIfStale()`: with no pose saved in the last 60 s (`RobotState.MAX_SAVED_AGE_SEC`), the alliance from an old match goes back to the default, blue (`RobotState.DEFAULT_ALLIANCE`). The init screen shows `Alliance: BLUE (default) - D-pad up to switch` (or `(kept from auto)`) until someone switches it.
5. The init loop (`while (opModeInInit())`). `allianceSelector.update(screen)` switches the alliance on a press (buttons and lights: `TELEOP_PLAN.md`, Init). Switching drops the saved pose, since it is in the other alliance's frame (the init loop checks `RobotState.alliance` against the saved one, and `RobotState.setAlliance` drops it too). The screen says whether a saved pose will be used.

At Start, right after the init loop:

- `gamepad1.resetEdgeDetection()` and `gamepad2.resetEdgeDetection()` throw away presses made in INIT. A `...WasPressed()` call remembers a press until it is read, and most buttons aren't read in INIT. Without the reset, a thumb resting on driver 1's LB during INIT would toggle the intake in the first loop, and one on driver 2's D-pad down would relocalize.
- Saved pose from auto: `robot.setPose(savedPose, true)`. The pose is trusted.
- No saved pose: the pose is set to the near right corner with the intake facing the driver (`Corner.NEAR_RIGHT`), untrusted. Field-centric driving uses that heading right away. Nothing fires until driver 2 relocalizes.
- No alliance (only if something cleared the blue default): no pose is set at all.

Panels: telemetry goes to the Driver Station and Panels at once (the `JoinedTelemetry` made at the top of `runOpMode()`). Every `public static` field in a `@Configurable` class can be changed live from Panels in practice. Panels is not allowed at events (R704.D): `PanelsSettings.EVENT_BUILD = true` keeps it off.

### 2b. The loop

The `while (opModeIsActive())` loop in `runOpMode()`, in code order. Which button does what is in `TELEOP_PLAN.md`; this table follows the code.

| # | Code | What it does |
|---|---|---|
| 1 | `driverOne(gamepad1)` | Sticks go to `robot.drive.drive(...)`, field-centric for `RobotState.alliance` (blue unless switched in init). The sticks are negated first, since a stick pushed up reads -1. Every loop it sets `robot.shootHeld` (RB) and `robot.unjamHeld` (LT, past `TRIGGER_THRESHOLD`) from the buttons. An LB press calls `robot.flowerIntake.toggle()`, the only thing that moves the flower intake in TeleOp. A Triangle press flips `robot.zoneFire`. Those are all of driver 1's buttons. |
| 2 | `driverTwo(gamepad2, loopSec)` | No up cell button (`robot.upCell` stays null, so the robot shoots at the cell on its own half). Four buttons call `robot.relocalize(Corner)` (D-pad down `NEAR_LEFT`, D-pad up `FAR_LEFT`, Cross `NEAR_RIGHT`, Triangle `FAR_RIGHT`) and two call `robot.relocalizeHeading(leftWall)` (D-pad left, Circle). Each one that ran calls `feedback.relocalized()`. The trims are rates: the stick (zero inside `TRIM_STICK_DEADBAND`) times the rate times the loop time, counted as at most 0.1 s. Left stick X: `robot.turret.addTrim` at `TURRET_TRIM_RATE_DEG_PER_SEC`. Right stick Y: `robot.shooter.addTrim` at `RPM_TRIM_RATE_PER_SEC`. |
| 3 | `Scheduler.execute()` | Runs Ivy commands. TeleOp schedules none yet; the call is there so one-button macros can be added. A macro that sets `shootHeld` or `unjamHeld` must be OR-ed into `driverOne`, or the button overwrites it next loop. |
| 4 | `robot.update()` | Reads sensors, decides, writes hardware. See 2c. |
| 5 | `feedback.update(robot.storage, robot.warnings())` | Rumble for new warnings and full storage, light for the ball count, and the relocalize pulse on driver 1 (once no warning buzz is playing). |
| 6 | Telemetry | Warnings, the Goal, Zone fire and Move shot lines (`robot.goalStatus()`, `robot.zoneFireStatus()`, `robot.moveShotStatus()`: ON, HOLDING FIRE with the reason, or OFF when `ShotSolver.LEAD` is false) and loop time, plus everything when `FULL_TELEMETRY` is true, with the shooting zone drawn on the Panels field page. With it false, only every `TELEMETRY_INTERVAL_MS` (200 ms). |

Not in this list: the bulk-read clear and the battery reading. `Robot.update()` clears the bulk cache at its top, and `VoltageCache` re-reads the battery at most every 250 ms, when the shooter asks for `compensation()`. A read that fails comes back as 0 V: it is thrown away and the last good reading stays.

Drive powers: `driverOne` only tells the `Follower` what to do (`follower.manual`, or hold). `Drive.drive` turns the driver's view into the field's with `Drive.driverToField`, the same rotation Drive Test uses in field-centric mode. The `Follower` writes the drive motors in `drive.update()`, inside `robot.update()`. With the sticks let go, `Drive.drive` calls Pedro's `ManualDrive.driveOrHold`, which holds position once the robot is under `HOLD_BELOW_SPEED`, so a defender can't push it off a shot. `PREDICTIVE_HOLD` (off) would instead lock at once onto the pose plus Foresight's braking prediction (`getBrakeDisplacement`), at most `MAX_PREDICTED_STOP_IN` away; on the robot it lurched back, since the brake numbers mispredict the stop. While driving with the turn stick centered, `Drive.drive` holds the heading instead of passing a zero turn: once the robot turns slower than `HOLD_HEADING_BELOW_DEG_PER_SEC` it remembers the heading and steers back to it (`Drive.headingHoldTurn`, a PD on the heading error, the short way round). Touching the turn stick, letting go of every stick (the pose hold takes over) or relocalizing drops it. A robot that drives the wrong way gets its motor directions fixed in `Constants.drivetrainConfig`, never its stick signs: Main TeleOp, Drive Test and Intake Test all negate the sticks the same way.

Pose: the `Follower` reads the Pinpoint through `pedro/GuardedLocalizer`, which `Constants.create()` wraps around Pedro's `PinpointLocalizer`. After each Pinpoint read it drops a frame that can't be real and keeps the last good pose and velocity instead: a jump farther than `MAX_SPEED_IN_PER_SEC` (150) times the time since the last good frame plus `JUMP_SLACK_IN` (4), or exactly (0, 0, 0) more than `JUMP_SLACK_IN` from the last good pose. On Dec 10 2026, after a 121 ms loop stall, the Pinpoint read (0, 0, 0) for two loops and the pose hold drove the robot 35 in. toward the field origin. A NaN pose passes through unchanged, since the code downstream already treats NaN as "don't aim, don't move". Every `setPose` (start pose, relocalize) goes straight through and becomes the new good pose. After `MAX_REJECTED_LOOPS` (10) dropped frames in a row it accepts what the Pinpoint says, so a real reset can't freeze the pose. `GUARD_ON` turns it off. When it has dropped any, `Drive.addTelemetry` shows `Pinpoint: N bad frames dropped`.

### 2c. Inside `Robot.update()`

`Robot.update()` in `robot/Robot.java`, top to bottom. Read first, decide, write last, so every decision uses this loop's readings.

1. **Read**: `bulkReads.clear()`, `drive.update()` (odometry in, drive motors out), `storage.update()` (beams), `shooter.readSensors()` (wheel RPM), `turret.readSensors()` (moves the turret's angle estimate toward where the servos were sent, at `TURRET_DEG_PER_SEC`; there is no turret sensor). Then, with a pose that isn't NaN, `drivePredictor.update(powers, heading, dt)`: the model of where the sticks are taking the robot (see "How a moving shot is aimed", below). It runs every loop, aiming or not, so it is already running when a shot is solved. With no `drive.manualPowers()` (auto) it is fed zero powers and isn't used.
2. **Half and aim mode**: the robot's half is `Field.cellForSide(pose.y(), half)`, with a 6 in. band so it doesn't flicker. A NaN pose keeps the last half, and the first one is the cell the last OpMode aimed at (`RobotState.targetCell`). Then `Robot.decideAimMode(upCell, half, FireControl.PASS_ENABLED)`: SHOOT with no up cell or on the up cell's half, PASS on the other half, NONE there with passing off. This runs every loop, fire held or not, so the wheel already spins for the shot or the pass.
3. **Zone and fire**: `inZone` is true with an alliance, a good pose and any part of the robot's outline overlapping `ShootingZone` (`Robot.shootingZoneCell()`: the up cell, else the half's cell). Fire is wanted when `shootHeld` is set, or `zoneFire` is on with `inZone` and `canFire()`. `FireControl` is asked for the aim mode if fire is wanted, else NONE.
4. **Aim**: `solve(pose, aimMode)` gives null with no alliance, a NaN or infinite number in the pose or velocity (`Robot.isBad`), or aim mode NONE. PASS aims at `Field.passTarget(alliance, half)`. SHOOT aims at the cell on the robot's half, saves it in `RobotState.targetCell` and calls `ShotSolver.solveShot(pose, velocity, cell, predictor)`, where the predictor is `drivePredictor` in TeleOp (`drive.manualPowers()` was set this loop) and null in auto, which has no sticks. PASS is the plain aim at the pass target, with no lead, no prediction and no motion gate. Either way it solves the turret angle, RPM, feed power and in-range. SHOOT also gives whether the aim is steady (`ShotSolution.steady`).
5. **Last good aim**: no aim in the middle of a burst keeps the last RPM, turret angle and feed power, so a ball already fed isn't ruined. No aim and no burst: turret target 0. The wheel keeps the last aim's RPM (`ShotTables.IDLE_RPM`, 2200, before the first aim).
6. **Targets**: turret to the aim angle. In TeleOp (`drive.manualPowers()` was set this loop) and with an aim, `TurnPredictor.aim()` leads it by the turn the driver just asked for, unless `ShotSolver.PREDICT` is on and the aim is a shot: then the aim already comes from the predicted heading (`DrivePredictor`) and it isn't led twice. A pass is never predicted, so a TeleOp pass keeps `TurnPredictor`'s lead; the predictor itself is updated at the top of `update()`, from the powers read before `drive.update()` clears them. Wheel to the aim RPM, or with no aim the last aim's RPM, or `ShotTables.IDLE_RPM` before any aim. It spins from the first loop after Start to the end of the OpMode, empty storage or not, because the flywheel is heavy and slow to spin up; only the watchdog (`SHOOTER_OFF`) stops it. Auto has two exceptions, both set by `TeamZenithRobot` (3f): with `aimFrom` set the aim is solved from that pose instead of the robot's (`ShotSolver.solveStill`: the plain shot from there, with the motion estimates left alone), and nothing fires; with `wheelOff` there is no aim, the wheel target is 0 and the turret stays put. In Remote Tune only, `wheelOverride` (the laptop's open-loop power or exact RPM) then replaces the wheel target, and nothing fires while it is set.
7. **Ready**:
   - `aimed()`: an aim that is in range, `canFire()` (alliance and trusted pose), and `turret.onTarget()` (the turret's estimated angle within `ON_TARGET_DEG`, 3°, and the aim inside `Turret.minDeg()` to `maxDeg()`), and steady (`aim.steady`: the robot isn't moving too hard for the shot to score, the motion gate below). Not steady is the same as the turret being off target: nothing starts feeding, and a burst already going pauses its rail.
   - The wheel: `shooter.atSpeed()` (within `RPM_TOLERANCE`, 90).
   - Enough balls: in TeleOp a ball at slot 1 (`storage.slot1Occupied()`), so 1 is enough: the beams (slots 1, 3, 4) can't tell 1 stacked ball from 2, and waiting for 2 would mean waiting for 3. With `singleBallBursts` on (auto): any ball a beam sees (`!storage.isEmpty()`).
8. **Fire**: `fireControl.update(...)`.
9. **Intake and transfer**, first match wins, the same call on both: `unjamHeld` runs them backwards (`reverse()`). `quiet` (auto, done shooting or parking): `transfer` and `transfer2` off, the intake still collecting. Feeding runs them at the aim's feed power (`feed(...)`), and `transfer2` forward into the shooter. A burst going but waiting or paused, or `intakePaused` (Remote Tune only): stopped (`stop()`; the rail holds balls back). Otherwise they collect (`intake.collect(storage.slot1Occupied(), storage.isFull())`: `COLLECT_POWER` 0.8, `LOADED_POWER` 1.0 once a ball is at slot 1, 0 when full; `transfer.collect(storage.slot1Occupied())`: up to slot 1 at `COLLECT_POWER`, on for `SEAT_MS` after the beam sees the ball, then 0). Every branch but feeding runs `transfer2` backward at `Transfer.TRANSFER2_IDLE_POWER`, so a ball at slot 1 can't creep into the wheel.
10. **Write**: `flowerIntake.update()`, `shooter.update()`, `turret.update()` (picks the angle inside the limits and writes both turret servos). `Robot` doesn't pick the flower intake's position, even with storage full: it writes what LB or an auto command last set.
11. **Record**: with `Robot.LOG_MOVE_SHOTS` on, one row goes into the `MoveShotLog` (`robot/shot/`): pose, velocity, the stick powers sent (turn, forward, strafe), the cell and aim this loop used (`ShotSolver.lastLaunchVelocity()` for the lead), the motion gate's miss in inches and whether it held fire, the turret command and estimate, the wheel, feeding, `shotsFired()`, and driver 2's mark from `Robot.markShot` (Move Shot Tune). Arrays made once, no file IO. The auto path-only mode (`driveOnly`) records nothing.
12. **Save**: the pose goes to `RobotState` only if trusted and not NaN. `RobotState.savePose` also refuses a pose the robot can't be at (`RobotState.possible`: off the field or closer than 2 in. to a wall, like the (0, 0, 0) a reset Pinpoint reads) and keeps the last good one.

**How a moving shot is aimed** (`robot/shot/ShotSolver.java`; its class comment has the details). It works in four layers, and `LEAD`, `PREDICT` and `MOTION_GATE` (on in the code since Dec 13 2026, not run on the robot yet) each have a switch.

1. **Plain shot.** Turret at the cell, RPM from the distance (`ShotTables.SHOT_RPM`). A robot that stands still (slower than `STILL_SPEED`, 2.5 in/s, and turning slower than `STILL_TURN_DEG_PER_SEC`, 15) gets exactly this, because a standing robot's velocity reading is noise (its turn rate read up to 40 deg/s in our Dec 10 2026 logs). The turn rate is also smoothed first (`TURN_RATE_FILTER`), and after more than 0.25 s without a shot solve (a pass, auto's preset, a bad pose) the smoothing and any hold start again.
2. **Virtual goal (`LEAD`).** A ball keeps the robot's velocity, so it drifts velocity x flight time while it flies. The turret aims at the virtual goal, the real goal moved back by that drift, and the distance to it picks the RPM and the feed power. Moving the goal changes the distance, which changes the flight time, so it repeats `LEAD_ITERATIONS` (3) times. `FLIGHT_TIME_SCALE` stretches every flight time at once.
3. **Two moments (`PREDICT`).** The ball leaves a little after this loop, and the turret needs time to get to a new angle. So two moments are solved, each whole with its own pose, velocity and virtual goal: the release, `RELEASE_LATENCY_SEC` (0.03 s, about one loop) from now, gives the distance, RPM and feed power; the turret, `TURRET_LATENCY_SEC` (0.08 s) from now, gives the turret angle. Where the robot will be at those moments comes from `DrivePredictor` in TeleOp: the sticks ask for a speed (full power is `MAX_FORWARD_SPEED`, 85 in/s forward, or `MAX_STRAFE_SPEED`, 70 sideways), and the robot gets there the way a first-order system does, closing 63% of the gap every `TIME_CONSTANT_SEC` (0.25 s). Turning uses `TurnPredictor`'s two numbers. A brake or a turn is known the loop the driver asks for it. In auto there are no sticks, so `MotionPredictor` runs the pose forward from the measured speed and acceleration, which sees a brake a few loops late. Either way a braking robot stops and stays stopped; the prediction never runs on backward. In auto, a part that counts as 0 under the plain-shot rule (the speed of a standing robot, the turn of one that isn't turning) isn't predicted at all, since the measured acceleration still holds the tail of the brake and would carry a stopped robot backward.
4. **Motion gate (`MOTION_GATE`).** `ShotSolver` adds up how many inches the moving shot may miss across the cell's opening: the speed across the shot line x the flight time x `FLIGHT_TIME_ERROR` (0.15, since the flight times come from a model), plus how far the turret angle moves in `TIMING_ERROR_SEC` (0.03 s) x the distance. Over `MAX_MOTION_MISS_IN` (4) the solution is not steady (`ShotSolution.steady`). It is also not steady while the RPM the shot needs changes by more than `WHEEL_BEHIND_RPM` (150, not measured) in `WHEEL_LAG_SEC` (0.15 s), which happens driving at or away from the HIVE where `SHOT_RPM` is steep. A standing robot's miss is 0, so a standing shot is never held. Once held, the miss (or the RPM change) must fall under 80% of its limit before it fires again. It starts cautious: loosen it as the flight times and latencies are tuned (TUNING_GUIDE step 11).

`Robot.aimed()` needs the aim steady, so a shot that isn't steady behaves like a turret that is still moving: a burst waits to start, or a burst going pauses its rail, and it goes by itself once the robot is steady, with RB still held. `Robot.moveShotStatus()` (Driver Station "Move shot" line) and `Robot.shotStatus()` ("holding fire: ...") say why. With `FULL_TELEMETRY` on, `ShotSolver.addTelemetry` adds "Move shot aim" (from the sticks or from the acceleration, the lead, the miss against its limit) and "Move shot velocity" (the velocity the lead used next to the measured one). Auto's preset for the next shot stop (`aimFrom`) uses `ShotSolver.solveStill` and never touches the motion estimates.

| Guard | What happens |
|---|---|
| No alliance (only if something cleared the blue default) | No aim: turret to 0, wheel at the last RPM or `IDLE_RPM`, nothing fires. |
| Wrong half, passing off | Aim mode NONE: no aim, turret to 0, wheel at the last RPM or `IDLE_RPM`, nothing fires. |
| Alliance, pose not trusted | Aims and spins up from the guessed pose, but `canFire()` is false, so no burst starts. Zone fire isn't wanted at all then, since a burst that only waits would stop the intake. |
| NaN or infinite pose or velocity | No aim. A burst already going keeps the last good targets, but the rail pauses (not aimed). The pose isn't saved. |
| Shooter watchdog | Power over 0.5 for `Shooter.WATCHDOG_MS` (500) while RPM stays under 100: shooter off until the OpMode restarts. |
| Target past the turret's limits (in Main TeleOp also anything past 90° of the back, servo 0.1: the turret stays within that arc, `MainTeleOp.TURRET_BACK_ONLY`) | The turret waits at the nearest limit, not aimed, and `TURRET_LIMIT` shows until the robot turns. |
| Robot moving too hard for the shot (the motion gate) | The aim is not steady, so nothing is aimed: a burst waits, or a burst going pauses its rail. The "Move shot" line says HOLDING FIRE with the reason. It fires again by itself, RB still held, once the robot is steady. |

| Subsystem | Reads | Writes |
|---|---|---|
| `Drive` | Odometry, in `follower.update()` | Four drive motors |
| `Storage` | Three break beams (slots 1, 3, 4), debounced | Nothing |
| `Shooter` | Wheel speed, in `readSensors()` | The wheel motor (`shooter`), in `update()`: kF (fixed friction push) + kV + kP + kI + kD + kA, times voltage compensation, from `MIN_POWER` (-0.2: far over target the wheel is braked lightly, so a lowered target is reached in about a quarter of the coasting time) to 1 (GNCE Ditto's gains: only kV and kP are on). No boost: kP already gives full power about 120 RPM under target (at 3200 RPM). A lowered target slides down at `RAMP_DOWN_RPM_PER_SEC` (the controller follows `sentRpm()`); `atSpeed()` checks the true target. With `Shooter.LOG` on, `update()` also adds one row to its `ShooterLog` (target, sent target, RPM, power sent, volts, feeding from `Robot.isFeeding()`), into memory made at construction. |
| `Turret` | Nothing (its angle is an estimate, moved in `readSensors()`) | Two positional servos (`turret`, `turret2`), the same position, in `update()` |
| `Intake` | Nothing | Intake motor (slots 3-4), right inside `collect`, `feed`, `reverse`, `stop` (no `update()`) |
| `Transfer` | Nothing | Both transfer motors, right inside `collect`, `feed`, `reverse`, `stop`, `off` (no `update()`): `transfer` (slots 1-2) collects, holds, feeds and reverses; `transfer2`, the gate at slot 1, runs forward only in `feed` and backward at its idle power in the others |
| `FlowerIntake` | Nothing | Two servos |

### 2d. Shooting, as the driver feels it

`robot/FireControl.java` runs each burst in two steps, the cases of `FireControl.update`: WAIT, FIRE. Its tests are in `FireControlTest`.

- **Hold RB** (or sit in the zone with zone fire on). A burst starts once a ball is at slot 1 (light yellow or green). The wheel is usually at speed already, since it spins all OpMode.
- **WAIT**: the shot must stay ready for `READY_HOLD_MS` (0: it feeds the first loop the shot is ready).
- **FIRE**: the rail feeds without stopping while RB is held: the transfer and intake at the feed power, and `transfer2` forward into the shooter. The feed power (`ShotTables.SHOT_FEED_POWER`, by distance) sets the gap between balls. The wheel sags as balls go through, and ready is not asked again. The rail pauses (transfer stopped, `transfer2` back to idle reverse, burst still live) only while the aim is off or the wheel is more than `BURST_RPM_FLOOR` under target (0, so off: the rail never waits for the wheel mid-burst), and goes again when both are back. Running out of balls doesn't end the burst.
- **Moving**: RB, or zone fire, fires while the robot drives. When it moves too hard for the shot to score (the motion gate, 2c), it holds fire by itself, the "Move shot" line says why, and it fires again once the robot is steady, without letting go of RB. Standing still is never held. Not run on the robot yet (Dec 13 2026).
- **Letting go**: let go (or leave the zone, with zone fire on and RB not held) and the burst ends at once: the rail stops, `transfer2` goes back to idle reverse, and the rail collects again. A shoot/pass switch and `stopAfterOneShot` with a counted shot end it the same way. Shots are counted only during FIRE.
- **Shot count**: a shot counts when the RPM falls `SHOT_DIP_RPM` (150) under the highest reading of the last `DIP_WINDOW_MS` (100 ms). It is for telemetry and auto's `shoot()`. If the rail runs `NO_SHOT_WARN_MS` (400) with no shot counted, the "Fire" line says "jam?".
- **Trims** (driver 2's sticks): the turret and the RPM. A corner relocalize resets all of them; a heading-only one resets only the turret trim.
- **Shoot or pass**: set by the aim mode (2c, step 2), not by a button. On the half the up cell isn't on, firing passes, from `PASS_RPM` and `PASS_FEED_POWER` (placeholders). Crossing the half line mid-burst ends the burst, and the new one waits for its own ready.
- **Zone fire** (driver 1's Triangle, `Robot.zoneFire`): in the zone, fire is held for you. Parked there with balls coming in, the rail keeps feeding, so they go straight through.
- **Unjam (LT)**: intake and transfer backwards. It beats everything, even a burst.
- **Relocalize** (driver 2): `Robot.relocalize(corner)` snaps the pose to that corner (`Field.cornerPose`), marks it trusted and resets all trims. `Robot.relocalizeHeading(leftWall)` sets only the heading (`Field.sideWallHeading`), keeps x, y and the trust flag, and resets the turret trim. Both need an alliance, and the second a pose that isn't NaN. They return whether they ran, and `MainTeleOp` calls `feedback.relocalized()` when one did. Buttons and poses: `TELEOP_PLAN.md`, Relocalize poses.

Warnings come from `Robot.warnings()`, with text in `robot/Warning.java`. Telemetry always shows them. `Feedback.update` (`driver/Feedback.java`) buzzes 3 strong pulses when one appears, and the same one buzzes again only after `WARNING_COOLDOWN_MS` (3 s). `OUT_OF_RANGE` is screen only. `Feedback.relocalized()` gives driver 2 one strong pulse (`RELOCALIZE_MS`, 200 ms) at once, and driver 1 the same on the next `update`, after any warning buzz that is playing. What each warning means, the rumbles and the light colors: `TELEOP_PLAN.md`, Driver feedback.

### 2e. Stop

After the loop: `feedback.stop()` ends the rumble, and `robot.stop()` calls `drive.stop()`, which stops the `Follower`. Letting go of a path makes Pedro put back any speed limit the path wrote into the Foresight settings. It also calls `intake.stop()`, `transfer.off()`, which sets both transfer motors to 0 (`transfer2` otherwise idles backward), and `shooter.stop()`, which sets the wheel's power to 0 at once (it coasts down), so nothing is powered between AUTO and TELEOP (G403). Last, with `Shooter.LOG` on, it saves the shooter log (`Shooter.saveLog(robot.shooterLogTag)`, "teleop" or "auto") to `/sdcard/FIRST/shooterlogs/` on its own thread, so the stop isn't held up, and only if the wheel ran for at least `ShooterLog.MIN_ACTIVE_ROWS` loops. With `Robot.LOG_MOVE_SHOTS` on it saves the move shot log the same way, same tag, to `/sdcard/FIRST/moveshotlogs/moveshot-<yyyyMMdd-HHmmss>-<tag>.csv`, only if a shot was aimed for at least `MoveShotLog.MIN_AIM_ROWS` loops (`robot.moveShotLogStatus` says what happened). It touches nothing else.

## 3. Commands for autonomous

### 3a. The auto loop

`opmodes/auto/AutoTemplate.java` is the skeleton to copy (`@Disabled`). Its shape:

```java
Scheduler.reset();                          // Scheduler is static
Robot robot = new Robot(hardwareMap);
RobotCommands commands = new RobotCommands(robot);
AllianceSelector allianceSelector = new AllianceSelector(gamepad1, gamepad2);
while (opModeInInit()) { allianceSelector.update(screen); screen.update(); }
if (RobotState.alliance == null) { /* do nothing all auto */ return; }
robot.setStartPose(start);                  // written for red, flipped for blue, trusted
Scheduler.schedule(sequential(              // one sequential, see section 4
        commands.driveTo(shootSpot, DRIVE_TIMEOUT_MS),
        commands.shootAllWithRetry()));
while (opModeIsActive()) {
    // park.update();                       // with a ParkGuard: before execute
    Scheduler.execute();                    // commands set what Robot should do
    robot.update();                         // Robot does it, this same loop
}
robot.stop();                               // puts back any path speed limit
```

The alliance starts blue, so pick red in init for a red match. With no alliance at all (only if something cleared it), auto sits still: shooting at the wrong goal is worse. `Robot.update()` saves the trusted pose each loop and `preselectTeleOp = "Main TeleOp"` queues TeleOp, so TeleOp starts with auto's pose and alliance.

### 3b. `RobotCommands`

`robot/commands/RobotCommands.java`. Make one with `new RobotCommands(robot)`. Commands never touch hardware. They set `Robot` fields (the same ones the gamepads set) and wait on what it reports. Poses are written for red.

| Command | What it does | Ends when | On end or interrupt | Requires |
|---|---|---|---|---|
| `driveTo(Pose redPose)` | Straight line from where the robot is at start to the flipped pose, heading turning evenly. Already there: just holds the pose. Throws if no alliance. | End of the line (the follower keeps holding it) | Interrupted: holds where it is | `robot.drive` |
| `driveTo(Pose redPose, double timeoutMs)` | Same, raced with `Commands.waitMs(timeoutMs)` | Line done, or timeout | Timeout: holds where it is | `robot.drive` |
| `follow(Path path)` | Any Pedro path, already in this alliance's coordinates (no flip). No time limit: add `.raceWith(Commands.waitMs(ms))`. | End of the path | Interrupted while following: holds | `robot.drive` |
| `withFlowerIntake(DriveRoute drive)` | Runs an AgateFlow drive and moves the flower intake to match: down on `flowerIntakeDown()` stretches, up on the rest. Moves it only when the stretch changes. Full storage doesn't raise it; `flowerUp()` does. | The drive ends | Drive not ARRIVED: intake up. Arrived on a down stretch: stays down. | The drive's, plus `robot.flowerIntake` |
| `shoot()` | Sets `singleBallBursts` and `stopAfterOneShot`, holds `shootHeld` until a new shot is counted. Needs `SHOT_DIP_RPM` tuned: an uncounted shot keeps feeding until the timeout. | Not firing, and a shot counted or storage empty (right away if empty), or out of time: `SHOOT_READY_TIMEOUT_MS` (5000) with the rail never feeding, or `SHOOT_ONE_TIMEOUT_MS` (1500) after it first fed | `stopShooting()` | `robot.shooter` |
| `shootAll()` | Sets `singleBallBursts` and `Robot.assumeLoaded`, and holds `shootHeld` from the start, so it fires even if the beams read empty (they sit at slots 1, 3 and 4 and can miss a ball). | `LAST_BALL_MS` (300) after storage reads empty; if the beams never saw a ball, `SHOOT_ALL_BLIND_FEED_MS` (1000) after the first feed; or out of time: `SHOOT_READY_TIMEOUT_MS` (5000) with the rail never feeding, or `SHOOT_ALL_TIMEOUT_MS` (3000) after it first fed | `stopShooting()` | `robot.shooter` |
| `StallRecovery(drive, follower, endEarly, timeoutS)` | Wraps a sweep path step (Zenith: ids starting with `sweep`). Stuck on the path (a ball wedged against the wall): backs off the wall, spins a full turn, then drives straight to where the path was going. |
| `shootPreload()` | The preload at Start: holds shoot at once, fires even if the beams read empty (`Robot.assumeLoaded`), and waits up to `PRELOAD_READY_TIMEOUT_MS` (15 s) for the wheel and turret. Otherwise `shootAll()` with more patience: it ends `LAST_BALL_MS` after storage reads empty, or `PRELOAD_BLIND_FEED_MS` (2000) after the first feed if the beams never saw a ball. |
| `shootAllWithRetry()` | A `Retry`: `shootAll()`. Balls left: `unjam(RETRY_UNJAM_MS)` (200), then `shootAll()` again, up to `SHOOT_RETRIES` (1) times. | Storage empty after a try, or out of retries | Ends the running try once | `robot.shooter`, `robot.intake`, `robot.transfer` |
| `shootContinuous()` | Shoots whenever a ball is stored, lets go once empty so the rail can collect | Never by itself | `stopShooting()` | `robot.shooter` |
| `sweepAndShoot(Command drive)` | The drive, with `shootContinuous()` alongside | The drive ends | Shooting is let go | The drive's, plus `robot.shooter` |
| `flowerDown()` | Flower intake down | At once | Nothing | `robot.flowerIntake` |
| `flowerUp()` | Flower intake up, then waits `FLOWER_RAISE_MS` (400) | After the wait | Nothing | `robot.flowerIntake` |
| `waitUntilFull(double timeoutMs)` | Waits. The rail collects on its own. | Storage full, or timeout | Nothing | None |
| `lookForCell(Cell cell, double timeoutMs)` | Run stopped with the camera under that cell. Seen means it is up; not seen for `HiveCamera.LOOK_MS` of good frames means it is down, so the other one is up (`HiveCamera.inferDown`). | Seen, `LOOK_MS` unseen, or timeout (up cell unchanged) | Nothing | None |
| `waitForTip(double timeoutMs)` | Waits for the hive camera to see the HIVE tip (`HiveCamera.tips()` goes up). | A tip seen after it started, or timeout (always the timeout with no Limelight or the HIVE out of view) | Nothing | None |
| `waitForFarCellUp(double timeoutMs, double crossSeconds, double shootSeconds, double parkSeconds)` | Waits, stopped, until the hive camera sees the FAR cell up (written for red), the turret aiming live at it. Unlike a look it never gives up early on not seeing the cell. It gives up when the time left is `crossSeconds` + `shootSeconds` + `parkSeconds` (written in the auto file: the look spot, the cross and the park are the same every run), so the auto crosses at the last moment it still can. | The cell seen up, the last moment to cross, or `timeoutMs` (a cap) | Nothing | None |
| `unjam(double ms)` | Sets `unjamHeld` | After `ms` | Clears `unjamHeld`, even if cancelled | `robot.intake`, `robot.transfer` |
| `parkGuard(AgateFlowCommands agateFlow, Route parkRoute, DoubleSupplier secondsLeft)` | Not a command: returns a `ParkGuard` that stops the shooter, intake, transfer and flower intake commands too, and holds the flower intake up while parking. See 3d. | | | |

`stopShooting()` is the private cleanup every shooting command ends with. It clears `shootHeld`, `singleBallBursts` and `stopAfterOneShot`, and is safe to run twice.

### 3c. `Retry`

`robot/commands/Retry.java`. `new Retry(first, retry, succeeded, maxRetries)` runs `first`. When it ends, even by its own timeout, it asks `succeeded`. False with retries left: it starts `retry`. After the last retry it ends anyway, so the auto moves on instead of hanging. It holds the requirements of both tries the whole time, so nothing grabs the shooter between tries. Each try is ended exactly once, even if Ivy ends the `Retry` twice. That is why it exists: retries built from Ivy groups can end a child twice or never (section 4). Give each try its own timeout and let the check decide. Tests: `RetryTest`.

### 3d. AgateFlow commands

AgateFlow plans paths around obstacles on the fly. **Match OpModes use it only to park** (the Zenith autos' `ParkGuard`, 3f), and it has only been checked on the desktop (JUnit and a simulated drivetrain), not on the robot.

```java
AgateFlowCommands agateFlow = new AgateFlowCommands(robot.drive.follower(), robot.voltage::get, robot.drive);
```

| Call (`agateflow/AgateFlowCommands.java`) | What you get |
|---|---|
| `agateFlow.driveTo(route)` | A `DriveRoute` command. It plans on a background thread from where the robot is when it starts, then drives each leg. Until the first plan is ready the robot stays as it was. |
| `agateFlow.driveTo(redPose)` | Same, one stop. |
| `agateFlow.estimate(route)` | An `Estimate`: times the route from here without driving. Check `ready()`, then `seconds()` or `plan()`. |
| `agateFlow.driveTo(estimate)` | Starts with the estimate's plan if it still fits (robot within 1 in. and 5° of where it was made, or the estimate is under 0.5 s old and the robot is on its predicted path). Otherwise plans again. |
| `DriveRoute.planFrom(fieldStart)` | Plans in init, so the first drive doesn't wait. |
| `agateFlow.map().setZones("vision", zones)` | Obstacles from vision. Safe to call from the camera thread. |

What a `DriveRoute` does while driving (more in the comment at the top of `DriveRoute`):

- **Replans** (checked every `REPLAN_EVERY_MS`, 250) when new zones block the path ahead, or the robot is more than `REPLAN_OFF_PATH` (8 in.) off its predicted path (pushed). It keeps driving the old path meanwhile.
- **Brakes for a new zone**: every loop while the zones differ from the plan's, it checks the path 30 in. ahead. A block there makes it brake straight against its motion at `STOP_BRAKING_POWER` (0.5) until nearly still, hold, and replan from there. Near a stop, only a zone the robot would hit counts (a partner parked on the stop).
- **Drops stale replans**: one that comes back after the robot moved on to the next leg, or one asked for before the robot stopped for a block when the robot is now more than 3 in. off that replan's predicted path.
- **Deadline**: `TIMEOUT_SCALE` (1.5) times the first estimate plus `TIMEOUT_EXTRA_SECONDS` (1), counted from the first plan. Replans for a push can move it at most `REPLAN_EXTRA_SECONDS` (5) later. A detour around a new zone gets its own plan's time, at most `MAX_DETOURS` (3) times. A robot still getting closer at the deadline gets up to `MAX_OVERTIME_SECONDS` (3) more.
- **Ends** with `status()` ARRIVED, NO_PLAN, TIMED_OUT or STOPPED. Anything but ARRIVED holds where it is, and `problem()` says why. Clean legs teach `EtaCalibration` how real times compare to predicted ones.

`ParkGuard` (`agateflow/ParkGuard.java`) makes sure auto ends parked. Every Zenith auto with a park waypoint runs one (3f):

- Build it with `commands.parkGuard(agateFlow, PARK_ROUTE, () -> 30 - matchTime.seconds())`. Call `park.update()` every loop, before `Scheduler.execute()`.
- How it parks: with `QUICK_PARK` (on, the default) the park drive is one `QuickPath` Bezier from wherever the robot is, pushed out until the robot's outline clears the walls and zones, and driven with `PedroCommands.follow`. It never refuses: with nothing clear it drives the closest. With `QUICK_PARK` off it plans and drives with AgateFlow (the rest of this list).
- Every `REFRESH_MS` (250) it re-estimates the park drive from where the robot is. It waits while a drive's own plan is being made, since they share one planning thread.
- When the time left drops to the estimate plus `MARGIN_SECONDS` (2.0) and the planning time, it schedules the park drive at `PRIORITY` 1000, requiring the drive and every subsystem passed in. That interrupts every auto command using them, and their `end()` runs, so shoot is let go. With no good estimate yet it parks `FALLBACK_SECONDS` (5) before the end. Whatever the estimate says, it starts no later than `MIN_PARK_LEAD_SECONDS` (4) before the end, even when the robot is already within 2 in. of the park spot (then the drive is short and holds it there).
- A park drive that ends without arriving (no plan, out of time, interrupted, never let start) is started again while more than 0.5 s is left.
- The flower intake is held up for the whole park drive. If it was down at a FLOWER, the plan backs out with it still reaching ahead while it comes up.

`Route` cheat sheet (`agateflow/Route.java`). Poses are written for red. Calls like `heading()` change the waypoint added just before them.

| Call | Meaning |
|---|---|
| `to(redPose)`, `to(x, y, headingDegrees)` | Stop and settle there. |
| `to(x, y)` | Stop there, no heading asked: may arrive side-on or backward if that fits. |
| `through(...)` | Pass it without slowing. |
| `toLive(fieldPose)`, `throughLive(fieldPose)` | Pose asked on the main thread at the start and every replan. Field coordinates. Null means no plan. |
| `pickUp(redTargets...)`, `most(count)`, `inOrder()`, `pickUpLive(fieldTargets)` | Drive over floor targets intake first, in the fastest order. `Plan.pickedUp()` and `Plan.skipped()` say which. |
| `heading(heading)` | How to turn on the way there. |
| `approach(travelDegrees, inches)` | Arrive driving straight this way for the last stretch. |
| `maxSpeed(inchesPerSecond)` | Speed limit on the way there. |
| `flowerIntakeDown()` | Plan this stretch with the flower intake reaching ahead. Pair with `withFlowerIntake`. |
| `allowContact()` | Let the robot hug walls and zones on this stretch. Add a `maxSpeed`. |

`Heading` options: `linear()` (default, turn evenly), `finishBy(fraction)`, `between(startFraction, endFraction)`, `tangent()`, `reverseTangent()`, `facing(x, y)` (written for red). Tight gaps want `tangent()`, no heading, or a through-waypoint before the gap.

```java
DriveRoute toFlower = agateFlow.driveTo(new Route().to(FLOWER).approach(FLOWER_DEGREES, 12).flowerIntakeDown());
sequential(commands.withFlowerIntake(toFlower), commands.waitUntilFull(1500), commands.flowerUp())
```

"Reset" (`opmodes/auto/ResetAuto`) is a practice OpMode with no auto file: after Solo Auto or Smart Auto, it drives the robot with AgateFlow from the pose the last OpMode saved back to where that auto started (`TeamZenithRobot.onStart` notes the name and start pose in `RobotState.noteAuto`). Only the drivetrain is powered. It refuses to move, and says why on the Driver Station, if neither auto ran since the app started, or the saved pose is missing, not trusted or not a place the robot can be (`ResetAuto.problem`). It stops 0.5 to 1 in. off the audience wall, so push the robot onto the wall before the next run, and don't move the robot between the auto and Reset.

### 3e. `DriverAssist`

`agateflow/DriverAssist.java` is one-button driving for TeleOp along a `Route`. Call `update(button)` before `Scheduler.execute()`. A press schedules a `DriveRoute`. Touching the sticks cancels it at once. A second press starts again from where the robot is. `driving()` tells the OpMode not to drive with the sticks, and `failed()` is true after no plan or a timeout. It is **not** in `MainTeleOp`.

### 3f. Zenith autos

An auto made in Zenith is a file, `autos/<name>.auto.json`: a list of steps (drive a path, run a named command, wait, run steps in parallel). `deploy` copies it into the app's assets and writes a small OpMode for it. That OpMode extends `zenith/ZenithAuto`, which does the same job as `AutoTemplate`, in this order:

1. INIT: `AllianceSelector` picks the alliance. It starts blue (`RobotState.DEFAULT_ALLIANCE`). If it changes, the routine is built again from the file. With no alliance at all (only if something cleared it), the auto sits still and shows a warning.
2. Build: `TeamZenithRobot` makes the `Robot` and registers the named commands (`shoot`, `shootAll`, `shootAllWithRetry`, `shootContinuous`, `flowerDown`, `flowerUp`, `waitUntilFull`, `unjam`, `backUp`, `pushTo`, `settle`) and the conditions (`storageEmpty`, `storageFull`, `canFire`, `stalled`, `fullOrStalled`, `lastPathStalled`; `settle` waits until the robot is on the end of the path it just drove, since a path step ends a little early and still moving; `stalled` is true when the robot is on a path but has not moved for `TeamZenithRobot.STALLED_MS`). It also sends the flower intake up here, in INIT (not in Path Only). They are `RobotCommands` under other names. The file is read here, so a bad file fails at init, not in the match. A path step with markers is refused (see `CLAUDE.md`, Zenith).
3. Poses: the file's poses are centre-origin and for red. `ZenithAuto.alliance()` moves them to our corner frame (`ZenithFrame`) and flips them once for blue. The start goes in through `Robot.setPose(pose, true)`, because `setStartPose` would flip it a second time.
4. Start: the routine is scheduled as one Ivy command.
5. The loop is `periodic` (the `ParkGuard`'s `update()`, if there is one), `Scheduler.execute()`, then `afterLoop`, which is `robot.update()` and the telemetry. That is the same order as the auto loop in 3a, so `follower.update()` runs once per loop.
6. Each path step is a Pedro path with a time limit: its own `timeoutS`, or `PATH_TIMEOUT_SECONDS` divided by the path's speed fraction. `atSpeed` lowers Foresight's top speed for that path only.
7. Park: the waypoint named `park-` + the auto's name in `autos/waypoints.json` (like `park-solo-auto`) is where it parks. `ZenithAuto.loadParkPose()` reads it at init with Zenith's `AutoFile.loadWaypoints` and moves it to our frame (`ZenithFrame.toPedro`), still written for red: AgateFlow's `Route` flips it for blue. At Start, `TeamZenithRobot.onStart` builds a `ParkGuard` to it (`RobotCommands.parkGuard`), counting down from `AUTO_SECONDS` (30). When time runs short, it interrupts the routine (Zenith's path step holds and lets go of the path, so its speed limit comes off) and drives there with AgateFlow, trying again until parked. A routine that finishes early just sits until then. Its line on the Driver Station is `ParkGuard.describe()`. No such waypoint: no `ParkGuard`, the auto runs as written, and the Driver Station says "no park pose for <auto>".
8. Battery: `zenith/ShotStops` reads from the file where each shooting command fires from (the end of the path before it). While the robot drives to that stop, `Robot.aimFrom` holds the turret and the wheel at that stop's aim, so the turret moves once and the wheel doesn't chase the distance. When the shooting command starts it clears `aimFrom`, so the shot is aimed live from where the robot really stopped. After the last shooting command `Robot.wheelOff` lets the wheel coast (the whole sweep in Solo Auto). Path Only has no commands, so `Robot.driveOnly` powers only the drivetrain. After the last shooting command, and for the whole park in any auto, `Robot.quiet` also turns `transfer` and `transfer2` off and leaves only the intake running, so a ball passed low is still picked up. `TeamZenithRobot.PRESET_AIM`, `WHEEL_OFF_AFTER_LAST_SHOT` and `QUIET_WHEN_DONE` turn each off.
9. Stop: `onStop` calls `robot.stop()`, which puts back any speed limit and stops the wheel and the rail.

Our autos (on the Driver Station: `limelightnon solo auto` is Solo Auto, `* soloplswork auto` is Smart Auto, `* recessive full auto` is Ghost Auto and `* ghostfuckyea auto` is Mercury Auto, the three with a star listed first; the Path Only autos are named `Path Only - ...`): "Solo Auto" (`autos/solo-auto.auto.json`): a 0.1 s wait so `Robot.update()` reads the beams (a `shootAll` as the very first command otherwise sees empty storage and ends at once), `shootAll` the preload at the start, the GARDEN POLLEN intake first, flush on the audience wall at 180 the whole way (the fast half is a path; the second half, at 0.5 speed, is a `pushTo` command aimed 1 in. past both walls, so the follower keeps the robot pressed on them; it ends on full storage, or as soon as the robot stops moving; then `backUp` takes it 12.5 in. back from wherever it is, half of that pass, and it drives straight in again for a second pass until the intake front is on the red wall, at 180 and 0.25; stuck on that, it backs up 4.5 in. and drives in once more; all of it is skipped as soon as storage is full; then `waitUntilFull` at the wall, 0.8 s at most), one curve up the left side (holding 180 at first, then one steady turn to 90) to the far shot stop at field (30, 132.5), back by the far wall, 53.2 in. from the FAR cell (the old stop by the FLOWER was closer than `ShotTables.SHOT_MIN_DISTANCE`, so nothing fired there), `settle` and `shootAll` (`settle` also runs before each later shot and each drive into a FLOWER), diagonally back onto the far-wall FLOWER's centre line, `flowerDown` and a 0.8 s wait for it to drop, then straight into that FLOWER with `pushTo`, aimed 4.1 in. further than it should need, so the FLOWER is what stops it (it ends as soon as the robot stops moving, `stalled`, and holds where it is), `waitUntilFull` (1 s at most), straight back out, diagonally back to the shot stop with `flowerUp` as that drive starts, and `shootAll`, then a curve down to the alliance-wall FLOWER's line, ending level on it at 180, `flowerDown` and the same 0.8 s wait, the same `pushTo` into that FLOWER, `waitUntilFull`, straight back out, then on to the audience wall lane, about halfway to the start, without turning (still 180) with `flowerUp` as that drive starts, and `shootAll` facing the red corner. Then the sweep with the time left: along the audience wall to the red corner, a straight pull out of the corner (`sweepPullOut`), a turn to face the midline on a short straight line back to the wall (`sweepTurnBack`), along the wall toward the midline, then the far side (up the red side, nose into the far wall, round the FLOWER, along the far wall), each leg ending on full storage and the `ParkGuard` cutting in to park. "Solo Auto - Path Only" (`autos/solo-path.auto.json`) drives the same paths in the same order, with each command replaced by a wait of about its real length (2.5 s a shot, 1 s at a FLOWER) and no path ending early. A file with no commands sets `Robot.driveOnly`: only the drivetrain is powered (intake, transfers and shooter at 0, no turret servo signal), and the flower intake is held up from INIT to the end. "Ghost Auto" (`autos/ghost-auto.auto.json`), for a match where the partner shoots and takes the first tip: it starts in the far red corner (side on the red wall, intake front on the far wall, field (5.87, 133.51, 90°)), waits 9 s there without moving while the wheel spins up and the turret aims (`waitForPartner`; raise its `seconds` to wait longer), one short straight line at 90 along the far wall to Solo Auto's far shot stop at field (30, 132.5), `settle` and `shootPreload` from there, diagonally back onto the far-wall FLOWER's centre line, then the far FLOWER steps (`flowerDown`, a 0.8 s wait, `settle`, straight in, 3 in. further toward the wall than Solo Auto, ending on `stalled`, `waitUntilFull`, straight back out, then back to the shot stop with `flowerUp` as that drive starts, `settle`) and `shootAll`. Then Solo Auto's far-side sweep with the time left (`sweepToFarHotSpot`, a short line at 90 to its start, then `sweepFarHotSpot`, `sweepFarTurn`, `sweepFarWall`), each leg ending on full storage, until the `ParkGuard` cuts in to park. "Mercury Auto" (`autos/mercury-auto.auto.json`) is Ghost Auto's start, then straight to the alliance-wall FLOWER, with Smart Auto's hive camera on the preload and on the last shot: it drives to the FAR look spot and waits there for the FAR cell to be seen up (`waitForFarCellUp`, until the last moment it could still drive to the audience stop, shoot and park), shoots the preload from the far stop if it was seen up and otherwise drives over to the audience-wall stop and shoots it there, then drives to the alliance-wall FLOWER and takes it (no far-wall FLOWER, no second shot), looks at the AUDIENCE cell from its look spot and shoots the last shot at the AUDIENCE cell if it was seen up and otherwise (nothing seen included) drives over to the far stop and shoots there. Then it waits for the `ParkGuard` to park it, always on the alliance side: the near corner of the red LOADING ZONE.

The hive camera (Limelight) is on only while something reads it. Main TeleOp and the Reset auto stop it as they start. A Zenith auto keeps it on in INIT to pick the alliance from the HIVE tags, stops it at Start if no step reads it (Solo, Ghost, the Path Only autos), and otherwise stops it after the last look or cell check (`TeamZenithRobot.lastCameraStep`), or when the park starts. `HiveCamera.stop()` ends the polling and keeps the last answer.

Pose handoff to TeleOp is the same as in 3a. The same OpMode runs in the desktop sim (`ZenithAutoHeadlessTest`): the sim overrides `buildRobot()` to hand in a simulated follower and mechanisms, and `parkGuardOn()` to make the `ParkGuard`'s quick estimates on the loop's own thread (another thread would fail the sim). The run goes on after the routine until the park is done. The rest of the code is the real code.

## 4. Ivy gotchas we code around

The list of Ivy 1.1.1 traps is in `CLAUDE.md` (Architecture, "Ivy 1.1.1 gotchas"). What our code does about them:

- Cleanup is safe to run twice or without a start: `stopShooting()`, `Retry`, `DriveRoute`.
- Each routine is one `sequential(...)`, so a second top-level command can't cancel the first.
- `Scheduler.reset()` runs at the top of every OpMode. It doesn't call `end()`.
- `follow`, `driveTo` and `DriveRoute` hold on interrupt, since Pedro's own follow keeps driving when cancelled.
- Every auto drive has a time limit: `driveTo(pose, ms)`, `.raceWith(Commands.waitMs(ms))`, or AgateFlow's deadline.
- `driveTo` builds its path (or its hold, if already there) when it starts, not when the routine is built (`Commands.lazy`), since both depend on where the robot is then.
- No `Command.unless()`: it never finishes.

## 5. Where to look

| File | What |
|---|---|
| `opmodes/teleop/MainTeleOp.java` | Button mapping and the TeleOp loop |
| `opmodes/teleop/TurretCooked.java` | Main TeleOp with the turret locked at the back: LT turns the robot onto the aim (`Robot.turretLockDeg`, `Drive.driveTurning`) |
| `opmodes/auto/AutoTemplate.java` | Auto skeleton to copy |
| `robot/Robot.java` | `update()`, the per-loop decisions (shoot or pass, zone fire; `AimModeTest`); `warnings()` |
| `robot/FireControl.java` | Burst steps and the shot count (`FireControlTest`) |
| `robot/subsystems/` | One class per mechanism |
| `robot/shot/ShotSolver.java`, `DrivePredictor.java`, `ShotTables.java` | Aim, RPM and feed power, and TeleOp's prediction from the sticks |
| `opmodes/test/TuneLink.java` | The tune link: the laptop's `tools/tune_link.py` reads and sets tuning values and streams the wheel over Wi-Fi (port 8765) while a test OpMode runs. Test OpModes only, off with `PanelsSettings.EVENT_BUILD`; the protocol is in its class comment (`TuneLinkTest`; TUNING_GUIDE step 6) |
| `robot/shot/MoveShotLog.java`, `opmodes/test/MoveShotTune.java` | Shooting-on-the-move log and the OpMode that marks it (`MoveShotLogTest`; TUNING_GUIDE step 11) |
| `opmodes/test/RemoteTune.java`, `RemoteCommand.java`, `agateflow/Geofence.java` | The laptop (`tools/remote_tune.py`) drives the robot through tuning drills over the tune link: Move Shot Tune's robot plus `cmd drive`, `turn`, `spin` (a turn on the spot through the sticks' own `Drive.drive`, so the log's `turn_power` is filled for the turn model), `hold`, `stop`, `intake`, `flower`, `fire`, `status`, and a stream of move shot rows ("m"). It also runs the wheel (`wheel power|target|off|release|phase`, through `Robot.wheelOverride`; nothing fires meanwhile), sets the trims, marks, zone fire, up cell, unjam, `wheelOff`, `aimFrom` and relocalize, and runs one of auto's named commands at a time (`run shootAll`, `run backUp ...`, `cancel`). The laptop tool uses these for the shooter autotune (`shooter`), the shot table (`lut`, `tools/remote_lut.py`) and `do` (any command). Safety: sticks take over, Circle kills; the geofence keeps the whole outline 6 in. from walls and zones; up to full speed (`MAX_REMOTE_SPEED`); no dead man or fire arm unless `REQUIRE_DEAD_MAN` / `REQUIRE_FIRE_ARM` are turned on; 1 s of silence or a lost link holds, turns fire, intake, unjam and the task off and gives the wheel back to the robot (`GeofenceTest`, `RemoteCommandTest`, `WheelOverrideTest`; TUNING_GUIDE steps 6, 7, 11) |
| `robot/RobotState.java` | Alliance and pose carried between OpModes |
| `robot/Warning.java`, `driver/Feedback.java` | Warning text, rumble and light |
| `driver/AllianceSelector.java` | Alliance picking in INIT |
| `field/ShootingZone.java`, `util/SeparatingAxis.java` | Zone fire's trapezoid and the overlap test behind it (`ShootingZoneTest`, `SeparatingAxisTest`) |
| `robot/commands/RobotCommands.java`, `Retry.java` | Auto building blocks (`RetryTest`) |
| `agateflow/AgateFlowCommands.java`, `DriveRoute.java`, `ParkGuard.java`, `Route.java`, `Heading.java`, `DriverAssist.java` | AgateFlow drives (`DriveRouteTest`, `ParkGuardTest`) |
| `zenith/TeamZenithRobot.java`, `ZenithAuto.java`, `ZenithFrame.java` | Zenith auto files on our `Robot` (`TeamZenithRobotTest`) |
| `TELEOP_PLAN.md`, `TUNING_GUIDE.md` | Button map and field numbers; how to tune |

## Locked-turret autos

Locked-turret autos (`opmodes/auto/locked/`, Dec 13 2026, not run on the robot yet): `LockedSoloAuto`, `LockedSmartAuto`, `LockedGhostAuto` and `LockedMercuryAuto` are hand-written OpModes (group "Locked turret", the normal name plus ` (locked)`, preselect `turretcooked`) that play the same auto file as the auto they copy, with `ZenithAuto.turretLocked()` true. `TeamZenithRobot` then sets `Robot.turretLockDeg` (`TurretCooked.lockDeg()`) and `turretLockFacesDeg` (`TurretCooked.TURRET_FACES_DEG`) every loop and wraps each aiming command (`shoot`, `shootAll`, `shootAllWithRetry`, `shootPreload`, the looks, `waitForFarCellUp`; not `shootContinuous`) in `zenith/LockedTurret.around`: `turnOnto` turns the robot on the spot to `Robot.lockedHeadingAt`, first moving up to `MAX_SHIFT_IN` (10) to the nearest spot with room to turn (`zenith/AimTurn`, checked with `Geofence` at `MARGIN_IN`; `AimTurnTest`), then `holdAim` keeps the heading on the aim while the command runs. The robot does not turn back; the next path turns it as it drives. The Driver Station shows `Aim turn:`. Sim one with `-Dzenith.locked=true`. With `TurretCooked.TURRET_POWERED` false (the default since Dec 13 2026, the user's call: the turret is locked mechanically) the turret servos get no signal in the `turretcooked` TeleOp and the locked autos (`Robot.turretLockPowered`), and the shot doesn't wait for the turret, only for the heading.
