# Tuning and measuring guide

How to measure and tune everything the code can't know until someone tries it on the robot or the field. The steps are in order of importance and in the order they depend on each other, so work top to bottom:

| Phase | Steps | Done when |
|---|---|---|
| 1. TeleOp, bare minimum | 1 to 8 | The robot plays a TeleOp match: it drives, intakes, counts balls, aims and scores standing still, and knows where it is after a relocalize. |
| 2. Autonomous and competition | 9 to 10 | A preloaded auto drives, scores and parks, and TeleOp starts with auto's pose. Ready to compete. |
| 3. Make it better | 11 to 12 | Shooting while driving, and the drivers like how it feels. |
| 4. AgateFlow and auto pickups | 13 to 15 | Autos plan their own paths, pick up POLLEN from FLOWERS, the GARDEN and the floor, and always park in time. |

- **What's left:** `TODO_LIST.md`, built from the `// TODO(step): ...` comments in the code (Android Studio's TODO window shows them too), grouped the same way. Delete a TODO comment when its item is done.
- **"Only if" items:** many items say "raise it if ..." or "only if ...". If you never see the problem, the default is fine: delete the TODO and move on.
- **Live tuning:** every tunable is in **Panels** (robot Wi-Fi, then Panels in a browser), including the shot tables and auto poses. Changes are lost when the robot app restarts, so **copy every final value back into the code**. Panels is for practice only: the Competition Manual names it as a prohibited streaming tool (R704.D), so it stays off at events and the robot plays on the values in the code (step 10).
- Each item names where its value goes: `Class.FIELD`.

# Phase 1: TeleOp, bare minimum

## 1. Wiring and configuration

- [ ] Make the robot configuration on the Driver Station with the names in `robot/hardware/HardwareNames.java`. Write each port into the hardware table in `ROBOT.md`.
- [ ] Confirm all 8 motors (`transfer2` and the one `shooter` included) and 5 servos (`turret` and `turret2` as plain Servos, not Continuous Rotation) show up (Driver Station, Configure Robot, Scan).

## 2. Drivetrain and localization (Pedro)

- [ ] Run the `Drive Test` OpMode first (no tuning needed). Hold the D-pad to spin one wheel at low power: up = frontLeft, right = frontRight, down = backRight, left = backLeft. Each must roll the robot forward, intake first. If a wheel goes backward, flip that motor's direction in `Constants.drivetrainConfig`. If a different wheel spins, the port is wrong. All four directions were flipped on 2026-10-25 (the sticks only drove right with their minus signs taken out), so do this check again.
- [ ] In `Drive Test`, check the sticks: left stick up drives toward the intake end, left stick left strafes left, right stick X left turns left. Right trigger held is slow mode. The sticks have Main TeleOp's curve (`Drive.DRIVE_CUBIC`, `Drive.TURN_CUBIC`), so half stick is well under half power. Intake, Transfer, Shooter and Continuous Test drive with the same code (`DriveTest.stickPowers`). The sticks have Main TeleOp's signs (a stick pushed up reads -1, so the code negates it), so if the robot drives the wrong way, fix the motor directions in `Constants.drivetrainConfig`, never the stick signs: a sign changed in Drive Test leaves Main TeleOp wrong.
- [ ] In `Drive Test`, Cross switches to field-centric, the same rotation Main TeleOp uses (`Drive.driverToField`). Point the intake away from you and relocalize with driver 2 (Cross puts the robot at `NEAR_RIGHT`, intake facing the driver; the pose carries over from the last OpMode, so relocalize if it is wrong): stick up must drive away from you whichever way the robot turns.
- [ ] In `Drive Test`, check the Pinpoint (Options zeroes the "Moved since Options" display: forward, left, turn; it doesn't touch the pose). Push the robot 48 in. forward by hand and "forward" reads 48. Push it 48 in. left and "left" reads 48. Turn it left and "turn" goes positive. Every test OpMode except AgateFlow Benchmark (Intake Test and Transfer Test too) needs the Pinpoint in the configuration, since they all share one pose (`opmodes/test/TestPose`, shown on each screen with the alliance). If x or y runs the wrong way, flip that pod's direction in `Constants.localizerConfig`.
- [ ] Pinpoint pod offsets: `ROBOT.md` has them from CAD, measured from the **turret center** (the robot's center in all our code). PinpointTuner confirms them; fix `ROBOT.md` if it disagrees.
- [ ] Run the tuners in order: `MecanumTuner`, `PinpointTuner`, `ForesightTuner`. They are registered in `pedro/TeamTuning.java` with `Tests`, and run from Pedro's tuning web page: laptop on the robot's Wi-Fi, `http://192.168.43.1:10158`. The page starts a "Pedro Tuning" OpMode by itself, so nothing is picked on the Driver Station. PinpointTuner turns the robot by hand, so keep the turret center over a tape mark while turning.
- [ ] ForesightTuner runs twice, on a tired and on a charged battery: `Constants.LOW_BATTERY` (11.8 V) and `FULL_BATTERY` (12.8 V), both done Dec 2026. Each is a `ForesightTune`; write down the resting battery voltage just before the run as its volts. The follower blends the two by the voltage at init. `DriveModel.TUNED_VOLTS` is the full tune's volts (only AgateFlow uses it).
- [ ] Paste their output into `pedro/Constants.java`. It already holds starting `drivetrainConfig` and `localizerConfig` values; the tuners' output replaces them. The ForesightTuner numbers go into a `ForesightTune` field by field (each field's comment names the printed line). The ForesightTuner output goes inside a `foresightConfig()` method, not in a field: the comment in that file shows how. Then every OpMode starts from a fresh config, and a path speed limit left on when an OpMode stopped can't carry over. Until this is done, Main TeleOp stops at init with an error saying so.
- [ ] Only if you change Foresight's braking settings (Pedro 3.0.1): set `maxDecelerationScale` or `maxDecelerationConstraint`, not both, since setting the scale throws the constraint away. `brakeAggression` above 1 overshoots the end of a path and below 1 stops short, the opposite of what Pedro's docs page says: raise it if the robot stops short.
- [ ] Run the Pedro `Tests` procedure (Localization, Line, Curve).
- [ ] Main TeleOp, red alliance: stick up drives **away from the driver**, stick left drives to the **driver's left**. Then the same on blue.
- [ ] Robot forward (heading 0) is the **intake end**. If Pedro's forward is the other end, the corner poses and the aiming are 180° off.
- [ ] `Drive.STICK_DEADBAND`: raise it if the robot creeps with the sticks let go.
- [ ] `Locked Drive Test` drives exactly like Main TeleOp (Pedro's follower, pose hold, heading hold) with nothing else running: use it for the next three checks and the heading hold in step 12.
- [ ] `Drive.HOLD_WHEN_STOPPED`: drive around and let go. If holding feels jumpy, set it to false.
- [ ] `Drive.HOLD_BELOW_SPEED`: with the sticks let go, the robot coasts until it's slower than this (in/s), then holds its pose. Raise it if it rolls on before holding. Lower it if the hold feels jumpy.

## 3. Storage and rail (Storage Test OpMode)

- [x] `Storage.BLOCKED_READS_LOW` (true: a blocked beam reads low, checked on the robot). The beams are `beamSlot1` (slot 1), `beamSlot3` (slot 3) and `beamFull` (slot 4); there is no slot 2 beam. To check again, run Breakbeam Test (it moves nothing and needs only the beams; one missing from the configuration shows "not configured"). With nothing in them, every beam must read clear; block each by hand and it must read BLOCKED. If they're all backwards, flip this (Panels page "Storage"; the screen shows its value). One beam backwards while the others are right is wiring, not this flag. Then feed balls through by hand: each beam's block count must go up by one per ball, slot 4 first and slot 1 last. A "shortest" block under `Storage.DEBOUNCE_MS` is one the ball count would miss. Cross zeroes the counts.
- [ ] `Transfer.REVERSED`, `Transfer.REVERSED_2` (Panels page "Transfer", defaults false and true): in Transfer Test, with no button held, the transfer end must move balls **toward the shooter**. `transfer2` runs backward at `TRANSFER2_IDLE_POWER` the whole time (the gate, see below), so a ball stops at slot 1 and never reaches the wheel; LT must back the transfer away. `REVERSED_2` is checked: `transfer2` is mounted the other way, so it is true (a positive power must push a ball toward the shooter). `Intake.REVERSED` (page "Intake") is already checked in Intake Test.
- [ ] After checking the shooter motor at low power in Shooter Test, run Continuous Test, the whole ball path with the match's rules (`Storage`): the intake collects until storage is full (slot 4 beam), then stops; the transfer runs until the slot 1 beam sees a ball, then holds it (at `Transfer.HOLD_POWER` against `transfer2`, which runs backward), and runs again once slot 1 clears. The "Intake" and "Transfer" lines say what each is doing and why. It needs all three beams for this; with one missing it says which, the intake never stops and the transfer holds against `transfer2`. Cross turns the wheel on, closed loop at the RPM `ShotSolver.solveShot` gives for the distance to the cell (zero velocity, no shooting on the move; `ShooterTest.TARGET_RPM` doesn't drive it, and the turret aims from the same solution; D-pad up/down trims it by `ShooterTest.RPM_STEP_BIG`). Holding RB with the wheel on feeds at once: the intake and transfer at `ShooterTest.FEED_POWER` and `transfer2` forward at `Transfer.TRANSFER2_SHOOT_POWER`. Let go and the rail goes back to collecting, with `transfer2` backward again. LT reverses the rail. Watch that the first ball stops at slot 1 before the wheel: `transfer2`'s backward power is what keeps it out, and the transfer motor floats, so it coasts a little after it stops. If a ball rolls in, raise `Transfer.TRANSFER2_IDLE_POWER`'s size, or lower `Transfer.COLLECT_POWER` (or `Storage.DEBOUNCE_MS`). Turret tracking is on from Start (Square turns it off and on; set the turret up in step 5 first): the turret aims at the goal. The pose carries over from the last OpMode (relocalize with driver 2 if it is wrong; with none saved it starts at NEAR_RIGHT, untrusted), and the turret keeps pointing at the cell (`ContinuousTest.FAR_CELL` picks which) while you drive. The "Pinpoint" line shows the device status, loop time and firmware. If the heading freezes, write that line down before power cycling (READY with a loop time: the Pinpoint's IMU stopped; FAULT_BAD_READ or NOT_READY: the whole device stopped answering, so check its cable and power), then try Share with the robot still: it resets the Pinpoint and its IMU and puts the pose back where it was.
- [ ] `Transfer.HOLD_POWER`: with a ball held at slot 1 against `transfer2`, the lowest power that keeps it seated without the motor straining.
- [ ] `Transfer.TRANSFER2_SHOOT_POWER` (0.7): in Shooter Test with the wheel on and balls loaded, every ball at slot 1 must go into the wheel. Lower it only if balls bounce off the wheel.
- [ ] `Transfer.TRANSFER2_IDLE_POWER` (-0.3, backward): in Storage Test with balls loaded and not shooting, the least backward power (move it toward 0) that keeps the ball at slot 1 out of the wheel without fighting the transfer. Too strong and balls jitter or the transfer strains against it.
- [ ] `Intake.COLLECT_POWER`, `Transfer.COLLECT_POWER`: lower them if balls jam or bounce. The intake never gets more than `Intake.MAX_POWER` (0.8) either way, whatever these say.
- [ ] `Intake.REVERSE_POWER`, `Transfer.REVERSE_POWER` (both -1.0, the unjam power): hold Circle with balls loaded. They must back out without flying out of the intake. Move them toward 0 if they do.
- [ ] `Storage.FULL_HOLD_MS`: feed balls one at a time. "Full" must only appear on the 4th. Raise it if a passing ball triggers full. Full also needs the slot 1 and slot 3 beams blocked (`Storage.update()`), so a ball that stops in the slot 4 beam with room ahead doesn't stop the intake.
- [ ] `Storage.DEBOUNCE_MS`: raise it (in ms) if the count flickers. A beam change only counts after it holds this long.
- [ ] Watch the count go 0, 1-2, 2-3, 4 as balls come in (1 and 2 balls look the same: no slot 2 beam).

## 4. Servos (Servo Position Finder OpMode)

- [ ] `FlowerIntake.UP_POSITION`, `FlowerIntake.DOWN_POSITION`: find them on the **left** servo. The right one is reversed in code.
- [ ] `FlowerIntake.RIGHT_REVERSED`: in Main TeleOp, LB must move both servos the same way. Flip it right away if they fight, or the servos can burn out.
- [ ] Check the flower intake reaches into a real FLOWER's Retrieval Opening (3.55 in. tall) and pulls POLLEN out.

## 5. Turret (Turret Test OpMode)

The turret is two positional servos (`turret`, `turret2`) turning it together, with limited travel. There is no sensor on it, so measure angles with a protractor or by eye against the robot's edges; the code estimates the angle from the servo command and `Turret.TURRET_DEG_PER_SEC`. Raw mode first (Cross toggles; it starts in raw): both servos go to `TurretTest.RAW_POSITION`, left stick X moves it slowly and the bumpers by 0.01. The screen shows "Raw position means": the angle the code thinks the raw position is. `TurretTest.TURRET1_ON` / `TURRET2_ON` (Panels page "TurretTest", any mode) make one servo go limp (signal cut), so the turret turns on the other one alone; "Turret servos" on the screen says which is limp.

Measured (Dec 2026), with how to redo each: `CENTER_POSITION` 0.15, `DEG_PER_POSITION` 90 / 0.19, `REVERSED` false, `TURRET2_REVERSED` true, `TURRET2_OFFSET` 0.015, `MAX_SERVO_POSITION` 0.98. The turret's travel is not set by hand: `Turret.minDeg()` / `maxDeg()` are the angles where both servos stay inside `MIN_SERVO_POSITION` to `MAX_SERVO_POSITION`, about -54.5° to +393.2° with these numbers (more than a turn, so every aim is reachable). The aiming screen's "Turret servo" line shows the limits.

- [x] `Turret.TURRET2_REVERSED`: raw mode, `TURRET2_ON` false, move the stick and watch which way the turret turns. Then `TURRET1_ON` false and `TURRET2_ON` true: the same stick move must turn it the same way. If it turns the other way, set `TURRET2_REVERSED` true (it mirrors turret2's position, 1 - position). Do this before the offset.
- [x] `Turret.TURRET2_OFFSET`: `TURRET2_ON` false, pick a raw position and mark where the shooter points (tape on the robot). Then `TURRET1_ON` false and `TURRET2_ON` true: move `TURRET2_OFFSET` until it points at the mark again. Check at a second position, then turn both on: they should hold without buzzing.
- [x] `Turret.CENTER_POSITION`, `Turret.DEG_PER_POSITION`: note the raw position at 0° (front), 90° (left), 180° (back), 270° (right) and 360° (front again). Measured: 0.15, 0.34, 0.53, 0.72, 0.91, all on one straight line (0.19 per 90°). `CENTER_POSITION` is the 0° position and `DEG_PER_POSITION` is 90 / the step. If the steps come out uneven, the servo isn't linear: tell a programmer. Then "Raw position means" should match the protractor at each one (`TurretLimitsTest` checks all five).
- [x] `Turret.MAX_SERVO_POSITION` (0.98), `MIN_SERVO_POSITION` (0): the servo misbehaves above 0.98 (both servos are the same model). Neither servo is ever sent past these, in aiming or raw mode; raw mode's "Turret" line says "clipped" when `RAW_POSITION` is past them. If a turret ever hits a stop or pulls wires inside this range, narrow these, not the angles.
- [ ] `Turret.TURRET_DEG_PER_SEC` (300, a guess): aiming mode, Square (step test, `STEP_DEG` 90). Film a step and time it: 90 / seconds = this. "On target" must not show before the turret really stops; if it does, lower it.

Aiming mode. The target is `TurretTest.TARGET_DEG`, live on the Panels page "TurretTest": type an angle there, or D-pad picks 0 / 90 / -90 / 180 and bumpers nudge ±10°. Square starts a step test (the target jumps `STEP_DEG` and back every `STEP_MS`). Triangle starts a sweep (the target turns at `SWEEP_DEG_PER_SEC`); past the limits the turret waits at the nearest one and the screen says "past the limits".

- [x] `Turret.REVERSED`: a positive target (D-pad left, 90) must turn the turret **counter-clockwise** (seen from above).
- [ ] Step test: the measured angle should settle on the target. If it stops a few degrees short at some angles, `DEG_PER_POSITION` or `CENTER_POSITION` is off: check them at 90, 180 and 270 too.
- [ ] `Turret.ON_TARGET_DEG`: largest aim error that still scores. Find it with the shooter running (step 7).

## 6. Shooter (Shooter Test OpMode)

**Before the first spin:** in Shooter Test, with the wheel off, hold Square to run the one shooter motor (`shooter`) open loop at low power (`ShooterTest.MOTOR_TEST_POWER`, 0.2 by default). It must push the shooting direction. If it doesn't, flip `Shooter.REVERSED` in Panels (works live). It starts true, a guess for the new shooter.

- [ ] `Shooter.REVERSED`: the motor pushes the wheel in the shooting direction.
- [ ] `Shooter.ENCODER_REVERSED`: RPM reads positive while shooting. The encoder cable must be on the `shooter` motor's own port, and then this flag must equal `Shooter.REVERSED` (both true or both false): the encoder counts the way the motor really turns.
- [ ] The "Shooter parts" line shows each part's power.
The control is GNCE Ditto's: `KV` x target plus a strong `KP` x error, voltage-compensated. The power never goes below `MIN_POWER` (0), so over target the wheel coasts down: driving it backward draws about 15 A. Defaults are Ditto's gains turned into RPM (`KV` 0.000181, `KP` 0.007, `KF` and `KI` 0), set for the old two-motor wheel: with one motor the wheel needs more power for the same speed, so expect `KV` to go up. First check "Shooter RPM" reads positive with the wheel on (flip `ENCODER_REVERSED`). If RPM stays far under target while "Shooter power" sits at 1.00, the motor is flat out: the battery is low, or the target is past what one motor can reach.
- [ ] `Shooter.KV`: set `KP` to 0, then raise `KV` until the wheel settles just under target at 2000, 3500 and 5000 RPM. Put `KP` back.
- [ ] `Shooter.KP`: raise it until the wheel gets back fast after a ball; lower it if the power jumps around a lot at a steady target.
- [ ] `Shooter.KF`, `Shooter.KI`: Ditto ran neither. Only if it still settles off target after KV and KP.
- [ ] `Shooter.KD` (and `D_FILTER`): leave it at 0 unless it overshoots with KI in, and then no more than about 0.0002. The RPM reading moves in steps of about 43, so one step reads as a huge acceleration. A big KD kicks full power at every step down, and the motors can't brake back, so the wheel settles hundreds of RPM above target (0.008 held it about 400 over).
- [ ] `Shooter.WATCHDOG_MS`: only if the watchdog trips on a normal spin-up, raise it (or lower `WATCHDOG_MIN_RPM`). Main TeleOp and the autos spin the wheel up in the first loop after Start, every time, so watch for `SHOOTER_OFF` right after Start.
- [ ] `Shooter.RAMP_DOWN_RPM_PER_SEC` (3000): drop `TARGET_RPM` by 500 and watch the RPM come down (the "Shooter RPM" line says "sliding down" meanwhile). Lower it if the wheel dips under the new target; raise it if the wheel gets there long before "At speed" turns true. Shots wait for the true target either way.
- [ ] Fire 4 balls (RB) and watch RPM through the burst. Recovery should be quick, with no big overshoot; `KP` sets it.
- [ ] `Shooter.RPM_TOLERANCE`: the largest RPM error that still scores at mid range. Not under 90: the 28-count encoder's reading moves in steps of about 43 RPM, so a tighter band flickers on and off (it was 75, now 90 for this reason).
- [ ] Coast-down: the shooter's motors float, so the wheel can't brake. In Shooter Test with the wheel on, press D-pad down once or twice (100 RPM each) and time how long the wheel takes to slow down 100 to 200 RPM. Driving toward the HIVE and a driver-2 trim down both lower the target, and `atSpeed()` holds off a burst until the wheel gets there. If that takes too long, tell the programmers to add braking or a small reverse power.

How a burst fires in Main TeleOp (`robot/FireControl`): fire is continuous. Once the shot has stayed ready for `READY_HOLD_MS`, the rail feeds at once, at `ShotTables.SHOT_FEED_POWER` (with `transfer2` forward into the shooter), until RB is let go. So the fire rate comes from that feed power (step 7), not from stopping between balls, and the wheel slowing as balls go through is expected. Mid-burst the rail only pauses (the transfer stops, `transfer2` goes back to holding) while the aim is off or the wheel is more than `BURST_RPM_FLOOR` under its target. The shot counter (an RPM dip) only reports shots: in TeleOp it never stops the rail.

- [ ] `FireControl.SHOT_DIP_RPM` (150): in Shooter Test, turn the wheel on (it fires nonstop) and watch RPM as a ball goes through. Set it a bit under the smallest dip you see. A shot counts when the RPM falls this far below the highest reading of the last `DIP_WINDOW_MS`, wherever the wheel was against its target. Keep it at least 86 (2 steps of the 43 RPM reading) plus what the wheel coasts down in `DIP_WINDOW_MS`. Counted shots show on the "Fire" line in Main TeleOp, and auto's `shoot()` ends on the first one (step 9).
- [ ] `FireControl.DIP_WINDOW_MS` (100): in Shooter Test, longer than a ball's dip takes to reach `SHOT_DIP_RPM`, and far shorter than the wheel takes to coast down `SHOT_DIP_RPM` with the power off (Cross turns the wheel off: do it at full speed and time it).
- [ ] The rest of `FireControl` is **tuned in Main TeleOp, not Shooter Test.** Shooter Test skips `FireControl`: with the wheel on it just runs the rail at `ShooterTest.FEED_POWER` (and `transfer2` forward), nonstop.
  - [ ] `FireControl.READY_HOLD_MS` (40): raise it if bursts start while the turret is still settling.
  - [ ] `FireControl.BURST_RPM_FLOOR` (600): hold RB with 4 balls and watch the lowest RPM during the burst. Set this well past that sag, so a normal burst never pauses; lower it if the last balls of a burst fall short. 0 turns the check off.
  - [ ] `FireControl.NO_SHOT_WARN_MS` (400): a bit longer than the slowest time from the rail starting to the first shot counted. When the rail runs this long with no shot counted, the "Fire" line adds "no shot seen ... jam?". It is only a note: nothing stops.

## 7. Shot tables (`robot/shot/ShotTables.java`)

The shooter is a topspin undershooter with a fixed hood, so the RPM sets the range. It comes from one table, `ShotTables.SHOT_RPM`: rows of {distance to the aim point in inches, RPM}, interpolated between rows. Four rows are measured on the current shooter (Dec 8 2026), all facing the HIVE with the back toward the far wall: 28.4 in (4100: on the red/blue center line, back of the robot on the first tile line from the far wall, 27° off the front), 39.9 in (3200, 14° off the front), 50.3 in (3450: center line, back on the far wall, 15° off the front) and 70.2 in (3750: the GARDEN corner on the far wall, back in the corner, 47° off the front). The RPM is lowest around 40 to 45 in and climbs fast closer in: with a fixed hood a close shot must rise steeply to the opening, so the ball needs more speed. The other rows (26, 32, 35, 45, 60 in) come from a fixed-angle, no-drag model fitted to those four shots and bent to pass through each one. The model says nothing reaches the opening below about 22 in, and 24 in is past the wheel's top speed (about 1 / `Shooter.KV`, 5500), so the 26 in row (4750) is the closest the table goes: below it the table holds 4750, which likely won't score, so raise `SHOT_MIN_DISTANCE` to the closest distance that really scores. Past 70.2 in the table holds 3750. The older 31 and 47 in shots (3700, 4500) were on the shooter before the rebuild and no longer apply. The 47° corner shot fell within 80 RPM of what the head-on shots predicted, so the angle off the front moves the RPM little and the table goes by distance only; if two spots at the same distance from different angles need RPMs 150 or more apart, tell the programmers. The distance is to the cell shifted by `AIM_SHIFT_IN` (and, with `LEAD` on in step 11, led for the robot's motion). Main TeleOp refuses shots (`OUT_OF_RANGE`) closer than `SHOT_MIN_DISTANCE` (20) or farther than `SHOT_MAX_DISTANCE` (72). Panels can change the numbers but can't add or remove rows; to add a row, edit the code. Keep the distances increasing from top to bottom (a warning shows if they aren't).

- [ ] `ShotTables.SHOT_RPM`: in Shooter Test, stand at each row's distance (the screen shows the distance and the table's RPM there), set the RPM with `TARGET_RPM` or the D-pad until shots score reliably, and put it in that row. Then fire between rows; where a shot misses, add a row there. Try a few spots at the same distance from different angles around the cell: if they need different RPMs, tell the programmers.
- [ ] `SHOT_MIN_DISTANCE` / `SHOT_MAX_DISTANCE`: the closest and farthest distances where shots really score.
- [ ] `ShotTables.IDLE_RPM` (2200, which scored in Shooter Test one tile off the GARDEN at the AUDIENCE cell): in Main TeleOp and the autos the wheel spins from Start to the end of the OpMode, and before the first aim (no alliance, a NaN pose, the wrong half with passing off) it spins at this RPM; after that it keeps the last aim's RPM. Set it near the RPM the robot shoots at most, so the first shot doesn't wait for a long spin-up.
- [ ] `ShotTables.AIM_SHIFT_IN` (2, a guess): from the side the turret aims this far across the opening toward the HIVE wall that faces the robot, times the sine of the angle (0 head-on). It never goes past that wall (`Field.CELL_OPENING_HALF_WIDTH`, 10), whatever it is set to. Fire from the GARDEN corner and from straight beside the HIVE: balls catch the near edge = raise it; bounce off the far wall and out = lower it. 0 turns it off.
- [ ] For each shot, find the RPM that scores reliably. Shooter Test needs no break beams, and the Pinpoint gives the distance: it keeps the pose from the last OpMode (stop and start it freely), and with none saved in the last `POSE_MAX_AGE_SEC` (600 s) it starts at the NEAR_RIGHT corner, trusted (driver 2's Cross spot: intake flat on the alliance wall, side flat on the audience wall), so put the robot there in init and check the Panels drawing matches, then push or drive it to the spot, and it shows the pose and the distance to the cell (`FAR_CELL` picks which), with the robot drawn on the Panels field. Set the RPM there with `TARGET_RPM` (or the D-pad).
- [ ] Repeat a few distances with the **other** cell up to check one table works for both.
- [ ] `SHOT_FEED_POWER`: the rail's power for the whole burst, so it sets how fast the balls go out. Lower it at long range if back-to-back balls miss because RPM hasn't recovered.
- [ ] Check the robot can't reach a spot closer than the table's first row. If it can, add a row (in the code).
- [ ] Passing: in Main TeleOp, pick an up cell with driver 2's LB or RB, drive to the other half and fire. The robot passes to the pass target on its own half, and the Goal line says `wrong half: passing`.
- [ ] `ShotTables.PASS_RPM`: put the robot at measured distances from the pass target and find the RPM that lands the ball there, like `SHOT_RPM`. Do it from both halves.
- [ ] G405: from the far end of `PASS_RPM`'s distances, check that no pass can leave the field. A ball sent out of the field is a MAJOR FOUL. Until the table is filled and this is checked, set `FireControl.PASS_ENABLED` to false: firing from the wrong half then does nothing.
- [ ] `Field.PASS_TARGET_RED_X/Y`: pick where passes should land. Now a placeholder at (24, 106) for red's far half; the audience half's target is the same point mirrored across the center line, and blue's are mirrored across x. Check real passes land there on both halves.
- [ ] `ShotTables.PASS_FEED_POWER`: the rail's power while passing. Lower it if back-to-back passes land short or scatter.

`SHOT_FLIGHT_TIME` only matters for shooting while moving (step 11).

## 8. Field and relocalizing (`field/`)

The field numbers (`Field.SIZE`, `Field.RED_HIVE_X`, `Field.FAR_CELL_Y`, `Field.AUDIENCE_CELL_Y`, `FieldZones`, `IntakePoses.GARDEN_LINE_LENGTH`) follow Pedro Visualizer's 141.5 in. field and the Competition Manual, and agree with the official field CAD, so they don't need measuring. Visualizer points copy into the code 1:1. `FieldZones.ROBOT_HEIGHT` is the robot's height from CAD: change it if the robot gets taller. Where each number came from is in `TELEOP_PLAN.md`, "Field coordinates".

TeleOp only shoots after a corner relocalize (or a fresh auto), so this step is part of the minimum.

- [ ] `Field.CENTER_TO_INTAKE_WALL`: push the intake flat against a wall and measure from the wall to the turret center (CAD says 7.99 in.). If the wedges or something else touches first, measure to that instead.
- [ ] `Field.CENTER_TO_SIDE_WALL`: the same for the robot's side (CAD says 5.87 in.). Check that nothing sticks out sideways past the chassis.
- [ ] Relocalize in all 4 corners with driver 2 (D-pad down = near left, Cross = near right, D-pad up = far left, Triangle = far right), on both alliances, then drive to a taped spot and check the pose. Near is our own alliance wall (intake facing the driver), far is the other one (intake facing away).
- [ ] The two heading-only buttons (D-pad left = left side wall, Circle = right side wall): push the intake flat on the side wall and press. The heading should read 90° / 270° on red and 270° / 90° on blue (left / right), and x and y must not change. With the pose NaN, nothing should happen.
- [ ] Driver 2's LB and RB pick the cell on the driver's left and right: on red, LB makes the Goal line say `FAR up`; on blue, LB says `AUDIENCE up`.

**Phase 1 done:** play a full TeleOp match. Relocalize, intake, shoot standing still from near and far, unjam, use the flower intake.

# Phase 2: Autonomous and competition

## 9. First autonomous (`opmodes/auto/AutoTemplate.java`)

The goal is a simple auto that scores the 4 preloaded POLLEN and parks, with plain `RobotCommands` (no AgateFlow). Every pose in an auto has a `TODO(9)`. Copy `AutoTemplate` for each real auto, fill in the poses, and delete each TODO once its value is measured. A pose is three fields (`_X`, `_Y`, `_HEADING_DEG` in degrees) so you can try it live in Panels. The building blocks are in `robot/commands/RobotCommands.java`.

- [ ] Measure each start pose, with the robot sitting where it starts. Write it for red; the robot flips it for blue. Run it once on blue to check the flip.
- [ ] Pick the shooting spot and check its distance to the cell is inside the `ShotTables` range.
- [ ] Test the commands one at a time on the field, in this order:
  - [ ] `driveTo` a short distance.
  - [ ] `shoot()` with 1 ball.
  - [ ] `shootAll()`.
  - [ ] `shootContinuous()` standing still. Moving needs step 11 done.
- [ ] `AutoTemplate.DRIVE_TIMEOUT_MS` (4000 ms by default): time the drive to the shooting spot, then add margin. Pedro never gives up on a path by itself, so without a limit a blocked robot waits there for the rest of auto. Give every drive in a real auto a limit (`driveTo(pose, ms)`).
- [ ] `RobotCommands.SHOOT_ONE_TIMEOUT_MS`, `RobotCommands.SHOOT_ALL_TIMEOUT_MS`: time a normal 1-ball shot and a full burst, then add margin. Long enough that a good shot never times out, short enough that a misfeed doesn't eat the auto.
- [ ] `shoot()` holds shoot until one shot is counted, and `FireControl` stops the rail the moment it is (`Robot.stopAfterOneShot`). It relies on `FireControl.SHOT_DIP_RPM` from step 6: a shot that isn't counted keeps the rail feeding until `SHOOT_ONE_TIMEOUT_MS`, which can send more balls.
- [ ] `RobotCommands.LAST_BALL_MS` (300): `shootAll()` and `shootContinuous()` keep shoot held this long after storage reads empty, because the last ball has left the beams but not yet reached the wheel, and letting go stops the rail at once. Run `shootAll()` with 4 balls and watch the last ball. Raise it until the last ball always reaches the wheel before the rail stops; lower it to end bursts sooner.
- [ ] `RobotCommands.RETRY_UNJAM_MS`: jam a ball on purpose and run `shootAllWithRetry`. Raise it until the retry frees the jam, but balls must not come out of the intake. `RobotCommands.SHOOT_RETRIES`: each retry can cost `RETRY_UNJAM_MS` + `SHOOT_ALL_TIMEOUT_MS`, so set it to 0 if retries never fix anything.
- [ ] Replace the placeholder routine with the real one, and delete the `@Disabled` line.
- [ ] Zenith autos (`autos/`): `autos/robot.json` holds the numbers Zenith plans and times with. Every value has a `provenance`. Those that say APPROX or PLACEHOLDER are guesses (CAD and `DriveModel` fallbacks). Replace each with a measured value and rewrite its `provenance`:
  - [ ] Footprint: measure the robot's length and width with the flower intake up, and the box's offset from the turret center, with a tape measure.
  - [ ] Forward and strafe top speed, and the brake distances: use the ForesightTuner output from step 2. Acceleration and turn speed: use the `DriveModelTuner` output from step 13.
  - [ ] The step times for `shoot`, `shootAll` and `shootAllWithRetry`: use the times you measured above for `RobotCommands`.
- [ ] `TeamZenithRobot.PATH_TIMEOUT_SECONDS` (6): a path in a Zenith auto with no `timeoutS` of its own gets this, divided by its speed fraction. Time the longest path in your autos at full speed, then add margin. Too short cuts a good path off; too long lets a stuck robot push for the rest of auto.
- [ ] Calibrate Zenith's estimates from the real robot: run each auto on the field, save the traces, and run `npx -y @horizon36596/zenith-cli@0.1.2 calibrate --write` on them. The sim has never been compared with the real robot, so its times are not a promise. `calibrate --write` labels the result "CALIBRATED FROM SIM". Change that label to "CALIBRATED FROM ROBOT" by hand, and only when the traces came from the robot.
- [ ] Solo Auto start pose (`autos/solo-auto.auto.json`, and the same pose in `autos/solo-path.auto.json`, field pose (55.16, 5.87, 180°)): front edge on the 2nd tile line, side on the audience wall. Measure it on the field, then re-run both sims once Foresight is tuned.
- [ ] Park pose (`autos/waypoints.json`, waypoints `park-solo-auto` and `park-solo-path`, both field pose (6.5, 105, 90°)): the red LOADING ZONE, side on our alliance wall, about 4.5 in. of tape past each end. Every Zenith auto parks at the waypoint named `park-` + its auto name, through AgateFlow's `ParkGuard` (`TeamZenithRobot`). Run an auto, let the park happen, and check the whole robot ends inside the tape on both alliances. Move the waypoint in Zenith, rewrite its `provenance`, and `deploy`. An auto with no such waypoint doesn't park, and says so on the Driver Station.
- [ ] After auto, start Main TeleOp and check there's no "POSE UNKNOWN" warning.

## 10. Before competition

- [ ] Copy every value changed in Panels back into the code. At events the robot plays on what is in the code.
- [ ] `MainTeleOp.FULL_TELEMETRY` = false in the code: only warnings and loop time, every 200 ms, instead of everything every loop.
- [ ] Panels off for the whole event, pits included: R704.D names FTControl Panels as prohibited, and it doesn't say "during MATCH play" the way R704.C does. Before the event, set `PanelsSettings.EVENT_BUILD` = true in the code and install the app. Panels then stays off at every app start, and so does its Limelight plugin, which opens ports even while Panels is off. To check, INIT the `Enable/Disable Panels` OpMode on the Driver Station (TeleOp list, group "Panels"): its screen says whether Panels is on. Then press Stop, not Start, since Start switches Panels until the next app restart. Without the event build, that OpMode is the only way to turn Panels off, and **Panels turns itself back on whenever the robot app restarts** (power cycle, Restart Robot, new code). After the event, set `EVENT_BUILD` back to false to use Panels again. The rule text doesn't say whether Panels may stay in the app while it's off. If an inspector wants it out of the app, that needs a code change, so ask the programmers before the event.
- [ ] INIT check (G304.H, G403): INIT Main TeleOp, then the auto, and watch the robot. Nothing may move or twitch until Start. Do it again once `Constants.create()` is filled in, and after any change to init code.
- [ ] Gamepads: both wired to the Driver Hub by USB, none on Bluetooth (R901, R904).
- [ ] Practice: a full match with both drivers, including relocalizing, picking the up cell, passing and zone fire.
- [ ] Check the ROBOT.md TBDs are all filled in.
- [ ] Deploy the Zenith autos again (`zenith deploy`) after the last edit, and INIT each one on both alliances. The sim reads `autos/` directly, but the robot plays the copy in `TeamCode/src/main/assets/autos/`.

**Phase 2 done:** a full match, auto into TeleOp, on both alliances.

# Phase 3: Make it better

## 11. Shooting while moving (`robot/shot/ShotSolver.java`)

Only after stationary shots are reliable.

- [ ] With `ShotSolver.LEAD` and `ShotSolver.PREDICT` off: shooting while still must work everywhere.
- [ ] `Shooter.KA` (and `TARGET_RATE_FILTER`): in Main TeleOp, drive straight toward and away from the HIVE with a ball stored and watch Shooter RPM. Raise KA from 0 until the wheel keeps up with the target without overshooting it.
- [ ] `Shooter.MAX_TARGET_RATE` (8000 RPM/s): with KA on, drive full speed straight at the HIVE and watch "target changing" in telemetry. Set it a little above the biggest number you see.
- [ ] Turn prediction (`robot/shot/TurnPredictor`, Panels page "TurnPredictor"), in Continuous Test with tracking on (Square) and prediction on (Triangle). Main TeleOp aims through the same `TurnPredictor.aim()`, so these numbers carry over. The turret leads the turn by how far the robot will turn in `LEAD_SEC`:
  - `MAX_TURN_RATE_DEG_PER_SEC`: hold the turn stick fully (no drive stick, no slow mode) and read "Yaw rate predicted / measured" once steady. Put the measured number here; then both match.
  - `TURN_TIME_CONSTANT_SEC`: snap the turn stick fully and back. Predicted should rise and fall with measured: raise it if predicted gets there first, lower it if measured does.
  - `LEAD_SEC` (0.08): turn in place and watch the Panels field. Raise until the orange turret line stops trailing the yellow goal line, lower if it runs ahead. Triangle turns prediction off to compare.
- [ ] `ShotTables.SHOT_FLIGHT_TIME`: slow-motion video of shots at near, mid and far distances. Count frames from leaving the wheel to entering the cell.
- [ ] Turn `LEAD` on. Drive slowly past the HIVE at a steady speed and fire. A ball that lands ahead of the cell along the driving direction means the flight times are too short; one that lands behind means they are too long.
- [ ] Turn `PREDICT` on. It solves from where the robot is about to be, not where it is: the turret aims from `TURRET_LATENCY_SEC` ahead, the distance, RPM and lead come from `RELEASE_LATENCY_SEC` ahead (when the ball leaves), and Pedro's velocity, which runs `VELOCITY_LATENCY_SEC` behind, is moved forward using the acceleration. Tune them in this order:
  - [ ] `ShotSolver.RELEASE_LATENCY_SEC`: about one loop ("Loop" in telemetry, usually 0.02 to 0.04 s). It is **not** the time the rail takes to feed a ball: the turret and RPM keep re-aiming every loop while the ball travels, so the last aim before it leaves is only about a loop old. (GNCE Ditto could use their feed time because their ball sat against the wheel.)
  - [ ] `ShotSolver.TURRET_LATENCY_SEC`, how long the turret takes to get to a new angle: drive past the HIVE at a steady speed, then spin in place. If the turret lags behind the cell, raise it; if it aims ahead, lower it.
  - [ ] `ShotSolver.VELOCITY_LATENCY_SEC`, how far Pedro's velocity lags: drive past the HIVE, brake hard to a stop and fire right away. A ball that lands behind the cell (seen along the way the robot was driving) means the robot still thinks it's moving: raise it. One that lands ahead: lower it. At a steady speed it changes nothing, so only brakes show it. If raising it stops helping on the hardest brakes, raise `ShotSolver.MAX_ACCEL` toward `DriveModel.TRACTION_ACCEL`.
  - [ ] `ShotSolver.MAX_ANGULAR_ACCEL` (20 rad/s²), the same cap for turning: only if PREDICT's turret aim lags when the robot starts or stops spinning hard, raise it. If the aim twitches while turning steadily, lower it.
  - [ ] `ShotSolver.USE_ACCEL`, `ShotSolver.ACCEL_FILTER`: the acceleration estimate behind the velocity correction and the prediction. Only if the turret twitches while driving at a steady speed, raise `ACCEL_FILTER` toward 0.9 (0 = no smoothing; higher sees a brake later). If that doesn't settle it, set `USE_ACCEL` to false: PREDICT then assumes a constant speed, and `VELOCITY_LATENCY_SEC` does nothing.
- [ ] Try shooting while braking and while turning. Write down what misses for the next round of code.

## 12. Driver feel, feedback and loop time

- [ ] `Drive.DRIVE_CUBIC`, `Drive.TURN_CUBIC`: the stick curve, to the drivers' taste. Higher = finer control near the center, same top speed.
- [ ] Heading hold (`Drive.HOLD_HEADING`, Panels page "Drive"; telemetry "Heading hold" shows the held heading): strafe left and right with the turn stick centered and raise `HEADING_KP` until the heading stays put; lower it if it wobbles. Raise `HEADING_KD` if it overshoots and swings back. Spin fast and let go of the turn stick: if it snaps back toward where you let go, lower `HOLD_HEADING_BELOW_DEG_PER_SEC`. `HEADING_MAX_POWER` (0.5) caps how hard it turns. If the drivers dislike it, set `HOLD_HEADING` false.
- [ ] `Field.CELL_SWITCH_BAND`: drive across the middle of the field. The aim should switch cells once, not flicker. With an up cell picked, the Goal line should switch between `shooting` and `wrong half: passing` once.
- [ ] `MainTeleOp.TURRET_TRIM_RATE_DEG_PER_SEC` (4°/s), `MainTeleOp.RPM_TRIM_RATE_PER_SEC` (75 RPM/s): driver 2 practice with the left stick (turret) and the right stick (RPM). A typical miss should take about a second of full stick to fix. Raise a rate if fixing takes too long, lower it if the trim is hard to stop in the right place.
- [ ] `MainTeleOp.TRIM_STICK_DEADBAND` (0.15): raise it if a resting stick still moves a trim; lower it if a small push does nothing.
- [ ] `MainTeleOp.TRIGGER_THRESHOLD` (0.5): raise it if a resting finger fires LT; lower it if a full pull doesn't register.
- [ ] `Feedback.WARNING_*`: the warning pulses. Long enough to feel, short enough not to annoy. `WARNING_COOLDOWN_MS` stops a flickering warning from buzzing nonstop.
- [ ] `Feedback.FULL_STRENGTH`: the constant storage-full rumble. Soft enough to drive with, strong enough to notice.
- [ ] `Feedback.RELOCALIZE_STRENGTH`, `Feedback.RELOCALIZE_MS`: the relocalize buzz on both gamepads, one short, strong pulse that can't be mistaken for the 3-pulse warning and is long enough to feel while driving. Check that driver 1 feels it too, and that it comes after a warning buzz instead of cutting it off.
- [ ] The gamepad light only works on PlayStation-style controllers. Check yours.
- [ ] `ShootingZone.RED_FAR_CORNERS` (Panels page "ShootingZone"): the trapezoid zone fire shoots from. Now a placeholder, for red with the FAR cell up: (48, 104), (68, 104), (90, 135), (26, 135). Turn zone fire on (driver 1 Triangle) with `FULL_TELEMETRY` on, so Panels' field page draws the zone (yellow) and the robot's outline (green in the zone, red outside). Drive to points all along the zone's edge, with the robot just inside, and fire. Any part of the robot in the zone fires, so the whole trapezoid has to be where shots score: pull in any corner where shots miss, and push the edge out where good shots are left out. Keep the corners in order around the shape and the shape convex.
- [ ] The short side of the placeholder is about 20 in. from the cell's opening, right at `ShotTables.SHOT_MIN_DISTANCE`. If `OUT_OF_RANGE` shows near it and a burst waits, move the short side out, or lower `SHOT_MIN_DISTANCE` after checking shots there (step 7).
- [ ] Check the mirrored zones too: the AUDIENCE cell's (driver 2 picks it) and blue's. Each must sit in front of its own cell's opening on the field page.
- [ ] Zone fire itself: park in the zone with balls coming in and check they go straight through; drive out and check the rail stops at once; with zone fire off, check nothing fires in the zone while RB still fires everywhere.
- [ ] Watch "Loop" in telemetry with everything running. Goal: under 15 ms. Then set `MainTeleOp.FULL_TELEMETRY` to false and check again (it then sends every `TELEMETRY_INTERVAL_MS`, 200 ms).

# Phase 4: AgateFlow and auto pickups

AgateFlow (`agateflow/`) is the path planner. No match OpMode uses it yet (only the AgateFlow Benchmark test OpMode does), so none of this matters until an auto does.

## 13. AgateFlow setup

- [ ] After ForesightTuner, register `DriveModelTuner` in `pedro/TeamTuning.java` (the code is in a comment there), run it, and paste its output into `agateflow/DriveModel.java`. AgateFlow reads Foresight's gains from the follower itself. `DriveModel.TUNED_VOLTS` was written down in step 2.
- [ ] `DriveModel.TRACTION_ACCEL`: drive full power forward from a stop on tiles. If the wheels spin, lower it.
- [ ] `AgateFlow.ROBOT_RADIUS`: the farthest point of the robot from the turret center (a circle that covers the whole robot). `AgateFlow.CONTACT_RADIUS`: the nearest one (about 5.7 in. at the back).
- [ ] AgateFlow's outline: `AgateFlow.ROBOT_FRONT` and `AgateFlow.ROBOT_HALF_WIDTH` take their values from `Field.CENTER_TO_INTAKE_WALL` and `Field.CENTER_TO_SIDE_WALL` (step 8) when the app starts, so once step 8's numbers are in the code they match. A Panels edit to the `Field` values doesn't reach them until the next app start, so check they match. `AgateFlow.ROBOT_BACK`: tape from the turret center to the chassis back (CAD says 5.72 in.).
- [ ] `DriveModel.SETTLE_SECONDS` (0.10): drive a few short paths and time from the robot reaching the end to the follower saying it is done. Set it to that.
- [ ] Run the **AgateFlow Benchmark** OpMode (the robot doesn't move; without a follower AgateFlow can't add speed limits, so the FLOWER and GARDEN routes find no way). Write down the median and 90th percentile plan times. Plans that hit `AgateFlow.PLAN_TIME_LIMIT_MS` stop trying more routes. Then open Panels' field page (Pedro Pathing preset): D-pad left/right shows each plan, D-pad up switches alliance. Zones are magenta, the planned path blue, the predicted path green, the robot's outline orange with its intake end red. The zones must sit on the picture's HIVE frame ends and FLOWERS.
- [ ] `AgateFlow.PLAN_TIME_LIMIT_MS` (100): from the Benchmark numbers. Raise it if many plans hit it and come out slower than on the desktop; lower it if replans come back too late while driving.

## 14. Pickups: FLOWERS, GARDEN and floor POLLEN

- [ ] `IntakePoses.FLOWER_INTAKE_REACH`: with the flower intake down, measure from the turret center to where it touches the tiles (ROBOT.md says 275.3 mm, 10.84 in.). AgateFlow plans every `Route.flowerIntakeDown()` stretch with the robot reaching this far ahead.
- [ ] `IntakePoses.FLOWER_REACH_INTO_OPENING`, `IntakePoses.FLOWER_APPROACH`: drive into a real FLOWER with the flower intake down. It must reach the bottom POLLEN without the robot's front hitting the FLOWER.
- [ ] `RobotCommands.FLOWER_RAISE_MS`, `AgateFlow.FLOWER_INTAKE_RAISE_RUN`: film the flower intake coming all the way up and time it. `flowerUp()` waits `FLOWER_RAISE_MS` before the next command, so set it a little longer. Set `FLOWER_INTAKE_RAISE_RUN` to how far the robot backs away from a FLOWER in that time: after a `flowerIntakeDown()` stretch, AgateFlow plans that far with the intake still reaching out.
- [ ] Flower intake with AgateFlow: drive to a FLOWER with a `Route` that ends in `flowerIntakeDown()`, through `RobotCommands.withFlowerIntake(...)`. The intake must go down only for that stretch, stay down at the FLOWER, and the robot's front must not hit the FLOWER.
- [ ] `IntakePoses.GARDEN_WALL_GAP`, `IntakePoses.GARDEN_RUN_UP`, `IntakePoses.GARDEN_END_GAP`: drive along the GARDEN line toward the corner. The intake must pick up all 4 POLLEN without the robot rubbing the wall.
- [ ] `AgateFlow.PICKUP_SPEED`: `Route.pickUp` drives over each POLLEN at most this fast (in/s). Drive into a POLLEN at rising speeds and set it to the fastest that still picks it up every time.
- [ ] `AgateFlow.INTAKE_DEPTH`: drive slowly over a POLLEN and measure how far past the intake's front edge it is when the intake grabs it.
- [ ] `AgateFlow.INTAKE_HALF_WIDTH` (5.51 in.): measure the intake's opening across, where a POLLEN gets grabbed, and set this to half of it.
- [ ] `AgateFlow.PICKUP_RUN` (12 in.), the straight run into each pickup: pick up POLLEN that sits at an angle to the robot's way in. Raise it if the intake hits them crooked and misses; lower it if pickUp routes are slow.
- [ ] `AgateFlow.PICKUP_EXIT` (4 in.), how far past each pickup its speed limit stays on: raise it if the robot speeds up before the POLLEN is all the way in; lower it if it stays slow for long after.
- [ ] `AgateFlow.PICKUP_SIDE_MARGIN` (1 in.): raise it if POLLEN gets missed at the intake's edges; lower it if `Plan.skipped()` leaves out ones the intake could get.

## 15. AgateFlow on the field

Once an auto uses `AgateFlowCommands`:

- [ ] Watch the robot pass the zones. If it brushes them, raise `AgateFlow.SAFETY_MARGIN`; if paths go needlessly wide, lower it. A plan with a "closer ... than SAFETY_MARGIN asks" note is a near miss AgateFlow took anyway (`AgateFlow.NEAR_MISS_FRACTION`); if the robot brushes a zone on one of those, set it to 0 so AgateFlow refuses them instead.
- [ ] `AgateFlow.WALL_GAP`, `AgateFlow.WALL_CONTACT_SPEED`: AgateFlow lets any part of the robot touch the field walls, but plans it never to move into a wall faster than `WALL_CONTACT_SPEED` (in/s). Drive a route along a wall. Raise `WALL_GAP` if rubbing the wall slows the robot down or drags its heading round. Lower `WALL_CONTACT_SPEED` if the odometry pods skip or the robot jolts when it reaches a wall; raise it if wall runs are slow.
- [ ] `AgateFlowCommands.TIMEOUT_SCALE`, `AgateFlowCommands.TIMEOUT_EXTRA_SECONDS`: a drive gives up after `TIMEOUT_SCALE` x its estimate + `TIMEOUT_EXTRA_SECONDS`. Watch a few autos. Raise them if a drive times out close to its target, lower them if a stuck robot waits too long.
- [ ] `AgateFlowCommands.REPLAN_EXTRA_SECONDS`, `AgateFlowCommands.REPLAN_OFF_PATH` (8 in.): push the robot off its path by hand while it drives. It should replan once it is `REPLAN_OFF_PATH` off its predicted path, and not from normal wobble, and the drive must still end.
- [ ] `AgateFlowCommands.MAX_DETOURS` (3): in a test OpMode, drop a vision zone in the robot's way a few times in one drive. It should go round each one and still end. Each detour gets its own plan's time, at most this many times per drive.
- [ ] `AgateFlowCommands.MAX_OVERTIME_SECONDS` (3): watch drives that run past their deadline. Raise it if one still closing in on its stop gives up; lower it if a crawling robot holds up the auto.
- [ ] `AgateFlowCommands.STOP_BRAKING_POWER`: the reverse power a drive brakes with when a new zone shows up within 30 in. ahead. In a test OpMode, add a vision zone 15 in. in front of the robot while it drives at full speed. It should stop short and straight, and the battery reading shouldn't drop under 9 V. Lower it if the wheels skid or the hub browns out.
- [ ] A route that gives "no plan" in a tight spot: AgateFlow never changes a heading the route asks for, and a fixed or linear heading crosses a gap at an angle, so the robot is wider across it. Try `Heading.tangent()`, a waypoint without a heading, or a through-waypoint just before the gap. The plan's notes also say when a waypoint was moved so the robot fits, or a pickup was left out.
- [ ] `ParkGuard.MARGIN_SECONDS` (1.5; every Zenith auto with a park waypoint uses it): run an auto that runs long. It must end parked with a little time to spare. Raise it if parking is late, lower it if it parks too early.
- [ ] `ParkGuard.MIN_PARK_LEAD_SECONDS` (3): parking starts at least this many seconds before the end, even when the estimate says less is enough. Run an auto that runs long and ends far from the park spot. Raise it if the robot is late even with a good estimate; lower it if parking cuts off scoring it had time for.
- [ ] `ParkGuard.REFRESH_MS` (250): run an auto that replans a lot. Raise it if replans come back late (they share the planning thread with park estimates); lower it if parking starts much earlier than needed.
- [ ] `ParkGuard.FALLBACK_SECONDS` (5): until a park estimate has worked, it parks this many seconds before the end. Block the park route with a vision zone in a test auto and check the robot still parks in time once it is clear.
- [ ] `EtaCalibration.TIME_SCALE` learns real/predicted drive time from each leg driven start to finish on its own plan that reached its stop (not the first leg of a replan, a leg the robot gave up settling on, or a `driveTo(estimate)` leg it joined partway). `EtaCalibration.LEARN_FILTER` (0.8) smooths it: each leg moves it a fifth of the way. After a few autos, copy `TIME_SCALE` from Panels into the code.
