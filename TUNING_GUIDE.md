# Tuning and measuring guide

How to measure and tune everything the code can't know until someone tries it on the robot or the field. The steps are in order of importance and in the order they depend on each other, so work top to bottom:

| Phase | Steps | Done when |
|---|---|---|
| 1. TeleOp, bare minimum | 1 to 8 | The robot plays a TeleOp match: it drives, intakes, counts balls, aims and scores standing still, and knows where it is after a relocalize. |
| 2. Autonomous and competition | 9 to 10 | A preloaded auto drives, scores and parks, and TeleOp starts with auto's pose. Ready to compete. |
| 3. Make it better | 11 to 12 | Shooting while driving, and the drivers like how it feels. |
| 4. AgateFlow and auto pickups | 13 to 15 | Autos plan their own paths, pick up POLLEN from FLOWERS, the GARDEN and the floor, and always park in time. |
| 5. Coax hood | 16 | Only once the coax hood is on the robot: the hood angle is solved from the wheel's real speed, so shots score from more places and bursts go faster. |

- **What's left:** `TODO_LIST.md`, built from the `// TODO(step): ...` comments in the code (Android Studio's TODO window shows them too), grouped the same way. Delete a TODO comment when its item is done.
- **"Only if" items:** many items say "raise it if ..." or "only if ...". If you never see the problem, the default is fine: delete the TODO and move on.
- **Live tuning:** every tunable is in **Panels** (robot Wi-Fi, then Panels in a browser), including the shot tables and auto poses. Changes are lost when the robot app restarts, so **copy every final value back into the code**. Panels is for practice only: the Competition Manual names it as a prohibited streaming tool (R704.D), so it stays off at events and the robot plays on the values in the code (step 10).
- Each item names where its value goes: `Class.FIELD`.

# Phase 1: TeleOp, bare minimum

## 1. Wiring and configuration

- [ ] Make the robot configuration on the Driver Station with the names in `robot/hardware/HardwareNames.java`. Write each port into the hardware table in `ROBOT.md`.
- [ ] Confirm all 8 motors and 4 servos (5 with the coax hood) show up (Driver Station, Configure Robot, Scan).

## 2. Drivetrain and localization (Pedro)

- [ ] Run the `Drive Test` OpMode first (no tuning needed). Hold the D-pad to spin one wheel at low power: up = frontLeft, right = frontRight, down = backRight, left = backLeft. Each must roll the robot forward, intake first. If a wheel goes backward, flip that motor's direction in `Constants.drivetrainConfig`. If a different wheel spins, the port is wrong. All four directions were flipped on 2026-10-25 (the sticks only drove right with their minus signs taken out), so do this check again.
- [ ] In `Drive Test`, check the sticks: left stick up drives toward the intake end, left stick left strafes left, right stick X left turns left. Right trigger held is slow mode. The sticks have Main TeleOp's curve (`Drive.DRIVE_CUBIC`, `Drive.TURN_CUBIC`), so half stick is well under half power. Intake, Transfer, Shooter and Continuous Test drive with the same code (`DriveTest.stickPowers`). The sticks have Main TeleOp's signs (a stick pushed up reads -1, so the code negates it), so if the robot drives the wrong way, fix the motor directions in `Constants.drivetrainConfig`, never the stick signs: a sign changed in Drive Test leaves Main TeleOp wrong.
- [ ] In `Drive Test`, Cross switches to field-centric, the same rotation Main TeleOp uses (`Drive.driverToField`). Point the intake away from you and relocalize with driver 2 (Cross puts the robot at `NEAR_RIGHT`, intake facing the driver; the pose carries over from the last OpMode, so relocalize if it is wrong): stick up must drive away from you whichever way the robot turns.
- [ ] In `Drive Test`, check the Pinpoint (Options zeroes the "Moved since Options" display: forward, left, turn; it doesn't touch the pose). Push the robot 48 in. forward by hand and "forward" reads 48. Push it 48 in. left and "left" reads 48. Turn it left and "turn" goes positive. Every test OpMode except AgateFlow Benchmark (Intake Test and Transfer Test too) needs the Pinpoint in the configuration, since they all share one pose (`opmodes/test/TestPose`, shown on each screen with the alliance). If x or y runs the wrong way, flip that pod's direction in `Constants.localizerConfig`.
- [ ] Pinpoint pod offsets: `ROBOT.md` has them from CAD, measured from the **turret center** (the robot's center in all our code). PinpointTuner confirms them; fix `ROBOT.md` if it disagrees.
- [ ] Run the tuners in order: `MecanumTuner`, `PinpointTuner`, `ForesightTuner`. They are registered in `pedro/TeamTuning.java`; only `Tests` gets added there later, once the Foresight output is pasted into `Constants` (see the TODO in that file).
- [ ] While ForesightTuner runs, write down the battery voltage as `DriveModel.TUNED_VOLTS`. Only AgateFlow uses it (step 13), but this is the only time to read it without running the tuner again.
- [ ] Paste their output into `pedro/Constants.java`. It already holds starting `drivetrainConfig` and `localizerConfig` values; the tuners' output replaces them. Fill in `create()` once `foresightConfig()` exists. The ForesightTuner output goes inside a `foresightConfig()` method, not in a field: the comment in that file shows how. Then every OpMode starts from a fresh config, and a path speed limit left on when an OpMode stopped can't carry over. Until this is done, Main TeleOp stops at init with an error saying so.
- [ ] Only if you change Foresight's braking settings (Pedro 3.0.1): set `maxDecelerationScale` or `maxDecelerationConstraint`, not both, since setting the scale throws the constraint away. `brakeAggression` above 1 overshoots the end of a path and below 1 stops short, the opposite of what Pedro's docs page says: raise it if the robot stops short.
- [ ] Run the Pedro `Tests` procedure (Localization, Line, Curve).
- [ ] Main TeleOp, red alliance: stick up drives **away from the driver**, stick left drives to the **driver's left**. Then the same on blue.
- [ ] Robot forward (heading 0) is the **intake end**. If Pedro's forward is the other end, the corner poses and the aiming are 180° off.
- [ ] `Drive.STICK_DEADBAND`: raise it if the robot creeps with the sticks let go.
- [ ] `Drive.HOLD_WHEN_STOPPED`: drive around and let go. If holding feels jumpy, set it to false.
- [ ] `Drive.HOLD_BELOW_SPEED`: with the sticks let go, the robot coasts until it's slower than this (in/s), then holds its pose. Raise it if it rolls on before holding. Lower it if the hold feels jumpy.

## 3. Storage and rail (Storage Test OpMode)

- [ ] First, `Door.CLOSED_POSITION` and `Door.OPEN_POSITION` (open 0.27, closed 0.07 for now): in Turret Test, Circle swings the door open and closed with the rail stopped, and the Panels edits (page "Door") move the servo live. Shooter Test's Triangle does the same (with `ShooterTest.USE_DOOR` on, the default). The Servo Position Finder OpMode works too. Storage Test holds the door closed, and the balls stack up against it for the rest of this section. `Door.USE_CR` stays off: it switches the door to a CR servo run on time (every open stalls on the open stop to re-zero it, driver 2's Square re-zeroes by hand; settings `REVERSED`, `STALL_MS`, `OPEN_HOLD_POWER`), kept for later.
- [x] `Storage.BLOCKED_READS_LOW` (true: a blocked beam reads low, checked on the robot). The beams are `beamSlot1` (slot 1), `beamSlot3` (slot 3) and `beamFull` (slot 4); there is no slot 2 beam. To check again, run Breakbeam Test (it moves nothing and needs only the beams; one missing from the configuration shows "not configured"). With nothing in them, every beam must read clear; block each by hand and it must read BLOCKED. If they're all backwards, flip this (Panels page "Storage"; the screen shows its value). One beam backwards while the others are right is wiring, not this flag. Then feed balls through by hand: each beam's block count must go up by one per ball, slot 4 first and slot 1 last. A "shortest" block under `Storage.DEBOUNCE_MS` is one the ball count would miss. Cross zeroes the counts.
- [ ] `Transfer.REVERSED` (Panels page "Transfer", default false): in Transfer Test, with no button held, the transfer end must move balls **toward the door**; LT must back both ends away. `Intake.REVERSED` (page "Intake") is already checked in Intake Test.
- [ ] After checking each shooter motor alone at low power in Shooter Test, run Continuous Test, the whole ball path with the match's rules (`Storage`): the intake collects until storage is full (slot 4 beam), then stops; the transfer runs until the slot 1 beam sees a ball, then holds it (against the closed door at `Transfer.HOLD_POWER`, or with the door left out, stopped), and runs again once slot 1 clears. The "Intake" and "Transfer" lines say what each is doing and why. It needs all three beams for this; with one missing it says which, the intake never stops and the transfer holds at the door (no door: stays stopped). Cross turns the wheel on, closed loop at the RPM `ShotSolver.solveShot` gives for the distance to the cell (zero velocity, no shooting on the move; `ShooterTest.TARGET_RPM` doesn't drive it, and the turret aims from the same solution; D-pad up/down trims it by `ShooterTest.RPM_STEP_BIG`). Holding RB with the wheel on opens the door and, once it is fully open, feeds with both rail motors at `ShooterTest.FEED_POWER`. While the door is still opening, or closing after RB is let go, both rail motors stop (as in Main TeleOp). LT reverses the rail motors, door closed. Turning `ShooterTest.USE_DOOR` off (Panels, then Init again) leaves the door out of Shooter Test and Continuous Test: RB feeds at once, and while not firing the transfer stops at slot 1 instead of holding there. Without a door, watch that the first ball stops before the wheel: the transfer motor floats, so it coasts a little after it stops. If the ball rolls in, lower `Transfer.COLLECT_POWER` (or `Storage.DEBOUNCE_MS`). Turret tracking is on from Start (Square turns it off and on; tune the turret in step 5 first): the turret and, with the coax hood, the hood aim at the goal. The pose carries over from the last OpMode (relocalize with driver 2 if it is wrong; with none saved it starts at NEAR_RIGHT, untrusted), and the turret keeps pointing at the cell (`ContinuousTest.FAR_CELL` picks which) while you drive. Cross turns the wheel on (at `COAX_RPM` with the coax hood). The "Pinpoint" line shows the device status, loop time and firmware. If the heading freezes, write that line down before power cycling (READY with a loop time: the Pinpoint's IMU stopped; FAULT_BAD_READ or NOT_READY: the whole device stopped answering, so check its cable and power), then try Share with the robot still: it resets the Pinpoint and its IMU and puts the pose back where it was.
- [ ] `Transfer.HOLD_POWER`: with a ball against the closed door, the lowest power that keeps it seated without the motor straining.
- [ ] `Intake.COLLECT_POWER`, `Transfer.COLLECT_POWER`: lower them if balls jam or bounce. The intake never gets more than `Intake.MAX_POWER` (0.8) either way, whatever these say.
- [ ] `Intake.REVERSE_POWER`, `Transfer.REVERSE_POWER` (both -1.0, the unjam power): hold Circle with balls loaded. They must back out without flying out of the intake. Move them toward 0 if they do.
- [ ] `Storage.FULL_HOLD_MS`: feed balls one at a time. "Full" must only appear on the 4th. Raise it if a passing ball triggers full. Full also needs the slot 1 and slot 3 beams blocked (`Storage.update()`), so a ball that stops in the slot 4 beam with room ahead doesn't stop the intake.
- [ ] `Storage.DEBOUNCE_MS`: raise it (in ms) if the count flickers. A beam change only counts after it holds this long.
- [ ] Watch the count go 0, 1-2, 2-3, 4 as balls come in (1 and 2 balls look the same: no slot 2 beam).

## 4. Servos (Servo Position Finder OpMode)

The door positions were found in step 3.

- [ ] `FlowerIntake.UP_POSITION`, `FlowerIntake.DOWN_POSITION`: find them on the **left** servo. The right one is reversed in code.
- [ ] `FlowerIntake.RIGHT_REVERSED`: in Main TeleOp, LB must move both servos the same way. Flip it right away if they fight, or the servos can burn out.
- [ ] Check the flower intake reaches into a real FLOWER's Retrieval Opening (3.55 in. tall) and pulls POLLEN out.
- [ ] `Door.OPEN_TIME_MS`: time from closed to fully open. Film the door in slow motion in Continuous Test with no balls: Cross turns the wheel on (the door only opens with it on), hold RB to open the door, let go to close it. Or, after step 6, start high and lower it until a ball catches the door.
- [ ] `Door.CLOSE_TIME_MS`: time from fully open to closed. The rail waits this long after a burst before pushing the next ball toward the door. Film it the same way. Or, after step 6, in Main TeleOp, start high and lower it until a ball reaches the door while it's still closing.

## 5. Turret (Turret Test OpMode)

Circle opens and closes the door in any mode (positions live in Panels, page "Door"), so the turret can be checked with the door in either place. Manual mode first (Cross toggles; left stick X drives the servo, capped at `Turret.MAX_POWER`):

- [ ] `Turret.SERVO_REVERSED`: stick **left** must turn the turret **counter-clockwise** (seen from above).
- [ ] `Turret.ENCODER_FULL_TURN_VOLTS`: turn the turret slowly through several full turns and watch "Encoder volts". Use the highest clean reading before it jumps back to 0 (Meta-Infinity found 3.2 V on the same encoder).
- [ ] `Turret.ENCODER_MIN_VOLTS`: same slow turns. Use the lowest clean reading just after the voltage drops at the wrap. Leave it 0 if it reads 0.000 there. Set it before `ENCODER_ZERO_DEG`, since changing it moves every angle a little.
- [x] `Turret.ENCODER_REVERSED` (true): the angle must **increase** when the turret turns counter-clockwise. If the two REVERSED flags disagree, aiming mode turns the turret off within about 1.5 s (the "TURRET OFF" line says "turned ... against its push"): fix the flags and restart the OpMode.
- [x] `Turret.ENCODER_ZERO_DEG` (-141.2): point the shooter straight out the robot's front and read "Turret raw encoder deg". Put that number here so "Turret angle" reads 0. The zero comes off before the `ENCODER_REVERSED` flip, so flipping that flag doesn't change it. Re-measure after changing either volts value.
- [ ] `Turret.KS`: manual mode sends the stick to the servo without KS, so changing KS there does nothing. Instead, push the stick very slowly and watch "Turret error / power". Note the power where the turret just starts to move, and set KS a little below it.

Aiming mode. The target is `TurretTest.TARGET_DEG`, live on the Panels page "TurretTest": type an angle there, or D-pad picks 0 / 90 / -90 / 180 and bumpers nudge ±10°. Graph "target" against "angle" (and "error", "power") in Panels while tuning. Square starts a step test (the target jumps `STEP_DEG` and back every `STEP_MS`), so a gain change shows on the next step without touching the gamepad. Triangle starts a sweep (the target turns at `SWEEP_DEG_PER_SEC`).

- [x] `Turret.FAR_KP`, `Turret.FAR_KD` (0.006, 0.0001): big moves (D-pad 0 to 180, or a step test with `STEP_DEG` 90 to 180). Fast, small overshoot.
- [x] `Turret.CLOSE_KP`, `Turret.CLOSE_KD` (0.003, 0.00015): small moves (bumper nudges, or a step test with `STEP_DEG` about 10). Settles without buzzing.
- [x] `Turret.CLOSE_ZONE_DEG`, `Turret.CLOSE_ZONE_BAND_DEG` (5, 3): CLOSE gains start once the error is under 2° (5 − 3) and stop once it is over 8° (5 + 3).
- [ ] Optional head start on `Turret.KV` (step 11): a sweep at a steady speed. Raise KV until "error" stays near 0 while the target turns. Re-check it in Main TeleOp by spinning the robot.
- [ ] `Turret.KS_RAMP_DEG`: adjust if it chatters near the target.
- [x] `Turret.D_FILTER` (0.0001, practically none): only if the turret buzzes, or the D number in "Turret P / I / D / F / KS" jitters while it holds still, raise it toward 0.5 (0 = no smoothing). Too high and D reacts late, so it overshoots more.
- [ ] `Turret.KI`, `Turret.I_ZONE_DEG`, `Turret.I_MAX_POWER`: only if it stops a degree or two short of the target and stays there (bumper nudges). Set `I_ZONE_DEG` a little above the biggest gap and `I_MAX_POWER` a little above `KS`, then raise `KI` from 0 until the gap closes without overshoot. In "Turret P / I / D / F / KS", I should grow while the turret is short and drop to 0 once it crosses the target.
- [ ] `Turret.MAX_POWER`: lower it if the gearing or wiring complains.
- [ ] `Turret.WATCHDOG_MS`: only if a normal big move (D-pad 0 to 180) trips the watchdog, raise it.
- [ ] Watch the "Turret stuck check" telemetry line. TEST now and then is fine: the turret stopped short on friction and gets a harder push. REST while nothing holds the turret means it didn't move even when pushed hard: check the encoder wiring and the turret for rubbing.
- [ ] `Turret.ON_TARGET_DEG`: largest aim error that still scores. Find it with the shooter running (step 7).

## 6. Shooter (Shooter Test OpMode)

**Before the first spin:** the two motors are geared together. If one runs the wrong way they fight. Test each motor alone at low power first. In Shooter Test, with the wheel off, hold Square to run only the left motor, or Circle to run only the right one (`ShooterTest.MOTOR_TEST_POWER`, 0.2 by default). Each must push the shooting direction. If one doesn't, flip its `REVERSED` flag in Panels (works live).

- [ ] `Shooter.LEFT_REVERSED`, `Shooter.RIGHT_REVERSED`: both push the wheel in the shooting direction.
- [ ] `Shooter.ENCODER_REVERSED`: RPM reads positive while shooting.
- [ ] Check the encoder is on the **left** shooter motor's port. If it's on the right, change `encoderMotor` in `Shooter`.
- [ ] Turn boost off while tuning: set `Shooter.BOOST_BELOW_RPM` to 99999 in Panels (boost is full power under target, which hides the gains). Put it back to 1000 after. The "Shooter parts" line shows each part's power.
The control is GNCE Ditto's: `KV` x target plus a strong `KP` x error, voltage-compensated, and the power may go negative (`MIN_POWER` -1) so the motors brake the wheel down instead of coasting. Defaults are Ditto's gains turned into RPM (`KV` 0.000181, `KP` 0.007, `KF` and `KI` 0). First check "Shooter RPM each": left and right should read about the same and both positive with the wheel on (flip `ENCODER_REVERSED` / `RIGHT_ENCODER_REVERSED`). If RPM stays far under target while "Shooter power" sits at 1.00, the motors are flat out: a direction flag fights (check each motor alone, Square / Circle), the battery is low, or the target is past what the wheel can reach.
- [ ] `Shooter.KV`: set `KP` to 0, then raise `KV` until the wheel settles just under target at 2000, 3500 and 5000 RPM. Put `KP` back.
- [ ] `Shooter.KP`: raise it until the wheel gets back fast after a ball; lower it if the power jumps around a lot at a steady target.
- [ ] `Shooter.MIN_POWER`: if braking makes the wheel jerk or whine at a steady target, raise it toward 0 (0 = never brake).
- [ ] `Shooter.KF`, `Shooter.KI`: Ditto ran neither. Only if it still settles off target after KV and KP.
- [ ] `Shooter.KD` (and `D_FILTER`): leave it at 0 unless it overshoots with KI in, and then no more than about 0.0002. The RPM reading moves in steps of about 43, so one step reads as a huge acceleration. A big KD kicks full power at every step down, and the motors can't brake back, so the wheel settles hundreds of RPM above target (0.008 held it about 400 over).
- [ ] `Shooter.WATCHDOG_MS`: only if the watchdog trips on a normal spin-up, raise it (or lower `WATCHDOG_MIN_RPM`).
- [ ] `Shooter.BOOST_BELOW_RPM`: fire 4 balls (RB) and watch RPM through the burst. Recovery should be quick, with no big overshoot.
- [ ] `Shooter.RPM_TOLERANCE`: the largest RPM error that still scores at mid range. Not under 90: the 28-count encoder's reading moves in steps of about 43 RPM, so a tighter band flickers on and off (it was 75, now 90 for this reason).
- [ ] Coast-down: the shooter's motors float, so the wheel can't brake. In Shooter Test with the wheel on, press D-pad down once or twice (100 RPM each) and time how long the wheel takes to slow down 100 to 200 RPM. Driving toward the HIVE and a driver-2 trim down both lower the target, and `atSpeed()` holds off a burst until the wheel gets there. If that takes too long, tell the programmers to add braking or a small reverse power.

How a burst fires in Main TeleOp (`robot/FireControl`): fire is continuous. Once the shot has stayed ready for `READY_HOLD_MS`, the door opens, and from the moment it is fully open the rail runs at `ShotTables.SHOT_FEED_POWER` until RB is let go. So the fire rate comes from that feed power (step 7), not from stopping between balls, and the wheel slowing as balls go through is expected. Mid-burst the rail only pauses while the aim is off or the wheel is more than `BURST_RPM_FLOOR` under its target. The shot counter (an RPM dip) only reports shots: in TeleOp it never stops the rail.

- [ ] `FireControl.SHOT_DIP_RPM` (150): in Shooter Test, turn the wheel on (it fires nonstop) and watch RPM as a ball goes through. Set it a bit under the smallest dip you see. A shot counts when the RPM falls this far below the highest reading of the last `DIP_WINDOW_MS`, wherever the wheel was against its target. Keep it at least 86 (2 steps of the 43 RPM reading) plus what the wheel coasts down in `DIP_WINDOW_MS`. Counted shots show on the "Fire" line in Main TeleOp, and auto's `shoot()` ends on the first one (step 9).
- [ ] `FireControl.DIP_WINDOW_MS` (100): in Shooter Test, longer than a ball's dip takes to reach `SHOT_DIP_RPM`, and far shorter than the wheel takes to coast down `SHOT_DIP_RPM` with the power off (Cross turns the wheel off: do it at full speed and time it).
- [ ] The rest of `FireControl` is **tuned in Main TeleOp, not Shooter Test.** Shooter Test skips `FireControl`: with the wheel on it just opens the door and runs the rail at `ShooterTest.FEED_POWER` once the door is open, nonstop.
  - [ ] `FireControl.READY_HOLD_MS` (40): raise it if bursts start while the turret is still settling.
  - [ ] `FireControl.BURST_RPM_FLOOR` (600): hold RB with 4 balls and watch the lowest RPM during the burst. Set this well past that sag, so a normal burst never pauses; lower it if the last balls of a burst fall short. 0 turns the check off.
  - [ ] `FireControl.DOOR_CLOSE_DELAY_MS` (100): let go of RB in the middle of a burst. Raise it if the door closes on a ball; lower it if the door stays open longer than it needs to.
  - [ ] `FireControl.NO_SHOT_WARN_MS` (400): a bit longer than the slowest time from the rail starting to the first shot counted. When the rail runs this long with no shot counted, the "Fire" line adds "no shot seen ... jam?". It is only a note: nothing stops.

## 7. Shot tables (`robot/shot/ShotTables.java`)

The static hood's RPM comes from the angle the robot sits at around the cell first, then the distance: two shots about 46 in. away needed 2350 head-on and 2200 from 48° off, and two at about the same angle needed 2250 from 47.8 in. and 4000 from 32.5 in. (closer needs faster: a faster ball flies a higher arc). Those were before the flywheel's MOI weight. With it, `HEAD_ON` dropped from 2350 to 2225, and the spots measured before it were scaled by the same 2225 / 2350 (check them). `ShotTables` holds seven spots, each a robot pose (written for red, AUDIENCE cell up) and the RPM that scores there with the MOI weight: `HEAD_ON_*` (intake on the audience wall in line with the HIVE, 0°, 46.3 in., 2225 measured), `HIVE_EDGE_*` (intake on the audience wall in line with the HIVE frame's near edge, about 15°, 47.8 in., 2130 scaled), `CLOSE_*` (where the second tile seam from our wall crosses the first seam off the audience wall, about 19°, 32.5 in., 3787 scaled), `CORNER_*` (centered where the 4 GARDEN corner tiles meet, about 48°, 46.1 in., 2083 scaled), `GARDEN_WALL_*` (back on our alliance wall and side on the audience wall at the GARDEN corner, intake facing the other alliance, about 47°, 71.2 in., 2200 measured), `FLOWER_*` (the intake pose at the FLOWER on our alliance wall, about 81°, 45.2 in., 2272 scaled) and `BEHIND_*` (a bit up from the field center, about 148°, 24 in., 2438 scaled; that pose is a guess). `ShotTables.staticShotRpm` scales each spot's RPM back to 46 in. with `SHOT_DISTANCE_SCALE`, slides it in a straight line by the angle off the cell's front (0 = head-on, 180 = straight behind, both sides the same) between spots, then multiplies by `SHOT_DISTANCE_SCALE` at the robot's distance. So each spot still gets its own RPM. `SHOT_DISTANCE_SCALE` (1.0 at 46 in.) is worked out from `HIVE_EDGE` and `CLOSE`, fitted to RPM² ~ d² / (d − 29.9); it rises fast under about 34 in., and front shots under about 32 in. likely can't score at any RPM. Past 46 in. the same shape is bent up to meet `GARDEN_WALL` against `CORNER` (1.056 at 71.2 in.). It fades out between `DISTANCE_FULL_DEG` (90) and `DISTANCE_NONE_DEG` (145), so from behind the RPM goes by angle alone. The same angles hold for the FAR cell and for blue. Main TeleOp refuses shots (`OUT_OF_RANGE`) closer than `SHOT_MIN_DISTANCE` (20) or farther than `SHOT_MAX_DISTANCE` (72, so the GARDEN corner walls fire). The other tables are placeholders. Panels can change the numbers but can't add or remove rows; to add a row, edit the code. Keep the distances increasing from top to bottom (a warning shows if they aren't).

- [ ] The shot spots: `BEHIND_X` / `BEHIND_Y` first (stand where 2575 scored and copy the pose). The `HIVE_EDGE`, `CLOSE`, `GARDEN_WALL` and `FLOWER` poses are worked out from where they were described: stand on each, check Shooter Test's pose line, and copy the real pose in. Fire from each scaled spot (`HIVE_EDGE`, `CLOSE`, `CORNER`, `FLOWER`, `BEHIND`) to check its MOI-scaled RPM. Then `SHOT_DISTANCE_SCALE`: fire head-on from 36 to 40 in. and fix those rows (short = raise, long = lower), and from beside the cell at 35 and 45 in. to check `DISTANCE_FULL_DEG`. Then check shots between the spots and from farther out; if one misses, move the nearest spot there with its RPM, or tell the programmers to add a spot. Widen `SHOT_MIN_DISTANCE` / `SHOT_MAX_DISTANCE` only after checking shots there.
- [ ] `ShotTables.AIM_SHIFT_IN` (2, a guess): from the side the turret aims this far across the opening toward the HIVE wall that faces the robot, times the sine of the angle (0 head-on). It never goes past that wall (`Field.CELL_OPENING_HALF_WIDTH`, 10), whatever it is set to. Fire from the GARDEN corner and from straight beside the HIVE: balls catch the near edge = raise it; bounce off the far wall and out = lower it. 0 turns it off.
- [ ] For each shot, find the RPM that scores reliably. Shooter Test needs no break beams, and the Pinpoint gives the distance: it keeps the pose from the last OpMode (stop and start it freely), and with none saved in the last `POSE_MAX_AGE_SEC` (600 s) it starts at the NEAR_RIGHT corner, trusted (driver 2's Cross spot: intake flat on the alliance wall, side flat on the audience wall), so put the robot there in init and check the Panels drawing matches, then push or drive it to the spot, and it shows the pose and the distance to the cell (`FAR_CELL` picks which), with the robot drawn on the Panels field. Set the RPM there with `TARGET_RPM` (or the D-pad).
- [ ] Repeat a few distances with the **other** cell up to check one table works for both.
- [ ] `SHOT_FEED_POWER`: the rail's power for the whole burst, so it sets how fast the balls go out. Lower it at long range if back-to-back balls miss because RPM hasn't recovered.
- [ ] Check the robot can't reach a spot closer than the table's first row. If it can, add a row (in the code).
- [ ] Passing with the static hood: in Main TeleOp, pick an up cell with driver 2's LB or RB, drive to the other half and fire. The robot passes to the pass target on its own half, and the Goal line says `wrong half: passing`.
- [ ] `ShotTables.PASS_RPM`: put the robot at measured distances from the pass target and find the RPM that lands the ball there, like the shot spots. Do it from both halves.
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
- [ ] After auto, start Main TeleOp and check there's no "POSE UNKNOWN" warning.

## 10. Before competition

- [ ] Copy every value changed in Panels back into the code, `Robot.HOOD` included. At events the robot plays on what is in the code.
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
- [ ] `Turret.KV`: in Main TeleOp, spin the robot in place. The turret should keep pointing at the cell. Raise KV until it stops lagging behind.
- [ ] Turn prediction (`robot/shot/TurnPredictor`, Panels page "TurnPredictor"), in Continuous Test with tracking on (Square) and prediction on (Triangle). Main TeleOp aims through the same `TurnPredictor.aim()`, so these numbers carry over. Tune `Turret.KV` first (Turret Test sweep), since the prediction reaches the turret through KV:
  - `MAX_TURN_RATE_DEG_PER_SEC`: hold the turn stick fully (no drive stick, no slow mode) and read "Yaw rate predicted / measured" once steady. Put the measured number here; then both match.
  - `TURN_TIME_CONSTANT_SEC`: snap the turn stick fully and back. Predicted should rise and fall with measured: raise it if predicted gets there first, lower it if measured does.
  - While prediction is on, the turret may use up to `Turret.PREDICTED_MAX_POWER` (1.0) instead of `MAX_POWER`, since the robot turns faster than the turret. Lower it if the gearing or wiring complains during fast turns.
  - `TURRET_RESPONSE_SEC`: snap the turn stick from 0 to full. Raise it until the orange turret line no longer falls behind the yellow one at the start of the turn; lower it if it jumps ahead. It only adds push while the turn rate changes, so a steady turn isn't affected.
  - `LEAD_SEC`: turn in place and watch the Panels field. Raise until the orange turret line stops trailing the yellow goal line, lower if it runs ahead. Triangle turns prediction off to compare.
- [ ] `Turret.TARGET_RATE_FILTER`, `Turret.MAX_TARGET_RATE_DEG_PER_SEC`: while tuning KV, if the turret jerks when the robot starts or stops turning, raise the filter toward 0.8 (0 = no smoothing). Time a full-stick spin in place (degrees divided by seconds) and set the max a little above it, so a quick target step (like switching cells) can't send one huge KV push.
- [ ] `ShotTables.SHOT_FLIGHT_TIME`: slow-motion video of shots at near, mid and far distances. Count frames from leaving the wheel to entering the cell.
- [ ] Turn `LEAD` on. Drive slowly past the HIVE at a steady speed and fire. A ball that lands ahead of the cell along the driving direction means the flight times are too short; one that lands behind means they are too long.
- [ ] Turn `PREDICT` on. It solves from where the robot is about to be, not where it is: the turret aims from `TURRET_LATENCY_SEC` ahead, the distance, RPM and lead come from `RELEASE_LATENCY_SEC` ahead (when the ball leaves), and Pedro's velocity, which runs `VELOCITY_LATENCY_SEC` behind, is moved forward using the acceleration. Tune them in this order:
  - [ ] `ShotSolver.RELEASE_LATENCY_SEC`: about one loop ("Loop" in telemetry, usually 0.02 to 0.04 s). It is **not** the time the rail takes to feed a ball: the turret, hood and RPM keep re-aiming every loop while the ball travels, so the last aim before it leaves is only about a loop old. (GNCE Ditto could use their feed time because their ball sat against the wheel.)
  - [ ] `ShotSolver.TURRET_LATENCY_SEC`, how long the turret takes to get to a new angle: drive past the HIVE at a steady speed, then spin in place. If the turret lags behind the cell, raise it; if it aims ahead, lower it.
  - [ ] `ShotSolver.VELOCITY_LATENCY_SEC`, how far Pedro's velocity lags: drive past the HIVE, brake hard to a stop and fire right away. A ball that lands behind the cell (seen along the way the robot was driving) means the robot still thinks it's moving: raise it. One that lands ahead: lower it. At a steady speed it changes nothing, so only brakes show it. If raising it stops helping on the hardest brakes, raise `ShotSolver.MAX_ACCEL` toward `DriveModel.TRACTION_ACCEL`.
  - [ ] `ShotSolver.MAX_ANGULAR_ACCEL` (20 rad/s²), the same cap for turning: only if PREDICT's turret aim lags when the robot starts or stops spinning hard, raise it. If the aim twitches while turning steadily, lower it.
  - [ ] `ShotSolver.USE_ACCEL`, `ShotSolver.ACCEL_FILTER`: the acceleration estimate behind the velocity correction and the prediction. Only if the turret twitches while driving at a steady speed, raise `ACCEL_FILTER` toward 0.9 (0 = no smoothing; higher sees a brake later). If that doesn't settle it, set `USE_ACCEL` to false: PREDICT then assumes a constant speed, and `VELOCITY_LATENCY_SEC` does nothing.
- [ ] Try shooting while braking and while turning. Write down what misses for the next round of code.

## 12. Driver feel, feedback and loop time

- [ ] `Drive.DRIVE_CUBIC`, `Drive.TURN_CUBIC`: the stick curve, to the drivers' taste. Higher = finer control near the center, same top speed.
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
- [ ] `ParkGuard.MARGIN_SECONDS` (once an auto uses it): run an auto that runs long. It must end parked with a little time to spare. Raise it if parking is late, lower it if it parks too early.
- [ ] `ParkGuard.REFRESH_MS` (250): run an auto that replans a lot. Raise it if replans come back late (they share the planning thread with park estimates); lower it if parking starts much earlier than needed.
- [ ] `ParkGuard.FALLBACK_SECONDS` (5): until a park estimate has worked, it parks this many seconds before the end. Block the park route with a vision zone in a test auto and check the robot still parks in time once it is clear.
- [ ] `EtaCalibration.TIME_SCALE` learns real/predicted drive time from each leg driven start to finish on its own plan that reached its stop (not the first leg of a replan, a leg the robot gave up settling on, or a `driveTo(estimate)` leg it joined partway). `EtaCalibration.LEARN_FILTER` (0.8) smooths it: each leg moves it a fifth of the way. After a few autos, copy `TIME_SCALE` from Panels into the code.

# Phase 5: Coax hood

Only once the coax hood is on the robot. Until then `Robot.HOOD` stays `STATIC` and nothing here matters. Steps 6 and 7 still hold either way: with `STATIC` picked, a coax hood on the robot holds `CoaxHood.STATIC_LAUNCH_DEG`, so the static hood's shot spots keep working. Shooter Test doesn't: there the hood goes to `ShooterTest.HOOD_DEG` (Panels, or LB/RB) and stays locked there, the turret tracks the goal from the pose (`TRACK_GOAL`, at the cell on the robot's half with `AUTO_CELL`; off: it locks at `TURRET_DEG`). Feeding runs whenever the wheel is on, as before; the screen says when the hood or turret isn't there yet. Its screen prints the physics angle for the wheel's RPM and the `COAX_RPM` / `COAX_HOOD_DEG` rows for where the robot is, so it maps the coax tables like Coax Hood Test's angle mode. A hood that stays put holds with a light push back (`CoaxHood.HOLD_KP`) and redoes the move past `BUFFER_DEG`. `Robot.HOOD` switches live in Panels (page "Robot"), so the two can be compared shot for shot.

How it works: the wheel's target RPM comes from `ShotTables.COAX_RPM`, and every loop `HoodSolver` works out the launch angle that scores at the RPM the wheel **really** has. A wheel that dipped after a ball, or is still spinning up, still scores, because the hood moves much faster than the wheel can change speed. Angles are launch angles above horizontal: 0 is flat, 90 is straight up.

## 16. Coax hood (Coax Turret Test, then Coax Hood Test)

The hood is on the coax turret: a CR servo named `coax` turns a shaft through the turret that drives the hood, and an absolute encoder named `hoodEncoder` reads it. `CoaxHood` runs it, in Main TeleOp, auto and every test that turns the turret. The drive slips at the top, so the encoder's absolute reading doesn't always mean the same hood angle: `CoaxHood` tracks the hood by change only, in a window `TRAVEL_DEG` (74) wide from closed to open. A reading past either end means the hood is at that end and slipped, and the window moves with it. A move is done once the reading passes the target (>= opening, <= closing), and the hood then stays put until the target is more than `BUFFER_DEG` away. **Start every OpMode with the hood fully closed.**

Setup, in Coax Turret Test (sticks only, nothing aims). Left stick X turns both servos together (the turret turns, the hood stays), right stick Y spins only the coax servo (the hood moves). Both go to full power either way and spin as long as they are held. The direction flags and ratio are on Panels page "CoaxHood".

- [ ] Configuration: a "Continuous Rotation Servo" named `coax` (`HardwareNames.COAX_SERVO`) and an "Analog Input" named `hoodEncoder` (`HardwareNames.HOOD_ENCODER`). Write both ports in ROBOT.md.
- [x] `CoaxHood.HOOD_REVERSED`: right stick up must open the hood (true on the robot).
- [ ] `HoodEncoder.REVERSED`: "Hood angle" must go up as the hood opens.
- [x] `CoaxHood.TRAVEL_DEG` (74): how far "Hood angle" changes from fully closed to fully open.
- [ ] `Turret.SERVO_REVERSED`: left stick left must turn the turret counter-clockwise.
- [ ] `CoaxHood.COAX_FOLLOW_RATIO`, `COAX_REVERSED`: turn the turret slowly with the left stick only. Change the ratio until the hood stays still (bigger pushes the coax harder); flip `COAX_REVERSED` if it would have to go below 0.
- [ ] `CoaxHood.TURRET_COUPLING`: one full turret turn with the hood still. If "Hood angle" changed anyway, the encoder turns with the turret: set this to that change / 360.
- [ ] `CoaxHood.MIN_POWER`: the least right-stick power that still moves the hood.

Angle mode (Coax Hood Test; Cross switches modes; the turret aims at the goal in both). You pick the wheel speed and hood angle: `CoaxHoodTest.MAP_RPM` and `MAP_HOOD_DEG` in Panels (page "CoaxHoodTest", live, like Shooter Test's `TARGET_RPM`), D-pad up/down moves the hood ±1°, Triangle goes fully closed / fully open, Square turns the wheel on, and holding RB fires once the wheel is at speed, the hood is there and the turret is on target. The screen prints the `COAX_RPM` and `COAX_HOOD_DEG` rows for the distance the robot is at.

- [ ] `CoaxHood.CLOSED_IS_MIN_LAUNCH`: true if the closed hood is the flat (low) launch angle.
- [x] `CoaxHood.MIN_LAUNCH_DEG`, `CoaxHood.MAX_LAUNCH_DEG` (10 and 34): the launch angles fully closed and fully open, degrees above horizontal. The hood's whole travel maps onto these, and every hood angle is kept between them.
- [ ] `CoaxHood.KP`, `BUFFER_DEG`: step the target around. Raise `KP` until moves are quick; lower it if the hood often stops well past the target. Raise `BUFFER_DEG` if it keeps restarting around a target.
- [ ] `CoaxHood.STATIC_LAUNCH_DEG`: the static hood's launch angle. Measure it before the static hood comes off.

How the coax hood shoots: `ShotTables.COAX_USE_HOOD_TABLE` off (the default) is GNCE Ditto v2's way: the wheel speed comes from `COAX_RPM` by distance, and the physics (`HoodSolver`) picks the hood angle every loop for the RPM the wheel really has, so a dip after a shot is made up by the hood. That needs the physics numbers below. On, the hood angle comes from `COAX_HOOD_DEG`, a table you map in angle mode, and the wheel must be at speed to fire: a fallback while the physics isn't measured yet.

Goal mode (the turret and hood aim at the goal from the pose; push the robot around by hand, driver 2 relocalizes; D-pad left/right picks the goal; D-pad up/down adds ±100 RPM on top of the table). Hold RB to fire: the door opens and the rail feeds once the hood is at the solved angle and the turret is on target, and while RB stays held the rail pauses whenever either isn't ready. So every ball leaves at the angle the physics picked.

- [ ] `HoodSolver.LAUNCH_HEIGHT`: height of the ball's center above the tiles at the moment it leaves the wheel.
- [ ] `ShotTables.COAX_EXIT_SPEED`: starts at 0.108 in/s per RPM, worked out from the static hood's measured shots (HEAD_ON, HIVE_EDGE and CLOSE agree within 2% on one launch angle and this speed), so it should be close; the coax hood squeezes the ball differently, so check it. Put the robot at a known distance (check "Distance" on the screen against a tape), and fire at two or three RPMs (D-pad up/down). At the same angle a faster ball arrives higher, so if balls land **high** at an RPM, the real ball is faster than the table says: raise the value at that RPM. If they land **low**, lower it. Slow-motion video works too: horizontal speed / cos(angle) / RPM.
- [ ] `ShotTables.COAX_EXIT_SPEED_ANGLE`: once `COAX_EXIT_SPEED` is right at one hood angle, fire at the same RPM with the hood flat and steep (angle mode, Square spins the wheel). The ball wraps the wheel for a different arc at each angle, so it can leave faster or slower. Lands high at an angle: raise that angle's multiplier.
- [ ] `ShotTables.COAX_RPM`: seeded for the flat hood (10 to 34 degrees above horizontal), a 6000 RPM wheel and the exit speed above. A flat ball can't climb the 48 in. to the CELL's opening up close: no RPM up to 6000 scores closer than about 75 in., so the robot shows OUT_OF_RANGE there, and only the two corners on the far side wall of each half (from our alliance wall) are in range. The seeds run from 5700 RPM at 75 in. down to about 3500 from 110 in. out, almost all on the hood's steepest end. If MIN_LAUNCH_DEG / MAX_LAUNCH_DEG turn out different on the phone level, set them in Panels and Init Coax Hood Test again for new seeds. Redo it once the physics numbers above are measured. Coax Hood Test's init screen shows a seed every 10 in. from 20 to 130: the slowest RPM where the hood can still score with the wheel `HoodSolver.SEED_RPM_WINDOW` (300) RPM off either way, so the hood always has room to make up for a dip or an overshoot, and a slower wheel recovers faster between balls. Where no RPM has that much room, it is the middle of the RPMs that score. The defaults come from it (rows at 75, 80, 85, 90, 95, 100, 110, 120 and 140 in.). To use a seed at another distance, change a row's distance in Panels, keeping them increasing, or edit the table in the code (Panels can't add rows). `COAX_HOOD_DEG` starts as the angle at each seed, so the table fallback (`COAX_USE_HOOD_TABLE`) starts as the same shot. On the field, raise the RPM at a distance if the hood often shows "no angle scores" there while the wheel dips.
- [ ] `HoodSolver.SEED_RPM_WINDOW`: keep it equal to `Robot.COAX_RPM_TOLERANCE` (both 300 now), so the seeds leave the hood room for exactly the RPM error a burst may start with.
- [ ] `HoodSolver.TARGET_BAND`: how far above or below the opening's center the ball may cross. Smaller makes the solver pickier, larger lets it shoot in more spots. Keep it above about 2 in. while `RPM_MARGIN` is 50: the margin moves where the ball crosses by 1 to 2 in., so a band of 1 or less stops nearly every coax shot. Lower the two together. `HoodSolver.LIP_HEIGHT`, `HoodSolver.LIP_BEFORE`: only if shots clip the opening's bottom edge.
- [ ] `HoodSolver.RPM_MARGIN`: the hood only takes an angle that still scores this many RPM either side of the reading, so encoder noise and the average running a loop late can't spoil a shot. Raise it if shots fired while the wheel recovers miss; lower it if the hood refuses shots it would make.
- [ ] `Shooter.AVERAGE_SAMPLES`: only if the hood shakes with the wheel's speed reading, raise it (and `RPM_MARGIN` with it: the average runs about half that many loops late).

In Main TeleOp, with `Robot.HOOD = COAX`:

- [x] `Robot.HOOD`: `COAX` in the code (the robot has the coax hood). STATIC can still be picked in Panels (page "Robot"); it switches only between bursts.
- [ ] Shoot from all over the table's range. "Hood" in telemetry shows the angle, or "no angle scores" while the wheel is too slow.
- [ ] `Robot.COAX_RPM_TOLERANCE` (300): how far the wheel may be from its target for a coax burst to start (mid-burst, `FireControl.BURST_RPM_FLOOR` applies, as with the static hood). Hold RB with 4 balls. Raise it for faster bursts (the hood makes up for the RPM error); lower it if balls fired with the wheel far off target miss. Keep `HoodSolver.SEED_RPM_WINDOW` equal to it.
- [ ] `CoaxHood.BUFFER_DEG` (1.5°): raise it if bursts wait on "opening"/"closing" while the hood angle barely changes; lower it if shots land off because the hood stopped short.
- [ ] `FireControl.SHOT_DIP_RPM`: check it again in Coax Hood Test goal mode, with the wheel anywhere in the 300 RPM ready window (D-pad up/down moves the RPM). A coax burst can start with the wheel still speeding up or above its target. The dip is measured the same way for both hoods, from the highest reading of the last `DIP_WINDOW_MS`.
- [ ] `MainTeleOp.HOOD_TRIM_RATE_DEG_PER_SEC` (1°/s): driver 2's right stick trims the hood instead of the RPM in COAX. Up is steeper, which mostly lands higher. A typical high or low miss should take about a second of full stick to fix: raise it if fixing takes too long, lower it if the trim is hard to stop in the right place.
- [ ] Shooting while moving (step 11) in COAX: `LEAD` takes the flight time from the physics, so `SHOT_FLIGHT_TIME` isn't needed.
- [ ] `CoaxHood.IDLE_LAUNCH_DEG`: where it waits with nothing to aim at. Set it near the angle most shots use, so the hood has the least to move when a shot comes up.
- [ ] Passing with the coax hood (firing from the wrong half; the pass target, tables and G405 check for the static hood are in step 7): a pass is a lob at about `CoaxHood.PASS_LAUNCH_DEG`. The RPM is what lands it on the pass target at that angle (`HoodSolver.passRpm`), and the hood solves for the real RPM like a shot. Higher lobs clear robots, lower ones get there sooner. Passes stay inside `ShotTables.PASS_RPM`'s distance range, so none can leave the field (G405): check from the far end of that range again in COAX.
