# TODO list

Generated from the `// TODO(step): ...` comments in TeamCode. Don't edit this file. Do the item, delete its TODO comment, and the list updates on the next build (or run `./gradlew todoList`). How to do each step is in TUNING_GUIDE.md.

Most important first: work from the top down. Phase 1 gets the robot playing TeleOp, phase 2 adds a scoring auto, phase 3 makes both better, and phase 4 adds AgateFlow and auto pickups.

**137 left.**

## Phase 1: TeleOp, bare minimum (63 left)

### 1. Wiring and configuration

- [ ] [HardwareNames.java:10](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/hardware/HardwareNames.java#L10) `FRONT_LEFT`: Make the robot configuration on the Driver Station with these names. Write each port in ROBOT.md.

### 2. Drivetrain and localization

- [ ] [DriveModel.java:51](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/DriveModel.java#L51) `TUNED_VOLTS`: Write down the battery voltage while ForesightTuner runs. It is for AgateFlow (step 13), but now is the only time to read it without rerunning the tuner.
- [ ] [Constants.java:12](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java#L12) `drivetrainConfig`: Run the tuners in TeamTuning.java (MecanumTuner, PinpointTuner, then ForesightTuner) and paste the results here.
- [ ] [Constants.java:13](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java#L13) `drivetrainConfig`: Robot forward (heading 0) must be the intake end. Corner poses and aiming depend on it.
- [ ] [Constants.java:14](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java#L14) `drivetrainConfig`: Run the Pedro Tests procedure (Localization, Line, Curve).
- [ ] [Constants.java:29](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java#L29) `localizerConfig`: Pinpoint pod offsets from CAD are in ROBOT.md (X pod +2.54 in. left, Y pod -1.55 in. forward). Confirm with PinpointTuner.
- [ ] [Constants.java:30](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java#L30) `localizerConfig`: Pod directions are a guess. Check them with Drive Test (push 48 in. forward and left), or run PinpointTuner.
- [ ] [TeamTuning.java:33](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/TeamTuning.java#L33): After pasting the Foresight output into Constants (as foresightConfig()), add Tests here (code at the bottom).
- [ ] [Drive.java:27](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Drive.java#L27) `HOLD_WHEN_STOPPED`: Drive around and let go. If holding feels jumpy, set false.
- [ ] [Drive.java:29](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Drive.java#L29) `HOLD_BELOW_SPEED`: Drive around and let go. Raise if it rolls on before holding; lower if the hold feels jumpy.

### 3. Storage and rail

- [ ] [Intake.java:25](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Intake.java#L25) `COLLECT_POWER`: Lower it if balls jam or bounce.
- [ ] [Intake.java:27](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Intake.java#L27) `REVERSE_POWER`: Storage Test, hold Circle with balls loaded: they must back out without flying out of the intake. Lower it (toward 0) if they do.
- [ ] [Storage.java:32](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Storage.java#L32) `DEBOUNCE_MS`: Raise (in ms) if the ball count flickers.
- [ ] [Storage.java:34](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Storage.java#L34) `FULL_HOLD_MS`: Feed balls one at a time. Full must appear only on the 4th.
- [ ] [Transfer.java:22](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L22) `REVERSED`: Storage Test, Cross on: the door end must move balls toward the door.
- [ ] [Transfer.java:27](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L27) `COLLECT_POWER`: Lower it if balls jam or bounce.
- [ ] [Transfer.java:30](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L30) `HOLD_POWER`: Lowest power that keeps a ball seated on the closed door without the motor straining.
- [ ] [Transfer.java:33](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L33) `REVERSE_POWER`: Storage Test, hold Circle with balls loaded: lower it (toward 0) along with Intake.REVERSE_POWER if balls fly out of the intake.

### 4. Servos

- [ ] [FlowerIntake.java:20](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/FlowerIntake.java#L20) `UP_POSITION`: Find up and down with Servo Position Finder, on the left servo.
- [ ] [FlowerIntake.java:22](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/FlowerIntake.java#L22) `DOWN_POSITION`: Check it reaches into a real FLOWER's Retrieval Opening and pulls POLLEN out.
- [ ] [FlowerIntake.java:24](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/FlowerIntake.java#L24) `RIGHT_REVERSED`: LB in Main TeleOp must move both servos the same way. Flip if they fight.

### 5. Turret

- [ ] [Turret.java:39](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L39) `CENTER_POSITION`: Turret Test, raw mode: find the servo position where the shooter points straight out the robot's front.
- [ ] [Turret.java:42](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L42) `DEG_PER_POSITION`: Turret Test, raw mode: move the position by 0.1 and measure how far the turret turns. Degrees turned / 0.1 = this.
- [ ] [Turret.java:45](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L45) `REVERSED`: Turret Test, aiming mode: a positive target must turn the turret counter-clockwise (seen from above). Flip if it turns the other way.
- [ ] [Turret.java:47](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L47) `TURRET2_OFFSET`: Turret Test, raw mode: turret only (TURRET2_ON false), note the angle; then turret2 only (TURRET1_ON false), move this until the angle matches.
- [ ] [Turret.java:50](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L50) `MIN_DEG`: Turret Test, aiming mode: the farthest it may turn each way without hitting a stop or pulling wires. Keep both inside the servo's range, and no more than 360 apart (the encoder repeats every turn).
- [ ] [Turret.java:54](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L54) `ENCODER_FULL_TURN_VOLTS`: Turret Test, raw mode: turn slowly through the whole travel. Use the highest clean volts before it drops to 0.
- [ ] [Turret.java:57](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L57) `ENCODER_MIN_VOLTS`: Same slow turn: the lowest clean volts just after it drops. Leave 0 if it reads 0.000 there.
- [ ] [Turret.java:60](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L60) `ENCODER_ZERO_DEG`: Turret Test, raw mode: point the shooter straight out the front and copy "Turret raw encoder deg" here (-141.2 was the old turret's).
- [ ] [Turret.java:67](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L67) `ENCODER_REVERSED`: Turret Test: "Turret angle" must go up when the turret turns counter-clockwise (seen from above). It was true on the old turret.
- [ ] [Turret.java:70](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L70) `ON_TARGET_DEG`: Largest aim error that still scores. Find it once the shooter works.

### 6. Shooter

- [ ] [FireControl.java:59](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L59) `READY_HOLD_MS`: Main TeleOp: raise if bursts start while the turret is still settling.
- [ ] [FireControl.java:62](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L62) `BURST_RPM_FLOOR`: Main TeleOp, hold RB with 4 balls: watch the lowest RPM during the burst. Set this well past that sag, so a normal burst never pauses; lower it if the last balls of a burst fall short. 0 turns the check off.
- [ ] [FireControl.java:65](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L65) `DOOR_CLOSE_DELAY_MS`: Main TeleOp: let go of RB in the middle of a burst. Raise it if the door closes on a ball; lower it if the door stays open longer than it needs to.
- [ ] [FireControl.java:68](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L68) `SHOT_DIP_RPM`: Shooter Test: watch RPM as a ball goes through. Set a bit under the smallest dip you see.
- [ ] [FireControl.java:75](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L75) `DIP_WINDOW_MS`: Shooter Test: longer than a ball's dip takes to reach SHOT_DIP_RPM (watch the RPM as a ball goes through), and far shorter than the wheel takes to coast down SHOT_DIP_RPM with the power off (Cross turns the wheel off: do it at full speed and time it).
- [ ] [FireControl.java:78](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L78) `NO_SHOT_WARN_MS`: Main TeleOp, hold RB with balls loaded: a bit longer than the slowest time from the rail starting to the first shot counted.
- [ ] [Door.java:49](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Door.java#L49) `REVERSED`: Only with USE_CR: open must drive the door toward its open stop. Flip if it closes instead.
- [ ] [Door.java:55](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Door.java#L55) `STALL_MS`: Only with USE_CR: raise until every open ends pressed on the stop; keep it short, since feeding waits for it.
- [ ] [Door.java:58](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Door.java#L58) `OPEN_HOLD_POWER`: Only with USE_CR: the least push that keeps the door on its open stop while balls feed. 0 if it stays there on its own.
- [ ] [Shooter.java:47](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L47) `REVERSED`: Shooter Test, hold Square at low power: the wheel must turn the shooting direction. true is a guess for the new shooter.
- [ ] [Shooter.java:49](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L49) `ENCODER_REVERSED`: RPM must read positive while shooting. The code doesn't tie it to REVERSED, but with the encoder on this motor's port the two must be equal.
- [ ] [Shooter.java:54](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L54) `KV`: Shooter Test, KP at 0: set KV so the wheel settles just under target at 2000, 3500 and 5000 RPM ("Shooter parts" F is this part). Then put KP back.
- [ ] [Shooter.java:61](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L61) `KP`: Raise until it gets back fast after a ball; lower if the power jumps around a lot at a steady target.
- [ ] [Shooter.java:64](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L64) `KI`: Only if it still settles off target after KV and KP: raise a little until it reaches target.
- [ ] [Shooter.java:67](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L67) `MIN_POWER`: If braking makes the wheel jerk or the motor whines at a steady target, raise toward 0 (0 = coast, never brake).
- [ ] [Shooter.java:70](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L70) `KD`: Leave at 0 unless it overshoots after KV, KP and KI are tuned, and then only up to about 0.0002.
- [ ] [Shooter.java:79](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L79) `D_FILTER`: Only with KD on: raise (smoother) if the D part jumps around.
- [ ] [Shooter.java:92](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L92) `RPM_TOLERANCE`: Largest RPM error that still scores at mid range. Not under 90: the RPM reading moves in steps of about 43.
- [ ] [Shooter.java:99](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L99) `BOOST_BELOW_RPM`: Fire 4 balls: quick recovery between balls, no big overshoot.
- [ ] [Shooter.java:110](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L110) `WATCHDOG_MS`: Only if the watchdog trips on a normal spin-up: raise this, or lower WATCHDOG_MIN_RPM.
- [ ] [Shooter.java:155](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L155) `setZeroPowerBehavior()`: Shooter Test, wheel on: D-pad down once or twice and time the 100 to 200 RPM coast-down. Driving toward the HIVE and trimming down both lower the target, and atSpeed() holds off a burst until the wheel gets there. If that takes too long, tell the programmers to add braking or a small reverse power.

### 7. Shot tables

- [ ] [Field.java:68](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/Field.java#L68) `PASS_TARGET_RED_X`: Main TeleOp, pick an up cell (driver 2 LB/RB) and fire from the other half: pick where passes should land, set X and Y, and check real passes land there on both halves and none leaves the field (G405).
- [ ] [FireControl.java:51](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L51) `PASS_ENABLED`: ShotTables.PASS_RPM is a placeholder. Until it is filled from real passes, check no pass from the wrong half can leave the field (G405), or set this false.
- [ ] [ShotTables.java:29](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L29) `SHOT_RPM`: Shooter Test: stand at each distance (the screen shows it), trim RPM until shots score, put it in that row. Add rows where the RPM changes fast.
- [ ] [ShotTables.java:43](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L43) `SHOT_MIN_DISTANCE`: Set to the closest and farthest distances where SHOT_RPM's shots really score.
- [ ] [ShotTables.java:48](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L48) `AIM_SHIFT_IN`: Fire from the GARDEN corner and from straight beside the HIVE. Balls hit the near side of the opening = raise it; bounce off the far wall and out = lower it. 0 turns the shift off.
- [ ] [ShotTables.java:66](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L66) `SHOT_FEED_POWER`: Lower at long range if back-to-back balls miss because RPM hasn't recovered.
- [ ] [ShotTables.java:73](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L73) `PASS_RPM`: Main TeleOp, pick an up cell (driver 2 LB/RB) and fire from the other half: fill it from real passes, like SHOT_RPM. Check from the far end of the table that no pass can leave the field (G405).
- [ ] [ShotTables.java:83](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L83) `PASS_FEED_POWER`: Lower it if back-to-back passes land short or scatter.

### 8. Field and relocalizing

- [ ] [Field.java:78](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/Field.java#L78) `CENTER_TO_INTAKE_WALL`: CAD says 203 mm. Check with a tape: intake flat on a wall, wall to turret center. Is the stowed flower intake further out?
- [ ] [Field.java:81](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/Field.java#L81) `CENTER_TO_SIDE_WALL`: CAD outer frame rails say 149 mm (298 wide, not 280). Check with a tape.
- [ ] [Field.java:128](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/Field.java#L128) `cornerPose()`: Relocalize in all 4 corners and on both side walls (driver 2: D-pad down/up, Cross, Triangle, D-pad left, Circle), drive to a taped spot, and check the pose.

## Phase 2: Autonomous and competition (13 left)

### 9. First autonomous

- [ ] [AutoTemplate.java:32](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoTemplate.java#L32): Copy this file for a real auto, fill in the poses and the routine, and delete the @Disabled line.
- [ ] [AutoTemplate.java:38](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoTemplate.java#L38) `START_X`: Measure where the robot starts on the field. Center of the turret, with the robot sitting in place.
- [ ] [AutoTemplate.java:42](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoTemplate.java#L42) `SHOOT_X`: Pick where to shoot from and check the distance to the cell is inside the ShotTables range.
- [ ] [AutoTemplate.java:46](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoTemplate.java#L46) `DRIVE_TIMEOUT_MS`: Time the drive to the shooting spot, then add margin. Pedro never gives up on a path by itself, so without a limit a blocked robot waits there all auto.
- [ ] [AutoTemplate.java:83](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoTemplate.java#L83) `schedule()`: Replace this placeholder with the real routine.
- [ ] [RobotCommands.java:42](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L42) `SHOOT_ONE_TIMEOUT_MS`: Time a normal 1-ball shot, then add margin. Long enough that a good shot never times out, short enough that a misfeed doesn't eat the auto.
- [ ] [RobotCommands.java:44](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L44) `SHOOT_ALL_TIMEOUT_MS`: Time a full burst the same way.
- [ ] [RobotCommands.java:46](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L46) `LAST_BALL_MS`: shootAll with 4 balls: watch the last ball. Raise it until the last ball always reaches the wheel before the rail stops; lower it to end bursts sooner.
- [ ] [RobotCommands.java:52](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L52) `RETRY_UNJAM_MS`: Jam a ball on purpose and run shootAllWithRetry. Raise until the retry frees it, but balls must not come out of the intake.
- [ ] [RobotCommands.java:54](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L54) `SHOOT_RETRIES`: Each retry can cost RETRY_UNJAM_MS + SHOOT_ALL_TIMEOUT_MS. Set to 0 if retries never fix anything.
- [ ] [TeamZenithRobot.java:46](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/zenith/TeamZenithRobot.java#L46) `PATH_TIMEOUT_SECONDS`: Time the longest path in your autos at full speed, then add margin. Too short cuts real paths; too long lets a stuck robot push.

### 10. Before competition

- [ ] [MainTeleOp.java:45](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOp.java#L45) `FULL_TELEMETRY`: Set to false before competition.
- [ ] [PanelsSettings.java:21](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/PanelsSettings.java#L21) `EVENT_BUILD`: set true for event builds so Panels never starts (R704.D).

## Phase 3: Make it better (25 left)

### 11. Shooting while moving

- [ ] [ShotSolver.java:45](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L45) `LEAD`: Only after stationary shots work. Turn on, drive steadily past the HIVE and fire. Lands ahead of the cell = flight times too short; behind = too long.
- [ ] [ShotSolver.java:47](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L47) `PREDICT`: Turn on after LEAD works.
- [ ] [ShotSolver.java:49](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L49) `TURRET_LATENCY_SEC`: With PREDICT on: if the turret lags while driving, raise it; if it aims ahead, lower it.
- [ ] [ShotSolver.java:52](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L52) `RELEASE_LATENCY_SEC`: About one loop (Loop ms in telemetry, 0.02 to 0.04 s). Not the feed time: the aim keeps updating while the ball is fed.
- [ ] [ShotSolver.java:55](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L55) `VELOCITY_LATENCY_SEC`: With LEAD and PREDICT on, drive past the HIVE, brake hard and fire as it stops. Lands behind the cell (along the way it drove) = raise it; ahead = lower it.
- [ ] [ShotSolver.java:58](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L58) `USE_ACCEL`: Only if the aim twitches while driving at a steady speed: raise ACCEL_FILTER toward 0.9, or set this false.
- [ ] [ShotSolver.java:63](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L63) `MAX_ACCEL`: Only if hard brakes still land behind the cell after VELOCITY_LATENCY_SEC: raise it toward DriveModel.TRACTION_ACCEL.
- [ ] [ShotSolver.java:66](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L66) `MAX_ANGULAR_ACCEL`: Only if PREDICT's turret aim lags when the robot starts or stops spinning hard: raise it. If the aim twitches while turning steadily, lower it.
- [ ] [ShotTables.java:59](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L59) `SHOT_FLIGHT_TIME`: Slow-motion video of shots at near, mid and far distances.
- [ ] [TurnPredictor.java:35](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/TurnPredictor.java#L35) `MAX_TURN_RATE_DEG_PER_SEC`: Continuous Test, robot on the field: hold the turn stick fully (no drive stick, slow mode off) and read "Yaw rate measured" once it is steady.
- [ ] [TurnPredictor.java:38](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/TurnPredictor.java#L38) `TURN_TIME_CONSTANT_SEC`: Continuous Test: snap the turn stick fully and back. "Yaw rate predicted" should rise and fall with "Yaw rate measured": raise this if predicted gets there first, lower it if measured does.
- [ ] [TurnPredictor.java:41](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/TurnPredictor.java#L41) `LEAD_SEC`: Continuous Test, tracking on: turn in place. Raise until the orange turret line stops trailing the yellow line, lower if it runs ahead.
- [ ] [Shooter.java:82](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L82) `KA`: Main TeleOp: drive straight toward and away from the HIVE while watching Shooter RPM. Raise from 0 until the wheel keeps up with the target without overshooting it.
- [ ] [Shooter.java:85](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L85) `TARGET_RATE_FILTER`: Raise (smoother) if the kA part jumps around; lower if it reacts too late.
- [ ] [Shooter.java:88](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L88) `MAX_TARGET_RATE`: With KA on, drive full speed straight at the HIVE and watch "target changing" in telemetry. Set this a little above the biggest number you see.

### 12. Driver feel, feedback and loop time

- [ ] [Feedback.java:34](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/driver/Feedback.java#L34) `WARNING_STRENGTH`: Warning buzz: strong and unmistakable, long enough to feel, short enough not to annoy. Raise the cooldown if a flickering warning still annoys.
- [ ] [Feedback.java:42](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/driver/Feedback.java#L42) `RELOCALIZE_STRENGTH`: Relocalized buzz: one short, strong pulse that can't be mistaken for the 3-pulse warning. Long enough to feel while driving.
- [ ] [Feedback.java:46](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/driver/Feedback.java#L46) `FULL_STRENGTH`: Full rumble: soft enough to drive with, strong enough to notice. The gamepad light only works on PlayStation controllers.
- [ ] [Field.java:59](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/Field.java#L59) `CELL_SWITCH_BAND`: Drive across the middle. Raise it if the turret flips between cells (or between shoot and pass) too eagerly.
- [ ] [ShootingZone.java:33](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/ShootingZone.java#L33) `RED_FAR_CORNERS`: Placeholder. Main TeleOp with zone fire on (driver 1 Triangle): shoot from all along the zone's edge and pull in any corner where shots miss. Any part of the robot in the zone fires, so keep the whole trapezoid inside where shots score. Keep it convex.
- [ ] [MainTeleOp.java:53](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOp.java#L53) `TELEMETRY_INTERVAL_MS`: Watch Loop ms with everything running, goal under 15. Check again with FULL_TELEMETRY false.
- [ ] [MainTeleOp.java:55](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOp.java#L55) `TURRET_TRIM_RATE_DEG_PER_SEC`: Driver 2 practice: a typical miss should take about a second of full stick to fix. Raise it if fixing takes too long, lower it if the trim is hard to stop in the right place.
- [ ] [MainTeleOp.java:58](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOp.java#L58) `RPM_TRIM_RATE_PER_SEC`: Same as the turret trim, for shots that land short or long.
- [ ] [MainTeleOp.java:61](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOp.java#L61) `TRIM_STICK_DEADBAND`: Raise it if a resting stick still moves a trim; lower it if a small push does nothing.
- [ ] [MainTeleOp.java:64](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOp.java#L64) `TRIGGER_THRESHOLD`: Raise it if a resting finger fires LT; lower it if a full pull doesn't register.

## Phase 4: AgateFlow and auto pickups (36 left)

### 13. AgateFlow setup

- [ ] [AgateFlow.java:69](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L69) `ROBOT_RADIUS`: Measure the farthest point of the robot from the turret center (wedge tips, intake). A circle this big must cover the whole robot.
- [ ] [AgateFlow.java:72](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L72) `ROBOT_FRONT`: Confirm ROBOT_FRONT and ROBOT_HALF_WIDTH equal the measured Field.CENTER_TO_INTAKE_WALL and CENTER_TO_SIDE_WALL (step 8), and tape the turret center to the chassis back for ROBOT_BACK.
- [ ] [AgateFlow.java:113](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L113) `CONTACT_RADIUS`: The smallest distance from the turret center to the robot's outside (the back is about 5.7 in.).
- [ ] [AgateFlow.java:167](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L167) `PLAN_TIME_LIMIT_MS`: Run the AgateFlow Benchmark on the Control Hub. Raise this if many plans hit it and come out slower than on the desktop; lower it if replans come back too late while driving.
- [ ] [DriveModel.java:36](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/DriveModel.java#L36) `FORWARD_SPEED_PER_VOLT`: Run DriveModelTuner (after ForesightTuner) and paste its output over these.
- [ ] [DriveModel.java:57](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/DriveModel.java#L57) `TRACTION_ACCEL`: Drive full power forward from a stop on the field tiles. If the wheels spin, lower this until the estimate matches.
- [ ] [DriveModel.java:60](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/DriveModel.java#L60) `SETTLE_SECONDS`: Drive a few short paths and time from the robot reaching the end to the follower saying it is done. Set this to that.
- [ ] [TeamTuning.java:34](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/TeamTuning.java#L34): Add DriveModelTuner the same way as ForesightTuner (code below). It measures the numbers agateflow/DriveModel needs.

### 14. Pickups: FLOWERS, GARDEN and floor POLLEN

- [ ] [AgateFlow.java:143](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L143) `FLOWER_INTAKE_RAISE_RUN`: Time how long the flower intake takes to come up, and set this to how far the robot backs away from a FLOWER in that time.
- [ ] [AgateFlow.java:174](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L174) `PICKUP_SPEED`: Drive into a POLLEN at rising speeds; set this to the fastest that still picks it up every time.
- [ ] [AgateFlow.java:177](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L177) `INTAKE_HALF_WIDTH`: Measure the intake's opening across (where a POLLEN gets grabbed) and set this to half of it.
- [ ] [AgateFlow.java:180](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L180) `INTAKE_DEPTH`: Drive slowly over a POLLEN and measure how far past the intake's front edge it is when the intake grabs it.
- [ ] [AgateFlow.java:185](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L185) `PICKUP_RUN`: Pick up POLLEN that sits at an angle to the robot's way in. Raise this if the intake hits them crooked and misses, lower it if pickUp routes are slow.
- [ ] [AgateFlow.java:188](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L188) `PICKUP_EXIT`: Watch a pickUp route: raise this if the robot speeds up before the POLLEN is all the way in, lower it if it stays slow for long after.
- [ ] [AgateFlow.java:191](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L191) `PICKUP_SIDE_MARGIN`: Run pickUp routes on the field: raise this if POLLEN gets missed at the intake's edges, lower it if Plan.skipped() leaves out ones the intake could get.
- [ ] [IntakePoses.java:30](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/IntakePoses.java#L30) `FLOWER_INTAKE_REACH`: Measure on the robot, flower intake down: turret center to where it touches the tiles (ROBOT.md says 275.3 mm).
- [ ] [IntakePoses.java:33](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/IntakePoses.java#L33) `FLOWER_REACH_INTO_OPENING`: Drive into a real FLOWER. Raise this if the flower intake doesn't reach the POLLEN, lower it if the robot's front hits the FLOWER.
- [ ] [IntakePoses.java:40](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/IntakePoses.java#L40) `FLOWER_APPROACH`: Shorten it if there's no room to line up, lengthen it if the flower intake catches the FLOWER's side.
- [ ] [IntakePoses.java:52](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/IntakePoses.java#L52) `GARDEN_RUN_UP`: Raise it if the robot isn't lined up yet when the intake reaches the line.
- [ ] [IntakePoses.java:55](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/IntakePoses.java#L55) `GARDEN_END_GAP`: Lower it if the POLLEN in the corner is left behind.
- [ ] [IntakePoses.java:58](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/IntakePoses.java#L58) `GARDEN_WALL_GAP`: Raise it if the robot rubs the audience wall on the GARDEN run.
- [ ] [RobotCommands.java:56](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L56) `FLOWER_RAISE_MS`: Time how long the flower intake takes to come all the way up (film it). Set this a little longer.

### 15. AgateFlow on the field

- [ ] [AgateFlow.java:95](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L95) `WALL_GAP`: Raise it if rubbing a wall slows the robot down or drags its heading round.
- [ ] [AgateFlow.java:103](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L103) `WALL_CONTACT_SPEED`: Lower it if the odometry pods skip or the robot jolts when it reaches a wall; raise it if wall runs are slow.
- [ ] [AgateFlow.java:110](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L110) `SAFETY_MARGIN`: Raise if the robot brushes zones on planned paths, lower if paths go needlessly wide.
- [ ] [AgateFlowCommands.java:41](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L41) `TIMEOUT_SCALE`: Watch a few autos: raise if a drive times out close to its target, lower if a stuck robot waits too long.
- [ ] [AgateFlowCommands.java:47](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L47) `TIMEOUT_EXTRA_SECONDS`: Check together with TIMEOUT_SCALE on the robot.
- [ ] [AgateFlowCommands.java:49](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L49) `REPLAN_EXTRA_SECONDS`: Check on the robot with something pushing it off its path: the drive should still end.
- [ ] [AgateFlowCommands.java:55](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L55) `MAX_DETOURS`: In a test OpMode, drop a vision zone in the robot's way a few times in one drive. It should go round each one and still end.
- [ ] [AgateFlowCommands.java:63](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L63) `MAX_OVERTIME_SECONDS`: Watch drives that run past their deadline: raise this if one still closing in on its stop gives up, lower it if a crawling robot holds up the auto.
- [ ] [AgateFlowCommands.java:69](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L69) `STOP_BRAKING_POWER`: In a test OpMode, add a vision zone 15 in. in front of the robot while it drives at full speed. It should stop short and straight, and the battery reading shouldn't drop under 9 V. Lower this if the wheels skid or the hub browns out.
- [ ] [AgateFlowCommands.java:81](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L81) `REPLAN_OFF_PATH`: Push the robot off its path by hand while it drives: it should replan once it is this far off, and not from normal wobble.
- [ ] [EtaCalibration.java:19](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/EtaCalibration.java#L19) `TIME_SCALE`: After a few autos with AgateFlow, copy the learned TIME_SCALE from Panels into the code here.
- [ ] [ParkGuard.java:48](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/ParkGuard.java#L48) `MARGIN_SECONDS`: Run an auto that runs long and check it ends parked with a little time to spare. Raise if it's late, lower if it parks too early.
- [ ] [ParkGuard.java:51](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/ParkGuard.java#L51) `REFRESH_MS`: Run an auto that replans a lot. Raise this if replans come back late (they share the planning thread with park estimates), lower it if parking starts much earlier than needed.
- [ ] [ParkGuard.java:54](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/ParkGuard.java#L54) `FALLBACK_SECONDS`: Block the park route with a vision zone in a test auto and check the robot still parks in time once it is clear.
