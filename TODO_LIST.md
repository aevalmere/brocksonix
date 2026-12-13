# TODO list

Generated from the `// TODO(step): ...` comments in TeamCode. Don't edit this file. Do the item, delete its TODO comment, and the list updates on the next build (or run `./gradlew todoList`). How to do each step is in TUNING_GUIDE.md.

Most important first: work from the top down. Phase 1 gets the robot playing TeleOp, phase 2 adds a scoring auto, phase 3 makes both better, and phase 4 adds AgateFlow and auto pickups.

**174 left.**

## Phase 1: TeleOp, bare minimum (60 left)

### 1. Wiring and configuration

- [ ] [HardwareNames.java:10](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/hardware/HardwareNames.java#L10) `FRONT_LEFT`: Make the robot configuration on the Driver Station with these names. Write each port in ROBOT.md.

### 2. Drivetrain and localization

- [ ] [Constants.java:16](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java#L16) `drivetrainConfig`: Robot forward (heading 0) must be the intake end. Corner poses and aiming depend on it.
- [ ] [Constants.java:17](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java#L17) `drivetrainConfig`: Run the Pedro Tests procedure (Localization, Line, Curve).
- [ ] [Drive.java:43](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Drive.java#L43) `HOLD_WHEN_STOPPED`: Drive around and let go. If holding feels jumpy, set false.
- [ ] [Drive.java:45](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Drive.java#L45) `HOLD_BELOW_SPEED`: Drive around and let go. Raise if it rolls on before holding; lower if the hold feels jumpy.

### 3. Storage and rail

- [ ] [Robot.java:97](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/Robot.java#L97) `COMPRESS_ON`: Fill storage to 4 and watch the 4th ball: the pulse should press the balls together without pushing one out or into the wheel. Flip the signs if it pulls them the wrong way.
- [ ] [Intake.java:25](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Intake.java#L25) `COLLECT_POWER`: Lower it if balls jam or bounce.
- [ ] [Intake.java:28](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Intake.java#L28) `LOADED_POWER`: Lower it if balls jam or bounce once the first ball is in.
- [ ] [Intake.java:31](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Intake.java#L31) `REVERSE_POWER`: Storage Test, hold Circle with balls loaded: they must back out without flying out of the intake. Lower it (toward 0) if they do.
- [ ] [Storage.java:37](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Storage.java#L37) `DEBOUNCE_MS`: Raise (in ms) if the ball count flickers.
- [ ] [Storage.java:39](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Storage.java#L39) `FULL_HOLD_MS`: Feed balls one at a time. Full must appear only on the 4th.
- [ ] [Transfer.java:41](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L41) `REVERSED`: Storage Test, Cross on: the transfer must move balls toward the shooter.
- [ ] [Transfer.java:46](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L46) `COLLECT_POWER`: Lower it if balls jam or bounce.
- [ ] [Transfer.java:49](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L49) `SEAT_MS`: Storage Test: the shortest time that leaves the first ball seated at slot 1. Lower it if the ball gets pushed into transfer2.
- [ ] [Transfer.java:53](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L53) `REVERSE_POWER`: Storage Test, hold Circle with balls loaded: lower it (toward 0) along with Intake.REVERSE_POWER if balls fly out of the intake.
- [ ] [Transfer.java:57](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L57) `TRANSFER2_SHOOT_POWER`: Shooter Test, wheel on, hold RB with balls loaded: every ball must go into the wheel. Lower it only if balls bounce off the wheel.
- [ ] [Transfer.java:60](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L60) `TRANSFER2_IDLE_POWER`: Storage Test, balls loaded, not shooting: the least backward power (toward 0) that keeps the ball at slot 1 out of the wheel without fighting the transfer.

### 5. Turret

- [ ] [Turret.java:60](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L60) `CENTER_POSITION`: Turret Test, raw mode: measure the five positions again. The front moved from 0.462 to 0.08 on Dec 12 2026 (half a turn) and the five were not measured again. The front belongs near raw 0.5, the middle of the travel, so the limits are behind the robot: if it is not there, mesh the servo gears again with the shooter facing forward at raw 0.5.
- [ ] [Turret.java:73](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L73) `TURRET2_OFFSET`: Turret Test, raw mode, fight check: holding still at raw 0.3, 0.5 and 0.7, "Hub power" must read about the same with both servos on as with one alone. More with both on means they push against each other: find TURRET2_OFFSET again there. If no single value works at all three, check TURRET2_REVERSED and that both ports have the same servo type ("Turret pulses").
- [ ] [Turret.java:82](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L82) `TURRET_DEG_PER_SEC`: Turret Test, Square (step test, STEP_DEG 90): film it and time a 90° step. 90 / seconds = this. Lower it if "On target" shows before the turret really stops.
- [ ] [Turret.java:86](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Turret.java#L86) `ON_TARGET_DEG`: Largest aim error that still scores. Find it once the shooter works.

### 6. Shooter

- [ ] [ShooterTune.java:55](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/test/ShooterTune.java#L55) `OPEN_LOOP_POWERS`: After the first run, check the RPM at the top power is above the highest ShotTables.SHOT_RPM row; if not, add a higher power.
- [ ] [ShooterTune.java:84](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/test/ShooterTune.java#L84) `REMOTE_TIMEOUT_SEC`: On the robot's Wi-Fi, check the wheel never cuts out with tune_link.py still running (it pings every 0.5 s). Raise this only if it does.
- [ ] [FireControl.java:62](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L62) `READY_HOLD_MS`: Main TeleOp: raise if bursts start while the turret is still settling.
- [ ] [FireControl.java:66](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L66) `BURST_RPM_FLOOR`: Main TeleOp, hold RB with 4 balls: watch the lowest RPM during the burst. Set this well past that sag, so a normal burst never pauses; lower it if the last balls of a burst fall short. 0 turns the check off.
- [ ] [FireControl.java:71](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L71) `SHOT_DIP_RPM`: Shooter Test: watch RPM as a ball goes through. Set a bit under the smallest dip you see.
- [ ] [FireControl.java:78](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L78) `DIP_WINDOW_MS`: Shooter Test: longer than a ball's dip takes to reach SHOT_DIP_RPM (watch the RPM as a ball goes through), and far shorter than the wheel takes to coast down SHOT_DIP_RPM with the power off (Cross turns the wheel off: do it at full speed and time it).
- [ ] [FireControl.java:81](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L81) `NO_SHOT_WARN_MS`: Main TeleOp, hold RB with balls loaded: a bit longer than the slowest time from the rail starting to the first shot counted.
- [ ] [Shooter.java:55](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L55) `REVERSED`: Shooter Test, hold Square at low power: the wheel must turn the shooting direction. false since Dec 11 2026 (the new shooter turned the wrong way with true).
- [ ] [Shooter.java:57](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L57) `ENCODER_REVERSED`: RPM must read positive while shooting. The code doesn't tie it to REVERSED, but with the encoder on this motor's port the two must be equal.
- [ ] [Shooter.java:65](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L65) `KV`: Shooter Test, KP at 0: set KV so the wheel settles just under target at 2000, 3500 and 5000 RPM ("Shooter parts" F is this part). Then put KP back.
- [ ] [Shooter.java:75](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L75) `KP`: Raise until it gets back fast after a ball; lower if the power jumps around a lot at a steady target.
- [ ] [Shooter.java:82](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L82) `KI`: Only if it still settles off target after KV and KP: raise a little until it reaches target.
- [ ] [Shooter.java:93](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L93) `KD`: Leave at 0 unless it overshoots after KV, KP and KI are tuned, and then only up to about 0.0002.
- [ ] [Shooter.java:102](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L102) `D_FILTER`: Only with KD on: raise (smoother) if the D part jumps around.
- [ ] [Shooter.java:115](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L115) `RPM_TOLERANCE`: Largest RPM error that still scores at mid range. Not under 90: the RPM reading moves in steps of about 43.
- [ ] [Shooter.java:123](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L123) `RAMP_DOWN_RPM_PER_SEC`: Shooter Test: drop TARGET_RPM by 500 and watch the RPM come down. Lower (gentler) if it dips under the new target; raise if the wheel gets there long before "At speed" turns true.
- [ ] [Shooter.java:157](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L157) `WATCHDOG_MS`: Only if the watchdog trips on a normal spin-up: raise this, or lower WATCHDOG_MIN_RPM.
- [ ] [Shooter.java:215](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L215) `configure()`: Shooter Test, wheel on: D-pad down once or twice and time the 100 to 200 RPM coast-down. Driving toward the HIVE and trimming down both lower the target, and atSpeed() holds off a burst until the wheel gets there. If that takes too long, tell the programmers to add braking or a small reverse power.
- [ ] [Transfer.java:64](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L64) `T2_CLOSED_LOOP`: Shooter Test, hold Cross (transfer2 alone, no balls): tune KF, KV, KP like the shooter until RPM sits on T2_SHOOT_RPM. Then turn this on.
- [ ] [Transfer.java:67](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L67) `T2_SHOOT_RPM`: The RPM transfer2 should hold while feeding a shot: with balls loaded, the highest speed that still feeds them cleanly into the wheel.
- [ ] [Transfer.java:70](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L70) `T2_KF`: Hold Cross in Shooter Test with T2_KP at 0: set T2_KV so RPM settles just under T2_SHOOT_RPM, then T2_KF for the friction part.
- [ ] [Transfer.java:75](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L75) `T2_KP`: Raise until it gets back to speed fast after a ball; lower if the power jumps around.
- [ ] [Transfer.java:78](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Transfer.java#L78) `T2_KI`: Only if it still settles off target after KV and KP.

### 7. Shot tables

- [ ] [Field.java:72](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/Field.java#L72) `PASS_TARGET_RED_X`: Remote Tune, set an up cell (`upcell`) and fire from the other half (Main TeleOp never passes now): pick where passes should land, set X and Y, and check real passes land there on both halves and none leaves the field (G405).
- [ ] [FireControl.java:54](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/FireControl.java#L54) `PASS_ENABLED`: ShotTables.PASS_RPM is a placeholder. Until it is filled from real passes, check no pass from the wrong half can leave the field (G405), or set this false.
- [ ] [ShotTables.java:29](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L29) `SHOT_RPM`: Shooter Test: stand at each distance (the screen shows it), trim RPM until shots score, put it in that row. Only 47.4 in is measured since the copper tape (Dec 12 2026); 35.6, 42.5 and 68.1 in were scored before it: shoot those three again first, then the autos' start pose (48.5 in, which scored at 3100 and now gets about 3245), near 38 in, near 55 in and past 75 in.
- [ ] [ShotTables.java:72](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L72) `SHOT_MIN_DISTANCE`: Set to the closest and farthest distances where SHOT_RPM's shots really score.
- [ ] [ShotTables.java:81](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L81) `IDLE_RPM`: Set to the RPM the robot shoots at most, so the wheel is near speed when the first aim comes. 2200 scored in Shooter Test one tile off the GARDEN at the AUDIENCE cell.
- [ ] [ShotTables.java:89](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L89) `AIM_SHIFT_IN`: Fire from the GARDEN corner and from straight beside the HIVE. Balls hit the near side of the opening = raise it; bounce off the far wall and out = lower it. 0 turns the shift off.
- [ ] [ShotTables.java:118](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L118) `SHOT_FEED_POWER`: Lower at long range if back-to-back balls miss because RPM hasn't recovered.
- [ ] [ShotTables.java:125](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L125) `PASS_RPM`: Remote Tune, set an up cell (`upcell`) and fire from the other half (Main TeleOp never passes now): fill it from real passes, like SHOT_RPM. Check from the far end of the table that no pass can leave the field (G405).
- [ ] [ShotTables.java:135](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L135) `PASS_FEED_POWER`: Lower it if back-to-back passes land short or scatter.

### 8. Field and relocalizing

- [ ] [Field.java:82](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/Field.java#L82) `CENTER_TO_INTAKE_WALL`: CAD says 203 mm. Check with a tape: intake flat on a wall, wall to turret center. Is the stowed flower intake further out?
- [ ] [Field.java:85](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/Field.java#L85) `CENTER_TO_SIDE_WALL`: CAD outer frame rails say 149 mm (298 wide, not 280). Check with a tape.
- [ ] [Field.java:132](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/Field.java#L132) `cornerPose()`: Relocalize in all 4 corners and on both side walls (driver 2: D-pad down/up, Cross, Triangle, D-pad left, Circle), drive to a taped spot, and check the pose.
- [ ] [HiveCamera.java:59](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/HiveCamera.java#L59) `LOOK_MS`: In Hive Camera Test, park under a cell tipped down and hold Square or Circle: raise this if a frame of the up cell ever gets called down.
- [ ] [HiveCamera.java:62](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/HiveCamera.java#L62) `CONFIRM_MS`: Raise if the up cell flickers while the HIVE swings, lower if a tip shows late.
- [ ] [HiveCamera.java:64](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/HiveCamera.java#L64) `LOOK_LINE_IN`: In Hive Camera Test, find where an up cell's tags start to show; move this to match.
- [ ] [HiveCamera.java:71](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/HiveCamera.java#L71) `MAX_LOOK_DISTANCE_IN`: In Hive Camera Test, back away from an up cell until its tags stop showing; set this a few inches closer.

## Phase 2: Autonomous and competition (26 left)

### 9. First autonomous

- [ ] [AutoTemplate.java:32](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoTemplate.java#L32): Copy this file for a real auto, fill in the poses and the routine, and delete the @Disabled line.
- [ ] [AutoTemplate.java:38](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoTemplate.java#L38) `START_X`: Measure where the robot starts on the field. Center of the turret, with the robot sitting in place.
- [ ] [AutoTemplate.java:42](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoTemplate.java#L42) `SHOOT_X`: Pick where to shoot from and check the distance to the cell is inside the ShotTables range. The placeholder is 37.4 in. from the AUDIENCE cell, 36 deg off its front.
- [ ] [AutoTemplate.java:46](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoTemplate.java#L46) `DRIVE_TIMEOUT_MS`: Time the drive to the shooting spot, then add margin. Pedro never gives up on a path by itself, so without a limit a blocked robot waits there all auto.
- [ ] [AutoTemplate.java:92](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoTemplate.java#L92) `schedule()`: Replace this placeholder with the real routine.
- [ ] [RobotCommands.java:47](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L47) `SHOOT_READY_TIMEOUT_MS`: Run an auto that shoots its preload right at Start and time from Start to the first ball leaving. Set this about 1 s longer.
- [ ] [RobotCommands.java:55](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L55) `SHOOT_ONE_TIMEOUT_MS`: Time a normal 1-ball shot from the rail starting to feed, then add margin. Long enough that a good shot never times out, short enough that a misfeed doesn't eat the auto.
- [ ] [RobotCommands.java:58](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L58) `SHOOT_ALL_TIMEOUT_MS`: Time a full burst the same way.
- [ ] [RobotCommands.java:61](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L61) `LAST_BALL_MS`: shootAll with 4 balls: watch the last ball. Raise it until the last ball always reaches the wheel before the rail stops; lower it to end bursts sooner.
- [ ] [RobotCommands.java:67](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L67) `RETRY_UNJAM_MS`: Jam a ball on purpose and run shootAllWithRetry. Raise until the retry frees it, but balls must not come out of the intake.
- [ ] [RobotCommands.java:69](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L69) `SHOOT_RETRIES`: Each retry can cost RETRY_UNJAM_MS + SHOOT_READY_TIMEOUT_MS + SHOOT_ALL_TIMEOUT_MS. Set to 0 if retries never fix anything.
- [ ] [RobotCommands.java:71](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L71) `PRELOAD_READY_TIMEOUT_MS`: Time the preload at Start a few times (the Driver Station's Shot line says what it waits on). Lower this once it always fires well inside it.
- [ ] [RobotCommands.java:74](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L74) `SHOOT_ALL_BLIND_FEED_MS`: Run shootAll with one ball sitting where no beam sees it. Lower this until that ball still always gets out.
- [ ] [RobotCommands.java:77](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L77) `PRELOAD_BLIND_FEED_MS`: Time a 4-ball preload burst from the first feed. Set this a little longer.
- [ ] [LockedTurret.java:37](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/zenith/LockedTurret.java#L37) `MARGIN_IN`: Run a locked auto and watch the turn at a stop beside a wall. Raise it if a corner brushes the wall; lower it if the robot moves off its stop more than it has to.
- [ ] [LockedTurret.java:40](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/zenith/LockedTurret.java#L40) `MAX_SHIFT_IN`: Raise it if the Aim line says "no room to turn" at a stop; lower it if shots end up too far from their stop.
- [ ] [LockedTurret.java:43](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/zenith/LockedTurret.java#L43) `MOVE_TIMEOUT_MS`: Time a 180 degree turn at a stop (the Driver Station's Aim line shows how each one ended). Set this a little over the slowest.
- [ ] [LockedTurret.java:47](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/zenith/LockedTurret.java#L47) `REFINE_DEG`: Fire a burst from a stop. Lower it if shots drift off; raise it if the robot buzzes on the aim.
- [ ] [LockedTurret.java:52](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/zenith/LockedTurret.java#L52) `DONE_IN`: Watch the Aim line: if turns often run to their time limit, loosen these; if shots start while the robot still swings, tighten them.
- [ ] [TeamZenithRobot.java:90](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/zenith/TeamZenithRobot.java#L90) `PATH_TIMEOUT_SECONDS`: Time the longest path in your autos at full speed, then add margin. Too short cuts real paths; too long lets a stuck robot push.
- [ ] [TeamZenithRobot.java:107](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/zenith/TeamZenithRobot.java#L107) `COAST_STOP_STEPS`: Run Solo Auto and watch the stop before the far-wall FLOWER. Still tips: lower COAST_DOWN_TO_SPEED. Too slow: raise it, or raise COAST_DECEL_SCALE.
- [ ] [TeamZenithRobot.java:139](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/zenith/TeamZenithRobot.java#L139) `STALLED_SPEED`: Drive into a FLOWER with the flower intake down. Lower these until the drive-in ends within about half a second of touching, but never while it is still speeding up.
- [ ] [TeamZenithRobot.java:152](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/zenith/TeamZenithRobot.java#L152) `SETTLE_IN`: Watch the Settle line on the Driver Station after a run. Tighten these until shots and FLOWER drive-ins are repeatable; loosen them if settle always runs out of time.

### 10. Before competition

- [ ] [MainTeleOp.java:47](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOp.java#L47) `FULL_TELEMETRY`: Set to false before competition.
- [ ] [Drive.java:48](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Drive.java#L48) `PREDICTIVE_HOLD`: Off: on the robot (Dec 2026) it lurched back and into walls, since Foresight's brake numbers predict the stop wrong (the two tunes' strafe linear brake differ 0.093 vs 0.051). Try it again only after a Line test stops cleanly with no drive-back.
- [ ] [PanelsSettings.java:21](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/PanelsSettings.java#L21) `EVENT_BUILD`: set true for event builds so Panels never starts (R704.D).

## Phase 3: Make it better (45 left)

### 11. Shooting while moving

- [ ] [RemoteTune.java:123](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/test/RemoteTune.java#L123) `MAX_REMOTE_SPEED`: Full speed by the team's choice (Dec 10 2026). Lower it if a lag drill overshoots its stop toward a wall.
- [ ] [RemoteTune.java:138](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/test/RemoteTune.java#L138) `TIMEOUT_SPEED_IN_PER_SEC`: Watch the first drives: raise it if a normal drive times out before it arrives, lower it if a stuck robot pushes too long.
- [ ] [DrivePredictor.java:30](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/DrivePredictor.java#L30) `MAX_FORWARD_SPEED`: Main TeleOp or Drive Test: drive straight forward at full stick and read the speed once it is steady. Constants' Foresight tunes measured 80.5 in/s at 11.8 V to 91 at 13.6 V.
- [ ] [DrivePredictor.java:33](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/DrivePredictor.java#L33) `MAX_STRAFE_SPEED`: The same, strafing. The Foresight tunes measured 67 to 73 in/s.
- [ ] [DrivePredictor.java:36](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/DrivePredictor.java#L36) `TIME_CONSTANT_SEC`: Move Shot Tune, then tools/sotm_tune.py (the log has the stick powers). By eye: drive past the HIVE, let go and fire as it slows. Balls land behind the cell (against the way it drove) = it slows slower than this says, raise it; ahead = lower it.
- [ ] [ShotSolver.java:62](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L62) `LEAD`: On since Dec 13 2026, not yet checked on the robot. Drive steadily past the HIVE and fire. Lands ahead of the cell = flight times too short (raise FLIGHT_TIME_SCALE); behind = too long (lower it). Set false to go back to shots that only score standing still.
- [ ] [ShotSolver.java:64](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L64) `PREDICT`: On since Dec 13 2026, not yet checked on the robot. Tune the latencies below with it on; set false if the turret twitches or leads the wrong way.
- [ ] [ShotSolver.java:66](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L66) `TURRET_LATENCY_SEC`: With PREDICT on: if the turret lags while driving, raise it; if it aims ahead, lower it.
- [ ] [ShotSolver.java:69](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L69) `RELEASE_LATENCY_SEC`: About one loop (Loop ms in telemetry, 0.02 to 0.04 s). Not the feed time: the aim keeps updating while the ball is fed.
- [ ] [ShotSolver.java:72](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L72) `VELOCITY_LATENCY_SEC`: With LEAD and PREDICT on, drive past the HIVE, brake hard and fire as it stops. Lands behind the cell (along the way it drove) = raise it; ahead = lower it.
- [ ] [ShotSolver.java:76](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L76) `USE_ACCEL`: Only if the aim twitches while driving at a steady speed: raise ACCEL_FILTER toward 0.9, or set this false.
- [ ] [ShotSolver.java:81](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L81) `MAX_ACCEL`: Only if hard brakes still land behind the cell after VELOCITY_LATENCY_SEC: raise it toward DriveModel.TRACTION_ACCEL.
- [ ] [ShotSolver.java:84](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L84) `MAX_ANGULAR_ACCEL`: Only if PREDICT's turret aim lags when the robot starts or stops spinning hard: raise it. If the aim twitches while turning steadily, lower it.
- [ ] [ShotSolver.java:89](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L89) `FLIGHT_TIME_SCALE`: The quick fix for every moving shot at once. Drive past the HIVE at a steady speed and fire: balls land ahead of the cell (the way the robot drives) = raise it, behind = lower it. Once it is right, tools/sotm_tune.py gives the SHOT_FLIGHT_TIME rows and this goes back to 1.
- [ ] [ShotSolver.java:93](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L93) `STILL_SPEED`: Main TeleOp, robot standing still: watch the "Move shot velocity" line's measured numbers. Set STILL_SPEED and STILL_TURN_DEG_PER_SEC just above what a standing robot reads.
- [ ] [ShotSolver.java:103](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L103) `MOTION_GATE`: Set false only to see what the gate was holding back: every moving shot then fires, good or not.
- [ ] [ShotSolver.java:106](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L106) `FLIGHT_TIME_ERROR`: Lower toward 0.05 once SHOT_FLIGHT_TIME is tuned from marked shots (tools/sotm_tune.py), so faster passes may fire.
- [ ] [ShotSolver.java:109](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L109) `TIMING_ERROR_SEC`: Lower toward 0.015 once TURRET_LATENCY_SEC and RELEASE_LATENCY_SEC are tuned, so shots fire through harder turns and brakes.
- [ ] [ShotSolver.java:112](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L112) `MAX_MOTION_MISS_IN`: Main TeleOp, "Move shot" line: raise it if good-looking moving shots are held back, lower it if moving shots that fire miss sideways.
- [ ] [ShotSolver.java:118](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L118) `WHEEL_LAG_SEC`: Shooter log: how long the wheel takes to close most of a 100 RPM change of target. Lower it if shots driving straight at the HIVE are held back for no reason.
- [ ] [ShotSolver.java:121](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotSolver.java#L121) `WHEEL_BEHIND_RPM`: Shooter Test at one spot: trim the RPM down, then up, until shots stop scoring. Set this to about half the smaller of the two.
- [ ] [ShotTables.java:100](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/ShotTables.java#L100) `SHOT_FLIGHT_TIME`: Slow-motion video of shots at near, mid and far distances.
- [ ] [TurnPredictor.java:35](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/TurnPredictor.java#L35) `MAX_TURN_RATE_DEG_PER_SEC`: Continuous Test, robot on the field: hold the turn stick fully (no drive stick, slow mode off) and read "Yaw rate measured" once it is steady.
- [ ] [TurnPredictor.java:39](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/TurnPredictor.java#L39) `TURN_TIME_CONSTANT_SEC`: Continuous Test: snap the turn stick fully and back. "Yaw rate predicted" should rise and fall with "Yaw rate measured": raise this if predicted gets there first, lower it if measured does.
- [ ] [TurnPredictor.java:43](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/shot/TurnPredictor.java#L43) `LEAD_SEC`: Continuous Test, tracking on: turn in place. Raise until the orange turret line stops trailing the yellow line, lower if it runs ahead.
- [ ] [Shooter.java:105](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L105) `KA`: Main TeleOp: drive straight toward and away from the HIVE while watching Shooter RPM. Raise from 0 until the wheel keeps up with the target without overshooting it.
- [ ] [Shooter.java:108](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L108) `TARGET_RATE_FILTER`: Raise (smoother) if the kA part jumps around; lower if it reacts too late.
- [ ] [Shooter.java:111](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Shooter.java#L111) `MAX_TARGET_RATE`: With KA on, drive full speed straight at the HIVE and watch "target changing" in telemetry. Set this a little above the biggest number you see.

### 12. Driver feel, feedback and loop time

- [ ] [Feedback.java:34](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/driver/Feedback.java#L34) `WARNING_STRENGTH`: Warning buzz: strong and unmistakable, long enough to feel, short enough not to annoy. Raise the cooldown if a flickering warning still annoys.
- [ ] [Feedback.java:42](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/driver/Feedback.java#L42) `RELOCALIZE_STRENGTH`: Relocalized buzz: one short, strong pulse that can't be mistaken for the 3-pulse warning. Long enough to feel while driving.
- [ ] [Feedback.java:46](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/driver/Feedback.java#L46) `FULL_STRENGTH`: Full rumble: soft enough to drive with, strong enough to notice. The gamepad light only works on PlayStation controllers.
- [ ] [Field.java:63](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/Field.java#L63) `CELL_SWITCH_BAND`: Drive across the middle. Raise it if the turret flips between cells (or between shoot and pass) too eagerly.
- [ ] [ShootingZone.java:33](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/ShootingZone.java#L33) `RED_FAR_CORNERS`: Placeholder. Main TeleOp with zone fire on (driver 1 Triangle): shoot from all along the zone's edge and pull in any corner where shots miss. Any part of the robot in the zone fires, so keep the whole trapezoid inside where shots score. Keep it convex.
- [ ] [MainTeleOp.java:55](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOp.java#L55) `TELEMETRY_INTERVAL_MS`: Watch Loop ms with everything running, goal under 15. Check again with FULL_TELEMETRY false.
- [ ] [MainTeleOp.java:57](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOp.java#L57) `TURRET_TRIM_RATE_DEG_PER_SEC`: Driver 2 practice: a typical miss should take about a second of full stick to fix. Raise it if fixing takes too long, lower it if the trim is hard to stop in the right place.
- [ ] [MainTeleOp.java:70](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOp.java#L70) `RPM_TRIM_RATE_PER_SEC`: Same as the turret trim, for shots that land short or long.
- [ ] [MainTeleOp.java:73](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOp.java#L73) `TRIM_STICK_DEADBAND`: Raise it if a resting stick still moves a trim; lower it if a small push does nothing.
- [ ] [MainTeleOp.java:76](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOp.java#L76) `TRIGGER_THRESHOLD`: Raise it if a resting finger fires LT; lower it if a full pull doesn't register.
- [ ] [TurretCooked.java:62](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/TurretCooked.java#L62) `AIM_KP`: Hold LT a quarter turn off the goal. Raise it until the robot swings onto the aim quickly; lower it if it swings past and comes back.
- [ ] [TurretCooked.java:65](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/TurretCooked.java#L65) `AIM_KD`: Raise it if the aim lock overshoots and wobbles; lower it if the turn feels held back.
- [ ] [TurretCooked.java:68](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/TurretCooked.java#L68) `AIM_MIN_POWER`: Hold LT a few degrees off the goal. If "Aim lock" stays more than 3° off and the robot doesn't move, raise it; if the robot buzzes back and forth on the aim, lower it.
- [ ] [TurretCooked.java:73](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/TurretCooked.java#L73) `AIM_MAX_POWER`: Lower it if the aim lock's turn throws the robot around; raise it if a big turn is too slow.
- [ ] [Drive.java:55](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Drive.java#L55) `HEADING_KP`: Strafe with the turn stick centered. Raise until the heading stays put; lower if it wobbles.
- [ ] [Drive.java:58](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Drive.java#L58) `HEADING_KD`: Raise if the heading hold overshoots and swings back; lower if it feels sluggish.
- [ ] [Drive.java:63](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Drive.java#L63) `HOLD_HEADING_BELOW_DEG_PER_SEC`: Spin fast and let go of the turn stick. Lower if it snaps back toward where you let go.

## Phase 4: AgateFlow and auto pickups (43 left)

### 13. AgateFlow setup

- [ ] [AgateFlow.java:72](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L72) `ROBOT_RADIUS`: Measure the farthest point of the robot from the turret center (wedge tips, intake). A circle this big must cover the whole robot.
- [ ] [AgateFlow.java:75](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L75) `ROBOT_FRONT`: Confirm ROBOT_FRONT and ROBOT_HALF_WIDTH equal the measured Field.CENTER_TO_INTAKE_WALL and CENTER_TO_SIDE_WALL (step 8), and tape the turret center to the chassis back for ROBOT_BACK.
- [ ] [AgateFlow.java:116](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L116) `CONTACT_RADIUS`: The smallest distance from the turret center to the robot's outside (the back is about 5.7 in.).
- [ ] [AgateFlow.java:170](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L170) `PLAN_TIME_LIMIT_MS`: Run the AgateFlow Benchmark on the Control Hub. Raise this if many plans hit it and come out slower than on the desktop; lower it if replans come back too late while driving.
- [ ] [AgateFlow.java:185](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L185) `RESCUE_TIME_LIMIT_MS`: Run the AgateFlow Benchmark on the Control Hub with a park next to a wall. Raise this if far-away parks still find no plan, lower it if estimates come back late.
- [ ] [DriveModel.java:36](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/DriveModel.java#L36) `FORWARD_SPEED_PER_VOLT`: Run DriveModelTuner (after ForesightTuner) and paste its output over these.
- [ ] [DriveModel.java:61](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/DriveModel.java#L61) `TRACTION_ACCEL`: Drive full power forward from a stop on the field tiles. If the wheels spin, lower this until the estimate matches.
- [ ] [DriveModel.java:64](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/DriveModel.java#L64) `SETTLE_SECONDS`: Drive a few short paths and time from the robot reaching the end to the follower saying it is done. Set this to that.
- [ ] [TeamTuning.java:48](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/TeamTuning.java#L48): Add DriveModelTuner the same way as ForesightTuner (code below). It measures the numbers agateflow/DriveModel needs.

### 14. Pickups: FLOWERS, GARDEN and floor POLLEN

- [ ] [AgateFlow.java:146](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L146) `FLOWER_INTAKE_RAISE_RUN`: Time how long the flower intake takes to come up, and set this to how far the robot backs away from a FLOWER in that time.
- [ ] [AgateFlow.java:190](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L190) `PICKUP_SPEED`: Drive into a POLLEN at rising speeds; set this to the fastest that still picks it up every time.
- [ ] [AgateFlow.java:193](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L193) `INTAKE_HALF_WIDTH`: Measure the intake's opening across (where a POLLEN gets grabbed) and set this to half of it.
- [ ] [AgateFlow.java:196](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L196) `INTAKE_DEPTH`: Drive slowly over a POLLEN and measure how far past the intake's front edge it is when the intake grabs it.
- [ ] [AgateFlow.java:201](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L201) `PICKUP_RUN`: Pick up POLLEN that sits at an angle to the robot's way in. Raise this if the intake hits them crooked and misses, lower it if pickUp routes are slow.
- [ ] [AgateFlow.java:204](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L204) `PICKUP_EXIT`: Watch a pickUp route: raise this if the robot speeds up before the POLLEN is all the way in, lower it if it stays slow for long after.
- [ ] [AgateFlow.java:207](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L207) `PICKUP_SIDE_MARGIN`: Run pickUp routes on the field: raise this if POLLEN gets missed at the intake's edges, lower it if Plan.skipped() leaves out ones the intake could get.
- [ ] [IntakePoses.java:30](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/IntakePoses.java#L30) `FLOWER_INTAKE_REACH`: Measure on the robot, flower intake down: turret center to where it touches the tiles (ROBOT.md says 275.3 mm).
- [ ] [IntakePoses.java:33](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/IntakePoses.java#L33) `FLOWER_REACH_INTO_OPENING`: Drive into a real FLOWER. Raise this if the flower intake doesn't reach the POLLEN, lower it if the robot's front hits the FLOWER.
- [ ] [IntakePoses.java:40](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/IntakePoses.java#L40) `FLOWER_APPROACH`: Shorten it if there's no room to line up, lengthen it if the flower intake catches the FLOWER's side.
- [ ] [IntakePoses.java:52](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/IntakePoses.java#L52) `GARDEN_RUN_UP`: Raise it if the robot isn't lined up yet when the intake reaches the line.
- [ ] [IntakePoses.java:55](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/IntakePoses.java#L55) `GARDEN_END_GAP`: Lower it if the POLLEN in the corner is left behind.
- [ ] [IntakePoses.java:58](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/IntakePoses.java#L58) `GARDEN_WALL_GAP`: Raise it if the robot rubs the audience wall on the GARDEN run.
- [ ] [RobotCommands.java:80](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/RobotCommands.java#L80) `FLOWER_RAISE_MS`: Time how long the flower intake takes to come all the way up (film it). Set this a little longer.
- [ ] [StallRecovery.java:43](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/StallRecovery.java#L43) `STALL_SPEED`: Run a sweep with a ball wedged against the wall. Lower these until a stuck robot is caught within about half a second, but a slow sweep never counts as stuck.
- [ ] [StallRecovery.java:54](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/commands/StallRecovery.java#L54) `BACKOFF_TO_IN`: Watch a recovery: the robot must clear the wall before it spins, and the spin must free the ball without throwing balls out.

### 15. AgateFlow on the field

- [ ] [AgateFlow.java:98](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L98) `WALL_GAP`: Raise it if rubbing a wall slows the robot down or drags its heading round.
- [ ] [AgateFlow.java:106](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L106) `WALL_CONTACT_SPEED`: Lower it if the odometry pods skip or the robot jolts when it reaches a wall; raise it if wall runs are slow.
- [ ] [AgateFlow.java:113](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlow.java#L113) `SAFETY_MARGIN`: Raise if the robot brushes zones on planned paths, lower if paths go needlessly wide.
- [ ] [AgateFlowCommands.java:42](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L42) `TIMEOUT_SCALE`: Watch a few autos: raise if a drive times out close to its target, lower if a stuck robot waits too long.
- [ ] [AgateFlowCommands.java:48](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L48) `TIMEOUT_EXTRA_SECONDS`: Check together with TIMEOUT_SCALE on the robot.
- [ ] [AgateFlowCommands.java:50](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L50) `REPLAN_EXTRA_SECONDS`: Check on the robot with something pushing it off its path: the drive should still end.
- [ ] [AgateFlowCommands.java:56](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L56) `MAX_DETOURS`: In a test OpMode, drop a vision zone in the robot's way a few times in one drive. It should go round each one and still end.
- [ ] [AgateFlowCommands.java:64](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L64) `MAX_OVERTIME_SECONDS`: Watch drives that run past their deadline: raise this if one still closing in on its stop gives up, lower it if a crawling robot holds up the auto.
- [ ] [AgateFlowCommands.java:70](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L70) `STOP_BRAKING_POWER`: In a test OpMode, add a vision zone 15 in. in front of the robot while it drives at full speed. It should stop short and straight, and the battery reading shouldn't drop under 9 V. Lower this if the wheels skid or the hub browns out.
- [ ] [AgateFlowCommands.java:82](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/AgateFlowCommands.java#L82) `REPLAN_OFF_PATH`: Push the robot off its path by hand while it drives: it should replan once it is this far off, and not from normal wobble.
- [ ] [EtaCalibration.java:19](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/EtaCalibration.java#L19) `TIME_SCALE`: After a few autos with AgateFlow, copy the learned TIME_SCALE from Panels into the code here.
- [ ] [ParkGuard.java:57](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/ParkGuard.java#L57) `MARGIN_SECONDS`: Run an auto that runs long and check it ends parked with a little time to spare. Raise if it's late, lower if it parks too early.
- [ ] [ParkGuard.java:60](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/ParkGuard.java#L60) `MIN_PARK_LEAD_SECONDS`: Run an auto that runs long from far away and check it parks in time. Raise if it's late even with a good estimate, lower if parking cuts off scoring it had time for.
- [ ] [ParkGuard.java:63](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/ParkGuard.java#L63) `REFRESH_MS`: Run an auto that replans a lot. Raise this if replans come back late (they share the planning thread with park estimates), lower it if parking starts much earlier than needed.
- [ ] [ParkGuard.java:66](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/ParkGuard.java#L66) `FALLBACK_SECONDS`: Block the park route with a vision zone in a test auto and check the robot still parks in time once it is clear.
- [ ] [ParkGuard.java:80](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/ParkGuard.java#L80) `QUICK_TIMEOUT_SCALE`: Watch a quick park: raise if a park that ran out of time stopped short, lower if a stuck one waits too long.
- [ ] [QuickPath.java:34](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/QuickPath.java#L34) `TOP_SPEED`: Park a few times and compare the Driver Station's "takes" with the real drive: raise TOP_SPEED and ACCEL if it arrives early, lower them if late.
- [ ] [QuickPath.java:46](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/agateflow/QuickPath.java#L46) `WALL_ROOM`: Watch parks from far away: the robot must never end against a wall. Raise this if one ends up touching it.
