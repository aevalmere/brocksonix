# Software innovations

What is new or unusual in our robot code for BIOBUZZ (2026-27), how each part works, and where to find it. Paths are under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. Names in capitals are Panels tunables. The numbers given for them are the current defaults, and most are still guesses until the robot is tuned.

**Status (2026-12-06).** Pedro is tuned (Dec 2026: CAD pod offsets confirmed, ForesightTuner at 11.8 V and 12.8 V) and the drive has run on the robot; the mechanisms are next. The robot changed on 2026-12-06: one shooter motor (a topspin undershooter with a fixed hood, its RPM from one distance table still to be filled), a second transfer motor that now works as the gate at slot 1 (the door servo is gone, Dec 2026), and a turret on two positional servos (its encoder came off in Dec 2026); the coax hood is gone. 346 JUnit tests in 55 classes run on a laptop (section 7 has the count by group). In a Gradle run on 2026-12-07, after the door removal rewrote `FireControlTest` and added `RailPlantTest` (4), 199 passed and 1 was skipped: the Zenith auto sim, which runs only when an auto is named. The Pedro Quickstart's latest fix (the Pinpoint tuner reads the pod directions before Stop) is merged. The rest gets checked on the robot with the test OpModes, following `TUNING_GUIDE.md`.

1. [How the code is built](#1-how-the-code-is-built)
2. [Shooting](#2-shooting)
3. [Storage and intake](#3-storage-and-intake)
4. [Safety](#4-safety)
5. [Driving and driver feedback](#5-driving-and-driver-feedback)
6. [AgateFlow, our path planner](#6-agateflow-our-path-planner)
7. [How the code is tested](#7-how-the-code-is-tested)
8. [Zenith and SimLoop](#8-zenith-and-simloop)

## 1. How the code is built

### Auto and TeleOp share one brain

`robot/Robot.update()` makes every decision once per loop: what the rail, shooter and turret do, and when the rail feeds balls into the shooter. OpModes only say what the drivers want. TeleOp sets `shootHeld` and `unjamHeld` from the buttons, flips `zoneFire`, and lets driver 2 set `upCell`. Autonomous commands (`robot/commands/RobotCommands`) set the same fields and wait on what `Robot` reports, like `shotsFired()` or `storage.isEmpty()`. Aiming, firing and safety rules exist in one copy, so a fix found in TeleOp practice fixes auto too.

`Retry` reruns an auto command while a check fails. `shootAllWithRetry` uses it: if balls are still stored after a burst times out, it reverses the rail for 200 ms and fires again. An auto with no alliance picked does nothing, because shooting at the wrong goal is worse than sitting still.

### Read, decide, write

Each loop reads every sensor first, decides, then writes every output at the end. So the decision to fire uses this loop's turret angle and this loop's flywheel speed, never one of each. Shoot versus pass is decided once per loop, from the robot's half of the field, before the aim is solved, so aiming and fire control can't disagree about which target they serve.

The loop stays fast: one bulk read per hub, motor and servo writes only when the value changes (`robot/hardware/Cached*`), battery voltage re-read every 250 ms, and no motor current reads. A motor power of 0 always goes out, however small the change. The shooter's motors use a finer write step (0.002 instead of 0.01), since 0.01 power is about 60 RPM of wheel speed and small Panels edits would look dead. Each cache's `raw()` hands out the device itself for anything the cache doesn't wrap, and clears the cache so the next write always goes out: a call through it (a new direction or pulse range, or an encoder reset that zeroes the power) can change what the last write did. With `MainTeleOp.FULL_TELEMETRY` off, telemetry drops to the warnings and loop time every 200 ms. The goal is under 15 ms per loop.

### Everything tunable live

Every tunable is a non-final `public static` field in a `@Configurable` class, read where it's used and never only in a constructor, so a Panels edit applies on the next loop. That includes the shot tables, direction flags and auto poses. Direction flags flip the sign when power is written instead of calling `setDirection`, which would also flip the shooter's encoder reading. If a shot table edit puts its distances out of order, the `SHOT_TABLE_ORDER` warning shows instead of silently wrong RPMs. Final values are copied back into the code, since Panels edits are lost when the app restarts.

### Panels off at events

R704.D in the Competition Manual names FTControl Panels as a prohibited tool, with no "during a match" limit. Panels starts with the robot app, and its own off switch on the Driver Station only lasts until the app restarts. `util/PanelsSettings` is our build switch: with `EVENT_BUILD` (a build setting, not a Panels tunable) set to true before installing for an event, Panels stays off at every start. So does its Limelight plugin, which otherwise opens four network ports at every start, even while Panels is off. No match OpMode needs Panels for a value or for driver info: warnings and loop time go to the Driver Station. The event build hasn't been tried on the robot yet; it is on the step 10 checklist.

### Tuning checklist built from the code

Anything that still needs measuring has a `// TODO(step): what to do` comment right above it, where the step is the `TUNING_GUIDE.md` section. The steps are numbered in order of importance and grouped into four phases: the bare minimum for TeleOp, a first auto and getting ready for competition, making both better, then AgateFlow and auto pickups. The `todoList` Gradle task runs before every build and rewrites `TODO_LIST.md` in that order, with a count per phase, a link to each line and the field it sits on. A TODO written any other way, or with a step that doesn't exist, gets a build warning, so nothing drops off the list by accident.

## 2. Shooting

### Shoot-on-the-move in layers

`robot/shot/ShotSolver` turns the robot's pose and velocity into a turret angle, flywheel RPM and feed power. It has four layers, each with its own switch. `LEAD`, `PREDICT` and `MOTION_GATE` are on in the code since Dec 13 2026. None of it has run on the robot yet, and most numbers behind it are guesses until step 11 of `TUNING_GUIDE.md` is done.

1. Static: aim at the cell, RPM and feed power from distance tables. Always on. A robot that stands still gets exactly this (see "A standing robot is noise", below).
2. `LEAD`, the virtual goal: a ball leaves with the robot's velocity, so aim at `target - velocity × flight time`. Moving the aim point changes the distance and so the flight time, so this repeats 3 times.
3. `PREDICT`: solve from where the robot will be, with two clocks (from GNCE Ditto's final [`ShotPlanner.plan`](https://github.com/GNCE/DECODEv2-Ditto/blob/c78b5268930d55c6d5a59c23922d9a8baf9f96e6/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/core/util/ShotPlanner.java)). Each clock is solved whole, with its own pose, velocity and virtual goal. In TeleOp the prediction comes from the driver's sticks, in auto from the measured acceleration.
4. `MOTION_GATE`: add up how many inches the shot may miss because the robot moves, and hold fire while that is more than the cell's opening allows.

On the field, a bad layer can be switched off in Panels, and in an event build, where Panels is off, in the code: `LEAD` and `PREDICT` false is the old stand-still aim, and the gate then holds a moving shot (`MOTION_GATE` false lets it fly as before).

The HIVE tips during the match. With no up cell picked, the robot aims at the cell on its own half of the field. Within 6 in. of the center line it keeps the half it has, so the turret doesn't flip back and forth while driving along the middle. With an up cell picked, the half also decides shoot or pass (see below). Passing gets no lead, no prediction and no motion gate, and it is refused outside the `PASS_RPM` table's distances, since a ball sent out of the field is a MAJOR FOUL (G405). The pass tables are still placeholders.

### Predicting the robot's motion

`robot/shot/MotionPredictor` does `PREDICT`'s predicting in auto, and in TeleOp when `DrivePredictor.ENABLED` is off, Ditto's way (`plan`, `predictWithStop` and `compensateVel` in the same ShotPlanner). It runs each axis (x, y and heading) forward from the speed and acceleration:

- Pedro's velocity can run late, so it is moved forward by the acceleration first (`VELOCITY_LATENCY_SEC`; on our robot the lag drills measured 0 s against the pose, Dec 10 2026, so it is set to 0).
- The acceleration is the change since the last loop only, capped at 560 in/s² (`MAX_ACCEL`) and smoothed (`ACCEL_FILTER`, 0.8; both from replaying the lag drills). An average over many loops still shows a brake that has already ended, and the shot over-leads.
- A braking axis stops at 0 and stays there. The prediction never runs on into reverse.

Two things are ours, not Ditto's: an axis the lag correction finds already stopped stays put, and an axis's acceleration starts over from 0 when its speed reaches or crosses 0. Without them, a robot that just stopped would look like it's backing up for a few loops while the smoothed braking acceleration fades. In a desktop test of a robot braking to a stop, the reading still said 8 in/s after the robot had stopped: without `PREDICT` that is a 4 in. lead it doesn't need, with `PREDICT` it is none. The acceleration estimate runs even with `PREDICT` off, so it is ready the moment `PREDICT` is turned on. All of these timings get tuned in step 11.

### The virtual goal, with each moment solved whole

A ball leaves the shooter with the robot's own velocity added to its own, so while it flies it drifts velocity × flight time. The solver aims at the point that far back from the cell, the virtual goal: the turret points at it, and the distance to it picks the RPM, the feed power and the flight time. The cell is first shifted across its opening toward the HIVE wall that faces the robot (`AIM_SHIFT_IN`). Moving the goal changes the distance, which changes the flight time (`SHOT_FLIGHT_TIME`, by distance), so the solve repeats `LEAD_ITERATIONS` (3) times. `FLIGHT_TIME_SCALE` multiplies every flight time at once, so one number corrects every flight time at once before the table rows are tuned.

The ball leaves at one moment and the turret's command lands at another, so with `PREDICT` on, two moments are each solved whole, with their own predicted pose, velocity and virtual goal. The aim keeps updating every loop while a ball is fed, so the last aim before a ball leaves is about one loop old (`RELEASE_LATENCY_SEC`, 0.03 s): the distance, RPM and feed power are solved for then. The turret needs `TURRET_LATENCY_SEC` (0.08 s) to reach a new angle, so its angle is solved for then and is in place when the ball leaves. `ShotSolverTest` checks the split.

### Predicting from the driver's sticks

The measured acceleration (`MotionPredictor`, used in auto) sees a brake a few loops after it starts, and those few loops are about as long as the time `PREDICT` looks ahead. In TeleOp the sticks know the brake the loop the driver lets go. `robot/shot/DrivePredictor` takes the powers sent to the wheels each loop (`Drive.manualPowers()`, so the heading hold's turn counts too) and models the robot like `TurnPredictor` does: full power drives at `MAX_FORWARD_SPEED` (85 in/s) forward or `MAX_STRAFE_SPEED` (70) sideways, and the speed gets to a new value the way a first-order system does, closing 63% of the gap every `TIME_CONSTANT_SEC` (0.25 s). Turning uses `TurnPredictor`'s two numbers (`MAX_TURN_RATE_DEG_PER_SEC`, `TURN_TIME_CONSTANT_SEC`), and Pedro's scaling of all four wheel powers is copied.

Only the change comes from the model. A prediction starts from the measured velocity and adds the part of the model's change that is still to come: (asked - model) × the share of a first-order change that happens in that time. At a steady stick the model has caught up with what is asked, so nothing is added, and a wrong top speed can't bend a steady shot. The change never carries the velocity past what the sticks ask, so letting go predicts slowing to a stop, not backing up. Being shoved isn't in the model; the next loop's measured velocity catches it. The "Move shot velocity" telemetry line (the velocity the lead used next to the measured one, to tune the latencies) follows what GNCE Ditto showed. The top speeds and the time constant are tuned in step 11, and `sotm_tune.py` fits them from a TeleOp log, which now carries the stick powers. The time constant is a guess from the Dec 10 2026 drill logs, not measured. `DrivePredictorTest` and `ShotSolverTest`'s brake test check the math.

### A standing robot is noise

Our own Dec 10 2026 logs of a standing robot: the velocity read 0.7 to 0.9 in/s, 1.5 at most, and the turn rate read 10 to 16 deg/s, up to 40 deg/s for one loop. Fed straight into `PREDICT`, which looks 0.08 s ahead, a turn rate like that twitches the turret a degree or two on a robot that isn't moving. So the velocity is steadied first: the turn rate is smoothed (`TURN_RATE_FILTER`), a speed under `STILL_SPEED` (2.5 in/s) counts as 0 and a turn rate under `STILL_TURN_DEG_PER_SEC` (15) counts as 0. A robot that stands still and isn't being driven gets exactly the plain shot, with no lead, no prediction and a miss of 0, so the gate never holds a standing shot. In auto, where there are no sticks, a part that counts as 0 is not predicted at all: the measured acceleration still holds the tail of a brake, and a robot that has just stopped would be led backward. After more than 0.25 s without a shot solve (a pass, auto's preset, a bad pose) the smoothed turn rate and any hold start again. `ShotSolverTest` feeds it 40 loops of readings like those logs and requires the plain shot every time.

### The motion gate: an error budget in inches

Instead of "no firing over X in/s", the gate asks how far this shot could miss, in inches across the cell's opening, and compares it with what the opening allows (`MAX_MOTION_MISS_IN`, 4: the opening is 10 in. to each side and the ball's centre has 8.6 of them, and the turret's own tolerance already uses about 2.6 in. at 50 in.). The miss is two parts added:

- The lead may be wrong: the speed across the shot line × the flight time × `FLIGHT_TIME_ERROR` (0.15, since the flight times come from a model, not from video). With `LEAD` off none of the lead is made up, so all of it counts.
- The timing may be wrong: how far the turret's angle moves in `TIMING_ERROR_SEC` (0.03 s) × the distance. Driving past, turning, braking and speeding up all show up here.

A separate check holds fire while the RPM the shot needs changes by more than `WHEEL_BEHIND_RPM` (150 RPM, not measured: the flight model behind `SHOT_RPM` says a row scores 225 to 350 RPM either side of its number) in `WHEEL_LAG_SEC` (0.15 s), which only happens driving toward or away from the HIVE where `SHOT_RPM` is steep. Once it holds, the miss has to fall under 80% of the limit before it fires again, so the rail doesn't chatter. With the starting numbers a pass across the front at 50 in. fires up to roughly 40 in/s (worked out from the formulas, not measured). That is deliberately cautious. Each error term is a tuning number, so the gate loosens as the flight times and latencies get tuned: `FLIGHT_TIME_ERROR` toward 0.05, `TIMING_ERROR_SEC` toward 0.015. The drivers see the same budget on the Driver Station's "Move shot" line: ON, or HOLDING FIRE with the reason and the miss in inches.

### A flight test whose world disagrees with the code

`MoveShotFlightTest` closes the loop on the desktop. A made-up robot drives in front of the FAR cell while `ShotSolver` aims, and every ball the code would let go (aim valid and steady, turret estimate on target, the wheel's speed not asked, as in the middle of a burst) is flown to where it lands, by the same tables the code aims with, with the turret where it really points and the wheel at its real speed. It scores inside the opening less the ball, and 4 in. short or long (a guess). The world is not the one the code believes in, on purpose: it drives at 76 and 61 in/s where `DrivePredictor` says 85 and 70, speeds up slower (0.32 s) than it brakes (0.18 s), turns at 560 deg/s where `TurnPredictor` says 633, answers the turret command after 0.06 s where the code assumes 0.08, runs the wheel behind its target, and reads velocity with noise like the Dec 10 2026 logs. The ten tests require that a standing robot scores every ball, that drives across the front (both ways, and with auto's predictor instead of the sticks), toward and away, diagonal, a launch from rest, a brake to a stop and a slow turn on a drive all score every ball the code lets go, that the same drive with the lead, prediction and gate off misses, that a fast spin on the spot holds fire, and that in auto a hard stop with the robot still turning isn't led backward.

This is a simulation with guessed numbers. It shows the math, the signs, the frames and the timing hold together, and that the gate holds back what the aim can't make. It doesn't show that the real robot scores, and the robot has not run any of this yet (Dec 13 2026).

### Turret that turns with the stick

`MotionPredictor` sees a turn only once the Pinpoint does. `robot/shot/TurnPredictor` sees it earlier, from the turn power sent to the wheels: full power spins the robot at `MAX_TURN_RATE_DEG_PER_SEC`, reached the way a first-order system is (`TURN_TIME_CONSTANT_SEC`), with Pedro's wheel scaling when driving and turning together. `TurnPredictor.aim()` then leads the turret by the turn coming in the next `LEAD_SEC` (the servos' own delay included), so the turret starts turning back in the same loop the stick moves. The aim itself still comes from the real pose every loop, so a wrong model number only makes it lag or lead a little while turning. Main TeleOp (in `Robot.update()`) and Continuous Test both aim this way; auto doesn't, since a path follower's turns aren't known from a stick. With `PREDICT` on, the default since Dec 13 2026, Main TeleOp's heading lead comes from `DrivePredictor` instead, which uses these same two numbers, so the turn isn't led twice. A pass is never predicted, so a TeleOp pass keeps `TurnPredictor`'s lead.

### Continuous fire, with a shot counter that only watches

`robot/FireControl` runs a burst in two steps. "Feeding" means the transfer pushes and `transfer2`, the gate at slot 1, runs forward into the shooter; otherwise `transfer2` runs backward and holds the balls back.


1. Wait. A burst needs a ball at slot 1 in TeleOp (auto: any ball a beam sees). The turret must be on target and the flywheel at speed (`READY_HOLD_MS` can make it wait for a steady reading; it is 0 now). Then it feeds at once.
2. Fire. The rail feeds for as long as the button is held, at a feed power looked up by distance (`ShotTables.SHOT_FEED_POWER`).

Letting go stops the rail and ends the burst at once, and `transfer2` goes back to holding. A switch between shoot and pass, or a counted shot with `stopAfterOneShot`, ends it the same way. Shots are only counted during Fire.

Why it works this way:

- The fire rate comes from the transfer power, not from stopping between balls. The first version fed one ball, waited for the wheel to dip, paused 60 ms and waited for the wheel to be ready again, so every ball paid for the wheel's recovery. Now the rail doesn't stop between balls, and how far apart they go is set by one number per distance that we tune with real shots (step 7).
- The wheel slowing as balls go through is expected. Each ball takes some speed, and the strong P term (full power about 60 RPM under target) pulls it back up. The ready check only starts a burst; it isn't asked again.
- The rail pauses for only three reasons, and the burst stays live while it does (the transfer stops and `transfer2` goes back to holding): the turret is off target (or past its limits), the wheel has sagged more than `BURST_RPM_FLOOR` under its target (0 now, so that check is off), or the target RPM has moved more than `BURST_TARGET_MOVE_RPM` from the last one the wheel was ready at (the robot drove closer mid-burst; added Dec 12 2026 from a simulation, not yet tried on the robot). It goes on by itself as soon as they are back.
- Switching between shoot and pass mid-burst ends the burst the same way, since the wheel needs a different speed. In TeleOp that happens when the robot drives across the half line. The new burst starts like any other.

The flywheel still tells us when a ball went through. A ball hitting the wheel takes it down fast, in tens of ms, so a shot counts when the RPM falls 150 below the highest reading of the last 100 ms (`SHOT_DIP_RPM`, `DIP_WINDOW_MS`). A wheel coasting down to a lower target takes far longer than 100 ms to lose that much, and a wheel still speeding up has its highest reading right now, so neither counts. The rule is the same for both hoods and wherever the wheel is against its target. The old rule measured the dip from the target latched when the feed started, so a wheel that started above its target had to drop more than 150 RPM to count; the 2026-10-10 review found that. After a shot, the next one only counts once the wheel has come back up half a dip, so one deep dip counts once. Two balls that hit before the wheel comes back up count as one, so `shootAll()` ends when storage reads empty, not on the shot count.

The counter only watches. It feeds telemetry and `Robot.shotsFired()`, and in TeleOp it never moves the rail, so a wrong `SHOT_DIP_RPM` can't stop the drivers from shooting. If the rail runs 400 ms with no shot counted (`NO_SHOT_WARN_MS`), the Fire line on the screen adds a note (a jam, or a dip setting that's too big), and that is all it does. The count matters in one place: auto's one-ball `shoot()` sets `stopAfterOneShot`, and the burst ends by itself the moment the first shot is counted. `shootAll()` keeps the button held 300 ms after storage reads empty (`LAST_BALL_MS`), because the last ball has left the beams but not yet reached the wheel, and letting go would stop the rail with that ball still in it. `FireControlTest` checks all of this on its own clock (section 7).

### Shoot or pass, picked by the robot's half

The HIVE tips during the match, so one of our two cells is up, and its opening faces out along y: a ball only goes in from that cell's half of the field. `Robot.upCell` says which cell is up. Main TeleOp leaves it unset since Dec 11 2026 (the drivers just score from the up cell's half), so only Remote Tune sets it and passing is not used in a match. Firing needs no second button. Each loop `Robot.update()` works out the robot's half (`Field.cellForSide`) and calls `Robot.decideAimMode(upCell, half, PASS_ENABLED)`:

- On the up cell's half, or with no up cell picked, the robot shoots at the cell on its half.
- On the other half the cell can't score, so the robot passes to a target on its own half (`Field.passTarget`, a point in front of the LOADING ZONE on one half and its mirror on the other).
- With `FireControl.PASS_ENABLED` false it does nothing there.

The mode is worked out every loop, fire held or not, so the flywheel is already at the speed of the shot or the pass when the button goes down. Main TeleOp and auto never pick an up cell, so they shoot at its own half's cell as before. The choice is a static method, so `AimModeTest` checks it without a robot.

Not run on the robot. The pass tables (`PASS_RPM`, `PASS_FEED_POWER`) and the pass targets are placeholders, and a pass that leaves the field is a MAJOR FOUL (G405), so checking them is part of step 7.

### Zone fire and a shooting zone found with the separating axis theorem

Driver 1's Triangle turns on zone fire (off at the start of every run). While it is on, the robot fires as if RB were held whenever any part of it is in a shooting zone and `Robot.canFire()` is true. Leaving the zone stops the rail at once unless RB is held, and RB still fires from anywhere. Parked in the zone, the rail keeps feeding, so balls picked up there go straight through. Zone fire needs a trusted pose: from a guessed pose the burst would only wait, and a waiting burst stops the intake.

The zone (`field/ShootingZone`) is a trapezoid in front of the up cell's opening, with the short side near the cell and the long side toward the wall, because the places that can see the opening widen with distance. Its 4 corners are written for red with the FAR cell up and mirrored for the other cell and for blue. They are a placeholder until shots are tried along its edge (step 12).

"Any part of the robot" means the robot's outline (the rectangle AgateFlow uses, flower intake up) overlaps the trapezoid, touching included. The test is the separating axis theorem (`util/SeparatingAxis`). Two convex shapes are apart exactly when a straight line fits between them, and if one does, one parallel to an edge of one of the shapes does too. So for every edge of both shapes the code projects both shapes onto the direction straight across the edge. If the two intervals miss each other for any edge, the shapes are apart. If they meet for every edge, the shapes overlap. It works with the corners in either order and only for convex shapes. `SeparatingAxisTest` includes a diamond off the trapezoid's corner, where the bounding boxes overlap but a slanted edge separates the shapes.

The Driver Station shows the Goal and Zone fire lines in competition mode too. Panels draws the zone and the robot's outline for practice only, since Panels is off at events.

### Flywheel at speed before the trigger

`robot/subsystems/Shooter` uses GNCE Ditto's control: feedforward (`KV`, power per RPM of target) plus a strong P term, scaled for battery voltage (capped at 1.5×, so a bad 0 V reading can't run away). Unlike Ditto, the power never goes negative: driving the wheel backward to slow it draws about 15 A at 3750 RPM (battery plus the motor's own back-voltage, across 1.3 Ω), more than a stalled motor, so over target the wheel coasts. The P term already gives full power about 60 RPM under target, so the wheel recovers between balls as fast as the motor can without a separate boost mode. The wheel spins up whenever a ball is stored and stays up through the whole burst, so it is ready when the trigger is pulled and isn't cut while the last ball goes through.

### Auto aims for the next stop, not the whole way

In TeleOp the turret and the wheel follow the HIVE every loop, because the driver can fire from anywhere. An auto file already says where every shot is taken, so `zenith/ShotStops` reads those stops at init. On the drive to a stop, `Robot.aimFrom` holds the turret at that stop's angle and the wheel at its RPM: the servos move once, the wheel doesn't speed up and slow down with the distance, and both are settled when the robot arrives. The shooting command then switches to the live aim, so a robot that stops an inch short still aims from where it is. After the last shot the wheel is turned off (`Robot.wheelOff`), so a sweep or a park doesn't spin a heavy flywheel for nothing.

### Flywheel anticipation

When the robot drives toward or away from the HIVE, the distance changes, so the flywheel's target RPM keeps moving, and a wheel that only reacts to its error is always a little behind. `Shooter.KA` adds a push proportional to how fast the target is changing, so the wheel keeps up. It is Ditto's `FLYWHEEL_ACCEL_KFF` (in their [`Shooter`](https://github.com/GNCE/DECODEv2-Ditto/blob/c78b5268930d55c6d5a59c23922d9a8baf9f96e6/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/subsystems/Shooter.java)). The target's rate of change is smoothed (`TARGET_RATE_FILTER`, 0.7) and capped at 8000 RPM per second (`MAX_TARGET_RATE`). A change of 200 RPM or more in one loop (spinning up from 0, switching from shot to pass) and a driver's trim change count as no change, since neither is the robot driving. The push is zero while the target holds still, so it never biases a shot. It is off (`KA` is 0) until it is tuned in step 11.

### Shot RPM from one distance table

The shooter is a topspin undershooter with a fixed hood, so the RPM is what sets the range. It comes from one table, distance to RPM (`ShotTables.SHOT_RPM`). Three rows are real shots from Shooter Test; the rows between and beyond them come from a flight model (gravity, drag and spin, with the hood from the robot CAD and the cell's opening from the field CAD) fitted to those shots. The distance is to the point the solver aims at, so shooting on the move (`LEAD`) gets the RPM for where the ball really has to go. From the side, the aim point also shifts across the opening toward the HIVE wall that faces the robot (`ShotTables.AIM_SHIFT_IN` times the sine of the angle), never past that wall (`Field.CELL_OPENING_HALF_WIDTH`), so the turret always aims at a point on the HIVE.

### A two-servo turret that knows when it has arrived, without a sensor

`robot/subsystems/Turret` is two Axon servos in servo (positional) mode, `turret` and `turret2`, turning the turret together the same direction. Both always get the same position (`TURRET2_OFFSET` lines them up if they would fight, and `TURRET2_REVERSED` mirrors it for a servo mounted the other way), so there is no controller to tune: the angle maps straight onto a servo position (`CENTER_POSITION`, `DEG_PER_POSITION`).

The turret doesn't spin forever, so it only turns between `minDeg()` and `maxDeg()`. Those aren't typed in: they are the angles where both servos stay inside their safe range (`MIN_SERVO_POSITION` to `MAX_SERVO_POSITION`, 0 to 0.98), worked out from the calibration every time, so a Panels edit moves them at once. That gives about 455° of travel. The aim is wrapped to -180..180; every angle inside the limits that points the same way (plus or minus whole turns) is a candidate, and it takes the one nearest to where it is. A target no angle inside the limits reaches sends the turret to the nearest limit, and the `TURRET_LIMIT` warning tells the driver to turn the robot (screen only, no buzz, like out of range).

There is no sensor on the turret, so "on target" can't mean the command was sent: the servos take time to get there. The turret keeps an estimate of its angle that moves toward the last command at the servos' measured speed (`TURRET_DEG_PER_SEC`), and fires only once the estimate arrives. At Start, where the turret sits is unknown, so the first aim waits long enough for a move across the whole travel. Desktop tests (`TurretLimitsTest`) cover the limits, the one-turn-over choice, the servo positions both ways and the estimate.

## 3. Storage and intake

### 4 slots from 3 sensors

`robot/subsystems/Storage` has break beams at slots 1, 3 and 4, each debounced by time (30 ms). Every ball crosses the slot 4 beam on its way in, so "full" means that beam stays blocked for 150 ms. Balls stack from slot 1 while collecting, so slot 1 alone means 1 or 2 balls, slots 1 and 3 mean 3, and all three mean 4; slot 2 needs no sensor because firing only needs a ball at slot 1. The drivers see 0, 1-2, 2-3 or 4, and each method says only what the beams know (a ball resting at slot 2 with slot 1 clear is not seen).

### A rail that holds without stalling

The `transfer` motor runs at its collect power until the slot 1 beam sees a ball, then sits at 0 (`SEAT_MS` 0: no extra run to seat it). `transfer2` runs backward at -0.3 whenever the robot isn't feeding, so the ball at slot 1 can't creep into the wheel, and forward at full power only while a shot feeds. It took over the door's job. The intake end stops at 4 balls, the possession limit (G407). Full storage doesn't raise the flower intake: in TeleOp only driver 1's LB moves it. Unjam reverses everything and wins over feeding and collecting, any time.

## 4. Safety

### Nothing fires without an alliance and a trusted pose

`Robot.canFire()` needs both. The alliance starts blue (`RobotState.DEFAULT_ALLIANCE`), and the init screen says `BLUE (default)` until someone switches it, so a red match isn't run as blue by accident. A pose is trusted only when it comes fresh from auto or from a corner relocalize (a heading-only one leaves the flag as it was). TeleOp without one still drives, but won't shoot until driver 2 relocalizes in a corner.

### Nothing moves during INIT

The rules say the robot must sit still once INIT is done (G304.H), and nothing may move under power between auto and TeleOp (G403). Our INIT code sends no motor power and no servo position (one exception: an auto sends the flower intake up in INIT, so it is up before the robot drives): the subsystems only look up their hardware, and the write caches send nothing until the first loop after Start. That is when `transfer2` starts backward, the flower intake goes up, the turret servos go to their target, the rail starts collecting, and the shooter spins up (it then spins all OpMode, since the heavy wheel is slow to spin up). At the end, `Robot.stop()` sets the shooter's power to 0 with the drive, intake and transfer, so nothing is powered during the switch. So Main TeleOp can be INITed during the switch from auto. Whether anything twitches still has to be checked on the robot (step 10). Button presses made during INIT are thrown away at Start (`resetEdgeDetection()`), in Main TeleOp and every test OpMode. Without that, a D-pad press in INIT would relocalize on the first loop and mark a guessed pose as trusted.

### Safe pose hand-off

`robot/RobotState` carries the alliance, target cell and pose from auto into TeleOp. Only trusted poses are saved, a pose the robot can't be at (like the (0, 0, 0) a reset Pinpoint reads) is refused, and a saved pose expires after 60 s. The age is measured with `System.nanoTime()`, because the Control Hub's wall clock can jump when it syncs. So auto's pose reaches TeleOp, but a guess or last match's pose never does. The test OpModes use the same class differently (`opmodes/test/TestPose`): they save every pose and read it back with `lastPose()` at any age, so one pose follows the robot from test to test. Switching alliance in init drops the saved pose, since it is in the other alliance's frame.

### NaN poses

An odometry glitch can return NaN. A NaN or infinite pose or velocity (`Robot.isBad`) stops aiming (NaN would send the flywheel to its top RPM and the turret to a NaN angle), raises the `POSE_NAN` warning, and is never saved. A burst that is already firing pauses its rail but keeps its last good RPM and turret angle, so a ball already past `transfer2` doesn't go into a slowing wheel.

### Watchdogs that latch off

The shooter's watchdog cuts its power and keeps it off until the OpMode restarts, with a warning on screen and on the gamepad.

The shooter's watchdog catches an unplugged or reversed encoder, either of which would make the controller hold full power forever. If power stays above 0.5 for 500 ms while the signed RPM stays under 100, it turns off. The RPM is signed on purpose: a wrong sign reads large and negative, which an absolute value would miss.

### Path speed limits put back

Pedro writes a path's speed limit into the follower's settings and only restores the old value when the follower lets go of the path. Every OpMode calls `robot.stop()` after its loop, so an auto that ends mid-path can't leave TeleOp driving slowly.

### Auto drives that end safely

Two things in the libraries could leave an auto stuck or moving. Ivy's ready-made follow command has no end step, so when it is cancelled the robot keeps driving the old path. And Pedro never gives up on a path by itself, so a blocked robot could wait there all auto. `RobotCommands.follow` and `driveTo` hold the robot where it is when they are cancelled or time out. `AutoTemplate` gives its drive a time limit (`DRIVE_TIMEOUT_MS`, 4000 ms until the real drive is timed), the shooting commands give up after `SHOOT_ONE_TIMEOUT_MS` (1500 ms) or `SHOOT_ALL_TIMEOUT_MS` (3000 ms), and every AgateFlow drive has its own deadline (section 6). The plain `driveTo(pose)` has no limit, and its comment says to use the timed one wherever the robot could get stuck.

## 5. Driving and driver feedback

### Field-centric driving that holds its ground

`robot/subsystems/Drive`: stick up drives away from the driver on either alliance. The stick is shaped as one vector (deadband, then a cubic curve), so a diagonal stays at the angle the stick points. When the sticks are let go and the robot slows under `HOLD_BELOW_SPEED`, Pedro holds the pose, so a defender can't push it off a shot. We also built a predictive hold that locks at once onto where the robot would stop, from Foresight's braking prediction. On the robot it lurched back, because our brake measurements mispredict the stop, so it is off until the braking is tuned better. While the robot drives with the turn stick centered, it holds its heading: once it has nearly stopped turning it remembers the heading and steers back to it, the short way round, so strafing doesn't twist a mecanum robot and a bump doesn't turn it. Touching the turn stick gives control back at once.

### A path follower tuned for the battery it has

`pedro/ForesightTune`: a robot drives and brakes harder on a full battery than on a tired one, so a follower tuned at one voltage overshoots or stops short at another. We ran Pedro's ForesightTuner three times, at 11.8 V, 12.8 V and 13.6 V, and keep all three results. When an OpMode starts, `Constants.create()` reads the battery and blends the two tunes on either side of that voltage. The runs measured nearly the same top speed per volt (6.82, 6.88 and 6.69 in/s per volt), which shows the blend follows a real effect. We chose this over scaling the motor powers, which can only turn a full battery down to the voltage the robot was tuned at, giving up its top speed.

### One-button relocalize

The robot can be pushed into any of the 4 corners, with the intake flat on an alliance wall (ours, facing the driver, or the other one, facing away) and one side flat on a side wall. Each corner has its own button on driver 2: the left hand for the left corners (D-pad down and up), the right hand for the right ones (Cross and Triangle), and the direction pressed is the way the intake faces. The pose snaps to that spot, becomes trusted, and the aim trims reset, since they mostly covered pose drift. Two more buttons (D-pad left and Circle) fix only the heading, with the intake flat on the left or right side wall. They keep x, y and whether the pose is trusted, since a heading alone doesn't make a guessed position right, and reset only the turret trim. Every relocalize that happens buzzes both gamepads once, so driver 2 knows the press counted and driver 1 knows the robot can leave the corner. Every pose in the code is written once for red and spun 180° about the field center for blue (`field/Alliance.fromRed`). The BIOBUZZ field is a spin, not a mirror.

### Trims on driver 2's sticks

Driver 2's left stick trims the turret, and the right stick trims the RPM. A held stick moves the trim at a rate: 4°/s and 75 RPM/s at full stick (`MainTeleOp`), times the loop time, with a 0.15 deadband. A loop counts as at most 0.1 s, so the trim moves the same at any loop speed and one stalled loop can't jump it. The rates are guesses until driver 2 practices (step 12).

### One source for driver warnings

`robot/Warning` lists everything the drivers must know: no alliance, pose unknown, NaN pose, out of range, turret past its limits, shooter off, and shot table out of order. `Robot.warnings()` says which are active. Telemetry prints them even in competition mode, and `driver/Feedback` buzzes them on driver 1's gamepad. A new warning is one line in one place.

There are three rumbles, so each always means the same thing. On driver 1's gamepad, three strong pulses mean a warning appeared (the same warning won't buzz again for 3 s, and "out of range" never buzzes since it's normal while driving). A soft constant rumble means storage is full. On both gamepads, one short, strong pulse (`RELOCALIZE_MS`, 200 ms) means a relocalize happened; driver 1 feels it after a warning buzz that is already playing, and the soft rumble comes back after it. Driver 1's gamepad light shows the ball count: red for no ball at slot 1 (can't shoot), yellow for a ball at slot 1 (1 to 3 stored), green for 4. In init both gamepads light up in the alliance color, or white when none is picked.

## 6. AgateFlow, our path planner

AgateFlow (`agateflow/`) plans Pedro paths on the fly, from wherever the robot is, around everything on the field, and picks the fastest way that keeps the robot clear. A route reads like `new Route().to(SHOOT_SPOT).heading(Heading.finishBy(0.5))`. `AgateFlow.plan` returns a `Plan` of legs, one Pedro `Path` per stop. Each class's top comment has the full details.

### Making a plan

1. Shortest ways around. Each zone is grown by the robot's radius plus a 2 in. safety margin. The shortest way around convex shapes runs along lines that touch their corners, so `VisibilityGraph` joins the grown corners with tangent lines and searches with A*. Each turn adds a cost of `weight × (1 - cos(turn angle))`. The search runs with weights 0, 12 and 36, with and without 4 in. of extra room at corners, which gives a few candidates: tight and twisty, or a little longer with fewer, gentler turns.
2. Round the corners. Each corner becomes a `CornerCurve`, a degree-5 Bezier curve that meets both lines with zero curvature (G2), so the robot is never jerked sideways where a line meets a curve. Its control points were found by search to give the lowest peak curvature, within about 3% of a circular arc, which can't be G2. Each corner is as wide as the room around it allows.
3. Drive it in simulation. `MotionModel` drives each candidate the way Pedro's Foresight follower does, in 10 ms steps, on `DriveModel` physics: motor speed proportional to voltage, a time constant to get there, battery sag under load, different forward and strafe top speeds, and grip limited to about 0.8 g. Foresight steers toward a point one brake distance ahead, so at speed it cuts inside curves. The model predicts that too, and the predicted path is what gets checked against the zones.
4. Slow down only where needed. Where the predicted path comes too close, a Pedro speed-limit Modifier goes on that part of the path, starting early enough to slow down in time, and the candidate is driven again.
5. Pick the fastest safe one. If none keeps the full margin, it takes the quickest one that misses by under a quarter of it and still keeps the robot itself clear, and says so in `Plan.notes`.

Planning stops trying new candidates after 100 ms, and at least one is always tried. With no time limit, the same route plans to the same result every time. Paths never contain hairpins, which Foresight can stick on: a through-waypoint that would need one becomes a stop, with a note.

### The robot's real shape, and the walls

The robot is checked as its outline, a rectangle around the turret center (7.99 in. to the front, 5.72 in. to the back, 5.87 in. to each side), on both the planned and the predicted path. So it may pass something side-on closer than it could facing it. The four field walls are treated differently from everything else. Any side of the robot may touch a wall, but it is never planned to move into one faster than 10 in/s, so it slides along a wall or eases onto it. Every other zone keeps the full margin from the whole outline.

Where the robot doesn't fit, AgateFlow fixes it or refuses, and writes a note. It moves a waypoint (keeping its heading) until the outline is 0.5 in. clear, leaves out a pickup target it can't reach, and refuses a turn in place that would swing a corner into something. Starting against a wall, it keeps its start heading for up to 24 in. before turning, and it may finish a turn up to 24 in. before a waypoint next to one. It never changes a heading the route asks for.

When no way reaches a stop at all, AgateFlow tries another way in before it gives up. A stop beside a wall, reached from across the field, means driving at the wall, and the predicted overshoot runs into it. So AgateFlow stops first at a staging spot 18 in. away and comes in from there. It tries spots along the wall first, so an overshoot runs along the wall, not into it. If none works, it moves the stop out 0.5 in. at a time, up to 3 in., and tries again, so the stop moves as little as possible. Our park in the LOADING ZONE found no plan from the far side of the field. Now it stops once near the far-wall corner and comes down along the wall to the exact park spot.

### The field from the rule book

`field/FieldZones` builds the keep-out zones from the Competition Manual (TU07, Section 9), checked against FIRST's field CAD, which we measured ourselves. Section 9.1 says the CAD is the official field and the drawings are nominal, within 1 in., so when sources disagree we go by FIRST's Field Acceptance Checklist first (what events measure), then the CAD, then the manual. The HIVES never come lower than 30.6 in. and our robot is 12.74 in. tall, so it fits under them. The only things it can hit are the 4 FLOWERS and the HIVE A-frames' foot bars and legs, filled in from the tiles up to the robot's top. Coordinates match Pedro Visualizer's frame and its 141.5 in. field, so points copy over 1:1.

### Picking up POLLEN in the best order

`Route.pickUp(targets)` drives over floor targets intake first, in the fastest order (`agateflow/Pickup`). Targets close enough for one pass of the intake become one group. Every hop between groups gets a quick time estimate: shortest way around the zones, full speed between groups, 30 in/s through each one, slower where it turns. With up to 7 groups it tries every order. With more (up to 12) it uses Held-Karp dynamic programming, which can miss the best order by a few percent because the time lost turning depends on the group before. The best few orders within 15% are then planned in full, and the fastest real plan wins. `.most(n)` takes at most n, for when storage only has room for that many.

After planning, every target is run past the predicted path. It counts as picked up only if it goes 2 in. into the intake mouth at no more than 33 in/s. `Plan.pickedUp()` and `Plan.skipped()` say which.

### The flower intake changes the robot's shape

Stretches marked `flowerIntakeDown()` are planned with the robot's front at the flower intake's reach, which lets it reach into a FLOWER's Retrieval Opening on purpose. Every other stretch is planned with the intake up, except the first 12 in. after a down stretch: there the robot backs straight out without turning, so the intake can't sweep through the FLOWER while it rises. `RobotCommands.withFlowerIntake(drive)` lowers and raises the real intake to match the plan, stretch by stretch. A replan in those first 12 in., or a park drive that starts at a FLOWER with the intake down, plans the same back-out.

### Driving a plan

`AgateFlowCommands.driveTo(route)` gives an Ivy command, `DriveRoute`.

- Planning runs on one background thread, so the loop never waits. `planFrom(startPose)` in init has the first plan ready when auto starts.
- It replans when the robot is pushed more than 8 in. off its predicted path, or when new zones take room from the path ahead. Near a stop, where the robot is meant to get close to things, only a new zone it would hit counts (one that leaves less than `ROBOT_RADIUS`), so a partner robot parked on our stop makes it replan, and the replan moves the stop out of the way. A replan that comes back after the robot has moved on to the next leg is dropped.
- While the zones differ from the plan's, it checks the predicted path 30 in. ahead every loop. A new zone there makes it brake straight against its motion at 0.5 power until nearly still, hold, and replan from there. Full reverse power would sag the battery to about 7.4 V by `DriveModel`'s numbers, a brownout risk.
- It gives up at 1.5 × its first estimate + 1 s, so an auto moves on instead of hanging. Replans can push that deadline at most 5 s later (`REPLAN_EXTRA_SECONDS`). A detour around something new gets its own plan's time instead, up to 3 times (`MAX_DETOURS`). The 2026-10-10 review found that this never happened (a flag was cleared before it was read). It is fixed, and `DriveRouteTest` now drives the case both ways: with the detour's time the robot gets there, and without it the same drive times out. A robot still getting closer at the deadline gets up to 3 s more, and a stuck one stops at once. Progress is measured from scratch with each new plan, since a detour may first lead away from the stop.
- Vision feeds zones through `FieldMap.setZones("vision", ...)`, which is safe to call from a camera thread. Each plan works on a snapshot that never changes, null or NaN zones are dropped, and calling it every frame with the same zones rebuilds nothing.

### Learning its own error

After each leg driven start to finish on its own plan that reached its stop, `EtaCalibration` compares the predicted and real times and moves `TIME_SCALE` a fifth of the way toward real/predicted (`LEARN_FILTER`, 0.8, a smoothing knob like every other in the code). It skips legs that say nothing about the estimate: the first leg of a replan (it starts wherever the robot was when the replan was asked for), a leg the robot was pushed or stopped on, a leg it gave up settling on, and a leg of `driveTo(estimate)` it joined partway. Legs predicted under 0.5 s, and ratios outside 0.5 to 2 (bumped or stuck), don't count either. It shows in Panels, so we can watch it settle over a few autos and copy it into the code. It starts at 0.75, since on the robot the drives came in faster than predicted.

### Estimates and parking on time

`AgateFlowCommands.estimate(route)` times a route in the background without driving it, so an auto can check whether there's time for one more cycle. `driveTo(estimate)` then reuses that plan without waiting, as long as it still fits: the robot is within 1 in. and 5° of where it was made, or the estimate is under 0.5 s old and the robot is on its predicted path.

`ParkGuard` re-estimates the park drive every 250 ms from wherever the robot is. When the time left reaches that estimate plus 1 s, it interrupts every running command (the park drive requires every subsystem, at a higher priority) and parks. If no estimate has worked, it parks 5 s before the end, and it never starts later than 3 s before the end, however short the estimate. Every Zenith auto runs one: the auto's park spot is a waypoint named after it in Zenith (`park-solo-auto`), so the drive team moves it in the editor, not in code. If the park drive ends without getting there (no plan, out of time, interrupted) or was never allowed to start, it starts it again while time is left. Its estimates share the one planning thread with the drives, so it waits while a drive's own plan is being made. It also reads whether the flower intake is down, so parking from a FLOWER plans the back-out first. One gap is left: the intake reads as up as soon as parking commands it up, so a retry in the first 0.4 s (`FLOWER_RAISE_MS`) plans without the back-out. The park drive itself is a `QuickPath`: one Bezier from wherever the robot is, made on the spot and checked the way Zenith checks a path, by sweeping the robot's outline along it against the walls and field zones. The end comes in along the wall when the park spot is beside one, so an overshoot runs along the wall instead of into it. The control points are pushed further out and to either side until the curve clears, and the quickest clear one wins. It takes 2 to 10 ms and never refuses, so the robot always parks. AgateFlow's full planner refused our LOADING ZONE park from most of the field. `DriverAssist` does the same kind of drive in TeleOp: one button drives a route around everything on the map, and touching the sticks hands control straight back.

### Knowing the drivetrain

`DriveModel` gets its numbers from `DriveModelTuner` (`pedro/procedures/`, ours). It makes full-power runs forward, strafing and turning, then fits acceleration against volts and speed with a straight line, which gives top speed per volt, the time constant and the battery's resistance. The volts are measured during each run, so battery sag doesn't skew the fit.

Foresight's gains are read straight from the follower instead of copied by hand. Some of its controllers keep their gains private, so each one is probed: reset it, ask for its output at two small errors, check the two ratios agree, and reset it again. It only probes while the follower is idle or driven by hand, never while it follows a path or holds a pose. A gain that isn't simply proportional falls back to the tuned fields.

### Seeing plans

`PlanDrawing.toPanels` draws the zones, the planned path, the predicted path, the robot's outline at each stop and the pickup targets on the Panels field page, at most every 100 ms. Every packet carries the whole drawing over Wi-Fi, so paths are drawn in 2 in. pieces. The `AgateFlow Benchmark` test OpMode times planning on the Control Hub without moving, then shows each plan on Panels.

## 7. How the code is tested

346 JUnit tests in 55 classes run on a laptop with `./gradlew :TeamCode:testDebugUnitTest` (one of them, the Zenith auto sim, only runs when an auto is named). The last Gradle run on record is older (see Status); on 2026-12-12 the other 345 passed outside Gradle, compiled with javac and run with the JUnit console launcher. They test the planner, fire control and the math. `Robot`'s per-loop decisions (apart from the shoot-or-pass choice) and the subsystems' hardware side have no desktop tests yet; they get checked on the robot.

The two groups below hold 246 of them. The other 100 are in classes this section does not describe yet: `RemoteCommandTest` (22), `GuardedLocalizerTest` (10), `TuneLinkTest` (8), `HiveCameraTest` (7), `ShotStopsTest` (7), `MoveShotLogTest` (5), `TeamZenithRobotTest` (5), `TurnPredictorTest` (5), `RailPlantTest` (4), `ResetAutoTest` (4), `ShooterGlitchTest` (4), `ShooterLogTest` (4), `WheelOverrideSimTest` (4), `DeployGuardTest` (3), `WheelOverrideTest` (3), `ZenithAutoHeadlessTest` (3), `RobotStateTest` (2).

### AgateFlow (94 tests)

`TestRobot` is Pedro's real `Follower` and `Foresight` driving a simulated mecanum drivetrain with the physics `DriveModel` assumes, on a virtual clock (10 ms steps, as fast as the computer goes). Foresight is set up the way its tuner would set it up. So the tests drive AgateFlow's plans with the real follower code, not a copy of it.

`TrueRule` is the tests' own collision judge, written separately from the planner's `ClearanceRule`: the robot's outline may not overlap any zone, with no safety margin. A bug in the planner's rule can't hide by also being in the judge.

What the tests require:

- Predicted drive time within 4% of the simulated drive for straight lines and turns, and within 5% for corners.
- 40 random fields (fixed seed, up to 3 random boxes and circles, 1 to 3 waypoints, some moving starts, both alliances). At least 80% must plan. Every plan keeps `TrueRule` on both its planned and its predicted path. 12 of them are driven to the end, within 15% of the predicted time.
- Held-Karp against all 40,320 orders of 8 groups, in 30 random cases: never more than 10% slower than the best, under 2% on average, and exactly the best in at least half.
- Blue plans are red plans spun around, the same route gives the same plan, bad input (NaN pose, no alliance, empty route) comes back as a problem instead of a crash, the flower intake goes up and down with the plan, and every Benchmark route plans for both alliances.

Pictures of the test plans are saved to `TeamCode/build/agateflow-svg/`.

The simulated robot follows `DriveModel`'s physics exactly, so these numbers only measure how well AgateFlow copies Foresight. The real robot will differ more until `DriveModelTuner` has run, and `EtaCalibration` is there to close the rest of the gap.

Three classes test the layer that drives the plans, on the same virtual clock (`DriveRoute.NOW`). They were added after the detour bug in section 6 got through with no test:

- `DriveRouteTest` (8): a zone that shows up ahead makes the robot brake, hold and detour with the detour's own time, and the same drive times out without it. A partner parked on a stop moves the stop. Replans for pushes end at the cap. A robot still getting there gets overtime, and a stuck one doesn't. A replan that comes back after the next leg started is dropped. A route that starts with the flower intake down backs out.
- `ParkGuardTest` (4): it starts parking when the time left reaches the estimate plus the margin, interrupts the auto and gets there; with an estimate that is too small it still starts at the 3 s floor; and it starts again after no plan or after being interrupted.
- `EtaCalibrationTest` (6): the filter, the legs it ignores, and which legs a drive reports: every leg of a clean drive, only the later legs after a replan, none that gave up settling, and only the later legs of a drive joined partway.

### Fire control, shooting, turret and helpers (152 tests)

- `PredictiveHoldTest` (3): a predicted stop within reach is kept, a far one is cut back along the same line, and a NaN prediction holds where the robot is.

- `HeadingHoldTest` (5): no turn on target, it turns back the right way, it goes the short way across ±180°, a turn already under way is damped, and it never passes its power cap.

- `FireControlTest` (16): a burst starts once the shot stays ready for `READY_HOLD_MS` and feeds at once. Feeding goes on while the wheel sags 400 RPM. The rail pauses while the aim is off and below `BURST_RPM_FLOOR`, and goes on after. Release stops the rail and ends the burst at once. A switch to pass ends the burst, and the pass waits for its own shot. `stopAfterOneShot` ends the burst after one dip. A sharp dip counts wherever the wheel starts, a slow coast or a wheel speeding up doesn't, and a deep dip counts once. The rail pauses when the target RPM moves away, until the wheel is ready there, and never with that check off.
- `MotionPredictorTest` (10): constant velocity predicts a straight line, a braking robot stops and never backs up (also right after it stops), the lag correction never flips the sign, and the acceleration estimate is capped and skips samples too close together, bad readings and old samples.
- `ShotSolverTest` (15): the RPM is `SHOT_RPM` at the distance the solver aims at (LEAD's aim point with LEAD on), the aim shifts toward the HIVE wall facing the robot and never leaves the HIVE, with `PREDICT` off every shot is solved from where the robot is now, with the velocity as read, a robot braking to a stop gets no lead the wrong way, the turret aims from the pose at `TURRET_LATENCY_SEC` while the distance uses the release, and the acceleration learned with `PREDICT` off is used the moment it is turned on. Added Dec 13 2026: a standing robot gets the plain shot whatever its readings say (40 loops of readings like the Dec 10 2026 logs), `solveStill` leaves the motion estimates alone, `FLIGHT_TIME_SCALE` stretches the lead, the motion gate holds a fast pass and lets a slow one go, once held it lets go a little under the limit, it holds while the RPM changes faster than the wheel follows, a robot that just braked and still turns isn't led backward without sticks, and the sticks see a brake before the measured velocity does.
- `DrivePredictorTest` (7): the powers turn into the field frame, the wheel scaling matches Pedro's, a steady stick adds nothing whatever the top speed says, letting go predicts slowing but never backing up, a new stick predicts speeding up toward it, turning uses `TurnPredictor`'s numbers, and a NaN doesn't stay in the model.
- `MoveShotFlightTest` (10): the closed-loop flight test in section 2, "A flight test whose world disagrees with the code". Standing, driving across the front both ways (and without the sticks), straight at and away from the cell, diagonal, braking to a stop, pulling away from rest and turning on a drive all score every ball the code lets go; the same drive with the lead, prediction and gate off misses, and with only the gate back on it is held; a fast spin on the spot holds fire; in auto a hard stop with the robot still turning scores.
- `PIDFTest` (17): our PIDF controller (no mechanism uses it since the turret went positional; its `smooth` helper is every filter in the code): each part's sign and size, the integral's zone, cap, anti-windup, pause and reset when the measurement crosses the target, no kick from a target jump, a trim change or the angle wrapping past 180°, the target speed cap, and a NaN target that doesn't stick.
- `TurretLimitsTest` (18): with the Dec 11 2026 calibration, which the test sets itself so a retune on the robot can't break it, all five measured (angle, position) points sit within about 4° of the fitted line, the limits come out of the servo-safe range (about -206.6° and +250.6°), right is -90° only, in the overlap it takes the nearer way, and a narrower range leaves a gap that waits at the nearest limit. With the robot's own numbers, whatever they are tuned to, every aim from -180° to 180° is reachable with both servos inside their safe range and the front is inside the travel. `roomAroundFrontDeg` is the smaller side of the best way round (206.6° with the front mid-travel, 75.5° with it at 0.08) and NaN with the front outside the travel. Two ports with different pulse ranges are reported, the same range is not. `REVERSED` flips the limits, the servo position follows the angle and clips, turret2 gets the same position plus its offset, mirrored first with `TURRET2_REVERSED`, a position turns back into the same angle (`angleFor`), and the angle estimate moves at the servo speed and stops on the target, never past it.
- `CachedHardwareTest` (4): the write caches skip repeats, but never a stop, and never the first write after `raw()` handed out the device.
- `StorageLogicTest` (3): the ball count shows only what the beams at slots 1, 3 and 4 can see (1 and 2 stacked balls both read 1-2), full wins, and storage is empty only when no beam sees a ball.
- `RetryTest` (5): it stops at the first try that works, gives up after the limit, uses the retry command for later tries, and ends each try exactly once, even when it is ended twice from outside.
- `FieldTest` (11): red poses stay as written, blue is red spun 180° about the center, the cells mirror only in x, the 4 corner poses touch the walls for both alliances, the side-wall headings face the driver's left and right, "left" is the same side for corners, side walls and cells, each bumper picks the cell on its side, the robot's half has a band in the middle, and the pass target is on the robot's own half.
- `AimModeTest` (4): with no up cell picked it shoots at the robot's own half, on the up cell's half it shoots, on the other half it passes, and with passing off it does nothing there.
- `ShootingZoneTest` (6): a point well inside is in, a far one is out, an outline over the edge is in while its center is outside, each alliance and cell has a zone on that cell's half around its HIVE, and the zones are mirrored, not spun.
- `SeparatingAxisTest` (6): overlapping squares overlap and separated ones don't, touching counts, one shape inside the other overlaps, a diamond off a trapezoid's corner is apart though the bounding boxes overlap, and a triangle works too. The answer is the same in either order of the shapes and either winding.
- `AnglesTest` (3): wrapping into -180 to 180 works for negative angles too (Java's `%` keeps the sign), and a difference takes the short way around.
- `LookupTableTest` (5), `DriveCurveTest` (5), `DebouncerTest` (4): the tables interpolate in a straight line between rows and hold their end values past either end; the stick curve is zero inside the deadband, starts from zero just past it and gives full speed at full stick; the debouncer ignores a flicker shorter than its hold time and reads the hold time on every call.

## 8. Zenith and SimLoop

Zenith and SimLoop are not ours. Zenith is Horizon 36596's tool for writing an auto as a file and playing it on the robot. SimLoop is their headless simulator, which runs robot code on a laptop. We use both as libraries, at fixed versions (Zenith 0.1.2, SimLoop v0.2.0-alpha.2). What follows is our own work around them. None of it has run on the robot. The desktop run is now 346 tests, one of them skipped unless `-Dzenith.auto` is set (section 7 has the count).

### A bridge that keeps our loop order and one mirror

A Zenith auto must behave like one of ours. `zenith/TeamZenithRobot` plays Zenith's commands on our `Robot`, so the named commands (`shoot`, `shootAll`, `flowerDown` and the rest) are our `RobotCommands`, with the same time limits. `zenith/ZenithAuto` keeps our loop order, `Scheduler.execute()` then `robot.update()`, so the follower updates once per loop. It also keeps our single mirror. File poses are centre-origin and for red. `ZenithFrame` shifts them by half the field, and `Alliance.fromRed` flips them once for blue. The start pose goes in already flipped, because flipping it a second time would put the robot on the wrong side. `TeamZenithRobotTest` checks the bridge.

### A link check that found a missing method

Zenith's library was built against a different Pedro than ours. We read its compiled code against Pedro 3.0.1 and checked that every method it calls exists. One does not: Zenith's marker runner calls `Follower.curveCompletion()`, which Pedro 3.0.1 lacks. Such a path would have failed in the middle of an auto. So `TeamZenithRobot` refuses a path step with markers when the auto is built, in INIT, and says to use a parallel step with the path as its deadline. The check is run again with each new Zenith version.

### The real robot code in a simulator

`RobotSim` runs our real `Robot` and `ZenithAuto` in SimLoop, with a simulated follower and simulated mechanisms: a rail plant (`RailPlantTest` checks that `transfer2` is the gate: a ball leaves slot 1 for the wheel only while it runs forward), a flywheel plant, a Pinpoint and a Lynx module. Sim time drives Ivy's `waitMs`, `ElapsedTime` and `DriveRoute.NOW`, so a run is the same every time and takes about 10 s. The template auto launches 4 of 4 balls on both alliances. It caught a real wiring rule: with the shooter's encoder on its own motor's port, `Shooter.REVERSED` and `ENCODER_REVERSED` must match, and while they didn't the simulated wheel never reached speed and launched nothing. The limits: an exact localizer, placeholder plant constants, no battery sag, no field contact. It has never been compared with the real robot. Its use is catching wrong poses, wrong command order and timeouts before a day at the field, not predicting a match time.

### How we write an auto with Zenith

An auto is a file, `autos/<name>.auto.json`, and every change to it goes through the same five steps. `validate` checks the file. `render` draws a picture of it, kept out of git. `sim` plays it on a laptop in about 10 s. It reads `autos/` directly, so we edit and sim again without deploying. `deploy` copies the autos into the app's assets and writes the OpModes the Driver Station lists. Those OpModes are generated and never edited by hand. Blue is simmed by setting `ZENITH_ALLIANCE=BLUE`, so one file covers both alliances. Each sim writes a trace file, `TeamCode/build/sim/<auto>.trace.json`, that records what happened.

`autos/robot.json` gives every number a label for where it came from: APPROX (from CAD), PLACEHOLDER (a guess until the robot is measured), CALIBRATED FROM SIM, and CALIBRATED FROM ROBOT. The last one is used only for real robot traces. So a number from the simulator is never mistaken for a measurement. Zenith's format may change before its 1.0, so the version is pinned in three places (`.mcp.json`, `build.dependencies.gradle` and the command-line calls). A new version has to be changed in all three on purpose.

### One field for both tools

Zenith's field file came drawn on the manual's nominal 144 in. field, with walls at ±72. Our code uses the real field, 141.5 in. Changing the file's size alone moved Zenith's walls to ±70.75 but left the FLOWERS, GARDEN POLLEN and LOADING ZONES where they were, 1.25 in. through the walls. A path drawn up against a FLOWER in Zenith would have driven 1.25 in. into the real one. We converted the file: everything on a wall is now measured from our walls, with the same numbers as `Field`, `FieldZones` and `IntakePoses`. We also added the FLOWER wall brackets, which Zenith's file did not have. They are 11.4 in. up, under our robot's top. Checking against the CAD found one wrong number of our own: the GARDEN POLLEN line is 11.38 in. long, not 11.2. After the change the template auto validates with no findings and sims the same on both alliances: 2.80 s, 4 balls launched, no contact with the field.

### Zenith's optimizer next to AgateFlow

Zenith has an optimizer that polishes one path step between a fixed start and end pose. We ran it on our template auto on a scratch copy of the project, and changed nothing in the repo. It runs offline on a desktop. It starts from a visibility graph, rounds the corners, searches for a heading, then runs a pattern search, scoring each try by simulating Pedro's `Foresight` follower. It took 13 to 19 s of compute per path step, and a second run gave byte-identical output.

AgateFlow does a related job in a different place. It plans on the robot from the live pose, around zones that can change, within `PLAN_TIME_LIMIT_MS` (100 ms), and replans while driving. The two share ideas: a visibility graph, rounded corners, scoring with the follower in the loop, a check of the robot's whole outline along the path, and heading holds near walls.

On the template's 5 straight path steps with a 2 in margin:

- 2 came back "no better".
- 1 gained 0.01 s, one sim tick.
- 1 was infeasible by 0.004 in. AgateFlow's near-miss rule (`NEAR_MISS_FRACTION`) would accept that.
- 1 was blocked, and got a clear route.

Lines with a linear heading turn drove sideways for 50 to 59% of the way. These runs were made while the field file was being converted, so the exact clearances may differ a little now.

So the two do different jobs. Zenith is where autos are written, checked and simulated, and its optimizer is a yardstick we can compare against offline. AgateFlow is the planner that works live. Neither replaces the other.

### What is next (not built yet)

The first piece is an `agateDrive` named command, so a Zenith auto can call AgateFlow. That would let SimLoop test AgateFlow on a drivetrain simulator it was not modelled on, since AgateFlow's own tests use a simulator built on its own physics. It needs one change first: AgateFlow plans on a background thread, and SimLoop only steps the main thread on sim time, so the sim needs a way to plan on the calling thread. After that comes a desktop test that checks Zenith's field file and `robot.json` against `FieldZones` and AgateFlow's numbers, because the copies already disagree. `robot.json` says 85 in/s forward and the test robot drives at 70.

---

Some ideas came from a DECODE (2025-26) team, [GNCE Ditto](https://github.com/GNCE/DECODEv2-Ditto). Ditto's links above point at their final commit (`c78b526`, June 30 2026), so they keep showing the code we read: the flywheel anticipation term and the shoot-on-the-move timing both come from there, with the changes each section names.

**For the Control Award portfolio** (Competition Manual 6.3.7, A201 and A202, TU04). This file is source material, not the portfolio. The portfolio says what each control part is, which game problem it solves and how it works, and judges look for parts that use sensor feedback. It has at most 15 pages of content plus a cover page, stays under 15 MB, shows only work from 2026-01-01 on, and needs no code. Judges don't click links or watch videos, so credits like the ones above go in words. AI tools are allowed if the portfolio credits them in a footnote or endnote. Parts of this code and of these notes were written with an AI coding assistant, so the portfolio must say so.
