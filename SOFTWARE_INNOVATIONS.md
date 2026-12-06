# Software innovations

What is new or unusual in our robot code for BIOBUZZ (2026-27), how each part works, and where to find it. Paths are under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. Names in capitals are Panels tunables. The numbers given for them are the current defaults, and most are still guesses until the robot is tuned.

**Status (2026-11-02).** None of this has run on the robot yet. Pedro isn't tuned (`Constants.create` still returns null), so no match OpMode can start, and the coax hood isn't built. 199 JUnit tests in 30 classes run on a laptop, and all passed in a Gradle run on 2026-11-02: 74 for AgateFlow, the path planner (against a simulated robot; no match OpMode uses it yet), and 125 for fire control, shoot-or-pass, the shooting zone, the shooting math, the turret controller, the write caches, the field frame and the small helpers (section 7). The Pedro Quickstart's latest fix (the Pinpoint tuner reads the pod directions before Stop) is merged. The rest gets checked on the robot with the test OpModes, following `TUNING_GUIDE.md`.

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

`robot/Robot.update()` makes every decision once per loop: what the rail, door, shooter, turret and hood do, and when the rail feeds balls into the shooter. OpModes only say what the drivers want. TeleOp sets `shootHeld` and `unjamHeld` from the buttons, flips `zoneFire`, and lets driver 2 set `upCell`. Autonomous commands (`robot/commands/RobotCommands`) set the same fields and wait on what `Robot` reports, like `shotsFired()` or `storage.isEmpty()`. Aiming, firing and safety rules exist in one copy, so a fix found in TeleOp practice fixes auto too.

`Retry` reruns an auto command while a check fails. `shootAllWithRetry` uses it: if balls are still stored after a burst times out, it reverses the rail for 200 ms and fires again. An auto with no alliance picked does nothing, because shooting at the wrong goal is worse than sitting still.

### Read, decide, write

Each loop reads every sensor first, decides, then writes every output at the end. So the decision to fire uses this loop's turret angle and this loop's flywheel speed, never one of each. Shoot versus pass is decided once per loop, from the robot's half of the field, before the aim is solved, so aiming and fire control can't disagree about which target they serve.

The loop stays fast: one bulk read per hub, motor and servo writes only when the value changes (`robot/hardware/Cached*`), battery voltage re-read every 250 ms, and no motor current reads. A motor power of 0 always goes out, however small the change. The shooter's motors use a finer write step (0.002 instead of 0.01), since 0.01 power is about 60 RPM of wheel speed and small Panels edits would look dead. Each cache's `raw()` hands out the device itself for anything the cache doesn't wrap, and clears the cache so the next write always goes out: a call through it (a new direction or pulse range, or an encoder reset that zeroes the power) can change what the last write did. With `MainTeleOp.FULL_TELEMETRY` off, telemetry drops to the warnings and loop time every 200 ms. The goal is under 15 ms per loop.

### Everything tunable live

Every tunable is a non-final `public static` field in a `@Configurable` class, read where it's used and never only in a constructor, so a Panels edit applies on the next loop. That includes the shot tables, direction flags and auto poses. Direction flags flip the sign when power is written instead of calling `setDirection`, which would also flip the shooter's encoder reading. If a shot table edit puts its distances out of order, the `SHOT_TABLE_ORDER` warning shows instead of silently wrong RPMs. Final values are copied back into the code, since Panels edits are lost when the app restarts.

### Panels off at events

R704.D in the Competition Manual names FTControl Panels as a prohibited tool, with no "during a match" limit. Panels starts with the robot app, and its own off switch on the Driver Station only lasts until the app restarts. `util/PanelsSettings` is our build switch: with `EVENT_BUILD` (a build setting, not a Panels tunable) set to true before installing for an event, Panels stays off at every start. So does its Limelight plugin, which otherwise opens four network ports at every start, even while Panels is off. No match OpMode needs Panels for a value or for driver info: warnings and loop time go to the Driver Station. The event build hasn't been tried on the robot yet; it is on the step 10 checklist.

### Tuning checklist built from the code

Anything that still needs measuring has a `// TODO(step): what to do` comment right above it, where the step is the `TUNING_GUIDE.md` section. The steps are numbered in order of importance and grouped into five phases: the bare minimum for TeleOp, a first auto and getting ready for competition, making both better, AgateFlow and auto pickups, then the coax hood once it is on the robot. The `todoList` Gradle task runs before every build and rewrites `TODO_LIST.md` in that order, with a count per phase, a link to each line and the field it sits on. A TODO written any other way, or with a step that doesn't exist, gets a build warning, so nothing drops off the list by accident.

## 2. Shooting

### Shoot-on-the-move in layers

`robot/shot/ShotSolver` turns the robot's pose and velocity into a turret angle, flywheel RPM and feed power. It has three layers, each with its own switch:

1. Static: aim at the cell, RPM and feed power from distance tables. Always on.
2. `LEAD`: a ball leaves with the robot's velocity, so aim at `target - velocity × flight time`. Moving the aim point changes the distance and so the flight time, so this repeats 3 times.
3. `PREDICT`: solve from where the robot will be, with two clocks (from GNCE Ditto's final [`ShotPlanner.plan`](https://github.com/GNCE/DECODEv2-Ditto/blob/c78b5268930d55c6d5a59c23922d9a8baf9f96e6/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/core/util/ShotPlanner.java)). Distance, RPM, hood and lead use the robot at the moment the ball leaves (`RELEASE_LATENCY_SEC`, 0.03 s). The turret aims from further ahead (`TURRET_LATENCY_SEC`, 0.08 s), since it needs that long to get there, so it is right when the ball leaves.

`LEAD` and `PREDICT` start off and get turned on one at a time after stationary shots work. On the field, a bad layer can be switched off without touching code.

The HIVE tips during the match. With no up cell picked, the robot aims at the cell on its own half of the field. Within 6 in. of the center line it keeps the half it has, so the turret doesn't flip back and forth while driving along the middle. With an up cell picked, the half also decides shoot or pass (see below). Passing gets no lead or prediction, and with either hood it is refused outside the `PASS_RPM` table's distances, since a ball sent out of the field is a MAJOR FOUL (G405). The static hood's pass tables are still placeholders.

### Predicting the robot's motion

`robot/shot/MotionPredictor` does `PREDICT`'s predicting, Ditto's way (`plan`, `predictWithStop` and `compensateVel` in the same ShotPlanner). It runs each axis (x, y and heading) forward from the speed and acceleration:

- Pedro's velocity is a smoothed difference that runs about 0.06 s late (`VELOCITY_LATENCY_SEC`), so it is moved forward by the acceleration first.
- The acceleration is the change since the last loop only, capped at 200 in/s² (`MAX_ACCEL`) and smoothed (`ACCEL_FILTER`, 0.7). An average over many loops still shows a brake that has already ended, and the shot over-leads.
- A braking axis stops at 0 and stays there. The prediction never runs on into reverse.

Two things are ours, not Ditto's: an axis the lag correction finds already stopped stays put, and an axis's acceleration starts over from 0 when its speed reaches or crosses 0. Without them, a robot that just stopped would look like it's backing up for a few loops while the smoothed braking acceleration fades. In a desktop test of a robot braking to a stop, the reading still said 8 in/s after the robot had stopped: without `PREDICT` that is a 4 in. lead it doesn't need, with `PREDICT` it is none. The acceleration estimate runs even with `PREDICT` off, so it is ready the moment `PREDICT` is turned on. All of these timings get tuned in step 11.

### Turret that turns with the stick

`MotionPredictor` sees a turn only once the Pinpoint does. `robot/shot/TurnPredictor` sees it earlier, from the turn power sent to the wheels: full power spins the robot at `MAX_TURN_RATE_DEG_PER_SEC`, reached the way a first-order system is (`TURN_TIME_CONSTANT_SEC`), with Pedro's wheel scaling when driving and turning together. `TurnPredictor.aim()` then leads the turret by the turn coming in the next `LEAD_SEC` and hands the turret the predicted turn rate as its feedforward (`Turret.setTargetRateDegPerSec`, used by `KV` with no smoothing), so the turret starts turning back in the same loop the stick moves. The aim itself still comes from the real pose every loop, so a wrong model number only makes it lag or lead a little while turning. Main TeleOp (in `Robot.update()`) and Continuous Test both aim this way; auto doesn't, since a path follower's turns aren't known from a stick.

### Continuous fire, with a shot counter that only watches

`robot/FireControl` runs a burst in three steps:

1. Wait. A burst needs a ball at the door in TeleOp (auto: any ball a beam sees). The turret must be on target and the flywheel at speed (with the coax hood: an angle that scores, the hood there, and the wheel within 300 RPM), steady for 40 ms (`READY_HOLD_MS`), so one lucky reading can't start it. Then the door opens, and the rail starts once the door has had time to open fully.
2. Fire. The rail runs for as long as the button is held, at a feed power looked up by distance (`ShotTables.SHOT_FEED_POWER`).
3. Close. Letting go stops the rail at once. The door stays open 100 ms longer (`DOOR_CLOSE_DELAY_MS`), so it never closes on a ball that is already past it, and then the burst is over. After that the rail waits until the door is fully closed, so the next ball can't reach a half-open door.

Why it works this way:

- The fire rate comes from the transfer power, not from stopping between balls. The first version fed one ball, waited for the wheel to dip, paused 60 ms and waited for the wheel to be ready again, so every ball paid for the wheel's recovery. Now the rail doesn't stop between balls, and how far apart they go is set by one number per distance that we tune with real shots (step 7).
- The wheel slowing as balls go through is expected. Each ball takes some speed, and boost (full power whenever the wheel is more than 1000 RPM under target) pulls it back up. The ready check only starts a burst; it isn't asked again.
- The rail pauses for only two reasons, and the door stays open while it does: the turret (or coax hood) is off target, or the wheel has sagged more than 600 RPM under its target (`BURST_RPM_FLOOR`), far more than a normal burst should. It goes on by itself as soon as both are back.
- Switching between shoot and pass mid-burst closes the burst the same way, since the wheel needs a different speed. In TeleOp that happens when the robot drives across the half line. The new burst starts like any other.

The flywheel still tells us when a ball went through. A ball hitting the wheel takes it down fast, in tens of ms, so a shot counts when the RPM falls 150 below the highest reading of the last 100 ms (`SHOT_DIP_RPM`, `DIP_WINDOW_MS`). A wheel coasting down to a lower target takes far longer than 100 ms to lose that much, and a wheel still speeding up has its highest reading right now, so neither counts. The rule is the same for both hoods and wherever the wheel is against its target. The old rule measured the dip from the target latched when the feed started, so a wheel that started above its target had to drop more than 150 RPM to count; the 2026-10-10 review found that. After a shot, the next one only counts once the wheel has come back up half a dip, so one deep dip counts once. Two balls that hit before the wheel comes back up count as one, so `shootAll()` ends when storage reads empty, not on the shot count.

The counter only watches. It feeds telemetry and `Robot.shotsFired()`, and in TeleOp it never moves the rail, so a wrong `SHOT_DIP_RPM` can't stop the drivers from shooting. If the rail runs 400 ms with no shot counted (`NO_SHOT_WARN_MS`), the Fire line on the screen adds a note (a jam, or a dip setting that's too big), and that is all it does. The count matters in one place: auto's one-ball `shoot()` sets `stopAfterOneShot`, and the burst closes by itself the moment the first shot is counted. `shootAll()` keeps the button held 300 ms after storage reads empty (`LAST_BALL_MS`), because the last ball has left the beams but not yet reached the wheel, and letting go would stop the rail with that ball still in it. `FireControlTest` checks all of this on its own clock (section 7).

### Shoot or pass, picked by the robot's half

The HIVE tips during the match, so one of our two cells is up, and its opening faces out along y: a ball only goes in from that cell's half of the field. Driver 2 tells the robot which cell is up with a bumper (`Robot.upCell`; the left bumper picks the cell on the driver's left, `Field.cellFromDriver`). Firing then needs no second button. Each loop `Robot.update()` works out the robot's half (`Field.cellForSide`) and calls `Robot.decideAimMode(upCell, half, PASS_ENABLED)`:

- On the up cell's half, or with no up cell picked, the robot shoots at the cell on its half.
- On the other half the cell can't score, so the robot passes to a target on its own half (`Field.passTarget`, a point in front of the LOADING ZONE on one half and its mirror on the other).
- With `FireControl.PASS_ENABLED` false it does nothing there.

The mode is worked out every loop, fire held or not, so the flywheel is already at the speed of the shot or the pass when the button goes down. Auto never picks an up cell, so it shoots at its own half's cell as before. The choice is a static method, so `AimModeTest` checks it without a robot.

Not run on the robot. The pass tables (`PASS_RPM`, `PASS_FEED_POWER`) and the pass targets are placeholders, and a pass that leaves the field is a MAJOR FOUL (G405), so checking them is part of step 7.

### Zone fire and a shooting zone found with the separating axis theorem

Driver 1's Triangle turns on zone fire (off at the start of every run). While it is on, the robot fires as if RB were held whenever any part of it is in a shooting zone and `Robot.canFire()` is true. Leaving the zone stops the rail at once unless RB is held, and RB still fires from anywhere. Parked in the zone, the rail keeps feeding, so balls picked up there go straight through. Zone fire needs a trusted pose: from a guessed pose the burst would only wait, and a waiting burst stops the intake.

The zone (`field/ShootingZone`) is a trapezoid in front of the up cell's opening, with the short side near the cell and the long side toward the wall, because the places that can see the opening widen with distance. Its 4 corners are written for red with the FAR cell up and mirrored for the other cell and for blue. They are a placeholder until shots are tried along its edge (step 12).

"Any part of the robot" means the robot's outline (the rectangle AgateFlow uses, flower intake up) overlaps the trapezoid, touching included. The test is the separating axis theorem (`util/SeparatingAxis`). Two convex shapes are apart exactly when a straight line fits between them, and if one does, one parallel to an edge of one of the shapes does too. So for every edge of both shapes the code projects both shapes onto the direction straight across the edge. If the two intervals miss each other for any edge, the shapes are apart. If they meet for every edge, the shapes overlap. It works with the corners in either order and only for convex shapes. `SeparatingAxisTest` includes a diamond off the trapezoid's corner, where the bounding boxes overlap but a slanted edge separates the shapes.

The Driver Station shows the Goal and Zone fire lines in competition mode too. Panels draws the zone and the robot's outline for practice only, since Panels is off at events.

### Flywheel at speed before the trigger

`robot/subsystems/Shooter` uses GNCE Ditto's control: feedforward (`KV`, power per RPM of target) plus a strong P term, with the power allowed to go negative so the motors brake the wheel down to a lower target, scaled for battery voltage (capped at 1.5×, so a bad 0 V reading can't run away). During a burst, boost switches to full power whenever the wheel falls more than 1000 RPM below target, so it recovers between balls as fast as the motors can. The wheel spins up whenever a ball is stored and stays up through the whole burst, so it is ready when the trigger is pulled and isn't cut while the last ball goes through.

### Flywheel anticipation

When the robot drives toward or away from the HIVE, the distance changes, so the flywheel's target RPM keeps moving, and a wheel that only reacts to its error is always a little behind. `Shooter.KA` adds a push proportional to how fast the target is changing, so the wheel keeps up. It is Ditto's `FLYWHEEL_ACCEL_KFF` (in their [`Shooter`](https://github.com/GNCE/DECODEv2-Ditto/blob/c78b5268930d55c6d5a59c23922d9a8baf9f96e6/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/subsystems/Shooter.java)). The target's rate of change is smoothed (`TARGET_RATE_FILTER`, 0.7) and capped at 8000 RPM per second (`MAX_TARGET_RATE`). A change of 200 RPM or more in one loop (spinning up from 0, switching from shot to pass) and a driver's trim change count as no change, since neither is the robot driving. The push is zero while the target holds still, so it never biases a shot. It is off (`KA` is 0) until it is tuned in step 11.

### A coax hood aimed by physics from the wheel's real speed

The shooter takes two hoods, and `Robot.HOOD` picks one live in Panels. `STATIC` is the fixed launch angle, with the RPM set first by the angle the shot comes in at around the cell, then by distance (`ShotTables.staticShotRpm`: seven measured spots, slid in a straight line by angle; two shots at the same 46 in. needed 2350 head-on and 2200 from 48° off, before the flywheel's MOI weight went on). Closer needs faster: with the hood fixed, a faster ball flies a higher arc, and two shots at about the same angle needed 2250 from 47.8 in. and 4000 from 32.5 in. `SHOT_DISTANCE_SCALE` multiplies the angle's RPM by a curve fitted to those two (RPM² ~ d² / (d − 29.9), the shape a fixed launch angle gives), bent past 46 in. to meet a 71 in. shot from the GARDEN corner walls. Each spot is scaled back to 46 in. before the angle slide, so every measured spot still gets exactly its own RPM. Behind the cell the scale fades out, since a shot there scored from closer than the front's curve allows. From the side, the aim point also shifts across the opening toward the HIVE wall that faces the robot (`ShotTables.AIM_SHIFT_IN` times the sine of the angle), never past that wall (`Field.CELL_OPENING_HALF_WIDTH`), so the turret always aims at a point on the HIVE. `COAX` is a hood that pivots around the flywheel axle (`robot/subsystems/CoaxHood`), so turning the hood 1° turns the launch direction 1°. With the coax hood on and `STATIC` picked, it holds the static hood's angle (`STATIC_LAUNCH_DEG`), so the two can be swapped mid-practice and compared shot for shot. The coax hood isn't built yet: its gearing and every number in `CoaxHood` are placeholders for step 16.

The idea comes from GNCE Ditto ([`ShotPlanner`](https://github.com/GNCE/DECODEv2-Ditto/blob/c78b5268930d55c6d5a59c23922d9a8baf9f96e6/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/core/util/ShotPlanner.java), `solveHoodDeg` and `plan`). A flywheel takes a long time to change speed, but a servo tilts a hood in a fraction of a second. So the wheel's target RPM still comes from a distance table (`COAX_RPM`), but every loop `robot/shot/HoodSolver` works out the launch angle from projectile physics using the RPM the wheel **really** has, averaged over the last 3 loops (`Shooter.AVERAGE_SAMPLES`) so the servo doesn't shake. A wheel that dipped after a ball, or is still spinning up, still scores: the hood makes up the difference. Near the slowest RPM that scores, the right angle changes fast with the RPM, so it only takes an angle that would still score with the wheel 50 RPM slower or faster (`RPM_MARGIN`). A coax burst starts when that angle exists, the hood is there, the turret is on target and the wheel is within 300 RPM of target (`Robot.COAX_RPM_TOLERANCE`) instead of the static hood's 90 (`Shooter.RPM_TOLERANCE`), so it starts sooner. During the burst the hood keeps solving for the wheel's sagging speed, and the rail only pauses while no angle scores or the hood hasn't reached it yet.

How the solver picks an angle:

1. A quick check first. If the ball can't reach the bottom of the target band at any angle, even at the slowest RPM it must score at (the reading minus `RPM_MARGIN`) with the fastest exit speed any hood angle gives, it stops right there. This runs every loop while the wheel spins up, and the full search is slow when nothing scores.
2. The CELL opening isn't a point. It tries 7 crossing heights across a ±3 in. band (`TARGET_BAND`), the center first, then outward, so the most forgiving shot wins.
3. For each height it solves both arcs, low then high, and clamps each into the hood's real range.
4. A clamped angle is only kept if the ball still crosses inside the band and passes over the opening's bottom edge, which sticks out 3.5 in. toward the robot because the opening leans back 30°. It has to do that at the reading and at 50 RPM either side.
5. The low arc is tried at every height before any high arc. And when the wheel is too fast for the hood's flattest angle, it waits instead of switching to a lob. Either way, the hood never jumps 30° onto a different kind of shot in the middle of a burst as the wheel's speed changes. A desktop test sweeps every 25 RPM at every distance from 20 to 110 in. and checks the angle never moves more than 5° in one step.
6. Up close, all 7 heights can fall between the band and the lip even though some angles score. Then it walks the hood's whole range in 0.1° steps and takes the middle of the flattest stretch that scores, which leaves the most room for the hood being a little off.
7. Exit speed is a small table by RPM (`COAX_EXIT_SPEED`), times a factor by hood angle (`COAX_EXIT_SPEED_ANGLE`): on a coax hood the ball wraps the wheel for a different arc at each angle, so it can leave faster or slower. Ditto switched between a near and a far value at one distance, which was probably catching the same thing. Since the speed now depends on the angle it is solving for, the solver re-solves a few times until the angle settles, then checks that final angle with its own speed before using it.

The same physics gives the flight time for shoot-on-the-move (`LEAD`), so no flight time table is needed, and it works out passes too: a lob at about `CoaxHood.PASS_LAUNCH_DEG`, with the RPM that lands it on the pass target and the hood solved for the real RPM like a shot. When the wheel is within 300 RPM of target and still no angle scores (too close or too far for the hood), the drivers get the out-of-range warning. `Robot.HOOD` only switches between bursts, and a switch resets the trims, since each was set for the other hood. While the coax hood shoots, driver 2's right stick moves the hood (up to 1° per second, `HOOD_TRIM_RATE_DEG_PER_SEC`) instead of the RPM, since an RPM trim would just be solved away.

### A coax turret hood that is allowed to slip

The hood is driven through the turret: a CR servo turns a shaft through the turret's center, and the hood only moves when that shaft turns against the turret. So the turret and hood share the work: while the turret turns, the coax servo turns with it at `COAX_FOLLOW_RATIO` times the turret's power and the hood stays still, and the hood's own move is added on top. `CoaxHood` does that mix in every OpMode that moves the turret, right after `turret.update()`, so the hood never drifts when the robot aims.

The drive slips at the top of the hood's travel, so the hood encoder's absolute reading doesn't always mean the same angle. Instead of fighting that, `CoaxHood` tracks the hood by change only, in a window 74° wide from closed to open (`TRAVEL_DEG`). A reading past either end means the hood is sitting at that end and the drive slipped, so the window simply moves with the reading. Pushing toward an end and barely moving for 250 ms means the same. A move is done as soon as the reading passes the target (at or above it while opening, at or below it while closing), and the hood then holds until the target is more than 1.5° away (`BUFFER_DEG`), so it never hunts back and forth around a target.

### A seed table from physics

`COAX_RPM` needs a wheel speed for each distance before any test shot is fired. `HoodSolver.seedRpm` works one out from the physics, and the Coax Hood Test OpMode shows the seeds in init, ready to copy. This is Ditto's other idea ([`LutTuningSolver`](https://github.com/GNCE/DECODEv2-Ditto/blob/c78b5268930d55c6d5a59c23922d9a8baf9f96e6/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/LutTuningSolver.java)) with a different rule. Ditto seeded the flattest shot. That doesn't suit our CELL, which is high for the distances we shoot from: the flattest shots need the fastest wheel and sit on the hood's flattest angle, with no room to correct a fast wheel. So our seed is the slowest RPM where the hood can still score with the wheel 300 RPM off either way (`SEED_RPM_WINDOW`). The hood always has room both ways, and a slower wheel recovers faster between balls. Where no RPM has that much room, the seed is the middle of the RPMs that score. The exit speed behind the seeds isn't a guess: the static hood's measured shots from three spots fit one launch angle and one exit speed (0.108 in/s per RPM, 73% of the wheel's surface speed) within 2%, whatever the launch height, so the seeds start from the real wheel. With our flat hood (10 to 34 degrees) the physics also says where the robot can't score: closer than about 75 in., no RPM up to 6000 gets a flat ball up 48 in. to the opening. The seeds run from 5700 RPM at 75 in. to about 3500 from 110 in. out, and the rows still get checked with real shots in step 16.

### Infinite-rotation turret with no homing

`robot/subsystems/Turret` is an Axon servo in continuous mode, geared so the turret turns twice per servo turn, with an absolute encoder on the turret itself. The true angle is known at power-on, so there is no homing, and the turret always takes the shortest way to the target since it can spin forever.

### Turret encoder calibration

The encoder's voltage climbs through one turn and drops back at the end. Dividing by the most the hub port can read (`AnalogInput.getMaxVoltage()`) is the easy way, but that isn't the encoder's real range, so a turn would read a little more or less than 360° and the angle would jump where the output wraps. We measure the encoder's lowest and highest clean voltages instead (`ENCODER_MIN_VOLTS`, 0, and `ENCODER_FULL_TURN_VOLTS`, 3.2, the value Meta-Infinity used, until ours is measured in step 5), so one turn reads exactly 360°. The encoder's top end is noisy, which is why the highest clean reading is used, not the highest reading.

### Our own turret controller

The turret runs on our own PIDF controller (`util/PIDF`, 17 desktop tests), scaled for battery voltage:

- P pushes harder the farther the turret is from its target. There are two gain sets, one for big moves and one for settling, with a 2° band (`CLOSE_ZONE_BAND_DEG`) so it doesn't flicker between them.
- I closes the last degree or two when friction stops the turret just short. It only builds up within 5° of the target (`I_ZONE_DEG`), never pushes more than 0.1 power (`I_MAX_POWER`), stops growing while the output is already at its limit (anti-windup), and starts over when the turret crosses the target or the target jumps. It holds still while the stuck check tests the turret and starts over while it rests. It stays off (`KI` is 0) unless tuning shows the turret stopping short.
- D brakes using how fast the turret really turns, not how fast the error changes, so picking a new target, a trim change or the angle wrapping past 180° can't kick it. A reading that jumps faster than 2000°/s is a bad reading, and that loop keeps the last speed.
- F turns the turret along with the robot. When the robot spins, the turret's target angle moves, and a push proportional to that speed (`KV`, off until step 11) starts before an error builds up. The target speed is smoothed and capped at 720°/s (`MAX_TARGET_RATE_DEG_PER_SEC`), and a target that jumps more than 30° in one loop counts as a new target, not a fast one.

A static push (`KS`) fades in over the last 5° so it doesn't buzz at the target. Telemetry shows the size of each part, for tuning.

## 3. Storage and intake

### 4 slots from 3 sensors

`robot/subsystems/Storage` has break beams at slots 1, 3 and 4, each debounced by time (30 ms). Every ball crosses the slot 4 beam on its way in, so "full" means that beam stays blocked for 150 ms. Balls stack from the door while collecting, so slot 1 alone means 1 or 2 balls, slots 1 and 3 mean 3, and all three mean 4; slot 2 needs no sensor because firing only needs a ball at the door. The drivers see 0, 1-2, 2-3 or 4, and each method says only what the beams know (a ball resting at slot 2 with slot 1 clear is not seen).

### A rail that holds without stalling

The door-end rail motor runs at full power until a ball sits in slot 1, then drops to 0.15, enough to keep the ball against the closed door without stalling the motor. The intake end stops at 4 balls, the possession limit (G407). Full storage doesn't raise the flower intake: in TeleOp only driver 1's LB moves it. Unjam reverses everything and wins over feeding and collecting, any time.

## 4. Safety

### Nothing fires without an alliance and a trusted pose

`Robot.canFire()` needs both. A pose is trusted only when it comes fresh from auto or from a corner relocalize (a heading-only one leaves the flag as it was). TeleOp without one still drives, but won't shoot until driver 2 relocalizes in a corner.

### Nothing moves during INIT

The rules say the robot must sit still once INIT is done (G304.H), and nothing may move under power between auto and TeleOp (G403). Our INIT code sends no motor power and no servo position: the subsystems only look up their hardware, and the write caches send nothing until the first loop after Start. That is when the door closes, the flower intake goes up, the turret and the coax hood turn to their targets, the rail starts collecting, and the shooter spins up if balls are stored. So Main TeleOp can be INITed during the switch from auto. Whether anything twitches still has to be checked on the robot (step 10). Button presses made during INIT are thrown away at Start (`resetEdgeDetection()`), in Main TeleOp and every test OpMode. Without that, a D-pad press in INIT would relocalize on the first loop and mark a guessed pose as trusted.

### Safe pose hand-off

`robot/RobotState` carries the alliance, target cell and pose from auto into TeleOp. Only trusted poses are saved, and a saved pose expires after 60 s. The age is measured with `System.nanoTime()`, because the Control Hub's wall clock can jump when it syncs. So auto's pose reaches TeleOp, but a guess or last match's pose never does. The test OpModes use the same class differently (`opmodes/test/TestPose`): they save every pose and read it back with `lastPose()` at any age, so one pose follows the robot from test to test. Switching alliance in init drops the saved pose, since it is in the other alliance's frame.

### NaN poses

An odometry glitch can return NaN. A NaN pose or velocity stops aiming (NaN would send the flywheel to its top RPM and the turret to a NaN angle), raises the `POSE_NAN` warning, and is never saved. A burst that is already firing pauses its rail but keeps its last good RPM and turret angle, so a ball already past the door doesn't go into a slowing wheel.

### Watchdogs that latch off

Each watchdog cuts its own mechanism's power and keeps it off until the OpMode restarts, with a warning on screen and on the gamepad.

The shooter's watchdog catches an unplugged or reversed encoder, either of which would make the controller hold full power forever. If power stays above 0.5 for 500 ms while the signed RPM stays under 100, it turns off. The RPM is signed on purpose: a wrong sign reads large and negative, which an absolute value would miss.

The turret runs four checks:

- Wrong way. Degrees turned against its own push add up, and degrees turned with it take away. Past 90° it turns off. That catches the two `REVERSED` flags disagreeing within about 1.5 s (about 0.3 s when the target is near). The encoder measures the turret against the chassis, so the robot turning doesn't count, and a reading that jumps faster than 2000°/s is skipped as noise.
- Stuck. Pushing at the static power for 500 ms without moving 3° starts a test, because friction, a dead encoder and a hand holding the turret all look alike. The test ramps the push up to 0.4. Friction gives way and the turret moves on. If it still hasn't moved, power goes off for 1 s and it watches again. Three failed tests in a row latch it off. A turret held for a few seconds comes back, and a dead encoder is off in about 4 to 6 s.
- Creep. A push under the static power can't start a turret at rest, but it can keep a moving one creeping. Once the angle has stood still for 500 ms, that push is cut to 0, so an encoder that freezes mid-move can't leave the turret creeping.
- Full power, no progress. A backup: 1.5 s at full power without the error shrinking 10° turns it off, unless the target moved more than 20° in that time.

One case is left: an encoder that freezes right next to the target. The turret stops within half a second, but it believes the frozen reading, since a frozen reading and a turret at rest look the same.

### A coax hood that is optional

The coax hood's servo is optional in the robot configuration (`CoaxHood.isConfigured`). Without it, `Robot.coaxHood` is null and the robot shoots with the static hood's numbers, so the same code runs on the robot with either hood. If `Robot.HOOD` asks for `COAX` and the servo is missing, it falls back to `STATIC` and shows the `HOOD_MISSING` warning. A configuration mistake is a warning on the Driver Station, not a crash at init.

### Path speed limits put back

Pedro writes a path's speed limit into the follower's settings and only restores the old value when the follower lets go of the path. Every OpMode calls `robot.stop()` after its loop, so an auto that ends mid-path can't leave TeleOp driving slowly.

### Auto drives that end safely

Two things in the libraries could leave an auto stuck or moving. Ivy's ready-made follow command has no end step, so when it is cancelled the robot keeps driving the old path. And Pedro never gives up on a path by itself, so a blocked robot could wait there all auto. `RobotCommands.follow` and `driveTo` hold the robot where it is when they are cancelled or time out. `AutoTemplate` gives its drive a time limit (`DRIVE_TIMEOUT_MS`, 4000 ms until the real drive is timed), the shooting commands give up after `SHOOT_ONE_TIMEOUT_MS` (1500 ms) or `SHOOT_ALL_TIMEOUT_MS` (3000 ms), and every AgateFlow drive has its own deadline (section 6). The plain `driveTo(pose)` has no limit, and its comment says to use the timed one wherever the robot could get stuck.

## 5. Driving and driver feedback

### Field-centric driving that holds its ground

`robot/subsystems/Drive`: stick up drives away from the driver on either alliance. The stick is shaped as one vector (deadband, then a cubic curve), so a diagonal stays at the angle the stick points. When the sticks are let go and the robot slows under 2 in/s, Pedro holds the pose, so a defender can't push it off a shot.

### One-button relocalize

The robot can be pushed into any of the 4 corners, with the intake flat on an alliance wall (ours, facing the driver, or the other one, facing away) and one side flat on a side wall. Each corner has its own button on driver 2: the left hand for the left corners (D-pad down and up), the right hand for the right ones (Cross and Triangle), and the direction pressed is the way the intake faces. The pose snaps to that spot, becomes trusted, and the aim trims reset, since they mostly covered pose drift. Two more buttons (D-pad left and Circle) fix only the heading, with the intake flat on the left or right side wall. They keep x, y and whether the pose is trusted, since a heading alone doesn't make a guessed position right, and reset only the turret trim. Every relocalize that happens buzzes both gamepads once, so driver 2 knows the press counted and driver 1 knows the robot can leave the corner. Every pose in the code is written once for red and spun 180° about the field center for blue (`field/Alliance.fromRed`). The BIOBUZZ field is a spin, not a mirror.

### Trims on driver 2's sticks

Driver 2's left stick trims the turret, and the right stick trims the RPM, or the coax hood's angle while the coax hood shoots. A held stick moves the trim at a rate: 4°/s, 75 RPM/s and 1°/s at full stick (`MainTeleOp`), times the loop time, with a 0.15 deadband. A loop counts as at most 0.1 s, so the trim moves the same at any loop speed and one stalled loop can't jump it. The rates are guesses until driver 2 practices (step 12).

### One source for driver warnings

`robot/Warning` lists everything the drivers must know: no alliance, pose unknown, NaN pose, out of range, shooter off, turret off, shot table out of order, and coax hood picked but not configured (`HOOD_MISSING`). `Robot.warnings()` says which are active. Telemetry prints them even in competition mode, and `driver/Feedback` buzzes them on driver 1's gamepad. A new warning is one line in one place.

There are three rumbles, so each always means the same thing. On driver 1's gamepad, three strong pulses mean a warning appeared (the same warning won't buzz again for 3 s, and "out of range" never buzzes since it's normal while driving). A soft constant rumble means storage is full. On both gamepads, one short, strong pulse (`RELOCALIZE_MS`, 200 ms) means a relocalize happened; driver 1 feels it after a warning buzz that is already playing, and the soft rumble comes back after it. Driver 1's gamepad light shows the ball count: red for no ball at the door (can't shoot), yellow for a ball at the door (1 to 3 stored), green for 4. In init both gamepads light up in the alliance color, or white when none is picked.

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

After each leg driven start to finish on its own plan that reached its stop, `EtaCalibration` compares the predicted and real times and moves `TIME_SCALE` a fifth of the way toward real/predicted (`LEARN_FILTER`, 0.8, a smoothing knob like every other in the code). It skips legs that say nothing about the estimate: the first leg of a replan (it starts wherever the robot was when the replan was asked for), a leg the robot was pushed or stopped on, a leg it gave up settling on, and a leg of `driveTo(estimate)` it joined partway. Legs predicted under 0.5 s, and ratios outside 0.5 to 2 (bumped or stuck), don't count either. It shows in Panels, so we can watch it settle over a few autos and copy it into the code.

### Estimates and parking on time

`AgateFlowCommands.estimate(route)` times a route in the background without driving it, so an auto can check whether there's time for one more cycle. `driveTo(estimate)` then reuses that plan without waiting, as long as it still fits: the robot is within 1 in. and 5° of where it was made, or the estimate is under 0.5 s old and the robot is on its predicted path.

`ParkGuard` re-estimates the park drive every 250 ms from wherever the robot is. When the time left reaches that estimate plus 0.75 s, it interrupts every running command (the park drive requires every subsystem, at a higher priority) and parks. If no estimate has worked, it parks 5 s before the end. If the park drive ends without getting there (no plan, out of time, interrupted) or was never allowed to start, it starts it again while time is left. Its estimates share the one planning thread with the drives, so it waits while a drive's own plan is being made. It also reads whether the flower intake is down, so parking from a FLOWER plans the back-out first. One gap is left: the intake reads as up as soon as parking commands it up, so a retry in the first 0.4 s (`FLOWER_RAISE_MS`) plans without the back-out. `DriverAssist` does the same kind of drive in TeleOp: one button drives a route around everything on the map, and touching the sticks hands control straight back.

### Knowing the drivetrain

`DriveModel` gets its numbers from `DriveModelTuner` (`pedro/procedures/`, ours). It makes full-power runs forward, strafing and turning, then fits acceleration against volts and speed with a straight line, which gives top speed per volt, the time constant and the battery's resistance. The volts are measured during each run, so battery sag doesn't skew the fit.

Foresight's gains are read straight from the follower instead of copied by hand. Some of its controllers keep their gains private, so each one is probed: reset it, ask for its output at two small errors, check the two ratios agree, and reset it again. It only probes while the follower is idle or driven by hand, never while it follows a path or holds a pose. A gain that isn't simply proportional falls back to the tuned fields.

### Seeing plans

`PlanDrawing.toPanels` draws the zones, the planned path, the predicted path, the robot's outline at each stop and the pickup targets on the Panels field page, at most every 100 ms. Every packet carries the whole drawing over Wi-Fi, so paths are drawn in 2 in. pieces. The `AgateFlow Benchmark` test OpMode times planning on the Control Hub without moving, then shows each plan on Panels.

## 7. How the code is tested

199 JUnit tests in 30 classes run on a laptop with `./gradlew :TeamCode:testDebugUnitTest`. All passed in a Gradle run on 2026-11-02. They test the planner, fire control and the math. `Robot`'s per-loop decisions (apart from the shoot-or-pass choice) and the subsystems' hardware side have no desktop tests yet; they get checked on the robot.

### AgateFlow (74 tests)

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
- `ParkGuardTest` (3): it starts parking when the time left reaches the estimate plus the margin, interrupts the auto and gets there, and it starts again after no plan or after being interrupted.
- `EtaCalibrationTest` (6): the filter, the legs it ignores, and which legs a drive reports: every leg of a clean drive, only the later legs after a replan, none that gave up settling, and only the later legs of a drive joined partway.

### Fire control, shooting, turret and helpers (125 tests)

- `FireControlTest` (14): a burst starts once the shot stays ready for `READY_HOLD_MS`, and the rail waits for the door to open fully. Feeding goes on while the wheel sags 400 RPM. The rail pauses while the aim is off and below `BURST_RPM_FLOOR`, and goes on after. Release stops the rail at once and closes the door after the delay. A switch to pass ends the burst, and the pass waits for its own shot. `stopAfterOneShot` ends the burst after one dip. A sharp dip counts wherever the wheel starts, a slow coast or a wheel speeding up doesn't, and a deep dip counts once.
- `HoodSolverTest` (24): every angle it gives crosses inside the band and clears the lip, also when the exit speed changes with the angle. The RPM margin refuses an angle that only scores at the exact reading. Up close it finds every angle a 0.1° walk finds. A sweep every 25 RPM at every distance from 20 to 110 in. checks the hood never moves more than 5° in one step and never flips onto a lob. Bad inputs give NaN, and flight time, seeds and passes agree with the physics.
- `MotionPredictorTest` (10): constant velocity predicts a straight line, a braking robot stops and never backs up (also right after it stops), the lag correction never flips the sign, and the acceleration estimate is capped and skips samples too close together, bad readings and old samples.
- `ShotSolverTest` (4): with `PREDICT` off every shot is solved from where the robot is now, with the velocity as read, a robot braking to a stop gets no lead the wrong way, the turret aims from the pose at `TURRET_LATENCY_SEC` while the distance uses the release, and the acceleration learned with `PREDICT` off is used the moment it is turned on.
- `PIDFTest` (17): each part's sign and size, the integral's zone, cap, anti-windup, pause and reset when the turret crosses the target, no kick from a target jump, a trim change or the angle wrapping past 180°, the target speed cap, and a NaN target that doesn't stick.
- `CachedHardwareTest` (4): the write caches skip repeats, but never a stop, and never the first write after `raw()` handed out the device.
- `StorageLogicTest` (3): the ball count shows only what the beams at slots 1, 3 and 4 can see (1 and 2 stacked balls both read 1-2), full wins, and storage is empty only when no beam sees a ball.
- `ShotSolverCoaxTest` (6): a coax pass is valid only inside `PASS_RPM`'s distances, gets no hood angle with the wheel too slow, and gives nothing from a bad Panels number. Coax `LEAD` uses the physics flight time, and falls back to `SHOT_FLIGHT_TIME` when no angle scores.
- `RetryTest` (5): it stops at the first try that works, gives up after the limit, uses the retry command for later tries, and ends each try exactly once, even when it is ended twice from outside.
- `FieldTest` (10): red poses stay as written, blue is red spun 180° about the center, the cells mirror only in x, the 4 corner poses touch the walls for both alliances, the side-wall headings face the driver's left and right, "left" is the same side for corners, side walls and cells, each bumper picks the cell on its side, the robot's half has a band in the middle, and the pass target is on the robot's own half.
- `AimModeTest` (4): with no up cell picked it shoots at the robot's own half, on the up cell's half it shoots, on the other half it passes, and with passing off it does nothing there.
- `ShootingZoneTest` (5): a point well inside is in, a far one is out, an outline over the edge is in while its center is outside, each alliance and cell has a zone on that cell's half around its HIVE, and the zones are mirrored, not spun.
- `SeparatingAxisTest` (6): overlapping squares overlap and separated ones don't, touching counts, one shape inside the other overlaps, a diamond off a trapezoid's corner is apart though the bounding boxes overlap, and a triangle works too. The answer is the same in either order of the shapes and either winding.
- `AnglesTest` (3): wrapping into -180 to 180 works for negative angles too (Java's `%` keeps the sign), and a difference takes the short way around.
- `LookupTableTest` (5), `DriveCurveTest` (4), `DebouncerTest` (4): the tables interpolate in a straight line between rows and hold their end values past either end; the stick curve is zero inside the deadband, starts from zero just past it and gives full speed at full stick; the debouncer ignores a flicker shorter than its hold time and reads the hold time on every call.

## 8. Zenith and SimLoop

Zenith and SimLoop are not ours. Zenith is Horizon 36596's tool for writing an auto as a file and playing it on the robot. SimLoop is their headless simulator, which runs robot code on a laptop. We use both as libraries, at fixed versions (Zenith 0.1.2, SimLoop v0.2.0-alpha.2). What follows is our own work around them. None of it has run on the robot. The desktop run is now 207 tests, one of them skipped unless `-Dzenith.auto` is set (sections 1 to 7 count 199).

### A bridge that keeps our loop order and one mirror

A Zenith auto must behave like one of ours. `zenith/TeamZenithRobot` plays Zenith's commands on our `Robot`, so the named commands (`shoot`, `shootAll`, `flowerDown` and the rest) are our `RobotCommands`, with the same time limits. `zenith/ZenithAuto` keeps our loop order, `Scheduler.execute()` then `robot.update()`, so the follower updates once per loop. It also keeps our single mirror. File poses are centre-origin and for red. `ZenithFrame` shifts them by half the field, and `Alliance.fromRed` flips them once for blue. The start pose goes in already flipped, because flipping it a second time would put the robot on the wrong side. `TeamZenithRobotTest` checks the bridge.

### A link check that found a missing method

Zenith's library was built against a different Pedro than ours. We read its compiled code against Pedro 3.0.1 and checked that every method it calls exists. One does not: Zenith's marker runner calls `Follower.curveCompletion()`, which Pedro 3.0.1 lacks. Such a path would have failed in the middle of an auto. So `TeamZenithRobot` refuses a path step with markers when the auto is built, in INIT, and says to use a parallel step with the path as its deadline. The check is run again with each new Zenith version.

### The real robot code in a simulator

`RobotSim` runs our real `Robot` and `ZenithAuto` in SimLoop, with a simulated follower and simulated mechanisms: a rail plant, a flywheel plant, a Pinpoint and a Lynx module. Sim time drives Ivy's `waitMs`, `ElapsedTime` and `DriveRoute.NOW`, so a run is the same every time and takes about 10 s. The template auto gives: drive 1.78 s, shoot 1.02 s, 4 of 4 balls launched, on both alliances. The limits: an exact localizer, placeholder plant constants, no battery sag, no field contact, no coax hood. It has never been compared with the real robot. Its use is catching wrong poses, wrong command order and timeouts before a day at the field, not predicting a match time.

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

Some ideas came from two DECODE (2025-26) teams: [GNCE Ditto](https://github.com/GNCE/DECODEv2-Ditto) and [Meta-Infinity](https://github.com/Meta-Infinity/DecodePublicRelease). Ditto's links above point at their final commit (`c78b526`, June 30 2026), so they keep showing the code we read: the coax hood physics, the seed table, the hood's angle-to-servo mapping through a gear ratio, averaging the wheel's speed for the hood, the flywheel anticipation term and the shoot-on-the-move timing all come from there, with the changes each section names. Meta-Infinity's turret encoder setting (3.2 V at a full turn) is our starting value until ours is measured.

**For the Control Award portfolio** (Competition Manual 6.3.7, A201 and A202, TU04). This file is source material, not the portfolio. The portfolio says what each control part is, which game problem it solves and how it works, and judges look for parts that use sensor feedback. It has at most 15 pages of content plus a cover page, stays under 15 MB, shows only work from 2026-01-01 on, and needs no code. Judges don't click links or watch videos, so credits like the ones above go in words. AI tools are allowed if the portfolio credits them in a footnote or endnote. Parts of this code and of these notes were written with an AI coding assistant, so the portfolio must say so.
