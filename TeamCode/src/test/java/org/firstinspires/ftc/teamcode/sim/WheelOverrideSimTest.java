package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.junit.Test;

/**
 * Remote Tune's wheel seam on a whole Robot (RobotSim's fakes, no SimLoop world): what
 * Robot.update() sends the shooter motor while the laptop has the wheel, and that it hands the
 * wheel back. The pose stays untrusted, so nothing here is saved to RobotState.
 */
public class WheelOverrideSimTest {
    private static Robot robot(RobotSim sim) {
        return new Robot(sim.hardwareMap, SimFollower.create(sim.hardwareMap));
    }

    @Test
    public void openLoopSendsThePowerAndNothingIsAimed() {
        RobotSim sim = new RobotSim();
        Robot robot = robot(sim);
        robot.wheelOverride = Robot.WheelOverride.POWER;
        robot.wheelOverridePower = 0.5;
        robot.update();
        assertEquals(0.5, Math.abs(sim.shooter.getPower()), 1e-9);
        assertFalse(robot.isAimed());
        assertFalse(robot.wheelReady());
        assertFalse(robot.isFeeding());
    }

    @Test
    public void closedLoopTargetIsExactUnderATrim() {
        RobotSim sim = new RobotSim();
        Robot robot = robot(sim);
        robot.shooter.setTrim(120);
        robot.update();
        double own = robot.shooter.effectiveTargetRpm();
        robot.wheelOverride = Robot.WheelOverride.TARGET;
        robot.wheelOverrideRpm = 3000;
        robot.update();
        assertEquals(3000, robot.shooter.effectiveTargetRpm(), 1e-9);

        robot.wheelOverrideRpm = 0;
        robot.update();
        assertEquals(0, robot.shooter.effectiveTargetRpm(), 1e-9);

        // Released: Robot's own wheel logic again (the robot hasn't moved, so the same target as before).
        robot.wheelOverride = Robot.WheelOverride.NONE;
        robot.update();
        assertEquals(own, robot.shooter.effectiveTargetRpm(), 1e-9);
    }

    @Test
    public void aWheelThatNeverTurnsIsTurnedOff() throws InterruptedException {
        RobotSim sim = new RobotSim();
        Robot robot = robot(sim);
        robot.wheelOverride = Robot.WheelOverride.POWER;
        robot.wheelOverridePower = 0.6;
        // The world never steps, so the encoder reads 0 RPM: a dead encoder as far as Robot can tell.
        long end = System.nanoTime() + (long) ((Robot.WHEEL_CHECK_SEC + 0.4) * 1e9);
        while (System.nanoTime() < end && robot.wheelOverrideProblem == null) {
            robot.update();
            Thread.sleep(20);
        }
        // Off, not handed back: Robot's own closed loop on an encoder reading 0 would push full power.
        assertNotNull(robot.wheelOverrideProblem);
        assertEquals(Robot.WheelOverride.TARGET, robot.wheelOverride);
        assertEquals(0, robot.wheelOverrideRpm, 0);
        robot.update();
        assertEquals(0, robot.shooter.effectiveTargetRpm(), 1e-9);
        assertEquals(0, sim.shooter.getPower(), 1e-9);
    }

    @Test
    public void stopHandsTheWheelBack() {
        RobotSim sim = new RobotSim();
        Robot robot = robot(sim);
        robot.wheelOverride = Robot.WheelOverride.POWER;
        robot.wheelOverridePower = 0.4;
        robot.update();
        robot.stop();
        assertEquals(Robot.WheelOverride.NONE, robot.wheelOverride);
        assertNull(robot.wheelOverrideProblem);
        assertEquals(0, sim.shooter.getPower(), 0);
    }
}
