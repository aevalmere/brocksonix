package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;
import org.junit.Test;

/**
 * Robot.quiet on a whole Robot (RobotSim's fakes): after the last shot, and while parking, the wheel
 * and both transfer motors are off and the intake still runs.
 */
public class QuietStateSimTest {
    private static Robot robot(RobotSim sim) {
        return new Robot(sim.hardwareMap, SimFollower.create(sim.hardwareMap));
    }

    private static double power(RobotSim sim, String motor) {
        return sim.hardwareMap.get(DcMotor.class, motor).getPower();
    }

    @Test
    public void quietTurnsTheWheelAndBothTransfersOffAndKeepsTheIntake() {
        RobotSim sim = new RobotSim();
        Robot robot = robot(sim);
        robot.quiet = true;
        robot.update();
        assertEquals(0, robot.shooter.effectiveTargetRpm(), 1e-9);
        assertEquals(0, power(sim, HardwareNames.TRANSFER_MOTOR), 1e-9);
        assertEquals(0, power(sim, HardwareNames.TRANSFER_2_MOTOR), 1e-9);
        assertTrue("the intake still collects", Math.abs(power(sim, HardwareNames.INTAKE_MOTOR)) > 0.05);
        assertFalse(robot.isAimed());
    }

    @Test
    public void quietBeatsAHeldShootButton() {
        RobotSim sim = new RobotSim();
        Robot robot = robot(sim);
        robot.quiet = true;
        robot.shootHeld = true;
        robot.update();
        assertFalse(robot.isFeeding());
        assertEquals(0, power(sim, HardwareNames.TRANSFER_2_MOTOR), 1e-9);
    }

    @Test
    public void notQuietTheWheelSpinsAndTransfer2IdlesBackward() {
        RobotSim sim = new RobotSim();
        Robot robot = robot(sim);
        robot.update();
        assertTrue(robot.shooter.effectiveTargetRpm() > 0);
        assertTrue("transfer2 idles backward", power(sim, HardwareNames.TRANSFER_2_MOTOR) != 0);
    }
}
