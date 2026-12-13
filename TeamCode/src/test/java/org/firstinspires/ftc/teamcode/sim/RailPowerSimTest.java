package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Transfer;
import org.junit.Test;

/**
 * Two rail features on RobotSim's fakes: the compression pulse when storage turns full
 * (Robot.COMPRESS_*), and transfer2 held at an RPM by its closed loop (Transfer.T2_*).
 */
public class RailPowerSimTest {
    // The fake motor turns 6000 RPM per unit power with no friction, so the loop gets its own numbers,
    // not the real robot's tuned ones (those change with every autotune).
    private double oldKf, oldKv, oldKp, oldKi, oldRpm;

    @org.junit.Before
    public void fakePlantGains() {
        oldKf = Transfer.T2_KF; oldKv = Transfer.T2_KV; oldKp = Transfer.T2_KP; oldKi = Transfer.T2_KI; oldRpm = Transfer.T2_SHOOT_RPM;
        Transfer.T2_KF = 0.03; Transfer.T2_KV = 0.0002; Transfer.T2_KP = 0.0008; Transfer.T2_KI = 0; Transfer.T2_SHOOT_RPM = 4000;
    }

    @org.junit.After
    public void putGainsBack() {
        Transfer.T2_KF = oldKf; Transfer.T2_KV = oldKv; Transfer.T2_KP = oldKp; Transfer.T2_KI = oldKi; Transfer.T2_SHOOT_RPM = oldRpm;
    }

    private static double power(RobotSim sim, String motor) {
        return sim.hardwareMap.get(DcMotor.class, motor).getPower();
    }

    @Test
    public void fullStorageStartsACompressionPulseThenCollectingResumes() throws InterruptedException {
        RobotSim sim = new RobotSim();
        sim.preload(4);
        Robot robot = new Robot(sim.hardwareMap, SimFollower.create(sim.hardwareMap));
        boolean pulsed = false;
        long end = System.nanoTime() + (long) 3e9;
        while (System.nanoTime() < end && !pulsed) {
            robot.update();
            sim.step(0.02);
            if (robot.storage.isFull()) {
                pulsed = true;
                // The code writes REVERSED flags into the motor sign, so compare through them.
                assertEquals(Intake.REVERSED ? -Robot.COMPRESS_INTAKE_POWER : Robot.COMPRESS_INTAKE_POWER,
                        power(sim, HardwareNames.INTAKE_MOTOR), 1e-6);
                assertEquals(Transfer.REVERSED ? -Robot.COMPRESS_TRANSFER_POWER : Robot.COMPRESS_TRANSFER_POWER,
                        power(sim, HardwareNames.TRANSFER_MOTOR), 1e-6);
                assertEquals(Transfer.REVERSED_2 ? -Robot.COMPRESS_TRANSFER2_POWER : Robot.COMPRESS_TRANSFER2_POWER,
                        power(sim, HardwareNames.TRANSFER_2_MOTOR), 1e-6);
            }
            Thread.sleep(10);
        }
        assertTrue("storage never read full", pulsed);
        // After COMPRESS_MS the intake is back to its normal full-storage 0.
        Thread.sleep((long) Robot.COMPRESS_MS + 50);
        robot.update();
        assertEquals(0, power(sim, HardwareNames.INTAKE_MOTOR), 1e-9);
    }

    @Test
    public void compressionCanBeTurnedOff() throws InterruptedException {
        boolean was = Robot.COMPRESS_ON;
        Robot.COMPRESS_ON = false;
        try {
            RobotSim sim = new RobotSim();
            sim.preload(4);
            Robot robot = new Robot(sim.hardwareMap, SimFollower.create(sim.hardwareMap));
            long end = System.nanoTime() + (long) 3e9;
            while (System.nanoTime() < end && !robot.storage.isFull()) {
                robot.update();
                sim.step(0.02);
                Thread.sleep(10);
            }
            assertTrue(robot.storage.isFull());
            assertEquals(0, power(sim, HardwareNames.INTAKE_MOTOR), 1e-9);
        } finally {
            Robot.COMPRESS_ON = was;
        }
    }

    @Test
    public void transfer2ClosedLoopReachesItsTarget() throws InterruptedException {
        RobotSim sim = new RobotSim();
        Transfer transfer = new Transfer(sim.hardwareMap);
        for (int i = 0; i < 250; i++) {
            transfer.setTestRpm(0);
            // RobotSim.step leaves the rail motors to the world, which this test has none of.
            sim.transfer2.update(0.02);
            sim.step(0.02);
            Thread.sleep(2);
        }
        assertEquals(Transfer.T2_SHOOT_RPM, transfer.rpm2(), 250);
        // Open loop again: the closed loop lets go and the idle backward power takes over.
        transfer.stop();
        assertEquals(Transfer.REVERSED_2 ? -Transfer.TRANSFER2_IDLE_POWER : Transfer.TRANSFER2_IDLE_POWER,
                power(sim, HardwareNames.TRANSFER_2_MOTOR), 1e-9);
    }

    @Test
    public void closedLoopFeedWaitsForSpeedThenFeeds() throws InterruptedException {
        boolean was = Transfer.T2_CLOSED_LOOP;
        Transfer.T2_CLOSED_LOOP = true;
        try {
            RobotSim sim = new RobotSim();
            Transfer transfer = new Transfer(sim.hardwareMap);
            transfer.feed(0.6);
            // At rest, not up to speed: the transfer waits.
            assertEquals(0, power(sim, HardwareNames.TRANSFER_MOTOR), 1e-9);
            for (int i = 0; i < 250; i++) {
                transfer.feed(0.6);
                sim.transfer2.update(0.02);
                sim.step(0.02);
                Thread.sleep(2);
            }
            transfer.feed(0.6);
            assertEquals(Transfer.REVERSED ? -0.6 : 0.6, power(sim, HardwareNames.TRANSFER_MOTOR), 1e-9);
        } finally {
            Transfer.T2_CLOSED_LOOP = was;
        }
    }

    @Test
    public void railOverrideSetsThePowersAndNothingFires() throws InterruptedException {
        RobotSim sim = new RobotSim();
        sim.preload(4);
        Robot robot = new Robot(sim.hardwareMap, SimFollower.create(sim.hardwareMap));
        robot.shootHeld = true;
        robot.railOverride = Robot.RailOverride.ON;
        robot.railIntakePower = 0.5;
        robot.railTransferPower = 0.4;
        robot.railTransfer2Power = 0.3;
        for (int i = 0; i < 5; i++) {
            robot.update();
            sim.step(0.02);
            Thread.sleep(5);
        }
        assertEquals(Intake.REVERSED ? -0.5 : 0.5, power(sim, HardwareNames.INTAKE_MOTOR), 1e-6);
        assertEquals(Transfer.REVERSED ? -0.4 : 0.4, power(sim, HardwareNames.TRANSFER_MOTOR), 1e-6);
        assertEquals(Transfer.REVERSED_2 ? -0.3 : 0.3, power(sim, HardwareNames.TRANSFER_2_MOTOR), 1e-6);
        assertTrue("nothing may feed while the laptop has the rail", !robot.isFeeding());
        robot.stop();
        assertEquals(Robot.RailOverride.NONE, robot.railOverride);
    }

    @Test
    public void railStallGuardZeroesTheRail() throws InterruptedException {
        double was = Robot.RAIL_STALL_SEC;
        Robot.RAIL_STALL_SEC = 0.1;
        try {
            RobotSim sim = new RobotSim();
            Robot robot = new Robot(sim.hardwareMap, SimFollower.create(sim.hardwareMap));
            robot.railOverride = Robot.RailOverride.ON;
            robot.railIntakePower = 1;
            robot.railTransfer2Power = 0.8;
            // The fake rail motors never turn here, so transfer2 pushed at 0.8 reads 0 RPM: a jam.
            for (int i = 0; i < 30 && robot.railOverrideProblem == null; i++) {
                robot.update();
                sim.step(0.02);
                Thread.sleep(10);
            }
            assertTrue("the stall guard never fired", robot.railOverrideProblem != null);
            robot.update();
            assertEquals(0, power(sim, HardwareNames.TRANSFER_2_MOTOR), 1e-9);
            assertEquals(0, power(sim, HardwareNames.INTAKE_MOTOR), 1e-9);
        } finally {
            Robot.RAIL_STALL_SEC = was;
        }
    }
}
