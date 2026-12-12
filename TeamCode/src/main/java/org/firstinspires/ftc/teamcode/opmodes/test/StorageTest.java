package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.BulkReads;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Storage;
import org.firstinspires.ftc.teamcode.robot.subsystems.Transfer;

/**
 * Checks the break beams and the ball count. Block each beam by hand first,
 * then run the rail and feed real balls in. From Start transfer2 runs backward
 * (Transfer.TRANSFER2_IDLE_POWER) the whole time, so balls stack up at slot 1 like in a match.
 *
 * Cross: rail collect on/off. Circle (hold): reverse.
 */
@TeleOp(name = "Storage Test", group = "Test")
public class StorageTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        BulkReads bulkReads = new BulkReads(hardwareMap);
        Storage storage = new Storage(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        TestPose testPose = new TestPose(hardwareMap, gamepad1, gamepad2);
        boolean collecting = false;

        waitForStart();
        // "WasPressed" remembers presses made during init, which would fire on the first loop.
        gamepad1.resetEdgeDetection();
        testPose.start();
        while (opModeIsActive()) {
            bulkReads.clear();
            storage.update();
            testPose.update();

            if (gamepad1.crossWasPressed()) collecting = !collecting;
            if (gamepad1.circle) {
                intake.reverse();
                transfer.reverse();
            } else if (collecting) {
                intake.collect(storage.slot1Occupied(), storage.isFull());
                transfer.collect(storage.slot1Occupied());
            } else {
                intake.stop();
                transfer.stop();
            }

            screen.addData("Collecting (Cross)", collecting);
            storage.addTelemetry(screen);
            intake.addTelemetry(screen);
            transfer.addTelemetry(screen);
            testPose.addTelemetry(screen);
            screen.update();
        }
    }
}
