package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.robot.RobotState;
import org.firstinspires.ftc.teamcode.robot.subsystems.HiveCamera;

/**
 * Shows what the upward Limelight sees of the HIVE, and sets its height rule. Moves nothing
 * and needs only the Limelight in the configuration. It runs in INIT too.
 *
 * Push the robot under one of our cells so its tags are listed (id, cluster, height).
 *   Square: that cell is UP right now. Remembers the height.
 *   Circle: that cell is DOWN right now (tip the HIVE by hand first). Remembers the height.
 * With both, HiveCamera.UP_ABOVE_HEIGHT_IN is set halfway between at once, and the screen
 * shows the line to copy into HiveCamera.java (a Panels value is lost at the next restart).
 * Because the rule is set from two heights read by this same camera, a wrong LENS_HEIGHT_IN
 * or a slightly tilted lens cancels out.
 * Then tip the HIVE a few times: "Up cell" must follow it, one tip counted each time.
 *
 * Cross: look at the other alliance's HIVE (only here; the saved alliance is not changed).
 * Triangle: forget the two heights.
 *
 * It opens the tune link (TuneLink), so the laptop can read and set HiveCamera's values and
 * stream "h" rows: alliance, up cell, tips, the cell in view, its height, then id:height per tag.
 */
@TeleOp(name = "Hive Camera Test", group = "Test")
public class HiveCameraTest extends LinearOpMode {
    private HiveCamera camera;
    private Alliance alliance;

    @Override
    public void runOpMode() {
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        camera = new HiveCamera(hardwareMap);
        alliance = RobotState.alliance != null ? RobotState.alliance : Alliance.BLUE;
        // The laptop reads the heights and sets HiveCamera's values live; test OpModes only.
        TuneLink link = new TuneLink("hive-camera").register(HiveCamera.class).start();
        link.addRowSource("h", new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                appendHiveRow(line);
            }
        });
        double upHeight = Double.NaN, downHeight = Double.NaN;
        String note = "";
        gamepad1.resetEdgeDetection();

        try {
            while (opModeInInit() || opModeIsActive()) {
                if (gamepad1.crossWasPressed()) alliance = alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
                camera.update(alliance);
                link.update();

                double height = camera.ownTagHeightIn(alliance);
                boolean square = gamepad1.squareWasPressed(), circle = gamepad1.circleWasPressed();
                if (square || circle) {
                    if (Double.isNaN(height)) note = "No tag of our HIVE in view: nothing remembered.";
                    else if (camera.looksLike3dIsOff()) note = "Full 3D is off in the pipeline: heights mean nothing yet.";
                    else if (square) upHeight = height;
                    else downHeight = height;
                    if (!Double.isNaN(height) && !camera.looksLike3dIsOff()) note = "";
                }
                if (gamepad1.triangleWasPressed()) {
                    upHeight = Double.NaN;
                    downHeight = Double.NaN;
                    note = "";
                }
                boolean both = !Double.isNaN(upHeight) && !Double.isNaN(downHeight);
                if (both && (square || circle)) {
                    if (upHeight - downHeight < 2 * HiveCamera.HEIGHT_BAND_IN + 1) {
                        note = "Up is not clearly above down: wrong button, or the same pose twice? Triangle to start over.";
                    } else {
                        HiveCamera.UP_ABOVE_HEIGHT_IN = (upHeight + downHeight) / 2;
                    }
                }

                screen.addData("Limelight", camera.deviceStatus());
                screen.addData("Tune link", link.status());
                screen.addData("Alliance", "%s (Cross switches)", alliance);
                screen.addData("Up cell", "%s, %d tips", camera.upCell() == null ? "not seen yet" : camera.upCell(), camera.tips());
                Cell under = camera.ownTagCell(alliance);
                screen.addData("In view", under == null ? "none of our tags (" + camera.status() + ")"
                        : String.format("%s cell, %.1f in high", under, height));
                for (int i = 0; i < camera.seenCount(); i++) {
                    screen.addData("Tag " + camera.seenId(i), "%s, %.1f in high",
                            HiveCamera.clusterName(camera.seenId(i)), camera.seenHeightIn(i));
                }
                if (camera.looksLike3dIsOff()) {
                    screen.addLine("Every height is the lens height: turn on Full 3D in the Limelight's AprilTag pipeline.");
                }
                screen.addData("Square = this cell is UP", Double.isNaN(upHeight) ? "-" : String.format("%.1f in", upHeight));
                screen.addData("Circle = this cell is DOWN", Double.isNaN(downHeight) ? "-" : String.format("%.1f in", downHeight));
                if (both && note.isEmpty()) {
                    screen.addLine(String.format("Set. Copy into HiveCamera.java: UP_ABOVE_HEIGHT_IN = %.1f;", HiveCamera.UP_ABOVE_HEIGHT_IN));
                } else {
                    screen.addData("Up above", "%.1f in, band %.1f (Panels page HiveCamera)",
                            HiveCamera.UP_ABOVE_HEIGHT_IN, HiveCamera.HEIGHT_BAND_IN);
                }
                if (!note.isEmpty()) screen.addLine(note);
                screen.update();
            }
        } finally {
            link.close();
            camera.stop();
        }
    }

    /** One "h" row for the laptop: alliance,upCell,tips,cellInView,heightIn, then id:height for every tag in view. */
    private void appendHiveRow(StringBuilder line) {
        Cell under = camera.ownTagCell(alliance);
        line.append(alliance).append(',').append(camera.upCell() == null ? "NONE" : camera.upCell().toString())
                .append(',').append(camera.tips()).append(',').append(under == null ? "NONE" : under.toString())
                .append(',').append(String.format(java.util.Locale.US, "%.2f", camera.ownTagHeightIn(alliance)));
        for (int i = 0; i < camera.seenCount(); i++) {
            line.append(',').append(camera.seenId(i)).append(':')
                    .append(String.format(java.util.Locale.US, "%.2f", camera.seenHeightIn(i)));
        }
    }
}
