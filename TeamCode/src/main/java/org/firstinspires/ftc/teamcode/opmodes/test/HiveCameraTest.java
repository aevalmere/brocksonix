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
 * Shows what the upward Limelight sees of the HIVE, and tries its rule. Moves nothing and
 * needs only the Limelight in the configuration. It runs in INIT too.
 *
 * The rule: a cell whose tags are seen is up. A down cell's tags are never decoded, so not
 * seeing a cell only means "down" when we know the camera is under it.
 *   Hold Square: the camera is under the FAR cell. Held for HiveCamera.LOOK_MS without
 *     seeing it, the FAR cell is called down (AUDIENCE up). Auto's lookForFarCell does this.
 *   Hold Circle: the same for the AUDIENCE cell.
 * Then tip the HIVE a few times: "Up cell" must follow it, one tip counted each time.
 *
 * Cross: look at the other alliance's HIVE (only here; the saved alliance is not changed).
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
        // The laptop reads the camera and sets HiveCamera's values live; test OpModes only.
        TuneLink link = new TuneLink("hive-camera").register(HiveCamera.class).start();
        link.addRowSource("h", new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                appendHiveRow(line);
            }
        });
        String note = "";
        gamepad1.resetEdgeDetection();

        try {
            while (opModeInInit() || opModeIsActive()) {
                if (gamepad1.crossWasPressed()) alliance = alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
                camera.update(alliance);
                link.update();

                if (gamepad1.squareWasPressed()) camera.lookingAt(Cell.FAR);
                if (gamepad1.circleWasPressed()) camera.lookingAt(Cell.AUDIENCE);
                Cell looking = gamepad1.square ? Cell.FAR : gamepad1.circle ? Cell.AUDIENCE : null;
                if (looking != null && !camera.sees(looking) && camera.inferDown(looking)) {
                    note = looking + " not seen for " + (int) HiveCamera.LOOK_MS + " ms: called down.";
                }

                screen.addData("Limelight", camera.deviceStatus());
                screen.addData("Tune link", link.status());
                screen.addData("Alliance", "%s (Cross switches)", alliance);
                screen.addData("Up cell", "%s, %d tips", camera.upCell() == null ? "not known yet"
                        : camera.upCell() + (camera.upCellInferred() ? " (inferred)" : " (seen)"), camera.tips());
                for (Cell cell : Cell.values()) {
                    screen.addData(cell + " cell", camera.sees(cell) ? "SEEN (up)"
                            : String.format("not seen for %.0f ms", camera.unseenForMs(cell)));
                }
                for (int i = 0; i < camera.seenCount(); i++) {
                    screen.addData("Tag " + camera.seenId(i), "%s, %.1f in high",
                            HiveCamera.clusterName(camera.seenId(i)), camera.seenHeightIn(i));
                }
                screen.addLine("Hold Square under the FAR cell, Circle under the AUDIENCE cell: unseen that long = down.");
                if (looking != null) {
                    screen.addData("Looking at", "%s, %.0f / %.0f ms", looking,
                            Math.min(camera.unseenForMs(looking), HiveCamera.LOOK_MS), HiveCamera.LOOK_MS);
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
