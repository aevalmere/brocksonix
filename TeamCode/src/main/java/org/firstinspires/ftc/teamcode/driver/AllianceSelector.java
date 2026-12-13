package org.firstinspires.ftc.teamcode.driver;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotState;

import java.util.function.Supplier;

/**
 * Alliance picking for the init of every match OpMode, teleop and auto.
 * D-pad up on either gamepad switches red/blue, any time during init. Both
 * gamepads light up in the alliance color (PlayStation controllers).
 *
 * Right after auto the alliance is kept, so teleop starts already picked.
 * Otherwise it starts at RobotState.DEFAULT_ALLIANCE (blue), and the screen
 * says "(default)" until someone switches it, so a red match isn't run as blue.
 * Switching alliance drops the pose saved by auto, since it is in the other
 * alliance's frame: relocalize in a corner instead.
 *
 * AUTO (the autos turn it on with fromTags): the alliance is picked from the HIVE AprilTags
 * the Limelight sees in init, since the four tag clusters are unique to one alliance's
 * cells (HiveCamera.allianceSeen, AllianceVote). Until a tag is seen it stays as it was
 * (blue by default, or kept from the last match OpMode), and the screen says so. D-pad up
 * still switches by hand, and that turns AUTO off for the rest of this init.
 */
public class AllianceSelector {
    private final Gamepad gamepad1, gamepad2;
    private Alliance shown = null;
    /** Where the alliance came from, for the init screen: "default" or "kept from auto". Empty once switched. */
    private String source;
    /** AUTO: what the HIVE tags say, or null while the selector is manual-only. */
    private Supplier<Alliance> tagsSay = null;
    private final AllianceVote vote = new AllianceVote();
    private final ElapsedTime clock = new ElapsedTime();
    private boolean auto = false;
    private boolean pickedFromTags = false;

    public AllianceSelector(Gamepad gamepad1, Gamepad gamepad2) {
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
        RobotState.forgetIfStale();
        source = RobotState.recentPose() != null ? "kept from auto" : "default";
        light(gamepad1);
        light(gamepad2);
        shown = RobotState.alliance;
    }

    /** Turns AUTO on: the alliance follows the HIVE tags this supplier reports (null: none seen) until D-pad up. */
    public AllianceSelector fromTags(Supplier<Alliance> tagsSay) {
        this.tagsSay = tagsSay;
        auto = tagsSay != null;
        pickedFromTags = false;
        return this;
    }

    /** Call once per init loop. */
    public void update(Telemetry telemetry) {
        if (gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) {
            RobotState.setAlliance(RobotState.alliance == null ? Alliance.RED : RobotState.alliance.other());
            source = "set by hand";
            auto = false;
        } else if (auto) {
            Alliance picked = vote.update(tagsSay.get(), clock.milliseconds());
            if (picked != null) {
                if (picked != RobotState.alliance) RobotState.setAlliance(picked);
                pickedFromTags = true;
            }
            source = pickedFromTags ? "AUTO, from the HIVE tags" : "AUTO, no HIVE tag seen yet";
        }
        if (RobotState.alliance != shown) {
            light(gamepad1);
            light(gamepad2);
            shown = RobotState.alliance;
        }
        String name = RobotState.alliance == null ? "NOT PICKED" : RobotState.alliance.name();
        telemetry.addData("Alliance", "%s%s - D-pad up to set it by hand", name, source.isEmpty() ? "" : " (" + source + ")");
    }

    private static void light(Gamepad pad) {
        if (RobotState.alliance == Alliance.RED) pad.setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
        else if (RobotState.alliance == Alliance.BLUE) pad.setLedColor(0, 0, 1, Gamepad.LED_DURATION_CONTINUOUS);
        else pad.setLedColor(1, 1, 1, Gamepad.LED_DURATION_CONTINUOUS);
    }
}
