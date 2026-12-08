package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

// Our tuner list. The Pedro tuning menu finds every static, no-arg @Tuner method
// that returns Procedure in any class under org.firstinspires.ftc.teamcode.
// Tuning.java is upstream's empty class, so we keep our list here instead.
public class TeamTuning {
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    // Run it after the Mecanum and Pinpoint tuner output is pasted into Constants.
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }

    // Pedro's tests (Localization, Line, Curve, Hold, ...), using the tuned Constants.
    @Tuner
    public static Procedure tests() {
        // The drivetrain is built before Foresight, so reading the battery there sets the blend.
        return new Tests(
                hardwareMap -> {
                    Constants.readBattery(hardwareMap);
                    return new Mecanum(hardwareMap, Constants.drivetrainConfig);
                },
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                () -> new Foresight(Constants.foresightConfig()));
    }

    // TODO(13): Add DriveModelTuner the same way as ForesightTuner (code below). It measures the numbers agateflow/DriveModel needs.
    //   import org.firstinspires.ftc.teamcode.pedro.procedures.DriveModelTuner;
    //   @Tuner
    //   public static Procedure driveModelTuner() {
    //       return new DriveModelTuner(
    //               hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
    //               hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    //   }
}
