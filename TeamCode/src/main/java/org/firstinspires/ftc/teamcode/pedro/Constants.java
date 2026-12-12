package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    // TODO(2): Robot forward (heading 0) must be the intake end. Corner poses and aiming depend on it.
    // TODO(2): Run the Pedro Tests procedure (Localization, Line, Curve).

    // Starting values, so Drive Test runs before any tuning. The MecanumTuner output (drivetrainConfig)
    // and the PinpointTuner output (localizerConfig) replace these two as printed.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    // Pod offsets are the CAD values in ROBOT.md. PinpointTuner (Dec 2026, turned by hand) matched
    // them within 0.2 in. on one axis per run, and both directions; hand drift spoiled the other axis.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(2.54);
        c.yPodOffset.set(-1.55);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Three ForesightTuner runs, blended by the battery voltage at init (ForesightTune.between,
    // between the two tunes on either side of that voltage).
    // To retune one, run the tuner, write down the resting voltage just before it, and copy each
    // printed number into the field ForesightTune names for it.

    /** First ForesightTuner run (Dec 2026), on a tired battery: 11.8 V at rest right after the run. */
    public static final ForesightTune LOW_BATTERY = new ForesightTune(11.8);
    static {
        LOW_BATTERY.primaryForwardP = 0.32121414434535966;
        LOW_BATTERY.secondaryForwardP = 0.1186800433355981;
        LOW_BATTERY.primaryStrafeP = 0.5017986339304008;
        LOW_BATTERY.secondaryStrafeP = 0.18540118693084015;
        LOW_BATTERY.coastF = 0.01196551274440892;
        LOW_BATTERY.brakeF = 0.010170685832747581;
        LOW_BATTERY.headingP = 3.6640208880219642;
        LOW_BATTERY.headingBrakeA = 0.05113449033946803;
        LOW_BATTERY.headingBrakeB = 0.004787157994394496;
        LOW_BATTERY.linearBrakeForward = 0.10444003605166899;
        LOW_BATTERY.linearBrakeStrafe = 0.09281640267162679;
        LOW_BATTERY.quadraticBrakeForward = 0.0012727550974722765;
        LOW_BATTERY.quadraticBrakeStrafe = 0.001034508100492953;
        LOW_BATTERY.maxForwardVelocity = 80.53503440471346;
        LOW_BATTERY.maxStrafeVelocity = 66.97963755501421;
        LOW_BATTERY.naturalForwardDeceleration = 40.30894383795268;
        LOW_BATTERY.naturalStrafeDeceleration = 67.84941186064292;
    }

    /** Second ForesightTuner run (Dec 2026), on a charged battery: 12.8 V. */
    public static final ForesightTune FULL_BATTERY = new ForesightTune(12.8);
    static {
        FULL_BATTERY.primaryForwardP = 0.2840726831939422;
        FULL_BATTERY.secondaryForwardP = 0.10495726587826931;
        FULL_BATTERY.primaryStrafeP = 0.37121027249772276;
        FULL_BATTERY.secondaryStrafeP = 0.13715227676674802;
        FULL_BATTERY.coastF = 0.010905829266251062;
        FULL_BATTERY.brakeF = 0.009269954876313402;
        FULL_BATTERY.headingP = 3.1362836620365395;
        FULL_BATTERY.headingBrakeA = 0.05785022849583984;
        FULL_BATTERY.headingBrakeB = 0.003593916019788918;
        FULL_BATTERY.linearBrakeForward = 0.10957014686420836;
        FULL_BATTERY.linearBrakeStrafe = 0.050592499855256226;
        FULL_BATTERY.quadraticBrakeForward = 0.0011321143427792822;
        FULL_BATTERY.quadraticBrakeStrafe = 0.001839713767185515;
        FULL_BATTERY.maxForwardVelocity = 88.04688356319038;
        FULL_BATTERY.maxStrafeVelocity = 71.70978257011697;
        FULL_BATTERY.naturalForwardDeceleration = 35.13700863400495;
        FULL_BATTERY.naturalStrafeDeceleration = 65.51209547490147;
    }

    /**
     * Third ForesightTuner run (Dec 10 2026), on a battery fresh off the charger: 13.6 V. Before it,
     * a fresh battery drove on the 12.8 V numbers and overshot its stops.
     */
    public static final ForesightTune FRESH_BATTERY = new ForesightTune(13.6);
    static {
        FRESH_BATTERY.primaryForwardP = 0.3197576232080221;
        FRESH_BATTERY.secondaryForwardP = 0.11814189769431345;
        FRESH_BATTERY.primaryStrafeP = 0.4990647060915528;
        FRESH_BATTERY.secondaryStrafeP = 0.18439107364628313;
        FRESH_BATTERY.coastF = 0.009849601567980681;
        FRESH_BATTERY.brakeF = 0.008372161332783578;
        FRESH_BATTERY.headingP = 3.1205200159421285;
        FRESH_BATTERY.headingBrakeA = 0.04235697979129346;
        FRESH_BATTERY.headingBrakeB = 0.005587907798382404;
        FRESH_BATTERY.linearBrakeForward = 0.14113951038965847;
        FRESH_BATTERY.linearBrakeStrafe = 0.07843480405303747;
        FRESH_BATTERY.quadraticBrakeForward = 8.565880153942829E-4;
        FRESH_BATTERY.quadraticBrakeStrafe = 0.0017328718451552416;
        FRESH_BATTERY.maxForwardVelocity = 91.01390097781004;
        FRESH_BATTERY.maxStrafeVelocity = 73.31162040940657;
        FRESH_BATTERY.naturalForwardDeceleration = 32.02449796325098;
        FRESH_BATTERY.naturalStrafeDeceleration = 63.74308485638756;
    }

    /** Resting battery voltage, read by readBattery() before anything moves. NaN until then. */
    private static double batteryVolts = Double.NaN;

    /** Reads the battery voltage that foresightConfig() blends the tunes by. create() calls it. */
    public static double readBattery(HardwareMap h) {
        batteryVolts = h.voltageSensor.iterator().next().getVoltage();
        return batteryVolts;
    }

    /** The voltage the last foresightConfig() was blended for (NaN before readBattery()). */
    public static double batteryVolts() {
        return batteryVolts;
    }

    // A method, not a field, so every Follower gets a new config: while a path runs, its speed limit
    // is written into the config, and if an OpMode stopped mid-path a shared config would keep that
    // limit until the app restarts.
    public static ForesightConfig foresightConfig() {
        // Above the 12.8 V tune: between it and the fresh one. Otherwise (and with no reading) the lower pair.
        if (batteryVolts > FULL_BATTERY.volts) {
            return ForesightTune.between(FULL_BATTERY, FRESH_BATTERY, batteryVolts).toConfig();
        }
        return ForesightTune.between(LOW_BATTERY, FULL_BATTERY, batteryVolts).toConfig();
    }

    public static Follower create(HardwareMap h) {
        readBattery(h);
        // GuardedLocalizer (ours) drops impossible Pinpoint frames, like a (0, 0, 0) after a stall.
        return new Follower(new GuardedLocalizer(new PinpointLocalizer(h, localizerConfig)), new Mecanum(h, drivetrainConfig), new Foresight(foresightConfig()));
    }
}
