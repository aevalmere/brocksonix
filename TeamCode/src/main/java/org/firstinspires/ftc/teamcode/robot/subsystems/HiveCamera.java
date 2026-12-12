package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;

import java.util.List;

/**
 * The Limelight 3A, looking straight up, tells which of our HIVE's two cells is up.
 *
 * Each cell has 4 AprilTags on its underside, facing down. The HIVE is a seesaw on a pivot
 * 43.95 in. above the tiles: the up cell's tags are above the pivot, the down cell's below.
 * The camera looks up, so a tag's distance along the lens axis is its height above the lens.
 * One visible tag of ours is enough: above the pivot, its cell is up; below, the other one is.
 * Tags within HEIGHT_BAND_IN of the pivot (the HIVE mid-tip) don't count.
 *
 * The answer must stay the same for CONFIRM_MS before upCell() changes, and it is kept while
 * no tag is seen (the robot is not always under the HIVE). Each change after the first
 * answer counts as a tip (tips()).
 *
 * Limelight setup (its web page, once): an AprilTag pipeline in slot PIPELINE, family 36h11,
 * tag size 82.55 mm (the default 101.6 is wrong for this game), "Full 3D" on. Without
 * Full 3D every height reads 0 and nothing is decided.
 *
 * The Limelight is optional: missing from the configuration, this reports nothing and the
 * rest of the robot runs as before. Never use these tags to set the robot's pose: they move.
 */
@Configurable
public class HiveCamera {
    public static boolean ON = true;
    /** The Limelight pipeline slot (0 to 9) with the AprilTag pipeline. */
    public static int PIPELINE = 0;
    /** Tiles to the lens, in inches. Rough is fine: Hive Camera Test sets the rule from heights read with this same number. */
    public static double LENS_HEIGHT_IN = 10;
    // TODO(8): In Hive Camera Test, press Square under a cell that is up and Circle under it when it is down. Copy the number it shows.
    /** A tag higher than this above the tiles is on the up cell. Starts at the pivot's height. */
    public static double UP_ABOVE_HEIGHT_IN = 43.95;
    /** Tags this close to UP_ABOVE_HEIGHT_IN are not counted, in inches. */
    public static double HEIGHT_BAND_IN = 2;
    // TODO(8): Raise if the up cell flickers while the HIVE swings, lower if a tip shows late.
    public static double CONFIRM_MS = 150;
    /** A camera frame older than this is ignored, ms. */
    public static double MAX_AGE_MS = 250;

    /** Tag ids from the SDK's BIOBUZZ library: "RED SCORING" 30-33, "RED AUDIENCE" 34-37, "BLUE AUDIENCE" 38-41, "BLUE SCORING" 42-45. */
    static final int FIRST_ID = 30, LAST_ID = 45;
    private static final int MAX_TAGS = 16;

    private final Limelight3A limelight;
    private final ElapsedTime clock = new ElapsedTime();
    private int pipelineSent = -1;

    // What the last fresh frame showed, for telemetry and Hive Camera Test.
    private final int[] seenIds = new int[MAX_TAGS];
    private final double[] seenHeights = new double[MAX_TAGS];
    private int seenCount = 0;
    private boolean fresh = false;

    private Cell upCell = null;
    private Cell candidate = null;
    private double candidateSinceMs = 0;
    private int tips = 0;
    private double lastChangeMs = Double.NaN;
    private boolean changed = false;

    /** Starts the Limelight if it is in the configuration. It only reads, so INIT is fine. */
    public HiveCamera(HardwareMap hardwareMap) {
        this(hardwareMap.tryGet(Limelight3A.class, HardwareNames.LIMELIGHT));
    }

    /** For the desktop tests: null is a robot without the Limelight. */
    HiveCamera(Limelight3A limelight) {
        this.limelight = limelight;
        if (limelight == null) return;
        limelight.setPollRateHz(50);
        limelight.start();
    }

    /** Call once per loop. Reads the newest frame the Limelight's own thread fetched, so it doesn't wait. */
    public void update(Alliance alliance) {
        changed = false;
        fresh = false;
        seenCount = 0;
        if (limelight == null || !ON) return;
        if (pipelineSent != PIPELINE) {
            limelight.pipelineSwitch(PIPELINE);
            pipelineSent = PIPELINE;
        }
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_AGE_MS) return;
        fresh = true;

        Cell answer = null;
        boolean disagree = false;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        for (int i = 0; i < tags.size() && seenCount < MAX_TAGS; i++) {
            LLResultTypes.FiducialResult tag = tags.get(i);
            Pose3D inCamera = tag.getTargetPoseCameraSpace();
            if (inCamera == null) continue;
            // Camera space: z runs out of the lens, so with the lens up it is the height above it.
            double height = LENS_HEIGHT_IN + inCamera.getPosition().toUnit(DistanceUnit.INCH).z;
            seenIds[seenCount] = tag.getFiducialId();
            seenHeights[seenCount] = height;
            seenCount++;
            Cell vote = vote(cellOf(alliance, tag.getFiducialId()), height);
            if (vote == null) continue;
            if (answer != null && answer != vote) disagree = true;
            answer = vote;
        }
        accept(disagree ? null : answer, clock.milliseconds());
    }

    /** Which of our cells a tag is under, or null for the other alliance's tags and any other id. */
    static Cell cellOf(Alliance alliance, int id) {
        if (alliance == null || id < FIRST_ID || id > LAST_ID) return null;
        int cluster = (id - FIRST_ID) / 4; // 0 red far, 1 red audience, 2 blue audience, 3 blue far
        boolean red = cluster < 2;
        if (red != (alliance == Alliance.RED)) return null;
        return cluster == 0 || cluster == 3 ? Cell.FAR : Cell.AUDIENCE;
    }

    /** The SDK's name for a tag's cluster, for the test screen. */
    public static String clusterName(int id) {
        if (id < FIRST_ID || id > LAST_ID) return "not a HIVE tag";
        String[] names = {"RED SCORING (far)", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING (far)"};
        return names[(id - FIRST_ID) / 4];
    }

    /** The up cell one tag says: its own cell when the tag is high, the other when low, null in between. */
    static Cell vote(Cell tagCell, double heightIn) {
        if (tagCell == null || Double.isNaN(heightIn)) return null;
        if (heightIn > UP_ABOVE_HEIGHT_IN + HEIGHT_BAND_IN) return tagCell;
        if (heightIn < UP_ABOVE_HEIGHT_IN - HEIGHT_BAND_IN) return other(tagCell);
        return null;
    }

    static Cell other(Cell cell) {
        return cell == Cell.FAR ? Cell.AUDIENCE : Cell.FAR;
    }

    /** One frame's answer (null: nothing decided). A new answer must hold for CONFIRM_MS to become the up cell. */
    void accept(Cell answer, double nowMs) {
        if (answer == null || answer == upCell) {
            candidate = null;
            return;
        }
        if (answer != candidate) {
            candidate = answer;
            candidateSinceMs = nowMs;
        }
        if (nowMs - candidateSinceMs < CONFIRM_MS) return;
        if (upCell != null) tips++;
        upCell = answer;
        candidate = null;
        lastChangeMs = nowMs;
        changed = true;
    }

    /** The cell the camera last saw up, or null if it has not seen one yet. Kept while no tag is in view. */
    public Cell upCell() {
        return upCell;
    }

    /** True for the one loop in which upCell() changed (the first answer included). */
    public boolean changedThisLoop() {
        return changed;
    }

    /** How many times the up cell changed since this OpMode began. The first answer is not a tip. */
    public int tips() {
        return tips;
    }

    /** Seconds since upCell() last changed, NaN before the first answer. */
    public double secondsSinceChange() {
        return Double.isNaN(lastChangeMs) ? Double.NaN : (clock.milliseconds() - lastChangeMs) / 1000;
    }

    /** The Limelight is in the configuration. */
    public boolean configured() {
        return limelight != null;
    }

    /** This loop had a fresh frame with at least one tag in it. */
    public boolean seesTags() {
        return fresh && seenCount > 0;
    }

    /** Tags in the last fresh frame, any alliance: count, then each one's id and height above the tiles. */
    public int seenCount() {
        return seenCount;
    }

    public int seenId(int i) {
        return seenIds[i];
    }

    public double seenHeightIn(int i) {
        return seenHeights[i];
    }

    /** Mean height of the tags in view under this alliance's HIVE, NaN with none. Hive Camera Test's capture reads it. */
    public double ownTagHeightIn(Alliance alliance) {
        double sum = 0;
        int n = 0;
        for (int i = 0; i < seenCount; i++) {
            if (cellOf(alliance, seenIds[i]) == null) continue;
            sum += seenHeights[i];
            n++;
        }
        return n == 0 ? Double.NaN : sum / n;
    }

    /** The cell whose tags are in view (the first one found), or null. */
    public Cell ownTagCell(Alliance alliance) {
        for (int i = 0; i < seenCount; i++) {
            Cell cell = cellOf(alliance, seenIds[i]);
            if (cell != null) return cell;
        }
        return null;
    }

    /** Every tag in view reads exactly the lens height: the pipeline's "Full 3D" is off. */
    public boolean looksLike3dIsOff() {
        if (seenCount == 0) return false;
        for (int i = 0; i < seenCount; i++) {
            if (Math.abs(seenHeights[i] - LENS_HEIGHT_IN) > 0.01) return false;
        }
        return true;
    }

    /** The Limelight's own state, for the test screen: connected, pipeline, frame rate. */
    public String deviceStatus() {
        if (limelight == null) return "\"" + HardwareNames.LIMELIGHT + "\" is not in the configuration";
        if (!limelight.isConnected()) return "configured, but not answering (cable, power, still booting?)";
        LLStatus status = limelight.getStatus();
        return String.format("connected, pipeline %d (%s), %.0f fps, %.0f C",
                status.getPipelineIndex(), status.getPipelineType(), status.getFps(), status.getTemp());
    }

    /** One line: what the camera knows. */
    public String status() {
        if (limelight == null) return "no Limelight in the configuration";
        if (!ON) return "off";
        String sees = !fresh ? "no frame" : seenCount + " tags";
        if (upCell == null) return "up cell not seen yet | " + sees;
        return upCell + " up, " + tips + " tips | " + sees;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Hive camera", status());
    }

    /** End of the OpMode: stops the Limelight's polling thread. */
    public void stop() {
        if (limelight != null) limelight.stop();
    }
}
