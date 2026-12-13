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
 * The Limelight 3A, on the turret and tilted up 32 degrees (it looks where the shooter aims),
 * tells which of our HIVE's two cells is up.
 *
 * Each cell has 4 AprilTags on its underside, facing down. The HIVE is a seesaw: a down
 * cell's underside tilts away from the camera, and on the robot its tags were never decoded
 * (Dec 12 2026). So seeing a cell's tags at all means that cell is up; no height is needed.
 * Seeing tags of both our cells in one frame (mid-tip) decides nothing.
 *
 * Not seeing a cell proves nothing by itself: the robot may simply not be under it. Only a
 * caller that knows the camera is under that cell can say "then it is down": lookingAt(cell)
 * starts the clock, and after LOOK_MS of fresh frames without that cell's tags, inferDown(cell)
 * sets the other cell up (auto's lookForFarCell / lookForAudienceCell do this at a stop chosen
 * to see that cell). A frame that is missing or stale restarts the clock.
 *
 * Two guards, since a blind camera also "sees nothing": no inference until the camera has
 * decoded at least one HIVE tag (any of 30-45, either alliance) this OpMode, so a wrong
 * pipeline or tag size can't call cells down; and lookForCell only looks from behind the first
 * tile line from the wall behind the cell (LOOK_LINE_IN: the camera tilts up 32 degrees, so closer
 * in the tags are too steep) and within MAX_LOOK_DISTANCE_IN of it. Each later look decides again from
 * what the camera sees then, so one wrong inference is fixed at the next look.
 *
 * A seen answer must stay the same for CONFIRM_MS before upCell() changes, and it is kept while
 * no tag is in view. Each change after the first answer counts as a tip (tips()).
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
    /** Tiles to the lens, in inches. Only for the heights shown on the test screen; the rule doesn't use it. */
    public static double LENS_HEIGHT_IN = 10;
    // TODO(8): In Hive Camera Test, park under a cell tipped down and hold Square or Circle: raise this if a frame of the up cell ever gets called down.
    /** Fresh frames without a cell's tags for this long, while looking at it, mean it is down, ms. */
    public static double LOOK_MS = 500;
    // TODO(8): Raise if the up cell flickers while the HIVE swings, lower if a tip shows late.
    public static double CONFIRM_MS = 150;
    // TODO(8): In Hive Camera Test, find where an up cell's tags start to show; move this to match.
    /**
     * The camera sees a cell's tags only from behind the first tile line (23.58 in from the wall
     * behind the cell). Auto's look spots sit with the robot's centre on that line, and a path
     * stops about an inch off its end, so this allows 2.4 in past it, in.
     */
    public static double LOOK_LINE_IN = 26;
    // TODO(8): In Hive Camera Test, back away from an up cell until its tags stop showing; set this a few inches closer.
    /** Farther than this from a cell, not seeing it proves nothing (the tags are too small or too slanted to read), in. */
    public static double MAX_LOOK_DISTANCE_IN = 70;
    /** A camera frame older than this is ignored, ms. */
    public static double MAX_AGE_MS = 250;

    /**
     * Tag ids, as in the Competition Manual (TU06, Section 9, p. 76): 30-33 red cell opposite the audience,
     * 34-37 red audience side, 38-41 blue audience side, 42-45 blue opposite the audience. The SDK's
     * library calls the far ones "RED SCORING" and "BLUE SCORING".
     */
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
    private boolean inferred = false;
    // Some HIVE tag was decoded this OpMode, so the pipeline works. Package-private for the tests.
    boolean provenWorking = false;
    // Per cell (Cell.ordinal()): seen in this frame, and since when the camera has looked without seeing it.
    private final boolean[] seenNow = new boolean[2];
    private final double[] unseenSinceMs = new double[2];

    /** False once stop() ran (and with no Limelight): update() reads nothing then. */
    private boolean running;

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
        running = true;
    }

    /** Call once per loop. Reads the newest frame the Limelight's own thread fetched, so it doesn't wait. */
    public void update(Alliance alliance) {
        changed = false;
        fresh = false;
        seenCount = 0;
        seenNow[0] = seenNow[1] = false;
        double now = clock.milliseconds();
        if (limelight == null || !ON || !running) {
            restartLooking(now);
            return;
        }
        if (pipelineSent != PIPELINE) {
            limelight.pipelineSwitch(PIPELINE);
            pipelineSent = PIPELINE;
        }
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_AGE_MS) {
            restartLooking(now);
            return;
        }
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
            if (tag.getFiducialId() >= FIRST_ID && tag.getFiducialId() <= LAST_ID) provenWorking = true;
            Cell cell = cellOf(alliance, tag.getFiducialId());
            if (cell == null) continue;
            seenNow[cell.ordinal()] = true;
            unseenSinceMs[cell.ordinal()] = now;
            if (answer != null && answer != cell) disagree = true;
            answer = cell;
        }
        accept(disagree ? null : answer, now);
    }

    /**
     * Forgets the up cell, so the next answer is only what the camera sees from now on. A look
     * starts with this: the camera also reads tags while the robot drives, and an old sighting
     * (the HIVE swings, and our shots tip it) must not stand in for what the look sees.
     */
    public void forgetAnswer() {
        upCell = null;
        candidate = null;
        inferred = false;
    }

    /** No frame to trust: the camera can't vouch that a cell is missing, so both clocks start over. */
    private void restartLooking(double nowMs) {
        unseenSinceMs[0] = unseenSinceMs[1] = nowMs;
    }

    /**
     * Which alliance's HIVE the last fresh frame shows: RED for tags 30-37 only, BLUE for 38-45
     * only, null for none, a mix, or no fresh frame. The four tag clusters are unique to one
     * alliance's cells, so AllianceSelector can pick the alliance from this in init.
     */
    public Alliance allianceSeen() {
        return fresh ? allianceOfIds(seenIds, seenCount) : null;
    }

    static Alliance allianceOfIds(int[] ids, int count) {
        boolean red = false, blue = false;
        for (int i = 0; i < count; i++) {
            if (ids[i] < FIRST_ID || ids[i] > LAST_ID) continue;
            if ((ids[i] - FIRST_ID) / 4 < 2) red = true;
            else blue = true;
        }
        return red == blue ? null : red ? Alliance.RED : Alliance.BLUE;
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

    public static Cell other(Cell cell) {
        return cell == Cell.FAR ? Cell.AUDIENCE : Cell.FAR;
    }

    /** One frame's answer (null: nothing decided). A new answer must hold for CONFIRM_MS to become the up cell. */
    void accept(Cell answer, double nowMs) {
        if (answer == upCell && answer != null) inferred = false;
        if (answer == null || answer == upCell) {
            candidate = null;
            return;
        }
        if (answer != candidate) {
            candidate = answer;
            candidateSinceMs = nowMs;
        }
        if (nowMs - candidateSinceMs < CONFIRM_MS) return;
        candidate = null;
        setUp(answer, false, nowMs);
    }

    private void setUp(Cell cell, boolean byInference, double nowMs) {
        inferred = byInference;
        if (cell == upCell) return;
        if (upCell != null) tips++;
        upCell = cell;
        lastChangeMs = nowMs;
        changed = true;
    }

    /** Starts the clock for "looking at this cell": call once when the camera is in place under it. */
    public void lookingAt(Cell cell) {
        lookingAt(cell, clock.milliseconds());
    }

    void lookingAt(Cell cell, double nowMs) {
        unseenSinceMs[cell.ordinal()] = nowMs;
    }

    /** This frame showed this cell's tags. */
    public boolean sees(Cell cell) {
        return seenNow[cell.ordinal()];
    }

    /** How long fresh frames have shown nothing of this cell, ms (since lookingAt, a sighting or a bad frame). */
    public double unseenForMs(Cell cell) {
        return clock.milliseconds() - unseenSinceMs[cell.ordinal()];
    }

    /**
     * The camera looked at this cell for LOOK_MS and never saw it, so it is down and the other is
     * up. Only the caller knows the camera was under it. Returns false (and changes nothing) when
     * it hasn't looked long enough, or the camera hasn't read a HIVE tag yet this OpMode.
     */
    public boolean inferDown(Cell cell) {
        return inferDown(cell, clock.milliseconds());
    }

    boolean inferDown(Cell cell, double nowMs) {
        if (!provenWorking || nowMs - unseenSinceMs[cell.ordinal()] < LOOK_MS) return false;
        candidate = null;
        setUp(other(cell), true, nowMs);
        return true;
    }

    /** For the desktop tests: one frame, as update() would see it (null: a missing or stale frame). */
    void frame(Cell seen, boolean freshFrame, double nowMs) {
        seenNow[0] = seenNow[1] = false;
        if (!freshFrame) {
            restartLooking(nowMs);
            return;
        }
        if (seen != null) {
            provenWorking = true;
            seenNow[seen.ordinal()] = true;
            unseenSinceMs[seen.ordinal()] = nowMs;
        }
        accept(seen, nowMs);
    }

    /** The last answer came from not seeing a cell, not from seeing one. */
    public boolean upCellInferred() {
        return inferred;
    }

    /** The camera has read a HIVE tag this OpMode, so not seeing one can mean something. */
    public boolean provenWorking() {
        return provenWorking;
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
        if (!ON || !running) return "off";
        String sees = (!fresh ? "no frame" : seenCount + " tags") + (provenWorking ? "" : ", no HIVE tag read yet");
        if (upCell == null) return "up cell not known yet | " + sees;
        return upCell + " up (" + (inferred ? "inferred" : "seen") + "), " + tips + " tips | " + sees;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Hive camera", status());
    }

    /**
     * Stops the Limelight's polling thread, and update() reads nothing after it: the last answer
     * (upCell) is kept. For a match OpMode that needs no more checks (TeleOp, an auto after its
     * last look) and at the end of the OpMode. Safe to call again. There is no start: the
     * Limelight starts when this is built.
     */
    public void stop() {
        if (limelight != null && running) limelight.stop();
        running = false;
    }
}
