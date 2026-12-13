package org.firstinspires.ftc.teamcode.zenith;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Guards against what zenith deploy can do behind our back. Smart Auto has a Zenith error
 * (TIME_BUDGET, kept on purpose), so deploy skips it: it doesn't copy its file to the assets,
 * and it deletes any OpMode in generated/ it didn't write. Smart Auto's OpMode is therefore
 * hand-written (opmodes/auto/SmartAuto), and its asset copy is kept in step by hand.
 */
public class DeployGuardTest {
    /** The robot plays the copies in the assets: each must match its file in autos/. */
    @Test
    public void assetCopiesMatchTheAutosFolder() throws IOException {
        File root = repoRoot();
        File autos = new File(root, "autos");
        File assets = new File(root, "TeamCode/src/main/assets/autos");
        List<File> sources = new ArrayList<>();
        File[] files = autos.listFiles();
        assertTrue("no autos/ folder", files != null);
        for (File f : files) {
            if (f.getName().endsWith(".auto.json") || f.getName().equals("robot.json") || f.getName().equals("waypoints.json")) {
                sources.add(f);
            }
        }
        sources.add(new File(autos, "field/biobuzz.field.json"));
        for (File source : sources) {
            File copy = new File(assets, source.getName());
            if (!copy.isFile()) fail(copy + " is missing: copy " + source + " there");
            assertEquals(source.getName() + " in the assets is not the same as in autos/ (copy it by hand; deploy skips an auto with an error)",
                    read(source), read(copy));
        }
    }

    /**
     * A branch step's sides are "then" and "else". Zenith's validator ignores any other key, and the
     * runtime then runs that side as empty: the robot skips the drive (found Dec 13 2026, when an
     * "otherwise" side never ran and the robot pushed straight across the field).
     */
    @Test
    public void branchesUseElseNotOtherwise() throws IOException {
        File[] files = new File(repoRoot(), "autos").listFiles();
        assertTrue("no autos/ folder", files != null);
        for (File f : files) {
            if (!f.getName().endsWith(".auto.json")) continue;
            assertTrue(f.getName() + ": a branch's second side is \"else\", not \"otherwise\" (Zenith drops it)",
                    !read(f).contains("\"otherwise\""));
        }
    }

    /** Smart Auto is on the Driver Station, and no two OpModes share a name. */
    @Test
    public void smartAutoExistsAndOpModeNamesAreUnique() throws IOException {
        File java = new File(repoRoot(), "TeamCode/src/main/java");
        Map<String, String> byName = new HashMap<>();
        Pattern name = Pattern.compile("@(?:Autonomous|TeleOp)\\s*\\(\\s*name\\s*=\\s*\"([^\"]+)\"");
        List<File> todo = new ArrayList<>();
        todo.add(java);
        while (!todo.isEmpty()) {
            File f = todo.remove(todo.size() - 1);
            File[] children = f.listFiles();
            if (children != null) {
                for (File c : children) todo.add(c);
            } else if (f.getName().endsWith(".java")) {
                Matcher m = name.matcher(read(f));
                while (m.find()) {
                    String other = byName.put(m.group(1), f.getName());
                    if (other != null) {
                        fail("Two OpModes named \"" + m.group(1) + "\": " + other + " and " + f.getName()
                                + (m.group(1).equals("* soloplswork auto") ? " (smart-auto now deploys: delete opmodes/auto/SmartAuto.java)" : ""));
                    }
                }
            }
        }
        assertTrue("No OpMode named \"* soloplswork auto\" (opmodes/auto/SmartAuto.java is gone?)", byName.containsKey("* soloplswork auto"));
    }

    private static String read(File f) throws IOException {
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8).replace("\r\n", "\n");
    }

    private static File repoRoot() {
        File dir = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (dir != null && !new File(dir, "zenith.json").isFile()) dir = dir.getParentFile();
        if (dir == null) throw new IllegalStateException("zenith.json not found above " + System.getProperty("user.dir"));
        return dir;
    }
}
