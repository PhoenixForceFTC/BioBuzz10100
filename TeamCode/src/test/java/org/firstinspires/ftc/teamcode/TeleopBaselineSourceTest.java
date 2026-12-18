package org.firstinspires.ftc.teamcode;

import org.json.JSONArray;
import org.json.JSONObject;
import org.junit.Test;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import static org.junit.Assert.*;

/** Keeps tools/teleop-test-baseline.json names in step with the test source (prevents F7-style drift). */
public class TeleopBaselineSourceTest {
    private static Path repoRoot() {
        Path dir = Paths.get(System.getProperty("user.dir")).toAbsolutePath();
        while (dir != null) {
            if (Files.isRegularFile(dir.resolve("tools").resolve("teleop-test-baseline.json"))) return dir;
            dir = dir.getParent();
        }
        throw new AssertionError("tools/teleop-test-baseline.json not found above " + System.getProperty("user.dir"));
    }
    @Test public void everyBaselineTestExistsInTheTestSources() throws Exception {
        Path root = repoRoot();
        Path sources = root.resolve("TeamCode").resolve("src").resolve("test").resolve("java");
        JSONObject baseline = new JSONObject(new String(Files.readAllBytes(
                root.resolve("tools").resolve("teleop-test-baseline.json")), StandardCharsets.UTF_8));
        int checked = 0;
        for (String list : new String[]{"unitTests", "simulationTests"}) {
            JSONArray names = baseline.getJSONArray(list);
            for (int i = 0; i < names.length(); i++) {
                String entry = names.getString(i).trim();
                if (entry.endsWith("()")) entry = entry.substring(0, entry.length() - 2);
                int hash = entry.indexOf('#');
                assertTrue("Baseline entry has no method: " + entry, hash > 0);
                String className = entry.substring(0, hash);
                String method = entry.substring(hash + 1);
                Path source = sources.resolve(className.replace('.', '/') + ".java");
                assertTrue("Missing test source for baseline entry " + entry + ": " + source,
                        Files.isRegularFile(source));
                String text = new String(Files.readAllBytes(source), StandardCharsets.UTF_8);
                assertTrue("Baseline test not found in source: " + entry,
                        text.contains("void " + method + "(") || text.contains(" " + method + "("));
                checked++;
            }
        }
        assertTrue("baseline listed no tests", checked > 100);
    }
}
