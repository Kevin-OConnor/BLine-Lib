package frc.robot.lib.BLine;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * The Java half of the FollowPath golden-trace harness.
 *
 * <p>Replays each committed trace through this line and asserts every recorded
 * number bit-for-bit. The Catch2 suite replays the same files and asserts the
 * same numbers to a tight tolerance.
 *
 * <p>The asymmetry is deliberate and matches the leaf fixture: Java generated
 * these values, so anything but an exact match means this line changed, and only
 * the C++ side gets a tolerance for libm differences. Without this half, a
 * regression in the Java tracker would quietly rewrite the traces on the next
 * regeneration and the C++ suite would happily agree with the new, wrong numbers.
 */
class FollowPathTraceTest {
    private static final String[] SCENARIOS = {
        "straight-on-line",
        "straight-cross-track",
        "straight-tratio-handoffs",
        "behavior-parity-rotation-and-events",
    };

    private static final double DT = 0.02;

    @AfterEach
    void tearDown() {
        FollowPath.setTimestampSupplier(null);
        FollowPath.setDoubleLoggingConsumer(value -> {});
        FollowPath.setPoseLoggingConsumer(value -> {});
        FollowPath.setBooleanLoggingConsumer(value -> {});
        FollowPath.setTranslationListLoggingConsumer(value -> {});
        FollowPath.clearRotationOverride();
    }

    @Test
    void everyTraceIsPresentAndNonTrivial() throws IOException {
        for (String scenario : SCENARIOS) {
            java.nio.file.Path file = traceFile(scenario);
            assertTrue(Files.exists(file), file + " is missing; run ./gradlew regenerateParityFixtures");
            assertTrue(Files.readAllLines(file).size() > 20, file + " looks truncated");
        }
    }

    @Test
    void everyTraceReplaysExactly() throws IOException {
        for (String scenario : SCENARIOS) {
            replay(scenario);
        }
    }

    private void replay(String scenario) throws IOException {
        List<String[]> records = new ArrayList<>();
        for (String line : Files.readAllLines(traceFile(scenario), StandardCharsets.UTF_8)) {
            String trimmed = line.strip();
            if (trimmed.isEmpty() || trimmed.startsWith("#")) {
                continue;
            }
            records.add(trimmed.split("\\s+"));
        }

        String pathFixture = null;
        boolean tRatioHandoffs = false;
        Path.DefaultGlobalConstraints globals = null;
        double[] translationPid = null;
        double[] rotationPid = null;
        double[] crossTrackPid = null;
        String[] keys = null;
        List<String[]> ticks = new ArrayList<>();

        for (String[] f : records) {
            switch (f[0]) {
                case "SCENARIO" -> assertEquals(scenario, f[1]);
                case "PATH" -> pathFixture = f[1];
                case "TRATIO_HANDOFFS" -> tRatioHandoffs = f[1].equals("1");
                case "GLOBALS" -> globals = new Path.DefaultGlobalConstraints(
                    num(f[1]), num(f[2]), num(f[3]), num(f[4]), num(f[5]), num(f[6]), num(f[7]));
                case "PID_TRANSLATION" -> translationPid = new double[] { num(f[1]), num(f[2]), num(f[3]) };
                case "PID_ROTATION" -> rotationPid = new double[] { num(f[1]), num(f[2]), num(f[3]) };
                case "PID_CROSSTRACK" -> crossTrackPid = new double[] { num(f[1]), num(f[2]), num(f[3]) };
                case "KEYS" -> keys = java.util.Arrays.copyOfRange(f, 1, f.length);
                case "TICK" -> ticks.add(f);
                default -> fail("unknown trace record " + f[0]);
            }
        }

        assertTrue(globals != null && keys != null && !ticks.isEmpty(), "malformed trace " + scenario);
        Path.setDefaultGlobalConstraints(globals);

        Map<String, Double> logged = new HashMap<>();
        FollowPath.setDoubleLoggingConsumer(pair -> logged.put(pair.getFirst(), pair.getSecond()));
        FollowPath.setPoseLoggingConsumer(pair -> {});
        FollowPath.setBooleanLoggingConsumer(pair -> {});
        FollowPath.setTranslationListLoggingConsumer(pair -> {});
        FollowPath.clearRotationOverride();
        FollowPath.registerEventTrigger("behavior-parity-marker", () -> {});

        FollowPathTraceGenerator.ScriptedRobot robot =
            new FollowPathTraceGenerator.ScriptedRobot(poseOf(ticks.get(0)));
        FollowPath.setTimestampSupplier(robot::getTimestampSeconds);

        Path path = JsonUtils.loadPathFromJsonString(
            Files.readString(java.nio.file.Path.of(pathFixture), StandardCharsets.UTF_8),
            globals
        );

        FollowPath command = new FollowPath.Builder(
            new FollowPathTraceGenerator.TraceSubsystem(),
            robot::getPose,
            robot::getRobotRelativeSpeeds,
            robot::setRobotRelativeSpeeds,
            new PIDController(translationPid[0], translationPid[1], translationPid[2]),
            new PIDController(rotationPid[0], rotationPid[1], rotationPid[2]),
            new PIDController(crossTrackPid[0], crossTrackPid[1], crossTrackPid[2])
        ).withTRatioBasedTranslationHandoffs(tRatioHandoffs).build(path);

        command.initialize();

        for (int t = 0; t < ticks.size(); t++) {
            String[] tick = ticks.get(t);
            robot.setPose(poseOf(tick));
            robot.advanceTime(DT);
            logged.clear();
            command.execute();
            boolean finished = command.isFinished();

            String where = scenario + " tick " + t;
            for (int i = 0; i < keys.length; i++) {
                String token = tick[8 + i];
                Double actual = logged.get(keys[i]);
                if (token.equals("absent")) {
                    assertTrue(actual == null, where + ": " + keys[i] + " should not have been logged");
                    continue;
                }
                assertTrue(actual != null, where + ": " + keys[i] + " was not logged");
                same(where, keys[i], num(token), actual);
            }

            ChassisVelocities out = robot.getRobotRelativeSpeeds();
            same(where, "outVx", num(tick[4]), out.vx);
            same(where, "outVy", num(tick[5]), out.vy);
            same(where, "outOmega", num(tick[6]), out.omega);
            assertEquals(tick[7].equals("1"), finished, where + ": finished");
        }

        FollowPath.setTimestampSupplier(null);
    }

    private static Pose2d poseOf(String[] tick) {
        return new Pose2d(num(tick[1]), num(tick[2]), Rotation2d.fromRadians(num(tick[3])));
    }

    /** Bit-exact: this line produced these values, so anything else is a change. */
    private static void same(String where, String field, double expected, double actual) {
        if (Double.compare(expected, actual) != 0) {
            fail(where + ": " + field + " expected " + Double.toHexString(expected)
                + " (" + expected + ") but was " + Double.toHexString(actual) + " (" + actual + ")");
        }
    }

    private static double num(String token) {
        return Double.parseDouble(token);
    }

    private static java.nio.file.Path traceFile(String scenario) {
        return FollowPathTraceGenerator.TRACE_DIR.resolve("followpath-" + scenario + ".trace");
    }
}
