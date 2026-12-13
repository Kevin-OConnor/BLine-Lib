package bline.parity;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import bline.following.DriveType;
import bline.following.FollowerSession;
import bline.path.DriveDirection;
import bline.path.HandoffMode;
import bline.path.Path;
import bline.path.ProjectDefaults;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * The Java half of the golden-trace harness.
 *
 * <p>Replays each committed trace through this line and asserts every recorded
 * number bit-for-bit. The Catch2 suite and the pytest suite replay the same files
 * and assert the same numbers to a tight tolerance.
 *
 * <p>The asymmetry is deliberate and matches the leaf fixture: Java generated
 * these values, so anything but an exact match means this line changed, and only
 * the other lines get a tolerance for libm differences. Without this half, a
 * regression in the Java follower would quietly rewrite the traces on the next
 * regeneration and the other suites would happily agree with the new, wrong
 * numbers.
 */
class FollowPathTraceTest {
    private static final double DT = 0.02;

    @AfterEach
    void tearDown() {
        FollowerSession.setTimestampSupplier(null);
        FollowerSession.setDoubleLoggingConsumer(null);
        FollowerSession.setPoseLoggingConsumer(null);
        FollowerSession.setBooleanLoggingConsumer(null);
        FollowerSession.setTranslationListLoggingConsumer(null);
        FollowerSession.clearRotationOverride();
    }

    @Test
    void everyTraceIsPresentAndNonTrivial() throws IOException {
        for (String scenario : scenarios()) {
            java.nio.file.Path file = traceFile(scenario);
            assertTrue(Files.exists(file), file + " is missing; run ./gradlew regenerateParityFixtures");
            assertTrue(Files.readAllLines(file).size() > 20, file + " looks truncated");
        }
    }

    @Test
    void everyTraceReplaysBitExactly() throws IOException {
        for (String scenario : scenarios()) {
            replay(scenario);
        }
    }

    /** Every scenario the generator writes, discovered from disk rather than listed twice. */
    private static List<String> scenarios() throws IOException {
        try (var files = Files.list(FollowPathTraceGenerator.TRACE_DIR)) {
            return files
                .map(p -> p.getFileName().toString())
                .filter(name -> name.startsWith("followpath-") && name.endsWith(".trace"))
                .map(name -> name.substring("followpath-".length(), name.length() - ".trace".length()))
                .sorted()
                .toList();
        }
    }

    private static java.nio.file.Path traceFile(String scenario) {
        return FollowPathTraceGenerator.TRACE_DIR.resolve("followpath-" + scenario + ".trace");
    }

    private void replay(String scenario) throws IOException {
        Trace trace = Trace.read(traceFile(scenario));
        assertEquals(scenario, trace.scenario, "scenario name in " + scenario);
        assertFalse(trace.ticks.isEmpty(), scenario + " has no ticks");

        Path.setProjectDefaults(new ProjectDefaults(trace.globals, trace.handoffMode));

        Map<String, Double> logged = new HashMap<>();
        FollowerSession.setDoubleLoggingConsumer(pair -> logged.put(pair.getFirst(), pair.getSecond()));
        FollowerSession.setPoseLoggingConsumer(pair -> {});
        FollowerSession.setBooleanLoggingConsumer(pair -> {});
        FollowerSession.setTranslationListLoggingConsumer(pair -> {});
        FollowerSession.clearRotationOverride();

        var robot = new FollowPathTraceGenerator.ScriptedRobot(
            new Pose2d(trace.ticks.get(0).poseX, trace.ticks.get(0).poseY,
                Rotation2d.fromRadians(trace.ticks.get(0).poseRad)));
        FollowerSession.setTimestampSupplier(robot::getTimestampSeconds);

        Path path = Path.fromJson(
            Files.readString(java.nio.file.Path.of(trace.pathFixture), StandardCharsets.UTF_8),
            trace.globals);
        path.setHandoffMode(trace.handoffMode);
        path.setTankDriveDirection(trace.direction);

        List<String> fired = new ArrayList<>();
        var config = new FollowerSession.Config(
            trace.driveType,
            robot::getPose,
            pose -> {},
            robot::getRobotRelativeSpeeds,
            robot::setRobotRelativeSpeeds,
            new PIDController(trace.translationP, 0.0, 0.0),
            new PIDController(trace.rotationP, 0.0, 0.0),
            new PIDController(trace.crossTrackP, 0.0, 0.0));
        var session = new FollowerSession(path, config, () -> false,
            () -> new FollowPathTraceGenerator.RecordingEvents(fired));
        session.withTankDriveDirection(trace.direction);
        session.initialize();

        for (int t = 0; t < trace.ticks.size(); t++) {
            Tick tick = trace.ticks.get(t);
            String where = scenario + " tick " + t;

            robot.setPose(new Pose2d(tick.poseX, tick.poseY, Rotation2d.fromRadians(tick.poseRad)));
            robot.advanceTime(DT);
            logged.clear();
            session.execute();
            boolean finished = session.isFinished();

            // The logged intermediates are checked before the outputs on purpose.
            // They are computed earlier in the tick and in a known order, so the
            // first failure names the earliest point where this line moved rather
            // than the end of the pipeline where everything downstream is wrong.
            for (int i = 0; i < trace.keys.length; i++) {
                String key = trace.keys[i];
                Double expected = tick.values[i];
                Double actual = logged.get(key);
                if (expected == null) {
                    assertEquals(null, actual, where + " " + key + " should have been absent");
                    continue;
                }
                assertEquals(expected, actual, where + " " + key);
            }

            ChassisVelocities out = robot.getRobotRelativeSpeeds();
            assertEquals(tick.outVx, out.vx, where + " outVx");
            assertEquals(tick.outVy, out.vy, where + " outVy");
            assertEquals(tick.outOmega, out.omega, where + " outOmega");
            assertEquals(tick.finished, finished, where + " finished");
            assertEquals(tick.eventsFired, fired.size(), where + " eventsFired");
        }

        session.end(false);
        assertEquals(trace.eventsAfterEnd, fired.size(), scenario + " events after end");
    }

    // ------------------------------------------------------------------
    // Trace file
    // ------------------------------------------------------------------

    private record Tick(double poseX, double poseY, double poseRad,
                        double outVx, double outVy, double outOmega,
                        boolean finished, int eventsFired, Double[] values) {}

    private static final class Trace {
        String scenario;
        String pathFixture;
        HandoffMode handoffMode = HandoffMode.RADIUS;
        DriveType driveType = DriveType.SWERVE;
        DriveDirection direction = DriveDirection.FORWARD;
        Path.DefaultGlobalConstraints globals;
        double translationP, rotationP, crossTrackP;
        String[] keys = new String[0];
        final List<Tick> ticks = new ArrayList<>();
        int eventsAfterEnd;

        static Trace read(java.nio.file.Path file) throws IOException {
            Trace trace = new Trace();
            for (String line : Files.readAllLines(file, StandardCharsets.UTF_8)) {
                String[] f = line.trim().split("\\s+");
                if (f.length == 0 || f[0].isEmpty() || f[0].startsWith("#")) continue;
                switch (f[0]) {
                    case "SCENARIO" -> trace.scenario = f[1];
                    case "PATH" -> trace.pathFixture = f[1];
                    case "HANDOFF_MODE" -> trace.handoffMode = HandoffMode.valueOf(f[1]);
                    case "DRIVE_TYPE" -> trace.driveType = DriveType.valueOf(f[1]);
                    case "DRIVE_DIRECTION" -> trace.direction = DriveDirection.valueOf(f[1]);
                    case "GLOBALS" -> trace.globals = new Path.DefaultGlobalConstraints(
                        hex(f[1]), hex(f[2]), hex(f[3]), hex(f[4]), hex(f[5]), hex(f[6]), hex(f[7]));
                    case "PID_TRANSLATION" -> trace.translationP = hex(f[1]);
                    case "PID_ROTATION" -> trace.rotationP = hex(f[1]);
                    case "PID_CROSSTRACK" -> trace.crossTrackP = hex(f[1]);
                    case "KEYS" -> trace.keys = java.util.Arrays.copyOfRange(f, 1, f.length);
                    case "EVENTS_AFTER_END" -> trace.eventsAfterEnd = Integer.parseInt(f[1]);
                    case "EVENT_KEYS" -> { /* informational */ }
                    case "TICK" -> {
                        Double[] values = new Double[trace.keys.length];
                        for (int i = 0; i < values.length; i++) {
                            String token = f[9 + i];
                            values[i] = token.equals("absent") ? null : hex(token);
                        }
                        trace.ticks.add(new Tick(hex(f[1]), hex(f[2]), hex(f[3]),
                            hex(f[4]), hex(f[5]), hex(f[6]),
                            f[7].equals("1"), Integer.parseInt(f[8]), values));
                    }
                    default -> { /* forward compatible: ignore unknown records */ }
                }
            }
            return trace;
        }

        private static double hex(String token) {
            return switch (token) {
                case "NaN" -> Double.NaN;
                case "Infinity" -> Double.POSITIVE_INFINITY;
                case "-Infinity" -> Double.NEGATIVE_INFINITY;
                default -> Double.parseDouble(token);
            };
        }
    }
}
