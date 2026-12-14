package bline.parity;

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
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Writes the golden traces that hold the Java, C++ and Python lines to the same
 * tracking behaviour.
 *
 * <p>{@code Follower} is ~600 lines of interacting state -- three PID
 * controllers, two independently advancing cursors, an arc-length rotation model
 * that has to stay continuous across early handoffs, two drivetrain models and an
 * event pipeline -- and no reasonable number of hand-written assertions would pin
 * it. So the Java line, which is the reference implementation, is driven through
 * a scripted run and every per-tick intermediate is recorded. The other lines
 * replay the identical inputs and assert the identical numbers.
 *
 * <p><b>The traces drive {@link FollowerSession}, not a command adapter.</b> That
 * is deliberate and it is a change from the pre-rearchitecture harness. Upstream
 * split the engine away from the command frameworks, so the engine is the thing
 * all three lines share: C++ exposes {@code FollowerSession} and Python wraps it.
 * Pinning the adapter instead would pin WPILib's scheduler, which is not ours.
 *
 * <p><b>Why the pose script is prescribed rather than simulated.</b> A closed
 * loop -- feeding each tick's command back into a robot model to produce the next
 * pose -- would let a one-ULP difference on tick 3 move the robot somewhere
 * slightly different by tick 4, and from then on the two lines would be solving
 * different problems. Divergence would compound and the first failure would tell
 * you nothing about where it started. Prescribing the pose sequence makes every
 * tick an independent comparison at identical inputs, so the trace names the tick
 * where behaviour first parts company.
 *
 * <p>Run with {@code ./gradlew regenerateParityFixtures}. Read the resulting diff
 * as the record of what changed.
 */
public final class FollowPathTraceGenerator {
    /** Where the traces live, relative to the repository root. */
    static final java.nio.file.Path TRACE_DIR =
        java.nio.file.Path.of("src", "test", "resources", "parity");

    /** Fixture paths, named in the trace so every line loads the same document. */
    private static final String STRAIGHT_PATH = "src/test/resources/parity/paths/straight.json";
    private static final String BEHAVIOR_PARITY_PATH =
        "src/test/resources/behavior-parity/autos/paths/behavior-parity.json";

    private static final Path.DefaultGlobalConstraints GLOBALS =
        new Path.DefaultGlobalConstraints(4.0, 4.0, 720.0, 1440.0, 0.05, 2.0, 0.20);

    private static final double DT = 0.02;

    private static final double TRANSLATION_P = 5.0;
    private static final double ROTATION_P = 5.0;
    private static final double CROSS_TRACK_P = 2.0;

    /**
     * The logged keys captured every tick, in a fixed order every line agrees on.
     *
     * <p>{@code segmentProgress} is new to this set. The old follower logged it
     * only inside the profiled-rotation branch, so it was absent on most ticks;
     * the arc-length rotation model reports interval progress every tick.
     */
    static final String[] TRACE_KEYS = {
        "FollowPath/dtSeconds",
        "FollowPath/currentSegmentLengthMeters",
        "FollowPath/currentSegmentProgress",
        "FollowPath/segmentProgress",
        "FollowPath/remainingPathDistanceMeters",
        "FollowPath/crossTrackError",
        "FollowPath/rawTranslationControllerOutput",
        "FollowPath/clampedTranslationControllerOutput",
        "FollowPath/translationControllerOutput",
        "FollowPath/crossTrackControllerOutput",
        "FollowPath/targetRotationDeg",
        "FollowPath/rawRotationControllerOutput",
        "FollowPath/clampedRotationControllerOutput",
        "FollowPath/rotationControllerOutput",
        "FollowPath/outputOmegaRadPerSec",
        "FollowPath/translationElementIndex",
        "FollowPath/rotationElementIndex",
        "FollowPath/rotationPreviousElementIndex",
        "FollowPath/eventTriggerElementIndex",
        "FollowPath/eventTriggersFiredCount",
    };

    private FollowPathTraceGenerator() {}

    public static void main(String[] args) throws IOException {
        Files.createDirectories(TRACE_DIR);

        write("straight-on-line", STRAIGHT_PATH, HandoffMode.RADIUS, DriveType.SWERVE,
            DriveDirection.FORWARD, poseScript(0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 60));
        write("straight-cross-track", STRAIGHT_PATH, HandoffMode.RADIUS, DriveType.SWERVE,
            DriveDirection.FORWARD, offsetPoseScript(0.0, 4.0, 0.18, 0.0, 60));
        // PROGRESS measures the handoff by projection along the segment; RADIUS
        // measures Euclidean distance to the target. For a robot tracking
        // *exactly* along a straight segment those are the same point, so an
        // on-line run records an identical trace under either mode and pins
        // nothing. The two only separate off the line, hence the offset script.
        write("straight-tratio-handoffs", STRAIGHT_PATH, HandoffMode.PROGRESS, DriveType.SWERVE,
            DriveDirection.FORWARD, offsetPoseScript(0.0, 4.0, 0.22, 0.0, 60));
        write("behavior-parity-rotation-and-events", BEHAVIOR_PARITY_PATH, HandoffMode.RADIUS,
            DriveType.SWERVE, DriveDirection.FORWARD, waypointWalkScript());

        // Tank is new in the rearchitecture and has a control path of its own:
        // forward speed scaled by heading alignment, a separate joint-velocity
        // limiter, and final-heading alignment after the position is reached.
        write("tank-straight-forward", STRAIGHT_PATH, HandoffMode.RADIUS, DriveType.TANK,
            DriveDirection.FORWARD, poseScript(0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 60));
        write("tank-straight-backward", STRAIGHT_PATH, HandoffMode.RADIUS, DriveType.TANK,
            DriveDirection.BACKWARD, poseScript(0.0, 0.0, 4.0, 0.0, 180.0, 180.0, 60));
        write("tank-rotation-and-events", BEHAVIOR_PARITY_PATH, HandoffMode.RADIUS,
            DriveType.TANK, DriveDirection.FORWARD, waypointWalkScript());

        // Mecanum shares the holonomic controller but is a distinct DriveType, so
        // a line that mis-routes the selection fails here rather than silently.
        write("mecanum-straight-on-line", STRAIGHT_PATH, HandoffMode.RADIUS, DriveType.MECANUM,
            DriveDirection.FORWARD, poseScript(0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 60));

        System.out.println("Wrote FollowPath traces to " + TRACE_DIR.toAbsolutePath());
    }

    // ------------------------------------------------------------------
    // Pose scripts
    // ------------------------------------------------------------------

    /** A straight run from one pose to another, interpolated linearly. */
    private static List<double[]> poseScript(
        double x0, double y0, double x1, double y1,
        double rot0Deg, double rot1Deg, int ticks
    ) {
        List<double[]> poses = new ArrayList<>();
        for (int i = 0; i < ticks; i++) {
            double t = (double) i / (ticks - 1);
            poses.add(new double[] {
                x0 + (x1 - x0) * t,
                y0 + (y1 - y0) * t,
                Math.toRadians(rot0Deg + (rot1Deg - rot0Deg) * t)
            });
        }
        return poses;
    }

    /**
     * A straight run that bows off the line, to drive the cross-track controller
     * through a full sign change rather than only its zero.
     */
    private static List<double[]> offsetPoseScript(
        double x0, double x1, double lateralAmplitude, double rotDeg, int ticks
    ) {
        List<double[]> poses = new ArrayList<>();
        for (int i = 0; i < ticks; i++) {
            double t = (double) i / (ticks - 1);
            poses.add(new double[] {
                x0 + (x1 - x0) * t,
                lateralAmplitude * Math.sin(2 * Math.PI * t),
                Math.toRadians(rotDeg)
            });
        }
        return poses;
    }

    /**
     * Walks the behavior-parity path's three translation vertices, turning as it
     * goes, so rotation selection, interpolation across an early handoff and the
     * event trigger all fire.
     */
    private static List<double[]> waypointWalkScript() {
        Translation2d[] vertices = {
            new Translation2d(1.25, 2.50),
            new Translation2d(4.75, 3.25),
            new Translation2d(7.00, 1.50),
        };
        double[] headingsDeg = {30.0, 90.0, -45.0};

        List<double[]> poses = new ArrayList<>();
        for (int leg = 0; leg < vertices.length - 1; leg++) {
            int ticks = 45;
            for (int i = 0; i < ticks; i++) {
                double t = (double) i / ticks;
                Translation2d from = vertices[leg];
                Translation2d to = vertices[leg + 1];
                poses.add(new double[] {
                    from.getX() + (to.getX() - from.getX()) * t,
                    from.getY() + (to.getY() - from.getY()) * t,
                    Math.toRadians(
                        headingsDeg[leg] + (headingsDeg[leg + 1] - headingsDeg[leg]) * t)
                });
            }
        }
        poses.add(new double[] {
            vertices[2].getX(), vertices[2].getY(), Math.toRadians(headingsDeg[2])});
        return poses;
    }

    // ------------------------------------------------------------------
    // Trace writing
    // ------------------------------------------------------------------

    private static void write(
        String scenario, String pathFixture, HandoffMode handoffMode,
        DriveType driveType, DriveDirection direction, List<double[]> poses
    ) throws IOException {
        Path.setProjectDefaults(new ProjectDefaults(GLOBALS, handoffMode));

        Map<String, Double> logged = new HashMap<>();
        FollowerSession.setDoubleLoggingConsumer(pair -> logged.put(pair.getFirst(), pair.getSecond()));
        FollowerSession.setPoseLoggingConsumer(pair -> {});
        FollowerSession.setBooleanLoggingConsumer(pair -> {});
        FollowerSession.setTranslationListLoggingConsumer(pair -> {});
        FollowerSession.clearRotationOverride();

        ScriptedRobot robot = new ScriptedRobot(poseOf(poses.get(0)));
        FollowerSession.setTimestampSupplier(robot::getTimestampSeconds);

        Path path = Path.fromJson(
            Files.readString(java.nio.file.Path.of(pathFixture), StandardCharsets.UTF_8),
            GLOBALS
        );
        path.setHandoffMode(handoffMode);
        path.setTankDriveDirection(direction);

        // The engine only enqueues keys; dispatch belongs to the command adapter.
        // Recording them here keeps the trace a statement about the engine.
        List<String> firedEvents = new ArrayList<>();
        FollowerSession.Config config = new FollowerSession.Config(
            driveType,
            robot::getPose,
            pose -> {},
            robot::getRobotRelativeSpeeds,
            robot::setRobotRelativeSpeeds,
            new PIDController(TRANSLATION_P, 0.0, 0.0),
            new PIDController(ROTATION_P, 0.0, 0.0),
            new PIDController(CROSS_TRACK_P, 0.0, 0.0)
        );
        FollowerSession session = new FollowerSession(path, config, () -> false, () -> new RecordingEvents(firedEvents));
        session.withTankDriveDirection(direction);

        List<String> lines = new ArrayList<>();
        lines.add("# BLine-Lib FollowPath golden trace.");
        lines.add("#");
        lines.add("# Generated from the Java line by bline.parity.FollowPathTraceGenerator;");
        lines.add("# do not hand-edit. Regenerate with: ./gradlew regenerateParityFixtures");
        lines.add("#");
        lines.add("# Verified by FollowPathTraceTest.java (bit-exact), by");
        lines.add("# src/test/native/cpp/FollowPathTraceTest.cpp and by");
        lines.add("# tests/test_followpath_trace.py (both to a tight tolerance).");
        lines.add("#");
        lines.add("# The run drives FollowerSession directly, not a command adapter: the");
        lines.add("# engine is what the three lines share.");
        lines.add("#");
        lines.add("# Every number is a hexadecimal double. The pose sequence is prescribed, not");
        lines.add("# simulated, so each tick is an independent comparison at identical inputs and");
        lines.add("# a divergence cannot compound into later ticks.");
        lines.add("SCENARIO " + scenario);
        lines.add("PATH " + pathFixture);
        lines.add("HANDOFF_MODE " + handoffMode.name());
        lines.add("DRIVE_TYPE " + driveType.name());
        lines.add("DRIVE_DIRECTION " + direction.name());
        lines.add("GLOBALS"
            + " " + hex(GLOBALS.getMaxVelocityMetersPerSec())
            + " " + hex(GLOBALS.getMaxAccelerationMetersPerSec2())
            + " " + hex(GLOBALS.getMaxVelocityDegPerSec())
            + " " + hex(GLOBALS.getMaxAccelerationDegPerSec2())
            + " " + hex(GLOBALS.getEndTranslationToleranceMeters())
            + " " + hex(GLOBALS.getEndRotationToleranceDeg())
            + " " + hex(GLOBALS.getIntermediateHandoffRadiusMeters()));
        lines.add("PID_TRANSLATION " + hex(TRANSLATION_P) + " " + hex(0.0) + " " + hex(0.0));
        lines.add("PID_ROTATION " + hex(ROTATION_P) + " " + hex(0.0) + " " + hex(0.0));
        lines.add("PID_CROSSTRACK " + hex(CROSS_TRACK_P) + " " + hex(0.0) + " " + hex(0.0));
        lines.add("# KEYS lists the logged fields each TICK line carries, in order.");
        lines.add("KEYS " + String.join(" ", TRACE_KEYS));
        lines.add("# TICK <poseX> <poseY> <poseRad> | <outVx> <outVy> <outOmega> <finished>"
            + " <eventsFired> | <keys...>");
        lines.add("# poseRad is the value the pose was CONSTRUCTED from, not what");
        lines.add("# getRadians() reports back. Rotation2d stores only a cosine and a sine, so");
        lines.add("# reading the angle back out goes through atan2 and can land a unit in the");
        lines.add("# last place away from where it started -- which would make the trace fail to");
        lines.add("# reproduce its own inputs.");

        session.initialize();

        for (double[] scripted : poses) {
            Pose2d pose = poseOf(scripted);
            robot.setPose(pose);
            robot.advanceTime(DT);
            logged.clear();
            session.execute();
            boolean finished = session.isFinished();

            ChassisVelocities out = robot.getRobotRelativeSpeeds();
            StringBuilder line = new StringBuilder("TICK");
            line.append(' ').append(hex(scripted[0]));
            line.append(' ').append(hex(scripted[1]));
            line.append(' ').append(hex(scripted[2]));
            line.append(' ').append(hex(out.vx));
            line.append(' ').append(hex(out.vy));
            line.append(' ').append(hex(out.omega));
            line.append(' ').append(finished ? 1 : 0);
            line.append(' ').append(firedEvents.size());
            for (String key : TRACE_KEYS) {
                Double value = logged.get(key);
                // A key the tick did not log is recorded as absent rather than as
                // zero, so a missing log line cannot masquerade as a real value.
                line.append(' ').append(value == null ? "absent" : hex(value));
            }
            lines.add(line.toString());
        }

        // end() dispatches any final-segment events that completing inside the
        // endpoint tolerance left unreached, so the recorded total is taken after it.
        session.end(false);
        lines.add("EVENTS_AFTER_END " + firedEvents.size());
        lines.add("EVENT_KEYS " + String.join(",", firedEvents));

        Files.writeString(
            TRACE_DIR.resolve("followpath-" + scenario + ".trace"),
            String.join("\n", lines) + "\n",
            StandardCharsets.UTF_8
        );

        FollowerSession.setTimestampSupplier(null);
        FollowerSession.setDoubleLoggingConsumer(null);
        FollowerSession.clearRotationOverride();
    }

    /** Builds a pose from a scripted {x, y, radians} triple. */
    static Pose2d poseOf(double[] scripted) {
        return new Pose2d(scripted[0], scripted[1], Rotation2d.fromRadians(scripted[2]));
    }

    static String hex(double value) {
        return Double.toHexString(value);
    }

    /** Records the keys the engine enqueues; the adapter's dispatch is not under test. */
    record RecordingEvents(List<String> fired) implements FollowerSession.EventRun {
        @Override public void enqueue(String key) { fired.add(key); }
        @Override public void cancel() {}
    }

    /** The robot the script drives: the pose is prescribed, not integrated. */
    static final class ScriptedRobot {
        private Pose2d pose;
        private ChassisVelocities robotRelativeSpeeds = new ChassisVelocities();
        private double timestampSeconds = 0.0;

        ScriptedRobot(Pose2d pose) {
            this.pose = pose;
        }

        Pose2d getPose() {
            return pose;
        }

        void setPose(Pose2d pose) {
            this.pose = pose;
        }

        ChassisVelocities getRobotRelativeSpeeds() {
            return robotRelativeSpeeds;
        }

        void setRobotRelativeSpeeds(ChassisVelocities robotRelativeSpeeds) {
            this.robotRelativeSpeeds = robotRelativeSpeeds;
        }

        double getTimestampSeconds() {
            return timestampSeconds;
        }

        void advanceTime(double dtSeconds) {
            timestampSeconds += dtSeconds;
        }
    }
}
