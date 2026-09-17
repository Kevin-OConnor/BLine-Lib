package frc.robot.lib.BLine;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.smartdashboard.Field2d;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Pins the {@code BLineField} behaviors the C++ line asserts in
 * {@code src/test/native/cpp/BLineFieldTest.cpp} that the existing
 * {@code BLineFieldTest} does not.
 *
 * <p>Same purpose as {@link PathBehaviorTest} and {@link JsonUtilsBehaviorTest}:
 * the C++ helper was written against a reading of this class, and a reading is
 * not evidence.
 *
 * <p>There is deliberately no counterpart here for the C++ {@code ClearAutoNames}.
 * That function exists only because C++ has no weak-key map and the generated-name
 * registry has to be released by hand; this line's {@code WeakHashMap} does it
 * automatically, so there is nothing to call. See CPP_PORT_PLAN.md D5.
 */
class BLineFieldBehaviorTest {
    private static final Path.DefaultGlobalConstraints GLOBALS =
        new Path.DefaultGlobalConstraints(4.0, 4.0, 720.0, 1440.0, 0.05, 2.0, 0.20);

    private static final double EPS = 1e-9;

    private static Path path(Path.PathElement... elements) {
        return new Path(List.of(elements), null, GLOBALS);
    }

    @Test
    void generatedNameCountersAreIndependentPerField() {
        Field2d firstField = new Field2d();
        Field2d secondField = new Field2d();
        Path p = path(
            new Path.TranslationTarget(0.0, 0.0),
            new Path.TranslationTarget(1.0, 0.0)
        );

        // Each field keeps its own counter, so the second field starts at zero
        // rather than continuing the first field's numbering.
        assertEquals("BLinePath0Trajectory", BLineField.drawPath(firstField, p));
        assertEquals("BLinePath0Trajectory", BLineField.drawPath(secondField, p));
    }

    @Test
    void explicitNamesAreTrimmed() {
        Field2d field = new Field2d();
        Path p = path(new Path.TranslationTarget(0.0, 0.0));

        assertEquals("PaddedTrajectory", BLineField.drawPath(field, "  Padded  ", p));
    }

    @Test
    void anInvalidPathDrawsNothingRatherThanFailing() {
        Field2d field = new Field2d();
        // A lone rotation target fails validation, so getTranslations() is empty
        // and there is nothing to draw. The helper still returns its name.
        Path invalid = path(new Path.RotationTarget(
            org.wpilib.math.geometry.Rotation2d.fromDegrees(45.0), 0.5));
        assertTrue(!invalid.isValid());

        String name = BLineField.drawPath(field, "Empty", invalid);

        assertEquals("EmptyTrajectory", name);
        assertTrue(field.getObject(name).getPoses().isEmpty());
    }

    @Test
    void aSinglePointKeepsTheDefaultRotation() {
        Field2d field = new Field2d();
        Path p = path(new Path.TranslationTarget(1.0, 2.0));

        String name = BLineField.drawPath(field, "Single", p);
        List<Pose2d> poses = field.getObject(name).getPoses();

        assertEquals(1, poses.size());
        assertEquals(1.0, poses.get(0).getTranslation().getX(), EPS);
        // Nothing to point at, so the rotation stays at the zero it started from.
        assertEquals(0.0, poses.get(0).getRotation().getDegrees(), EPS);
    }
}
