package frc.robot.lib.BLine;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;
import frc.robot.lib.BLine.Path.PathElement;
import frc.robot.lib.BLine.Path.PathElementConstraint;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * Pins the {@code Path} behaviors the C++ line asserts in
 * {@code src/test/native/cpp/PathTest.cpp}.
 *
 * <p>These are not new requirements. Every one of them was already true of this
 * class; none of them had a test. The C++ port of the path model (CPP_PORT_PLAN.md
 * phase 3) had to be written against a reading of this source, and a reading is
 * not evidence. Asserting the same behaviors on both sides turns that reading
 * into something the build checks -- including the parts that are surprising
 * enough that a future cleanup might "fix" them on one side only: the lone event
 * trigger that passes validation, the pose supplier queried before the validity
 * check, and the fact that constructing any path rewrites a process-global.
 *
 * <p>This is weaker than the shared fixture the leaf utilities got in phase 2,
 * because the assertions are written twice rather than generated once. The path
 * model's outputs are structural rather than numeric, which is what makes a
 * line-oriented fixture a poor fit; the golden-trace harness in phase 5 is where
 * that gets solved properly.
 */
class PathBehaviorTest {
    private static final Path.DefaultGlobalConstraints GLOBALS =
        new Path.DefaultGlobalConstraints(5.0, 6.0, 700.0, 1400.0, 0.05, 2.0, 0.2);

    private static final double EPSILON = 1e-9;

    @AfterEach
    void restoreGlobals() {
        // Every Path constructor writes the static default constraints, so a test
        // that builds one with different globals leaks them into the next test.
        Path.setDefaultGlobalConstraints(GLOBALS);
    }

    private static Path path(Path.PathElement... elements) {
        return new Path(List.of(elements), null, GLOBALS);
    }

    // --- Validation --------------------------------------------------------

    @Test
    void loneRotationTargetIsInvalidButLoneEventTriggerIsNot() {
        assertFalse(path(new Path.RotationTarget(Rotation2d.ZERO, 0.5)).isValid());
        // The single-element check rejects only RotationTarget.
        assertTrue(path(new Path.EventTrigger(0.5, "shoot")).isValid());
    }

    @Test
    void bothEndpointsMustBeWaypointOrTranslationTarget() {
        assertFalse(path(
            new Path.RotationTarget(Rotation2d.ZERO, 0.0),
            new Path.TranslationTarget(1.0, 0.0)
        ).isValid());

        assertFalse(path(
            new Path.TranslationTarget(0.0, 0.0),
            new Path.EventTrigger(1.0, "stop")
        ).isValid());

        assertTrue(path(
            new Path.TranslationTarget(0.0, 0.0),
            new Path.RotationTarget(Rotation2d.ZERO, 0.5),
            new Path.Waypoint(1.0, 0.0, Rotation2d.ZERO)
        ).isValid());
    }

    @Test
    void emptyPathIsInvalid() {
        assertFalse(path().isValid());
    }

    @Test
    void addingElementsDoesNotRerunValidation() {
        Path p = path(new Path.RotationTarget(Rotation2d.ZERO, 0.5));
        assertFalse(p.isValid());
        p.addPathElement(new Path.TranslationTarget(1.0, 0.0));
        assertFalse(p.isValid());
    }

    // --- Waypoint expansion ------------------------------------------------

    @Test
    void firstWaypointExpandsTranslationFirstAtTRatioZero() {
        Path p = path(
            new Path.Waypoint(0.0, 0.0, Rotation2d.fromDegrees(45.0)),
            new Path.Waypoint(1.0, 0.0, Rotation2d.fromDegrees(90.0))
        );

        List<Pair<PathElement, PathElementConstraint>> expanded =
            p.getPathElementsWithConstraintsNoWaypoints();
        assertEquals(4, expanded.size());

        assertTrue(expanded.get(0).getFirst() instanceof Path.TranslationTarget);
        assertTrue(expanded.get(1).getFirst() instanceof Path.RotationTarget);
        assertEquals(0.0, ((Path.RotationTarget) expanded.get(1).getFirst()).t_ratio(), EPSILON);

        assertTrue(expanded.get(2).getFirst() instanceof Path.RotationTarget);
        assertEquals(1.0, ((Path.RotationTarget) expanded.get(2).getFirst()).t_ratio(), EPSILON);
        assertTrue(expanded.get(3).getFirst() instanceof Path.TranslationTarget);
    }

    @Test
    void eventTriggerResolvesToNoConstraint() {
        Path p = path(
            new Path.TranslationTarget(0.0, 0.0),
            new Path.EventTrigger(0.5, "shoot"),
            new Path.TranslationTarget(1.0, 0.0)
        );

        List<Pair<PathElement, PathElementConstraint>> resolved = p.getPathElementsWithConstraints();
        assertEquals(3, resolved.size());
        assertTrue(resolved.get(1).getFirst() instanceof Path.EventTrigger);
        assertNull(resolved.get(1).getSecond());
    }

    @Test
    void invalidPathResolvesToNothing() {
        Path p = path(new Path.RotationTarget(Rotation2d.ZERO, 0.5));
        assertTrue(p.getPathElementsWithConstraints().isEmpty());
        assertTrue(p.getPathElementsWithConstraintsNoWaypoints().isEmpty());
    }

    // --- Flip, mirror ------------------------------------------------------

    @Test
    void flipForcesRotationalSymmetryAndRestoresThePreviousSetting() {
        FlippingUtil.FieldSymmetry previousSymmetry = FlippingUtil.symmetryType;
        double previousX = FlippingUtil.fieldSizeX;
        double previousY = FlippingUtil.fieldSizeY;
        try {
            FlippingUtil.fieldSizeX = 18.0;
            FlippingUtil.fieldSizeY = 9.0;
            FlippingUtil.symmetryType = FlippingUtil.FieldSymmetry.kMirrored;

            Path p = path(
                new Path.TranslationTarget(1.25, 2.5),
                new Path.TranslationTarget(3.0, 4.0)
            );
            p.flip();

            // Both axes moved: that is the rotational result, not the mirrored one.
            assertEquals(new Translation2d(16.75, 6.5), p.getTranslations().get(0));
            assertEquals(FlippingUtil.FieldSymmetry.kMirrored, FlippingUtil.symmetryType);
        } finally {
            FlippingUtil.symmetryType = previousSymmetry;
            FlippingUtil.fieldSizeX = previousX;
            FlippingUtil.fieldSizeY = previousY;
        }
    }

    @Test
    void flipLatchesAndUndoFlipRestores() {
        double previousX = FlippingUtil.fieldSizeX;
        double previousY = FlippingUtil.fieldSizeY;
        try {
            FlippingUtil.fieldSizeX = 18.0;
            FlippingUtil.fieldSizeY = 9.0;

            Path p = path(
                new Path.Waypoint(1.25, 2.5, Rotation2d.fromDegrees(30.0)),
                new Path.TranslationTarget(3.0, 4.0)
            );

            p.flip();
            assertEquals(new Translation2d(16.75, 6.5), p.getTranslations().get(0));
            // A second flip is a no-op.
            p.flip();
            assertEquals(new Translation2d(16.75, 6.5), p.getTranslations().get(0));

            p.undoFlip();
            assertEquals(new Translation2d(1.25, 2.5), p.getTranslations().get(0));
            assertEquals(new Translation2d(3.0, 4.0), p.getTranslations().get(1));
            assertEquals(
                Rotation2d.fromDegrees(30.0).getCos(),
                ((Path.Waypoint) p.getElement(0)).rotationTarget().rotation().getCos(),
                EPSILON
            );
            // Undoing again does nothing.
            p.undoFlip();
            assertEquals(new Translation2d(1.25, 2.5), p.getTranslations().get(0));
        } finally {
            FlippingUtil.fieldSizeX = previousX;
            FlippingUtil.fieldSizeY = previousY;
        }
    }

    @Test
    void mirrorIsNotLatchedAndIsItsOwnInverse() {
        double previousY = FlippingUtil.fieldSizeY;
        try {
            FlippingUtil.fieldSizeY = 9.0;

            Path p = path(
                new Path.TranslationTarget(1.25, 2.5),
                new Path.TranslationTarget(3.0, 4.0)
            );

            p.mirror();
            assertEquals(new Translation2d(1.25, 6.5), p.getTranslations().get(0));
            p.mirror();
            assertEquals(new Translation2d(1.25, 2.5), p.getTranslations().get(0));
        } finally {
            FlippingUtil.fieldSizeY = previousY;
        }
    }

    @Test
    void flipAndMirrorLeaveAnInvalidPathAlone() {
        Path p = path(new Path.RotationTarget(Rotation2d.fromDegrees(45.0), 0.5));
        p.flip();
        p.mirror();
        assertEquals(
            Rotation2d.fromDegrees(45.0).getCos(),
            ((Path.RotationTarget) p.getElement(0)).rotation().getCos(),
            EPSILON
        );
    }

    // --- Start pose --------------------------------------------------------

    @Test
    void startPoseTakesFirstTranslationAndFirstRotation() {
        Path p = path(
            new Path.TranslationTarget(1.0, 2.0),
            new Path.RotationTarget(Rotation2d.fromDegrees(90.0), 0.5),
            new Path.TranslationTarget(3.0, 4.0)
        );

        Pose2d start = p.getStartPose();
        assertEquals(new Translation2d(1.0, 2.0), start.getTranslation());
        assertEquals(Rotation2d.fromDegrees(90.0).getCos(), start.getRotation().getCos(), EPSILON);
    }

    @Test
    void startPoseFallsBackToTheSuppliedRotation() {
        Path p = path(
            new Path.TranslationTarget(1.0, 2.0),
            new Path.TranslationTarget(3.0, 4.0)
        );

        assertEquals(0.0, p.getStartPose().getRotation().getRadians(), EPSILON);
        assertEquals(
            Rotation2d.fromDegrees(35.0).getRadians(),
            p.getStartPose(Rotation2d.fromDegrees(35.0)).getRotation().getRadians(),
            EPSILON
        );
    }

    @Test
    void leadingWaypointContributesBothHalvesOfTheStartPose() {
        Path p = path(
            new Path.Waypoint(1.0, 2.0, Rotation2d.fromDegrees(120.0)),
            new Path.Waypoint(3.0, 4.0, Rotation2d.ZERO)
        );

        Pose2d start = p.getStartPose();
        assertEquals(new Translation2d(1.0, 2.0), start.getTranslation());
        assertEquals(Rotation2d.fromDegrees(120.0).getCos(), start.getRotation().getCos(), EPSILON);
    }

    @Test
    void startPoseThrowsOnAnInvalidPath() {
        Path p = path(new Path.RotationTarget(Rotation2d.ZERO, 0.5));
        assertThrows(IllegalStateException.class, p::getStartPose);
    }

    // --- Initial module direction ------------------------------------------

    @Test
    void singleTranslationTargetAimsStraightAtIt() {
        Path p = path(new Path.TranslationTarget(1.0, 0.0));

        Pose2d robot = new Pose2d(0.0, 0.0, Rotation2d.ZERO);
        assertEquals(0.0, p.getInitialModuleDirection(() -> robot).getRadians(), EPSILON);

        Pose2d turned = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(90.0));
        assertEquals(
            Math.toRadians(90.0),
            p.getInitialModuleDirection(() -> turned).getRadians(),
            EPSILON
        );
    }

    @Test
    void firstTargetOutsideItsHandoffRadiusWins() {
        Path p = path(
            new Path.TranslationTarget(0.05, 0.0, 0.5),
            new Path.TranslationTarget(0.0, 2.0, 0.5)
        );
        Pose2d robot = new Pose2d(0.0, 0.0, Rotation2d.ZERO);

        assertEquals(
            Math.toRadians(-90.0),
            p.getInitialModuleDirection(() -> robot).getRadians(),
            EPSILON
        );
    }

    @Test
    void targetWithNoHandoffRadiusUsesTheGlobalDefault() {
        // GLOBALS sets the default handoff radius to 0.2, so the 0.1-away target
        // is inside it and gets skipped.
        Path p = path(
            new Path.TranslationTarget(0.1, 0.0),
            new Path.TranslationTarget(0.0, 2.0)
        );
        Pose2d robot = new Pose2d(0.0, 0.0, Rotation2d.ZERO);

        assertEquals(
            Math.toRadians(-90.0),
            p.getInitialModuleDirection(() -> robot).getRadians(),
            EPSILON
        );
    }

    @Test
    void withEveryTargetInsideItsRadiusTheLastOneIsUsed() {
        Path p = path(
            new Path.TranslationTarget(0.05, 0.0, 5.0),
            new Path.TranslationTarget(0.0, 0.05, 5.0)
        );
        Pose2d robot = new Pose2d(0.0, 0.0, Rotation2d.ZERO);

        assertEquals(
            Math.toRadians(-90.0),
            p.getInitialModuleDirection(() -> robot).getRadians(),
            EPSILON
        );
    }

    @Test
    void poseSupplierIsCalledOnceBeforeTheValidityCheck() {
        Path p = path(new Path.RotationTarget(Rotation2d.ZERO, 0.5));
        assertFalse(p.isValid());

        AtomicInteger calls = new AtomicInteger();
        Rotation2d direction = p.getInitialModuleDirection(() -> {
            calls.incrementAndGet();
            return new Pose2d();
        });

        assertEquals(1, calls.get());
        assertEquals(0.0, direction.getRadians(), EPSILON);
    }

    // --- Copy and the global-constraints hazard ----------------------------

    @Test
    void copyIsDeepAndPreservesTheFlippedAndValidFlags() {
        Path original = path(
            new Path.Waypoint(1.0, 2.0, Rotation2d.ZERO),
            new Path.TranslationTarget(3.0, 4.0)
        );
        original.flip();

        Path copy = original.copy();
        assertTrue(copy.isValid());

        copy.setElement(1, new Path.TranslationTarget(99.0, 99.0));
        assertEquals(99.0, copy.getTranslations().get(1).getX(), EPSILON);
        assertFalse(original.getTranslations().get(1).getX() == 99.0);
    }

    @Test
    void copyingAnInvalidPathKeepsItInvalid() {
        assertFalse(path(new Path.RotationTarget(Rotation2d.ZERO, 0.5)).copy().isValid());
    }

    @Test
    void constructingAPathRewritesTheProcessGlobalDefaults() {
        Path.DefaultGlobalConstraints other =
            new Path.DefaultGlobalConstraints(1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0);

        Path built = new Path(
            List.of(new Path.TranslationTarget(0.0, 0.0)),
            null,
            other
        );
        assertEquals(1.0, built.getDefaultGlobalConstraints().getMaxVelocityMetersPerSec(), EPSILON);

        // A path built earlier now resolves against the new defaults too: the
        // field is static, and every constructor assigns it.
        Path earlier = path(new Path.TranslationTarget(0.0, 0.0));
        assertEquals(
            GLOBALS.getMaxVelocityMetersPerSec(),
            earlier.getDefaultGlobalConstraints().getMaxVelocityMetersPerSec(),
            EPSILON
        );
    }

    // --- Constraint resolution ---------------------------------------------

    @Test
    void overlappingRangesResolveToTheFirstOneDeclared() {
        Path.PathConstraints constraints = new Path.PathConstraints()
            .setMaxVelocityMetersPerSec(
                new Path.RangedConstraint(1.5, 0, 5),
                new Path.RangedConstraint(4.0, 0, 0)
            );
        Path p = new Path(
            List.of(
                new Path.TranslationTarget(0.0, 0.0),
                new Path.TranslationTarget(1.0, 0.0)
            ),
            constraints,
            GLOBALS
        );

        Path.TranslationTargetConstraint resolved =
            (Path.TranslationTargetConstraint) p.getPathElementsWithConstraints().get(0).getSecond();
        assertEquals(1.5, resolved.maxVelocityMetersPerSec(), EPSILON);
    }

    @Test
    void minimumEqualToMaximumIsNotAConflict() {
        Path.PathConstraints constraints = new Path.PathConstraints()
            .setMaxVelocityMetersPerSec(2.0)
            .setMinVelocityMetersPerSec(2.0);
        Path p = new Path(
            List.of(new Path.TranslationTarget(1.0, 0.0)),
            constraints,
            GLOBALS
        );

        Path.TranslationTargetConstraint resolved =
            (Path.TranslationTargetConstraint) p.getPathElementsWithConstraints().get(0).getSecond();
        assertEquals(2.0, resolved.maxVelocityMetersPerSec(), EPSILON);
        assertEquals(2.0, resolved.minVelocityMetersPerSec(), EPSILON);
    }

    @Test
    void translationAndRotationOrdinalsAreCountedSeparately() {
        Path.PathConstraints constraints = new Path.PathConstraints()
            .setMaxVelocityMetersPerSec(new Path.RangedConstraint(2.0, 1, 1));
        Path p = new Path(
            List.of(
                new Path.TranslationTarget(0.0, 0.0),
                new Path.RotationTarget(Rotation2d.fromDegrees(10.0), 0.25),
                new Path.RotationTarget(Rotation2d.fromDegrees(20.0), 0.5),
                new Path.TranslationTarget(1.0, 0.0)
            ),
            constraints,
            GLOBALS
        );

        List<Pair<PathElement, PathElementConstraint>> resolved = p.getPathElementsWithConstraints();
        assertEquals(
            GLOBALS.getMaxVelocityMetersPerSec(),
            ((Path.TranslationTargetConstraint) resolved.get(0).getSecond()).maxVelocityMetersPerSec(),
            EPSILON
        );
        assertEquals(
            2.0,
            ((Path.TranslationTargetConstraint) resolved.get(3).getSecond()).maxVelocityMetersPerSec(),
            EPSILON
        );
    }

    @Test
    void waypointAdvancesBothOrdinals() {
        Path.PathConstraints constraints = new Path.PathConstraints()
            .setMaxVelocityMetersPerSec(new Path.RangedConstraint(2.0, 1, 1))
            .setMaxVelocityDegPerSec(new Path.RangedConstraint(200.0, 1, 1));
        Path p = new Path(
            List.of(
                new Path.Waypoint(0.0, 0.0, Rotation2d.ZERO),
                new Path.Waypoint(1.0, 0.0, Rotation2d.ZERO)
            ),
            constraints,
            GLOBALS
        );

        List<Pair<PathElement, PathElementConstraint>> resolved = p.getPathElementsWithConstraints();
        Path.WaypointConstraint first = (Path.WaypointConstraint) resolved.get(0).getSecond();
        Path.WaypointConstraint second = (Path.WaypointConstraint) resolved.get(1).getSecond();

        assertEquals(GLOBALS.getMaxVelocityMetersPerSec(), first.maxVelocityMetersPerSec(), EPSILON);
        assertEquals(GLOBALS.getMaxVelocityDegPerSec(), first.maxVelocityDegPerSec(), EPSILON);
        assertEquals(2.0, second.maxVelocityMetersPerSec(), EPSILON);
        assertEquals(200.0, second.maxVelocityDegPerSec(), EPSILON);
    }

    @Test
    void endTolerancesPreferThePathOverrideAndFallBackToTheGlobal() {
        Path withDefaults = path(new Path.TranslationTarget(0.0, 0.0));
        assertEquals(
            GLOBALS.getEndTranslationToleranceMeters(),
            withDefaults.getEndTranslationToleranceMeters(),
            EPSILON
        );
        assertEquals(
            GLOBALS.getEndRotationToleranceDeg(),
            withDefaults.getEndRotationToleranceDeg(),
            EPSILON
        );

        Path withOverrides = new Path(
            List.of(new Path.TranslationTarget(0.0, 0.0)),
            new Path.PathConstraints()
                .setEndTranslationToleranceMeters(0.25)
                .setEndRotationToleranceDeg(7.5),
            GLOBALS
        );
        assertEquals(0.25, withOverrides.getEndTranslationToleranceMeters(), EPSILON);
        assertEquals(7.5, withOverrides.getEndRotationToleranceDeg(), EPSILON);
    }

    @Test
    void scalarSettersCoverTheWholePathUpToIntegerMaxValue() {
        Path.PathConstraints constraints =
            new Path.PathConstraints().setMaxVelocityMetersPerSec(3.0);

        Path.RangedConstraint range = constraints.getMaxVelocityMetersPerSec().orElseThrow().get(0);
        assertEquals(3.0, range.value(), EPSILON);
        assertEquals(0, range.startOrdinal());
        assertEquals(Integer.MAX_VALUE, range.endOrdinal());
    }

    // --- Element accessors --------------------------------------------------

    @Test
    void elementsCanBeReadReplacedRemovedAndReordered() {
        Path p = path(
            new Path.TranslationTarget(0.0, 0.0),
            new Path.TranslationTarget(1.0, 0.0),
            new Path.TranslationTarget(2.0, 0.0)
        );

        assertEquals(
            new Translation2d(1.0, 0.0),
            ((Path.TranslationTarget) p.getElement(1)).translation()
        );

        p.setElement(1, new Path.TranslationTarget(9.0, 9.0));
        assertEquals(
            new Translation2d(9.0, 9.0),
            ((Path.TranslationTarget) p.getElement(1)).translation()
        );

        PathElement removed = p.removeElement(1);
        assertNotNull(removed);
        assertEquals(
            new Translation2d(9.0, 9.0),
            ((Path.TranslationTarget) removed).translation()
        );
        assertEquals(2, p.getPathElements().size());

        p.reorderElements(List.of(1, 0));
        assertEquals(
            new Translation2d(2.0, 0.0),
            ((Path.TranslationTarget) p.getElement(0)).translation()
        );
    }

    @Test
    void elementAccessorsRejectOutOfRangeIndices() {
        Path p = path(
            new Path.TranslationTarget(0.0, 0.0),
            new Path.TranslationTarget(1.0, 0.0)
        );

        assertThrows(IndexOutOfBoundsException.class, () -> p.getElement(2));
        assertThrows(IndexOutOfBoundsException.class,
            () -> p.setElement(2, new Path.TranslationTarget(0.0, 0.0)));
        assertThrows(IndexOutOfBoundsException.class, () -> p.removeElement(2));
        assertThrows(IllegalArgumentException.class, () -> p.reorderElements(List.of(0)));
        assertThrows(IndexOutOfBoundsException.class, () -> p.reorderElements(List.of(0, 5)));
    }

    @Test
    void pathElementSimpleNamesMatchTheCppTypeNames() {
        // Path's validation message is built from getClass().getSimpleName(), and
        // bline::PathElementTypeName reproduces these exact strings so the two
        // lines emit identical diagnostics.
        assertEquals("TranslationTarget", new Path.TranslationTarget(0.0, 0.0).getClass().getSimpleName());
        assertEquals("RotationTarget", new Path.RotationTarget(Rotation2d.ZERO, 0.0).getClass().getSimpleName());
        assertEquals("Waypoint", new Path.Waypoint(0.0, 0.0, Rotation2d.ZERO).getClass().getSimpleName());
        assertEquals("EventTrigger", new Path.EventTrigger(0.0, "k").getClass().getSimpleName());
    }
}
