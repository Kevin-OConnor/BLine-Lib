package frc.robot.lib.BLine;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.json.simple.parser.ParseException;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Pins the {@code JsonUtils} behaviors the C++ line asserts in
 * {@code src/test/native/cpp/JsonUtilsTest.cpp}.
 *
 * <p>Same purpose as {@link PathBehaviorTest}: the C++ loader was written against
 * a reading of this class, and a reading is not evidence. These are the claims
 * that reading makes which the existing {@code JsonUtilsTest} never checked --
 * the coercion rules, the per-element defaults, what counts as malformed, and
 * what a JSON null does.
 *
 * <p>One claim is deliberately not shared. When several objects in a document
 * could answer the same lookup, the winner depends on the order a JSON object's
 * members are iterated, and the two lines genuinely differ: {@code JSONObject} is
 * a {@code HashMap} here, while {@code wpi::util::json} stores members in a
 * {@code std::map}. {@link #ambiguousDocumentsResolveDifferentlyFromTheCppLine()}
 * asserts what this line does and names what the other one does, so the
 * divergence is pinned on both sides rather than glossed over.
 */
class JsonUtilsBehaviorTest {
    @TempDir
    java.nio.file.Path tempDir;

    private static final Path.DefaultGlobalConstraints GLOBALS =
        new Path.DefaultGlobalConstraints(4.0, 6.0, 720.0, 1440.0, 0.05, 2.0, 0.2);

    private static final double EPSILON = 1e-9;

    @AfterEach
    void restoreGlobals() {
        Path.setDefaultGlobalConstraints(GLOBALS);
    }

    // --- Coercion ----------------------------------------------------------

    @Test
    void numericStringsAreCoercedAndTrimmed() throws IOException {
        writeConfig("""
            {
              "kinematic_constraints": {
                "default_max_velocity_meters_per_sec": "3.75",
                "default_max_acceleration_meters_per_sec2": "  4.25  "
              }
            }
            """);

        Path.DefaultGlobalConstraints constraints =
            JsonUtils.loadGlobalConstraints(tempDir.toFile());

        assertEquals(3.75, constraints.getMaxVelocityMetersPerSec(), EPSILON);
        assertEquals(4.25, constraints.getMaxAccelerationMetersPerSec2(), EPSILON);
    }

    @Test
    void nonNumericStringsFallBack() throws IOException {
        writeConfig("""
            {
              "kinematic_constraints": {
                "default_max_velocity_meters_per_sec": "fast"
              }
            }
            """);

        Path.DefaultGlobalConstraints constraints =
            JsonUtils.loadGlobalConstraints(tempDir.toFile());

        // The library fallback, not the document.
        assertEquals(4.5, constraints.getMaxVelocityMetersPerSec(), EPSILON);
    }

    @Test
    void trailingGarbageInANumericStringIsRejected() throws IOException {
        writeConfig("""
            {
              "kinematic_constraints": {
                "default_max_velocity_meters_per_sec": "3.5 m/s"
              }
            }
            """);

        Path.DefaultGlobalConstraints constraints =
            JsonUtils.loadGlobalConstraints(tempDir.toFile());

        assertEquals(4.5, constraints.getMaxVelocityMetersPerSec(), EPSILON);
    }

    @Test
    void jsonNullIsTreatedAsAbsentAndDoesNotStopTheRecursiveSearch() throws IOException {
        writeConfig("""
            {
              "kinematic_constraints": {
                "default_max_velocity_meters_per_sec": null
              },
              "elsewhere": {
                "max_velocity_meters_per_sec": 2.75
              }
            }
            """);

        Path.DefaultGlobalConstraints constraints =
            JsonUtils.loadGlobalConstraints(tempDir.toFile());

        assertEquals(2.75, constraints.getMaxVelocityMetersPerSec(), EPSILON);
    }

    // --- Element defaults ---------------------------------------------------

    @Test
    void elementDefaultsMatchTheCppLine() throws ParseException {
        Path path = JsonUtils.loadPath(parseJson("""
            {
              "path_elements": [
                { "type": "translation", "x_meters": 0.0, "y_meters": 0.0 },
                { "type": "rotation", "rotation_radians": 1.0 },
                { "type": "event_trigger", "lib_key": "k" },
                { "type": "translation", "x_meters": 1.0, "y_meters": 0.0 }
              ]
            }
            """), GLOBALS);

        List<Path.PathElement> elements = path.getPathElements();
        assertEquals(4, elements.size());

        // An absent t_ratio is 0.5, not 0.
        assertEquals(0.5, ((Path.RotationTarget) elements.get(1)).t_ratio(), EPSILON);
        assertEquals(0.5, ((Path.EventTrigger) elements.get(2)).t_ratio(), EPSILON);
        // An absent profiled_rotation is false, the opposite of the
        // RotationTarget convenience constructor's own default.
        assertFalse(((Path.RotationTarget) elements.get(1)).profiledRotation());
        // An absent handoff radius stays empty rather than becoming zero.
        assertTrue(((Path.TranslationTarget) elements.get(0))
            .intermediateHandoffRadiusMeters().isEmpty());
    }

    @Test
    void malformedElementsAreSkippedRatherThanFatal() throws ParseException {
        Path path = JsonUtils.loadPath(parseJson("""
            {
              "path_elements": [
                { "type": "translation", "x_meters": 0.0, "y_meters": 0.0 },
                { "type": "event_trigger", "t_ratio": 0.5 },
                { "type": "waypoint", "translation_target": { "x_meters": 1.0, "y_meters": 1.0 } },
                "not an object",
                { "type": "unknown_kind" },
                { "type": "translation", "x_meters": 2.0, "y_meters": 0.0 }
              ]
            }
            """), GLOBALS);

        // Event trigger with no lib_key, waypoint with no rotation_target, a
        // non-object entry and an unrecognized type are all dropped.
        assertEquals(2, path.getPathElements().size());
        assertTrue(path.isValid());
    }

    @Test
    void aDocumentWithNoPathElementsYieldsAnEmptyInvalidPath() throws ParseException {
        Path path = JsonUtils.loadPath(parseJson("""
            { "constraints": {} }
            """), GLOBALS);

        assertTrue(path.getPathElements().isEmpty());
        assertFalse(path.isValid());
    }

    // --- Constraints --------------------------------------------------------

    @Test
    void documentGlobalConstraintsWinOverTheArgument() throws ParseException {
        Path path = JsonUtils.loadPath(parseJson("""
            {
              "path_elements": [
                { "type": "translation", "x_meters": 0.0, "y_meters": 0.0 },
                { "type": "translation", "x_meters": 1.0, "y_meters": 0.0 }
              ],
              "default_global_constraints": {
                "kinematic_constraints": {
                  "default_max_velocity_meters_per_sec": 9.5,
                  "default_max_acceleration_meters_per_sec2": 9.6,
                  "default_max_velocity_deg_per_sec": 950.0,
                  "default_max_acceleration_deg_per_sec2": 1950.0,
                  "default_end_translation_tolerance_meters": 0.09,
                  "default_end_rotation_tolerance_deg": 9.1,
                  "default_intermediate_handoff_radius_meters": 0.91
                }
              }
            }
            """), new Path.DefaultGlobalConstraints(1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0));

        assertEquals(9.5, path.getDefaultGlobalConstraints().getMaxVelocityMetersPerSec(), EPSILON);
    }

    @Test
    void aRangedConstraintEntryMissingAFieldIsSkipped() throws ParseException {
        Path path = JsonUtils.loadPath(parseJson("""
            {
              "path_elements": [
                { "type": "translation", "x_meters": 0.0, "y_meters": 0.0 },
                { "type": "translation", "x_meters": 1.0, "y_meters": 0.0 }
              ],
              "constraints": {
                "max_velocity_meters_per_sec": [
                  { "value": 1.0, "start_ordinal": 0 },
                  { "value": 2.0, "start_ordinal": 0, "end_ordinal": 1 }
                ]
              }
            }
            """), GLOBALS);

        Path.PathConstraints constraints = path.getPathConstraints();
        assertEquals(1, constraints.getMaxVelocityMetersPerSec().orElseThrow().size());
        assertEquals(2.0, constraints.getMaxVelocityMetersPerSec().orElseThrow().get(0).value(), EPSILON);
    }

    @Test
    void anEmptyRangedConstraintArrayLeavesTheConstraintUnset() throws ParseException {
        Path path = JsonUtils.loadPath(parseJson("""
            {
              "path_elements": [
                { "type": "translation", "x_meters": 0.0, "y_meters": 0.0 },
                { "type": "translation", "x_meters": 1.0, "y_meters": 0.0 }
              ],
              "constraints": { "max_velocity_meters_per_sec": [] }
            }
            """), GLOBALS);

        assertTrue(path.getPathConstraints().getMaxVelocityMetersPerSec().isEmpty());
    }

    @Test
    void theBestScoringObjectWinsRegardlessOfPosition() throws IOException {
        writeConfig("""
            {
              "sparse": { "max_velocity_meters_per_sec": 1.0 },
              "rich": {
                "max_velocity_meters_per_sec": 8.0,
                "max_acceleration_meters_per_sec2": 8.5,
                "max_velocity_deg_per_sec": 800.0
              }
            }
            """);

        Path.DefaultGlobalConstraints constraints =
            JsonUtils.loadGlobalConstraints(tempDir.toFile());

        assertEquals(8.0, constraints.getMaxVelocityMetersPerSec(), EPSILON);
        assertEquals(8.5, constraints.getMaxAccelerationMetersPerSec2(), EPSILON);
        assertEquals(800.0, constraints.getMaxVelocityDegPerSec(), EPSILON);
    }

    /**
     * Pins the one place the two lines genuinely disagree.
     *
     * <p>Two sibling objects tie on score, so the winner is whichever the search
     * visits first, and neither line visits in document order. {@code JSONObject}
     * is a {@code HashMap}, which for exactly these two keys iterates
     * {@code [bb, alpha]}; {@code wpi::util::json} stores members in a
     * {@code std::map}, so the C++ line visits {@code alpha} first and resolves
     * to 2.0 instead.
     *
     * <p>The key pair is chosen to make that visible -- most pairs happen to
     * agree. Asserting both halves means a change to either line's traversal is
     * a test failure rather than a silent behavior change.
     */
    @Test
    void ambiguousDocumentsResolveDifferentlyFromTheCppLine() throws IOException {
        writeConfig("""
            {
              "bb": { "max_velocity_meters_per_sec": 1.0 },
              "alpha": { "max_velocity_meters_per_sec": 2.0 }
            }
            """);

        double resolved = JsonUtils.loadGlobalConstraints(tempDir.toFile())
            .getMaxVelocityMetersPerSec();

        // The C++ line answers 2.0 for this same document; see
        // src/test/native/cpp/JsonUtilsTest.cpp.
        assertEquals(1.0, resolved, EPSILON);
    }

    // --- Failures -----------------------------------------------------------

    @Test
    void unparseableJsonThrows() {
        assertThrows(RuntimeException.class,
            () -> JsonUtils.loadPathFromJsonString("{ not json", GLOBALS));
    }

    @Test
    void aMissingFileThrows() {
        assertThrows(RuntimeException.class,
            () -> JsonUtils.loadGlobalConstraints(tempDir.resolve("absent").toFile()));
        assertThrows(RuntimeException.class,
            () -> JsonUtils.loadPath(tempDir.toFile(), "nope.json"));
    }

    // --- Helpers ------------------------------------------------------------

    private void writeConfig(String json) throws IOException {
        Files.writeString(tempDir.resolve("config.json"), json, StandardCharsets.UTF_8);
    }

    private static JSONObject parseJson(String json) throws ParseException {
        return (JSONObject) new JSONParser().parse(json);
    }
}
