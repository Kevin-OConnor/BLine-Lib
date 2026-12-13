package bline.parity;

import bline.field.FlippingUtil;
import bline.following.HolonomicRateLimiter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * The Java half of the leaf-utility parity fixture.
 *
 * <p>{@code src/test/resources/parity/leaf-utilities.txt} is a plain-text table of
 * input vectors and the outputs this line produces for them. This test recomputes
 * every output from the recorded inputs and asserts it bit-for-bit; the Catch2
 * suite in {@code src/test/native/cpp/LeafUtilityParityTest.cpp} reads the same
 * file and asserts the same outputs to a tight tolerance. That is what makes it a
 * cross-language contract rather than two independent sets of expectations: the
 * inputs live in exactly one place, and neither line can drift without a failure.
 *
 * <p>Regenerate after a deliberate behavior change with
 * {@code ./gradlew regenerateParityFixtures}, and read the resulting diff as the
 * record of what changed.
 *
 * <p>Rotations are recorded as a cosine/sine pair <em>and</em> as radians. Both
 * halves are asserted, because as of WPILib 2027 alpha 7 both lines represent a
 * {@code Rotation2d} the same way -- cosine and sine only, with {@code getRadians()}
 * and {@code Rotation2d::Radians()} both derived through {@code atan2} -- so they
 * agree on all three even for rotations handed in outside (-pi, pi]. That is a
 * change from 2026, where the Java class also carried the raw radian value it was
 * constructed from and so reported it back unnormalized. Asserting the radians is
 * what keeps a future WPILib release quietly reintroducing that asymmetry from
 * going unnoticed until the phase 5 trace comparison. See
 * {@link #bothLinesNormalizeRotationsIdentically()}.
 */
class LeafUtilityParityTest {
    /**
     * Read from the source tree rather than the classpath copy, so that
     * regeneration and verification are always looking at one file.
     */
    static final Path FIXTURE = Path.of("src", "test", "resources", "parity", "leaf-utilities.txt");

    @AfterEach
    void restoreFieldDefaults() {
        FlippingUtil.symmetryType = FlippingUtil.FieldSymmetry.kRotational;
        FlippingUtil.fieldSizeX = 16.54;
        FlippingUtil.fieldSizeY = 8.07;
    }

    @Test
    void fixtureExistsAndIsNotEmpty() throws IOException {
        assertTrue(Files.exists(FIXTURE), FIXTURE + " is missing; run ./gradlew regenerateParityFixtures");
        assertFalse(readRecords().isEmpty(), FIXTURE + " has no records");
    }

    @Test
    void everyRecordedOutputMatchesThisLine() throws IOException {
        for (String[] record : readRecords()) {
            verify(record);
        }
    }

    /**
     * Pins the representation both lines share, so that a WPILib release which
     * gives the Java {@code Rotation2d} back its own stored radian value fails here
     * rather than during the phase 5 trace comparison.
     */
    @Test
    void bothLinesNormalizeRotationsIdentically() {
        Rotation2d wide = Rotation2d.fromRadians(4.0);
        // Alpha 7 stores only the cosine and sine, so a rotation handed in outside
        // (-pi, pi] comes back normalized -- the same thing the C++ line does,
        // because Rotation2d::Radians() is atan2(sin, cos) there too.
        assertEquals(4.0 - 2 * Math.PI, wide.getRadians(), 1e-15);
        assertEquals(Math.atan2(wide.getSin(), wide.getCos()), wide.getRadians(), 0.0);
        assertEquals(Math.cos(4.0), wide.getCos(), 1e-15);
        assertEquals(Math.sin(4.0), wide.getSin(), 1e-15);
    }

    // ------------------------------------------------------------------
    // Verification
    // ------------------------------------------------------------------

    private static void verify(String[] f) {
        switch (f[0]) {
            case "FLIP_POSITION" -> {
                FlippingUtil.symmetryType = symmetry(f[1]);
                FlippingUtil.fieldSizeX = num(f[2]);
                FlippingUtil.fieldSizeY = num(f[3]);
                Translation2d out = FlippingUtil.flipFieldPosition(new Translation2d(num(f[4]), num(f[5])));
                same(f, "x", num(f[6]), out.getX());
                same(f, "y", num(f[7]), out.getY());
            }
            case "FLIP_ROTATION" -> {
                FlippingUtil.symmetryType = symmetry(f[1]);
                Rotation2d out = FlippingUtil.flipFieldRotation(Rotation2d.fromRadians(num(f[2])));
                same(f, "cos", num(f[3]), out.getCos());
                same(f, "sin", num(f[4]), out.getSin());
                same(f, "radians", num(f[5]), out.getRadians());
            }
            case "MIRROR_POSITION" -> {
                FlippingUtil.fieldSizeY = num(f[1]);
                Translation2d out = FlippingUtil.mirrorFieldPosition(new Translation2d(num(f[2]), num(f[3])));
                same(f, "x", num(f[4]), out.getX());
                same(f, "y", num(f[5]), out.getY());
            }
            case "MIRROR_ROTATION" -> {
                Rotation2d out = FlippingUtil.mirrorFieldRotation(Rotation2d.fromRadians(num(f[1])));
                same(f, "cos", num(f[2]), out.getCos());
                same(f, "sin", num(f[3]), out.getSin());
                same(f, "radians", num(f[4]), out.getRadians());
            }
            case "FLIP_SPEEDS" -> {
                FlippingUtil.symmetryType = symmetry(f[1]);
                ChassisVelocities out = FlippingUtil.flipFieldSpeeds(
                    new ChassisVelocities(num(f[2]), num(f[3]), num(f[4])));
                same(f, "vx", num(f[5]), out.vx);
                same(f, "vy", num(f[6]), out.vy);
                same(f, "omega", num(f[7]), out.omega);
            }
            case "FLIP_FEEDFORWARDS", "FLIP_FEEDFORWARD_YS" -> {
                FlippingUtil.symmetryType = symmetry(f[1]);
                int n = Integer.parseInt(f[2]);
                double[] in = new double[n];
                for (int i = 0; i < n; i++) {
                    in[i] = num(f[3 + i]);
                }
                double[] out = f[0].equals("FLIP_FEEDFORWARDS")
                    ? FlippingUtil.flipFeedforwards(in)
                    : FlippingUtil.flipFeedforwardYs(in);
                assertEquals(n, out.length, () -> describe(f) + ": length");
                for (int i = 0; i < n; i++) {
                    same(f, "[" + i + "]", num(f[3 + n + i]), out[i]);
                }
            }
            case "RATE_LIMIT" -> {
                ChassisVelocities out = HolonomicRateLimiter.limit(
                    new ChassisVelocities(num(f[1]), num(f[2]), num(f[3])),
                    new ChassisVelocities(num(f[4]), num(f[5]), num(f[6])),
                    num(f[7]), num(f[8]), num(f[9]), num(f[10]), num(f[11]));
                same(f, "vx", num(f[12]), out.vx);
                same(f, "vy", num(f[13]), out.vy);
                same(f, "omega", num(f[14]), out.omega);
            }
            case "CLAMP" -> same(f, "clamp", num(f[4]), Math.clamp(num(f[1]), num(f[2]), num(f[3])));
            case "MIN" -> same(f, "min", num(f[3]), Math.min(num(f[1]), num(f[2])));
            case "MAX" -> same(f, "max", num(f[3]), Math.max(num(f[1]), num(f[2])));
            default -> fail("unknown fixture record type " + f[0]);
        }
    }

    /**
     * Bit-exact, deliberately. This line generated these values from these inputs,
     * so any difference at all means this line changed, which is what the fixture
     * is here to catch. The C++ side is the one that gets a tolerance.
     */
    private static void same(String[] record, String field, double expected, double actual) {
        if (Double.compare(expected, actual) != 0) {
            fail(describe(record) + ": " + field + " expected " + hex(expected)
                + " (" + expected + ") but was " + hex(actual) + " (" + actual + ")");
        }
    }

    private static String describe(String[] record) {
        return String.join(" ", record);
    }

    // ------------------------------------------------------------------
    // Fixture I/O, shared with the regeneration entry point
    // ------------------------------------------------------------------

    static List<String[]> readRecords() throws IOException {
        List<String[]> records = new ArrayList<>();
        for (String line : Files.readAllLines(FIXTURE, StandardCharsets.UTF_8)) {
            String trimmed = line.strip();
            if (trimmed.isEmpty() || trimmed.startsWith("#")) {
                continue;
            }
            records.add(trimmed.split("\\s+"));
        }
        return records;
    }

    static FlippingUtil.FieldSymmetry symmetry(String token) {
        return switch (token) {
            case "rotational" -> FlippingUtil.FieldSymmetry.kRotational;
            case "mirrored" -> FlippingUtil.FieldSymmetry.kMirrored;
            default -> throw new IllegalArgumentException("unknown symmetry " + token);
        };
    }

    /**
     * Values are written as hexadecimal floating point so the fixture round-trips
     * every double exactly. Decimal would make the file prettier and the contract
     * weaker.
     */
    static double num(String token) {
        return Double.parseDouble(token);
    }

    static String hex(double value) {
        return Double.toHexString(value);
    }
}
