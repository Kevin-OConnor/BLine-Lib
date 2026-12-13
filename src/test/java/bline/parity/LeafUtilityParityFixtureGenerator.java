package bline.parity;

import bline.field.FlippingUtil;
import bline.following.HolonomicRateLimiter;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;

/**
 * Writes {@code src/test/resources/parity/leaf-utilities.txt} from the Java line.
 *
 * <p>Run it with {@code ./gradlew regenerateParityFixtures}. It is the only thing
 * that may write that file: the Java line is the reference implementation, so the
 * fixture records what Java does and both suites are then held to it. See
 * {@link LeafUtilityParityTest} for the verification half.
 *
 * <p>The input vectors live here, in code, rather than in the fixture, so that
 * adding a case is a code change reviewed alongside the outputs it produces. They
 * are chosen to cover the branch structure of both utilities plus the numeric edge
 * cases CPP_PORT_PLAN.md section 7 and its successors names: signed zeros and NaN through
 * {@code Math.clamp}, {@code atan2(0, 0)}, a non-positive {@code dt}, the strict
 * {@code >} that decides whether translational scaling happens at all, and
 * rotations outside (-pi, pi] where the two lines have to agree on normalization.
 */
public final class LeafUtilityParityFixtureGenerator {
    private static final double[] ROTATIONS_RAD = {
        0.0,
        Math.PI / 2,
        -Math.PI / 2,
        Math.PI,
        -Math.PI,
        0.1,
        -0.1,
        2.5,
        -2.5,
        // Deliberately outside (-pi, pi]. Both lines normalize on the way back
        // out, so these pin that they normalize the same way.
        4.0,
        -4.0,
        3 * Math.PI,
    };

    private static final double[][] POSITIONS = {
        {0.0, 0.0},
        {1.25, 2.50},
        {16.54, 8.07},
        {-1.5, 3.25},
        {8.27, 4.035},
    };

    private static final double[][] FIELD_SIZES = {
        {16.54, 8.07},
        {18.0, 9.0},
        {0.0, 0.0},
    };

    private static final double[][] SPEEDS = {
        {0.0, 0.0, 0.0},
        {1.0, -2.0, 3.0},
        {-1.5, 0.25, -0.75},
    };

    private static final double[][] FEEDFORWARDS = {
        {},
        {5.5},
        {1.0, 2.0},
        // The length the Java switch falls through with a `// idk`.
        {1.0, 2.0, 3.0},
        {1.0, 2.0, 3.0, 4.0},
    };

    /**
     * {desiredVx, desiredVy, desiredOmega, lastVx, lastVy, lastOmega, dt,
     * maxTranslationalAccel, maxAngularAccel, maxTranslationalVel, maxAngularVel}
     */
    private static final double[][] RATE_LIMIT_CASES = {
        // Nominal: nothing binds.
        {1.0, 0.5, 0.3, 0.9, 0.4, 0.2, 0.02, 4.0, 8.0, 5.0, 6.28},
        // Translational velocity scaling binds.
        {10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.02, 4.0, 8.0, 5.0, 6.28},
        // Exactly at the translational limit: hypot(3, 4) is 5.0 exactly, and the
        // comparison is a strict >, so no scaling should happen.
        {3.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.02, 4.0, 8.0, 5.0, 6.28},
        // Angular velocity clamp binds, positive and negative.
        {0.0, 0.0, 20.0, 0.0, 0.0, 0.0, 0.02, 4.0, 8.0, 5.0, 6.28},
        {0.0, 0.0, -20.0, 0.0, 0.0, 0.0, 0.02, 4.0, 8.0, 5.0, 6.28},
        // dt of zero and dt negative: velocity limiting only, early return.
        {10.0, 0.0, 7.0, 1.0, 1.0, 1.0, 0.0, 4.0, 8.0, 5.0, 6.28},
        {10.0, 0.0, 7.0, 1.0, 1.0, 1.0, -0.02, 4.0, 8.0, 5.0, 6.28},
        // Velocity limiting disabled through either guard.
        {10.0, 0.0, 20.0, 0.0, 0.0, 0.0, 0.02, 4.0, 8.0, 0.0, 6.28},
        {10.0, 0.0, 20.0, 0.0, 0.0, 0.0, 0.02, 4.0, 8.0, 5.0, 0.0},
        {10.0, 0.0, 20.0, 0.0, 0.0, 0.0, 0.02, 4.0, 8.0, -1.0, -1.0},
        // Zero velocity delta: theta comes from atan2(0, 0).
        {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.02, 4.0, 8.0, 5.0, 6.28},
        // Deceleration toward zero.
        {0.0, 0.0, 0.0, 3.0, 2.0, 1.0, 0.02, 4.0, 8.0, 5.0, 6.28},
        // Translational acceleration binds along a diagonal.
        {5.0, 5.0, 0.0, 0.0, 0.0, 0.0, 0.02, 4.0, 8.0, 9.0, 6.28},
        // Angular acceleration binds negative.
        {0.0, 0.0, -10.0, 0.0, 0.0, 0.0, 0.02, 4.0, 8.0, 5.0, 20.0},
        // Tiny dt: the division blows the desired acceleration well past the cap.
        {1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1e-6, 4.0, 8.0, 5.0, 6.28},
        // Negative last speeds, so every delta changes sign.
        {-1.0, -1.0, -1.0, 1.0, 1.0, 1.0, 0.02, 4.0, 8.0, 5.0, 6.28},
        // A zero acceleration cap: Math.clamp(v, 0, 0) is legal and pins the output
        // to the previous speeds.
        {1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.02, 0.0, 8.0, 5.0, 6.28},
        // A zero angular acceleration cap, which makes the clamp bounds -0.0 and
        // +0.0. That is the signed-zero path through Math.clamp.
        {1.0, 1.0, 5.0, 0.0, 0.0, 0.0, 0.02, 4.0, 0.0, 5.0, 6.28},
    };

    /** {value, min, max} triples that Math.clamp accepts. */
    private static final double[][] CLAMP_CASES = {
        {5.0, 0.0, 10.0},
        {-5.0, 0.0, 10.0},
        {15.0, 0.0, 10.0},
        {Double.NaN, 0.0, 10.0},
        {1.0, 2.0, 2.0},
        {3.0, -0.0, 0.0},
        {-0.0, -0.0, 0.0},
        {0.0, -0.0, 0.0},
        {Double.POSITIVE_INFINITY, 0.0, 10.0},
        {Double.NEGATIVE_INFINITY, 0.0, 10.0},
    };

    /** {a, b} pairs for Math.min and Math.max. */
    private static final double[][] MIN_MAX_CASES = {
        {1.0, 2.0},
        {2.0, 1.0},
        {-0.0, 0.0},
        {0.0, -0.0},
        {-0.0, -0.0},
        {Double.NaN, 1.0},
        {1.0, Double.NaN},
        {Double.POSITIVE_INFINITY, 1.0},
        {Double.NEGATIVE_INFINITY, 1.0},
    };

    private LeafUtilityParityFixtureGenerator() {}

    public static void main(String[] args) throws IOException {
        List<String> lines = new ArrayList<>();
        lines.add("# BLine-Lib leaf-utility parity fixture.");
        lines.add("#");
        lines.add("# Generated from the Java line by LeafUtilityParityFixtureGenerator; do not hand-edit.");
        lines.add("# Regenerate with: ./gradlew regenerateParityFixtures");
        lines.add("#");
        lines.add("# Verified by src/test/java/frc/robot/lib/BLine/LeafUtilityParityTest.java (bit-exact)");
        lines.add("# and by src/test/native/cpp/LeafUtilityParityTest.cpp (to a tight tolerance).");
        lines.add("#");
        lines.add("# Every number is a hexadecimal double, so the file round-trips exactly.");
        lines.add("# Rotations are recorded as a cosine/sine pair and as radians. As of WPILib");
        lines.add("# 2027 alpha 7 both lines store a Rotation2d as cosine and sine only and derive");
        lines.add("# radians with atan2, so all three agree across languages even for inputs");
        lines.add("# outside (-pi, pi]. See the class javadoc on LeafUtilityParityTest.");

        FlippingUtil.FieldSymmetry previousSymmetry = FlippingUtil.symmetryType;
        double previousFieldSizeX = FlippingUtil.fieldSizeX;
        double previousFieldSizeY = FlippingUtil.fieldSizeY;
        try {
            appendFlippingRecords(lines);
            appendRateLimiterRecords(lines);
            appendMathRecords(lines);
        } finally {
            FlippingUtil.symmetryType = previousSymmetry;
            FlippingUtil.fieldSizeX = previousFieldSizeX;
            FlippingUtil.fieldSizeY = previousFieldSizeY;
        }

        Files.createDirectories(LeafUtilityParityTest.FIXTURE.getParent());
        Files.writeString(
            LeafUtilityParityTest.FIXTURE,
            String.join("\n", lines) + "\n",
            StandardCharsets.UTF_8);
        System.out.println("Wrote " + LeafUtilityParityTest.FIXTURE.toAbsolutePath()
            + " (" + lines.size() + " lines)");
    }

    private static void appendFlippingRecords(List<String> lines) {
        for (FlippingUtil.FieldSymmetry symmetry : FlippingUtil.FieldSymmetry.values()) {
            String token = token(symmetry);
            FlippingUtil.symmetryType = symmetry;

            lines.add("");
            lines.add("# FLIP_POSITION <symmetry> <fieldSizeX> <fieldSizeY> <inX> <inY> <outX> <outY>");
            for (double[] field : FIELD_SIZES) {
                FlippingUtil.fieldSizeX = field[0];
                FlippingUtil.fieldSizeY = field[1];
                for (double[] position : POSITIONS) {
                    Translation2d out = FlippingUtil.flipFieldPosition(new Translation2d(position[0], position[1]));
                    lines.add(record("FLIP_POSITION", token,
                        field[0], field[1], position[0], position[1], out.getX(), out.getY()));
                }
            }

            lines.add("");
            lines.add("# FLIP_ROTATION <symmetry> <inRadians> <outCos> <outSin> <outRadians>");
            for (double radians : ROTATIONS_RAD) {
                Rotation2d out = FlippingUtil.flipFieldRotation(Rotation2d.fromRadians(radians));
                lines.add(record("FLIP_ROTATION", token, radians, out.getCos(), out.getSin(), out.getRadians()));
            }

            lines.add("");
            lines.add("# FLIP_SPEEDS <symmetry> <inVx> <inVy> <inOmega> <outVx> <outVy> <outOmega>");
            for (double[] speeds : SPEEDS) {
                ChassisVelocities out = FlippingUtil.flipFieldSpeeds(
                    new ChassisVelocities(speeds[0], speeds[1], speeds[2]));
                lines.add(record("FLIP_SPEEDS", token,
                    speeds[0], speeds[1], speeds[2], out.vx, out.vy, out.omega));
            }

            lines.add("");
            lines.add("# FLIP_FEEDFORWARDS <symmetry> <n> <in * n> <out * n>");
            lines.add("# FLIP_FEEDFORWARD_YS <symmetry> <n> <in * n> <out * n>");
            for (double[] feedforwards : FEEDFORWARDS) {
                lines.add(arrayRecord("FLIP_FEEDFORWARDS", token, feedforwards,
                    FlippingUtil.flipFeedforwards(feedforwards.clone())));
                lines.add(arrayRecord("FLIP_FEEDFORWARD_YS", token, feedforwards,
                    FlippingUtil.flipFeedforwardYs(feedforwards.clone())));
            }
        }

        FlippingUtil.symmetryType = FlippingUtil.FieldSymmetry.kRotational;
        lines.add("");
        lines.add("# MIRROR_POSITION <fieldSizeY> <inX> <inY> <outX> <outY>");
        lines.add("# Mirroring ignores the symmetry type, so it is recorded once.");
        for (double[] field : FIELD_SIZES) {
            FlippingUtil.fieldSizeY = field[1];
            for (double[] position : POSITIONS) {
                Translation2d out = FlippingUtil.mirrorFieldPosition(new Translation2d(position[0], position[1]));
                lines.add(record("MIRROR_POSITION", null,
                    field[1], position[0], position[1], out.getX(), out.getY()));
            }
        }

        lines.add("");
        lines.add("# MIRROR_ROTATION <inRadians> <outCos> <outSin> <outRadians>");
        for (double radians : ROTATIONS_RAD) {
            Rotation2d out = FlippingUtil.mirrorFieldRotation(Rotation2d.fromRadians(radians));
            lines.add(record("MIRROR_ROTATION", null, radians, out.getCos(), out.getSin(), out.getRadians()));
        }
    }

    private static void appendRateLimiterRecords(List<String> lines) {
        lines.add("");
        lines.add("# RATE_LIMIT <desiredVx> <desiredVy> <desiredOmega> <lastVx> <lastVy> <lastOmega>");
        lines.add("#            <dt> <maxTransAccel> <maxAngAccel> <maxTransVel> <maxAngVel>");
        lines.add("#            <outVx> <outVy> <outOmega>");
        for (double[] c : RATE_LIMIT_CASES) {
            ChassisVelocities out = HolonomicRateLimiter.limit(
                new ChassisVelocities(c[0], c[1], c[2]),
                new ChassisVelocities(c[3], c[4], c[5]),
                c[6], c[7], c[8], c[9], c[10]);
            lines.add(record("RATE_LIMIT", null,
                c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7], c[8], c[9], c[10],
                out.vx, out.vy, out.omega));
        }
    }

    private static void appendMathRecords(List<String> lines) {
        lines.add("");
        lines.add("# The java.lang.Math primitives the port had to reimplement by hand, because");
        lines.add("# std::clamp, std::fmin and std::fmax disagree with them about NaN, signed zero");
        lines.add("# and inverted bounds. See bline/detail/JavaMath.hpp.");
        lines.add("# CLAMP <value> <min> <max> <out>");
        for (double[] c : CLAMP_CASES) {
            lines.add(record("CLAMP", null, c[0], c[1], c[2], Math.clamp(c[0], c[1], c[2])));
        }
        lines.add("");
        lines.add("# MIN <a> <b> <out>");
        lines.add("# MAX <a> <b> <out>");
        for (double[] c : MIN_MAX_CASES) {
            lines.add(record("MIN", null, c[0], c[1], Math.min(c[0], c[1])));
            lines.add(record("MAX", null, c[0], c[1], Math.max(c[0], c[1])));
        }
    }

    private static String token(FlippingUtil.FieldSymmetry symmetry) {
        return switch (symmetry) {
            case kRotational -> "rotational";
            case kMirrored -> "mirrored";
        };
    }

    private static String record(String type, String symmetryToken, double... values) {
        StringBuilder out = new StringBuilder(type);
        if (symmetryToken != null) {
            out.append(' ').append(symmetryToken);
        }
        for (double value : values) {
            out.append(' ').append(Double.toHexString(value));
        }
        return out.toString();
    }

    private static String arrayRecord(String type, String symmetryToken, double[] in, double[] out) {
        if (in.length != out.length) {
            throw new IllegalStateException(
                type + ": input length " + in.length + " but output length " + out.length);
        }
        StringBuilder line = new StringBuilder(type);
        line.append(' ').append(symmetryToken);
        line.append(' ').append(in.length);
        for (double value : in) {
            line.append(' ').append(Double.toHexString(value));
        }
        for (double value : out) {
            line.append(' ').append(Double.toHexString(value));
        }
        return line.toString();
    }
}
