package frc.robot.lib.BLine;

import java.io.IOException;

/**
 * Regenerates every cross-language parity fixture from the Java line.
 *
 * <p>One entry point so {@code ./gradlew regenerateParityFixtures} rewrites all of
 * them together and the resulting diff is one reviewable change. The Java line is
 * the reference implementation; nothing else may write these files.
 */
public final class ParityFixtures {
    private ParityFixtures() {}

    public static void main(String[] args) throws IOException {
        LeafUtilityParityFixtureGenerator.main(args);
        FollowPathTraceGenerator.main(args);
    }
}
