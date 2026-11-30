package com.tempo.internal.sim;

import com.tempo.internal.CorePose;

import com.tempo.Alliance;
import com.tempo.internal.Point2d;
import com.tempo.TempoException;
import java.util.List;

/**
 * Auto-regression helper: turns the deterministic {@link TempoSimulator} into a
 * CI guardrail. Assert that a path completes within a time / tracking-error /
 * end-distance budget, so a broken auto fails a JUnit run instead of a match.
 *
 * <p>Java counterpart to Python {@code tempo.sim.assert_path} and C++
 * {@code tempo::sim::assert_path}. Runs are deterministic when drift is 0 (the
 * default), so thresholds are stable across machines and CI.
 *
 * <pre>{@code
 * Regression.assertPath(new CorePose(2.0, 5.0, 0.0), new Point2d(8.5, 5.0), Alliance.BLUE)
 *     .maxDurationS(4.0)
 *     .maxTrackingErrorM(0.15)
 *     .endWithinM(0.10)
 *     .check();
 * }</pre>
 *
 * <p>only the thresholds that are set are checked; the path must always complete (a
 * "no path found" or a 30 s safety-cap timeout is always a failure). Breaches
 * throw {@link AssertionError} with a descriptive message; {@link Builder#check()}
 * returns the completed simulator for further inspection.
 */
public final class Regression {

    private Regression() {}

    /** begin a path assertion from {@code start} to {@code end} on {@code alliance}. */
    public static Builder assertPath(CorePose start, Point2d end, Alliance alliance) {
        return new Builder(start, end, alliance);
    }

    /** fluent budget builder; terminate with {@link #check()}. */
    public static final class Builder {
        private final CorePose start;
        private final Point2d end;
        private final Alliance alliance;
        private edu.wpi.first.math.geometry.Rotation2d endHeading = null; // null = hold the start heading
        private double driftStdevPerTickM = 0.0;
        private Double maxDurationS;
        private Double maxTrackingErrorM;
        private Double endWithinM;

        private Builder(CorePose start, Point2d end, Alliance alliance) {
            this.start = start;
            this.end = end;
            this.alliance = alliance;
        }

        /** fail if the run takes longer than {@code seconds}. */
        public Builder maxDurationS(double seconds) {
            this.maxDurationS = seconds;
            return this;
        }

        /** fail if peak tracking error exceeds {@code meters}. */
        public Builder maxTrackingErrorM(double meters) {
            this.maxTrackingErrorM = meters;
            return this;
        }

        /** fail if the final pose is farther than {@code meters} from the target. */
        public Builder endWithinM(double meters) {
            this.endWithinM = meters;
            return this;
        }

        /** the heading the robot arrives at (default: hold the start heading). */
        public Builder endHeading(edu.wpi.first.math.geometry.Rotation2d heading) {
            this.endHeading = heading;
            return this;
        }

        /** Per-tick Gaussian drift stdev (default 0 = deterministic). */
        public Builder driftStdevPerTickM(double stdev) {
            this.driftStdevPerTickM = stdev;
            return this;
        }

        /** run the simulation and assert the configured budget. */
        public TempoSimulator check() {
            TempoSimulator sim =
                new TempoSimulator(start, end, alliance, endHeading, driftStdevPerTickM);
            try {
                sim.run();
            } catch (TempoException e) {
                throw new AssertionError(
                    "path " + p(start) + " -> " + p(end)
                        + " did not complete (no path found): " + e.getMessage(), e);
            }

            List<TempoSimulator.Frame> frames = sim.frames();
            if (frames.isEmpty() || !frames.get(frames.size() - 1).complete()) {
                throw new AssertionError(
                    "path " + p(start) + " -> " + p(end)
                        + " did not complete (hit the 30 s safety cap)");
            }
            if (maxDurationS != null && sim.durationS() > maxDurationS) {
                throw new AssertionError(String.format(
                    "path took %.2f s, budget was %.2f s", sim.durationS(), maxDurationS));
            }
            if (maxTrackingErrorM != null && sim.maxTrackingErrorM() > maxTrackingErrorM) {
                throw new AssertionError(String.format(
                    "peak tracking error %.3f m exceeded budget %.3f m",
                    sim.maxTrackingErrorM(), maxTrackingErrorM));
            }
            if (endWithinM != null) {
                CorePose f = sim.finalPose();
                double dist = Math.hypot(f.xM() - end.xM(), f.yM() - end.yM());
                if (dist > endWithinM) {
                    throw new AssertionError(String.format(
                        "ended %.3f m from target, budget was %.3f m", dist, endWithinM));
                }
            }
            return sim;
        }

        private static String p(CorePose p) {
            return String.format("(%.2f, %.2f)", p.xM(), p.yM());
        }

        private static String p(Point2d p) {
            return String.format("(%.2f, %.2f)", p.xM(), p.yM());
        }
    }
}
