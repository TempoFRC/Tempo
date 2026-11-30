package com.tempo.internal;

import com.tempo.Alliance;
import edu.wpi.first.math.geometry.Pose2d;
import java.util.Optional;

/** cached authored endpoints, invalidated by edits anywhere in an auto tree. */
public final class AutoPoses {
    private static volatile long revision;

    private AutoPoses() {}

    /** the revision of all Composer and Setlist authoring. */
    public static long revision() { return revision; }

    /** an authoring mutation, including a change to a nested route or Setlist. */
    public static synchronized void changed() { ++revision; }

    /** one immutable key and its two answers, published together by its owner. */
    public record Cached(Object config, Object pack, Alliance alliance, long revision,
                         Optional<Pose2d> start, Optional<Pose2d> end) {
        public boolean matches(Object config, Object pack, Alliance alliance, long revision) {
            return this.config == config && this.pack == pack && this.alliance == alliance
                && this.revision == revision;
        }
    }

    /** the WPILib answer, empty where no fixed authored pose is known. */
    public static Optional<Pose2d> answer(CorePose pose) {
        return pose == null ? Optional.empty() : Optional.of(pose.toWpi());
    }
}
