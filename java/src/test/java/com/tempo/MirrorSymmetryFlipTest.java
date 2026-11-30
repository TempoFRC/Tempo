package com.tempo;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

/**
 * a {@code symmetry = "mirror"} pack's alliance flip reflects: x about the
 * center line, y preserved, heading -> pi - theta. The transform is chosen by
 * the pack's own {@code tempo_pack_symmetry} code, so a rotational pack flipped
 * through the same entry point still rotates.
 */
final class MirrorSymmetryFlipTest {

    private static final String MIRROR_PACK = """
        [meta]
        name = "Mirror V2"
        year = 2026
        version = 1

        [field]
        lengthM = 16.0
        widthM = 8.0
        origin = "alwaysBlue"
        symmetry = "mirror"
        fieldCenterM = [8.0, 4.0]

        [[obstacles]]
        id = "hub"
        shape = "rectangle"
        minM = [3.0, 3.0]
        maxM = [4.0, 5.0]
        """;

    @Test
    void mirrorPackFlipReflectsInsteadOfRotating() {
        try (GamePack pack = GamePack.fromToml(MIRROR_PACK)) {
            assertEquals(1, pack.symmetryCode(), "mirror pack must report code 1");
            Point2d center = pack.fieldCenter();
            int sym = pack.symmetryCode();

            Point2d p = Mirroring.flip(new Point2d(3.5, 3.0), center, sym);
            assertEquals(12.5, p.xM(), 1e-9);
            assertEquals(3.0, p.yM(), 1e-9, "mirror symmetry preserves y");

            CorePose pose = Mirroring.flip(new CorePose(3.5, 3.0, 1.2), center, sym);
            assertEquals(Math.PI - 1.2, pose.headingRad(), 1e-9,
                "mirror symmetry maps heading to pi - theta");

            // Rotational dispatch (code 0) rotates about the center instead.
            Point2d r = Mirroring.flip(new Point2d(3.5, 3.0), center, 0);
            assertEquals(12.5, r.xM(), 1e-9);
            assertEquals(5.0, r.yM(), 1e-9);
        }
    }
}
