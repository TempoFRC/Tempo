package com.tempo;

import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.internal.CCrossing;
import com.tempo.internal.CCrossingTarget;
import com.tempo.internal.Point2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import org.junit.jupiter.api.Test;

class TerrainTargetTest {
    @Test
    void targetsAndHeadingsReturnIndependentDescriptors() {
        Terrain plain = Terrain.named("bump");
        Terrain targeted = plain.target(4.0, 5.0);
        Terrain facing = targeted.target(wpiPose(4.0, 5.0, 1.2), Units.Degrees.of(90));

        assertNull(plain.targetPoint());
        assertNull(plain.headingRad());
        assertEquals(new Point2d(4.0, 5.0), targeted.targetPoint());
        assertNull(targeted.headingRad());
        assertEquals(Math.PI / 2, facing.headingRad(), 1e-12);
        assertEquals(targeted.targetPoint(), facing.targetPoint());
    }

    @Test
    void poseTargetsIncludeThePoseHeading() {
        Terrain terrain = Terrain.named("bump");
        Terrain wpilibPose = terrain.target(wpiPose(4.0, 5.0, 1.2));
        Terrain namedPose = terrain.target(com.tempo.wpi.Pose.at(4.0, 5.0).heading(1.2));
        Terrain point = terrain.target(new Translation2d(4.0, 5.0));
        for (Terrain target : new Terrain[] {wpilibPose, namedPose}) {
            assertEquals(new Point2d(4.0, 5.0), target.targetPoint());
            assertEquals(1.2, target.headingRad(), 1e-12);
        }
        assertNull(point.headingRad());
        assertEquals(0.0, terrain.target(wpiPose(4.0, 5.0, 0.0)).headingRad());
    }

    @Test
    void headingOverridesStayInsideTheTargetAndAcceptEveryHeadingType() {
        Terrain terrain = Terrain.named("bump");
        Pose2d pose = wpiPose(4.0, 5.0, 1.2);
        var namedPose = com.tempo.wpi.Pose.at(4.0, 5.0).heading(1.2);
        var point = new Translation2d(4.0, 5.0);
        var rotation = Rotation2d.fromDegrees(90);
        var angle = Units.Degrees.of(90);
        for (Terrain target : new Terrain[] {
            terrain.target(pose, Math.PI / 2), terrain.target(pose, rotation), terrain.target(pose, angle),
            terrain.target(namedPose, Math.PI / 2), terrain.target(namedPose, rotation),
            terrain.target(namedPose, angle),
            terrain.target(point, Math.PI / 2), terrain.target(point, rotation), terrain.target(point, angle),
            terrain.target(4.0, 5.0, Math.PI / 2), terrain.target(4.0, 5.0, rotation), terrain.target(4.0, 5.0, angle)
        }) {
            assertEquals(new Point2d(4.0, 5.0), target.targetPoint());
            assertEquals(Math.PI / 2, target.headingRad(), 1e-12);
        }
        assertEquals(0.0, terrain.target(pose, 0.0).headingRad());
        assertEquals(0.0, terrain.target(pose, Rotation2d.kZero).headingRad());
        assertEquals(0.0, terrain.target(namedPose, Units.Degrees.of(0)).headingRad());
        assertEquals(1.2, pose.getRotation().getRadians(), 1e-12);
    }

    @Test
    void replacingATargetReplacesItsHeadingIntent() {
        Terrain inherited = Terrain.named("bump").target(wpiPose(4.0, 5.0, 1.2));
        Terrain override = inherited.target(wpiPose(6.0, 7.0, 0.8), 0.0);
        assertEquals(1.2, inherited.headingRad());
        assertEquals(new Point2d(6.0, 7.0), override.targetPoint());
        assertEquals(0.0, override.headingRad());
        assertEquals(0.8, override.target(wpiPose(6.0, 7.0, 0.8)).headingRad());
        assertNull(override.target(6.0, 7.0).headingRad());
        assertNull(override.target(new Translation2d(6.0, 7.0)).headingRad());
    }

    @Test
    void invalidValuesAndHeadingWithoutTargetAreRejected() {
        Terrain terrain = Terrain.named("bump");
        for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> terrain.target(invalid, 5));
            assertThrows(IllegalArgumentException.class, () -> terrain.target(4, invalid));
            assertThrows(IllegalArgumentException.class, () -> terrain.target(4, 5, invalid));
            assertThrows(IllegalArgumentException.class, () -> terrain.target(4, 5, Units.Radians.of(invalid)));
            assertThrows(IllegalArgumentException.class, () -> terrain.target(wpiPose(4, 5, invalid)));
            assertThrows(IllegalArgumentException.class, () -> terrain.target(wpiPose(invalid, 5, 0), 0));
            assertEquals(0.0, terrain.target(wpiPose(4, 5, invalid), 0.0).headingRad());
            assertThrows(IllegalArgumentException.class,
                () -> new Composer.Crossing("bump", 0, new Point2d(4, invalid), null));
        }
        assertThrows(IllegalArgumentException.class,
            () -> new Composer.Crossing("bump", 0, null, 0.3));
        Composer.Crossing legacy = new Composer.Crossing("bump", 0);
        assertNull(legacy.target());
        assertNull(legacy.headingRad());
    }

    @Test
    void nullPosePointAndHeadingAreRejected() {
        Terrain terrain = Terrain.named("bump");
        assertThrows(NullPointerException.class, () -> terrain.target((Pose2d) null));
        assertThrows(NullPointerException.class, () -> terrain.target((Pose2d) null));
        assertThrows(NullPointerException.class, () -> terrain.target((Translation2d) null));
        assertThrows(NullPointerException.class, () -> terrain.target(Pose2d.kZero, (Rotation2d) null));
        assertThrows(NullPointerException.class,
            () -> terrain.target(Pose2d.kZero, (edu.wpi.first.units.measure.Angle) null));
    }

    @Test
    void targetLayoutDoesNotChangeTheFrozenCrossingLayout() {
        assertEquals(16, new CCrossing().size());
        CCrossingTarget target = new CCrossingTarget();
        assertEquals(32, target.size());
        target.crossing_index = 3;
        target.target_x_m = 4;
        target.target_y_m = 5;
        target.heading_rad = 0.3;
        target.write();
        assertEquals(3, target.getPointer().getInt(0));
        assertEquals(4, target.getPointer().getDouble(8));
        assertEquals(5, target.getPointer().getDouble(16));
        assertEquals(0.3, target.getPointer().getDouble(24));
    }
}
