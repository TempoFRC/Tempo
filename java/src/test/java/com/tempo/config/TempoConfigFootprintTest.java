package com.tempo.config;

import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Rotation2d;

import edu.wpi.first.math.geometry.Pose2d;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static com.tempo.config.ConfigRefusals.refusal;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.TrajectoryConstraints;
import com.tempo.Alliance;
import com.tempo.GamePack;
import com.tempo.Replanner;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.List;
import org.junit.jupiter.api.Test;

class TempoConfigFootprintTest {
    @Test
    void asymmetricBumpersChangeTheNativeRouteAndClearTheWall() {
        String toml = """
            [meta]
            name="bumper clearance"
            year=2026
            version=1
            [field]
            lengthM=12.0
            widthM=12.0
            origin="alwaysBlue"
            symmetry="none"
            [[obstacles]]
            id="wall"
            shape="rectangle"
            minM=[5.6,4.0]
            maxM=[6.6,6.0]
            """;
        double[] headings = {0, Math.PI, -Math.PI / 2, Math.PI / 2};
        try (GamePack pack = GamePack.fromToml(toml)) {
            for (int side = 0; side < 4; side++) {
                for (double thickness : new double[] {0, 0.4}) {
                    BumperConfigs bumpers = new BumperConfigs();
                    switch (side) {
                        case 0 -> bumpers.frontThickness(thickness);
                        case 1 -> bumpers.backThickness(thickness);
                        case 2 -> bumpers.leftThickness(thickness);
                        case 3 -> bumpers.rightThickness(thickness);
                        default -> throw new AssertionError(side);
                    }
                    TempoConfig config = robot().withFrame(0.6, 0.6).withBumpers(bumpers);
                    assertEquals(Math.hypot(0.3 + thickness, 0.3), config.robotRadiusM(), 1e-12);
                    try (Replanner planner = Replanner.build(pack, config, Alliance.BLUE, null,
                            wpiPose(5, 2, headings[side]), new Translation2d(5, 8), 0)) {
                        Pose2d[] poses = planner.plannedPoses(1000);
                        assertEquals(1000, poses.length);
                        double detour = 0;
                        for (Pose2d pose : poses) {
                            boolean overlaps = pose.getX() + 0.3 + thickness > 5.6 + 1e-7
                                && pose.getX() - 0.3 < 6.6 - 1e-7
                                && pose.getY() + 0.3 > 4 + 1e-7 && pose.getY() - 0.3 < 6 - 1e-7;
                            assertFalse(overlaps, "Bumper contact at " + pose);
                            detour = Math.max(detour, Math.abs(pose.getX() - 5));
                        }
                        assertTrue(thickness == 0 ? detour < 1e-7 : detour > 0.09);
                        assertEquals(5, poses[poses.length - 1].getX(), 1e-5);
                        assertEquals(8, poses[poses.length - 1].getY(), 1e-5);
                    }
                }
            }
        }
    }

    private static void sameOutline(RobotFootprint expected, RobotFootprint actual) {
        assertEquals(expected.vertices(), actual.vertices());
        assertEquals(expected.circumradiusM(), actual.circumradiusM());
    }

    private static TempoConfig robot() {
        return new TempoConfig().withMecanum(new MecanumConfigs())
            .withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults()));
    }

    private static RobotFootprint framed(BumperConfigs bumpers) {
        return robot().withFrame(0.6, 0.7).withBumpers(bumpers).footprint();
    }

    @Test
    void frameDefaultsToNoBumpers() {
        sameOutline(TestConfigs.framed(0.6, 0.7, new BumperConfigs()),
            robot().withFrame(0.6, 0.7).footprint());
    }

    @Test
    void uniformThicknessMatchesComposedGeometry() {
        sameOutline(TestConfigs.framed(0.6, 0.7, new BumperConfigs().thickness(0.075)),
            framed(new BumperConfigs().thickness(0.075)));
    }

    @Test
    void asymmetricSidesMatchComposedGeometry() {
        BumperConfigs expected = new BumperConfigs()
            .frontThickness(0.20).backThickness(0.05).leftThickness(0.07).rightThickness(0.09);
        sameOutline(TestConfigs.framed(0.6, 0.7, expected), framed(new BumperConfigs()
            .rightThickness(0.09).leftThickness(0.07).backThickness(0.05).frontThickness(0.20)));
    }

    @Test
    void cornerDefaultsAndIndividualOverridesPreserveExactVertices() {
        BumperConfigs expected = new BumperConfigs().thickness(0.075)
            .roundCorner(Corner.FRONT_LEFT, 0.05)
            .chamferCorner(Corner.FRONT_RIGHT, 0.08)
            .chamferCorner(Corner.BACK_LEFT, 0.08)
            .chamferCorner(Corner.BACK_RIGHT, 0.08);
        sameOutline(TestConfigs.framed(0.6, 0.7, expected), framed(new BumperConfigs()
            .thickness(0.075).chamferCorners(0.08).roundCorner(Corner.FRONT_LEFT, 0.05)));
    }

    @Test
    void aSidesOwnThicknessBeatsTheGeneralOneInEitherOrder() {
        BumperConfigs expected = new BumperConfigs().frontThickness(0.2).backThickness(0.03)
            .leftThickness(0.075).rightThickness(0.075).roundCorner(Corner.FRONT_LEFT, 0.05);
        sameOutline(TestConfigs.framed(0.6, 0.7, expected), framed(new BumperConfigs()
            .roundCorner(Corner.FRONT_LEFT, 0.05)
            .frontThickness(0.2).backThickness(0.03).thickness(0.075)));
        sameOutline(TestConfigs.framed(0.6, 0.7, expected), framed(new BumperConfigs()
            .thickness(0.075).frontThickness(0.2).backThickness(0.03)
            .roundCorner(Corner.FRONT_LEFT, 0.05)));
    }

    @Test
    void aCornersOwnShapeBeatsTheGeneralOneInEitherOrder() {
        BumperConfigs expected = new BumperConfigs().thickness(0.075)
            .roundCorner(Corner.FRONT_LEFT, 0.03).roundCorner(Corner.FRONT_RIGHT, 0.03)
            .roundCorner(Corner.BACK_LEFT, 0.03).chamferCorner(Corner.BACK_RIGHT, 0.05);
        sameOutline(TestConfigs.framed(0.6, 0.7, expected), framed(new BumperConfigs()
            .thickness(0.075).chamferCorner(Corner.BACK_RIGHT, 0.05).roundCorners(0.03)));
        sameOutline(TestConfigs.framed(0.6, 0.7, expected), framed(new BumperConfigs()
            .thickness(0.075).roundCorners(0.03).chamferCorner(Corner.BACK_RIGHT, 0.05)));
    }

    @Test
    void aSquareCornerBeatsTheGeneralShapeInEitherOrder() {
        BumperConfigs expected = new BumperConfigs().thickness(0.075)
            .roundCorner(Corner.FRONT_RIGHT, 0.03).roundCorner(Corner.BACK_LEFT, 0.03)
            .roundCorner(Corner.BACK_RIGHT, 0.03);
        sameOutline(TestConfigs.framed(0.6, 0.7, expected), framed(new BumperConfigs()
            .thickness(0.075).squareCorner(Corner.FRONT_LEFT).roundCorners(0.03)));
        sameOutline(TestConfigs.framed(0.6, 0.7, expected), framed(new BumperConfigs()
            .thickness(0.075).roundCorners(0.03).squareCorner(Corner.FRONT_LEFT)));
    }

    @Test
    void betweenRoundAndChamferTheLaterCallWins() {
        sameOutline(TestConfigs.framed(0.6, 0.7, new BumperConfigs().chamferCorners(0.05)),
            framed(new BumperConfigs().roundCorners(0.03).chamferCorners(0.05)));
        sameOutline(TestConfigs.framed(0.6, 0.7, new BumperConfigs().roundCorners(0.03)),
            framed(new BumperConfigs().chamferCorners(0.05).roundCorners(0.03)));
    }

    @Test
    void theLastBumpersReplaceThicknessesAndStyles() {
        sameOutline(TestConfigs.framed(0.6, 0.7, new BumperConfigs().thickness(0.075)),
            robot().withFrame(0.6, 0.7)
                .withBumpers(new BumperConfigs().frontThickness(0.2).roundCorners(0.03))
                .withBumpers(new BumperConfigs().thickness(0.075)).footprint());
    }

    @Test
    void distanceOverloadsConvertAllDimensionsAndSides() {
        BumperConfigs expected = new BumperConfigs()
            .frontThickness(Inches.of(4).in(Meters)).backThickness(Inches.of(2).in(Meters))
            .leftThickness(Inches.of(2.5).in(Meters)).rightThickness(Inches.of(3.5).in(Meters))
            .roundCorners(Inches.of(1).in(Meters))
            .chamferCorner(Corner.BACK_LEFT, Inches.of(2).in(Meters))
            .roundCorner(Corner.BACK_RIGHT, Inches.of(1.5).in(Meters));
        sameOutline(
            TestConfigs.framed(Inches.of(24).in(Meters), Inches.of(28).in(Meters), expected),
            robot().withFrame(Inches.of(24), Inches.of(28)).withBumpers(new BumperConfigs()
                .thickness(Inches.of(3)).frontThickness(Inches.of(4)).backThickness(Inches.of(2))
                .leftThickness(Inches.of(2.5)).rightThickness(Inches.of(3.5))
                .roundCorners(Inches.of(1))
                .chamferCorner(Corner.BACK_LEFT, Inches.of(2))
                .roundCorner(Corner.BACK_RIGHT, Inches.of(1.5))).footprint());
        sameOutline(TestConfigs.framed(0.6, 0.7,
                new BumperConfigs().thickness(0.075).chamferCorners(Inches.of(2).in(Meters))),
            framed(new BumperConfigs().thickness(0.075).chamferCorners(Inches.of(2))));
    }

    @Test
    void fluentMethodsReturnTheConfig() {
        BumperConfigs bumpers = new BumperConfigs();
        assertSame(bumpers, bumpers.thickness(0.075));
        assertSame(bumpers, bumpers.frontThickness(0.08));
        assertSame(bumpers, bumpers.backThickness(0.08));
        assertSame(bumpers, bumpers.leftThickness(0.08));
        assertSame(bumpers, bumpers.rightThickness(0.08));
        assertSame(bumpers, bumpers.roundCorners(0.02));
        assertSame(bumpers, bumpers.chamferCorners(0.02));
        assertSame(bumpers, bumpers.roundCorner(Corner.FRONT_LEFT, 0.02));
        assertSame(bumpers, bumpers.chamferCorner(Corner.FRONT_LEFT, 0.02));
        assertSame(bumpers, bumpers.squareCorner(Corner.FRONT_LEFT));
    }

    @Test
    void theConfigKeepsItsOwnCopyOfTheBumpers() {
        BumperConfigs bumpers = new BumperConfigs().thickness(0.075);
        TempoConfig config = robot().withFrame(0.6, 0.7).withBumpers(bumpers);
        RobotFootprint initial = TestConfigs.framed(0.6, 0.7, new BumperConfigs().thickness(0.075));
        bumpers.frontThickness(0.2).roundCorner(Corner.FRONT_LEFT, 0.05);
        sameOutline(initial, config.footprint());
        assertNotEquals(config.footprint().vertices(),
            robot().withFrame(0.6, 0.7).withBumpers(bumpers).footprint().vertices());
    }

    @Test
    void wholeOutlineIsUsedWithoutAddingBumpers() {
        RobotFootprint circle = RobotFootprint.circle(0.45);
        assertSame(circle, robot().withFootprint(circle).footprint());
    }

    @Test
    void aWholeOutlineBesideAFrameOrBumpersIsRefusedInEitherOrder() {
        RobotFootprint circle = RobotFootprint.circle(0.45);
        BumperConfigs bumpers = new BumperConfigs().thickness(0.075);
        List<TempoConfig> configs = List.of(
            robot().withFootprint(circle).withBumpers(bumpers),
            robot().withBumpers(bumpers).withFootprint(circle),
            robot().withFootprint(circle).withFrame(0.6, 0.7),
            robot().withFrame(0.6, 0.7).withFootprint(circle),
            robot().withFrame(0.6, 0.7).withBumpers(bumpers).withFootprint(circle));
        for (TempoConfig config : configs) {
            var error = assertThrows(IllegalStateException.class, config::footprint);
            assertEquals(refusal("footprintAndFrame"), error.getMessage());
        }
    }

    @Test
    void bumpersNeedAFrame() {
        var error = assertThrows(IllegalStateException.class,
            () -> robot().withBumpers(new BumperConfigs().thickness(0.075)).footprint());
        assertEquals(refusal("bumpersNoFrame"), error.getMessage());
    }

    @Test
    void rejectsInvalidDirectDimensions() {
        for (double invalid : new double[]{-1, 0, Double.NaN, Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> new TempoConfig().withFrame(invalid, 0.7));
            assertThrows(IllegalArgumentException.class, () -> new TempoConfig().withFrame(0.6, invalid));
        }
    }

    @Test
    void rejectsInvalidDirectThicknessWithoutChangingTheBumpers() {
        for (double invalid : new double[]{-1, Double.NaN, Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY}) {
            BumperConfigs bumpers = new BumperConfigs().thickness(0.075);
            RobotFootprint initial = framed(bumpers);
            assertThrows(IllegalArgumentException.class, () -> bumpers.thickness(invalid));
            assertThrows(IllegalArgumentException.class, () -> bumpers.frontThickness(invalid));
            assertThrows(IllegalArgumentException.class, () -> bumpers.backThickness(invalid));
            assertThrows(IllegalArgumentException.class, () -> bumpers.leftThickness(invalid));
            assertThrows(IllegalArgumentException.class, () -> bumpers.rightThickness(invalid));
            sameOutline(initial, framed(bumpers));
        }
    }

    @Test
    void rejectsCornerSizesThatAreNotPositive() {
        BumperConfigs bumpers = new BumperConfigs();
        for (double invalid : new double[]{0.0, -0.1, Double.NaN}) {
            assertEquals("round radius must be positive; got " + invalid, assertThrows(
                IllegalArgumentException.class, () -> bumpers.roundCorners(invalid)).getMessage());
            assertEquals("chamfer size must be positive; got " + invalid, assertThrows(
                IllegalArgumentException.class, () -> bumpers.chamferCorners(invalid)).getMessage());
            assertThrows(IllegalArgumentException.class,
                () -> bumpers.roundCorner(Corner.FRONT_LEFT, invalid));
            assertThrows(IllegalArgumentException.class,
                () -> bumpers.chamferCorner(Corner.FRONT_LEFT, invalid));
        }
    }

    @Test
    void aPolygonOutlineKeepsItsGeometry() {
        var vertices = List.of(new com.tempo.internal.Point2d(0.3, 0),
            new com.tempo.internal.Point2d(0, 0.3), new com.tempo.internal.Point2d(-0.3, 0),
            new com.tempo.internal.Point2d(0, -0.3));
        var polygon = RobotFootprint.polygon(vertices);
        sameOutline(polygon, robot().withFootprint(polygon).footprint());
    }

    @Test
    void requiredObjectsCannotBeNull() {
        TempoConfig config = new TempoConfig();
        assertThrows(NullPointerException.class, () -> config.withFootprint(null));
        assertThrows(NullPointerException.class, () -> config.withBumpers(null));
        assertThrows(NullPointerException.class, () -> config.withFrame(null, Meters.of(0.7)));
        assertThrows(NullPointerException.class, () -> config.withFrame(Meters.of(0.7), null));
        BumperConfigs bumpers = new BumperConfigs();
        assertThrows(NullPointerException.class,
            () -> bumpers.thickness((edu.wpi.first.units.measure.Distance) null));
        assertThrows(NullPointerException.class, () -> bumpers.roundCorner(null, 0.05));
        assertThrows(NullPointerException.class, () -> bumpers.chamferCorner(null, 0.05));
        assertThrows(NullPointerException.class, () -> bumpers.squareCorner(null));
    }
}
