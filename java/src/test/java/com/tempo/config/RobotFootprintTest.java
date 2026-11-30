package com.tempo.config;

import static edu.wpi.first.units.Units.Feet;
import static edu.wpi.first.units.Units.Inches;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.measure.Distance;

import com.tempo.internal.Point2d;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class RobotFootprintTest {

    private static double maxNorm(RobotFootprint f) {
        double m = 0.0;
        for (Point2d p : Point2d.ofAll(f.vertices())) {
            m = Math.max(m, Math.hypot(p.xM(), p.yM()));
        }
        return m;
    }

    // Whole-robot shortcuts

    @Test
    void rectangleCircumradiusIsCornerDistance() {
        RobotFootprint f = RobotFootprint.rectangle(0.8, 0.6); // width(Y)=0.8, length(X)=0.6
        assertEquals(Math.hypot(0.4, 0.3), f.circumradiusM(), 1e-9);
        assertEquals(4, f.vertices().size());
    }

    @Test
    void circumradiusIsTheCoresCorrectlyRoundedHypot() {
        // hypot(0.4, 0.4) correctly rounded; glibc on x86-64 returns the next
        // double up, and Python and C++ hand the planner this value too.
        assertEquals(0x3fe21a1851ff630aL,
            Double.doubleToRawLongBits(RobotFootprint.square(0.8).circumradiusM()));
    }

    @Test
    void squareEqualsRectangleWithEqualSides() {
        assertEquals(
            RobotFootprint.square(0.78).circumradiusM(),
            RobotFootprint.rectangle(0.78, 0.78).circumradiusM(),
            1e-12);
    }

    @Test
    void circleCircumradiusIsRadiusAndVerticesLieOnIt() {
        RobotFootprint f = RobotFootprint.circle(0.55);
        assertEquals(0.55, f.circumradiusM(), 1e-12);
        for (Point2d p : Point2d.ofAll(f.vertices())) {
            assertEquals(0.55, Math.hypot(p.xM(), p.yM()), 1e-9);
        }
    }

    @Test
    void hexagonCircumradiusFromInradius() {
        double inradius = 0.35;
        RobotFootprint f = RobotFootprint.hexagon(inradius);
        assertEquals(inradius / Math.cos(Math.PI / 6.0), f.circumradiusM(), 1e-9);
        assertEquals(6, f.vertices().size());
    }

    @Test
    void rejectsNonPositiveAndTinyPolygon() {
        assertThrows(IllegalArgumentException.class, () -> RobotFootprint.circle(0.0));
        assertThrows(IllegalArgumentException.class, () -> RobotFootprint.rectangle(0.0, 0.5));
        assertThrows(IllegalArgumentException.class, () -> RobotFootprint.hexagon(-1.0));
        assertThrows(IllegalArgumentException.class,
            () -> RobotFootprint.polygon(List.of(new Point2d(0, 0), new Point2d(1, 0))));
    }

    // Frame + bumpers composition

    @Test
    void uniformBumpersExpandFrameEqually() {
        // Frame 0.6 wide (Y) x 0.7 long (X); 0.075 bumpers all around -> outer
        // 0.75 x 0.85; square corners -> circumradius = hypot(0.425, 0.375).
        RobotFootprint f = TestConfigs.framed(0.6, 0.7, new BumperConfigs().thickness(0.075));
        assertEquals(Math.hypot(0.425, 0.375), f.circumradiusM(), 1e-9);
        assertEquals(4, f.vertices().size());
    }

    @Test
    void perSideThicknessIsApplied() {
        // thicker front than back shifts the +X face out further.
        RobotFootprint f = TestConfigs.framed(0.6, 0.7, new BumperConfigs()
            .frontThickness(0.20).backThickness(0.05).leftThickness(0.05).rightThickness(0.05));
        double maxX = f.vertices().stream().mapToDouble(Translation2d::getX).max().orElseThrow();
        double minX = f.vertices().stream().mapToDouble(Translation2d::getX).min().orElseThrow();
        assertEquals(0.35 + 0.20, maxX, 1e-9);   // front face
        assertEquals(-(0.35 + 0.05), minX, 1e-9); // back face
    }

    @Test
    void chamferReducesCircumradiusVsSquare() {
        RobotFootprint square = TestConfigs.framed(0.6, 0.7, new BumperConfigs().thickness(0.075));
        RobotFootprint chamfered = TestConfigs.framed(0.6, 0.7, new BumperConfigs().thickness(0.075)
            .chamferCorner(Corner.FRONT_LEFT, 0.10)
            .chamferCorner(Corner.FRONT_RIGHT, 0.10)
            .chamferCorner(Corner.BACK_LEFT, 0.10)
            .chamferCorner(Corner.BACK_RIGHT, 0.10));

        assertTrue(chamfered.circumradiusM() < square.circumradiusM(),
            "chamfered=" + chamfered.circumradiusM() + " square=" + square.circumradiusM());
        // each chamfered corner becomes two vertices -> 8-sided.
        assertEquals(8, chamfered.vertices().size());
    }

    @Test
    void roundedCornerStaysWithinSquareCircumradius() {
        RobotFootprint square = TestConfigs.framed(0.6, 0.7, new BumperConfigs().thickness(0.075));
        RobotFootprint rounded = TestConfigs.framed(0.6, 0.7, new BumperConfigs().thickness(0.075)
            .roundCorner(Corner.FRONT_LEFT, 0.08));
        assertTrue(rounded.circumradiusM() <= square.circumradiusM() + 1e-9);
        // other three corners square (1 vertex each) + one rounded arc (>2 points).
        assertTrue(rounded.vertices().size() > 4);
    }

    @Test
    void mixedCornersAllowed() {
        // a mix of chamfered, rounded and square corners composes without error.
        RobotFootprint f = TestConfigs.framed(0.6, 0.7, new BumperConfigs().thickness(0.075)
            .chamferCorner(Corner.FRONT_LEFT, 0.10)
            .chamferCorner(Corner.FRONT_RIGHT, 0.10)
            // BACK_RIGHT stays square
            .roundCorner(Corner.BACK_LEFT, 0.05));
        assertTrue(f.circumradiusM() > 0);
    }

    @Test
    void sizesTakeWpilibDistances() {
        assertEquals(RobotFootprint.rectangle(0.6096, 0.762).vertices(),
            RobotFootprint.rectangle(Inches.of(24), Inches.of(30)).vertices());
        assertEquals(RobotFootprint.square(0.762).vertices(),
            RobotFootprint.square(Inches.of(30)).vertices());
        assertEquals(RobotFootprint.circle(0.254).vertices(),
            RobotFootprint.circle(Inches.of(10)).vertices());
        assertEquals(RobotFootprint.hexagon(0.3048).vertices(),
            RobotFootprint.hexagon(Feet.of(1)).vertices());
        assertThrows(NullPointerException.class, () -> RobotFootprint.circle((Distance) null));
    }

    // Config accessors

    @Test
    void bumperDefaultsAndAccessors() {
        BumperConfigs b = new BumperConfigs().frontThickness(0.08);
        assertEquals(BumperConfigs.Shape.Kind.SQUARE, b.shape(Corner.FRONT_LEFT).kind());
        assertEquals(0.0, b.backM(), 1e-12);
        assertSame(b, b.chamferCorner(Corner.FRONT_LEFT, 0.05).backThickness(0.02),
            "each setter changes the value it is called on and returns it");
        assertEquals(BumperConfigs.Shape.Kind.CHAMFER, b.shape(Corner.FRONT_LEFT).kind());
        assertEquals(0.08, b.frontM(), 1e-12);
        assertEquals(0.02, b.backM(), 1e-12);
    }
}
