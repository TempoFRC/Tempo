package com.tempo;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.internal.CorePose;
import com.tempo.internal.CoreSpeeds;
import com.tempo.internal.Point2d;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

/**
 * a WPILib value converts to Tempo's internal one bit for bit, as
 * {@code tests/fixtures/api/wpilibGeometry.json} records: x, y and every speed component
 * exactly, and a heading to the core's wrap of the input. The 2027 Rotation2d keeps only
 * its sine and cosine and reads the angle back through atan2, so on that season the
 * heading is checked against the wrap of what the rotation reports, within an ulp of pi.
 */
class WpilibGeometryConversionTest {

    private static final double ATAN2_ROUND_TRIP_RAD = 2 * Math.ulp(Math.PI);

    private static JsonObject fixture() throws IOException {
        return JsonParser.parseString(Files.readString(
            Path.of("..", "tests/fixtures/api/wpilibGeometry.json"))).getAsJsonObject();
    }

    private static double bits(JsonObject c, String key) {
        return Double.longBitsToDouble(Long.parseUnsignedLong(c.get(key).getAsString(), 16));
    }

    private static void assertBits(double expected, double actual, String what) {
        assertEquals(Double.doubleToRawLongBits(expected), Double.doubleToRawLongBits(actual),
            () -> what + ": expected " + expected + ", got " + actual);
    }

    @Test
    void posesConvertWithExactCoordinatesAndTheCoresHeadingWrap() throws IOException {
        for (JsonElement e : fixture().getAsJsonArray("poses")) {
            JsonObject c = e.getAsJsonObject();
            double heading = bits(c, "headingBits");
            Rotation2d rotation = new Rotation2d(heading);
            Pose2d pose = new Pose2d(bits(c, "xBits"), bits(c, "yBits"), rotation);
            CorePose core = CorePose.of(pose);
            assertBits(bits(c, "xBits"), core.xM(), "x");
            assertBits(bits(c, "yBits"), core.yM(), "y");
            if (Double.doubleToRawLongBits(rotation.getRadians())
                    == Double.doubleToRawLongBits(heading)) {
                assertBits(bits(c, "wrappedBits"), core.headingRad(), "heading " + heading);
            } else {
                assertEquals(bits(c, "wrappedBits"), core.headingRad(), ATAN2_ROUND_TRIP_RAD,
                    "heading " + heading);
            }
            // back to WPILib, the coordinates are unchanged and the heading is the wrapped one.
            Pose2d back = core.toWpi();
            assertBits(core.xM(), back.getX(), "x back");
            assertBits(core.yM(), back.getY(), "y back");
            assertEquals(core.headingRad(), back.getRotation().getRadians(), ATAN2_ROUND_TRIP_RAD);
        }
    }

    @Test
    void pointsConvertExactly() throws IOException {
        for (JsonElement e : fixture().getAsJsonArray("points")) {
            JsonObject c = e.getAsJsonObject();
            Point2d point = Point2d.of(new Translation2d(bits(c, "xBits"), bits(c, "yBits")));
            assertBits(bits(c, "xBits"), point.xM(), "x");
            assertBits(bits(c, "yBits"), point.yM(), "y");
            Translation2d back = point.toWpi();
            assertBits(bits(c, "xBits"), back.getX(), "x back");
            assertBits(bits(c, "yBits"), back.getY(), "y back");
        }
    }

    @Test
    void speedsConvertExactlyBothWays() throws IOException {
        for (JsonElement e : fixture().getAsJsonArray("speeds")) {
            JsonObject c = e.getAsJsonObject();
            ChassisSpeeds wpi = new ChassisSpeeds(bits(c, "vxBits"), bits(c, "vyBits"),
                bits(c, "omegaBits"));
            CoreSpeeds core = CoreSpeeds.of(wpi);
            assertBits(bits(c, "vxBits"), core.vxMps(), "vx");
            assertBits(bits(c, "vyBits"), core.vyMps(), "vy");
            assertBits(bits(c, "omegaBits"), core.omegaRadPs(), "omega");
            ChassisSpeeds back = core.toWpi();
            assertBits(bits(c, "vxBits"), back.vxMetersPerSecond, "vx back");
            assertBits(bits(c, "vyBits"), back.vyMetersPerSecond, "vy back");
            assertBits(bits(c, "omegaBits"), back.omegaRadiansPerSecond, "omega back");
        }
    }

    @Test
    void theFixtureCoversWrappedAndEdgeHeadings() throws IOException {
        boolean wrapped = false;
        boolean edge = false;
        for (JsonElement e : fixture().getAsJsonArray("poses")) {
            JsonObject c = e.getAsJsonObject();
            double heading = bits(c, "headingBits");
            wrapped |= Math.abs(heading) > Math.PI;
            edge |= Math.abs(heading) == Math.PI;
        }
        assertTrue(wrapped && edge, "the fixture needs an out-of-range and a +/-pi heading");
    }
}
