package com.tempo.wpi;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

/** a facing heading is a plan heading, so it takes the core's correctly rounded atan2. */
class PoseFacingTest {

    @Test
    void facingTakesTheCoresAtan2() {
        // atan2(4, 5): StrictMath returns the next double up
        double heading = Pose.at(0.0, 0.0)
            .facing(new Pose2d(5.0, 4.0, new Rotation2d()))
            .getRotation()
            .getRadians();
        assertEquals(0x3fe5977a5103ea92L, Double.doubleToRawLongBits(heading));
    }
}
