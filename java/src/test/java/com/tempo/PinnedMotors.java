package com.tempo;

import edu.wpi.first.math.system.plant.DCMotor;

/**
 * Kraken X60 models with the constants WPILib 2026.2.1 and 2027 alpha-6 and alpha-7 ship, so
 * the limit tests and the fixture tables they share with Python and C++ read the same motor on
 * every WPILib a suite runs against. WPILib 2027 alpha-8 changed them: X60 7.157 N m, 374.4 A
 * and 635.1 rad/s; X60 FOC 9.362 N m, 476.1 A and 605.8 rad/s
 * ({@code tests/fixtures/api/motorPresets.json}).
 */
public final class PinnedMotors {
    private PinnedMotors() {}

    public static DCMotor krakenX60(int motors) {
        return new DCMotor(12, 7.09, 366, 2, 6000 * Math.PI / 30, motors);
    }

    public static DCMotor krakenX60Foc(int motors) {
        return new DCMotor(12, 9.37, 483, 2, 5800 * Math.PI / 30, motors);
    }
}
