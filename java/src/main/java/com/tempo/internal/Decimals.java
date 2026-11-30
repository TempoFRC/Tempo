package com.tempo.internal;

import java.math.BigDecimal;
import java.math.RoundingMode;

/** numbers as console lines print them, the same in every binding. */
public final class Decimals {
    private Decimals() {}

    /**
     * {@code value} to two places the way C's printf and Python's format write it: the exact
     * binary value rounded, ties to even, so 1.625 is "1.62" and 2.675, stored just below,
     * is "2.67". A negative value that rounds to zero keeps its sign.
     */
    public static String twoPlaces(double value) {
        boolean negative = value < 0.0 || (value == 0.0 && 1.0 / value < 0.0);
        String magnitude = new BigDecimal(Math.abs(value))
            .setScale(2, RoundingMode.HALF_EVEN).toPlainString();
        return negative ? "-" + magnitude : magnitude;
    }
}
