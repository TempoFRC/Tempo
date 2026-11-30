package com.tempo;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.MeasuredConfigs;

/**
 * what a calibration auto ({@link TempoCalibration.Routine}) measured so far. Values not measured are NaN.
 *
 * @param routine the routine that last ended, by name ({@code "wheelRadius"}, {@code "lag"},
 *     {@code "translation"}, {@code "rotation"}, {@code "turning"}, {@code "topSpeed"}), empty
 *     before one has
 * @param finished whether the calibration has ended, every routine run or stopped early
 * @param maxVelocityMps the measured top speed (m/s)
 * @param maxAccelerationMps2 the measured acceleration (m/s^2)
 * @param maxDecelerationMps2 the measured braking deceleration (m/s^2)
 * @param maxAngularVelocityRadS the measured top turn rate in place (rad/s)
 * @param maxAngularAccelerationRadS2 the measured angular acceleration in place (rad/s^2)
 * @param lagS the measured command lag (s)
 * @param steeringLagS the measured steering lag of a swerve drive (s)
 * @param wheelRadiusM the measured wheel radius (m)
 * @param acceleration the acceleration curve, {@code {speed, acceleration}} per point (m/s,
 *     m/s^2)
 * @param turning the turning headroom, {@code {speed, rate, acceleration}} per point (m/s,
 *     rad/s, rad/s^2)
 * @param capped the readings at a configured limit the routines kept to ({@link
 *     TempoCalibration.Routine#respectLimits()}), by their {@code measured} key, such as {@code
 *     "maxVelocityMps"}: the robot may reach more
 * @param extrapolatedAboveMps where the space ended every drive below the top speed, the fastest
 *     speed the acceleration was measured at; the curve above it and the top speed are
 *     estimated. NaN where the drives reached the top speed
 * @param report the printed report, with the config line
 * @param json the result as saved ({@code tempo.calibration/v1})
 */
public record TempoCalibrationResult(
        String routine,
        boolean finished,
        double maxVelocityMps,
        double maxAccelerationMps2,
        double maxDecelerationMps2,
        double maxAngularVelocityRadS,
        double maxAngularAccelerationRadS2,
        double lagS,
        double steeringLagS,
        double wheelRadiusM,
        double[][] acceleration,
        double[][] turning,
        java.util.List<String> capped,
        double extrapolatedAboveMps,
        String report,
        String json) {

    /** read a result from its JSON and report. */
    static TempoCalibrationResult of(String routine, boolean finished, String json, String report) {
        JsonObject whole = JsonParser.parseString(json).getAsJsonObject();
        JsonObject m = whole.getAsJsonObject("measured");
        java.util.List<String> capped = new java.util.ArrayList<>();
        if (whole.has("capped")) {
            for (JsonElement key : whole.getAsJsonArray("capped")) capped.add(key.getAsString());
        }
        return new TempoCalibrationResult(routine, finished,
            number(m, "maxVelocityMps"), number(m, "maxAccelerationMps2"),
            number(m, "maxDecelerationMps2"), number(m, "maxAngularVelocityRadS"),
            number(m, "maxAngularAccelerationRadS2"), number(m, "lagS"),
            number(m, "steeringLagS"), number(m, "wheelRadiusM"), points(m, "acceleration", 2), points(m, "turning", 3),
            java.util.List.copyOf(capped), number(whole, "extrapolatedAboveMps"), report, json);
    }

    private static double[][] points(JsonObject block, String key, int width) {
        JsonArray points = block.has(key) ? block.getAsJsonArray(key) : new JsonArray();
        double[][] out = new double[points.size()][width];
        for (int i = 0; i < out.length; i++) {
            JsonArray p = points.get(i).getAsJsonArray();
            for (int j = 0; j < width; j++) {
                out[i][j] = p.get(j).getAsDouble();
            }
        }
        return out;
    }

    private static double number(JsonObject block, String key) {
        JsonElement value = block.get(key);
        return value == null || value.isJsonNull() ? Double.NaN : value.getAsDouble();
    }

    /**
     * the measured limits, to hand to {@code withMeasured(...)}.
     *
     * @return the limits parsed from {@link #json()}
     */
    public MeasuredConfigs limits() {
        return MeasuredConfigs.fromJson(json);
    }
}
