package com.tempo.internal;

import edu.wpi.first.math.system.plant.DCMotor;
import java.util.Set;
import java.util.function.Supplier;

/** Current-limited wheel torque shared by hardware limits and speed presets. */
public final class DrivePhysics {
    // the warnings a live config has printed, on the thread resolving it
    private static final ThreadLocal<Set<String>> SAID = new ThreadLocal<>();
    private static final int MAX_SAID = 32;

    private DrivePhysics() {}

    /** the geared motor's nominal-voltage stall current bounds available torque. */
    public static double wheelTorqueNm(DCMotor motor, double currentPerMotorA, int motorCount) {
        return motor.getTorque(Math.min(currentPerMotorA, motor.stallCurrentAmps)) * motorCount;
    }

    /**
     * Zero-speed torque available after the static share of the loss calibrated at
     * the drivetrain's measured maximum wheel speed at 12 V. Presets reduce motor
     * effort without changing the physical loss estimate.
     */
    public static double netWheelTorqueNm(DCMotor motor, double currentPerMotorA,
            int motorCount, double maxDriveSpeedMps, double wheelRadiusM, double currentFraction) {
        return model("", motor, currentPerMotorA, motorCount, maxDriveSpeedMps,
            wheelRadiusM, currentFraction).get("netTorque").getAsDouble();
    }

    private static com.google.gson.JsonObject model(String group, DCMotor motor, double current,
            int count, double speed, double radius, double fraction) {
        var request = new com.google.gson.JsonObject();
        request.addProperty("op", "drive");
        request.addProperty("group", group);
        request.addProperty("current", current);
        request.addProperty("count", count);
        request.addProperty("speed", speed);
        request.addProperty("radius", radius);
        request.addProperty("fraction", fraction);
        var constants = new com.google.gson.JsonObject();
        constants.addProperty("nominalVoltage", motor.nominalVoltageVolts);
        constants.addProperty("stallTorque", motor.stallTorqueNewtonMeters);
        constants.addProperty("stallCurrent", motor.stallCurrentAmps);
        constants.addProperty("freeCurrent", motor.freeCurrentAmps);
        constants.addProperty("freeSpeed", motor.freeSpeedRadPerSec);
        request.add("motor", constants);
        return AuthoringQuery.call(request, null).getAsJsonObject();
    }

    /** Calibration warnings use the same current budget as the derived torque. */
    public static String calibrationWarning(String group, DCMotor motor, double currentPerMotorA,
            double maxDriveSpeedMps, double wheelRadiusM) {
        var warning = model(group, motor, currentPerMotorA, 1, maxDriveSpeedMps,
            wheelRadiusM, 1).get("warning");
        return warning.isJsonNull() ? null : warning.getAsString();
    }

    /**
     * Report {@link #calibrationWarning} on stderr. Warning severity, not a throw:
     * a slow drivetrain remains a buildable configuration, and the constraints
     * derive either way. The hard failure stays with a loss that takes the whole
     * current budget, where no acceleration is left to derive.
     */
    public static void reportCalibration(String group, DCMotor motor, double currentPerMotorA,
            double maxDriveSpeedMps, double wheelRadiusM) {
        String message =
            calibrationWarning(group, motor, currentPerMotorA, maxDriveSpeedMps, wheelRadiusM);
        if (message == null) {
            return;
        }
        Set<String> said = SAID.get();
        if (said == null) {
            if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(message);
        } else if (said.add(message)) {
            TempoConsole.err(message);
            if (said.size() > MAX_SAID) said.clear();
        }
    }

    /**
     * run {@code resolve}, a live config resolving on the robot loop, with its calibration
     * warnings queued for the console and each text printed once across the resolves that share
     * {@code said}. A value tuned at 5 Hz would otherwise repeat the same line on every rebuild.
     */
    public static <T> T sayingOnce(Set<String> said, Supplier<T> resolve) {
        SAID.set(said);
        try {
            return resolve.get();
        } finally {
            SAID.remove();
        }
    }
}
