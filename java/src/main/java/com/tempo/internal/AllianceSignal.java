package com.tempo.internal;

import com.tempo.Alliance;
import static com.tempo.Alliance.*;

/** Reads the year-specific Driver Station signal with a headless fallback. */
public final class AllianceSignal {
    private AllianceSignal() {}

    public static Alliance read() {
        try {
            var opt = edu.wpi.first.wpilibj.DriverStation.getAlliance();
            if (opt.isEmpty()) return BLUE;
            return switch (opt.get()) {
                case Blue -> BLUE;
                case Red -> RED;
            };
        } catch (Exception | Error e) {
            // HAL not initialized (unit tests without WPILib sim, or pre-init context).
            return BLUE;
        }
    }

}
