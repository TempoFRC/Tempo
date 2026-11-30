package com.tempo.internal;

import com.tempo.Alliance;
import static com.tempo.Alliance.*;

/** Reads the year-specific Driver Station signal with a headless fallback. */
public final class AllianceSignal {
    private AllianceSignal() {}

    public static Alliance read() {
        // the HAL check is what keeps the "returns BLUE without HAL" contract
        // true on 2027. Touching MatchState runs org.wpilib.hardware.hal.JNIWrapper's
        // static initializer, and alpha-6 answers a failed native load with
        // System.exit(1) (JNIWrapper.<clinit>, verified in the alpha-6 bytecode).
        // System.exit is not throwable, so the catch below cannot see it: a
        // headless JVM would vanish, mid-test or mid-tool, with no stack.
        if (!HalProbe.AVAILABLE) return BLUE;
        try {
            var opt = org.wpilib.driverstation.MatchState.getAlliance();
            if (opt.isEmpty()) return BLUE;
            return switch (opt.get()) {
                case BLUE -> BLUE;
                case RED -> RED;
            };
        } catch (Exception | Error e) {
            // HAL present but not initialized (pre-init context).
            return BLUE;
        }
    }

    /**
     * Lazily answers "would WPILib's own HAL loader succeed here?" by making the
     * identical call it makes: {@code System.loadLibrary("wpiHaljni")}, which is
     * all {@code org.wpilib.util.runtime.RuntimeLoader.loadLibrary} does. Same
     * class loader, so a success here is a no-op for WPILib's later load and a
     * failure here is exactly the failure it would have exited on. Held in a
     * nested class so the probe happens on first use, never at Alliance clinit.
     */
    private static final class HalProbe {
        static final boolean AVAILABLE = probe();

        private static boolean probe() {
            try {
                // Manual-load mode: the exiting branch of JNIWrapper's clinit is
                // switched off, so touching the HAL can only ever throw.
                if (!org.wpilib.hardware.hal.JNIWrapper.Helper.getExtractOnStaticLoad()) {
                    return true;
                }
                System.loadLibrary("wpiHaljni");
                return true;
            } catch (UnsatisfiedLinkError e) {
                // "Native library ... already loaded in another classloader" means
                // the HAL is up; anything else means there is no HAL to talk to.
                String msg = e.getMessage();
                return msg != null && msg.contains("already loaded");
            } catch (Throwable t) {
                return false;
            }
        }
    }

}
