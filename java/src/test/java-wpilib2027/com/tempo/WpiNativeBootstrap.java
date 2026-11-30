package com.tempo;

import org.junit.platform.launcher.LauncherSession;
import org.junit.platform.launcher.LauncherSessionListener;

/**
 * keeps missing WPILib natives throwable throughout the test session.
 * this plain Gradle suite has WPILib classes without JNI libraries on
 * {@code java.library.path}. WPILib 2026 raises a catchable
 * {@code NoClassDefFoundError}, allowing off-robot fallbacks.
 *
 * <p>in verified WPILib 2027 alpha-6 bytecode, failed native loads in
 * {@code JNIWrapper}, {@code NetworkTablesJNI}, and {@code WPIUtilJNI} call
 * {@code System.exit(1)}. One NetworkTables test can terminate the executor,
 * including the approximately 26 classes observed queued behind it.
 *
 * <p>{@code Helper.setExtractOnStaticLoad(false)} skips each load-or-exit branch.
 * the unlinked class then raises {@link UnsatisfiedLinkError} on its first native call.
 *
 * <p>{@code META-INF/services} registration runs this before test classes load.
 * reachable libraries retain normal WPILib loading, including extracted sim natives.
 */
public final class WpiNativeBootstrap implements LauncherSessionListener {

    @Override
    public void launcherSessionOpened(LauncherSession session) {
        disableUnless("wpiutiljni", () ->
            org.wpilib.util.WPIUtilJNI.Helper.setExtractOnStaticLoad(false));
        disableUnless("wpiHaljni", () ->
            org.wpilib.hardware.hal.JNIWrapper.Helper.setExtractOnStaticLoad(false));
        disableUnless("ntcorejni", () ->
            org.wpilib.networktables.NetworkTablesJNI.Helper.setExtractOnStaticLoad(false));
    }

    private static void disableUnless(String library, Runnable disable) {
        if (loadable(library)) {
            return;
        }
        try {
            disable.run();
        } catch (Throwable t) {
            // WPILib not on this classpath at all; nothing to switch off.
        }
    }

    private static boolean loadable(String library) {
        try {
            System.loadLibrary(library);
            return true;
        } catch (Throwable t) {
            return false;
        }
    }
}
