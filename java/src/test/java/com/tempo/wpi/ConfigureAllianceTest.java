package com.tempo.wpi;

import com.tempo.config.MecanumConfigs;
import com.tempo.config.LimitsConfigs;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Tempo;
import com.tempo.internal.ConfigAccess;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.AutoRegistry;
import com.tempo.internal.BuildInputs;
import com.tempo.internal.LiveAlliance;
import com.tempo.internal.LiveConfig;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.lang.reflect.Proxy;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * the optional {@code isRedAlliance} argument of {@code Tempo.configure}: true is red and false
 * is blue in every form, it stays beside the installed config, a configure without it reads the
 * Driver Station, and a build on a helper thread reads the check it started with.
 */
class ConfigureAllianceTest {

    private static class Drive implements Subsystem {
        final AtomicBoolean red = new AtomicBoolean(true);
        Pose2d getPose() { return new Pose2d(); }
        void resetPose(Pose2d pose) { }
        ChassisSpeeds getSpeeds() { return new ChassisSpeeds(); }
        void drive(ChassisSpeeds speeds) { }
        boolean isRedAlliance() { return red.get(); }
    }

    /** a drive subsystem that also implements the type of the alliance argument. */
    private static final class SupplierDrive extends Drive implements BooleanSupplier {
        int reads;
        @Override public boolean getAsBoolean() {
            reads++;
            return true;
        }
    }

    private final Drive drive = new Drive();

    private static TempoConfig config() {
        return new TempoConfig().withMecanum(new MecanumConfigs()).withFootprint(RobotFootprint.square(0.2)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults()));
    }

    @BeforeEach
    @AfterEach
    void reset() {
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    private void assertFollows(AtomicBoolean red) {
        red.set(true);
        assertEquals(Alliance.RED, LiveAlliance.read());
        red.set(false);
        assertEquals(Alliance.BLUE, LiveAlliance.read());
    }

    /** a check that answers the alliance the Driver Station does not report. */
    private static BooleanSupplier unlikeTheDriverStation() {
        boolean stationIsRed = Alliance.fromDriverStation() == Alliance.RED;
        return () -> !stationIsRed;
    }

    private static Alliance readOnHelper(BuildInputs inputs) throws Exception {
        var answer = new AtomicReference<Alliance>();
        Thread helper = new Thread(() -> answer.set(inputs.run(LiveAlliance::read)));
        helper.start();
        helper.join(10_000);
        assertFalse(helper.isAlive(), "the build never ended");
        return answer.get();
    }

    @Test
    void theSubsystemFormWithACheckBindsTheSubsystemAndReadsTheCheck() {
        TempoConfig config = config();
        Tempo.configure(drive::getPose, drive::resetPose, drive::getSpeeds, drive::drive, config,
            drive::isRedAlliance, drive);
        assertSame(ConfigAccess.frozen(config), Tempo.config());
        assertSame(drive, Setlist.sharedBindings().drive());
        assertFollows(drive.red);
    }

    @Test
    void theSubsystemFormWithoutACheckBindsTheSubsystemAndReadsTheDriverStation() {
        TempoConfig config = config();
        Tempo.configure(drive::getPose, drive::resetPose, drive::getSpeeds, drive::drive, config,
            drive);
        assertSame(ConfigAccess.frozen(config), Tempo.config());
        assertSame(drive, Setlist.sharedBindings().drive());
        assertEquals(Alliance.fromDriverStation(), LiveAlliance.read());
    }

    @Test
    void theSchedulerFreeFormWithACheckBindsNoSubsystemAndReadsTheCheck() {
        TempoConfig config = config();
        Tempo.configure(drive::getPose, drive::resetPose, drive::getSpeeds, drive::drive, config,
            drive::isRedAlliance);
        assertSame(ConfigAccess.frozen(config), Tempo.config());
        assertTrue(Setlist.isConfigured());
        assertNotSame(drive, Setlist.sharedBindings().drive());
        assertFollows(drive.red);
    }

    @Test
    void theSchedulerFreeFormWithoutACheckBindsNoSubsystemAndReadsTheDriverStation() {
        TempoConfig config = config();
        Tempo.configure(drive::getPose, drive::resetPose, drive::getSpeeds, drive::drive, config);
        assertSame(ConfigAccess.frozen(config), Tempo.config());
        assertTrue(Setlist.isConfigured());
        assertNotSame(drive, Setlist.sharedBindings().drive());
        assertEquals(Alliance.fromDriverStation(), LiveAlliance.read());
    }

    @Test
    void theConfigOnlyFormReadsTheCheckEachTime() {
        var red = new AtomicBoolean(true);
        TempoConfig config = config();
        Tempo.configure(config, red::get);
        assertSame(ConfigAccess.frozen(config), Tempo.config());
        assertFalse(Setlist.isConfigured());
        assertFollows(red);
    }

    @Test
    void aLaterConfigureWithoutACheckGoesBackToTheDriverStation() {
        BooleanSupplier unlike = unlikeTheDriverStation();
        Alliance checked = unlike.getAsBoolean() ? Alliance.RED : Alliance.BLUE;
        assertNotEquals(Alliance.fromDriverStation(), checked);

        Tempo.configure(config(), unlike);
        assertEquals(checked, LiveAlliance.read());
        Tempo.configure(config());
        assertEquals(Alliance.fromDriverStation(), LiveAlliance.read());

        Tempo.configure(drive::getPose, drive::resetPose, drive::getSpeeds, drive::drive, config(),
            unlike, drive);
        assertEquals(checked, LiveAlliance.read());
        Tempo.configure(drive::getPose, drive::resetPose, drive::getSpeeds, drive::drive, config(),
            drive);
        assertEquals(Alliance.fromDriverStation(), LiveAlliance.read());

        Tempo.configure(drive::getPose, drive::resetPose, drive::getSpeeds, drive::drive, config(),
            unlike);
        assertEquals(checked, LiveAlliance.read());
        Tempo.configure(drive::getPose, drive::resetPose, drive::getSpeeds, drive::drive, config());
        assertEquals(Alliance.fromDriverStation(), LiveAlliance.read());
    }

    @Test
    void aNullCheckIsRefusedByNameBeforeAnythingIsInstalled() {
        TempoConfig config = config();
        BooleanSupplier none = null;
        assertRefused(() -> Tempo.configure(config, none));
        assertRefused(() -> Tempo.configure(drive::getPose, drive::resetPose, drive::getSpeeds,
            drive::drive, config, none));
        assertRefused(() -> Tempo.configure(drive::getPose, drive::resetPose, drive::getSpeeds,
            drive::drive, config, none, drive));
        assertFalse(Tempo.isReady());
        assertFalse(Setlist.isConfigured());
    }

    @Test
    void aRefusedCheckLeavesTheInstalledConfigAndCheckInPlace() {
        TempoConfig installed = config();
        Tempo.configure(drive::getPose, drive::resetPose, drive::getSpeeds, drive::drive,
            installed, drive::isRedAlliance, drive);
        BooleanSupplier none = null;
        assertRefused(() -> Tempo.configure(config(), none));
        assertRefused(() -> Tempo.configure(() -> null, pose -> { }, () -> null, speeds -> { },
            config(), none));
        assertRefused(() -> Tempo.configure(() -> null, pose -> { }, () -> null, speeds -> { },
            config(), none, new Drive()));
        assertSame(ConfigAccess.frozen(installed), Tempo.config());
        assertSame(drive, Setlist.sharedBindings().drive());
        assertFollows(drive.red);
    }

    private static void assertRefused(org.junit.jupiter.api.function.Executable call) {
        assertEquals("isRedAlliance is required",
            assertThrows(NullPointerException.class, call).getMessage());
    }

    @Test
    void aBuildOnAHelperThreadKeepsTheCheckItStartedWith() throws Exception {
        Tempo.configure(config(), () -> true);
        BuildInputs started = BuildInputs.capture();
        BuildInputs second = started.again();
        BuildInputs third = started.again();
        Tempo.configure(config(), () -> false);
        assertEquals(Alliance.BLUE, LiveAlliance.read());
        assertEquals(Alliance.RED, readOnHelper(started));
        assertEquals(Alliance.RED, readOnHelper(second));

        // a configure with no check leaves a running build on the check it started with
        Tempo.configure(config());
        assertEquals(Alliance.RED, readOnHelper(third));
    }

    @Test
    void aBuildStartedWithoutACheckKeepsReadingTheDriverStation() throws Exception {
        Tempo.configure(config());
        BuildInputs started = BuildInputs.capture();
        BooleanSupplier unlike = unlikeTheDriverStation();
        Tempo.configure(config(), unlike);
        assertNotEquals(Alliance.fromDriverStation(), LiveAlliance.read());
        assertEquals(Alliance.fromDriverStation(), readOnHelper(started));
    }

    @Test
    void inputsCapturedInsideABuildKeepItsCheck() throws Exception {
        Tempo.configure(config(), () -> true);
        BuildInputs outer = BuildInputs.capture();
        Tempo.configure(config(), () -> false);
        var nested = new AtomicReference<Alliance>();
        Thread helper = new Thread(() -> outer.run(() -> {
            BuildInputs inner = BuildInputs.capture();
            nested.set(inner.run(LiveAlliance::read));
            return null;
        }));
        helper.start();
        helper.join(10_000);
        assertFalse(helper.isAlive(), "the build never ended");
        assertEquals(Alliance.RED, nested.get());
    }

    @Test
    void aSubsystemThatIsAlsoABooleanSupplierIsTheSubsystem() {
        var both = new SupplierDrive();
        Tempo.configure(both::getPose, both::resetPose, both::getSpeeds, both::drive, config(),
            both);
        assertSame(both, Setlist.sharedBindings().drive());
        assertEquals(Alliance.fromDriverStation(), LiveAlliance.read());
        assertEquals(0, both.reads, "the subsystem was read as an alliance check");
    }

    @Test
    void theSevenArgumentFormTakesOneObjectAsBothCheckAndSubsystem() {
        var both = new SupplierDrive();
        Tempo.configure(both::getPose, both::resetPose, both::getSpeeds, both::drive, config(),
            both, both);
        assertSame(both, Setlist.sharedBindings().drive());
        assertEquals(Alliance.RED, LiveAlliance.read());
        assertEquals(1, both.reads);
    }

    @Test
    void aLiveConfigRebuildKeepsTheCheck() {
        double[] speed = {3.0};
        TempoConfig live = new TempoConfig().withMecanum(new MecanumConfigs()).withFootprint(RobotFootprint.square(0.2)).withLimits(new LimitsConfigs().maxVelocity(() -> speed[0])
                .maxAcceleration(Units.MetersPerSecondPerSecond.of(3.0)));
        var red = new AtomicBoolean(true);
        Tempo.configure(live, red::get);
        speed[0] = 2.0;
        assertTrue(LiveConfig.pollNow());
        assertNotSame(live, Tempo.config());
        assertFollows(red);
    }

    @Test
    void aRouteBuiltAheadByConfigureReadsTheCheckGivenWithIt() throws Exception {
        Tempo.configure(config());
        Composer.named("Ahead").startAt(new Pose2d()).to(1.0, 0.0);
        var warmerField = AutoRegistry.class.getDeclaredField("warmer");
        warmerField.setAccessible(true);
        var real = (AutoRegistry.Warmer) warmerField.get(null);
        var seen = new AtomicReference<Alliance>();
        var recording = (AutoRegistry.Warmer) Proxy.newProxyInstance(
            AutoRegistry.Warmer.class.getClassLoader(),
            new Class<?>[] {AutoRegistry.Warmer.class},
            (proxy, method, args) -> {
                if (method.getName().equals("prebuild")) {
                    seen.set(LiveAlliance.read());
                }
                if (method.getName().equals("frozen")) {
                    return true;
                }
                return method.getReturnType() == boolean.class ? Boolean.FALSE : null;
            });
        AutoRegistry.installWarmer(recording);
        try {
            Tempo.configure(config(), () -> true);
        } finally {
            AutoRegistry.installWarmer(real);
        }
        assertEquals(Alliance.RED, seen.get());
    }
}
