package com.tempo.wpi;

import com.tempo.config.MeasuredConfigs;
import com.tempo.config.TestConfigs;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Auto;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAutos;
import com.tempo.TempoCalibration;
import com.tempo.TempoCalibrationResult;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.logging.TempoLogging;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * calibration routines run without the command scheduler on a drivetrain weaker than its
 * configuration read the drivetrain's own limits, stop at once on disable, log their result
 * and save it where {@code MeasuredConfigs.saved()} reads it back.
 */
class TempoCalibrationTest {
    private static final String PACK = """
        [meta]
        name = "Calibration"
        year = 2026
        schemaVersion = 1
        tempoVersion = "^1.0"
        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"
        [mirroring.alliance]
        strategy = "centerRotate"
        fieldCenterM = [10.0, 10.0]
        [mirroring.naming]
        allianceSwaps = []
        symmetrySwaps = []
        """;
    private static final double DT = 0.02;

    @TempDir Path directory;
    private final Plant plant = new Plant();
    private double t;
    private boolean disabled;
    private boolean outputFails;
    private ChassisSpeeds command = new ChassisSpeeds();

    /**
     * a swerve drive at 75% of its configuration: commands act 30 ms late, a velocity loop of
     * gain 25 drives toward them within the current-limited acceleration, and the modules share
     * their speed between driving and turning.
     */
    static final class Plant {
        final double moduleSpeed = 3.375;
        final double radius = 0.36;
        final double accel = 6.75;
        final double decel = 7.5;
        final double alpha = 22.5;
        double x = 2.0;
        double y = 2.0;
        double heading;
        double vx;
        double vy;
        double w;
        double time;
        final ArrayDeque<double[]> queue = new ArrayDeque<>();
        double[] applied = {0, 0, 0};

        void step(ChassisSpeeds c, double dt) {
            queue.add(new double[] {time + 0.03, c.vxMetersPerSecond, c.vyMetersPerSecond,
                c.omegaRadiansPerSecond});
            int n = 20;
            double h = dt / n;
            for (int i = 0; i < n; i++) {
                while (!queue.isEmpty() && queue.peek()[0] <= time + 1e-12) {
                    double[] q = queue.poll();
                    applied = new double[] {q[1], q[2], q[3]};
                }
                double cos = Math.cos(heading);
                double sin = Math.sin(heading);
                double dvx = applied[0] * cos - applied[1] * sin;
                double dvy = applied[0] * sin + applied[1] * cos;
                double dw = applied[2];
                double demand = Math.hypot(dvx, dvy) + Math.abs(dw) * radius;
                if (demand > moduleSpeed) {
                    double k = moduleSpeed / demand;
                    dvx *= k;
                    dvy *= k;
                    dw *= k;
                }
                double speed = Math.hypot(vx, vy);
                double headroom = Math.max(0.0, Math.min(1.0,
                    (moduleSpeed - speed - Math.abs(w) * radius) / (0.25 * moduleSpeed)));
                double ex = dvx - vx;
                double ey = dvy - vy;
                double err = Math.hypot(ex, ey);
                if (err > 0) {
                    double cap = Math.hypot(dvx, dvy) > speed ? accel * headroom : decel;
                    double a = Math.min(25.0 * err, cap);
                    vx += ex / err * a * h;
                    vy += ey / err * a * h;
                }
                double cap = Math.abs(dw) > Math.abs(w) ? alpha * headroom : alpha * 1.1;
                w += Math.max(-cap, Math.min(cap, 25.0 * (dw - w))) * h;
                x += vx * h;
                y += vy * h;
                heading += w * h;
                time += h;
            }
        }

        ChassisSpeeds measured() {
            double cos = Math.cos(heading);
            double sin = Math.sin(heading);
            return new ChassisSpeeds(vx * cos + vy * sin, -vx * sin + vy * cos, w);
        }
    }

    @BeforeEach
    void setUp() throws IOException {
        Path pack = directory.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            new TrajectoryConstraints(4.5, 9.0, 9.0, 0.0, 0.0), FollowerGains.defaults(),
            RobotFootprint.circle(0.45)), pack);
        Setlist.resetForTesting();
        Setlist.setClockForTesting(() -> t);
        com.tempo.internal.DirectRuns.disabledSourceForTesting(() -> disabled);
        Setlist.configure(() -> new Pose2d(plant.x, plant.y, new Rotation2d(plant.heading)),
            reset -> {}, speeds -> {
                if (outputFails) throw new IllegalStateException("the drive output failed");
                command = speeds;
            }, plant::measured);
        MeasuredConfigs.savedFileForTesting(directory.resolve("calibration.json"));
        TempoAutos.autoRegister(false);
    }

    @AfterEach
    void tearDown() {
        Tempo.stop();
        TempoLogging.off();
        MeasuredConfigs.savedFileForTesting(null);
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    /** run {@code auto} a loop at a time through {@code Tempo.update()} until it ends. */
    private void run(Auto auto, double maxS, Runnable everyLoop) {
        auto.start();
        // the calibration is made off the loop; wait for it so the loops below drive it
        if (auto instanceof TempoCalibration.Routine routine) routine.result();
        double until = t + maxS;
        while (!auto.isFinished() && t < until) {
            Tempo.update();
            if (everyLoop != null) everyLoop.run();
            plant.step(command, DT);
            t += DT;
        }
        assertTrue(auto.isFinished(), "still running after " + maxS + " s");
        // the run's report and saving finish off the loop; result() waits for them
        if (auto instanceof TempoCalibration.Routine routine) routine.result();
    }

    private static void near(String what, double measured, double truth, double share) {
        assertTrue(Math.abs(measured / truth - 1.0) <= share,
            what + ": " + measured + " against " + truth);
    }

    @Test
    void rotationAndTranslationReadTheDrivetrainsOwnLimits() throws IOException {
        List<TempoCalibrationResult> logged = new ArrayList<>();
        TempoLogging.calibration(logged::add).apply();
        TempoCalibration.Routine rotationAuto =
            TempoCalibration.rotation().space(6.0).saveToRobot();
        TempoCalibration.Routine translationAuto =
            TempoCalibration.translation().space(6.0).saveToRobot();
        run(rotationAuto, 60.0, null);
        TempoCalibrationResult rotation = rotationAuto.result();
        near("top turn rate", rotation.maxAngularVelocityRadS(),
            plant.moduleSpeed / plant.radius, 0.03);
        near("angular acceleration", rotation.maxAngularAccelerationRadS2(), plant.alpha, 0.03);
        // a spin ends facing the heading it started at
        assertTrue(Math.abs(Math.IEEEremainder(plant.heading, 2.0 * Math.PI)) < 0.06,
            "heading " + plant.heading);
        run(translationAuto, 90.0, null);
        TempoCalibrationResult translation = translationAuto.result();
        near("top speed", translation.maxVelocityMps(), plant.moduleSpeed, 0.03);
        near("acceleration", translation.maxAccelerationMps2(), plant.accel, 0.03);
        near("deceleration", translation.maxDecelerationMps2(), plant.decel, 0.03);
        assertTrue(translation.capped().isEmpty());
        assertTrue(Double.isNaN(translation.extrapolatedAboveMps()));
        assertTrue(translation.report().contains("new MeasuredConfigs()"),
            translation.report());
        // each routine's result was logged, and the saved file keeps both runs' readings
        assertFalse(logged.isEmpty());
        assertEquals("translation", logged.get(logged.size() - 1).routine());
        MeasuredConfigs saved = MeasuredConfigs.saved();
        assertEquals(translation.maxVelocityMps(), saved.maxVelocityMps());
        assertEquals(rotation.maxAngularVelocityRadS(), saved.maxAngularVelocityRadS());
    }

    @Test
    void aShortFloorEstimatesTheTopSpeed() {
        TempoCalibration.Routine auto = TempoCalibration.translation().space(2.0);
        run(auto, 90.0, null);
        TempoCalibrationResult result = auto.result();
        assertTrue(result.extrapolatedAboveMps() < plant.moduleSpeed, result.json());
        assertTrue(result.maxVelocityMps() > result.extrapolatedAboveMps(), result.json());
        assertTrue(result.json().contains("\"topSpeedEstimate\""), result.json());
        assertTrue(result.report().contains("(extrapolated)"), result.report());
    }

    @Test
    void aMeasuredTopSpeedReplacesTheEstimateInTheSavedFile() {
        run(TempoCalibration.translation().space(2.0).saveToRobot(), 90.0, null);
        assertTrue(MeasuredConfigs.saved().maxVelocityMps() > plant.moduleSpeed * 1.05);
        TempoCalibration.Routine shortRun = TempoCalibration.topSpeed().space(2.0).saveToRobot();
        run(shortRun, 90.0, null);
        assertTrue(shortRun.result().json().contains("\"topSpeedAtLeastMps\""),
            shortRun.result().json());
        assertTrue(shortRun.result().json().contains("\"floorNeededM\""));
        TempoCalibration.Routine measured =
            TempoCalibration.topSpeed().space(10.0).saveToRobot();
        run(measured, 90.0, null);
        double top = measured.result().maxVelocityMps();
        near("top speed", top, plant.moduleSpeed, 0.03);
        MeasuredConfigs saved = MeasuredConfigs.saved();
        assertEquals(top, saved.maxVelocityMps());
        near("acceleration kept", saved.maxAccelerationMps2(), plant.accel, 0.03);
    }

    /** the limits the report's config line builds, as pasting it would: each call made in turn. */
    private static MeasuredConfigs pasted(String report) throws ReflectiveOperationException {
        String[] lines = report.split("\n");
        int start = 0;
        while (!lines[start].trim().equals("new MeasuredConfigs()")) start++;
        MeasuredConfigs out = new MeasuredConfigs();
        for (int i = start + 1; i < lines.length && lines[i].trim().startsWith("."); i++) {
            String call = lines[i].trim();
            String method = call.substring(1, call.indexOf('('));
            String[] parts = call.substring(call.indexOf('(') + 1, call.lastIndexOf(')'))
                .split(",");
            Class<?>[] types = new Class<?>[parts.length];
            Object[] args = new Object[parts.length];
            for (int k = 0; k < parts.length; k++) {
                types[k] = double.class;
                args[k] = Double.parseDouble(parts[k].trim());
            }
            out = (MeasuredConfigs) MeasuredConfigs.class.getMethod(method, types)
                .invoke(out, args);
        }
        return out;
    }

    @Test
    void theConfigLineBuildsTheLimitsSavedLoads() throws Exception {
        run(TempoCalibration.translation().space(6.0).saveToRobot(), 90.0, null);
        TempoCalibration.Routine rotation = TempoCalibration.rotation().saveToRobot();
        run(rotation, 60.0, null);
        String report = rotation.result().report();
        assertEquals(MeasuredConfigs.saved().toJson(), pasted(report).toJson(), report);
        assertTrue(report.contains(".accelerationAt("), report);
        assertTrue(report.strip().endsWith(")"), report);
    }

    @Test
    void withoutSavingNothingIsWrittenAndTheLineHoldsThisRun() throws Exception {
        TempoCalibration.Routine rotation = TempoCalibration.rotation();
        run(rotation, 60.0, null);
        assertFalse(Files.exists(MeasuredConfigs.savedFile()));
        String report = rotation.result().report();
        assertTrue(report.contains("this run's readings only"), report);
        assertTrue(report.contains("saveToRobot()"), report);
        assertEquals(rotation.result().limits().toJson(), pasted(report).toJson(), report);
    }

    @Test
    void aSaveThatFailsSaysSoInTheReport() throws IOException {
        // the file's directory is a regular file, so the write cannot succeed
        Path blocker = directory.resolve("blocker");
        Files.writeString(blocker, "");
        MeasuredConfigs.savedFileForTesting(blocker.resolve("calibration.json"));
        TempoCalibration.Routine rotation = TempoCalibration.rotation().saveToRobot();
        run(rotation, 60.0, null);
        String report = rotation.result().report();
        assertFalse(report.contains("Saved to"), report);
        assertTrue(report.contains("Could not save to "
            + blocker.resolve("calibration.json")), report);
        assertFalse(Files.exists(blocker.resolve("calibration.json")));
    }

    @Test
    void aSaveReplacesTheFileRatherThanWritingOverIt() throws IOException {
        Path file = MeasuredConfigs.savedFile();
        String previous = """
            {"schema":"tempo.calibration/v1","measured":{"wheelRadiusM":0.05012,"lagS":0.0312},\
            "configured":{},"routines":[],"notes":[]}""";
        Files.writeString(file, previous);
        // a second name for the file saved before sees any write made into it
        Path kept = directory.resolve("kept.json");
        Files.createLink(kept, file);
        run(TempoCalibration.rotation().saveToRobot(), 60.0, null);
        assertEquals(previous, Files.readString(kept));
        String saved = Files.readString(file);
        assertTrue(saved.contains("maxAngularVelocityRadS"), saved);
        assertTrue(saved.contains("0.05012"), saved);
        assertFalse(Files.exists(directory.resolve("calibration.json.tmp")));
    }

    @Test
    void aSaveOverADamagedFileLeavesAWholeOne() throws IOException {
        Path file = MeasuredConfigs.savedFile();
        for (String damaged : new String[] {"", "{\"schema\":\"tempo.calibration/v1\",\"measured\":{\"maxVel"}) {
            Files.writeString(file, damaged);
            assertTrue(MeasuredConfigs.saved().isEmpty());
            run(TempoCalibration.rotation().saveToRobot(), 60.0, null);
            assertTrue(MeasuredConfigs.saved().maxAngularVelocityRadS() > 0.0);
        }
    }

    @Test
    void respectingTheLimitsCapsTheReadings() throws IOException {
        Path pack = directory.resolve("pack.toml");
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            new TrajectoryConstraints(2.5, 4.0, 9.0, 0.0, 0.0), FollowerGains.defaults(),
            RobotFootprint.circle(0.45)), pack);
        TempoCalibration.Routine auto =
            TempoCalibration.translation().space(6.0).respectLimits();
        double[] fastest = {0.0};
        run(auto, 90.0, () -> fastest[0] = Math.max(fastest[0],
            Math.hypot(command.vxMetersPerSecond, command.vyMetersPerSecond)));
        TempoCalibrationResult result = auto.result();
        assertTrue(fastest[0] <= 2.5 + 1e-9, "fastest command " + fastest[0]);
        assertTrue(result.capped().contains("maxVelocityMps"), result.json());
        assertTrue(result.maxVelocityMps() <= 2.5 * 1.02, result.json());
        // by default the same limits cap nothing
        TempoCalibration.Routine free = TempoCalibration.translation().space(6.0);
        run(free, 90.0, null);
        assertTrue(free.result().capped().isEmpty(), free.result().json());
        near("top speed", free.result().maxVelocityMps(), plant.moduleSpeed, 0.03);
    }

    @Test
    void aWheelRadiusWithoutWheelPositionsSaysItWasSkipped() {
        TempoCalibration.Routine auto = TempoCalibration.wheelRadius();
        run(auto, 10.0, null);
        TempoCalibrationResult result = auto.result();
        assertTrue(result.json().contains("\"outcome\":\"skipped\""), result.json());
        assertTrue(result.report().contains("[skipped:"), result.report());
    }

    @Test
    void disablingStopsTheRoutineAtOnce() {
        TempoCalibration.Routine auto = TempoCalibration.translation().space(6.0);
        double[] disableAt = {Double.NaN};
        run(auto, 30.0, () -> {
            if (Double.isNaN(disableAt[0]) && Math.hypot(plant.vx, plant.vy) > 1.0) {
                disableAt[0] = t;
                disabled = true;
            }
        });
        assertEquals(0.0, command.vxMetersPerSecond);
        assertEquals(0.0, command.vyMetersPerSecond);
        assertEquals(0.0, command.omegaRadiansPerSecond);
        TempoCalibrationResult result = auto.result();
        assertNotNull(result);
        assertTrue(result.json().contains("\"outcome\":\"stopped\""), result.json());
        assertTrue(result.report().contains("disabled"), result.report());
    }

    /**
     * the boot warm-up, run while the robot is disabled and its loop pre-plans a selected
     * calibration auto, starts no calibration and drives nothing; the calibration enabled after
     * it runs as one with no warm-up before it does.
     */
    @Test
    void aBootWarmupStartsNoCalibrationAndOneEnabledAfterItRuns() throws Exception {
        TempoAutos.autoRegister(true);
        TempoCalibration.Routine rotationAuto = TempoCalibration.rotation().space(6.0);
        assertTrue(TempoAutos.get(rotationAuto.name()) == rotationAuto);
        disabled = true;
        java.lang.reflect.Field joined = RouteWarmup.class.getDeclaredField("setlistJoined");
        joined.setAccessible(true);
        joined.set(null, false);
        java.lang.reflect.Method start = Tempo.class.getDeclaredMethod(
            "startWarmup", Runnable.class, java.util.function.BooleanSupplier.class);
        start.setAccessible(true);
        Thread warmup = (Thread) start.invoke(null, (Runnable) () -> { },
            (java.util.function.BooleanSupplier) com.tempo.internal.DirectRuns::robotDisabled);
        double startX = plant.x;
        double startY = plant.y;
        long deadline = System.nanoTime() + 120_000_000_000L;
        while (warmup.isAlive() && System.nanoTime() < deadline) {
            // the disabled robot's loop, pre-planning beside the warm-up
            Tempo.update();
            assertEquals(new ChassisSpeeds(), command, "the warm-up drove the robot");
            plant.step(command, DT);
            t += DT;
            Thread.sleep(5L);
        }
        assertFalse(warmup.isAlive(), "the warm-up never ended");
        assertTrue(RouteWarmup.setlistJoinedForTesting(),
            "the warm-up never ran its throwaway Setlist");
        assertFalse(rotationAuto.isFinished(), "the warm-up started the calibration");
        assertEquals(null, rotationAuto.result(), "the warm-up ran the calibration");
        assertEquals(startX, plant.x, 1e-9);
        assertEquals(startY, plant.y, 1e-9);

        disabled = false;
        run(rotationAuto, 60.0, null);
        TempoCalibrationResult rotation = rotationAuto.result();
        assertNotNull(rotation);
        assertEquals("rotation", rotation.routine());
        near("top turn rate", rotation.maxAngularVelocityRadS(),
            plant.moduleSpeed / plant.radius, 0.03);
        near("angular acceleration", rotation.maxAngularAccelerationRadS2(), plant.alpha, 0.03);
    }

    @Test
    void eachCalibrationAutoRegistersItselfUnderItsName() {
        TempoAutos.autoRegister(true);
        TempoCalibration.Routine everything = TempoCalibration.all();
        TempoCalibration.all();
        TempoCalibration.wheelRadius().wheelDistances(() -> new double[0]);
        assertEquals("Tempo Calibration: All", everything.name());
        assertEquals(List.of("Tempo Calibration: All", "Tempo Calibration: Wheel Radius"),
            TempoAutos.names());
        assertTrue(TempoAutos.get("Tempo Calibration: All") == everything);
    }

    /**
     * a calibration logging consumer that holds the worker in its first {@code holds} calls
     * until the test lets each go.
     */
    static final class Gate implements java.util.function.Consumer<TempoCalibrationResult> {
        private final int holds;
        private final java.util.concurrent.atomic.AtomicInteger calls =
            new java.util.concurrent.atomic.AtomicInteger();
        final java.util.concurrent.Semaphore entered = new java.util.concurrent.Semaphore(0);
        final java.util.concurrent.Semaphore release = new java.util.concurrent.Semaphore(0);

        Gate(int holds) {
            this.holds = holds;
        }

        @Override public void accept(TempoCalibrationResult result) {
            if (calls.incrementAndGet() > holds) return;
            entered.release();
            try {
                if (!release.tryAcquire(10, java.util.concurrent.TimeUnit.SECONDS)) {
                    throw new IllegalStateException("never released");
                }
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }

        void awaitEntered() throws InterruptedException {
            assertTrue(entered.tryAcquire(10, java.util.concurrent.TimeUnit.SECONDS),
                "the worker never reached the consumer");
        }
    }

    @Test
    void aRestartNeverTicksTheCalibrationAnEndedRunMadeLate() throws InterruptedException {
        Gate gate = new Gate(2);
        TempoLogging.calibration(gate).apply();
        TempoCalibration.Routine auto = TempoCalibration.rotation();
        // an earlier run's end holds the worker, so what follows queues behind it
        auto.start();
        auto.cancel();
        gate.awaitEntered();
        // a run cancelled before its calibration is made, and a restart
        auto.start();
        auto.cancel();
        auto.start();
        gate.release.release();
        // the cancelled run's calibration is made, then its end stops it and holds the worker
        // before freeing it
        gate.awaitEntered();
        Tempo.update();
        // the restart has no calibration of its own yet: it holds still, running
        assertFalse(auto.isFinished());
        assertEquals(0.0, command.vxMetersPerSecond);
        assertEquals(0.0, command.omegaRadiansPerSecond);
        gate.release.release();
        auto.result();
        Tempo.update();
        assertFalse(auto.isFinished());
        auto.cancel();
        assertTrue(auto.result().finished());
    }

    @Test
    void aZeroCommandThatThrowsStillEndsTheRun() {
        TempoCalibration.Routine auto = TempoCalibration.rotation();
        auto.start();
        auto.result();
        for (int i = 0; i < 5; i++) {
            Tempo.update();
            plant.step(command, DT);
            t += DT;
        }
        outputFails = true;
        assertThrows(IllegalStateException.class, auto::cancel);
        outputFails = false;
        TempoCalibrationResult result = auto.result();
        assertNotNull(result, "the run's end never reached the worker");
        assertTrue(result.finished());
        assertTrue(result.json().contains("\"outcome\":\"stopped\""), result.json());
    }

    @Test
    void aLoggingConsumerReadsTheResultWithoutWaitingOnItself() throws InterruptedException {
        TempoCalibration.Routine auto = TempoCalibration.rotation();
        java.util.concurrent.CountDownLatch read = new java.util.concurrent.CountDownLatch(1);
        List<TempoCalibrationResult> seen = new ArrayList<>();
        TempoLogging.calibration(result -> {
            seen.add(auto.result());
            read.countDown();
        }).apply();
        auto.start();
        auto.cancel();
        assertTrue(read.await(10, java.util.concurrent.TimeUnit.SECONDS),
            "result() from the consumer waited on the work calling it");
        assertNotNull(seen.get(0));
        assertTrue(seen.get(0).finished());
    }

    @Test
    void aSpaceOrFractionThatIsNotOneThrows() {
        assertThrows(IllegalArgumentException.class, () -> TempoCalibration.all().space(0.0));
        assertThrows(IllegalArgumentException.class,
            () -> TempoCalibration.all().turningFractions(0.5, 1.5));
    }
}
