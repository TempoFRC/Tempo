package com.tempo;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.sun.jna.Pointer;
import com.tempo.config.TempoConfig;
import com.tempo.config.MeasuredConfigs;
import com.tempo.internal.CalibrationAccess;
import com.tempo.internal.ConfigHandle;
import com.tempo.internal.DirectRuns;
import com.tempo.internal.LogWiring;
import com.tempo.internal.TempoNative;
import com.tempo.internal.commands.Lifecycle;
import com.tempo.internal.commands.LocalRequirement;
import com.tempo.wpi.Setlist;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.units.measure.Distance;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Objects;
import java.util.Set;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.Future;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.concurrent.TimeUnit;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * autos that measure the robot's own limits so routes plan with them: the top speed and the
 * acceleration at each speed, braking, how fast the robot can still turn while it drives, the
 * top turn rate and angular acceleration in place, the command lag and the wheel radius. Each is
 * an ordinary Tempo {@link Auto} that names itself and registers with {@link TempoAutos} as it
 * is made, like {@code Setlist.named(...)}.
 *
 * <pre>{@code
 * TempoCalibration.Routine calibrate = TempoCalibration.all()
 *     .modulePositions(() -> drivetrain.getState().ModulePositions);
 *
 * autoChooser.addOption("Calibrate", calibrate.command());   // a team's own chooser
 * // or: TempoAutos.chooser() lists it; or calibrate.start() without the scheduler
 * }</pre>
 *
 * <p>The straight drives run first, forward and back along the way the robot faces at full
 * speed, so aim it at clear floor; the routines that turn it run last, and each turns it back to
 * the heading it started at. Every drive stays within half of {@link Routine#space(double)}
 * either side of where the robot starts. Disabling the robot stops it at once.
 *
 * <p>The configured limits do not cap the routines: they measure the robot, and the limits a
 * team states still lower the measured ones when routes plan. {@link Routine#respectLimits()}
 * keeps every command within the configured limits instead, and marks a reading at one of them
 * capped.
 *
 * <p>When a routine ends it prints what it measured, ending with a {@link MeasuredConfigs}
 * block to paste into {@code withMeasured(...)}, and hands the result to {@code
 * TempoLogging.calibration(...)}. With {@link Routine#saveToRobot()} it also merges the readings
 * into {@link MeasuredConfigs#savedFile()}, where {@link MeasuredConfigs#saved()} loads
 * them.
 */
public final class TempoCalibration {

    /** the routines {@link #all()} runs, in order: the straight drives first. */
    private static final String[] NAMES = {"translation", "lag", "turning", "rotation",
        "wheelRadius"};

    /** the clear floor a routine assumes when none is given (m, in a line). */
    public static final double DEFAULT_SPACE_M = 3.0;

    static {
        CalibrationAccess.install(auto -> auto instanceof Routine routine
            ? routine.fingerprint() : null);
        CalibrationAccess.installRuns(auto -> auto instanceof Routine routine
            ? routine::readyRun : null);
    }

    private TempoCalibration() {}

    /** forces a directory's entries to storage. */
    interface DirectorySync {
        void sync(Path directory) throws IOException;
    }

    /**
     * writes a sibling file, forces it to storage and renames it over {@code file}, so that a
     * write or a power cut leaves either the file saved before or the new one, each whole. A
     * rename that reaches storage ahead of the data it names leaves an empty or cut-short file.
     * The rename itself is durable once its directory is synced: a directory that cannot be
     * synced on this platform or filesystem is left as it is, and a sync that fails for another
     * reason is said to {@code warn}, since the file is whole but may not outlast a power loss.
     */
    static void writeReplacing(Path file, String text, DirectorySync sync,
            Consumer<String> warn) throws IOException {
        Path partial = file.resolveSibling(file.getFileName() + ".tmp");
        try {
            try (var channel = java.nio.channels.FileChannel.open(partial,
                    java.nio.file.StandardOpenOption.CREATE,
                    java.nio.file.StandardOpenOption.TRUNCATE_EXISTING,
                    java.nio.file.StandardOpenOption.WRITE)) {
                var bytes = java.nio.ByteBuffer.wrap(text.getBytes(StandardCharsets.UTF_8));
                while (bytes.hasRemaining()) channel.write(bytes);
                channel.force(true);
            }
            try {
                Files.move(partial, file, java.nio.file.StandardCopyOption.REPLACE_EXISTING,
                    java.nio.file.StandardCopyOption.ATOMIC_MOVE);
            } catch (java.nio.file.AtomicMoveNotSupportedException e) {
                Files.move(partial, file, java.nio.file.StandardCopyOption.REPLACE_EXISTING);
            }
        } finally {
            Files.deleteIfExists(partial);
        }
        try {
            sync.sync(file.toAbsolutePath().getParent());
        } catch (IOException | RuntimeException failed) {
            String why = syncFailure(failed, System.getProperty("os.name", ""));
            if (why != null) {
                warn.accept("[Tempo] saved the calibration to " + file + ", but its directory could"
                    + " not be synced (" + why + "); the save may not survive a power loss");
            }
        }
    }

    private static void syncDirectory(Path directory) throws IOException {
        try (var channel = java.nio.channels.FileChannel.open(directory,
                java.nio.file.StandardOpenOption.READ)) {
            channel.force(true);
        }
    }

    /**
     * why a directory sync that threw {@code failed} leaves the save at risk, or null where the
     * platform or the filesystem has no directory sync: Windows cannot open a directory, and a
     * filesystem without one answers EINVAL or ENOTSUP.
     */
    static String syncFailure(Exception failed, String osName) {
        String why = failed.getMessage() == null ? failed.getClass().getSimpleName()
            : failed.getMessage();
        if (osName.startsWith("Windows") || why.contains("Invalid argument")
                || why.contains("not supported")) {
            return null;
        }
        return why;
    }

    /**
     * every routine in order: translation, command lag, turning, rotation, wheel radius. The
     * straight drives run first, while the robot faces the floor it was aimed at. Listed as
     * {@code "Tempo Calibration: All"}.
     *
     * @return a new calibration auto
     */
    public static Routine all() {
        return new Routine("Tempo Calibration: All", NAMES);
    }

    /**
     * drives forward and back that read the top speed, the acceleration at each speed and the
     * braking deceleration. Listed as {@code "Tempo Calibration: Translation"}.
     *
     * @return a new calibration auto
     */
    public static Routine translation() {
        return new Routine("Tempo Calibration: Translation", "translation");
    }

    /**
     * a speed ramp out and back that reads how far the drivetrain trails its commands. Listed as
     * {@code "Tempo Calibration: Command Lag"}.
     *
     * @return a new calibration auto
     */
    public static Routine lag() {
        return new Routine("Tempo Calibration: Command Lag", "lag");
    }

    /**
     * drives that read how fast the robot can still turn at each speed. Listed as {@code "Tempo
     * Calibration: Turning"}.
     *
     * @return a new calibration auto
     */
    public static Routine turning() {
        return new Routine("Tempo Calibration: Turning", "turning");
    }

    /**
     * spins in place that read the top turn rate and angular acceleration. Listed as {@code
     * "Tempo Calibration: Rotation"}.
     *
     * @return a new calibration auto
     */
    public static Routine rotation() {
        return new Routine("Tempo Calibration: Rotation", "rotation");
    }

    /**
     * one drive forward, held until its speed settles: the measured top speed, which replaces one
     * {@link #all()} estimated in a short space when it is saved. {@link #all()} does not run it.
     * It needs more floor than the others, about 8.5 m for a robot of 5 m/s and 10 m/s^2; in less
     * it reads the fastest speed reached as a lower bound and reports the floor it needs. Listed
     * as {@code "Tempo Calibration: Top Speed"}.
     *
     * @return a new calibration auto
     */
    public static Routine topSpeed() {
        return new Routine("Tempo Calibration: Top Speed", "topSpeed");
    }

    /**
     * a slow spin in place that reads the wheel radius from the gyro and the wheel positions,
     * which it needs ({@link Routine#modulePositions(Supplier)}). Listed as {@code "Tempo
     * Calibration: Wheel Radius"}.
     *
     * @return a new calibration auto
     */
    public static Routine wheelRadius() {
        return new Routine("Tempo Calibration: Wheel Radius", "wheelRadius");
    }

    /**
     * one calibration auto: a single routine, or {@link #all()} of them. The options chain as a
     * Setlist's do; each returns this auto.
     */
    public static final class Routine implements Auto {
        private final String name;
        private final String[] routines;
        private final Run run;
        // the command robot code is handed, the run schedule() starts on a drivetrain with no
        // subsystem and the run Tempo.update() drives. A chooser's option has one of its own.
        private final RunOwner commandRun;
        private final RunOwner scheduleRun;
        private final RunOwner updateRun;
        // the run start() or schedule() began last, which isFinished() reports on.
        private RunOwner latestRun;
        private double spaceM = DEFAULT_SPACE_M;
        private Supplier<double[]> wheels;
        private Object wheelSource;
        private boolean wheelsInMeters;
        private double[] turningFractions;
        private boolean respectLimits;
        private boolean saveToRobot;
        private volatile TempoCalibrationResult latest;

        private Routine(String name, String... routines) {
            this.name = name;
            this.routines = routines;
            this.run = new Run(this);
            run.setName(name);
            commandRun = new RunOwner(run);
            scheduleRun = new RunOwner(run);
            updateRun = new RunOwner(run);
            run.updateRun = updateRun;
            com.tempo.internal.AutoRegistry.declared(name, this);
        }

        /**
         * the clear floor the robot has in a straight line along the way it faces; 3 m by
         * default. The robot starts in the middle and stays within half of it either way. 2 m
         * reads the acceleration to about half the top speed of most FRC drivetrains and
         * estimates the rest from the drive model; 6 m reads the top speed itself. Spins need
         * only the robot's own footprint.
         *
         * @param space clear floor in a line; finite and positive
         * @return this auto, for chaining
         * @throws IllegalArgumentException if {@code space} is not finite and positive
         */
        public Routine space(Distance space) {
            return space(Objects.requireNonNull(space, "space")
                .in(edu.wpi.first.units.Units.Meters));
        }

        /**
         * {@link #space(Distance)} in meters.
         *
         * @param meters clear floor in a line, in meters; finite and positive
         * @return this auto, for chaining
         * @throws IllegalArgumentException if {@code meters} is not finite and positive
         */
        public Routine space(double meters) {
            if (!Double.isFinite(meters) || meters <= 0.0) {
                throw new IllegalArgumentException(
                    "[Tempo] a calibration's space must be finite and positive; got " + meters);
            }
            spaceM = meters;
            return this;
        }

        /**
         * the swerve modules' positions, for the wheel radius routine, such as a CTRE
         * drivetrain's {@code getState().ModulePositions}. Each distance is divided by the
         * configured wheel radius; the drivetrain converted its wheel turns to meters by its own
         * radius, so the radius read is right when the two are the same value, whatever it is.
         *
         * @param positions supplies each module's position
         * @return this auto, for chaining
         */
        public Routine modulePositions(Supplier<SwerveModulePosition[]> positions) {
            Objects.requireNonNull(positions, "positions");
            wheelSource = positions;
            wheels = () -> {
                SwerveModulePosition[] now = positions.get();
                if (now == null) return null;
                double[] out = new double[now.length];
                for (int i = 0; i < now.length; i++) out[i] = now[i].distanceMeters;
                return out;
            };
            wheelsInMeters = true;
            return this;
        }

        /**
         * the drive wheels' distances in meters, one per wheel, for the wheel radius routine:
         * {@link #modulePositions(Supplier)} for a differential drive's two sides or any
         * drivetrain that reports meters.
         *
         * @param meters supplies the distance each drive wheel has rolled, in meters
         * @return this auto, for chaining
         */
        public Routine wheelDistances(Supplier<double[]> meters) {
            wheels = Objects.requireNonNull(meters, "meters");
            wheelSource = meters;
            wheelsInMeters = true;
            return this;
        }

        /**
         * the drive wheels' total rotations in radians, one per wheel, for the wheel radius
         * routine: a module's drive position before any conversion to meters.
         *
         * @param radians supplies each drive wheel's total rotation, in radians
         * @return this auto, for chaining
         */
        public Routine wheelPositions(Supplier<double[]> radians) {
            wheels = Objects.requireNonNull(radians, "radians");
            wheelSource = radians;
            wheelsInMeters = false;
            return this;
        }

        /**
         * the fractions of the top speed the turning routine drives at; 0.25, 0.5, 0.75 and 1 by
         * default, each lowered to the fastest the space holds.
         *
         * @param fractions fractions of the top speed, each in (0, 1]; none restores the default
         * @return this auto, for chaining
         * @throws IllegalArgumentException if a fraction is outside (0, 1]
         */
        public Routine turningFractions(double... fractions) {
            Objects.requireNonNull(fractions, "fractions");
            for (double f : fractions) {
                if (!(f > 0.0 && f <= 1.0)) {
                    throw new IllegalArgumentException(
                        "[Tempo] turning fractions must be in (0, 1]; got " + f);
                }
            }
            turningFractions = fractions.length == 0 ? null : fractions.clone();
            return this;
        }

        /**
         * keep every command within the configured top speed, acceleration, turn rate and
         * angular acceleration, for a small or crowded floor. A reading at one of them is marked
         * capped in the result: the robot may reach more. Off by default, when the routines
         * measure the robot.
         *
         * @return this auto, for chaining
         */
        public Routine respectLimits() {
            return respectLimits(true);
        }

        /**
         * whether every command stays within the configured limits ({@link #respectLimits()}).
         *
         * @param enabled whether the commands stay within the configured limits
         * @return this auto, for chaining
         */
        public Routine respectLimits(boolean enabled) {
            respectLimits = enabled;
            return this;
        }

        /**
         * merge each run's readings into the calibration file on the robot ({@link
         * MeasuredConfigs#savedFile()}), which {@link MeasuredConfigs#saved()} loads. The
         * report's config line then holds every reading in the file. Off by default, when nothing
         * is written and the config line holds this run's readings.
         *
         * @return this auto, for chaining
         */
        public Routine saveToRobot() {
            return saveToRobot(true);
        }

        /**
         * whether runs write the robot's calibration file ({@link #saveToRobot()}).
         *
         * @param enabled whether runs write the robot's calibration file
         * @return this auto, for chaining
         */
        public Routine saveToRobot(boolean enabled) {
            saveToRobot = enabled;
            return this;
        }

        /**
         * the name it is listed under.
         *
         * @return the auto's name, such as {@code "Tempo Calibration: All"}
         */
        public String name() {
            return name;
        }

        /**
         * the result of this auto's latest run, null before one has run. A run's report, saving
         * and result are made off the robot loop as it ends; this waits for them.
         *
         * @return the latest result, or null
         */
        public TempoCalibrationResult result() {
            awaitWork();
            return latest;
        }

        /**
         * the command that runs it, in the command framework the robot uses, for a team's own
         * chooser of commands or a button: {@code whileTrue} stops it when the button is
         * released.
         *
         * @param <T> the command type of the robot's command framework
         * @return the command that runs this auto
         */
        public <T> T command() {
            run.requireDrive();
            return commandRun.command();
        }

        @Override public void schedule() {
            run.requireDrive();
            // with a subsystem the scheduler keeps runs apart, and this is the command robot
            // code is handed; without one, that command may be held inside a group
            latestRun = direct() ? scheduleRun : commandRun;
            latestRun.schedule();
        }

        /**
         * whether a run {@code owner} starts takes the drivetrain from a different auto:
         * {@code start()}, {@code schedule()} and a chooser's option do, and this auto's own
         * command does when the scheduler runs it with no command around it.
         */
        private boolean takesDrive(RunOwner owner) {
            if (owner == updateRun) return true;
            if (com.tempo.internal.UnscheduledRuns.insideARun()) return false;
            return owner != commandRun
                || com.tempo.internal.UnscheduledRuns.isScheduledAlone(owner);
        }

        /** a command of its own that runs this auto, holding the drivetrain bound now. */
        private Lifecycle readyRun() {
            Run.requireBound();
            run.requireDrive();
            return new RunOwner(run);
        }

        @Override public void start() {
            if (direct()) {
                latestRun = updateRun;
                DirectRuns.start(updateRun);
            } else {
                schedule();
            }
        }

        @Override public boolean isFinished() {
            if (latestRun == null) return false;
            return latestRun == updateRun ? DirectRuns.isFinished(updateRun)
                : !latestRun.isScheduled();
        }

        @Override public void cancel() {
            if (direct()) DirectRuns.cancel(updateRun);
            else commandRun.cancel();
            if (scheduleRun.exported() != null) scheduleRun.cancel();
        }

        /** a calibration plans nothing ahead. */
        @Override public void warmup() {}

        @Override public String toString() {
            return name;
        }

        // the routines and options, a wheel position supplier by identity
        String fingerprint() {
            return "calibration:" + name + "|" + String.join(",", routines) + "|" + spaceM + "|"
                + (wheelSource == null ? "-" : System.identityHashCode(wheelSource)) + "|"
                + wheelsInMeters + "|" + Arrays.toString(turningFractions) + "|" + respectLimits
                + "|" + saveToRobot;
        }

        /**
         * the settings a run starts from: the configuration without its measured limits, which
         * the core reads the drive model's own limits, the stated ones, the lever arm and the
         * wheel radius from.
         */
        String settings() {
            TempoConfig config = Tempo.config();
            if (config == null) {
                throw new IllegalStateException(
                    "[Tempo] call Tempo.configure(...) before a calibration runs");
            }
            JsonObject out = new JsonObject();
            out.addProperty("schema", "tempo.calibration-settings/v1");
            JsonArray names = new JsonArray();
            for (String routine : routines) names.add(routine);
            out.add("routines", names);
            out.addProperty("spaceM", spaceM / 2.0);
            out.add("config", JsonParser.parseString(ConfigHandle.unmeasuredBlob(config)));
            out.addProperty("respectLimits", respectLimits);
            out.addProperty("wheelPositions", wheelsInMeters ? "meters" : "radians");
            if (turningFractions != null) {
                JsonArray fractions = new JsonArray();
                for (double f : turningFractions) fractions.add(f);
                out.add("turningFractions", fractions);
            }
            if (saveToRobot) {
                Path file = MeasuredConfigs.savedFile();
                out.addProperty("saveToRobot", true);
                out.addProperty("savedFile", file.toString());
                try {
                    if (Files.isRegularFile(file)) {
                        out.addProperty("previous", Files.readString(file, StandardCharsets.UTF_8));
                    }
                } catch (IOException unreadable) {
                    // an unreadable file is saved over as a first run
                }
            }
            return out.toString();
        }
    }

    private static boolean direct() {
        Setlist.Bindings bindings = Setlist.sharedBindings();
        return bindings != null && bindings.driveRequirement() instanceof LocalRequirement;
    }

    /** one run of a routine on the drivetrain. */
    /**
     * the thread a run's setup and end-of-run work go to: building the settings and the core
     * calibration, and the report, the merged file and the logged result. Each takes long enough
     * on a roboRIO (100 ms and more) to stall the robot loop. One thread, so runs save in order.
     */
    private static final ThreadPoolExecutor WORKER = new ThreadPoolExecutor(1, 1, 0L,
        TimeUnit.MILLISECONDS, new LinkedBlockingQueue<>(), task -> {
            Thread thread = new Thread(task, "tempo-calibration");
            thread.setDaemon(true);
            workerThread = thread;
            return thread;
        });

    /** the thread {@link #WORKER} runs on, which never waits for its own work. */
    private static volatile Thread workerThread;

    static {
        // started as the class loads, as the first auto is made, rather than on the loop
        WORKER.prestartAllCoreThreads();
    }

    /** the work handed to {@link #WORKER} last, which later work and {@code result()} wait on. */
    private static volatile Future<?> lastWork = CompletableFuture.completedFuture(null);

    private static synchronized Future<?> submit(Runnable work) {
        Future<?> future = WORKER.submit(work);
        lastWork = future;
        return future;
    }

    /**
     * wait for the work handed to the worker so far, as {@code result()} does. On the worker
     * itself, as from a calibration logging consumer, it returns at once: the work it would wait
     * for includes the work running.
     */
    private static void awaitWork() {
        if (Thread.currentThread() == workerThread) return;
        try {
            lastWork.get();
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } catch (ExecutionException e) {
            // the work reports its own failure
        }
    }

    /**
     * one way of running a routine: the command robot code is handed, the run
     * {@code Tempo.update()} drives, or a chooser's option. A routine has one calibration at a
     * time, whose native state a second start would replace, so a start through any of them
     * ends the run another holds. The one that lost it then reports finished to whatever runs
     * it, and its end does nothing.
     */
    private static final class RunOwner extends Lifecycle {
        private final Run run;

        RunOwner(Run run) {
            this.run = run;
        }

        @Override public String getName() { return run.getName(); }
        @Override public void setName(String value) { run.setName(value); }
        @Override public Set<Object> getRequirements() { return run.getRequirements(); }
        @Override public void initialize() { run.startFor(this); }
        @Override public void execute() {
            if (run.holder == this) run.execute();
        }
        @Override public boolean isFinished() {
            return run.holder != this || run.isFinished();
        }
        @Override public void end(boolean interrupted) {
            if (run.holder != this) return;
            run.holder = null;
            run.end(interrupted);
        }
    }

    /** one run of a routine on the drivetrain. */
    private static final class Run extends Lifecycle
            implements com.tempo.internal.UnscheduledRuns.Run {
        private final Routine routine;
        // the owner whose run this is; null between runs.
        private RunOwner holder;
        // the owner Tempo.update() drives.
        private RunOwner updateRun;
        // the core calibration this run's work makes; null outside a run
        private Made made;
        private Setlist.Bindings bindings;
        private int status;
        private String running = "";
        private String lastEnded = "";
        private final double[] pose = new double[3];
        private final double[] measured = new double[3];
        private final double[] out = new double[3];
        private boolean requires;

        Run(Routine routine) {
            this.routine = routine;
        }

        void requireDrive() {
            Setlist.Bindings shared = Setlist.sharedBindings();
            if (!requires && shared != null
                    && !(shared.driveRequirement() instanceof LocalRequirement)) {
                addRequirements(shared.driveRequirement());
                requires = true;
            }
        }

        /** end the run another owner holds, then start one for {@code owner}. */
        void startFor(RunOwner owner) {
            if (holder != null) {
                holder = null;
                try {
                    end(true);
                } catch (RuntimeException | LinkageError output) {
                    // the ended run's calibration is freed whatever its zero command did, and
                    // the new run's first output reports a drivetrain that is still failing
                }
                // the zero command is robot code: a run it started is newer than this start
                if (holder != null) return;
            }
            requireBound();
            if (direct() && !com.tempo.internal.UnscheduledRuns.starting(this,
                    routine.takesDrive(owner))) {
                return;
            }
            initialize();
            holder = owner;
        }

        // no requirement keeps a calibration from another run on a drivetrain with no subsystem
        @Override public boolean onUpdateLoop() { return holder == updateRun; }
        @Override public boolean drives() { return true; }
        @Override public boolean holdsDriveRequirement() { return false; }
        @Override public Object auto() { return this; }
        @Override public void endForAnother() {
            if (holder == null) return;
            holder = null;
            try {
                end(true);
            } catch (RuntimeException | LinkageError output) {
                // the calibration is freed whatever its zero command did
            }
        }

        /** refuse a run on a robot whose drivetrain or config is not given yet. */
        static void requireBound() {
            if (Setlist.sharedBindings() == null) {
                throw new IllegalStateException(
                    "[Tempo] wire the drivetrain with Tempo.configure(...) before a calibration runs");
            }
            if (Tempo.config() == null) {
                throw new IllegalStateException(
                    "[Tempo] call Tempo.configure(...) before a calibration runs");
            }
        }

        @Override public void initialize() {
            bindings = Setlist.sharedBindings();
            requireBound();
            status = 0;
            running = "";
            lastEnded = "";
            made = new Made();
            // after any earlier run's save, so that the file this run merges with is current
            submit(new Make(routine, made));
        }

        /**
         * the core calibration one run's work makes, shared with the work that ends that run
         * and with no other run: an ended run's calibration made late never reaches the next.
         */
        private static final class Made {
            // null until the worker has made it, and again once it is freed
            volatile Pointer handle;
            volatile String refused;
        }

        // the work handed to the worker is in named classes, not lambdas: on a roboRIO the first
        // lambda a call site makes costs tens of milliseconds, which would land on the loop

        /** on the worker: the core calibration for a run. */
        private static final class Make implements Runnable {
            private final Routine routine;
            private final Made made;

            Make(Routine routine, Made made) {
                this.routine = routine;
                this.made = made;
            }

            @Override public void run() {
                try {
                    byte[] json = routine.settings().getBytes(StandardCharsets.UTF_8);
                    Pointer handle =
                        TempoNative.INSTANCE.tempo_calibration_new_v1(json, json.length);
                    if (handle == null) {
                        made.refused = "[Tempo] calibration refused: "
                            + TempoNative.INSTANCE.tempo_last_error();
                    }
                    made.handle = handle;
                } catch (RuntimeException e) {
                    made.refused = "[Tempo] calibration refused: " + e.getMessage();
                }
            }
        }

        /** on the worker: a routine's result, parsed and logged. */
        private static final class Publish implements Runnable {
            private final Run run;
            private final String name;
            private final String json;
            private final String report;

            Publish(Run run, String name, String json, String report) {
                this.run = run;
                this.name = name;
                this.json = json;
                this.report = report;
            }

            @Override public void run() {
                run.publish(name, false, json, report);
            }
        }

        /** on the worker: a run's end, its report, save and result, and freeing it. */
        private static final class Finish implements Runnable {
            private final Run run;
            private final Made made;
            private final boolean stopped;
            private final String why;
            private final String name;
            private final boolean save;

            Finish(Run run, Made made, boolean stopped, String why, String name, boolean save) {
                this.run = run;
                this.made = made;
                this.stopped = stopped;
                this.why = why;
                this.name = name;
                this.save = save;
            }

            @Override public void run() {
                // the run's own Make ran before this on the one worker thread
                Pointer h = made.handle;
                made.handle = null;
                if (h == null) return;
                try {
                    if (stopped) {
                        byte[] reason = why.getBytes(StandardCharsets.UTF_8);
                        TempoNative.INSTANCE.tempo_calibration_stop_v1(h, reason, reason.length);
                    }
                    if (save) save(h, MeasuredConfigs.savedFile());
                    String report = text(h, 1);
                    System.out.print(report);
                    run.publish(name, true, text(h, 0), report);
                } finally {
                    TempoNative.INSTANCE.tempo_calibration_free_v1(h);
                }
            }
        }

        @Override public void execute() {
            if (status != 0 || made == null) return;
            // every read and output below is robot code, which can end this run and start
            // another. The worker then frees this run's calibration, so a call that returns to
            // a different run stops here and never touches the handle again.
            Made current = made;
            Pointer handle = current.handle;
            if (handle == null) {
                // the robot holds still while the worker makes the calibration
                String refused = current.refused;
                if (refused != null) {
                    status = 2;
                    drive(0.0, 0.0, 0.0);
                    if (made != current) return;
                    throw new IllegalStateException(refused);
                }
                drive(0.0, 0.0, 0.0);
                return;
            }
            Pose2d now = bindings.poseGetter().get();
            if (made != current) return;
            if (now == null) {
                drive(0.0, 0.0, 0.0);
                return;
            }
            pose[0] = now.getX();
            pose[1] = now.getY();
            pose[2] = now.getRotation().getRadians();
            double[] speeds = null;
            if (bindings.robotRelativeSpeeds() != null) {
                ChassisSpeeds reading = bindings.robotRelativeSpeeds().get();
                if (made != current) return;
                if (reading != null) {
                    measured[0] = reading.vxMetersPerSecond;
                    measured[1] = reading.vyMetersPerSecond;
                    measured[2] = reading.omegaRadiansPerSecond;
                    speeds = measured;
                }
            }
            double[] wheels = routine.wheels == null ? null : routine.wheels.get();
            if (made != current) return;
            status = TempoNative.INSTANCE.tempo_calibration_tick_v1(handle,
                com.tempo.internal.SetlistAccess.clock(), pose, speeds, wheels,
                wheels == null ? 0 : wheels.length, out);
            if (status < 0) {
                drive(0.0, 0.0, 0.0);
                if (made != current) return;
                throw new IllegalStateException(
                    "[Tempo] calibration failed: " + TempoNative.INSTANCE.tempo_last_error());
            }
            drive(out[0], out[1], out[2]);
            if (made != current) return;
            String routineNow = text(handle, 2);
            if (!routineNow.equals(running)) {
                if (!running.isEmpty()) {
                    lastEnded = running;
                    // the texts now, while no tick runs beside them; the rest on the worker
                    String name = running;
                    String json = text(handle, 0);
                    String report = text(handle, 1);
                    submit(new Publish(this, name, json, report));
                }
                running = routineNow;
            }
        }

        private void drive(double vx, double vy, double omega) {
            bindings.velocityRunner().accept(new ChassisSpeeds(vx, vy, omega));
        }

        @Override public boolean isFinished() {
            return status != 0;
        }

        @Override public void end(boolean interrupted) {
            Made ending = made;
            made = null;
            com.tempo.internal.UnscheduledRuns.ended(this);
            // handed over first: the zero command may throw, or start the next run, whose state
            // this run's report must not read and whose work follows this run's on the worker
            if (ending != null) finish(ending);
            if (bindings != null) drive(0.0, 0.0, 0.0);
        }

        private void finish(Made ending) {
            boolean stopped = status == 0;
            String why = DirectRuns.robotDisabled() ? "the robot was disabled" : "it was interrupted";
            String name = running.isEmpty() ? lastEnded : running;
            boolean save = routine.saveToRobot;
            // no tick runs after this: the worker stops, reports, saves and frees the calibration
            submit(new Finish(this, ending, stopped, why, name, save));
        }

        // the merged result written to file, or null where it could not be; the core's report
        // says which
        private static String save(Pointer handle, Path file) {
            byte[] previous = null;
            try {
                if (Files.isRegularFile(file)) previous = Files.readAllBytes(file);
            } catch (IOException ignored) {
                previous = null;
            }
            int length = TempoNative.INSTANCE.tempo_calibration_merged_v1(handle, previous,
                previous == null ? 0 : previous.length, null, 0);
            if (length < 0) {
                saved(handle, TempoNative.INSTANCE.tempo_last_error());
                return null;
            }
            byte[] buf = new byte[length];
            TempoNative.INSTANCE.tempo_calibration_merged_v1(handle, previous,
                previous == null ? 0 : previous.length, buf, buf.length);
            String json = new String(buf, StandardCharsets.UTF_8);
            try {
                Files.createDirectories(file.getParent());
                writeReplacing(file, json, TempoCalibration::syncDirectory, warning -> {
                    if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(warning);
                });
                saved(handle, null);
                return json;
            } catch (IOException e) {
                String why = e.getMessage() == null ? e.getClass().getSimpleName()
                    : e.getMessage();
                saved(handle, why);
                if (!com.tempo.internal.TempoConsole.quiet()) {
                    System.err.println("[Tempo] could not save the calibration to " + file + ": "
                        + why);
                }
                return null;
            }
        }

        // tells the core whether the file was written: null where it was, else the reason
        private static void saved(Pointer handle, String failure) {
            byte[] why = failure == null ? null : failure.getBytes(StandardCharsets.UTF_8);
            TempoNative.INSTANCE.tempo_calibration_saved_v1(handle,
                (byte) (failure == null ? 1 : 0), why, why == null ? 0 : why.length);
        }

        private void publish(String finishedRoutine, boolean finished, String json,
                String report) {
            routine.latest = TempoCalibrationResult.of(finishedRoutine, finished, json, report);
            Consumer<TempoCalibrationResult> consumer =
                LogWiring.active().consumer(LogWiring.CALIBRATION);
            if (consumer != null) consumer.accept(routine.latest);
        }

        // the report's config line is in Java
        private static String text(Pointer handle, int what) {
            int length = TempoNative.INSTANCE.tempo_calibration_text_v1(handle, (byte) what,
                (byte) 0, null, 0);
            if (length <= 0) return "";
            byte[] buf = new byte[length];
            TempoNative.INSTANCE.tempo_calibration_text_v1(handle, (byte) what, (byte) 0, buf,
                buf.length);
            return new String(buf, StandardCharsets.UTF_8);
        }
    }
}
