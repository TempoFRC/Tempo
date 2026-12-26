package com.tempo;

import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.Point2d;

import com.tempo.config.TempoConfig;
import com.tempo.internal.NativeLoader;

import java.io.IOException;
import java.nio.file.Path;
import java.util.Objects;
import java.util.function.Supplier;
import com.tempo.internal.HeadingSpec;

/**
 * static entry point for Tempo.
 *
 * <h2>Initialization</h2>
 * Call {@link #configure(Supplier, java.util.function.Consumer, Supplier,
 * java.util.function.Consumer, TempoConfig, Object) Tempo.configure(...)} once at startup,
 * before any route is built:
 *
 * <pre>{@code
 * Tempo.configure(
 *     this::getPose,
 *     this::resetPose,
 *     this::getRobotRelativeSpeeds,
 *     this::driveRobotRelative,
 *     CONFIG,
 *     this);
 * }</pre>
 *
 * <p>Pack selection: an explicit config pack, then {@code deploy/tempo/game.toml},
 * then the bundled default for this artifact's WPILib year.
 *
 */
public final class Tempo extends com.tempo.wpi.CommandResults.Warmup {

    private Tempo() {}

    private static volatile TempoConfig activeConfig;
    private static volatile GamePack activePack;
    static {
        com.tempo.internal.LiveConfig.bind(() -> activeConfig, Tempo::installLiveConfig);
    }
    private static final ExtensionRegistry EXTENSIONS = new ExtensionRegistry();
    private static final CommandRegistry COMMANDS = new CommandRegistry(EXTENSIONS);

    /**
     * set Tempo up for a command-based robot in one call: install {@code config}, then wire the
     * drivetrain. Call it once at startup, before any
     * {@link Composer} or {@link Replanner} use:
     *
     * <pre>{@code
     * Tempo.configure(
     *     this::getPose,
     *     this::resetPose,
     *     this::getRobotRelativeSpeeds,
     *     this::driveRobotRelative,
     *     CONFIG,
     *     this);
     * }</pre>
     *
     * <p>Installing the config loads the native library, starts the planning workers and loads
     * the deploy game pack or this artifact's bundled default; a config given a pack
     * ({@code .withGamePack(GamePacks.REBUILT_2026)}) uses that one. On
     * robot hardware the boot warm-up starts once the drivetrain is wired.
     *
     * <p>A route's first command, and the first after an {@code arriveWith} hand-off, steps from
     * the robot's measured motion within the leg's limits instead of from rest. A
     * {@code getRobotRelativeSpeeds} that answers null, or speeds with a non-finite component,
     * reports nothing.
     *
     * @param getPose                the robot's current field-frame pose
     * @param resetPose              resets the pose estimator (used by resetOdometry starts)
     * @param getRobotRelativeSpeeds the drivetrain's measured <b>robot-relative</b> speeds
     * @param driveRobotRelative     applies a <b>robot-relative</b> ChassisSpeeds command; zero
     *     speeds stop the robot
     * @param config                 the robot's config
     * @param driveSubsystem         the subsystem every Tempo command requires
     * @throws NullPointerException if an argument is null; the message names the argument
     * @throws TempoException if the game pack cannot be loaded or the config's pack was closed
     */
    public static synchronized void configure(
            Supplier<Pose2d> getPose,
            java.util.function.Consumer<Pose2d> resetPose,
            Supplier<edu.wpi.first.math.kinematics.ChassisSpeeds> getRobotRelativeSpeeds,
            java.util.function.Consumer<edu.wpi.first.math.kinematics.ChassisSpeeds> driveRobotRelative,
            TempoConfig config,
            Object driveSubsystem) {
        requireDrivetrain(getPose, resetPose, getRobotRelativeSpeeds, driveRobotRelative, config);
        installWithSubsystem(getPose, resetPose, getRobotRelativeSpeeds, driveRobotRelative,
            config, null, driveSubsystem);
    }

    /**
     * set Tempo up for a command-based robot that answers its own alliance:
     *
     * <pre>{@code
     * Tempo.configure(
     *     this::getPose,
     *     this::resetPose,
     *     this::getRobotRelativeSpeeds,
     *     this::driveRobotRelative,
     *     CONFIG,
     *     this::isRedAlliance,
     *     this);
     * }</pre>
     *
     * <p>True means the robot is on red, false means blue. A route written for blue is mirrored
     * when {@code isRedAlliance} answers true, one written for red when it answers false, and a
     * neutral route never is. It is read as a route warms and as it starts. A later
     * {@code configure} without a check reads the Driver Station again.
     *
     * @param getPose                the robot's current field-frame pose
     * @param resetPose              resets the pose estimator (used by resetOdometry starts)
     * @param getRobotRelativeSpeeds the drivetrain's measured <b>robot-relative</b> speeds
     * @param driveRobotRelative     applies a <b>robot-relative</b> ChassisSpeeds command; zero
     *     speeds stop the robot
     * @param config                 the robot's config
     * @param isRedAlliance          answers whether the robot is on the red alliance
     * @param driveSubsystem         the subsystem every Tempo command requires
     * @throws NullPointerException if an argument is null; the message names the argument
     * @throws TempoException if the game pack cannot be loaded or the config's pack was closed
     */
    public static synchronized void configure(
            Supplier<Pose2d> getPose,
            java.util.function.Consumer<Pose2d> resetPose,
            Supplier<edu.wpi.first.math.kinematics.ChassisSpeeds> getRobotRelativeSpeeds,
            java.util.function.Consumer<edu.wpi.first.math.kinematics.ChassisSpeeds> driveRobotRelative,
            TempoConfig config,
            java.util.function.BooleanSupplier isRedAlliance,
            Object driveSubsystem) {
        requireDrivetrain(getPose, resetPose, getRobotRelativeSpeeds, driveRobotRelative, config);
        Objects.requireNonNull(isRedAlliance, "isRedAlliance is required");
        installWithSubsystem(getPose, resetPose, getRobotRelativeSpeeds, driveRobotRelative,
            config, isRedAlliance, driveSubsystem);
    }

    private static void installWithSubsystem(
            Supplier<Pose2d> getPose,
            java.util.function.Consumer<Pose2d> resetPose,
            Supplier<edu.wpi.first.math.kinematics.ChassisSpeeds> getRobotRelativeSpeeds,
            java.util.function.Consumer<edu.wpi.first.math.kinematics.ChassisSpeeds> driveRobotRelative,
            TempoConfig config,
            java.util.function.BooleanSupplier isRedAlliance,
            Object driveSubsystem) {
        Objects.requireNonNull(driveSubsystem, "driveSubsystem is required");
        // an object the command framework cannot require is refused here, before the config
        // is installed
        com.tempo.internal.WpilibVersionGuard.require();
        com.tempo.internal.commands.Frameworks.validateRequirements(
            java.util.List.of(driveSubsystem));
        install(config, isRedAlliance);
        com.tempo.wpi.Setlist.configure(driveSubsystem, getPose, resetPose, driveRobotRelative,
            getRobotRelativeSpeeds);
        startBootWarmup();
    }

    /**
     * set Tempo up for a robot that does not use the command scheduler: the same call with no
     * subsystem.
     *
     * <pre>{@code
     * Tempo.configure(this::getPose, this::resetPose, this::getRobotRelativeSpeeds,
     *     this::driveRobotRelative, CONFIG);
     * }</pre>
     *
     * <p>Autos then run with {@link Auto#start()} and {@link #update()}. Scheduling them still
     * works, with nothing standing for the drivetrain in the scheduler: a scheduled auto does
     * not interrupt the drivetrain's default command. A command-based robot passes its drive
     * subsystem as the last argument instead, and there {@link Auto#start()} schedules the auto.
     *
     * @param getPose                the robot's current field-frame pose
     * @param resetPose              resets the pose estimator (used by resetOdometry starts)
     * @param getRobotRelativeSpeeds the drivetrain's measured <b>robot-relative</b> speeds
     * @param driveRobotRelative     applies a <b>robot-relative</b> ChassisSpeeds command; zero
     *     speeds stop the robot
     * @param config                 the robot's config
     * @throws NullPointerException if an argument is null; the message names the argument
     * @throws TempoException if the game pack cannot be loaded or the config's pack was closed
     */
    public static synchronized void configure(
            Supplier<Pose2d> getPose,
            java.util.function.Consumer<Pose2d> resetPose,
            Supplier<edu.wpi.first.math.kinematics.ChassisSpeeds> getRobotRelativeSpeeds,
            java.util.function.Consumer<edu.wpi.first.math.kinematics.ChassisSpeeds> driveRobotRelative,
            TempoConfig config) {
        requireDrivetrain(getPose, resetPose, getRobotRelativeSpeeds, driveRobotRelative, config);
        installWithoutSubsystem(getPose, resetPose, getRobotRelativeSpeeds, driveRobotRelative,
            config, null);
    }

    /**
     * set Tempo up for a robot with no command scheduler that answers its own alliance:
     *
     * <pre>{@code
     * Tempo.configure(this::getPose, this::resetPose, this::getRobotRelativeSpeeds,
     *     this::driveRobotRelative, CONFIG, this::isRedAlliance);
     * }</pre>
     *
     * <p>True means the robot is on red, false means blue, read as a route warms and as it
     * starts. A command subsystem that also implements {@code BooleanSupplier} is taken as the
     * drive subsystem here, as in
     * {@link #configure(Supplier, java.util.function.Consumer, Supplier,
     * java.util.function.Consumer, TempoConfig, Object)}, and the alliance comes from the Driver
     * Station; the seven-argument form takes it as both.
     *
     * @param getPose                the robot's current field-frame pose
     * @param resetPose              resets the pose estimator (used by resetOdometry starts)
     * @param getRobotRelativeSpeeds the drivetrain's measured <b>robot-relative</b> speeds
     * @param driveRobotRelative     applies a <b>robot-relative</b> ChassisSpeeds command; zero
     *     speeds stop the robot
     * @param config                 the robot's config
     * @param isRedAlliance          answers whether the robot is on the red alliance
     * @throws NullPointerException if an argument is null; the message names the argument
     * @throws TempoException if the game pack cannot be loaded or the config's pack was closed
     */
    public static synchronized void configure(
            Supplier<Pose2d> getPose,
            java.util.function.Consumer<Pose2d> resetPose,
            Supplier<edu.wpi.first.math.kinematics.ChassisSpeeds> getRobotRelativeSpeeds,
            java.util.function.Consumer<edu.wpi.first.math.kinematics.ChassisSpeeds> driveRobotRelative,
            TempoConfig config,
            java.util.function.BooleanSupplier isRedAlliance) {
        // Java picks this overload for a subsystem class that also implements BooleanSupplier
        if (com.tempo.internal.commands.Frameworks.isRequirement(isRedAlliance)) {
            configure(getPose, resetPose, getRobotRelativeSpeeds, driveRobotRelative, config,
                (Object) isRedAlliance);
            return;
        }
        requireDrivetrain(getPose, resetPose, getRobotRelativeSpeeds, driveRobotRelative, config);
        Objects.requireNonNull(isRedAlliance, "isRedAlliance is required");
        installWithoutSubsystem(getPose, resetPose, getRobotRelativeSpeeds, driveRobotRelative,
            config, isRedAlliance);
    }

    private static void installWithoutSubsystem(
            Supplier<Pose2d> getPose,
            java.util.function.Consumer<Pose2d> resetPose,
            Supplier<edu.wpi.first.math.kinematics.ChassisSpeeds> getRobotRelativeSpeeds,
            java.util.function.Consumer<edu.wpi.first.math.kinematics.ChassisSpeeds> driveRobotRelative,
            TempoConfig config,
            java.util.function.BooleanSupplier isRedAlliance) {
        install(config, isRedAlliance);
        com.tempo.wpi.Setlist.configure(getPose, resetPose, driveRobotRelative,
            getRobotRelativeSpeeds);
        startBootWarmup();
    }

    // every argument is checked before the config is installed, so a refused call changes nothing.
    private static void requireDrivetrain(Object getPose, Object resetPose,
            Object getRobotRelativeSpeeds, Object driveRobotRelative, TempoConfig config) {
        Objects.requireNonNull(getPose, "getPose is required");
        Objects.requireNonNull(resetPose, "resetPose is required");
        Objects.requireNonNull(getRobotRelativeSpeeds, "getRobotRelativeSpeeds is required");
        Objects.requireNonNull(driveRobotRelative, "driveRobotRelative is required");
        Objects.requireNonNull(config, "config is required");
    }

    /**
     * install {@code config} without wiring a drivetrain, for tests and tools that plan without
     * driving. Robot code calls {@link #configure(Supplier, java.util.function.Consumer, Supplier,
     * java.util.function.Consumer, TempoConfig, Object) Tempo.configure(getPose, resetPose,
     * getRobotRelativeSpeeds, driveRobotRelative, config, driveSubsystem)}, which installs the
     * config and wires the drivetrain.
     *
     * <p>Loads the deploy game pack or this artifact's bundled default; a config given a pack
     * ({@code .withGamePack(GamePacks.REBUILT_2026)}) uses that one.
     *
     * @param config the config to install
     * @throws TempoException if the game pack cannot be loaded or the config's pack was closed
     */
    public static synchronized void configure(TempoConfig config) {
        Objects.requireNonNull(config, "config is required");
        install(config, null);
    }

    /**
     * {@link #configure(TempoConfig)} with the robot's own alliance check in place of the Driver
     * Station; true means red and false means blue.
     *
     * @param config the config to install
     * @param isRedAlliance answers whether the robot is on the red alliance
     * @throws NullPointerException if an argument is null; the message names the argument
     * @throws TempoException if the game pack cannot be loaded or the config's pack was closed
     */
    public static synchronized void configure(TempoConfig config,
            java.util.function.BooleanSupplier isRedAlliance) {
        Objects.requireNonNull(config, "config is required");
        Objects.requireNonNull(isRedAlliance, "isRedAlliance is required");
        install(config, isRedAlliance);
    }

    // the check goes in with the config, ahead of the route builds that read it; null reads the
    // Driver Station.
    private static void install(TempoConfig config,
            java.util.function.BooleanSupplier isRedAlliance) {
        config = com.tempo.internal.ConfigAccess.reread(config);
        NativeLoader.ensureLoaded();
        // the core's planning workers take the scheduling of the thread that starts them and
        // cannot raise it later. Configure runs on the robot program's main thread during robot
        // init, before a warm-up thread or a route asks for a plan, so they start here.
        com.tempo.internal.TempoNative.INSTANCE.tempo_pool_start_v1();

        // Explicit config selection takes priority over startup discovery. A closed pack is
        // refused here, ahead of every change to the installed state.
        GamePack selected = selectPack(config, PackSelection::deployDirectory);
        if (selected.closeRequested()) {
            throw new TempoException(
                "[Tempo] this game pack was closed when another pack replaced it; load it again");
        }

        // the routes built under this config start on its follower latency and read the
        // drivetrain's lag again
        com.tempo.internal.TempoNative.INSTANCE.tempo_measured_lag_forget_v1();
        // the route-build helpers take this thread's scheduling too, so they start here, after
        // the workers: an urgent helper started from a thread at nice 19 would stay there.
        com.tempo.internal.Background.start();

        GamePack newPack = keepActivePack(config, selected);

        GamePack oldPack = activePack;
        NativeAutoRuntime.forgetSaidRoutes();
        com.tempo.internal.LiveConfig.configured();
        activeConfig = config;
        com.tempo.internal.LiveAlliance.install(isRedAlliance);
        activePack = newPack;
        if (oldPack != null && oldPack != newPack && oldPack != installedPack) {
            // a route build still reading it closes it as it ends.
            com.tempo.internal.BuildInputs.retire(oldPack);
        }
        prebakeField(config, newPack);
        // registered autos build their runtimes ahead of their runs, on the background helper.
        com.tempo.internal.AutoRegistry.prebuildAll();
        com.tempo.internal.LoopPriority.arm();
        prepareDisabledLoops(config);
        startBootWarmup();
    }

    /**
     * on robot hardware, load in robot init the classes and link the call sites the first
     * disabled loops reach: pre-planning the pick, the warm-up of its routes and a run of
     * {@code Tempo.update()} with nothing started. On a roboRIO those loops otherwise loaded
     * them, about 30 classes each on the first two, and the boot warm-up loading the same ones
     * on its thread below the loop held them for tens of milliseconds more (2026-11-03).
     */
    private static void prepareDisabledLoops(TempoConfig config) {
        if (!config.warmWhileDisabled() || !onRobotHardware()) return;
        try {
            com.tempo.internal.WarmupAccess.prepareRouteCommands();
            com.tempo.internal.DirectRuns.update();
            com.tempo.internal.LiveConfig.prepare();
        } catch (RuntimeException | LinkageError notNow) {
            // the loops load what they use
        }
    }

    // the warm-up configure starts on robot hardware, once per process, counted down as it ends.
    private static volatile java.util.concurrent.CountDownLatch bootWarmup;

    /**
     * on robot hardware, once Tempo is configured and the drivetrain bound, start the warm-up
     * {@link #warmup()} runs, once per process, so the first auto's enable and end ticks find
     * the classes loaded, the call sites linked and the native entry points bound. It stops
     * before its next step once the robot is enabled. A config with
     * {@code warmWhileDisabled(false)} starts none.
     */
    private static synchronized void startBootWarmup() {
        TempoConfig config = activeConfig;
        if (bootWarmup != null || config == null || activePack == null
                || !config.warmWhileDisabled() || !onRobotHardware()) {
            return;
        }
        Object drive;
        try {
            drive = com.tempo.internal.SetlistAccess.boundDriveOwnerIdentity();
        } catch (RuntimeException | LinkageError unbound) {
            drive = null;
        }
        // the warm-up waits for the drivetrain too, whose binding says whether the scheduler
        // runs the autos
        if (drive == null) {
            return;
        }
        java.util.concurrent.CountDownLatch done = new java.util.concurrent.CountDownLatch(1);
        bootWarmup = done;
        try {
            var framework = com.tempo.internal.commands.Frameworks.get();
            if (!(drive instanceof com.tempo.internal.commands.LocalRequirement)
                    && framework.available()) {
                // a robot whose autos the scheduler runs has the scheduler run the warm-up too,
                // so its first schedule, loop and end of a Tempo command come before the auto's.
                framework.schedule(bootWarmupBody(done));
            } else {
                startWarmup(done::countDown, com.tempo.internal.DirectRuns::robotDisabled);
            }
        } catch (Throwable notStarted) {
            done.countDown();
            if (!com.tempo.internal.TempoConsole.quiet()) {
                System.err.println("[Tempo] warmup skipped: " + notStarted);
            }
        }
    }

    /** the lifecycle the scheduler runs for the boot warm-up; {@code done} counts down as it ends. */
    private static com.tempo.internal.commands.Lifecycle bootWarmupBody(
            java.util.concurrent.CountDownLatch done) {
        return new com.tempo.internal.commands.Lifecycle() {
            @Override
            public void initialize() {
                startWarmup(done::countDown, com.tempo.internal.DirectRuns::robotDisabled);
            }

            @Override
            public boolean isFinished() {
                return done.getCount() == 0;
            }

            @Override
            public boolean runsWhenDisabled() {
                return true;
            }
        }.withName("TempoWarmup");
    }

    private static boolean onRobotHardware() {
        try {
            return edu.wpi.first.wpilibj.RobotBase.isReal();
        } catch (RuntimeException | LinkageError noHal) {
            return false;
        }
    }

    /**
     * Index the pack's static plan geometry for both alliances at boot so the
     * first auto's construction and live plan reuse it. This computes no route,
     * pose, or trajectory. Failure does not prevent boot; route construction
     * builds any missing geometry.
     * A bake the core refuses, or one that throws, prints
     * {@code [Tempo] field prebake skipped: <reason>} and bakes nothing more.
     */
    private static void prebakeField(TempoConfig config, GamePack pack) {
        try {
            java.util.List<Point2d> outline =
                config.footprint() != null ? Point2d.ofAll(config.footprint().vertices()) : java.util.List.of();
            double[] xy = new double[2 * outline.size()];
            for (int i = 0; i < outline.size(); i++) {
                xy[2 * i] = outline.get(i).xM();
                xy[2 * i + 1] = outline.get(i).yM();
            }
            byte plainCircle = (byte) (RouteSerializer.isPlainCircularFootprint(
                    outline, config.robotRadiusM()) ? 1 : 0);
            long avoidMask = pack.defaultAvoidMask();
            for (byte alliance : new byte[] {0, 1}) { // BLUE, RED
                if (fieldPrebake.bake(pack.nativeHandle(), alliance, config.robotRadiusM(),
                        xy, outline.size(), plainCircle, avoidMask) < 0) {
                    String reason = com.tempo.internal.TempoNative.INSTANCE.tempo_last_error();
                    if (!com.tempo.internal.TempoConsole.quiet()) System.err.println("[Tempo] field prebake skipped: "
                        + (reason == null || reason.isEmpty() ? "the core gave no reason" : reason));
                    return;
                }
            }
        } catch (Throwable t) {
            // the message alone, as the C++ and Python lines print it.
            if (!com.tempo.internal.TempoConsole.quiet()) System.err.println("[Tempo] field prebake skipped: "
                + (t.getMessage() != null ? t.getMessage() : t.getClass().getSimpleName()));
        }
    }

    /**
     * the core's field bake for one alliance, {@code tempo_auto_prebake_field}: the pack's
     * static plan graph for the clearance radius, the footprint outline as x/y pairs with its
     * plain-circle flag, and the avoid mask. Returns -1 with the error slot set on failure.
     */
    interface FieldPrebake {
        int bake(com.sun.jna.Pointer pack, byte alliance, double robotRadiusM,
            double[] footprintXy, int footprintLen, byte footprintPlainCircle, long avoidMask);
    }

    private static final FieldPrebake CORE_PREBAKE = (pack, alliance, radius, xy, count, plain,
            mask) -> com.tempo.internal.TempoNative.INSTANCE.tempo_auto_prebake_field(
                pack, alliance, radius, xy, count, plain, mask);
    private static volatile FieldPrebake fieldPrebake = CORE_PREBAKE;

    /** replace the core call the prebake makes; null restores it. Tests only. */
    static void fieldPrebakeForTesting(FieldPrebake prebake) {
        fieldPrebake = prebake == null ? CORE_PREBAKE : prebake;
    }

    /**
     * the game pack bundled in the Tempo JAR for the current season, freshly parsed.
     *
     * @return a new copy of this artifact's default pack, ignoring deploy files
     */
    public static GamePack bundledGamePack() {
        NativeLoader.ensureLoaded();
        return BundledPackLoader.defaultPack();
    }

    private static volatile GamePack installedPack;

    /**
     * replace the active config with {@code next}, rebuilt from the live suppliers of
     * {@code expected}, unless {@link #configure} replaced it meanwhile. The game pack stays.
     */
    private static synchronized boolean installLiveConfig(TempoConfig expected, TempoConfig next) {
        if (activeConfig != expected) {
            return false;
        }
        activeConfig = next;
        return true;
    }

    /**
     * the alliance a route plans for now: what the {@code isRedAlliance} check given to
     * {@link #configure} answers, or the Driver Station without one. A route reads it as it
     * resolves its frame, at warm-up and at the start of its run.
     */
    static Alliance liveAlliance() {
        return com.tempo.internal.LiveAlliance.read();
    }

    /**
     * active config; throws if {@link #configure} hasn't been called. On a helper thread
     * building a route, the config the robot loop had as it started the build.
     *
     * @return the installed config
     * @throws IllegalStateException if {@link #configure} has not been called
     */
    public static TempoConfig config() {
        com.tempo.internal.BuildInputs build = com.tempo.internal.BuildInputs.active();
        TempoConfig c = build != null ? build.config() : activeConfig;
        if (c == null) {
            throw new IllegalStateException(
                "[Tempo] no config is applied yet; call Tempo.configure(...) first");
        }
        return c;
    }

    /**
     * the one-time boot warmup, one call:
     *
     * <pre>{@code
     * // Robot.robotInit(), after Tempo.configure(...):
     * Tempo.warmup();
     * }</pre>
     *
     * <p>On robot hardware Tempo starts the same warmup itself once {@code Tempo.configure(...)}
     * has wired the drivetrain, and stops it when the robot is enabled; a call made
     * while it runs waits for it. Call this in simulation, or to warm again later.
     *
     * <p>The JVM interprets code before compiling frequently executed paths.
     * Without warmup, JIT compilation, class loading and JNA binding add work
     * to the first auto's opening ticks. Warmup builds temporary routes on
     * the active pack and ticks them to completion on a background thread.
     * Route building, native runtime construction, planning against the baked
     * field, follower ticks and telemetry reads run repeatedly so they compile
     * before the match. Temporary route commands then initialize, execute and
     * end with hooks of every kind. This loads and links the classes and call
     * sites used on the robot loop and creates the {@code Tempo/} NetworkTables
     * topics without publishing values. Warmup runs while disabled, requires
     * no subsystems and does not touch hardware. If it fails, the first auto
     * performs the remaining initialization work.
     *
     * <p>Teams composing the warmup into their own groups take
     * {@link #warmupCommand()} and schedule it themselves.
     */
    public static void warmup() {
        var framework = com.tempo.internal.commands.Frameworks.get();
        var body = warmupBody();
        if (framework.available()) framework.schedule(body);
        else body.initialize();
    }

    /**
     * The scheduler-neutral warmup lifecycle. {@link #warmupCommand()} exports it through
     * the installed command adapter; {@link #warmup()} schedules it and documents its work.
     *
     * @return a new warmup lifecycle named {@code TempoWarmup} that runs while disabled
     */
    public static com.tempo.internal.commands.Lifecycle warmupBody() {
        return new com.tempo.internal.commands.Lifecycle() {
            private final java.util.concurrent.atomic.AtomicBoolean done =
                new java.util.concurrent.atomic.AtomicBoolean();

            @Override
            public void initialize() {
                done.set(false);
                // the boot warm-up configure started does this work; one still running is
                // waited for rather than run twice beside it.
                java.util.concurrent.CountDownLatch boot = bootWarmup;
                if (boot != null && boot.getCount() > 0) {
                    Thread waiter = new Thread(() -> {
                        try {
                            boot.await();
                        } catch (InterruptedException interrupted) {
                            Thread.currentThread().interrupt();
                        } finally {
                            done.set(true);
                        }
                    }, "TempoWarmup");
                    waiter.setDaemon(true);
                    waiter.start();
                    return;
                }
                startWarmup(() -> done.set(true));
            }

            @Override
            public boolean isFinished() {
                return done.get();
            }

            @Override
            public boolean runsWhenDisabled() {
                return true;
            }
        }.withName("TempoWarmup");
    }

    /**
     * run the warm-up on a thread of its own below the loop, then {@code onDone}. The config and
     * pack Tempo has as the warm-up starts are held open for all of it: a configure that
     * replaces the pack meanwhile closes the old one after the warm-up ends.
     */
    static Thread startWarmup(Runnable onDone) {
        return startWarmup(onDone, null);
    }

    /**
     * {@link #startWarmup(Runnable)} that stops before its next step once {@code keepGoing}
     * answers false; null runs every step.
     */
    static Thread startWarmup(Runnable onDone, java.util.function.BooleanSupplier keepGoing) {
        com.tempo.internal.BuildInputs inputs = com.tempo.internal.BuildInputs.capture();
        Thread worker = new Thread(() -> {
            // nothing waits for the warm-up: it runs below the loop that started it.
            com.tempo.internal.Background.markHelper();
            com.tempo.internal.Background.belowTheLoop();
            try {
                inputs.run(() -> {
                    com.tempo.internal.WarmupAccess.whileTrue(keepGoing, Tempo::runWarmup);
                    return null;
                });
            } finally {
                onDone.run();
            }
        }, "TempoWarmup");
        worker.setDaemon(true);
        try {
            worker.start();
        } catch (Throwable notStarted) {
            inputs.release();
            throw notStarted;
        }
        return worker;
    }

    private static void runWarmup() {
        try {
            // what loads no route comes first. A boot warm-up then lets the robot's first
            // pre-planning loop freeze and compile its pick: a throwaway route frozen beside it
            // holds the freeze lock that loop waits on.
            com.tempo.internal.WarmupAccess.prepareRouteCommands();
            com.tempo.internal.WarmupAccess.awaitFirstLoop(
                com.tempo.internal.AutoRegistry::loopTicked);
            // Warm-up routes use coordinates derived from the active pack:
            // a point that is open in one season may be inside an obstacle in
            // another. Probe fractions of the field dimensions, for any season
            // or field size, until the planner returns a route between them.
            double lengthM = pack().fieldLengthM();
            double widthM = pack().fieldWidthM();
            // a field center origin puts the blue corner's fractions half the field lower.
            boolean center = pack().isRotationallySymmetric();
            double originX = center ? lengthM / 2.0 : 0.0;
            double originY = center ? widthM / 2.0 : 0.0;
            double[][] candidates = {
                {0.20, 0.20}, {0.50, 0.50}, {0.20, 0.80}, {0.80, 0.20},
                {0.80, 0.80}, {0.50, 0.15}, {0.15, 0.50}, {0.50, 0.85},
            };
            for (double[] c : candidates) {
                double x = c[0] * lengthM - originX;
                double y = c[1] * widthM - originY;
                // a short two-leg hop toward the field center keeps every
                // candidate inside the walls regardless of field size.
                double dx = c[0] < 0.5 ? 1.0 : -1.0;
                double dy = c[1] < 0.5 ? 0.6 : -0.6;
                if (com.tempo.internal.WarmupAccess.stopping()) {
                    return;
                }
                if (warmupRound(x, y, dx, dy)) {
                    // throwaway route commands there run the host side of a route the way a
                    // robot's do, with nothing driven and nothing published.
                    com.tempo.internal.WarmupAccess.warmRouteCommands(
                        new double[] {x, y, dx, dy});
                    // and four more rounds at the spot that plans compile the whole path end
                    // to end.
                    for (int round = 0; round < 4
                            && !com.tempo.internal.WarmupAccess.stopping(); round++) {
                        warmupRound(x, y, dx, dy);
                    }
                    return;
                }
            }
            if (!com.tempo.internal.TempoConsole.quiet()) System.err.println("[Tempo] warmup skipped: no plannable probe spot on this pack");
        } catch (Throwable t) {
            // unconfigured Tempo, missing pack, anything: the warmup is an
            // optimization and does not fail the caller.
            if (!com.tempo.internal.TempoConsole.quiet()) System.err.println("[Tempo] warmup skipped: " + t);
        }
    }

    /**
     * one warm pass: build a fresh throwaway route at the probe spot (so
     * construction warms too: serialize, parse, bake lookup) and tick it
     * to completion. Returns false when no path exists there (the runtime
     * skips the unplannable segments and reports DONE without ever driving).
     */
    private static boolean warmupRound(double x, double y, double dx, double dy) {
        TempoAuto auto = Composer.startAt(new CorePose(x, y, 0.0))
            .to(x + dx, y)
            .to(x + dx * 0.4, y + dy)
            .build();
        // nothing drives this route: the core prints no line on how its legs drove
        auto.warmupRoute();
        try {
            CorePose start = auto.coordination().runtimeStartPose();
            boolean drove = false;
            double t = 0.0;
            for (int i = 0; i < 300 && !auto.isComplete(t); i++) {
                // Ticking from a stationary pose also exercises the drift
                // trigger and the async replan path, all the more warmth.
                auto.tick(start, t);
                drove |= auto.phase() == TempoAuto.Phase.DRIVING;
                auto.coreExpectedPose(t);
                auto.replans();
                auto.replanFailed();
                auto.coordination().currentSegment();
                auto.coordination().plannedPoses(50);
                t += 0.02;
            }
            return drove;
        } finally {
            auto.cancel();
            auto.close();
        }
    }

    /**
     * active game pack; throws if {@link #configure} hasn't been called. On a helper thread
     * building a route, the pack the robot loop had as it started the build.
     *
     * @return the active pack, borrowed; never close it
     * @throws IllegalStateException if {@link #configure} has not been called
     */
    public static GamePack pack() {
        com.tempo.internal.BuildInputs build = com.tempo.internal.BuildInputs.active();
        GamePack p = build != null ? build.pack() : activePack;
        if (p == null) {
            throw new IllegalStateException(
                "[Tempo] no config is applied yet; call Tempo.configure(...) first");
        }
        return p;
    }

    /**
     * whether {@link #configure} has completed successfully; on a helper thread building a
     * route, whether it had as the robot loop started the build.
     *
     * @return true once a config and a pack are installed
     */
    public static boolean isReady() {
        com.tempo.internal.BuildInputs build = com.tempo.internal.BuildInputs.active();
        if (build != null) {
            return build.config() != null && build.pack() != null;
        }
        return activeConfig != null && activePack != null;
    }

    /**
     * optional WPILib-pose alias for {@link Composer#startAt(Pose2d)}.
     *
     * @param startPose where the route starts, in the route's alliance frame
     * @return a new Composer starting at {@code startPose}
     */
    public static Composer composer(Pose2d startPose) {
        return Composer.startAt(startPose);
    }

    /**
     * drive from wherever the robot is to {@code target}, arriving facing its heading:
     * point-to-point. This starts a {@link Composer} with no start pose; chain more legs and
     * options as on any route. Each run reads the robot's pose as it starts and plans from there,
     * so the same route works from a teleop button and as a step of a Setlist, which never drives
     * to its start first.
     *
     * <pre>{@code
     * driver.a().whileTrue(Tempo.to(BRANCH_G).command());
     * }</pre>
     *
     * <p>fixed targets are authored in the route's alliance frame and mirror like any waypoint;
     * a target a supplier answers as the run starts ({@link #to(PoseSupplier)}) is in the field
     * frame and never mirrors. The route has no pose to reset odometry to, so
     * {@code resetOdometry(true)} fails as it freezes. The first leg starts at the robot's
     * heading. A {@code speed(...)} or {@code limits(...)} before the route's next
     * {@code to(...)} applies to this first leg too: {@code Tempo.to(HUB).limits(2, 6, 8)}
     * drives to the hub within those limits.
     *
     * @param target the pose to drive to, in the route's alliance frame
     * @return a new Composer with no start pose and one leg to {@code target}
     */
    public static Composer to(Pose2d target) {
        return Composer.startless().to(target);
    }

    /**
     * drive from wherever the robot is to {@code target}, with no heading required there.
     *
     * @param target the point to drive to, in meters, in the route's alliance frame
     * @return a new Composer with no start pose and one leg to {@code target}
     */
    public static Composer to(edu.wpi.first.math.geometry.Translation2d target) {
        return Composer.startless().to(target);
    }

    /**
     * drive from wherever the robot is to ({@code x}, {@code y}), with no heading required there.
     *
     * @param x the target's x, in meters, in the route's alliance frame
     * @param y the target's y, in meters, in the route's alliance frame
     * @return a new Composer with no start pose and one leg to the point
     */
    public static Composer to(double x, double y) {
        return Composer.startless().to(x, y);
    }

    /**
     * drive from wherever the robot is to ({@code x}, {@code y}), arriving facing {@code heading}.
     *
     * @param x the target's x, in meters, in the route's alliance frame
     * @param y the target's y, in meters, in the route's alliance frame
     * @param heading the heading to arrive facing
     * @return a new Composer with no start pose and one leg to the pose
     */
    public static Composer to(double x, double y, edu.wpi.first.math.geometry.Rotation2d heading) {
        return Composer.startless().to(x, y, heading);
    }

    /**
     * {@link #to(Pose2d)} with the curve shaped by {@code bias}.
     *
     * @param target the pose to drive to, in the route's alliance frame
     * @param bias the curve's direction and reach at the target
     * @return a new Composer with no start pose and one leg to {@code target}
     */
    public static Composer to(Pose2d target, Bias bias) {
        return Composer.startless().to(target, bias);
    }

    /**
     * {@link #to(edu.wpi.first.math.geometry.Translation2d)} with the curve shaped by {@code bias}.
     *
     * @param target the point to drive to, in meters, in the route's alliance frame
     * @param bias the curve's direction and reach at the target
     * @return a new Composer with no start pose and one leg to {@code target}
     */
    public static Composer to(edu.wpi.first.math.geometry.Translation2d target, Bias bias) {
        return Composer.startless().to(target, bias);
    }

    /**
     * {@link #to(double, double)} with the curve shaped by {@code bias}.
     *
     * @param x the target's x, in meters, in the route's alliance frame
     * @param y the target's y, in meters, in the route's alliance frame
     * @param bias the curve's direction and reach at the target
     * @return a new Composer with no start pose and one leg to the point
     */
    public static Composer to(double x, double y, Bias bias) {
        return Composer.startless().to(x, y, bias);
    }

    /**
     * {@link #to(double, double, edu.wpi.first.math.geometry.Rotation2d)} with the curve shaped by
     * {@code bias}.
     *
     * @param x the target's x, in meters, in the route's alliance frame
     * @param y the target's y, in meters, in the route's alliance frame
     * @param heading the heading to arrive facing
     * @param bias the curve's direction and reach at the target
     * @return a new Composer with no start pose and one leg to the pose
     */
    public static Composer to(double x, double y, edu.wpi.first.math.geometry.Rotation2d heading,
            Bias bias) {
        return Composer.startless().to(x, y, heading, bias);
    }

    /**
     * drive from wherever the robot is to the pose {@code target} answers as the command starts.
     * See {@link Composer#to(PoseSupplier)}.
     *
     * @param target answers the pose to drive to, in the field frame; read once as the run starts
     * @return a new Composer with no start pose and one leg to the supplied pose
     */
    public static Composer to(PoseSupplier target) {
        return Composer.startless().to(target);
    }

    /**
     * drive from wherever the robot is to the point {@code target} answers as the command starts.
     * See {@link Composer#to(Supplier)}.
     *
     * @param target answers the point to drive to, in meters, in the field frame; read once as the
     *     run starts
     * @return a new Composer with no start pose and one leg to the supplied point
     */
    public static Composer to(java.util.function.Supplier<edu.wpi.first.math.geometry.Translation2d> target) {
        return Composer.startless().to(target);
    }

    /**
     * the named-extension registry. Define reusable extensions here (typically once at robot init).
     *
     * @return the process-wide extension registry
     */
    public static ExtensionRegistry extensions() { return EXTENSIONS; }

    /**
     * the command-effect registry. Bind commands to footprint effects here, typically once at robot
     * init.
     *
     * @return the process-wide command registry
     */
    public static CommandRegistry commands() { return COMMANDS; }

    /**
     * run one loop of the auto {@link Auto#start()} started: tick its route, run the hooks
     * due, and end it once it finishes. One auto runs at a time; a second {@code start()} ends
     * the first. Call it from {@code robotPeriodic()} on a robot that
     * does not run the command scheduler. While the robot is disabled it pre-plans the auto
     * picked on a {@link TempoAutos} chooser. With nothing started or picked it does nothing.
     */
    public static void update() {
        com.tempo.internal.LoopPriority.checkOnce();
        com.tempo.internal.AutoRegistry.tick(true);
        com.tempo.internal.DirectRuns.update();
    }

    /**
     * end the auto {@link Auto#start()} started, as interrupted: its route stops the chassis
     * and its hooks end. Call it from {@code disabledInit()}.
     */
    public static void stop() {
        com.tempo.internal.DirectRuns.stop();
    }

    /**
     * a neutral command payload for any hook, step or group. The body starts only when its
     * command starts. Freezing under Commands v2 reports that the body needs Commands v3.
     *
     * @param <C> the coroutine parameter type the body is written against
     * @param body the Commands v3 body to run
     * @param requirements the subsystems the command requires
     * @return a payload any hook, step or group accepts as a command
     */
    public static <C> Object coroutine(CoroutineBody<C> body, Object... requirements) {
        return com.tempo.internal.NativeHooks.coroutine("Tempo", body, requirements);
    }

    // test utilities: never call these in robot code

    /**
     * initialize Tempo for unit tests by pointing directly at a pack file on
     * disk. Bypasses the deploy-directory resolution used by
     * {@link #configure(TempoConfig)} and the bundled fallback, and wires no drivetrain. Tests
     * only: robot code calls {@link #configure(Supplier, java.util.function.Consumer, Supplier,
     * java.util.function.Consumer, TempoConfig, Object) Tempo.configure(...)} with its
     * drivetrain.
     *
     * @param config the config to install
     * @param packPath the game pack TOML file to load
     * @throws TempoException if the pack file cannot be read
     */
    public static synchronized void configureForTesting(TempoConfig config, Path packPath) {
        Objects.requireNonNull(config, "config is required");
        Objects.requireNonNull(packPath, "packPath is required");
        config = com.tempo.internal.ConfigAccess.reread(config);
        NativeLoader.ensureLoaded();
        GamePack newPack;
        try {
            newPack = GamePack.load(packPath);
        } catch (IOException e) {
            throw new TempoException("failed to read test game pack from " + packPath, e);
        }
        GamePack oldPack = activePack;
        if (oldPack != null && oldPack != installedPack && oldPack.sameContent(newPack)) {
            // the same file again: the active pack stays, as configure keeps it
            newPack.close();
            newPack = oldPack;
        }
        com.tempo.internal.LiveConfig.configured();
        activeConfig = config;
        com.tempo.internal.LiveAlliance.install(null);
        activePack = newPack;
        if (oldPack != null && oldPack != newPack && oldPack != installedPack) {
            com.tempo.internal.BuildInputs.retire(oldPack);
        }
        com.tempo.internal.AutoRegistry.prebuildAll();
    }

    /**
     * plan on {@code pack} under a config that holds no pack, ahead of the deploy directory and
     * the bundled default. Tests and simulated robots only, for a config built inside robot
     * code; a pack in the config wins over this one.
     *
     * <p>Tempo takes ownership: the pack it replaces is closed here, or by the last route
     * build still reading it as that build ends, and this one is closed the same way by the
     * next call or {@link #resetForTesting}.
     *
     * @param pack the game pack to plan on; Tempo owns it from here
     */
    public static synchronized void useGamePackForTesting(GamePack pack) {
        Objects.requireNonNull(pack, "pack");
        GamePack old = activePack;
        GamePack oldInstalled = installedPack;
        activePack = pack;
        installedPack = pack;
        if (oldInstalled != null && oldInstalled != old && oldInstalled != pack) {
            com.tempo.internal.BuildInputs.retire(oldInstalled);
        }
        if (old != null && old != pack) {
            com.tempo.internal.BuildInputs.retire(old);
        }
    }

    /**
     * reset all state. Tests only: clears config, pack, and custom pack
     * selection so each test starts clean.
     */
    public static synchronized void resetForTesting() {
        com.tempo.internal.AutoRegistry.resetForTesting();
        if (installedPack != null && installedPack != activePack) {
            com.tempo.internal.BuildInputs.retire(installedPack);
        }
        if (activePack != null) {
            com.tempo.internal.BuildInputs.retire(activePack);
            activePack = null;
        }
        installedPack = null;
        NativeAutoRuntime.forgetSaidRoutes();
        activeConfig = null;
        com.tempo.internal.LiveAlliance.install(null);
        com.tempo.internal.LiveAlliance.sourceForTesting(null);
        com.tempo.internal.LiveConfig.resetForTesting();
        com.tempo.internal.LogWiring.install(com.tempo.internal.LogWiring.NONE);
        com.tempo.internal.LoopPriority.resetForTesting();
        com.tempo.internal.Background.loopWaitsForTesting(null);
        EXTENSIONS.clear();
        COMMANDS.clear();
    }

    // internal

    /**
     * the active pack where {@code selected} was loaded from the same TOML, so the runtimes and
     * plans built on it stay adoptable when a config is applied again; else {@code selected}.
     * A copy Tempo loaded for this call, from the deploy directory or a bundled pack the config
     * names, is closed; a pack object robot code holds is left to it.
     */
    private static GamePack keepActivePack(TempoConfig config, GamePack selected) {
        GamePack active = activePack;
        if (active == null || selected == active || selected == installedPack
                || !active.sameContent(selected)) {
            return selected;
        }
        GamePack named = config.gamePack();
        if (named == null) {
            selected.close();
        } else if (named != selected) {
            // the config loads its pack on each read
            selected.close();
            named.close();
        }
        return active;
    }

    static GamePack selectPack(TempoConfig config, Supplier<Path> deployDirectory) {
        GamePack selected = config.gamePack();
        return selected != null ? selected : installedPack != null ? installedPack
            : PackSelection.load(deployDirectory.get());
    }
}
