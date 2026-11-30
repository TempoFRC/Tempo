// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.util;

import com.tempo.Alliance;
import com.tempo.Tempo;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.FieldConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * In-depth, everything-vs-expected diagnostic for Tempo autos. Every enabled tick it compares the
 * robot's <b>actual</b> state to what Tempo <b>expected/commanded</b>, plus the field geometry, and
 * logs it all under {@code TempoDiag/*} so the discrepancies are visible live in AdvantageScope and
 * saved to the .wpilog. Per-run maxes/means reset each enable.
 *
 * <p>groups logged:
 *
 * <ul>
 *   <li><b>Pose</b>: actual vs Tempo's time-indexed expected pose ({@code Tempo/TargetPose}) and vs
 *       the nearest point on the planned polyline ({@code Tempo/PlannedPath}): position error
 *       (expected) and cross-track error (nearest), with vectors, plus run max/mean. (Legacy keys
 *       {@code TrackingError*}, {@code ExpectedError*}, {@code Actual}, {@code NearestOnPath},
 *       {@code ErrorVector}, {@code ExpectedVector} are kept for back-compat.)
 *   <li><b>Rot</b>: actual heading vs expected heading (deg) and the error; actual vs commanded
 *       angular rate (omega).
 *   <li><b>Speed</b>: actual robot-frame chassis speed vs the speed Tempo commanded this tick
 *       (magnitude + vx/vy components + signed error). Shows saturation / slip / lag at a glance.
 *   <li><b>Module</b>: per-module (4) commanded vs measured steer angle and drive speed, the
 *       per-module steer error (deg, 180°-equivalent so wheel-flip optimization doesn't lie) and
 *       drive error (m/s), and the worst-across-modules of each. This is where slow-steer lag at
 *       corners shows up directly.
 *   <li><b>Wall</b>: bumper-rectangle contact with the field perimeter / pack obstacles: depth,
 *       point, tick/event counts.
 * </ul>
 *
 * <p>Works in sim (true MapleSim pose via the supplier) or on the real robot (estimated pose). The
 * speed/module data come straight from {@link Drive}, so they're the exact current-tick values.
 *
 * <p>Tempo's own values (the setpoint, the reference pose and the planned path) are compared with
 * what the robot did on the same tick ({@link TempoTickPairing}): {@code TempoTopics} publishes
 * them as the route's loop ends, and a monitor that runs earlier in the loop reads the previous
 * tick's values beside the drive command this loop holds. Each Tempo tick is compared once, against
 * the pose and drive command this monitor recorded right after that tick; a loop with no new Tempo
 * tick compares nothing of Tempo's.
 */
public class TempoTrackingMonitor extends VirtualSubsystem {
  private static final String NS = "TempoDiag/";
  private static final double CONTACT_EPS_M = 0.01;
  // Ignore the first few ticks after enable for the running max/contact stats: at an auto start (or
  // a live watch-chooser switch) the previous path can still be published for a tick or two while
  // the robot teleports to the new start, which would otherwise log a bogus huge tracking error.
  private static final int STARTUP_GRACE_TICKS = 25; // ~0.5 s

  // a second of loops: a Tempo tick published later than that is not compared.
  private static final int PAIRED_LOOPS = 50;

  private final Supplier<Pose2d> actualPoseSupplier;
  private final Drive drive;
  // Tempo's setpoint, its time-indexed reference pose (where the robot is expected to be, distinct
  // from the spatially nearest path point) and its planned path, each paired with the loop that
  // followed their tick. Tempo's request against what the drive commanded: daylight means
  // something rescaled behind its back.
  private final TempoTickPairing ticks =
      new TempoTickPairing(NetworkTableInstance.getDefault(), PAIRED_LOOPS);
  // record sequencing state in the same .wpilog as tracking and contact measurements.
  private final edu.wpi.first.networktables.StringSubscriber seqPhase =
      NetworkTableInstance.getDefault().getStringTopic("Tempo/Phase").subscribe("");
  private final edu.wpi.first.networktables.IntegerSubscriber seqSegment =
      NetworkTableInstance.getDefault().getIntegerTopic("Tempo/CurrentSegment").subscribe(-1);
  private final edu.wpi.first.networktables.IntegerSubscriber seqReplans =
      NetworkTableInstance.getDefault().getIntegerTopic("Tempo/Replans").subscribe(0);
  private final edu.wpi.first.networktables.BooleanSubscriber seqReplanFailed =
      NetworkTableInstance.getDefault().getBooleanTopic("Tempo/ReplanFailed").subscribe(false);
  private final edu.wpi.first.networktables.DoubleSubscriber seqAutoElapsed =
      NetworkTableInstance.getDefault().getDoubleTopic("Tempo/AutoElapsed").subscribe(0.0);

  // Bumper half-extents: the same rectangle MapleSim collides with (see DriveSimulation).
  private final double halfX = TunerConstants.robotWidthX / 2.0;
  private final double halfY = TunerConstants.robotWidthY / 2.0;

  // per-run stats (reset each enable)
  private double maxTrackErr = 0.0;
  private double sumTrackErr = 0.0;
  private double maxExpectedErr = 0.0;
  private double maxHeadingErrDeg = 0.0;
  private double maxSpeedErrAbs = 0.0;
  private double maxSteerErrDeg = 0.0;
  private double maxDriveErr = 0.0;
  private double maxCmdPathMismatch = 0.0;
  private boolean cmdPathWarned = false;
  private long samples = 0;
  private int contactTicks = 0;
  private int contactEvents = 0;
  private double maxPen = 0.0;
  private boolean wasInContact = false;
  private boolean wasActive = false;
  private int sinceEnable = 0;
  // for the true robot speed (pose differentiation); the sim's module drive-velocity feedback
  // reads ~0, so the encoder-derived chassis speed is unreliable; the pose delta is ground truth.
  private Pose2d lastActual = null;
  private double lastStampS = 0.0;
  private volatile DiagnosticSnapshot latestSnapshot;

  /** one module's copied encoder-derived and commanded state for the current monitor period. */
  public record ModuleDiagnostic(
      double measuredAngleRad,
      double measuredSpeedMps,
      double commandedAngleRad,
      double commandedSpeedMps) {}

  /**
   * immutable facts captured together during one monitor period. Evaluation code consumes this
   * object directly instead of asynchronously re-reading logger or NetworkTables keys.
   */
  public record DiagnosticSnapshot(
      long acquisitionTimeNs,
      Pose2d actualPose,
      Pose2d expectedPose,
      Pose2d nearestPose,
      List<Pose2d> plannedPath,
      boolean truthSpeedValid,
      double truthSpeedMps,
      ChassisSpeeds measuredChassis,
      ChassisSpeeds commandedChassis,
      List<ModuleDiagnostic> modules,
      boolean contact,
      double penetrationM,
      String contactElement) {
    public DiagnosticSnapshot {
      if (acquisitionTimeNs < 0 || actualPose == null || plannedPath == null || modules == null) {
        throw new IllegalArgumentException("diagnostic snapshot requires current-period facts");
      }
      plannedPath = List.copyOf(plannedPath);
      modules = List.copyOf(modules);
      measuredChassis = copyChassis(measuredChassis);
      commandedChassis = copyChassis(commandedChassis);
    }

    @Override
    public ChassisSpeeds measuredChassis() {
      return copyChassis(measuredChassis);
    }

    @Override
    public ChassisSpeeds commandedChassis() {
      return copyChassis(commandedChassis);
    }

    private static ChassisSpeeds copyChassis(ChassisSpeeds value) {
      if (value == null) {
        return null;
      }
      return new ChassisSpeeds(
          value.vxMetersPerSecond, value.vyMetersPerSecond, value.omegaRadiansPerSecond);
    }
  }

  public TempoTrackingMonitor(Supplier<Pose2d> actualPoseSupplier, Drive drive) {
    this.actualPoseSupplier = actualPoseSupplier;
    this.drive = drive;
  }

  /**
   * Cumulative rising-edge field-element/wall contact count for the current run (reset each enable,
   * same counter backing the {@code TempoDiag/WallContactEvents} NT output). Lets a sim test assert
   * "zero contact" in-process without re-reading NT.
   */
  public int contactEvents() {
    return contactEvents;
  }

  /** Latest complete monitor-period snapshot, or null before the first enabled sample. */
  public DiagnosticSnapshot snapshot() {
    return latestSnapshot;
  }

  @Override
  public void periodic() {
    boolean active = DriverStation.isEnabled();
    if (active && !wasActive) {
      reset(); // new run: describe just this run
    }
    if (!active && wasActive) {
      printRunSummary(); // run just ended: emit real tracking stats to stdout (NT isn't readable
      // headless)
    }
    wasActive = active;
    if (!active) {
      return;
    }
    sinceEnable++;

    Pose2d actual = actualPoseSupplier.get();
    if (actual == null) {
      return;
    }
    boolean settled = sinceEnable > STARTUP_GRACE_TICKS;
    // the sim's per-module drive-velocity feedback reads ~0, so the encoder-derived chassis speed
    // (getMeasuredChassisSpeeds) is unreliable in sim; differentiate the ground-truth pose instead.
    ChassisSpeeds measured =
        drive.getMeasuredChassisSpeeds(); // encoder-derived (logged to show gap)
    ChassisSpeeds commanded = drive.getCommandedChassisSpeeds();
    double nowS = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();

    // the newest Tempo tick and the loop recorded right after it: Tempo's values are compared
    // with that loop's pose and drive command, once per tick.
    TempoTickPairing.Loop thisLoop = new TempoTickPairing.Loop(nowS, actual, commanded);
    ticks.record(thisLoop);
    TempoTickPairing.Sample sample = ticks.latest();
    TempoTickPairing.Loop paired = sample == null ? null : ticks.pair(sample.tickTimeS());
    Pose2d[] path = paired != null ? sample.path() : new Pose2d[0];
    Pose2d pairedActual = paired != null ? paired.actual() : actual;

    // cross-track: actual -> nearest point on the planned polyline
    double te = Double.NaN;
    Pose2d nearest = null;
    for (Pose2d p : path) {
      double d = pairedActual.getTranslation().getDistance(p.getTranslation());
      if (Double.isNaN(te) || d < te) {
        te = d;
        nearest = p;
      }
    }

    // expected (time-indexed) pose: where the robot should be at that tick vs where it was
    Pose2d expected = paired != null ? sample.target() : null;
    double expErr = Double.NaN;
    double headingErrDeg = Double.NaN;
    if (expected != null) {
      expErr = pairedActual.getTranslation().getDistance(expected.getTranslation());
      headingErrDeg =
          Math.abs(
              MathUtil.inputModulus(
                  expected.getRotation().getDegrees() - pairedActual.getRotation().getDegrees(),
                  -180.0,
                  180.0));
    }

    // speed: true robot speed (pose delta) vs what the drive commanded this tick
    double trueSpeed = 0.0;
    boolean trueSpeedValid = false;
    if (lastActual != null) {
      double dt = nowS - lastStampS;
      if (dt > 1e-4) {
        trueSpeed = actual.getTranslation().getDistance(lastActual.getTranslation()) / dt;
        trueSpeedValid = true;
      }
    }
    lastActual = actual;
    lastStampS = nowS;
    double encoderSpeed = Math.hypot(measured.vxMetersPerSecond, measured.vyMetersPerSecond);
    double cmdSpeed = Math.hypot(commanded.vxMetersPerSecond, commanded.vyMetersPerSecond);
    double speedErr = trueSpeed - cmdSpeed; // negative = robot slower than commanded (slip/sat/lag)
    double omegaErr = measured.omegaRadiansPerSecond - commanded.omegaRadiansPerSecond;

    // must be identical while Tempo drives; a persistent gap is the speed-multiplier
    // bug class. Gate on a nonzero setpoint, compared with the drive command of its own tick.
    ChassisSpeeds tempoCmd = paired != null ? sample.setpoint() : new ChassisSpeeds();
    ChassisSpeeds tickCommand = paired != null ? paired.commanded() : commanded;
    double tempoCmdMag = Math.hypot(tempoCmd.vxMetersPerSecond, tempoCmd.vyMetersPerSecond);
    boolean tempoActive = tempoCmdMag > 0.05 || Math.abs(tempoCmd.omegaRadiansPerSecond) > 0.05;
    double cmdPathMismatch = 0.0;
    if (tempoActive) {
      cmdPathMismatch =
          Math.max(
              Math.max(
                  Math.abs(tempoCmd.vxMetersPerSecond - tickCommand.vxMetersPerSecond),
                  Math.abs(tempoCmd.vyMetersPerSecond - tickCommand.vyMetersPerSecond)),
              Math.abs(tempoCmd.omegaRadiansPerSecond - tickCommand.omegaRadiansPerSecond));
      if (settled) {
        maxCmdPathMismatch = Math.max(maxCmdPathMismatch, cmdPathMismatch);
        if (cmdPathMismatch > 0.05 && !cmdPathWarned) {
          cmdPathWarned = true;
          System.out.printf(
              "[TempoDiag] COMMAND-PATH MISMATCH: Tempo asked (%.2f, %.2f, %.2f) but the drive"
                  + " commanded (%.2f, %.2f, %.2f); something is rescaling the follower output%n",
              tempoCmd.vxMetersPerSecond,
              tempoCmd.vyMetersPerSecond,
              tempoCmd.omegaRadiansPerSecond,
              tickCommand.vxMetersPerSecond,
              tickCommand.vyMetersPerSecond,
              tickCommand.omegaRadiansPerSecond);
        }
      }
    }
    Logger.recordOutput(NS + "CommandPath/TempoRequestMps", tempoCmdMag);
    Logger.recordOutput(NS + "CommandPath/DriveCommandMps", cmdSpeed);
    Logger.recordOutput(NS + "CommandPath/MismatchMps", cmdPathMismatch);
    Logger.recordOutput(NS + "CommandPath/MismatchMaxMps", maxCmdPathMismatch);

    Logger.recordOutput(NS + "Seq/Phase", seqPhase.get());
    Logger.recordOutput(NS + "Seq/CurrentSegment", seqSegment.get());
    Logger.recordOutput(NS + "Seq/Replans", seqReplans.get());
    Logger.recordOutput(NS + "Seq/ReplanFailed", seqReplanFailed.get());
    Logger.recordOutput(NS + "Seq/AutoElapsedS", seqAutoElapsed.get());

    // per-module: commanded vs measured steer angle + drive speed
    SwerveModuleState[] meas = drive.getMeasuredModuleStates();
    SwerveModuleState[] cmd = drive.getCommandedModuleStates();
    double[] steerErrDeg = new double[4];
    double[] driveErrMps = new double[4];
    double[] measAngleDeg = new double[4];
    double[] cmdAngleDeg = new double[4];
    double[] measSpeed = new double[4];
    double[] cmdSpeedArr = new double[4];
    double worstSteer = 0.0;
    double worstDrive = 0.0;
    for (int i = 0; i < 4; i++) {
      measAngleDeg[i] = meas[i].angle.getDegrees();
      cmdAngleDeg[i] = cmd[i].angle.getDegrees();
      measSpeed[i] = meas[i].speedMetersPerSecond;
      cmdSpeedArr[i] = cmd[i].speedMetersPerSecond;
      // 180°-equivalent steer error: a module at θ and θ+180 point along the same line (the wheel
      // just drives the other way), so the optimizer may pick either; take the smaller gap.
      double raw = Math.abs(MathUtil.inputModulus(cmdAngleDeg[i] - measAngleDeg[i], -180.0, 180.0));
      steerErrDeg[i] = Math.min(raw, 180.0 - raw);
      // drive-speed error by magnitude (sign flips with the 180° optimization, so compare |v|).
      driveErrMps[i] = Math.abs(cmdSpeedArr[i]) - Math.abs(measSpeed[i]);
      worstSteer = Math.max(worstSteer, steerErrDeg[i]);
      worstDrive = Math.max(worstDrive, Math.abs(driveErrMps[i]));
    }

    // wall / obstacle contact from the bumper rectangle
    Translation2d[] corners = footprint(actual);
    double pen = 0.0;
    Translation2d worst = null;
    for (Translation2d c : corners) {
      double p = penetration(c);
      if (p > pen) {
        pen = p;
        worst = c;
      }
    }
    // full rectangle-vs-rectangle attribution: catches an obstacle corner poking into the
    // robot's SIDE, which the corner-point sweep above misses (the most common real hit).
    String touched = contactElement(actual);
    boolean contact = pen > CONTACT_EPS_M || touched != null;

    List<ModuleDiagnostic> moduleDiagnostics = new ArrayList<>(meas.length);
    for (int i = 0; i < meas.length; i++) {
      moduleDiagnostics.add(
          new ModuleDiagnostic(
              meas[i].angle.getRadians(),
              meas[i].speedMetersPerSecond,
              cmd[i].angle.getRadians(),
              cmd[i].speedMetersPerSecond));
    }
    // Tempo's facts belong to this period only when its tick paired with this loop.
    boolean pairedNow = paired == thisLoop;
    latestSnapshot =
        new DiagnosticSnapshot(
            Math.round(nowS * 1_000_000_000.0),
            actual,
            pairedNow ? expected : null,
            pairedNow ? nearest : null,
            pairedNow ? Arrays.asList(path.clone()) : List.of(),
            trueSpeedValid,
            trueSpeed,
            measured,
            commanded,
            moduleDiagnostics,
            contact,
            pen,
            touched);

    // accumulate run stats (after the startup grace, so a stale-path transient doesn't count)
    if (settled && !Double.isNaN(te)) {
      maxTrackErr = Math.max(maxTrackErr, te);
      sumTrackErr += te;
      samples++;
    }
    if (settled && !Double.isNaN(expErr)) {
      maxExpectedErr = Math.max(maxExpectedErr, expErr);
    }
    if (settled && !Double.isNaN(headingErrDeg)) {
      maxHeadingErrDeg = Math.max(maxHeadingErrDeg, headingErrDeg);
    }
    if (settled) {
      maxSpeedErrAbs = Math.max(maxSpeedErrAbs, Math.abs(speedErr));
      maxSteerErrDeg = Math.max(maxSteerErrDeg, worstSteer);
      maxDriveErr = Math.max(maxDriveErr, worstDrive);
    }
    if (settled && contact) {
      contactTicks++;
      if (!wasInContact) {
        contactEvents++;
        // Rising edge: say what was hit and where, in the sim console and the log (the
        // whole point of the diagnostic).
        String elem = touched != null ? touched : "unknown";
        System.out.printf(
            "[TempoDiag] CONTACT #%d: %s at (%.2f, %.2f) hdg %.0f deg%n",
            contactEvents, elem, actual.getX(), actual.getY(), actual.getRotation().getDegrees());
        Logger.recordOutput(NS + "Contact/LastElement", elem);
        Logger.recordOutput(NS + "Contact/LastPose", actual);
      }
      maxPen = Math.max(maxPen, pen);
    }
    wasInContact = contact && settled;

    // log: Pose
    Logger.recordOutput(NS + "TrackingErrorM", Double.isNaN(te) ? -1.0 : te);
    Logger.recordOutput(NS + "TrackingErrorMaxM", maxTrackErr);
    Logger.recordOutput(NS + "TrackingErrorMeanM", samples > 0 ? sumTrackErr / samples : 0.0);
    Logger.recordOutput(NS + "Actual", actual);
    if (nearest != null) {
      Logger.recordOutput(NS + "NearestOnPath", nearest);
      Logger.recordOutput(NS + "ErrorVector", new Pose2d[] {actual, nearest});
    }
    if (expected != null) {
      Logger.recordOutput(NS + "ExpectedPose", expected);
      Logger.recordOutput(NS + "ExpectedErrorM", Double.isNaN(expErr) ? -1.0 : expErr);
      Logger.recordOutput(NS + "ExpectedErrorMaxM", maxExpectedErr);
      Logger.recordOutput(NS + "ExpectedVector", new Pose2d[] {actual, expected});
    }

    // log: Rotation
    Logger.recordOutput(NS + "Rot/HeadingDeg", actual.getRotation().getDegrees());
    if (expected != null) {
      Logger.recordOutput(NS + "Rot/ExpectedHeadingDeg", expected.getRotation().getDegrees());
      Logger.recordOutput(
          NS + "Rot/HeadingErrorDeg", Double.isNaN(headingErrDeg) ? -1.0 : headingErrDeg);
      Logger.recordOutput(NS + "Rot/HeadingErrorMaxDeg", maxHeadingErrDeg);
    }
    Logger.recordOutput(NS + "Rot/OmegaActualRadps", measured.omegaRadiansPerSecond);
    Logger.recordOutput(NS + "Rot/OmegaCommandedRadps", commanded.omegaRadiansPerSecond);
    Logger.recordOutput(NS + "Rot/OmegaErrorRadps", omegaErr);

    // log: Speed
    Logger.recordOutput(NS + "Speed/ActualMps", trueSpeed); // ground truth (pose delta)
    Logger.recordOutput(
        NS + "Speed/ActualEncoderMps", encoderSpeed); // module encoders (reads ~0 in sim!)
    Logger.recordOutput(NS + "Speed/CommandedMps", cmdSpeed);
    Logger.recordOutput(NS + "Speed/ErrorMps", speedErr); // true - commanded
    Logger.recordOutput(NS + "Speed/ErrorMaxAbsMps", maxSpeedErrAbs);
    Logger.recordOutput(NS + "Speed/CommandedVxMps", commanded.vxMetersPerSecond);
    Logger.recordOutput(NS + "Speed/CommandedVyMps", commanded.vyMetersPerSecond);

    // log: Modules
    Logger.recordOutput(NS + "Module/SteerErrorDeg", steerErrDeg);
    Logger.recordOutput(NS + "Module/SteerErrorMaxDeg", worstSteer); // worst module THIS tick
    Logger.recordOutput(NS + "Module/SteerErrorWorstDeg", maxSteerErrDeg); // worst over the run
    Logger.recordOutput(NS + "Module/DriveErrorMps", driveErrMps);
    Logger.recordOutput(NS + "Module/DriveErrorMaxMps", worstDrive);
    Logger.recordOutput(NS + "Module/DriveErrorWorstMps", maxDriveErr);
    Logger.recordOutput(NS + "Module/MeasuredAngleDeg", measAngleDeg);
    Logger.recordOutput(NS + "Module/CommandedAngleDeg", cmdAngleDeg);
    Logger.recordOutput(NS + "Module/MeasuredSpeedMps", measSpeed);
    Logger.recordOutput(NS + "Module/CommandedSpeedMps", cmdSpeedArr);

    // log: Wall
    Logger.recordOutput(NS + "Footprint", footprintLoop(corners));
    Logger.recordOutput(NS + "WallContact", contact);
    Logger.recordOutput(NS + "WallPenetrationM", pen);
    Logger.recordOutput(NS + "WallPenetrationMaxM", maxPen);
    Logger.recordOutput(NS + "WallContactTicks", contactTicks);
    Logger.recordOutput(NS + "WallContactEvents", contactEvents);
    Logger.recordOutput(
        NS + "ContactPoint",
        worst != null ? new Pose2d(worst, Rotation2d.kZero) : new Pose2d(-1, -1, Rotation2d.kZero));
  }

  /**
   * Emit this run's tracking stats to stdout so they're measurable from the sim log (the NT
   * TempoDiag outputs aren't readable in a headless/host launch).
   */
  private void printRunSummary() {
    if (samples <= 0) {
      return;
    }
    System.out.printf(
        "[track] crossMean=%.1fcm crossMax=%.1fcm | expMax=%.1fcm | headMax=%.1fdeg | "
            + "contacts=%d maxPen=%.1fcm | cmdPathMax=%.3fmps | samples=%d%n",
        100.0 * sumTrackErr / samples,
        100.0 * maxTrackErr,
        100.0 * maxExpectedErr,
        maxHeadingErrDeg,
        contactEvents,
        100.0 * maxPen,
        maxCmdPathMismatch,
        samples);
  }

  /**
   * Worst |Tempo request - drive command| component (m/s or rad/s) seen this run while Tempo was
   * actively commanding. Healthy wiring is 0.0; anything persistent means the follower's output is
   * being rescaled between TempoCommand and the modules. Exposed for sim-test pins.
   */
  public double maxCommandPathMismatch() {
    return maxCmdPathMismatch;
  }

  /** Worst cross-track error (m, vs the planned polyline) this run, after the startup grace. */
  public double maxTrackingErrorM() {
    return maxTrackErr;
  }

  /** Worst time-indexed expected-pose error (m) this run, after the startup grace. */
  public double maxExpectedErrorM() {
    return maxExpectedErr;
  }

  private void reset() {
    ticks.reset();
    maxTrackErr = 0.0;
    sumTrackErr = 0.0;
    maxExpectedErr = 0.0;
    maxHeadingErrDeg = 0.0;
    maxSpeedErrAbs = 0.0;
    maxSteerErrDeg = 0.0;
    maxDriveErr = 0.0;
    maxCmdPathMismatch = 0.0;
    cmdPathWarned = false;
    samples = 0;
    contactTicks = 0;
    contactEvents = 0;
    maxPen = 0.0;
    wasInContact = false;
    sinceEnable = 0;
    latestSnapshot = null;
  }

  private Translation2d[] footprint(Pose2d pose) {
    double c = pose.getRotation().getCos();
    double s = pose.getRotation().getSin();
    double[][] off = {{halfX, halfY}, {halfX, -halfY}, {-halfX, -halfY}, {-halfX, halfY}};
    Translation2d[] out = new Translation2d[4];
    for (int i = 0; i < 4; i++) {
      double dx = off[i][0];
      double dy = off[i][1];
      out[i] = new Translation2d(pose.getX() + dx * c - dy * s, pose.getY() + dx * s + dy * c);
    }
    return out;
  }

  private Pose2d[] footprintLoop(Translation2d[] c) {
    return new Pose2d[] {
      new Pose2d(c[0], Rotation2d.kZero),
      new Pose2d(c[1], Rotation2d.kZero),
      new Pose2d(c[2], Rotation2d.kZero),
      new Pose2d(c[3], Rotation2d.kZero),
      new Pose2d(c[0], Rotation2d.kZero)
    };
  }

  /**
   * Penetration (meters) of a point past the field perimeter, or a small positive flag if it is
   * inside a pack obstacle; 0 when clear. The obstacle query is boolean (no depth available), so it
   * reports a flag rather than a true depth there; the perimeter case gives the real overshoot.
   */
  private double penetration(Translation2d pt) {
    double l = FieldConstants.fieldLength;
    double w = FieldConstants.fieldWidth;
    double perim =
        Math.max(Math.max(-pt.getX(), pt.getX() - l), Math.max(-pt.getY(), pt.getY() - w));
    if (perim > 0) {
      return perim;
    }
    try {
      if (Tempo.pack()
          .pointInObstacle(
              new edu.wpi.first.math.geometry.Translation2d(pt.getX(), pt.getY()), Alliance.BLUE)) {
        return CONTACT_EPS_M + 0.001;
      }
    } catch (RuntimeException e) {
      // Pack not configured in this context; perimeter check above still applies.
    }
    return 0.0;
  }

  // named contact attribution
  // the exact static physics colliders of Arena2026Rebuilt(false), as dumped from the dyn4j
  // world by FieldGeometryDumpTest (2026-07-01). Independent geometry attributes physical
  // contacts even when the game pack is wrong. Bumps are excluded because RobotBumpSim
  // models them as drivable ramps without static collision surfaces.
  private static final String[] ELEM_NAMES = {
    "hub", "hubRed", "tower", "towerRed", "trenchRight", "trenchLeft", "trenchRightRed"
  };

  private static final double[][] ELEM_RECTS = {
    {4.0005, 3.4376, 5.1943, 4.6314},
    {11.3411, 3.4376, 12.5349, 4.6314},
    {1.0414, 3.4417, 1.0922, 4.6355},
    {15.4432, 3.7211, 15.4940, 4.9149},
    {3.9520, 1.2791, 5.2982, 1.5839},
    {3.9520, 6.4861, 5.2982, 6.7909},
    {11.2418, 1.2791, 12.5880, 1.5839},
  };

  /**
   * Name of the physics element the bumper rectangle currently touches, or null. Unlike the
   * corner-point check in {@link #penetration}, this also catches an obstacle corner poking into
   * the robot's side, the most common real hit (e.g. the trench-cap corner during a fast entry).
   */
  String contactElement(Pose2d pose) {
    Translation2d[] fp = footprint(pose);
    // Field walls first.
    for (Translation2d c : fp) {
      if (c.getX() < 0.0 || c.getX() > FieldConstants.fieldLength) {
        return c.getX() < 0.0 ? "wall-west" : "wall-east";
      }
      if (c.getY() < 0.0 || c.getY() > FieldConstants.fieldWidth) {
        return c.getY() < 0.0 ? "wall-south" : "wall-north";
      }
    }
    for (int i = 0; i < ELEM_RECTS.length; i++) {
      double[] r = ELEM_RECTS[i];
      // Robot corner inside the rect?
      for (Translation2d c : fp) {
        if (c.getX() >= r[0] && c.getX() <= r[2] && c.getY() >= r[1] && c.getY() <= r[3]) {
          return ELEM_NAMES[i];
        }
      }
      // Rect corner inside the (rotated) robot rectangle? Transform into robot frame.
      double cos = pose.getRotation().getCos();
      double sin = pose.getRotation().getSin();
      double[][] rc = {{r[0], r[1]}, {r[2], r[1]}, {r[2], r[3]}, {r[0], r[3]}};
      for (double[] p : rc) {
        double dx = p[0] - pose.getX();
        double dy = p[1] - pose.getY();
        double rx = dx * cos + dy * sin;
        double ry = -dx * sin + dy * cos;
        if (Math.abs(rx) <= halfX && Math.abs(ry) <= halfY) {
          return ELEM_NAMES[i];
        }
      }
    }
    return null;
  }
}
