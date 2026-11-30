// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructSubscriber;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.auto.tempo.TempoRoutines;
import org.junit.jupiter.api.Test;

/**
 * the robot starts physically offset from the authored Hub Backout pose. The auto resets odometry
 * to the authored start, then a vision measurement corrects the estimate to the physical pose while
 * the robot is driving.
 *
 * <p>the correction must be classified as RELOCALIZATION; the snap tick holds, slowing the command
 * toward zero within the leg's acceleration limit rather than chasing the old reference, the replan
 * from the physical pose installs within a few ticks, command deltas within each leg stay
 * ramp-sized, and the auto completes at the authored target with no wall contact. The stopped
 * junction switches to the turning leg's lower velocity limit.
 */
public class VisionSnapDiagnosticTest {

  @Test
  void hubBackoutWithLyingOdometryThenVisionSnap() {
    SimSession sim = SimSession.get();
    sim.disable();

    // where the robot actually sits: ~1.7 m back-left of the authored tape mark.
    Pose2d actual = new Pose2d(2.40, 2.70, Rotation2d.kZero);
    sim.teleport(actual);
    sim.coast(0.5);

    Command routine =
        new TempoRoutines(
                sim.container().drive(), sim.container().intake(), sim.container().superstructure())
            .routines()
            .get("Hub Backout");
    StructSubscriber<ChassisSpeeds> setpoint =
        NetworkTableInstance.getDefault()
            .getStructTopic("Tempo/Setpoint", ChassisSpeeds.struct)
            .subscribe(new ChassisSpeeds());
    IntegerSubscriber segment =
        NetworkTableInstance.getDefault().getIntegerTopic("Tempo/CurrentSegment").subscribe(0);

    sim.enableAutonomous();
    CommandScheduler.getInstance().schedule(routine);

    // tick 0: initialize() runs; the authored reset drags the estimate (and, in
    // sim, the body) to the tape mark. Recreate the lie by moving only the
    // physics body back to the true spot: odometry now believes (3.58, 4.03)
    // while the robot stands at (2.40, 2.70), exactly a misplaced robot.
    stepOne(sim);
    sim.container().driveSimulation().simulation.setSimulationWorldPose(actual);

    ChassisSpeeds prev = new ChassisSpeeds();
    int snapTick = 15;
    boolean snapped = false;
    long previousLeg = segment.get();
    int stoppedJunctions = 0;
    int recoveryTicks = 0;
    System.out.println(
        "[VisionSnap] tick |  est pose            | cmd (vx vy w)      |dV| repl phase");
    for (int i = 1; i < 400; i++) {
      if (i == snapTick) {
        assertEquals(0, segment.get(), "the vision correction must occur on the backout leg");
        assertTrue(
            sim.drive()
                    .getPose()
                    .getTranslation()
                    .getDistance(new edu.wpi.first.math.geometry.Translation2d(2.95, 4.03))
                > 0.15,
            "the vision correction must precede the backout arrival tolerance");
        Pose2d truth = sim.container().driveSimulation().simulation.getSimulatedDriveTrainPose();
        sim.container()
            .drive()
            .addVisionMeasurement(
                truth, Timer.getFPGATimestamp(), VecBuilder.fill(0.001, 0.001, 0.001));
        snapped = true;
        System.out.println("[VisionSnap] === VISION SNAP to " + fmt(truth) + " ===");
      }
      stepOne(sim);
      long leg = segment.get();
      ChassisSpeeds cmd = setpoint.get();
      double dv =
          Math.hypot(
              cmd.vxMetersPerSecond - prev.vxMetersPerSecond,
              cmd.vyMetersPerSecond - prev.vyMetersPerSecond);
      // Log densely around the interesting window, sparsely elsewhere.
      if (i < 4 || (i >= snapTick - 2 && i <= snapTick + 20) || leg != previousLeg || i % 50 == 0) {
        System.out.printf(
            "[VisionSnap] %4d | %s | %+5.2f %+5.2f %+5.2f | %5.2f %s leg %d%n",
            i,
            fmt(sim.container().drive().getPose()),
            cmd.vxMetersPerSecond,
            cmd.vyMetersPerSecond,
            cmd.omegaRadiansPerSecond,
            dv,
            ntState(),
            leg);
      }
      if (i == snapTick) {
        double snapCmd = Math.hypot(cmd.vxMetersPerSecond, cmd.vyMetersPerSecond);
        double before = Math.hypot(prev.vxMetersPerSecond, prev.vyMetersPerSecond);
        assertTrue(
            snapCmd < before,
            "snap tick must HOLD, slowing rather than chasing the old reference: |cmd| "
                + before
                + " -> "
                + snapCmd);
      }
      if (snapped && i > snapTick) {
        if (leg != previousLeg) {
          // a stopped junction starts a new velocity profile at its own limit.
          assertEquals(0, previousLeg, "the backout leg must finish first");
          assertEquals(1, leg, "the turning leg must follow the backout");
          assertTrue(
              sim.drive()
                      .getPose()
                      .getTranslation()
                      .getDistance(new edu.wpi.first.math.geometry.Translation2d(2.95, 4.03))
                  < 0.10,
              "the stopped junction must occur at the backout target");
          assertTrue(
              Math.hypot(cmd.vxMetersPerSecond, cmd.vyMetersPerSecond) <= 0.30,
              "the turning leg must respect its 0.3 m/s limit");
          stoppedJunctions++;
        } else if (!routine.isScheduled()) {
          assertEquals(
              0.0,
              Math.hypot(cmd.vxMetersPerSecond, cmd.vyMetersPerSecond),
              1e-9,
              "completion must stop translation");
        } else {
          assertTrue(
              dv < 1.0,
              "post-snap command deltas must be ramp-sized, got "
                  + dv
                  + " at tick "
                  + i
                  + " pose="
                  + fmt(sim.container().drive().getPose())
                  + " cmd="
                  + cmd
                  + " scheduled="
                  + routine.isScheduled()
                  + " state="
                  + ntState());
          if (leg == 0) recoveryTicks++;
        }
      }
      prev = cmd;
      previousLeg = leg;
      if (!routine.isScheduled()) {
        System.out.printf("[VisionSnap] routine ended at tick %d%n", i);
        break;
      }
    }
    Pose2d end = sim.container().drive().getPose();
    System.out.printf(
        "[VisionSnap] END: pose=%s scheduled=%b snapped=%b contacts=%d%n",
        fmt(end),
        routine.isScheduled(),
        snapped,
        sim.container().trackingMonitor().contactEvents());
    assertTrue(snapped, "test never delivered the vision snap");
    assertTrue(recoveryTicks >= 10, "the recovery must exercise the first leg's velocity ramp");
    assertEquals(1, stoppedJunctions, "the route must drive through its stopped junction");
    assertTrue(!routine.isScheduled(), "auto must complete after relocalizing");
    assertTrue(
        end.getTranslation().getDistance(new edu.wpi.first.math.geometry.Translation2d(2.60, 4.03))
            < 0.15,
        "must finish at the authored target from the TRUE position: " + fmt(end));
    assertTrue(
        Math.abs(end.getRotation().minus(Rotation2d.kPi).getRadians()) < 0.10,
        "the turning leg must finish at its authored heading: " + fmt(end));
    assertEquals(
        0,
        sim.container().trackingMonitor().contactEvents(),
        "relocalization recovery must not clip anything");
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    setpoint.close();
    segment.close();
  }

  private static void stepOne(SimSession sim) {
    edu.wpi.first.wpilibj.simulation.SimHooks.stepTiming(0.02);
    frc.robot.util.VirtualSubsystem.periodicAll();
    CommandScheduler.getInstance().run();
    sim.container().updateSimulation();
  }

  private static String ntState() {
    var nt = NetworkTableInstance.getDefault();
    return nt.getIntegerTopic("Tempo/Replans").subscribe(0).get()
        + "  "
        + nt.getStringTopic("Tempo/Phase").subscribe("?").get();
  }

  private static String fmt(Pose2d p) {
    return String.format("(%5.2f,%5.2f,%+4.0f°)", p.getX(), p.getY(), p.getRotation().getDegrees());
  }
}
