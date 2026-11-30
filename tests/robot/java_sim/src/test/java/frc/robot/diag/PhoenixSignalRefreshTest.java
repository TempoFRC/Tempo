// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.diag;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIOTalonFXReal;
import frc.robot.util.PhoenixUtil;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/**
 * pins the frozen-signal fix from the 2026-08-08 hardware audit, at both levels:
 *
 * <ol>
 *   <li><b>Mechanism</b>: a Phoenix 6 status signal does not see new device data until it is
 *       refreshed, and {@code PhoenixUtil.registerSignals} + {@code refreshAll()} is what
 *       propagates it. This is the exact failure mode that had every IO input frozen at its
 *       power-on value on real hardware (sim IOs don't read status signals, so the 36-test suite
 *       never noticed).
 *   <li><b>Wiring</b>: the drive-module and gyro IO constructors actually register their signals
 *       with the central registry that {@code Robot.robotPeriodic} refreshes. If someone removes
 *       the registration (or the IO layer is rewritten without it), the counts here fail.
 * </ol>
 *
 * <p>runs in its own JVM fork (build.gradle {@code forkEvery = 1}), so the Phoenix devices and the
 * static signal registry it creates don't leak into the other sim tests.
 */
public class PhoenixSignalRefreshTest {

  @BeforeAll
  static void initHal() {
    assertTrue(HAL.initialize(500, 0), "HAL initialization failed");
  }

  /**
   * Polls {@code refreshAll} until the signal reports {@code expected} (Phoenix's sim transport
   * propagates on a native thread, so allow up to ~2 s of wall time).
   */
  private static boolean refreshUntil(
      StatusSignal<AngularVelocity> signal, double expected, boolean actuallyRefresh)
      throws InterruptedException {
    for (int i = 0; i < 100; i++) {
      if (actuallyRefresh) {
        PhoenixUtil.refreshAll();
      }
      if (Math.abs(signal.getValueAsDouble() - expected) < 0.5) {
        return true;
      }
      Thread.sleep(20);
    }
    return false;
  }

  @Test
  void statusSignalsFreezeWithoutRefreshAndRefreshAllUnfreezesThem() throws Exception {
    TalonFX talon = new TalonFX(59);
    StatusSignal<AngularVelocity> velocity = talon.getVelocity();
    velocity.setUpdateFrequency(100.0);
    PhoenixUtil.registerSignals(false, velocity);

    // refreshAll propagates sim-device data into the signal.
    talon.getSimState().setRotorVelocity(RotationsPerSecond.of(10.0));
    assertTrue(
        refreshUntil(velocity, 10.0, true),
        "registerSignals + refreshAll never delivered the sim value; the refresh path is broken");

    // without refresh the signal is FROZEN: the device-side value changes, the read does not.
    talon.getSimState().setRotorVelocity(RotationsPerSecond.of(20.0));
    assertTrue(
        !refreshUntil(velocity, 20.0, false),
        "signal updated with NO refresh; if this ever passes, Phoenix changed semantics and the"
            + " central-refresh architecture (and this pin) should be re-evaluated");
    assertEquals(
        10.0,
        velocity.getValueAsDouble(),
        0.5,
        "unrefreshed signal should still hold the last refreshed value");

    // one refreshAll and it thaws.
    assertTrue(refreshUntil(velocity, 20.0, true), "refreshAll failed to deliver the new value");
  }

  @Test
  void driveAndGyroIosRegisterTheirSignalsForCentralRefresh() {
    int before = PhoenixUtil.registeredSignalCount();

    new ModuleIOTalonFXReal(TunerConstants.FrontLeft);
    int afterModule = PhoenixUtil.registeredSignalCount();
    assertEquals(
        9,
        afterModule - before,
        "ModuleIOTalonFX must register all 9 per-loop signals (drive pos/vel/volts/current, turn"
            + " abs/pos/vel/volts/current); updateInputs reads them and they freeze unrefreshed");

    new GyroIOPigeon2();
    assertEquals(
        6,
        PhoenixUtil.registeredSignalCount() - afterModule,
        "GyroIOPigeon2 must register yaw/pitch/roll + their rates; bump odometry and the"
            + " MegaTag2 orientation feed read them every loop");
  }
}
