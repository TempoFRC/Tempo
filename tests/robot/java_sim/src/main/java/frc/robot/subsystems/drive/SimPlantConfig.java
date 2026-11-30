// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive;

/** validated simulation-only physical configuration installed before MapleSim construction. */
public record SimPlantConfig(
    double busVoltageV, double massKg, double inertiaKgM2, double payloadKg) {
  private static final SimPlantConfig DEFAULTS = new SimPlantConfig(12.0, 55.0, 6.0, 0.0);
  private static SimPlantConfig installed;

  public SimPlantConfig {
    requireFiniteRange(busVoltageV, 6.0, 12.0, "busVoltageV");
    requireFiniteRange(massKg, 40.0, 90.0, "massKg");
    requireFiniteRange(inertiaKgM2, 2.0, 20.0, "inertiaKgM2");
    requireFiniteRange(payloadKg, 0.0, 30.0, "payloadKg");
  }

  public static SimPlantConfig defaults() {
    return DEFAULTS;
  }

  /** returns the one process-local fixture selected before {@code RobotContainer} construction. */
  public static synchronized SimPlantConfig current() {
    return installed == null ? DEFAULTS : installed;
  }

  /** installs exactly one descriptor-owned plant in this fresh evaluation JVM. */
  public static synchronized void installForEvaluation(SimPlantConfig config) {
    if (config == null) {
      throw new IllegalArgumentException("simulation plant config is required");
    }
    if (installed != null) {
      throw new IllegalStateException("simulation plant config was already installed");
    }
    installed = config;
  }

  public double clampRequestedVoltage(double requestedVolts) {
    if (!Double.isFinite(requestedVolts)) {
      return 0.0;
    }
    return Math.max(-busVoltageV, Math.min(busVoltageV, requestedVolts));
  }

  /**
   * a deterministic force/torque characterization of the exact mass, inertia, and bus clamps
   * consumed by MapleSim. It is intentionally small and analytical so physical-effect tests do not
   * require constructing two process-global MapleSim arenas in one JVM.
   */
  public PlantResponse characterizeOneSecond() {
    double availableForceN = 280.0 * (busVoltageV / 12.0);
    double linearAccelerationMps2 = availableForceN / massKg;
    double availableTorqueNm = availableForceN * 0.40;
    double angularAccelerationRadPs2 = availableTorqueNm / inertiaKgM2;
    return new PlantResponse(
        linearAccelerationMps2,
        angularAccelerationRadPs2,
        linearAccelerationMps2,
        angularAccelerationRadPs2);
  }

  public record PlantResponse(
      double linearAccelerationMps2,
      double angularAccelerationRadPs2,
      double linearSpeedMps,
      double angularSpeedRadPs) {}

  private static void requireFiniteRange(double value, double low, double high, String field) {
    if (!Double.isFinite(value) || value < low || value > high) {
      throw new IllegalArgumentException(field + " must be finite in [" + low + ", " + high + "]");
    }
  }
}
