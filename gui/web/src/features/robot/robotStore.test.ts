import { beforeEach, describe, expect, it } from "vitest";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { WHEEL_TREADS, wheelTreadPatch } from "./wheelTreads";
import {
  DEFAULT_ROBOT,
  LEGACY_ROBOT_KEY,
  migrateRobot,
  ROBOT_KEY,
  useRobotStore,
  type NamedCommand,
} from "./robotStore";

const command = (over: Partial<NamedCommand> = {}): NamedCommand => ({
  id: "cmd-score",
  label: "Score",
  effect: { kind: "none" },
  codeRefs: { java: "scoreCommand", python: "score_command", cpp: "make_score_command" },
  driveOwnership: "none",
  ...over,
});

describe("NamedCommand migration and lookup", () => {
  it("preserves stable IDs/effects, migrates safe legacy names only to Java/Python, and never guesses a C++ factory", () => {
    const legacy = {
      id: "legacy-id", name: "intakeCommand",
      effect: { kind: "set", target: { ref: "ext-1" } },
    };
    const migrated = migrateRobot({ ...DEFAULT_ROBOT, commands: [legacy] } as unknown as Record<string, unknown>);
    expect(migrated.commands).toEqual([{
      id: "legacy-id",
      name: "intakeCommand",
      label: "intakeCommand",
      effect: legacy.effect,
      codeRefs: { java: "intakeCommand", python: "intakeCommand", cpp: "" },
      driveOwnership: "unknown",
    }]);
    expect(migrateRobot(migrated as unknown as Record<string, unknown>)).toEqual(migrated);
  });

  it("rejects unsafe refs, brands C++ as a fresh zero-argument CommandPtr factory, and resolves only configured IDs", () => {
    const unsafe = {
      ...command(), id: "unsafe", codeRefs: {
        java: "Commands.runOnce(() -> score())", python: "robot.score()", cpp: "make_score()",
      },
    };
    const migrated = migrateRobot({ ...DEFAULT_ROBOT, commands: [unsafe] } as unknown as Record<string, unknown>);
    expect(migrated.commands?.[0]?.codeRefs).toEqual({ java: "", python: "", cpp: "" });

    const configured = migrateRobot({ ...DEFAULT_ROBOT, commands: [command()] } as unknown as Record<string, unknown>);
    const lookup = buildNamedCommandLookup(configured);
    expect(Object.isFrozen(lookup.byId)).toBe(true);
    expect(lookup.byId["cmd-score"]).toMatchObject({
      id: "cmd-score",
      cppFactoryContract: "fresh-frc2-command-ptr-per-occurrence",
      codeRefs: { cpp: "make_score_command" },
    });
    expect(lookup.byId.missing).toBeUndefined();
    expect(lookup.byId["cmd-score"]?.codeRefs.cpp).toBe("make_score_command");
  });
});

describe("stored code bindings", () => {
  const stored = {
    java: { driveSubsystem: "drive", poseGetter: "getPose", velocityRunner: "runVelocity" },
    python: { driveSubsystem: "drive", poseGetter: "get_pose", velocityRunner: "run_velocity" },
    cpp: {
      poseGetter: "getPose", velocityRunner: "runVelocity", allianceSupplier: "alliance", nowSSource: "nowS",
      isScheduled: "isScheduled", schedule: "schedule", cancel: "cancel", requirementPointers: ["drive"],
    },
  };

  it("drops a stored codeBindings.conductor record and keeps every other field", () => {
    const legacy = { ...structuredClone(DEFAULT_ROBOT), mass: "61 kg", codeBindings: { conductor: structuredClone(stored) } };
    const migrated = migrateRobot(legacy as unknown as Record<string, unknown>);
    expect(migrated).not.toHaveProperty("codeBindings");
    expect(migrated.mass).toBe("61 kg");
    expect(migrated).not.toHaveProperty("driveSetup");
    expect(migrateRobot(migrated as unknown as Record<string, unknown>)).toEqual(migrated);
  });

  it("accepts a malformed stored codeBindings value", () => {
    for (const codeBindings of [null, "drive", [], { conductor: 7 }]) {
      const migrated = migrateRobot({ ...structuredClone(DEFAULT_ROBOT), codeBindings } as unknown as Record<string, unknown>);
      expect(migrated).not.toHaveProperty("codeBindings");
    }
  });

  it("starts a new robot without code bindings", () => {
    expect(DEFAULT_ROBOT).not.toHaveProperty("codeBindings");
  });
});

describe("robotStore", () => {
  beforeEach(() => {
    localStorage.clear();
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: false });
  });

  it("keeps the existing rich robot model and store updater behavior", () => {
    expect(DEFAULT_ROBOT.modules).toHaveLength(4);
    useRobotStore.getState().setRobot({ mass: "60 kg" });
    expect(useRobotStore.getState().config.mass).toBe("60 kg");
  });

  it("does not migrate legacy speed caps into measured calibrations", () => {
    const legacy = { ...DEFAULT_ROBOT, maxV: "3 m/s" };
    expect(migrateRobot(legacy).driveSpeedAt12V).toBeUndefined();
    const calibrated = { ...legacy, driveSpeedAt12V: "5.45 m/s" };
    expect(migrateRobot(calibrated)).toMatchObject({ maxV: "3 m/s", driveSpeedAt12V: "5.45 m/s" });
  });

  it("leaves angular limits unlimited for new and older saved robots", () => {
    const unlimited = { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 };
    expect(DEFAULT_ROBOT).toMatchObject(unlimited);
    const older = structuredClone(DEFAULT_ROBOT);
    delete older.maxAngularVelocityRadS;
    delete older.maxAngularAccelerationRadS2;
    expect(migrateRobot(older as unknown as Record<string, unknown>)).toMatchObject(unlimited);
    expect(migrateRobot({ frameLenM: 0.6, frameWidM: 0.6 })).toMatchObject(unlimited);
  });

  it("persists SI angular limits through hydration and drivetrain switches", async () => {
    const limits = { maxAngularVelocityRadS: 3.2, maxAngularAccelerationRadS2: 7.5 };
    useRobotStore.getState().setRobot(limits);
    useRobotStore.getState().setRobot({ drivetrainType: "differential" });
    expect(JSON.parse(localStorage.getItem("tempo.robot.v3")!)).toMatchObject(limits);
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: false });
    await useRobotStore.getState().hydrate();
    expect(useRobotStore.getState().config).toMatchObject({ ...limits, drivetrainType: "differential" });
    useRobotStore.getState().setRobot({ drivetrainType: "swerve" });
    const restored = useRobotStore.getState().config;
    expect(restored).toMatchObject(limits);
    expect(migrateRobot(restored as unknown as Record<string, unknown>)).toEqual(restored);
  });

  it("retains invalid saved angular limits for configuration validation", () => {
    const migrated = migrateRobot({ ...DEFAULT_ROBOT, maxAngularVelocityRadS: -1, maxAngularAccelerationRadS2: null });
    expect(migrated.maxAngularVelocityRadS).toBe(-1);
    expect(migrated.maxAngularAccelerationRadS2).toBeNull();
  });

  it.each(WHEEL_TREADS)("persists the $id selection and a customized COF without changing hardware", async ({ id }) => {
    const before = structuredClone(DEFAULT_ROBOT.modules);
    useRobotStore.getState().setRobot(wheelTreadPatch(id));
    useRobotStore.getState().setRobot({ cof: "1.2345" });
    expect(JSON.parse(localStorage.getItem("tempo.robot.v3")!)).toMatchObject({ wheelTread: id, cof: "1.2345" });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: false });
    await useRobotStore.getState().hydrate();
    const cfg = useRobotStore.getState().config;
    expect(cfg).toMatchObject({ wheelTread: id, cof: "1.2345" });
    expect(cfg.modules).toEqual(before);
    expect(migrateRobot(cfg as unknown as Record<string, unknown>)).toEqual(cfg);
  });

  it("does not infer tread from a legacy module name or matching numeric COF", async () => {
    const legacy = { ...DEFAULT_ROBOT, swervePreset: { label: "SDS MK5n", ratio: "R2" }, cof: "1.6" };
    delete legacy.wheelTread;
    localStorage.setItem("tempo.robot.v3", JSON.stringify(legacy));
    await useRobotStore.getState().hydrate();
    expect(useRobotStore.getState().config).toMatchObject({ wheelTread: null, cof: "1.6", swervePreset: legacy.swervePreset });
    expect(migrateRobot({ wheelCof: 1.916, modulePreset: "MK4i-L2" })).toMatchObject({ wheelTread: null, cof: "1.916" });
  });

  it("preserves a stored coefficient when an unknown tread identifier becomes Custom", () => {
    expect(migrateRobot({ ...DEFAULT_ROBOT, wheelTread: "unavailable-tread", cof: "1.67" }))
      .toMatchObject({ wheelTread: null, cof: "1.67" });
  });

  it("persists Custom without replacing the numeric grip", async () => {
    useRobotStore.getState().setRobot(wheelTreadPatch("spikeGrip"));
    useRobotStore.getState().setRobot(wheelTreadPatch(null));
    await useRobotStore.getState().hydrate();
    expect(useRobotStore.getState().config).toMatchObject({ wheelTread: null, cof: "1.6" });
  });

  it("reads a pre-unit numeric robot record as the unit-valued model", () => {
    const legacy: Record<string, unknown> = {
      frameLenM: 0.7, frameWidM: 0.65,
      motorKey: "NEOVortex", gearRatio: 5.5, wheelRadiusM: 0.0381,
      massKg: 58, wheelCof: 1.2, cornerStyle: "round",
      bumperFrontM: 0.09, bumperBackM: 0.09, bumperLeftM: 0.07, bumperRightM: 0.07,
      modulePreset: "MK4i-L2",
    };
    const migrated = migrateRobot(legacy);
    expect(migrated.drivetrain).toEqual({ length: "0.7 m", width: "0.65 m" });
    expect(migrated.modules.map((module) => module.id)).toEqual(["FL", "FR", "BL", "BR"]);
    expect(migrated.modules.map((module) => [module.x, module.y])).toEqual([
      ["0.35 m", "0.325 m"], ["0.35 m", "-0.325 m"], ["-0.35 m", "0.325 m"], ["-0.35 m", "-0.325 m"],
    ]);
    for (const module of migrated.modules) {
      expect(module).toMatchObject({ motor: "NEO Vortex", gearing: "5.5", wheel: "0.0381 m" });
    }
    expect(migrated.swervePreset).toEqual({ label: "SDS MK4i", ratio: "L2" });
    expect(migrated.mass).toBe("58 kg");
    expect(migrated.cof).toBe("1.2");
    expect(migrated.bumper).toMatchObject({ front: "0.09 m", back: "0.09 m", left: "0.07 m", right: "0.07 m", style: "round" });
    expect(migrated.bumper.corners).toEqual({ fl: "round", fr: "round", bl: "round", br: "round" });
    expect(migrated.drivetrainType).toBe("swerve");
    // reading the migrated record again leaves it alone.
    expect(migrateRobot(migrated as unknown as Record<string, unknown>)).toEqual(migrated);
  });

  it("fills a pre-unit record's missing dimensions with the documented defaults", () => {
    const migrated = migrateRobot({});
    expect(migrated.drivetrain).toEqual({ length: "0.6 m", width: "0.6 m" });
    expect(migrated.modules[0]).toMatchObject({ motor: "Kraken X60 (FOC)", gearing: "6.75", wheel: "0.0508 m" });
    expect(migrated.mass).toBe("60 kg");
    expect(migrated.swervePreset).toBeNull();
    expect(migrated.bumper.style).toBe("square");
  });

  it("starts a robot with no drivetrain method names", () => {
    expect(DEFAULT_ROBOT).not.toHaveProperty("driveSetup");
  });

  it("drops stored drivetrain method names, whole, partial or malformed, and keeps every other field", () => {
    const methods = { poseGetter: "getPose", poseSetter: "resetPose", speedsGetter: "getRobotRelativeSpeeds", velocityRunner: "driveRobotRelative" };
    const expected = migrateRobot({ ...structuredClone(DEFAULT_ROBOT), mass: "61 kg" });
    for (const driveSetup of [{ java: methods, python: methods, cpp: methods }, { java: { poseSetter: " resetPose() " } }, null, "drive", [], 7]) {
      const migrated = migrateRobot({ ...structuredClone(DEFAULT_ROBOT), mass: "61 kg", driveSetup });
      expect(migrated).not.toHaveProperty("driveSetup");
      expect(migrated).toEqual(expected);
      expect(migrateRobot(migrated as unknown as Record<string, unknown>)).toEqual(migrated);
    }
  });

  it("drops stored callable variables together with the drivetrain method names", () => {
    const legacy: Record<string, unknown> = { ...structuredClone(DEFAULT_ROBOT), codeBindings: { conductor: {
      java: { driveSubsystem: "", poseGetter: "poseSupplier", velocityRunner: "velocityConsumer" },
      python: { driveSubsystem: "", poseGetter: "pose_supplier", velocityRunner: "" },
      cpp: { poseGetter: "pose_supplier", velocityRunner: "", allianceSupplier: "", nowSSource: "",
        isScheduled: "", schedule: "", cancel: "", requirementPointers: [] },
    } } };
    const migrated = migrateRobot(legacy);
    expect(migrated).not.toHaveProperty("driveSetup");
    expect(migrated).not.toHaveProperty("codeBindings");
    expect(JSON.stringify(migrated)).not.toMatch(/poseSupplier|pose_supplier|velocityConsumer/);
    expect(migrateRobot(migrated as unknown as Record<string, unknown>)).toEqual(migrated);
  });

  it("hydrates a stored record that carries drivetrain method names without them and stores it without them", async () => {
    const driveSetup = {
      java: { poseGetter: "getPose", poseSetter: "resetPose", speedsGetter: "getRobotRelativeSpeeds", velocityRunner: "driveRobotRelative" },
      python: { poseGetter: "self.get_pose", poseSetter: " reset_pose ", speedsGetter: "get_robot_relative_speeds", velocityRunner: "drive_robot_relative" },
      cpp: { poseGetter: "GetPose()", poseSetter: "ResetPose", speedsGetter: "GetRobotRelativeSpeeds", velocityRunner: "DriveRobotRelative" },
    };
    localStorage.setItem(ROBOT_KEY, JSON.stringify({ ...structuredClone(DEFAULT_ROBOT), mass: "61 kg", driveSetup }));
    await useRobotStore.getState().hydrate();
    const config = useRobotStore.getState().config;
    expect(useRobotStore.getState().hadStoredConfig).toBe(true);
    expect(config).not.toHaveProperty("driveSetup");
    expect(config).toEqual(migrateRobot({ ...structuredClone(DEFAULT_ROBOT), mass: "61 kg" }));
    expect(JSON.parse(localStorage.getItem(ROBOT_KEY)!)).toEqual(config);
    useRobotStore.getState().setRobot({ mass: "62 kg" });
    expect(JSON.parse(localStorage.getItem(ROBOT_KEY)!)).not.toHaveProperty("driveSetup");
  });
});

describe("robot record v2 -> v3", () => {
  beforeEach(() => {
    localStorage.clear();
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: false, hadStoredConfig: false });
  });

  it("hydrates a v2 swerve record unchanged except for the default strafe efficiency and stores it as v3", async () => {
    const v2 = { ...structuredClone(DEFAULT_ROBOT), mass: "61 kg" } as unknown as Record<string, unknown>;
    delete v2.strafeEfficiency;
    localStorage.setItem(LEGACY_ROBOT_KEY, JSON.stringify(v2));
    await useRobotStore.getState().hydrate();
    const config = useRobotStore.getState().config;
    expect(useRobotStore.getState().hadStoredConfig).toBe(true);
    expect(config).toMatchObject({ ...v2, strafeEfficiency: "0.8" });
    expect(migrateRobot(config as unknown as Record<string, unknown>)).toEqual(config);
    expect(JSON.parse(localStorage.getItem(ROBOT_KEY)!)).toEqual(config);
    expect(JSON.parse(localStorage.getItem(LEGACY_ROBOT_KEY)!)).toEqual(v2);
  });

  it("keeps a v2 differential record a differential drive", async () => {
    const v2 = { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "differential", trackWidth: "25 in" } as unknown as Record<string, unknown>;
    delete v2.strafeEfficiency;
    localStorage.setItem(LEGACY_ROBOT_KEY, JSON.stringify(v2));
    await useRobotStore.getState().hydrate();
    expect(useRobotStore.getState().config).toMatchObject({ drivetrainType: "differential", trackWidth: "25 in", strafeEfficiency: "0.8" });
  });

  it("prefers the v3 record over the v2 record", async () => {
    localStorage.setItem(LEGACY_ROBOT_KEY, JSON.stringify({ ...DEFAULT_ROBOT, mass: "40 kg" }));
    localStorage.setItem(ROBOT_KEY, JSON.stringify({ ...DEFAULT_ROBOT, drivetrainType: "mecanum", strafeEfficiency: "0.65" }));
    await useRobotStore.getState().hydrate();
    expect(useRobotStore.getState().config).toMatchObject({ drivetrainType: "mecanum", strafeEfficiency: "0.65", mass: DEFAULT_ROBOT.mass });
  });

  it("migrates v2 records with mecanum wheel offsets unset and keeps a set flag", async () => {
    for (const drivetrainType of ["swerve", "differential"]) {
      const v2 = { ...structuredClone(DEFAULT_ROBOT), drivetrainType } as unknown as Record<string, unknown>;
      delete v2.strafeEfficiency;
      delete v2.mecanumWheelOffsets;
      expect(migrateRobot(v2)).toMatchObject({ drivetrainType, mecanumWheelOffsets: false, modules: DEFAULT_ROBOT.modules });
    }
    expect(migrateRobot({ frameLenM: 0.7 }).mecanumWheelOffsets).toBe(false);
    localStorage.setItem(ROBOT_KEY, JSON.stringify({ ...DEFAULT_ROBOT, drivetrainType: "mecanum", mecanumWheelOffsets: true }));
    await useRobotStore.getState().hydrate();
    expect(useRobotStore.getState().config.mecanumWheelOffsets).toBe(true);
  });

  it("reads an unknown drivetrain type as swerve", () => {
    expect(migrateRobot({ ...DEFAULT_ROBOT, drivetrainType: "hover" }).drivetrainType).toBe("swerve");
    expect(migrateRobot({ ...DEFAULT_ROBOT, drivetrainType: "mecanum" }).drivetrainType).toBe("mecanum");
  });
});
