import { describe, expect, it } from "vitest";
import { anchorAt, assignedNames, blockSlots, insertAtSlot, referencedNames, sameSpot, slotOf } from "./sourceDestinations";

const CONTAINER = `package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;

public class RobotContainer {
  private final Drivetrain drive = new Drivetrain();
  private final Intake intake;

  public RobotContainer() {
    intake = new Intake();
    configureBindings();
  }

  private void configureBindings() {
    drive.setDefaultCommand(drive.teleop());
  }
}
`;

const DRIVETRAIN = `package frc.robot;

public class Drivetrain {
  private final SwerveDrivePoseEstimator poseEstimator;

  public Drivetrain() {
    super();
    configureModules();
    poseEstimator = new SwerveDrivePoseEstimator(kinematics, gyro.getRotation2d(), positions(), new Pose2d());
  }

  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }
}
`;

describe("block slots", () => {
  it("names each spot in a Java RobotContainer by the code around it", () => {
    const slots = blockSlots(CONTAINER, "java", { className: "RobotContainer", members: true, method: "buildAutos", uses: ["drive"] });
    expect(slots.map((slot) => slot.label)).toEqual([
      "As fields at the top of the class",
      "Start of the constructor, before intake = new Intake()",
      "In the constructor, after intake = new Intake()",
      "End of the constructor, after configureBindings()",
      "As fields at the end of the class",
      "A new method, buildAutos(), called at the end of the constructor",
    ]);
    // drive is a field set before the constructor runs, so every spot after it is valid; the top of the class is not.
    expect(slots[0].invalid).toBe("Can't go here: Tempo uses drive, and it isn't created yet");
    expect(slots.slice(1).every((slot) => !slot.invalid)).toBe(true);
  });

  it("refuses spots before the statement that creates what a called method reads", () => {
    const slots = blockSlots(DRIVETRAIN, "java", { className: "Drivetrain", uses: ["getPose", "resetPose"] });
    expect(slots.map((slot) => [slot.label, slot.invalid ?? null])).toEqual([
      ["Start of the constructor, before configureModules()", "Can't go here: Tempo reads getPose(), and poseEstimator isn't created yet"],
      ["In the constructor, after configureModules()", "Can't go here: Tempo reads getPose(), and poseEstimator isn't created yet"],
      ["End of the constructor, after poseEstimator = new SwerveDrivePoseEsti…", null],
    ]);
  });

  it("lists __init__ spots after super().__init__() and a docstring", () => {
    const source = `class RobotContainer:\n    def __init__(self):\n        """Builds the robot."""\n        super().__init__()\n        self.drive = Drivetrain()\n        self.configure_bindings()\n`;
    const slots = blockSlots(source, "python", { className: "RobotContainer", uses: ["drive"] });
    expect(slots.map((slot) => [slot.label, slot.invalid ?? null])).toEqual([
      ["Start of __init__, before self.drive = Drivetrain()", "Can't go here: Tempo uses drive, and it isn't created yet"],
      ["In __init__, after self.drive = Drivetrain()", null],
      ["End of __init__, after self.configure_bindings()", null],
    ]);
    const end = slots[2];
    expect(source.slice(end.offset)).toBe("");
  });

  it("lists C++ constructor spots in a .cpp file and keeps them before a trailing return", () => {
    const source = `#include "RobotContainer.h"\n\nRobotContainer::RobotContainer() {\n  m_drive.Init();\n  ConfigureBindings();\n  return;\n}\n`;
    const slots = blockSlots(source, "cpp", { className: "RobotContainer" });
    expect(slots.map((slot) => slot.label)).toEqual([
      "Start of the constructor, before m_drive.Init()",
      "In the constructor, after m_drive.Init()",
      "End of the constructor, after ConfigureBindings()",
    ]);
    expect(source.slice(slots[2].offset).startsWith("  return;")).toBe(true);
  });

  it("finds the slot an anchor names after the code around it moves", () => {
    const slots = blockSlots(CONTAINER, "java", { className: "RobotContainer", members: true });
    const end = slots.find((slot) => slot.label.startsWith("End of the constructor"))!;
    const moved = CONTAINER.replace("    intake = new Intake();\n", "").replace("  private final Intake intake;\n", "  private final Intake intake = new Intake();\n");
    const after = blockSlots(moved, "java", { className: "RobotContainer", members: true });
    expect(slotOf(after, end.anchor)?.label).toBe("End of the constructor, after configureBindings()");
    expect(sameSpot(slotOf(after, end.anchor)!.anchor, end.anchor)).toBe(true);
  });

  it("tells where a block sits from the file with the block blanked", () => {
    const block = "    Composer route = Composer.startAt(0, 0, 0);\n";
    const source = CONTAINER.replace("    configureBindings();\n", `    configureBindings();\n${block}`);
    const start = source.indexOf(block), end = start + block.length;
    const blanked = source.slice(0, start) + block.replace(/[^\n]/g, " ") + source.slice(end);
    expect(anchorAt(blanked, "java", start, end, { className: "RobotContainer" })).toMatchObject({ region: "constructor", before: "" });
    const fields = "  public final Composer route = Composer.startAt(0, 0, 0);\n";
    const withFields = CONTAINER.replace(/}\n$/, `${fields}}\n`);
    const at = withFields.indexOf(fields);
    const blankedFields = withFields.slice(0, at) + fields.replace(/[^\n]/g, " ") + withFields.slice(at + fields.length);
    expect(anchorAt(blankedFields, "java", at, at + fields.length, { className: "RobotContainer" })).toMatchObject({ region: "class", before: "" });
  });

  it("inserts at a spot on its own lines, splitting a one-line body", () => {
    const source = "class A {\n  A() {}\n}\n";
    const slots = blockSlots(source, "java", { className: "A" });
    const inserted = insertAtSlot(source, "java", slots[0].offset, "    ", "int x = 1;");
    expect(inserted.contents).toBe("class A {\n  A() {\n    int x = 1;\n  }\n}\n");
    expect(inserted.contents.slice(inserted.start, inserted.end)).toBe("    int x = 1;\n");
  });

  it("reads names a block uses and names a statement sets", () => {
    expect([...referencedNames("Tempo.configure(this::getPose, drive.speeds, self.intake, this)")]).toEqual(["Tempo", "getPose", "drive", "intake"]);
    expect([...assignedNames("private final Intake intake;")]).toEqual(["intake"]);
    expect([...assignedNames("this.poseEstimator = new Estimator()")]).toEqual(["poseEstimator"]);
    expect([...assignedNames("self.drive: Drivetrain = Drivetrain()")]).toEqual(["drive"]);
    expect([...assignedNames("configureBindings();")]).toEqual([]);
    expect([...assignedNames("return estimator(x);")]).toEqual([]);
    expect([...assignedNames("self.drive, self.intake = Drive(), Intake()")].sort()).toEqual(["drive", "intake"]);
    expect([...assignedNames("delay += 5;")]).toEqual(["delay"]);
    expect([...assignedNames("if (a <= b && c != d) run();")]).toEqual([]);
  });

  it("follows a call made through the class's own name", () => {
    const source = "class A {\n  static Intake intake;\n\n  A() {\n    intake = new Intake();\n  }\n\n  static Command deploy() {\n    return intake.deploy();\n  }\n}\n";
    const slots = blockSlots(source, "java", { className: "A", members: true, uses: [...referencedNames("A.deploy()", "A")] });
    expect(slots.map((slot) => slot.invalid ? "invalid" : "valid")).toEqual(["invalid", "invalid", "valid", "invalid"]);
  });

  it("counts increments, and follows a method called through a helper object", () => {
    expect([...assignedNames("count++;")]).toEqual(["count"]);
    expect([...assignedNames("--this.left;")]).toEqual(["left"]);
    const source = "class A {\n  private final Helper helper = new Helper();\n  private Intake intake;\n\n  A() {\n    intake = new Intake();\n  }\n\n  class Helper {\n    Command deploy() {\n      return intake.deploy();\n    }\n  }\n}\n";
    const slots = blockSlots(source, "java", { className: "A", uses: ["helper"], calls: ["deploy"] });
    expect(slots.map((slot) => slot.invalid ? "invalid" : "valid")).toEqual(["invalid", "valid"]);
  });

  it("doesn't take a method called on another object for a field of the same name", () => {
    const source = "class A {\n  private final Drivetrain drive = new Drivetrain();\n\n  A() {\n    first();\n  }\n}\n";
    const slots = blockSlots(source, "java", { className: "A", members: true, uses: ["Setlist"], calls: ["named", "drive"] });
    expect(slots.every((slot) => !slot.invalid)).toBe(true);
  });

  it("counts an assignment made through the class's own name", () => {
    const source = "class A {\n  private static Intake intake;\n\n  A() {\n    A.intake = new Intake();\n    first();\n  }\n}\n";
    const slots = blockSlots(source, "java", { className: "A", uses: ["intake"] });
    expect(slots.map((slot) => slot.invalid ? "invalid" : "valid")).toEqual(["invalid", "valid", "valid"]);
  });

  it("follows every overload of a method the block calls", () => {
    const source = "class A {\n  private Intake intake;\n\n  A() {\n    prepare();\n    intake = new Intake();\n  }\n\n  Command deploy(int x) {\n    return null;\n  }\n\n  Command deploy() {\n    return intake.deploy();\n  }\n}\n";
    const slots = blockSlots(source, "java", { className: "A", uses: ["deploy"] });
    expect(slots.map((slot) => slot.invalid ?? null)).toEqual([
      "Can't go here: Tempo reads deploy(), and intake isn't created yet", "Can't go here: Tempo reads deploy(), and intake isn't created yet", null]);
  });
});
