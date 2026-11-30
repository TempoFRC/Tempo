import { describe, expect, it } from "vitest";
import { trackPlainSource, type OwnedRange } from "../sync/plainSource";
import { anchorSlices, placeBlock, refindBlocks, usedNames } from "./blockPlacement";
import { blockSlots } from "../sync/sourceDestinations";

const range = (source: string, id: OwnedRange["id"], text: string, indent: string): OwnedRange => {
  const start = source.indexOf(text);
  return { id, start, end: start + text.length, indent, newline: "\n" };
};

describe("placing a block", () => {
  const container = "class RobotContainer {\n  private final Intake intake;\n\n  RobotContainer() {\n    intake = new Intake();\n    configureBindings();\n  }\n}\n";
  const body = "Composer score = Composer.startAt(0, 0, 0).run(intake.deploy());";

  it("refuses a spot before the statement that sets a name the block reads", () => {
    const plan = { kind: "autos" as const, lang: "java" as const, className: "RobotContainer", sections: [{ id: "autos-imports" as const, text: "" }, { id: "autos" as const, text: body }] };
    expect(() => placeBlock(container, plan, undefined, { region: "class", className: "RobotContainer", after: "" }))
      .toThrow("Can't go here: Tempo uses intake, and it isn't created yet. Choose another spot in Place.");
    const placed = placeBlock(container, plan, undefined, { region: "constructor", className: "RobotContainer", before: "" });
    expect(placed.contents).toContain("    configureBindings();\n    Composer score = Composer.startAt(0, 0, 0).run(intake.deploy());\n  }");
    expect(placed.slices.map((slice) => slice.id)).toEqual(["autos-imports", "autos"]);
  });

  it("removes a method of its own and the call to it when the block leaves that spot", () => {
    const plan = { kind: "autos" as const, lang: "java" as const, className: "RobotContainer", sections: [{ id: "autos-imports" as const, text: "" }, { id: "autos" as const, text: body }] };
    const inMethod = placeBlock(container, plan, undefined, { region: "method", className: "RobotContainer", method: "buildAutos" });
    expect(inMethod.contents).toBe("class RobotContainer {\n  private final Intake intake;\n\n  RobotContainer() {\n    intake = new Intake();\n    configureBindings();\n"
      + "    buildAutos();\n  }\n\n  private void buildAutos() {\n    Composer score = Composer.startAt(0, 0, 0).run(intake.deploy());\n  }\n}\n");
    const anchored = anchorSlices(inMethod.contents, "java", inMethod.slices, "RobotContainer");
    expect(anchored.find((slice) => slice.id === "autos")!.anchor).toEqual({ region: "method", className: "RobotContainer", method: "buildAutos" });
    const back = placeBlock(inMethod.contents, plan, anchored, { region: "constructor", className: "RobotContainer", before: "" });
    expect(back.contents).toBe("class RobotContainer {\n  private final Intake intake;\n\n  RobotContainer() {\n    intake = new Intake();\n    configureBindings();\n"
      + "    Composer score = Composer.startAt(0, 0, 0).run(intake.deploy());\n  }\n}\n");
    expect(back.slices.map((slice) => slice.id)).toEqual(["autos-imports", "autos"]);
  });

  it("tracks a method of its own exactly when the call splits a one-line constructor", () => {
    const plan = { kind: "autos" as const, lang: "java" as const, className: "A", sections: [{ id: "autos-imports" as const, text: "" }, { id: "autos" as const, text: "Composer a = Composer.startAt(0, 0, 0);" }] };
    for (const newline of ["\n", "\r\n"]) {
      const source = ["class A {", "  A() {}", "}", ""].join(newline);
      const placed = placeBlock(source, plan, undefined, { region: "method", className: "A", method: "buildAutos" });
      expect(placed.contents).toBe(["class A {", "  A() {", "    buildAutos();", "  }", "", "  private void buildAutos() {", "    Composer a = Composer.startAt(0, 0, 0);", "  }", "}", ""].join(newline));
      expect(placed.slices.find((slice) => slice.id === "autos")!.text).toBe(`    Composer a = Composer.startAt(0, 0, 0);${newline}`);
    }
  });

  it("leaves a method the team wrote when the block moves out of it", () => {
    const source = "class A {\n  A() {\n    first();\n  }\n\n  int valuable = 5; private void myAutos() {\n    Composer a = Composer.startAt(0, 0, 0);\n  }\n}\n";
    const block = "    Composer a = Composer.startAt(0, 0, 0);\n";
    const slices = anchorSlices(source, "java", trackPlainSource(source, "java", [{ id: "autos-imports", start: 0, end: 0, indent: "", newline: "\n" }, range(source, "autos", block, "    ")]).slices, "A");
    expect(slices[1].anchor).toMatchObject({ region: "method", method: "myAutos" });
    const plan = { kind: "autos" as const, lang: "java" as const, className: "A", sections: [{ id: "autos-imports" as const, text: "" }, { id: "autos" as const, text: block.trim() }] };
    const moved = placeBlock(source, plan, slices, { region: "constructor", className: "A", before: "" });
    expect(moved.contents).toContain("  int valuable = 5; private void myAutos() {\n  }\n");
  });

  it("keeps the call to buildAutos() when the method still holds the team's code", () => {
    const plan = { kind: "autos" as const, lang: "java" as const, className: "RobotContainer", sections: [{ id: "autos-imports" as const, text: "" }, { id: "autos" as const, text: body }] };
    const inMethod = placeBlock(container, plan, undefined, { region: "method", className: "RobotContainer", method: "buildAutos" });
    const edited = inMethod.contents.replace("run(intake.deploy());\n  }", "run(intake.deploy());\n    userSetup();\n  }");
    const anchored = anchorSlices(edited, "java", inMethod.slices, "RobotContainer");
    const moved = placeBlock(edited, plan, anchored, { region: "constructor", className: "RobotContainer", before: "" });
    expect(moved.contents).toContain("    buildAutos();\n");
    expect(moved.contents).toContain("  private void buildAutos() {\n    userSetup();\n  }");
  });

  it("refuses a Python move that would leave a compound statement empty", () => {
    const source = "class RobotContainer:\n    def __init__(self):\n        self.setup()\n        if enabled:\n            a = tempo.Composer.start_at(0, 0, 0)\n        self.other()\n";
    const block = "            a = tempo.Composer.start_at(0, 0, 0)\n";
    const slices = anchorSlices(source, "python", trackPlainSource(source, "python", [{ id: "autos-imports", start: 0, end: 0, indent: "", newline: "\n" }, range(source, "autos", block, "            ")]).slices, "RobotContainer");
    const plan = { kind: "autos" as const, lang: "python" as const, className: "RobotContainer", sections: [{ id: "autos-imports" as const, text: "" }, { id: "autos" as const, text: block.trim() }] };
    expect(() => placeBlock(source, plan, slices, { region: "constructor", className: "RobotContainer", before: "" }))
      .toThrow("Moving the block would leave \"if enabled:\" with nothing under it.");
  });

  it("refuses a field or method spot for a block reading a constructor local, and follows what called helpers set", () => {
    const local = "class A {\n  A() {\n    Intake intake = new Intake();\n    setup();\n  }\n\n  private Shooter shooter;\n\n  void setup() {\n    level();\n  }\n\n  void level() {\n    shooter = new Shooter();\n  }\n}\n";
    const slots = blockSlots(local, "java", { className: "A", members: true, method: "buildAutos", uses: ["intake"] });
    expect(slots.filter((slot) => slot.anchor.region !== "constructor").map((slot) => slot.invalid))
      .toEqual(Array(3).fill("Can't go here: Tempo uses intake, which only the constructor can see"));
    const shooter = blockSlots(local, "java", { className: "A", uses: ["shooter"] });
    expect(shooter.map((slot) => slot.invalid ?? null)).toEqual([
      "Can't go here: Tempo uses shooter, and it isn't created yet", "Can't go here: Tempo uses shooter, and it isn't created yet", null]);
  });

  it("finds a block tracked from a line's start only from a line's start, and lets a docstring-only method be", () => {
    const source = "class RobotContainer:\n    def __init__(self):\n        self.score = tempo.Composer.start_at(0, 0, 0)\n        self.after()\n\n    def hook(self):\n        \"\"\"Override in subclasses.\"\"\"\n";
    const block = "        self.score = tempo.Composer.start_at(0, 0, 0)\n";
    const slices = anchorSlices(source, "python", trackPlainSource(source, "python", [{ id: "autos-imports", start: 0, end: 0, indent: "", newline: "\n" }, range(source, "autos", block, "        ")]).slices, "RobotContainer");
    const moved = source.replace(`${block}        self.after()\n`, `        self.first()\n        if enabled:\n    ${block}        self.after2()\n`);
    const found = refindBlocks(moved, "python", slices, "RobotContainer")!;
    expect(found.slices.find((slice) => slice.id === "autos")!.text).toBe(`    ${block}`);
    const plan = { kind: "autos" as const, lang: "python" as const, className: "RobotContainer", sections: [{ id: "autos-imports" as const, text: "" }, { id: "autos" as const, text: block.trim() }] };
    expect(() => placeBlock(moved, plan, found.slices, { region: "constructor", className: "RobotContainer", before: "" })).toThrow("nothing under it");
    const fresh = "class RobotContainer:\n    def __init__(self):\n        self.first()\n\n    def hook(self):\n        \"\"\"Override in subclasses.\"\"\"\n";
    expect(placeBlock(fresh, plan, undefined, { region: "constructor", className: "RobotContainer", before: "" }).contents).toContain(`        self.first()\n${block}`);
  });

  it("counts what a constructor named by this(...) assigns, after the fields", () => {
    const source = "class A {\n  Intake intake;\n\n  A() {\n    this(0);\n    first();\n  }\n\n  A(int x) {\n    intake = new Intake();\n  }\n}\n";
    const slots = blockSlots(source, "java", { className: "A", members: true, uses: ["intake"] });
    expect(slots.map((slot) => [slot.anchor.region, slot.invalid ? "invalid" : "valid"])).toEqual([
      ["class", "invalid"], ["constructor", "valid"], ["constructor", "valid"], ["class", "invalid"]]);
  });

  it("puts the end of a constructor right before a return sharing its line", () => {
    const plan = { kind: "autos" as const, lang: "java" as const, className: "A", sections: [{ id: "autos-imports" as const, text: "" }, { id: "autos" as const, text: "int x = 1;" }] };
    const placed = placeBlock("class A {\n  A() {\n    ready(); return;\n  }\n}\n", plan, undefined, { region: "constructor", className: "A", before: "" });
    expect(placed.contents).toBe("class A {\n  A() {\n    ready();\n    int x = 1;\n    return;\n  }\n}\n");
  });

  it("finds the block again by its text when indentation and blank lines around it changed", () => {
    const source = "class A {\n  A() {\n    first();\n    int x = 1;\n    int y = 2;\n  }\n}\n";
    const slices = anchorSlices(source, "java", trackPlainSource(source, "java", [range(source, "autos", "    int x = 1;\n    int y = 2;\n", "    ")]).slices, "A");
    const edited = "class A {\n  A() {\n    zero();\n    if (ready) {\n        int x = 1;\n\n        int y = 2;\n    }\n  }\n}\n";
    const found = refindBlocks(edited, "java", slices, "A")!;
    expect(found.moved).toEqual(["autos"]);
    expect(found.slices[0].text).toBe("        int x = 1;\n\n        int y = 2;\n");
    expect(found.slices[0].indent).toBe("        ");
  });

  it("reads the names a block uses that it doesn't set itself", () => {
    expect(usedNames("Composer a = Composer.startAt(0, 0, 0);\nSetlist b = Setlist.named(\"b\").drive(a).run(intake.deploy());", "java"))
      .toEqual(["Composer", "Setlist", "intake"]);
    expect(usedNames("self.a = tempo.Composer.start_at(0, 0, 0)\nb = Setlist.named('b').drive(self.a).run(self.shooter.spin_up())", "python"))
      .toEqual(["tempo", "Setlist", "shooter"]);
  });
});
