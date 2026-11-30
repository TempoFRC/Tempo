import { expect, it } from "vitest";
import { commandMembers, markJavaCommand, spotCommands, spottedReference } from "./spottedCommands";

const container = `package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import com.tempo.*;

public class RobotContainer {
  private final Intake intake = new Intake();
  /** spins the shooter up. */
  private final Command spinUp = Commands.runOnce(() -> {});
  @TempoCommand private final Command feed = Commands.none();
  @SuppressWarnings("unused")
  public Command score() { return Commands.none(); }
  public Command aim(double angle) { return Commands.none(); }

  public RobotContainer() {
    Command local = Commands.none();
    configureBindings();
  }

  public final Setlist twoPiece = Setlist.named("Two piece").then(Step.drive(hubRun).run(spinUp)).then(score()).then(feed);
}
`;

it("finds the class's command fields and no-argument command methods, with their lines and marks", () => {
  expect(commandMembers(container, "java").map(({ name, call, line, marked }) => ({ name, call, line, marked }))).toEqual([
    { name: "spinUp", call: false, line: 9, marked: false },
    { name: "feed", call: false, line: 10, marked: true },
    { name: "score", call: true, line: 11, marked: false },
  ]);
});

it("spots the members Tempo's block uses, and where it first uses them", () => {
  const start = container.indexOf("  public final Setlist");
  const spotted = spotCommands(container, "java", { start, end: container.indexOf("\n}", start) });
  expect(spotted.map((entry) => [spottedReference(entry), entry.usedLine])).toEqual([["spinUp", 20], ["feed", 20], ["score()", 20]]);
  expect(spotCommands(container, "java", { start: 0, end: 10 })).toEqual([]);
});

it("finds C++ CommandPtr factories and Python command functions", () => {
  const cpp = "frc2::CommandPtr RobotContainer::SpinUp() {\n  return frc2::cmd::None();\n}\nTEMPO_COMMAND frc2::CommandPtr Feed();\n";
  expect(commandMembers(cpp, "cpp").map(({ name, marked, line }) => ({ name, marked, line })))
    .toEqual([{ name: "SpinUp", marked: false, line: 1 }, { name: "Feed", marked: true, line: 4 }]);
  const python = "def spin_up() -> commands2.Command:\n    pass\n\nfeed: Command = commands2.cmd.none()\n";
  expect(commandMembers(python, "python").map(({ name, call }) => ({ name, call }))).toEqual([{ name: "spin_up", call: true }, { name: "feed", call: false }]);
});

it("marks a field @TempoCommand where its declaration starts and imports the annotation once", () => {
  const marked = markJavaCommand(container, "spinUp");
  expect(marked).toContain("  /** spins the shooter up. */\n  @TempoCommand private final Command spinUp = ");
  expect(marked).toContain("package frc.robot;\n\nimport com.tempo.TempoCommand;\nimport edu.wpi.first.wpilibj2.command.Command;");
  const again = markJavaCommand(marked, "score");
  expect(again.match(/import com\.tempo\.TempoCommand;/g)).toHaveLength(1);
  expect(again).toContain('  @TempoCommand @SuppressWarnings("unused")\n  public Command score()');
  expect(() => markJavaCommand(container, "feed")).toThrow(/already marked/);
  expect(() => markJavaCommand(container, "intake")).toThrow(/no longer a command/);
  expect(markJavaCommand(container.replace(/\n/g, "\r\n"), "spinUp")).toBe(marked.replace(/\n/g, "\r\n"));
});

it("keeps an annotation's braces inside its parentheses, and qualifies the mark when another TempoCommand is imported", () => {
  const braces = container.replace('@SuppressWarnings("unused")', '@SuppressWarnings({"unused", "rawtypes"})');
  expect(markJavaCommand(braces, "score")).toContain('  @TempoCommand @SuppressWarnings({"unused", "rawtypes"})\n  public Command score()');
  const clash = container.replace("import com.tempo.*;", "import com.tempo.*;\nimport com.tempo.wpi.TempoCommand;");
  const marked = markJavaCommand(clash, "spinUp");
  expect(marked).toContain("@com.tempo.TempoCommand private final Command spinUp");
  expect(marked).not.toContain("import com.tempo.TempoCommand;");
});

it("spots commands in a CRLF file at the offsets the block was found at", () => {
  const crlf = container.replace(/\n/g, "\r\n");
  const start = crlf.indexOf("  public final Setlist");
  expect(spotCommands(crlf, "java", { start, end: crlf.indexOf("\r\n}", start) }).map(spottedReference)).toEqual(["spinUp", "feed", "score()"]);
});
