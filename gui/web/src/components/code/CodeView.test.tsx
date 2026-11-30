import { measurement, quantityText } from "../../units/measurements";
import { useSettingsStore } from "../../features/settings/settingsStore";
import { codeValue, changeCode, selectCode, codeSelection } from "../../test/codeView";
import { selectOption } from "../../test/select";
import { beforeEach, describe, expect, it, vi } from "vitest";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { CodeView, type CodeViewProps } from "./CodeView";
import { tokenizeCode } from "../../code/codeSyntax";
import type { Lang } from "../../planner/types";

vi.mock("../../code/codeSyntax", async (original) => {
  const actual = await original<typeof import("../../code/codeSyntax")>();
  return { ...actual, tokenizeCode: vi.fn(actual.tokenizeCode) };
});

function props(overrides: Partial<CodeViewProps> = {}): CodeViewProps {
  return {
    lang: "java", onLang: vi.fn(), regions: [{ kind: "authored", text: "robot.run();" }],
    authored: "robot.run();", onAuthoredChange: vi.fn(), error: null, activeLines: null,
    revealLine: null, onCursorLine: vi.fn(), issues: [], onCopy: vi.fn(), onSave: vi.fn(), noun: "auto",
    ...overrides,
  };
}

const examples: { lang: Lang; scaffold: string; authored: string; comment: string; keyword: string }[] = [
  { lang: "java", scaffold: "\timport example.Robot;\n/* generated\n scaffold */\n", authored: "  if (ready) { robot.run(1.5); } // end\n\n", comment: "// end", keyword: "if" },
  { lang: "python", scaffold: "\tfrom robot import drive\n# generated scaffold\n", authored: "  if ready:\n\trobot.run(5 // 2) # end\n\n", comment: "# end", keyword: "if" },
  { lang: "cpp", scaffold: "\t#include <Robot.h>\n/* generated\n scaffold */\n", authored: "  constexpr auto distance = 1.5_m; // end\n\n", comment: "// end", keyword: "constexpr" },
];

describe("CodeView syntax rendering", () => {
  it.each(["invalid", "pending"])("holds the language with a keyboard-accessible reason while code is %s", (phase) => {
    const p = props();
    const { rerender } = render(<CodeView {...p} />);
    const language = screen.getByRole("combobox", { name: "language" });
    fireEvent.click(language);
    expect(screen.getByRole("listbox", { name: "language" })).toBeInTheDocument();
    rerender(<CodeView {...p} error={phase === "invalid" ? { line: 0, message: "Expected a command." } : null} pending={phase === "pending"} />);
    expect(screen.queryByRole("listbox", { name: "language" })).not.toBeInTheDocument();
    expect(language).toBeDisabled();
    expect(language).toHaveAccessibleDescription(/Java code before changing languages/);
    const group = screen.getByRole("group", { name: "Code language" });
    expect(group).toHaveAttribute("tabindex", "0");
    group.focus();
    expect(group).toHaveFocus();
    expect(group).toHaveAccessibleDescription(/Java code before changing languages/);
    fireEvent.keyDown(language, { key: "p" });
    fireEvent.click(language);
    expect(p.onLang).not.toHaveBeenCalled();
    rerender(<CodeView {...p} />);
    expect(language).toBeEnabled();
    expect(group).not.toHaveAttribute("tabindex");
    expect(language).not.toHaveAttribute("aria-describedby");
    selectOption(language, "python");
    expect(p.onLang).toHaveBeenCalledWith("python");
  });

  it("announces export validation changes and associates them with the editable text", () => {
    const p = props();
    const { container, rerender } = render(<CodeView {...p} />);
    const editor = screen.getByRole("textbox", { name: "auto code" });
    const liveRegions = [...container.querySelectorAll('[aria-live="polite"]')];
    rerender(<CodeView {...p} issues={[{ message: "Waypoint 1 is off the field (x = 85 m).", line: 0 }]} />);
    const warning = screen.getByTestId("export-warning");
    expect(warning.closest('[aria-live="polite"]')).not.toBeNull();
    expect(liveRegions).toContain(warning.closest('[aria-live="polite"]'));
    expect(editor).toHaveAttribute("aria-invalid", "true");
    expect(editor).toHaveAccessibleDescription(/Waypoint 1 is off the field \(x = 85 m\)/);
    rerender(<CodeView {...p} issues={[{ message: "Waypoint 2 is off the field (x = 90 m).", line: 1 }]} />);
    expect(editor).toHaveAccessibleDescription(/Waypoint 2 is off the field \(x = 90 m\)/);
    expect(warning.closest('[aria-live="polite"]')).toHaveTextContent("x = 90 m");
    rerender(<CodeView {...p} />);
    expect(editor).toHaveAttribute("aria-invalid", "false");
    expect(editor).toHaveAccessibleDescription("Press Escape then Tab to leave the code editor.");
    expect(liveRegions.some((region) => region.textContent?.includes("Code valid. Copy and Save file available."))).toBe(true);
  });

  it("associates and announces parse errors, then announces a successful repair", () => {
    const p = props();
    const { rerender } = render(<CodeView {...p} />);
    const editor = screen.getByRole("textbox", { name: "auto code" });
    rerender(<CodeView {...p} error={{ line: 2, message: "Expected a closing parenthesis." }} />);
    const error = screen.getByRole("alert");
    expect(error).toHaveAttribute("aria-live", "polite");
    expect(editor).toHaveAttribute("aria-invalid", "true");
    expect(editor).toHaveAccessibleDescription("Line 3: Expected a closing parenthesis. Press Escape then Tab to leave the code editor.");
    rerender(<CodeView {...p} />);
    expect(error).toHaveTextContent("Code valid. Copy and Save file available.");
    expect(editor).toHaveAccessibleDescription("Press Escape then Tab to leave the code editor.");
  });

  it.each([
    { overrides: { issues: [{ message: "Off-field waypoint." }] }, reason: "Off-field waypoint." },
    { overrides: { error: { line: 0, message: "Expected a closing parenthesis." } }, reason: "Expected a closing parenthesis." },
    { overrides: { pending: true }, reason: "Checking code…" },
    { overrides: { regions: null }, reason: "No generated code" },
  ])("exposes the disabled export reason to keyboard focus: $reason", ({ overrides, reason }) => {
    const p = props(overrides);
    render(<CodeView {...p} />);
    const controls = screen.getByRole("group", { name: "Code export unavailable" });
    expect(controls).toHaveAttribute("tabindex", "0");
    controls.focus();
    expect(controls).toHaveFocus();
    expect(controls).toHaveAccessibleDescription(expect.stringContaining(reason));
    for (const name of ["Copy", "Save file"]) {
      const button = screen.getByRole("button", { name });
      expect(button).toBeDisabled();
      expect(button).toHaveAccessibleDescription(expect.stringContaining(reason));
      fireEvent.click(button);
    }
    expect(p.onCopy).not.toHaveBeenCalled();
    expect(p.onSave).not.toHaveBeenCalled();
  });

  it("keeps the authored editor mounted when export generation fails", () => {
    const p = props();
    const { rerender } = render(<CodeView {...p} />);
    const editor = screen.getByRole("textbox", { name: "auto code" });
    rerender(<CodeView {...p} regions={null} issues={[{ message: "The path is off the field.", line: 0 }]} />);
    expect(screen.getByRole("textbox", { name: "auto code" })).toBe(editor);
    expect(codeValue(editor)).toBe(p.authored);
    changeCode(editor, "robot.stop();");
    expect(p.onAuthoredChange).toHaveBeenCalledWith("robot.stop();");
    expect(screen.getByTestId("gutter-error")).toHaveTextContent("1");
    for (const name of ["Copy", "Save file"]) {
      expect(screen.getByRole("button", { name })).toBeDisabled();
      expect(screen.getByRole("button", { name })).toHaveAttribute("title", "The path is off the field.");
    }
    rerender(<CodeView {...p} />);
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    expect(screen.getByRole("button", { name: "Copy" })).not.toHaveAttribute("title");
  });

  it("edits declaration names through the code buffer without a separate name field", () => {
    const p = props({ authored: 'Setlist myRoute = Setlist.named("Auto");' });
    render(<CodeView {...p} />);
    const editor = screen.getByRole("textbox", { name: "auto code" });
    const typed = 'Setlist My_Route = Setlist.named("Auto");';
    changeCode(editor, typed);
    expect(p.onAuthoredChange).toHaveBeenCalledWith(typed);
    expect(screen.queryByRole("textbox", { name: "Code name" })).not.toBeInTheDocument();
    expect(screen.queryByRole("button", { name: "Export options" })).not.toBeInTheDocument();
  });

  it("blocks export for invalid names reported by the code parser", () => {
    const p = props({ error: { line: 0, message: "Code name 'class' is reserved. Choose another name." } });
    const { rerender } = render(<CodeView {...p} />);
    expect(screen.getByRole("alert")).toHaveTextContent("Line 1: Code name 'class' is reserved");
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(screen.getByRole("button", { name: "Save file" })).toBeDisabled();
    rerender(<CodeView {...p} error={null} />);
    expect(screen.queryByRole("alert")).not.toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
  });

  it.each(examples)("preserves $lang scaffold and read-only source and export callbacks", async ({ lang, scaffold, authored, comment, keyword }) => {
    const original = scaffold + authored;
    const copy = vi.fn(), save = vi.fn();
    const { container } = render(<CodeView {...props({ lang, authored, readOnly: true,
      regions: [{ kind: "scaffold", text: scaffold }, { kind: "authored", text: authored }],
      onCopy: () => copy(original), onSave: () => save(original),
    })} />);
    const chain = container.querySelector(".cm-content")!;
    expect(container.querySelectorAll(".cm-content")).toHaveLength(1);
    expect(codeValue(chain)).toBe(authored);
    expect(chain).toBeVisible();
    fireEvent.click(screen.getByText("Full file"));
    const preview = (await screen.findByTestId("code-scaffold")).querySelector(".cm-content")!;
    expect(codeValue(preview)).toBe(original);
    expect(preview).toBeVisible();
    for (const block of [chain, preview]) expect(block).toHaveAttribute("data-language", lang);
    expect([...preview.querySelectorAll('[data-token-kind="comment"]')].map((span) => span.textContent)).toContain(comment);
    expect([...preview.querySelectorAll('[data-token-kind="bool"]')].map((span) => span.textContent)).toContain(keyword);
    if (lang === "python") expect(preview.querySelector('[data-token-kind="comment"]')?.textContent).not.toContain("//");
    expect(screen.queryByRole("textbox")).not.toBeInTheDocument();
    fireEvent.click(screen.getByRole("button", { name: "Copy" }));
    fireEvent.click(screen.getByRole("button", { name: "Save file" }));
    expect(copy).toHaveBeenCalledTimes(1);
    expect(copy).toHaveBeenCalledWith(original);
    expect(save).toHaveBeenCalledTimes(1);
    expect(save).toHaveBeenCalledWith(original);
  });

  it("keeps an invalid code name visible while the full file's export options open and close", () => {
    vi.useFakeTimers();
    render(<CodeView {...props({ error: { line: 0, message: "Code name must start with a letter." },
      regions: [{ kind: "scaffold", text: "import robot;\n" }, { kind: "authored", text: "robot.run();" }],
      includeReferences: { checked: true, onChange: vi.fn(), label: "Include referenced paths" } })} />);
    const toggle = () => { fireEvent.click(screen.getByText("Full file")); act(() => { vi.advanceTimersByTime(0); }); };
    toggle();
    expect(screen.getByRole("checkbox", { name: "Include referenced paths" })).toBeVisible();
    toggle();
    vi.useRealTimers();
    expect(screen.getByRole("alert")).toBeVisible();
    expect(screen.getByRole("alert")).toHaveTextContent(/Code name must/);
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(screen.queryByRole("textbox", { name: "Code name" })).not.toBeInTheDocument();
    expect(screen.getAllByRole("alert")).toHaveLength(1);
  });

  it("changes editor highlighting without remounting or rewriting the authored buffer", () => {
    const authored = "  value = 5 // 2\n\t# retained text\n";
    const p = props({ authored, regions: [{ kind: "authored", text: authored }] });
    const { container, rerender } = render(<CodeView {...p} />);
    const editor = screen.getByRole("textbox", { name: "auto code" }) as HTMLElement;
    editor.focus();
    selectCode(editor, 2, 7);
    for (const lang of ["python", "cpp", "java"] as const) {
      selectOption(screen.getByRole("combobox", { name: "language" }), lang);
      expect(p.onLang).toHaveBeenLastCalledWith(lang);
      rerender(<CodeView {...p} lang={lang} />);
      expect(screen.getByRole("textbox", { name: "auto code" })).toBe(editor);
      expect(codeValue(editor)).toBe(authored);
      expect(codeSelection(editor).from).toBe(2);
      expect(codeSelection(editor).to).toBe(7);
      expect(container.querySelector(".cm-content")).toHaveAttribute("data-language", lang);
      const comments = [...container.querySelectorAll('.cm-content [data-token-kind="comment"]')].map((span) => span.textContent);
      expect(comments).toEqual(lang === "python" ? ["# retained text"] : ["// 2"]);
    }
    expect(p.onAuthoredChange).not.toHaveBeenCalled();
    const edited = `${authored}\trobot.run();\n`;
    changeCode(editor, edited);
    expect(p.onAuthoredChange).toHaveBeenCalledTimes(1);
    expect(p.onAuthoredChange).toHaveBeenCalledWith(edited);
  });

  it("starts the editable chain at line one and keeps the complete file behind a disclosure", async () => {
    const scaffold = "import example.Robot;\n\n";
    const authored = "robot.run();\nrobot.stop();";
    const p = props({ authored, regions: [{ kind: "scaffold", text: scaffold }, { kind: "authored", text: authored }],
      activeLines: { from: 1, to: 1 }, error: { line: 1, message: "Expected a command." } });
    render(<CodeView {...p} />);
    const editor = screen.getByRole("textbox", { name: "auto code" }) as HTMLElement;
    editor.focus();
    selectCode(editor, 4, 8);
    const gutter = screen.getByTestId("code-authored").querySelector(".cm-lineNumbers");
    expect(gutter?.children[1]).toHaveTextContent(/^1$/);
    expect(screen.getByRole("alert")).toHaveTextContent(/^Line 2:/);
    expect(screen.queryByTestId("code-scaffold")).not.toBeInTheDocument();
    fireEvent.click(screen.getByText("Full file"));
    const preview = await screen.findByTestId("code-scaffold");
    expect(preview).toBeVisible();
    expect(codeValue(preview.querySelector(".cm-content"))).toBe(scaffold + authored);
    expect(screen.getByRole("textbox", { name: "auto code" })).toBe(editor);
    expect(codeSelection(editor).from).toBe(4);
    expect(codeSelection(editor).to).toBe(8);
    expect(p.onAuthoredChange).not.toHaveBeenCalled();
  });

  it("tokenizes the full file once, when its disclosure opens", async () => {
    const authored = "robot.run();";
    const regions = (n: number): CodeViewProps["regions"] =>
      [{ kind: "scaffold", text: `import example.Robot${n};\n` }, { kind: "authored", text: authored }];
    const fileOf = (n: number) => regions(n)!.map((region) => region.text).join("");
    const tokenizedFiles = () => [1, 2, 3].map((n) =>
      vi.mocked(tokenizeCode).mock.calls.filter(([source]) => source === fileOf(n)).length);
    vi.mocked(tokenizeCode).mockClear();
    const p = props({ authored, regions: regions(1) });
    const { rerender } = render(<CodeView {...p} />);
    rerender(<CodeView {...p} regions={regions(2)} />);
    rerender(<CodeView {...p} regions={regions(3)} />);
    expect(tokenizedFiles()).toEqual([0, 0, 0]);

    fireEvent.click(screen.getByText("Full file"));
    const preview = await screen.findByTestId("code-scaffold");
    expect(codeValue(preview.querySelector(".cm-content"))).toBe(fileOf(3));
    expect(tokenizedFiles()).toEqual([0, 0, 1]);
  });

  it("does not add file or export controls to a standalone chain", () => {
    render(<CodeView {...props()} />);
    expect(screen.queryByText("Full file")).not.toBeInTheDocument();
    expect(screen.queryByRole("button", { name: "Export options" })).not.toBeInTheDocument();
    expect(screen.getByRole("textbox", { name: "auto code" })).toBeVisible();
  });

  it("keeps reference export options in the full file, out of the editing surface until it opens", () => {
    vi.useFakeTimers();
    const onChange = vi.fn();
    render(<CodeView {...props({
      regions: [{ kind: "scaffold", text: "import robot;\n" }, { kind: "authored", text: "robot.run();" }],
      includeReferences: { checked: true, onChange, label: "Include referenced paths" },
      note: "Autos.java could not be read.",
    })} />);
    const toggle = () => { fireEvent.click(screen.getByText("Full file")); act(() => { vi.advanceTimersByTime(0); }); };
    expect(screen.queryByRole("button", { name: "Export options" })).not.toBeInTheDocument();
    expect(screen.queryByRole("checkbox")).not.toBeInTheDocument();
    expect(screen.queryByText("Autos.java could not be read.")).not.toBeInTheDocument();
    toggle();
    expect(screen.getByRole("checkbox", { name: "Include referenced paths" })).toBeChecked();
    expect(screen.getByText("Autos.java could not be read.")).toBeVisible();
    fireEvent.click(screen.getByRole("checkbox", { name: "Include referenced paths" }));
    expect(onChange).toHaveBeenCalledWith(false);
    toggle();
    expect(screen.queryByRole("checkbox")).not.toBeInTheDocument();
    vi.useRealTimers();
  });

  it("highlights explicitly marked diagnostic source while preserving messages and actions", () => {
    const error = Object.freeze({ line: 2, message: 'Expected `[](auto& state)`; keep "Intake" unchanged.' });
    const issue = Object.freeze({ message: "Declare `driveRequirement` before export.", path: "bindings.cpp.drive", action: "robot-config" as const });
    const onIssueAction = vi.fn();
    render(<CodeView {...props({ lang: "cpp", error, issues: [issue], onIssueAction })} />);
    const alert = screen.getByRole("alert");
    expect(alert.textContent).toBe('Line 3: Expected [](auto& state); keep "Intake" unchanged.');
    expect(alert.querySelector("code")?.textContent).toBe("[](auto& state)");
    expect(alert.querySelector("code")).toHaveAttribute("data-language", "cpp");
    const warning = screen.getByTestId("export-warning");
    expect(warning.querySelector("code")?.textContent).toBe("driveRequirement");
    expect(warning.querySelector("code")).toHaveAttribute("data-language", "cpp");
    fireEvent.click(screen.getByRole("button", { name: "Open Robot Config" }));
    expect(onIssueAction).toHaveBeenCalledWith("bindings.cpp.drive");
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(error.message).toBe('Expected `[](auto& state)`; keep "Intake" unchanged.');
    expect(issue.message).toBe("Declare `driveRequirement` before export.");
  });

  it("shows a failed save beside the export buttons until the next save succeeds", () => {
    const p = props({ copied: true, saveError: "Permission denied: code/Auto.java" });
    const { rerender } = render(<CodeView {...p} />);
    const alert = screen.getByRole("alert");
    expect(alert).toHaveTextContent("Permission denied: code/Auto.java");
    expect(alert).toHaveClass("cview__status--error");
    expect(screen.getByRole("status")).toHaveTextContent("Copied");
    expect(screen.getByRole("button", { name: "Save file" })).toBeEnabled();
    rerender(<CodeView {...p} saveError={null} />);
    expect(screen.queryByRole("alert")).not.toBeInTheDocument();
  });

  it("says where the code goes, under the bar of every view", () => {
    render(<CodeView {...props({ where: "Paste inside the class." })} />);
    const bar = document.querySelector(".cview__bar")!;
    expect(bar.nextElementSibling).toHaveTextContent("Paste inside the class.");
  });

  it("shows a read-only block with a title in place of the language picker, and Copy alone", () => {
    const copy = vi.fn();
    render(<CodeView lang="java" title="Imports" regions={[{ kind: "authored", text: "import a;" }]} authored="import a;" readOnly
      codeLabel="Required imports" copyLabel="Copy imports" onCopy={copy} />);
    expect(screen.queryByRole("combobox", { name: "language" })).not.toBeInTheDocument();
    expect(screen.queryByRole("button", { name: "Save file" })).not.toBeInTheDocument();
    expect(document.querySelector(".cview__title")).toHaveTextContent("Imports");
    expect(screen.getByLabelText("Required imports")).toHaveAttribute("aria-readonly", "true");
    expect(screen.queryByRole("textbox")).not.toBeInTheDocument();
    fireEvent.click(screen.getByRole("button", { name: "Copy imports" }));
    expect(copy).toHaveBeenCalledOnce();
  });

  it("keeps Copy off with a plain reason when the code is fine but not ready", () => {
    render(<CodeView {...props({ readOnly: true, unavailable: "Enter the three method names in step 1." })} />);
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(screen.getByRole("button", { name: "Copy" })).toHaveAttribute("title", "Enter the three method names in step 1.");
    expect(screen.getByText("Copy and Save file unavailable: Enter the three method names in step 1.")).toBeInTheDocument();
    expect(screen.queryByTestId("export-warning")).not.toBeInTheDocument();
  });

  it("shows an empty state in place of the code and turns the actions off", () => {
    const { container } = render(<CodeView {...props({ readOnly: true, empty: <p>No saved waypoints yet.</p> })} />);
    expect(screen.getByText("No saved waypoints yet.")).toBeInTheDocument();
    expect(container.querySelector(".cm-content")).toBeNull();
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(screen.getByRole("button", { name: "Save file" })).toBeDisabled();
  });
});

beforeEach(() => useSettingsStore.setState({ units: "m", angularUnit: "deg" }));


it("refreshes cached physical diagnostics when display units change", () => {
  render(<CodeView {...props({ issues: [{ message: quantityText`Waypoint 1 is off the field (x = ${measurement(25.4, "m")}).` }] })} />);
  expect(screen.getByTestId("export-warning")).toHaveTextContent("x = 25.4 m");
  act(() => useSettingsStore.setState({ units: "in" }));
  expect(screen.getByTestId("export-warning")).toHaveTextContent("x = 1000 in");
  expect(screen.getByRole("button", { name: "Copy" })).toHaveAttribute("title", "Waypoint 1 is off the field (x = 1000 in).");
});
