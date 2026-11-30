import { useState } from "react";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { EditorView, keymap } from "@codemirror/view";
import { redo, undo } from "@codemirror/commands";
import { afterEach, describe, expect, it, vi } from "vitest";
import { SourceEditor, hangingColumns } from "./SourceEditor";
import { CodeWidthContext } from "./CodeWidthContext";
import { changeCode, codeSelection, codeValue, selectCode } from "../../test/codeView";
import { useKeybindStore } from "../../features/keybinds/keybindStore";
import { parseChord } from "../../features/keybinds/chord";

afterEach(() => { act(() => useKeybindStore.setState({ overrides: {} })); });

function Harness({ initial }: { initial: string }) {
  const [value, setValue] = useState(initial);
  return <SourceEditor value={value} language="java" onChange={setValue} ariaLabel="Source" autoHeight />;
}

describe("source layout and editing", () => {
  it("keeps read-only source unchanged for every registered keymap entry", () => {
    const value = "first()\n    second()\nthird();";
    const onChange = vi.fn();
    render(<SourceEditor value={value} onChange={onChange} ariaLabel="Source" readOnly />);
    const editor = screen.getByRole("region", { name: "Source" });
    const view = EditorView.findFromDOM(editor)!;
    act(() => view.focus());
    selectCode(editor, 0, value.length);
    fireEvent.keyDown(editor, { key: "Enter", code: "Enter" });
    expect(codeValue(editor)).toBe(value);
    const bindings = view.state.facet(keymap).flat();
    expect(bindings.length).toBeGreaterThan(0);
    for (const binding of bindings) {
      const commands = [binding.run, binding.shift,
        binding.any && ((target: EditorView) => binding.any!(target, new KeyboardEvent("keydown", { key: binding.key ?? "x" })))];
      for (const command of commands) {
        if (!command) continue;
        for (const [from, to] of [[7, 7], [0, value.length]]) {
          selectCode(editor, from, to);
          act(() => { command(view); });
          expect(codeValue(editor), `${binding.key ?? binding.mac ?? "any"}: ${command.name}`).toBe(value);
        }
      }
    }
    act(() => useKeybindStore.getState().setChord("code.comment", 0, parseChord("Ctrl+Shift+k")));
    selectCode(editor, 0, value.length);
    fireEvent.keyDown(editor, { key: "K", code: "KeyK", keyCode: 75, ctrlKey: true, shiftKey: true });
    expect(codeValue(editor)).toBe(value);
    expect(onChange).not.toHaveBeenCalled();
  });

  it("blocks read-only edits even with filtering disabled and allows controlled source refreshes", () => {
    const onChange = vi.fn();
    const { rerender } = render(<SourceEditor value="original" onChange={onChange} ariaLabel="Source" readOnly />);
    const editor = screen.getByRole("region", { name: "Source" });
    act(() => EditorView.findFromDOM(editor)!.dispatch({ changes: { from: 0, to: 8, insert: "edited" }, filter: false }));
    expect(codeValue(editor)).toBe("original");
    rerender(<SourceEditor value="regenerated" onChange={onChange} ariaLabel="Source" readOnly />);
    expect(codeValue(editor)).toBe("regenerated");
    expect(onChange).not.toHaveBeenCalled();
    rerender(<SourceEditor value="regenerated" onChange={onChange} ariaLabel="Source" />);
    changeCode(editor, "editable");
    expect(codeValue(editor)).toBe("editable");
    expect(onChange).toHaveBeenCalledWith("editable");
    rerender(<SourceEditor value="editable" onChange={onChange} ariaLabel="Source" readOnly />);
    act(() => { undo(EditorView.findFromDOM(editor)!); });
    expect(codeValue(editor)).toBe("editable");
  });

  it.each([
    ["Ctrl+Shift+k", { key: "K", code: "KeyK", keyCode: 75, ctrlKey: true, shiftKey: true }],
    ["Ctrl+Enter", { key: "Enter", code: "Enter", keyCode: 13, ctrlKey: true }],
    ["Ctrl+]", { key: "]", code: "BracketRight", keyCode: 221, ctrlKey: true }],
  ])("gives the configured %s comment shortcut precedence over CodeMirror defaults", (chord, event) => {
    render(<Harness initial={"first()\n    second();"} />);
    const editor = screen.getByRole("textbox", { name: "Source" });
    act(() => editor.focus());
    act(() => useKeybindStore.getState().setChord("code.comment", 0, parseChord(chord)));
    selectCode(editor, 0, codeValue(editor).length);
    fireEvent.keyDown(editor, event);
    expect(codeValue(editor)).toBe("// first()\n    // second();");
    fireEvent.keyDown(editor, event);
    expect(codeValue(editor)).toBe("first()\n    second();");
  });

  it.each([[".to(1, 2)", 2], ["    .to(1, 2)", 6], ["\t.to(1, 2)", 4], [" \t\t.to(1, 2)", 6], ["        .to(1, 2)", 10]] as const)(
    "hangs %j at column %i without changing the source", (source, columns) => {
      render(<Harness initial={source} />);
      expect(hangingColumns(source)).toBe(columns);
      const editor = screen.getByRole("textbox", { name: "Source" });
      expect(codeValue(editor)).toBe(source);
      expect(editor.firstElementChild).toHaveStyle({ "--hanging-indent": `${columns}ch` });
    });

  it("keeps strings and identifiers in intact spans, including escaped quotes and spaces", () => {
    const source = 'Setlist aLongIdentifier = Setlist.named("New \\"Auto\\" name")\n\t.drive(aLongIdentifier);';
    render(<Harness initial={source} />);
    const editor = screen.getByRole("textbox", { name: "Source" });
    expect(codeValue(editor)).toBe(source);
    expect(editor.querySelector('[data-token-kind="string"]')).toHaveClass("source-editor__token");
    expect(editor.querySelector('[data-token-kind="string"]')?.textContent).toBe('"New \\"Auto\\" name"');
    expect([...editor.querySelectorAll('[data-token-kind="identifier"]')].map((span) => span.textContent)).toContain("aLongIdentifier");
  });

  it.each(["    ", "\t", " \t  "])("preserves %j indentation on Enter and supports source undo/redo", (indent) => {
    const initial = `${indent}.to(1, 2)`;
    render(<Harness initial={initial} />);
    const editor = screen.getByRole("textbox", { name: "Source" });
    selectCode(editor, initial.length, initial.length);
    fireEvent.keyDown(editor, { key: "Enter", code: "Enter" });
    expect(codeValue(editor)).toBe(`${initial}\n${indent}`);
    act(() => { undo(EditorView.findFromDOM(editor)!); });
    expect(codeValue(editor)).toBe(initial);
    act(() => { redo(EditorView.findFromDOM(editor)!); });
    expect(codeValue(editor)).toBe(`${initial}\n${indent}`);
  });

  it("normalizes CRLF input without losing tabs, blank lines or the final statement", () => {
    const initial = 'Setlist auto = Setlist.named("New Auto")\r\n\t.drive(path)\r\n\t.wait(Seconds.of(1));\r\n\r\n';
    render(<Harness initial="" />);
    const editor = screen.getByRole("textbox", { name: "Source" });
    changeCode(editor, initial);
    expect(codeValue(editor)).toBe(initial.replaceAll("\r\n", "\n"));
  });

  it("keeps backward selections and the editor instance across language and validation updates", () => {
    const value = "    .drive(path)\n    .wait(Seconds.of(1));";
    const onChange = vi.fn();
    const { rerender } = render(<SourceEditor value={value} onChange={onChange} ariaLabel="Source" language="java" />);
    const editor = screen.getByRole("textbox", { name: "Source" });
    act(() => editor.focus());
    selectCode(editor, 4, 14, "backward");
    rerender(<SourceEditor value={value} onChange={onChange} ariaLabel="Source" language="cpp" errorLine={1} />);
    expect(screen.getByRole("textbox", { name: "Source" })).toBe(editor);
    expect(editor).toHaveFocus();
    expect(codeSelection(editor)).toMatchObject({ anchor: 14, head: 4 });
    expect(codeValue(editor)).toBe(value);
    expect(onChange).not.toHaveBeenCalled();
    expect(screen.getByTestId("gutter-error")).toHaveTextContent("2");
  });
});

describe("sidebar width", () => {
  it("measures read-only source only when it asks to fit the sidebar", () => {
    const sizing = { panelRef: { current: document.createElement("aside") }, measure: vi.fn() };
    const show = (fitWidth: boolean) => render(<CodeWidthContext.Provider value={sizing}>
      <SourceEditor value="import robot;" language="java" ariaLabel="Source" readOnly fitWidth={fitWidth} onChange={() => {}} />
    </CodeWidthContext.Provider>);
    const plain = show(false);
    expect(plain.container.querySelector(".code-editor__measure")).toBeNull();
    plain.unmount();
    const fitted = show(true);
    expect(fitted.container.querySelector(".code-editor__measure")).toHaveTextContent("import robot;");
    expect(fitted.container.querySelector(".cm-content")).toHaveAttribute("aria-readonly", "true");
  });
});
