import { useState } from "react";
import { render, screen, fireEvent } from "@testing-library/react";
import { CodeEditor } from "./CodeEditor";
import type { SyntaxLanguage } from "./SyntaxCode";
import { toggleLineComments } from "./commentLines";
import { codeValue } from "../../test/codeView";

/** types characters one at a time through the real key path, as a person does. */
function typeText(ta: HTMLTextAreaElement, text: string): void {
  for (const ch of text) {
    const handled = !fireEvent.keyDown(ta, { key: ch });
    if (handled) continue;
    const s = ta.selectionStart, e = ta.selectionEnd;
    const next = `${ta.value.slice(0, s)}${ch}${ta.value.slice(e)}`;
    fireEvent.change(ta, { target: { value: next, selectionStart: s + 1, selectionEnd: s + 1 } });
    ta.setSelectionRange(s + 1, s + 1);
  }
}

function Harness({ initial = "", language, softWrap }: { initial?: string; language?: SyntaxLanguage; softWrap?: boolean }) {
  const [value, setValue] = useState(initial);
  return <CodeEditor ariaLabel="code" value={value} onChange={setValue} language={language} softWrap={softWrap} />;
}

test.each([[false, false], [false, true], [true, false], [true, true]])("Escape releases the next Tab without editing code (wrap: %s, backward: %s)", (softWrap, shiftKey) => {
  render(<Harness initial="value" softWrap={softWrap} />);
  const input = screen.getByLabelText("code");
  const value = () => input instanceof HTMLTextAreaElement ? input.value : codeValue(input);
  expect(input).toHaveAccessibleDescription("Press Escape then Tab to leave the code editor.");
  expect(fireEvent.keyDown(input, { key: "Escape", code: "Escape", keyCode: 27 })).toBe(false);
  expect(fireEvent.keyDown(input, { key: "Tab", code: "Tab", keyCode: 9, shiftKey })).toBe(true);
  expect(value()).toBe("value");
  expect(fireEvent.keyDown(input, { key: "Tab", code: "Tab", keyCode: 9 })).toBe(false);
  expect(value()).not.toBe("value");
});

test("a quoted string types as itself, not as a pile of quotes", () => {
  render(<Harness />);
  const ta = screen.getByLabelText("code") as HTMLTextAreaElement;
  // the closing quote steps over the auto-inserted one; it does not open a new pair.
  typeText(ta, 'id = "hub"');
  expect(ta.value).toBe('id = "hub"');
});

test("brackets close once and step over", () => {
  render(<Harness />);
  const ta = screen.getByLabelText("code") as HTMLTextAreaElement;
  typeText(ta, "minM = [1.0, 2.0]");
  expect(ta.value).toBe("minM = [1.0, 2.0]");
});

test("a table header survives its own brackets", () => {
  render(<Harness />);
  const ta = screen.getByLabelText("code") as HTMLTextAreaElement;
  typeText(ta, "[[obstacles]]");
  expect(ta.value).toBe("[[obstacles]]");
});

test("Ctrl+/ toggles selected TOML lines without consuming the selection", () => {
  const initial = '[[obstacles]]\n  id = "wall"\n  shape = "rectangle"\n';
  render(<Harness initial={initial} />);
  const ta = screen.getByLabelText("code") as HTMLTextAreaElement;
  ta.setSelectionRange(0, initial.length, "backward");
  fireEvent.keyDown(ta, { key: "/", code: "Slash", ctrlKey: true });
  expect(ta.value).toBe('# [[obstacles]]\n  # id = "wall"\n  # shape = "rectangle"\n');
  expect(ta.selectionDirection).toBe("backward");
  expect(ta.selectionEnd).toBe(ta.value.length);
  fireEvent.keyDown(ta, { key: "/", code: "Slash", ctrlKey: true });
  expect(ta.value).toBe(initial);
  expect(ta.selectionStart).toBe(0);
  expect(ta.selectionEnd).toBe(initial.length);
});

test.each(["toml", "python", "java", "cpp"] as const)("Cmd+/ uses the %s line comment marker", language => {
  render(<Harness initial="value = 1" language={language} />);
  const ta = screen.getByLabelText("code") as HTMLTextAreaElement;
  ta.setSelectionRange(3, 3);
  fireEvent.keyDown(ta, { key: "/", metaKey: true });
  const prefix = language === "python" || language === "toml" ? "# " : "// ";
  expect(ta.value).toBe(`${prefix}value = 1`);
  expect(ta.selectionStart).toBe(3 + prefix.length);
  expect(ta.selectionEnd).toBe(ta.selectionStart);
  fireEvent.keyDown(ta, { key: "/", metaKey: true });
  expect(ta.value).toBe("value = 1");
  expect(ta.selectionStart).toBe(3);
});

test("a selection ending at column zero leaves the next line untouched", () => {
  render(<Harness initial={'id = "wall"\nshape = "rectangle"'} />);
  const ta = screen.getByLabelText("code") as HTMLTextAreaElement;
  ta.setSelectionRange(4, ta.value.indexOf("\n") + 1);
  fireEvent.keyDown(ta, { key: "/", ctrlKey: true });
  expect(ta.value).toBe('# id = "wall"\nshape = "rectangle"');
  expect(ta.selectionStart).toBe(6);
  expect(ta.selectionEnd).toBe(ta.value.indexOf("\n") + 1);
});

test("mixed commented and active lines restore existing comments on the second toggle", () => {
  const initial = '# note\n  id = "wall"\n\n\t// disabled\n  shape = "rectangle"';
  render(<Harness initial={initial} />);
  const ta = screen.getByLabelText("code") as HTMLTextAreaElement;
  ta.setSelectionRange(0, initial.length);
  fireEvent.keyDown(ta, { key: "/", ctrlKey: true });
  expect(ta.value).toBe('# # note\n  # id = "wall"\n\n\t# // disabled\n  # shape = "rectangle"');
  fireEvent.keyDown(ta, { key: "/", ctrlKey: true });
  expect(ta.value).toBe(initial);
});

test("both TOML comment markers can be uncommented together", () => {
  render(<Harness initial={'# [[obstacles]]\n  //id = "wall"\n  # shape = "rectangle"'} />);
  const ta = screen.getByLabelText("code") as HTMLTextAreaElement;
  ta.setSelectionRange(0, ta.value.length);
  fireEvent.keyDown(ta, { key: "/", ctrlKey: true });
  expect(ta.value).toBe('[[obstacles]]\n  id = "wall"\n  shape = "rectangle"');
});

test.each(["", "  ", "\n", "a\r\nb\r\n", "a\nb", "🤖 = 1\nnext = 2"])("commenting and uncommenting preserves line endings and blank text: %j", initial => {
  const first = toggleLineComments(initial, 0, initial.length, ["#", "//"]);
  const commented = initial.slice(0, first.from) + first.text + initial.slice(first.to);
  const second = toggleLineComments(commented, first.start, first.end, ["#", "//"]);
  expect(commented.slice(0, second.from) + second.text + commented.slice(second.to)).toBe(initial);
});

test("unmodified slash, Alt shortcuts, and composition do not toggle comments", () => {
  render(<Harness initial="value = 1" />);
  const ta = screen.getByLabelText("code") as HTMLTextAreaElement;
  for (const key of [{ key: "/" }, { key: "/", ctrlKey: true, altKey: true }, { key: "/", ctrlKey: true, isComposing: true }]) {
    expect(fireEvent.keyDown(ta, key)).toBe(true);
    expect(ta.value).toBe("value = 1");
  }
});

test("the error line is marked in the gutter", () => {
  render(<CodeEditor ariaLabel="code" value={"a\nb\nc"} onChange={() => {}} errorLine={1} />);
  expect(screen.getByTestId("gutter-error").textContent).toBe("2");
  expect(screen.getByTestId("gutter-error").querySelector("[data-icon]")).toHaveAttribute("data-icon", "dot");
});

test("an inexact error line is marked differently, so a guess reads as a guess", () => {
  render(<CodeEditor ariaLabel="code" value={"a\nb\nc"} onChange={() => {}} errorLine={2} errorExact={false} />);
  expect(screen.getByTestId("gutter-error").textContent).toBe("3");
  expect(screen.getByTestId("gutter-error").querySelector("[data-icon]")).toHaveAttribute("data-icon", "dot-outline");
});

test("full-source coloring keeps multiline comments intact while the textarea stays editable", () => {
  const { container } = render(<CodeEditor ariaLabel="Java code" value={"/* start\nstill a comment\n*/\nreturn 2;"}
    language="java" onChange={() => {}} />);
  expect(screen.getByLabelText("Java code").tagName).toBe("TEXTAREA");
  const paint = container.querySelector(".code-editor__paint")!;
  expect(paint).toHaveAttribute("aria-hidden", "true");
  expect(paint.children[1].querySelector('[data-token-kind="comment"]')?.textContent).toBe("still a comment");
  expect(paint.children[3].querySelector('[data-token-kind="number"]')?.textContent).toBe("2");
});

test("language and placeholder changes do not replace the textarea or its selection", () => {
  const source = "count // 2";
  const { container, rerender } = render(<CodeEditor ariaLabel="Code" value={source} language="java" onChange={() => {}} />);
  const input = screen.getByLabelText("Code") as HTMLTextAreaElement;
  input.focus(); input.setSelectionRange(0, 5);
  rerender(<CodeEditor ariaLabel="Code" value={source} language="python" placeholder="Paste code" onChange={() => {}} />);
  expect(screen.getByLabelText("Code")).toBe(input);
  expect(input).toHaveFocus();
  expect([input.selectionStart, input.selectionEnd]).toEqual([0, 5]);
  expect(input).toHaveAttribute("placeholder", "Paste code");
  expect(container.querySelector('[data-token-kind="comment"]')).toBeNull();
});
