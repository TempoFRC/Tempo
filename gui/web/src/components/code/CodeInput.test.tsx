import { useState } from "react";
import { fireEvent, render, screen } from "@testing-library/react";
import { vi } from "vitest";
import { CodeInput } from "./CodeInput";

test("source remains in one labeled native input with a hidden presentation layer", () => {
  const source = 'robot.ready("<script>")';
  const { container } = render(<><label htmlFor="supplier">Boolean supplier</label>
    <CodeInput id="supplier" value={source} language="java" onChange={() => {}} /></>);
  const input = screen.getByRole("textbox", { name: "Boolean supplier" });
  expect(screen.getAllByRole("textbox")).toHaveLength(1);
  expect(input.tagName).toBe("INPUT");
  expect(input).toHaveValue(source);
  expect(container.querySelector(".code-input__paint")).toHaveAttribute("aria-hidden", "true");
  expect(container.querySelector("code")?.textContent).toBe(source);
  expect(container.querySelector("script")).toBeNull();
});

test("typing invalid or partial source keeps the input node, value and selection", () => {
  function Harness() {
    const [value, setValue] = useState("hopperFull");
    return <CodeInput aria-label="Supplier" value={value} language="java" onChange={(event) => setValue(event.target.value)} />;
  }
  const { container } = render(<Harness />);
  const input = screen.getByLabelText("Supplier") as HTMLInputElement;
  input.focus();
  fireEvent.change(input, { target: { value: 'robot.ready("' } });
  input.setSelectionRange(3, 8);
  fireEvent.select(input);
  expect(screen.getByLabelText("Supplier")).toBe(input);
  expect(input).toHaveFocus();
  expect([input.selectionStart, input.selectionEnd]).toEqual([3, 8]);
  expect(container.querySelector("code")?.textContent).toBe('robot.ready("');
});

test("keyboard, focus and clipboard events remain native and reach callers", () => {
  const keyDown = vi.fn(), keyUp = vi.fn(), focus = vi.fn(), blur = vi.fn(), copy = vi.fn(), paste = vi.fn();
  render(<CodeInput aria-label="Code" value="scoreCommand" language="java" onChange={() => {}}
    onKeyDown={keyDown} onKeyUp={keyUp} onFocus={focus} onBlur={blur} onCopy={copy} onPaste={paste} />);
  const input = screen.getByRole("textbox");
  fireEvent.focus(input);
  expect(fireEvent.keyDown(input, { key: "Enter" })).toBe(true);
  fireEvent.keyUp(input, { key: "Enter" });
  expect(fireEvent.keyDown(input, { key: "Escape" })).toBe(true);
  fireEvent.copy(input); fireEvent.paste(input); fireEvent.blur(input);
  expect(keyDown).toHaveBeenCalledTimes(2);
  for (const handler of [keyUp, focus, blur, copy, paste]) expect(handler).toHaveBeenCalledTimes(1);
  expect(keyDown.mock.calls[0][0].target).toBeInstanceOf(HTMLInputElement);
});

test("placeholder, constraints and accessibility attributes are preserved", () => {
  const { container } = render(<CodeInput aria-label="Code" value="" language="cpp" placeholder="makeScore"
    maxLength={48} required disabled aria-invalid="true" aria-describedby="code-error" />);
  const input = screen.getByRole("textbox");
  expect(input).toHaveAttribute("placeholder", "makeScore");
  expect(input).toHaveAttribute("maxlength", "48");
  expect(input).toHaveAttribute("required");
  expect(input).toBeDisabled();
  expect(input).toHaveAttribute("aria-invalid", "true");
  expect(input).toHaveAttribute("aria-describedby", "code-error");
  expect(container.querySelector("code")?.textContent).toBe("");
});

test("paint inherits input metrics and follows horizontal scrolling without stealing events", () => {
  const scroll = vi.fn(), select = vi.fn(), keyUp = vi.fn();
  const { container } = render(<CodeInput aria-label="Code" value="aVeryLongRobotCommand" language="java"
    onChange={() => {}} onScroll={scroll} onSelect={select} onKeyUp={keyUp}
    style={{ border: "2px solid", padding: "7px 9px", fontSize: 16, lineHeight: "24px" }} />);
  const input = screen.getByRole("textbox") as HTMLInputElement;
  const paint = container.querySelector(".code-input__paint");
  expect(paint).toHaveStyle({ padding: "7px 9px", fontSize: "16px", lineHeight: "24px" });
  input.scrollLeft = 80;
  fireEvent.scroll(input);
  expect(container.querySelector(".code-input__text")).toHaveStyle({ transform: "translateX(-80px)" });
  input.focus();
  input.setSelectionRange(0, 4);
  fireEvent.select(input);
  keyUp.mockClear();
  fireEvent.keyUp(input, { key: "Home" });
  expect(scroll).toHaveBeenCalledTimes(1);
  expect(select).toHaveBeenCalled();
  expect(keyUp).toHaveBeenCalledTimes(1);
});

test("changing language updates paint without remounting or mutating the input", () => {
  const source = "count // 2";
  const { container, rerender } = render(<CodeInput aria-label="Code" value={source} language="java" readOnly />);
  const input = screen.getByRole("textbox");
  expect(container.querySelector('[data-token-kind="comment"]')).not.toBeNull();
  rerender(<CodeInput aria-label="Code" value={source} language="python" readOnly />);
  expect(screen.getByRole("textbox")).toBe(input);
  expect(input).toHaveValue(source);
  expect(input).toHaveAttribute("readonly");
  expect(container.querySelector('[data-token-kind="comment"]')).toBeNull();
});

test("imported line breaks paint the native single-line view without rewriting stored source", () => {
  const change = vi.fn();
  const source = "drive\r\n.\ngetPose()";
  const { container, rerender } = render(<CodeInput aria-label="Code" value={source} language="java" onChange={change} />);
  const input = screen.getByRole("textbox") as HTMLInputElement;
  expect(input.value).toBe("drive.getPose()");
  expect(container.querySelector("code")?.textContent).toBe(input.value);
  rerender(<CodeInput aria-label="Code" value={source} language="python" onChange={change} />);
  expect(container.querySelector("code")?.textContent).toBe(input.value);
  expect(change).not.toHaveBeenCalled();
});
