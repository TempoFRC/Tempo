import { fireEvent, render, screen } from "@testing-library/react";
import { describe, expect, it, vi } from "vitest";
import { BindingReference } from "./BindingReference";

describe("Highlighted robot references", () => {
  it.each([
    ["java", "Java command value", "scoreCommand"],
    ["python", "Python command value", "score_command"],
    ["cpp", "C++ CommandPtr factory", "makeScore"],
  ] as const)("keeps the %s command reference in a native input with matching highlighting", (language, label, value) => {
    const onChange = vi.fn();
    render(<BindingReference language={language} value={value} onChange={onChange} />);
    const input = screen.getByRole("textbox", { name: /code name$/ });
    // the visible label names the field; its hint says what kind of name each language takes.
    expect(screen.getByRole("note")).toHaveAccessibleName(expect.stringContaining(label));
    expect(input.tagName).toBe("INPUT");
    expect(input).toHaveValue(value);
    expect(input.closest(".code-input")).toHaveAttribute("data-language", language);
    expect(input.closest(".code-input")?.querySelector("code")?.textContent).toBe(value);
    fireEvent.change(input, { target: { value: "invalid.expression()" } });
    expect(onChange).toHaveBeenCalledWith("invalid.expression()");
  });

  it("accepts a method call where generated code can call one", () => {
    const onChange = vi.fn();
    const cases: [language: "java" | "python" | "cpp", value: string, valid: boolean][] = [
      ["java", "score()", true],
      ["python", "score()", true],
      ["cpp", "Score()", false],
    ];
    for (const [language, value, valid] of cases) {
      const view = render(<BindingReference language={language} value={value} onChange={onChange} />);
      expect(view.container.querySelector("input")).toHaveAttribute("aria-invalid", String(!valid));
      view.unmount();
    }
  });

  it("retains invalid-reference diagnostics and plain placeholder text", () => {
    const onChange = vi.fn();
    const view = render(<BindingReference language="java" value="robot.score()" onChange={onChange} />);
    expect(screen.getByLabelText(/code name$/)).toHaveAttribute("aria-invalid", "true");
    expect(screen.getByRole("status")).toHaveTextContent("no dots or spaces");
    view.rerender(<BindingReference language="java" value="" onChange={onChange} />);
    expect(screen.getByLabelText(/code name$/)).toHaveAttribute("placeholder", "scoreCommand");
    expect(screen.queryByText("Needed for Java export")).toBeNull();
  });

  it("states the C++ rule without offering a method call", () => {
    render(<BindingReference language="cpp" value="make.score" onChange={vi.fn()} />);
    expect(screen.getByRole("status")).toHaveTextContent("Use only letters, digits, and underscores");
    expect(screen.getByRole("status")).not.toHaveTextContent("followed by ()");
  });

  it("names a sensor's boolean supplier, accepting a method call in Java only", () => {
    const onChange = vi.fn();
    const cases: [language: "java" | "python" | "cpp", label: string, value: string, valid: boolean][] = [
      ["java", "Java boolean supplier", "hasPiece()", true],
      ["java", "Java boolean supplier", "hasPiece", true],
      ["python", "Python boolean supplier", "has_piece()", false],
      ["python", "Python boolean supplier", "has_piece", true],
      ["cpp", "C++ boolean supplier", "hasPiece()", false],
      ["cpp", "C++ boolean supplier", "hasPiece", true],
    ];
    for (const [language, label, value, valid] of cases) {
      const view = render(<BindingReference kind="sensor" language={language} value={value} onChange={onChange} />);
      expect(screen.getByRole("textbox", { name: /code name$/ })).toHaveAttribute("aria-invalid", String(!valid));
      expect(screen.getAllByRole("note")[0]).toHaveAccessibleName(expect.stringContaining(label));
      if (!valid) expect(screen.getByRole("status")).not.toHaveTextContent("followed by ()");
      view.unmount();
    }
    render(<BindingReference kind="sensor" language="java" value="" onChange={onChange} />);
    expect(screen.getByLabelText(/code name$/)).toHaveAttribute("placeholder", "hopperFull");
    expect(screen.getByText("Java")).toBeInTheDocument();
  });
});

it("rejects every source keyword and callable keyword with the existing naming messages", async () => {
  const { SOURCE_KEYWORDS, codeNameIssue } = await import("../../code/codeName");
  const { bindingReferenceIssue } = await import("./BindingReference");
  for (const language of ["java", "python", "cpp"] as const) for (const kind of ["command", "sensor"] as const) {
    for (const keyword of SOURCE_KEYWORDS[language]) {
      expect(bindingReferenceIssue(keyword, language, kind), `${language} ${kind} ${keyword}`).toBe(codeNameIssue(keyword));
      expect(bindingReferenceIssue(`${keyword}()`, language, kind), `${language} ${kind} ${keyword}()`).not.toBeNull();
    }
    for (const invalid of ["robot.run()", "1command", "has space", "name(x)", "name;", "name\n"]) {
      expect(bindingReferenceIssue(invalid, language, kind)).not.toBeNull();
    }
    expect(bindingReferenceIssue("", language, kind)).toBeNull();
    expect(bindingReferenceIssue("teamCommand", language, kind)).toBeNull();
  }
});
