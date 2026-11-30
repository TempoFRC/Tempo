import { render } from "@testing-library/react";
import { renderTokens, SyntaxCode, syntaxLines, TOKEN_COLOR } from "./SyntaxCode";

test.each(["java", "python", "cpp", "toml"] as const)("%s rendering preserves every source character as text", (language) => {
  const source = '\t<Robot>& "😀"\r\n\n// comment\n# comment\n  false -0.5\n';
  const { container } = render(<pre><SyntaxCode code={source} language={language} /></pre>);
  expect(container.querySelector("code")?.textContent).toBe(source);
  expect(container.querySelector("code")).toHaveAttribute("data-language", language);
  expect(container.querySelector("robot")).toBeNull();
});

test("empty source stays empty and attributes belong to the code element", () => {
  const { container } = render(<SyntaxCode code="" language="java" className="sample" aria-label="Source" />);
  expect(container.querySelector("code")).toHaveClass("syntax-code", "sample");
  expect(container.querySelector("code")).toHaveAttribute("aria-label", "Source");
  expect(container.textContent).toBe("");
});

test("an identifier has the same color in code blocks and robot-code references", () => {
  const { container, rerender } = render(<SyntaxCode code="hopperFull" language="java" />);
  expect(container.querySelector('[data-token-kind="identifier"]')).toHaveStyle({ color: TOKEN_COLOR.identifier });
  rerender(<SyntaxCode code="hopper_full" language="python" />);
  expect(container.querySelector('[data-token-kind="identifier"]')).toHaveStyle({ color: TOKEN_COLOR.identifier });
});

test("changing language reclassifies comments without altering the source", () => {
  const source = "count // 2";
  const { container, rerender } = render(<SyntaxCode code={source} language="java" />);
  expect(container.querySelector('[data-token-kind="comment"]')?.textContent).toBe("// 2");
  rerender(<SyntaxCode code={source} language="python" />);
  expect(container.querySelector('[data-token-kind="comment"]')).toBeNull();
  expect(container.querySelector('[data-token-kind="number"]')?.textContent).toBe("2");
  expect(container.textContent).toBe(source);
});

test("line rendering carries multiline comments through blank lines", () => {
  const source = "/* start\n\ntrue is still a comment\n*/\nreturn 2;\n";
  const lines = syntaxLines(source, "java");
  expect(lines.map((line) => line.text).join("\n")).toBe(source);
  expect(lines[1]).toEqual({ text: "", tokens: [] });
  expect(lines[2].tokens).toEqual([{ from: 0, to: lines[2].text.length, kind: "comment" }]);
  expect(lines[4].tokens.map((token) => token.kind)).toEqual(["bool", "number", "punct"]);
});

test.each([
  ["python", 'text = """first\n# still a string\nlast"""\nreturn True'],
  ["toml", 'text = """first\n# still a string\nlast"""\nenabled = true'],
] as const)("%s multiline strings retain their context in line-local spans", (language, source) => {
  const lines = syntaxLines(source, language);
  expect(lines[1].tokens).toEqual([{ kind: "string", from: 0, to: lines[1].text.length }]);
  expect(lines[3].tokens.at(-1)?.kind).toBe("bool");
});

test("overlapping and out-of-bounds visual spans cannot duplicate or delete source", () => {
  const { container } = render(<code>{renderTokens("abcdef", [
    { kind: "key", from: -5, to: 2 },
    { kind: "number", from: 1, to: 4 },
    { kind: "string", from: 3, to: 99 },
    { kind: "text", from: 100, to: 200 },
  ])}</code>);
  expect(container.textContent).toBe("abcdef");
  expect([...container.querySelectorAll("span")].map((span) => span.textContent)).toEqual(["ab", "cd", "ef"]);
});
