import { render } from "@testing-library/react";
import { SyntaxText } from "./SyntaxText";

test.each([
  ["java", "new Pose2d(1, 2, heading)"],
  ["python", "lambda state: state.to(target)"],
  ["cpp", "[](auto& state) { state.to(target); }"],
  ["toml", 'origin = "fieldCenter"'],
] as const)("highlights explicit %s source without coloring the surrounding prose", (language, code) => {
  const text = `Try \`${code}\`, then continue.`;
  const { container } = render(<p><SyntaxText text={text} language={language} /></p>);
  const paragraph = container.querySelector("p")!;
  expect(paragraph.textContent).toBe(`Try ${code}, then continue.`);
  expect(paragraph.firstChild?.nodeType).toBe(Node.TEXT_NODE);
  expect(paragraph.firstChild?.textContent).toBe("Try ");
  expect(paragraph.lastChild?.nodeType).toBe(Node.TEXT_NODE);
  expect(paragraph.lastChild?.textContent).toBe(", then continue.");
  expect(paragraph.querySelectorAll("code")).toHaveLength(1);
  expect(paragraph.querySelector("code")).toHaveAttribute("data-language", language);
  expect(paragraph.querySelector("code")?.textContent).toBe(code);
  expect(paragraph.querySelectorAll("[data-token-kind]").length).toBeGreaterThan(0);
  expect(text).toBe(`Try \`${code}\`, then continue.`);
});

test.each([
  "",
  "Unfinished `robot.run()",
  "robot.run()` has an unmatched delimiter",
  "Unfinished `robot.run()\nUnrelated prose ends here`.",
  "Unfinished `robot.run()\rUnrelated prose ends here`.",
  "Command 'intake' in /robot/TempoPaths.java uses 2.5 meters.",
  'Expected Pose2d(x, y, heading), not "hopperFull".',
  "Text  with\tspaces\r\nand newlines.",
])("leaves unmarked or unmatched text unchanged: %s", (text) => {
  const { container } = render(<SyntaxText text={text} language="java" />);
  expect(container.textContent).toBe(text);
  expect(container.querySelector("code")).toBeNull();
  expect(container.querySelector("span")).toBeNull();
});

test("renders multiple fragments and preserves a trailing unmatched delimiter", () => {
  const { container } = render(<SyntaxText text={'Use `true` or `false`; keep `unfinished'} language="toml" />);
  expect(container.textContent).toBe("Use true or false; keep `unfinished");
  expect([...container.querySelectorAll("code")].map((code) => code.textContent)).toEqual(["true", "false"]);
});

test("keeps unmatched delimiters on earlier lines while highlighting a later complete fragment", () => {
  const { container } = render(<SyntaxText text={'Unfinished `source\nUse `true` here.'} language="toml" />);
  expect(container.textContent).toBe("Unfinished `source\nUse true here.");
  expect([...container.querySelectorAll("code")].map((code) => code.textContent)).toEqual(["true"]);
});

test("treats markup-like source and prose as text, never HTML", () => {
  const { container } = render(<SyntaxText text={'<img src=x> then `<script>alert("x")</script>` & finish'} language="java" />);
  expect(container.textContent).toBe('<img src=x> then <script>alert("x")</script> & finish');
  expect(container.querySelector("img, script")).toBeNull();
  expect(container.querySelector("code")?.textContent).toBe('<script>alert("x")</script>');
});
