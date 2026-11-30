import { describe, expect, it } from "vitest";
import { tokenizeCode, tokenizeCodeLine, type CodeLanguage, type Token } from "./codeSyntax";

function pieces(source: string, language: CodeLanguage) {
  return tokenizeCode(source, language).map((token) => ({ kind: token.kind, text: source.slice(token.from, token.to) }));
}

function unchanged(source: string, tokens: Token[]) {
  let end = 0;
  let rebuilt = "";
  for (const token of tokens) {
    expect(token.from).toBeGreaterThanOrEqual(end);
    expect(token.to).toBeGreaterThan(token.from);
    expect(token.to).toBeLessThanOrEqual(source.length);
    rebuilt += source.slice(end, token.from) + source.slice(token.from, token.to);
    end = token.to;
  }
  expect(rebuilt + source.slice(end)).toBe(source);
}

describe("full-source code highlighting", () => {
  it("colors ordinary identifiers, calls, types and Java keywords", () => {
    expect(pieces("final Pose2d pose = robot.getPose();", "java")).toEqual([
      { kind: "bool", text: "final" }, { kind: "table", text: "Pose2d" }, { kind: "identifier", text: "pose" },
      { kind: "punct", text: "=" }, { kind: "identifier", text: "robot" }, { kind: "punct", text: "." },
      { kind: "key", text: "getPose" }, { kind: "punct", text: "(" }, { kind: "punct", text: ")" }, { kind: "punct", text: ";" },
    ]);
    expect(tokenizeCodeLine("pose = robot.getPose();")).toEqual(tokenizeCode("pose = robot.getPose();", "java"));
  });

  it("distinguishes Python floor division and comments from C++ comments", () => {
    const source = "result = total // 2 # half\nreturn result";
    expect(pieces(source, "python").filter((token) => token.kind === "comment")).toEqual([{ kind: "comment", text: "# half" }]);
    expect(pieces(source, "python")).toContainEqual({ kind: "number", text: "2" });
    expect(pieces(source, "cpp").filter((token) => token.kind === "comment")).toEqual([{ kind: "comment", text: "// 2 # half" }]);
    expect(pieces("#include <vector>\nstd::vector<int> values;", "cpp").some((token) => token.kind === "comment")).toBe(false);
    expect(pieces("async def read():\n    await sensor()", "python")).toContainEqual({ kind: "bool", text: "await" });
  });

  it.each(["java", "cpp"] as const)("keeps multiline block comments intact in %s", (language) => {
    const source = 'value /* "quoted"\n// still comment\n*/ = "// literal"; // end';
    expect(pieces(source, language).filter((token) => token.kind === "comment")).toEqual([
      { kind: "comment", text: '/* "quoted"\n// still comment\n*/' }, { kind: "comment", text: "// end" },
    ]);
    expect(pieces(source, language)).toContainEqual({ kind: "string", text: '"// literal"' });
  });

  it("keeps Python triple, raw-prefixed and escaped literals together", () => {
    const source = 'text = r"""a # no comment\n// still text\n"""\nother = \'it\\\'s # text\'\nraw = rf"hello {name}"';
    const strings = pieces(source, "python").filter((token) => token.kind === "string");
    expect(strings).toEqual([
      { kind: "string", text: 'r"""a # no comment\n// still text\n"""' },
      { kind: "string", text: "'it\\'s # text'" }, { kind: "string", text: 'rf"hello {name}"' },
    ]);
    expect(pieces(source, "python").some((token) => token.kind === "comment")).toBe(false);
  });

  it("highlights Java text blocks and C++ custom-delimited raw strings", () => {
    expect(pieces('String body = """\n// text\n""";', "java")).toContainEqual({ kind: "string", text: '"""\n// text\n"""' });
    expect(pieces('auto body = u8R"tag(one "\n/* text */)tag";', "cpp")).toContainEqual({ kind: "string", text: 'u8R"tag(one "\n/* text */)tag"' });
    expect(pieces('auto letter = L\'x\';', "cpp")).toContainEqual({ kind: "string", text: "L'x'" });
    expect(pieces('auto text = "continued\\\r\nline";', "cpp")).toContainEqual({ kind: "string", text: '"continued\\\r\nline"' });
  });

  it("separates Unicode identifiers at whitespace while keeping UTF-16 offsets", () => {
    expect(pieces("résultat\u00A0= λ(2)", "python")).toContainEqual({ kind: "identifier", text: "résultat" });
    expect(pieces("résultat\u00A0= λ(2)", "python")).toContainEqual({ kind: "key", text: "λ" });
  });

  it.each([
    ["java", "0xFF 0b101 1_000L .5 1.25e-3F 0x1.fp+2"],
    ["cpp", "0xFFu 1'000ULL .5 1.25e-3f 0x1.fp+2 3.0_m"],
    ["python", "0xff 0b101 0o77 1_000 .5 1.25e-3 2j"],
  ] as const)("keeps numeric literal spans whole in %s", (language, source) => {
    expect(pieces(source, language).filter((token) => token.kind === "number").map((token) => token.text)).toEqual(source.split(" "));
  });

  it.each(["java", "python", "cpp"] as const)("preserves exact UTF-16 source and bounds on incomplete input in %s", (language) => {
    for (const source of ["", "\r\n\t", 'title = "🤖";\nvelocity = 1.0;', '"unterminated\\', '/* incomplete\n', 'text = """incomplete\n# x', 'R"bad delimiter(', "name\uD83E\uDD16()"])
      unchanged(source, tokenizeCode(source, language));
    const source = '"🤖"\nnext';
    expect(tokenizeCode(source, language).at(-1)).toEqual({ kind: "identifier", from: 5, to: 9 });
  });
});
