import { tokenizeToml, tomlBlocks, blockAtLine, locateError, normalizeTomlComments, stripTomlComments } from "./tomlSyntax";

const PACK = `[meta]
name = "Demo"
year = 2026
version = 1

[field]
lengthM = 16.541
widthM = 8.0693
origin = "alwaysBlue"

[[obstacles]]
id = "hub"
shape = "rectangle"
minM = [7.0, 3.0]
maxM = [9.5, 5.0]

[[regions]]
id = "protected"
shape = "rectangle"
minM = [1.0, 1.0]
maxM = [3.0, 3.0]
`;

test("a line lexes into the pieces the highlighter paints", () => {
  expect(tokenizeToml("[[obstacles]]").map((t) => t.kind)).toContain("table");
  const kinds = tokenizeToml('id = "hub"').map((t) => t.kind);
  expect(kinds).toContain("key");
  expect(kinds).toContain("string");
  expect(tokenizeToml("# a note").map((t) => t.kind)).toEqual(["comment"]);
  expect(tokenizeToml("enabled = true").map((t) => t.kind)).toContain("bool");
  expect(tokenizeToml("radiusM = 0.75").map((t) => t.kind)).toContain("number");
});

test("slash comments share hash comment highlighting outside quoted strings", () => {
  const source = '// [[obstacles]]\nname = "https://example.com/#field" // label\nwidthM = 8 # width';
  const comments = tokenizeToml(source).filter(token => token.kind === "comment").map(token => source.slice(token.from, token.to));
  expect(comments).toEqual(['// [[obstacles]]', '// label', '# width']);
});

test.each(["\n", "\r\n", "\r"])("comment conversion preserves %j line endings and source offsets", newline => {
  const source = ['// inactive', 'widthM = 8// width', '# // keep this comment', 'lengthM = 16'].join(newline);
  const normalized = normalizeTomlComments(source);
  expect(normalized).toBe(['#  inactive', 'widthM = 8#  width', '# // keep this comment', 'lengthM = 16'].join(newline));
  expect(normalized.length).toBe(source.length);
  expect(normalizeTomlComments(normalized)).toBe(normalized);
  expect(stripTomlComments(source)).toBe([' '.repeat(11), 'widthM = 8' + ' '.repeat(8), ' '.repeat(22), 'lengthM = 16'].join(newline));
});

test("comment normalization preserves basic, literal, multiline, and quoted-key strings", () => {
  const strings = [
    'name = "https://example.com/#field"',
    String.raw`escaped = "quote\" // # text\\"`,
    "'literal//key' = 'C:\\robot\\#path//file'",
    'multiline = """\n// string\n# string\n"""',
    "literal = '''\n// string\n# string\n'''",
    '["table//name"]',
  ].join("\n");
  expect(normalizeTomlComments(strings)).toBe(strings);
  expect(stripTomlComments(strings)).toBe(strings);
  expect(normalizeTomlComments(strings + '\n// outside')).toBe(strings + '\n#  outside');
});

test("commented table blocks do not appear in field-to-code selection", () => {
  const source = PACK + '\n// [[terrain]]\n// id = "hidden"\n// shape = "rectangle"\n';
  expect(tomlBlocks(source).map(block => block.id)).toEqual(["hub", "protected"]);
});

test("full TOML highlighting carries array and inline-table state across lines", () => {
  const source = 'points = [\n [1.0, 2.0], # point\n [3, 4],\n]\noptions = { enabled = true, label = "x", nested = [5, 6] }\n["field.name"]\nwidthM = 8';
  const pieces = tokenizeToml(source).map((token) => ({ kind: token.kind, text: source.slice(token.from, token.to) }));
  expect(pieces.filter((token) => token.kind === "table")).toEqual([{ kind: "table", text: '["field.name"]' }]);
  expect(pieces.filter((token) => token.kind === "key").map((token) => token.text)).toEqual(["points", "options", "enabled", "label", "nested", "widthM"]);
  expect(pieces).toContainEqual({ kind: "comment", text: "# point" });
  expect(pieces).toContainEqual({ kind: "bool", text: "true" });
});

test("multiline TOML strings retain comment-like lines and literal backslashes", () => {
  const basic = '"""hello\n# string\n[not.a.table]\n\\"quote\\"\n"""';
  const literal = "'''C:\\robot\\\n# still string\n'''";
  const source = "basic = " + basic + "\nliteral = " + literal + "\npath = 'C:\\' # comment";
  const pieces = tokenizeToml(source).map((token) => ({ kind: token.kind, text: source.slice(token.from, token.to) }));
  expect(pieces.filter((token) => token.kind === "string").map((token) => token.text)).toEqual([basic, literal, "'C:\\'"]);
  expect(pieces.filter((token) => token.kind === "comment")).toEqual([{ kind: "comment", text: "# comment" }]);
  expect(pieces.some((token) => token.kind === "table")).toBe(false);
});

test("quoted dotted keys, numeric formats and dates preserve absolute spans", () => {
  const source = '"field.name".value = 0xFF\nwhen = 2026-09-07T12:34:56Z\nratio = -1.2e+3\nlimit = +inf\nmissing = nan';
  const pieces = tokenizeToml(source).map((token) => ({ kind: token.kind, text: source.slice(token.from, token.to) }));
  expect(pieces[0]).toEqual({ kind: "key", text: '"field.name".value' });
  expect(pieces.filter((token) => token.kind === "number").map((token) => token.text)).toEqual(["0xFF", "2026-09-07T12:34:56Z", "-1.2e+3", "+inf", "nan"]);
});

test("highlight spans are bounded and nonoverlapping without changing source bytes", () => {
  for (const source of [PACK, "", "\n\r\t", 'name = "🤖"\nnext = 2', 'name = """incomplete\n# text', "values = [\n1, { name = 'x' },\n2", 'bad = "trailing\\']) {
    let end = 0, rebuilt = "";
    for (const token of tokenizeToml(source)) {
      expect(token.from).toBeGreaterThanOrEqual(end);
      expect(token.to).toBeGreaterThan(token.from);
      expect(token.to).toBeLessThanOrEqual(source.length);
      rebuilt += source.slice(end, token.from) + source.slice(token.from, token.to);
      end = token.to;
    }
    expect(rebuilt + source.slice(end)).toBe(source);
  }
});

test("blocks carry their table, id, and line range", () => {
  const blocks = tomlBlocks(PACK);
  const obstacle = blocks.find((b) => b.id === "hub");
  expect(obstacle?.table).toBe("obstacles");
  // the block runs from its header to the line before the next table.
  expect(obstacle?.startLine).toBe(10);
  expect(obstacle?.endLine).toBeGreaterThanOrEqual(14);
});

test("block identities include quoted names, alliance, effect and the mirror assignment line", () => {
  const source = String.raw`[[regions]]
id = "left \"bump\""
'mirrorH' = 'right bump'
alliance = 'red'
effect = "avoid"
`;
  expect(tomlBlocks(source)).toEqual([{
    table: "regions", id: 'left "bump"', mirrorH: "right bump", mirrorHLine: 2,
    alliance: "red", effect: "avoid", startLine: 0, endLine: 4,
  }]);
});

test("names and tables inside notes or comments cannot take over shape selection", () => {
  const source = `[[terrain]]
note = '''
[[obstacles]]
id = "fake"
mirrorH = "fakeCopy"
alliance = "red"
'''
// mirrorH = "commentCopy"
# id = "commentName"
id = 'left'
mirrorH = "right"
`;
  expect(tomlBlocks(source)).toEqual([{
    table: "terrain", id: "left", mirrorH: "right", mirrorHLine: 10, startLine: 0, endLine: 10,
  }]);
});

test("a caret anywhere inside a block finds that block, and outside finds none", () => {
  const blocks = tomlBlocks(PACK);
  expect(blockAtLine(blocks, 13)?.id).toBe("hub");
  expect(blockAtLine(blocks, 19)?.id).toBe("protected");
  expect(blockAtLine(blocks, 1)?.id ?? null).toBeNull();
});

test("an error that names its line is placed exactly there", () => {
  // the core counts from 1; the editor works in 0-based lines.
  const at = locateError(PACK, "TOML parse error at line 7, column 11");
  expect(at).toEqual({ line: 6, exact: true });
});

test("an error with no line is placed by the element it names, and admits it is a guess", () => {
  // "requires maxM" is about a maxM that is ABSENT, so the id the core quotes
  // locates the offending block; a maxM match would land in a different one.
  const at = locateError(PACK, "obstacle 'hub': rectangle requires maxM");
  expect(at.exact).toBe(false);
  expect(PACK.split("\n")[at.line!]).toContain('id = "hub"');
});

test("a key-name error with nothing quoted still finds its key", () => {
  const at = locateError(PACK, "field.widthM must be finite and positive");
  expect(at.exact).toBe(false);
  expect(PACK.split("\n")[at.line!]).toContain("widthM");
});

test("an error that matches nothing reports no line rather than a wrong one", () => {
  expect(locateError(PACK, "something went wrong")).toEqual({ line: null, exact: false });
});

test("a key-name error finds its key when the key is quoted", () => {
  const quoted = PACK.replace("widthM = ", '"widthM" = ');
  expect(quoted).toContain('"widthM" = ');
  const at = locateError(quoted, "field.widthM must be finite and positive");
  expect(quoted.split("\n")[at.line!]).toContain('"widthM"');
});
