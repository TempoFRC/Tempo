export type SourceLanguage = "java" | "python" | "cpp";
export type SectionId = "autos-imports" | "autos" | "config-imports" | "config-declaration" | "config" | "poses-imports" | "poses";
export type ManagedSection = { id: SectionId; text: string };
export type ManagedBaseline = Partial<Record<SectionId, string>>;
export type ManagedRegion = {
  id: SectionId;
  body: string;
  indent: string;
  startLine: number;
  endLine: number;
};
export type ManagedSourceResult = { contents: string; baseline: ManagedBaseline };

type SourceLine = { start: number; content: string; newline: string };
type ProtectedRange = { start: number; end: number; unclosed?: boolean };
type LexedSource = { comments: Map<number, string>; protectedRanges: ProtectedRange[] };
type RegionOffsets = ManagedRegion & { bodyStart: number; bodyEnd: number; newline: string };

export const SECTION_IDS: ReadonlySet<string> = new Set(["autos-imports", "autos", "config-imports", "config-declaration", "config", "poses-imports", "poses"]);

function sourceLines(source: string): SourceLine[] {
  const lines: SourceLine[] = [];
  const breaks = /\r\n|\n|\r/g;
  let start = 0;
  for (const match of source.matchAll(breaks)) {
    const end = match.index;
    lines.push({ start, content: source.slice(start, end), newline: match[0] });
    start = end + match[0].length;
  }
  if (start < source.length) lines.push({ start, content: source.slice(start), newline: "" });
  return lines;
}

function lexSource(source: string, language: SourceLanguage): LexedSource {
  const comments = new Map<number, string>();
  const protectedRanges: ProtectedRange[] = [];
  let offset = 0;
  while (offset < source.length) {
    const start = offset;
    const lineComment = language === "python" ? source[offset] === "#" : source.startsWith("//", offset);
    if (lineComment) {
      let end = offset;
      while (end < source.length) {
        if (source[end] === "\n" || source[end] === "\r") {
          if (language !== "cpp" || source[end - 1] !== "\\") break;
          if (source[end] === "\r" && source[end + 1] === "\n") end++;
        }
        end++;
      }
      comments.set(start, source.slice(start, end));
      protectedRanges.push({ start, end, unclosed: language === "cpp" && end === source.length && source[end - 1] === "\\" });
      offset = end;
      continue;
    }
    if (language !== "python" && source.startsWith("/*", offset)) {
      const close = source.indexOf("*/", offset + 2);
      offset = close < 0 ? source.length : close + 2;
      protectedRanges.push({ start, end: offset, unclosed: close < 0 });
      continue;
    }
    if (language === "cpp" && source.startsWith('R"', offset)) {
      const raw = /^R"([^\s()\\]{0,16})\(/.exec(source.slice(offset));
      if (raw) {
        const delimiter = `)${raw[1]}"`;
        const close = source.indexOf(delimiter, offset + raw[0].length);
        offset = close < 0 ? source.length : close + delimiter.length;
        protectedRanges.push({ start, end: offset, unclosed: close < 0 });
        continue;
      }
    }
    const quote = source[offset];
    if (language === "cpp" && quote === "'" && /[\da-f]/i.test(source[offset - 1] ?? "") && /[\da-f]/i.test(source[offset + 1] ?? "")) {
      offset++;
      continue;
    }
    if (quote === '"' || quote === "'") {
      const triple = language === "python" || language === "java" && quote === '"';
      const delimiter = triple && source.startsWith(quote.repeat(3), offset) ? quote.repeat(3) : quote;
      offset += delimiter.length;
      let closed = false;
      while (offset < source.length) {
        if (source[offset] === "\\") {
          offset = Math.min(offset + 2, source.length);
        } else if (source.startsWith(delimiter, offset)) {
          offset += delimiter.length;
          closed = true;
          break;
        } else {
          offset++;
        }
      }
      protectedRanges.push({ start, end: offset, unclosed: !closed });
      continue;
    }
    offset++;
  }
  return { comments, protectedRanges };
}

export function sourceBoundaryCheck(source: string, language: SourceLanguage): (offset: number) => boolean {
  const { protectedRanges } = lexSource(source, language);
  return (offset) => Number.isInteger(offset) && offset >= 0 && offset <= source.length
    && !protectedRanges.some((range) => offset > range.start && (offset < range.end || offset === range.end && range.unclosed));
}

function regionsInSource(source: string, language: SourceLanguage): RegionOffsets[] {
  const { comments } = lexSource(source, language);
  const lines = sourceLines(source);
  const regions: RegionOffsets[] = [];
  const seen = new Set<SectionId>();
  const prefix = language === "python" ? "#" : "//";
  let open: { id: SectionId; indent: string; startLine: number; bodyStart: number; newline: string } | undefined;
  lines.forEach((line, lineNumber) => {
    const bom = lineNumber === 0 && line.content.startsWith("\uFEFF") ? 1 : 0;
    const indent = /^[\t ]*/.exec(line.content.slice(bom))![0];
    const comment = comments.get(line.start + bom + indent.length);
    // a comment of the team's that starts `tempo:` but names no begin or end is no marker.
    if (!comment || !new RegExp(`^${prefix}\\s*tempo:\\s*(?:begin|end)\\b`, "i").test(comment)) return;
    const marker = new RegExp(`^${prefix} tempo:(begin|end) ([a-z-]+)\\s*$`).exec(comment);
    if (!marker || !SECTION_IDS.has(marker[2])) {
      throw new Error(`Malformed Tempo marker on line ${lineNumber + 1}.`);
    }
    const id = marker[2] as SectionId;
    if (marker[1] === "begin") {
      if (open) throw new Error(`Nested Tempo sections on line ${lineNumber + 1}.`);
      if (seen.has(id)) throw new Error(`Duplicate Tempo section "${id}".`);
      seen.add(id);
      open = { id, indent, startLine: lineNumber, bodyStart: line.start + line.content.length + line.newline.length, newline: line.newline };
    } else {
      if (!open || open.id !== id || open.indent !== indent) {
        throw new Error(`Mismatched Tempo end marker on line ${lineNumber + 1}.`);
      }
      regions.push({ ...open, body: source.slice(open.bodyStart, line.start), bodyEnd: line.start, endLine: lineNumber });
      open = undefined;
    }
  });
  if (open) throw new Error(`Missing end marker for Tempo section "${open.id}".`);
  return regions;
}

export function inspectManagedSource(source: string, language: SourceLanguage): ManagedRegion[] {
  return regionsInSource(source, language).map(({ id, body, indent, startLine, endLine }) => ({ id, body, indent, startLine, endLine }));
}

function validateSections(sections: ManagedSection[]): void {
  const seen = new Set<SectionId>();
  for (const section of sections) {
    if (!SECTION_IDS.has(section.id)) throw new Error(`Unknown Tempo section "${section.id}".`);
    if (seen.has(section.id)) throw new Error(`Duplicate requested Tempo section "${section.id}".`);
    seen.add(section.id);
  }
}

/** A section's text as its region holds it: each line at the region's indent, and a blank line empty. */
export function regionBody(text: string, indent: string, newline: string): string {
  if (!text) return "";
  const lines = text.split(/\r\n|\n|\r/);
  if (lines[lines.length - 1] === "") lines.pop();
  return lines.map((line) => `${line ? indent : ""}${line}${newline}`).join("");
}

export function initializeManagedSource(
  source: string,
  language: SourceLanguage,
  sections: Array<ManagedSection & { line: number; indent?: string }>,
): ManagedSourceResult {
  validateSections(sections);
  const existing = regionsInSource(source, language);
  const lines = sourceLines(source);
  const newline = lines.find((line) => line.newline)?.newline ?? "\n";
  const { protectedRanges } = lexSource(source, language);
  const prefix = language === "python" ? "#" : "//";
  const baseline: ManagedBaseline = {};
  const insertions = sections.map((section, order) => {
    if (existing.some((region) => region.id === section.id)) throw new Error(`Tempo section "${section.id}" already exists.`);
    if (!Number.isInteger(section.line) || section.line < 0 || section.line > lines.length) {
      throw new Error(`Invalid insertion line for Tempo section "${section.id}".`);
    }
    const line = lines[section.line];
    const bom = section.line === 0 && source.startsWith("\uFEFF") ? 1 : 0;
    const offset = line ? line.start + bom : source.length;
    if (protectedRanges.some((range) => offset > range.start && (offset < range.end || offset === range.end && range.unclosed))) {
      throw new Error(`Insertion line ${section.line + 1} is inside a string or comment.`);
    }
    if (existing.some((region) => section.line > region.startLine && section.line <= region.endLine)) {
      throw new Error(`Insertion line ${section.line + 1} is inside another Tempo section.`);
    }
    if (section.indent !== undefined && !/^[\t ]*$/.test(section.indent)) {
      throw new Error("Generated section indentation must contain only spaces or tabs.");
    }
    const indent = section.indent ?? (line ? /^[\t ]*/.exec(line.content.slice(bom))![0] : "");
    const body = regionBody(section.text, indent, line?.newline || newline);
    baseline[section.id] = body;
    const lineBreak = line?.newline || newline;
    const text = `${indent}${prefix} tempo:begin ${section.id}${lineBreak}${body}${indent}${prefix} tempo:end ${section.id}${lineBreak}`;
    return { offset, order, text };
  });
  let contents = source;
  insertions.sort((a, b) => b.offset - a.offset || b.order - a.order);
  while (insertions.length) {
    const insertion = insertions.shift()!;
    let text = insertion.text;
    while (insertions[0]?.offset === insertion.offset) text = insertions.shift()!.text + text;
    const needsBreak = insertion.offset === source.length && insertion.offset > 0 && !/[\r\n\uFEFF]$/.test(source.slice(0, insertion.offset));
    contents = `${contents.slice(0, insertion.offset)}${needsBreak ? newline : ""}${text}${contents.slice(insertion.offset)}`;
  }
  const inserted = regionsInSource(contents, language);
  for (const section of sections) {
    if (inserted.find((region) => region.id === section.id)?.body !== baseline[section.id]) {
      throw new Error(`Generated Tempo section "${section.id}" could not be inserted safely.`);
    }
  }
  return { contents, baseline };
}

export function patchManagedSource(
  source: string,
  language: SourceLanguage,
  sections: ManagedSection[],
  baseline: ManagedBaseline,
): ManagedSourceResult {
  validateSections(sections);
  const regions = regionsInSource(source, language);
  const nextBaseline: ManagedBaseline = { ...baseline };
  const replacements = sections.map((section) => {
    const region = regions.find((candidate) => candidate.id === section.id);
    if (!region) throw new Error(`Missing Tempo section "${section.id}". Reconnect the destination before syncing.`);
    const body = regionBody(section.text, region.indent, region.newline);
    if (region.body !== baseline[section.id] && region.body !== body) {
      throw new Error(`Tempo section "${section.id}" was edited outside the GUI. Resolve the conflict before syncing.`);
    }
    nextBaseline[section.id] = body;
    return { start: region.bodyStart, end: region.bodyEnd, body };
  });
  let contents = source;
  replacements.sort((a, b) => b.start - a.start);
  for (const replacement of replacements) {
    contents = contents.slice(0, replacement.start) + replacement.body + contents.slice(replacement.end);
  }
  regionsInSource(contents, language);
  return { contents, baseline: nextBaseline };
}
