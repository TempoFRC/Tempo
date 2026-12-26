import { decimalLiteral, quantize } from "../../../units/precision";
import { tokenizeToml, type Token } from "./tomlSyntax";
import { isCompletePackToml } from "./tomlDocument";
import { keyName } from "./tomlKeys";
import { IN_KEY_FOR, IN_TO_M, M_KEY_FOR } from "./units";
import type { FieldImage } from "../packStore";

interface Assignment { key: Token; numbers: Token[]; }
interface Block { table: string; id?: string; alliance?: string; fields: Map<string, Assignment>; }

function blocks(source: string): Block[] {
  const result: Block[] = [];
  let block: Block = { table: "", fields: new Map() }, key = "";
  for (const token of tokenizeToml(source)) {
    const text = source.slice(token.from, token.to);
    if (token.kind === "table") {
      block = { table: text.replace(/[\[\]\s]/g, ""), fields: new Map() };
      result.push(block);
      key = "";
    } else if (token.kind === "key") {
      key = keyName(text) ?? text;
      block.fields.set(key, { key: token, numbers: [] });
    } else if (token.kind === "string" && (key === "id" || key === "alliance")) {
      block[key] = text;
    } else if (token.kind === "number") block.fields.get(key)?.numbers.push(token);
  }
  return result;
}

/** Only edited numeric tokens are quantized. File geometry and unedited tokens retain their bytes. */
export function quantizePackEdits(source: string, previous: string): string {
  if (source === previous || !isCompletePackToml(source)) return source;
  const before = blocks(previous), after = blocks(source);
  const edits: { from: number; to: number; text: string }[] = [];
  for (const block of after) {
    if (!["field", "obstacles", "terrain", "regions"].includes(block.table)) continue;
    const candidates = before.filter((entry) => entry.table === block.table);
    const index = after.filter((entry) => entry.table === block.table).indexOf(block);
    const old = (block.id && candidates.find((entry) => entry.id === block.id && entry.alliance === block.alliance)) || candidates[index];
    for (const [key, assignment] of block.fields) {
      if (!(key in IN_KEY_FOR) && !(key in M_KEY_FOR) && key !== "rotationDeg") continue;
      const original = old?.fields.get(key);
      const changed = assignment.numbers.map((token, i) => {
        const prior = original?.numbers[i];
        return !prior || source.slice(token.from, token.to) !== previous.slice(prior.from, prior.to);
      });
      if (!changed.some(Boolean)) continue;
      const metreKey = M_KEY_FOR[key];
      if (metreKey) edits.push({ ...assignment.key, text: metreKey });
      assignment.numbers.forEach((token, i) => {
        if (!metreKey && !changed[i]) return;
        const value = Number(source.slice(token.from, token.to).replaceAll("_", ""));
        if (Number.isFinite(value)) edits.push({ ...token, text: decimalLiteral(value * (metreKey ? IN_TO_M : 1), 4) });
      });
    }
  }
  for (const edit of edits.sort((a, b) => b.from - a.from)) source = source.slice(0, edit.from) + edit.text + source.slice(edit.to);
  return source;
}

/** Pack gestures retain four-decimal survey coordinates, including unchanged image corners. */
export function quantizeImageEdit(image: FieldImage | null, previous: FieldImage | null): FieldImage | null {
  if (!image) return image;
  const point = (key: "p0" | "p1"): [number, number] => image.align[key].map((value, i) =>
    value === previous?.align[key][i] ? value : quantize(value, 4)) as [number, number];
  const p0 = point("p0"), p1 = point("p1");
  return p0.every((value, i) => value === image.align.p0[i]) && p1.every((value, i) => value === image.align.p1[i])
    ? image : { ...image, align: { p0, p1 } };
}
