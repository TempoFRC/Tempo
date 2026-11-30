import { beforeEach, expect, test } from "vitest";
import { usePackEditorStore } from "../packEditorStore";
import { usePackStore } from "../packStore";
import { quantizePackEdits } from "./editPrecision";

const authored = `[meta]
name = "Survey"
year = 2026
version = 1
[field]
lengthM = 16.541
widthM = 8.0693
fieldCenterM = [8.2705, 4.03465]
[[regions]]
id = "survey"
shape = "rectangle"
minM = [5.2291, 0]
maxM = [11.3119123456789, 8.0693]
`;

beforeEach(() => {
  localStorage.clear();
  usePackStore.setState(usePackStore.getInitialState(), true);
  usePackEditorStore.setState(usePackEditorStore.getInitialState(), true);
});

test("only edited values change on commit, including one coordinate of a pair", () => {
  const edited = authored.replace("8.0693]", "8.123456789]");
  expect(quantizePackEdits(edited, authored)).toBe(authored.replace("8.0693]", "8.1235]"));
  for (const next of [authored, `${authored}# 1.123456789\n`, authored.replace('id = "survey"', 'id = "renamed"')]) {
    expect(quantizePackEdits(next, authored)).toBe(next);
  }
});

test("unchanged file values survive table reordering and inch-valued imports", () => {
  const block = '\n[[obstacles]]\nid = "post"\nshape = "circle"\ncenterIn = [10.123456789, 20.987654321]\nradiusIn = 1.23456789\n';
  const source = authored + block;
  expect(quantizePackEdits(block + authored, source)).toBe(block + authored);
  const doc = usePackStore.getState().addPackToml(source);
  usePackEditorStore.getState().load(doc);
  usePackEditorStore.getState().save();
  expect(usePackStore.getState().packs[doc.id].toml).toBe(source);
});

test("random pack edits and image drags preserve the survey and round only committed changes", () => {
  const doc = usePackStore.getState().addPackToml(authored);
  const image = { dataUrl: "/field.png", align: { p0: [0, 0] as [number, number], p1: [16.541, 8.0693] as [number, number] } };
  const state = usePackEditorStore.getState;
  state().load({ ...doc, fieldImage: image });
  let seed = 184;
  const random = () => { seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0; return seed / 2 ** 32; };
  for (let i = 0; i < 256; i++) {
    const value = 1 + random() * 4;
    const previous = state().toml;
    state().setToml(authored.replace("minM = [5.2291, 0]", `minM = [${value}, 0]`));
    expect(state().toml).toContain(String(value));
    state().save(false);
    state().save();
    const rounded = Number(value.toFixed(4));
    expect(state().toml).toBe(authored.replace("minM = [5.2291, 0]", `minM = [${rounded}, 0]`));
    expect(Math.abs(value - rounded)).toBeLessThanOrEqual(0.00005);
    state().undo();
    state().undo();
    expect(state().toml).toBe(previous);
    state().redo();
    state().redo();
    state().setFieldImage({ ...image, align: { p0: [value, -value], p1: image.align.p1 } });
    expect(state().fieldImage?.align).toEqual({ p0: [rounded, -rounded], p1: [16.541, 8.0693] });
    state().save();
    expect(usePackStore.getState().packs[doc.id].toml).toBe(state().toml);
  }
});
