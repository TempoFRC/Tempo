import { readFileSync, readdirSync } from "node:fs";
import { resolve } from "node:path";
import ts from "typescript";
import { cleanup, render } from "@testing-library/react";
import { afterEach, expect, it } from "vitest";
import { setWorkspaceActivity } from "../workspace/activity";
import { seedPractice, capturePractice } from "./practiceWorkspace";
import { LESSONS, seedPath } from "./lessons";
import terms from "./terms.json";
import { withNames } from "../vocabulary/names";
import { allianceOptions } from "../features/autos/labels";
import { PRESETS } from "../features/colors/palette";
import { resolveTheme } from "../features/colors/theme";
import { SegmentedControl } from "../components/form/SegmentedControl";
import { PlaybackBar } from "../features/paths/PlaybackBar";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { formatQuantityText } from "../units/measurements";
import { UNIT_CHOICES } from "../test/quantityDrafts";
import { stepInUnits } from "./stepModel";

const steps = LESSONS.flatMap((lesson) => lesson.steps.map((step) => ({ ...step, key: `${lesson.id}/${step.id}` })));
const renderedSteps = UNIT_CHOICES.flatMap((units) => steps.map((step) => ({ ...stepInUnits(step, units),
  key: `${step.key}/${units.units}/${units.angularUnit}/${units.massUnit}`, why: formatQuantityText(step.why, units) })));
const instructions = renderedSteps.flatMap((step) => [step, ...(step.access ?? []).map((entry, index) => ({
  ...entry, why: "", key: `${step.key}/access-${index}`,
}))]);
afterEach(cleanup);

it.each(UNIT_CHOICES)("introduces each curriculum term before its first use in %j", (units) => {
  const introduced = new Set<string>();
  for (const step of steps) {
    for (const term of terms.filter((term) => term.at === step.key)) {
      expect(step.why, step.key).toBe(term.definition);
      introduced.add(term.term);
    }
    const text = `${stepInUnits(step, units).goal} ${formatQuantityText(step.why, units)}`;
    for (const term of terms) if (new RegExp(term.pattern, "i").test(text))
      expect(introduced.has(term.term), `${step.key} uses ${term.term} before its introduction`).toBe(true);
  }
  expect(introduced.size).toBe(terms.length);
});

it.each(PRESETS)("checks every lesson color word against the rendered $id color token", ({ colors }) => {
  const options = allianceOptions(resolveTheme(colors));
  for (const step of instructions) for (const simple of [false, true]) {
    const text = withNames(`${step.goal} ${step.why}`, simple);
    const words = text.match(/\b(?:red|blue|yellow|green|purple|orange|white|black|gray|grey)\b/gi) ?? [];
    for (const word of words) {
      const option = options.find((option) => option.label.toLowerCase() === word.toLowerCase());
      expect(option, `${step.key}: color descriptions need a shared UI source`).toBeDefined();
      const { container, unmount } = render(<SegmentedControl ariaLabel="Alliance" options={options} value={option!.value} />);
      const target = container.querySelector<HTMLButtonElement>(step.target);
      expect(target, `${step.key}: ${word} must name the rendered element`).not.toBeNull();
      const expected = document.createElement("button"); expected.style.background = option!.selectedColor;
      expect(target!.style.background).toBe(expected.style.background);
      expect(target!.textContent).toBe(option!.label);
      unmount();
    }
    expect(text).not.toMatch(/\b(?:above|below|under|leftmost|rightmost|blue bar|yellow bar|circle|square|rectangle)\b/i);
  }
});

it("names no color for a leg bar, whose look changes with selection", () => {
  for (const step of renderedSteps.filter((step) => step.target.includes("leg-bar-"))) {
    const states = new Set<string | null>();
    const bar = Number(/leg-bar-(\d+)/.exec(step.target)![1]);
    for (const selected of [null, 0, bar]) {
      // three legs, so every lesson's bar exists.
      useEditorStore.setState({ waypoints: seedPath("bias").waypoints.concat({ id: "extra", x: 12, y: 6, heading: "any" }), plan: null, selected, multi: [], hover: null });
      const { container, unmount } = render(<PlaybackBar />);
      const target = container.querySelector<HTMLElement>(step.target)!;
      expect(target).not.toBeNull();
      states.add(target.getAttribute("aria-selected"));
      unmount();
    }
    expect(states).toEqual(new Set(["false", "true"]));
    expect(`${step.goal} ${step.why}`, `${step.key}: the rendered color changes with selection`)
      .not.toMatch(/\b(?:red|blue|yellow|green|purple|orange|white|black|gray|grey)\b/i);
  }
});

it("keeps lesson copy and all editor name literals free of long dashes", () => {
  for (const lesson of LESSONS) {
    expect([lesson.title, lesson.description, seedPath(lesson.id).name].join("\n")).not.toMatch(/[\u2013\u2014]|Neutral[- ]zone run/i);
  }
  for (const step of instructions) expect(`${step.goal} ${step.why}`, step.key).not.toMatch(/[\u2013\u2014]|Neutral[- ]zone run/i);
  const root = resolve(import.meta.dirname, "..");
  function walk(directory: string) {
    for (const entry of readdirSync(directory, { withFileTypes: true })) {
      const file = resolve(directory, entry.name);
      if (entry.isDirectory()) { walk(file); continue; }
      if (!/\.tsx?$/.test(file) || /\.test\./.test(file)) continue;
      const source = ts.createSourceFile(file, readFileSync(file, "utf8"), ts.ScriptTarget.Latest, true);
      function visit(node: ts.Node) {
        if (ts.isPropertyAssignment(node) && /^(?:name|label|title|pathName)$/.test(node.name.getText(source))) {
          const check = (child: ts.Node) => {
            if (ts.isStringLiteralLike(child) || ts.isTemplateHead(child) || ts.isTemplateMiddle(child) || ts.isTemplateTail(child)) expect(child.text, `${file}: ${node.name.getText(source)}`).not.toMatch(/[\u2013\u2014]/);
            ts.forEachChild(child, check);
          };
          check(node.initializer);
        }
        ts.forEachChild(node, visit);
      }
      visit(source);
    }
  }
  walk(root);
});

it("has no Enter-only steps", () => {
  for (const step of steps) expect(step.action, step.key).not.toEqual({ kind: "key", key: "Enter" });
});

it("ends each lesson without a closing explanation", () => {
  for (const lesson of LESSONS) expect(lesson.steps.at(-1)).toMatchObject({ goal: "Finish lesson.", why: "" });
});

it("uses fast practice defaults and quick velocity exercises", () => {
  for (const lesson of LESSONS) {
    expect(seedPath(lesson.id).maxV).toBe(4.5);
    for (const step of lesson.steps) if (step.action.kind === "type" && /(?:Velocity|\{arrival\.finish\})/.test(step.goal)) {
      expect(step.action.quantity?.unit, step.goal).toBe("m/s");
      expect(step.action.quantity?.value, step.goal).toBeGreaterThanOrEqual(2);
    }
  }
});

it("demonstrates both passing-speed settings", () => {
  const arrivals = LESSONS.find((lesson) => lesson.id === "arrivals")!;
  const actions = arrivals.steps.filter((step) => step.action.kind === "type").map((step) => step.action);
  expect(actions).toContainEqual({ kind: "type", value: "50" });
  expect(actions).toContainEqual({ kind: "type", value: "100" });
});

it("checks every name in every seeded editor document", () => {
  setWorkspaceActivity("practice");
  try {
    function check(value: unknown, key = "") {
      if (typeof value === "string" && /^(name|label|title|pathName)$/.test(key)) expect(value).not.toMatch(/[\u2013\u2014]/);
      if (value && typeof value === "object") for (const [child, data] of Object.entries(value)) check(data, child);
    }
    for (const lesson of LESSONS) {
      seedPractice(seedPath(lesson.id), lesson.id);
      check(capturePractice());
    }
  } finally { setWorkspaceActivity("workspace"); }
});

it("names each practice document the way the practice workspace names it", () => {
  setWorkspaceActivity("practice");
  try {
    for (const lesson of LESSONS) {
      seedPractice(seedPath(lesson.id), lesson.id);
      const { bundle } = capturePractice();
      const names: Record<string, string> = Object.fromEntries([...Object.values(bundle.paths), ...Object.values(bundle.autos)]
        .map((document) => [document.id, document.name]));
      for (const step of lesson.steps) {
        const opened = /^\[data-testid="card-([^"]+)"\]/.exec(step.target ?? "")?.[1];
        if (!opened || !names[opened] || typeof step.goal !== "string" || !step.goal.startsWith("Open ")) continue;
        expect(step.goal, `${lesson.id}/${step.id}`).toBe(`Open ${names[opened]}.`);
      }
    }
  } finally { setWorkspaceActivity("workspace"); }
});
