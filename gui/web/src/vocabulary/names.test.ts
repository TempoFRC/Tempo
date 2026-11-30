import { readdirSync, readFileSync, statSync } from "node:fs";
import { join, relative } from "node:path";
import { afterEach, describe, expect, test } from "vitest";
import { useSettingsStore } from "../features/settings/settingsStore";
import { NAMES, nameIn, nameOf, withNames, type NameKey } from "./names";

const KEYS = Object.keys(NAMES) as NameKey[];
const SRC = join(__dirname, "..");

afterEach(() => useSettingsStore.getState().update({ simpleNames: false }));

describe("the names map", () => {
  test.each(KEYS)("%s has two different, non-empty names", (key) => {
    const { simple, code, term } = NAMES[key];
    expect(simple.trim()).toBe(simple);
    expect(code.trim()).toBe(code);
    expect(simple).not.toBe("");
    expect(term).not.toBe("");
    expect(simple).not.toBe(code);
  });

  test.each(KEYS)("%s reads in the form Simple names picks", (key) => {
    expect(nameIn(key, true)).toBe(NAMES[key].simple);
    expect(nameIn(key, false)).toBe(NAMES[key].code);
    expect(nameOf(key)).toBe(NAMES[key].code);
    useSettingsStore.getState().update({ simpleNames: true });
    expect(nameOf(key)).toBe(NAMES[key].simple);
  });

  test("Simple names is off by default", () => {
    expect(useSettingsStore.getState().simpleNames).toBe(false);
  });
});

describe("withNames", () => {
  test.each(KEYS)("{%s} and its :lower form follow the setting", (key) => {
    expect(withNames(`Choose {${key}}.`, false)).toBe(`Choose ${NAMES[key].code}.`);
    expect(withNames(`Choose {${key}}.`, true)).toBe(`Choose ${NAMES[key].simple}.`);
    expect(withNames(`a {${key}:lower} step`, true)).toBe(`a ${NAMES[key].simple.toLowerCase()} step`);
  });

  test("text with no tokens, or an unknown key, stays as written", () => {
    expect(withNames("Press Play.", true)).toBe("Press Play.");
    expect(withNames("{group.missing} and {x}", false)).toBe("{group.missing} and {x}");
  });
});

/** every non-test source file under src, with its comments removed, since a
 *  comment may name a concept in prose without showing it to anyone. */
function sources(): { file: string; text: string }[] {
  const out: { file: string; text: string }[] = [];
  const walk = (dir: string) => {
    for (const entry of readdirSync(dir)) {
      const path = join(dir, entry);
      if (statSync(path).isDirectory()) { walk(path); continue; }
      if (!/\.(ts|tsx)$/.test(entry) || /\.test\.(ts|tsx)$/.test(entry) || /test[A-Z]|setupTests/.test(entry)) continue;
      const file = relative(SRC, path).split("\\").join("/");
      if (file === "vocabulary/names.ts") continue;
      // a generated list of identifiers, such as the reserved names, shows no label.
      if (file.endsWith(".generated.ts")) continue;
      const text = readFileSync(path, "utf8")
        .replace(/\/\*[\s\S]*?\*\//g, "")
        .replace(/(^|[^:"'`\\])\/\/.*$/gm, "$1");
      out.push({ file, text });
    }
  };
  walk(SRC);
  return out;
}

// a name of two words or more, in its own capitals, is distinctive enough to
// find anywhere in a string; in lower case it is ordinary prose ("a time
// limit"). A one-word name is found only as a whole quoted literal or JSX
// text, where it would be a label.
function hardcoded(name: string, text: string): boolean {
  const escaped = name.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");
  if (/\s|-/.test(name)) return new RegExp(`["'\`>][^"'\`<>\\n]*\\b${escaped}\\b`).test(text);
  return new RegExp(`(["'\`])${escaped}\\1|>\\s*${escaped}\\s*<`).test(text);
}

/** labels that read like a name in the map but name something else, by file. */
const UNRELATED: Readonly<Record<string, readonly string[]>> = {
  // the row that picks a hook's phase: Before, During, At or After.
  "features/autos/RunCommandsList.tsx": ["When"],
  // the Then step kinds, Setlist.then, which run a command or another auto: not a When's Then side.
  "features/autos/AddStepMenu.tsx": ["Then"],
  "features/autos/stepDescribe.ts": ["Then"],
  "features/paths/PathItemPanel.tsx": ["When"],
  // a boolean field's two choices.
  "components/form/SchemaForm.tsx": ["Yes", "No"],
  // whether a command drives the robot, in the Library's Drives column and Drives robot choice.
  "features/bindings/BindingLibrary.tsx": ["Yes", "No"],
  "features/bindings/CommandsScreen.tsx": ["Yes", "No"],
  // whether a game pack declares a key.
  "features/packs/PackReference.tsx": ["Required"],
  // the playback button.
  "components/playback/Playback.tsx": ["Pause"],
  // a TrajectoryConstraints field named in a read-back error, as the code spells it,
  // and the Condition and Bias classes that generated and imported code names.
  "code/lowerComposer.ts": ["End velocity", "Condition", "Bias"],
  "code/lowerSetlist.ts": ["Condition"],
  "code/codeName.ts": ["Condition", "Bias"],
  "features/sync/sourceImports.ts": ["Condition", "Bias"],
};

describe("no surface hardcodes a name the map owns", () => {
  const files = sources();
  test.each(KEYS.flatMap((key) => [[key, "simple"], [key, "code"]] as const))("%s (%s)", (key, form) => {
    const name = NAMES[key][form];
    const found = files.filter(({ file, text }) => hardcoded(name, text) && !UNRELATED[file]?.includes(name)).map(({ file }) => file);
    expect(found, `"${name}" is written out; read it from NAMES`).toEqual([]);
  });
});

/** every quoted or template string in `text`, with `${...}` parts removed. */
function literals(text: string): string[] {
  return [...text.matchAll(/"((?:[^"\\\n]|\\.)*)"|`((?:[^`\\]|\\.)*)`|'((?:[^'\\\n]|\\.)*)'/g)]
    .map((match) => (match[1] ?? match[2] ?? match[3]).replace(/\$\{[^}]*\}/g, " "));
}

const ALL_NAMES = [...new Set(KEYS.flatMap((key) => [NAMES[key].simple, NAMES[key].code]))];
const escape = (name: string) => name.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");

/** accessible names written out that read like a name in the map but name another control. */
const OTHER_CONTROLS: readonly string[] = [
  // the radio group that picks a hook's phase: Before, During, At or After.
  "when",
  // the playback button, which lessons also target.
  "pause",
];

describe("no accessible name hardcodes a name the map owns", () => {
  const files = sources();
  test.each(ALL_NAMES)("%s", (name) => {
    const pattern = new RegExp(`(?:^|[^\\w-])${escape(name)}(?:$|[^\\w-])`, "i");
    const found = files.flatMap(({ file, text }) =>
      [...text.matchAll(/(?:aria-label|ariaLabel|inputLabel|aria-description)=\{?\s*(["'`])((?:(?!\1).)*)\1/g)]
        .map((match) => match[2].replace(/\$\{[^}]*\}/g, " ").trim())
        .filter((label) => pattern.test(label) && !OTHER_CONTROLS.includes(label.toLowerCase()))
        .map((label) => `${file}: ${label}`));
    expect(found, `an accessible name spells "${name}"; build it from NAMES`).toEqual([]);
  });
});

// lesson and check text names a control the editor renames as a {key} token. A
// one-word name there is a reference to a control when it is capitalized
// mid-sentence or followed by a word for a part of the editor (Keep menu, No
// side); at a sentence's start it is ordinary prose (Keep the destination).
const SINGLE = ALL_NAMES.filter((name) => !/\s|-/.test(name));
const PART = /^(side|sides|lane|menu|row|option|step|branch|branches|toggle|field|caption)\b/;
/** phrases in lessons where such a word names another control. */
const OTHER_PHRASES: readonly RegExp[] = [
  // the hook editor's When row and its phases.
  /\bWhen (to )?(Before|During|At|After)\b/, /\bunder When\b/,
  // the playback button.
  /\bthen Pause\b/, /\bPause or\b/, /\bPlay becomes Pause\b/,
];

describe("lessons name every renamed control through a token", () => {
  const lessons = sources().filter(({ file }) => file.startsWith("tutorial/"));
  test.each(SINGLE)("%s", (name) => {
    const found: string[] = [];
    const pattern = new RegExp(`(^|[^{.\\w])${escape(name)}\\b(?!\\.\\w|\\()`, "g");
    for (const { file, text } of lessons) {
      for (const line of literals(text)) {
        if (!/[a-z] [a-z]/.test(line) || OTHER_PHRASES.some((phrase) => phrase.test(line))) continue;
        for (const match of line.matchAll(pattern)) {
          const before = line.slice(0, match.index + match[1].length).trimEnd();
          const after = line.slice(match.index + match[0].length).trimStart();
          if (before !== "" && !/[.?!:]$/.test(before) || PART.test(after)) found.push(`${file}: ${line}`);
        }
      }
    }
    expect(found, `a lesson writes out "${name}"; write it as a {key} token`).toEqual([]);
  });
});
