import { afterEach, describe, expect, test } from "vitest";
import { chordLabel, chordOf, chordText, chordsOverlap, parseChord, pressExtra, setKeyboardLayout, watchKeyboardLayout } from "./chord";

const press = (key: string, init: KeyboardEventInit = {}) => new KeyboardEvent("keydown", { key, ...init });

describe("recording a press", () => {
  test("letters are stored lower case with Shift as a modifier", () => {
    expect(chordOf(press("Z", { code: "KeyZ", ctrlKey: true, shiftKey: true }))).toEqual({ key: "z", ctrl: true, shift: true });
    expect(chordOf(press("x", { code: "KeyX", ctrlKey: true, altKey: true }))).toEqual({ key: "x", ctrl: true, alt: true });
  });

  test("a symbol keeps the character Shift made and drops Shift", () => {
    expect(chordOf(press("+", { code: "Equal", shiftKey: true }))).toEqual({ key: "+" });
    expect(chordOf(press("?", { code: "Slash", shiftKey: true, ctrlKey: true }))).toEqual({ key: "?", ctrl: true });
  });

  test("with Alt, a letter or digit key is named by its position, whatever Option or AltGr types", () => {
    expect(chordOf(press("ß", { code: "KeyS", altKey: true, ctrlKey: true }))).toEqual({ key: "s", ctrl: true, alt: true });
    expect(chordOf(press("¡", { code: "Digit1", altKey: true }))).toEqual({ key: "1", alt: true });
    expect(chordOf(press("z", { code: "KeyW", altKey: true, ctrlKey: true }))).toEqual({ key: "w", ctrl: true, alt: true });
    // Option+E is a dead key on a US Mac.
    expect(chordOf(press("Dead", { code: "KeyE", altKey: true }))).toEqual({ key: "e", alt: true });
  });

  test("the space bar and named keys", () => {
    expect(chordOf(press(" ", { code: "Space", shiftKey: true }))).toEqual({ key: "Space", shift: true });
    expect(chordOf(press("ArrowUp", { altKey: true }))).toEqual({ key: "ArrowUp", alt: true });
    expect(chordOf(press("F2"))).toEqual({ key: "F2" });
  });

  test("a modifier alone or an unnamed key makes no chord", () => {
    for (const key of ["Control", "Shift", "Alt", "Meta", "AltGraph", "Dead", "Process", "Unidentified", ""]) {
      expect(chordOf(press(key, { ctrlKey: true }))).toBeNull();
    }
  });
});

describe("the stored form", () => {
  test.each(["Mod+z", "Mod+Shift+z", "Ctrl+Alt+s", "Ctrl+Shift+x", "Meta+k", "Plus", "=", "Shift+ArrowLeft", "Delete", "Alt+Space", "Mod+/", "F2"])("%s reads back as itself", (text) => {
    expect(chordText(parseChord(text)!)).toBe(text);
  });

  test.each([null, 3, "", "Ctrl+", "Hyper+z", "Ctrl+Ctrl+z", "Mod+Ctrl+z", "Shift", "Ctrl+Control", "Shift+?", "x".repeat(65)])("%j is not a chord", (text) => {
    expect(parseChord(text)).toBeNull();
  });
});

describe("labels", () => {
  afterEach(() => setKeyboardLayout({}));

  test("an Alt chord shows the character on the user's key where the layout is known", () => {
    // AZERTY: the A key sits where a US keyboard has Q.
    const optionA = chordOf(press("æ", { code: "KeyQ", altKey: true }))!;
    expect(chordLabel(optionA, true)).toBe("Option+Q");
    setKeyboardLayout({ q: "a", a: "q", w: "z", z: "w" });
    expect(chordLabel(optionA, true)).toBe("Option+A");
    expect(chordLabel(parseChord("Ctrl+Alt+w")!, false)).toBe("Ctrl+Alt+Z");
    // a chord without Alt is the character typed, so it needs no mapping.
    expect(chordLabel(parseChord("Ctrl+q")!, false)).toBe("Ctrl+Q");
  });

  test("the layout is learned from plain letters typed", () => {
    const stop = watchKeyboardLayout();
    try {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "a", code: "KeyQ" }));
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "x", code: "KeyW", ctrlKey: true }));
      expect(chordLabel(parseChord("Alt+q")!, false)).toBe("Alt+A");
      expect(chordLabel(parseChord("Alt+w")!, false)).toBe("Alt+W");
    } finally { stop(); }
  });

  test("Windows and Linux name Ctrl, Alt and Meta", () => {
    expect(chordLabel(parseChord("Mod+Shift+z")!, false)).toBe("Ctrl+Shift+Z");
    expect(chordLabel(parseChord("Ctrl+Alt+s")!, false)).toBe("Ctrl+Alt+S");
    expect(chordLabel(parseChord("Meta+Shift+ArrowUp")!, false)).toBe("Shift+Meta+Up");
    expect(chordLabel(parseChord("Plus")!, false)).toBe("+");
    expect(chordLabel(parseChord("Escape")!, false)).toBe("Esc");
  });

  test("macOS names Cmd and Option, and Mod is Cmd", () => {
    expect(chordLabel(parseChord("Mod+Shift+z")!, true)).toBe("Shift+Cmd+Z");
    expect(chordLabel(parseChord("Ctrl+Alt+s")!, true)).toBe("Ctrl+Option+S");
    expect(chordLabel(parseChord("Meta+k")!, true)).toBe("Cmd+K");
  });
});

describe("matching", () => {
  test("Mod is Ctrl or Cmd", () => {
    const chord = parseChord("Mod+z")!;
    expect(pressExtra(chord, press("z", { ctrlKey: true }))).toBe(0);
    expect(pressExtra(chord, press("z", { metaKey: true }))).toBe(0);
    expect(pressExtra(chord, press("z"))).toBeNull();
  });

  test("a recorded Ctrl chord needs exactly its modifiers", () => {
    const chord = parseChord("Ctrl+Shift+x")!;
    expect(pressExtra(chord, press("X", { ctrlKey: true, shiftKey: true }))).toBe(0);
    expect(pressExtra(chord, press("x", { ctrlKey: true }))).toBeNull();
    expect(pressExtra(chord, press("X", { metaKey: true, shiftKey: true }))).toBeNull();
    expect(pressExtra(chord, press("X", { ctrlKey: true, shiftKey: true, altKey: true }))).toBeNull();
  });

  test("tolerated modifiers match and are counted", () => {
    const chord = parseChord("Delete")!;
    expect(pressExtra(chord, press("Delete", { ctrlKey: true, shiftKey: true }), ["ctrl", "shift"])).toBe(2);
    expect(pressExtra(chord, press("Delete", { ctrlKey: true }), ["shift"])).toBeNull();
  });

  test("Ctrl or Cmd on the / key's position comments even when the browser names the key Dead, Process or Unidentified", () => {
    const chord = parseChord("Mod+/")!;
    for (const key of ["Dead", "Process", "Unidentified"]) {
      // it matches by the key's place, which ranks below a press whose character is "/".
      expect(pressExtra(chord, press(key, { code: "Slash", ctrlKey: true })), key).toBe(0.5);
      expect(pressExtra(chord, press(key, { code: "Slash", ctrlKey: true, shiftKey: true })), key).toBeNull();
    }
    expect(pressExtra(chord, press("Dead", { code: "Quote", ctrlKey: true }))).toBeNull();
  });

  test("an Alt chord matches a press whose character Option changed", () => {
    expect(pressExtra(parseChord("Ctrl+Alt+s")!, press("ß", { code: "KeyS", ctrlKey: true, altKey: true }))).toBe(0);
  });
});

test("Mod overlaps Ctrl, Cmd and itself; other chords overlap only when equal", () => {
  const c = (text: string) => parseChord(text)!;
  expect(chordsOverlap(c("Mod+c"), c("Ctrl+c"))).toBe(true);
  expect(chordsOverlap(c("Meta+c"), c("Mod+c"))).toBe(true);
  expect(chordsOverlap(c("Mod+c"), c("Mod+c"))).toBe(true);
  expect(chordsOverlap(c("Mod+c"), c("c"))).toBe(false);
  expect(chordsOverlap(c("Mod+c"), c("Mod+Shift+c"))).toBe(false);
  expect(chordsOverlap(c("Ctrl+c"), c("Meta+c"))).toBe(false);
  expect(chordsOverlap(c("Alt+ArrowUp"), c("Alt+ArrowUp"))).toBe(true);
});
