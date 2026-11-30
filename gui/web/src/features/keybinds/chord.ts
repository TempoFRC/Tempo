// a key chord: one key and the modifiers held with it, as the keybind
// registry stores, shows and matches it.

export type Modifier = "ctrl" | "alt" | "shift" | "meta";

export interface Chord {
  /** the key as `KeyboardEvent.key` names it, letters lower case, the space bar as "Space". */
  key: string;
  /** Ctrl or Cmd, either one: the platform's command key. Only default bindings use it. */
  mod?: boolean;
  ctrl?: boolean;
  alt?: boolean;
  shift?: boolean;
  meta?: boolean;
}

/** keys that only report a modifier going down. */
const MODIFIER_KEYS = new Set(["Control", "Alt", "AltGraph", "Shift", "Meta", "OS", "Hyper", "Super", "CapsLock", "Fn", "FnLock"]);
/** keys that name no key: a dead key, an IME's composition, or a key the browser cannot identify. */
const UNNAMED_KEYS = new Set(["Dead", "Process", "Unidentified", "Compose"]);

export function isMac(): boolean {
  if (typeof navigator === "undefined") return false;
  const platform = (navigator as Navigator & { userAgentData?: { platform?: string } }).userAgentData?.platform ?? navigator.platform ?? "";
  return /mac|iphone|ipad|ipod/i.test(platform);
}

/** a printable character other than a letter or the space bar: Shift is part of how it is typed. */
function isSymbol(key: string): boolean {
  return [...key].length === 1 && key.toLowerCase() === key.toUpperCase();
}

function normalKey(key: string): string {
  if (key === " " || key === "Spacebar") return "Space";
  if (key === "Esc") return "Escape";
  if (key === "Del") return "Delete";
  if (key === "Up" || key === "Down" || key === "Left" || key === "Right") return `Arrow${key}`;
  return [...key].length === 1 ? key.toLowerCase() : key;
}

export type KeyPress = Pick<KeyboardEvent, "key" | "code" | "ctrlKey" | "altKey" | "shiftKey" | "metaKey">;

/** a letter or digit key's position, "q" for KeyQ, or null for any other key. */
function positionOf(code: string | undefined): string | null {
  const match = /^Key([A-Z])$/.exec(code ?? "") ?? /^Digit([0-9])$/.exec(code ?? "");
  return match ? match[1].toLowerCase() : null;
}

/**
 * the key a press names. With Alt held, a letter or digit key is named by
 * its position on a US keyboard, because Option on macOS and AltGr
 * elsewhere change the character it types; `chordLabel` shows the
 * character on the user's own key where it is known.
 */
function keyOf(event: KeyPress, byPosition: boolean): string {
  const key = normalKey(event.key);
  if (!byPosition || !event.altKey) return key;
  return positionOf(event.code) ?? key;
}

/** the base character each letter and digit key types on this keyboard, by position. */
const layout = new Map<string, string>();

/**
 * learns the keyboard's layout: from the browser's layout map where it
 * offers one, and from every plain letter or digit typed.
 */
export function watchKeyboardLayout(): () => void {
  const learn = (event: KeyboardEvent) => {
    if (event.altKey || event.ctrlKey || event.metaKey) return;
    const position = positionOf(event.code);
    if (position && [...event.key].length === 1) layout.set(position, event.key.toLowerCase());
  };
  const keyboard = (navigator as Navigator & { keyboard?: { getLayoutMap?: () => Promise<Map<string, string>> } }).keyboard;
  void keyboard?.getLayoutMap?.().then((map) => map.forEach((key, code) => {
    const position = positionOf(code);
    if (position && !layout.has(position)) layout.set(position, key.toLowerCase());
  })).catch(() => { /* the layout map needs a secure, focused page. */ });
  window.addEventListener("keydown", learn, true);
  return () => window.removeEventListener("keydown", learn, true);
}

/** replaces what has been learned of the layout; for tests. */
export function setKeyboardLayout(entries: Record<string, string>): void {
  layout.clear();
  for (const [position, key] of Object.entries(entries)) layout.set(position, key);
}

/**
 * the chord a key press makes. Shift is dropped for symbols such as "+" and
 * "?", whose character already says whether Shift was down. Null for a press
 * of a modifier alone, or of a key the browser cannot name and Alt does not
 * place.
 */
export function chordOf(event: KeyPress): Chord | null {
  if (!event.key || MODIFIER_KEYS.has(event.key)) return null;
  // Option+E and other dead keys on macOS still name their position.
  const key = keyOf(event, true);
  if (UNNAMED_KEYS.has(key)) return null;
  const chord: Chord = { key };
  if (event.ctrlKey) chord.ctrl = true;
  if (event.altKey) chord.alt = true;
  if (event.metaKey) chord.meta = true;
  if (event.shiftKey && !isSymbol(key)) chord.shift = true;
  return chord;
}

const TOKENS: Record<string, keyof Omit<Chord, "key">> = { Mod: "mod", Ctrl: "ctrl", Alt: "alt", Shift: "shift", Meta: "meta" };

/** the stored form: modifiers in a fixed order, then the key, joined by "+"; "Plus" is the + key. */
export function chordText(chord: Chord): string {
  const parts: string[] = [];
  if (chord.mod) parts.push("Mod");
  if (chord.ctrl) parts.push("Ctrl");
  if (chord.alt) parts.push("Alt");
  if (chord.shift) parts.push("Shift");
  if (chord.meta) parts.push("Meta");
  parts.push(chord.key === "+" ? "Plus" : chord.key);
  return parts.join("+");
}

/** reads the stored form back, or null for text that is not a chord. */
export function parseChord(text: unknown): Chord | null {
  if (typeof text !== "string" || text.length === 0 || text.length > 64) return null;
  const parts = text.split("+");
  const last = parts.pop()!;
  if (!last) return null;
  const chord: Chord = { key: last === "Plus" ? "+" : normalKey(last) };
  for (const part of parts) {
    const flag = TOKENS[part];
    if (!flag || chord[flag]) return null;
    chord[flag] = true;
  }
  if (chord.mod && (chord.ctrl || chord.meta)) return null;
  if (MODIFIER_KEYS.has(chord.key) || UNNAMED_KEYS.has(chord.key)) return null;
  if (chord.shift && isSymbol(chord.key)) return null;
  return chord;
}

export function sameChord(a: Chord, b: Chord): boolean {
  return chordText(a) === chordText(b);
}

/** whether one key press can match both chords: Mod meets Ctrl, Cmd and itself. */
export function chordsOverlap(a: Chord, b: Chord): boolean {
  if (a.key !== b.key || !!a.alt !== !!b.alt || !!a.shift !== !!b.shift) return false;
  if (a.mod || b.mod) {
    const other = a.mod ? b : a;
    return !!other.mod || !!other.ctrl || !!other.meta;
  }
  return !!a.ctrl === !!b.ctrl && !!a.meta === !!b.meta;
}

const KEY_NAMES: Record<string, string> = {
  ArrowUp: "Up", ArrowDown: "Down", ArrowLeft: "Left", ArrowRight: "Right",
  Escape: "Esc", Delete: "Delete", Backspace: "Backspace", Space: "Space", Enter: "Enter",
  PageUp: "Page Up", PageDown: "Page Down", "+": "+", "-": "-",
};

/** the chord as the user reads it on this platform, such as "Ctrl+Shift+Z" or "Cmd+Shift+Z". */
export function chordLabel(chord: Chord, mac = isMac()): string {
  const parts: string[] = [];
  if (chord.ctrl || (chord.mod && !mac)) parts.push("Ctrl");
  if (chord.alt) parts.push(mac ? "Option" : "Alt");
  if (chord.shift) parts.push("Shift");
  if (chord.meta || (chord.mod && mac)) parts.push(mac ? "Cmd" : "Meta");
  // an Alt chord's letter is a position; show the character on the user's key.
  const key = chord.alt && /^[a-z0-9]$/.test(chord.key) ? layout.get(chord.key) ?? chord.key : chord.key;
  const name = KEY_NAMES[key] ?? ([...key].length === 1 ? key.toUpperCase() : key);
  parts.push(name);
  return parts.join("+");
}

/**
 * how closely `event` presses `chord`: null when it does not, else the count
 * of tolerated modifiers that were down, and a half more when only the key's
 * place matched, so an exact press can win over a looser one. `tolerate`
 * names modifiers whose state does not matter. A chord with Ctrl or Cmd also
 * matches a symbol's US-layout position, since layouts that move "/" still
 * leave Ctrl+/ where it is on a US keyboard.
 */
export function pressExtra(chord: Chord, event: KeyPress, tolerate: readonly Modifier[] = [], byPosition = false): number | null {
  const commandKey = chord.mod || chord.ctrl || chord.meta;
  const atUsPosition = !!commandKey && !event.shiftKey && US_CODES[chord.key] !== undefined && event.code === US_CODES[chord.key];
  // a dead or composing key at the symbol's position still presses it.
  const pressed = chordOf(event) ?? (atUsPosition ? chordOf({ key: chord.key, code: event.code, ctrlKey: event.ctrlKey,
    altKey: event.altKey, shiftKey: event.shiftKey, metaKey: event.metaKey }) : null);
  if (!pressed) return null;
  // a chord without Alt, pressed with a tolerated Alt, is matched by the character typed,
  // and a chord by position by the key's place.
  const typed = chord.alt ? pressed.key : keyOf(event, false);
  const key = byPosition ? positionOf(event.code) ?? typed : typed;
  if (key !== chord.key && !atUsPosition) return null;
  // a press that reaches the chord only by the key's place ranks below one
  // whose character is the chord's, so Ctrl+V pastes where B's place types V.
  let extra = typed === chord.key ? 0 : 0.5;
  const check = (modifier: Modifier, wanted: boolean, down: boolean) => {
    if (wanted === down) return true;
    if (down && tolerate.includes(modifier)) { extra++; return true; }
    return false;
  };
  if (chord.mod) {
    if (!pressed.ctrl && !pressed.meta) return null;
  } else {
    if (!check("ctrl", !!chord.ctrl, !!pressed.ctrl)) return null;
    if (!check("meta", !!chord.meta, !!pressed.meta)) return null;
  }
  if (!check("alt", !!chord.alt, !!pressed.alt)) return null;
  if (!isSymbol(chord.key) && !check("shift", !!chord.shift, event.shiftKey)) return null;
  return extra;
}

/**
 * Key combinations that match `chord` exactly. Ctrl-or-Cmd produces two
 * combinations, one with each modifier; other chords produce one.
 */
export function pressesOf(chord: Chord): KeyPress[] {
  const letter = /^[a-z]$/.test(chord.key), digit = /^[0-9]$/.test(chord.key);
  const code = letter ? `Key${chord.key.toUpperCase()}` : digit ? `Digit${chord.key}` : chord.key === "Space" ? "Space"
    : US_CODES[chord.key] ?? ([...chord.key].length === 1 ? "" : chord.key);
  const key = chord.key === "Space" ? " " : letter && chord.shift ? chord.key.toUpperCase() : chord.key;
  const base = { key, code, altKey: !!chord.alt, shiftKey: !!chord.shift };
  return chord.mod
    ? [{ ...base, ctrlKey: true, metaKey: false }, { ...base, ctrlKey: false, metaKey: true }]
    : [{ ...base, ctrlKey: !!chord.ctrl, metaKey: !!chord.meta }];
}

const US_CODES: Record<string, string> = {
  "/": "Slash", "\\": "Backslash", ";": "Semicolon", "'": "Quote", ",": "Comma", ".": "Period",
  "[": "BracketLeft", "]": "BracketRight", "`": "Backquote", "-": "Minus", "=": "Equal",
};
