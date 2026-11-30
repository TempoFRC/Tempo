import { capital } from "../../vocabulary/text";
import { useSettingsStore } from "../settings/settingsStore";
// the user's keybinds: for each command and slot, a chord that replaces the
// default or null for none. Saved on their own, versioned, beside settings.
import { useMemo } from "react";
import { create } from "zustand";
import { chordLabel, chordText, chordsOverlap, isMac, parseChord, pressExtra, pressesOf, type Chord, type KeyPress, type Modifier } from "./chord";
import { commandForUnits, COMMANDS, COMMAND_BY_ID, CONTEXTS, LAYERS, defaultChord, groupIds, type CommandSpec, type Scope } from "./commands";
import { loadPersisted, save } from "../../workspace/persist";

export type Slot = 0 | 1;
export const SLOTS: readonly Slot[] = [0, 1];

/** a slot's override: a chord in the stored form, or null for no chord. A missing slot keeps its default. */
export type SlotOverride = string | null;
export type Overrides = Record<string, { 0?: SlotOverride; 1?: SlotOverride }>;

export const KEYBINDS_KEY = "tempo.keybinds.v1";
export const KEYBINDS_FILE = "tempo-keybinds-v1.json";
export const KEYBINDS_VERSION = 1;

export interface StoredKeybinds { version: 1; bindings: Overrides }

/** one bound chord of a command; `custom` is false while the slot keeps its default. */
export interface Binding { slot: Slot; chord: Chord; custom: boolean }

interface KeybindState {
  overrides: Overrides;
  hydrated: boolean;
  /** the saved keybinds came from a newer format; changes apply here and leave that file as it is. */
  newerFile: boolean;
  /** bind `chord` to a slot, or clear it with null. A chord the default already presses clears the override. */
  setChord: (id: string, slot: Slot, chord: Chord | null) => void;
  reset: (id: string) => void;
  resetAll: () => void;
  hydrate: () => Promise<void>;
}

/**
 * the overrides a saved value holds that this build can use. A chord it
 * cannot read, or one `chordProblem` refuses for its command, is dropped
 * and the slot keeps its default. Unknown commands are kept for other builds.
 */
export function readOverrides(value: unknown): Overrides {
  const stored = value as Partial<StoredKeybinds> | null;
  if (!stored || typeof stored !== "object" || stored.version !== KEYBINDS_VERSION) return {};
  const bindings = stored.bindings;
  if (!bindings || typeof bindings !== "object" || Array.isArray(bindings)) return {};
  const out: Overrides = {};
  for (const [id, slots] of Object.entries(bindings)) {
    if (!slots || typeof slots !== "object") continue;
    const command = COMMAND_BY_ID.get(id);
    const entry: { 0?: SlotOverride; 1?: SlotOverride } = {};
    for (const slot of SLOTS) {
      const raw = (slots as Record<string, unknown>)[slot];
      const chord = raw === null ? null : parseChord(raw);
      if (raw === null) entry[slot] = null;
      else if (chord && !(command && (chordProblem(command, chord) || (slot === 0 && command.fixedPrimary)))) entry[slot] = chordText(chord);
    }
    if (entry[0] !== undefined || entry[1] !== undefined) out[id] = entry;
  }
  return out;
}

/** whether a saved value is a keybinds file of a newer format than this build writes. */
function isNewer(value: unknown): boolean {
  const version = (value as { version?: unknown } | null)?.version;
  return typeof version === "number" && version > KEYBINDS_VERSION;
}

export const useKeybindStore = create<KeybindState>((set, get) => {
  const commit = (overrides: Overrides) => {
    set({ overrides });
    if (!get().newerFile) save(KEYBINDS_KEY, KEYBINDS_FILE, { version: KEYBINDS_VERSION, bindings: overrides } satisfies StoredKeybinds);
  };
  return {
    overrides: {},
    hydrated: false,
    newerFile: false,
    setChord: (id, slot, chord) => {
      const command = COMMAND_BY_ID.get(id);
      if (!command || (slot === 0 && command.fixedPrimary)) return;
      const fallback = defaultChord(command, slot);
      const entry = { ...get().overrides[id] };
      // Ctrl+Z recorded where the default is Ctrl-or-Cmd+Z is the default, with everything it lets through.
      if (chord ? fallback && chordsOverlap(chord, fallback) && !(chord.ctrl && chord.meta) : fallback == null) delete entry[slot];
      else entry[slot] = chord ? chordText(chord) : null;
      const overrides = { ...get().overrides };
      if (entry[0] === undefined && entry[1] === undefined) delete overrides[id];
      else overrides[id] = entry;
      commit(overrides);
    },
    reset: (id) => {
      if (!(id in get().overrides)) return;
      const overrides = { ...get().overrides };
      delete overrides[id];
      commit(overrides);
    },
    resetAll: () => {
      // commands this build does not know keep their overrides.
      commit(Object.fromEntries(Object.entries(get().overrides).filter(([id]) => !COMMAND_BY_ID.has(id))));
    },
    hydrate: async () => {
      const stored = await loadPersisted<unknown>(KEYBINDS_KEY, KEYBINDS_FILE);
      set({ overrides: readOverrides(stored), newerFile: isNewer(stored), hydrated: true });
    },
  };
});

/** the chords bound to `command` under `overrides`, primary first. */
export function bindingsOf(command: CommandSpec, overrides: Overrides): Binding[] {
  const entry = overrides[command.id];
  const out: Binding[] = [];
  for (const slot of SLOTS) {
    const override = slot === 0 && command.fixedPrimary ? undefined : entry?.[slot];
    if (override === undefined) {
      const chord = defaultChord(command, slot);
      if (chord) out.push({ slot, chord, custom: false });
    } else if (override !== null) {
      const chord = parseChord(override);
      if (chord) out.push({ slot, chord, custom: true });
    }
  }
  return out;
}

export function isCustomized(command: CommandSpec, overrides: Overrides): boolean {
  const entry = overrides[command.id];
  return entry !== undefined && (entry[0] !== undefined || entry[1] !== undefined);
}

/** a command a handler decides between, and optionally the modifiers its default chords let through there. */
export type Candidate = string | { id: string; tolerate?: readonly Modifier[] };

/**
 * which of `candidates` a key press runs, or null: the one whose chord it
 * matches most exactly, the earlier on a tie. A default chord also matches
 * with the modifiers its command tolerates, unless the candidate names its
 * own; a chord the user recorded matches only as recorded.
 */
export function commandFor(event: KeyPress, candidates: readonly Candidate[], overrides = useKeybindStore.getState().overrides): string | null {
  let best: { id: string; extra: number } | null = null;
  for (const candidate of candidates) {
    const id = typeof candidate === "string" ? candidate : candidate.id;
    const command = COMMAND_BY_ID.get(id);
    if (!command) continue;
    const tolerate = (typeof candidate === "string" ? undefined : candidate.tolerate) ?? command.tolerate ?? [];
    for (const binding of bindingsOf(command, overrides)) {
      const extra = binding.custom ? pressExtra(binding.chord, event) : pressExtra(binding.chord, event, tolerate, command.byPosition);
      if (extra !== null && (best === null || extra < best.extra)) best = { id, extra };
    }
  }
  return best?.id ?? null;
}

/** the command a press runs in a handler, which decides between every command it hears. */
export function commandIn(event: KeyPress, scope: Scope, overrides?: Overrides): string | null {
  return commandFor(event, groupIds(scope), overrides);
}

/** the chords of a command as the user reads them, or [] when it has none. */
export function chordsOf(id: string, overrides = useKeybindStore.getState().overrides): Chord[] {
  const command = COMMAND_BY_ID.get(id);
  return command ? bindingsOf(command, overrides).map((binding) => binding.chord) : [];
}

/** a command's first chord as the user reads it, or null when it has none. */
export function keyLabel(id: string, overrides = useKeybindStore.getState().overrides, mac = isMac()): string | null {
  const chord = chordsOf(id, overrides)[0];
  return chord ? chordLabel(chord, mac) : null;
}

/** `text` with the command's first chord after it in brackets, as a tooltip names a shortcut. */
export function withKey(text: string, id: string, overrides = useKeybindStore.getState().overrides, mac = isMac()): string {
  const label = keyLabel(id, overrides, mac);
  return label ? `${text} (${label})` : text;
}

/** whether every one of `ids` keeps its default chords. */
export function allDefault(ids: readonly string[], overrides = useKeybindStore.getState().overrides): boolean {
  return ids.every((id) => { const command = COMMAND_BY_ID.get(id); return !command || !isCustomized(command, overrides); });
}

/**
 * what a pair of move commands' keys do, each named on its own, such as "Page
 * Up moves it up and Page Down moves it down", or "" when neither has a key.
 */
export function moveKeysText(upId: string, downId: string, overrides = useKeybindStore.getState().overrides, mac = isMac()): string {
  const up = keyLabel(upId, overrides, mac), down = keyLabel(downId, overrides, mac);
  return [up && `${up} moves it up`, down && `${down} moves it down`].filter(Boolean).join(" and ");
}

/** a command's chords, following the user's changes. */
export function useChords(id: string): Chord[] {
  const overrides = useKeybindStore((state) => state.overrides);
  return useMemo(() => chordsOf(id, overrides), [id, overrides]);
}


/** chords in the form `aria-keyshortcuts` takes; a Ctrl-or-Cmd chord lists both. */
export function ariaShortcuts(chords: readonly Chord[]): string {
  return chords.flatMap((chord) => {
    const key = chord.key === "Space" ? "Space" : [...chord.key].length === 1 ? chord.key.toUpperCase() : chord.key;
    const rest = [chord.alt && "Alt", chord.shift && "Shift"].filter(Boolean) as string[];
    const heads = chord.mod ? [["Control"], ["Meta"]] : [[chord.ctrl && "Control", chord.meta && "Meta"].filter(Boolean) as string[]];
    return heads.map((head) => [...head, ...rest, key].join("+"));
  }).join(" ");
}

/**
 * a command's shortcut that a press of it does not reach. `exclusive` when
 * one handler decides between the two, so only one of them can run; else
 * one handler is stacked over the other and takes the key while its element
 * has focus.
 */
export interface Conflict {
  id: string; slot: Slot; other: CommandSpec; exclusive: boolean;
  /** for stacked handlers, the one that hears the key first and the one under it. */
  layer: readonly [Scope, Scope] | null;
}

/**
 * the shortcuts a press of does not run their command, found by pressing
 * each one through the handlers that hear it, as a key press would be. Both
 * commands of a pair are listed. The defaults share keys between stacked
 * handlers, the list's arrows and the page's nudges, so a pair counts only
 * when one of its shortcuts is the user's. Escape on a command that always
 * cancels with it is left out: those stack, the field's pan first.
 */
export function findConflicts(overrides: Overrides): Conflict[] {
  const out = new Map<string, Conflict>();
  const add = (command: CommandSpec, slot: Slot, other: CommandSpec, layer: readonly [Scope, Scope] | null) => {
    const key = `${command.id} ${slot} ${other.id}`;
    const seen = out.get(key);
    if (!seen || (!layer && !seen.exclusive)) out.set(key, { id: command.id, slot, other, exclusive: !layer, layer });
  };
  for (const command of COMMANDS) {
    // every handler that hears the command's keys, and whether it alone decides.
    const places: { scope: Scope; layer: readonly [Scope, Scope] | null }[] = [
      ...command.scopes.map((scope) => ({ scope, layer: null })),
      ...LAYERS.flatMap((layer) => command.scopes.includes(layer[0]) ? [{ scope: layer[1], layer }]
        : command.scopes.includes(layer[1]) ? [{ scope: layer[0], layer }] : []),
    ];
    for (const binding of bindingsOf(command, overrides)) {
      if (binding.slot === 0 && command.fixedPrimary) continue;
      for (const press of pressesOf(binding.chord)) {
        for (const place of places) {
          const winner = commandIn(press, place.scope, overrides);
          if (!winner || winner === command.id) continue;
          const other = COMMAND_BY_ID.get(winner)!;
          for (const taken of bindingsOf(other, overrides)) {
            if ((taken.slot === 0 && other.fixedPrimary) || !(binding.custom || taken.custom)) continue;
            const reaches = taken.custom ? pressExtra(taken.chord, press) : pressExtra(taken.chord, press, other.tolerate ?? [], other.byPosition);
            if (reaches === null) continue;
            add(command, binding.slot, other, place.layer);
            add(other, taken.slot, command, place.layer);
          }
        }
      }
    }
  }
  return [...out.values()];
}

/** a command a new chord would share, the slots of its that the chord takes, and how the two handlers meet. */
export interface ChordClash { command: CommandSpec; slots: Slot[]; exclusive: boolean; layer: readonly [Scope, Scope] | null }

/** the conflicts binding `chord` to `id`'s slot would bring, each with the other command's slots it involves. */
export function conflictsWith(id: string, slot: Slot, chord: Chord, overrides: Overrides): ChordClash[] {
  const next = { ...overrides, [id]: { ...overrides[id], [slot]: chordText(chord) } };
  const before = new Set(findConflicts(overrides).map((c) => `${c.id} ${c.slot} ${c.other.id}`));
  const found = findConflicts(next).filter((c) => !before.has(`${c.id} ${c.slot} ${c.other.id}`)
    && ((c.id === id && c.slot === slot) || c.other.id === id));
  const byOther = new Map<string, ChordClash>();
  for (const conflict of found) {
    const other = conflict.id === id ? conflict.other : COMMAND_BY_ID.get(conflict.id)!;
    if (other.id === id) continue;
    const entry = byOther.get(other.id) ?? { command: other, slots: [], exclusive: false, layer: conflict.layer };
    if (conflict.id === other.id && !entry.slots.includes(conflict.slot)) entry.slots.push(conflict.slot);
    entry.exclusive ||= conflict.exclusive;
    entry.layer ??= conflict.layer;
    byOther.set(other.id, entry);
  }
  return [...byOther.values()];
}

const TEXT_EDITING = new Set(["x", "c", "v", "a", "ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown", "Home", "End", "Backspace", "Delete"]);
const TEXT_HISTORY = new Set(["z", "y"]);

/**
 * why a chord cannot be bound to `command`, or null when it can.
 * - Escape, with or without modifiers, always cancels, and Tab moves focus.
 * - Enter and Space, alone or with Shift, press the focused button, except
 *   on a list row.
 * - A command that runs while a text or code editor has focus needs Ctrl
 *   or Cmd, and not Ctrl with Alt, which types characters on many
 *   keyboards. It leaves the editor's cut, copy, paste, select all and
 *   cursor keys alone, and Comment lines leaves its undo and redo too.
 */
export function chordProblem(command: CommandSpec, chord: Chord): string | null {
  const plain = !chord.mod && !chord.ctrl && !chord.alt && !chord.meta;
  if (chord.key === "Escape") return "Escape is kept for cancelling and closing.";
  if (chord.key === "Tab") return "Tab moves between controls.";
  if ((chord.key === "Enter" || chord.key === "Space") && plain && !command.onRow) return `${chord.key === "Enter" ? "Enter" : "Space"} presses the focused button.`;
  if (command.inText) {
    if (!chord.mod && !chord.ctrl && !chord.meta) return "Add Ctrl or Cmd, so typing in a text field is left alone.";
    if (chord.ctrl && chord.alt && !chord.meta) return "Ctrl+Alt types characters on many keyboards.";
    if (!chord.alt && (TEXT_EDITING.has(chord.key) || (command.context === "code" && TEXT_HISTORY.has(chord.key)))) {
      return "Text and code editors use this for their own editing.";
    }
  }
  return null;
}

/** whether a key press cancels a drag in progress: Escape, Undo's shortcut, or with `redo` Redo's too. */
export function cancelsDrag(event: KeyPress, redo = false): boolean {
  return event.key === "Escape" || commandFor(event, redo ? ["undo", "redo"] : ["undo"]) !== null;
}

const FOCUSED: Record<Scope, string> = {
  field: "The focused field", pathRows: "A focused waypoint row", pathGrip: "A focused reorder grip", stepRows: "A focused step row",
  poseRows: "A focused Waypoints row",
  paths: "The Paths page", autos: "The Autos page", waypoints: "The Waypoints page", code: "The code editor",
};

/** labels in a list, each with its group where two would read the same, joined as "A, B and C". */
function listOf(commands: readonly CommandSpec[]): string {
  const labels = commands.map((command) => commands.some((other) => other !== command && other.label === command.label)
    ? `${command.label} (${CONTEXTS.find((context) => context.id === command.context)?.label ?? command.context})` : command.label);
  return labels.length > 1 ? `${labels.slice(0, -1).join(", ")} and ${labels.at(-1)}` : labels[0] ?? "";
}


/**
 * how commands of stacked handlers share a key with `mine`, in one sentence:
 * the handler on top runs its command while its element has focus, and the
 * commands under it run everywhere else. Leave pan mode listens on the
 * window while the field pans. A focused element's handler sits on top of
 * page handlers only, so `mine` is on top of every stacked clash or under
 * every one. "" when no clash is between stacked handlers.
 */
export function keptTogether(mine: CommandSpec, clashes: readonly ChordClash[]): string {
  mine = commandForUnits(mine, useSettingsStore.getState());
  clashes = clashes.map((clash) => ({ ...clash, command: commandForUnits(clash.command, useSettingsStore.getState()) }));
  const stacked = clashes.flatMap((clash) => clash.layer ? [{ command: clash.command, top: clash.layer[0] }] : []);
  if (stacked.length === 0) return "";
  const pans = (command: CommandSpec) => command.id === "field.leavePan";
  const onTop = (command: CommandSpec, scope: Scope) => pans(command)
    ? `while the field pans, ${command.label} takes the key wherever focus is`
    : `${FOCUSED[scope].charAt(0).toLowerCase()}${FOCUSED[scope].slice(1)} runs ${command.label}`;
  if (mine.scopes.includes(stacked[0].top)) {
    const under = stacked.map((clash) => clash.command);
    const rest = pans(mine) ? "the rest of the time" : "everywhere else";
    return `${capital(onTop(mine, stacked[0].top))}, and ${listOf(under)} ${under.length > 1 ? "run" : "runs"} ${rest}.`;
  }
  const tops = stacked.map((clash) => onTop(clash.command, clash.top));
  const rest = stacked.some((clash) => pans(clash.command)) ? "the rest of the time" : "everywhere else";
  if (tops.length === 1) return `${capital(tops[0])}, and ${mine.label} runs ${rest}.`;
  return `${capital(`${tops.slice(0, -1).join(", ")}, and ${tops.at(-1)}`)}; ${mine.label} runs ${rest}.`;
}
