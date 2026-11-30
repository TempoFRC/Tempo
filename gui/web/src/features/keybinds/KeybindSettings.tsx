import { usePracticeView } from "../../tutorial/controlState";
import { readPracticeForm, usePracticeForm } from "../../tutorial/formDrafts";
import { useMeasurements } from "../../units/useMeasurements";
import { useSettingsStore } from "../settings/settingsStore";
// Settings' Shortcuts tab: every command grouped by where it applies, with
// its two chords, a recorder for each, conflicts, and resets.
import { useEffect, useMemo, useRef, useState, type KeyboardEvent } from "react";
import { Button } from "../../components/Button";
import { IconButton } from "../../components/IconButton";
import { Icon } from "../../components/Icon";
import { InfoHint } from "../../components/InfoHint";
import { SearchInput } from "../../components/form/SearchInput";
import { chordLabel, chordOf, chordsOverlap, isMac, type Chord } from "./chord";
import { COMMANDS, CONTEXTS, commandForUnits, type CommandSpec } from "./commands";
import {
  SLOTS, bindingsOf, chordProblem, conflictsWith, findConflicts, isCustomized, keptTogether, useKeybindStore,
  type ChordClash, type Conflict, type Overrides, type Slot,
} from "./keybindStore";
import "./keybindSettings.css";

interface Recording { id: string; slot: Slot }
/** what a finished recording is waiting on: a chord another command uses, or a reason it cannot be bound. */
type Outcome =
  | { kind: "conflict"; id: string; slot: Slot; chord: Chord; others: ChordClash[] }
  | { kind: "problem"; id: string; message: string };

const contextLabel = (id: string) => CONTEXTS.find((context) => context.id === id)?.label ?? id;
const named = (command: CommandSpec) => `${commandForUnits(command, useSettingsStore.getState()).label} (${contextLabel(command.context)})`;
const SLOT_NAMES = ["shortcut", "second shortcut"] as const;

function matchesQuery(command: CommandSpec, overrides: Overrides, query: string, mac: boolean): boolean {
  const q = query.trim().toLowerCase();
  if (!q) return true;
  const text = [command.label, contextLabel(command.context), ...bindingsOf(command, overrides).map((b) => chordLabel(b.chord, mac))]
    .join(" ").toLowerCase();
  return q.split(/\s+/).every((word) => text.includes(word));
}

const slotButton = (id: string, slot: Slot) => document.querySelector<HTMLButtonElement>(`[data-command="${id}"] [data-slot="${slot}"]`);

export function KeybindSettings() {
  const { preferences } = useMeasurements();
  const overrides = useKeybindStore((state) => state.overrides);
  const newerFile = useKeybindStore((state) => state.newerFile);
  const [query, setQuery] = useState(() => readPracticeForm("keybindQuery") ?? "");
  usePracticeForm("keybindQuery", query);
  const [recording, setRecording] = useState<Recording | null>(null);
  usePracticeView("keybindRecording", recording);
  const [outcome, setOutcome] = useState<Outcome | null>(null);
  const [confirmReset, setConfirmReset] = useState(false);
  const [onlyConflicts, setOnlyConflicts] = useState(false);
  const resetButton = useRef<HTMLButtonElement>(null);
  const search = useRef<HTMLDivElement>(null);
  const confirm = useRef<HTMLDivElement>(null);
  const mac = useMemo(() => isMac(), []);
  const conflicts = useMemo(() => findConflicts(overrides), [overrides]);
  const conflicted = new Set(conflicts.map((conflict) => conflict.id));
  const anyCustom = COMMANDS.some((command) => isCustomized(command, overrides));
  const shown = COMMANDS.map((command) => commandForUnits(command, preferences)).filter((command) => matchesQuery(command, overrides, query, mac)
    && (!onlyConflicts || conflicted.has(command.id)));

  useEffect(() => { if (onlyConflicts && conflicts.length === 0) setOnlyConflicts(false); }, [onlyConflicts, conflicts.length]);
  useEffect(() => { if (confirmReset) confirm.current?.querySelector<HTMLButtonElement>("button")?.focus(); }, [confirmReset]);

  // a control that disappears hands focus to the one it stood for, so keys, Escape included, stay in the dialog.
  const refocus = (target: () => HTMLElement | null | undefined) => requestAnimationFrame(() => {
    const element = target();
    if (element && !(element as HTMLButtonElement).disabled) element.focus();
    else search.current?.querySelector("input")?.focus();
  });
  const closeReset = () => { setConfirmReset(false); refocus(() => resetButton.current); };

  const finish = (command: CommandSpec, slot: Slot, chord: Chord) => {
    setRecording(null);
    const problem = chordProblem(command, chord);
    const other = bindingsOf(command, overrides).find((binding) => binding.slot !== slot);
    if (problem || (other && chordsOverlap(other.chord, chord))) {
      setOutcome({ kind: "problem", id: command.id, message: problem ?? `Already this command's ${SLOT_NAMES[other!.slot]}.` });
      return;
    }
    const others = conflictsWith(command.id, slot, chord, overrides);
    if (others.length > 0) { setOutcome({ kind: "conflict", id: command.id, slot, chord, others }); return; }
    setOutcome(null);
    useKeybindStore.getState().setChord(command.id, slot, chord);
  };

  const resolve = (choice: "replace" | "keep" | "cancel") => {
    if (outcome?.kind !== "conflict") return;
    const store = useKeybindStore.getState();
    if (choice === "replace") for (const other of outcome.others) for (const slot of other.slots) store.setChord(other.command.id, slot, null);
    if (choice !== "cancel") store.setChord(outcome.id, outcome.slot, outcome.chord);
    setOutcome(null);
    refocus(() => slotButton(outcome.id, outcome.slot));
  };

  return (
    <div className="keybinds">
      <div className="keybinds__toolbar">
        <div ref={search} className="keybinds__search">
          <SearchInput value={query} onChange={setQuery} placeholder="Search shortcuts" aria-label="Search shortcuts" width={260} />
        </div>
        <InfoHint text="Click a shortcut and press the new keys, with any of Ctrl, Alt, Shift and Cmd. Escape cancels. Each command takes two shortcuts. A shortcut never runs while typing in a text field." />
        <span className="keybinds__spacer" />
        {conflicts.length > 0 && <Button variant="ghost" active={onlyConflicts} aria-pressed={onlyConflicts}
          className="keybinds__conflict-filter" onClick={() => setOnlyConflicts((value) => !value)}>
          <Icon name="warning" size={14} />{`${conflicted.size} in conflict`}
        </Button>}
      </div>
      {newerFile && <p className="keybinds__note">A newer version of Tempo saved these keybinds. Changes made here are not saved.</p>}
      {shown.length === 0 && <p className="keybinds__empty">{`No shortcuts match "${query.trim()}".`}</p>}
      {CONTEXTS.map((context) => {
        const commands = shown.filter((command) => command.context === context.id);
        if (commands.length === 0) return null;
        return <section key={context.id} className="keybinds__group" aria-label={context.label}>
          <h3 className="tempo-section-label">{context.label}</h3>
          <div role="list" className="keybinds__list">
            {commands.map((command) => <CommandRow key={command.id} command={command} overrides={overrides} mac={mac}
              recording={recording?.id === command.id ? recording.slot : null}
              outcome={outcome?.id === command.id ? outcome : null}
              conflicts={conflicts.filter((conflict) => conflict.id === command.id)}
              onRecord={(slot) => { setOutcome(null); setRecording({ id: command.id, slot }); }}
              onStop={() => setRecording(null)}
              onChord={(slot, chord) => finish(command, slot, chord)}
              onClear={(slot) => {
                setRecording(null); setOutcome(null); useKeybindStore.getState().setChord(command.id, slot, null);
                refocus(() => slotButton(command.id, slot));
              }}
              onReset={() => { useKeybindStore.getState().reset(command.id); refocus(() => slotButton(command.id, command.fixedPrimary ? 1 : 0)); }}
              onResolve={resolve} />)}
          </div>
        </section>;
      })}
      <section className="keybinds__group" aria-label="Reset">
        <h3 className="tempo-section-label">Reset</h3>
        <div className="keybinds__list">
          <div className="keybinds__row keybinds__row--reset">
            <div className="keybinds__label"><span>All shortcuts</span></div>
            {!confirmReset && <Button ref={resetButton} size="sm" disabled={!anyCustom} onClick={() => setConfirmReset(true)}>Reset all</Button>}
          </div>
          {confirmReset && <div ref={confirm} className="keybinds__confirm" role="group" aria-label="Reset all shortcuts"
            onKeyDown={(event) => { if (event.key === "Escape") { event.preventDefault(); closeReset(); } }}>
            <p>Put every shortcut back to its default?</p>
            <div className="keybinds__actions">
              <Button size="sm" onClick={closeReset}>Cancel</Button>
              <Button size="sm" variant="danger" onClick={() => { useKeybindStore.getState().resetAll(); setOutcome(null); closeReset(); }}>Reset all</Button>
            </div>
          </div>}
        </div>
      </section>
    </div>
  );
}

function CommandRow({ command, overrides, mac, recording, outcome, conflicts, onRecord, onStop, onChord, onClear, onReset, onResolve }: {
  command: CommandSpec; overrides: Overrides; mac: boolean; recording: Slot | null; outcome: Outcome | null;
  conflicts: Conflict[];
  onRecord: (slot: Slot) => void; onStop: () => void; onChord: (slot: Slot, chord: Chord) => void; onClear: (slot: Slot) => void;
  onReset: () => void; onResolve: (choice: "replace" | "keep" | "cancel") => void;
}) {
  const bindings = bindingsOf(command, overrides);
  const custom = isCustomized(command, overrides);
  const others = [...new Map(conflicts.map((conflict) => [conflict.other.id, conflict.other])).values()];
  const prompt = useRef<HTMLDivElement>(null);
  useEffect(() => {
    if (outcome?.kind === "conflict") prompt.current?.querySelector<HTMLButtonElement>("[data-primary]")?.focus();
  }, [outcome]);
  const exclusive = outcome?.kind === "conflict" && outcome.others.some((other) => other.exclusive);
  return (
    <div role="listitem" className="keybinds__row" data-command={command.id} data-conflict={others.length > 0 || undefined}>
      <div className="keybinds__label">
        <span>{command.label}</span>
        {command.hint && <InfoHint text={command.hint} />}
      </div>
      <div className="keybinds__slots">
        {SLOTS.map((slot) => {
          const binding = bindings.find((entry) => entry.slot === slot) ?? null;
          if (slot === 0 && command.fixedPrimary) {
            return <span key={slot} className="keybinds__key keybinds__key--fixed" title="Escape always cancels and cannot change.">
              <span aria-hidden="true">{chordLabel(binding!.chord, mac)}</span>
              <span className="keybinds__sr-only">{`${named(command)} shortcut: Esc, always`}</span>
            </span>;
          }
          return <SlotButton key={slot} command={command} slot={slot} chord={binding?.chord ?? null} mac={mac}
            recording={recording === slot} onRecord={() => onRecord(slot)} onStop={onStop}
            onChord={(chord) => onChord(slot, chord)} onClear={() => onClear(slot)} />;
        })}
      </div>
      <div className="keybinds__reset">
        {custom && <IconButton size="xs" variant="ghost" aria-label={`Reset ${named(command)}`}
          title="Reset to default" onClick={onReset}><Icon name="reset" size={14} /></IconButton>}
      </div>
      {others.length > 0 && <p className="keybinds__note keybinds__note--conflict">
        {`Same shortcut as ${others.map(named).join(", ")}.`}
      </p>}
      {outcome?.kind === "problem" && <p className="keybinds__note keybinds__note--problem" role="alert">{outcome.message}</p>}
      {outcome?.kind === "conflict" && <div ref={prompt} className="keybinds__note keybinds__confirm" role="group"
        aria-label={`${chordLabel(outcome.chord, mac)} is taken`}
        onKeyDown={(event) => { if (event.key === "Escape") { event.preventDefault(); onResolve("cancel"); } }}>
        <p role="alert">
          {`${chordLabel(outcome.chord, mac)} is already ${outcome.others.map((other) => named(other.command)).join(", ")}.`}
          <InfoHint text={exclusive
            ? "The same keys reach both commands in the same place, so only one of them can run."
            : keptTogether(command, outcome.others)} />
        </p>
        <div className="keybinds__actions">
          <Button size="sm" onClick={() => onResolve("cancel")}>Cancel</Button>
          {!exclusive && <Button size="sm" onClick={() => onResolve("keep")}>Keep both</Button>}
          <Button size="sm" variant="primary" data-primary onClick={() => onResolve("replace")}>Replace</Button>
        </div>
      </div>}
    </div>
  );
}

const MODIFIER_NAMES = new Set(["Control", "Alt", "AltGraph", "Shift", "Meta", "OS"]);

function SlotButton({ command, slot, chord, mac, recording, onRecord, onStop, onChord, onClear }: {
  command: CommandSpec; slot: Slot; chord: Chord | null; mac: boolean; recording: boolean;
  onRecord: () => void; onStop: () => void; onChord: (chord: Chord) => void; onClear: () => void;
}) {
  const button = useRef<HTMLButtonElement>(null);
  const [held, setHeld] = useState("");
  useEffect(() => {
    if (!recording) { setHeld(""); return; }
    button.current?.focus();
  }, [recording]);
  const heldLabel = (event: KeyboardEvent<HTMLButtonElement>) => event.ctrlKey || event.altKey || event.shiftKey || event.metaKey
    ? chordLabel({ key: "…", ctrl: event.ctrlKey, alt: event.altKey, shift: event.shiftKey, meta: event.metaKey }, mac) : "";
  const onKeyDown = (event: KeyboardEvent<HTMLButtonElement>) => {
    if (!recording) return;
    if (event.key === "Tab") { onStop(); return; }
    event.preventDefault();
    event.stopPropagation();
    if (event.nativeEvent.isComposing) return;
    if (event.key === "Escape") { onStop(); return; }
    if (MODIFIER_NAMES.has(event.key)) { setHeld(heldLabel(event)); return; }
    const pressed = chordOf(event.nativeEvent);
    if (pressed) onChord(pressed);
  };
  return (
    <span className="keybinds__slot">
      <button ref={button} type="button" data-slot={slot}
        className={`keybinds__key${chord ? "" : " keybinds__key--empty"}${recording ? " keybinds__key--recording" : ""}`}
        title={recording ? undefined : chord ? "Click to change" : slot === 1 ? "Add a second shortcut" : undefined}
        aria-label={recording ? `Press the new keys for ${named(command)}` : `${named(command)} ${SLOT_NAMES[slot]}: ${chord ? chordLabel(chord, mac) : "none"}`}
        onClick={() => recording ? onStop() : onRecord()} onKeyDown={onKeyDown} onBlur={() => { if (recording) onStop(); }}
        onKeyUp={(event) => { if (recording && MODIFIER_NAMES.has(event.key)) setHeld(heldLabel(event)); }}>
        {recording ? held || "Press keys…" : chord ? chordLabel(chord, mac) : slot === 0 ? "None" : "Add"}
      </button>
      {chord && !recording && <IconButton size="sm" variant="ghost" className="keybinds__clear"
        aria-label={`Remove ${chordLabel(chord, mac)} from ${named(command)}`} title="Remove" onClick={onClear}>
        <Icon name="close" size={12} />
      </IconButton>}
    </span>
  );
}
