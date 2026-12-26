import { useEffect, useMemo, useRef, useState } from "react";
import { openCommands, openExtensions } from "../../app/router";
import { Button } from "../../components/Button";
import { buildNamedCommandLookup } from "./commandLookup";
import { Field } from "../../components/form/Field";
import { NumberField } from "../../components/form/NumberField";
import { Select } from "../../components/form/Select";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { useBindingsStore } from "./bindingsStore";
import { useBindingEditorStore } from "./bindingEditorStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useRobotStore, type CommandEffect, type CommandEffectKind, type NormalizedNamedCommand, type RobotExtensionCfg } from "../robot/robotStore";
import { BindingDelete, BindingDetail, BindingEmpty, BindingLibrary, BindingSection, BindingUses, DetailRow, focusBindingAdd, useBindingUses } from "./BindingLibrary";
import { BindingFootprint } from "./BindingFootprint";
import { BindingReference, bindingReferenceIssue, referenceLabel } from "./BindingReference";
import { languageLabel } from "./commandLookup";
import { DIRECTIONS } from "./bindingsModel";
import { spelledCodeRefs } from "./codeNames";
import { BindingCodeLocation, useCodeLocation } from "./BindingDiscovery";
import { commandNameOf } from "../paths/CommandPicker";

const EFFECTS = [
  { value: "none", label: "No change" }, { value: "set", label: "Extend until another command changes it" },
  { value: "clear", label: "Return to bumper size" }, { value: "transient", label: "Extend only during this command" },
];
const LANGUAGES = ["java", "python", "cpp"] as const;
const BLANK_EXTENSION = { frontM: 0, backM: 0, leftM: 0, rightM: 0 };

function ExtensionDimensions({ value, onChange, prefix = "" }: {
  value: RobotExtensionCfg; onChange: (value: RobotExtensionCfg) => void; prefix?: string;
}) {
  return <div className="binding-detail__rows">{DIRECTIONS.map(([key, label]) => <DetailRow key={key} label={label}>
    <NumberField value={value[key]} step={0.01} si="m" ariaLabel={`${prefix}${label} extension`}
      onChange={(number) => { if (Number.isFinite(number)) onChange({ ...value, [key]: Math.max(0, number) }); }} />
  </DetailRow>)}</div>;
}

function InlineExtension({ onCreate, onCancel }: { onCreate: (id: string) => void; onCancel: () => void }) {
  const [name, setName] = useState("");
  const [dimensions, setDimensions] = useState({ ...BLANK_EXTENSION });
  const extensions = useRobotStore((state) => state.config.extensions);
  const duplicate = (extensions ?? []).some((entry) => entry.name.trim() === name.trim());
  const valid = Boolean(name.trim()) && !duplicate && Object.values(dimensions).every((value) => Number.isFinite(value) && value >= 0);
  const create = () => {
    if (!valid) return;
    const id = `ext-${crypto.randomUUID()}`;
    useRobotStore.getState().setRobot((current) => ({ ...current, extensions: [...(current.extensions ?? []), { id, name: name.trim(), extension: dimensions }] }));
    onCreate(id);
  };
  return <div onKeyDown={(event) => {
    if (event.key === "Escape") { event.stopPropagation(); onCancel(); }
    if (event.key === "Enter" && event.target instanceof HTMLInputElement && event.target.getAttribute("aria-label") === "New extension name") {
      event.preventDefault(); event.stopPropagation(); create();
    }
  }}><BindingSection title="New extension">
    <DetailRow label="Name"><Field layout="stack" style={{ margin: 0 }} value={name} onChange={setName} bad={duplicate && Boolean(name.trim())}
      inputProps={{ "aria-label": "New extension name", autoFocus: true, maxLength: 16_384 }} /></DetailRow>
    {duplicate && Boolean(name.trim()) && <div role="status" className="binding-library__issues">This name is already used by another extension.</div>}
    <ExtensionDimensions value={dimensions} onChange={setDimensions} prefix="New " />
    <div className="binding-library__actions">
      <Button size="sm" onClick={onCancel}>Cancel extension</Button>
      <Button size="sm" variant="primary" disabled={!valid} onClick={create}>Create extension</Button>
    </div>
  </BindingSection></div>;
}

function CommandEditor({ saved, onCancel }: { saved?: NormalizedNamedCommand; onCancel: () => void }) {
  const creating = !saved;
  const [draft, setDraft] = useState<NormalizedNamedCommand>(() => ({
    id: "", label: useBindingEditorStore.getState().seed, effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "", python: "", cpp: "" },
  }));
  const [addingExtension, setAddingExtension] = useState(false);
  const [pendingEffect, setPendingEffect] = useState<CommandEffect | null>(null);
  // a saved command's name with a problem stays in the field and out of Library until it is fixed.
  const [labelDraft, setLabelDraft] = useState<string | null>(null);
  const container = useRef<HTMLFormElement>(null);
  const command = saved ? { ...saved, effect: pendingEffect ?? saved.effect } : draft;
  const label = labelDraft ?? command.label;
  const bindings = useBindingsStore((state) => state.bindings);
  const setBindings = useBindingsStore((state) => state.setBindings);
  const robot = useRobotStore((state) => state.config);
  const language = useSettingsStore((state) => state.defaultLang);
  const extensions = robot.extensions ?? [];
  const uses = useBindingUses(saved?.id, saved?.name ?? saved?.label);
  const located = useCodeLocation("command", (saved?.codeRefs ?? draft.codeRefs)[language]);
  const spelled = spelledCodeRefs(bindings, command.label, "command");
  const target = command.effect.target;
  const needsTarget = command.effect.kind === "set" || command.effect.kind === "transient";
  const targetIssue = needsTarget && (!target || ("ref" in target
    ? !extensions.some((entry) => entry.id === target.ref)
    : !DIRECTIONS.every(([key]) => Number.isFinite(target.inline[key]) && target.inline[key] >= 0)));
  // paths name a command by its alias (`name`, else its label), so a name may match neither another command's label nor its alias.
  const nameIssue = (text: string) => !text.trim() ? "A command name is required."
    : bindings.commands.some((entry) => entry.id !== command.id && (entry.label.trim() === text.trim() || commandNameOf(entry) === text.trim()))
      ? "This name is already used by another command." : null;
  const labelIssue = nameIssue(label);
  const lookupIssues = useMemo(() => buildNamedCommandLookup(bindings.commands).issues, [bindings.commands]);
  const issues = lookupIssues.filter((issue) => issue.commandId === command.id && !issue.language);
  const valid = !labelIssue && !targetIssue && !addingExtension && (["java", "python", "cpp"] as const)
    .every((language) => !bindingReferenceIssue(command.codeRefs[language], language));
  useEffect(() => { if (creating) container.current?.querySelector<HTMLInputElement>('input[aria-label="Command label"]')?.focus(); }, [creating]);
  const patch = (changes: Partial<NormalizedNamedCommand>) => {
    if (creating) setDraft((current) => ({ ...current, ...changes }));
    else {
      // A footprint selection is incomplete until its target satisfies the bindings boundary.
      if (changes.effect && (changes.effect.kind === "set" || changes.effect.kind === "transient") && !changes.effect.target) {
        setPendingEffect(changes.effect);
        return;
      }
      if (changes.effect) setPendingEffect(null);
      setBindings((current) => ({ ...current, commands: current.commands.map((entry) => entry.id === command.id ? { ...entry, ...changes } : entry) }));
    }
  };
  // a command with no estimate stores no key: bindings hold plain JSON data only.
  const clearEstimate = () => {
    const strip = ({ previewEstimateS: _cleared, ...rest }: NormalizedNamedCommand): NormalizedNamedCommand => rest;
    if (creating) setDraft(strip);
    else setBindings((current) => ({ ...current, commands: current.commands.map((entry) => entry.id === command.id ? strip(entry) : entry) }));
  };
  const add = () => {
    if (!valid) return;
    const id = `command-${crypto.randomUUID()}`;
    setBindings((current) => ({ ...current, commands: [...current.commands, { ...draft, id, label: draft.label.trim() }] }));
    useBindingEditorStore.getState().finish();
    openCommands(id);
  };
  const previewExtension = command.effect.kind === "clear" ? BLANK_EXTENSION
    : needsTarget && !targetIssue && target ? ("inline" in target ? target.inline : extensions.find((entry) => entry.id === target.ref)?.extension) : undefined;
  return <form ref={container} className="binding-library__form" aria-label={creating ? "New command" : "Command properties"}
    onSubmit={(event) => { event.preventDefault(); if (creating) add(); }}
    onKeyDown={(event) => {
      if (creating && event.key === "Escape") { event.stopPropagation(); onCancel(); }
      if (creating && event.key === "Enter" && event.target instanceof HTMLInputElement
        && (event.target.getAttribute("aria-label") === "Command label" || event.target.closest(".binding-library__reference"))) {
        event.preventDefault(); add();
      }
    }}>
    <BindingDetail codeReference={command.codeRefs[language] || (creating ? spelled[language] : "")} kind="command" label={command.label} creating={creating} pending={Boolean(pendingEffect) || addingExtension}
      actions={creating ? <>
        <Button size="sm" onClick={onCancel}>Cancel</Button>
        <Button size="sm" variant="primary" disabled={!valid} onClick={add}>Add command</Button>
      </> : <BindingDelete label={command.label} uses={uses} onDelete={() => {
        setBindings((current) => ({ ...current, commands: current.commands.filter((entry) => entry.id !== command.id) }));
        openCommands();
      }} />}
      context={<>
        {previewExtension && !addingExtension && <BindingFootprint extension={previewExtension} label={command.label || "Unnamed command"} />}
      </>}>
    <section className="binding-detail__rows" aria-label="Name and code">
      <DetailRow label="Name">
        <Field layout="stack" style={{ margin: 0 }} value={label} bad={Boolean(labelIssue) && (!creating || Boolean(label))}
          inputProps={{ "aria-label": "Command label", "aria-invalid": Boolean(labelIssue) && (!creating || Boolean(label)), maxLength: 16_384 }}
          onChange={(next) => {
            if (!creating) {
              setLabelDraft(nameIssue(next) ? next : null);
              if (nameIssue(next)) return;
            }
            patch({ label: next, ...(!creating && command.name === undefined && uses.some((use) => use.view === "path") ? { name: command.label } : {}) });
          }} />
      </DetailRow>
      {labelIssue && (!creating || Boolean(label)) && <div role="status" className="binding-library__issues">{labelIssue}</div>}
      {LANGUAGES.map((entry) => <BindingReference key={entry} language={entry} value={command.codeRefs[entry]} spelled={spelled[entry]}
        missing={!creating && entry === language}
        onChange={(reference) => patch({ codeRefs: { ...command.codeRefs, [entry]: reference } })} />)}
      {issues.map((issue) => <div role="status" className="binding-library__issues" key={issue.code}>{issue.message}</div>)}
    </section>
    <section className="binding-detail__rows" data-testid="command-more" aria-label="Planning behavior">
      <DetailRow label="Drives robot">
        <SegmentedControl ariaLabel="Drives robot" size="sm" value={command.driveOwnership}
          options={[{ value: "drivetrain", label: "Yes" }, { value: "none", label: "No" }, { value: "unknown", label: "Not specified" }]}
          onChange={(value) => patch({ driveOwnership: value as NormalizedNamedCommand["driveOwnership"] })} />
      </DetailRow>
      <DetailRow label="Footprint" htmlFor="binding-command-effect">
        <Select aria-label="Command effect" value={command.effect.kind} options={EFFECTS} onChange={(value) => {
          const kind = value as CommandEffectKind;
          setAddingExtension(false);
          patch({ effect: kind === "none" || kind === "clear" ? { kind } : { kind, ...(target ? { target } : {}) } });
        }} id="binding-command-effect" />
      </DetailRow>
      {needsTarget && <>
        <DetailRow label="Extension to use" htmlFor="binding-command-extension"><Select aria-label="Extension" id="binding-command-extension"
          value={addingExtension ? "new" : target && "inline" in target ? "inline" : target && "ref" in target ? `ref:${target.ref}` : ""}
          options={[{ value: "", label: "Select extension", disabled: true },
            ...(target && "ref" in target && !extensions.some((entry) => entry.id === target.ref) ? [{ value: `ref:${target.ref}`, label: "Missing extension", disabled: true }] : []),
            ...extensions.map((entry) => ({ value: `ref:${entry.id}`, label: entry.name })),
            { value: "inline", label: "Custom dimensions" }, { value: "new", label: "New extension…" }]}
          onChange={(value) => {
            setAddingExtension(value === "new");
            if (value === "inline") patch({ effect: { ...command.effect, target: { inline: { ...BLANK_EXTENSION } } } });
            else if (value.startsWith("ref:") && extensions.some((entry) => entry.id === value.slice(4))) patch({ effect: { ...command.effect, target: { ref: value.slice(4) } } });
          }} /></DetailRow>
        {addingExtension ? <InlineExtension onCancel={() => setAddingExtension(false)} onCreate={(ref) => {
          patch({ effect: { ...command.effect, target: { ref } } }); setAddingExtension(false);
        }} /> : <>
          {targetIssue && <div role="status" className="binding-library__issues">Select an extension or valid custom dimensions to apply this footprint effect.</div>}
          {target && "ref" in target && !creating && <DetailRow label=""><Button size="sm" onClick={() => openExtensions(target.ref)}>Edit extension</Button></DetailRow>}
          {target && "inline" in target && <ExtensionDimensions value={target.inline} onChange={(inline) => patch({ effect: { ...command.effect, target: { inline } } })} />}
        </>}
      </>}
      <DetailRow label={<span title="Only the preview uses this. New Run steps start with it, and a step with no estimate of its own uses it. On the robot the command runs until it finishes.">Preview estimate</span>}>
        <NumberField value={command.previewEstimateS ?? 0} unset={command.previewEstimateS === undefined} placeholder="None" step={0.1} si="s" width={96}
          ariaLabel="Preview estimate" onChange={(seconds) => patch({ previewEstimateS: Math.max(0, seconds) })}
          onUnset={clearEstimate} />
      </DetailRow>
      {!creating && located.state !== "browser" && <DetailRow label="In robot code"><BindingCodeLocation kind="command" reference={command.codeRefs[language]} inspector /></DetailRow>}
      {!creating && <BindingUses uses={uses} />}
      {!creating && !command.codeRefs[language] && <p className="binding-detail__warn">
        {referenceLabel(language)} name is missing. {languageLabel(language)} autos that use {command.label || "this command"} cannot be written.
      </p>}
    </section>
    </BindingDetail>
  </form>;
}

export function CommandsScreen() {
  const creating = useBindingEditorStore((state) => state.creating) === "command";
  const canceled = useRef(false);
  useEffect(() => {
    if (!creating && canceled.current) {
      canceled.current = false;
      focusBindingAdd("command");
    }
  }, [creating]);
  const cancel = () => { canceled.current = true; useBindingEditorStore.getState().finish(); };
  const commands = useBindingsStore((state) => state.bindings.commands);
  const route = useEditorStore((state) => state.screen);
  const activeId = route.view === "commands" && route.id ? route.id : commands[0]?.id;
  const command = commands.find((entry) => entry.id === activeId);
  return <BindingLibrary singular="command" activeId={creating ? undefined : activeId}>
    {creating ? <CommandEditor key="draft" onCancel={cancel} /> : command ? <CommandEditor key={command.id} saved={command} onCancel={cancel} />
      : <BindingEmpty kind="command" missing={Boolean(activeId)} />}
  </BindingLibrary>;
}
