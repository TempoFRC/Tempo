import { useEffect, useRef, useState } from "react";
import { openExtensions } from "../../app/router";
import { Button } from "../../components/Button";
import { Field } from "../../components/form/Field";
import { NumberField } from "../../components/form/NumberField";
import { useBindingEditorStore } from "./bindingEditorStore";
import { useBindingsStore } from "./bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useRobotStore, type NamedRobotExtension, type RobotExtensionCfg } from "../robot/robotStore";
import { BindingDetail, BindingEmpty, BindingLibrary, DetailRow, focusBindingAdd } from "./BindingLibrary";
import { useMeasurements } from "../../units/useMeasurements";
import { BindingFootprint } from "./BindingFootprint";
import { DIRECTIONS } from "./bindingsModel";


const emptyExtension = (): NamedRobotExtension => ({ id: "", name: "", extension: { frontM: 0, backM: 0, leftM: 0, rightM: 0 } });

function ExtensionDelete({ name, uses, onDelete }: { name: string; uses: number; onDelete: () => void }) {
  const [confirming, setConfirming] = useState(false);
  const trigger = useRef<HTMLButtonElement>(null);
  const cancel = useRef<HTMLButtonElement>(null);
  useEffect(() => { if (confirming) cancel.current?.focus(); }, [confirming]);
  const dismiss = () => { setConfirming(false); trigger.current?.focus(); };
  return <div className="binding-library__delete">
    <Button ref={trigger} size="sm" variant="danger" aria-label={`Delete ${name}`} onClick={() => setConfirming(true)}
      title={uses > 0 ? `Delete. ${uses} ${uses === 1 ? "command uses" : "commands use"} it; deleting this extension leaves those footprint references unresolved.` : "Delete. Anything that uses it is left unresolved."}>Delete</Button>
    {confirming && <section role="alertdialog" aria-label={`Delete ${name}`} aria-describedby="extension-delete-warning"
      onKeyDown={(event) => { if (event.key === "Escape") dismiss(); }}>
      <p id="extension-delete-warning">{uses > 0
        ? `“${name}” is used by ${uses} ${uses === 1 ? "command" : "commands"}. Deleting this extension leaves those footprint references unresolved.`
        : `Delete the extension “${name}”?`}</p>
      <div className="binding-library__actions">
        <Button ref={cancel} size="sm" onClick={dismiss}>Cancel</Button>
        <Button size="sm" variant="danger" aria-label="Delete extension permanently" onClick={() => { setConfirming(false); onDelete(); }}>Delete</Button>
      </div>
    </section>}
  </div>;
}

export function ExtensionsScreen() {
  const adding = useBindingEditorStore((state) => state.creating === "extension");
  const finish = useBindingEditorStore((state) => state.finish);
  const [draft, setDraft] = useState(emptyExtension);
  const form = useRef<HTMLFormElement>(null);
  const canceled = useRef(false);
  const config = useRobotStore((state) => state.config);
  const setRobot = useRobotStore((state) => state.setRobot);
  const commands = useBindingsStore((state) => state.bindings.commands);
  const route = useEditorStore((state) => state.screen);
  const extensions = config.extensions ?? [];
  const activeId = adding ? undefined : route.view === "extensions" && route.id ? route.id : extensions[0]?.id;
  const extension = adding ? draft : extensions.find((entry) => entry.id === activeId);
  const uses = commands.filter((command) => command.effect.target && "ref" in command.effect.target && command.effect.target.ref === activeId);
  const issue = extension && (!extension.name.trim() ? "An extension name is required."
    : extensions.some((entry) => entry.id !== extension.id && entry.name.trim() === extension.name.trim()) ? "This name is already used by another extension." : null);
  useEffect(() => {
    if (adding) {
      setDraft(emptyExtension());
      form.current?.querySelector<HTMLInputElement>('input[aria-label="Extension name"]')?.focus();
    } else if (canceled.current) {
      canceled.current = false;
      focusBindingAdd("extension");
    }
  }, [adding]);
  const cancel = () => { canceled.current = true; finish(); };
  const add = () => {
    if (issue || !adding) return;
    const id = `ext-${crypto.randomUUID()}`;
    setRobot((current) => ({ ...current, extensions: [...(current.extensions ?? []), {
      ...draft, id, name: draft.name.trim(),
    }] }));
    openExtensions(id);
  };
  const setName = (name: string) => {
    if (adding) { setDraft((current) => ({ ...current, name })); return; }
    setRobot((current) => ({ ...current, extensions: (current.extensions ?? []).map((entry) => entry.id === activeId ? { ...entry, name } : entry) }));
  };
  const setDimension = (key: keyof RobotExtensionCfg, value: number) => {
    if (!Number.isFinite(value)) return;
    if (adding) { setDraft((current) => ({ ...current, extension: { ...current.extension, [key]: Math.max(0, value) } })); return; }
    setRobot((current) => ({ ...current, extensions: (current.extensions ?? []).map((entry) => entry.id === activeId
      ? { ...entry, extension: { ...entry.extension, [key]: Math.max(0, value) } } : entry) }));
  };
  const unit = useMeasurements().preferences.units;
  return <BindingLibrary singular="extension" activeId={activeId}>
    {extension ? <form ref={form} key={adding ? "draft" : extension.id} className="binding-library__form" aria-label={adding ? "New extension" : "Extension properties"}
      onSubmit={(event) => { event.preventDefault(); }}
      onKeyDown={(event) => {
        const nameInput = event.target instanceof HTMLInputElement && event.target.getAttribute("aria-label") === "Extension name";
        if (adding && event.key === "Escape" && (nameInput || event.target instanceof HTMLButtonElement)) { event.stopPropagation(); cancel(); }
        if (adding && event.key === "Enter" && nameInput) { event.preventDefault(); add(); }
      }}>
      <BindingDetail kind="extension" label={extension.name} creating={adding}
        actions={adding ? <>
          <Button size="sm" onClick={cancel}>Cancel</Button>
          <Button size="sm" variant="primary" disabled={Boolean(issue)} onClick={add}>Add extension</Button>
        </> : <ExtensionDelete name={extension.name} uses={uses.length} onDelete={() => {
          setRobot((current) => ({ ...current, extensions: (current.extensions ?? []).filter((entry) => entry.id !== extension.id) }));
          openExtensions();
        }} />}
        context={<BindingFootprint extension={extension.extension} label={extension.name || "Unnamed extension"} />}>
      <section className="binding-detail__rows" aria-label="Extension details">
        <DetailRow label="Name">
          <Field layout="stack" style={{ margin: 0 }} value={extension.name} bad={Boolean(issue && (!adding || draft.name))} placeholder="Intake deployed"
            inputProps={{ "aria-label": "Extension name", "aria-invalid": Boolean(issue && (!adding || draft.name)), maxLength: 16_384 }}
            onChange={setName} />
        </DetailRow>
        {issue && (!adding || draft.name) && <div role="status" className="binding-library__issues">{issue}</div>}
        {DIRECTIONS.map(([key, label]) => <DetailRow key={key} label={`${label} (${unit})`}>
          <NumberField value={extension.extension[key]} step={0.01} si="m" ariaLabel={`${label} extension`}
            onChange={(value) => setDimension(key, value)} />
        </DetailRow>)}
        {!adding && <section aria-label="Used by commands"><DetailRow label="Used by">
          <span className="binding-detail__text" title="Each command that uses this extension counts once.">{uses.length === 0 ? "Not used" : `${uses.length} ${uses.length === 1 ? "command" : "commands"}`}</span>
        </DetailRow></section>}
      </section>
      </BindingDetail>
    </form> : <BindingEmpty kind="extension" missing={Boolean(activeId)} />}
  </BindingLibrary>;
}
