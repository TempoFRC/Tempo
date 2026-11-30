import { useEffect, useRef, useState } from "react";
import { spelledCodeRefs } from "./codeNames";
import { BindingCodeLocation, useCodeLocation } from "./BindingDiscovery";
import { openSensors } from "../../app/router";
import type { SensorBinding } from "./bindingsModel";
import { Button } from "../../components/Button";
import { Field } from "../../components/form/Field";
import { useBindingEditorStore } from "./bindingEditorStore";
import { useBindingsStore } from "./bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { BindingDelete, BindingDetail, BindingEmpty, BindingLibrary, BindingUses, DetailRow, focusBindingAdd, useSensorUses } from "./BindingLibrary";
import { BindingReference, bindingReferenceIssue } from "./BindingReference";

const emptySensor = (): SensorBinding => ({ id: "", label: "", codeRefs: { java: "", python: "", cpp: "" } });

export function SensorsScreen() {
  const language = useSettingsStore((state) => state.defaultLang);
  const adding = useBindingEditorStore((state) => state.creating === "sensor");
  const finish = useBindingEditorStore((state) => state.finish);
  const [draft, setDraft] = useState(emptySensor);
  const form = useRef<HTMLFormElement>(null);
  const canceled = useRef(false);
  const bindings = useBindingsStore((state) => state.bindings);
  const setBindings = useBindingsStore((state) => state.setBindings);
  const route = useEditorStore((state) => state.screen);
  const activeId = adding ? undefined : route.view === "sensors" && route.id ? route.id : bindings.sensors[0]?.id;
  const sensor = adding ? draft : bindings.sensors.find((entry) => entry.id === activeId);
  const uses = useSensorUses(activeId);
  useEffect(() => {
    if (adding) {
      setDraft(emptySensor());
      form.current?.querySelector<HTMLInputElement>('input[aria-label="Sensor label"]')?.focus();
    } else if (canceled.current) {
      canceled.current = false;
      focusBindingAdd("sensor");
    }
  }, [adding]);
  const cancel = () => { canceled.current = true; finish(); };
  const labelIssue = sensor && (!sensor.label.trim() ? "A sensor name is required."
    : bindings.sensors.some((entry) => entry.id !== sensor.id && entry.label.trim() === sensor.label.trim()) ? "This name is already used by another sensor." : null);
  const canAdd = adding && !labelIssue && (["java", "python", "cpp"] as const)
    .every((language) => !bindingReferenceIssue(draft.codeRefs[language], language, "sensor"));
  const add = () => {
    if (!canAdd) return;
    const id = `sensor-${crypto.randomUUID()}`;
    setBindings((current) => ({ ...current, sensors: [...current.sensors, { ...draft, id, label: draft.label.trim() }] }));
    finish();
    openSensors(id);
  };
  const patch = (changes: Partial<SensorBinding>) => {
    if (adding) { setDraft((current) => ({ ...current, ...changes })); return; }
    setBindings((current) => ({ ...current, sensors: current.sensors.map((entry) => entry.id === activeId ? { ...entry, ...changes } : entry) }));
  };
  const visibleLabelIssue = adding && !draft.label ? null : labelIssue;
  return <BindingLibrary singular="sensor" activeId={activeId}>
    {sensor ? <form ref={form} key={adding ? "draft" : sensor.id} className="binding-library__form" aria-label={adding ? "New sensor" : "Sensor properties"}
      onSubmit={(event) => { event.preventDefault(); if (adding) add(); }}
      onKeyDown={(event) => {
        if (adding && event.key === "Escape") { event.stopPropagation(); cancel(); }
        if (adding && event.key === "Enter" && event.target instanceof HTMLInputElement) {
          event.preventDefault(); add();
        }
      }}>
      <BindingDetail codeReference={sensor.codeRefs[language] || (adding ? spelledCodeRefs(bindings, sensor.label, "sensor")[language] : "")} kind="sensor" label={sensor.label} creating={adding}
        actions={adding ? <>
          <Button size="sm" onClick={cancel}>Cancel</Button>
          <Button size="sm" variant="primary" disabled={!canAdd} onClick={add}>Add sensor</Button>
        </> : <BindingDelete label={sensor.label} uses={uses} onDelete={() => {
          setBindings((current) => ({ ...current, sensors: current.sensors.filter((entry) => entry.id !== sensor.id) }));
          openSensors();
        }} />}
        context={null}>
        <section className="binding-detail__rows" aria-label="Name and code">
          <DetailRow label="Name">
            <Field layout="stack" style={{ margin: 0 }} value={sensor.label} bad={Boolean(visibleLabelIssue)} placeholder="Hopper full"
              inputProps={{ "aria-label": "Sensor label", "aria-invalid": Boolean(visibleLabelIssue), maxLength: 16_384 }} onChange={(label) => patch({ label })} />
          </DetailRow>
          {visibleLabelIssue && <div role="status" className="binding-library__issues">{visibleLabelIssue}</div>}
          {(["java", "python", "cpp"] as const).map((entry) => <BindingReference key={entry} kind="sensor" language={entry} value={sensor.codeRefs[entry]}
            spelled={spelledCodeRefs(bindings, sensor.label, "sensor")[entry]} missing={!adding && entry === language}
            onChange={(reference) => patch({ codeRefs: { ...sensor.codeRefs, [entry]: reference } })} />)}
          {!adding && <SensorLocation reference={sensor.codeRefs[language]} uses={uses} />}
        </section>
      </BindingDetail>
    </form> : <BindingEmpty kind="sensor" missing={Boolean(activeId)} />}
  </BindingLibrary>;
}

/** where robot code has the sensor, its uses, and a warning when the project has no such supplier. */
function SensorLocation({ reference, uses }: { reference: string; uses: ReturnType<typeof useSensorUses> }) {
  const where = useCodeLocation("sensor", reference);
  return <>
    {where.state !== "browser" && <DetailRow label="In robot code"><BindingCodeLocation kind="sensor" reference={reference} inspector /></DetailRow>}
    <BindingUses uses={uses} />
    {where.state === "ready" && reference && !where.entry && <p className="binding-detail__warn">
      No boolean supplier named {reference} was found in the robot project.
    </p>}
  </>;
}
