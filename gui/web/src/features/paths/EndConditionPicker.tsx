// an End when: a sensor from Sensors, or a code name typed for a condition that
// is not in Sensors. A typed name that is some sensor's code name in the
// project language, with or without a method's trailing (), offers that sensor
// instead. A path leg's End when and a run's end-when command both use it.
import { useState } from "react";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useSettingsStore } from "../settings/settingsStore";
import { codeReferenceName } from "../robot/robotStore";
import { Field } from "../../components/form/Field";
import { Select } from "../../components/form/Select";
import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";

/** the End when choice for a condition typed by its code name. */
const TYPED_CONDITION = "code";

/**
 * a change to what an End when checks. An absent `until` leaves the typed name
 * as it is; `commit` marks a choice, not a keystroke.
 */
export interface EndConditionChange {
  readonly untilSensor: string | null;
  readonly until?: string | null;
  readonly commit: boolean;
}

const PICKER_WORDS = { none: "No condition", typed: "Code name" } as const;

/** `allowNone` offers No condition; without it the picker asks for a sensor or a code name until one is set. */
export function EndConditionPicker({ sensorId: storedSensor, typed: storedTyped, onChange, ariaLabel, inputLabel, allowNone = true, words = PICKER_WORDS }: {
  sensorId: string | null | undefined;
  typed: string | null | undefined;
  onChange: (change: EndConditionChange) => void;
  /** the picker's name, the row's label in the editor's names. */
  ariaLabel: string;
  /** the typed code name field's name. */
  inputLabel: string;
  allowNone?: boolean;
  /** the empty option's and the typed option's text. */
  words?: { none: string; typed: string };
}) {
  const sensors = useBindingsStore((s) => s.bindings.sensors);
  const language = useSettingsStore((s) => s.defaultLang);
  const [typing, setTyping] = useState(false);
  const sensorId = storedSensor?.trim() ?? "";
  const typed = storedTyped ?? "";
  const byCode = !sensorId && (typing || typed.trim() !== "");
  const missing = sensorId !== "" && !sensors.some((sensor) => sensor.id === sensorId);
  const typedName = codeReferenceName(typed.trim());
  const matching = byCode && typedName
    ? sensors.find((sensor) => sensor.codeRefs[language] !== "" && codeReferenceName(sensor.codeRefs[language]) === typedName) : undefined;
  const options = [
    allowNone ? { value: "", label: words.none } : { value: "", label: "Pick a sensor or a code name", disabled: true },
    ...(missing ? [{ value: `sensor:${sensorId}`, label: "Missing sensor", disabled: true }] : []),
    ...sensors.map((sensor) => ({ value: `sensor:${sensor.id}`, label: sensor.label.trim() || "Unnamed sensor" })),
    { value: TYPED_CONDITION, label: words.typed },
  ];
  const choose = (value: string) => {
    setTyping(value === TYPED_CONDITION);
    if (value === TYPED_CONDITION) onChange({ untilSensor: null, commit: true });
    else if (value.startsWith("sensor:")) onChange({ untilSensor: value.slice("sensor:".length), until: null, commit: true });
    else onChange({ untilSensor: null, until: null, commit: true });
  };
  return <div style={{ display: "flex", flexDirection: "column", gap: 6, minWidth: 0, flex: 1 }}>
    <Select aria-label={ariaLabel} value={sensorId ? `sensor:${sensorId}` : byCode ? TYPED_CONDITION : ""}
      options={options} onChange={choose} style={{ width: "100%" }} />
    {byCode && <div style={{ display: "flex", alignItems: "center", gap: 6 }}>
      <Field value={typed} syntaxLanguage={language} style={{ margin: 0, flex: 1 }}
        inputProps={{ "aria-label": inputLabel, placeholder: "Condition name" }}
        onChange={(v) => onChange({ untilSensor: null, until: v, commit: false })} />
      {typed.trim() && !matching && <Icon name="warning" size={12} label="Not in Sensors" style={{ color: "var(--tempo-red)", flex: "0 0 auto" }} />}
    </div>}
    {matching && <Button size="sm" variant="ghost" onClick={() => { setTyping(false); onChange({ untilSensor: matching.id, until: null, commit: true }); }}>
      Use sensor {matching.label.trim() || "Unnamed sensor"}
    </Button>}
  </div>;
}
