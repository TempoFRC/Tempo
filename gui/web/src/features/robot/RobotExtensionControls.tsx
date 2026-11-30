import { useMeasurements } from "../../units/useMeasurements";
import { formatMeasurement, type UnitPreferences } from "../../units/measurements";
import { Select } from "../../components/form/Select";
import { FormRow } from "../../components/form/FormRow";
import { useRobotStore } from "./robotStore";
import type { RobotExtensionSpec } from "../paths/pathEditorStore";
import { InspectorRow } from "../../components/inspector/InspectorSection";
import { InfoHint } from "../../components/InfoHint";
import { NumberField } from "../../components/form/NumberField";
import { matchingExtension } from "../bindings/extensionResolve";
import "./robotExtension.css";

export type RobotExtensionMode = "auto" | "none" | "custom";

/** what No extension means, for its hint and the lists that name it. */
export const NO_LEG_EXTENSION_HINT = "The way to this waypoint sets no extension of its own, and one set for an earlier waypoint stops here. A command that extends the robot still extends it on the way here, as robot code plans it.";

function describeExt(ext: RobotExtensionSpec | null | undefined, preferences: UnitPreferences): string {
  if (!ext || (ext.frontM === 0 && ext.backM === 0 && ext.leftM === 0 && ext.rightM === 0)) return "none";
  const parts: string[] = [];
  if (ext.frontM) parts.push(`F ${formatMeasurement(ext.frontM, "m", preferences)}`);
  if (ext.backM) parts.push(`B ${formatMeasurement(ext.backM, "m", preferences)}`);
  if (ext.leftM) parts.push(`L ${formatMeasurement(ext.leftM, "m", preferences)}`);
  if (ext.rightM) parts.push(`R ${formatMeasurement(ext.rightM, "m", preferences)}`);
  return parts.join(" · ");
}

export function RobotExtensionControls({
  mode, value, onChange, allowAuto = true, resolved, compact = false,
}: {
  mode: RobotExtensionMode;
  value: RobotExtensionSpec | null | undefined;
  onChange: (mode: RobotExtensionMode, value: RobotExtensionSpec | null) => void;
  allowAuto?: boolean;
  resolved?: RobotExtensionSpec | null;
  compact?: boolean;
}) {
  const { preferences } = useMeasurements();
  const named = useRobotStore((s) => s.config.extensions ?? []);
  const selectedNamed = matchingExtension(value, named);
  const selectValue = mode === "custom" ? selectedNamed ? `named:${selectedNamed.id}` : "custom"
    : mode === "auto" && allowAuto ? "auto"
    : "none";

  const picker = <Select aria-label="robot extension mode" value={selectValue} style={{ width: "100%" }}
          onChange={(next) => {
            if (next === "auto" || next === "none") { onChange(next, null); return; }
            if (next === "custom") {
              onChange("custom", value ?? { frontM: 0, backM: 0, leftM: 0, rightM: 0 });
              return;
            }
            const id = next.replace(/^named:/, "");
            const preset = named.find((item) => item.id === id);
            if (preset) onChange("custom", { ...preset.extension });
          }}
          options={[
            ...(allowAuto ? [{ value: "auto", label: "From commands" }] : []),
            { value: "none", label: "No extension", hint: NO_LEG_EXTENSION_HINT },
            { value: "custom", label: "Custom dimensions" },
            ...named.map((item) => ({ value: `named:${item.id}`, label: item.name })),
          ]} />;
  const dimensions = mode === "custom" && <div className="path-properties__coordinates robot-extension__dims">
    {([["frontM", "Front"], ["backM", "Back"], ["leftM", "Left"], ["rightM", "Right"]] as const).map(([side, label]) =>
      <InspectorRow key={side} label={label}>
        <NumberField ariaLabel={`${label} extension`} value={value?.[side] ?? 0} si="m" width={56}
          onChange={(distance) => onChange("custom", {
            frontM: 0, backM: 0, leftM: 0, rightM: 0, ...value, [side]: Math.max(0, distance),
          })} />
      </InspectorRow>)}
  </div>;
  if (compact) return <div className="path-properties__fields">
    <InspectorRow label={<>Extension{mode === "auto" && allowAuto &&
      <InfoHint text={`Uses the footprint changes declared by commands. Current extension: ${describeExt(resolved, preferences)}.`} />}
      {mode === "none" && <InfoHint text={`${NO_LEG_EXTENSION_HINT} Planned extension: ${describeExt(resolved, preferences)}.`} />}</>}>
      {picker}
    </InspectorRow>
    {dimensions}
  </div>;
  return (
    <div style={{ display: "flex", flexDirection: "column", gap: 7 }}>
      <FormRow label="Extension">{picker}</FormRow>
      {dimensions}
      {(mode === "auto" && allowAuto || mode === "none") && (
        <div style={{ fontSize: "var(--fs-micro)", color: "var(--tempo-muted)" }}>
          From commands: {describeExt(resolved, preferences)}
        </div>
      )}
    </div>
  );
}
