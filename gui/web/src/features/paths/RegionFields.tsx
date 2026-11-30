import type { AvoidZoneSpec } from "../../code/codegen";
import { UnitLengthField } from "../../components/form/UnitLengthField";
import { InspectorRow } from "../../components/inspector/InspectorSection";
import { useSettingsStore } from "../settings/settingsStore";

export function RegionFields({ region, onChange, prefix }: {
  region: AvoidZoneSpec; onChange: (region: AvoidZoneSpec) => void; prefix: string;
}) {
  const unit = useSettingsStore((s) => s.units);
  if (region.kind === "zone") return null;
  const field = (key: string, label: string, value: number, minM?: number) => (
    <UnitLengthField label={label} inlineLabel compact valueM={value} unit={unit} minM={minM}
      ariaLabel={`${prefix} ${key}`} style={{ margin: 0, minWidth: 0 }}
      onChangeM={(meters) => onChange({ ...region, [key]: meters })} />
  );
  return <div className="path-properties__fields">
    {region.kind === "rect" ? <>
      <InspectorRow stack label="Minimum">
        <div className="path-properties__coordinates">{field("minX", "X", region.minX)}{field("minY", "Y", region.minY)}</div>
      </InspectorRow>
      <InspectorRow stack label="Maximum">
        <div className="path-properties__coordinates">{field("maxX", "X", region.maxX)}{field("maxY", "Y", region.maxY)}</div>
      </InspectorRow>
    </> : <>
      <InspectorRow stack label="Center">
        <div className="path-properties__coordinates">{field("cx", "X", region.cx)}{field("cy", "Y", region.cy)}</div>
      </InspectorRow>
      {region.kind === "circle" ? field("r", "Radius", region.r, 0.001) : field("side", "Side length", region.side, 0.001)}
    </>}
  </div>;
}
