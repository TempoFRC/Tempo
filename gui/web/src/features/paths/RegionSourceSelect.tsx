import { useMemo } from "react";
import { Select } from "../../components/form/Select";
import type { AvoidZoneSpec } from "../../code/codegen";
import { resolvedPackShapes } from "../packs/resolveShapes";
import { selectActivePack, usePackStore } from "../packs/packStore";
import { fieldBounds } from "../../canvas/view/transform";
import { routeFieldBounds } from "./fieldBounds";
import { useEditorStore } from "./pathEditorStore";

export function defaultRegion(kind: "rect" | "circle" | "square", keep = false): AvoidZoneSpec {
  const { lengthM, widthM, origin } = routeFieldBounds(useEditorStore.getState());
  const b = fieldBounds(lengthM, widthM, origin);
  const cx = (b.minX + b.maxX) / 2, cy = (b.minY + b.maxY) / 2;
  if (kind === "circle") return { kind, cx, cy, r: keep ? Math.min(lengthM, widthM) / 2 : 1 };
  if (kind === "square") return { kind, cx, cy, side: 2 };
  return keep ? { kind, minX: b.minX, minY: b.minY, maxX: b.maxX, maxY: b.maxY }
    : { kind, minX: cx - 1, minY: cy - 1, maxX: cx + 1, maxY: cy + 1 };
}

export function RegionSourceSelect({ value, onChange, ariaLabel, keep = false }: {
  value: AvoidZoneSpec; onChange: (region: AvoidZoneSpec) => void; ariaLabel: string; keep?: boolean;
}) {
  const pack = usePackStore(selectActivePack);
  const shapes = useMemo(() => pack ? resolvedPackShapes(pack) : [], [pack]);
  const ids = useMemo(() => [...new Set(shapes.filter((shape) => shape.bucket === "region").map((shape) => shape.id))], [shapes]);
  const selection = value.kind === "zone" ? `zone:${value.id}` : value.kind;
  const unavailable = value.kind === "zone" && !ids.includes(value.id);
  const reason = value.kind === "zone" && shapes.some((shape) => shape.id === value.id) ? "not a region" : "missing";
  return <Select aria-label={ariaLabel} value={selection} style={{ width: "100%" }}
    title="Game-pack regions use their rectangular bounds."
    options={[
      ...(unavailable ? [{ value: selection, label: `${value.id || "Zone"} (${reason})`, disabled: true }] : []),
      ...ids.map((id) => ({ value: `zone:${id}`, label: id })),
      { value: "rect", label: "Custom rectangle" }, { value: "circle", label: "Custom circle" },
      ...(!keep ? [{ value: "square", label: "Custom square" }] : []),
    ]}
    onChange={(choice) => onChange(choice.startsWith("zone:") ? { kind: "zone", id: choice.slice(5) }
      : defaultRegion(choice as "rect" | "circle" | "square", keep))} />;
}
