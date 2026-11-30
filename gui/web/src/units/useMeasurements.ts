import { createContext, useContext, useMemo } from "react";
import { useSettingsStore } from "../features/settings/settingsStore";
import { formatMeasurement, formatQuantityText, formatMeasurementValue, measurementUnit, type LengthUnit, type MassUnit, type QuantityText } from "./measurements";
import { scopedUnits, type UnitScope } from "./preferences";

const MeasurementScopeContext = createContext<UnitScope>("editor");
export const MeasurementScope = MeasurementScopeContext.Provider;

export function useMeasurements(scopeOverride?: UnitScope) {
  const inheritedScope = useContext(MeasurementScopeContext);
  const scope = scopeOverride ?? inheritedScope;
  const units = useSettingsStore((state) => scopedUnits(state, scope).units);
  const angularUnit = useSettingsStore((state) => scopedUnits(state, scope).angularUnit);
  const massUnit = useSettingsStore((state) => scopedUnits(state, scope).massUnit);
  const speedUnit = useSettingsStore((state) => scopedUnits(state, scope).speedUnit);
  const accelerationUnit = useSettingsStore((state) => scopedUnits(state, scope).accelerationUnit);
  const inertiaUnit = useSettingsStore((state) => scopedUnits(state, scope).inertiaUnit);
  return useMemo(() => {
    const preferences = { units, angularUnit, massUnit, speedUnit, accelerationUnit, inertiaUnit };
    return {
      preferences,
      setLengthUnit: (unit: LengthUnit) => useSettingsStore.getState().updateUnits(scope, { units: unit }),
      setMassUnit: (unit: MassUnit) => useSettingsStore.getState().updateUnits(scope, { massUnit: unit }),
      unit: (source: string) => measurementUnit(source, preferences).unit,
      format: (value: number, source = "m", precision?: number, padded = false) => formatMeasurement(value, source, preferences, precision, padded),
      value: (value: number, source = "m", precision?: number, padded = false) => formatMeasurementValue(value, source, preferences, precision, padded),
      text: (text: QuantityText) => formatQuantityText(text, preferences),
    };
  }, [units, angularUnit, massUnit, speedUnit, accelerationUnit, inertiaUnit, scope]);
}
