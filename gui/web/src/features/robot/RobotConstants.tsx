import { formatNumber } from "../../units/measurements";
import { useMeasurements } from "../../units/useMeasurements";
import { useMemo, useState } from "react";
import { Button } from "../../components/Button";
import { IconButton } from "../../components/IconButton";
import { InfoHint } from "../../components/InfoHint";
import { Modal } from "../../components/layout/Modal";
import { Select } from "../../components/form/Select";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { isTauri } from "../../platform/tauriBridge";
import { useSettingsStore } from "../settings/settingsStore";
import { useRobotStore } from "./robotStore";
import { ROBOT_CONSTANT_FIELDS, bindRobotConstant, clearRobotConstant } from "./constantBindings";
import { disconnectRobotConstants, refreshRobotConstants, useConstantStore } from "./constantStore";
import { ChangeConstantsFiles } from "./ConstantsFilesDialog";
import { SOURCE_UNITS, loadSkipped, normalizedUnit, saveSkipped, shortConstantName, skipKey, sourceReading, suggestConstants, type ConstantSuggestion } from "./constantSuggestions";
import "./robotConstants.css";
import { Icon } from "../../components/Icon";

/** a value with its unit as the constants card shows it: "2.00 in", "6.75 : 1". */
function reading(value: number, unit: string): string {
  if (unit === "ratio") return `${formatNumber(value, 2)} : 1`;
  return `${formatNumber(value, Math.abs(value) >= 100 ? 0 : 2)} ${normalizedUnit(unit)}`;
}

/**
 * Robot constants: the connected constants files, the properties bound to
 * their constants, suggestions matched by name and unit, and the Bind dialog.
 * Desktop only, since the files are read from the robot project. Generated
 * Java references a bound constant; Python and C++ write its value, or the
 * name the config file already writes for it.
 */
export function RobotConstantBindings() {
  const measure = useMeasurements();
  const config = useRobotStore((state) => state.config);
  const connection = useConstantStore((state) => state.connection);
  const catalog = useConstantStore((state) => state.catalog);
  const problem = useConstantStore((state) => state.error);
  const root = useSettingsStore((state) => state.codebaseDir);
  const language = useSettingsStore((state) => state.defaultLang);
  const [open, setOpen] = useState(false);
  const [fieldKey, setFieldKey] = useState("mass");
  const [constant, setConstant] = useState("");
  const [unit, setUnit] = useState("");
  const [error, setError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const [skipped, setSkipped] = useState(() => loadSkipped(root));
  const connected = connection?.root === root;
  const suggestions = useMemo(() => connected && catalog ? suggestConstants(catalog, config, skipped) : [], [connected, catalog, config, skipped]);
  if (!isTauri()) return null;
  const bound = Object.entries(config.constantBindings ?? {});
  const field = ROBOT_CONSTANT_FIELDS.find((entry) => entry.key === fieldKey)!;
  const selected = catalog?.constants.find((entry) => entry.expression === constant);
  const units = SOURCE_UNITS[field.unit] ?? [{ value: field.unit, factor: 1 }];
  const factor = selected?.unit ? normalizedUnit(selected.unit) === field.unit ? 1 : undefined
    : units.length === 1 ? units[0].factor : units.find((entry) => entry.value === unit)?.factor;
  const value = selected?.value !== undefined && factor !== undefined ? selected.value * factor : undefined;
  const usable = suggestions.filter((suggestion) => !suggestion.private);
  const fileNames = connection?.paths.map((path) => path.split(/[\\/]/).at(-1)).join(", ");
  const tag = (expression: string) => catalog?.constants.find((entry) => expression === entry.expression
    || expression.startsWith(`(${entry.expression} * `))?.name ?? shortConstantName(expression);
  const editBinding = (key: string, expression: string) => {
    const descriptor = ROBOT_CONSTANT_FIELDS.find((entry) => entry.key === key)!;
    const choices = SOURCE_UNITS[descriptor.unit] ?? [{ value: descriptor.unit, factor: 1 }];
    for (const entry of catalog?.constants ?? []) {
      for (const choice of choices) {
        const candidate = choice.factor === 1 ? entry.expression : `(${entry.expression} * ${choice.factor})`;
        if (candidate !== expression) continue;
        setFieldKey(key); setConstant(entry.expression); setUnit(choice.value); setError(null); setOpen(true);
        return;
      }
    }
    setFieldKey(key); setConstant(""); setUnit(""); setError(null); setOpen(true);
  };
  /**
   * binds after reading the file again. A suggestion the file no longer makes
   * the same way (its value changed, or the constant went away or became
   * private) is not bound.
   */
  const bindAll = async (list: ConstantSuggestion[]) => {
    await refreshRobotConstants();
    const current = useConstantStore.getState();
    const fresh = current.catalog ? suggestConstants(current.catalog, useRobotStore.getState().config, skipped) : [];
    const same = list.every((entry) => fresh.some((next) => next.field.key === entry.field.key && !next.private
      && next.expression === entry.expression && next.value === entry.value));
    if (current.connection !== connection || current.error || !same) throw new Error("The constants file changed. Review the latest value before binding.");
    useRobotStore.getState().setRobot((cfg) => list.reduce((next, entry) => bindRobotConstant(next, entry.field.key, { expression: entry.expression!, value: entry.value }), cfg));
  };
  const bind = async () => {
    if (!selected || value === undefined || factor === undefined) return;
    setBusy(true); setError(null);
    try {
      await refreshRobotConstants();
      const current = useConstantStore.getState();
      if (current.connection !== connection || current.error || current.catalog?.constants.find((entry) => entry.expression === selected.expression)?.value !== selected.value) {
        throw new Error("The constants file changed. Review the latest value before binding.");
      }
      const expression = factor === 1 ? selected.expression : `(${selected.expression} * ${factor})`;
      useRobotStore.getState().setRobot((cfg) => bindRobotConstant(cfg, fieldKey, { expression, value }));
      setOpen(false);
    } catch (error) { setError(error instanceof Error ? error.message : String(error)); }
    finally { setBusy(false); }
  };
  const use = (list: ConstantSuggestion[]) => {
    setBusy(true); setError(null);
    void bindAll(list)
      .catch((reason: unknown) => setError(reason instanceof Error ? reason.message : String(reason)))
      .finally(() => setBusy(false));
  };
  const skip = (suggestion: ConstantSuggestion) => {
    const next = new Set(skipped).add(skipKey(suggestion.field.key, suggestion.name));
    setSkipped(next);
    saveSkipped(root, next);
  };

  return <section className="robot-config__settings-section robot-constants" aria-label="Robot constants">
    <div className="robot-constants__head">
      <h2>Robot constants<InfoHint text={`Bound properties follow values in the connected files. ${language === "java" ? "Generated code uses the selected references." : "Generated code writes their values, or the names the config file already writes."} Editing a property directly removes its binding. Raw numeric constants need a source unit.`} /></h2>
      <span className="robot-constants__status" title="Tempo looks for classes full of static final numbers, like Constants.java and CTRE's TunerConstants.java">
        {!connected ? "No constants files" : catalog ? `Found ${fileNames} · ${catalog.constants.filter((entry) => entry.value !== undefined).length} constants` : "Reading constants…"}
      </span>
      <ChangeConstantsFiles disabled={busy} />
      {connected && <Button size="sm" onClick={() => { try { disconnectRobotConstants(); } catch (error) { setError(String(error)); } }}>Disconnect</Button>}
    </div>
    {connected && bound.length > 0 && <div className="robot-constants__bound">
      {bound.map(([key, reference]) => {
        const descriptor = ROBOT_CONSTANT_FIELDS.find((entry) => entry.key === key);
        const label = descriptor?.label ?? key;
        const shown = sourceReading(descriptor?.unit ?? "", reference.expression, reference.value);
        return <div className="robot-constants__bind" key={key}>
          <button type="button" className="robot-constants__edit" title={reference.expression} onClick={() => editBinding(key, reference.expression)}>
            <span className="robot-constants__property">{label}</span>
            <span className="robot-constants__tag">{tag(reference.expression)}</span>
            <span className="robot-constants__value">{reading(shown.value, shown.unit)}</span>
          </button>
          <IconButton size="xs" aria-label={`Remove ${label} binding`} title="Remove binding"
            onClick={() => useRobotStore.getState().setRobot((cfg) => clearRobotConstant(cfg, key))}><Icon name="close" size={12} /></IconButton>
        </div>;
      })}
    </div>}
    {suggestions.length > 0 && <div className="robot-constants__suggestions" role="group" aria-label="Suggested constants">
      <div className="robot-constants__suggest-head">
        <h3>Suggested · matched by name and unit</h3>
        {usable.length > 0 && <Button size="sm" disabled={busy} onClick={() => use(usable)}>Use all {usable.length}</Button>}
      </div>
      {suggestions.map((suggestion) => <div key={suggestion.field.key} className="robot-constants__bind robot-constants__bind--suggested"
        data-private={suggestion.private || undefined} role="group" aria-label={`${suggestion.field.label}: ${suggestion.name}`}>
        <span className="robot-constants__property">{suggestion.field.label}</span>
        <span className="robot-constants__tag">{suggestion.name}</span>
        <span className="robot-constants__value">{reading(suggestion.sourceValue, suggestion.sourceUnit)}</span>
        {suggestion.private
          ? <span className="robot-constants__why">Private: can't be read from robot code</span>
          : <span className="robot-constants__why" title={suggestion.reason}>{suggestion.reason}</span>}
        {!suggestion.private && <Button size="sm" disabled={busy} aria-label={`Use ${suggestion.name} for ${suggestion.field.label}`} onClick={() => use([suggestion])}>Use</Button>}
        <IconButton size="xs" aria-label={`Skip ${suggestion.field.label}`} title="Not this one" onClick={() => skip(suggestion)}><Icon name="close" size={12} /></IconButton>
      </div>)}
      <p className="robot-constants__note">Suggestions only. Nothing is bound until you click Use.</p>
    </div>}
    <Button size="sm" className="robot-constants__add" iconLeft={<Icon name="plus" size={14} />} disabled={!connected || !catalog}
      onClick={() => { setOpen(true); setError(null); }}>Add binding</Button>
    {(!open && error || connected && problem) && <div className="robot-constants-error" role="alert">{!open && error || problem}</div>}
    {open && <Modal title="Bind robot constant" width={440} onClose={busy ? undefined : () => setOpen(false)} footer={<>
      <Button disabled={busy} onClick={() => setOpen(false)}>Cancel</Button>
      <Button variant="primary" disabled={busy || value === undefined || !Number.isFinite(value)} onClick={() => void bind()}>Use constant</Button>
    </>}>
      <div className="robot-constant-picker">
        <label>Robot property<Select aria-label="Robot property" value={fieldKey} options={ROBOT_CONSTANT_FIELDS.map((entry) => ({ value: entry.key, label: entry.label }))}
          onChange={(key) => { setFieldKey(key); setConstant(""); setUnit(""); setError(null); }} /></label>
        <label>Source constant<Select aria-label="Source constant" value={constant} options={[{ value: "", label: "Choose constant", disabled: true },
          ...(catalog?.constants ?? []).filter((entry) => !entry.unit || normalizedUnit(entry.unit) === field.unit).map((entry) => ({ value: entry.expression,
            label: entry.value === undefined ? `${entry.name} · Unresolved` : entry.name, disabled: entry.value === undefined }))]}
          onChange={(name) => { setConstant(name); setUnit(""); setError(null); }} /></label>
        {selected && !selected.unit && units.length > 1 && <div className="robot-constant-picker__unit"><span>Source unit</span>
          <SegmentedControl ariaLabel="Source unit" size="sm" value={unit} options={units.map((entry) => ({ value: entry.value, label: entry.value }))} onChange={setUnit} /></div>}
        {selected?.unit && <div className="robot-constant-picker__unit"><span>Source unit</span><span>{normalizedUnit(selected.unit)}</span></div>}
        {selected && <code className="robot-constant-expression">{selected.initializer}</code>}
        {selected && value !== undefined && <div className="robot-constant-picker__resolved"><span>Resolved value</span>
          <output aria-label="Resolved constant value">{factor === 1 ? measure.format(value, field.unit, 9)
            : `${formatNumber(selected.value!, 4)} ${unit} = ${measure.format(value, field.unit, 9)}`}</output></div>}
        {error && <div className="robot-constants-error" role="alert">{error}</div>}
      </div>
    </Modal>}
  </section>;
}
