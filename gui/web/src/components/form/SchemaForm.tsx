import { useMeasurements } from "../../units/useMeasurements";
import type { QuantityText } from "../../units/measurements";
// renders code-defined page sections with the app's bound form controls.
import { Fragment, useState } from "react";
import type React from "react";
import { Field } from "./Field";
import { FormRow } from "./FormRow";
import { NumberField } from "./NumberField";
import { Select } from "./Select";
import { Toggle } from "./Toggle";
import { SegmentedControl } from "./SegmentedControl";
import { InfoHint } from "../InfoHint";
import { CalculationHint } from "../CalculationHint";
import { lengthConversionStep, massConversionStep } from "../../units/conversionCalculation";
import { LenField, MassField, UnitField } from "./Controls";
import { allowedControls, type Binding, type Registry } from "./registry";
import { unplacedKeys, type ControlKind, type Item, type ItemStyle, type Section } from "./Schema";
import { defaultSchema } from "./layoutStore";
import "./schemaForm.css";
import { Icon } from "../Icon";

/** the size tokens an item's `scale` multiplies, smallest first. */
const SIZE_TOKENS = ["--fs-micro", "--fs-small", "--fs-base", "--fs-md", "--fs-lg", "--fs-xl", "--fs-code"];
const TONE_TOKEN: Record<NonNullable<ItemStyle["tone"]>, string> = {
  ink: "var(--tempo-ink)", muted: "var(--tempo-muted)",
  faint: "var(--tempo-faint)", accent: "var(--tempo-accent)",
};

/**
 * an item's style as CSS. Sizes are read from the live computed tokens rather
 * than from constants, so scaling an item multiplies whatever size the theme
 * editor currently holds.
 */
function styleVars(style: ItemStyle | undefined): React.CSSProperties {
  if (!style) return {};
  const css: Record<string, string> = {};
  if (style.scale && style.scale !== 1 && typeof window !== "undefined") {
    const root = getComputedStyle(document.documentElement);
    for (const token of SIZE_TOKENS) {
      const px = parseFloat(root.getPropertyValue(token));
      if (Number.isFinite(px)) css[token] = `${(px * style.scale).toFixed(2)}px`;
    }
  }
  if (style.tone) css.color = TONE_TOKEN[style.tone];
  if (style.align) css.textAlign = style.align;
  if (style.mono) css["--font-ui"] = "var(--font-mono)";
  return css as React.CSSProperties;
}

export interface SchemaFormProps<Ctx> {
  page: string;
  ctx: Ctx;
  registry: Registry<Ctx>;
  /** renders a `custom` item (a pane the schema orders but does not describe). */
  renderCustom?: (key: string, ctx: Ctx) => React.ReactNode;
  /** default unit for length controls. */
  unit: "in" | "m";
  massUnit?: "kg" | "lb";
  /** displays alternate-unit conversions in a focusable help control. */
  conversionHints?: boolean;
  collapsible?: boolean;
}

const wrap: React.CSSProperties = { minWidth: 0 };

function controlOf<Ctx>(binding: Binding<Ctx>, item: Extract<Item, { kind: "field" }>): ControlKind {
  const allowed = allowedControls(binding.type);
  return item.control && allowed.includes(item.control) ? item.control : allowed[0];
}

function FieldControl<Ctx>({ binding, item, ctx, unit, massUnit, conversionHints }: {
  binding: Binding<Ctx>; item: Extract<Item, { kind: "field" }>; ctx: Ctx; unit: "in" | "m"; massUnit?: "kg" | "lb"; conversionHints?: boolean;
}) {
  const measure = useMeasurements();
  const kind = controlOf(binding, item);
  const value = binding.read(ctx);
  const set = (v: string) => binding.write(ctx, v);
  const hintText = item.hint ?? binding.hint;
  // an empty label leaves the naming to the section title.
  const labelText = item.label ?? binding.label;
  const aria = binding.aria ?? binding.label;
  const conversion = binding.si?.(ctx);
  const isMass = binding.type === "mass" || binding.unit === "kg";
  const hideConversion = conversionHints && labelText !== "" && (binding.type === "length" || isMass) && Boolean(conversion);
  // a length stored finer than the display steps shows its stored value, which the worked steps would round.
  const conversionStep = binding.places !== undefined ? null : binding.type === "length" ? lengthConversionStep(value) : isMass ? massConversionStep(value) : null;
  const conversionLines = (binding.type === "length" || isMass) && !conversionStep && binding.places === undefined
    ? ["No conversion is available for this input."] : [conversion].filter((line): line is QuantityText => Boolean(line));
  const label = labelText === ""
    ? undefined
    : hideConversion ? <>{labelText}<CalculationHint label={`${labelText} units`} className="schema-conversion-hint"
      calculation={{ title: `${labelText} units`, lines: conversionLines, steps: conversionStep ? [conversionStep] : undefined, note: hintText }}>?</CalculationHint></>
      : hintText ? <>{labelText}<InfoHint text={hintText} /></> : labelText;
  const si = hideConversion || conversion === undefined ? undefined : measure.text(conversion);
  const bad = binding.invalid?.(ctx) ?? false;

  if (binding.held?.(ctx)) {
    return <FormRow label={label}><span className="schema-field__held" role="note" aria-label={`${aria} is set in code`}>Set in code</span></FormRow>;
  }
  switch (kind) {
    case "length":
      return <LenField label={label} value={value} onChange={set} defaultUnit={unit} si={si} ariaLabel={aria} places={binding.places} />;
    case "mass":
      return <MassField label={label} value={value} onChange={set} si={si} ariaLabel={aria}
        defaultUnit={massUnit ?? measure.preferences.massUnit} onUnit={measure.setMassUnit} />;
    case "number":
      return (
        <FormRow label={label}>
          <NumberField value={Number(value) || 0} step={binding.step ?? 0.1} displayPrecision={binding.displayPrecision} ariaLabel={aria}
            width={72} si={si} onChange={(n) => set(String(n))} />
        </FormRow>
      );
    case "select":
      return (
        <FormRow label={label}>
          <Select aria-label={aria} value={value} style={{ width: "100%" }}
            options={binding.options?.(ctx) ?? []} onChange={set} />
        </FormRow>
      );
    case "segmented":
      return (
        <div style={label ? { margin: "7px 0" } : undefined}>
          {label && <label style={{ display: "block", color: "var(--tempo-muted)", fontSize: "var(--fs-base)", marginBottom: 4 }}>{label}</label>}
          <SegmentedControl ariaLabel={aria} value={value}
            options={binding.options?.(ctx) ?? [{ value: "true", label: "Yes" }, { value: "false", label: "No" }]}
            onChange={set} />
        </div>
      );
    case "toggle":
      return <Toggle label={label ?? aria} ariaLabel={aria} checked={value === "true"} onChange={(b) => set(String(b))} />;
    case "text":
    default:
      return binding.unit !== undefined
        ? <UnitField label={label} value={value} onChange={set} unit={binding.unit} si={si} ariaLabel={aria} />
        : <Field label={label} value={value} onChange={set} si={si} bad={bad}
            inputProps={{ "aria-label": aria, "aria-invalid": bad || undefined }} />;
  }
}

function Note({ item }: { item: Extract<Item, { kind: "note" }> }) {
  return item.tone === "heading"
    ? <h3 style={{ margin: "16px 0 8px", fontSize: "var(--fs-small)", fontWeight: 600, color: "var(--tempo-ink)" }}>{item.text}</h3>
    : <p style={{ margin: "0 0 8px", color: "var(--tempo-muted)", fontSize: "var(--fs-micro)", lineHeight: 1.45 }}>{item.text}</p>;
}

export function SchemaForm<Ctx>({ page, ctx, registry, renderCustom, unit, massUnit, conversionHints = false, collapsible = true }: SchemaFormProps<Ctx>) {
  const schema = defaultSchema(page);
  if (!schema) return null;
  const unplaced = unplacedKeys(schema, [...registry.keys()]);

  const renderItem = (item: Item, grid: boolean) => {
    if (!item.visible) return null;
    let body: React.ReactNode;
    if (item.kind === "field") {
      const binding = registry.get(item.key);
      if (!binding) {
        body = <div style={{ color: "var(--tempo-red)", fontSize: "var(--fs-micro)" }}>Unknown field “{item.key}”</div>;
      } else {
        if (binding.when && !binding.when(ctx)) return null;
        body = <div className="schema-field" data-control={controlOf(binding, item)}>
          <FieldControl binding={binding} item={item} ctx={ctx} unit={unit} massUnit={massUnit} conversionHints={conversionHints} />
        </div>;
      }
    } else if (item.kind === "note") {
      body = <Note item={item} />;
    } else {
      body = renderCustom?.(item.key, ctx) ?? null;
    }
    const presentation = styleVars(item.style);
    if (!grid) {
      return Object.keys(presentation).length > 0
        ? <div key={item.id} style={presentation}>{body}</div>
        : <Fragment key={item.id}>{body}</Fragment>;
    }
    return <div key={item.id} style={{ ...wrap, ...presentation, "--field-span": Math.min(item.span, schema.columns), gridColumn: `span ${Math.min(item.span, schema.columns)}` } as React.CSSProperties}>{body}</div>;
  };

  return <div className="schema-form" data-page={page}>
    {schema.sections.map((section, index) => {
      const grid = section.items.some((item) => item.visible && item.span < schema.columns);
      return <SchemaSection key={`${page}:${section.id}`} section={section} first={index === 0} collapsible={collapsible && schema.sections.length > 1}>
        <div className={grid ? "layout-grid" : undefined}
          style={grid ? { "--layout-cols": schema.columns, gap: "0 10px" } as React.CSSProperties : undefined}>
          {section.items.map((item) => renderItem(item, grid))}
        </div>
      </SchemaSection>;
    })}
    {unplaced.length > 0 && <section aria-label="Additional settings">
      {unplaced.map((key) => {
        const binding = registry.get(key);
        if (!binding || (binding.when && !binding.when(ctx))) return null;
        const item = { kind: "field" as const, id: `unplaced-${key}`, key, span: schema.columns, visible: true };
        return <div key={key}>
          <FieldControl binding={binding} item={item} ctx={ctx} unit={unit} massUnit={massUnit} conversionHints={conversionHints} />
        </div>;
      })}
    </section>}
  </div>;
}

function SchemaSection({ section, first, collapsible, children }: {
  section: Section; first: boolean; collapsible: boolean; children: React.ReactNode;
}) {
  const [collapsed, setCollapsed] = useState(section.collapsed);
  const closed = collapsible && collapsed;
  return <section data-layout-section={section.id}>
    <div className="schema-section__heading" style={{ display: "flex", alignItems: "center", gap: 6, margin: first ? "4px 0 8px" : "16px 0 8px" }}>
      {collapsible && <button type="button"
        aria-label={closed ? `Expand ${section.title}` : `Collapse ${section.title}`} aria-expanded={!closed}
        onClick={() => setCollapsed((value) => !value)}
        style={{ background: "none", border: 0, cursor: "pointer", color: "var(--tempo-faint)", fontSize: "var(--fs-micro)", padding: "2px 3px" }}>
        <Icon name="caret-right" size={11} style={closed ? undefined : { transform: "rotate(90deg)" }} />
      </button>}
      <h3 style={{ margin: 0, flex: 1, fontSize: "var(--fs-small)", fontWeight: 600, color: "var(--tempo-ink)" }}>{section.title}</h3>
    </div>
    {!closed && children}
  </section>;
}
