import { MeasurementScope, useMeasurements } from "../../units/useMeasurements";
import { readPreference, removePreference } from "../../workspace/preferences";
import { useEffect, useRef, useState } from "react";
import type React from "react";
import { isHolonomic, useRobotStore } from "./robotStore";
import {
  type RobotConfig as RobotCfg,
  type CornerStyle,
} from "./robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { defaultPathLimits } from "./defaultLimits";
import { formatMeasurementValue, parseLen } from "../../units/measurements";
import { lengthConversion, lengthConversionStep } from "../../units/conversionCalculation";
import { footprintDims, modulesHaveDifferentHardware } from "./deriveConstraints";
import { SWERVE_PRESETS, presetPatch, presetTreadPatch } from "./swervePresets";
import { configurationIssue } from "./configurationValidation";
import { RobotDiagram } from "./RobotDiagram";
import { Button } from "../../components/Button";
import { InfoHint } from "../../components/InfoHint";
import { CalculationHint } from "../../components/CalculationHint";
import { fraction, number, quantity, sum, symbol, type EquationStep } from "../../components/math/expression";
import { Select } from "../../components/form/Select";
import { RobotConstantBindings } from "./RobotConstants";
import { RobotInertia, RobotLimits, RobotMetrics, RobotWheelCof } from "./RobotLimits";
import { RobotFollowing, RobotGamePack, RobotKeptCode, RobotMeasured, RobotPlanning, RobotReplanning, RobotTerrain, RobotYearNotice, useUntranslated } from "./RobotTuning";
import { heldCalls } from "./tuning";
import { HeldValue, useHeldSettings } from "./HeldSetting";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { LenField } from "../../components/form/Controls";
import { SchemaForm } from "../../components/form/SchemaForm";
import { BUMPER_PAGE, bumperRegistry } from "./form/bumpers";
import { MECANUM_PAGE, SWERVE_PAGE, TANK_PAGE, mecanumRegistry, swerveRegistry, tankRegistry } from "./form/powertrain";
import { DRIVETRAIN_PAGE, DRIVE_MODEL_PAGE, drivetrainRegistry, driveModelRegistry, type RobotFormCtx } from "./form/drivetrain";
import { footprintTurnRadiusM, footprintWheelPositions, mecanumWheelOffsetsSet } from "./mecanum";
import { navigate } from "../../app/router";
import { usePracticeStage } from "../../app/shellMain";
import { Icon } from "../../components/Icon";
import "./robotConfig.css";
import { ImportToast } from "./ImportToast";

// UnitField / LenField live in src/components/form/Controls.tsx: the schema renderer and
// these hand-written panes must draw the same control.

function BumperMeasurement({ label, value }: { label: string; value: string }) {
  const measure = useMeasurements();
  const formula = lengthConversion(value);
  const step = lengthConversionStep(value);
  return formula && step ? <CalculationHint label={`${label} calculation`} calculation={{ title: label, lines: [formula], steps: [step] }}>
    = {measure.format(parseLen(value))}
  </CalculationHint> : <>Unavailable</>;
}

// DiagramArea

interface Api {
  cfg: RobotCfg;
  setCfg: (p: Partial<RobotCfg> | ((c: RobotCfg) => RobotCfg)) => void;
  activeSection: string;
  sel: string;
  hoveredModule: string | null;
  onModuleHover: (id: string | null) => void;
  dimensionMode: "frame" | "footprint";
  onDimensionMode: (mode: "frame" | "footprint") => void;
  settings: { team: string; units: "in" | "m" };
  bumperSel: string | null;
  setBumperSel: (p: string | null) => void;
  pickModule: (id: string) => void;
  pickBumper: (part: string) => void;
  pickFrame: () => void;
  fieldRequest: { label: string; section: string; group: string; revision: number } | null;
  sectionRequest: { id: string; revision: number } | null;
  onSectionChange: (section: string) => void;
  onModuleFocus: (id: string) => void;
  showSection: (id: string) => void;
}

function DiagramArea({ api }: { api: Api }) {
  const { cfg, sel, settings, activeSection, bumperSel, pickModule, pickBumper, pickFrame } = api;
  const fp = footprintDims(cfg);
  const size = (value: number) => formatMeasurementValue(value, "m", { units: settings.units, angularUnit: "rad" }, 2);
  const footprintSteps: EquationStep[] = [
    {
      label: "Outer length",
      left: symbol("L"),
      right: [
        sum(symbol("L", "frame"), symbol("b", "front"), symbol("b", "back")),
        sum(...[cfg.drivetrain.length, cfg.bumper.front, cfg.bumper.back].map((value) => quantity(parseLen(value), "m"))),
        quantity(fp.lenM, "m"),
      ],
      description: "Frame length plus front and back bumper thickness.",
    },
    {
      label: "Outer width",
      left: symbol("W"),
      right: [
        sum(symbol("W", "frame"), symbol("b", "left"), symbol("b", "right")),
        sum(...[cfg.drivetrain.width, cfg.bumper.left, cfg.bumper.right].map((value) => quantity(parseLen(value), "m"))),
        quantity(fp.widM, "m"),
      ],
      description: "Frame width plus left and right bumper thickness.",
    },
    ...(settings.units === "in" ? [
      { label: "Length in inches", left: symbol("L"), right: [fraction(quantity(fp.lenM, "m"), quantity(0.0254, "m/in")), quantity(size(fp.lenM), "in")] },
      { label: "Width in inches", left: symbol("W"), right: [fraction(quantity(fp.widM, "m"), quantity(0.0254, "m/in")), quantity(size(fp.widM), "in")] },
    ] : []),
  ];
  return (
    <section className="robot-config__preview" aria-label="Robot preview">
      <div className="robot-config__preview-header">
        <h3>Robot preview<InfoHint text="Hover over a module or its position row to highlight both. Select the frame, a bumper side or corner, or a module to edit its properties. Frame and Bumpers choose the displayed dimensions. The front of the robot faces up." /></h3>
        <SegmentedControl ariaLabel="Preview dimensions" size="sm" value={api.dimensionMode}
          options={[{ value: "frame", label: "Frame" }, { value: "footprint", label: "Bumpers" }]}
          onChange={(value) => api.onDimensionMode(value as "frame" | "footprint")} />
      </div>
      <div className="robot-config__diagram">
        <RobotDiagram
          cfg={cfg}
          sel={activeSection === "modules" ? sel : ""}
          hoveredModule={api.hoveredModule}
          onModuleHover={api.onModuleHover}
          team={settings.team}
          onPick={pickModule}
          onPickFrame={pickFrame}
          selectionMode="all"
          dimensionMode={api.dimensionMode}
          units={settings.units}
          bumperMode={activeSection === "bumpers"}
          bumperSel={activeSection === "bumpers" ? bumperSel : null}
          onPickPart={pickBumper}
        />
      </div>
      <div className="robot-config__footprint">
        <span>Overall size · L × W</span>
        {Number.isFinite(fp.lenM) && Number.isFinite(fp.widM) ? <CalculationHint label="Bumper footprint calculation" calculation={{
          title: "Bumper footprint",
          steps: footprintSteps,
          lines: [],
          note: "Outer bounds include bumper thickness. Chamfers and rounded corners shape the outline within these bounds.",
        }}>{size(fp.lenM)} × {size(fp.widM)} {settings.units}</CalculationHint> : <span>Unavailable</span>}
      </div>
      <RobotMetrics cfg={cfg} />
    </section>
  );
}

// ModulePane

interface ModulePaneProps {
  cfg: RobotCfg;
  sel: string;
  hoveredModule: string | null;
  onModuleHover: (id: string | null) => void;
  onModuleFocus: (id: string) => void;
  setMod: (id: string, patch: Partial<RobotCfg["modules"][0]>) => void;
  applyAll: (patch: Partial<RobotCfg["modules"][0]>, preset?: RobotCfg["swervePreset"], tread?: ReturnType<typeof presetTreadPatch>) => void;
  setCfg: (fn: (c: RobotCfg) => RobotCfg) => void;
  units: "in" | "m";
  /** mecanum wheels share this pane without the swerve module presets. */
  mecanum?: boolean;
}

const MODULE_LABELS: Record<string, string> = { FL: "Front left", FR: "Front right", BL: "Back left", BR: "Back right" };

function ModulePane({ cfg, sel, hoveredModule, onModuleHover, onModuleFocus, setMod, applyAll, setCfg, units, mecanum = false }: ModulePaneProps) {
  const measure = useMeasurements();
  const held = useHeldSettings(cfg);
  if (!cfg.modules.length) return null;
  const shared = cfg.modules[0];
  const mixed = modulesHaveDifferentHardware(cfg);
  const pIdx = cfg.swervePreset ? SWERVE_PRESETS.findIndex((p) => p.label === cfg.swervePreset?.label) : -1;
  const preset = pIdx >= 0 ? SWERVE_PRESETS[pIdx] : null;
  const rIdx = preset && cfg.swervePreset?.ratio ? preset.ratios.findIndex((r) => r.name === cfg.swervePreset?.ratio) : -1;

  const cots = held.has("preset") ? <div className="robot-config__preset"><HeldValue label="Module preset" /></div> : (
    <div className="robot-config__preset">
      <div className="robot-config__preset-fields">
      <label>Module preset
      <Select aria-label="swerve module preset" value={String(pIdx)}
        onChange={(v) => {
          const idx = Number(v);
          const next = SWERVE_PRESETS[idx];
          if (!next) {
            setCfg((c) => ({ ...c, swervePreset: null }));
            return;
          }
          const ratio = next.ratios.find((entry) => entry.name === cfg.swervePreset?.ratio) ?? next.ratios[0];
          if (ratio) applyAll(presetPatch(next, ratio), { label: next.label, ratio: ratio.name }, presetTreadPatch(next));
        }}
        options={[{ value: "-1", label: "Custom" }, ...SWERVE_PRESETS.map((p, i) => ({ value: String(i), label: p.label }))]}
        style={{ width: "100%" }} /></label>
      <label>Gear preset
      <Select aria-label="drive ratio preset" value={String(rIdx)}
        onChange={(v) => {
          const ri = Number(v);
          if (preset && ri >= 0) applyAll(presetPatch(preset, preset.ratios[ri]), { label: preset.label, ratio: preset.ratios[ri].name });
          else if (preset) setCfg((c) => ({ ...c, swervePreset: { label: preset.label, ratio: null } }));
        }}
        options={preset
          ? [{ value: "-1", label: "Custom" }, ...preset.ratios.map((r, i) => ({
            value: String(i),
            label: `${r.name} · ${measure.value(r.reduction, "")}:1${i === rIdx && Number(shared.gearing) !== r.reduction ? " (custom gearing)" : ""}`,
          }))]
          : [{ value: "-1", label: "Custom" }]}
        style={{ width: "100%" }} /></label>
      </div>
    </div>
  );

  const part = mecanum ? "wheel" : "module";
  const footprintArm = mecanum && !mecanumWheelOffsetsSet(cfg);
  const positions = footprintArm ? (
    <div className="robot-config__module-positions" role="group" aria-label="Footprint lever arm">
      <div className="robot-config__selection">From bumper footprint<InfoHint text="Without wheel positions the turning lever arm is the largest |x| + |y| over the bumper outline's corners, as the robot code derives it when it sets no wheel offsets. Square corners give half the footprint length plus half its width. Setting wheel positions exports them as wheel offsets." /></div>
      <div className="robot-config__module-summary-detail">Turning lever arm {measure.format(footprintTurnRadiusM(cfg))}</div>
      {!held.has("drivetrainType") && <Button size="sm" onClick={() => setCfg((c) => ({ ...c, mecanumWheelOffsets: true, modules: footprintWheelPositions(c) }))}>Set wheel positions</Button>}
    </div>
  ) : (
    <div className="robot-config__module-positions">
      <div className="robot-config__selection">From frame center<InfoHint text={`Each ${part} has its own position relative to the center of the drivetrain frame. Positive X is forward; positive Y is left. Negative values place a ${part} behind or to the right of the center.`} /></div>
      <div className="robot-config__position-head" aria-hidden="true"><span>{mecanum ? "Wheel" : "Module"}</span><span>Forward (X)</span><span>Left (Y)</span></div>
      {cfg.modules.map((module) => <div key={module.id} className="robot-config__position-row"
        role="group" aria-label={`${MODULE_LABELS[module.id] ?? module.id} ${part} position`}
        data-selected={sel === module.id || undefined} data-highlighted={hoveredModule === module.id || undefined}
        onPointerEnter={() => onModuleHover(module.id)} onPointerLeave={() => onModuleHover(null)}
        onFocusCapture={() => onModuleFocus(module.id)}>
        <span title={MODULE_LABELS[module.id] ?? module.id}>{module.id}</span>
        {held.has(`module.${module.id}.x`) ? <HeldValue label={`${MODULE_LABELS[module.id] ?? module.id} X`} /> : <LenField value={module.x} ariaLabel={`${MODULE_LABELS[module.id] ?? module.id} X`}
          onChange={(value) => setMod(module.id, { x: value })} defaultUnit={units} />}
        {held.has(`module.${module.id}.y`) ? <HeldValue label={`${MODULE_LABELS[module.id] ?? module.id} Y`} /> : <LenField value={module.y} ariaLabel={`${MODULE_LABELS[module.id] ?? module.id} Y`}
          onChange={(value) => setMod(module.id, { y: value })} defaultUnit={units} />}
      </div>)}
      {mecanum && !held.has("drivetrainType") && !held.has("module.FL.x") && <Button size="sm" onClick={() => setCfg((c) => ({ ...c, mecanumWheelOffsets: false }))}>Use bumper footprint</Button>}
    </div>
  );

  return (
    <div>
      <SchemaForm page={mecanum ? MECANUM_PAGE : SWERVE_PAGE} unit={units} registry={mecanum ? mecanumRegistry : swerveRegistry} conversionHints collapsible={false}
        ctx={{ cfg, held, setHardware: (patch) => applyAll(patch) }}
        renderCustom={(key) => key === "hardwareStatus" ? <div className="robot-config__shared-hardware">
          <div className="robot-config__selection"><span className="robot-config__scope">{mecanum ? "All wheels" : "All modules"}</span><InfoHint text={mecanum
            ? "These hardware fields update all four wheels together. Each wheel keeps its own position."
            : "These hardware fields update all modules together. Each module keeps its own position. Selecting a module preset sets the preset's default tread and COF: Colson for the MK4 family, Spike Grip for the MK5, and no tread at COF 1.0 for modules without a measured wheel. Ratio changes and manual hardware edits keep tread and COF."} /></div>
          {mixed && <>
            <table className="robot-config__hardware-table" aria-label="Stored module hardware">
              <thead><tr><th>Module</th><th>Motor</th><th>Ratio</th><th>Radius</th></tr></thead>
              <tbody>{cfg.modules.map((module) => <tr key={module.id}><th scope="row">{module.id}</th><td>{module.motor}</td><td>{measure.value(Number(module.gearing), "")}</td><td>{measure.format(parseLen(module.wheel))}</td></tr>)}</tbody>
            </table>
            <Button size="sm" variant="primary" onClick={() => applyAll({ motor: shared.motor, gearing: shared.gearing, wheel: shared.wheel })}>
              Use {shared.id} hardware for all
            </Button>
          </>}
        </div>
          : key === "cotsPreset" ? mixed || mecanum ? null : cots
          : key === "modulePositions" ? positions
          : null} />
    </div>
  );
}

// DifferentialPane (tank drivetrain: independent left/right gearboxes)

function DifferentialPane({ cfg, setCfg, units }: {
  cfg: RobotCfg; setCfg: (fn: (c: RobotCfg) => RobotCfg) => void; units: "in" | "m";
}) {
  const setSide = (side: "left" | "right", patch: Partial<RobotCfg["differential"]["left"]>) =>
    setCfg((c) => ({ ...c, differential: { ...c.differential, [side]: { ...c.differential[side], ...patch } } }));
  const total = cfg.differential.left.count + cfg.differential.right.count;
  const over = total > 4;
  const held = useHeldSettings(cfg);

  return (
    <div>
      <SchemaForm page={TANK_PAGE} unit={units} registry={tankRegistry} ctx={{ cfg, held, setSide, setTrackWidth: (trackWidth) => setCfg((c) => ({ ...c, trackWidth })) }} conversionHints collapsible={false}
        renderCustom={(key) => key === "motorBudget" ? (
          <p style={{ fontSize: "var(--fs-micro)", color: over ? "var(--tempo-red, #ff6b6b)" : "var(--tempo-muted)", margin: "0 0 8px", lineHeight: 1.4 }}>
            Motors: <CalculationHint label="Drive motor count calculation" calculation={{ title: "Drive motors", lines: [
              "Total motors = left motors + right motors",
              `${cfg.differential.left.count} + ${cfg.differential.right.count} = ${total}`,
            ], steps: [{
              label: "Total motors", left: symbol("N"),
              right: [sum(symbol("N", "left"), symbol("N", "right")), sum(number(cfg.differential.left.count), number(cfg.differential.right.count)), number(total)],
            }] }}>{total}/4</CalculationHint>{over ? " (R502 limit exceeded)" : ""}
          </p>
        ) : null} />
    </div>
  );
}

// BumperPane

interface BumperPaneProps {
  cfg: RobotCfg;
  setBump: (patch: Partial<RobotCfg["bumper"]>) => void;
  units: "in" | "m";
  sel: string | null;
  setSel: (p: string | null) => void;
}

const CORNER_OPTS = [{ value: "square", label: "Square" }, { value: "round", label: "Round" }, { value: "chamfer", label: "Chamfer" }];
const SIDE_LABEL: Record<string, string> = { front: "Front", back: "Back", left: "Left", right: "Right" };
const CORNER_LABEL: Record<string, string> = { fl: "Front-left", fr: "Front-right", bl: "Back-left", br: "Back-right" };

function BumperPane({ cfg, setBump, units, sel, setSel }: BumperPaneProps) {
  const b = cfg.bumper;
  const held = useHeldSettings(cfg);
  const setCorner = (k: keyof RobotCfg["bumper"]["corners"], v: string) =>
    setBump({ corners: { ...b.corners, [k]: v as CornerStyle } });

  // quick editor driven by clicking a corner/side on the robot diagram.
  const [selKind, selKey] = (sel ?? "").split(":");
  const cornerStyleOf = (k: string): CornerStyle => (b.perCorner ? b.corners[k as keyof typeof b.corners] : b.style);
  const setCornerStyle = (k: string, style: string) => {
    const base = b.perCorner ? b.corners : { fl: b.style, fr: b.style, bl: b.style, br: b.style };
    setBump({ perCorner: true, corners: { ...base, [k]: style as CornerStyle } });
  };

  return (
    <div>
      {selKind === "corner" && selKey && (
        <div className="robot-config__part" role="group" aria-label="Selected bumper corner">
          <div className="robot-config__part-heading">
            <h3>{CORNER_LABEL[selKey]} corner</h3>
            <Button size="sm" aria-label="All bumpers" onClick={() => setSel(null)}>All bumpers</Button>
          </div>
          {held.has("bumper.shape") ? <HeldValue label="Corner shape" /> : <SegmentedControl ariaLabel="Selected corner shape" value={cornerStyleOf(selKey)} onChange={(v) => setCornerStyle(selKey, v)} options={CORNER_OPTS} />}
          {!held.has("bumper.shape") && cornerStyleOf(selKey) === "round" && <LenField label={<>Shared radius<InfoHint text="The radius applies to every rounded bumper corner." /></>} ariaLabel="Shared radius" value={b.radius} onChange={(v) => setBump({ radius: v })} defaultUnit={units} si={<BumperMeasurement label="Radius conversion" value={b.radius} />} />}
          {!held.has("bumper.shape") && cornerStyleOf(selKey) === "chamfer" && <LenField label={<>Shared chamfer<InfoHint text="The chamfer length applies to every chamfered bumper corner." /></>} ariaLabel="Shared chamfer" value={b.chamfer} onChange={(v) => setBump({ chamfer: v })} defaultUnit={units} si={<BumperMeasurement label="Chamfer conversion" value={b.chamfer} />} />}
        </div>
      )}
      {selKind === "side" && selKey && (
        <div className="robot-config__part" role="group" aria-label="Selected bumper side">
          <div className="robot-config__part-heading">
            <h3>{SIDE_LABEL[selKey]} bumper</h3>
            <Button size="sm" aria-label="All bumpers" onClick={() => setSel(null)}>All bumpers</Button>
          </div>
          {held.has(`bumper${selKey[0].toUpperCase()}${selKey.slice(1)}`) ? <HeldValue label="Thickness" />
            : <LenField label="Thickness" value={(b as unknown as Record<string, string>)[selKey]} onChange={(v) => setBump({ [selKey]: v } as Partial<RobotCfg["bumper"]>)} defaultUnit={units} si={<BumperMeasurement label="Thickness conversion" value={(b as unknown as Record<string, string>)[selKey]} />} />}
        </div>
      )}

      {!sel && <SchemaForm page={BUMPER_PAGE} ctx={{ cfg, setBump, held }} registry={bumperRegistry} unit={units} conversionHints collapsible={false}
        renderCustom={(key) => (key === "cornerGrid" && b.perCorner && !held.has("bumper.shape") ? (
          // laid out like the robot from above: front row on top, back row below.
          <div style={{ display: "grid", gridTemplateColumns: "repeat(2,minmax(0,1fr))", gap: "8px", marginTop: 10 }}>
            {(["fl", "fr", "bl", "br"] as const).map((k) => (
              <div key={k}>
                <label style={{ display: "block", color: "var(--tempo-muted)", fontSize: "var(--fs-micro)", marginBottom: "4px" }}>
                  {CORNER_LABEL[k]}
                </label>
                <Select aria-label={`${CORNER_LABEL[k]} corner shape`} value={b.corners[k]} onChange={(v) => setCorner(k, v)} options={CORNER_OPTS} style={{ width: "100%" }} />
              </div>
            ))}
          </div>
        ) : null)} />}
    </div>
  );
}

// ConfigPanel

const SECTIONS = [
  { value: "drivetrain", label: "Chassis" },
  { value: "bumpers", label: "Bumpers" },
  { value: "modules", label: "Modules" },
  { value: "wheels", label: "Wheels" },
  { value: "limits", label: "Path limits" },
  { value: "following", label: "Path following" },
  { value: "measured", label: "Measured limits" },
  { value: "planning", label: "Planning" },
  { value: "replanning", label: "Replanning" },
  { value: "terrain", label: "Terrain" },
  { value: "gamePack", label: "Game pack" },
];

/** The chain calls each section's fields write. */
const SECTION_CALLS: Readonly<Record<string, readonly string[]>> = {
  drivetrain: ["withMass", "withFrame"],
  bumpers: ["withBumpers", "withFootprint"],
  modules: ["withModule", "withModuleOffsets", "withTank", "withMecanum"],
  limits: ["withLimits"],
  measured: ["withMeasured"],
  planning: ["withPlanning"],
  replanning: ["withReplanning"],
  terrain: ["withTerrain"],
  gamePack: ["withGamePack"],
};

/** The calls that, held whole, leave a section nothing to edit: its heading says so. */
const WHOLE_SECTIONS: Readonly<Record<string, readonly string[]>> = {
  bumpers: ["withBumpers", "withFootprint"], measured: ["withMeasured"], planning: ["withPlanning"],
  replanning: ["withReplanning"], terrain: ["withTerrain"], gamePack: ["withGamePack"],
};

/** swerve keeps the Modules heading; mecanum and differential name the hardware that drives their wheels. */
function modulesSectionLabel(cfg: RobotCfg): string {
  return cfg.drivetrainType === "swerve" ? "Modules" : "Drive hardware";
}


function RobotForm({ cfg, setCfg, units, page }: {
  cfg: RobotCfg;
  setCfg: (updater: (c: RobotCfg) => RobotCfg) => void;
  units: "in" | "m";
  page: typeof DRIVETRAIN_PAGE | typeof DRIVE_MODEL_PAGE;
}) {
  const massUnit = useMeasurements().preferences.massUnit;
  const maxV = useSettingsStore((s) => s.maxV);
  const maxA = useSettingsStore((s) => s.maxA);
  const maxC = useSettingsStore((s) => s.maxC);
  const autoPathLimits = useSettingsStore((s) => s.autoPathLimits);
  const update = useSettingsStore((s) => s.update);
  const held = useHeldSettings(cfg);
  const ctx: RobotFormCtx = {
    cfg,
    held,
    set: (patch) => setCfg((c) => ({ ...c, ...patch })),
    setDt: (patch) => setCfg((c) => ({ ...c, drivetrain: { ...c.drivetrain, ...patch } })),
    constraints: defaultPathLimits({ maxV, maxA, maxC, autoPathLimits }, cfg),
    updateConstraints: update,
  };
  return (
    <div>
      <SchemaForm page={page} ctx={ctx} conversionHints collapsible={false}
        renderCustom={(key) => key === "momentOfInertia" && isHolonomic(cfg.drivetrainType) ? <RobotInertia cfg={cfg} set={ctx.set} />
          : key === "wheelCof" ? <RobotWheelCof cfg={cfg} set={ctx.set} />
          : null}
        registry={page === DRIVETRAIN_PAGE ? drivetrainRegistry : driveModelRegistry} unit={units} massUnit={massUnit} />
      {page === DRIVE_MODEL_PAGE && cfg.driveSpeedAt12V?.trim() && !held.has("driveSpeedAt12V") && <Button size="sm" onClick={() => ctx.set({ driveSpeedAt12V: "" })}>Use motor estimate</Button>}
    </div>
  );
}

function ConfigPanel({ api, panelRef, scrollPosition, children }: {
  api: Api;
  panelRef: React.RefObject<HTMLElement>;
  scrollPosition: React.MutableRefObject<number>;
  children: React.ReactNode;
}) {
  const { cfg, setCfg, sel, settings } = api;
  const lang = useSettingsStore((state) => state.defaultLang);
  const scrollRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    if (scrollRef.current) {
      scrollRef.current.scrollTop = scrollPosition.current;
    }
  }, [scrollPosition]);

  useEffect(() => {
    const request = api.sectionRequest;
    const scroll = scrollRef.current;
    const target = panelRef.current?.querySelector<HTMLElement>(`[data-robot-section="${request?.id}"]`);
    if (!request || !scroll || !target) return;
    scroll.scrollTop += target.getBoundingClientRect().top - scroll.getBoundingClientRect().top - 24;
    target.querySelector<HTMLElement>("h2")?.focus({ preventScroll: true });
  }, [api.sectionRequest, panelRef]);

  useEffect(() => {
    const request = api.fieldRequest, panel = panelRef.current;
    if (!request || !panel) return;
    const group = panel.querySelector(`[data-robot-section="${request.group}"]`);
    const section = request.section ? group?.querySelector(`[data-layout-section="${request.section}"]`) : group;
    const frame = requestAnimationFrame(() => {
      const field = section?.querySelector<HTMLElement>(`[aria-label="${request.label}"]`);
      const input = field?.getAttribute("role") === "radiogroup" ? field.querySelector<HTMLElement>("[aria-checked=true]") : field;
      if (!input) return;
      const scroll = scrollRef.current;
      if (scroll) {
        const bounds = scroll.getBoundingClientRect(), target = input.getBoundingClientRect();
        if (target.top < bounds.top + 24) scroll.scrollTop += target.top - bounds.top - 24;
        else if (target.bottom > bounds.bottom - 24) scroll.scrollTop += target.bottom - bounds.bottom + 24;
      }
      input.focus({ preventScroll: true });
    });
    return () => cancelAnimationFrame(frame);
  }, [api.fieldRequest, panelRef]);

  const setBump = (patch: Partial<RobotCfg["bumper"]>) => setCfg((c) => ({ ...c, bumper: { ...c.bumper, ...patch } }));
  const setMod = (id: string, patch: Partial<RobotCfg["modules"][0]>) =>
    setCfg((c) => ({ ...c, modules: c.modules.map((m) => m.id === id ? { ...m, ...patch } : m) }));
  const applyAll = (patch: Partial<RobotCfg["modules"][0]>, preset?: RobotCfg["swervePreset"], tread?: ReturnType<typeof presetTreadPatch>) =>
    setCfg((c) => ({
      ...c,
      modules: c.modules.map((m) => ({ ...m, ...patch })),
      swervePreset: preset === undefined ? c.swervePreset : preset,
      ...tread,
    }));

  const held = heldCalls(cfg.keptCode, lang);
  const untranslated = useUntranslated(cfg);
  const section = (id: string, title: string, content: React.ReactNode) => (
    <section key={id} id={`robot-settings-${id}`} data-robot-section={id}
      className="robot-config__settings-section" aria-labelledby={`robot-heading-${id}`}
      onFocusCapture={() => api.onSectionChange(id)}>
      <h2 id={`robot-heading-${id}`} tabIndex={-1}>{title}{SECTION_CALLS[id]?.some((call) => held.has(call)) && <span className="robot-config__held">Set in code</span>}</h2>
      {!WHOLE_SECTIONS[id]?.some((call) => held.has(call)) && content}
    </section>
  );

  return (
    <section ref={panelRef} className="robot-config__controls" aria-label="Robot properties">
      <div ref={scrollRef} className="robot-config__controls-scroll" onScroll={() => {
        const scroll = scrollRef.current;
        if (!scroll) return;
        scrollPosition.current = scroll.scrollTop;
      }}>
        <div className="robot-config__settings">
          {children}
          <RobotYearNotice />
          <RobotConstantBindings />
          {section("drivetrain", "Chassis", <RobotForm page={DRIVETRAIN_PAGE} cfg={cfg} setCfg={setCfg} units={settings.units} />)}
          {section("bumpers", "Bumpers", <BumperPane cfg={cfg} setBump={setBump} units={settings.units} sel={api.bumperSel} setSel={api.setBumperSel} />)}
          {section("modules", modulesSectionLabel(cfg),
            cfg.drivetrainType === "differential"
              ? <DifferentialPane cfg={cfg} setCfg={setCfg} units={settings.units} />
              : <ModulePane cfg={cfg} sel={sel} hoveredModule={api.hoveredModule} onModuleHover={api.onModuleHover}
                onModuleFocus={api.onModuleFocus} setMod={setMod} applyAll={applyAll} setCfg={setCfg} units={settings.units}
                mecanum={cfg.drivetrainType === "mecanum"} />)}
          {section("wheels", "Wheels", <RobotForm page={DRIVE_MODEL_PAGE} cfg={cfg} setCfg={setCfg} units={settings.units} />)}
          {section("limits", "Path limits", <RobotLimits cfg={cfg} showMetrics={false} />)}
          {section("following", "Path following", <RobotFollowing cfg={cfg} />)}
          {section("measured", "Measured limits", <RobotMeasured cfg={cfg} />)}
          {section("planning", "Planning", <RobotPlanning cfg={cfg} />)}
          {section("replanning", "Replanning", <RobotReplanning cfg={cfg} />)}
          {section("terrain", "Terrain", <RobotTerrain cfg={cfg} />)}
          {section("gamePack", "Game pack", <RobotGamePack cfg={cfg} />)}
          {(!!cfg.keptCode?.[lang]?.calls.length || cfg.keptCodeWithheld || !!untranslated.length) && section("kept", "From your code", <RobotKeptCode cfg={cfg} />)}
        </div>
      </div>
    </section>
  );
}

export function RobotConfig() {
  return <MeasurementScope value="robot"><RobotConfiguration /></MeasurementScope>;
}

function RobotConfiguration() {
  const measure = useMeasurements();
  const controlsRef = useRef<HTMLElement>(null);
  const scrollPosition = useRef(0);
  const cfg = useRobotStore((s) => s.config);
  const setCfg = useRobotStore((s) => s.setRobot);
  const team = useSettingsStore((s) => s.team);
  const units = measure.preferences.units;

  const [initialSection] = useState(() => {
    try {
      const id = readPreference("tempo-robot-section", true);
      return SECTIONS.some((section) => section.value === id) ? id : null;
    } catch { return null; }
  });
  const [activeSection, setActiveSection] = useState(initialSection ?? "drivetrain");
  const [sel, setSel] = useState("FL");
  const [hoveredModule, setHoveredModule] = useState<string | null>(null);
  const [dimensionMode, setDimensionMode] = useState<"frame" | "footprint">("footprint");
  const [bumperSel, setBumperSel] = useState<string | null>(null);
  const revision = useRef(0);
  const [fieldRequest, setFieldRequest] = useState<Api["fieldRequest"]>(null);
  const [sectionRequest, setSectionRequest] = useState<Api["sectionRequest"]>(initialSection ? { id: initialSection, revision: 0 } : null);

  const showSection = (id: string) => {
    setActiveSection(id); setFieldRequest(null);
    setSectionRequest({ id, revision: ++revision.current });
    if (id === "bumpers") setBumperSel(null);
  };
  const requestField = (group: string, label: string, section: string) => {
    setActiveSection(group); setSectionRequest(null);
    setFieldRequest({ label, section, group, revision: ++revision.current });
  };
  const pickModule = (id: string) => { setSel(id); requestField("modules", `${MODULE_LABELS[id] ?? id} X`, "offset"); };
  const pickBumper = (part: string) => {
    setBumperSel(part);
    setDimensionMode("footprint");
    requestField("bumpers", part.startsWith("corner:") ? "Selected corner shape" : "Thickness", "");
  };
  const pickFrame = () => { setDimensionMode("frame"); requestField("drivetrain", "Length", "frame"); };

  useEffect(() => { setHoveredModule(null); }, [cfg.drivetrainType]);

  useEffect(() => {
    try {
      if (initialSection !== null && readPreference("tempo-robot-section", true) === initialSection) {
        removePreference("tempo-robot-section", true);
      }
    } catch { /* session storage can be unavailable in private mode. */ }
  }, [initialSection]);

  const api: Api = {
    cfg, setCfg, activeSection, sel, settings: { team, units },
    hoveredModule, onModuleHover: setHoveredModule, dimensionMode, onDimensionMode: setDimensionMode,
    bumperSel, setBumperSel, pickModule, pickBumper, pickFrame,
    fieldRequest, sectionRequest, onSectionChange: setActiveSection, onModuleFocus: setSel, showSection,
  };
  const sections = SECTIONS.map((entry) => entry.value === "modules" ? { ...entry, label: modulesSectionLabel(cfg) } : entry);
  const problem = configurationIssue(cfg);
  const problemSection = problem ? sections.find((entry) => entry.value === problem.section) : null;

  return (
    <main className="robot-config" data-testid="robot-config">
      <RobotHeader />
      <div className="robot-config__body">
        <ConfigPanel api={api} panelRef={controlsRef} scrollPosition={scrollPosition}>
          {problem && <div className="robot-config__issue" role="alert">
            <Icon name="info" className="robot-config__issue-icon" />
            <span>{measure.text(problem.message)}</span>
            <Button size="sm" onClick={() => showSection(problem.section)}>Review {problemSection?.label ?? "settings"}</Button>
          </div>}
        </ConfigPanel>
        <DiagramArea api={api} />
      </div>
      <ImportToast />
    </main>
  );
}

/** the Robot screen's title and the way to the setup code. */
function RobotHeader() {
  const practice = usePracticeStage();
  return <header className="robot-config__header tempo-page-header">
    {practice && <span className="practice-bar__label">Practice</span>}
    <h1 className="robot-config__title">Robot</h1>
    <span className="robot-config__spacer" />
    <Button iconLeft={<Icon name="code" />} data-tutorial="robot-setup-code" onClick={() => navigate({ view: "code", id: "setup" })}>Setup code</Button>
  </header>;
}

