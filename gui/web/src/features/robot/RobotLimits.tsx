import { measurement, quantityText } from "../../units/measurements";
import { useMeasurements } from "../../units/useMeasurements";
import { InfoHint } from "../../components/InfoHint";
import { CalculationContent, CalculationHint } from "../../components/CalculationHint";
import { Icon } from "../../components/Icon";
import { useEffect, useId, useState } from "react";
import { quantity, symbol } from "../../components/math/expression";
import { Field } from "../../components/form/Field";
import { NumberField } from "../../components/form/NumberField";
import { UnitField } from "../../components/form/Controls";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { useSettingsStore } from "../settings/settingsStore";
import { isRedAllianceIssue } from "../robotCode/configureCall";
import { callDiffers, projectCall } from "../robotCode/configureScan";
import { refreshProjectFacts, useProjectFactsStore } from "../robotCode/projectFacts";
import { configurationIssue } from "./configurationValidation";
import { calculatedPathLimits, defaultPathLimits, type DefaultPathLimits } from "./defaultLimits";
import { plannedAngularLimits, plannedPathLimits, runtimeLimits, type LoweredBy } from "./runtimeLimits";
import { deriveConstraints, driveCalibrationWarnings } from "./deriveConstraints";
import { robotCalculations } from "./robotCalculations";
import { HeldValue, useHeldSettings } from "./HeldSetting";
import type { RobotConfig } from "./robotStore";
import "./robotLimits.css";
import { isHolonomic, useRobotStore } from "./robotStore";
import { OptionalNumberField } from "../paths/OptionalNumberField";
import { angularLimitSources, configuredAngularLimits } from "./angularLimits";
import { calculatedWheelCof, configuredWheelCof, WHEEL_TREADS } from "./wheelTreads";
import { deriveConstraintDetails } from "./deriveConstraints";

const ANGULAR_FIELDS = [
  { key: "maxAngularVelocityRadS", source: "velocity", calculation: "angularVelocity", label: "Angular velocity", suffix: "/s" },
  { key: "maxAngularAccelerationRadS2", source: "acceleration", calculation: "angularAcceleration", label: "Angular acceleration", suffix: "/s²" },
] as const;

/** what the robot holds a limit at, named after a "Plans at" value. */
const LOWERED_BY: Record<LoweredBy, string> = {
  ceiling: "the hardware ceiling", measured: "the measured limit", acceleration: "the acceleration limit",
};

/** shown and planned values that print differently are different limits. */
const differs = (planned: number, shown: number) => Number.isFinite(planned) && Math.abs(planned - shown) > 0.005 * Math.max(planned, shown);

function RobotAngularLimits({ cfg, settings }: { cfg: RobotConfig; settings: DefaultPathLimits }) {
  const setRobot = useRobotStore((state) => state.setRobot);
  const measure = useMeasurements();
  const sources = angularLimitSources(cfg);
  const limits = configuredAngularLimits(cfg);
  const planned = plannedAngularLimits(cfg, settings);
  const calculations = robotCalculations(cfg);
  const invalid = !calculations;
  const held = useHeldSettings(cfg);
  const measured = cfg.tuning?.measured ?? {};
  return <section className="robot-limits__rotation" aria-label="Robot rotation limits">
    <h3>Rotation limits<InfoHint text="Robot-wide limits cap every path. The calculated values come from the hardware. The robot turns at the default path velocity over the farthest module's distance from the robot center, and at the angular acceleration the default path acceleration gives against the bumper outline's inertia. A custom limit above the hardware ceiling plans at the ceiling, and a blank one takes the limit the robot calculates. Translation and rotation share wheel speed and traction." /></h3>
    {ANGULAR_FIELDS.map(({ key, source, calculation, label, suffix }) => {
      if (held.has(key)) return <div key={key} className="robot-limits__field robot-limits__field--unit"><span className="robot-limits__label">{label}</span><span className="robot-limits__value"><HeldValue label={label} /></span></div>;
      const unit = `rad${suffix}`;
      const reading = source === "velocity" ? measured.maxAngularVelocity : measured.maxAngularAcceleration;
      // a custom limit left blank takes the limit the robot calculates, which the placeholder shows
      const blank = !sources[source] && !cfg[key];
      const note = invalid || blank || !differs(planned[key], limits[key]) ? null
        : reading !== undefined && !differs(planned[key], reading) ? LOWERED_BY.measured
        : planned[key] < limits[key] && (!sources[source] || source === "acceleration" && !!cfg.momentOfInertiaKgM2) ? LOWERED_BY.ceiling
        : "from the default path limits";
      return <div key={key} className="robot-limits__field robot-limits__field--unit">
        <span className="robot-limits__label">{label}</span>
        <SegmentedControl ariaLabel={`${label} source`} size="sm" value={sources[source] ? "robot" : "custom"}
          options={[{ value: "robot", label: "Calculated", disabled: invalid }, { value: "custom", label: "Custom", disabled: invalid && sources[source] }]}
          onChange={(value) => setRobot({ autoAngularLimits: { ...sources, [source]: value === "robot" },
            ...(value === "custom" ? { [key]: limits[key] } : {}) })} />
        <span className="robot-limits__value">
          {sources[source] ? invalid ? <span className="robot-limits__unavailable">Unavailable</span> :
            <CalculationHint label={`${label} calculation`} focusable={false} calculation={calculations[calculation]}>
              <NumberField si={unit} ariaLabel={label} value={limits[key]} readOnly displayPrecision={2} onChange={() => {}} />
            </CalculationHint> : <OptionalNumberField si={unit} ariaLabel={label} value={cfg[key] || null}
            placeholder={planned[key] > 0 ? measure.value(planned[key], unit, 2) : "Unlimited"} displayPrecision={2}
            onChange={(value) => {
              if (value === null || Number.isFinite(value) && value >= 0) setRobot({ [key]: value ?? 0 });
            }} />}
          {note && <span className="robot-limits__warning" data-testid={`planned-${key}`}>
            Plans at {measure.format(planned[key], unit, 2, true)}, {note}</span>}
        </span>
      </div>;
    })}
  </section>;
}

export function RobotInertia({ cfg, set }: { cfg: RobotConfig; set: (patch: Partial<RobotConfig>) => void }) {
  const measure = useMeasurements();
  const estimated = cfg.momentOfInertiaKgM2 === undefined || cfg.momentOfInertiaKgM2 === 0;
  const details = deriveConstraintDetails(cfg);
  const calculation = robotCalculations(cfg)?.inertia;
  return <div className="robot-limits__field robot-limits__field--paired robot-limits__inertia">
    <span className="robot-limits__label">Robot MOI<InfoHint text={`Robot moment of inertia (MOI) controls angular acceleration about the vertical (yaw) axis. Estimated assumes total robot mass is uniformly distributed over the rectangular frame: mass × (length² + width²) / 12. Custom accepts a CAD or measured value about the vertical axis through the robot center, in ${measure.unit("kg·m²")}. Robot code has no inertia setting: a custom MOI is written as the angular acceleration it gives, which the robot holds within the ceiling the estimate gives.`} /></span>
    <SegmentedControl ariaLabel="Robot MOI source" size="sm" value={estimated ? "estimate" : "custom"}
      options={[{ value: "estimate", label: "Estimated" }, { value: "custom", label: "Custom" }]}
      onChange={(value) => set({ momentOfInertiaKgM2: value === "estimate" ? 0 : details.momentOfInertiaKgM2 })} />
    <CalculationHint label="Robot MOI calculation" focusable={false} calculation={calculation ?? { title: "Robot MOI", lines: ["Unavailable"] }}>
      <NumberField ariaLabel="Robot MOI" readOnly={estimated} value={details.momentOfInertiaKgM2} displayPrecision={3} si="kg·m²"
        onChange={(value) => { if (Number.isFinite(value) && value > 0) set({ momentOfInertiaKgM2: value }); }} />
    </CalculationHint>
  </div>;
}

export function RobotWheelCof({ cfg, set }: { cfg: RobotConfig; set: (patch: Partial<RobotConfig>) => void }) {
  const preset = WHEEL_TREADS.find((tread) => tread.id === cfg.wheelTread);
  const calculated = calculatedWheelCof(cfg);
  const value = configuredWheelCof(cfg);
  const held = useHeldSettings(cfg);
  if (held.has("cof")) return <div className="robot-limits__field"><span className="robot-limits__label">Wheel COF</span><span className="robot-limits__custom-value"><HeldValue label="Wheel COF" /></span></div>;
  return <div className="robot-limits__field robot-limits__field--paired">
    <span className="robot-limits__label">Wheel COF<InfoHint text="Preset follows the selected tread's published coefficient of friction. Custom retains the tread identity while using a measured coefficient. Tire condition, carpet and load affect available grip." /></span>
    <SegmentedControl ariaLabel="Wheel COF source" size="sm" value={calculated ? "preset" : "custom"}
      options={[{ value: "preset", label: "Preset", disabled: !preset }, { value: "custom", label: "Custom" }]}
      onChange={(source) => set({ autoCof: source === "preset", cof: String(source === "preset" ? preset!.cof : value) })} />
    <span className="robot-limits__custom-value">{calculated
      ? <NumberField ariaLabel="Wheel COF" value={value} readOnly displayPrecision={3} onChange={() => {}} />
      : <UnitField value={cfg.cof} unit="" style={{ width: 96, margin: 0 }} ariaLabel="Wheel COF" bad={!Number.isFinite(value) || value <= 0}
        onChange={(cof) => set({ cof, autoCof: false })} />}</span>
  </div>;
}

/**
 * What the configured hardware can do, as a grid of metrics. Each metric is a
 * button that shows its math in a box under the grid; one shows at a time.
 */
export function RobotMetrics({ cfg }: { cfg: RobotConfig }) {
  const measure = useMeasurements();
  const derived = deriveConstraints(cfg);
  const invalid = configurationIssue(cfg, derived) !== null;
  const calculations = robotCalculations(cfg);
  const [shown, setShown] = useState<string | null>(null);
  const mathId = useId();
  const freeSpeed = derived.maxVelocityMps;
  const { left, right } = cfg.differential;
  const asymmetricTank = cfg.drivetrainType === "differential" && !derived.measuredDriveSpeed
    && (left.motor !== right.motor || left.gearing !== right.gearing || left.wheel !== right.wheel);
  const metrics = invalid ? [] : [
    { key: "freeSpeed", label: "Theoretical free speed", value: measure.format(freeSpeed, "m/s", 2, true), calculation: calculations!.freeSpeed },
    { key: "driveSpeed", label: `12 V speed (${derived.measuredDriveSpeed ? "measured" : "estimated"})`, value: measure.format(derived.driveSpeedAt12VMps, "m/s", 2, true), calculation: calculations!.driveSpeed },
    ...(isHolonomic(cfg.drivetrainType) ? [{ key: "angularVelocity", label: "Angular velocity", value: measure.format(derived.maxAngularVelocityRadS, "rad/s", 2, true), calculation: calculations!.angularVelocity }] : []),
    { key: "acceleration", label: "Starting acceleration", value: measure.format(derived.maxAccelerationMps2, "m/s²", 2, true), note: `${derived.accelerationLimiter}-limited`, calculation: calculations!.acceleration },
    { key: "centripetal", label: "Centripetal acceleration", value: measure.format(derived.maxCentripetalMps2, "m/s²", 1, true), calculation: calculations!.centripetal },
    ...(isHolonomic(cfg.drivetrainType) ? [{ key: "angularAcceleration", label: "Starting angular acceleration", value: measure.format(derived.maxAngularAccelerationRadS2, "rad/s²", 2, true), calculation: calculations!.angularAcceleration }] : []),
  ];
  const open = metrics.find((metric) => metric.key === shown);

  return (
    <section className="robot-metrics" aria-label="Calculated performance">
      <h3>Calculated performance<InfoHint text="Estimates from the configured hardware and drive calibration. Path limits are configured separately. Starting acceleration uses net motor force after estimated drivetrain losses, capped by tire grip. Measured speed at 12 V calibrates those losses; blank uses theoretical free speed. The path preview plans with one acceleration limit at every speed. Robot code also plans less acceleration as a swerve or tank drive nears its 12 V speed. Acceleration and turning share grip." /></h3>
      {invalid ? <p className="robot-limits__empty">Unavailable</p> : <>
        <div className="robot-metrics__grid">
          {metrics.map((metric) => <button key={metric.key} type="button" className="robot-metrics__metric" title="Show the math"
            aria-expanded={shown === metric.key} aria-controls={shown === metric.key ? mathId : undefined}
            data-metric={metric.key} onClick={() => setShown((current) => current === metric.key ? null : metric.key)}>
            <span className="robot-metrics__label">{metric.label}</span>
            <span className="robot-metrics__value">{metric.value}</span>
            {metric.note && <span className="robot-metrics__note">{metric.note}</span>}
          </button>)}
        </div>
        {open && <div id={mathId} className="robot-metrics__math" role="region" aria-label={`${open.label} math`}>
          <CalculationContent calculation={open.calculation} />
        </div>}
        {!derived.measuredDriveSpeed && <p className="robot-metrics__estimate"><Icon name="warning" size={14} />
          Speeds are motor estimates. Enter a measured 12 V drivetrain speed under Wheels to calibrate them.</p>}
        {asymmetricTank && <p className="robot-limits__warning">Gearbox speeds differ. The shared speed estimate can overstate losses on the faster side. Enter a measured 12 V drivetrain speed to calibrate it.</p>}
        {driveCalibrationWarnings(cfg, measure.preferences).map((warning) => <p className="robot-limits__warning" key={warning}>{measure.text(warning)}</p>)}
      </>}
    </section>
  );
}

const LIMIT_FIELDS = [
  { key: "maxV", calculation: "velocityLimit", label: "Velocity", ariaLabel: "default max velocity", unit: "m/s" },
  { key: "maxA", calculation: "acceleration", label: "Acceleration", ariaLabel: "default max acceleration", unit: "m/s²" },
  { key: "maxC", calculation: "centripetal", label: "Centripetal acceleration", ariaLabel: "default max centripetal", unit: "m/s²" },
] as const;

export function RobotLimits({ cfg, showMetrics = true }: {
  cfg: RobotConfig;
  showMetrics?: boolean;
}) {
  const setRobot = useRobotStore((state) => state.setRobot);
  const lang = useSettingsStore((state) => state.defaultLang);
  const root = useSettingsStore((state) => state.codebaseDir);
  const destinations = useSettingsStore((state) => state.robotCode[state.defaultLang]);
  const factsKey = JSON.stringify([root, lang, destinations]);
  const configure = useProjectFactsStore((state) => state.key === factsKey ? state.facts?.configure : undefined);
  useEffect(() => {
    const read = () => void refreshProjectFacts(true);
    read();
    window.addEventListener("focus", read);
    return () => window.removeEventListener("focus", read);
  }, [factsKey]);
  const call = configure ? projectCall(configure) : null;
  const maxV = useSettingsStore((state) => state.maxV);
  const maxA = useSettingsStore((state) => state.maxA);
  const maxC = useSettingsStore((state) => state.maxC);
  const autoPathLimits = useSettingsStore((state) => state.autoPathLimits);
  const update = useSettingsStore((state) => state.update);
  const invalid = configurationIssue(cfg) !== null;
  const sources = calculatedPathLimits(autoPathLimits);
  const settings = { maxV, maxA, maxC, autoPathLimits };
  const limits = defaultPathLimits(settings, cfg);
  const planned = plannedPathLimits(settings, cfg);
  const lowered = invalid ? {} : runtimeLimits(cfg, settings).lowered;
  const measure = useMeasurements();
  const calculations = robotCalculations(cfg);
  const held = useHeldSettings(cfg);

  return (
    <div className={`robot-limits${showMetrics ? "" : " robot-limits--embedded"}`}>
      {showMetrics && <RobotMetrics cfg={cfg} />}
      <div className="robot-limits__settings">
        <section className="robot-limits__defaults" aria-label="Default path limits">
          <h3>Default path limits<InfoHint text="Paths using default limits inherit these values. Each limit follows calculated hardware capability or a custom value. Select Custom to enter a value. Selecting Calculated restores hardware updates. The robot holds each limit within its hardware ceiling and any measured limit, and with a custom acceleration a calculated centripetal limit takes that acceleration. Paths with their own limits retain those values, lowered to these where they are above them." /></h3>
          <div className="robot-limits__fields">
            {LIMIT_FIELDS.map(({ key, calculation, label, ariaLabel, unit }) => {
              if (held.has(key)) return <div className="robot-limits__field robot-limits__field--unit" key={key}><span className="robot-limits__label">{label}</span><span className="robot-limits__value"><HeldValue label={label} /></span></div>;
              return <div className="robot-limits__field robot-limits__field--unit" key={key}>
                <span className="robot-limits__label">{label}</span>
                <SegmentedControl ariaLabel={`${label} source`} size="sm" value={sources[key] ? "robot" : "custom"}
                  options={[{ value: "robot", label: "Calculated", disabled: invalid }, { value: "custom", label: "Custom", disabled: invalid && sources[key] }]}
                  onChange={(value) => {
                    if (value === "robot") update({ autoPathLimits: { ...sources, [key]: true } });
                    else update({ [key]: limits[key], autoPathLimits: { ...sources, [key]: false } });
                  }} />
                <span className="robot-limits__value">
                  {sources[key] && invalid ? <span className="robot-limits__unavailable">Unavailable</span> : <CalculationHint label={`Default ${label.toLowerCase()} calculation`} focusable={false}
                    calculation={sources[key] ? calculations![calculation] : {
                      title: `Custom ${label.toLowerCase()}`,
                      lines: [quantityText`Authored default = ${measurement(limits[key], unit)}`],
                      steps: [{ label: `Authored ${label.toLowerCase()}`, left: symbol(key === "maxV" ? "v" : "a", key === "maxC" ? "c" : "max"), right: [quantity(limits[key], unit)] }],
                      note: "Custom defaults use the entered value. Hardware changes do not recalculate it.",
                    }}>
                    <NumberField label={label} ariaLabel={ariaLabel} si={unit} value={limits[key]} displayPrecision={2} readOnly={sources[key]}
                      onChange={(value) => {
                        if (Number.isFinite(value) && value > 0) update({ [key]: value, autoPathLimits: { ...sources, [key]: false } });
                      }} />
                  </CalculationHint>}
                  {lowered[key] && <span className="robot-limits__warning" data-testid={`planned-${key}`}>
                    Plans at {measure.format(planned[key], unit, 2, true)}, {LOWERED_BY[lowered[key]]}</span>}
                </span>
              </div>;
            })}
          </div>
        </section>
        <section className="robot-limits__defaults robot-limits__clearance" aria-label="Obstacle clearance">
          <h3>Obstacle clearance<InfoHint text={quantityText`The preferred ${measurement(0.1, "m")} gap allows for tracking error and field tolerances. The planner balances clearance with drive time and centers narrow passages. Zero uses the physical footprint alone.`} /></h3>
          <div className="robot-limits__fields">
            <div className="robot-limits__field robot-limits__field--unit">
              <span className="robot-limits__label">Preferred gap</span>
              <span className="robot-limits__value robot-limits__value--plain">
                {held.has("obstacleMarginM") ? <HeldValue label="Preferred gap" /> : <NumberField ariaLabel="Preferred obstacle gap" si="m" value={cfg.obstacleMarginM ?? 0.10}
                  onChange={(obstacleMarginM) => {
                    if (Number.isFinite(obstacleMarginM) && obstacleMarginM >= 0) setRobot({ obstacleMarginM });
                  }} />}
              </span>
            </div>
          </div>
        </section>
        <section className="robot-limits__defaults robot-limits__clearance" aria-label="Alliance">
          <h3>Alliance</h3>
          <Field layout="stack" label="Is red alliance" value={cfg.isRedAlliance ?? ""} bad={!!isRedAllianceIssue(cfg, lang)}
            placeholder={cfg.isRedAllianceWithheld ? "Left out of this workspace" : "Driver Station"}
            hint={call && callDiffers(cfg, call) ? "Your configure call passes something else. Copy the new call." : undefined}
            onChange={(code) => setRobot(code.trim() ? { isRedAlliance: code, isRedAllianceWithheld: undefined }
              : { isRedAlliance: undefined, isRedAllianceImports: undefined, isRedAllianceWithheld: undefined })}
            inputProps={{ spellCheck: false }} />
        </section>
        {isHolonomic(cfg.drivetrainType) && <RobotAngularLimits cfg={cfg} settings={settings} />}
      </div>
    </div>
  );
}
