import { SegmentedControl, type Option } from "../../components/form/SegmentedControl";
import { Switch } from "../../components/form/Switch";
import { measurementUnit, type InertiaUnit } from "../../units/measurements";
import { scopedUnits, type DisplayUnits, type UnitScope } from "../../units/preferences";
import { useSettingsStore } from "./settingsStore";
import { practiceRealm } from "../../workspace/activity";
import { SettingsRow, SettingsSection } from "./SettingsLayout";

// metric first in every choice.
const LENGTHS: Option[] = [{ value: "m", label: "m" }, { value: "in", label: "in" }];
const SPEEDS: Option[] = [{ value: "m/s", label: "m/s" }, { value: "ft/s", label: "ft/s" }];
const ACCELERATIONS: Option[] = [{ value: "m/s²", label: "m/s²" }, { value: "ft/s²", label: "ft/s²" }];
const MASSES: Option[] = [{ value: "kg", label: "kg" }, { value: "lb", label: "lb" }];
const ROTATIONS: Option[] = [{ value: "rad", label: "rad" }, { value: "deg", label: "deg" }];
const INERTIAS: Option[] = ["kg·m²", "lb·ft²", "lb·in²"].map((value) => ({ value, label: value }));

const ROTATION_HINT = "Headings, rotation targets, turn rates and angular limits. Generated code writes angles in this unit.";
const SAME_UNITS_HINT = "On, Robot configuration uses the paths and field units, and turning it on copies them and resets "
  + "rotational inertia to its default unit. Off, Robot configuration keeps its own units, starting from the current ones.";

type Quantity = "length" | "speed" | "acceleration" | "rotation" | "mass" | "inertia";

/**
 * The unit rows of one scope. Robot configuration's rows follow the paths and
 * field units while Same units as paths is on; they then show those units and
 * cannot change until the switch is off.
 */
function UnitRows({ scope, quantities }: { scope: UnitScope; quantities: readonly Quantity[] }) {
  const settings = useSettingsStore();
  const preferences = scopedUnits(settings, scope);
  const following = scope === "robot" && settings.robotUnits === "editor";
  const disabled = practiceRealm() || following;
  const change = (patch: Partial<DisplayUnits>) => settings.updateUnits(scope, patch);
  const choices = (options: Option[]) => options.map((option) => ({ ...option, disabled }));
  const pills = (name: string, value: string, options: Option[], onChange: (value: string) => void) =>
    <SegmentedControl ariaLabel={`${name} units`} value={value} options={choices(options)} onChange={onChange} />;
  return <>
    {quantities.map((quantity) => {
      switch (quantity) {
        case "length": return <SettingsRow key={quantity} label="Length">
          {pills("Length", preferences.units, LENGTHS, (value) => change({ units: value === "m" ? "m" : "in" }))}
        </SettingsRow>;
        case "speed": return <SettingsRow key={quantity} label="Speed">
          {pills("Speed", measurementUnit("m/s", preferences).unit, SPEEDS, (value) => change({ speedUnit: value === "m/s" ? "m/s" : "ft/s" }))}
        </SettingsRow>;
        case "acceleration": return <SettingsRow key={quantity} label="Acceleration">
          {pills("Acceleration", measurementUnit("m/s²", preferences).unit, ACCELERATIONS,
            (value) => change({ accelerationUnit: value === "m/s²" ? "m/s²" : "ft/s²" }))}
        </SettingsRow>;
        case "rotation": return <SettingsRow key={quantity} label="Rotation" note="Headings and angular limits" hint={ROTATION_HINT}>
          {pills("Rotation", preferences.angularUnit, ROTATIONS, (value) => change({ angularUnit: value === "rad" ? "rad" : "deg" }))}
        </SettingsRow>;
        case "mass": return <SettingsRow key={quantity} label="Mass">
          {pills("Mass", preferences.massUnit, MASSES, (value) => change({ massUnit: value === "lb" ? "lb" : "kg" }))}
        </SettingsRow>;
        case "inertia": return <SettingsRow key={quantity} label="Rotational inertia">
          {pills("Rotational inertia", measurementUnit("kg·m²", preferences).unit, INERTIAS, (value) => change({ inertiaUnit: value as InertiaUnit }))}
        </SettingsRow>;
      }
    })}
  </>;
}

// rotational inertia is a Robot configuration input only, so the paths and field list stops at mass.
const EDITOR: readonly Quantity[] = ["length", "speed", "acceleration", "rotation", "mass"];
const ROBOT: readonly Quantity[] = [...EDITOR, "inertia"];

/** the units the paths and field use, then the ones Robot configuration uses. */
export function UnitSettings() {
  const settings = useSettingsStore();
  const linked = settings.robotUnits === "editor";
  return <section className="app-settings-units" aria-label="Units">
    {practiceRealm() && <p className="app-settings-units__note">Units and names follow the main editor. Exit the lesson to change them in Settings.</p>}
    <SettingsSection title="Paths and field">
      <UnitRows scope="editor" quantities={EDITOR} />
    </SettingsSection>
    <SettingsSection title="Robot configuration">
      <SettingsRow label="Same units as paths" hint={SAME_UNITS_HINT} inline>
        {({ labelId }) => <Switch checked={linked} labelledBy={labelId} disabled={practiceRealm()} onChange={settings.setRobotUnitsLinked} />}
      </SettingsRow>
      <UnitRows scope="robot" quantities={linked ? ["mass", "inertia"] : ROBOT} />
    </SettingsSection>
  </section>;
}
