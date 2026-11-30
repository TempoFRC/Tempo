import { NAMES } from "../../vocabulary/names";
import { useSettingsStore } from "./settingsStore";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { Switch } from "../../components/form/Switch";
import { SettingsHold, SettingsRow, SettingsSection } from "./SettingsLayout";
import { practiceRealm } from "../../workspace/activity";
import { desktopHost } from "../../platform/tauriBridge";

const SIMPLE_NAMES_HINT = `Plain words for the names in the code Tempo writes: ${NAMES["group.parallel"].simple} for ${NAMES["group.parallel"].code}, `
  + `${NAMES["end.until"].simple} for ${NAMES["end.until"].code}, and the same for ${
    (["group.race", "group.deadline", "end.fallback"] as const).map((key) => NAMES[key].code).join(", ")
  }. Generated code is the same either way.`;

/** the team, how the editors open, and what Home shows. */
export function GeneralSettings() {
  const s = useSettingsStore();
  return (
    <SettingsHold>
      <SettingsSection title="Team">
        <SettingsRow label="Team number" hint="Drawn on the robot's bumpers in every field view." labelsInput inline>
          {({ controlId }) => <input id={controlId} className="app-settings-input app-settings-team" value={s.team}
            inputMode="numeric" autoComplete="off" spellCheck={false}
            onChange={(event) => s.update({ team: event.target.value })} />}
        </SettingsRow>
      </SettingsSection>

      <SettingsSection title="Editor">
        <SettingsRow label="Open the field on" hint="How the path and auto editors first show the field.">
          <SegmentedControl ariaLabel="Open the field on" value={s.defaultFieldFocus}
            onChange={(value) => s.update({ defaultFieldFocus: value === "alliance" ? "alliance" : "full" })}
            options={[{ value: "full", label: "Full field" }, { value: "alliance", label: "Alliance side" }]} />
        </SettingsRow>
        <SettingsRow label="Simple names" hint={SIMPLE_NAMES_HINT} inline>
          {({ labelId }) => <Switch checked={s.simpleNames} labelledBy={labelId} disabled={practiceRealm()}
            onChange={(simpleNames) => s.update({ simpleNames })} />}
        </SettingsRow>
      </SettingsSection>

      <SettingsSection title="Home screen">
        <SettingsRow label="Paths and autos">
          <SegmentedControl ariaLabel="Paths and autos" value={s.homeLayout}
            onChange={(value) => s.update({ homeLayout: value === "tabs" ? "tabs" : "together" })}
            options={[{ value: "together", label: "Together" }, { value: "tabs", label: "Separate tabs" }]} />
        </SettingsRow>
        <SettingsRow label="Learn button" inline>
          {({ labelId }) => <Switch checked={s.showLearn} labelledBy={labelId}
            onChange={(showLearn) => s.update({ showLearn })} />}
        </SettingsRow>
        <SettingsRow label="Donate button" inline>
          {({ labelId }) => <Switch checked={s.showDonate} labelledBy={labelId}
            onChange={(showDonate) => s.update({ showDonate })} />}
        </SettingsRow>
      </SettingsSection>

      {desktopHost() && !practiceRealm() && <SettingsSection title="Updates">
        <SettingsRow label="Check for updates on startup" inline>
          {({ labelId }) => <Switch checked={s.checkUpdates} labelledBy={labelId}
            onChange={(checkUpdates) => s.update({ checkUpdates })} />}
        </SettingsRow>
      </SettingsSection>}
    </SettingsHold>
  );
}
