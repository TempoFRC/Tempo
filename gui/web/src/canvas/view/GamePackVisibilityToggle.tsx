import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import { useSettingsStore } from "../../features/settings/settingsStore";

/** shows or hides the game pack's obstacles, terrain and regions; `icon` draws it as a floating bar's layers button. */
export function GamePackVisibilityToggle({ icon = false }: { icon?: boolean }) {
  const visible = useSettingsStore((s) => s.showFieldOverlays);
  const toggle = () => useSettingsStore.getState().update({ showFieldOverlays: !visible });
  if (icon) {
    return <button type="button" className="field-float__button" aria-pressed={visible} aria-label="Game pack overlays"
      title="Show obstacles, terrain and regions" onKeyDown={(event) => event.stopPropagation()} onClick={toggle}><Icon name="layers" /></button>;
  }
  return <Button size="sm" variant="ghost" aria-pressed={visible}
    aria-label="Game pack overlays" title={visible ? "Hide obstacles, terrain and regions" : "Show obstacles, terrain and regions"}
    iconLeft={visible ? <Icon name="eye" /> : <Icon name="eye-off" />}
    onKeyDown={(event) => event.stopPropagation()}
    onClick={toggle}><span className="field-view-controls__words">Overlays</span></Button>;
}
