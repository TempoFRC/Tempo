import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import { IconButton } from "../../components/IconButton";
import { ColorSettings } from "../colors/ColorSettings";
import { MAX_ZOOM, MIN_ZOOM, useUiZoomStore, zoomPercent } from "../../platform/uiZoom";
import { isMac } from "../keybinds/chord";
import { SettingsRow, SettingsSection } from "./SettingsLayout";

/** the colors and themes, then the interface zoom. */
export function AppearanceSettings() {
  return <ColorSettings after={<ZoomSetting />} />;
}

/** the desktop app's page zoom; the browser build leaves zoom to the browser. */
function ZoomSetting() {
  const { level, available, zoom } = useUiZoomStore();
  if (!available) return null;
  const mod = isMac() ? "Cmd" : "Ctrl";
  return (
    <SettingsSection title="Interface">
      <SettingsRow label="Zoom" inline note={`${mod}+= and ${mod}+- zoom, ${mod}+0 resets`}
        hint={`${mod}+scroll zooms as well. Saved on this computer.`}>
        {({ labelId }) => (
          <div className="app-settings-zoom" role="group" aria-labelledby={labelId}>
            <span className="app-settings-zoom__steps">
              <IconButton size="xs" aria-label="Zoom out" title="Zoom out" disabled={level <= MIN_ZOOM} onClick={() => void zoom("out")}><Icon name="minus" size={14} /></IconButton>
              <output className="app-settings-zoom__value" aria-live="polite">{zoomPercent(level)}</output>
              <IconButton size="xs" aria-label="Zoom in" title="Zoom in" disabled={level >= MAX_ZOOM} onClick={() => void zoom("in")}><Icon name="plus" size={14} /></IconButton>
            </span>
            <Button size="sm" disabled={level === 1} onClick={() => void zoom("reset")}>Reset</Button>
          </div>
        )}
      </SettingsRow>
    </SettingsSection>
  );
}
