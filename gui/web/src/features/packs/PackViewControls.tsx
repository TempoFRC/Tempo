import { useEffect, useState } from "react";
import { usePracticeView } from "../../tutorial/controlState";
import { IconButton } from "../../components/IconButton";
import { Icon } from "../../components/Icon";
import { MAX_FIELD_ZOOM, MIN_FIELD_ZOOM } from "../../canvas/view/fieldCamera";
import { useFieldViewHint } from "../../canvas/view/FieldViewControls";
import type { FieldView } from "../../canvas/view/useFieldView";
import { keyLabel, useKeybindStore } from "../keybinds/keybindStore";

const titled = (text: string, key: string | null) => key ? `${text} (${key})` : text;

/**
 * Zoom, fit, pan and fullscreen for the Field screen's view, floating at its
 * bottom right. Fullscreen fills the screen with the view section (the
 * nearest `[data-fullscreen-root]`), its tools and legend included.
 */
export function PackViewControls({ view }: { view: FieldView }) {
  usePracticeView("fieldZoom", view.zoom);
  const keybinds = useKeybindStore((state) => state.overrides);
  const hint = useFieldViewHint("field");
  const [full, setFull] = useState(() => typeof document !== "undefined" && !!document.fullscreenElement);
  useEffect(() => {
    const changed = () => setFull(!!document.fullscreenElement);
    document.addEventListener("fullscreenchange", changed);
    return () => document.removeEventListener("fullscreenchange", changed);
  }, []);
  const fullscreen = (button: HTMLElement) => {
    if (document.fullscreenElement) { void document.exitFullscreen?.().catch(() => undefined); return; }
    const root = button.closest<HTMLElement>("[data-fullscreen-root]");
    void root?.requestFullscreen?.().catch(() => undefined);
  };
  const canFullscreen = typeof document !== "undefined" && document.fullscreenEnabled !== false;
  return <div className="pack-editor__float pack-view-controls" role="toolbar" aria-label="View controls" title={hint}>
    <IconButton aria-label="Zoom out" title={titled("Zoom out", keyLabel("field.zoomOut", keybinds))} disabled={view.zoom <= MIN_FIELD_ZOOM}
      onClick={() => view.zoomBy(0.8)}><Icon name="zoom-out" /></IconButton>
    <output className="pack-view-controls__zoom" aria-label="Field zoom">{Math.round(view.zoom * 100)}%</output>
    <IconButton aria-label="Zoom in" title={titled("Zoom in", keyLabel("field.zoomIn", keybinds))} disabled={view.zoom >= MAX_FIELD_ZOOM}
      onClick={() => view.zoomBy(1.25)}><Icon name="zoom-in" /></IconButton>
    <span className="pack-editor__sep" aria-hidden="true" />
    <IconButton aria-label="Fit field" title={titled("Fit", keyLabel("field.fit", keybinds))} onClick={view.fitPoints}><Icon name="fit" /></IconButton>
    <IconButton aria-label="Pan" title={titled("Pan", keyLabel("field.pan", keybinds))} aria-pressed={view.pan}
      data-pressed={view.pan || undefined} onClick={view.togglePan}><Icon name="pan" /></IconButton>
    {canFullscreen && <IconButton aria-label={full ? "Exit fullscreen" : "Fullscreen"} title={full ? "Exit fullscreen" : "Fullscreen"}
      onClick={(event) => fullscreen(event.currentTarget)}><Icon name="fullscreen" /></IconButton>}
  </div>;
}
