import { usePracticeView } from "../../tutorial/controlState";
import { useCallback, useEffect, useRef, useState, type CSSProperties, type ReactNode } from "react";
import { Button } from "../../components/Button";
import { InfoHint } from "../../components/InfoHint";
import { GamePackVisibilityToggle } from "./GamePackVisibilityToggle";
import { MAX_FIELD_ZOOM, MIN_FIELD_ZOOM } from "./fieldCamera";
import type { FieldView } from "./useFieldView";
import "./fieldView.css";
import "./fieldFloat.css";
import { Icon } from "../../components/Icon";
import { keyLabel, useKeybindStore, withKey } from "../../features/keybinds/keybindStore";

/** a pressed toggle: neutral, so the accent stays for the document's own actions. */
export const PRESSED: CSSProperties = {
  background: "var(--toggle-on-bg)", color: "var(--toggle-on-ink)", border: "1px solid var(--toggle-on-line)",
};

/** how the field's view moves, which the zoom button's title and the field's Key carry, with the zoom and fit keys as bound. */
export function fieldViewHint(mode: "route" | "field" = "route", overrides = useKeybindStore.getState().overrides): string {
  // the minus sign reads better than a hyphen beside a plus.
  const key = (id: string) => { const label = keyLabel(id, overrides); return label === "-" ? "−" : label; };
  const zoomIn = key("field.zoomIn"), zoomOut = key("field.zoomOut"), fit = key("field.fit");
  const zoom = zoomIn && zoomOut ? `${zoomIn} and ${zoomOut} zoom` : zoomIn ? `${zoomIn} zooms in` : zoomOut ? `${zoomOut} zooms out` : "";
  const fits = fit ? `${fit} fits the ${mode === "field" ? "field" : "route"}` : "";
  const keys = [zoom, fits].filter(Boolean).join(" and ");
  return `Scroll to zoom. Middle-drag to pan. Hold Ctrl over the field for coordinates.${keys ? ` With the field focused, ${keys}.` : ""}`;
}

/** `fieldViewHint`, following the user's keybinds. */
export function useFieldViewHint(mode: "route" | "field" = "route"): string {
  const overrides = useKeybindStore((state) => state.overrides);
  return fieldViewHint(mode, overrides);
}

/** Focus, zoom, fit and pan in a row below a field canvas, as the game pack editor shows them. */
export function FieldViewControls({ view, fitLabel = "Fit path", mode = "route" }: {
  view: FieldView; fitLabel?: string; mode?: "route" | "field";
}) {
  usePracticeView("fieldZoom", view.zoom);
  const side = view.alliance === "red" ? "Red side" : "Blue side";
  const hint = useFieldViewHint(mode);
  return <div className="field-view-controls" role="group" aria-label="Field view">
    {mode === "route" && <div className="field-view-controls__group">
      <span className="field-view-controls__label">Focus</span>
      <Button size="sm" variant="ghost" aria-pressed={view.focus === "full"} style={view.focus === "full" ? PRESSED : undefined}
        onClick={() => view.focusOn("full")}>Full field</Button>
      {view.alliance !== "neutral" && <Button size="sm" variant="ghost" aria-pressed={view.focus === view.alliance}
        style={view.focus === view.alliance ? PRESSED : undefined} onClick={() => view.focusOn("alliance")}>{side}</Button>}
    </div>}
    <div className="field-view-controls__group">
      <Button size="sm" variant="ghost" aria-label="Zoom out" title="Zoom out" disabled={view.zoom <= MIN_FIELD_ZOOM}
        onClick={() => view.zoomBy(0.8)}><Icon name="minus" size={14} /></Button>
      <output className="field-view-controls__zoom" aria-label="Field zoom">{Math.round(view.zoom * 100)}%</output>
      <Button size="sm" variant="ghost" aria-label="Zoom in" title="Zoom in" disabled={view.zoom >= MAX_FIELD_ZOOM}
        onClick={() => view.zoomBy(1.25)}><Icon name="plus" size={14} /></Button>
    </div>
    <div className="field-view-controls__group">
      <Button size="sm" variant="ghost" disabled={mode === "route" && !view.hasPoints}
        onClick={view.fitPoints}>{mode === "field" ? "Fit field" : fitLabel}</Button>
      <Button size="sm" variant="ghost" aria-pressed={view.pan} style={view.pan ? PRESSED : undefined} onClick={view.togglePan}>Pan</Button>
      {mode === "field" && <><GamePackVisibilityToggle /><InfoHint text={hint} /></>}
    </div>
  </div>;
}

const SIDES = [["full", "Full field"], ["blue", "Blue side"], ["red", "Red side"]] as const;

/** whether `element` is the one the document shows fullscreen, following changes. */
function useFullscreen(element: () => Element | null): [boolean, () => void] {
  const [on, setOn] = useState(false);
  useEffect(() => {
    const update = () => setOn(document.fullscreenElement != null && document.fullscreenElement === element());
    document.addEventListener("fullscreenchange", update);
    return () => document.removeEventListener("fullscreenchange", update);
  }, [element]);
  const toggle = () => {
    if (document.fullscreenElement) { void document.exitFullscreen?.().catch(() => undefined); return; }
    const target = element();
    void target?.requestFullscreen?.().catch(() => undefined);
  };
  return [on, toggle];
}

/**
 * the view controls floating at the bottom right of a route field: Focus,
 * Overlays and the Key, zoom, then fit, pan and fullscreen. Fullscreen shows
 * the field's region with what floats over it. A screen that sets the focus
 * from its own tool bar passes `focus={false}`, and one with no Key passes a
 * null `fieldKey`.
 */
export function FieldViewBar({ view, fitLabel = "Fit path", fieldKey, focus = true }: {
  view: FieldView; fitLabel?: string; fieldKey: ReactNode; focus?: boolean;
}) {
  usePracticeView("fieldZoom", view.zoom);
  const overrides = useKeybindStore((state) => state.overrides);
  const bar = useRef<HTMLDivElement>(null);
  const region = useCallback(() => bar.current?.closest(".editor__canvas") ?? bar.current?.closest(".field-viewport") ?? null, []);
  const [fullscreen, toggleFullscreen] = useFullscreen(region);
  const canFullscreen = typeof document !== "undefined" && document.fullscreenEnabled !== false;
  return <div ref={bar} className="field-float field-view-bar" role="toolbar" aria-label="View controls">
    {focus && <><div className="field-view-bar__focus" role="group" aria-label="Focus">
      {SIDES.map(([value, label]) => <button key={value} type="button" className="field-view-bar__side"
        aria-pressed={view.focus === value} onClick={() => view.focusOn(value)}>{label}</button>)}
    </div>
    <span className="field-float__separator" aria-hidden="true" /></>}
    <GamePackVisibilityToggle icon />
    {fieldKey}
    <span className="field-float__separator" aria-hidden="true" />
    <button type="button" className="field-float__button" aria-label="Zoom out" title="Zoom out" disabled={view.zoom <= MIN_FIELD_ZOOM}
      onClick={() => view.zoomBy(0.8)}><Icon name="zoom-out" /></button>
    <output className="field-view-bar__zoom" aria-label="Field zoom">{Math.round(view.zoom * 100)}%</output>
    <button type="button" className="field-float__button" aria-label="Zoom in" title="Zoom in" disabled={view.zoom >= MAX_FIELD_ZOOM}
      onClick={() => view.zoomBy(1.25)}><Icon name="zoom-in" /></button>
    <span className="field-float__separator" aria-hidden="true" />
    <button type="button" className="field-float__button" aria-label={fitLabel} title={withKey(fitLabel, "field.fit", overrides)}
      disabled={!view.hasPoints} onClick={view.fitPoints}><Icon name="fit" /></button>
    <button type="button" className="field-float__button" aria-label="Pan" title={withKey("Pan", "field.pan", overrides)}
      aria-pressed={view.pan} onClick={view.togglePan}><Icon name="pan" /></button>
    {canFullscreen && <button type="button" className="field-float__button" aria-label="Fullscreen"
      title={fullscreen ? "Exit fullscreen" : "Fullscreen"} aria-pressed={fullscreen} onClick={toggleFullscreen}><Icon name="fullscreen" /></button>}
  </div>;
}
