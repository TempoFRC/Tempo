// the frame every editing field sits in: the field art under the canvas that
// takes the pointer, the view controls floating at its bottom right (Focus,
// Overlays, the field's Key, zoom, fit, pan and fullscreen), and the Ctrl
// coordinate readout. The path, auto and Waypoints fields share it, so their
// views behave alike.
import type { CanvasHTMLAttributes, ReactNode, RefObject } from "react";
import { FieldCoordinates } from "./FieldCoordinates";
import { FieldViewBar } from "./FieldViewControls";
import type { FieldTransform } from "./transform";
import type { FieldView } from "./useFieldView";

export interface FieldViewportProps {
  view: FieldView;
  canvasRef: RefObject<HTMLCanvasElement>;
  fieldRef: RefObject<HTMLCanvasElement>;
  /** the field's Key toggle, beside Overlays. */
  fieldKey: ReactNode;
  /** the transform the coordinate readout reads, in the coordinates the field edits. */
  getTransform: () => FieldTransform | null;
  documentKey: string | null;
  fitLabel?: string;
  /** whether the view bar carries Focus; a screen with Focus in its own tool bar turns it off. */
  focus?: boolean;
  /** the pointer canvas's attributes: its name, test id, cursor and React handlers. */
  canvasProps?: CanvasHTMLAttributes<HTMLCanvasElement> & { "data-testid"?: string };
}

export function FieldViewport({ view, canvasRef, fieldRef, fieldKey, getTransform, documentKey, fitLabel, focus, canvasProps }: FieldViewportProps) {
  return (
    <div className="field-viewport" data-pan={view.pan}>
      <div className="field-canvas-stack">
        <canvas ref={fieldRef} aria-hidden="true" className="field-canvas-backdrop" />
        <canvas ref={canvasRef} tabIndex={0} {...canvasProps} />
        <FieldViewBar view={view} fitLabel={fitLabel} fieldKey={fieldKey} focus={focus} />
      </div>
      <FieldCoordinates canvasRef={canvasRef} getTransform={getTransform} documentKey={documentKey} />
    </div>
  );
}
