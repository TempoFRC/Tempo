import { useEffect, useRef, useState, type RefObject } from "react";
import { createPortal } from "react-dom";
import { formatLengthReadout } from "../../units/measurements";
import { useSettingsStore } from "../../features/settings/settingsStore";
import type { FieldTransform } from "./transform";
import "./fieldCoordinates.css";

interface FieldCoordinatesProps {
  canvasRef: RefObject<HTMLCanvasElement>;
  getTransform: () => FieldTransform | null;
  documentKey: string | null;
}

interface Readout { text: string; left: number; top: number }

export function FieldCoordinates({ canvasRef, getTransform, documentKey }: FieldCoordinatesProps) {
  const units = useSettingsStore((state) => state.units);
  const current = useRef({ getTransform, units });
  current.current = { getTransform, units };
  const outputRef = useRef<HTMLOutputElement>(null);
  const [readout, setReadout] = useState<Readout | null>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    let pointer: { x: number; y: number } | null = null;
    let control = false;
    let frame = 0;
    setReadout(null);

    const hide = () => {
      if (frame) cancelAnimationFrame(frame);
      frame = 0;
      setReadout(null);
    };
    const refresh = () => {
      if (!pointer || !control) { hide(); return; }
      const bounds = canvas.getBoundingClientRect();
      const transform = current.current.getTransform();
      const hovered = document.elementFromPoint?.(pointer.x, pointer.y);
      if (!(bounds.width > 0 && bounds.height > 0) || pointer.x < bounds.left || pointer.x > bounds.right
        || pointer.y < bounds.top || pointer.y > bounds.bottom || (hovered != null && hovered !== canvas)) {
        hide(); return;
      }
      if (transform) {
        const [x, y] = transform.pxToField(
          (pointer.x - bounds.left) * canvas.width / bounds.width,
          (pointer.y - bounds.top) * canvas.height / bounds.height,
        );
        if (Number.isFinite(x) && Number.isFinite(y)) {
          const format = (value: number) => {
            const text = formatLengthReadout(value, current.current.units);
            return Number(text) === 0 ? text.replace(/^-/, "") : text;
          };
          const text = `X: ${format(x)} ${current.current.units}  Y: ${format(y)} ${current.current.units}`;
          const size = outputRef.current?.getBoundingClientRect();
          const width = size?.width || text.length * 7;
          const height = size?.height || 24;
          const leftEdge = Math.max(0, bounds.left) + 4;
          const rightEdge = Math.min(window.innerWidth, bounds.right) - 4;
          const topEdge = Math.max(0, bounds.top) + 4;
          const bottomEdge = Math.min(window.innerHeight, bounds.bottom) - 4;
          const left = Math.max(leftEdge, Math.min(rightEdge - width,
            pointer.x + 12 + width <= rightEdge ? pointer.x + 12 : pointer.x - width - 12));
          const top = Math.max(topEdge, Math.min(bottomEdge - height,
            pointer.y + 16 + height <= bottomEdge ? pointer.y + 16 : pointer.y - height - 12));
          setReadout((previous) => previous?.text === text && previous.left === left && previous.top === top
            ? previous : { text, left, top });
        } else setReadout(null);
      } else setReadout(null);
      if (!frame) frame = requestAnimationFrame(() => { frame = 0; refresh(); });
    };
    const move = (event: PointerEvent) => {
      if (event.pointerType === "touch" || event.target !== canvas) { pointer = null; hide(); return; }
      pointer = { x: event.clientX, y: event.clientY };
      control = event.ctrlKey;
      refresh();
    };
    const leave = () => { pointer = null; hide(); };
    const blur = () => { control = false; leave(); };
    const keydown = (event: KeyboardEvent) => {
      control = event.ctrlKey || event.key === "Control";
      refresh();
    };
    const keyup = (event: KeyboardEvent) => { control = event.ctrlKey; refresh(); };
    const touch = (event: PointerEvent) => { if (event.pointerType === "touch") leave(); };

    // capture runs before canvas pan handlers consume their pointer events.
    window.addEventListener("pointermove", move, { capture: true, passive: true });
    window.addEventListener("pointerdown", touch, { capture: true, passive: true });
    window.addEventListener("pointercancel", leave, true);
    canvas.addEventListener("pointerenter", move);
    canvas.addEventListener("pointerleave", leave);
    window.addEventListener("keydown", keydown, true);
    window.addEventListener("keyup", keyup, true);
    window.addEventListener("blur", blur);
    return () => {
      if (frame) cancelAnimationFrame(frame);
      window.removeEventListener("pointermove", move, true);
      window.removeEventListener("pointerdown", touch, true);
      window.removeEventListener("pointercancel", leave, true);
      canvas.removeEventListener("pointerenter", move);
      canvas.removeEventListener("pointerleave", leave);
      window.removeEventListener("keydown", keydown, true);
      window.removeEventListener("keyup", keyup, true);
      window.removeEventListener("blur", blur);
    };
  }, [canvasRef, documentKey]);

  return readout && createPortal(<output ref={outputRef} aria-label="Field coordinates" aria-live="off"
    className="field-coordinates" style={{ left: readout.left, top: readout.top }}>{readout.text}</output>, document.body);
}
