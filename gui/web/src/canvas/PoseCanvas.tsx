// the Waypoints field: every saved waypoint and landmark on the field, with
// its view (zoom, pan, Overlays, fit and fullscreen), its marks and their
// name tags, and the routes of the paths using the selected entry. A
// waypoint is the robot at that pose, its configured footprint with the front
// edge marked, and a circle with a heading tick at its center; a landmark is
// a diamond with a cross. The selected waypoint carries a dashed ring outside
// the footprint with a handle that turns it. With the Select tool a drag
// moves the entry live inside one undo step, so the details and every linked
// path follow the pointer; it is saved once, when the drag ends. The Waypoint
// and Landmark tools place a new entry where the field is pressed.
import { UI_FONT_FAMILY } from "../styles/fonts";
import { useEffect, useMemo, useRef } from "react";
import { observeCanvasSize } from "./view/observeCanvasSize";
import { usePoseStore, sortedPoses, nextPoseName, type NamedPose, type WaypointPose } from "../features/poses/poseStore";
import { usePoseEditorStore } from "../features/poses/poseEditorStore";
import { beginPoseGesture, cancelPoseGesture, endPoseGesture, movePoseLive } from "../features/poses/poseHistory";
import { useSettingsStore } from "../features/settings/settingsStore";
import { usePackStore, selectActivePackDoc, packDocView } from "../features/packs/packStore";
import { fieldBounds, type FieldTransform } from "./view/transform";
import { blueEnd } from "./view/fieldFrame";
import { useFieldView, type FieldViewSession } from "./view/useFieldView";
import { FieldViewport } from "./view/FieldViewport";
import { createFieldLayer } from "./field/fieldLayer";
import { footprintReachM, moveRotationDrag, startRotationDrag, type RotationDrag } from "./input/rotationHandle";
import { parse as robotArtParse, draw as robotArtDraw, type RobotSnap } from "./robot/robotArt";
import { useRobotStore } from "../features/robot/robotStore";
import { hitRadiusPx } from "./input/canvasMetrics";
import { hitTestWaypoint } from "./input/hitTest";
import { snapToCandidates, type SnapGuide, type SnapLine } from "./input/snap";
import { drawSnapGuides, type GuideExtent } from "./input/snapGuides";
import { activeTheme } from "../features/colors/colorStore";
import { labelInk, rgba, type Theme } from "../features/colors/theme";
import { cancelsDrag } from "../features/keybinds/keybindStore";
import { formatMeasurement } from "../units/measurements";

const DEFAULT_FIELD = { len: 16.541, wid: 8.069 };

/** marker sizes in CSS pixels: the waypoint circle, its heading tick, the landmark diamond, the turn ring's
 *  smallest radius, its gap outside the footprint, and its handle. */
const MARK = { circle: 9, tick: 14, diamond: 11, cross: 4, stroke: 2.5, ring: 38, ringGap: 10, handle: 7 } as const;
/** a press within this many CSS pixels of a mark takes it, so the whole drawn mark is a target at any zoom. */
const MARK_HIT = 13;
/** the turn snap with Shift held, as rotationHandle snaps it. */
const SNAP_RAD = Math.PI / 12;

/** what the turn handle's tooltip says, in the user's angle unit. */
export const turnHint = () => `Drag to turn (Shift snaps to ${formatMeasurement(SNAP_RAD, "rad", useSettingsStore.getState())})`;

/** the entry in hand: a move from its center, or a turn by its ring handle. */
type Drag = {
  id: string; pointerId: number;
  /** the entry as this drag last wrote it; any other value means something else changed or removed it. */
  written: NamedPose;
  dx: number; dy: number; rotation?: RotationDrag; guides: SnapGuide[];
};

/** an entry's position to the millimetre the library stores. */
const mm = (value: number) => Math.round(value * 1000) / 1000;

/** the field's center lines, which a drag aligns with like another saved position. */
function centerLines(extent: GuideExtent): SnapLine[] {
  return [{ axis: "x", at: (extent.minX + extent.maxX) / 2 }, { axis: "y", at: (extent.minY + extent.maxY) / 2 }];
}

/** the screen angle a field heading points along, which a mirrored or rotated view changes. */
function screenAngle(pose: { x: number; y: number }, headingRad: number, t: FieldTransform): number {
  const [x, y] = t.fieldToPx(pose.x, pose.y);
  const [fx, fy] = t.fieldToPx(pose.x + Math.cos(headingRad), pose.y + Math.sin(headingRad));
  return Math.atan2(fy - y, fx - x);
}

/** the selected waypoint's turn handle: on its ring, which clears every bumper corner, at its heading. */
export function ringHandle(pose: WaypointPose, robot: RobotSnap, t: FieldTransform, dpr: number): { cx: number; cy: number; x: number; y: number; radius: number } {
  const [cx, cy] = t.fieldToPx(pose.x, pose.y);
  const radius = Math.max(MARK.ring * dpr, footprintReachM(robot) * t.scale + MARK.ringGap * dpr);
  const angle = screenAngle(pose, pose.headingRad, t);
  return { cx, cy, radius, x: cx + radius * Math.cos(angle), y: cy + radius * Math.sin(angle) };
}

/** where an entry's name tag goes: its lower left corner, up and to the right of a mark that reaches `reach` px from (px, py). */
export function nameTagCorner(px: number, py: number, reach: number, dpr: number): { x: number; bottom: number } {
  // a footprint corner at any heading lies within `reach` of the center, so a
  // tag past reach / sqrt(2) on both axes clears it.
  const clear = reach * Math.SQRT1_2 + 4 * dpr;
  return { x: px + Math.max(14 * dpr, clear), bottom: py - Math.max(12 * dpr, clear) };
}

function drawNameTag(ctx: CanvasRenderingContext2D, label: string, px: number, py: number, reach: number, dpr: number, theme: Theme) {
  // the tag sits up and to the right of the mark, clear of its heading tick and the robot around it.
  const corner = nameTagCorner(px, py, reach, dpr);
  const w = ctx.measureText(label).width + 12 * dpr, h = 18 * dpr;
  const x = corner.x, y = corner.bottom - h;
  ctx.fillStyle = "rgba(11,11,11,0.8)";
  ctx.beginPath(); ctx.roundRect(x, y, w, h, 3 * dpr); ctx.fill();
  ctx.fillStyle = labelInk(theme, "#d4d4d4");
  ctx.fillText(label, x + 6 * dpr, y + h / 2);
}

/** a waypoint: a circle with a tick along its heading, at `angle` on screen. */
export function drawWaypointMark(ctx: CanvasRenderingContext2D, px: number, py: number, angle: number, dpr: number, stroke: string, fill: string) {
  ctx.save();
  ctx.lineWidth = MARK.stroke * dpr; ctx.lineCap = "round"; ctx.strokeStyle = stroke;
  ctx.beginPath(); ctx.arc(px, py, MARK.circle * dpr, 0, Math.PI * 2);
  ctx.fillStyle = fill; ctx.fill(); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(px, py);
  ctx.lineTo(px + MARK.tick * dpr * Math.cos(angle), py + MARK.tick * dpr * Math.sin(angle)); ctx.stroke();
  ctx.restore();
}

/** a landmark: a diamond with a small cross, in `cross` over a filled diamond. It has no heading. */
export function drawLandmark(ctx: CanvasRenderingContext2D, px: number, py: number, dpr: number, stroke: string, fill: string, cross = stroke) {
  const half = MARK.diamond * dpr, arm = MARK.cross * dpr;
  ctx.save();
  ctx.beginPath();
  ctx.moveTo(px, py - half); ctx.lineTo(px + half, py); ctx.lineTo(px, py + half); ctx.lineTo(px - half, py); ctx.closePath();
  ctx.fillStyle = fill; ctx.fill();
  ctx.lineWidth = MARK.stroke * dpr; ctx.lineJoin = "round"; ctx.strokeStyle = stroke; ctx.stroke();
  ctx.lineWidth = 1.5 * dpr; ctx.strokeStyle = cross;
  ctx.beginPath(); ctx.moveTo(px, py - arm); ctx.lineTo(px, py + arm); ctx.moveTo(px - arm, py); ctx.lineTo(px + arm, py); ctx.stroke();
  ctx.restore();
}

/** the dashed ring around the selected waypoint and the handle on it that turns the waypoint. */
function drawRing(ctx: CanvasRenderingContext2D, handle: ReturnType<typeof ringHandle>, dpr: number, accent: string, hot: boolean) {
  ctx.save();
  ctx.strokeStyle = accent; ctx.lineWidth = 1.5 * dpr; ctx.setLineDash([4.5 * dpr, 3 * dpr]);
  ctx.beginPath(); ctx.arc(handle.cx, handle.cy, handle.radius, 0, Math.PI * 2); ctx.stroke();
  ctx.setLineDash([]);
  ctx.beginPath(); ctx.arc(handle.x, handle.y, (MARK.handle + (hot ? 1.5 : 0)) * dpr, 0, Math.PI * 2);
  ctx.fillStyle = accent; ctx.fill();
  ctx.lineWidth = 2 * dpr; ctx.strokeStyle = "#0b0b0b"; ctx.stroke();
  ctx.restore();
}

/** a chip beside the entry in hand: a snapped axis, such as "X 3.3 m", or the heading while it turns. */
function drawChip(ctx: CanvasRenderingContext2D, text: string, x: number, y: number, dpr: number, accent: string) {
  const tw = ctx.measureText(text).width + 12 * dpr;
  ctx.fillStyle = "rgba(11,11,11,0.85)";
  ctx.beginPath(); ctx.roundRect(x, y - 9 * dpr, tw, 18 * dpr, 4 * dpr); ctx.fill();
  ctx.strokeStyle = accent; ctx.lineWidth = 1 * dpr; ctx.stroke();
  ctx.fillStyle = accent; ctx.fillText(text, x + 6 * dpr, y);
}

/** a route of a path that uses the selected entry, in field metres. */
export type UseRoute = readonly (readonly [number, number])[];

export interface PoseCanvasProps {
  /** the routes Show uses draws, dashed in the accent. */
  uses?: readonly UseRoute[];
  /** keeps the view while the screen is away. */
  session?: FieldViewSession;
}

const NO_USES: readonly UseRoute[] = [];

export function PoseCanvas({ uses = NO_USES, session }: PoseCanvasProps = {}) {
  const activePackId = usePackStore((state) => state.activePackId);
  const packDoc = usePackStore(selectActivePackDoc);
  const pack = useMemo(() => packDoc ? packDocView(packDoc) : null, [packDoc]);
  const fieldLen = pack?.fieldLen ?? DEFAULT_FIELD.len, fieldWid = pack?.fieldWid ?? DEFAULT_FIELD.wid;
  const origin = pack?.origin ?? "alwaysBlue";
  const ref = useRef<HTMLCanvasElement>(null);
  const fieldRef = useRef<HTMLCanvasElement>(null);
  // Fit shows the whole field: saved positions sit anywhere on it.
  const corners = useMemo(() => {
    const b = fieldBounds(fieldLen, fieldWid, origin);
    return [{ x: b.minX, y: b.minY }, { x: b.maxX, y: b.maxY }];
  }, [fieldLen, fieldWid, origin]);
  const blueSide = useMemo(() => blueEnd(pack), [pack]);
  const view = useFieldView(ref, { documentKey: `poses:${activePackId ?? ""}`, fieldLen, fieldWid, origin, blueEnd: blueSide, alliance: "blue", points: corners, session });
  const { getTransform } = view;
  const geometry = useRef({ fieldLen, fieldWid, origin });
  geometry.current = { fieldLen, fieldWid, origin };
  const usesRef = useRef(uses);
  usesRef.current = uses;


  useEffect(() => {
    const canvas = ref.current!;
    const ctx = canvas.getContext("2d")!;
    const field = createFieldLayer(fieldRef.current!, { background: "#0b0b0b", lineCap: "round" });
    let raf = 0;
    let rendered: unknown[] = [];
    let resizeVersion = 0;
    let drag: Drag | null = null;
    let rotationHot = false;
    let interactionVersion = 0;
    const dpr = () => window.devicePixelRatio || 1;
    const extent = (): GuideExtent => {
      const { fieldLen, fieldWid, origin } = geometry.current;
      return fieldBounds(fieldLen, fieldWid, origin);
    };

    const idleCursor = () => usePoseEditorStore.getState().tool === "select" ? "default" : "crosshair";
    const release = (pointerId: number) => {
      canvas.style.cursor = "grab";
      if (canvas.hasPointerCapture?.(pointerId)) canvas.releasePointerCapture(pointerId);
    };
    /** end the drag: `commit` keeps what it wrote as one undo step, otherwise the entry goes back. */
    const finish = (commit: boolean) => {
      const d = drag;
      drag = null;
      if (!d) return;
      interactionVersion++;
      if (commit) endPoseGesture(); else cancelPoseGesture();
      release(d.pointerId);
    };

    const resize = () => {
      if (drag?.rotation) finish(false);
      const scale = dpr();
      const r = canvas.getBoundingClientRect();
      canvas.width = Math.max(1, Math.round(r.width * scale));
      canvas.height = Math.max(1, Math.round(r.height * scale));
      resizeVersion++; field.invalidate();
    };
    const stopObserving = observeCanvasSize(canvas, resize);
    canvas.addEventListener("contextrestored", resize);

    const pixel = (e: { clientX: number; clientY: number }): [number, number] => {
      const r = canvas.getBoundingClientRect();
      return [(e.clientX - r.left) * dpr(), (e.clientY - r.top) * dpr()];
    };
    const poseAt = (t: FieldTransform, px: number, py: number): NamedPose | null => {
      // in draw order, the selected entry last: on a tie the nearest-drawn
      // entry, the one on top, takes the press.
      const selectedId = usePoseEditorStore.getState().selectedId;
      const list = sortedPoses(usePoseStore.getState().poses).sort((a, b) => Number(a.id === selectedId) - Number(b.id === selectedId));
      const index = hitTestWaypoint(list, t, px, py, Math.max(hitRadiusPx("waypoint", t, dpr()), MARK_HIT * dpr()));
      return index == null ? null : list[index];
    };
    const rotationAt = (t: FieldTransform, px: number, py: number): WaypointPose | null => {
      const id = usePoseEditorStore.getState().selectedId;
      const pose = id ? usePoseStore.getState().poses[id] : null;
      if (!pose || pose.kind === "landmark") return null;
      const handle = ringHandle(pose, robotArtParse(useRobotStore.getState().config), t, dpr());
      return Math.hypot(px - handle.x, py - handle.y) <= (MARK.handle + 4) * dpr() ? pose : null;
    };

    /** a new entry of the tool's kind at the press, selected; the tool goes back to Select unless Shift is held. */
    const place = (e: { shiftKey: boolean }, t: FieldTransform, px: number, py: number) => {
      const editor = usePoseEditorStore.getState();
      const store = usePoseStore.getState();
      const [fx, fy] = t.pxToField(px, py);
      const at = { x: mm(fx), y: mm(fy) };
      const pose = editor.tool === "landmark" ? store.newLandmark(nextPoseName(store.poses, "Landmark"), at)
        : store.newPose(nextPoseName(store.poses), { ...at, headingRad: 0 });
      editor.select(pose.id);
      if (!e.shiftKey) editor.setTool("select");
      canvas.focus({ preventScroll: true });
      canvas.style.cursor = idleCursor();
    };

    const onDown = (e: PointerEvent) => {
      if (e.button !== 0 || drag) return;
      const t = getTransform();
      const [px, py] = pixel(e);
      const view = usePoseEditorStore.getState();
      if (view.tool !== "select") { place(e, t, px, py); return; }
      const rotation = rotationAt(t, px, py);
      const pose = rotation ?? poseAt(t, px, py);
      // a press on empty field keeps the selection; Escape clears it.
      if (!pose) return;
      view.select(pose.id);
      const [fx, fy] = t.pxToField(px, py);
      beginPoseGesture(pose.id);
      drag = { id: pose.id, pointerId: e.pointerId, written: pose, dx: pose.x - fx, dy: pose.y - fy, guides: [],
        rotation: rotation ? startRotationDrag(rotation, e.pointerId, [fx, fy]) : undefined };
      interactionVersion++;
      canvas.focus({ preventScroll: true });
      canvas.style.cursor = "grabbing";
      canvas.setPointerCapture?.(e.pointerId);
    };
    const onMove = (e: PointerEvent) => {
      const t = getTransform();
      const [px, py] = pixel(e);
      if (drag) {
        if (drag.pointerId !== e.pointerId) return;
        const store = usePoseStore.getState();
        if (store.poses[drag.id] !== drag.written) { finish(true); return; }
        const at = t.pxToField(px, py);
        if (drag.rotation) {
          moveRotationDrag(drag.rotation, at, t.scale / dpr(), e.shiftKey);
          if (drag.written.kind === "waypoint" && drag.rotation.headingRad !== drag.written.headingRad) movePoseLive({ headingRad: drag.rotation.headingRad });
        } else {
          const others = Object.values(store.poses).filter((pose) => pose.id !== drag!.id);
          let x = at[0] + drag.dx, y = at[1] + drag.dy;
          drag.guides = [];
          // Shift turns snapping off for the moment it is held.
          if (!e.shiftKey) {
            const snapped = snapToCandidates(x, y, others, undefined, centerLines(extent()));
            x = snapped.x; y = snapped.y; drag.guides = snapped.guides;
          }
          x = mm(x); y = mm(y);
          if (x !== drag.written.x || y !== drag.written.y) movePoseLive({ x, y });
        }
        drag.written = usePoseStore.getState().poses[drag.id];
        interactionVersion++;
        return;
      }
      if (usePoseEditorStore.getState().tool !== "select") {
        usePoseEditorStore.getState().setHover(null);
        canvas.style.cursor = "crosshair"; canvas.title = "";
        return;
      }
      const rotation = rotationAt(t, px, py);
      if (rotationHot !== (rotation != null)) { rotationHot = rotation != null; interactionVersion++; }
      const pose = rotation ?? poseAt(t, px, py);
      usePoseEditorStore.getState().setHover(pose?.id ?? null);
      canvas.style.cursor = pose ? "grab" : "default";
      canvas.title = rotation ? turnHint() : pose ? "Drag to move" : "";
    };
    const onUp = (e: PointerEvent) => {
      if (drag && drag.pointerId === e.pointerId) finish(true);
    };
    const onCancel = (e: PointerEvent) => {
      if (drag?.pointerId === e.pointerId) finish(false);
    };
    const onLeave = () => {
      if (drag) return;
      usePoseEditorStore.getState().setHover(null);
      if (rotationHot) { rotationHot = false; interactionVersion++; }
    };
    // Escape, Undo or Redo during a drag puts the entry back where the drag
    // began, with no undo step. The key does nothing else.
    const onKey = (e: KeyboardEvent) => {
      if (!drag || !cancelsDrag(e, true)) return;
      e.preventDefault(); e.stopImmediatePropagation();
      finish(false);
    };
    const onBlur = () => finish(false);
    // with a placing tool, Enter on the focused field places at the middle of the view. Space is the field's Pan key.
    const onCanvasKey = (e: KeyboardEvent) => {
      if (drag || usePoseEditorStore.getState().tool === "select" || e.key !== "Enter") return;
      if (e.ctrlKey || e.metaKey || e.altKey) return;
      e.preventDefault();
      place(e, getTransform(), canvas.width / 2, canvas.height / 2);
    };
    // a tool change outside the field shows at once in the cursor.
    const stopTool = usePoseEditorStore.subscribe((state, previous) => {
      if (state.tool !== previous.tool && !drag) canvas.style.cursor = idleCursor();
    });

    const draw = () => {
      const scale = dpr();
      const { fieldLen, fieldWid } = geometry.current;
      const t = getTransform();
      const editor = usePoseEditorStore.getState();
      const poses = usePoseStore.getState().poses;
      if (drag && poses[drag.id] !== drag.written) finish(true);
      const settings = useSettingsStore.getState();
      const robotConfig = useRobotStore.getState().config;
      const theme = activeTheme();
      const accent = theme.colors.selection;
      const routes = usesRef.current;
      const fieldChanged = field.draw(canvas.width, canvas.height, t, fieldLen, fieldWid, scale);
      const inputs = [editor, poses, settings, robotConfig, theme, routes, interactionVersion, rotationHot,
        resizeVersion, canvas.width, canvas.height, scale, t.scale, ...t.fieldToPx(0, 0)];
      if (!fieldChanged && inputs.every((value, index) => Object.is(value, rendered[index]))) {
        raf = requestAnimationFrame(draw);
        return;
      }
      rendered = inputs;
      if (rotationHot) canvas.title = turnHint();
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      const { selectedId, hoverId } = editor;

      // the routes of the paths using the selection, under every mark.
      if (editor.showUses && routes.length) {
        ctx.save();
        ctx.strokeStyle = rgba(accent, 0.55); ctx.lineWidth = 3 * scale; ctx.lineCap = "round"; ctx.lineJoin = "round";
        ctx.setLineDash([8 * scale, 7 * scale]);
        for (const route of routes) {
          if (route.length < 2) continue;
          ctx.beginPath();
          route.forEach(([x, y], index) => { const [px, py] = t.fieldToPx(x, y); if (index === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py); });
          ctx.stroke();
        }
        ctx.restore();
      }

      // snap guides under the marks, so the entry in hand stays on top.
      if (drag?.guides.length) drawSnapGuides(ctx, t, drag.guides, extent(), scale, theme.colors.rotation, (MARK.circle + 5) * scale);

      const robot = robotArtParse(robotConfig);
      const reach = footprintReachM(robot) * t.scale;
      const selected = selectedId ? poses[selectedId] : null;
      const selectedRing = selected?.kind === "waypoint" ? ringHandle(selected, robot, t, scale) : null;
      if (selectedRing) drawRing(ctx, selectedRing, scale, accent, rotationHot || drag?.rotation != null);

      ctx.font = `500 ${11 * scale}px ${UI_FONT_FAMILY}`; ctx.textAlign = "left"; ctx.textBaseline = "middle";
      // the selected entry draws last, over any entry it overlaps.
      const order = sortedPoses(poses).sort((a, b) => Number(a.id === selectedId) - Number(b.id === selectedId));
      for (const pose of order) {
        const [px, py] = t.fieldToPx(pose.x, pose.y);
        const on = pose.id === selectedId, hot = pose.id === hoverId;
        if (pose.kind === "landmark") {
          const stroke = on ? accent : hot ? "#ffffff" : theme.colors.rotation;
          drawLandmark(ctx, px, py, scale, stroke, on ? accent : "transparent", on ? "#0b0b0b" : stroke);
          drawNameTag(ctx, pose.name, px, py, 0, scale, theme);
          continue;
        }
        const stroke = on ? accent : hot ? "#ffffff" : labelInk(theme, "#d4d4d4");
        // the robot standing on the waypoint, as a path draws one at each of its waypoints.
        robotArtDraw(ctx, px, py, t.scale, pose.headingRad, robot, {
          team: settings.team, accent, view: "footprint", front: true,
          chassisStroke: stroke, chassisFill: rgba(stroke, on ? 0.16 : hot ? 0.12 : 0.08),
        });
        drawWaypointMark(ctx, px, py, screenAngle(pose, pose.headingRad, t), scale, stroke, on ? accent : theme.colors.line);
        // the selected waypoint's tag clears its turn ring and the handle on it as well.
        drawNameTag(ctx, pose.name, px, py, on && selectedRing ? selectedRing.radius + MARK.handle * scale : reach, scale, theme);
      }
      if (selected && drag?.id === selected.id) {
        const [px, py] = t.fieldToPx(selected.x, selected.y);
        const offset = selectedRing ? selectedRing.radius + 10 * scale : (MARK.diamond + 10) * scale;
        if (drag.rotation && selected.kind === "waypoint") {
          drawChip(ctx, formatMeasurement(selected.headingRad, "rad", settings), px + offset, py, scale, accent);
        } else {
          drag.guides.forEach((guide, index) => drawChip(ctx, `${guide.axis.toUpperCase()} ${formatMeasurement(guide.at, "m", settings)}`,
            px + offset, py + (index - (drag!.guides.length - 1) / 2) * 22 * scale, scale, accent));
        }
      }
      raf = requestAnimationFrame(draw);
    };
    raf = requestAnimationFrame(draw);

    canvas.addEventListener("pointerdown", onDown);
    canvas.addEventListener("pointermove", onMove);
    canvas.addEventListener("pointerup", onUp);
    canvas.addEventListener("pointercancel", onCancel);
    canvas.addEventListener("lostpointercapture", onCancel);
    canvas.addEventListener("pointerleave", onLeave);
    canvas.addEventListener("keydown", onCanvasKey);
    window.addEventListener("keydown", onKey, true);
    window.addEventListener("blur", onBlur);
    return () => {
      finish(false);
      stopTool();
      cancelAnimationFrame(raf); stopObserving(); field.dispose();
      canvas.removeEventListener("contextrestored", resize);
      canvas.removeEventListener("pointerdown", onDown);
      canvas.removeEventListener("pointermove", onMove);
      canvas.removeEventListener("pointerup", onUp);
      canvas.removeEventListener("pointercancel", onCancel);
      canvas.removeEventListener("lostpointercapture", onCancel);
      canvas.removeEventListener("pointerleave", onLeave);
      canvas.removeEventListener("keydown", onCanvasKey);
      window.removeEventListener("keydown", onKey, true);
      window.removeEventListener("blur", onBlur);
    };
  }, [getTransform]);

  return <FieldViewport view={view} canvasRef={ref} fieldRef={fieldRef} fieldKey={null} getTransform={getTransform}
    documentKey={activePackId} fitLabel="Fit field"
    canvasProps={{ "data-testid": "pose-canvas", "aria-label": "Saved positions field", style: { cursor: view.pan ? "grab" : "default" } }} />;
}
