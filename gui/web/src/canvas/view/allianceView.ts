// a path shown on a field that shows another alliance than the one the path
// is authored for: an auto runs every path for its first path's alliance
// (allianceFrame.ts), so a path edited beside its auto draws where the auto
// runs it. Positions move inside the transform, so the path's drawing, hit
// tests and drags keep using its own coordinates; headings move with
// viewHeading, and a move on screen, such as an arrow key's, with
// pathDisplacement.
import { useMemo } from "react";
import { headingInAlliance, oppositeAlliance, pointInAlliance, type AllianceGeometry, type AuthoringAlliance } from "../../planner/allianceFrame";
import { useEditorStore } from "../../features/paths/pathEditorStore";
import { packDocView, selectActivePackDoc, usePackStore } from "../../features/packs/packStore";
import { useProjectStore } from "../../workspace/projectStore";
import type { FieldTransform } from "./transform";

export interface AllianceView {
  /** the alliance the path is authored for. */
  origin: AuthoringAlliance;
  /** the alliance the field shows it for. */
  view: AuthoringAlliance;
  geometry: AllianceGeometry;
}

/** whether the path draws anywhere but where it is stored. */
export function viewMoves(v: AllianceView): boolean {
  return oppositeAlliance(v.origin, v.view);
}

/**
 * `base` for the path's own coordinates: a point maps to the pixel where the
 * shown alliance runs it, and a pixel reads back in the path's frame. The
 * alliance move, a half turn about the field center or a reflection across
 * it, is its own inverse, so the same move serves both ways. `base` itself
 * comes back when nothing moves.
 */
export function pathTransform(base: FieldTransform, v: AllianceView): FieldTransform {
  if (!viewMoves(v)) return base;
  const move = (x: number, y: number): [number, number] => {
    const p = pointInAlliance({ x, y }, v.origin, v.view, v.geometry);
    return [p.x, p.y];
  };
  return { ...base, fieldToPx: (x, y) => base.fieldToPx(...move(x, y)), pxToField: (px, py) => move(...base.pxToField(px, py)) };
}

/** a heading in the path's frame as the shown alliance runs it, and back: the move is its own inverse. */
export function viewHeading(heading: number, v: AllianceView): number {
  return headingInAlliance(heading, v.origin, v.view, v.geometry);
}

/**
 * a move of (dx, dy) on the shown field, in the path's own coordinates. The
 * alliance move without its offset, which is the same move about a center at
 * the origin, takes a displacement across: a half turn reverses both axes and
 * a reflection reverses x alone.
 */
export function pathDisplacement(dx: number, dy: number, v: AllianceView): [number, number] {
  if (!viewMoves(v)) return [dx, dy];
  const moved = pointInAlliance({ x: dx, y: dy }, v.origin, v.view, { ...v.geometry, fieldCenter: [0, 0] });
  return [moved.x, moved.y];
}

/**
 * the view of the path open in the path editor, shown for `viewAlliance`, or
 * for its own alliance when absent, on the active pack's field.
 */
export function usePathAllianceView(viewAlliance?: AuthoringAlliance): AllianceView {
  const pathId = useEditorStore((s) => s.pathId);
  const origin = useProjectStore((s) => pathId ? s.paths[pathId]?.origin ?? "blue" : "blue");
  const fieldLen = useEditorStore((s) => s.fieldLen);
  const fieldWid = useEditorStore((s) => s.fieldWid);
  const packDoc = usePackStore(selectActivePackDoc);
  return useMemo((): AllianceView => ({
    origin, view: viewAlliance ?? origin,
    geometry: packDoc ? packDocView(packDoc) ?? { fieldLen, fieldWid } : { fieldLen, fieldWid },
  }), [origin, viewAlliance, packDoc, fieldLen, fieldWid]);
}
