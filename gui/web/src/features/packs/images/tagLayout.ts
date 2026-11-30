// WPILib's surveyed AprilTag positions expose image calibration errors, including
// uniform scale drift that the per-axis aspect-ratio check cannot detect.
// layouts are attached from local files, typically src/main/deploy/apriltags;
// parsed points persist with the pack for offline use. Unattached packs have no overlay.

export interface FieldTag {
  id: number;
  /** metres, in the pack's own field coordinates. */
  x: number;
  y: number;
}

export interface TagLayout {
  tags: FieldTag[];
  /** the field size the layout itself states, for comparing with the pack's. */
  fieldLen: number;
  fieldWid: number;
  /** the field's box within the image the layout names, present in WPILib's
   *  `fields/` module and absent from the older AprilTag-only files. The corners
   *  describe that specific image, so they apply only to a backdrop which is it. */
  image?: { path: string; left: number; top: number; right: number; bottom: number };
}

/**
 * parse a WPILib field file. Two shapes exist: the AprilTag-only layout,
 * `{tags, field:{length,width}}`, and the `fields/` module's
 * `{field-tags, field-dimensions, field-image}`, which also carries the image
 * calibration.
 */
export function parseTagLayout(json: unknown): TagLayout {
  const root = json as Record<string, unknown>;
  const rawTags = Array.isArray(root?.tags) ? root.tags
    : Array.isArray(root?.["field-tags"]) ? (root["field-tags"] as unknown[]) : null;
  if (!rawTags) throw new Error("That file has no tags, so it is not a WPILib field or AprilTag layout.");
  const tags: FieldTag[] = [];
  for (const raw of rawTags) {
    const t = raw as { ID?: unknown; pose?: { translation?: { x?: unknown; y?: unknown } } };
    const tr = t?.pose?.translation;
    if (typeof t?.ID !== "number" || typeof tr?.x !== "number" || typeof tr?.y !== "number") continue;
    tags.push({ id: t.ID, x: tr.x, y: tr.y });
  }
  if (!tags.length) throw new Error("That layout lists no tags with poses.");
  const dims = (root.field ?? root["field-dimensions"] ?? {}) as { length?: unknown; width?: unknown };
  const img = root["field-image"] as { path?: unknown; left?: unknown; top?: unknown; right?: unknown; bottom?: unknown } | undefined;
  const box = img && ["left", "top", "right", "bottom"].every((k) => typeof img[k as "left"] === "number")
    ? { path: String(img.path ?? ""), left: Number(img.left), top: Number(img.top), right: Number(img.right), bottom: Number(img.bottom) }
    : undefined;
  return {
    tags,
    fieldLen: typeof dims.length === "number" ? dims.length : NaN,
    fieldWid: typeof dims.width === "number" ? dims.width : NaN,
    ...(box ? { image: box } : {}),
  };
}

/** how far the layout's own field size is from the pack's, in millimetres. */
export function fieldSizeGap(layout: TagLayout, packLen: number, packWid: number): { len: number; wid: number } | null {
  if (!Number.isFinite(layout.fieldLen) || !Number.isFinite(layout.fieldWid)) return null;
  return { len: Math.abs(layout.fieldLen - packLen) * 1000, wid: Math.abs(layout.fieldWid - packWid) * 1000 };
}

/** the `fieldImage` link in a pack's [meta], if it has one. */
export function fieldImageRef(toml: string): string | null {
  const m = /^\s*fieldImage\s*=\s*"([^"]*)"/m.exec(toml);
  return m && m[1].trim() ? m[1].trim() : null;
}

/** the `fieldImageCorners` link in a pack's [meta]: [left, top, right, bottom] in image pixels. */
export function fieldImageCorners(toml: string): [number, number, number, number] | null {
  const m = /^\s*fieldImageCorners\s*=\s*\[([^\]]*)\]/m.exec(toml);
  if (!m) return null;
  const n = m[1].split(",").map((s) => Number(s.trim()));
  return n.length === 4 && n.every((v) => Number.isFinite(v)) ? [n[0], n[1], n[2], n[3]] : null;
}
