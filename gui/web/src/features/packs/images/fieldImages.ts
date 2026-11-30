// bundled field backdrop images (served from public/fields/). This module
// imports nothing: both packStore and the presets need these constants, and
// packStore already imports the presets, so a value import back into packStore
// from presets.ts would be a runtime cycle.
//
// The renders are PathPlanner's images/field{24,25,26}.png, unmodified, under
// the MIT license in public/fields/LICENSE-PathPlanner.txt.

/** the app-bundled 2026 field render. */
export const BUILTIN_FIELD_IMAGE_2026 = "/fields/field-2026.png";
/** the app-bundled 2025 field render. */
export const BUILTIN_FIELD_IMAGE_2025 = "/fields/field-2025.png";
/** the app-bundled 2024 field render. */
export const BUILTIN_FIELD_IMAGE_2024 = "/fields/field-2024.png";

/** where the field sits inside the bundled render, in image pixels.
 *  PathPlanner ships this exact image and publishes its calibration as
 *  200 px/m with a 0.5 m margin, which is a 100 px inset on every side.
 *  measuring the field wall in the asset puts it at x 101..3405, y 101..1711,
 *  agreeing within 3 px. */
export const BUILTIN_FIELD_2026_CORNERS = { imgW: 3508, imgH: 1814, left: 100, top: 100, right: 3408, bottom: 1714 };
/** PathPlanner's published calibration: 200 px/m with no margin. */
export const BUILTIN_FIELD_2025_CORNERS = { imgW: 3510, imgH: 1610, left: 0, top: 0, right: 3510, bottom: 1610 };
/** PathPlanner's published calibration: 196.85 px/m with no margin. */
export const BUILTIN_FIELD_2024_CORNERS = { imgW: 3256, imgH: 1616, left: 0, top: 0, right: 3256, bottom: 1616 };

/** the bundled render and its calibration for each season that has one. */
export const BUILTIN_FIELDS_BY_YEAR: Readonly<Record<number, { src: string; corners: typeof BUILTIN_FIELD_2026_CORNERS }>> = {
  2026: { src: BUILTIN_FIELD_IMAGE_2026, corners: BUILTIN_FIELD_2026_CORNERS },
  2025: { src: BUILTIN_FIELD_IMAGE_2025, corners: BUILTIN_FIELD_2025_CORNERS },
  2024: { src: BUILTIN_FIELD_IMAGE_2024, corners: BUILTIN_FIELD_2024_CORNERS },
};

/** every image path a pack may reference without embedding a data URL. */
export const BUILTIN_FIELD_IMAGES: readonly string[] = Object.values(BUILTIN_FIELDS_BY_YEAR).map((field) => field.src);
