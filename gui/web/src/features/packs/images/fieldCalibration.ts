// Convert field bounds in image pixels to image bounds in field metres.
// Published renders include driver stations, staged pieces and margins; the
// bundled 2026 image has half a metre of surround on every side.
//
// WPILib's fields/ module stores `field-image: {top,left,bottom,right}` beside
// `field-dimensions`. PathWeaver and Choreo use `field-corners` with top-left
// and bottom-right pixels. AdvantageScope uses `topLeft`/`bottomRight` with
// physical dimensions in inches.
//
// The pack's `align` rect locates the image corners in field metres,
// independent of image resolution. The canvas draws using that rect. The
// field's left and bottom edges sit at the origin's minimum corner: (0, 0) for
// an `alwaysBlue` pack and (-length/2, -width/2) for a `fieldCenter` pack.

import { fieldBounds, type FieldOrigin } from "../../../canvas/view/transform";

export interface FieldCorners {
  /** intrinsic size of the image, in pixels. */
  imgW: number;
  imgH: number;
  /** the field's edges within the image, in pixels, y down from the top. */
  left: number;
  top: number;
  right: number;
  bottom: number;
}

export interface AlignRect {
  /** field coordinates of the image's bottom-left corner, in metres. */
  p0: [number, number];
  /** field coordinates of the image's top-right corner, in metres. */
  p1: [number, number];
}

/** the align rect for an image whose field occupies the given pixel box. */
export function alignFromFieldCorners(
  c: FieldCorners, fieldLen: number, fieldWid: number, origin: FieldOrigin = "alwaysBlue",
): AlignRect {
  const { minX, minY } = fieldBounds(fieldLen, fieldWid, origin);
  const fieldPxW = c.right - c.left;
  const fieldPxH = c.bottom - c.top;
  if (!(fieldPxW > 0) || !(fieldPxH > 0)) return { p0: [minX, minY], p1: [minX + fieldLen, minY + fieldWid] };
  const mPerPxX = fieldLen / fieldPxW;
  const mPerPxY = fieldWid / fieldPxH;
  // image y runs down, field y runs up, so the image's BOTTOM edge is the one
  // below the field's bottom edge.
  // `+ 0` normalises -0, which is the same number but reads wrong in stored JSON.
  const x0 = minX - c.left * mPerPxX + 0;
  const y0 = minY - (c.imgH - c.bottom) * mPerPxY + 0;
  return { p0: [x0, y0], p1: [x0 + c.imgW * mPerPxX, y0 + c.imgH * mPerPxY] };
}

/** the pixel box a stored align rect implies, for showing it back to the author. */
export function fieldCornersFromAlign(
  align: AlignRect, imgW: number, imgH: number, fieldLen: number, fieldWid: number,
  origin: FieldOrigin = "alwaysBlue",
): FieldCorners {
  const { minX, minY } = fieldBounds(fieldLen, fieldWid, origin);
  const spanX = align.p1[0] - align.p0[0];
  const spanY = align.p1[1] - align.p0[1];
  if (!(spanX > 0) || !(spanY > 0) || !(imgW > 0) || !(imgH > 0)) {
    return { imgW, imgH, left: 0, top: 0, right: imgW, bottom: imgH };
  }
  const pxPerMX = imgW / spanX;
  const pxPerMY = imgH / spanY;
  const left = (minX - align.p0[0]) * pxPerMX;
  const bottom = imgH - (minY - align.p0[1]) * pxPerMY;
  return { imgW, imgH, left, top: bottom - fieldWid * pxPerMY, right: left + fieldLen * pxPerMX, bottom };
}

/** pixels per metre on each axis. A mismatch can come from field dimensions,
 *  image bounds, or nonuniform scaling in the source image. */
export function calibrationScale(c: FieldCorners, fieldLen: number, fieldWid: number) {
  const x = (c.right - c.left) / fieldLen;
  const y = (c.bottom - c.top) / fieldWid;
  return { x, y, skewPct: x > 0 ? (Math.abs(x - y) / x) * 100 : 0 };
}
