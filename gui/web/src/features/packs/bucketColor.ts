// one bucket-color table. The canvas, the shape list, and the legend all read
// it, so a shape cannot be red on the field and blue in the panel.
//
// the hues are the theme's meaning colours: the obstacle colour for an obstacle
// to drive around, the robot colour for terrain (the warning hue), the planned
// route's for a named region.
import type { PackShape } from "./packStore";
import { activeTheme } from "../colors/colorStore";
import type { Theme } from "../colors/theme";

/** each authored bucket's colour in `theme`. */
export function bucketColors(theme: Theme = activeTheme()): Record<PackShape["bucket"], string> {
  return { obstacle: theme.colors.obstacle, terrain: theme.colors.robot, region: theme.colors.trajectory };
}

/** derived pack categories the core reports back; `zone`/`avoid` only ever
 * appear in the parsed result, never on an authored shape. */
export function derivedColors(theme: Theme = activeTheme()): Record<string, string> {
  return { ...bucketColors(theme), zone: theme.colors.trajectory, avoid: theme.colors.command };
}

export const BUCKET_LABEL: Record<PackShape["bucket"], string> = {
  obstacle: "Obstacle",
  terrain: "Terrain",
  region: "Region",
};

export const BUCKETS: readonly PackShape["bucket"][] = ["obstacle", "terrain", "region"];
