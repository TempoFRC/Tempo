// the core's plan warnings and no-route reasons name a drive "Leg N", or a run
// of drives "legs A-B", by the waypoints they end at. The editor shows them in
// waypoint words; the core text stays as tests/fixtures/api pins it.
import type { QuantityText } from "../../units/measurements";

/** core phrases that describe the drive itself, and their waypoint wording. */
const PHRASES: readonly (readonly [string, string])[] = [
  ["at the speed the leg carries on; the leg slows to a stop at its end", "at the speed the robot carries on; the robot slows to a stop there"],
];

/** `message` with its "Leg N:" prefix, at the start or after a "Drive: " label, read as
 *  "Waypoint N:", a "legs A-B" run as "Waypoints A-B", and the "leg N has" of a drive
 *  whose headings have no plan as "Waypoint N has". */
export function waypointWarning(message: string): string {
  let text = message.replace(/(^|: )Leg (\d+):/, "$1Waypoint $2:").replace(/\blegs (\d+)-(\d+)\b/g, "Waypoints $1-$2")
    .replace(/\bleg (\d+) has\b/, "Waypoint $1 has");
  for (const [core, shown] of PHRASES) text = text.replace(core, shown);
  return text;
}

/** a connecting drive's warning or reason: it has no waypoints of its own, so the
 *  core's drive number is dropped and a run of drives reads as the drive. */
export function connectorWarning(message: string): string {
  return message.replace(/^Leg \d+: /, "").replace(/\blegs \d+-\d+\b/g, "the drive").replace(/\bleg \d+ has\b/, "the drive has");
}

/**
 * a reason for no route without the core's "no route:" label, at its start or
 * after a "Drive: " label, for a notice whose own words say no route was
 * planned. The clause the label led starts with a capital.
 */
export function withoutNoRouteLabel(message: QuantityText): QuantityText {
  const strip = (text: string) => text.replace(/(^|: )no route: (.)/, (_match, lead: string, first: string) => lead + first.toUpperCase());
  return typeof message === "string" ? strip(message) : message.map((part, index) => index === 0 && typeof part === "string" ? strip(part) : part);
}

/** {@link waypointWarning} over each literal part of a warning that carries quantities. */
export function waypointWarningText(message: QuantityText): QuantityText {
  return typeof message === "string" ? waypointWarning(message)
    : message.map((part) => typeof part === "string" ? waypointWarning(part) : part);
}
