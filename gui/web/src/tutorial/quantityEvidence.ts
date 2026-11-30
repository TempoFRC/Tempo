import { measurementUnit, parseLen, parseMass, SI_UNITS, type TextQuantity } from "../units/measurements";
import type { Lesson, LessonStep } from "./lessons";
import type { PracticeWorkspace } from "./practiceWorkspace";
import { matchesPracticeQuantity, type PracticeQuantity } from "./quantities";
import type { StepStart } from "./stepHistory";
import { stepInUnits } from "./stepModel";
import type { RotationTargetMarker } from "../features/paths/pathEditorStore";

export type QuantityEvidence = Record<string, TextQuantity>;
export const canonicalQuantity = ({ value, unit }: TextQuantity): TextQuantity => {
  const canonical = measurementUnit(unit, SI_UNITS);
  return { value: value * canonical.scale, unit: canonical.unit };
};

const candidates = new WeakMap<LessonStep, PracticeQuantity[]>();
function instructedQuantities(step: LessonStep): PracticeQuantity[] {
  let values = candidates.get(step);
  if (values) return values;
  values = [];
  for (const units of ["m", "in"] as const) for (const angularUnit of ["rad", "deg"] as const)
    for (const massUnit of ["kg", "lb"] as const) for (const speedUnit of ["m/s", "ft/s"] as const) {
      const action = stepInUnits(step, { units, angularUnit, massUnit, speedUnit, robotUnits: "editor" }).action;
      if (action.kind === "type" && action.quantity) values.push(action.quantity as PracticeQuantity);
    }
  candidates.set(step, values);
  return values;
}

/** Completed entries retain their canonical quantity, independent of display settings. */
export function readEnteredQuantity(lesson: string, step: string, workspace: PracticeWorkspace): TextQuantity | undefined {
  const { bundle, settings } = workspace;
  const path = bundle.paths["tutorial-route"], middle = path?.waypoints[1], end = path?.waypoints[2];
  const robot = bundle.robot;
  const quantity = (value: number | null | undefined, unit = "m") => value == null ? undefined : canonicalQuantity({ value, unit });
  if (lesson === "draw-route") return quantity(step === "place-x" ? end?.x : step === "place-y" ? end?.y : undefined);
  if (lesson === "heading-and-aim") {
    const heading = middle?.heading;
    if (typeof heading !== "object") return undefined;
    if (step === "arrival-angle" && "fixedRad" in heading) return quantity(heading.fixedRad, "rad");
    if ("facePoint" in heading) return quantity(step === "aim-x" ? heading.facePoint.x : step === "aim-y" ? heading.facePoint.y : undefined);
  }
  if (lesson === "speed-and-scope" && step === "set-speed") return quantity(middle?.maxVel, "m/s");
  if (lesson === "code-round-trip" && step === "rotation-angle") return quantity(path.rotTargets?.find((target): target is RotationTargetMarker => target.segment === 1 && target.kind !== "aim")?.rad, "rad");
  if (lesson === "robot-settings") {
    if (step === "length") return quantity(parseLen(robot.drivetrain.length));
    if (step === "mass") return quantity(parseMass(robot.mass), "kg");
    if (step === "bumpers") return quantity(parseLen(robot.bumper.front));
    if (step === "defaults") return quantity(settings.maxV, "m/s");
  }
  if (lesson === "packs-and-zones") {
    const zone = path.avoidZones?.find((zone) => zone.kind === "rect");
    if (zone?.kind === "rect") return quantity(({ "avoid-min-x": zone.minX, "avoid-max-x": zone.maxX,
      "avoid-min-y": zone.minY, "avoid-max-y": zone.maxY } as Record<string, number>)[step]);
  }
  if (lesson === "saved-poses") {
    if (step === "move") return quantity(Object.values(bundle.poses ?? {}).find((pose) => pose.name === "Pickup")?.x);
    if (step === "independent-x") return quantity(bundle.paths["tutorial-return"]?.waypoints[1]?.x);
  }
  if (lesson === "robot-actions") {
    if (step === "front-extension") {
      const effect = bundle.bindings?.commands.find((command) => command.id === "practice-collect")?.effect;
      return quantity(effect?.kind === "set" && effect.target && "inline" in effect.target ? effect.target.inline.frontM : undefined);
    }
    if (step === "end-speed") return quantity(middle?.endVel, "m/s");
    if (step === "translation") return quantity(middle?.tolerance?.transM);
    if (step === "rotation") return quantity(middle?.tolerance?.rotRad, "rad");
  }
  if (lesson === "editor-tools" && step === "expression") return quantity(path.maxV, "m/s");
  return undefined;
}

/** History supplies entered values for saves without quantity receipts. */
export function completedQuantities(lesson: Lesson, checkpoints: Record<string, string>, raw: QuantityEvidence | undefined,
  workspace?: PracticeWorkspace, starts: StepStart[] = []): QuantityEvidence {
  const result: QuantityEvidence = {};
  for (const [index, step] of lesson.steps.entries()) {
    if (checkpoints[step.id] !== "passed" || step.action.kind !== "type" || !step.action.quantity) continue;
    const entered = starts.find((start) => start.id === lesson.steps[index + 1]?.id)?.snapshot.workspace ?? workspace;
    const value = raw?.[step.id] ?? (entered && readEnteredQuantity(lesson.id, step.id, entered));
    if (value && typeof value.unit === "string" && Number.isFinite(value.value)
      && instructedQuantities(step).some((target) => matchesPracticeQuantity(value, target))) result[step.id] = canonicalQuantity(value);
  }
  return result;
}
