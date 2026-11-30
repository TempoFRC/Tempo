// the editor's names for what teams build, each in two forms: `code`, the name
// the generated Composer and Setlist code uses, in readable words, and
// `simple`, a plain description of what it does. App Settings > General >
// Simple names picks one for every screen, message and lesson at once; the
// generated code is the same either way. A concept whose plain name already
// is its code name, such as Wait or Speed zone, is not listed.
import { useSettingsStore } from "../features/settings/settingsStore";

export interface Name {
  /** the plain words, shown with Simple names on. */
  readonly simple: string;
  /** the code's name in readable words, shown with Simple names off. */
  readonly code: string;
  /** The Java API term this name represents in generated code. */
  readonly term: string;
}

export const NAMES = {
  "group.sequence": { simple: "One after another", code: "Sequence", term: "Setlist.sequence" },
  "group.parallel": { simple: "At the same time", code: "Parallel", term: "Setlist.parallel" },
  "group.race": { simple: "Until the first finishes", code: "Race", term: "Setlist.race" },
  "group.deadline": { simple: "Until the leader finishes", code: "Deadline", term: "Setlist.deadline" },

  "check.step": { simple: "Check", code: "When", term: "Setlist.when" },
  "check.if": { simple: "If", code: "When", term: "Setlist.when" },
  "check.test": { simple: "If", code: "Condition", term: "when(condition, step)" },
  "check.yes": { simple: "Yes", code: "Then", term: "when(condition, step)" },
  "check.no": { simple: "No", code: "Otherwise", term: "Setlist.otherwise" },

  "end.until": { simple: "Until", code: "End when", term: "endWhen" },
  "end.limit": { simple: "Time limit", code: "Give up after", term: "giveUpAfter" },
  "end.fallback": { simple: "If it fails", code: "Run on failure", term: "runOnFailure" },

  "at.progress": { simple: "Part of the way here", code: "Progress", term: "Condition.progress" },

  "arrival.through": { simple: "Keep moving", code: "Through", term: "Arrival.through" },
  "arrival.pause": { simple: "Stop and wait", code: "Pause", term: "Arrival.pause" },
  "arrival.finish": { simple: "Finish moving", code: "End velocity", term: "TrajectoryConstraints end velocity" },
  "arrival.passing": { simple: "Passing speed", code: "Through fraction", term: "Arrival.through(fraction)" },
  "arrival.tolerance": { simple: "Tolerance", code: "Arrive within", term: "arriveWithin" },

  "heading.any": { simple: "Any", code: "Any heading", term: "to(x, y) with no heading" },
  "heading.face": { simple: "Face point", code: "Aim target", term: "aimTarget(Translation2d)" },
  "heading.facing": { simple: "Facing", code: "Aim target", term: "aimTarget(Translation2d)" },

  "zone.keepIn": { simple: "Keep-in", code: "Stay within", term: "stayWithin" },

  "shape.bias": { simple: "Passing direction", code: "Bias", term: "Bias.toward" },
} as const satisfies Record<string, Name>;

export type NameKey = keyof typeof NAMES;

/** `key`'s name in the form `simple` picks. */
export function nameIn(key: NameKey, simple: boolean): string {
  return simple ? NAMES[key].simple : NAMES[key].code;
}

/** `key`'s name as the editor shows it now, for code outside React such as messages. */
export function nameOf(key: NameKey): string {
  return nameIn(key, useSettingsStore.getState().simpleNames);
}

/** a reader of names that rerenders its component when Simple names changes. */
export function useNames(): (key: NameKey) => string {
  const simple = useSettingsStore((s) => s.simpleNames);
  return (key) => nameIn(key, simple);
}

const TOKEN = /\{([a-zA-Z]+\.[a-zA-Z]+)(:lower)?\}/g;

/** `text` with each `{key}` replaced by that name, or `{key:lower}` by it in lower case,
 *  as lesson and message text is written. An unknown key stays as written. */
export function withNames(text: string, simple: boolean): string {
  return text.replace(TOKEN, (whole, key: string, lower?: string) => {
    if (!(key in NAMES)) return whole;
    const name = nameIn(key as NameKey, simple);
    return lower ? name.toLowerCase() : name;
  });
}
