// The Code screen's "Commands & sensors" entry: what robot code marks for
// Library and the commands Tempo's autos use, with the event that needs
// attention: setting up the annotation processor, adding what Library lacks,
// or marking a command Tempo's autos use.
import type { Lang } from "../../planner/types";
import { plural } from "../../vocabulary/text";
import { addLabel, foundLine } from "../bindings/foundInCode";
import type { BindingsState, CodeFile } from "./codeFiles";

const fileName = (path: string) => path.split(/[\\/]/).at(-1) ?? path;

export function bindingsFile(lang: Lang, bindings: BindingsState): CodeFile {
  const commands = bindings.found.filter((entry) => entry.kind === "command").length;
  const sensors = bindings.found.length - commands;
  const fresh = bindings.found.filter((entry) => !entry.inLibrary && !entry.unusable);
  const spotted = fresh.filter((entry) => entry.spotted);
  const base: CodeFile = {
    id: "bindings", group: "reads", name: "Commands & sensors", dir: "", what: `Feeds Library · ${plural(commands, "command")}, ${plural(sensors, "sensor")}`,
    chip: { text: "Up to date", tone: "success" }, needs: false, changes: 0, card: null, whole: false, place: false,
    before: null, after: null, language: lang,
  };
  const addSpotted = spotted.length ? [{ id: "add-library" as const, label: spotted.length === 1 ? `Add ${spotted[0].name} to Library` : addLabel(spotted.length),
    title: spotted.length === 1 ? `Library gets a ${spotted[0].name} command that points at this ${spotted[0].call ? "method" : "field"}` : undefined }] : [];
  const anyway = spotted.length ? [{ key: "Found anyway:", text: `${spotted.map((entry) => entry.name).join(", ")}, used in Tempo's autos but not in Library.` }] : [];
  if (bindings.state === "reading") return { ...base, chip: { text: "Reading", tone: "muted" } };
  if (bindings.setup) {
    if (bindings.processor === "tempo" || bindings.processor === "present") {
      // the processor lists nothing until something is marked, so marking comes before building.
      if (bindings.markable[0] && !spotted.length) return markCard(base, bindings.markable[0]);
      return { ...base, chip: { text: "Build needed", tone: "accent" }, card: { tone: "accent", icon: "warning", title: "Build the project to list marked commands",
        lines: [{ text: "The annotation processor is in build.gradle. Tempo reads its list after a build with something marked." }, ...anyway],
        actions: [...addSpotted, { id: "rescan", label: "Rescan" }] } };
    }
    return { ...base, chip: { text: "Needs setup", tone: "accent" }, card: { tone: "accent", icon: "warning",
      title: "Set up the annotation processor to find marked commands",
      lines: [{ text: bindings.processor === "missing"
        ? "Without it, Java projects can't list what you mark with @TempoCommand and @TempoSensor. Tempo can add it to build.gradle for you."
        : "Without it, Java projects can't list what you mark with @TempoCommand and @TempoSensor." }, ...anyway],
      actions: [...bindings.processor === "missing" ? [{ id: "show-gradle" as const, label: "Set it up", primary: true, title: "Shows the 2 lines Tempo adds to build.gradle" }]
        : [{ id: "setup-docs" as const, label: "Setup guide", primary: true }], ...addSpotted] } };
  }
  if (bindings.state === "error") {
    return { ...base, chip: { text: "Can't read", tone: "danger" }, card: { tone: "danger", icon: "error", title: "Tempo can't read the robot project",
      lines: [...bindings.problems.map((text) => ({ text })), ...anyway], actions: [...addSpotted, { id: "rescan", label: "Rescan" }] } };
  }
  if (fresh.length) {
    return { ...base, chip: { text: `${fresh.length} new`, tone: "info" }, card: { tone: "info", icon: "info",
      title: `${fresh.length} found that Library doesn't have yet`,
      lines: fresh.map((entry) => ({ text: foundLine(entry, lang) })),
      actions: [{ id: "add-library", primary: true, label: addLabel(fresh.length) }, { id: "rescan", label: "Rescan" }] } };
  }
  return bindings.markable[0] ? markCard(base, bindings.markable[0]) : base;
}

/** the offer to mark a command Tempo's autos use. */
function markCard(base: CodeFile, mark: BindingsState["markable"][number]): CodeFile {
  return { ...base, card: { tone: "info", icon: "info", title: `Mark ${mark.name} so a rename can't break your autos?`,
    lines: [{ text: `Tempo adds @TempoCommand to the ${mark.name} ${mark.call ? "method" : "field"} in ${fileName(mark.file)}. Renaming or deleting it then fails the build instead of breaking an auto.` }],
    actions: [{ id: "mark-command", label: `Mark ${mark.name}`, primary: true, name: mark.name, title: "Adds the annotation and keeps a backup of the file" },
      { id: "dismiss-mark", label: "Not now", name: mark.name }] } };
}
