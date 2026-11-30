// the tool bar floating at the top of the path field: Select and the tools
// that each place one item at a click, then Undo and Redo. A placing tool
// returns to Select after its click unless Shift was held (CanvasStage).
import { useId } from "react";
import { useHeaderHistory } from "../../app/editorDocuments";
import { Icon } from "../../components/Icon";
import type { IconName } from "../../icons";
import { keyLabel, useKeybindStore, withKey } from "../keybinds/keybindStore";
import { useRobotStore } from "../robot/robotStore";
import { useNames } from "../../vocabulary/names";
import { PATH_DOCUMENT } from "./pathDocument";
import { useEditorStore, type PathTool } from "./pathEditorStore";
import "../../canvas/view/fieldFloat.css";
import "./pathToolbar.css";

interface ToolSpec { tool: PathTool; label: string; icon: IconName; key?: string; holonomic?: boolean }

/** the tools in bar order. Rotation tools only show for a drivetrain that turns apart from its travel. */
export const PATH_TOOLS: readonly ToolSpec[] = [
  { tool: "select", label: "Select", icon: "select", key: "paths.toolSelect" },
  { tool: "waypoint", label: "Waypoint", icon: "waypoint-add", key: "paths.toolWaypoint" },
  { tool: "avoid", label: "Avoid zone", icon: "avoid" },
  // the keep-in tool takes its name from the vocabulary, as the zone does everywhere.
  { tool: "keepIn", label: "", icon: "keep-in" },
  { tool: "speed", label: "Speed zone", icon: "speed" },
  { tool: "crossing", label: "Terrain crossing", icon: "crossing" },
  { tool: "aim", label: "Aim point", icon: "crosshair", holonomic: true },
  { tool: "rotation", label: "Rotation target", icon: "rotation", holonomic: true },
  { tool: "lock", label: "Rotation lock / key", icon: "lock", holonomic: true },
  { tool: "extension", label: "Extension", icon: "extension" },
];

export function PathToolbar() {
  const tool = useEditorStore((s) => s.tool);
  const codeBlocked = useEditorStore((s) => s.codeBlocked);
  const empty = useEditorStore((s) => s.waypoints.length < 2);
  const differential = useRobotStore((s) => s.config.drivetrainType === "differential");
  const overrides = useKeybindStore((s) => s.overrides);
  const history = useHeaderHistory(PATH_DOCUMENT);
  const vocab = useNames();
  const holdId = useId();
  const tools = PATH_TOOLS.filter((spec) => !(differential && spec.holonomic));
  return (
    <div className="field-float path-toolbar" role="toolbar" aria-label="Path tools">
      {tools.map((spec) => {
        const key = spec.key ? keyLabel(spec.key, overrides) : "";
        const label = spec.tool === "keepIn" ? `${vocab("zone.keepIn")} zone` : spec.label;
        const name = key ? `${label} (${key})` : label;
        const pressed = tool === spec.tool;
        // a tool that places an item on a leg needs a planned leg to place it on.
        const needsLeg = spec.tool !== "select" && spec.tool !== "waypoint" && spec.tool !== "avoid";
        return <button key={spec.tool} type="button" className="field-float__button" aria-label={name} title={name}
          aria-pressed={pressed} data-tool={spec.tool} disabled={spec.tool !== "select" && (codeBlocked || (needsLeg && empty))}
          onClick={() => useEditorStore.getState().setTool(spec.tool)}>
          <Icon name={spec.icon} />
        </button>;
      })}
      <span className="field-float__separator" aria-hidden="true" />
      <button type="button" className="field-float__button" aria-label="undo" title={history.historyHold?.undo ?? withKey("Undo", "undo", overrides)}
        aria-describedby={history.historyHold ? `${holdId}-undo` : undefined}
        disabled={!history.canUndo || history.historyHold != null} onClick={history.onUndo}><Icon name="undo" /></button>
      <button type="button" className="field-float__button" aria-label="redo" title={history.historyHold?.redo ?? withKey("Redo", "redo", overrides)}
        aria-describedby={history.historyHold ? `${holdId}-redo` : undefined}
        disabled={!history.canRedo || history.historyHold != null} onClick={history.onRedo}><Icon name="redo" /></button>
      {history.historyHold && <>
        <span id={`${holdId}-undo`} hidden>{history.historyHold.undo}</span>
        <span id={`${holdId}-redo`} hidden>{history.historyHold.redo}</span>
      </>}
    </div>
  );
}
