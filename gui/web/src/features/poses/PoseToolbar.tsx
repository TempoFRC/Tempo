// the tool bar floating at the top of the Waypoints field, in the path tool
// bar's place and look: Select and the tools that place a waypoint or a
// landmark at a click, Show uses, then Undo and Redo. A placing tool returns
// to Select after its click unless Shift was held (PoseCanvas).
import { Icon } from "../../components/Icon";
import type { IconName } from "../../icons";
import { useKeybindStore, withKey } from "../keybinds/keybindStore";
import { usePoseEditorStore, type PoseTool } from "./poseEditorStore";
import { redoPose, undoPose, usePoseHistoryStore } from "./poseHistory";
import "../../canvas/view/fieldFloat.css";
import "../paths/pathToolbar.css";

export const POSE_TOOLS: readonly { tool: PoseTool; label: string; icon: IconName }[] = [
  { tool: "select", label: "Select", icon: "select" },
  { tool: "waypoint", label: "Add waypoint", icon: "waypoint-add" },
  { tool: "landmark", label: "Add landmark", icon: "landmark" },
];

export function PoseToolbar() {
  const tool = usePoseEditorStore((s) => s.tool);
  const showUses = usePoseEditorStore((s) => s.showUses);
  const canUndo = usePoseHistoryStore((s) => s.past.length > 0);
  const canRedo = usePoseHistoryStore((s) => s.future.length > 0);
  const overrides = useKeybindStore((s) => s.overrides);
  const view = usePoseEditorStore.getState();
  return (
    <div className="field-float path-toolbar" role="toolbar" aria-label="Waypoint tools">
      {POSE_TOOLS.map((spec) => <button key={spec.tool} type="button" className="field-float__button" aria-label={spec.label}
        title={spec.label} aria-pressed={tool === spec.tool} data-tool={spec.tool} onClick={() => view.setTool(spec.tool)}>
        <Icon name={spec.icon} />
      </button>)}
      <span className="field-float__separator" aria-hidden="true" />
      <button type="button" className="field-float__button" aria-label="Show uses" title="Show the paths that use the selected waypoint"
        aria-pressed={showUses} onClick={() => view.setShowUses(!showUses)}><Icon name={showUses ? "eye" : "eye-off"} /></button>
      <span className="field-float__separator" aria-hidden="true" />
      <button type="button" className="field-float__button" aria-label="undo" title={withKey("Undo", "undo", overrides)}
        disabled={!canUndo} onClick={undoPose}><Icon name="undo" /></button>
      <button type="button" className="field-float__button" aria-label="redo" title={withKey("Redo", "redo", overrides)}
        disabled={!canRedo} onClick={redoPose}><Icon name="redo" /></button>
    </div>
  );
}
