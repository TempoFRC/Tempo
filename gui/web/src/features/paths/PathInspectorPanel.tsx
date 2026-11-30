// the selected waypoint's settings, with its blocking issues first under Needs attention.
import { useId, type SyntheticEvent } from "react";
import { useEditorStore } from "./pathEditorStore";
import { WaypointInspector } from "./WaypointInspector";
import { DRAFT_HOLD } from "../../code/useCodeBuffer";
import type { PathIssue } from "./pathIssues";

export function pathInspectorTitle(selected: number | null): string {
  return selected == null ? "Waypoint" : selected === 0 ? "Start pose" : `Waypoint ${selected}`;
}

/**
 * the selected waypoint's settings. While the Code view's draft does not
 * parse they are disabled with the reason; through the debounce before each
 * parse they take no events but keep their look.
 */
export function PathInspectorPanel({ issues }: { issues: readonly PathIssue[] }) {
  const selected = useEditorStore((s) => s.selected);
  const exists = useEditorStore((s) => selected != null && s.waypoints[selected] != null);
  const codeInvalid = useEditorStore((s) => s.codeInvalid);
  const holdId = useId();
  if (selected == null || !exists) return <p className="path-properties__empty">Select a waypoint to edit it.</p>;
  const own = issues.filter((i) => i.waypoint === selected && !i.soft);
  // a field or menu opened before the code broke still fires its events; they
  // stop here so they cannot replace the code text.
  const guard = (event: SyntheticEvent) => {
    if (!useEditorStore.getState().codeBlocked) return;
    event.preventDefault();
    event.stopPropagation();
  };
  return (
    <>
      <fieldset className="path-inspector__settings" aria-label={pathInspectorTitle(selected)} disabled={codeInvalid}
        title={codeInvalid ? DRAFT_HOLD.edit : undefined} aria-describedby={codeInvalid ? holdId : undefined}
        onClickCapture={guard} onChangeCapture={guard} onBlurCapture={guard}
        onKeyDownCapture={(event) => { if (event.key !== "Tab" && event.key !== "Escape") guard(event); }}>
        <WaypointInspector index={selected} issues={own} />
      </fieldset>
      {codeInvalid && <span id={holdId} hidden>{DRAFT_HOLD.edit}</span>}
    </>
  );
}
