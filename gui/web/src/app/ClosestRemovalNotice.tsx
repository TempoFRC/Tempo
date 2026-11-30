// the notice a load shows when it took closest spot items out of the saved
// project (workspace/closestRemoval.ts): what was taken out, by auto, path
// and spot set, and the step that leads each group a closest spot step led,
// until it is dismissed.
import { useMemo } from "react";
import { Button } from "../components/Button";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { buildNamedCommandLookup } from "../features/bindings/commandLookup";
import { KIND_LABEL } from "../features/autos/stepDescribe";
import { fmtSeconds } from "../features/autos/labels";
import { useProjectStore } from "../workspace/projectStore";
import {
  closestRemovalNotice, dismissClosestRemovals, leaderKind, useClosestRemovalStore, type LeaderName,
} from "../workspace/closestRemoval";
import "../components/layout/toast.css";

export function ClosestRemovalNotice() {
  const removals = useClosestRemovalStore((state) => state.removals);
  const paths = useProjectStore((state) => state.paths);
  const autos = useProjectStore((state) => state.autos);
  const bindingCommands = useBindingsStore((state) => state.bindings.commands);
  const leaderName = useMemo((): LeaderName => {
    const commands = buildNamedCommandLookup(bindingCommands).byId;
    // a step's header words, "Drive Score Left", or its kind when what it names is gone.
    return (leader) => {
      const ref = leader.ref ?? "";
      const named = leader.kind === "composer" ? paths[ref]?.name
        : leader.kind === "command" ? commands[ref]?.label
        : leader.kind === "setlist" ? autos[ref]?.name
        : leader.kind === "wait" && leader.seconds != null ? fmtSeconds(leader.seconds)
        : undefined;
      return named == null || !(leader.kind in KIND_LABEL)
        ? leaderKind(leader) : `${KIND_LABEL[leader.kind as keyof typeof KIND_LABEL]} ${named}`;
    };
  }, [paths, autos, bindingCommands]);
  const text = closestRemovalNotice(removals, leaderName);
  if (!text) return null;
  return <div className="tempo-toast tempo-toast--wide closest-removal-notice" role="status" aria-label="Closest spot items removed">
    <p className="tempo-toast__text">{text}</p>
    <div className="tempo-toast__actions"><Button size="sm" variant="ghost" onClick={dismissClosestRemovals}>Dismiss</Button></div>
  </div>;
}
