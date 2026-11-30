import { useState } from "react";
import { Field } from "../../components/form/Field";
import { usePoseStore, type NamedPose } from "./poseStore";

/** the draft retains spaces while the shared name is normalized for references. */
export function WaypointNameField({ pose, label, ariaLabel, duplicate = false }: {
  pose: NamedPose; label?: string; ariaLabel: string; duplicate?: boolean;
}) {
  const [draft, setDraft] = useState<string | null>(null);
  return <Field label={label} layout="stack" value={draft ?? pose.name} bad={duplicate}
    style={{ margin: 0, flex: 1, minWidth: 0 }} placeholder={pose.kind === "landmark" ? "Name this landmark" : "Name this waypoint"}
    onChange={(name) => { setDraft(name); usePoseStore.getState().renamePose(pose.id, name); }}
    inputProps={{ "aria-label": ariaLabel, onBlur: () => setDraft(null),
      onKeyDown: (event) => { if (event.key === "Enter") event.currentTarget.blur(); },
    }} />;
}
