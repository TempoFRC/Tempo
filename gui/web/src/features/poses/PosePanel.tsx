// the Waypoints screen's Properties tab, top to bottom: search over the list of
// saved waypoints and landmarks, grouped by kind and sorted by name; the
// selected entry's head with Duplicate; its fields; the paths that use it;
// and Delete pinned to the bottom.
import { useEffect, useMemo, useRef, type KeyboardEvent } from "react";
import { navigate } from "../../app/router";
import { useMeasurements } from "../../units/useMeasurements";
import { usePoseStore, sortedPoses, autoUsesOfPose, usesOfPose, type NamedPose } from "./poseStore";
import { usePoseEditorStore } from "./poseEditorStore";
import { kindLabel } from "./poseKind";
import { poseConstantName } from "./PoseCodeMode";
import { WaypointNameField } from "./WaypointNameField";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { poseReferenceCount } from "../paths/pathEditorStore";
import { SearchInput } from "../../components/form/SearchInput";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { NumberField } from "../../components/form/NumberField";
import { UnitLengthField } from "../../components/form/UnitLengthField";
import { InfoHint } from "../../components/InfoHint";
import { Button } from "../../components/Button";
import { IconButton } from "../../components/IconButton";
import { Icon } from "../../components/Icon";
import { commandIn } from "../keybinds/keybindStore";
import type { Lang } from "../../planner/types";
import { useNames } from "../../vocabulary/names";

/** the row a list key lands on from `current` among `count` rows, or null for a key the list ignores. */
export function poseListTarget(command: string | null, current: number, count: number): number | null {
  if (count === 0 || current < 0) return null;
  switch (command) {
    case "poseList.next": return Math.min(count - 1, current + 1);
    case "poseList.previous": return Math.max(0, current - 1);
    case "poseList.first": return 0;
    case "poseList.last": return count - 1;
    default: return null;
  }
}

/** the entries the list shows for `query`, waypoints first, each group sorted by name. */
export function listedPoses(poses: Record<string, NamedPose>, query: string): { waypoints: NamedPose[]; landmarks: NamedPose[] } {
  const search = query.trim().toLowerCase();
  const shown = sortedPoses(poses).filter((pose) => pose.name.toLowerCase().includes(search));
  return { waypoints: shown.filter((pose) => pose.kind === "waypoint"), landmarks: shown.filter((pose) => pose.kind === "landmark") };
}

/** a waypoint as the path editor numbers it in its list: "Start", then "Waypoint 1", "Waypoint 2". */
function waypointName(index: number): string {
  return index === 0 ? "Start" : `Waypoint ${index}`;
}

/**
 * where `path` uses the entry, in path order: "Start", "Waypoint 2",
 * "Crossing target before Waypoint 3" for a crossing on the way to that
 * waypoint, or "<aim> before Waypoint 2" for an aim on the way there, `aim`
 * being the vocabulary's name for an aim. An aim is the one use a landmark keeps.
 */
export function placesIn(path: PathProject, poseId: string, aim: string): { text: string; aim: boolean }[] {
  return path.waypoints.flatMap((waypoint, index) => [
    ...(waypoint.poseId === poseId ? [{ text: waypointName(index), aim: false }] : []),
    ...(poseReferenceCount({ ...waypoint, poseId: undefined }, poseId) > 0 ? [{ text: `Crossing target before ${waypointName(index)}`, aim: false }] : []),
    ...(path.rotTargets ?? []).filter((target) => target.kind === "aim" && target.poseId === poseId && target.segment === index)
      .map(() => ({ text: `${aim} before ${waypointName(index)}`, aim: true })),
  ]);
}

/** what to press to save a waypoint, behind the empty list's "?". */
export const EMPTY_POSES_HINT = "Use Add waypoint above the field to save a spot paths can reuse.";

const KINDS = [{ value: "waypoint", label: "Waypoint" }, { value: "landmark", label: "Landmark" }];

export function PosePanel({ query, onQueryChange, lang }: { query: string; onQueryChange: (query: string) => void; lang: Lang }) {
  const poses = usePoseStore((s) => s.poses);
  const selectedId = usePoseEditorStore((s) => s.selectedId);
  const pose = selectedId ? poses[selectedId] ?? null : null;
  const count = Object.keys(poses).length;
  return (
    <div className="pose-panel" data-testid="pose-panel">
      <PoseList query={query} onQueryChange={onQueryChange} />
      {/* an empty library is named once, in the list. */}
      {pose ? <PoseDetails key={pose.id} pose={pose} lang={lang} />
        : count > 0 && <p className="pose-panel__none">No waypoint selected.</p>}
    </div>
  );
}

function PoseList({ query, onQueryChange }: { query: string; onQueryChange: (query: string) => void }) {
  const measure = useMeasurements();
  const listRef = useRef<HTMLDivElement>(null);
  const poses = usePoseStore((s) => s.poses);
  const selectedId = usePoseEditorStore((s) => s.selectedId);
  const hoverId = usePoseEditorStore((s) => s.hoverId);
  const view = usePoseEditorStore.getState();
  const groups = useMemo(() => listedPoses(poses, query), [poses, query]);
  const list = [...groups.waypoints, ...groups.landmarks];
  // one row takes Tab: the selected one, else the first.
  const focusable = list.some((pose) => pose.id === selectedId) ? selectedId : list[0]?.id;
  const precision = measure.preferences.units === "in" ? 1 : 2;
  useEffect(() => {
    listRef.current?.querySelector<HTMLElement>('[aria-selected="true"]')?.scrollIntoView?.({ block: "nearest" });
  }, [selectedId, query]);

  // the list keys on a focused row walk the list across both groups, and
  // selection follows focus. A key the list takes goes no further, so it nudges nothing.
  const walk = (event: KeyboardEvent<HTMLDivElement>) => {
    const row = event.target;
    if (!(row instanceof HTMLElement) || row.getAttribute("role") !== "option") return;
    const current = list.findIndex((pose) => pose.id === row.dataset.poseId);
    const next = poseListTarget(commandIn(event.nativeEvent, "poseRows"), current, list.length);
    if (next == null) return;
    event.preventDefault();
    event.stopPropagation();
    view.select(list[next].id);
    listRef.current?.querySelector<HTMLElement>(`[data-pose-id="${list[next].id}"]`)?.focus();
  };

  const group = (title: string, entries: NamedPose[]) => entries.length > 0 && <div role="group" aria-label={title} className="pose-panel__group">
    <p className="pose-panel__group-head" aria-hidden="true"><span>{title}</span><span className="pose-panel__mono">{entries.length}</span></p>
    {entries.map((pose) => <div key={pose.id} role="option" aria-selected={pose.id === selectedId} aria-label={`${kindLabel(pose)} ${pose.name}`}
      data-pose-id={pose.id} data-testid={`pose-${pose.id}`} tabIndex={pose.id === focusable ? 0 : -1}
      className="pose-panel__row" data-hot={pose.id === hoverId || undefined}
      onClick={() => view.select(pose.id)} onMouseEnter={() => view.setHover(pose.id)} onMouseLeave={() => view.setHover(null)}
      onKeyDown={(event) => { if (event.key === "Enter" || event.key === " ") { event.preventDefault(); view.select(pose.id); } }}>
      <Icon name={pose.kind === "landmark" ? "landmark" : "saved-waypoint"} size={16} className={`pose-panel__icon pose-panel__icon--${pose.kind}`} />
      <span className="pose-panel__name">{pose.name}</span>
      <span className="pose-panel__mono pose-panel__xy">{measure.value(pose.x, "m", precision)}, {measure.value(pose.y, "m", precision)}</span>
    </div>)}
  </div>;

  return (
    <div className="pose-panel__list-block">
      <SearchInput aria-label="Search waypoints" placeholder="Search waypoints" value={query} onChange={onQueryChange} width={1200} />
      <div ref={listRef} role="listbox" aria-label="Saved waypoints" data-testid="pose-list" className="pose-panel__list" onKeyDown={walk}>
        {group("Waypoints", groups.waypoints)}
        {group("Landmarks", groups.landmarks)}
        {list.length === 0 && <p className="pose-panel__empty">{query.trim() ? `No matches for "${query.trim()}".` : <>No saved waypoints yet<InfoHint text={EMPTY_POSES_HINT} /></>}</p>}
      </div>
    </div>
  );
}

function PoseDetails({ pose, lang }: { pose: NamedPose; lang: Lang }) {
  const measure = useMeasurements();
  const units = useSettingsStore((s) => s.units);
  const poses = usePoseStore((s) => s.poses);
  const paths = useProjectStore((s) => s.paths);
  const store = usePoseStore.getState();
  const landmark = pose.kind === "landmark";
  const name = useNames();
  const uses = usesOfPose(paths, pose.id).flatMap((use) => placesIn(paths[use.id], pose.id, name("heading.face"))
    .map((place) => ({ ...use, place: place.text, aim: place.aim })));
  const autos = useProjectStore((s) => s.autos);
  // an auto's drive-to steps that drive to the waypoint, one entry per step.
  const autoUses = autoUsesOfPose(autos, pose.id).flatMap((use) => Array.from({ length: use.count }, () => use));
  const destinationUses = uses.filter((use) => !use.aim).length + autoUses.length;
  const duplicate = Object.values(poses).some((other) => other.id !== pose.id && other.name === pose.name);
  const codeName = poseConstantName(sortedPoses(poses), pose.id, lang);
  const lengthUnit = measure.unit("m"), angleUnit = measure.unit("rad");
  const remove = () => { store.deletePose(pose.id); usePoseEditorStore.getState().select(null); };
  return (<>
    <div className="pose-panel__head">
      <div className="pose-panel__title">
        <span className="pose-panel__kind">{landmark ? "Saved landmark" : "Saved waypoint"}</span>
        <h2 className="pose-panel__heading">{pose.name}</h2>
      </div>
      <IconButton size="sm" variant="ghost" aria-label="Duplicate" title="Duplicate" onClick={() => {
        const copy = usePoseStore.getState().duplicatePose(pose.id);
        if (copy) usePoseEditorStore.getState().select(copy.id);
      }}><Icon name="duplicate" size={16} /></IconButton>
    </div>
    <div className="pose-panel__fields" data-testid="pose-fields">
      <div className="pose-panel__field" data-row="name">
        <span>Name</span>
        <span className="pose-panel__control"><WaypointNameField pose={pose} ariaLabel={`${landmark ? "landmark" : "waypoint"} name`} duplicate={duplicate} /></span>
      </div>
      <div className="pose-panel__field" data-row="code-name">
        <span className="pose-panel__label">Code name<InfoHint text="Generated code names the constant after the name." /></span>
        <code className="pose-panel__code-name" aria-label="Code name">{codeName}</code>
      </div>
      <div className="pose-panel__field" data-row="kind">
        <span>Kind</span>
        <SegmentedControl size="sm" ariaLabel="Kind" value={pose.kind}
          options={KINDS.map((kind) => kind.value === "landmark" && !landmark && destinationUses > 0
            ? { ...kind, hint: "Paths and autos using it as a waypoint keep its position and heading and stop following it." } : kind)}
          onChange={(kind) => store.setPoseKind(pose.id, kind as NamedPose["kind"])} />
      </div>
      <div className="pose-panel__field" data-row="x">
        <span>X ({lengthUnit})</span>
        <span className="pose-panel__control"><UnitLengthField valueM={pose.x} unit={units} ariaLabel="pose x" style={{ margin: 0, width: "100%" }}
          onChangeM={(x) => store.updatePose(pose.id, { x })} /></span>
      </div>
      <div className="pose-panel__field" data-row="y">
        <span>Y ({lengthUnit})</span>
        <span className="pose-panel__control"><UnitLengthField valueM={pose.y} unit={units} ariaLabel="pose y" style={{ margin: 0, width: "100%" }}
          onChangeM={(y) => store.updatePose(pose.id, { y })} /></span>
      </div>
      {pose.kind === "waypoint" && <div className="pose-panel__field" data-row="heading" data-testid="pose-heading">
        <span>Heading ({angleUnit})</span>
        <span className="pose-panel__control"><NumberField value={pose.headingRad} step={1} detent={45} si="rad" width={148} ariaLabel="pose heading"
          onChange={(headingRad) => store.updatePose(pose.id, { headingRad })} /></span>
      </div>}
      {duplicate && <p role="status" className="pose-panel__warning">{landmark ? "Another saved point uses this name." : "Another waypoint uses this name."}</p>}
    </div>
    <div className="pose-panel__uses" data-testid="pose-uses">
      <p className="pose-panel__group-head"><span>Used in</span><span className="pose-panel__mono">{uses.length + autoUses.length}</span></p>
      {uses.length + autoUses.length === 0 ? <p className="pose-panel__empty">Not used by any paths.</p>
        : <ul className="pose-panel__use-list">{uses.map((use, index) => <li key={`${use.id}:${index}`}>
          <button type="button" className="pose-panel__use" aria-label={`Open path ${use.name}`} onClick={() => navigate({ view: "path", id: use.id })}>
            <span className="pose-panel__use-name">{use.name}</span><span className="pose-panel__use-place">{use.place}</span>
          </button>
        </li>)}{autoUses.map((use, index) => <li key={`auto:${use.id}:${index}`}>
          <button type="button" className="pose-panel__use" aria-label={`Open auto ${use.name}`} onClick={() => navigate({ view: "auto", id: use.id })}>
            <span className="pose-panel__use-name">{use.name}</span><span className="pose-panel__use-place">Drive to target</span>
          </button>
        </li>)}</ul>}
    </div>
    <div className="pose-panel__foot">
      <Button size="sm" variant="danger" aria-label={`Delete ${pose.name}`} title="Delete. Paths and autos using it keep its coordinates and rotation."
        onClick={remove}>Delete</Button>
    </div>
  </>);
}
