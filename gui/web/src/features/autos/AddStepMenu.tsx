// the add-step menu over the Steps section: Drive, Drive to, then the Then
// choices (Run command, Run auto), Wait, When, then the four group kinds. Each item adds
// its step where insertStep places it, selects it and moves focus into its
// first control. The footer says where that is. Up, Down, Home and End walk
// the items; Escape, Tab or a press outside closes the menu and gives the
// opener its focus back.
import { useEffect, useLayoutEffect, useRef, useState, type CSSProperties, type KeyboardEvent, type RefObject } from "react";
import { useAutoEditorStore } from "./autoEditorStore";
import { useGroupLabel } from "./labels";
import { nameOf, useNames } from "../../vocabulary/names";
import { findNode, nodeId, type SetlistGroupType, type SetlistNode } from "./tree";
import { useProjectStore } from "../../workspace/projectStore";
import { selectActivePack, usePackStore } from "../packs/packStore";
import { autoPreviewAlliance, pointInAlliance } from "../../planner/allianceFrame";
import { FIELD } from "../../canvas/field/fieldRender";
import { fieldBounds } from "../../canvas/view/transform";
import "./stepsSection.css";

interface Item {
  readonly key: string;
  readonly label: string;
  readonly description: string;
  readonly title?: string;
  readonly indent?: boolean;
  readonly make: () => SetlistNode;
}

type Entry = Item | { readonly heading: string };

/** what each group kind's item says. */
const GROUP_ITEMS: Record<SetlistGroupType, string> = {
  sequence: "Steps run one after another",
  parallel: "All steps start together",
  race: "Ends when the first step finishes",
  deadline: "Ends when the leader finishes",
};

function entries(groupLabel: (type: SetlistGroupType) => string): Entry[] {
  return [
    { key: "drive", label: "Drive", description: "Follow a path", title: "Adds a Drive step",
      make: () => ({ kind: "composer", id: nodeId(), composerId: "" }) },
    { key: "to", label: "Drive to", description: "Drive to one target from wherever the robot is", title: "Adds a Drive to step",
      make: () => ({ kind: "to", id: nodeId(), ...newTarget() }) },
    { heading: "Then" },
    { key: "command", label: "Run command", description: "A command from the Library", indent: true,
      make: () => ({ kind: "command", id: nodeId(), commandId: "" }) },
    { key: "auto", label: "Run auto", description: "Runs that auto's steps in place", title: "An auto cannot contain itself.", indent: true,
      make: () => ({ kind: "setlist", id: nodeId(), setlistId: "" }) },
    { key: "wait", label: "Wait", description: "Pause for a set time",
      make: () => ({ kind: "wait", id: nodeId(), seconds: 1 }) },
    { key: "check", label: nameOf("check.step"), description: "Check a sensor or the match time, then branch",
      make: () => ({ kind: "check", id: nodeId(), condition: { kind: "sensor", sensorId: "" }, yes: null, no: null }) },
    { heading: "Group" },
    ...(["sequence", "parallel", "race", "deadline"] as const).map((type): Item => ({
      key: type, label: groupLabel(type), description: GROUP_ITEMS[type], indent: true,
      make: () => ({ kind: "group", id: nodeId(), type, children: [] }),
    })),
  ];
}

/**
 * where a new drive-to step's target starts: a meter past where the selected
 * step, else the auto, leaves the robot, toward the middle of the field, or
 * the middle of the field where the preview has no pose. The target is stored
 * as it is authored, in the blue alliance's frame.
 */
export function newTarget(): { x: number; y: number } {
  const store = useAutoEditorStore.getState();
  const pack = selectActivePack(usePackStore.getState());
  const fieldLen = pack?.fieldLen ?? FIELD.L, fieldWid = pack?.fieldWid ?? FIELD.W;
  const bounds = fieldBounds(fieldLen, fieldWid, pack?.origin);
  const middle = { x: (bounds.minX + bounds.maxX) / 2, y: (bounds.minY + bounds.maxY) / 2 };
  const root = store.auto?.root;
  if (!root) return middle;
  const { autos, paths } = useProjectStore.getState();
  const alliance = autoPreviewAlliance(root, { pathById: (id) => paths[id], setlistRoot: (id) => autos[id]?.root });
  const selected = store.selectedNodeId ? findNode(root as SetlistNode, store.selectedNodeId) : null;
  const bar = selected && selected.kind !== "group" && selected.kind !== "check"
    ? store.timeline.drives.filter((drive) => drive.stepId === selected.id).at(-1) : undefined;
  const pose = store.timeline.poseAt(bar ? bar.endS : store.timeline.totalS);
  if (!pose) return middle;
  const away = Math.atan2(middle.y - pose.y, middle.x - pose.x);
  const near = Math.hypot(middle.x - pose.x, middle.y - pose.y) < 1e-6 ? { x: pose.x + 1, y: pose.y }
    : { x: pose.x + Math.cos(away), y: pose.y + Math.sin(away) };
  const at = pointInAlliance(near, alliance, "blue", pack ?? { fieldLen, fieldWid });
  return { x: Math.round(at.x * 100) / 100, y: Math.round(at.y * 100) / 100 };
}

/**
 * where insertStep puts a step added while `selectedId` is selected:
 * "after step 3", "at the end of the selected group", "after the selected
 * Check step", or "at the end of the auto".
 */
export function insertPlace(root: SetlistNode, selectedId: string | null, numberOf: (id: string) => number | undefined): string {
  const selected = selectedId ? findNode(root, selectedId) : null;
  if (!selected || selected.id === root.id) return "at the end of the auto";
  if (selected.kind === "check") return `after the selected ${nameOf("check.step")} step`;
  if (selected.kind === "group") return "at the end of the selected group";
  const number = numberOf(selected.id);
  return number ? `after step ${number}` : "after the selected step";
}

/** adds `node` where insertStep places it next to the selection, and opens it. */
export function addStep(node: SetlistNode): void {
  const store = useAutoEditorStore.getState();
  const id = store.insertStep(node, store.selectedNodeId);
  if (id) store.openNewStep(id);
}

/**
 * the menu. `onPick` adds the chosen step somewhere other than where
 * insertStep places it, as a connector's add button does; `place` says where.
 */
export function AddStepMenu({ place: where, opener, onClose, onPick = addStep }: {
  place: string; opener: RefObject<HTMLElement>; onClose: (refocus: boolean) => void; onPick?: (node: SetlistNode) => void;
}) {
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const menu = useRef<HTMLDivElement>(null);
  // the Steps section scrolls, so the menu stands on the page, opening upward from the opener's top right.
  const [place, setPlace] = useState<CSSProperties>({ visibility: "hidden" });
  useLayoutEffect(() => {
    const anchor = opener.current?.getBoundingClientRect();
    if (anchor) setPlace({ right: Math.max(8, window.innerWidth - anchor.right), bottom: Math.max(8, window.innerHeight - anchor.top + 4) });
  }, [opener]);
  // When reads its label from the editor's names, so Simple names renames it.
  useNames();
  const groupLabel = useGroupLabel();

  useEffect(() => {
    menu.current?.querySelector<HTMLElement>('[role="menuitem"]:not(:disabled)')?.focus({ preventScroll: true });
    // the window's capture phase hears Escape before any other listener does.
    const onKey = (event: globalThis.KeyboardEvent) => {
      if (event.key !== "Escape") return;
      event.preventDefault();
      event.stopPropagation();
      onClose(menu.current?.contains(document.activeElement) ?? false);
    };
    const onPointerDown = (event: PointerEvent) => {
      if (event.target instanceof Node && (menu.current?.contains(event.target) || opener.current?.contains(event.target))) return;
      onClose(false);
    };
    window.addEventListener("keydown", onKey, true);
    document.addEventListener("pointerdown", onPointerDown, true);
    return () => {
      window.removeEventListener("keydown", onKey, true);
      document.removeEventListener("pointerdown", onPointerDown, true);
    };
  }, [onClose, opener]);

  const walk = (event: KeyboardEvent<HTMLDivElement>) => {
    const items = [...menu.current?.querySelectorAll<HTMLElement>('[role="menuitem"]:not(:disabled)') ?? []];
    const at = items.indexOf(document.activeElement as HTMLElement);
    let next: number;
    switch (event.key) {
      case "ArrowDown": next = (at + 1) % items.length; break;
      case "ArrowUp": next = (at <= 0 ? items.length : at) - 1; break;
      case "Home": next = 0; break;
      case "End": next = items.length - 1; break;
      case "Tab": event.preventDefault(); onClose(true); return;
      default: return;
    }
    event.preventDefault();
    items[next]?.focus();
  };

  return (
    <div ref={menu} className="add-menu" role="menu" aria-label="Add a step" data-step-kinds onKeyDown={walk} style={place}>
      {entries(groupLabel).map((entry) => "heading" in entry
        ? <span key={entry.heading} className="add-menu__heading" role="presentation">{entry.heading}</span>
        : <button key={entry.key} type="button" role="menuitem" tabIndex={-1} className="add-menu__item" data-kind={entry.key}
          data-indent={entry.indent || undefined} disabled={codeInvalid} title={entry.title ?? entry.description}
          onClick={() => { onClose(false); onPick(entry.make()); }}>
          <span className="add-menu__label">{entry.label}</span>
          <span className="add-menu__description">{entry.description}</span>
        </button>)}
      <span className="add-menu__place" data-testid="add-place">{`Adds ${where}`}</span>
    </div>
  );
}
