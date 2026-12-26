import type { IconName } from "../icons";
import type { Screen } from "../features/paths/pathEditorStore";
import { useProjectStore } from "../workspace/projectStore";
import { usePackStore } from "../features/packs/packStore";
import { useRecentDocuments } from "./recentDocuments";
import { libraryView } from "../features/bindings/libraryView";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";

/** a tab of the bottom nav. `nav` is its `data-nav` value, which lessons target. */
export type ScreenTab = "home" | "paths" | "autos" | "poses" | "packs" | "library" | "robot" | "code";

export const SCREEN_TABS: readonly { value: ScreenTab; label: string; icon: IconName }[] = [
  { value: "home", label: "Home", icon: "home" },
  { value: "paths", label: "Paths", icon: "editor" },
  { value: "autos", label: "Autos", icon: "autos" },
  { value: "poses", label: "Waypoints", icon: "point" },
  { value: "packs", label: "Field", icon: "field" },
  { value: "library", label: "Library", icon: "library" },
  { value: "robot", label: "Robot", icon: "robot" },
  { value: "code", label: "Code", icon: "code" },
];

/** the tab a screen belongs to. */
export function activeTab(screen: Screen): ScreenTab {
  switch (screen.view) {
    case "path": return "paths";
    case "auto": return "autos";
    case "commands": case "sensors": case "extensions": return "library";
    default: return screen.view;
  }
}

/** the id of the newest item by `updatedAt`. */
function newest<T extends { id: string; updatedAt?: number }>(items: readonly T[]): string | undefined {
  return [...items].sort((a, b) => (b.updatedAt ?? 0) - (a.updatedAt ?? 0))[0]?.id;
}

/**
 * where a tab goes. Paths and Autos reopen the last document of their kind
 * that still exists, else the most recently changed one, else Home, where new
 * ones are made. An auto left for one of its paths (openPathFromAuto) comes
 * back with its selection and undo history. Field opens the last pack, else the active one, else the
 * first, else the game pack list.
 */
export function tabScreen(tab: ScreenTab): Screen {
  const recent = useRecentDocuments.getState().recent;
  switch (tab) {
    case "paths": {
      const paths = useProjectStore.getState().paths;
      const id = recent.path.find((entry) => paths[entry]) ?? newest(Object.values(paths));
      return id ? { view: "path", id } : { view: "home" };
    }
    case "autos": {
      const autos = useProjectStore.getState().autos;
      const id = recent.auto.find((entry) => autos[entry]) ?? newest(Object.values(autos));
      if (!id) return { view: "home" };
      return useAutoEditorStore.getState().parked?.id === id ? { view: "auto", id, resume: true } : { view: "auto", id };
    }
    case "packs": {
      const { packs, activePackId } = usePackStore.getState();
      const id = recent.pack.find((entry) => packs[entry])
        ?? (activePackId && packs[activePackId] ? activePackId : undefined) ?? Object.keys(packs)[0];
      return id ? { view: "packs", id } : { view: "packs" };
    }
    case "library": return { view: libraryView() };
    default: return { view: tab };
  }
}

/**
 * The screen a footer link's address names (`#robot`), for a page opened from
 * one in a new tab; null for any other address.
 */
export function screenFromHash(hash: string): Screen | null {
  const tab = SCREEN_TABS.find((entry) => `#${entry.value}` === hash);
  return tab ? tabScreen(tab.value) : null;
}

/**
 * after a Paths or Autos tab falls back to Home (tabScreen), focuses that
 * list's New button so the click lands on the control that makes the first one.
 */
export function focusTabFallback(tab: ScreenTab, screen: Screen): void {
  if (screen.view !== "home" || (tab !== "paths" && tab !== "autos")) return;
  const label = tab === "paths" ? "new path" : "new auto";
  requestAnimationFrame(() => document.querySelector<HTMLElement>(`button[aria-label="${label}"]`)?.focus({ focusVisible: true } as FocusOptions));
}
