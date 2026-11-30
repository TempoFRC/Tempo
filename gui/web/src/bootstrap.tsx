import React from "react";
import { createRoot } from "react-dom/client";
import "./styles/tokens.css";
import "./styles/primitives.css";
import "./styles/inter.css";
import "./styles/runtime.css";
import "./styles/scrollbars.css";
import App from "./app/App";
import { PlannerContext } from "./planner/plannerContext";
import { WasmWorkerBackend } from "./planner/WasmWorkerBackend";
import { loadScreen, persistScreen } from "./app/router";
import { screenFromHash } from "./app/screenTabs";
import { useEditorStore } from "./features/paths/pathEditorStore";
import { installDriverHooks } from "./app/driverHooks";
import { useProjectStore } from "./workspace/projectStore";
import { useSettingsStore } from "./features/settings/settingsStore";
import { usePackStore } from "./features/packs/packStore";
import { useRobotStore } from "./features/robot/robotStore";
import { hydrateBindings } from "./workspace/hydrateBindings";
import { useBindingsStore } from "./features/bindings/bindingsStore";
import { recoverWorkspaceImport } from "./workspace/workspace";
import { hydrateCodeTracking } from "./features/robotCode/writtenFiles";
import { hydrateClosestRemovals } from "./workspace/closestRemoval";
import { usePoseStore } from "./features/poses/poseStore";
import { useColorStore } from "./features/colors/colorStore";
import { useKeybindStore } from "./features/keybinds/keybindStore";
import { watchKeyboardLayout } from "./features/keybinds/chord";
import { installBrowserColorMatch, watchDisplayFacts } from "./platform/displayColor";
import { installZoomControls } from "./platform/uiZoom";
import { invoke, isTauri } from "./platform/tauriBridge";

// before the first paint: the desktop app's colours and remembered zoom.
installBrowserColorMatch();
void watchDisplayFacts();
installZoomControls();
// a lesson's practice robot project never outlives the page that showed it.
if (isTauri()) void invoke("remove_practice_project").catch(() => {});


function renderLoadError(message: string) {
  createRoot(document.getElementById("root")!).render(
    <main role="alert" style={{ padding: "2rem" }}>
      <h1>Workspace could not be loaded</h1>
      <p>{message}</p>
      <button onClick={() => window.location.reload()}>Retry loading</button>
    </main>,
  );
}

(async () => {
  // the notice an earlier load saved and nobody dismissed, read before any load
  // of this run lists and saves its own.
  await hydrateClosestRemovals();
  try {
    await recoverWorkspaceImport();
  } catch (error) {
    renderLoadError(error instanceof Error ? error.message : String(error));
    return;
  }
  // browser and Tauri builds share the wasm planner worker.
  const planner = new WasmWorkerBackend();
  await planner.init();
  await useRobotStore.getState().hydrate();
  await useColorStore.getState().hydrate();
  await useSettingsStore.getState().hydrate();
  await hydrateCodeTracking();
  await useKeybindStore.getState().hydrate();
  watchKeyboardLayout();
  await useProjectStore.getState().hydrate();
  await usePackStore.getState().hydrate();
  await hydrateBindings();
  const bindingError = useBindingsStore.getState().migrationError;
  if (bindingError) {
    renderLoadError(bindingError);
    return;
  }
  // after paths: a pre-pose project's linked waypoints become poses on them.
  await usePoseStore.getState().hydrate();
  installDriverHooks(planner);
  // a footer link opened in a new tab names its screen in the address. The screen is kept as the last one
  // open and the address cleared, so a reload restores it, or whatever was opened after it.
  const linked = screenFromHash(window.location.hash);
  if (linked) {
    window.history.replaceState(null, "", window.location.pathname + window.location.search);
    persistScreen(linked);
  }
  useEditorStore.getState().setScreen(linked ?? loadScreen());
  createRoot(document.getElementById("root")!).render(
    <React.StrictMode>
      <PlannerContext.Provider value={planner}>
        <App />
      </PlannerContext.Provider>
    </React.StrictMode>,
  );
  // the worker warms up once the page has painted, for a project with no
  // path: such a project asks the planner for nothing as it opens, and its
  // first path then plans on compiled code. A project with paths warms the
  // worker with the plans it asks for as it opens.
  if (Object.keys(useProjectStore.getState().paths).length === 0) {
    requestAnimationFrame(() => requestAnimationFrame(() => planner.warmUp()));
  }
})();
