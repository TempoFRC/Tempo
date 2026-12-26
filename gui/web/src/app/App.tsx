import { useCallback, useLayoutEffect, useRef, useState, useSyncExternalStore } from "react";
import { TutorialHost } from "../tutorial/TutorialHost";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { HomeScreen } from "../features/home/HomeScreen";
import { PathScreen } from "../features/paths/PathScreen";
import { RobotConfig } from "../features/robot/RobotConfig";
import { CommandsScreen } from "../features/bindings/CommandsScreen";
import { SensorsScreen } from "../features/bindings/SensorsScreen";
import { ExtensionsScreen } from "../features/bindings/ExtensionsScreen";
import { AutoBuilder } from "../features/autos/AutoBuilder";
import { PackCreator } from "../features/packs/PackCreator";
import { PosesScreen } from "../features/poses/PosesScreen";
import { RobotCodeScreen } from "../features/robotCode/RobotCodeScreen";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useCodeSync } from "../features/sync/liveUpdate";
import { useRobotCodeReadBack } from "../features/robotCode/readBack";
import { AppShell, type LearnChrome } from "./AppShell";

/**
 * `onLearn` replaces what Home's Learn button does; `learn` frames the app
 * as Learn's stage, where Home has no Learn button.
 */
export default function App({ onLearn, learn }: { onLearn?: () => void; learn?: LearnChrome } = {}) {
  const [learning, setLearning] = useState(() => !onLearn && (new URLSearchParams(window.location.search).get("learn") === "1" || new URLSearchParams(window.location.search).has("lesson")));
  const launch = useRef<HTMLElement | null>(null);
  const openLearn = useCallback(() => {
    if (document.activeElement instanceof HTMLElement) launch.current = document.activeElement;
    setLearning(true);
  }, []);
  const closeLearn = useCallback(() => setLearning(false), []);
  useLayoutEffect(() => {
    if (learning || !launch.current) return;
    if (launch.current.isConnected) launch.current.focus();
    launch.current = null;
  }, [learning]);
  useCodeSync();
  useRobotCodeReadBack();
  const screen = useSyncExternalStore(useEditorStore.subscribe, () => useEditorStore.getState().screen);
  const replacementPending = useBindingsStore((state) => state.replacementPending);
  const recoveryRequired = useBindingsStore((state) => state.recoveryRequired);
  const migrationError = useBindingsStore((state) => state.migrationError);
  if (replacementPending || recoveryRequired) {
    return <main style={{ padding: "2rem" }} role={recoveryRequired ? "alert" : "status"}>
      <h1>{recoveryRequired ? "Workspace recovery required" : "Loading workspace"}</h1>
      {recoveryRequired && <>
        <p>{migrationError}</p>
        <button onClick={() => window.location.reload()}>Retry loading</button>
      </>}
    </main>;
  }
  return (
    <><div data-testid="app-root" hidden={learning}>
      <AppShell learn={learn} onLearn={onLearn ?? openLearn}>
        {screen.view === "path" ? <PathScreen />
          : screen.view === "auto" ? <AutoBuilder />
          : screen.view === "robot" ? <RobotConfig />
          : screen.view === "commands" ? <CommandsScreen />
          : screen.view === "sensors" ? <SensorsScreen />
          : screen.view === "extensions" ? <ExtensionsScreen />
          : screen.view === "poses" ? <PosesScreen />
          : screen.view === "code" ? <RobotCodeScreen section={screen.id} />
          : screen.view === "packs" ? <PackCreator />
          : <HomeScreen onLearn={learn ? undefined : onLearn ?? openLearn} />}
      </AppShell>
    </div>
      {learning && <TutorialHost onClose={closeLearn} />}
    </>
  );
}
