import { createRoot } from "react-dom/client";
import { useEffect, useMemo } from "react";
import { useStore } from "zustand";
import App from "../app/App";
import { PlannerContext } from "../planner/plannerContext";
import { WasmWorkerBackend } from "../planner/WasmWorkerBackend";
import { TutorialRuntime } from "./runtime";
import { Coach, LearnHeader, LessonPicker } from "./Coach";
import { followPracticePreferences } from "./practicePreferences";
import "../styles/tokens.css";
import "../styles/primitives.css";
import "../styles/inter.css";
import "../styles/runtime.css";
import "../styles/scrollbars.css";
import "./tutorial.css";

function PracticeEditor({ runtime }: { runtime: TutorialRuntime }) {
  useEffect(() => {
    if (window.parent !== window) window.parent.postMessage({ type: "tempo-practice-ready", version: 1 }, location.origin);
  }, []);
  const mount = useStore(runtime.state, (state) => state.mount);
  // the practice editor is Learn's stage, between Learn's header and its lesson list.
  const learn = useMemo(() => ({ header: <LearnHeader runtime={runtime} />, aside: <LessonPicker runtime={runtime} /> }), [runtime]);
  return <div className="tutorial-editor">
    <App key={mount} onLearn={() => runtime.picker()} learn={learn} />
    <Coach runtime={runtime} />
  </div>;
}
export async function startTutorial(): Promise<void> {
  const planner = new WasmWorkerBackend();
  const preferences = followPracticePreferences();
  try { await Promise.all([planner.init(), preferences.ready]); }
  catch (error) { preferences.dispose(); planner.dispose(); throw error; }
  const runtime = new TutorialRuntime(planner);
  const lesson = new URLSearchParams(location.search).get("lesson") ?? runtime.progress.value.location;
  if (lesson) runtime.open(lesson);
  window.addEventListener("pagehide", () => { preferences.dispose(); runtime.dispose(); planner.dispose(); }, { once: true });
  createRoot(document.getElementById("root")!).render(
    <PlannerContext.Provider value={planner}><PracticeEditor runtime={runtime} /></PlannerContext.Provider>,
  );
}
