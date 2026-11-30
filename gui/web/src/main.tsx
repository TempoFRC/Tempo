import { setWorkspaceActivity } from "./workspace/activity";
import init from "@pkg/wasm.js";
import wasmUrl from "@pkg/wasm_bg.wasm?url";

const practice = new URLSearchParams(window.location.search).get("practice") === "1";
// The practice boundary precedes imports of stores and preference readers.
if (practice) setWorkspaceActivity("practice");
void init({ module_or_path: wasmUrl }).then(async () => {
  if (practice) await import("./tutorial/bootstrap").then(({ startTutorial }) => startTutorial());
  else await import("./bootstrap");
})
  .catch(() => {
    if (practice && window.parent !== window) window.parent.postMessage({ type: "tempo-practice-failed", version: 1 }, location.origin);
    const root = document.getElementById("root")!;
    root.replaceChildren();
    const message = document.createElement("p");
    message.textContent = "Tempo could not load. Reload to retry; saved work is unchanged.";
    message.setAttribute("role", "alert");
    const retry = document.createElement("button");
    retry.textContent = "Retry loading";
    retry.onclick = () => location.reload();
    root.append(message, retry);
  });
