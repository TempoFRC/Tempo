import { afterEach, beforeEach, expect, it } from "vitest";
import { setWorkspaceActivity } from "./activity";
import { readPreference, removePreference, writePreference } from "./preferences";

beforeEach(() => { localStorage.clear(); sessionStorage.clear(); setWorkspaceActivity("workspace"); });
afterEach(() => setWorkspaceActivity("workspace"));

it.each([false, true])("keeps practice layout and navigation preferences out of storage (session: %s)", (session) => {
  const storage = session ? sessionStorage : localStorage;
  storage.setItem("layout", "normal");
  setWorkspaceActivity("practice");
  expect(readPreference("layout", session)).toBeNull();
  writePreference("layout", "practice", session);
  expect(readPreference("layout", session)).toBe("practice");
  expect(storage.getItem("layout")).toBe("normal");
  removePreference("layout", session);
  expect(readPreference("layout", session)).toBeNull();
  setWorkspaceActivity("workspace");
  expect(readPreference("layout", session)).toBe("normal");
});

it("suspends preference writes while the normal editor stays mounted", () => {
  writePreference("mode", "code");
  setWorkspaceActivity("suspended");
  writePreference("mode", "list"); removePreference("mode");
  expect(readPreference("mode")).toBe("code");
  setWorkspaceActivity("workspace");
  writePreference("mode", "list"); expect(readPreference("mode")).toBe("list");
});
