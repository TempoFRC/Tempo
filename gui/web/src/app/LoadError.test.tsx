import { afterEach, expect, test, vi } from "vitest";
import { render, screen } from "@testing-library/react";
import { LoadError } from "./LoadError";
import { RecordAccessError, StoredRecordError } from "../workspace/persist";
import { WORKSPACE_JOURNAL_FILE, WORKSPACE_JOURNAL_KEY } from "../workspace/workspace";

const buttons = () => screen.getAllByRole("button").map((button) => button.textContent);
const desktop = () => vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn() } });

afterEach(() => { vi.unstubAllGlobals(); });

test("an import journal that cannot be read as an import can be discarded", () => {
  desktop();
  render(<LoadError error={new StoredRecordError(WORKSPACE_JOURNAL_KEY, WORKSPACE_JOURNAL_FILE, new Error("Unsupported workspace import journal version"))} />);
  expect(screen.getByRole("alert")).toHaveTextContent("Unsupported workspace import journal version");
  expect(screen.getByRole("alert")).toHaveTextContent(`File: ${WORKSPACE_JOURNAL_FILE} in `);
  expect(buttons()).toEqual(["Retry loading", "Discard the unfinished import"]);
});

test("a record that cannot be read as one can be set aside", () => {
  desktop();
  render(<LoadError error={new StoredRecordError("tempo.bindings.v1", "tempo-bindings-v1.json", new Error("Unsupported bindings version"))} />);
  expect(buttons()).toEqual(["Retry loading", "Set it aside and start"]);
});

test("a file a save could not get through is named and only retried", () => {
  desktop();
  render(<LoadError error={new RecordAccessError("tempo.robot.v3", "tempo-robot-v3.json", "write /data/tempo-robot-v3.json: No space left on device (os error 28)")} />);
  const page = screen.getByRole("alert");
  expect(page).toHaveTextContent("No space left on device (os error 28)");
  expect(page).toHaveTextContent("File: tempo-robot-v3.json in ");
  expect(page).toHaveTextContent("Nothing was discarded. Retry loading once this record can be read and written.");
  expect(page).not.toHaveTextContent(/Setting the record aside|Discarding the unfinished import/);
  expect(buttons()).toEqual(["Retry loading"]);
});

test("the browser build names the storage key of a record a save could not get through", () => {
  render(<LoadError error={new RecordAccessError("tempo.robot.v3", "tempo-robot-v3.json", new Error("quota"))} />);
  expect(screen.getByRole("alert")).toHaveTextContent("Browser storage: tempo.robot.v3");
  expect(buttons()).toEqual(["Retry loading"]);
});

test("any other failure is only retried", () => {
  render(<LoadError error={new Error("planner failed to start")} />);
  expect(screen.getByRole("alert")).toHaveTextContent("planner failed to start");
  expect(buttons()).toEqual(["Retry loading"]);
});
