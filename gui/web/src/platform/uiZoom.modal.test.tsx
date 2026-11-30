import { act, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { Modal } from "../components/layout/Modal";
import { installZoomControls, useUiZoomStore } from "./uiZoom";

let invoke: ReturnType<typeof vi.fn>;
let teardown: () => void = () => {};

beforeEach(() => {
  useUiZoomStore.setState(useUiZoomStore.getInitialState(), true);
  invoke = vi.fn(async (cmd: string, args?: { level?: number }) => (cmd === "ui_zoom" ? 1 : args?.level));
  vi.stubGlobal("__TAURI__", { core: { invoke } });
});

afterEach(() => {
  teardown();
  teardown = () => {};
  vi.unstubAllGlobals();
});

test("the zoom keys still zoom while a dialog has focus", async () => {
  teardown = installZoomControls(window, false);
  await act(async () => {});
  invoke.mockClear();
  render(
    <Modal title="Settings" onClose={() => {}}>
      <button type="button">Inside</button>
    </Modal>,
  );
  const inside = screen.getByRole("button", { name: "Inside" });
  await act(async () => {
    fireEvent.keyDown(inside, { key: "=", ctrlKey: true });
  });
  expect(invoke).toHaveBeenLastCalledWith("set_ui_zoom", { level: 1.1 });
});

test("other dialog keystrokes still stop at the dialog", async () => {
  const onDocumentKey = vi.fn();
  document.addEventListener("keydown", onDocumentKey);
  render(
    <Modal title="Settings" onClose={() => {}}>
      <button type="button">Inside</button>
    </Modal>,
  );
  fireEvent.keyDown(screen.getByRole("button", { name: "Inside" }), { key: "a", ctrlKey: true });
  expect(onDocumentKey).not.toHaveBeenCalled();
  document.removeEventListener("keydown", onDocumentKey);
});
