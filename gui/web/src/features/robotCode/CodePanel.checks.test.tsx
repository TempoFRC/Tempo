import { cleanup, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it } from "vitest";
import { ChecksTab } from "./CodePanel";
import { useSettingsStore } from "../settings/settingsStore";
import { usePackStore } from "../packs/packStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { DEFAULT_BUNDLED_PACK } from "../packs/bundledRegistry";
import type { ProjectFacts } from "./projectFacts";

const noop = () => {};
const row = (text: string) => screen.getByText(text).closest(".rcode-check")!;
const show = (copy: string | null) => render(<ChecksTab files={[]} bindings={null} facts={null} onRefresh={noop} onSelect={noop}
  deploy={{ copy, contents: DEFAULT_BUNDLED_PACK.toml, path: "src/main/deploy/tempo/game.toml", root: "/robot" }} />);

beforeEach(() => {
  useSettingsStore.setState({ codebaseDir: "/robot", defaultLang: "java" });
  usePackStore.setState({ activePackId: "mine", packs: { mine: { id: "mine", toml: DEFAULT_BUNDLED_PACK.toml, createdAt: 0, updatedAt: 0 } } });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
});
afterEach(cleanup);

it("reads a field copy with CRLF line endings as matching", () => {
  show(DEFAULT_BUNDLED_PACK.toml.replace(/\n/g, "\r\n"));
  expect(row("Robot's field copy")).toHaveTextContent("matches");
});

it("says the field copy is unused while the robot config names another pack", () => {
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), tuning: { gamePack: "reefscape-2025" } } });
  show(DEFAULT_BUNDLED_PACK.toml);
  expect(row("Robot's field copy")).toHaveTextContent("unused, the config loads REEFSCAPE 2025");
});

it("flags a field from the other origin than the project's WPILib, for each release line", () => {
  const facts = (version: { gradleRio?: string; robotpy?: string }) => ({ root: "/robot", lang: "java", gradle: null, gradleRio: null, robotpy: null,
    year: null, vendordeps: [], pyproject: null, configure: null, ...version }) as ProjectFacts;
  const flagged = (toml: string, version: { gradleRio?: string; robotpy?: string }) => {
    usePackStore.setState({ activePackId: "mine", packs: { mine: { id: "mine", toml, createdAt: 0, updatedAt: 0 } } });
    render(<ChecksTab files={[]} bindings={null} facts={facts(version)} deploy={null} onRefresh={noop} onSelect={noop} />);
    const found = screen.queryByText("Field origin") !== null;
    cleanup();
    return found;
  };
  const { toml: corner, centerToml: center } = DEFAULT_BUNDLED_PACK;
  for (const version of [{ gradleRio: "2027.1-1.0-beta" }, { robotpy: "2027.1.0b1" }]) {
    expect([flagged(corner, version), flagged(center, version)]).toEqual([true, false]);
  }
  for (const version of [{ gradleRio: "2026.2.1" }, { gradleRio: "2027.0.0-alpha-8" }, { robotpy: "2027.0.0a8" }]) {
    expect([flagged(corner, version), flagged(center, version)]).toEqual([false, true]);
  }
  expect([flagged(corner, {}), flagged(center, {})]).toEqual([false, false]);
});

it("reads a center field as the pack the robot config names", () => {
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), tuning: { gamePack: DEFAULT_BUNDLED_PACK.id } } });
  usePackStore.setState({ activePackId: "mine", packs: { mine: { id: "mine", toml: DEFAULT_BUNDLED_PACK.centerToml, createdAt: 0, updatedAt: 0 } } });
  show(DEFAULT_BUNDLED_PACK.toml);
  expect(row("Robot's field copy")).toHaveTextContent("matches");
});
