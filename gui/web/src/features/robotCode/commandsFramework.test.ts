// a Java robot on WPILib 2027 uses Commands v2 or v3, which conflict; the
// project's vendordeps say which, and the generated autos take that Command.
import { beforeEach, expect, it, vi } from "vitest";
import { commandsVendordep, readProjectFacts, useProjectFactsStore, type ProjectFacts } from "./projectFacts";
import { useSettingsStore } from "../settings/settingsStore";
import { ownFileDestinations } from "../../test/destinations";

vi.mock("virtual:tempo-vendordeps", () => ({ default: { version: "1.0.0", pythonVersion: "1.0.0", wpilib2026Version: "2026.2.1", defaultBundle: "alpha8",
  bundles: [{ id: "alpha8", wpilibVersion: "2027.0.0-alpha-8", fileName: "Tempo-wpilib2027-alpha8.json" }], descriptors: {} } }));

const GRADLE = 'plugins {\n    id "java"\n    id "org.wpilib.GradleRIO" version "2027.0.0-alpha-8"\n}\n';

/** a Java project whose vendordeps folder lists `vendordeps`. */
const factsWith = (vendordeps: string[]) => readProjectFacts("/robot/src/main/java", "java", ownFileDestinations().java,
  { list: async (root: string) => root.endsWith("vendordeps") ? vendordeps : ["build.gradle", "vendordeps/", "src/"] },
  async () => GRADLE, { list: async () => [], read: async () => "" });

beforeEach(() => {
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useProjectFactsStore.setState({ facts: null, key: "", reading: false });
});

it("reads the command framework from the vendordep a project has, and none from neither or both", async () => {
  expect((await factsWith(["CommandsV3.json", "Tempo-wpilib2027-alpha8.json"])).commands).toBe("v3");
  expect((await factsWith(["CommandsV2.json", "Tempo-wpilib2027-alpha8.json"])).commands).toBe("v2");
  expect(commandsVendordep(["Tempo.json"])).toBeNull();
  expect(commandsVendordep(["CommandsV2.json", "CommandsV3.json"])).toBeNull();
});

it("sets the autos' framework from a connected Java project once each time its vendordeps name another, and leaves a choice made since", async () => {
  expect(useSettingsStore.getState().commandsVersion).toBe("v2");
  const v3 = await factsWith(["CommandsV3.json"]);
  useProjectFactsStore.setState({ facts: v3 });
  expect(useSettingsStore.getState().commandsVersion).toBe("v3");
  useSettingsStore.getState().update({ commandsVersion: "v2" });
  // a later read of the same project keeps what was chosen since.
  useProjectFactsStore.setState({ facts: { ...v3 } });
  expect(useSettingsStore.getState().commandsVersion).toBe("v2");
  useProjectFactsStore.setState({ facts: await factsWith(["CommandsV2.json"]) });
  useProjectFactsStore.setState({ facts: await factsWith(["CommandsV3.json"]) });
  expect(useSettingsStore.getState().commandsVersion).toBe("v3");
  // a Python project says nothing about Java's framework.
  useSettingsStore.getState().update({ commandsVersion: "v2" });
  useProjectFactsStore.setState({ facts: { ...v3, lang: "python" } as ProjectFacts });
  expect(useSettingsStore.getState().commandsVersion).toBe("v2");
});
