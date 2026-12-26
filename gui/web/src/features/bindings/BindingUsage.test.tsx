import type { SetlistNode } from "../autos/tree";
import { fireEvent, render, renderHook, screen, within } from "@testing-library/react";
import { beforeEach, expect, it } from "vitest";
import { openCommands, openExtensions, openSensors } from "../../app/router";
import { useProjectStore, type AutoProject, type PathProject } from "../../workspace/projectStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useBindingEditorStore } from "./bindingEditorStore";
import { useBindingsStore } from "./bindingsStore";
import { usageLabel, useBindingUses, useSensorUses } from "./BindingLibrary";
import { CommandsScreen } from "./CommandsScreen";
import { SensorsScreen } from "./SensorsScreen";
import { ExtensionsScreen } from "./ExtensionsScreen";
import { buildCommandCallMap } from "./extensionResolve";
import { pathChecks } from "../paths/pathChecks";
import { NO_SENSORS } from "./sensorLookup";

const path = (id: string, used: boolean): PathProject => ({ id, name: `Path ${id}`, createdAt: 0, updatedAt: 0,
  fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 4,
  waypoints: Array.from({ length: 3 }, (_, i) => ({ x: i, y: 0, heading: "any",
    events: [{ id: `event-${i}`, name: used ? "Original name" : "Other", phase: "during" }],
    failCase: { timeoutSec: 1, command: used ? "Original name" : "Other" }, untilSensor: used ? "sensor" : "other" })),
});
const auto = (id: string, used: boolean): AutoProject => ({ id, name: `Auto ${id}`, createdAt: 0, updatedAt: 0,
  root: { id: "root", kind: "group", type: "parallel", children: [{ id: "check", kind: "check",
    condition: { kind: "sensor", sensorId: used ? "sensor" : "other" },
    yes: { id: "direct", kind: "command", commandId: used ? "command" : "other" },
    no: { id: "drive", kind: "composer", composerId: "a", commands: [
      { id: "run", phase: "during", commandId: used ? "command" : "other" },
      { id: "at", phase: "at", commandId: used ? "command" : "other", at: { kind: "sensor", sensorId: used ? "sensor" : "other" } },
      { id: "until", phase: "endWhen", untilSensor: used ? "sensor" : "other" },
    ] } }] },
});

beforeEach(() => {
  localStorage.clear();
  useBindingEditorStore.getState().finish();
  useSettingsStore.setState({ defaultLang: "java" });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ hydrated: true, migrationError: null, bindings: { version: 1,
    commands: [{ id: "command", label: "Renamed command", name: "Original name", codeRefs: { java: "run", python: "run", cpp: "Run" }, effect: { kind: "none" }, driveOwnership: "none" }],
    sensors: [{ id: "sensor", label: "Ready", codeRefs: { java: "ready", python: "ready", cpp: "ready" } }],
  } });
  useEditorStore.setState({ pathId: null, waypoints: [] });
  useProjectStore.setState({ paths: {}, autos: {}, hydrated: true });
});

it("counts documents once for every combination of repeated path, branch and run references", () => {
  for (let mask = 0; mask < 16; mask++) {
    const used = (bit: number) => Boolean(mask & (1 << bit));
    useProjectStore.setState({ paths: { a: path("a", used(0)), b: path("b", used(1)) },
      autos: { a: auto("a", used(2)), b: auto("b", used(3)) } });
    const { result, unmount } = renderHook(() => ({ commands: useBindingUses("command", "Original name"), sensors: useSensorUses("sensor") }));
    const expected = [0, 1, 2, 3].filter(used).length;
    expect(result.current.commands, `command mask ${mask}`).toHaveLength(expected);
    expect(result.current.sensors, `sensor mask ${mask}`).toHaveLength(expected);
    expect(new Set(result.current.commands.map((use) => `${use.view}:${use.id}`)).size).toBe(expected);
    unmount();
  }
});

it.each(["command", "sensor"] as const)("shows the %s count in its row and inspector without document names", (kind) => {
  useProjectStore.setState({ paths: { a: path("a", true), b: path("b", true) }, autos: { a: auto("a", true) } });
  if (kind === "command") openCommands("command"); else openSensors("sensor");
  render(kind === "command" ? <CommandsScreen /> : <SensorsScreen />);
  expect(screen.getByRole("option", { name: kind === "command" ? "Renamed command" : "Ready" })).toHaveTextContent("Used in 3");
  expect(screen.getByRole("region", { name: "Where used" })).toHaveTextContent("1 auto and 2 paths");
  for (const name of ["Path a", "Path b", "Auto a"]) expect(screen.queryByText(name)).toBeNull();
});

it.each([[0, "Not used"], [1, "Used in 1"], [2, "Used in 2"], [17, "Used in 17"]] as const)("labels a count of %i as %s", (count, text) => {
  expect(usageLabel(count)).toBe(text);
});

it("labels an unused command and sensor as not used in its row and inspector", () => {
  openCommands("command");
  const { unmount } = render(<CommandsScreen />);
  expect(screen.getByRole("option", { name: "Renamed command" })).toHaveTextContent("Not used");
  expect(screen.getByRole("region", { name: "Where used" })).toHaveTextContent("Not used");
  unmount();
  openSensors("sensor");
  render(<SensorsScreen />);
  expect(screen.getByRole("option", { name: "Ready" })).toHaveTextContent("Not used");
  expect(screen.getByRole("region", { name: "Where used" })).toHaveTextContent("Not used");
});

const basePath = (waypoint: Partial<PathProject["waypoints"][number]>): PathProject => ({ id: "only", name: "Only path", createdAt: 0, updatedAt: 0,
  fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 4, waypoints: [{ x: 0, y: 0, heading: "any" }, { x: 1, y: 0, heading: "any", ...waypoint }] });
const baseAuto = (child: SetlistNode): AutoProject => ({ id: "only", name: "Only auto", createdAt: 0, updatedAt: 0,
  root: { id: "root", kind: "group", type: "sequence", children: [child] } });
const drive = (entry: Record<string, unknown>) => ({ id: "drive", kind: "composer", composerId: "a", commands: [{ id: "entry", ...entry }] }) as unknown as SetlistNode;

const KINDS: { kind: string; target: "command" | "sensor"; paths?: Record<string, PathProject>; autos?: Record<string, AutoProject> }[] = [
  { kind: "path event", target: "command", paths: { only: basePath({ events: [{ id: "e", name: "Original name", phase: "during" }] }) } },
  { kind: "failCase", target: "command", paths: { only: basePath({ failCase: { timeoutSec: 1, command: "Original name" } }) } },
  { kind: "path stop command", target: "command", paths: { only: basePath({ events: [{ id: "e", name: "Other", phase: "during", onEnd: "Original name" }] }) } },
  { kind: "untilSensor", target: "sensor", paths: { only: basePath({ untilSensor: "sensor" }) } },
  { kind: "auto Check sensor", target: "sensor", autos: { only: baseAuto({ id: "check", kind: "check", condition: { kind: "sensor", sensorId: "sensor" }, yes: null, no: null } as unknown as SetlistNode) } },
  { kind: "direct command", target: "command", autos: { only: baseAuto({ id: "run", kind: "command", commandId: "command" } as unknown as SetlistNode) } },
  { kind: "run command", target: "command", autos: { only: baseAuto(drive({ phase: "during", commandId: "command" })) } },
  { kind: "run stop command", target: "command", autos: { only: baseAuto(drive({ phase: "during", commandId: "other", onEnd: "command" })) } },
  { kind: "at", target: "sensor", autos: { only: baseAuto(drive({ phase: "at", commandId: "other", at: { kind: "sensor", sensorId: "sensor" } })) } },
  { kind: "endWhen", target: "sensor", autos: { only: baseAuto(drive({ phase: "endWhen", untilSensor: "sensor" })) } },
];

it.each(KINDS)("counts a $kind reference alone as Used in 1", ({ target, paths = {}, autos = {} }) => {
  useProjectStore.setState({ paths, autos });
  if (target === "command") openCommands("command"); else openSensors("sensor");
  const view = render(target === "command" ? <CommandsScreen /> : <SensorsScreen />);
  expect(screen.getByRole("option", { name: target === "command" ? "Renamed command" : "Ready" })).toHaveTextContent("Used in 1");
  expect(screen.getByRole("region", { name: "Where used" })).toHaveTextContent(Object.keys(paths).length ? "1 path" : "1 auto");
  // the other kind's tab counts nothing.
  view.unmount();
  if (target === "command") openSensors("sensor"); else openCommands("command");
  render(target === "command" ? <SensorsScreen /> : <CommandsScreen />);
  expect(screen.getByRole("option", { name: target === "command" ? "Ready" : "Renamed command" })).toHaveTextContent("Not used");
});

it("describes each row with its code name, count and problem", () => {
  useSettingsStore.setState({ defaultLang: "java" });
  useBindingsStore.setState({ bindings: { ...useBindingsStore.getState().bindings,
    sensors: [{ id: "sensor", label: "Ready", codeRefs: { java: "", python: "", cpp: "" } }] } });
  useProjectStore.setState({ autos: { a: auto("a", true) }, paths: {} });
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [{ id: "out", name: "Intake out", extension: { frontM: 0.25, backM: 0, leftM: 0, rightM: 0 } }] } });
  openCommands("command");
  const commands = render(<CommandsScreen />);
  const command = screen.getByRole("option", { name: "Renamed command" });
  expect(command).toHaveAccessibleName("Renamed command");
  expect(command).toHaveAccessibleDescription("Code name run Used in 1");
  commands.unmount();
  openSensors("sensor");
  const sensors = render(<SensorsScreen />);
  expect(screen.getByRole("option", { name: "Ready" })).toHaveAccessibleDescription("Code name No code name Used in 1 Needs a Java code name.");
  sensors.unmount();
  openExtensions("out");
  render(<ExtensionsScreen />);
  expect(screen.getByRole("option", { name: "Intake out" })).toHaveAccessibleDescription(/^Beyond the bumpers .+ Not used$/);
});

it("lists path command names no command links, with the paths that use them", () => {
  useProjectStore.setState({ autos: {}, paths: {
    a: basePath({ events: [{ id: "e", name: "Stow", phase: "during" }, { id: "f", name: "Original name", phase: "during" }], failCase: { timeoutSec: 1, command: "Stow" } }),
    b: { ...basePath({ events: [{ id: "e", name: "Stow", phase: "after" }] }), id: "b", name: "Path b" },
  } });
  openCommands("command");
  render(<CommandsScreen />);
  const stow = screen.getByRole("group", { name: "Not linked Stow" });
  expect(within(screen.getByRole("region", { name: "Not linked" })).getByRole("group", { name: "Not linked Stow" })).toBe(stow);
  expect(stow).toHaveTextContent("Used in 2 paths · Only path, Path b");
  expect(screen.queryByRole("group", { name: "Not linked Original name" })).toBeNull();
});

it("Link starts a command named after the unlinked name, which links it once added", () => {
  useProjectStore.setState({ autos: {}, paths: { a: basePath({ events: [{ id: "e", name: "Stow", phase: "during" }] }) } });
  openCommands("command");
  render(<CommandsScreen />);
  fireEvent.click(screen.getByRole("button", { name: "Link Stow" }));
  expect(screen.getByLabelText("Command label")).toHaveValue("Stow");
  fireEvent.click(screen.getByRole("button", { name: "Add command" }));
  expect(useBindingsStore.getState().bindings.commands.map((command) => command.label)).toContain("Stow");
  expect(screen.queryByRole("group", { name: "Not linked Stow" })).toBeNull();
});

it("a renamed command a path uses only as a window's stop command keeps its alias and its use, and the stop command stays an issue to clear", () => {
  useBindingsStore.getState().setBindings((current) => ({ ...current, commands: [
    { id: "intake", label: "Intake", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "intake", python: "intake", cpp: "makeIntake" } },
    { id: "stop", label: "StopIntake", effect: { kind: "none" }, driveOwnership: "none",
      codeRefs: { java: "stopIntakeAction()", python: "stop_intake_action()", cpp: "makeStopIntake" } },
  ] }));
  useProjectStore.setState({ autos: {}, paths: { only: basePath({ events: [{ id: "e", name: "Intake", phase: "during", from: 0.2, to: 0.7, onEnd: "StopIntake" }] }) } });
  openCommands("stop");
  render(<CommandsScreen />);
  fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Retract" } });
  const commands = useBindingsStore.getState().bindings.commands;
  expect(commands.find((command) => command.id === "stop")).toMatchObject({ label: "Retract", name: "StopIntake" });
  expect(useProjectStore.getState().paths.only.waypoints[1].events?.[0].onEnd).toBe("StopIntake");
  expect(screen.queryByRole("group", { name: "Not linked StopIntake" })).toBeNull();
  // no binding's run takes a command to run as a window stops, so the path holds export on it.
  expect(pathChecks(useProjectStore.getState().paths.only, "java", NO_SENSORS, buildCommandCallMap(commands)))
    .toEqual([expect.objectContaining({ code: "stop-command", path: "waypoints.1.events.0.onEnd",
      message: "Waypoint 1: Code can't run 'StopIntake' as 'Intake' stops. Delete 'Intake' and add it again, then add 'StopIntake' as its own command at 70% of the way." })]);
});

it("lists a stop command name no command links", () => {
  useProjectStore.setState({ autos: {}, paths: { only: basePath({ events: [{ id: "e", name: "Original name", phase: "during", onEnd: "Stow" }] }) } });
  openCommands("command");
  render(<CommandsScreen />);
  expect(screen.getByRole("group", { name: "Not linked Stow" })).toHaveTextContent("Used in 1 path · Only path");
});
