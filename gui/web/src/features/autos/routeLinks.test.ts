import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { describe, expect, it } from "vitest";
import { repoRoot } from "../../test/paths";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { DEFAULT_ROBOT, type RobotConfig } from "../robot/robotStore";
import type { PathProject } from "../../workspace/projectStore";
import { pathRoute } from "./pathRoute";
import { summarizeSetlistRoute } from "./routeSummary";
import type { LaneNode, SetlistNode } from "./tree";

type Shape = "path" | "cmd" | "wait" | { nested: Shape[]; finally: boolean } | { sequence: Shape[] } | { parallel: Shape[] }
  | { race: Shape[] } | { deadline: Shape[] } | { when: [Shape, Shape] };
interface LinkCase { name: string; shape: Shape[]; links: [number, number][] }

const fixture = JSON.parse(readFileSync(resolve(repoRoot, "tests/fixtures/api/setlistLinks.json"), "utf8")) as { cases: LinkCase[] };

/** whether a shape has a nested Setlist with finallyDo actions, which an editor auto cannot hold. */
const hasFinally = (shapes: Shape[]): boolean => shapes.some((shape) => typeof shape === "object" && (
  ("nested" in shape && (shape.finally || hasFinally(shape.nested)))
  || ("sequence" in shape && hasFinally(shape.sequence)) || ("parallel" in shape && hasFinally(shape.parallel))
  || ("race" in shape && hasFinally(shape.race)) || ("deadline" in shape && hasFinally(shape.deadline))
  || ("when" in shape && hasFinally(shape.when))));

/**
 * the shape as an editor auto: drives numbered in the order they are written,
 * each one 2 m on from the last along a straight line, so every link carries
 * speed through its join.
 */
function build(shape: Shape[]) {
  const paths: Record<string, PathProject> = {};
  const autos: Record<string, SetlistNode> = {};
  let drives = 0, ids = 0;
  const node = (item: Shape): SetlistNode => {
    const id = `n${ids++}`;
    if (item === "path") {
      const index = drives++;
      paths[`p${index}`] = { id: `p${index}`, name: `p${index}`, createdAt: 0, updatedAt: 0, fieldLen: 40, fieldWid: 8,
        maxV: 3, maxA: 3, maxC: 4, waypoints: [{ x: 2 * index, y: 2, heading: { fixedRad: 0 } }, { x: 2 * index + 2, y: 2, heading: { fixedRad: 0 } }] };
      return { kind: "composer", id: `d${index}`, composerId: `p${index}` };
    }
    if (item === "cmd") return { kind: "command", id, commandId: "safe" };
    if (item === "wait") return { kind: "wait", id, seconds: 0.1 };
    if ("nested" in item) {
      autos[id] = { kind: "group", id: `${id}-root`, type: "sequence", children: item.nested.map(node) };
      return { kind: "setlist", id, setlistId: id };
    }
    if ("when" in item) {
      const [yes, no] = item.when.map(node) as LaneNode[];
      return { kind: "check", id, condition: { kind: "sensor", sensorId: "s" }, yes, no };
    }
    const [type, members] = "sequence" in item ? ["sequence", item.sequence] as const : "parallel" in item ? ["parallel", item.parallel] as const
      : "race" in item ? ["race", item.race] as const : ["deadline", item.deadline] as const;
    return { kind: "group", id, type, children: members.map(node) };
  };
  const root: SetlistNode = { kind: "group", id: "root", type: "sequence", children: shape.map(node) };
  return { root, paths, autos };
}

describe("tests/fixtures/api/setlistLinks.json", () => {
  const config = structuredClone(DEFAULT_ROBOT) as RobotConfig;
  config.commands = [{ id: "safe", label: "safe", effect: { kind: "none" }, driveOwnership: "none",
    codeRefs: { java: "safe", python: "safe", cpp: "safe" } }];
  const cases = fixture.cases.filter((join) => !hasFinally(join.shape) || join.links.length > 0);

  it("leaves out only the shapes an editor auto cannot hold", () => {
    expect(fixture.cases.length - cases.length).toBe(1);
  });

  it.each(cases.map((join) => [join.name, join] as const))("links %s as the bindings do", (_, join) => {
    const { root, paths, autos } = build(join.shape);
    const summary = summarizeSetlistRoute(root, {
      composerRoute: (id) => pathRoute(paths[id]), setlistRoot: (id) => autos[id],
      namedCommands: buildNamedCommandLookup(config), joinReachM: 0.25, connectorTopMps: 3,
    });
    const index = (nodeId: string) => Number(nodeId.slice(1));
    expect(summary.flows.map((flow) => [index(flow.fromNodeId), index(flow.toNodeId)])
      .sort((a, b) => a[0] - b[0] || a[1] - b[1])).toEqual(join.links);
  });
});
