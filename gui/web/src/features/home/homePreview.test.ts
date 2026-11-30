import { expect, test } from "vitest";
import type { SetlistNode } from "../autos/tree";
import type { AutoProject, PathProject } from "../../workspace/projectStore";
import { collectHomePreview } from "./homePreview";

const path = (id: string): PathProject => ({
  id, name: id, createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ x: 1, y: 2, heading: "any" }, { x: 4, y: 3, heading: "any" }],
  thumb: { samples: [0, 1, 2, 0, 0, 1, 3, 4, 0, 2, 2, 4, 3, 0, 0] },
});
const auto = (id: string, ...children: SetlistNode[]): AutoProject => ({
  id, name: id, createdAt: 0, updatedAt: 0,
  root: { kind: "group", id: `${id}-root`, type: "sequence", children },
});
const drive = (id: string): SetlistNode => ({ kind: "composer", id: `drive-${id}`, composerId: id });
const nested = (id: string): SetlistNode => ({ kind: "setlist", id: `nested-${id}`, setlistId: id });

test("collects nested routes once each, in reference order", () => {
  const first = path("first"), second = path("second");
  const child = auto("child", drive(second.id));
  const root = auto("root", drive(first.id), {
    kind: "group", id: "parallel", type: "parallel", children: [nested(child.id), drive(first.id)],
  });
  const preview = collectHomePreview(root, { paths: { first, second }, autos: { child } });
  expect(preview).toEqual({ routes: [{ path: first }, { path: second }] });
});

test("a route authored for the other alliance previews in the first path's frame", () => {
  const first = { ...path("first"), origin: "red" as const };
  const blue = path("blue");
  const neutral = { ...path("neutral"), origin: "neutral" as const };
  const root = auto("root", drive(first.id), drive(blue.id), drive(neutral.id));
  expect(collectHomePreview(root, { paths: { first, blue, neutral }, autos: {} }).routes).toEqual([
    { path: first },
    { path: blue, runtimeAlliance: "red" },
    { path: neutral, runtimeAlliance: "red" },
  ]);
});

test("missing references and empty routes do not create thumbnail geometry", () => {
  const empty = { ...path("empty"), waypoints: [] };
  const root = auto("root", drive("missing"), drive("empty"), nested("missing"),
    { kind: "command", id: "missing-command", commandId: "missing" });
  expect(collectHomePreview(root, { paths: { empty }, autos: {} })).toEqual({ routes: [] });
});

test("cyclic auto references terminate and retain paths outside the cycle", () => {
  const route = path("route");
  const first = auto("first", nested("second"));
  const second = auto("second", nested("first"), drive(route.id));
  expect(collectHomePreview(first, { paths: { route }, autos: { first, second } }).routes)
    .toEqual([{ path: route }]);
});

test("self-referencing groups do not recurse forever", () => {
  const route = path("route");
  const root = auto("root", drive(route.id));
  root.root.children.unshift(root.root);
  expect(collectHomePreview(root, { paths: { route }, autos: {} }).routes).toEqual([{ path: route }]);
});

test("command-only and wait-only autos have no route geometry", () => {
  const root = auto("root", { kind: "wait", id: "wait", seconds: 2 }, { kind: "command", id: "intake", commandId: "intake" });
  expect(collectHomePreview(root, { paths: {}, autos: {} })).toEqual({ routes: [] });
  expect(collectHomePreview(auto("empty"), { paths: {}, autos: {} })).toEqual({ routes: [] });
});

test("collection uses the current path and nested auto definitions", () => {
  const route = path("route");
  const child = auto("child", drive(route.id));
  const root = auto("root", nested(child.id));
  const sources = { paths: { route }, autos: { child } };
  expect(collectHomePreview(root, sources).routes[0].path).toBe(route);
  const updatedRoute = { ...route, waypoints: [{ x: 4, y: 4, heading: "any" as const }], thumb: null };
  expect(collectHomePreview(root, { ...sources, paths: { route: updatedRoute } }).routes[0].path).toBe(updatedRoute);
  expect(collectHomePreview(root, { ...sources, autos: { child: auto("child") } }).routes).toEqual([]);
});

const target = (id: string, x: number, y: number): SetlistNode => ({ kind: "to", id, x, y });
const points = (preview: ReturnType<typeof collectHomePreview>) =>
  preview.routes.map((route) => [route.path.id, route.path.waypoints.map(({ x, y }) => [x, y])]);

test("a drive-to step's leg starts where the step before it leaves the robot", () => {
  const first = path("first");
  const root = auto("root", drive(first.id), target("t", 6, 5), target("u", 8, 2));
  expect(points(collectHomePreview(root, { paths: { first }, autos: {} }))).toEqual([
    ["first", [[1, 2], [4, 3]]],
    ["to:t", [[4, 3], [6, 5]]],
    ["to:u", [[6, 5], [8, 2]]],
  ]);
});

test("a first-step drive-to has no start, and shows its target alone", () => {
  const first = path("first");
  const root = auto("root", target("t", 6, 5), drive(first.id));
  expect(points(collectHomePreview(root, { paths: { first }, autos: {} }))).toEqual([
    ["first", [[1, 2], [4, 3]]],
    ["to:t", [[6, 5]]],
  ]);
});

test("a nested auto's first drive-to step has a leg at each place the auto runs", () => {
  const first = path("first");
  const second = { ...path("second"), waypoints: [{ x: 9, y: 6, heading: "any" as const }, { x: 12, y: 6, heading: "any" as const }] };
  const child = auto("child", target("t", 6, 5));
  const root = auto("root", drive(first.id), { kind: "setlist", id: "s1", setlistId: "child" }, drive(second.id),
    { kind: "setlist", id: "s2", setlistId: "child" });
  expect(points(collectHomePreview(root, { paths: { first, second }, autos: { child } }))).toEqual([
    ["first", [[1, 2], [4, 3]]],
    ["second", [[9, 6], [12, 6]]],
    ["to:s1/t", [[4, 3], [6, 5]]],
    ["to:s2/t", [[12, 6], [6, 5]]],
  ]);
});

test("a leg in a red-authored auto is drawn in the red frame the card draws in", () => {
  const first = { ...path("first"), origin: "red" as const };
  const root = auto("root", drive(first.id), target("t", 6, 5));
  const preview = collectHomePreview(root, { paths: { first }, autos: {} });
  expect(preview.routes[1]).toMatchObject({ path: { origin: "red" } });
  expect(preview.routes[1].runtimeAlliance).toBeUndefined();
  expect(points(preview)[1]).toEqual(["to:t", [[4, 3], [expect.closeTo(10), expect.closeTo(3)]]]);
});
