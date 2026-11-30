import { useContext, useEffect, useMemo, useRef, useState } from "react";
import { buildEffectMap } from "../bindings/extensionResolve";
import { standardControlIssue } from "../paths/standardControl";
import { pathLimitsIssue } from "../paths/pathLimitIssues";
import { buildRoutedPlanRequest, type RoutedPlanInputs } from "../../planner/buildRoutedPlanRequest";
import { PlannerContext } from "../../planner/plannerContext";
import { useBindingsStore } from "../bindings/bindingsStore";
import { packDocView, selectActivePackDoc, usePackStore } from "../packs/packStore";
import { useRobotStore } from "../robot/robotStore";
import { drivetrainPlanInputs } from "../robot/mecanum";
import type { FieldThumbRoute } from "./FieldThumb";
import type { HomePreview, HomePreviewRoute } from "./homePreview";
import { planPreviewRouted, previewFootprint } from "../../planner/routedPreviewCache";
import { pathInAlliance } from "../../planner/allianceFrame";
import type { PathProject } from "../../workspace/projectStore";
import { useWorkspaceActivity, workspaceCurrent, workspaceGeneration } from "../../workspace/activity";

/** a planned route: its downsampled samples and its length in seconds; null when the plan failed. */
type Planned = { samples: readonly number[]; duration: number } | null;
/** a path, planned as its editor plans it. A path the preview refuses draws its waypoints alone. */
type Job = { kind: "path"; input: RoutedPlanInputs };
type PreviewCollection = ReadonlyMap<string, HomePreview>;
const EMPTY_PLANS: ReadonlyMap<string, Planned> = new Map();

export function useHomePreviewPlans(previews: PreviewCollection): ReadonlyMap<string, readonly FieldThumbRoute[]> {
  const activity = useWorkspaceActivity();
  const planner = useContext(PlannerContext);
  const pack = usePackStore(selectActivePackDoc);
  const robot = useRobotStore((state) => state.config);
  const commands = useBindingsStore((state) => state.bindings.commands);
  const [cache, setCache] = useState(() => ({ planner, plans: EMPTY_PLANS }));
  const plans = cache.planner === planner ? cache.plans : EMPTY_PLANS;
  const pending = useMemo(() => new Map<string, Promise<Planned>>(), [planner, pack, robot]);
  const jobs = useMemo(() => {
    const inputs = new Map<string, Job>();
    const keys = new Map<HomePreviewRoute, string>();
    const projectedPaths = new Map<HomePreviewRoute, PathProject>();
    const geometry = pack ? packDocView(pack) : null;
    // the pack identity is the same for every route, so it is serialized once.
    const packKey = JSON.stringify([pack?.id, pack?.updatedAt, pack?.toml]);
    const effects = buildEffectMap(commands, robot.extensions ?? []);
    for (const preview of previews.values()) {
      for (const route of preview.routes) {
        const { path, runtimeAlliance } = route;
        const projected = runtimeAlliance == null ? path : pathInAlliance(path, runtimeAlliance, geometry ?? path);
        projectedPaths.set(route, projected);
        if (path.waypoints.length < 2 || path.waypoints.some((waypoint) => standardControlIssue(waypoint) != null)) continue;
        const footprint = previewFootprint(path.waypoints, effects);
        const input: RoutedPlanInputs = {
          waypoints: projected.waypoints, maxV: path.maxV, maxA: path.maxA, maxC: path.maxC, robotLimits: path.robotLimits,
          maxOmega: path.maxOmega, maxAlpha: path.maxAlpha,
          rotTargets: projected.rotTargets, origin: projected.origin, footprint,
          constraintZones: projected.constraintZones,
          endVel: projected.endVel, avoidZones: projected.avoidZones, disableZones: projected.disableZones, enableZones: projected.enableZones,
          ...drivetrainPlanInputs(robot),
        };
        if (pathLimitsIssue(input)) continue;
        try {
          const key = `${packKey}|${JSON.stringify(buildRoutedPlanRequest(input))}`;
          keys.set(route, key);
          inputs.set(key, { kind: "path", input });
        } catch {
          // Invalid planning inputs leave waypoint-only thumbnails.
        }
      }
    }
    return { inputs, keys, projectedPaths };
  }, [previews, pack, robot, commands]);

  useEffect(() => {
    if (activity !== "workspace") return;
    const generation = workspaceGeneration();
    let cancelled = false;
    const retained = new Map([...plans].filter(([key]) => jobs.inputs.has(key)));
    setCache({ planner, plans: retained });
    const run = async () => {
      if (!planner) return;
      for (const [key, job] of jobs.inputs) {
        if (cancelled || !workspaceCurrent(generation)) return;
        if (retained.has(key)) continue;
        let request = pending.get(key);
        if (!request) {
          request = planPreviewRouted(planner, job.input).then(({ plan, routed }) =>
            plan != null && plan.count > 1 && (routed || !pack) ? { samples: Array.from(plan.samples), duration: plan.duration } : null,
          ).catch(() => null);
          pending.set(key, request);
          void request.finally(() => pending.delete(key));
        }
        const planned = await request;
        if (cancelled || !workspaceCurrent(generation)) return;
        retained.set(key, planned);
        setCache({ planner, plans: new Map(retained) });
      }
    };
    void run();
    return () => { cancelled = true; };
  }, [jobs, planner, pending, activity]);

  // one resolved plan moves `plans`, which would otherwise hand every card a new
  // array and redraw every thumbnail. A card whose routes did not change keeps
  // the array its canvas already drew.
  const drawn = useRef<ReadonlyMap<string, readonly FieldThumbRoute[]>>(new Map());
  return useMemo(() => {
    const next = new Map<string, readonly FieldThumbRoute[]>();
    for (const [id, preview] of previews) {
      const seen = new Set<string>();
      const routes = preview.routes.flatMap((route): FieldThumbRoute[] => {
        const key = jobs.keys.get(route);
        if (key && seen.has(key)) return [];
        if (key) seen.add(key);
        const planned = key ? plans.get(key) : null;
        return [{ waypoints: jobs.projectedPaths.get(route)?.waypoints ?? route.path.waypoints, samples: planned?.samples ?? null, connectWaypoints: false,
          pathId: route.path.id, duration: key == null ? null : planned === undefined ? undefined : planned?.duration ?? null }];
      });
      const previous = drawn.current.get(id);
      next.set(id, previous && sameRoutes(previous, routes) ? previous : routes);
    }
    drawn.current = next;
    return next;
  }, [previews, jobs, plans]);
}

function sameRoutes(left: readonly FieldThumbRoute[], right: readonly FieldThumbRoute[]): boolean {
  return left.length === right.length && left.every((route, index) =>
    route.waypoints === right[index].waypoints
    && route.samples === right[index].samples
    && route.duration === right[index].duration
    && route.connectWaypoints === right[index].connectWaypoints);
}
