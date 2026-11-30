import { quantize } from "../units/precision";
import { describe, it, expect } from "vitest";
import {
  generateAutoCode,
  generatePathCode,
  generatePathSource,
  generateRoutineSource,
  genComposerExpr,
} from "./codegen";
import { buildEffectMap } from "../features/bindings/extensionResolve";
import type { PathProject, AutoProject } from "../workspace/projectStore";
import { buildAutoCodegenIr, type AutoCodegenLookup } from "./autoIr";
import { buildNamedCommandLookup } from "../features/bindings/commandLookup";
import { DEFAULT_ROBOT, type RobotConfig } from "../features/robot/robotStore";
import { migrateAuto } from "../workspace/projectStore";

const path: PathProject = { id: "p1", name: "Drive A", createdAt: 0, updatedAt: 0,
  waypoints: [{ x: 1, y: 4, heading: { fixedRad: 0 } }, { x: 5, y: 4, heading: "any" }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 3.5, maxA: 4, maxC: 5 };

// every expectation below is pinned to a name read out of the real binding sources in
// Tempo/{java/src/main/java/com/tempo,python/tempo,cpp/include/tempo}, not to the docs.
describe("generatePathCode: the emitted calls are the current Composer API", () => {
  const make = (wp: PathProject["waypoints"][number]): PathProject => ({
    id: "pf", name: "Featured", createdAt: 0, updatedAt: 0,
    waypoints: [{ x: 0, y: 0, heading: { fixedRad: 0 } }, wp],
    fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 5,
  });
  const gen = (p: PathProject, lang: "java" | "python" | "cpp" = "java") => generatePathCode(p, lang);

  it("emits no call from the deleted authoring surface", () => {
    const p = make({ x: 5, y: 0, heading: { fixedRad: 1.2 }, preset: "HALF",
      junction: { type: "stop" }, timeout: 2, tolerance: { transM: 0.05, rotRad: 5 * (Math.PI / 180) },
      keepIn: { kind: "rect", minX: 0, minY: 0, maxX: 8, maxY: 8 },
      crossings: [{ terrainId: "bump", allowanceM: 0.2 }] });
    for (const lang of ["java", "python", "cpp"] as const) {
      const code = gen(p, lang);
      for (const gone of ["Junction", "FollowMode", "SegmentPreset", "KeepIn", "RotationTarget",
                          "Rotations.", "Distances.", ".segment(", ".follow(", ".timeout(",
                          ".tolerance(", ".facing(", "Aim.", "Aim::", "holdHeading", "hold_heading", ".failCase(", ".until("]) {
        expect(code).not.toContain(gone);
      }
    }
  });

  it.each(["java", "python", "cpp"] as const)("uses implicit standard control in %s", (language) => {
    for (const follow of [undefined, "trajectory", "differential"]) {
      expect(gen(make({ x: 5, y: 0, heading: "any", follow }), language)).not.toContain(".control(");
    }
    for (const follow of ["purePursuit", "regulatedPursuit", "stanley", "adaptive", "decoupled", "governed", "learning", "selfTuning", "advanced"]) {
      expect(() => gen(make({ x: 5, y: 0, heading: "any", follow }), language)).toThrow(/no longer available/);
    }
    expect(() => gen(make({ x: 5, y: 0, heading: "any", follow: "differential", followArg: 0.6 }), language))
      .toThrow(/Robot Configuration/);
  });

  it("rounded speed presets and raw numbers use compact SI limits", () => {
    expect(gen(make({ x: 5, y: 0, heading: "any", preset: "HALF" }))).toContain(".limits(2.521, 4.41, 4.41, 6.3888, 15.3006)");
    expect(gen(make({ x: 5, y: 0, heading: "any", preset: "HALF" }), "cpp"))
      .toContain(".limits(2.521, 4.41, 4.41, 6.3888, 15.3006)");
    expect(gen(make({ x: 5, y: 0, heading: "any" })))
      .toContain(".limits(4, 3, 5)");
  });

  it("states the path's own limits once, with the route settings, not on leg one", () => {
    const code = gen(make({ x: 5, y: 0, heading: "any" }));
    const lines = code.split("\n");
    // the route's limits sit with resetOdometry/originAlliance, before any .to(...).
    const limitsAt = lines.findIndex((l) => l.includes(".limits("));
    const firstLegAt = lines.findIndex((l) => l.includes(".to("));
    expect(limitsAt).toBeGreaterThan(-1);
    expect(limitsAt).toBeLessThan(firstLegAt);
    // and a leg that does not differ from them says nothing at all.
    expect(code.match(/\.limits\(/g)).toHaveLength(1);
    expect(lines[firstLegAt + 1] ?? "").not.toContain(".limits(");
  });

  it("a leg that differs from the route's limits still carries its own", () => {
    const p = make({ x: 5, y: 0, heading: "any", preset: "HALF" });
    const code = gen(p);
    expect(code).not.toContain(".limits(4, 3, 5)");
    expect(code).toContain(".limits(2.521, 4.41, 4.41, 6.3888, 15.3006)");
  });

  it("a junction is .arrival(Arrival.X), and unset uses the Composer default", () => {
    expect(gen(make({ x: 5, y: 0, heading: "any", junction: { type: "stop" } })))
      .toContain(".arrival(Arrival.STOP)");
    expect(gen(make({ x: 5, y: 0, heading: "any", junction: { type: "wait", seconds: 1.5 } })))
      .toContain(".arrival(Arrival.pause(Seconds.of(1.5)))");
    expect(gen(make({ x: 5, y: 0, heading: "any", junction: { type: "smooth", fraction: 0.6 } })))
      .toContain(".arrival(Arrival.through(0.6))");
    // A full-speed carry is the THROUGH constant, not through(1).
    expect(gen(make({ x: 5, y: 0, heading: "any", junction: { type: "smooth", fraction: 1 } })))
      .toContain(".arrival(Arrival.THROUGH)");
    // C++ names them as factories; Python takes bare seconds.
    expect(gen(make({ x: 5, y: 0, heading: "any", junction: { type: "stop" } }), "cpp"))
      .toContain(".arrival(tempo::Arrival::Stop())");
    expect(gen(make({ x: 5, y: 0, heading: "any", junction: { type: "wait", seconds: 1.5 } }), "python"))
      .toContain(".arrival(Arrival.pause(1.5))");
  });

  it("speed precedes its destination and arrival follows it", () => {
    const code = gen(make({ x: 5, y: 0, heading: "any", preset: "HALF", junction: { type: "stop" } }));
    expect(code.indexOf(".limits(2.521, 4.41, 4.41, 6.3888, 15.3006)")).toBeLessThan(code.indexOf(".to(5, 0)"));
    expect(code.indexOf(".to(5, 0)")).toBeLessThan(code.indexOf(".arrival(Arrival.STOP)"));
  });

  it("a fixed heading rides on the .to(...) in each language's own angle type", () => {
    const p = make({ x: 5, y: 0, heading: { fixedRad: 1.2 } });
    expect(gen(p)).toContain(".to(5, 0, new Rotation2d(1.2))");
    expect(gen(p, "python")).toContain(".to(5, 0, 1.2)");
    expect(gen(p, "cpp")).toContain(".to(5, 0, 1.2)");
    // Python's to(x, y) is the numeric overload, not a separate to_xy.
    expect(gen(p, "python")).not.toContain(".to_xy(");
  });

  it("event markers emit the right run* call per phase", () => {
    const p = make({ x: 5, y: 0, heading: "any", events: [
      { id: "e1", name: "intake", phase: "before" },
      { id: "e2", name: "shoot", phase: "after" },
      { id: "e3", name: "rev", phase: "during" },
      { id: "e4", name: "ping", phase: "at", fraction: 0.25 },
    ] });
    const code = gen(p);
    expect(code).toContain(".runBefore(intake)");
    expect(code).toContain(".runAfter(shoot)");
    expect(code).toContain(".run(0, 1, rev)");
    expect(code).toContain(".run(0.25, ping)");
  });

  it("a deadline is .giveUpAfter(Time), its recovery .runOnFailure, and the two are emitted in that order", () => {
    // one deadline is emitted even when the fail case and the explicit timeout both ask
    // for one.
    const p = make({ x: 5, y: 0, heading: "any",
      failCase: { timeoutSec: 2, command: "backup" }, until: "hopperFull", timeout: 3,
      tolerance: { transM: 0.05, rotRad: 180 * (Math.PI / 180) } });
    const code = gen(p);
    expect(code.match(/\.giveUpAfter\(/g)).toHaveLength(1);
    expect(code).toContain(".giveUpAfter(Seconds.of(3))");
    expect(code.indexOf(".giveUpAfter(")).toBeLessThan(code.indexOf(".runOnFailure("));
    expect(code).toContain(".runOnFailure(backup)");
    expect(code).toContain(".endWhen(hopperFull)");
    // Both tolerances are WPILib measures in Java.
    expect(code).toContain(".arriveWithin(Meters.of(0.05), Radians.of(3.1416))");
  });

  it("the fail case supplies the deadline when there is no explicit timeout", () => {
    const p = make({ x: 5, y: 0, heading: "any", failCase: { timeoutSec: 2, command: "backup" } });
    expect(gen(p)).toContain(".giveUpAfter(Seconds.of(2))");
    expect(gen(p, "python")).toContain(".give_up_after(2)");
    expect(gen(p, "cpp")).toContain(".give_up_after(2)");
  });

  it("Python and C++ take bare numbers where Java takes measures", () => {
    const p = make({ x: 5, y: 0, heading: "any", timeout: 3, tolerance: { transM: 0.05, rotRad: 180 * (Math.PI / 180) } });
    expect(gen(p, "python")).toContain(".give_up_after(3)");
    expect(gen(p, "python")).toContain(".arrive_within(0.05, 3.1416)");
    expect(gen(p, "cpp")).toContain(".arrive_within(0.05, 3.1416)");
  });

  it("rejects legacy executable expressions instead of copying authored source", () => {
    const injected = "safe); injected(); //";
    expect(() => gen(make({ x: 5, y: 0, heading: "any", events: [
      { id: "event", name: injected, phase: "before" },
    ] }))).toThrow(/unsafe event command/i);
    expect(() => gen(make({ x: 5, y: 0, heading: "any", failCase: {
      timeoutSec: 1, command: "commands.backup()",
    } }))).toThrow(/unsafe fail-case command/i);
    expect(() => gen(make({ x: 5, y: 0, heading: "any", until: "sensor.ready()" })))
      .toThrow(/unsafe end-when predicate/i);
  });

  it("writes a typed End when name of any length, plain or as a Java method", () => {
    const long = "a".repeat(129);
    for (const lang of ["java", "python", "cpp"] as const) {
      expect(gen(make({ x: 5, y: 0, heading: "any", until: long }), lang)).toContain(`(${long})`);
    }
    expect(gen(make({ x: 5, y: 0, heading: "any", until: `${long}()` }))).toContain(`.endWhen(() -> ${long}())`);
    expect(gen(make({ x: 5, y: 0, heading: "any", until: `${long}()` }), "python")).toContain(`.end_when(${long})`);
  });

  it("rejects hostile reset, preset, and follower values at the source-emission boundary", () => {
    expect(() => gen({ ...make({ x: 5, y: 0, heading: "any" }), resetOdometry: "true); injected(); //" } as never))
      .toThrow(/resetOdometry.*boolean/i);
    expect(() => gen(make({ x: 5, y: 0, heading: "any", preset: "FULL); injected(); //" } as never)))
      .toThrow(/preset.*invalid/i);
    expect(() => gen(make({ x: 5, y: 0, heading: "any", follow: "trajectory); injected(); //" })))
      .toThrow(/Control.*no longer available/i);
  });

  const rotPath = (rotTargets: PathProject["rotTargets"], end: PathProject["waypoints"][number]["heading"] = "any"): PathProject => ({
    id: "pf", name: "Rot", createdAt: 0, updatedAt: 0,
    waypoints: [{ x: 0, y: 0, heading: { fixedRad: 0 } }, { x: 5, y: 0, heading: end }],
    rotTargets, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 5 });

  it("a rotation target is .rotationTarget(fraction, heading)", () => {
    const p = rotPath([{ id: "rt", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180) }]);
    expect(gen(p)).toContain(".rotationTarget(0.5, 1.5708)");
    expect(gen(p, "python")).toContain(".rotation_target(0.5, 1.5708)");
    expect(gen(p, "cpp")).toContain(".rotation_target(0.5, 1.5708)");
  });

  it("headings and turn rates follow the angle unit: plain radians, or each language's degree spelling", () => {
    const p = rotPath([{ id: "rt", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180), turnRateRadPerSec: 180 * (Math.PI / 180) }]);
    expect(gen(p)).toContain(".rotationTarget(0.5, 1.5708, 3.1416)");
    expect(gen(p, "python")).toContain(".rotation_target(0.5, 1.5708, 3.1416)");
    expect(gen(p, "cpp")).toContain(".rotation_target(0.5, 1.5708, 3.1416)");
    const deg = (lang: "java" | "python" | "cpp") => generatePathCode(p, lang, undefined, undefined, undefined, { angleUnit: "deg" });
    expect(deg("java")).toContain(".rotationTarget(0.5, Degrees.of(90), DegreesPerSecond.of(180))");
    expect(deg("python")).toContain(".rotation_target(0.5, math.radians(90), math.radians(180))");
    expect(deg("cpp")).toContain(".rotation_target(0.5, tempo::angles::deg(90), tempo::rates::deg_per_sec(180))");
  });

  it("an aim is .aimTarget with the form its window needs", () => {
    const aim = (at: number, until: number, rate?: number) => ({ id: `a${at}-${until}`, kind: "aim" as const, segment: 1, at, until, aimX: 2, aimY: 5,
      ...(rate ? { turnRateRadPerSec: rate } : {}) });
    const p = rotPath([aim(0, 1), aim(0.3, 1), aim(0.2, 0.6, 2)]);
    expect(gen(p)).toContain(".aimTarget(new Translation2d(2, 5))\n");
    expect(gen(p)).toContain(".aimTarget(0.3, new Translation2d(2, 5))");
    expect(gen(p)).toContain(".aimTarget(0.2, 0.6, new Translation2d(2, 5), 2)");
    expect(gen(p, "python")).toContain(".aim_target(0.2, 0.6, Translation2d(2, 5), 2)");
    expect(gen(p, "cpp")).toContain(".aim_target(0.2, 0.6, tempo::wpilib::Translation2d{tempo::wpilib::units::meter_t{2}, tempo::wpilib::units::meter_t{5}}, 2)");
    expect(generatePathCode(p, "java", undefined, undefined, undefined, { angleUnit: "deg" }))
      .toContain(".aimTarget(0.2, 0.6, new Translation2d(2, 5), DegreesPerSecond.of(114.592))");
    // an aim from 0 on a leg with a fixed end heading keeps the heading: (point) alone would clear it.
    expect(gen(rotPath([aim(0, 1)], { fixedRad: 1 }))).toContain(".aimTarget(0, new Translation2d(2, 5))");
  });

  it("a facePoint heading aims at a WPILib Translation2d in every language", () => {
    const p = make({ x: 5, y: 0, heading: { facePoint: { x: 2, y: 5 } } });
    expect(gen(p)).toContain(".aimTarget(new Translation2d(2, 5))");
    expect(gen(p, "python")).toContain(".aim_target(Translation2d(2, 5))");
    expect(gen(p, "cpp")).toContain(".aim_target(tempo::wpilib::Translation2d{tempo::wpilib::units::meter_t{2}, tempo::wpilib::units::meter_t{5}})");
    for (const lang of ["java", "python", "cpp"] as const) expect(gen(p, lang)).not.toMatch(/Point2d/);
    expect(gen(p)).toMatch(/\.to\(5, 0\)(?!,)/); // no fixed heading arg on the .to(...)
  });

  it("a per-waypoint end velocity flows into the segment's TrajectoryConstraints", () => {
    const code = gen(make({ x: 5, y: 0, heading: "any", endVel: 1.5 }));
    expect(code).toContain("new TrajectoryConstraints(4, 3, 5, 0, 1.5)");
  });

  it("Python uses snake_case throughout", () => {
    const p = make({ x: 5, y: 0, heading: "any", events: [{ id: "e", name: "intake", phase: "after" }],
      failCase: { timeoutSec: 1, command: "back" } });
    p.rotTargets = [{ id: "rt", kind: "angle", segment: 1, at: 0.3, rad: 45 * (Math.PI / 180) }];
    const code = gen(p, "python");
    expect(code).toContain(".run_after(intake)");
    expect(code).toContain(".give_up_after(1)");
    expect(code).toContain(".run_on_failure(back)");
    expect(code).toContain(".rotation_target(0.3, 0.7854)");
    expect(code).toContain(".reset_odometry(");
    expect(code).toContain(".origin_alliance(");
  });

  it("keep-in is .stayWithin(Zone) or .stayWithin(Region)", () => {
    expect(gen(make({ x: 5, y: 0, heading: "any", keepIn: { kind: "zone", id: "wing" } })))
      .toContain('.stayWithin(Zone.named("wing"))');
    expect(gen(make({ x: 5, y: 0, heading: "any", keepIn: { kind: "rect", minX: 0, minY: 1, maxX: 8, maxY: 7 } })))
      .toContain(".stayWithin(Region.rectangle(0, 1, 8, 7))");
    expect(gen(make({ x: 5, y: 0, heading: "any", keepIn: { kind: "circle", cx: 4, cy: 4, r: 2 } })))
      .toContain(".stayWithin(Region.circle(4, 4, 2))");
    expect(gen(make({ x: 5, y: 0, heading: "any", keepIn: { kind: "rect", minX: 0, minY: 1, maxX: 8, maxY: 7 } }), "python"))
      .toContain(".stay_within(Region.rectangle(0, 1, 8, 7))");
  });

  it("a 'near zone' keep-in says why it cannot be written rather than emitting a call that does not exist", () => {
    // stayWithin takes a Zone or a Region; there is no distance-from-a-zone overload.
    expect(() => gen(make({ x: 5, y: 0, heading: "any", keepIn: { kind: "near", id: "wing", distM: 1 } as never })))
      .toThrow(/stayWithin takes a zone or a region/i);
  });

  describe("per-segment terrain crossing", () => {
    it("does not silently drop a required target whose terrain id is blank", () => {
      const p = make({ x: 5, y: 0, heading: "any", crossings: [{ terrainId: " ", allowanceM: 0, target: { xM: 3, yM: 1 } }] });
      for (const language of ["java", "python", "cpp"] as const) expect(() => gen(p, language)).toThrow("A crossing target requires a terrain id.");
    });

    it("Java: crossing depth belongs to Terrain after the segment's .to(...)", () => {
      const p = make({ x: 5, y: 0, heading: "any", crossings: [{ terrainId: "bump", allowanceM: 0.15 }] });
      const code = gen(p);
      expect(code).toContain('.cross(Terrain.named("bump").crossingDepth(0.075))');
      expect(code).not.toContain("Detour");
      expect(code.indexOf(".to(5, 0)")).toBeLessThan(code.indexOf(".cross("));
    });

    it("Python and C++ use crossing_depth in meters", () => {
      const p = make({ x: 5, y: 0, heading: "any", crossings: [{ terrainId: "bump", allowanceM: 0.15 }] });
      expect(gen(p, "python")).toContain('.cross(Terrain.named("bump").crossing_depth(0.075))');
      expect(gen(p, "cpp")).toContain('.cross(tempo::Terrain::named("bump").crossing_depth(0.075))');
    });

    it("zero crossing depth needs no terrain modifier", () => {
      const p = make({ x: 5, y: 0, heading: "any", crossings: [{ terrainId: "bump", allowanceM: 0 }] });
      expect(gen(p)).toContain('.cross(Terrain.named("bump"))');
      expect(gen(p)).not.toContain("Detour");
    });

    it.each([0.001, 0.0004, 0.123456789])("quantizes physical crossing depth from stored allowance %s", (allowanceM) => {
      const p = make({ x: 5, y: 0, heading: "any", crossings: [{ terrainId: "bump", allowanceM }] });
      for (const lang of ["java", "python", "cpp"] as const) {
        const method = lang === "java" ? "crossingDepth" : "crossing_depth";
        const depth = quantize(allowanceM / 2);
        if (depth) expect(gen(p, lang)).toContain(`.${method}(${depth})`);
        else expect(gen(p, lang)).not.toContain(`.${method}(`);
      }
    });

    it("exact targets omit ignored stored crossing depth", () => {
      const p = make({ x: 5, y: 0, heading: "any", crossings: [{ terrainId: "bump", allowanceM: 0.3,
        target: { xM: 3, yM: 1, headingRad: 0 },
      }] });
      for (const lang of ["java", "python", "cpp"] as const) {
        const code = gen(p, lang);
        expect(code).toContain(lang === "python" ? '.target(3, 1, heading_rad=0)' : '.target(3, 1, 0)');
        expect(code).not.toMatch(/Detour|crossingDepth|crossing_depth/);
      }
      expect(p.waypoints[1].crossings?.[0].allowanceM).toBe(0.3);
    });

    it("stacked crossings on one segment emit in order, and are not sticky onto the next segment", () => {
      const p: PathProject = { id: "pf", name: "Featured", createdAt: 0, updatedAt: 0,
        waypoints: [
          { x: 0, y: 0, heading: { fixedRad: 0 } },
          { x: 5, y: 0, heading: "any", crossings: [{ terrainId: "bumpLeft", allowanceM: 0 }, { terrainId: "bumpRight", allowanceM: 0.1 }] },
          { x: 10, y: 0, heading: "any" },
        ],
        fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 5 };
      const code = gen(p);
      expect(code.indexOf('Terrain.named("bumpLeft")')).toBeLessThan(code.indexOf('Terrain.named("bumpRight")'));
      // both belong to the first leg: the second .to(...) comes after them.
      expect(code.indexOf('Terrain.named("bumpRight")')).toBeLessThan(code.indexOf(".to(10, 0)"));
      expect(code.match(/\.cross\(/g)).toHaveLength(2);
    });

    it("a blank terrain id is skipped", () => {
      const p = make({ x: 5, y: 0, heading: "any", crossings: [{ terrainId: "  ", allowanceM: 0.2 }] });
      expect(gen(p)).not.toContain(".cross(");
    });
  });

  describe("formatting", () => {
    const multi: PathProject = { id: "pf", name: "Multi", createdAt: 0, updatedAt: 0,
      waypoints: [
        { x: 0, y: 0, heading: { fixedRad: 0 } },
        { x: 5, y: 0, heading: "any", preset: "HALF", junction: { type: "stop" } },
        { x: 10, y: 2, heading: "any", curve: "straight" },
      ],
      fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 5 };

    it("wraps one leg per line with its options indented under it", () => {
      const lines = gen(multi).split("\n");
      expect(lines.length).toBeGreaterThan(4);
      expect(lines[0]).toBe("Composer multi = Composer");
      expect(lines[1]).toMatch(/^ {4}\.startAt\(/);
      const legLines = lines.filter((l) => /^ {4}\.to\(/.test(l));
      expect(legLines).toEqual(["    .to(5, 0)", "    .to(10, 2)"]);
      // options sit one level deeper than the .to(...) they belong to.
      expect(lines).toContain("    .limits(2.521, 4.41, 4.41, 6.3888, 15.3006)");
      expect(lines).toContain("        .arrival(Arrival.STOP)");
      // the last option carries the statement terminator.
      expect(lines).toContain("        .curve(CurveStyle.STRAIGHT)");
      expect(lines).toContain("        .arrival(Arrival.THROUGH);");
      // no line carries two calls.
      for (const line of lines) expect(line.trim().split(/(?<!\()\.(?=[a-zA-Z])/).length).toBeLessThan(4);
    });

    it("closes each language's statement in that language's own way", () => {
      expect(gen(multi).trimEnd().endsWith(";")).toBe(true);
      expect(gen(multi, "cpp").trimEnd().endsWith(";")).toBe(true);
      const python = gen(multi, "python");
      expect(python.split("\n")[0]).toBe("multi = (Composer");
      expect(python.split("\n")[1]).toMatch(/^ {4}\.start_at\(/);
      expect(python.trimEnd().endsWith(")")).toBe(true);
    });
  });
});

describe("generatePathCode: hostile authored strings", () => {
  it("escapes every authored zone and terrain string as a source literal", () => {
    const hostile = 'zone\\" ); injected(); //';
    const featured: PathProject = {
      ...path,
      waypoints: [path.waypoints[0], {
        ...path.waypoints[1],
        keepIn: { kind: "zone", id: hostile },
        crossings: [{ terrainId: hostile, allowanceM: 0 }],
      }],
    };
    const generated = generatePathCode(featured, "cpp");
    expect(generated).toContain(`tempo::Zone::named(${JSON.stringify(hostile)})`);
    expect(generated).toContain(`.cross(tempo::Terrain::named(${JSON.stringify(hostile)}))`);
  });
});

describe("dependency-ordered codegen IR", () => {
  const robot: RobotConfig = {
    ...structuredClone(DEFAULT_ROBOT),
    commands: [{
      id: "cmd-intake", label: "Intake label must stay data", effect: { kind: "none" },
      codeRefs: { java: "intakeCommand", python: "intake_command", cpp: "makeIntakeCommand" },
      driveOwnership: "none",
    }],
  };
  const nested: AutoProject = {
    id: "nested", name: "Nested", createdAt: 0, updatedAt: 0, startPose: null,
    root: { kind: "group", id: "nested-root", type: "sequence", children: [
      { kind: "composer", id: "nested-route", composerId: "p1" },
    ] },
  };
  const source: AutoProject = {
    id: "root-auto", name: "Root Auto", createdAt: 0, updatedAt: 0, startPose: null,
    root: { kind: "group", id: "root-current", type: "sequence", children: [
      { kind: "setlist", id: "nested-use", setlistId: "nested" },
      { kind: "command", id: "command-use-1", commandId: "cmd-intake" },
      { kind: "command", id: "command-use-2", commandId: "cmd-intake" },
    ] },
  };
  const commands = buildNamedCommandLookup(robot);
  const lookup: AutoCodegenLookup = {
    composer: (id) => id === path.id ? path : undefined,
    setlist: (id) => id === nested.id ? nested : undefined,
    namedCommands: commands,
  };

  it.each(["java", "python", "cpp"] as const)("reports invalid dependency limits as structured %s feedback", (language) => {
    const result = generateAutoCode(source, language, { ...lookup, composer: () => ({ ...path, maxA: 0 }) });
    expect(result).toMatchObject({ ok: false, issues: [{
      ownerId: path.id, message: expect.stringMatching(/acceleration.*greater than zero/i),
    }] });
    expect(generateAutoCode(source, language, lookup).ok).toBe(true);
  });

  it("orders reusable dependencies once and gives repeated C++ leaves fresh occurrences", () => {
    const result = buildAutoCodegenIr(source, lookup);
    expect(result.ok).toBe(true);
    if (!result.ok) return;
    expect(result.value.definitions.map((definition) => `${definition.kind}:${definition.id}`)).toEqual([
      "composer:p1", "setlist:nested", "setlist:root-auto",
    ]);
    const rootDefinition = result.value.definitions.at(-1);
    expect(rootDefinition?.kind).toBe("setlist");
    if (rootDefinition?.kind !== "setlist") return;
    const commandRuns = rootDefinition.statements.filter((statement) => statement.kind === "runCommand");
    expect(commandRuns.map((run) => run.command.codeRefs)).toEqual([
      { java: "intakeCommand", python: "intake_command", cpp: "makeIntakeCommand" },
      { java: "intakeCommand", python: "intake_command", cpp: "makeIntakeCommand" },
    ]);
    expect(commandRuns[0].cppResultSymbol).not.toBe(commandRuns[1].cppResultSymbol);
    expect(commandRuns[0].command.label).toBe("Intake label must stay data");
    expect(commandRuns[0].command.cppFactoryContract).toBe("fresh-frc2-command-ptr-per-occurrence");
  });

  it("fails atomically for cycles, missing references and bounded input; a route mismatch still emits", () => {
    const cyclic: AutoProject = { ...source, id: "cycle", root: { kind: "group", id: "cycle-root", type: "sequence",
      children: [{ kind: "setlist", id: "self", setlistId: "cycle" }] } };
    const cycleResult = buildAutoCodegenIr(cyclic, { ...lookup, setlist: (id) => id === "cycle" ? cyclic : lookup.setlist(id) });
    expect(cycleResult.ok).toBe(false);
    if (!cycleResult.ok) expect(cycleResult.issues.some((issue) => issue.code === "reference_cycle")).toBe(true);

    const missing = structuredClone(source);
    missing.root.children[0] = { kind: "composer", id: "gone", composerId: "missing" };
    expect(buildAutoCodegenIr(missing, lookup).ok).toBe(false);

    const mismatchPath: PathProject = { ...path, id: "p2", name: "Far", waypoints: [
      { x: 50, y: 50, heading: { fixedRad: 0 } }, { x: 51, y: 50, heading: "any" },
    ] };
    const mismatch = structuredClone(source);
    mismatch.root.children = [
      { kind: "composer", id: "first", composerId: "p1" },
      { kind: "composer", id: "second", composerId: "p2" },
    ];
    const mismatchResult = buildAutoCodegenIr(mismatch, {
      ...lookup, composer: (id) => id === "p1" ? path : id === "p2" ? mismatchPath : undefined,
    });
    // A path starting away from the previous one's end is about the robot on the
    // field, not the code: the editor shows it and gates export, but the code
    // still emits so it can be edited.
    expect(mismatchResult.ok).toBe(true);

    const oversized = structuredClone(source);
    oversized.name = "x".repeat(300_000);
    expect(buildAutoCodegenIr(oversized, lookup).ok).toBe(false);
  });

  it("normalizes only Java-unrepresentable group children through named Setlist intermediates", () => {
    const grouped = structuredClone(source);
    grouped.root.children = [{
      kind: "group", id: "parallel-mixed", type: "parallel", children: [
        { kind: "wait", id: "wait-child", seconds: 0.25 },
        { kind: "command", id: "command-child", commandId: "cmd-intake" },
      ],
    }];
    const result = buildAutoCodegenIr(grouped, lookup);
    expect(result.ok).toBe(true);
    if (!result.ok) return;
    const intermediates = result.value.definitions.filter((definition) =>
      definition.kind === "setlist" && definition.intermediate);
    expect(intermediates).toHaveLength(1);
    expect(intermediates[0].kind === "setlist" && intermediates[0].statements[0].kind).toBe("wait");
    const rootIr = result.value.definitions.at(-1);
    expect(rootIr?.kind === "setlist" && rootIr.statements[0]).toMatchObject({
      kind: "group", groupType: "parallel",
      children: [{ kind: "runSetlist" }, { kind: "runCommand" }],
    });
  });

  it("emits current Java/Python/C++ Setlist surfaces with exact move-only C++ occurrences", () => {
    const java = generateRoutineSource(source, "java", lookup);
    const python = generateRoutineSource(source, "python", lookup);
    const cpp = generateRoutineSource(source, "cpp", lookup);
    expect(java.ok && java.value.source).toContain('Setlist rootAuto = Setlist.named("Root Auto")');
    expect(java.ok && java.value.source).toContain(".then(intakeCommand)");
    expect(java.ok && java.value.source).toContain(".drive(driveA)");
    expect(python.ok && python.value.source).toContain('root_auto = (Setlist.named("Root Auto")');
    expect(python.ok && python.value.source).toContain(".then(intake_command)");
    expect(python.ok && python.value.source).toContain(".drive(drive_a)");
    expect(cpp.ok).toBe(true);
    if (!cpp.ok) return;
    expect(cpp.value.source).toContain('auto rootAuto = tempo::Setlist::named("Root Auto");');
    expect(cpp.value.source).toContain("nested.drive(driveA);");
    for (const source of [java.ok ? java.value.source : "", python.ok ? python.value.source : "", cpp.value.source]) {
      expect(source).not.toMatch(/\.run\(|\bsequence\(|Step\.of|\bStep\b/);
    }
    expect(cpp.value.source.match(/makeIntakeCommand\(\)/g)).toHaveLength(2);
    expect(cpp.value.cppMoveOccurrences).toHaveLength(2);
    for (const declaration of cpp.value.cppMoveOccurrences) {
      expect(cpp.value.source.match(new RegExp(`std::move\\(${declaration}\\)`, "g"))).toHaveLength(1);
    }
    expect(cpp.value.source).not.toContain("Requirements{");
    expect(cpp.value.source).toContain("#include <utility>");
    expect(cpp.value.source).toContain("#include <tempo/wpi/Setlist.h>");
    expect(cpp.value.source).toMatch(/rootAuto\.then\(std::move\(/);
    expect(java.ok && java.value.source.indexOf("// Composer:")).toBeLessThan(java.ok ? java.value.source.indexOf("// Setlist:") : 0);
    expect(java.ok && java.value.source.match(/^import /gm)?.length).toBe(8);
    expect(java.ok && java.value.source).not.toMatch(/Composer [^;]+;\s*import /s);
  });

  it("keeps the header a single block, with no blank line between imports", () => {
    // the imports are one block: a blank line between two of them reads as
    // the end of the header.
    const java = generateRoutineSource(source, "java", lookup);
    const python = generateRoutineSource(source, "python", lookup);
    const cpp = generateRoutineSource(source, "cpp", lookup);
    expect(java.ok && java.value.source).toMatch(/^import [^\n]*;\nimport /m);
    expect(java.ok && java.value.source).not.toMatch(/;\n\nimport /);
    expect(python.ok && python.value.source).toContain("from tempo import *\nfrom tempo.wpi import Setlist\nfrom wpimath.geometry import Pose2d, Rotation2d\n\n");
    expect(cpp.ok && cpp.value.source).toMatch(/^#include [^\n]*\n#include /m);
    expect(cpp.ok && cpp.value.source).not.toMatch(/>\n\n#include /);
  });

  it("spells every WPILib name the way the chosen year ships it", () => {
    const java2026 = generateRoutineSource(source, "java", lookup, "2026");
    expect(java2026.ok && java2026.value.source).toContain("import static edu.wpi.first.units.Units.*;");
    expect(java2026.ok && java2026.value.source).toContain("import edu.wpi.first.math.geometry.Pose2d;");
    expect(java2026.ok && java2026.value.source).toContain("import edu.wpi.first.math.geometry.Rotation2d;");
    expect(java2026.ok && java2026.value.source).toContain("import edu.wpi.first.math.geometry.Translation2d;");

    const java2027 = generateRoutineSource(source, "java", lookup, "2027");
    expect(java2027.ok && java2027.value.source).toContain("import static org.wpilib.units.Units.*;");
    expect(java2027.ok && java2027.value.source).toContain("import org.wpilib.math.geometry.Pose2d;");
    expect(java2027.ok && java2027.value.source).toContain("import org.wpilib.math.geometry.Rotation2d;");
    expect(java2027.ok && java2027.value.source).toContain("import org.wpilib.math.geometry.Translation2d;");
    // only the WPILib rows move; Tempo's own imports and their count stay put.
    expect(java2027.ok && java2027.value.source).toContain("import com.tempo.wpi.Setlist;");
    expect(java2027.ok && java2027.value.source.match(/^import /gm)?.length).toBe(8);

    // the C++ adapter owns year-specific WPILib types and shared requirements.
    const cpp2026 = generateRoutineSource(source, "cpp", lookup, "2026");
    expect(cpp2026.ok && cpp2026.value.source).toContain("#include <tempo/wpi/Setlist.h>");
    expect(cpp2026.ok && cpp2026.value.source).not.toContain("frc2");

    const cpp2027 = generateRoutineSource(source, "cpp", lookup, "2027");
    expect(cpp2027.ok && cpp2027.value.source).toBe(cpp2026.ok && cpp2026.value.source);
    expect(cpp2027.ok && cpp2027.value.source).not.toContain("frc2");
  });

  it("leaves no 2026 package name anywhere in a 2027 source, and defaults to 2026", () => {
    for (const language of ["java", "python", "cpp"] as const) {
      const next = generateRoutineSource(source, language, lookup, "2027");
      const legacy = generateRoutineSource(source, language, lookup, "2026");
      const implicit = generateRoutineSource(source, language, lookup);
      expect(next.ok && legacy.ok && implicit.ok).toBe(true);
      if (!next.ok || !legacy.ok || !implicit.ok) continue;
      expect(next.value.source).not.toContain("edu.wpi.first");
      expect(implicit.value.source).toBe(legacy.value.source);
      // RobotPy 2027 keeps the geometry classes at the top of wpimath; C++ leaves year-specific names to its adapter.
      if (language === "cpp") expect(next.value.source).toBe(legacy.value.source);
      else expect(next.value.source).not.toBe(legacy.value.source);
      if (language === "python") {
        expect(legacy.value.source).toContain("from wpimath.geometry import ");
        expect(next.value.source).toContain("from wpimath import ");
        expect(next.value.source).not.toContain("wpimath.geometry");
      }
    }
  });

  it("isolates a missing C++ command factory without suppressing valid Java source", () => {
    const brokenRobot = structuredClone(robot);
    brokenRobot.commands![0].codeRefs!.cpp = "";
    const brokenCommands = buildNamedCommandLookup(brokenRobot);
    const brokenLookup: AutoCodegenLookup = { ...lookup, namedCommands: brokenCommands };
    expect(generateRoutineSource(source, "java", brokenLookup).ok).toBe(true);
    const cpp = generateRoutineSource(source, "cpp", brokenLookup);
    expect(cpp.ok).toBe(false);
    if (!cpp.ok) expect(cpp.issues.some((issue) => issue.path === "commands.cmd-intake.codeRefs.cpp")).toBe(true);
  });

  it("emits no deleted authoring or conversion token in any valid source", () => {
    const deletedTokens = [
      ["Auto", "Factory"].join(""),
      ["Tempo", "Auto"].join(""),
      ["Reactive", "Auto"].join(""),
      ["State", "Machine"].join(""),
    ];
    for (const language of ["java", "python", "cpp"] as const) {
      const result = generateRoutineSource(source, language, lookup);
      expect(result.ok).toBe(true);
      if (!result.ok) continue;
      for (const token of deletedTokens) expect(result.value.source).not.toContain(token);
      expect(result.value.source).not.toContain(".build(");
    }
  });

  it("spells parallel, race, and deadline identically across all language surfaces", () => {
    const grouped = structuredClone(source);
    grouped.root.children = [
      { kind: "group", id: "parallel", type: "parallel", children: [
        { kind: "command", id: "p-command", commandId: "cmd-intake" },
        { kind: "wait", id: "p-wait", seconds: 0.1 },
      ] },
      { kind: "group", id: "race", type: "race", children: [
        { kind: "command", id: "r-command", commandId: "cmd-intake" },
        { kind: "wait", id: "r-wait", seconds: 0.2 },
      ] },
      { kind: "group", id: "deadline", type: "deadline", children: [
        { kind: "command", id: "d-command", commandId: "cmd-intake" },
        { kind: "wait", id: "d-wait", seconds: 0.3 },
      ] },
    ];
    for (const language of ["java", "python", "cpp"] as const) {
      const result = generateRoutineSource(grouped, language, lookup);
      expect(result.ok).toBe(true);
      if (!result.ok) continue;
      expect(result.value.source).toContain(".parallel(");
      expect(result.value.source).toContain(".race(");
      expect(result.value.source).toContain(".deadline(");
      expect(result.value.source).not.toMatch(/\.if\(|\.while\(|\.when\(/);
    }
  });

  it("escapes definition names in comments and suffixes configured or reserved symbol collisions", () => {
    const hostile = structuredClone(source);
    hostile.name = "class\nrunInjected()";
    hostile.root.children = [{ kind: "command", id: "only", commandId: "cmd-intake" }];
    const result = generateRoutineSource(hostile, "java", lookup);
    expect(result.ok).toBe(true);
    if (!result.ok) return;
    expect(result.value.source).toContain('// Setlist: "class\\nrunInjected()"');
    expect(result.value.source).not.toMatch(/^runInjected\(\)/m);
    expect(result.value.source).not.toMatch(/Setlist class\s*=/);
  });

  it("exposes the typed generator through generateAutoCode while rejecting unsafe concurrency", () => {
    const generated = generateAutoCode(source, "java", lookup);
    expect(generated.ok).toBe(true);

    const conflicting = structuredClone(source);
    conflicting.root.children = [{ kind: "group", id: "bad-parallel", type: "parallel", children: [
      { kind: "setlist", id: "nested-left", setlistId: "nested" },
      { kind: "composer", id: "route-right", composerId: "p1" },
    ] }];
    const rejected = generateRoutineSource(conflicting, "java", lookup);
    expect(rejected.ok).toBe(false);
    if (!rejected.ok) expect(rejected.issues.some((issue) => issue.code === "concurrent_drive_ownership")).toBe(true);
  });

  it.each(["java", "python", "cpp"] as const)("rejects concurrent uses of the globally bound drivetrain in %s", (language) => {
    for (const type of ["parallel", "race", "deadline"] as const) {
      const conflicting: AutoProject = {
        ...source,
        root: { kind: "group", id: "root", type: "sequence", children: [
          { kind: "group", id: `conflict-${type}`, type, children: [
            { kind: "composer", id: "route-left", composerId: path.id },
            { kind: "setlist", id: "nested-right", setlistId: nested.id },
          ] },
        ] },
      };
      const result = generateAutoCode(conflicting, language, lookup);
      expect(result.ok, type).toBe(false);
      if (!result.ok) expect(result.issues).toContainEqual(expect.objectContaining({ code: "concurrent_drive_ownership" }));
    }
  });

  it("rejects unsupported languages with the exact structured failure contract", () => {
    expect(generateAutoCode(source, "kotlin" as never, lookup)).toEqual({
      ok: false,
      issues: [{
        code: "unsupported_language", severity: "blocking", ownerId: source.id,
        path: "language", message: "Unsupported code generation language 'kotlin'.",
      }],
    });
  });

  it.each(["java", "python", "cpp"] as const)(
    "exposes only the typed project signature for %s output",
    (language) => {
      const result = generateAutoCode(source, language, lookup);
      expect(result.ok).toBe(true);
      if (!result.ok) return;
      expect(result.value.language).toBe(language);
      expect(result.value.revisionKey).toContain(`|${language}`);
      expect(result.value.source).toContain(language === "python" ? "# Setlist:" : "// Setlist:");
    },
  );

  it.each([
    ["missing_composer", { kind: "composer", id: "missing-composer", composerId: "gone" }],
    ["missing_setlist", { kind: "setlist", id: "missing-setlist", setlistId: "gone" }],
    ["missing_command", { kind: "command", id: "missing-command", commandId: "gone" }],
  ] as const)("fails atomically with %s for a missing typed dependency", (code, child) => {
    const missing: AutoProject = {
      ...source,
      root: { kind: "group", id: `root-${code}`, type: "sequence", children: [child] },
    };
    const result = generateAutoCode(missing, "java", lookup);
    expect(result.ok).toBe(false);
    if (result.ok) return;
    expect(result.issues.some((candidate) => candidate.code === code)).toBe(true);
    expect("value" in result).toBe(false);
  });

  it.each(["java", "python", "cpp"] as const)(
    "isolates invalid %s command bindings as a structured failure",
    (language) => {
      const brokenRobot = structuredClone(robot);
      brokenRobot.commands![0].codeRefs![language] = "command(); injected()";
      const brokenCommands = buildNamedCommandLookup(brokenRobot);
      const result = generateAutoCode(source, language, { ...lookup, namedCommands: brokenCommands });
      expect(result.ok).toBe(false);
      if (result.ok) return;
      expect(result.issues).toContainEqual(expect.objectContaining({
        language, path: `commands.cmd-intake.codeRefs.${language}`,
      }));
      expect("value" in result).toBe(false);
    },
  );

  it("binds root and nested semantic revisions into the output key", () => {
    const first = generateAutoCode({ ...source, semanticRevision: 7 }, "java", lookup);
    expect(first.ok).toBe(true);
    if (!first.ok) return;
    expect(first.value.revisionKey).toContain("setlist:nested:0");
    expect(first.value.revisionKey).toContain("setlist:root-auto:7");

    const next = generateAutoCode({ ...source, semanticRevision: 8 }, "java", lookup);
    expect(next.ok).toBe(true);
    if (!next.ok) return;
    expect(next.value.revisionKey).not.toBe(first.value.revisionKey);
  });

  it("splits the file into scaffold and one authored region holding the root's own definitions", () => {
    const grouped = structuredClone(source);
    grouped.root.children = [
      { kind: "setlist", id: "nested-use", setlistId: "nested" },
      { kind: "group", id: "parallel-mixed", type: "parallel", children: [
        { kind: "wait", id: "wait-child", seconds: 0.25 },
        { kind: "command", id: "command-child", commandId: "cmd-intake" },
      ] },
    ];
    for (const language of ["java", "python", "cpp"] as const) {
      const result = generateRoutineSource(grouped, language, lookup);
      expect(result.ok).toBe(true);
      if (!result.ok) continue;
      const { regions, source: full } = result.value;
      expect(regions.map((region) => region.text).join("")).toBe(full);
      expect(regions.filter((region) => region.kind === "authored")).toHaveLength(1);
      const authored = regions.find((region) => region.kind === "authored")!;
      // the nested project's Setlist is scaffold; the root's intermediate and
      // the root are authored, in that order.
      expect(regions[0].text).toContain('Setlist: "Nested"');
      expect(authored.text.indexOf("Root Auto: wait 1")).toBeLessThan(authored.text.indexOf(".parallel("));
      expect(authored.lines?.["root-current"]).toEqual({ from: 0, to: authored.text.split("\n").length - 1 });
      for (const id of ["nested-use", "parallel-mixed", "wait-child", "command-child"]) expect(authored.lines?.[id], `${language}: ${id}`).toBeDefined();
    }
  });

  it("gives a path its Composer statement as the one authored region, keyed by waypoint index", () => {
    const generated = generatePathSource(path, "java");
    expect(generated.source).toBe(generatePathCode(path, "java"));
    expect(generated.regions).toEqual([{ kind: "authored", text: generated.source, lines: { "0": { from: 0, to: 4 }, "1": { from: 5, to: 5 } } }]);
  });

  it.each(["java", "python", "cpp"] as const)("blocks %s export of a stored conductor step, which loads as a missing command", (language) => {
    const stored = migrateAuto({
      id: "stored", name: "Stored", createdAt: 0, updatedAt: 0,
      root: { kind: "group", id: "stored-root", type: "sequence", children: [
        { kind: "composer", id: "stored-route", composerId: "p1" },
        { kind: "conductor", id: "stored-reactive", conductorId: "fsm-collect" },
      ] },
    });
    expect(stored.root.children[1]).toEqual({ kind: "command", id: "stored-reactive", commandId: "fsm-collect" });
    const result = generateAutoCode(stored, language, lookup);
    expect(result.ok).toBe(false);
    if (result.ok) return;
    expect(result.issues).toContainEqual(expect.objectContaining({ code: "missing_command", ownerId: "stored-reactive" }));
    expect("value" in result).toBe(false);
  });

  it("never exposes partial source on a typed generation failure", () => {
    const missing = structuredClone(source);
    missing.root.children = [{ kind: "composer", id: "missing", composerId: "gone" }];
    const result = generateAutoCode(missing, "java", lookup);
    expect(result.ok).toBe(false);
    expect("value" in result).toBe(false);
    expect("source" in result).toBe(false);
  });
});

const base = {
  id: "p", name: "p", createdAt: 0, updatedAt: 0,
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1,
} as Omit<PathProject, "waypoints">;

describe("codegen extension inference", () => {
  it("emits .extension once when a during-set command deploys, carried over auto", () => {
    const path = { ...base, waypoints: [
      { x: 0, y: 0, heading: { fixedRad: 0 } },
      { x: 1, y: 0, heading: "any", events: [{ id: "e", name: "deploy", phase: "during" }] },
      { x: 2, y: 0, heading: "any", extensionMode: "auto" },
    ] } as PathProject;
    const map = buildEffectMap(
      [{ id: "1", name: "deploy", effect: { kind: "set", target: { inline: { frontM: 0.2, backM: 0, leftM: 0, rightM: 0 } } } }],
      [],
    );
    const out = genComposerExpr(path, "java", map);
    expect(out).toContain("RobotExtension.rect(0.2, 0, 0, 0)");
    expect(out.match(/\.extension\(/g)?.length).toBe(1); // once; carried across the auto segment
  });

  it("omits extension calls for a path with no effects when no effect map is supplied", () => {
    const path = { ...base, waypoints: [
      { x: 0, y: 0, heading: { fixedRad: 0 } },
      { x: 1, y: 0, heading: "any" },
    ] } as PathProject;
    expect(genComposerExpr(path, "java")).not.toContain(".extension(");
  });
});
