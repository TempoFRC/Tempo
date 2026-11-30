import { describe, expect, it } from "vitest";
import type { PlanResult } from "../../planner/types";
import type { RobotSnap } from "./robotArt";
import {
  createSwerveModuleAngleSampler,
  swerveModuleAngleSamplerFor,
  optimizedSwerveModuleAnglesAtSample,
  optimizeModuleAngle,
  sampleIndexAtTime,
  swerveModuleAngles,
  swerveModuleAnglesAtSample,
} from "./swervePreview";

const robot: RobotSnap = {
  driveLenM: 2,
  driveWidM: 2,
  bumper: {
    front: 0,
    back: 0,
    left: 0,
    right: 0,
    style: "square",
    radiusM: 0,
    chamferM: 0,
    perCorner: false,
    corners: { fl: "square", fr: "square", bl: "square", br: "square" },
  },
  modules: [
    { id: "FL", xM: 1, yM: 1, gearing: "6.12", wheelDiameterM: 0.1 },
    { id: "FR", xM: 1, yM: -1, gearing: "6.12", wheelDiameterM: 0.1 },
    { id: "BL", xM: -1, yM: 1, gearing: "6.12", wheelDiameterM: 0.1 },
    { id: "BR", xM: -1, yM: -1, gearing: "6.12", wheelDiameterM: 0.1 },
  ],
};

function plan(rows: Array<[number, number, number, number, number]>): PlanResult {
  return {
    stride: 5,
    count: rows.length,
    duration: rows.at(-1)?.[0] ?? 0,
    samples: new Float64Array(rows.flat()),
  };
}

describe("swervePreview", () => {
  it("points all modules forward on straight robot-forward travel", () => {
    const p = plan([[0, 0, 0, 0, 0], [1, 1, 0, 0, 1], [2, 2, 0, 0, 0]]);
    const a = swerveModuleAnglesAtSample(p, robot, 1);
    expect(a.FL).toBeCloseTo(0);
    expect(a.FR).toBeCloseTo(0);
    expect(a.BL).toBeCloseTo(0);
    expect(a.BR).toBeCloseTo(0);
  });

  it("turns all modules left on pure field-left strafe at heading zero", () => {
    const p = plan([[0, 0, 0, 0, 0], [1, 0, 1, 0, 1], [2, 0, 2, 0, 0]]);
    const a = swerveModuleAnglesAtSample(p, robot, 1);
    expect(a.FL).toBeCloseTo(Math.PI / 2);
    expect(a.FR).toBeCloseTo(Math.PI / 2);
    expect(a.BL).toBeCloseTo(Math.PI / 2);
    expect(a.BR).toBeCloseTo(Math.PI / 2);
  });

  it("fans modules tangentially for pure counter-clockwise rotation", () => {
    const p = plan([[0, 0, 0, 0, 0], [1, 0, 0, 1, 0], [2, 0, 0, 2, 0]]);
    const a = swerveModuleAnglesAtSample(p, robot, 1);
    expect(a.FL).toBeCloseTo((3 * Math.PI) / 4);
    expect(a.FR).toBeCloseTo(Math.PI / 4);
    expect(a.BL).toBeCloseTo((-3 * Math.PI) / 4);
    expect(a.BR).toBeCloseTo(-Math.PI / 4);
  });

  it("finds the nearest sample by time", () => {
    const p = plan([[0, 0, 0, 0, 0], [1, 1, 0, 0, 1], [2, 2, 0, 0, 0]]);
    expect(sampleIndexAtTime(p, 0.4)).toBe(0);
    expect(sampleIndexAtTime(p, 0.6)).toBe(1);
    expect(sampleIndexAtTime(p, 99)).toBe(2);
  });

  it("optimizes a target module angle to the closest equivalent steering angle", () => {
    expect(optimizeModuleAngle((3 * Math.PI) / 4, 0)).toBeCloseTo(-Math.PI / 4);
    expect(optimizeModuleAngle((-3 * Math.PI) / 4, 0)).toBeCloseTo(Math.PI / 4);
  });

  it("optimizes module angles against previous module positions", () => {
    const previous = { FL: 0, FR: 0, BL: 0, BR: 0 };
    const a = swerveModuleAngles(robot, 0, 0, 1, previous);
    expect(a.FL).toBeCloseTo(-Math.PI / 4);
    expect(a.FR).toBeCloseTo(Math.PI / 4);
    expect(a.BL).toBeCloseTo(Math.PI / 4);
    expect(a.BR).toBeCloseTo(-Math.PI / 4);
  });

  it("walks samples so preview angles stay optimized over time", () => {
    const p = plan([[0, 0, 0, 0, 0], [1, 0, 0, 1, 0], [2, 0, 0, 2, 0]]);
    const raw = swerveModuleAnglesAtSample(p, robot, 1);
    const optimized = optimizedSwerveModuleAnglesAtSample(p, robot, 1);
    expect(raw.FL).toBeCloseTo((3 * Math.PI) / 4);
    expect(Math.abs(optimized.FL - raw.FL)).toBeLessThan(1e-6);
  });
});

function turningPlan(): PlanResult {
  const rows: Array<[number, number, number, number, number]> = [];
  for (let index = 0; index < 32; index += 1) {
    rows.push([index * 0.1, index * 0.2, Math.sin(index * 0.3), 3.1 * Math.sin(index * 0.4), 2]);
  }
  return plan(rows);
}

function strafePausePlan(): PlanResult {
  return plan([
    [0, 0, 0, 0, 1],
    [1, 0, 1, 0, 1],
    [2, 0, 2, 0, 0],
    [3, 0, 2, 0, 0],
    [4, 0, 2, 0, 0],
    [5, 0, 1, 0, 1],
    [6, 0, 0, 0, 1],
  ]);
}

describe.each(["stateless", "cached"] as const)("%s stationary module angles", (kind) => {
  const samplerFor = (p: PlanResult) => kind === "cached"
    ? createSwerveModuleAngleSampler(p, robot).at
    : (index: number, heading?: number) => optimizedSwerveModuleAnglesAtSample(p, robot, index, heading);

  it("holds steering through a pause and reverses travel without turning the wheels", () => {
    const p = strafePausePlan();
    const at = samplerFor(p);
    for (let index = 0; index < p.count; index += 1) {
      for (const angle of Object.values(at(index))) expect(angle).toBeCloseTo(Math.PI / 2);
    }
  });

  it("holds canonical steering when scrubbing backwards or modifying a returned record", () => {
    const at = samplerFor(strafePausePlan());
    for (const index of [6, 3, 1, 4, 0, 3]) {
      const angles = at(index);
      for (const angle of Object.values(angles)) expect(angle).toBeCloseTo(Math.PI / 2);
      angles.FL = 123;
    }
  });

  it("keeps heading overrides out of the stationary prefix", () => {
    const at = samplerFor(strafePausePlan());
    for (const angle of Object.values(at(2, Math.PI / 2))) expect(angle).toBeCloseTo(0);
    for (const angle of Object.values(at(3, Math.PI / 2))) expect(angle).toBeCloseTo(Math.PI / 2);
    at(6, Math.PI / 4);
    for (const angle of Object.values(at(3))) expect(angle).toBeCloseTo(Math.PI / 2);
  });

  it.each([
    { label: "zero", nextTime: 1 },
    { label: "negative", nextTime: 0 },
    { label: "near-zero", nextTime: 1 + 5e-7 },
    { label: "non-finite", nextTime: NaN },
  ])("holds steering across a $label sample interval", ({ nextTime }) => {
    const p = plan([
      [0, 0, 0, 0, 1],
      [1, 0, 1, 0, 1],
      [2, 0, 2, 0, 1],
      [nextTime, 0, 3, 0, 1],
    ]);
    for (const angle of Object.values(samplerFor(p)(2))) expect(angle).toBeCloseTo(Math.PI / 2);
  });

  it.each([0, 5e-5])("holds a module with %s m/s residual velocity while other modules steer", (residual) => {
    const p = plan([
      [0, 0, 0, 0, 1],
      [1, 0, 1, 0, 1],
      [2, 2 + 2 * residual, -2, 2, 1],
    ]);
    const angles = samplerFor(p)(1);
    expect(angles.FL).toBeCloseTo(Math.PI / 2);
    expect(angles.FR).toBeCloseTo(0);
    expect(angles.BL).toBeCloseTo(Math.PI / 2, 3);
    expect(angles.BR).toBeCloseTo(3 * Math.PI / 4, 3);
  });
});

describe("swerveModuleAngleSamplerFor", () => {
  it("shares one sampler per plan and robot and matches the stateless helper", () => {
    const p = turningPlan();
    const sampler = swerveModuleAngleSamplerFor(p, robot);
    expect(swerveModuleAngleSamplerFor(p, robot)).toBe(sampler);
    expect(swerveModuleAngleSamplerFor({ ...p }, robot)).not.toBe(sampler);
    expect(swerveModuleAngleSamplerFor(p, { ...robot })).not.toBe(sampler);
    for (const index of [31, 5, 31, 0]) {
      expect(sampler.at(index)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index));
      expect(sampler.at(index, 0.4)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index, 0.4));
    }
  });
});

describe("createSwerveModuleAngleSampler", () => {
  it("matches the stateless helper at every sample", () => {
    const p = turningPlan();
    const sampler = createSwerveModuleAngleSampler(p, robot);
    for (let index = 0; index < p.count; index += 1) {
      expect(sampler.at(index)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index));
    }
  });

  it("matches repeated and backwards sample queries", () => {
    const p = turningPlan();
    const sampler = createSwerveModuleAngleSampler(p, robot);
    for (const index of [31, 0, 17, 3, 17, 31, 1]) {
      expect(sampler.at(index)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index));
    }
  });

  it("matches default and explicit headings at clamped boundaries", () => {
    const p = turningPlan();
    const sampler = createSwerveModuleAngleSampler(p, robot);
    for (const index of [-Infinity, -20, -0.5, 0, p.count - 1, p.count + 20, Infinity]) {
      expect(sampler.at(index)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index));
      expect(sampler.at(index, 0)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index, 0));
      expect(sampler.at(index, Math.PI / 3)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index, Math.PI / 3));
    }
  });

  it("preserves the stateless behavior for fractional and NaN indices", () => {
    const p = turningPlan();
    const sampler = createSwerveModuleAngleSampler(p, robot);
    for (const index of [0.5, 3.75, NaN]) {
      expect(sampler.at(index)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index));
      expect(sampler.at(index, 0.6)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index, 0.6));
    }
  });

  it("keeps a queried heading override out of later prefixes", () => {
    const p = turningPlan();
    const sampler = createSwerveModuleAngleSampler(p, robot);
    for (const [index, heading] of [[0, 1.2], [8, -2.4], [19, 0], [31, 2.9]]) {
      expect(sampler.at(index, heading)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index, heading));
    }
    for (let index = p.count - 1; index >= 0; index -= 1) {
      expect(sampler.at(index)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index));
    }
  });

  it("uses the supplied heading policy for prefixes and the plan heading by default at the query", () => {
    const p = turningPlan();
    const headingAtSample = (index: number) => Math.atan2(Math.cos(index * 0.3), 0.2);
    const sampler = createSwerveModuleAngleSampler(p, robot, headingAtSample);
    for (const index of [0, 12, 31, 3, -1, 40]) {
      expect(sampler.at(index)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index, undefined, headingAtSample));
      const heading = headingAtSample(Math.max(0, Math.min(p.count - 1, index)));
      expect(sampler.at(index, heading)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index, heading, headingAtSample));
    }
  });

  it("calculates each required prefix heading once and leaves unused suffixes untouched", () => {
    const p = turningPlan();
    const queries: number[] = [];
    const sampler = createSwerveModuleAngleSampler(p, robot, (index) => {
      queries.push(index);
      return index * 0.2;
    });
    expect(queries).toEqual([]);
    sampler.at(3, 0);
    expect(queries).toEqual([0, 1, 2]);
    sampler.at(1, -0.5);
    sampler.at(3, 1);
    expect(queries).toEqual([0, 1, 2]);
    sampler.at(5, 0);
    expect(queries).toEqual([0, 1, 2, 3, 4]);
  });

  it("returns independently owned angle records", () => {
    const p = turningPlan();
    const sampler = createSwerveModuleAngleSampler(p, robot);
    const first = sampler.at(3);
    const expected = optimizedSwerveModuleAnglesAtSample(p, robot, 3);
    first.FL = 123;
    delete first.FR;
    first.extra = 456;
    const again = sampler.at(3);
    expect(again).not.toBe(first);
    expect(again).toEqual(expected);
    expect(sampler.at(20)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, 20));
    expect(sampler.at(3)).not.toBe(again);
  });

  it("keeps different plans and module layouts independent", () => {
    const p = turningPlan();
    const reverse = plan(Array.from({ length: p.count }, (_, index): [number, number, number, number, number] => {
      const source = (p.count - 1 - index) * p.stride;
      return [index * 0.1, p.samples[source + 1], p.samples[source + 2], -p.samples[source + 3], 2];
    }));
    const differentRobot = { ...robot, modules: [{ id: "center", xM: 0.15, yM: -0.45, gearing: 5, wheelDiameterM: 0.12 }] };
    const first = createSwerveModuleAngleSampler(p, robot);
    const second = createSwerveModuleAngleSampler(reverse, differentRobot);
    for (const index of [20, 3, 31]) {
      expect(first.at(index)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index));
      expect(second.at(index)).toEqual(optimizedSwerveModuleAnglesAtSample(reverse, differentRobot, index));
    }
  });

  it("reads mutated samples and robot geometry when a new draw creates its sampler", () => {
    const p = turningPlan();
    const changedRobot = { ...robot, modules: robot.modules.map((module) => ({ ...module })) };
    const before = createSwerveModuleAngleSampler(p, changedRobot).at(15);
    p.samples[14 * p.stride + 1] += 0.8;
    p.samples[16 * p.stride + 2] -= 0.6;
    p.samples[15 * p.stride + 3] = -0.4;
    changedRobot.modules[0].xM = 0.1;
    changedRobot.modules[0].id = "edited";
    const after = createSwerveModuleAngleSampler(p, changedRobot).at(15);
    expect(after).toEqual(optimizedSwerveModuleAnglesAtSample(p, changedRobot, 15));
    expect(after).not.toEqual(before);
  });

  it("matches stationary, repeated-time and angle-wrap samples", () => {
    const p = plan([
      [0, 0, 0, Math.PI - 0.1, 0],
      [0, 0, 0, -Math.PI + 0.1, 0],
      [1, 0, 0, -Math.PI + 0.1, 0],
      [2, 1, 0, -Math.PI + 0.1, 1],
      [3, 0, 0, Math.PI - 0.1, 1],
      [4, 0, 0, Math.PI - 0.1, 0],
    ]);
    const sampler = createSwerveModuleAngleSampler(p, robot);
    for (const index of [5, 4, 3, 2, 1, 0]) {
      expect(sampler.at(index)).toEqual(optimizedSwerveModuleAnglesAtSample(p, robot, index));
    }
  });

  it("returns fresh empty records for empty, single-sample and differential plans", () => {
    const cases: Array<[PlanResult, RobotSnap]> = [
      [plan([]), robot],
      [plan([[0, 0, 0, 0, 0]]), robot],
      [turningPlan(), { ...robot, tank: { wheels: [] } }],
    ];
    for (const [p, snap] of cases) {
      const sampler = createSwerveModuleAngleSampler(p, snap);
      const first = sampler.at(0);
      expect(first).toEqual(optimizedSwerveModuleAnglesAtSample(p, snap, 0));
      expect(sampler.at(0)).not.toBe(first);
    }
  });
});
