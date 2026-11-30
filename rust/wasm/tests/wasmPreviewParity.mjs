// Bit-level parity of plan_preview and plan_preview_routed between the native
// build and the wasm32 package. `tests/preview_parity.rs` writes the inputs and
// the f64 bit patterns of its outputs when run with TEMPO_PREVIEW_DUMP set;
// this replays the same inputs through a wasm-pack `nodejs` package
// (TEMPO_WASM_PKG) and compares the outputs.
//
// Every column, heading included, must match bit for bit: the planner and the
// binding take sin, cos, atan2, hypot and acos from tempo_core::portable_math,
// whose correctly rounded results are the same on wasm32 and native.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { resolve } from "node:path";
import test from "node:test";

const packageRoot = process.env.TEMPO_WASM_PKG;
if (!packageRoot) throw new Error("TEMPO_WASM_PKG must point at a fresh wasm-pack nodejs package");
const dumpPath = process.env.TEMPO_PREVIEW_DUMP;
if (!dumpPath) throw new Error("TEMPO_PREVIEW_DUMP must name the dump preview_parity.rs wrote");
const wasm = await import(resolve(packageRoot, "wasm.js"));
const dump = JSON.parse(await readFile(dumpPath, "utf8"));

function bits(float64s) {
  const words = new BigUint64Array(float64s.buffer, float64s.byteOffset, float64s.length);
  return Array.from(words, (w) => w.toString(16).padStart(16, "0"));
}

// The first sample at or past `fraction` of the path's distance, measured
// along the sampled positions. Positions along a leg are fractions of path
// distance, so a keyframe at `fraction` is due by this row.
// the time a quarter turn from rest takes at the request's caps: up to the
// rate cap, a cruise there and braking, or a triangle short of it
function quarterTurnFromRest(request) {
  const rate = request.max_angular_velocity_rad_s;
  const acceleration = request.max_angular_acceleration_rad_s2;
  const turn = Math.PI / 2;
  return rate * rate >= acceleration * turn
    ? 2 * Math.sqrt(turn / acceleration)
    : turn / rate + rate / acceleration;
}

function rowAtFraction(samples, fraction) {
  const rows = samples.length / 5;
  const along = [0];
  for (let r = 1; r < rows; r++) {
    const dx = samples[r * 5 + 1] - samples[(r - 1) * 5 + 1];
    const dy = samples[r * 5 + 2] - samples[(r - 1) * 5 + 2];
    along.push(along[r - 1] + Math.hypot(dx, dy));
  }
  const total = along[rows - 1];
  const row = along.findIndex(d => d >= fraction * total - 1e-9);
  assert.ok(row >= 0, `no sample at fraction ${fraction}`);
  return row;
}

function assertBitsEqual(actual, expected, label) {
  assert.equal(actual.length, expected.length, `${label}: sample count`);
  const stride = wasm.preview_stride();
  for (let i = 0; i < expected.length; i++) {
    if (actual[i] === expected[i]) continue;
    const field = i % stride;
    assert.fail(`${label}: f64 ${i} (sample ${Math.floor(i / stride)}, field ${field}) ` +
      `is 0x${actual[i]} in wasm and 0x${expected[i]} natively`);
  }
}

test("a rounded diagonal handoff matches the native core and preview", () => {
  const entry = dump.diagonal;
  const handle = new wasm.PackHandle(entry.pack_toml, entry.robot_radius_m);
  try {
    const plan = wasm.plan_preview_routed_with_waypoints(handle, JSON.stringify(entry.request));
    try {
      assertBitsEqual(bits(plan.take_samples()), entry.bits, "rounded diagonal handoff");
      assert.deepEqual(Array.from(plan.take_waypoint_times()), entry.waypoint_times);
    } finally {
      plan.free();
    }
  } finally {
    handle.free();
  }
});

test("plan_preview_routed matches the native bits on every dumped request", () => {
  assert.ok(dump.routed.length >= 2, "the dump carries the routed cases");
  const handle = new wasm.PackHandle(dump.pack_toml, dump.robot_radius_m);
  try {
    dump.routed.forEach((entry, index) => {
      const out = wasm.plan_preview_routed(handle, JSON.stringify(entry.request));
      assertBitsEqual(bits(out), entry.bits, `routed case ${index}`);
    });
  } finally {
    handle.free();
  }
});

test("a routed preview planned in steps matches the native bits on every dumped request", () => {
  const handle = new wasm.PackHandle(dump.pack_toml, dump.robot_radius_m);
  try {
    dump.routed.forEach((entry, index) => {
      // one unit of work per first step: every step stops after a fresh plan
      const job = wasm.start_routed_preview(handle, JSON.stringify(entry.request));
      let steps = 1;
      while (!job.step(1)) steps += 1;
      const plan = job.take();
      job.free();
      const out = plan.take_samples();
      plan.free();
      assertBitsEqual(bits(out), entry.bits, `stepped routed case ${index} (${steps} steps)`);
    });
  } finally {
    handle.free();
  }
});

test("a stepped routed preview raises the planner's error once finished", () => {
  const handle = new wasm.PackHandle(dump.pack_toml, dump.robot_radius_m);
  try {
    const job = wasm.start_routed_preview(handle, "{\"alliance\": 7}");
    assert.equal(job.step(1), true);
    assert.throws(() => job.take(), /alliance/);
    job.free();
  } finally {
    handle.free();
  }
});

test("routed exports apply custom zones and reject unreachable keep-in areas", () => {
  const handle = new wasm.PackHandle(dump.pack_toml, dump.robot_radius_m);
  const request = { alliance: 0, start: { x: 2, y: 2, heading: 0 }, targets: [{ x: 6, y: 2 }],
    constraints: { max_velocity_mps: 2, max_acceleration_mps2: 2, max_centripetal_mps2: 2 } };
  try {
    const plain = wasm.plan_preview_routed(handle, JSON.stringify(request));
    request.avoid_regions = [{ kind: "circle", cx: 4, cy: 2, r: 0.5 }];
    const avoided = wasm.plan_preview_routed(handle, JSON.stringify(request));
    assert.notDeepEqual(avoided, plain);
    for (let i = 0; i < avoided.length; i += wasm.preview_stride()) {
      assert.ok(Math.hypot(avoided[i + 1] - 4, avoided[i + 2] - 2) >= 0.5 + dump.robot_radius_m - 0.01);
    }
    request.targets[0].keep_in = { kind: "rect", minX: 0, minY: 0, maxX: 5, maxY: 4 };
    assert.throws(() => wasm.plan_preview_routed(handle, JSON.stringify(request)));
    delete request.targets[0].keep_in;
    request.avoid_regions[0].r = -1;
    assert.throws(() => wasm.plan_preview_routed(handle, JSON.stringify(request)), /radius/);
  } finally {
    handle.free();
  }
});

test("routed rotation respects angular speed and acceleration in wasm", () => {
  const handle = new wasm.PackHandle(dump.pack_toml, dump.robot_radius_m);
  const request = {
    alliance: 0, start: { x: 2, y: 2, heading: 0 }, targets: [{ x: 3, y: 2 }],
    constraints: { max_velocity_mps: 3, max_acceleration_mps2: 3, max_centripetal_mps2: 3 },
    keyframes: [{ seg: 1, at: 1, angle: 1.5 }], samples: 4001,
  };
  try {
    const plain = wasm.plan_preview_routed(handle, JSON.stringify(request));
    request.max_angular_velocity_rad_s = 1;
    request.max_angular_acceleration_rad_s2 = 0.5;
    const bounded = wasm.plan_preview_routed(handle, JSON.stringify(request));
    const stride = wasm.preview_stride();
    assert.ok(bounded.at(-stride) > plain.at(-stride));
    assert.ok(Math.abs(bounded.at(-stride + 3) - 1.5) < 1e-9);
    const dt = bounded[stride] - bounded[0];
    let previousOmega;
    for (let i = stride; i < bounded.length; i += stride) {
      const omega = (bounded[i + 3] - bounded[i - stride + 3]) / dt;
      assert.ok(Math.abs(omega) <= 1 + 1e-7);
      if (previousOmega !== undefined) {
        assert.ok(Math.abs(omega - previousOmega) / dt <= 0.5 + 1e-6);
      }
      previousOmega = omega;
    }
    for (const invalid of [-1, null, "slow"]) {
      request.max_angular_acceleration_rad_s2 = invalid;
      assert.throws(() => wasm.plan_preview_routed(handle, JSON.stringify(request)), /max_angular_acceleration_rad_s2/);
    }
  } finally { handle.free(); }
});

test("routed exports preserve path and leg angular inheritance", () => {
  const handle = new wasm.PackHandle(dump.pack_toml, dump.robot_radius_m);
  const linear = { max_velocity_mps: 3, max_acceleration_mps2: 3, max_centripetal_mps2: 3 };
  const request = {
    alliance: 0, start: { x: 2, y: 2, heading: 0 }, targets: [{ x: 3, y: 2 }],
    constraints: { ...linear }, keyframes: [{ seg: 1, at: 1, angle: 1.5 }], samples: 401,
    max_angular_velocity_rad_s: 1, max_angular_acceleration_rad_s2: 0.5,
  };
  const preview = () => wasm.plan_preview_routed(handle, JSON.stringify(request));
  try {
    const robot = preview();
    const stride = wasm.preview_stride();
    Object.assign(request.constraints, { max_angular_velocity_rad_s: 0.2, max_angular_acceleration_rad_s2: 0.1 });
    const inherited = preview();
    assert.ok(inherited.at(-stride) > robot.at(-stride));
    request.targets[0].constraints = { ...linear, max_angular_velocity_rad_s: 0, max_angular_acceleration_rad_s2: 0 };
    assert.deepEqual(preview(), robot);
    Object.assign(request.targets[0].constraints, { max_angular_velocity_rad_s: 0.1, max_angular_acceleration_rad_s2: 0.05 });
    assert.ok(preview().at(-stride) > inherited.at(-stride));
    for (const key of ["max_angular_velocity_rad_s", "max_angular_acceleration_rad_s2"]) {
      for (const invalid of [-1, null, "slow"]) {
        request.targets[0].constraints[key] = invalid;
        assert.throws(preview, new RegExp(key));
      }
      request.targets[0].constraints[key] = 0;
    }
  } finally { handle.free(); }
});

test("offset terrain targets match native crossing geometry on both alliances", () => {
  const { pack_toml: pack, robot_radius_m: radius, cases } = dump.crossings;
  assert.equal(cases.length, 2);
  const handle = new wasm.PackHandle(pack, radius);
  try {
    cases.forEach((entry, index) => {
      const out = wasm.plan_preview_routed(handle, JSON.stringify(entry.request));
      assertBitsEqual(bits(out), entry.bits, `target crossing ${index}`);
    });
  } finally {
    handle.free();
  }
});

test("routes from and to parked points match the native bits through slide-out nodes", () => {
  const { pack_toml: pack, robot_radius_m: radius, cases } = dump.parked;
  assert.equal(cases.length, 3);
  const handle = new wasm.PackHandle(pack, radius);
  try {
    cases.forEach((entry, index) => {
      const out = wasm.plan_preview_routed(handle, JSON.stringify(entry.request));
      assertBitsEqual(bits(out), entry.bits, `parked route ${index}`);
    });
  } finally {
    handle.free();
  }
});

test("routes through the wall band match the native bits", () => {
  const { pack_toml: pack, robot_radius_m: radius, cases } = dump.walls;
  assert.equal(cases.length, 2);
  const handle = new wasm.PackHandle(pack, radius);
  try {
    cases.forEach((entry, index) => {
      const out = wasm.plan_preview_routed(handle, JSON.stringify(entry.request));
      assertBitsEqual(bits(out), entry.bits, `wall-band route ${index}`);
    });
  } finally {
    handle.free();
  }
});

test("routes a plan's last retry finds, and a concave obstacle's, match the native bits", () => {
  assert.equal(dump.retries.length, 3);
  dump.retries.forEach((entry, index) => {
    const handle = new wasm.PackHandle(entry.pack_toml, entry.robot_radius_m);
    try {
      const out = wasm.plan_preview_routed(handle, JSON.stringify(entry.request));
      assertBitsEqual(bits(out), entry.bits, `retry route ${index}`);
    } finally {
      handle.free();
    }
  });
});

test("targeted crossing junctions preserve native flow, stops and heading boundaries", () => {
  const { pack_toml: pack, robot_radius_m: radius, cases } = dump.flow;
  assert.equal(cases.length, 4);
  const handle = new wasm.PackHandle(pack, radius);
  try {
    cases.forEach((entry, index) => {
      const out = wasm.plan_preview_routed(handle, JSON.stringify(entry.request));
      assertBitsEqual(bits(out), entry.bits, `crossing flow ${index}`);
    });
  } finally {
    handle.free();
  }
});

test("extended terrain detours preserve the complete native route and waypoint times", () => {
  const { pack_toml: pack, robot_radius_m: radius, cases } = dump.detour_crossings;
  const handle = new wasm.PackHandle(pack, radius);
  try {
    for (const [index, entry] of cases.entries()) {
      const plan = wasm.plan_preview_routed_with_waypoints(handle, JSON.stringify(entry.request));
      try {
        assertBitsEqual(bits(plan.take_samples()), entry.bits, `extended detour ${index}`);
        assert.deepEqual(Array.from(plan.take_waypoint_times()), entry.waypoint_times);
      } finally {
        plan.free();
      }
    }
  } finally {
    handle.free();
  }
});

test("bounded crossing turns preserve native timing and angular limits", () => {
  const { pack_toml: pack, robot_radius_m: radius, cases } = dump.bounded_crossings;
  assert.equal(cases.length, 2);
  const handle = new wasm.PackHandle(pack, radius);
  try {
    for (const [index, entry] of cases.entries()) {
      const plan = wasm.plan_preview_routed_with_waypoints(handle, JSON.stringify(entry.request));
      try {
        const actual = plan.take_samples();
        const expected = new Float64Array(new BigUint64Array(entry.bits.map((word) => BigInt("0x" + word))).buffer);
        assert.equal(actual.length, expected.length);
        // Mirrored rotating footprints permit 1e-12 cross-platform rounding.
        for (let i = 0; i < actual.length; i++) {
          assert.ok(Math.abs(actual[i] - expected[i]) <= 1e-12, `bounded crossing ${index}, f64 ${i}`);
        }
        assert.deepEqual(Array.from(plan.take_waypoint_times()), entry.waypoint_times);
      } finally { plan.free(); }
    }
  } finally { handle.free(); }
});

test("routed heading overlays keep the rotating footprint clear of the wall", () => {
  const pack = dump.pack_toml.replace("[9.0, 4.0]", "[4.0, 5.25]")
    .replace("[11.0, 16.0]", "[8.0, 6.25]");
  const handle = new wasm.PackHandle(pack, Math.hypot(0.45, 0.1));
  try {
    for (const [targets, keyframes] of [
      [[{ x: 10, y: 5 }], [{ seg: 1, at: 0.2, angle: Math.PI / 2 }]],
      [[{ x: 10, y: 5 }], [{ seg: 1, at: 1, angle: Math.PI / 2 }]],
      [[{ x: 3, y: 5, speed_cap_mps: 0 }, { x: 10, y: 5 }],
        [{ seg: 1, at: 1, angle: Math.PI / 2 }]],
      [[{ x: 10, y: 5 }], [{ seg: 1, at: 0.2, aim: [5, 20] }]],
    ]) {
      const samples = wasm.plan_preview_routed(handle, JSON.stringify({
        alliance: 0, start: { x: 2, y: 5, heading: 0 }, targets, keyframes,
        samples: 1001,
        constraints: { max_velocity_mps: 3, max_acceleration_mps2: 3,
          max_centripetal_mps2: 3 },
        footprint: { vertices: [[-0.45, -0.1], [0.45, -0.1], [0.45, 0.1], [-0.45, 0.1]] },
      }));
      const stride = wasm.preview_stride();
      assert.equal(samples.length, 1001 * stride);
      assert.ok(Math.abs(samples.at(-stride + 1) - 10) < 1e-6);
      assert.ok(Math.abs(samples.at(-stride + 2) - 5) < 1e-6);
      let interiorSamples = 0;
      for (let i = 0; i < samples.length; i += stride) {
        const [x, y, heading] = samples.slice(i + 1, i + 4);
        if (x > 4.5 && x < 7.5) {
          interiorSamples++;
          const reachY = 0.45 * Math.abs(Math.sin(heading)) + 0.1 * Math.abs(Math.cos(heading));
          assert.ok(y + reachY <= 5.25 + 1e-6 || y - reachY >= 6.25 - 1e-6,
            `footprint overlaps wall at x=${x}, y=${y}, heading=${heading}`);
        }
      }
      assert.ok(interiorSamples > 10, "the preview must drive past the wall");
    }
  } finally {
    handle.free();
  }
});

test("late turns preserve extended trench routes and match native planning", () => {
  assert.equal(dump.leg_rotations.cases.length, 4);
  for (const [index, entry] of dump.leg_rotations.cases.entries()) {
    const handle = new wasm.PackHandle(dump.leg_rotations.pack_toml, entry.robot_radius_m);
    try {
      const receipt = wasm.plan_preview_routed_with_waypoints(handle, JSON.stringify(entry.request));
      try {
        const samples = receipt.take_samples();
        const times = receipt.take_waypoint_times();
        assertBitsEqual(bits(samples), entry.bits, `extended trench ${index}`);
        assert.deepEqual(Array.from(times), entry.waypoint_times);
        const held = entry.request.keyframes[0].angle;
        for (let i = 0; i < samples.length; i += wasm.preview_stride()) {
          if (samples[i] >= times[1] && samples[i] <= times[3]) {
            assert.ok(Math.abs(samples[i + 3] - held) < 1e-8);
          }
        }
      } finally { receipt.free(); }
      entry.request.targets[1].break_before = "yes";
      assert.throws(() => wasm.plan_preview_routed(handle, JSON.stringify(entry.request)), /break_before must be true or false/);
    } finally { handle.free(); }
  }
});

test("plan_preview matches the native bits on every dumped argument set", () => {
  assert.ok(dump.preview.length >= 2, "the dump carries the plan_preview cases");
  dump.preview.forEach((entry, index) => {
    const a = entry.args;
    const out = wasm.plan_preview(
      new Float64Array(a.xs), new Float64Array(a.ys),
      a.max_velocity_mps, a.max_acceleration_mps2, a.max_centripetal_mps2,
      a.samples,
      new Uint8Array(a.modes), new Float64Array(a.tx), new Float64Array(a.ty),
      a.start_heading_rad, a.start_velocity_mps, a.end_velocity_mps,
      a.drivetrain, a.track_m,
      new Uint32Array(a.kf_seg), new Float64Array(a.kf_at), new Float64Array(a.kf_angle),
      new Float64Array(a.kf_turn), new Uint8Array(a.kf_is_facing),
      new Float64Array(a.kf_aim_x), new Float64Array(a.kf_aim_y));
    assertBitsEqual(bits(out), entry.bits, `plan_preview case ${index}`);
  });
});

test("the sample-count and non-finite rejections cross the binding as exceptions", () => {
  const a = dump.preview[0].args;
  const call = (samples, xs) => wasm.plan_preview(
    new Float64Array(xs ?? a.xs), new Float64Array(a.ys),
    a.max_velocity_mps, a.max_acceleration_mps2, a.max_centripetal_mps2,
    samples,
    new Uint8Array(a.modes), new Float64Array(a.tx), new Float64Array(a.ty),
    a.start_heading_rad, a.start_velocity_mps, a.end_velocity_mps,
    a.drivetrain, a.track_m,
    new Uint32Array(a.kf_seg), new Float64Array(a.kf_at), new Float64Array(a.kf_angle),
    new Float64Array(a.kf_turn), new Uint8Array(a.kf_is_facing),
    new Float64Array(a.kf_aim_x), new Float64Array(a.kf_aim_y));
  for (const samples of [-1, 0, 1, 2.9, NaN, Infinity, 100001]) {
    assert.throws(() => call(samples), /samples must be an integer in \[2, 100000\]/, `samples = ${samples}`);
  }
  assert.throws(() => call(a.samples, [1.0, NaN, 9.0, 13.0]), /waypoint 1 x must be finite/);
  assert.equal(call(2).length, 2 * wasm.preview_stride());
});

test("trench departures preserve native geometry and skip repeated start targets", () => {
  const { pack_toml: pack, robot_radius_m: radius, cases } = dump.trench;
  const handle = new wasm.PackHandle(pack, radius);
  try {
    for (const entry of cases) {
      const plan = wasm.plan_preview_routed_with_waypoints(handle, JSON.stringify(entry.request));
      try {
        assertBitsEqual(bits(plan.take_samples()), entry.bits, `trench departure ${entry.name}`);
        assert.deepEqual(Array.from(plan.take_waypoint_times()), entry.waypoint_times);
      } finally { plan.free(); }
    }
  } finally { handle.free(); }
});

test("narrow turns preserve timing, held footprints and inside crossing alignment", () => {
  assert.equal(dump.narrow.length, 5);
  for (const [index, entry] of dump.narrow.entries()) {
    const handle = new wasm.PackHandle(entry.pack_toml, entry.robot_radius_m);
    try {
      const request = JSON.stringify(entry.request);
      assertBitsEqual(bits(wasm.plan_preview_routed(handle, request)), entry.bits, `narrow ${index}`);
      const job = wasm.start_routed_preview(handle, request);
      try {
        while (!job.step(1)) { /* Finish each bounded planning step. */ }
        const plan = job.take();
        try {
          assertBitsEqual(bits(plan.take_samples()), entry.bits, `stepped narrow ${index}`);
        } finally { plan.free(); }
      } finally { job.free(); }
    } finally { handle.free(); }
  }
});

test("a crossing hold cannot hide a missed heading deadline", () => {
  const entry = dump.narrow[3];
  const request = structuredClone(entry.request);
  request.start.heading = Math.PI / 2;
  request.keyframes = [{ seg: 1, at: 0.5, angle: 0 }];
  const handle = new wasm.PackHandle(entry.pack_toml, entry.robot_radius_m);
  try {
    const json = JSON.stringify(request);
    assert.throws(() => wasm.plan_preview_routed(handle, json), /no route:/);
    assert.throws(() => wasm.plan_preview_routed_with_waypoints(handle, json), /no route:/);
    const job = wasm.start_routed_preview(handle, json);
    try {
      while (!job.step(1)) { /* Complete the plan. */ }
      assert.throws(() => job.take(), /no route:/);
    } finally { job.free(); }
  } finally { handle.free(); }
});

test("retimed matching keyframes preserve crossing holds across routed exports", () => {
  assert.equal(dump.retimed_holds.length, 2);
  for (const [index, entry] of dump.retimed_holds.entries()) {
    const handle = new wasm.PackHandle(entry.pack_toml, entry.robot_radius_m);
    const request = JSON.stringify(entry.request);
    const angle = entry.request.keyframes[1].angle;
    const check = samples => {
      assertBitsEqual(bits(samples), entry.bits, `retimed hold ${index}`);
      assert.ok(Math.abs(samples[500 * 5 + 3] - angle) < 1e-9);
      for (let i = 0; i < samples.length; i += 5) {
        if (samples[i + 1] >= 4.061 && samples[i + 1] <= 5.19) {
          assert.ok(Math.abs(samples[i + 3] - angle) < 1e-9);
        }
      }
    };
    try {
      check(wasm.plan_preview_routed(handle, request));
      for (const stepped of [false, true]) {
        let job;
        let receipt;
        try {
          if (stepped) {
            job = wasm.start_routed_preview(handle, request);
            while (!job.step(1)) {}
            receipt = job.take();
          } else receipt = wasm.plan_preview_routed_with_waypoints(handle, request);
          check(receipt.take_samples());
        } finally { receipt?.free(); job?.free(); }
      }
    } finally { handle.free(); }
  }
});

test("tied heading fractions use the last target across routed exports", () => {
  assert.equal(dump.tied_headings.length, 6);
  for (const [index, entry] of dump.tied_headings.entries()) {
    const handle = new wasm.PackHandle(entry.pack_toml, entry.robot_radius_m);
    const request = JSON.stringify(entry.request);
    const check = samples => {
      assertBitsEqual(bits(samples), entry.bits, `tied heading ${index}`);
      // fraction 0 is due before translation, so the last row carries it.
      const row = entry.fraction === 0 ? samples.length / 5 - 1 : rowAtFraction(samples, entry.fraction);
      assert.ok(Math.abs(samples[row * 5 + 3] - Math.PI / 2) < 1e-9);
      if (entry.fraction === 0) {
        const prefix = quarterTurnFromRest(entry.request);
        for (let i = 0; i < samples.length && samples[i] < prefix; i += 5) {
          assert.equal(samples[i + 1], entry.request.start.x);
          assert.equal(samples[i + 2], entry.request.start.y);
        }
      }
    };
    try {
      check(wasm.plan_preview_routed(handle, request));
      for (const stepped of [false, true]) {
        let job;
        let receipt;
        try {
          if (stepped) {
            job = wasm.start_routed_preview(handle, request);
            while (!job.step(1)) {}
            receipt = job.take();
          } else receipt = wasm.plan_preview_routed_with_waypoints(handle, request);
          check(receipt.take_samples());
        } finally { receipt?.free(); job?.free(); }
      }
    } finally { handle.free(); }
  }
});

test("fraction-zero headings align before translation across routed exports", () => {
  assert.equal(dump.start_alignment.length, 6);
  for (const [index, entry] of dump.start_alignment.entries()) {
    const handle = new wasm.PackHandle(entry.pack_toml, entry.robot_radius_m);
    const request = JSON.stringify(entry.request);
    try {
      const samples = wasm.plan_preview_routed(handle, request);
      assertBitsEqual(bits(samples), entry.bits, `start alignment ${index}`);
      const prefix = quarterTurnFromRest(entry.request);
      let stationary = 0;
      for (let i = 0; i < samples.length && samples[i] < prefix; i += 5) {
        assert.equal(samples[i + 1], entry.request.start.x);
        assert.equal(samples[i + 2], entry.request.start.y);
        stationary++;
      }
      assert.ok(stationary > 100);
      if (entry.variant === 1 && entry.request.targets[0].no_narrow_turns) {
        assert.ok(Math.abs(samples[rowAtFraction(samples, 0.5) * 5 + 3]) < 1e-9);
      }
      for (const stepped of [false, true]) {
        let job;
        let receipt;
        try {
          if (stepped) {
            job = wasm.start_routed_preview(handle, request);
            while (!job.step(1)) {}
            receipt = job.take();
          } else receipt = wasm.plan_preview_routed_with_waypoints(handle, request);
          assertBitsEqual(bits(receipt.take_samples()), entry.bits, `alignment receipt ${index}`);
          assert.deepEqual(Array.from(receipt.take_waypoint_times()), [0, samples.at(-5)]);
        } finally { receipt?.free(); job?.free(); }
      }
    } finally { handle.free(); }
  }
});


test("the top lane retains its heading, warnings and native bits across routed exports", () => {
  const entry = dump.narrow.at(-1);
  assert.equal(entry.request.start.x, 0.94);
  const handle = new wasm.PackHandle(entry.pack_toml, entry.robot_radius_m);
  const request = JSON.stringify(entry.request);
  try {
    assertBitsEqual(bits(wasm.plan_preview_routed(handle, request)), entry.bits, "top lane");
    for (const stepped of [false, true]) {
      let job;
      let receipt;
      try {
        if (stepped) {
          job = wasm.start_routed_preview(handle, request);
          while (!job.step(1)) {}
          receipt = job.take();
        } else receipt = wasm.plan_preview_routed_with_waypoints(handle, request);
        const samples = receipt.take_samples();
        assertBitsEqual(bits(samples), entry.bits, "top lane receipt");
        assert.ok(Math.abs(samples.at(-2) + 1.11) < 1e-9);
        assert.deepEqual(Array.from(receipt.take_waypoint_times()), [0, samples.at(-5)]);
        assert.deepEqual(receipt.take_warnings(), ["Leg 1: moved inward from the field edge to finish the turn safely."]);
        assert.deepEqual(receipt.take_warnings(), []);
      } finally { receipt?.free(); job?.free(); }
    }
  } finally { handle.free(); }
});


test("wasm preview headings match the native robot runtime's active references", () => {
  const { pack_toml, robot_radius_m, cases } = dump.runtime_facing;
  const handle = new wasm.PackHandle(pack_toml, robot_radius_m);
  try {
    for (const { mode, request, references, bits: expectedBits } of cases) {
      const samples = wasm.plan_preview_routed(handle, JSON.stringify(request));
      assertBitsEqual(bits(samples), expectedBits, mode);
      references.forEach(([x, y, heading], i) => {
        assert.ok(Math.hypot(samples[5 * i + 1] - x, samples[5 * i + 2] - y) < 1e-9);
        assert.ok(Math.abs(samples[5 * i + 3] - heading) < 1e-9, `${mode} sample ${i}`);
        if (mode === "point") {
          assert.ok(Math.abs(heading - Math.atan2(18 - y, 10 - x)) < 1e-12);
        }
      });
    }
  } finally {
    handle.free();
  }
});


test("waypoints that name no heading take the native robot runtime's headings", () => {
  const entry = dump.free_heading;
  const handle = new wasm.PackHandle(entry.pack_toml, entry.robot_radius_m);
  const plan = wasm.plan_preview_routed_with_waypoints(handle, JSON.stringify(entry.request));
  try {
    assertBitsEqual(bits(plan.take_samples()), entry.bits, "free heading motion");
    const headings = Array.from(plan.take_waypoint_headings());
    assert.deepEqual(headings, entry.waypoint_headings);
    entry.robot_headings.forEach((heading, i) => assert.ok(Math.abs(headings[i] - heading) < 1e-9, `waypoint ${i}`));
  } finally { plan.free(); handle.free(); }
});

test("junction heading receipts match the native two-second aim wait", () => {
  const entry = dump.runtime_wait;
  const handle = new wasm.PackHandle(entry.pack_toml, entry.robot_radius_m);
  const plan = wasm.plan_preview_routed_with_waypoints(handle, JSON.stringify(entry.request));
  try {
    assertBitsEqual(bits(plan.take_samples()), entry.bits, "wait motion");
    assert.deepEqual(Array.from(plan.take_waypoint_times()), entry.waypoint_times);
    const headings = plan.take_waypoint_headings();
    assert.deepEqual(Array.from(headings), entry.waypoint_headings);
    entry.wait_headings.forEach((heading) => assert.ok(Math.abs(headings[1] - heading) < 1e-12));
    assert.equal(plan.take_waypoint_headings().length, 0);
  } finally { plan.free(); handle.free(); }
});


test("slow aimed legs keep step(1) bounded and can be dropped between steps", () => {
  const entry = dump.runtime_wait;
  const handle = new wasm.PackHandle(entry.pack_toml, entry.robot_radius_m);
  const request = { ...entry.request, targets: [{ x: 8, y: 3, constraints: { max_velocity_mps: 0.00001 } }],
    keyframes: [{ seg: 1, at: 0, aim: [8, 8] }], samples: 240 };
  let worst = 0;
  try {
    for (const capped of [false, true]) {
      const frame = request.keyframes[0];
      if (capped) frame.turn_rate = 0.1;
      const job = wasm.start_routed_preview(handle, JSON.stringify(request));
      try {
        for (let i = 0; i < 8; i++) {
          const start = performance.now();
          const done = job.step(1);
          const elapsed = performance.now() - start;
          worst = Math.max(worst, elapsed);
          assert.ok(elapsed < 250, `step(1) took ${elapsed} ms`);
          assert.equal(done, false);
        }
      } finally { job.free(); }
    }
    delete request.keyframes[0].turn_rate;
    const start = performance.now();
    const samples = wasm.plan_preview_routed(handle, JSON.stringify(request));
    const elapsed = performance.now() - start;
    assert.ok(elapsed < 250, `whole uncapped preview took ${elapsed} ms`);
    for (let i = 0; i < samples.length; i += 5) {
      assert.ok(Math.abs(samples[i + 3] - Math.atan2(8 - samples[i + 2], 8 - samples[i + 1])) < 1e-12);
    }
    console.log(`slow aimed leg wasm: worst step(1) ${worst.toFixed(3)} ms; whole uncapped preview ${elapsed.toFixed(3)} ms`);
  } finally { handle.free(); }
});

test("fuzzed shipped routes hold every narrow interval or surface a leg warning", () => {
  assert.equal(dump.narrow_routes.cases.length, 25);
  for (const [caseIndex, entry] of dump.narrow_routes.cases.entries()) {
    const handle = new wasm.PackHandle(dump.narrow_routes.pack_toml, entry.radius);
    try {
      assertBitsEqual(bits(wasm.plan_preview_routed(handle, JSON.stringify(entry.request))),
        entry.bits, `narrow route ${caseIndex}`);
      for (const stepped of [false, true]) {
        let plan;
        if (stepped) {
          const job = wasm.start_routed_preview(handle, JSON.stringify(entry.request));
          try {
            while (!job.step(1)) { /* Each step may finish one planning unit. */ }
            plan = job.take();
          } finally { job.free(); }
        } else {
          plan = wasm.plan_preview_routed_with_waypoints(handle, JSON.stringify(entry.request));
        }
        try {
          const samples = plan.take_samples();
          const warnings = Array.from(plan.take_warnings());
          assertBitsEqual(bits(samples), entry.bits, `narrow route ${caseIndex}, stepped=${stepped}`);
          assert.deepEqual(Array.from(plan.take_waypoint_times()), entry.times);
          assert.ok(entry.times.at(-1) <= entry.baseline_times.at(-1) + 1e-9,
            `narrow route ${caseIndex}: drive time grew`);
          assert.deepEqual(warnings, entry.warnings);
          for (const [index, leg] of entry.narrow_pairs) {
            const turn = Math.abs(samples[(index + 1) * 5 + 3] - samples[index * 5 + 3]);
            assert.ok(turn < 1e-8 || warnings.some(w => w.startsWith(`Leg ${leg}:`)),
              `route ${caseIndex}, leg ${leg}, sample ${index}: silent narrow turn`);
          }
        } finally { plan.free(); }
      }
    } finally { handle.free(); }
  }
});


test("certified short legs keep their original drive time near boundaries and obstacles", () => {
  assert.equal(dump.clear_short_legs.length, 128);
  for (const [index, entry] of dump.clear_short_legs.entries()) {
    const handle = new wasm.PackHandle(entry.pack_toml, entry.radius);
    try {
      const original = wasm.plan_preview_routed_with_waypoints(handle,
        JSON.stringify({ ...entry.request, obstacle_margin_m: 0 }));
      const originalTimes = Array.from(original.take_waypoint_times());
      const originalBits = bits(original.take_samples());
      original.free();
      for (const stepped of [false, true]) {
        let plan;
        if (stepped) {
          const job = wasm.start_routed_preview(handle, JSON.stringify(entry.request));
          while (!job.step(1)) {}
          plan = job.take();
          job.free();
        } else {
          plan = wasm.plan_preview_routed_with_waypoints(handle, JSON.stringify(entry.request));
        }
        try {
          assert.deepEqual(Array.from(plan.take_waypoint_times()), originalTimes, `case ${index}`);
          assertBitsEqual(bits(plan.take_samples()), entry.bits, `clear short leg ${index}`);
          assert.deepEqual(plan.take_warnings(), entry.warnings);
          if (entry.warnings.some((warning) => warning.includes("turning in a narrow spot was needed"))) {
            assertBitsEqual(entry.bits, originalBits, `unchanged clear short leg ${index}`);
          }
        } finally {
          plan.free();
        }
      }
    } finally {
      handle.free();
    }
  }
});
