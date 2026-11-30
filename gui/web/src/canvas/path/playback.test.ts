import { createPlaybackClock } from "./playback";

test("advances by wall-clock dt and reports only elapsed playback", () => {
  const clock = createPlaybackClock();
  expect(clock.advance(1, 0.5, 5)).toEqual({ time: 1.5, elapsedFrom: 1 });
  expect(clock.advance(1.5, 0, 5)).toEqual({ time: 1.5 });
});

test("wraps overshoot modulo duration without replaying commands across a loop", () => {
  const clock = createPlaybackClock();
  const step = clock.advance(4.8, 0.5, 5);
  expect(step.time).toBeCloseTo(0.3);
  expect(step.elapsedFrom).toBeUndefined();
  clock.advance(step.time, 10.5, 5);
  expect(step.time).toBeCloseTo(0.8);
  expect(step.elapsedFrom).toBeUndefined();
});

test("every rendered phase matches elapsed time over durations, frame rates and playback speeds", () => {
  for (const fps of [30, 59.94, 60, 90, 120, 144]) {
    for (const duration of [1 / fps, 1 / 144, 0.1, 0.25, 0.5, 1, 1.001, 1.3, 2.35, 5]) for (const speed of [0.25, 0.5, 1, 2, 4]) {
      const clock = createPlaybackClock(), dt = speed / fps;
      let cursor = 0, previousCycle = 0;
      for (let frame = 1; frame <= Math.ceil(32 * duration / dt); frame++) {
        const elapsed = frame * dt, cycle = Math.floor(elapsed / duration + 1e-9);
        const expected = Math.abs(elapsed - cycle * duration) < 1e-9 ? 0 : elapsed % duration;
        const step = clock.advance(cursor, dt, duration);
        expect(step.time, `${duration}s, ${fps}Hz, ${speed}x, frame ${frame}`).toBeCloseTo(expected, 9);
        if (cycle > previousCycle) expect(step.elapsedFrom).toBeUndefined();
        cursor = step.time; previousCycle = cycle;
      }
    }
  }
});

test("variable display intervals preserve phase across multiple loops per frame", () => {
  let seed = 169;
  const random = () => (seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 2 ** 32;
  for (let trial = 0; trial < 100; trial++) {
    const clock = createPlaybackClock(), duration = 1 / 144 + random() * 5;
    let cursor = 0, elapsed = 0, loops = 0;
    for (let frame = 0; frame < 1000; frame++) {
      const dt = 0.001 + random() * 4;
      elapsed += dt;
      const nextLoops = Math.floor(elapsed / duration);
      const step = clock.advance(cursor, dt, duration);
      expect(step.time).toBeCloseTo(elapsed % duration, 9);
      if (nextLoops > loops) expect(step.elapsedFrom).toBeUndefined();
      cursor = step.time; loops = nextLoops;
    }
  }
});

test("clock results retain one identity while playing, paused, seeking and wrapping", () => {
  const clock = createPlaybackClock(), identities = new Set();
  let cursor = 0;
  for (let frame = 0; frame < 1000; frame++) {
    if (frame % 100 === 0) clock.reset();
    const step = clock.advance(cursor, frame % 2 ? 0 : 4 / 30, 0.1);
    identities.add(step); cursor = step.time;
  }
  expect(identities.size).toBe(1);
});

test("a seek to the same endpoint discards accumulated playback time", () => {
  const clock = createPlaybackClock();
  clock.advance(4.8, 0.5, 5);
  clock.reset();
  expect(clock.advance(5, 0.5, 5)).toEqual({ time: 0.5 });
});

test("non-looping playback stops at the endpoint and preserves the elapsed interval", () => {
  expect(createPlaybackClock().advance(0.04, 4 / 30, 0.1, false)).toEqual({ time: 0.1, elapsedFrom: 0.04 });
});

test("holds still on an empty plan", () => {
  expect(createPlaybackClock().advance(1, 0.5, 0)).toEqual({ time: 1 });
});
