import { describe, expect, test } from "vitest";
import { correctlyRoundedHypot } from "./correctlyRoundedHypot";

const view = new DataView(new ArrayBuffer(8));
function fromBits(hex: string): number {
  view.setBigUint64(0, BigInt(`0x${hex}`));
  return view.getFloat64(0);
}
function toBits(v: number): string {
  view.setFloat64(0, v);
  return view.getBigUint64(0).toString(16).padStart(16, "0");
}

/** |v| = m * 2^e exactly */
function exact(v: number): { m: bigint; e: number } {
  view.setFloat64(0, Math.abs(v));
  const bits = view.getBigUint64(0);
  const biased = Number(bits >> 52n);
  const fraction = bits & 0xf_ffff_ffff_ffffn;
  return biased === 0 ? { m: fraction, e: -1074 } : { m: fraction | (1n << 52n), e: biased - 1075 };
}

function neighbor(v: number, step: 1n | -1n): number {
  view.setFloat64(0, v);
  view.setBigUint64(0, view.getBigUint64(0) + step);
  return view.getFloat64(0);
}

/** true when h is the double nearest sqrt(x^2 + y^2), ties to even, checked in integers */
function roundsCorrectly(x: number, y: number, h: number): boolean {
  const below = neighbor(h, -1n), above = neighbor(h, 1n);
  const parts = [exact(x), exact(y), exact(below), exact(h), exact(above)];
  const base = Math.min(...parts.map((p) => p.e)) - 1;
  const at = (p: { m: bigint; e: number }) => p.m << BigInt(p.e - base);
  const [ix, iy, ib, ih, ia] = parts.map(at);
  // in units of 2^base: the squares sit at 4^base, the midpoints at 2^(base - 1)
  const sum4 = (ix * ix + iy * iy) * 4n;
  const low = ib + ih, high = ih + ia;
  const even = (exact(h).m & 1n) === 0n;
  const aboveLow = even ? sum4 >= low * low : sum4 > low * low;
  const belowHigh = even ? sum4 <= high * high : sum4 < high * high;
  return aboveLow && belowHigh;
}

describe("correctlyRoundedHypot", () => {
  // MPFR's bits; Math.hypot or glibc rounds several of these to the neighbor
  test.each([
    ["bfaf269a9d53a958", "bfb54243e0f42c04", "3fba5a9db05162bf"],
    ["bfa19e17496d0320", "bfbd666bcf1dd5c0", "3fbeb0fcadc93584"],
    ["c01ffeced1ce825b", "bffffeced1ce825c", "40207d721d5e6a5e"],
    ["c00fd23868bc5b9b", "c000000000000000", "4011cf0163b6482c"],
    ["000e779e1bd4ad3f", "0006d568c1f6fbab", "0010000000000000"],
    ["3fe75691ab6ddaea", "3e8b464c3fae4e37", "3fe75691ab6ddbe9"],
    ["4008000000000000", "4010000000000000", "4014000000000000"],
    ["7fe0000000000000", "7fe0000000000000", "7fe6a09e667f3bcd"],
    ["7fefffffffffffff", "7fefffffffffffff", "7ff0000000000000"],
  ])("hypot(%s, %s) is %s", (x, y, want) => {
    expect(toBits(correctlyRoundedHypot(fromBits(x), fromBits(y)))).toBe(want);
  });

  test("zeros, infinities and NaN", () => {
    expect(correctlyRoundedHypot(0, -0)).toBe(0);
    expect(correctlyRoundedHypot(-3, 0)).toBe(3);
    expect(correctlyRoundedHypot(Number.NaN, Infinity)).toBe(Infinity);
    expect(correctlyRoundedHypot(Number.NaN, 1)).toBeNaN();
  });

  test("random arguments round to the nearest double", () => {
    let state = 0x2545f4914f6cdd1dn;
    const next = () => {
      state ^= (state << 13n) & 0xffff_ffff_ffff_ffffn;
      state ^= state >> 7n;
      state ^= (state << 17n) & 0xffff_ffff_ffff_ffffn;
      return state;
    };
    for (let i = 0; i < 20000; i++) {
      // bumper-scale values, then any finite magnitudes with nearby or distant exponents
      const x = i % 2 === 0 ? (Number(next() >> 11n) / 2 ** 53 - 0.5) * 2 : fromBits((next() & 0x7fef_ffff_ffff_ffffn).toString(16));
      const y = i % 4 < 2 ? (Number(next() >> 11n) / 2 ** 53 - 0.5) * 2 : x * (1 + Number(next() >> 11n) / 2 ** 60);
      const h = correctlyRoundedHypot(x, y);
      if (!Number.isFinite(h)) continue;
      expect(roundsCorrectly(x, y, h), `hypot(${x}, ${y}) = ${h}`).toBe(true);
    }
  });
});
