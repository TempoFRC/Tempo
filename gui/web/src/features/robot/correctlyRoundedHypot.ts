// sqrt(x^2 + y^2) rounded once to the nearest double, ties to even: the bits
// the planner's hypot returns, since a correctly rounded result is unique.
// Math.hypot rounds some arguments to the neighboring double, and differently
// by engine, so a planning radius taken from it can differ from the radius the
// robot code hands the planner. The sum of squares and its square root are
// computed exactly in integers.

/** |v| = m * 2^e with m an integer below 2^53 */
function decompose(v: number): { m: bigint; e: number } {
  const view = new DataView(new ArrayBuffer(8));
  view.setFloat64(0, v);
  const bits = view.getBigUint64(0) & 0x7fff_ffff_ffff_ffffn;
  const biased = Number(bits >> 52n);
  const fraction = bits & 0xf_ffff_ffff_ffffn;
  return biased === 0 ? { m: fraction, e: -1074 } : { m: fraction | (1n << 52n), e: biased - 1075 };
}

/** floor(sqrt(n)) for n >= 0 */
function isqrt(n: bigint): bigint {
  if (n < 2n) return n;
  let x = 1n << BigInt(Math.ceil(n.toString(2).length / 2));
  for (;;) {
    const next = (x + n / x) >> 1n;
    if (next >= x) return x;
    x = next;
  }
}

export function correctlyRoundedHypot(x: number, y: number): number {
  if (Math.abs(x) === Infinity || Math.abs(y) === Infinity) return Infinity;
  if (Number.isNaN(x) || Number.isNaN(y)) return NaN;
  const a = decompose(x), b = decompose(y);
  if (a.m === 0n) return Math.abs(y);
  if (b.m === 0n) return Math.abs(x);
  // x^2 + y^2 = s * 4^e exactly
  const e = Math.min(a.e, b.e);
  const s = ((a.m * a.m) << BigInt(2 * (a.e - e))) + ((b.m * b.m) << BigInt(2 * (b.e - e)));
  // t = s * 4^k carries at least 112 bits, so its root r carries at least 56:
  // hypot = (r + f) * 2^(e - k) with 0 <= f < 1, and f > 0 exactly when inexact
  const k = Math.max(0, Math.ceil((112 - s.toString(2).length) / 2));
  const t = s << BigInt(2 * k);
  const r = isqrt(t);
  const inexact = r * r !== t;
  const scale = e - k;
  const lead = r.toString(2).length - 1 + scale;
  // the unit of the last kept bit: 2^-52 of the leading bit, or the subnormal unit
  const unit = Math.max(lead - 52, -1074);
  const shift = BigInt(unit - scale);
  let q = r >> shift;
  const rest = r - (q << shift);
  const half = 1n << (shift - 1n);
  if (rest > half || (rest === half && (inexact || (q & 1n) === 1n))) q += 1n;
  // q <= 2^53 and the power of two is exact, so the product is the rounded value
  return unit > 971 ? Number(q) * 2 ** 971 * 2 ** (unit - 971) : Number(q) * 2 ** unit;
}
