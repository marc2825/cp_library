/* long double（x86-64 の x87 拡張倍精度：仮数 64 ビット・指数 15 ビット）を BigInt で再現する。数値解析のページの土台。
 * 四則演算・fma・sqrt・frexp・ldexp・10 進の読み書きは IEEE 754 の最近接偶数丸め（非正規化数・±0・±∞・NaN を含む）で、
 * C++（g++ / glibc）の long double とビット単位で一致する。exp と log1p は正しく丸めた値を返す。glibc の expl・log1pl は
 * x87 の命令を使うので、まれに最後の 1 ulp が違う（ページではそう書いている）。
 * あわせて、有理数（BigInt の分数、Boost の cpp_rational の代わり）と、cp::rational_from_binary・rational_to_long_double を置く。
 * Node でも読める（module.exports）。ブラウザでは window.LongDouble。
 */
(function (root) {
  "use strict";
  // 値は {c, neg, m, e}。c は "f"（有限）・"i"（∞）・"n"（NaN）。有限なら (−1)^neg · m · 2^e（m は 0 以上の BigInt）。
  // 正規化：m = 0（±0、e = 0）か、2^63 ≤ m < 2^64 かつ EMIN ≤ e ≤ EMAX、または e = EMIN かつ m < 2^63（非正規化数）。
  const EMIN = -16445, EMAX = 16320, TOP = 1n << 63n, LIMIT = 1n << 64n;
  const bitlen = x => (x === 0n ? 0 : x.toString(2).length);
  const fin = (neg, m, e) => ({c: "f", neg, m, e});
  const zero = (neg = false) => fin(neg, 0n, 0);
  const inf = (neg = false) => ({c: "i", neg, m: 0n, e: 0});
  const NAN = {c: "n", neg: false, m: 0n, e: 0};
  const isNaN = x => x.c === "n", isInf = x => x.c === "i", isFinite = x => x.c === "f", isZero = x => x.c === "f" && x.m === 0n;
  const shl = (x, k) => (k >= 0 ? x << BigInt(k) : x >> BigInt(-k));

  // num / den · 2^sh（num ≥ 0、den > 0）を最近接偶数で丸める。上へ溢れたら ∞、下へは非正規化数を経て ±0。
  function round(neg, num, den = 1n, sh = 0) {
    if (num === 0n) return zero(neg);
    let e = bitlen(num) - bitlen(den) + sh - 64;
    const part = k => { const s = sh - k; return s >= 0 ? [num << BigInt(s), den] : [num, den << BigInt(-s)]; };
    let [a, b] = part(e), m = a / b;
    while (m >= LIMIT) { ++e; [a, b] = part(e); m = a / b; }
    while (m < TOP && e > EMIN) { --e; [a, b] = part(e); m = a / b; }
    if (e < EMIN) { e = EMIN; [a, b] = part(e); m = a / b; }
    const r = a - m * b;
    if (2n * r > b || (2n * r === b && (m & 1n))) ++m;
    if (m === LIMIT) { m = TOP; ++e; }
    if (e > EMAX) return inf(neg);
    return m === 0n ? zero(neg) : fin(neg, m, e);
  }
  // 有限値の正確な有理数 [分子（符号つき）, 分母]
  function rational(x) {
    if (!isFinite(x)) throw Error("有限の値ではありません");
    const s = x.neg ? -x.m : x.m;
    return x.e >= 0 ? [s << BigInt(x.e), 1n] : [s, 1n << BigInt(-x.e)];
  }
  const fromRational = (num, den = 1n) => (den < 0n ? fromRational(-num, -den) : round(num < 0n, num < 0n ? -num : num, den));
  const fromInt = n => fromRational(BigInt(n));
  function fromNumber(v) { // double をそのまま（正確に）
    if (Number.isNaN(v)) return NAN;
    if (!Number.isFinite(v)) return inf(v < 0);
    if (v === 0) return zero(Object.is(v, -0));
    let s = 0, x = Math.abs(v);
    while (!Number.isInteger(x)) { x *= 2; --s; }
    return round(v < 0, BigInt(x), 1n, s);
  }

  // ---- 四則演算・fma・sqrt -------------------------------------------------------------------------
  function add(x, y) {
    if (isNaN(x) || isNaN(y)) return NAN;
    if (isInf(x) || isInf(y)) {
      if (isInf(x) && isInf(y)) return x.neg === y.neg ? x : NAN;
      return isInf(x) ? x : y;
    }
    if (x.m === 0n && y.m === 0n) return zero(x.neg && y.neg);
    if (x.m === 0n) return y;
    if (y.m === 0n) return x;
    const e = Math.min(x.e, y.e), s = (x.neg ? -x.m : x.m) * (1n << BigInt(x.e - e)) + (y.neg ? -y.m : y.m) * (1n << BigInt(y.e - e));
    if (s === 0n) return zero(false);
    return round(s < 0n, s < 0n ? -s : s, 1n, e);
  }
  const neg = x => (isNaN(x) ? x : {...x, neg: !x.neg});
  const sub = (x, y) => add(x, neg(y));
  function mul(x, y) {
    if (isNaN(x) || isNaN(y)) return NAN;
    const n = x.neg !== y.neg;
    if (isInf(x) || isInf(y)) return isZero(x) || isZero(y) ? NAN : inf(n);
    return round(n, x.m * y.m, 1n, x.e + y.e);
  }
  function div(x, y) {
    if (isNaN(x) || isNaN(y)) return NAN;
    const n = x.neg !== y.neg;
    if (isInf(x)) return isInf(y) ? NAN : inf(n);
    if (isInf(y)) return zero(n);
    if (y.m === 0n) return x.m === 0n ? NAN : inf(n);
    return round(n, x.m, y.m, x.e - y.e);
  }
  function fma(a, b, c) { // a · b + c を 1 回だけ丸める（glibc の fmal と同じ）
    if (isNaN(a) || isNaN(b) || isNaN(c)) return NAN;
    const pn = a.neg !== b.neg;
    if (isInf(a) || isInf(b)) {
      if (isZero(a) || isZero(b)) return NAN;
      return isInf(c) && c.neg !== pn ? NAN : inf(pn);
    }
    if (isInf(c)) return c;
    const pm = a.m * b.m, pe = a.e + b.e;
    if (pm === 0n && c.m === 0n) return zero(pn && c.neg);
    if (pm === 0n) return c;
    if (c.m === 0n) return round(pn, pm, 1n, pe);
    const e = Math.min(pe, c.e), s = (pn ? -pm : pm) * (1n << BigInt(pe - e)) + (c.neg ? -c.m : c.m) * (1n << BigInt(c.e - e));
    if (s === 0n) return zero(false);
    return round(s < 0n, s < 0n ? -s : s, 1n, e);
  }
  function isqrt(n) {
    if (n < 2n) return n;
    let x = 1n << BigInt(Math.ceil(bitlen(n) / 2)), y;
    while ((y = (x + n / x) >> 1n) < x) x = y;
    return x;
  }
  function sqrt(x) { // 正しく丸めた平方根（x87 の fsqrt と同じ）
    if (isNaN(x)) return x;
    if (x.m === 0n && isFinite(x)) return x; // ±0
    if (x.neg) return NAN;
    if (isInf(x)) return x;
    let k = 140;
    if ((((x.e - k) % 2) + 2) % 2) ++k;
    const N = x.m << BigInt(k), r = isqrt(N), e = (x.e - k) / 2;
    // r は 70 ビット以上あるので、割り切れないなら r + 1/2 と同じ側へ丸まる
    return r * r === N ? round(false, r, 1n, e) : round(false, 2n * r + 1n, 2n, e);
  }

  // ---- 比較・符号 ----------------------------------------------------------------------------------
  // 大小（−1・0・1）。NaN を含むなら null。+0 と −0 は等しい。
  function cmp(x, y) {
    if (isNaN(x) || isNaN(y)) return null;
    const sx = isZero(x) ? 0 : x.neg ? -1 : 1, sy = isZero(y) ? 0 : y.neg ? -1 : 1;
    if (sx !== sy) return sx < sy ? -1 : 1;
    if (sx === 0) return 0;
    let r;
    if (isInf(x) || isInf(y)) r = isInf(x) && isInf(y) ? 0 : isInf(x) ? 1 : -1;
    else r = x.e !== y.e ? (x.e < y.e ? -1 : 1) : x.m === y.m ? 0 : x.m < y.m ? -1 : 1;
    return sx < 0 ? -r : r;
  }
  const lt = (x, y) => cmp(x, y) === -1, le = (x, y) => { const r = cmp(x, y); return r === -1 || r === 0; };
  const gt = (x, y) => cmp(x, y) === 1, ge = (x, y) => { const r = cmp(x, y); return r === 1 || r === 0; };
  const eq = (x, y) => cmp(x, y) === 0;
  const same = (x, y) => x.c === y.c && (x.c === "n" || (x.neg === y.neg && x.m === y.m && x.e === y.e)); // ビットまで同じ
  const abs = x => (isNaN(x) ? x : {...x, neg: false});
  const copysign = (x, y) => ({...x, neg: y.neg});
  const signbit = x => x.neg;
  const min = (a, b) => (lt(b, a) ? b : a); // std::min
  const max = (a, b) => (lt(a, b) ? b : a); // std::max

  // ---- frexp・ldexp --------------------------------------------------------------------------------
  function frexp(x) { // [仮数（[0.5, 1)）, 指数]。0・∞・NaN はそのまま、指数 0
    if (!isFinite(x) || x.m === 0n) return [x, 0];
    const L = bitlen(x.m);
    return [fin(x.neg, x.m << BigInt(64 - L), -64), x.e + L];
  }
  const ldexp = (x, n) => (!isFinite(x) || x.m === 0n ? x : round(x.neg, x.m, 1n, x.e + n));

  // ---- exp・log1p（正しく丸める） ------------------------------------------------------------------
  // 2^W 倍の固定小数点。atanh(p / q) · 2^W（|p / q| ≤ 1/3）を、切り捨ての誤差を項ごとに 1 以下で
  function atanhFixed(p, q, W) {
    const s = p < 0n ? -1n : 1n;
    p *= s;
    let sum = 0n, pow = (p << BigInt(W)) / q, i = 1n, terms = 0;
    const p2 = p * p, q2 = q * q;
    while (pow) { sum += pow / i; pow = pow * p2 / q2; i += 2n; ++terms; }
    return [s * sum, terms + 2];
  }
  const ln2Fixed = W => { const [v, err] = atanhFixed(1n, 3n, W + 2); return [v >> 1n, err]; }; // 2·atanh(1/3)
  // 区間 [V − E, V + E] · 2^sh の両端が同じ値に丸まれば、それが正しく丸めた値
  function settle(neg, V, E, sh) {
    if (V - E <= 0n) return null;
    const lo = round(neg, V - E, 1n, sh), hi = round(neg, V + E, 1n, sh);
    return same(lo, hi) ? lo : null;
  }
  function exp(x) {
    if (isNaN(x)) return x;
    if (isInf(x)) return x.neg ? zero() : x;
    if (x.m === 0n) return fromInt(1);
    const v = toNumber(x);
    if (v > 11357) return inf();
    if (v < -11400) return zero();
    const [num, den] = rational(x); // den は 2 の冪
    for (let W = 160; ; W += 128) {
      const [L, le] = ln2Fixed(W), X = (num << BigInt(W)) / den - (num < 0n && ((num << BigInt(W)) % den) ? 1n : 0n);
      const k = BigInt(Math.round(v / Math.LN2));
      const R = X - k * L; // r · 2^W、|r| ≲ 0.35
      let sum = 1n << BigInt(W), term = sum, n = 1n, terms = 0;
      while (term) { term = term * R / (n << BigInt(W)); sum += term; ++n; ++terms; }
      const absK = k < 0n ? -k : k, E = (absK + 2n) * BigInt(le) * 2n + BigInt(terms) * 2n + 8n;
      const got = settle(false, sum, E, Number(k) - W);
      if (got) return got;
    }
  }
  function log1p(x) { // x ≥ −1
    if (isNaN(x)) return x;
    if (isInf(x)) return x.neg ? NAN : x;
    if (x.m === 0n) return x;
    const [num, den] = rational(x); // y = 1 + x = (den + num) / den
    const yn = den + num;
    if (yn < 0n) return NAN;
    if (yn === 0n) return inf(true);
    // y = 2^k · z、z ∈ [2/3, 4/3)。log y = k·log 2 + 2·atanh((z − 1) / (z + 1))
    let k = bitlen(yn) - bitlen(den);
    const zOf = kk => (kk >= 0 ? [yn, den << BigInt(kk)] : [yn << BigInt(-kk), den]);
    let [zn, zd] = zOf(k);
    while (3n * zn >= 4n * zd) { ++k; [zn, zd] = zOf(k); }
    while (3n * zn < 2n * zd) { --k; [zn, zd] = zOf(k); }
    const tp = zn - zd, tq = zn + zd;
    // 結果が小さいときは、その桁まで固定小数点の桁を足す
    const small = k === 0 ? Math.max(0, bitlen(tq) - bitlen(tp < 0n ? -tp : tp)) : 0;
    for (let W = 160 + small; ; W += 128) {
      const [A, ae] = atanhFixed(tp, tq, W), [L, le] = ln2Fixed(W);
      const V = BigInt(k) * L + 2n * A, E = BigInt(Math.abs(k) + 1) * BigInt(le) + 2n * BigInt(ae) + 4n;
      const got = settle(V < 0n, V < 0n ? -V : V, E, -W);
      if (got) return got;
    }
  }

  // ---- 10 進の読み書き -----------------------------------------------------------------------------
  // 10 進の文字列 → long double（strtold と同じ丸め）。inf・-inf・nan も読む。読めなければ null。
  function parse(text) {
    const s = String(text).trim();
    const word = /^([-+]?)(inf|infinity|nan)$/i.exec(s);
    if (word) return word[2].toLowerCase() === "nan" ? NAN : inf(word[1] === "-");
    const m = /^([-+]?)(\d*)(?:\.(\d*))?(?:[eE]([-+]?\d+))?$/.exec(s);
    if (!m || !(m[2] || m[3])) return null;
    const negative = m[1] === "-", digits = ((m[2] || "") + (m[3] || "")).replace(/^0+/, "");
    if (!digits) return zero(negative);
    const e = Number(m[4] || 0) - (m[3] || "").length;
    if (!Number.isSafeInteger(e)) return e > 0 ? inf(negative) : zero(negative);
    const top = e + digits.length; // 値は [10^(top−1), 10^top)
    if (top > 4935) return inf(negative);
    if (top < -4960) return zero(negative);
    const n = BigInt(digits);
    return e >= 0 ? round(negative, n * 10n ** BigInt(e), 1n) : round(negative, n, 10n ** BigInt(-e));
  }
  // 正の有理数 num / den を有効 p 桁に丸めた [桁の文字列, 先頭の桁の位 k]（値 ≈ 0.d1d2… · 10^(k+1)）
  function decimal(num, den, p) {
    let k = Math.floor((bitlen(num) - bitlen(den)) * 0.30102999566398120);
    const ge10 = j => (j >= 0 ? num >= den * 10n ** BigInt(j) : num * 10n ** BigInt(-j) >= den);
    while (!ge10(k)) --k;
    while (ge10(k + 1)) ++k;
    const s = k - p + 1; // 値 / 10^s を整数へ
    let [a, b] = s >= 0 ? [num, den * 10n ** BigInt(s)] : [num * 10n ** BigInt(-s), den];
    let d = a / b;
    const r = a - d * b;
    if (2n * r > b || (2n * r === b && (d & 1n))) ++d;
    if (d === 10n ** BigInt(p)) { d /= 10n; ++k; }
    return [d.toString(), k];
  }
  function plain(digits, k) { // JS の Number の文字列と同じ書き方（10^−7 ≤ 値 < 10^21 は固定小数点）
    digits = digits.replace(/0+$/, "") || "0";
    if (k >= -7 && k < 21) {
      if (k < 0) return "0." + "0".repeat(-k - 1) + digits;
      if (digits.length <= k + 1) return digits + "0".repeat(k + 1 - digits.length);
      return digits.slice(0, k + 1) + "." + digits.slice(k + 1);
    }
    return digits[0] + (digits.length > 1 ? "." + digits.slice(1) : "") + "e" + (k < 0 ? "-" : "+") + Math.abs(k);
  }
  // 読み直すと同じ値になる最短の 10 進（最大 21 桁）
  function str(x) {
    if (isNaN(x)) return "nan";
    if (isInf(x)) return x.neg ? "-inf" : "inf";
    if (x.m === 0n) return x.neg ? "-0" : "0";
    const [n, d] = rational(abs(x));
    for (let p = 1; p <= 21; ++p) {
      const [digits, k] = decimal(n, d, p), text = plain(digits, k);
      if (p === 21 || same(parse(text), abs(x))) return (x.neg ? "-" : "") + text;
    }
  }
  // printf("%.pLg") と同じ（std::setprecision(p) の既定の出力）
  function g(x, p = 6) {
    if (isNaN(x)) return x.neg ? "-nan" : "nan";
    if (isInf(x)) return x.neg ? "-inf" : "inf";
    if (x.m === 0n) return x.neg ? "-0" : "0";
    const [n, d] = rational(abs(x));
    return gDigits(x.neg ? "-" : "", n, d, p);
  }
  // 有理数 num / den を %.pLg の形で（図の説明用。long double の範囲を超えてもよい）
  function gq(num, den = 1n, p = 6) {
    if (den < 0n) { num = -num; den = -den; }
    if (num === 0n) return "0";
    return gDigits(num < 0n ? "-" : "", num < 0n ? -num : num, den, p);
  }
  function gDigits(sign, n, d, p) {
    p = Math.max(1, p);
    const [digits, k] = decimal(n, d, p);
    if (k < -4 || k >= p) {
      const rest = digits.slice(1).replace(/0+$/, "");
      return `${sign}${digits[0]}${rest ? "." + rest : ""}e${k < 0 ? "-" : "+"}${String(Math.abs(k)).padStart(2, "0")}`;
    }
    let text = k >= 0 ? digits.slice(0, k + 1) + "." + digits.slice(k + 1) : "0." + "0".repeat(-k - 1) + digits;
    if (text.includes(".")) text = text.replace(/0+$/, "").replace(/\.$/, "");
    return sign + text;
  }
  // 比較用の正規形：仮数を 64 ビットにそろえた M·2^E（frexpl の仮数 · 2^64 と、指数 − 64）
  function key(x) {
    if (isNaN(x)) return "nan";
    if (isInf(x)) return x.neg ? "-inf" : "inf";
    if (x.m === 0n) return x.neg ? "-0" : "0";
    const L = bitlen(x.m);
    return `${x.neg ? "-" : ""}${x.m << BigInt(64 - L)}p${x.e - (64 - L)}`;
  }
  function toNumber(x) { // 図を描くための近似（double）
    if (isNaN(x)) return NaN;
    if (isInf(x)) return x.neg ? -Infinity : Infinity;
    const L = bitlen(x.m), top = Number(shl(x.m, 53 - L)), e = x.e + L - 53, h = Math.trunc(e / 2);
    const v = top * 2 ** h * 2 ** (e - h);
    return x.neg ? -v : v;
  }

  // ---- 有理数（BigInt の既約分数、分母 > 0） ------------------------------------------------------
  const gcd = (a, b) => { if (a < 0n) a = -a; if (b < 0n) b = -b; while (b) [a, b] = [b, a % b]; return a; };
  function Q(n, d = 1n) {
    n = BigInt(n); d = BigInt(d);
    if (d === 0n) throw Error("分母が 0");
    if (d < 0n) { n = -n; d = -d; }
    const k = gcd(n, d) || 1n;
    return {n: n / k, d: d / k};
  }
  const R = {
    of: Q,
    add: (x, y) => Q(x.n * y.d + y.n * x.d, x.d * y.d),
    sub: (x, y) => Q(x.n * y.d - y.n * x.d, x.d * y.d),
    mul: (x, y) => Q(x.n * y.n, x.d * y.d),
    div: (x, y) => Q(x.n * y.d, x.d * y.n),
    neg: x => ({n: -x.n, d: x.d}),
    abs: x => ({n: x.n < 0n ? -x.n : x.n, d: x.d}),
    sign: x => (x.n > 0n ? 1 : x.n < 0n ? -1 : 0),
    cmp: (x, y) => { const l = x.n * y.d, r = y.n * x.d; return l < r ? -1 : l > r ? 1 : 0; },
    isZero: x => x.n === 0n,
    str: x => (x.d === 1n ? String(x.n) : `${x.n}/${x.d}`),
    // cp::rational_from_binary：有限の long double の正確な値
    fromBinary: x => { if (!isFinite(x)) throw {kind: "invalid_argument", message: "finite binary value required"}; const [n, d] = rational(x); return Q(n, d); },
    // cp::rational_to_long_double：分子と分母を上位 61 ビットに切り詰めて long double で割り、ldexp で戻す
    toBinary(x) {
      if (x.n === 0n) return zero();
      let a = x.n < 0n ? -x.n : x.n, b = x.d;
      const sa = Math.max(0, bitlen(a) - 1 - 60), sb = Math.max(0, bitlen(b) - 1 - 60);
      a >>= BigInt(sa); b >>= BigInt(sb);
      const value = mul(ldexp(div(fromRational(a), fromRational(b)), sa - sb), fromInt(x.n < 0n ? -1 : 1));
      if (!isFinite(value)) throw {kind: "overflow_error", message: "rational approximation overflow"};
      return value;
    },
    toNumber: x => toNumber(fromRational(x.n, x.d)),
  };

  const api = {EMIN, EMAX, zero, inf, NAN, fromInt, fromNumber, fromRational, parse, rational, round,
    add, sub, mul, div, fma, sqrt, neg, abs, copysign, signbit, isNaN, isInf, isFinite, isZero,
    cmp, lt, le, gt, ge, eq, same, min, max, frexp, ldexp, exp, log1p, str, g, gq, key, toNumber, R};
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.LongDouble = api;
})(typeof window !== "undefined" ? window : globalThis);
