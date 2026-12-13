// 計算幾何（computational_geometry）の図解モデルが共有する部品。描画から独立し、ブラウザと Node.js の両方で動く。
// C++ の floating 名前空間（long double・絶対誤差 Tolerance）の演算を JavaScript の Number（double）で同じ順にたどる。
// 有限でない途中結果は overflow_error、不正な入力（負の半径・同じ 2 点の直線・負の EPS）は invalid_argument として例外にする。
// std::mt19937_64 と libstdc++ の uniform_int_distribution・std::shuffle も同じ乱数列を出すように実装している
// （minimum_enclosing_circle の固定 seed のシャッフルを C++ と同じ順にするため）。
(function (root) {
  "use strict";
  const H = (typeof module !== "undefined" && module.exports) ? require("../number_theory_basic/modular_model.js").helpers : root.NTModular.helpers;
  const {clone, fail, thrown, recorder, table, vars} = H;

  // ---- 浮動小数点の核（floating/point.hpp・primitives.hpp と同じ式） --------------------------------
  const fin = x => (Number.isFinite(x) ? x : thrown("overflow_error", "途中の計算が有限の範囲を超えました"));
  const P = (x, y) => ({x, y});
  const add = (a, b) => P(fin(a.x + b.x), fin(a.y + b.y));
  const sub = (a, b) => P(fin(a.x - b.x), fin(a.y - b.y));
  const mul = (a, k) => P(fin(a.x * k), fin(a.y * k));
  const div = (a, k) => (k ? P(fin(a.x / k), fin(a.y / k)) : thrown("domain_error", "点を 0 で割りました"));
  const dot = (a, b) => fin(fin(a.x * b.x) + fin(a.y * b.y));
  const cross = (a, b) => fin(fin(a.x * b.y) - fin(a.y * b.x));
  const cross3 = (a, b, c) => cross(sub(b, a), sub(c, a));
  const norm2 = a => dot(a, a);
  const dist2 = (a, b) => norm2(sub(a, b));
  const dist = (a, b) => fin(Math.sqrt(dist2(a, b)));
  const same = (a, b) => a.x === b.x && a.y === b.y;
  const less = (a, b) => (a.x !== b.x ? a.x < b.x : a.y < b.y);
  const lexCmp = (a, b) => (less(a, b) ? -1 : less(b, a) ? 1 : 0);
  function tolerance(e) {
    if (!Number.isFinite(e) || e < 0) thrown("invalid_argument", "EPS は有限の 0 以上にしてください");
    return {epsilon: e, sign: x => (fin(x) > e ? 1 : x < -e ? -1 : 0)};
  }
  const orientation = (a, b, c, t) => t.sign(cross3(a, b, c));
  const almostEqual = (a, b, t) => Math.abs(fin(a.x - b.x)) <= t.epsilon && Math.abs(fin(a.y - b.y)) <= t.epsilon;
  function projection(l, p) {
    const d = sub(l.b, l.a), n = norm2(d);
    if (!n) thrown("domain_error", "直線の向きが 0 になりました");
    return add(l.a, mul(d, fin(dot(sub(p, l.a), d) / n)));
  }
  function checkLine(a, b) { if (same(a, b)) thrown("invalid_argument", "直線には異なる 2 点が要ります"); return {a, b}; }
  function checkCircle(c, r) { if (r < 0) thrown("invalid_argument", "円の半径は 0 以上にしてください"); return {c, r}; }

  // ---- 表示 ------------------------------------------------------------------------------------
  // 有効数字 digits 桁（既定 7）。−0 は 0。
  const num = (v, digits = 7) => { if (!Number.isFinite(v)) return String(v); const s = String(Number(v.toPrecision(digits))); return s === "-0" ? "0" : s; };
  const pt = (p, digits) => `(${num(p.x, digits)}, ${num(p.y, digits)})`;
  const circleText = c => `中心 ${pt(c.c)}・半径 ${num(c.r)}`;

  // ---- 入力 ------------------------------------------------------------------------------------
  const NUMBER = /^[-+]?(\d+\.?\d*|\.\d+)(e[-+]?\d+)?$/i;
  function parseNumber(s, name, limit = 1e6) {
    const t = String(s).trim();
    if (!NUMBER.test(t)) fail(`${name}は数にしてください（「${t}」）。`);
    const v = Number(t);
    if (!Number.isFinite(v) || Math.abs(v) > limit) fail(`${name}は絶対値 ${limit} 以下の数にしてください。`);
    return v;
  }
  // lines 欄（1 行に width 個の数）。欄は 1 語の行を文字列、2 語以上を配列で返す
  function rows(input, key, width, max, name, {min = 0, limit} = {}) {
    const raw = input[key] === undefined ? [] : input[key];
    const list = (Array.isArray(raw) ? raw : String(raw).split("\n")).map(r => (Array.isArray(r) ? r.map(String) : String(r).trim().split(/[\s,]+/).filter(Boolean))).filter(r => r.length);
    if (list.length < min || list.length > max) fail(`${name}は ${min}〜${max} 行にしてください。`);
    return list.map((r, i) => {
      if (r.length !== width) fail(`${name}の ${i + 1} 行目は ${width} 個の数にしてください。`);
      return r.map(s => parseNumber(s, `${name}の ${i + 1} 行目`, limit));
    });
  }
  // string 欄に並べた数（「x y r」など）
  function numbers(input, key, width, name, {limit} = {}) {
    const t = String(input[key] === undefined ? "" : input[key]).trim().split(/[\s,]+/).filter(Boolean);
    if (t.length !== width) fail(`${name}は ${width} 個の数を空白区切りで入れてください。`);
    return t.map(s => parseNumber(s, name, limit));
  }
  const epsilonOf = (input, key = "epsilon") => {
    const t = String(input[key] === undefined || input[key] === "" ? "1e-10" : input[key]).trim();
    if (!NUMBER.test(t)) fail("EPS は数にしてください。");
    return tolerance(Number(t));
  };

  // ---- 図 ---------------------------------------------------------------------------------------
  // 手順の間で縮尺を揃えるための範囲。items は点 {x, y} か円 {c, r}
  function viewOf(items) {
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const q of items) {
      const [x, y, r] = q.c ? [q.c.x, q.c.y, q.r] : [q.x, q.y, 0];
      if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
      x0 = Math.min(x0, x - r); x1 = Math.max(x1, x + r); y0 = Math.min(y0, y - r); y1 = Math.max(y1, y + r);
    }
    return x0 === Infinity ? [-1, -1, 1, 1] : [x0, y0, x1, y1];
  }
  // 手順ごとに別のオブジェクトにする（view は手順の間で同じ範囲だが、配列は複製する）
  const geo = (title, view, parts, opts = {}) => ({title, place: opts.place, geo: {view: [...view], points: [], segments: [], lines: [], polygons: [], circles: [], ...parts}});
  const gp = (p, label, state, sub) => ({x: p.x, y: p.y, label, state, sub});
  const gs = (a, b, state, label) => ({x1: a.x, y1: a.y, x2: b.x, y2: b.y, state, label});
  const gc = (c, state, label) => ({x: c.c.x, y: c.c.y, r: c.r, state, label});
  const gpoly = (pts, state, label, open) => ({points: pts.map(p => [p.x, p.y]), state, label, open});

  // 手順の数の上限。超えたら 1 度だけ「省略」を出し、計算は最後まで行う
  function limited(emit, max = 300) {
    let n = 0;
    return (...args) => {
      if (++n <= max) emit(...args);
      else if (n === max + 1) emit("（以降の手順は省略）", `手順が ${max} を超えたので、途中の表示を省きます。計算は最後まで行い、結果を表示します。`, {}, [vars("省略", [["表示した手順", String(max)]])]);
    };
  }

  // ---- std::mt19937_64 と libstdc++ の一様整数・シャッフル ----------------------------------------
  const MASK = (1n << 64n) - 1n;
  function mt19937_64(seed) {
    const mt = new Array(312);
    mt[0] = BigInt.asUintN(64, BigInt(seed));
    for (let i = 1; i < 312; ++i) mt[i] = (6364136223846793005n * (mt[i - 1] ^ (mt[i - 1] >> 62n)) + BigInt(i)) & MASK;
    let index = 312;
    return () => {
      if (index >= 312) {
        for (let i = 0; i < 312; ++i) {
          const x = (mt[i] & 0xFFFFFFFF80000000n) | (mt[(i + 1) % 312] & 0x7FFFFFFFn);
          mt[i] = mt[(i + 156) % 312] ^ (x >> 1n) ^ (x & 1n ? 0xB5026F5AA96619E9n : 0n);
        }
        index = 0;
      }
      let x = mt[index++];
      x ^= (x >> 29n) & 0x5555555555555555n;
      x ^= (x << 17n) & 0x71D67FFFEDA60000n & MASK;
      x ^= (x << 37n) & 0xFFF7EEE000000000n & MASK;
      x ^= x >> 43n;
      return x & MASK;
    };
  }
  // uniform_int_distribution<unsigned long>(lo, hi) を 64 ビットの生成器で（libstdc++ の Lemire の方法）
  function uniform(g, lo, hi) {
    const range = BigInt(hi) - BigInt(lo) + 1n;
    let product = g() * range, low = product & MASK;
    if (low < range) {
      const threshold = ((1n << 64n) - range) % range;
      while (low < threshold) { product = g() * range; low = product & MASK; }
    }
    return BigInt(lo) + (product >> 64n);
  }
  // std::shuffle（libstdc++：生成器の幅が n² 以上なら 1 回の乱数で 2 つの位置を決める）
  function shuffle(a, g) {
    const n = a.length;
    if (!n) return a;
    const swap = (i, j) => { [a[i], a[j]] = [a[j], a[i]]; };
    let i = 1;
    if (n % 2 === 0) { swap(i, Number(uniform(g, 0, 1))); ++i; }
    while (i !== n) {
      const r = BigInt(i + 1), x = uniform(g, 0, r * (r + 1n) - 1n);
      swap(i, Number(x / (r + 1n))); ++i;
      swap(i, Number(x % (r + 1n))); ++i;
    }
    return a;
  }

  // ---- 有理数（BigInt の既約分数、分母は正）。rational 名前空間の BigRational と、図の範囲で桁あふれしない exact の Rational の代わり ----
  const babs = x => (x < 0n ? -x : x);
  const bgcd = (a, b) => { a = babs(a); b = babs(b); while (b) [a, b] = [b, a % b]; return a; };
  class Q {
    constructor(n, d = 1n) {
      n = BigInt(n); d = BigInt(d);
      if (!d) thrown("domain_error", "有理数の分母が 0 になりました");
      if (d < 0n) { n = -n; d = -d; }
      const g = bgcd(n, d) || 1n;
      this.n = n / g; this.d = d / g;
    }
    add(b) { return new Q(this.n * b.d + b.n * this.d, this.d * b.d); }
    sub(b) { return new Q(this.n * b.d - b.n * this.d, this.d * b.d); }
    mul(b) { return new Q(this.n * b.n, this.d * b.d); }
    div(b) { if (!b.n) thrown("domain_error", "0 で割りました"); return new Q(this.n * b.d, this.d * b.n); }
    neg() { return new Q(-this.n, this.d); }
    abs() { return this.n < 0n ? this.neg() : this; }
    sign() { return this.n > 0n ? 1 : this.n < 0n ? -1 : 0; }
    cmp(b) { const z = this.n * b.d - b.n * this.d; return z > 0n ? 1 : z < 0n ? -1 : 0; }
    eq(b) { return this.n === b.n && this.d === b.d; }
    num() { return Number(this.n) / Number(this.d); }
    toString() { return this.d === 1n ? String(this.n) : `${this.n}/${this.d}`; }
  }
  const q = (n, d) => new Q(n, d);
  // 有理数の点 {x: Q, y: Q}
  const R = {
    of: p => ({x: q(p.x), y: q(p.y)}),
    add: (a, b) => ({x: a.x.add(b.x), y: a.y.add(b.y)}),
    sub: (a, b) => ({x: a.x.sub(b.x), y: a.y.sub(b.y)}),
    mul: (a, k) => ({x: a.x.mul(k), y: a.y.mul(k)}),
    div: (a, k) => ({x: a.x.div(k), y: a.y.div(k)}),
    dot: (a, b) => a.x.mul(b.x).add(a.y.mul(b.y)),
    cross: (a, b) => a.x.mul(b.y).sub(a.y.mul(b.x)),
    cross3: (a, b, c) => R.cross(R.sub(b, a), R.sub(c, a)),
    orient: (a, b, c) => R.cross3(a, b, c).sign(),
    eq: (a, b) => a.x.eq(b.x) && a.y.eq(b.y),
    cmp: (a, b) => a.x.cmp(b.x) || a.y.cmp(b.y),
    num: p => ({x: p.x.num(), y: p.y.num()}),
    text: p => `(${p.x}, ${p.y})`,
  };
  // detail::hull（convex_hull.hpp）：辞書順に並べて重複を除き、全部が一直線なら端の 2 点（keep なら全部）、そうでなければ Andrew の単調鎖。
  // 点は {x, y}（Number の整数）か有理数の点。turn(a, b, c) は向きの符号
  function hullOf(points, keep, turn, cmp, eq, record) {
    const p = [...points].sort(cmp).filter((v, i, all) => i === 0 || !eq(v, all[i - 1]));
    if (p.length < 3) return p;
    let collinear = true;
    for (let i = 2; i < p.length; ++i) if (turn(p[0], p[1], p[i])) collinear = false;
    if (collinear) return keep ? p : [p[0], p[p.length - 1]];
    const build = list => {
      const chain = [];
      for (const v of list) {
        while (chain.length > 1 && (keep ? turn(chain[chain.length - 2], chain[chain.length - 1], v) < 0 : turn(chain[chain.length - 2], chain[chain.length - 1], v) <= 0)) {
          const old = chain.pop();
          if (record) record("pop", chain, old, v);
        }
        chain.push(v);
        if (record) record("push", chain, v);
      }
      return chain;
    };
    const lower = build(p), upper = build([...p].reverse());
    lower.pop(); upper.pop();
    return lower.concat(upper);
  }
  const iturn = (a, b, c) => Math.sign((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
  const icmp = (a, b) => a.x - b.x || a.y - b.y;
  const ieq = (a, b) => a.x === b.x && a.y === b.y;
  const exactHull = (points, keep = false, record) => hullOf(points, keep, iturn, icmp, ieq, record);
  // 整数座標（図では |座標| ≤ limit なので外積・距離² は Number で厳密）
  function intRows(input, key, width, max, name, {min = 0, limit = 1e6} = {}) {
    return rows(input, key, width, max, name, {min, limit}).map((r, i) => {
      if (!r.every(Number.isInteger)) fail(`${name}の ${i + 1} 行目は整数にしてください。`);
      return r;
    });
  }
  function intNumbers(input, key, width, name, {limit = 1e6} = {}) {
    const r = numbers(input, key, width, name, {limit});
    if (!r.every(Number.isInteger)) fail(`${name}は整数にしてください。`);
    return r;
  }

  const api = {H, clone, fail, thrown, recorder, table, vars, limited, Q, q, R, hullOf, iturn, icmp, ieq, exactHull, intRows, intNumbers,
    fin, P, add, sub, mul, div, dot, cross, cross3, norm2, dist2, dist, same, less, lexCmp, tolerance, orientation, almostEqual, projection, checkLine, checkCircle,
    num, pt, circleText, parseNumber, rows, numbers, epsilonOf, viewOf, geo, gp, gs, gc, gpoly, mt19937_64, uniform, shuffle};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.CGKernel = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
