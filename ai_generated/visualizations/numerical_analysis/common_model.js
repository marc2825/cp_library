/* 数値解析（numerical_analysis）の図解の共通部品：欄の読み取り、図の関数（多項式・有理関数・√・exp）、
 * common.hpp・stable_arithmetic.hpp の小さな関数（almost_equal・midpoint・KahanSum・CompensatedSum など）、関数のグラフの図。
 * 値はすべて long double.js（LongDouble）で C++ と同じ丸めで計算する。
 *   NACommon.xxx（Node では module.exports）
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const LD = node ? require("./long_double.js") : root.LongDouble;
  const H = node ? require("../number_theory_basic/modular_model.js").helpers : root.NTModular.helpers;
  const {fail} = H;
  const S = LD.str, ONE = LD.fromInt(1);

  // ---- C++ の例外と停止 ----------------------------------------------------------------------
  // C++ が投げる例外（最後に「C++ は … を投げます」として画面に出す）と、ライブラリの中で status に変わる停止（detail::Stop）
  class CppThrow { constructor(kind, why) { this.kind = kind; this.why = why; } }
  class Stop { constructor(status) { this.status = status; } }
  const raise = (kind, why) => { throw new CppThrow(kind, why); };
  // モデルの入口：CppThrow を画面の誤りの文に
  const guard = run => input => {
    try { return run(input || {}); } catch (e) {
      if (e instanceof CppThrow) return H.thrown(e.kind, e.why);
      if (e && e.kind && e.message && !(e instanceof Error)) return H.thrown(e.kind, e.message); // LongDouble.R の例外
      throw e;
    }
  };
  const input = (x, name) => { if (!LD.isFinite(x)) raise("invalid_argument", `${name} = ${S(x)} が有限ではありません（finite input required）`); };
  const checked = x => { if (!LD.isFinite(x)) throw new Stop("non_finite"); return x; };

  // ---- 欄の読み取り --------------------------------------------------------------------------
  const words = text => String(text ?? "").trim().split(/[\s,]+/).filter(Boolean);
  function num(text, name) { // long double の欄（inf・nan も読む。有限かどうかは C++ と同じ所で調べる）
    const s = String(text ?? "").trim();
    if (!s) fail(`${name}を入力してください。`);
    const v = LD.parse(s);
    if (!v) fail(`${name}「${s}」は数として読めません（例：-2、0.5、1e-12、inf）。`);
    return v;
  }
  function nums(text, name, {min = 0, max = 12, finite = false} = {}) {
    const list = words(text);
    if (list.length < min || list.length > max) fail(`${name}は ${min}〜${max} 個にしてください。`);
    return list.map((s, i) => {
      const v = num(s, `${name}の ${i + 1} 番目`);
      if (finite && !LD.isFinite(v)) fail(`${name}の ${i + 1} 番目は有限の数にしてください。`);
      return v;
    });
  }
  function count(text, name, lo, hi) { // size_t の欄
    const s = String(text ?? "").trim();
    if (!/^\d+$/.test(s) || Number(s) < lo || Number(s) > hi) fail(`${name}は ${lo}〜${hi} の整数にしてください。`);
    return Number(s);
  }
  function tolerance(absText, relText, what = "許容誤差") { // ErrorTolerance(a, r)：作るときに validate する
    const a = num(absText, `${what}の absolute`), r = num(relText, `${what}の relative`);
    validate({absolute: a, relative: r});
    return {absolute: a, relative: r};
  }
  const validate = t => {
    if (!LD.isFinite(t.absolute) || !LD.isFinite(t.relative) || LD.lt(t.absolute, LD.zero()) || LD.lt(t.relative, LD.zero()))
      raise("invalid_argument", `許容誤差 absolute = ${S(t.absolute)}・relative = ${S(t.relative)} が有限で非負ではありません（tolerances must be finite and nonnegative）`);
  };

  // ---- common.hpp ----------------------------------------------------------------------------
  // almost_equal(a, b, t)。branch は図の説明のための通った分岐
  function almostEqual(a, b, t) {
    validate(t);
    if (LD.eq(a, b)) return {ok: true, branch: "equal"};
    if (!LD.isFinite(a) || !LD.isFinite(b)) return {ok: false, branch: "nonfinite"};
    const scale = LD.max(LD.abs(a), LD.abs(b));
    if (LD.isZero(scale)) return {ok: true, branch: "zero", scale};
    const diff = LD.abs(LD.sub(a, b));
    if (LD.isFinite(diff)) {
      const ok = LD.le(diff, t.absolute) || LD.le(LD.div(diff, scale), LD.add(t.relative, LD.div(t.absolute, scale)));
      return {ok, branch: "diff", scale, diff};
    }
    const scaled = LD.abs(LD.sub(LD.div(a, scale), LD.div(b, scale)));
    return {ok: LD.le(scaled, LD.add(t.relative, LD.div(t.absolute, scale))), branch: "scaled", scale, scaled};
  }
  const TWO = LD.fromInt(2);
  const midpoint = (a, b) => (LD.signbit(a) === LD.signbit(b) ? LD.add(a, LD.div(LD.sub(b, a), TWO)) : LD.div(LD.add(a, b), TWO));
  const opposite = (a, b) => LD.signbit(a) !== LD.signbit(b);
  const halfDistance = (a, b) => LD.abs(LD.sub(LD.div(a, TWO), LD.div(b, TWO)));
  const maxOf = (...xs) => xs.reduce((m, x) => (LD.lt(m, x) ? x : m)); // std::max({...})（最初の最大）

  // ---- stable_arithmetic.hpp -----------------------------------------------------------------
  class KahanSum {
    constructor() { this.sum = LD.zero(); this.correction = LD.zero(); }
    add(x) {
      input(x, "加える値");
      const y = LD.sub(x, this.correction), next = LD.add(this.sum, y), correction = LD.sub(LD.sub(next, this.sum), y);
      if (!LD.isFinite(next) || !LD.isFinite(correction)) raise("overflow_error", `和 ${S(next)} が有限になりません（Kahan sum overflow）`);
      this.last = {y, next, correction};
      this.sum = next; this.correction = correction;
    }
    value() { return this.sum; }
  }
  class CompensatedSum {
    constructor() { this.sum = LD.zero(); this.correction = LD.zero(); }
    add(x) {
      input(x, "加える値");
      const next = LD.add(this.sum, x);
      const bigger = LD.ge(LD.abs(this.sum), LD.abs(x));
      const error = bigger ? LD.add(LD.sub(this.sum, next), x) : LD.add(LD.sub(x, next), this.sum);
      const correction = LD.add(this.correction, error);
      if (!LD.isFinite(next) || !LD.isFinite(correction) || !LD.isFinite(LD.add(next, correction)))
        raise("overflow_error", `和 ${S(next)} が有限になりません（compensated sum overflow）`);
      this.last = {next, error, correction, bigger};
      this.sum = next; this.correction = correction;
    }
    value() { return LD.add(this.sum, this.correction); }
  }

  // ---- 図の関数 ------------------------------------------------------------------------------
  // C++ のコールバックの代わりに、係数を昇べき（定数項から）で入れる関数。どれも long double で Horner 法の順に計算する。
  const KINDS = [["poly", "多項式 p(x)"], ["rational", "有理関数 p(x) / q(x)"], ["sqrt", "平方根 √p(x)"], ["exp", "指数関数 exp(p(x))"]];
  const horner = (c, x) => { let r = c[c.length - 1]; for (let i = c.length - 2; i >= 0; --i) r = LD.add(LD.mul(r, x), c[i]); return r; };
  const hornerN = (c, x) => { let r = c[c.length - 1]; for (let i = c.length - 2; i >= 0; --i) r = r * x + c[i]; return r; };
  const deriv = c => (c.length > 1 ? c.slice(1).map((v, i) => LD.mul(LD.fromInt(i + 1), v)) : [LD.zero()]);
  const SUP = "⁰¹²³⁴⁵⁶⁷⁸⁹";
  const power = k => (k === 0 ? "" : k === 1 ? "x" : "x" + String(k).split("").map(d => SUP[d]).join(""));
  function polyText(c) {
    const terms = [];
    for (let k = c.length - 1; k >= 0; --k) {
      if (LD.isZero(c[k])) continue;
      const negative = LD.signbit(c[k]), mag = S(LD.abs(c[k]));
      const body = k && mag === "1" ? power(k) : mag + power(k);
      terms.push(terms.length ? `${negative ? " − " : " + "}${body}` : `${negative ? "−" : ""}${body}`);
    }
    return terms.length ? terms.join("") : "0";
  }
  const paren = c => { const t = polyText(c); return c.filter(v => !LD.isZero(v)).length > 1 ? `(${t})` : t; };
  function functionOf(inp) {
    const kind = String(inp.kind || "poly");
    if (!KINDS.some(([k]) => k === kind)) fail("関数の形が分かりません。");
    const p = nums(inp.p, "p(x) の係数", {min: 1, max: 9, finite: true});
    const q = kind === "rational" ? nums(inp.q, "q(x) の係数", {min: 1, max: 9, finite: true}) : [ONE];
    const dp = deriv(p), dq = deriv(q), pn = p.map(LD.toNumber), qn = q.map(LD.toNumber);
    const f = x => (kind === "poly" ? horner(p, x) : kind === "rational" ? LD.div(horner(p, x), horner(q, x)) : kind === "sqrt" ? LD.sqrt(horner(p, x)) : LD.exp(horner(p, x)));
    const d = x => {
      if (kind === "poly") return horner(dp, x);
      if (kind === "rational") {
        const P = horner(p, x), Q = horner(q, x), dP = horner(dp, x), dQ = horner(dq, x);
        return LD.div(LD.sub(LD.mul(dP, Q), LD.mul(P, dQ)), LD.mul(Q, Q));
      }
      if (kind === "sqrt") return LD.div(horner(dp, x), LD.mul(TWO, LD.sqrt(horner(p, x))));
      return LD.mul(horner(dp, x), LD.exp(horner(p, x)));
    };
    const plot = x => (kind === "poly" ? hornerN(pn, x) : kind === "rational" ? hornerN(pn, x) / hornerN(qn, x) : kind === "sqrt" ? Math.sqrt(hornerN(pn, x)) : Math.exp(hornerN(pn, x)));
    const text = kind === "poly" ? polyText(p) : kind === "rational" ? `${paren(p)} / ${paren(q)}` : kind === "sqrt" ? `√${paren(p)}` : `exp(${polyText(p)})`;
    const dtext = kind === "poly" ? polyText(dp) : kind === "rational" ? "(p′q − pq′) / (q·q)" : kind === "sqrt" ? "p′ / (2·√p)" : "p′ · exp(p)";
    return {kind, p, q, f, d, plot, text, dtext};
  }

  // ---- 関数のグラフ（Figures.geo の free） ------------------------------------------------------
  // fn.plot を区間で標本化した折れ線と、印（points・segments）。極のある関数は外れた値を切って縦の範囲を決める。
  function graph(title, fn, lo, hi, {points = [], segments = [], polygons = [], extraY = [], samples = 160} = {}) {
    let x0 = typeof lo === "number" ? lo : LD.toNumber(lo), x1 = typeof hi === "number" ? hi : LD.toNumber(hi);
    if (!(x0 < x1)) { const c = Number.isFinite(x0) ? x0 : 0, w = Math.max(Math.abs(c), 1); x0 = c - w; x1 = c + w; }
    if (!Number.isFinite(x0) || !Number.isFinite(x1)) { x0 = -1; x1 = 1; }
    const xs = Array.from({length: samples + 1}, (_, i) => x0 + (x1 - x0) * i / samples), ys = xs.map(fn.plot);
    const sorted = ys.filter(Number.isFinite).sort((a, b) => a - b);
    let y0 = 0, y1 = 0;
    if (sorted.length) {
      const q1 = sorted[Math.floor(sorted.length * 0.1)], q9 = sorted[Math.ceil(sorted.length * 0.9) - 1];
      const core = Math.max(q9 - q1, Math.abs(q1), Math.abs(q9)) || 1;
      y0 = Math.min(0, Math.max(sorted[0], q1 - 3 * core)); y1 = Math.max(0, Math.min(sorted[sorted.length - 1], q9 + 3 * core));
    }
    for (const y of extraY) if (Number.isFinite(y) && y >= y0 - (y1 - y0) && y <= y1 + (y1 - y0)) { y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
    if (!(y1 > y0)) { y0 -= 1; y1 += 1; }
    const span = y1 - y0, clamp = y => Math.max(y0 - 2 * span, Math.min(y1 + 2 * span, y));
    const lines = [];
    let cur = [];
    xs.forEach((x, i) => {
      const y = ys[i];
      if (!Number.isFinite(y) || (cur.length && Math.abs(y - ys[i - 1]) > 4 * span && Math.sign(y) !== Math.sign(ys[i - 1]))) {
        if (cur.length > 1) lines.push(cur);
        cur = Number.isFinite(y) ? [[x, clamp(y)]] : [];
        return;
      }
      cur.push([x, clamp(y)]);
    });
    if (cur.length > 1) lines.push(cur);
    const fix = p => ({...p, y: Number.isFinite(p.y) ? clamp(p.y) : p.y});
    return {title, geo: {free: true, view: [x0, y0, x1, y1], polygons: [...polygons, ...lines.map(pts => ({points: pts, open: true, state: "muted"}))],
      points: points.map(fix), segments: segments.map(s => ({...s, y1: clamp(s.y1), y2: clamp(s.y2)}))}};
  }
  const N = LD.toNumber;
  const pt = (x, y, label, state, sub) => ({x: N(x), y: N(y), label, state, sub});
  const seg = (x1, y1, x2, y2, state, label) => ({x1: N(x1), y1: N(y1), x2: N(x2), y2: N(y2), state, label});

  const STATUS = {converged: "収束", invalid_bracket: "端点の符号が同じ（区間に根の保証がない）", zero_derivative: "微分が 0", stagnation: "丸めでこれ以上進めない",
    max_iterations: "反復の上限", max_evaluations: "評価の上限", max_depth: "深さの上限", non_finite: "値が有限でない", singular: "特異（ピボットが小さい）"};
  const statusText = s => `${s}（${STATUS[s]}）`;

  const api = {LD, H, S, CppThrow, Stop, raise, guard, input, checked, words, num, nums, count, tolerance, validate,
    almostEqual, midpoint, opposite, halfDistance, maxOf, KahanSum, CompensatedSum, KINDS, horner, deriv, polyText, functionOf,
    graph, pt, seg, STATUS, statusText};
  if (node) module.exports = api;
  else root.NACommon = api;
})(typeof window !== "undefined" ? window : globalThis);
