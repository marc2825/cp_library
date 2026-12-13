/* 基本ユーティリティ（basic_utility）の図解のモデルが共通に使う部品。
 *   BUCommon = {H（number_theory_basic の helpers）, bound, int, ints, text, pairs, readOps, opText, CppError, raise, attempt, outcome, guard, PriorityQueue}
 * 欄の値はすべて文字列で受け取り、ここで整数・整数の列に読む。C++ が例外を投げる入力は raise（CppError）にする。
 * 1 つの図解の中で複数の関数を試すときは attempt で例外を受け止め、結果の欄に例外の種類を書く。
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const H = node ? require("../number_theory_basic/modular_model.js").helpers : root.NTModular.helpers;
  const {fail} = H;

  // 範囲の端を読みやすく（2^k、2^k − 1、−2^k、10^k）
  function bound(x) {
    const pow2 = v => v > 0n && (v & (v - 1n)) === 0n;
    const k = v => v.toString(2).length - 1;
    if (x >= 65536n && pow2(x)) return `2^${k(x)}`;
    if (x >= 65535n && pow2(x + 1n)) return `2^${k(x + 1n)} − 1`;
    if (x <= -65536n && pow2(-x)) return `−2^${k(-x)}`;
    if (x >= 10n ** 6n && /^10+$/.test(String(x))) return `10^${String(x).length - 1}`;
    return x < 0n ? `−${-x}` : String(x);
  }
  const INT = /^[-+]?\d+$/;
  function int(inp, key, lo, hi, name) {
    const s = String(inp[key] === undefined ? "" : inp[key]).trim();
    if (!INT.test(s)) fail(`${name}は整数にしてください。`);
    const x = BigInt(s.replace(/^\+/, ""));
    if (x < lo || x > hi) fail(`${name}は ${bound(lo)}〜${bound(hi)} の整数にしてください。`);
    return x;
  }
  function ints(inp, key, {min = 0, max, lo, hi, name}) {
    const s = String(inp[key] === undefined ? "" : inp[key]).trim(), parts = s ? s.split(/[\s,]+/) : [];
    if (parts.length < min || parts.length > max) fail(`${name}は ${min}〜${max} 個の整数（空白区切り）にしてください。`);
    return parts.map((p, i) => {
      if (!INT.test(p)) fail(`${name}の ${i + 1} 番目「${p}」は整数ではありません。`);
      const x = BigInt(p.replace(/^\+/, ""));
      if (x < lo || x > hi) fail(`${name}の ${i + 1} 番目は ${bound(lo)}〜${bound(hi)} の整数にしてください。`);
      return x;
    });
  }
  // 整数の組の列（"l r; l r" や "l r l r"）。k 個ずつに区切る
  function pairs(inp, key, k, opts) {
    const xs = ints(inp, key, {...opts, min: (opts.min || 0) * k, max: opts.max * k});
    if (xs.length % k) fail(`${opts.name}は ${k} 個ずつの組にしてください。`);
    return Array.from({length: xs.length / k}, (_, i) => xs.slice(i * k, i * k + k));
  }
  function text(inp, key, {max, name, allowEmpty = true}) {
    const s = String(inp[key] === undefined ? "" : inp[key]);
    if (!allowEmpty && !s.length) fail(`${name}を入れてください。`);
    if (s.length > max) fail(`${name}は ${max} 文字までにしてください。`);
    return s;
  }

  // 操作の列："insert 1 5; erase 2 4" や改行区切り。defs[名前] = 引数の個数。key は欄の名前（既定 ops）
  function readOps(inp, defs, maxOps, lo, hi, key = "ops") {
    const t = String(inp[key] === undefined ? "" : inp[key]).trim();
    const parts = t ? t.split(/[;\n]+/).map(x => x.trim()).filter(Boolean) : [];
    if (parts.length > maxOps) fail(`操作は ${maxOps} 個までにしてください。`);
    return parts.map((p, k) => {
      const w = p.split(/[\s,]+/);
      if (!Object.prototype.hasOwnProperty.call(defs, w[0])) fail(`${k + 1} 番目の操作「${w[0]}」が分かりません（${Object.keys(defs).join("・")}）。`);
      if (w.length - 1 !== defs[w[0]]) fail(`${k + 1} 番目の操作 ${w[0]} の引数は ${defs[w[0]]} 個です。`);
      return [w[0], ...w.slice(1).map(x => {
        if (!/^[-+]?\d+$/.test(x)) fail(`${k + 1} 番目の操作の引数「${x}」は整数ではありません。`);
        const v = BigInt(x.replace(/^\+/, ""));
        if (v < lo || v > hi) fail(`${k + 1} 番目の操作の引数は ${bound(lo)}〜${bound(hi)} にしてください。`);
        return v;
      })];
    });
  }
  const opText = op => `${op[0]}${op.length > 1 ? "(" + op.slice(1).join(", ") + ")" : "()"}`;

  // C++ の例外
  class CppError extends Error {
    constructor(kind, why) { super(`${why}（C++ は ${kind} を投げます）。`); this.kind = kind; this.why = why; }
  }
  const raise = (kind, why) => { throw new CppError(kind, why); };
  const attempt = f => {
    try { return {ok: true, value: f()}; } catch (e) { if (e instanceof CppError) return {ok: false, kind: e.kind, why: e.why}; throw e; }
  };
  const outcome = (r, show = String) => (r.ok ? show(r.value) : r.kind);
  const guard = f => inp => {
    if (!inp || typeof inp !== "object" || Array.isArray(inp)) fail("入力はオブジェクトにしてください。");
    return f(inp);
  };

  // std::priority_queue（libstdc++ の push_heap・pop_heap と同じ並べ替え）。less(a, b) は「a の方が優先度が低い」
  class PriorityQueue {
    constructor(less) { this.a = []; this.less = less; }
    get size() { return this.a.length; }
    top() { return this.a[0]; }
    pushHole(hole, top, value) {
      const a = this.a;
      let parent = Math.floor((hole - 1) / 2);
      while (hole > top && this.less(a[parent], value)) { a[hole] = a[parent]; hole = parent; parent = Math.floor((hole - 1) / 2); }
      a[hole] = value;
    }
    push(value) { this.a.push(value); this.pushHole(this.a.length - 1, 0, value); }
    pop() {
      const a = this.a, len = a.length, top = a[0];
      if (len > 1) {
        const value = a[len - 1];
        a[len - 1] = a[0];
        const n = len - 1;
        let hole = 0, second = 0;
        while (second < Math.floor((n - 1) / 2)) {
          second = 2 * (second + 1);
          if (this.less(a[second], a[second - 1])) --second;
          a[hole] = a[second]; hole = second;
        }
        if ((n & 1) === 0 && second === Math.floor((n - 2) / 2)) { second = 2 * (second + 1); a[hole] = a[second - 1]; hole = second - 1; }
        this.pushHole(hole, 0, value);
      }
      a.pop();
      return top;
    }
  }

  const api = {H, bound, int, ints, pairs, text, readOps, opText, CppError, raise, attempt, outcome, guard, PriorityQueue};
  if (node) module.exports = api;
  else root.BUCommon = api;
})(typeof window !== "undefined" ? window : globalThis);
