"use strict";
// static_query の 16 件（visualizations/static_query/variants_model.js）を、素朴な別実装と乱択で比べる。
const assert = require("node:assert/strict");
const M = require("../../visualizations/static_query/variants_model.js");
let seed = 24062;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const pick = list => list[random(list.length)];
const values = (n, lo, hi) => Array.from({length: n}, () => lo + random(hi - lo + 1));
const interval = n => { const l = random(n + 1), r = l + random(n - l + 1); return [l, r]; };
const sorted = list => list.slice().sort((a, b) => a - b);

let operations = 0, steps = 0;
function check(id, input, answers) {
  const out = M.run(id, input), count = input.ops.length;
  for (const [k, value] of Object.entries(answers)) assert.deepEqual(out.answers[k], value, `${id} op ${k} ${JSON.stringify(input.ops[k])} in ${JSON.stringify(input)}`);
  for (const k of Object.keys(out.answers)) assert.ok(k in answers, `${id}: unexpected answer for op ${k}`);
  for (const step of out.steps) {
    assert.ok(step.op >= -1 && step.op < count, `${id}: step op`);
    assert.equal(typeof step.title, "string");
    assert.ok(step.state && typeof step.state === "object");
    assert.ok(Array.isArray(step.panels) && step.panels.length, `${id}: panels`);
  }
  assert.equal(out.steps[0].op, -1);
  out.steps.forEach((step, i) => assert.ok(!i || out.steps[i - 1].op <= step.op, `${id}: steps must follow the order of operations`));
  operations += count; steps += out.steps.length;
  return out;
}
// 区間に対する問い合わせを count 個作り、answer(l, r) を答えにする
function queries(n, count, make) {
  const ops = [], answers = {};
  for (let k = 0; k < count; ++k) { const [op, answer] = make(...interval(n)); answers[ops.length] = answer; ops.push(op); }
  return {ops, answers};
}
const nullable = v => (v === undefined || v === null ? "nullopt" : v);

for (let trial = 0; trial < 80; ++trial) {
  // 区間和（Disjoint Sparse Table・Sqrt Tree）
  for (const id of ["disjoint_sparse_table", "sqrt_tree"]) {
    const a = values(1 + random(16), -20, 20), {ops, answers} = queries(a.length, 6, (l, r) => [["prod", l, r], a.slice(l, r).reduce((s, x) => s + x, 0)]);
    check(id, {values: a, ops}, answers);
  }
  // Linear RMQ：同じ値は左を答える。空区間は −1
  {
    const a = values(1 + random(32), 0, 6), width = pick(["auto", 1, 2, 3, 4, 8]);
    const {ops, answers} = queries(a.length, 6, (l, r) => {
      let best = -1; for (let i = l; i < r; ++i) if (best < 0 || a[i] < a[best]) best = i;
      return [["argmin", l, r], best];
    });
    check("linear_rmq", {values: a, width, ops}, answers);
  }
  // ウェーブレット行列
  {
    const a = values(1 + random(12), -5, 9), n = a.length, ops = [], answers = {};
    for (let k = 0; k < 8; ++k) {
      const kind = pick(["access", "kth_smallest", "count_less", "count", "range_freq", "predecessor", "successor"]), [l, r] = interval(n), part = sorted(a.slice(l, r)), x = random(17) - 6;
      if (kind === "access") { const p = random(n); answers[ops.length] = a[p]; ops.push([kind, p]); continue; }
      if (kind === "kth_smallest") { const k2 = random(r - l + 2) - 1; answers[ops.length] = nullable(part[k2]); ops.push([kind, l, r, k2]); continue; }
      if (kind === "count_less") answers[ops.length] = part.filter(y => y < x).length;
      if (kind === "count") answers[ops.length] = part.filter(y => y === x).length;
      if (kind === "range_freq") { const y = random(17) - 6; answers[ops.length] = y < x ? 0 : part.filter(z => x <= z && z < y).length; ops.push([kind, l, r, x, y]); continue; }
      if (kind === "predecessor") answers[ops.length] = nullable(part.filter(y => y < x).pop());
      if (kind === "successor") answers[ops.length] = nullable(part.find(y => y >= x));
      ops.push([kind, l, r, x]);
    }
    check("wavelet", {values: a, ops}, answers);
  }
  // 重み付きウェーブレット行列
  {
    const n = 1 + random(12), keys = values(n, -4, 8), weights = values(n, -9, 20), ops = [], answers = {};
    for (let k = 0; k < 6; ++k) {
      const kind = pick(["sum_less", "range_sum", "sum_smallest"]), [l, r] = interval(n), idx = Array.from({length: r - l}, (_, i) => l + i);
      if (kind === "sum_less") { const u = random(15) - 5; answers[ops.length] = idx.filter(i => keys[i] < u).reduce((s, i) => s + weights[i], 0); ops.push([kind, l, r, u]); }
      else if (kind === "range_sum") { const lo = random(15) - 5, hi = random(15) - 5; answers[ops.length] = lo < hi ? idx.filter(i => lo <= keys[i] && keys[i] < hi).reduce((s, i) => s + weights[i], 0) : 0; ops.push([kind, l, r, lo, hi]); }
      else {
        // 同じキーは位置の前のものから取る（安定分割と同じ）
        const kk = random(r - l + 1), order = idx.slice().sort((i, j) => keys[i] - keys[j] || i - j);
        answers[ops.length] = order.slice(0, kk).reduce((s, i) => s + weights[i], 0); ops.push([kind, l, r, kk]);
      }
    }
    check("weighted_wavelet_matrix", {keys, weights, ops}, answers);
  }
  // ウェーブレット木
  {
    const a = values(1 + random(12), -5, 9), n = a.length, ops = [], answers = {};
    for (let k = 0; k < 6; ++k) {
      const kind = pick(["kth_smallest", "count_less", "range_freq"]), [l, r] = interval(n), part = sorted(a.slice(l, r)), x = random(17) - 6;
      if (kind === "kth_smallest") { const k2 = random(r - l + 2) - 1; answers[ops.length] = nullable(part[k2]); ops.push([kind, l, r, k2]); }
      else if (kind === "count_less") { answers[ops.length] = part.filter(y => y < x).length; ops.push([kind, l, r, x]); }
      else { const y = random(17) - 6; answers[ops.length] = y < x ? 0 : part.filter(z => x <= z && z < y).length; ops.push([kind, l, r, x, y]); }
    }
    check("wavelet_tree", {values: a, ops}, answers);
  }
  // 簡潔ビットベクトル：set のあとは build し直す
  {
    const n = 1 + random(48), bits = values(n, 0, 1), ones = bits.flatMap((b, i) => (b ? [i] : [])), ops = [["build"]], answers = {};
    for (let k = 0; k < 10; ++k) {
      const kind = pick(["set", "get", "rank", "select", "select"]);
      if (kind === "set") { const p = random(n), v = random(2); bits[p] = v; ops.push([kind, p, v]); ops.push(["build"]); }
      else if (kind === "get") { const p = random(n); answers[ops.length] = bits[p] === 1; ops.push([kind, p]); }
      else if (kind === "rank") { const r = random(n + 1), v = random(2); answers[ops.length] = bits.slice(0, r).filter(b => b === v).length; ops.push([kind, r, v]); }
      else { const v = random(2), at = bits.flatMap((b, i) => (b === v ? [i] : [])), q = random(at.length + 2) - 1; answers[ops.length] = q >= 0 && q < at.length ? at[q] : -1; ops.push([kind, q, v]); }
    }
    check("succinct_bit_vector", {n, ones, ops}, answers);
  }
  // Fast Set
  {
    const n = 1 + random(64), word = 2 + random(7), set = new Set(), ops = [], answers = {};
    for (let k = 0; k < 20; ++k) {
      const kind = pick(["insert", "insert", "erase", "contains", "next", "prev", "size"]), x = random(n);
      if (kind === "insert") { answers[ops.length] = !set.has(x); set.add(x); ops.push([kind, x]); }
      else if (kind === "erase") { answers[ops.length] = set.delete(x); ops.push([kind, x]); }
      else if (kind === "contains") { const y = random(n + 4) - 2; answers[ops.length] = set.has(y); ops.push([kind, y]); }
      else if (kind === "next") { const y = random(n + 4) - 2; const list = [...set].filter(v => v >= y); answers[ops.length] = list.length ? Math.min(...list) : n; ops.push([kind, y]); }
      else if (kind === "prev") { const y = random(n + 4) - 2; const list = [...set].filter(v => v <= y); answers[ops.length] = list.length ? Math.max(...list) : -1; ops.push([kind, y]); }
      else { answers[ops.length] = set.size; ops.push([kind]); }
    }
    check("fast_set", {n, word, ops}, answers);
  }
  // Dynamic Bitset
  {
    const n = 1 + random(48);
    let bits = values(n, 0, 1);
    const ones = bits.flatMap((b, i) => (b ? [i] : [])), ops = [], answers = {};
    for (let k = 0; k < 12; ++k) {
      const kind = pick(["set", "flip", "test", "count", "any", "and", "or", "xor", "not", "shl", "shr", "find_next", "reset"]), p = random(n);
      const list = () => Array.from(new Set(values(random(n + 1), 0, n - 1)));
      if (kind === "set") { const v = random(2); bits[p] = v; ops.push([kind, p, v]); }
      else if (kind === "flip") { bits[p] ^= 1; ops.push([kind, p]); }
      else if (kind === "test") { answers[ops.length] = bits[p] === 1; ops.push([kind, p]); }
      else if (kind === "count") { answers[ops.length] = bits.filter(Boolean).length; ops.push([kind]); }
      else if (kind === "any") { answers[ops.length] = bits.some(Boolean); ops.push([kind]); }
      else if (kind === "and" || kind === "or" || kind === "xor") {
        const other = list(), b = Array(n).fill(0); other.forEach(i => { b[i] = 1; });
        bits = bits.map((x, i) => (kind === "and" ? x & b[i] : kind === "or" ? x | b[i] : x ^ b[i])); ops.push([kind, other]);
      }
      else if (kind === "not") { bits = bits.map(x => 1 - x); ops.push([kind]); }
      else if (kind === "shl") { const s = random(n + 3); bits = bits.map((_, i) => (i - s >= 0 ? bits[i - s] : 0)); ops.push([kind, s]); }
      else if (kind === "shr") { const s = random(n + 3); bits = bits.map((_, i) => (i + s < n ? bits[i + s] : 0)); ops.push([kind, s]); }
      else if (kind === "find_next") { const q = random(n + 3); const at = bits.findIndex((b, i) => i >= q && b); answers[ops.length] = at < 0 ? n : at; ops.push([kind, q]); }
      else { bits.fill(0); ops.push([kind]); }
    }
    ops.push(["count"]); answers[ops.length - 1] = bits.filter(Boolean).length;
    const out = check("dynamic_bitset", {n, ones, ops}, answers);
    assert.deepEqual(last(out.steps).panels[0].strip, bits, "dynamic_bitset: final bits");
  }
  // Binary Trie（多重集合と全体 XOR）
  {
    const bits = 1 + random(5), max = (1 << bits) - 1, raw = [], ops = [], answers = {};
    let mask = 0;
    const now = () => sorted(raw.map(r => r ^ mask));
    for (let k = 0; k < 16; ++k) {
      const kind = pick(["insert", "insert", "insert", "erase", "count", "xor_all", "kth", "kth_xor", "order_of_key", "size"]), x = random(max + 1);
      if (kind === "insert") { raw.push(x ^ mask); ops.push([kind, x]); }
      else if (kind === "erase") { const i = raw.indexOf(x ^ mask); answers[ops.length] = i >= 0; if (i >= 0) raw.splice(i, 1); ops.push([kind, x]); }
      else if (kind === "count") { answers[ops.length] = now().filter(v => v === x).length; ops.push([kind, x]); }
      else if (kind === "xor_all") { mask ^= x; ops.push([kind, x]); }
      else if (kind === "kth") { const q = random(raw.length + 2) - 1; answers[ops.length] = nullable(now()[q]); ops.push([kind, q]); }
      else if (kind === "kth_xor") { const q = random(raw.length + 2) - 1, list = now().sort((a, b) => (a ^ x) - (b ^ x)); answers[ops.length] = nullable(list[q]); ops.push([kind, q, x]); }
      else if (kind === "order_of_key") { answers[ops.length] = now().filter(v => v < x).length; ops.push([kind, x]); }
      else { answers[ops.length] = raw.length; ops.push([kind]); }
    }
    check("binary_trie", {bits, ops}, answers);
  }
  // Persistent Binary Trie（版ごとの多重集合）
  {
    const bits = 1 + random(4), max = (1 << bits) - 1, versions = [[]], roots = [0], ops = [], answers = {};
    let nodes = 1;
    for (let k = 0; k < 10; ++k) {
      const kind = pick(["insert", "insert", "erase", "count", "size", "kth"]), v = random(versions.length), x = random(max + 1), set = versions[v];
      if (kind === "insert") { nodes += bits + 1; roots.push(nodes - bits - 1); versions.push(set.concat([x])); answers[ops.length] = `${last(roots)}（版 ${versions.length - 1}）`; ops.push([kind, v, x]); }
      else if (kind === "erase") {
        const i = set.indexOf(x);
        if (i < 0) answers[ops.length] = "nullopt";
        else { nodes += bits + 1; roots.push(nodes - bits - 1); versions.push(set.filter((_, j) => j !== i)); answers[ops.length] = `${last(roots)}（版 ${versions.length - 1}）`; }
        ops.push([kind, v, x]);
      }
      else if (kind === "count") { answers[ops.length] = set.filter(y => y === x).length; ops.push([kind, v, x]); }
      else if (kind === "size") { answers[ops.length] = set.length; ops.push([kind, v]); }
      else { const q = random(set.length + 2) - 1, list = sorted(set.map(y => y ^ x)); answers[ops.length] = nullable(list[q]); ops.push([kind, v, q, x]); }
    }
    check("persistent_binary_trie", {bits, ops}, answers);
  }
  // Priority Sum
  {
    const order = pick(["less", "greater"]), all = [], ops = [], answers = {};
    const k0 = random(5);
    let k = k0;
    const total = () => all.slice().sort((a, b) => (order === "less" ? a - b : b - a)).slice(0, k).reduce((s, x) => s + x, 0);
    for (let t = 0; t < 14; ++t) {
      const kind = pick(["insert", "insert", "erase", "set_k", "sum", "size"]), x = random(11) - 3;
      if (kind === "insert") { all.push(x); ops.push([kind, x]); }
      else if (kind === "erase") { const i = all.indexOf(x); answers[ops.length] = i >= 0; if (i >= 0) all.splice(i, 1); ops.push([kind, x]); }
      else if (kind === "set_k") { k = random(6); ops.push([kind, k]); }
      else if (kind === "sum") { answers[ops.length] = total(); ops.push([kind]); }
      else { answers[ops.length] = all.length; ops.push([kind]); }
    }
    check("priority_sum", {k: k0, order, ops}, answers);
  }
  // 区間 mex・過半数・最頻値・LIS
  {
    const a = values(1 + random(12), -2, 13), {ops, answers} = queries(a.length, 5, (l, r) => {
      const seen = new Set(a.slice(l, r)); let m = 0; while (seen.has(m)) ++m; return [["mex", l, r], m];
    });
    check("static_range_mex", {values: a, ops}, answers);
  }
  {
    const a = values(1 + random(16), 0, 2 + random(3)), n = a.length, ops = [], answers = {};
    for (let k = 0; k < 6; ++k) {
      const [l, r] = interval(n), part = a.slice(l, r), kind = pick(["majority", "majority", "frequency"]);
      if (kind === "majority") { const hit = part.find(x => part.filter(y => y === x).length * 2 > part.length); answers[ops.length] = nullable(hit); ops.push([kind, l, r]); }
      else { const x = random(5); answers[ops.length] = part.filter(y => y === x).length; ops.push([kind, l, r, x]); }
    }
    check("range_majority", {values: a, ops}, answers);
  }
  {
    const a = values(1 + random(16), -3, 3), block = pick(["auto", 1, 2, 3, 5]);
    const {ops, answers} = queries(a.length, 5, (l, r) => {
      if (l === r) return [["mode", l, r], "nullopt"];
      const part = a.slice(l, r); let best = null, count = 0;
      for (const x of sorted(part)) { const c = part.filter(y => y === x).length; if (c > count) { best = x; count = c; } }
      return [["mode", l, r], `(${best}, ${count})`];
    });
    check("static_range_mode", {values: a, block: block === "auto" || block <= a.length ? block : "auto", ops}, answers);
  }
  {
    const a = values(1 + random(12), 0, 6), {ops, answers} = queries(a.length, 5, (l, r) => {
      const part = a.slice(l, r), dp = part.map(() => 1);
      part.forEach((x, i) => { for (let j = 0; j < i; ++j) if (part[j] < x) dp[i] = Math.max(dp[i], dp[j] + 1); });
      return [["query", l, r], dp.length ? Math.max(...dp) : 0];
    });
    check("static_range_lis", {values: a, ops}, answers);
  }
}
function last(list) { return list[list.length - 1]; }

// C++ の使用例と同じ答え。4 件は verify/*/visualization_expected.json（C++ のブリッジが CI で書く値）と比べる
const extensions = require("../data_structure_extensions/visualization_expected.json"), advanced = require("../data_structure_advanced/visualization_expected.json");
const answersOf = (id, input) => Object.values(M.run(id, input).answers);
assert.deepEqual(answersOf("static_range_mex", {values: [0, 1, 0, 3, 2], ops: [["mex", 0, 5], ["mex", 1, 4], ["mex", 2, 2]]}), extensions.static_range_mex);
assert.deepEqual(answersOf("range_majority", {values: [2, 1, 2, 2, 3, 1], ops: [["majority", 0, 4], ["majority", 0, 6]]}).map(x => (x === "nullopt" ? null : x)), extensions.range_majority);
assert.deepEqual(answersOf("static_range_mode", {values: [2, 1, 2, 3, 1, 2], ops: [["mode", 0, 6], ["mode", 1, 5]]}).flatMap(x => x.slice(1, -1).split(", ")), advanced.static_range_mode);
assert.deepEqual(answersOf("static_range_lis", {values: [3, 1, 2, 2, 4, 0, 5], ops: [["query", 0, 7], ["query", 1, 5], ["query", 3, 3]]}).map(String), advanced.static_range_lis);
// 旧ページのブラウザテストにあった境界の入力（負の値・長さ 2 の過半数なし・同数の最頻値・空区間）
assert.deepEqual(answersOf("static_range_mex", {values: [-1, 0, 2], ops: [["mex", 0, 3], ["mex", 1, 1]]}), [1, 0]);
assert.deepEqual(answersOf("range_majority", {values: [1, 2], ops: [["majority", 0, 2]]}), ["nullopt"]);
assert.deepEqual(answersOf("static_range_lis", {values: [2, 2, 1, 3], ops: [["query", 0, 4], ["query", 0, 0]]}), [2, 0]);
assert.deepEqual(answersOf("static_range_mode", {values: [3, 2, 3, 2], ops: [["mode", 0, 4], ["mode", 1, 1]]}), ["(2, 2)", "nullopt"]);
assert.deepEqual(Object.values(M.run("binary_trie", {bits: 3, ops: [["insert", 1], ["insert", 6], ["insert", 6], ["xor_all", 3], ["kth", 0], ["kth_xor", 0, 7]]}).answers), [2, 5]);
assert.deepEqual(Object.values(M.run("priority_sum", {k: 2, ops: [["insert", 8], ["insert", 1], ["insert", 3], ["sum"]]}).answers), [4]);
assert.deepEqual(Object.values(M.run("fast_set", {n: 64, word: 8, ops: [["insert", 3], ["insert", 40], ["insert", 63], ["next", 4], ["prev", 62]]}).answers), [true, true, true, 40, 40]);

// 前提を満たさない入力は理由つきで止める
const throws = (id, input, pattern) => assert.throws(() => M.run(id, input), pattern, `${id} ${JSON.stringify(input)}`);
throws("succinct_bit_vector", {n: 4, ops: [["rank", 2, 1]]}, /build/);
throws("succinct_bit_vector", {n: 4, ops: [["build"], ["set", 1, 1], ["select", 0, 1]]}, /build/);
throws("disjoint_sparse_table", {values: [1, 2], ops: [["prod", 2, 1]]}, /l ≤ r/);
throws("linear_rmq", {values: [1, 2], ops: [["min", 0, 1]]}, /使えません/);
throws("fast_set", {n: 8, ops: [["insert", 8]]}, /値 x/);
throws("binary_trie", {bits: 3, ops: [["insert", 8]]}, /値 x/);
throws("persistent_binary_trie", {bits: 3, ops: [["insert", 1, 0]]}, /版/);
throws("weighted_wavelet_matrix", {keys: [1, 2], weights: [1], ops: []}, /重み|keys|weights|同じ/);
throws("priority_sum", {k: -1, ops: []}, /k/);
assert.throws(() => M.run("nothing", {}), /未知/);

console.log(`static_query variants: ${M.ids.length} modes, ${operations} operations, ${steps} steps OK`);
