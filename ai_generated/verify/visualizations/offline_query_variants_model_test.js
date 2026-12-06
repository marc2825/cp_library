"use strict";
// offline_query の 15 件（visualizations/offline_query/variants_model.js）を、素朴な別実装と乱択で比べる。
// C++ の使用例の出力、C++ のブリッジの出力（visualization_expected.json）、作業中に libstdc++ で出した
// std::nth_element の並びと Kd 木の形（下の CPP_NTH・CPP_KD）とも比べる。
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const M = require("../../visualizations/offline_query/variants_model.js");
const Core = require("../../visualizations/offline_query/model.js");
const root = path.resolve(__dirname, "../..");
let seed = 36011;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const between = (lo, hi) => lo + random(hi - lo + 1);
const pick = list => list[random(list.length)];
const values = (n, lo, hi) => Array.from({length: n}, () => between(lo, hi));
const interval = n => { const l = random(n + 1), r = l + random(n - l + 1); return [l, r]; };
const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);

let operations = 0, steps = 0;
// 答え（操作の番号 → 値）と結果を比べ、手順の並びも確かめる。操作列のない関数は手順をすべて操作 0 の下に並べる
function check(id, input, answers, result) {
  const copy = JSON.stringify(input), out = M.run(id, input), count = (input.ops || []).length, functional = !input.ops;
  assert.equal(JSON.stringify(input), copy, `${id}: input must not change`);
  assert.deepEqual(out.answers, answers, `${id} answers for ${copy}`);
  if (result !== undefined) assert.deepEqual(out.result, result, `${id} result for ${copy}`);
  for (const step of out.steps) {
    if (functional) assert.equal(step.op, 0, `${id}: step op`);
    else assert.ok(step.op >= -1 && step.op < count, `${id}: step op`);
    assert.equal(typeof step.title, "string");
    assert.ok(step.state && typeof step.state === "object");
    assert.ok(Array.isArray(step.panels) && step.panels.length, `${id}: panels`);
  }
  if (!functional) {
    assert.equal(out.steps[0].op, -1);
    for (let k = 0; k < count; ++k) assert.ok(out.steps.some(step => step.op === k), `${id}: op ${k} has no step`);
  }
  out.steps.forEach((step, i) => assert.ok(!i || out.steps[i - 1].op <= step.op, `${id}: steps must follow the order of operations`));
  operations += count; steps += out.steps.length;
  return out;
}
const AGG = {
  sum: list => list.reduce((a, b) => a + b, 0),
  distinct: list => new Set(list).size,
  max: list => (list.length ? Math.max(...list) : null),
};

// ---- C++ の使用例（docs/offline_query/*.md）と、C++ のブリッジの出力 --------------------------------------------
check("mo_with_updates", {values: [1, 2, 3], aggregate: "sum", block: 0, ops: [["query", 0, 3], ["update", 1, 7], ["query", 1, 3]]}, {0: 6, 2: 10});
check("rollback_mo", {values: [2, 3, 5], aggregate: "sum", block: 0, ops: [["add_query", 0, 2], ["add_query", 1, 3]]}, {0: 5, 1: 8});
check("hilbert_order_mo", {values: [0, 1, 2, 3], ops: [["add_query", 1, 3]]}, {0: 3});
check("mo_on_tree", {values: [0, 1, 2, 3], edges: [[0, 1], [1, 2], [1, 3]], root: 0, block: 0, ops: [["add_query", 2, 3]]}, {0: 6});
check("static_range_count_distinct", {values: [1, 2, 1, 3], queries: [[0, 4], [1, 3], [2, 2]]}, {}, {answer: [3, 2, 0]});
check("offline_rmq", {values: [4, 2, 2, 7], queries: [[0, 4], [2, 4], [1, 1]], order: "less"}, {}, {answer: [1, 2, -1]});
check("range_set", {ops: [["insert", 1, 8], ["erase", 3, 5]]}, {}, {intervals: ["1:3", "5:8"]});
check("compressed_fenwick_tree_2d", {points: [[1, 2], [100, 200]], ops: [["add", 1, 2, 7], ["sum", 0, 0, 50, 50]]}, {1: 7});
check("rectangle_add_point_get", {rectangles: [[0, 0, 3, 2]], ops: [["add", 0, 0, 3, 2, 4], ["get", 2, 1], ["get", 3, 1]]}, {1: 4, 2: 0});
check("rectangle_add_rectangle_sum", {rectangles: [[0, 0, 3, 2]], ops: [["add", 0, 0, 3, 2, 4], ["sum", 1, 0, 3, 2]]}, {1: 16});
check("kd_tree", {points: [[0, 0], [4, 3], [2, 1]], ops: [["nearest", 2, 2]]}, {0: 2});
check("dynamic_rectangle_affine_sum", {ops: [["add_point", 1, 1, 3], ["apply", 0, 0, 3, 3, 2, 1], ["add_point", 2, 2, 5], ["sum", 0, 0, 3, 3]]}, {0: 0, 2: 1, 3: 12});
const bridge = {};
for (const page of ["data_structure_extensions", "data_structure_advanced"]) Object.assign(bridge, JSON.parse(fs.readFileSync(path.join(root, `verify/${page}/visualization_expected.json`), "utf8")));
assert.deepEqual(check("segment_tree_over_time", {times: 4, n: 3, ops: [["add", 0, 3, 0, 1], ["add", 1, 2, 1, 2]]}, {}).result.counts, bridge.segment_tree_over_time);
assert.deepEqual(check("static_range_inversions", {values: [3, 1, 2, 1], queries: [[0, 4], [1, 4], [2, 2]], block: 0}, {}).result.answer.map(String), bridge.static_range_inversions);
assert.deepEqual(Object.values(check("orthogonal_range_query", {points: [[0, 0, 0], [1, 2, 3], [1, 2, 3]], weights: [4, 5, 6], ops: [["count", "0,0,0", "2,3,4"], ["sum", "1,2,3", "2,3,4"]]}, {0: 3, 1: 11}).answers).map(String), bridge.orthogonal_range_query);
// 旧ページのテストにあった境界の入力：時刻 0 個の時間軸、範囲外の頂点、閉路のある木、登録していない点
check("segment_tree_over_time", {times: 0, n: 3, ops: []}, {}, {counts: []});
assert.throws(() => M.run("segment_tree_over_time", {times: 1, n: 2, ops: [["add", 0, 1, 0, 2]]}), /頂点 v/);
assert.throws(() => M.run("mo_on_tree", {values: [1, 2, 3, 4], edges: [[0, 1], [1, 2], [2, 0]], ops: []}), /閉路|森/);
assert.throws(() => M.run("compressed_fenwick_tree_2d", {points: [], ops: [["add", 0, 0, 1]]}), /登録されていません/);

// ---- libstdc++ の nth_element と Kd 木の形（作業中に C++ で出した値） ------------------------------------------------
// [nth, 値の列, nth_element(番号の列, 値で比べる) のあとの番号の列]
const CPP_NTH = [
  [5,[0,0,0,38,0,0,8,0,0,0,46,0,20,0,0,0,10],[13,8,9,11,1,14,15,7,6,5,10,4,12,3,2,0,16]],
  [14,[0,12,0,0,0,0,0,44,0,6,28,0,0,0,0,0,0],[8,16,15,14,13,12,11,0,9,2,3,6,5,4,1,10,7]],
  [16,[2,34,0,4,0,0,34,0,0,0,48,0,0,0,0,48,0],[8,16,14,13,12,11,9,0,7,2,4,5,1,3,6,15,10]],
  [7,[0,0,32,0,0,18,0,0,24,0,0,44,24,0,0,0,16],[6,13,10,9,14,7,3,1,0,16,4,15,12,11,8,5,2]],
  [11,[0,0,0,0,20,18,0,0,44,0,0,46,0,0,44,6,0,0,0,0,0,0,0,0,0],[19,0,13,16,17,18,22,24,23,12,21,20,11,10,14,15,9,8,7,6,5,4,3,2,1]],
  [6,[0,0,0,0,0,42,8,0,0,0,28,2,0,0,0,0,0],[13,0,9,12,15,16,8,14,7,6,10,11,5,4,3,2,1]],
  [8,[36,0,0,0,0,0,30,0,34,0,0,26,0,36,0,0,0,0,0,0,0,28,0,0,0],[19,14,15,16,17,18,22,24,23,12,20,11,0,13,10,9,8,7,6,5,4,21,3,2,1]],
  [7,[0,44,0,0,0,0,0,0,0,0,0,24,0,18,0,20,14],[6,12,14,10,9,8,7,3,0,2,16,4,5,13,11,15,1]],
  [4,[0,0,0,0,0,26,0,8,0,8,0,0,0,0,0,0,32],[12,8,10,11,14,15,1,13,7,9,6,5,4,3,2,0,16]],
  [7,[0,0,0,4,0,0,0,0,0,0,0,18,0,20,0,0,0,26,0,0,0,0,2,0,0],[19,0,14,15,16,18,21,24,23,12,20,11,10,13,9,8,7,17,6,5,4,3,22,2,1]],
  [6,[0,22,0,8,0,0,0,0,0,0,0,42,6,0,30,0,22],[7,13,15,10,9,8,0,2,6,4,5,3,12,16,14,11,1]],
  [13,[2,16,0,0,0,0,14,0,0,34,0,0,0,0,32,0,0],[8,16,15,13,12,11,10,0,7,2,3,5,4,6,1,14,9]],
  [21,[0,0,0,0,0,0,42,2,0,0,0,0,0,0,0,0,48,0,0,0,0,0,0,0,20],[1,23,22,21,20,19,18,17,15,14,13,12,10,2,3,4,5,0,11,9,8,7,24,6,16]],
  [5,[0,0,20,0,0,0,32,0,0,0,28,0,0,0,0,18,0],[12,0,9,11,14,16,8,13,7,6,10,5,4,3,2,15,1]],
  [5,[0,16,0,0,0,0,0,0,0,0,0,12,0,0,12,0,0,4,14,0,0,0,0,0,0],[15,19,16,20,13,0,12,21,22,23,24,11,10,9,14,8,7,17,18,6,5,4,3,2,1]],
  [6,[6,0,0,0,46,0,44,0,0,44,0,0,0,0,0,0,0,0,0,0,22,0,0,0,14],[17,12,13,14,15,16,21,23,22,1,19,18,11,10,9,8,7,6,5,4,20,3,2,0,24]],
  [4,[36,8,0,28,0,0,0],[2,4,5,6,1,3,0]],
  [3,[0,6,0,40,16,20,0,0,26],[7,6,0,2,1,4,5,3,8]],
  [8,[0,0,0,0,0,0,38,0,0],[4,8,7,5,3,1,2,0,6]],
  [1,[0,10,48,0,0,0,0,24,0],[6,5,4,8,0,3,2,7,1]],
  [1,[0,0,0,0,0,0,0,0,0],[7,5,6,4,8,0,3,2,1]],
  [3,[0,0,0,32,0,22,0,38,0],[6,0,4,8,3,5,2,7,1]]
];
for (const [k, list, want] of CPP_NTH) {
  const ids = range(0, list.length);
  M.nthElement(ids, 0, k, list.length, (a, b) => list[a] < list[b]);
  assert.deepEqual(ids, want, `nth_element ${k} of ${list}`);
}
// ["kd"（KdTree）か "dy"（DynamicRectangleAffineSum）, 入力, C++ の「答え | 木（前順、- は空）」]
const CPP_KD = [
  ["kd",{"points":[[0,8],[8,8],[8,4],[8,4],[4,4],[0,0],[8,8],[0,0],[0,0]],"ops":[["nearest",6,-2],["nearest",-2,-2],["nearest",-2,-2]]},"2 5 5 | P4(P7(P8(P5,-),P0),P1(P2(P3,-),P6))"],
  ["kd",{"points":[[8,8],[0,0],[8,8],[0,0],[8,8],[8,4]],"ops":[["nearest",-2,-2],["nearest",-2,-2],["nearest",-2,-2],["nearest",-2,-2],["nearest",-2,-2]]},"1 1 1 1 1 | P5(P3(P1,P4),P0(P2,-))"],
  ["kd",{"points":[[0,0],[8,0],[4,0],[4,8],[8,0],[0,0],[8,8],[0,4]],"ops":[["nearest",-2,-2],["nearest",-2,-2],["nearest",-2,-2],["nearest",-2,-2],["nearest",-2,-2]]},"0 0 0 0 0 | P2(P7(P0(P5,-),P3),P1(P4,P6))"],
  ["kd",{"points":[[0,4],[0,4],[8,4],[8,4],[4,0],[4,0],[8,4],[8,8],[4,0],[4,8]],"ops":[["nearest",-2,-2],["nearest",-2,-2],["nearest",-2,-2]]},"0 0 0 | P4(P0(P8(P5,-),P9(P1,-)),P2(P6(P3,-),P7))"],
  ["kd",{"points":[[4,4],[0,0],[8,0],[8,4],[8,8],[8,8],[0,4],[0,8],[0,0],[8,8]],"ops":[["nearest",-2,-2],["nearest",-2,-2]]},"1 1 | P9(P0(P1(P8,-),P7(P6,-)),P5(P2(P3,-),P4))"],
  ["kd",{"points":[[0,0],[0,4],[8,4],[0,8],[0,0],[8,0],[8,0],[8,8]],"ops":[["nearest",-2,-2]]},"0 | P7(P1(P0(P4,-),P3),P5(P6,P2))"],
  ["kd",{"points":[[0,8],[8,4],[0,0],[8,8],[8,8],[8,8]],"ops":[["nearest",-2,-2],["nearest",-2,-2],["nearest",6,-2]]},"2 2 1 | P5(P0(P2,P3),P4(P1,-))"],
  ["kd",{"points":[[4,8],[8,0],[0,4],[4,8],[0,4],[0,8],[0,8],[0,4]],"ops":[["nearest",-2,-2],["nearest",-2,-2],["nearest",-2,6]]},"2 2 2 | P2(P5(P4(P7,-),P6),P3(P1,P0))"],
  ["kd",{"points":[[0,8],[0,4],[0,8],[4,4],[4,8],[0,8],[8,0],[0,8]],"ops":[["nearest",-2,-2]]},"1 | P0(P2(P5(P1,-),P7),P3(P6,P4))"],
  ["kd",{"points":[[8,0],[8,0],[0,4],[4,4],[4,0],[8,4],[8,0],[4,4]],"ops":[["nearest",-2,-2],["nearest",-2,-2],["nearest",-2,-2]]},"2 2 2 | P5(P3(P4(P2,-),P7),P6(P1,P0))"],
  ["dy",{"ops":[["add_point",8,12,1],["get",0],["add_point",0,4,-5],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0]]},"0 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 | #0(#1,-)"],
  ["dy",{"ops":[["add_point",12,12,-2],["get",0],["add_point",0,4,2],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0]]},"0 -2 1 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 | #0(#1,-)"],
  ["dy",{"ops":[["add_point",16,8,-3],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["add_point",8,16,-1],["get",0],["get",0],["get",0]]},"0 -3 -3 -3 -3 -3 -3 -3 1 -3 -3 -3 | #0(#1,-)"],
  ["dy",{"ops":[["add_point",8,12,0],["add_point",8,4,5],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0]]},"0 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 | #0(-,#1)"],
  ["dy",{"ops":[["add_point",12,12,-2],["get",0],["add_point",0,4,2],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0]]},"0 -2 1 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 | #0(#1,-)"],
  ["dy",{"ops":[["add_point",16,8,-3],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["add_point",8,16,-1],["get",0],["get",0],["get",0]]},"0 -3 -3 -3 -3 -3 -3 -3 1 -3 -3 -3 | #0(#1,-)"],
  ["dy",{"ops":[["add_point",8,12,0],["add_point",8,4,5],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0]]},"0 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 | #0(-,#1)"],
  ["dy",{"ops":[["add_point",12,12,-2],["get",0],["add_point",0,4,2],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0]]},"0 -2 1 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 | #0(#1,-)"],
  ["dy",{"ops":[["add_point",16,8,-3],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["add_point",8,16,-1],["get",0],["get",0],["get",0]]},"0 -3 -3 -3 -3 -3 -3 -3 1 -3 -3 -3 | #0(#1,-)"],
  ["dy",{"ops":[["add_point",8,12,0],["add_point",8,4,5],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0],["get",0]]},"0 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 | #0(-,#1)"]
];
function serialize(panel) {
  if (!panel || !panel.tree || !panel.tree.n) return "-";
  const {labels, edges, classes} = panel.tree, kids = labels.map(() => []), child = new Set();
  for (const [a, b] of edges) { kids[a].push(b); child.add(b); }
  const go = k => (classes[k] === "ghost" ? "-" : kids[k].length ? `${labels[k].split(" ")[0]}(${kids[k].map(go).join(",")})` : labels[k].split(" ")[0]);
  return go(labels.findIndex((_, k) => !child.has(k)));
}
for (const [kind, input, want] of CPP_KD) {
  const out = M.run(kind === "kd" ? "kd_tree" : "dynamic_rectangle_affine_sum", input);
  const answers = Object.keys(out.answers).sort((a, b) => a - b).map(k => String(out.answers[k])).join(" ");
  assert.equal(`${answers}${answers ? " " : ""}| ${serialize(out.steps[out.steps.length - 1].panels.find(p => p.tree))}`, want, `${kind} ${JSON.stringify(input)}`);
}
// Hilbert 曲線：4×4 の格子で 0〜15 を 1 回ずつとり、続く値のマスは隣り合う
{
  const order = [];
  for (let x = 0; x < 4; ++x) for (let y = 0; y < 4; ++y) order[Number(M.hilbertOrder(x, y, 2))] = [x, y];
  assert.equal(order.filter(Boolean).length, 16);
  for (let i = 1; i < 16; ++i) assert.equal(Math.abs(order[i][0] - order[i - 1][0]) + Math.abs(order[i][1] - order[i - 1][1]), 1);
}
// Mo の並べ替えは model.js（基本の Mo）と同じ
for (let trial = 0; trial < 60; ++trial) {
  const n = random(13), queries = Array.from({length: random(9)}, () => interval(n)), block = random(4);
  const core = Core.trace("mo", {array: Array(n).fill(0), queries, width: block}).frames[0];
  assert.deepEqual(M.moOrder(queries, n, block), {order: core.order, b: core.width}, `mo order ${JSON.stringify(queries)} block ${block}`);
}

// ---- Mo の並べ替え：素朴な集計と比べる --------------------------------------------------------------------
for (let trial = 0; trial < 150; ++trial) {
  const n = random(13), a = values(n, -9, 9), kind = pick(["sum", "distinct", "max"]), block = random(5);
  const arr = a.slice(), ops = [], answers = {};
  let updates = 0, queries = 0;
  for (let k = 0, len = random(17); k < len; ++k) {
    if (n && updates < 8 && random(2)) { const p = random(n), x = between(-9, 9); ops.push(["update", p, x]); arr[p] = x; ++updates; }
    else if (queries < 8) { const [l, r] = interval(n); answers[ops.length] = AGG[kind](arr.slice(l, r)); ops.push(["query", l, r]); ++queries; }
  }
  check("mo_with_updates", {values: a, aggregate: kind, block, ops}, answers);
  const qs = Array.from({length: random(9)}, () => interval(n));
  check("rollback_mo", {values: a, aggregate: kind, block, ops: qs.map(q => ["add_query", ...q])}, Object.fromEntries(qs.map(([l, r], k) => [k, AGG[kind](a.slice(l, r))])));
  check("hilbert_order_mo", {values: a, ops: qs.map(q => ["add_query", ...q])}, Object.fromEntries(qs.map(([l, r], k) => [k, AGG.sum(a.slice(l, r))])));
  const inversions = ([l, r]) => { let c = 0; for (let i = l; i < r; ++i) for (let j = i + 1; j < r; ++j) if (a[i] > a[j]) ++c; return c; };
  check("static_range_inversions", {values: a, queries: qs, block}, {}, {answer: qs.map(inversions)});
  check("static_range_count_distinct", {values: a, queries: qs}, {}, {answer: qs.map(([l, r]) => new Set(a.slice(l, r)).size)});
  const order = pick(["less", "greater"]);
  check("offline_rmq", {values: a, queries: qs, order}, {}, {answer: qs.map(([l, r]) => {
    if (l === r) return -1;
    const best = (order === "less" ? Math.min : Math.max)(...a.slice(l, r));
    return l + a.slice(l, r).indexOf(best);
  })});
}
// 木：森の頂点のパスの値の和
for (let trial = 0; trial < 120; ++trial) {
  const n = 1 + random(10), w = values(n, -9, 9), edges = [];
  for (let v = 1; v < n; ++v) if (random(7)) { const u = random(v); edges.push(random(2) ? [u, v] : [v, u]); }
  for (let i = edges.length - 1; i > 0; --i) { const j = random(i + 1); [edges[i], edges[j]] = [edges[j], edges[i]]; }
  const g = Array.from({length: n}, () => []);
  for (const [u, v] of edges) { g[u].push(v); g[v].push(u); }
  const path = (u, v) => {
    const prev = Array(n).fill(-1), queue = [u];
    prev[u] = u;
    for (let i = 0; i < queue.length; ++i) for (const x of g[queue[i]]) if (prev[x] < 0) { prev[x] = queue[i]; queue.push(x); }
    if (prev[v] < 0) return null;
    const list = [];
    for (let x = v; ; x = prev[x]) { list.push(x); if (x === u) break; }
    return list;
  };
  const ops = [], answers = {};
  for (let k = 0, len = random(9); k < len; ++k) {
    const u = random(n), v = random(n), p = path(u, v);
    if (!p) continue;
    answers[ops.length] = AGG.sum(p.map(x => w[x]));
    ops.push(["add_query", u, v]);
  }
  check("mo_on_tree", {values: w, edges, root: random(n), block: random(4), ops}, answers);
}

// ---- 区間の集合：マスごとに覆われているかを持つ素朴な実装 -----------------------------------------------------------
for (let trial = 0; trial < 200; ++trial) {
  const cover = new Map(), ops = [], answers = {};
  const covered = x => !!cover.get(x);
  const runs = () => {
    const xs = [...cover.keys()].filter(covered).sort((a, b) => a - b), out = [];
    for (const x of xs) { if (out.length && out[out.length - 1][1] === x) out[out.length - 1][1]++; else out.push([x, x + 1]); }
    return out;
  };
  for (let k = 0, len = random(20); k < len; ++k) {
    const type = pick(["insert", "insert", "erase", "contains", "containing", "covers", "interval_count", "clear"]);
    const l = between(-8, 8), r = l + random(7), x = between(-9, 9);
    if (type === "insert") { range(l, r).forEach(c => cover.set(c, true)); ops.push([type, l, r]); }
    else if (type === "erase") { range(l, r).forEach(c => cover.delete(c)); ops.push([type, l, r]); }
    else if (type === "contains") { answers[ops.length] = covered(x); ops.push([type, x]); }
    else if (type === "containing") { const q = runs().find(([a, b]) => a <= x && x < b); answers[ops.length] = q ? `[${q[0]}, ${q[1]})` : "nullopt"; ops.push([type, x]); }
    else if (type === "covers") { answers[ops.length] = range(l, r).every(covered); ops.push([type, l, r]); }
    else if (type === "interval_count") { answers[ops.length] = runs().length; ops.push([type]); }
    else { cover.clear(); ops.push([type]); }
  }
  check("range_set", {ops}, answers, {intervals: runs().map(([l, r]) => `${l}:${r}`)});
}
assert.throws(() => M.run("range_set", {ops: [["insert", 3, 1]]}), /l ≤ r/);

// ---- 時間軸のセグメント木：時刻ごとに有効な辺で数え直す ----------------------------------------------------------
for (let trial = 0; trial < 150; ++trial) {
  const times = random(9), n = 1 + random(8), events = Array.from({length: random(9)}, () => [...interval(times), random(n), random(n)]);
  const counts = range(0, times).map(t => {
    const parent = range(0, n), find = x => (parent[x] === x ? x : find(parent[x]));
    let c = n;
    for (const [l, r, u, v] of events) if (l <= t && t < r && find(u) !== find(v)) { parent[find(u)] = find(v); --c; }
    return c;
  });
  check("segment_tree_over_time", {times, n, ops: events.map(e => ["add", ...e])}, {}, {counts});
}

// ---- 平面の構造：点の重みを素朴に足す ----------------------------------------------------------------------------
const inside = ([x, y], l, d, r, u) => l <= x && x < r && d <= y && y < u;
for (let trial = 0; trial < 150; ++trial) {
  const points = Array.from({length: random(9)}, () => [between(-5, 5), between(-5, 5)]), weight = new Map(), ops = [], answers = {};
  const key = (x, y) => `${x},${y}`, registered = [...new Set(points.map(p => key(...p)))].map(s => s.split(",").map(Number));
  const total = test => registered.reduce((acc, [x, y]) => acc + (test(x, y) ? weight.get(key(x, y)) || 0 : 0), 0);
  for (let k = 0, len = random(13); k < len; ++k) {
    const type = pick(["add", "add", "prefix_sum", "sum", "sum_inclusive", "contains"]), c = () => between(-6, 6);
    if (type === "add") { if (!points.length) continue; const [x, y] = pick(points), v = between(-9, 9); weight.set(key(x, y), (weight.get(key(x, y)) || 0) + v); ops.push([type, x, y, v]); }
    else if (type === "prefix_sum") { const x = c(), y = c(); answers[ops.length] = total((a, b) => a < x && b < y); ops.push([type, x, y]); }
    else if (type === "sum") { const l = c(), d = c(), r = c(), u = c(); answers[ops.length] = total((a, b) => inside([a, b], l, d, r, u)); ops.push([type, l, d, r, u]); }
    else if (type === "sum_inclusive") { const x = c(), y = c(); answers[ops.length] = total((a, b) => a <= x && b <= y); ops.push([type, x, y]); }
    else { const x = c(), y = c(); answers[ops.length] = registered.some(([a, b]) => a === x && b === y); ops.push([type, x, y]); }
  }
  check("compressed_fenwick_tree_2d", {points, ops}, answers);

  // 長方形の加算：登録した長方形（空のものも混ぜる）にだけ足す
  const rects = Array.from({length: random(5)}, () => { const l = between(-4, 4), d = between(-4, 4); return [l, d, l + random(4), d + random(4)]; });
  const usable = rects.filter(([l, d, r, u]) => l < r && d < u), applied = [], pointOps = [], sumOps = [], pointAnswers = {}, sumAnswers = {};
  for (let k = 0, len = random(12); k < len; ++k) {
    if (random(2)) {
      const q = random(5) ? (usable.length ? pick(usable) : null) : [2, 2, 2, 5];
      if (!q) continue;
      const v = between(-9, 9);
      if (q[0] < q[2] && q[1] < q[3]) applied.push([...q, v]);
      pointOps.push(["add", ...q, v]); sumOps.push(["add", ...q, v]);
    } else {
      const x = between(-5, 5), y = between(-5, 5), l = between(-5, 5), d = between(-5, 5), r = between(-5, 5), u = between(-5, 5);
      pointAnswers[pointOps.length] = applied.reduce((acc, [a, b, c, e, v]) => acc + (inside([x, y], a, b, c, e) ? v : 0), 0);
      pointOps.push(["get", x, y]);
      const overlap = (a, b, c, e) => Math.max(0, Math.min(b, e) - Math.max(a, c));
      sumAnswers[sumOps.length] = !(l < r) || !(d < u) ? 0 : applied.reduce((acc, [a, b, c, e, v]) => acc + v * overlap(a, c, l, r) * overlap(b, e, d, u), 0);
      sumOps.push(["sum", l, d, r, u]);
    }
  }
  check("rectangle_add_point_get", {rectangles: rects, ops: pointOps}, pointAnswers);
  check("rectangle_add_rectangle_sum", {rectangles: rects, ops: sumOps}, sumAnswers);

  // 多次元の直交範囲
  // 点がなければ次元は決まらないので、図は 2 次元とする
  const size = random(9), D = size ? 1 + random(3) : 2, pts = Array.from({length: size}, () => values(D, -3, 3)), unit = !random(5);
  const weights = unit ? [] : pts.map(() => between(-9, 9)), w = i => (unit ? 1 : weights[i]);
  const boxOps = [], boxAnswers = {};
  for (let k = 0, len = random(6); k < len; ++k) {
    const lo = values(D, -4, 4), hi = values(D, -4, 4), kind = pick(["sum", "count"]);
    boxAnswers[k] = pts.reduce((acc, p, i) => acc + (p.every((c, j) => lo[j] <= c && c < hi[j]) ? (kind === "sum" ? w(i) : 1) : 0), 0);
    boxOps.push([kind, lo.join(","), hi.join(",")]);
  }
  check("orthogonal_range_query", {points: pts, weights, ops: boxOps}, boxAnswers);
}
assert.throws(() => M.run("rectangle_add_point_get", {rectangles: [[0, 0, 3, 2]], ops: [["add", 0, 0, 2, 2, 1]]}), /登録されていません/);
assert.throws(() => M.run("orthogonal_range_query", {points: [[1, 2]], weights: [1, 2], ops: []}), /そろえて/);
assert.throws(() => M.run("orthogonal_range_query", {points: [[1, 2]], weights: [], ops: [["sum", "0,0,0", "1,1,1"]]}), /カンマ区切り/);

// ---- Kd 木：報告は集合として、最近点は距離と番号で比べる（並びと木の形は上の CPP_KD） --------------------------------------
for (let trial = 0; trial < 200; ++trial) {
  const points = Array.from({length: random(13)}, () => [between(0, 6), between(0, 6)]), ops = [], answers = {};
  for (let k = 0, len = random(6); k < len; ++k) {
    if (random(2)) {
      const l = between(-1, 7), d = between(-1, 7), r = between(-1, 8), u = between(-1, 8);
      const out = M.run("kd_tree", {points, ops: [["report", l, d, r, u]]}).answers[0];
      const want = points.map((p, i) => (inside(p, l, d, r, u) ? i : -1)).filter(i => i >= 0);
      assert.deepEqual(JSON.parse(out).sort((a, b) => a - b), want, `report ${l} ${d} ${r} ${u} of ${JSON.stringify(points)}`);
      answers[ops.length] = out;
      ops.push(["report", l, d, r, u]);
    } else {
      const x = between(-2, 8), y = between(-2, 8);
      let best = -1, distance = Infinity;
      points.forEach(([a, b], i) => { const dd = (a - x) ** 2 + (b - y) ** 2; if (dd < distance) { distance = dd; best = i; } });
      answers[ops.length] = points.length ? best : "nullopt";
      ops.push(["nearest", x, y]);
    }
  }
  check("kd_tree", {points, ops}, answers);
}
// 点の追加・一次関数の作用・長方形和：点の値の列を素朴に持つ
for (let trial = 0; trial < 200; ++trial) {
  const pts = [], ops = [], answers = {};
  for (let k = 0, len = random(21); k < len; ++k) {
    const type = !pts.length ? "add_point" : pick(["add_point", "add_point", "get", "set", "sum", "apply", "apply"]);
    const l = between(-5, 5), d = between(-5, 5), r = between(-5, 6), u = between(-5, 6);
    if (type === "add_point") { if (pts.length >= 12) continue; const p = {x: between(-4, 4), y: between(-4, 4), v: between(-5, 5)}; answers[ops.length] = pts.length; pts.push(p); ops.push([type, p.x, p.y, p.v]); }
    else if (type === "get") { const id = random(pts.length); answers[ops.length] = pts[id].v; ops.push([type, id]); }
    else if (type === "set") { const id = random(pts.length), v = between(-5, 5); pts[id].v = v; ops.push([type, id, v]); }
    else if (type === "sum") { answers[ops.length] = pts.reduce((acc, p) => acc + (inside([p.x, p.y], l, d, r, u) ? p.v : 0), 0); ops.push([type, l, d, r, u]); }
    else { const a = between(-2, 2), b = between(-3, 3); for (const p of pts) if (inside([p.x, p.y], l, d, r, u)) p.v = a * p.v + b; ops.push([type, l, d, r, u, a, b]); }
  }
  check("dynamic_rectangle_affine_sum", {ops}, answers);
}
assert.throws(() => M.run("dynamic_rectangle_affine_sum", {ops: [["get", 0]]}), /点がまだありません/);

// ---- 入力の誤りと、手順どうしが値を共有しないこと ------------------------------------------------------------------
assert.throws(() => M.run("mo_with_updates", {values: [1, 2], ops: [["query", 2, 1]]}), /l ≤ r/);
assert.throws(() => M.run("rollback_mo", {values: [1, 2], aggregate: "product", ops: []}), /sum・distinct・max/);
assert.throws(() => M.run("mo_on_tree", {values: [1, 2, 3], edges: [[0, 1]], ops: [["add_query", 0, 2]]}), /別の木/);
assert.throws(() => M.run("static_range_count_distinct", {values: [1, 2], queries: [[0, 3]]}), /0〜2/);
assert.throws(() => M.run("kd_tree", {points: [[0, 0]], ops: [["nearest", 0]]}), /x|y/);
{
  const out = M.run("kd_tree", {points: [[0, 0], [4, 3], [2, 1]], ops: [["report", 0, 0, 5, 5]]}), first = JSON.stringify(out.steps[0]);
  out.steps[out.steps.length - 1].panels[0].tree.labels.push("x");
  assert.equal(JSON.stringify(out.steps[0]), first);
}
console.log(`offline_query variants: ${operations} operations, ${steps} steps; C++ examples, bridge outputs, ${CPP_NTH.length} nth_element and ${CPP_KD.length} Kd-tree shapes from libstdc++, naive Mo/tree/range-set/time-axis/plane/kd checks passed`);
