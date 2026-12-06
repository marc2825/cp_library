"use strict";
// graph_flow の新しいページ（visualizations/graph_flow）の 18 件を確かめる。
// ・model.js の 3 件と variants_model.js の 15 件の出力を、作業中に C++（graph_flow/*.hpp）で出した値（下の CPP_CORE・CPP）と比べる。
//   作業中は同じ比較を 18 件 × 2,000 件の乱択入力で行い、すべて一致した。
// ・variants_model.js の 15 件を、素朴な別実装（カット・マッチング・流れの全探索、選び方の全列挙など）と乱択で比べる。
// ・docs/graph_flow/*.md の使用例が出す値と、入力の誤りを確かめる。
// model.js の 3 件の素朴な別実装との比較は graph_flow_model_test.js にある。
const assert = require("node:assert/strict");
const V = require("../../visualizations/graph_flow/variants_model.js");
const Core = require("../../visualizations/graph_flow/model.js");
let seed = 61027;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const between = (lo, hi) => lo + random(hi - lo + 1);
const range = n => Array.from({length: n}, (_, i) => i);
const vec = a => `[${a.join(",")}]`;
const bits = a => (a.length ? a.map(b => (b ? 1 : 0)).join("") : "-");

// ---- 手順の並び：操作列のある 2 件は組み立てを操作 −1、操作 k の手順を k に。ほかはすべて操作 0 の下に並べる --------
const WITH_OPS = new Set(["project_selection", "dynamic_unit_flow"]);
let runs = 0, steps = 0;
function check(id, input) {
  const copy = JSON.stringify(input), out = V.run(id, input), withOps = WITH_OPS.has(id), count = withOps ? input.ops.length : 0;
  assert.equal(JSON.stringify(input), copy, `${id}: input must not change`);
  assert.ok(out.steps.length, `${id}: steps`);
  for (const step of out.steps) {
    if (withOps) assert.ok(step.op >= -1 && step.op < Math.max(count, 1), `${id}: step op ${step.op}`);
    else assert.equal(step.op, 0, `${id}: step op`);
    assert.equal(typeof step.title, "string");
    assert.equal(typeof step.detail, "string");
    assert.ok(!/undefined|NaN|null(?!opt)|\[object/.test(step.title + step.detail), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(step.state && typeof step.state === "object", `${id}: state`);
    assert.ok(Array.isArray(step.panels) && step.panels.length, `${id}: panels`);
    for (const panel of step.panels) if (panel.graph) {
      for (const e of panel.graph.edges) assert.ok(e[0] < panel.graph.n && e[1] < panel.graph.n, `${id}: edge inside the figure`);
      if (panel.graph.columns) assert.deepEqual(panel.graph.columns.flat().sort((a, b) => a - b), range(panel.graph.n), `${id}: columns hold every vertex once`);
    }
  }
  if (withOps) {
    assert.equal(out.steps[0].op, -1, `${id}: the first step builds the structure`);
    for (let k = 0; k < count; ++k) assert.ok(out.steps.some(step => step.op === k), `${id}: op ${k} has no step`);
  }
  out.steps.forEach((step, i) => assert.ok(!i || out.steps[i - 1].op <= step.op, `${id}: steps must follow the order of operations`));
  runs++; steps += out.steps.length;
  return out;
}

// ---- C++ の出力と同じ形の文字列に直す（作業中に使った比較と同じ）------------------------------
function asCpp(id, x) {
  let r;
  try { r = check(id, x); } catch (error) { if (error instanceof assert.AssertionError) throw error; return "throw"; }
  const R = r.result, raw = r.raw;
  if (R && R.result === "nullopt") return "nullopt";
  switch (id) {
    case "push_relabel": return `${R.value} ${vec(R.flow)} ${R.source_side || "-"}`;
    case "stoer_wagner": return `${R.cost} ${R.side || "-"}`;
    case "gomory_hu_tree": return R.edges.map(([v, p, c]) => `${v}-${p}:${c} `).join("").trimEnd();
    case "bipartite_vertex_cover": return `${raw.matching.cardinality} ${vec(raw.matching.left_match)} ${vec(raw.left_cover)} ${vec(raw.right_cover)} ${vec(raw.left_independent)} ${vec(raw.right_independent)} ${bits(raw.reachable_left)} ${bits(raw.reachable_right)}`;
    case "dulmage_mendelsohn": return `${raw.matching.cardinality} ${vec(raw.matching.left_match)} ${vec(raw.component)} [${raw.blocks.map(vec).join(",")}] ${bits(raw.allowed_edge)}`.trimEnd();
    case "bipartite_edge_coloring": return `${raw.color_count} ${vec(raw.color)}`;
    case "maximum_weight_bipartite_matching": return `${raw.weight}${raw.pairs.map(([u, v]) => ` ${u}-${v}`).join("")}`;
    case "rank_maximal_matching": return `${vec(raw.left_match)} ${vec(raw.right_match)} ${vec(raw.edge_ids)} ${vec(raw.ranks)} ${vec(raw.profile)}`;
    case "min_cost_b_flow": case "cost_scaling_b_flow": case "min_cost_circulation": return `${raw.cost} ${vec(raw.flow)} ${vec(raw.potential)}`;
    case "lower_bound_flow": return x.method === "feasible_circulation" ? vec(Array.isArray(raw) ? raw : raw.flow) : `${raw.value} ${vec(raw.flow)}`;
    case "project_selection": return x.ops.flatMap((o, k) => (o[0] === "solve" ? [`${r.answers[k]};`] : [])).join("");
    case "dynamic_unit_flow": return x.ops.map((o, k) => `${r.answers[k]};`).join("");
    case "general_weighted_matching": return `${raw.weight} ${vec(raw.mate)} ${vec(raw.mate_edge)} ${vec(raw.edge_ids)}`;
  }
  throw new Error(id);
}
function coreAsCpp(mode, x) {
  const s = Core.trace(mode, x).state;
  return mode === "matching" ? `${s.pairs.length} ${vec(s.leftMatch)}` : `${s.total} ${vec(s.flows)} ${bits(s.sourceSide)}`;
}

// ---- 作業中に C++ で出した値（graph_flow/*.hpp を driver で動かした出力）----------------------------
const CPP = [
  ["push_relabel", {"n":3,"source":1,"sink":2,"edges":[[0,1,8],[1,0,0],[1,2,4],[0,2,6],[1,1,9],[2,2,0],[1,2,7],[2,2,1],[2,2,9],[2,1,7],[2,2,7],[1,0,3]]}, "14 [0,0,4,3,0,0,7,0,0,0,0,3] 010"],
  ["push_relabel", {"n":2,"source":0,"sink":1,"edges":[[0,1,1],[0,1,0],[1,0,4],[1,0,3],[0,1,5],[1,0,6],[0,1,3],[0,0,7],[1,0,6],[0,1,2],[0,1,8]]}, "19 [1,0,0,0,5,0,3,0,0,2,8] 10"],
  ["push_relabel", {"n":3,"source":1,"sink":0,"edges":[[0,1,9],[1,1,8],[1,1,0],[2,2,9],[1,2,6],[0,1,7],[1,1,9],[0,2,9],[0,1,7],[0,0,6],[2,0,9]]}, "6 [0,0,0,0,6,0,0,0,0,0,6] 010"],
  ["push_relabel", {"n":4,"source":2,"sink":3,"edges":[[0,3,0],[0,1,7],[0,1,1],[0,3,8],[0,0,0],[3,2,6],[1,0,7],[3,1,5],[1,2,6],[2,1,7]]}, "7 [0,0,0,7,0,0,7,0,0,7] 0010"],
  ["push_relabel", {"n":2,"source":0,"sink":1,"edges":[[0,0,0],[1,0,6],[1,0,6],[1,1,0],[0,0,3],[1,0,4],[1,1,0],[0,1,5],[1,0,2]]}, "5 [0,0,0,0,0,0,0,5,0] 10"],
  ["push_relabel", {"n":3,"source":0,"sink":2,"edges":[[0,0,3],[1,1,1],[0,0,8],[0,0,5],[0,1,4],[2,1,7],[1,1,0],[1,1,0],[0,2,2]]}, "2 [0,0,0,0,0,0,0,0,2] 110"],
  ["push_relabel", {"n":5,"source":0,"sink":2,"edges":[[4,2,5],[0,4,9],[0,3,9],[1,2,6],[1,3,8],[4,3,0],[3,2,9],[3,2,6],[2,2,5]]}, "14 [5,5,9,0,0,0,9,0,0] 10001"],
  ["stoer_wagner", {"n":7,"edges":[[5,3,9],[4,4,6],[0,2,7],[2,3,2],[4,5,4],[2,5,5],[5,3,0],[1,2,7],[2,1,4],[0,6,7],[4,1,8],[1,2,2]]}, "7 0000001"],
  ["stoer_wagner", {"n":7,"edges":[[2,2,2],[3,1,1],[3,6,8],[4,6,9],[4,2,8],[6,6,2],[3,3,4],[6,5,8],[1,1,3],[0,1,6],[2,4,7],[1,6,2]]}, "3 0011111"],
  ["stoer_wagner", {"n":5,"edges":[[0,4,9],[1,2,7],[4,1,4],[3,3,1],[2,1,0],[4,1,8],[1,4,9],[1,0,6],[2,3,2],[1,3,3],[3,4,7],[4,3,4]]}, "9 00100"],
  ["stoer_wagner", {"n":6,"edges":[[3,4,9],[3,0,0],[0,5,2],[1,1,9],[4,2,2],[2,1,7],[3,0,9],[3,5,7],[0,0,2],[1,1,4],[1,2,6]]}, "2 011000"],
  ["stoer_wagner", {"n":6,"edges":[[2,4,5],[4,4,5],[4,1,4],[0,5,7],[5,0,7],[2,5,0],[1,4,0],[3,2,1],[0,4,1],[3,3,9],[1,4,9]]}, "1 000100"],
  ["stoer_wagner", {"n":2,"edges":[[0,1,4],[0,0,2],[1,1,1],[1,0,0],[1,0,4],[1,0,9],[0,0,1],[0,1,8],[1,1,8]]}, "25 01"],
  ["stoer_wagner", {"n":6,"edges":[[2,5,3],[4,4,6],[4,1,5],[2,5,8],[3,1,4],[1,0,5],[5,2,3],[4,2,3]]}, "3 001001"],
  ["stoer_wagner", {"n":0,"edges":[]}, "nullopt"],
  ["stoer_wagner", {"n":1,"edges":[[0,0,5],[0,0,8],[0,0,4],[0,0,0],[0,0,0],[0,0,4],[0,0,9],[0,0,5],[0,0,3],[0,0,9],[0,0,1]]}, "nullopt"],
  ["gomory_hu_tree", {"n":6,"edges":[[0,1,8],[3,4,9],[5,4,3],[5,0,9],[0,1,9],[3,5,5],[1,5,3],[3,0,9],[5,3,1],[2,0,6],[3,5,1],[3,4,8]]}, "1-0:20 2-0:6 3-5:19 4-3:20 5-0:21"],
  ["gomory_hu_tree", {"n":2,"edges":[[0,0,5],[1,1,1],[1,0,9],[1,0,3],[1,1,6],[0,0,2],[0,0,3],[1,0,7],[1,0,4],[0,0,8],[0,0,1],[1,1,7]]}, "1-0:23"],
  ["gomory_hu_tree", {"n":4,"edges":[[0,1,9],[0,3,1],[0,3,5],[3,1,7],[2,2,0],[1,2,6],[3,1,2],[0,2,8],[0,0,4],[1,1,5],[0,0,0]]}, "1-0:21 2-0:14 3-1:15"],
  ["gomory_hu_tree", {"n":6,"edges":[[5,4,2],[3,4,0],[4,0,0],[4,4,6],[0,5,9],[2,2,4],[1,0,1],[2,2,7],[5,1,4],[2,1,9],[5,3,9]]}, "1-5:5 2-1:9 3-5:9 4-5:2 5-0:10"],
  ["gomory_hu_tree", {"n":2,"edges":[[1,1,0],[0,0,7],[0,0,0],[1,0,9],[0,1,0],[1,1,9],[0,1,4],[0,1,4],[1,1,3],[0,1,4],[0,0,9]]}, "1-0:21"],
  ["gomory_hu_tree", {"n":6,"edges":[[5,0,9],[4,3,1],[2,3,3],[2,4,1],[2,4,4],[3,4,1],[3,0,5],[5,5,1],[3,1,4],[5,3,0],[3,5,3]]}, "1-3:4 2-3:5 3-0:8 4-2:7 5-0:12"],
  ["gomory_hu_tree", {"n":1,"edges":[[0,0,9],[0,0,0],[0,0,2],[0,0,8],[0,0,7],[0,0,2],[0,0,5],[0,0,0],[0,0,0],[0,0,2]]}, ""],
  ["bipartite_vertex_cover", {"left":4,"right":4,"edges":[[2,1],[2,1],[3,3],[2,0],[1,1],[0,0],[2,2],[2,3],[2,1],[1,3],[3,0],[3,1]]}, "4 [0,1,2,3] [0,1,2,3] [] [] [0,1,2,3] 0000 0000"],
  ["bipartite_vertex_cover", {"left":1,"right":4,"edges":[[0,0],[0,0],[0,3],[0,2],[0,3],[0,2],[0,2],[0,0],[0,3],[0,3],[0,0]]}, "1 [0] [0] [] [] [0,1,2,3] 0 0000"],
  ["bipartite_vertex_cover", {"left":3,"right":5,"edges":[[2,2],[1,2],[2,0],[2,2],[2,2],[1,1],[2,4],[0,3],[2,2],[2,2],[2,0]]}, "3 [3,2,0] [0,1,2] [] [] [0,1,2,3,4] 000 00000"],
  ["bipartite_vertex_cover", {"left":3,"right":4,"edges":[[2,3],[1,0],[0,0],[2,1],[0,3],[2,0],[0,1],[0,1],[1,2],[2,0],[1,0]]}, "3 [0,2,3] [0,1,2] [] [] [0,1,2,3] 000 0000"],
  ["bipartite_vertex_cover", {"left":1,"right":6,"edges":[[0,4],[0,1],[0,1],[0,3],[0,0],[0,2],[0,0],[0,0],[0,5],[0,3],[0,3]]}, "1 [4] [0] [] [] [0,1,2,3,4,5] 0 000000"],
  ["bipartite_vertex_cover", {"left":5,"right":1,"edges":[[1,0],[2,0],[1,0],[0,0],[1,0],[3,0],[0,0],[2,0],[3,0],[4,0]]}, "1 [0,-1,-1,-1,-1] [] [0] [0,1,2,3,4] [] 11111 1"],
  ["bipartite_vertex_cover", {"left":1,"right":4,"edges":[[0,3],[0,2],[0,2],[0,3],[0,3],[0,3],[0,0],[0,3],[0,1],[0,1]]}, "1 [3] [0] [] [] [0,1,2,3] 0 0000"],
  ["dulmage_mendelsohn", {"left":5,"right":4,"edges":[[4,1],[1,3],[2,1],[3,2],[4,3],[2,0],[3,0],[4,1],[2,3],[2,0],[3,3],[4,2]]}, "4 [-1,3,0,2,1] [3,2,1,1,1,1,1,1,2] [[],[2,3,4,5,6,7],[1,8],[0]] 111101110101"],
  ["dulmage_mendelsohn", {"left":4,"right":2,"edges":[[3,0],[0,1],[0,0],[0,0],[1,1],[2,1],[3,1],[0,1],[3,0],[0,1],[2,1],[3,1]]}, "2 [1,-1,-1,0] [1,1,1,1,1,1] [[],[0,1,2,3,4,5]] 111111111111"],
  ["dulmage_mendelsohn", {"left":1,"right":2,"edges":[[0,1],[0,0],[0,0],[0,1],[0,1],[0,1],[0,0],[0,0],[0,0],[0,0],[0,1]]}, "1 [1] [0,0,0] [[0,1,2],[]] 11111111111"],
  ["dulmage_mendelsohn", {"left":2,"right":1,"edges":[[0,0],[0,0],[0,0],[1,0],[0,0],[1,0],[0,0],[0,0],[0,0],[1,0],[0,0]]}, "1 [0,-1] [1,1,1] [[],[0,1,2]] 11111111111"],
  ["dulmage_mendelsohn", {"left":3,"right":1,"edges":[[1,0],[0,0],[0,0],[2,0],[1,0],[2,0],[1,0],[0,0],[2,0],[1,0]]}, "1 [0,-1,-1] [1,1,1,1] [[],[0,1,2,3]] 1111111111"],
  ["dulmage_mendelsohn", {"left":2,"right":2,"edges":[[1,1],[1,1],[0,1],[1,1],[0,0],[0,1],[1,1],[0,1],[1,1],[1,0]]}, "2 [1,0] [1,1,1,1] [[],[0,1,2,3],[]] 1111111111"],
  ["dulmage_mendelsohn", {"left":3,"right":2,"edges":[[1,0],[1,0],[1,0],[2,0],[0,1],[2,1],[1,0],[2,0],[2,1]]}, "2 [1,0,-1] [1,1,1,1,1] [[],[0,1,2,3,4]] 111111111"],
  ["bipartite_edge_coloring", {"left":4,"right":3,"edges":[[0,2],[3,2],[0,1],[2,2],[3,2],[1,0],[0,0],[1,0],[2,2],[1,1],[1,2],[0,1]]}, "6 [1,2,0,5,4,0,2,1,0,2,3,3]"],
  ["bipartite_edge_coloring", {"left":3,"right":4,"edges":[[1,3],[2,2],[2,0],[2,0],[1,3],[1,1],[0,3],[2,3],[0,0],[0,3],[0,1],[1,2]]}, "5 [4,1,0,2,1,0,0,3,1,2,3,2]"],
  ["bipartite_edge_coloring", {"left":4,"right":1,"edges":[[1,0],[1,0],[0,0],[0,0],[3,0],[0,0],[1,0],[2,0],[2,0],[1,0],[3,0],[0,0]]}, "12 [2,3,4,8,5,6,7,9,1,10,11,0]"],
  ["bipartite_edge_coloring", {"left":4,"right":1,"edges":[[3,0],[1,0],[2,0],[0,0],[1,0],[3,0],[2,0],[3,0],[2,0],[0,0],[3,0]]}, "11 [1,2,3,4,5,6,7,8,9,10,0]"],
  ["bipartite_edge_coloring", {"left":5,"right":5,"edges":[[4,2],[0,3],[2,3],[3,4],[4,1],[4,4],[4,0],[1,1],[3,4],[3,4],[4,4]]}, "5 [0,1,0,0,1,3,2,0,1,2,4]"],
  ["bipartite_edge_coloring", {"left":2,"right":4,"edges":[[1,2],[0,0],[0,3],[1,0],[1,3],[0,2],[0,0],[0,2],[0,0],[1,2],[0,3]]}, "7 [0,0,1,1,2,2,3,4,5,3,6]"],
  ["bipartite_edge_coloring", {"left":2,"right":1,"edges":[[1,0],[1,0],[0,0],[0,0],[0,0],[1,0],[1,0],[1,0],[1,0],[0,0]]}, "10 [4,3,8,6,7,9,1,2,5,0]"],
  ["maximum_weight_bipartite_matching", {"left":1,"right":3,"edges":[[0,0,-14],[0,1,24],[0,0,15],[0,1,20],[0,0,18],[0,0,-10],[0,2,8],[0,2,17],[0,0,24],[0,0,-17],[0,2,4],[0,0,25]]}, "25 0-0"],
  ["maximum_weight_bipartite_matching", {"left":4,"right":4,"edges":[[2,2,-6],[0,2,13],[3,1,15],[0,0,5],[3,3,2],[2,1,18],[1,3,-8],[0,2,-1],[2,2,-15],[3,1,-14],[0,0,-3],[3,0,-1]]}, "33 0-2 2-1 3-3"],
  ["maximum_weight_bipartite_matching", {"left":4,"right":4,"edges":[[2,0,29],[0,3,25],[3,0,-8],[2,1,26],[3,3,29],[2,0,8],[2,2,16],[2,2,19],[0,3,18],[2,0,8],[2,3,4]]}, "58 2-0 3-3"],
  ["maximum_weight_bipartite_matching", {"left":2,"right":3,"edges":[[1,0,-3],[0,0,23],[0,0,-12],[1,2,3],[0,1,8],[1,1,14],[1,0,-3],[1,2,-16],[1,1,16],[1,0,-15],[1,0,9]]}, "39 0-0 1-1"],
  ["maximum_weight_bipartite_matching", {"left":4,"right":2,"edges":[[2,0,-5],[2,1,5],[3,1,24],[2,0,-18],[0,1,16],[0,0,14],[2,1,-15],[3,0,18],[1,0,12]]}, "38 0-0 3-1"],
  ["maximum_weight_bipartite_matching", {"left":1,"right":4,"edges":[[0,3,6],[0,3,-2],[0,2,11],[0,1,5],[0,1,-6],[0,3,-3],[0,1,20],[0,3,-7],[0,2,7]]}, "20 0-1"],
  ["maximum_weight_bipartite_matching", {"left":3,"right":3,"edges":[[0,2,14],[0,2,-1],[0,1,-8],[1,2,30],[0,1,12],[0,1,12],[2,1,-17],[0,0,-17],[1,2,-3]]}, "42 0-1 1-2"],
  ["rank_maximal_matching", {"left":1,"right":3,"edges":[[0,1,2],[0,2,3],[0,1,4],[0,1,4],[0,0,1],[0,2,3],[0,1,1],[0,0,2],[0,1,1],[0,2,2],[0,1,3],[0,0,1]]}, "[0] [0,-1,-1] [4] [1,2,3,4] [1,0,0,0]"],
  ["rank_maximal_matching", {"left":4,"right":2,"edges":[[0,1,3],[2,1,1],[3,0,3],[0,0,4],[2,0,1],[2,0,3],[1,1,3],[3,1,4],[3,0,3],[1,0,3],[1,1,3],[1,0,4]]}, "[1,-1,0,-1] [2,0] [4,0] [1,3,4] [1,1,0]"],
  ["rank_maximal_matching", {"left":1,"right":4,"edges":[[0,2,2],[0,0,1],[0,1,1],[0,1,3],[0,2,1],[0,0,1],[0,2,2],[0,1,4],[0,1,1],[0,1,2],[0,1,1]]}, "[0] [0,-1,-1,-1] [1] [1,2,3,4] [1,0,0,0]"],
  ["rank_maximal_matching", {"left":2,"right":3,"edges":[[0,2,3],[0,2,3],[1,1,1],[0,1,4],[0,1,4],[0,0,3],[0,1,1],[0,2,3],[1,0,1],[0,2,1],[1,1,1]]}, "[1,0] [1,0,-1] [8,6] [1,3,4] [2,0,0]"],
  ["rank_maximal_matching", {"left":2,"right":3,"edges":[[0,0,2],[0,1,1],[0,1,1],[0,1,2],[1,1,1],[0,2,4],[1,2,1],[1,1,4],[0,1,3],[1,0,1]]}, "[1,0] [1,0,-1] [9,1] [1,2,3,4] [2,0,0,0]"],
  ["rank_maximal_matching", {"left":3,"right":1,"edges":[[2,0,1],[1,0,1],[0,0,3],[2,0,1],[2,0,2],[2,0,2],[1,0,4],[2,0,2],[0,0,2],[1,0,4]]}, "[-1,0,-1] [1] [1] [1,2,3,4] [1,0,0,0]"],
  ["rank_maximal_matching", {"left":3,"right":3,"edges":[[0,0,1],[2,2,3],[2,2,4],[1,1,4],[0,2,4],[2,0,4],[2,0,4],[1,0,3],[0,1,2],[2,1,2]]}, "[0,-1,1] [0,2,-1] [0,9] [1,2,3,4] [1,1,0,0]"],
  ["min_cost_b_flow", {"n":1,"balance":[0],"edges":[[0,0,-1,1,-11],[0,0,2,8,10],[0,0,-3,3,-9],[0,0,3,7,-14],[0,0,-3,3,16],[0,0,4,5,13],[0,0,1,4,-16]]}, "-176 [1,2,3,7,-3,4,4] [0]"],
  ["min_cost_b_flow", {"n":1,"balance":[0],"edges":[[0,0,-5,-2,-16],[0,0,-1,1,-12],[0,0,-3,-2,-5],[0,0,-2,7,3],[0,0,4,4,-16]]}, "-40 [-2,1,-2,-2,4] [0]"],
  ["min_cost_b_flow", {"n":1,"balance":[0],"edges":[[0,0,0,1,7],[0,0,-4,-3,-10],[0,0,1,7,-7],[0,0,-5,0,-1]]}, "-19 [0,-3,7,0] [0]"],
  ["min_cost_b_flow", {"n":1,"balance":[0],"edges":[[0,0,4,4,13],[0,0,2,8,-9],[0,0,0,2,8]]}, "-20 [4,8,0] [0]"],
  ["min_cost_b_flow", {"n":2,"balance":[2,-2],"edges":[[1,1,-4,0,-11],[0,0,-4,-2,2],[0,0,-1,6,13],[1,0,3,4,-13],[0,1,3,3,2]]}, "nullopt"],
  ["min_cost_b_flow", {"n":4,"balance":[-3,3,0,0],"edges":[[3,0,-4,-2,0],[2,2,1,7,7],[0,3,1,1,0],[0,2,2,7,7]]}, "nullopt"],
  ["cost_scaling_b_flow", {"n":1,"balance":[0],"edges":[[0,0,-1,2,-16],[0,0,0,0,-5],[0,0,-1,5,20],[0,0,-1,2,9],[0,0,-4,4,18],[0,0,-1,1,2],[0,0,-3,4,-7],[0,0,1,7,-6]]}, "-205 [2,0,-1,-1,-4,-1,4,7] [0]"],
  ["cost_scaling_b_flow", {"n":1,"balance":[0],"edges":[[0,0,-2,3,13],[0,0,-5,2,15],[0,0,-5,2,7],[0,0,-4,-3,13],[0,0,3,3,10],[0,0,-4,0,16],[0,0,-5,-4,6]]}, "-252 [-2,-5,-5,-4,3,-4,-5] [0]"],
  ["cost_scaling_b_flow", {"n":3,"balance":[3,-3,0],"edges":[[2,2,5,5,-6],[0,2,5,6,19],[0,1,-2,3,13],[1,0,-4,2,4],[0,2,-5,0,18],[2,0,4,6,-10]]}, "-22 [5,5,-1,-4,-1,4] [-44,-31,-26]"],
  ["cost_scaling_b_flow", {"n":2,"balance":[0,0],"edges":[[1,1,-3,4,11],[0,1,5,5,-17],[0,0,-3,5,7],[1,0,-3,5,-19],[1,1,0,1,8]]}, "-234 [-3,5,-3,5,0] [0,0]"],
  ["cost_scaling_b_flow", {"n":1,"balance":[0],"edges":[[0,0,-5,-4,13],[0,0,1,8,15],[0,0,0,6,3],[0,0,2,6,-3],[0,0,2,7,2]]}, "-64 [-5,1,0,6,2] [0]"],
  ["cost_scaling_b_flow", {"n":3,"balance":[2,-4,2],"edges":[[0,1,3,7,-4],[0,2,4,7,-18],[2,0,3,6,1]]}, "-82 [4,4,6] [-19,-23,-37]"],
  ["cost_scaling_b_flow", {"n":2,"balance":[-3,3],"edges":[]}, "nullopt"],
  ["cost_scaling_b_flow", {"n":5,"balance":[0,3,0,4,-4],"edges":[]}, "nullopt"],
  ["min_cost_circulation", {"n":1,"edges":[[0,0,-1,0,17],[0,0,3,7,14],[0,0,2,7,11],[0,0,5,8,-5],[0,0,-1,4,17],[0,0,1,6,7],[0,0,0,2,-10],[0,0,-4,3,17]]}, "-91 [-1,3,2,8,-1,1,2,-4] [0]"],
  ["min_cost_circulation", {"n":2,"edges":[[1,0,-5,-4,15],[0,1,-3,5,5],[1,1,5,5,-13],[0,0,1,3,11],[0,0,1,6,14],[1,0,2,4,-8],[1,0,1,3,-17]]}, "-188 [-5,2,5,1,1,4,3] [0,5]"],
  ["min_cost_circulation", {"n":1,"edges":[[0,0,0,6,18],[0,0,3,7,-10],[0,0,-1,4,-20],[0,0,-1,2,-6],[0,0,-1,7,-6],[0,0,4,5,-2],[0,0,-5,3,19]]}, "-309 [0,7,4,2,7,5,-5] [0]"],
  ["min_cost_circulation", {"n":2,"edges":[[0,0,-3,1,0],[1,1,-3,5,-1],[1,1,4,7,-4],[0,0,5,7,-15],[0,0,-4,2,12],[0,0,-5,-1,14],[0,0,0,7,3]]}, "-256 [-3,5,7,7,-4,-5,0] [0,0]"],
  ["min_cost_circulation", {"n":1,"edges":[[0,0,5,8,-20],[0,0,4,6,-5],[0,0,3,7,-13],[0,0,-1,-1,-4],[0,0,2,4,-9],[0,0,4,6,-4],[0,0,4,8,-11]]}, "-425 [8,6,7,-1,4,6,8] [0]"],
  ["min_cost_circulation", {"n":3,"edges":[[0,0,0,8,0],[1,1,2,3,-11],[0,1,3,4,-2],[1,1,-2,1,20],[0,1,-5,-1,12],[0,0,-5,-3,20]]}, "-229 [0,3,4,-2,-4,-5] [0,12,0]"],
  ["min_cost_circulation", {"n":4,"edges":[[0,1,-1,7,17],[0,0,2,8,-8],[0,1,-5,-5,11],[2,0,-3,5,9],[1,0,2,7,-10]]}, "-20 [7,8,-5,0,2] [9,26,0,0]"],
  ["min_cost_circulation", {"n":4,"edges":[[3,3,2,8,11],[2,3,2,2,-19],[2,3,-1,0,-13]]}, "nullopt"],
  ["min_cost_circulation", {"n":5,"edges":[[3,0,5,8,17],[4,3,-1,0,5],[4,2,-5,-2,15],[0,3,5,5,2]]}, "nullopt"],
  ["lower_bound_flow", {"method":"maximum_flow","n":2,"edges":[[1,1,0,3],[0,0,0,4],[0,0,0,1],[0,0,0,4],[1,0,0,5],[0,0,0,3],[0,1,0,2],[1,1,4,6]],"source":0,"sink":1}, "2 [0,0,0,0,0,0,2,4]"],
  ["lower_bound_flow", {"method":"maximum_flow","n":2,"edges":[[0,1,0,4],[1,1,0,5],[1,1,0,2],[0,0,0,0],[0,1,0,7],[1,0,0,3],[0,1,0,7],[1,0,0,2]],"source":0,"sink":1}, "18 [4,0,0,0,7,0,7,0]"],
  ["lower_bound_flow", {"method":"feasible_circulation","n":5,"edges":[[1,3,0,2],[2,3,0,2],[3,2,0,6],[2,1,0,3],[1,2,0,7],[3,2,3,8],[3,1,0,7]]}, "[1,2,0,1,0,3,0]"],
  ["lower_bound_flow", {"method":"feasible_circulation","n":3,"edges":[[0,0,0,7],[0,0,1,8],[2,0,0,4],[2,1,0,1],[0,1,0,6],[1,2,0,0],[2,0,0,1]]}, "[0,1,0,0,0,0,0]"],
  ["lower_bound_flow", {"method":"feasible_flow","n":3,"edges":[[2,1,4,5],[1,1,0,3],[2,2,0,2],[1,0,1,5],[0,2,2,6]],"source":1,"sink":2}, "-2 [4,0,0,2,2]"],
  ["lower_bound_flow", {"method":"maximum_flow","n":5,"edges":[[4,0,1,4],[1,1,3,6],[3,0,0,0],[1,2,0,2]],"source":4,"sink":0}, "4 [4,3,0,0]"],
  ["lower_bound_flow", {"method":"feasible_circulation","n":6,"edges":[[2,2,0,5],[2,4,0,6],[4,0,0,5]]}, "[0,0,0]"],
  ["lower_bound_flow", {"method":"maximum_flow","n":5,"edges":[[4,2,0,3],[0,3,3,6]],"source":3,"sink":2}, "nullopt"],
  ["lower_bound_flow", {"method":"feasible_flow","n":6,"edges":[[2,5,0,2],[2,0,0,4],[2,1,4,9],[4,4,0,0]],"source":4,"sink":2}, "nullopt"],
  ["project_selection", {"n":5,"ops":[["force",2,0],["imply",1,1],["imply",1,0],["imply",4,4],["add_profit",0,15],["add_cost",0,-14,16],["solve"],["add_penalty",4,1,10],["solve"],["solve"]]}, "-14 00000;-14 00000;-14 00000;"],
  ["project_selection", {"n":2,"ops":[["add_profit",0,-14],["add_penalty",0,0,13],["add_pairwise",1,0,9,0,18,-17],["imply",0,0],["solve"],["add_profit",0,18],["add_penalty",0,1,12],["force",1,1],["solve"]]}, "-3 11;-21 11;"],
  ["project_selection", {"n":2,"ops":[["force",1,1],["add_cost",1,4,20],["solve"],["add_cost",1,-3,-10],["add_pairwise",1,1,15,17,2,-15],["add_pairwise",0,1,-16,17,-16,-19],["solve"],["add_profit",1,17],["solve"]]}, "20 01;-24 11;-41 11;"],
  ["project_selection", {"n":4,"ops":[["add_profit",3,9],["add_profit",0,8],["add_penalty",1,1,12],["solve"],["solve"],["solve"],["solve"],["add_profit",2,8],["solve"]]}, "-17 1001;-17 1001;-17 1001;-17 1001;-25 1011;"],
  ["project_selection", {"n":2,"ops":[["add_cost",1,7,-1],["add_pairwise",1,0,-2,13,-16,-16],["solve"],["add_penalty",1,0,11],["add_cost",1,1,-10],["add_profit",1,9],["add_penalty",0,1,9],["add_profit",0,2],["solve"]]}, "-17 01;-38 11;"],
  ["project_selection", {"n":2,"ops":[["force",0,1],["add_cost",1,-17,17],["solve"],["add_cost",1,-10,12],["solve"],["add_cost",0,-12,10],["force",0,0],["solve"]]}, "-17 10;-27 10;nullopt;"],
  ["project_selection", {"n":3,"ops":[["add_pairwise",2,1,14,-1,15,-18],["add_cost",1,18,5],["add_penalty",1,1,0],["solve"],["add_cost",2,13,5],["solve"],["add_penalty",2,2,10],["solve"]]}, "-13 011;-8 011;-8 011;"],
  ["dynamic_unit_flow", {"n":2,"source":0,"sink":1,"ops":[["min_cut"],["add_edge",0,0,0],["value"],["min_cut"],["add_edge",0,1,0],["add_edge",0,1,1],["set_enabled",0,1],["min_cut"],["value"],["value"]]}, "{0};0;0;{0};1;2;1;{0};1;1;"],
  ["dynamic_unit_flow", {"n":4,"source":1,"sink":3,"ops":[["min_cut"],["add_edge",2,1,1],["value"],["value"],["add_edge",2,3,1],["value"],["min_cut"],["set_enabled",1,1],["set_enabled",0,1],["add_edge",0,1,1]]}, "{1};0;0;0;1;0;{1};0;0;2;"],
  ["dynamic_unit_flow", {"n":6,"source":5,"sink":2,"ops":[["min_cut"],["add_edge",1,4,1],["add_edge",0,5,1],["add_edge",2,4,0],["value"],["value"],["min_cut"],["min_cut"],["add_edge",5,4,1]]}, "{5};0;1;2;0;0;{5};{5};3;"],
  ["dynamic_unit_flow", {"n":3,"source":0,"sink":2,"ops":[["min_cut"],["min_cut"],["min_cut"],["min_cut"],["value"]]}, "{0};{0};{0};{0};0;"],
  ["dynamic_unit_flow", {"n":6,"source":4,"sink":3,"ops":[["min_cut"],["add_edge",0,1,1],["min_cut"],["add_edge",5,5,0]]}, "{4};0;{4};1;"],
  ["dynamic_unit_flow", {"n":6,"source":3,"sink":4,"ops":[["min_cut"],["value"],["add_edge",3,4,1]]}, "{3};0;0;"],
  ["general_weighted_matching", {"n":4,"edges":[[0,2,8],[2,0,30],[1,0,16],[1,2,-3],[1,0,8],[1,0,-3],[1,1,-5],[3,3,22],[0,1,15],[1,3,9],[3,0,27],[0,0,19]]}, "39 [2,3,0,1] [1,9,1,9] [1,9]"],
  ["general_weighted_matching", {"n":3,"edges":[[1,2,5],[0,1,26],[0,0,11],[2,1,26],[1,0,-4],[0,0,18],[2,1,-5],[0,1,26],[0,2,-4],[1,1,6],[0,1,16],[0,2,0]]}, "26 [1,0,-1] [1,1,-1] [1]"],
  ["general_weighted_matching", {"n":8,"edges":[[5,3,19],[1,4,3],[3,1,7],[6,3,10],[0,1,25],[6,6,22],[6,2,13],[7,5,30],[0,4,29],[3,1,1],[1,7,3],[4,2,8]]}, "79 [4,3,6,1,0,7,2,5] [8,2,6,2,8,7,6,7] [8,2,6,7]"],
  ["general_weighted_matching", {"n":7,"edges":[[3,0,21],[6,2,-4],[2,2,7],[0,0,1],[6,1,23],[0,2,22],[3,4,14],[6,4,14],[6,0,10],[5,6,8],[0,2,14]]}, "59 [2,6,0,4,3,-1,1] [5,4,5,6,6,-1,4] [5,4,6]"],
  ["general_weighted_matching", {"n":3,"edges":[[1,0,14],[1,2,3],[0,2,7],[2,2,24],[2,1,26],[1,2,-2],[1,0,1],[1,2,24],[0,0,7],[2,2,30],[0,2,8]]}, "26 [-1,2,1] [-1,4,4] [4]"],
  ["general_weighted_matching", {"n":7,"edges":[[0,2,-4],[5,5,5],[6,4,21],[0,0,2],[2,2,29],[2,1,20],[4,0,-3],[5,2,22],[2,6,-1],[6,2,-2]]}, "43 [-1,-1,5,-1,6,2,4] [-1,-1,7,-1,2,7,2] [7,2]"],
  ["general_weighted_matching", {"n":7,"edges":[[6,1,7],[5,0,21],[3,6,-4],[4,0,4],[5,4,15],[3,3,16],[2,5,-5],[5,5,-2],[2,5,30],[0,6,1]]}, "41 [4,6,5,-1,0,2,1] [3,0,8,-1,3,8,0] [3,0,8]"],
];
const CPP_CORE = [
  ["dinic", {"n":6,"source":1,"sink":2,"edges":[[0,0,0],[3,1,4],[1,2,3],[2,3,3],[2,3,7],[5,4,1],[0,0,1],[3,5,2],[5,3,9],[4,1,1],[0,5,5],[2,1,1]],"limit":null}, "3 [0,0,3,0,0,0,0,0,0,0,0,0] 010000"],
  ["dinic", {"n":5,"source":3,"sink":4,"edges":[[2,4,0],[3,4,3],[3,2,5],[3,2,7],[1,0,0],[0,0,3],[1,4,7],[0,3,3],[0,2,7],[3,1,4],[2,0,2],[0,1,8]],"limit":null}, "9 [0,3,2,0,0,0,6,0,0,4,2,2] 00110"],
  ["dinic", {"n":2,"source":0,"sink":1,"edges":[[0,1,2],[0,0,2],[1,1,8],[0,1,9],[0,1,6],[0,0,8],[1,0,6],[0,1,4],[1,1,2],[0,1,6],[0,0,0],[0,0,8]],"limit":null}, "27 [2,0,0,9,6,0,0,4,0,6,0,0] 10"],
  ["dinic", {"n":4,"source":0,"sink":2,"edges":[[2,3,4],[1,0,4],[2,1,4],[3,0,0],[0,1,8],[3,0,2],[1,1,5],[1,2,5],[0,3,7],[2,3,1],[1,0,0]],"limit":11}, "5 [0,0,0,0,5,0,0,5,0,0,0] 1101"],
  ["dinic", {"n":6,"source":4,"sink":1,"edges":[[4,0,1],[3,0,3],[4,0,7],[1,1,1],[3,2,9],[5,3,4],[5,1,6],[3,0,0],[0,1,1],[1,3,7],[3,0,0]],"limit":null}, "1 [1,0,0,0,0,0,0,0,1,0,0] 100010"],
  ["dinic", {"n":2,"source":0,"sink":1,"edges":[[1,1,2],[0,0,1],[0,1,0],[1,1,3],[1,0,4],[0,0,6],[1,0,7],[0,1,7],[1,0,2],[0,0,7],[0,1,0]],"limit":null}, "7 [0,0,0,0,0,0,0,7,0,0,0] 10"],
  ["dinic", {"n":2,"source":1,"sink":0,"edges":[[0,1,4],[1,0,9],[1,0,2],[1,0,1],[0,1,8],[0,0,5],[0,0,8],[1,1,3],[1,0,5],[0,0,1]],"limit":11}, "11 [0,9,2,0,0,0,0,0,0,0] 11"],
  ["cut", {"n":7,"source":6,"sink":4,"edges":[[0,4,8],[2,4,9],[3,2,6],[5,5,0],[0,1,1],[0,2,6],[6,4,5],[0,1,9],[5,5,7],[0,6,5],[3,3,6],[6,1,8]],"limit":null}, "5 [0,0,0,0,0,0,5,0,0,0,0,0] 0100001"],
  ["cut", {"n":3,"source":2,"sink":0,"edges":[[0,1,0],[0,0,3],[1,2,9],[0,1,1],[0,1,1],[1,1,1],[1,0,6],[2,0,3],[0,0,6],[1,0,0],[1,0,9]],"limit":null}, "3 [0,0,0,0,0,0,0,3,0,0,0] 001"],
  ["cut", {"n":3,"source":0,"sink":1,"edges":[[1,1,7],[2,2,6],[0,0,1],[0,1,8],[1,2,4],[0,1,4],[1,0,7],[2,0,9],[0,1,8],[2,0,9],[2,2,6]],"limit":null}, "20 [0,0,0,8,0,4,0,0,8,0,0] 100"],
  ["cut", {"n":4,"source":3,"sink":2,"edges":[[2,0,0],[0,1,9],[2,0,5],[2,3,8],[2,3,4],[3,1,1],[3,3,9],[3,2,2],[2,0,3],[3,3,0]],"limit":null}, "2 [0,0,0,0,0,0,0,2,0,0] 0101"],
  ["cut", {"n":3,"source":2,"sink":0,"edges":[[0,1,1],[1,1,8],[2,1,1],[2,0,5],[0,1,8],[1,0,4],[2,2,8],[0,2,0],[2,2,9]],"limit":null}, "6 [0,0,1,5,0,1,0,0,0] 001"],
  ["cut", {"n":7,"source":4,"sink":0,"edges":[[3,0,0],[4,0,8],[1,0,6],[6,3,1],[6,2,5],[5,6,6],[0,5,5],[2,5,0],[1,1,0]],"limit":null}, "8 [0,8,0,0,0,0,0,0,0] 0000100"],
  ["cut", {"n":6,"source":4,"sink":5,"edges":[[2,2,4],[1,5,4],[5,3,1],[4,2,0],[2,5,5],[2,5,0],[2,5,0],[4,5,9]],"limit":null}, "9 [0,0,0,0,0,0,0,9] 000010"],
  ["matching", {"leftSize":3,"rightSize":3,"edges":[[2,1],[1,0],[0,2],[2,0],[1,0],[0,1],[1,1],[2,0],[2,2],[2,1],[0,0],[2,0]]}, "3 [2,0,1]"],
  ["matching", {"leftSize":1,"rightSize":4,"edges":[[0,3],[0,1],[0,3],[0,2],[0,3],[0,3],[0,0],[0,2],[0,3],[0,3],[0,3]]}, "1 [3]"],
  ["matching", {"leftSize":2,"rightSize":1,"edges":[[0,0],[0,0],[0,0],[1,0],[0,0],[0,0],[0,0],[1,0],[0,0],[0,0]]}, "1 [0,-1]"],
  ["matching", {"leftSize":2,"rightSize":3,"edges":[[1,1],[1,1],[1,0],[0,2],[1,2],[0,0],[0,2],[1,1],[1,1],[1,2]]}, "2 [2,1]"],
  ["matching", {"leftSize":6,"rightSize":6,"edges":[[1,1],[2,1],[4,1],[1,5],[1,0],[3,3],[5,5],[4,4],[0,4]]}, "5 [4,0,1,3,-1,5]"],
  ["matching", {"leftSize":4,"rightSize":5,"edges":[[1,4],[0,3],[2,2],[0,1],[3,3],[3,3],[3,1],[1,3],[1,0]]}, "4 [3,4,2,1]"],
  ["matching", {"leftSize":4,"rightSize":6,"edges":[[0,4],[0,2],[1,0],[3,2],[3,2],[0,3],[1,5],[3,1],[3,1]]}, "3 [4,0,-1,2]"],
];

for (const [id, input, want] of CPP) assert.equal(asCpp(id, input), want, `${id} C++ ${JSON.stringify(input)}`);
for (const [mode, input, want] of CPP_CORE) assert.equal(coreAsCpp(mode, input), want, `${mode} C++ ${JSON.stringify(input)}`);

// ---- 素朴な別実装 ----------------------------------------------------------------------
const randomArcs = (n, m, hi) => Array.from({length: m}, () => [random(n), random(n), random(hi + 1)]);
const directedCut = (edges, side) => edges.reduce((sum, [u, v, c]) => sum + (side[u] && !side[v] ? c : 0), 0);
const undirectedCut = (edges, side) => edges.reduce((sum, [u, v, c]) => sum + (side[u] !== side[v] ? c : 0), 0);
const sideOf = (n, mask) => range(n).map(v => Boolean(mask >> v & 1));
const fromBits = text => (text === "-" ? [] : text.split("").map(c => c === "1"));
function minStCut(n, edges, s, t, cut = directedCut) {
  let best = Infinity;
  for (let mask = 0; mask < 1 << n; mask++) if ((mask >> s & 1) && !(mask >> t & 1)) best = Math.min(best, cut(edges, sideOf(n, mask)));
  return best;
}
// 辺の部分集合のうちマッチングになるものを全部
function matchings(edges, endpoints) {
  const out = [];
  for (let mask = 0; mask < 1 << edges.length; mask++) {
    const used = new Set(); let ok = true;
    for (let i = 0; i < edges.length && ok; i++) if (mask >> i & 1) for (const key of endpoints(edges[i])) { if (used.has(key)) ok = false; used.add(key); }
    if (ok) out.push(range(edges.length).filter(i => mask >> i & 1));
  }
  return out;
}
const bipartiteEnds = e => [`L${e[0]}`, `R${e[1]}`];
const randomBipartite = (maxSide, maxM, extra) => { const left = random(maxSide + 1), right = random(maxSide + 1); return {left, right, edges: left && right ? Array.from({length: random(maxM + 1)}, () => [random(left), random(right), ...(extra ? [extra()] : [])]) : []}; };

for (let trial = 0; trial < 150; trial++) {
  // push_relabel：最大流 = 最小カット。流量は容量の範囲で保存則を満たし、source_side は最小カット
  { const n = between(2, 6), s = random(n), t = (s + 1 + random(n - 1)) % n, edges = randomArcs(n, random(11), 9), r = check("push_relabel", {n, source: s, sink: t, edges}).result;
    assert.equal(r.value, minStCut(n, edges, s, t));
    const net = Array(n).fill(0); edges.forEach(([u, v, c], i) => { assert.ok(r.flow[i] >= 0 && r.flow[i] <= c); net[u] -= r.flow[i]; net[v] += r.flow[i]; });
    range(n).forEach(v => assert.equal(net[v], v === s ? 0 - r.value : v === t ? r.value : 0));
    const side = fromBits(r.source_side); assert.ok(side[s] && !side[t]); assert.equal(directedCut(edges, side), r.value); }
  // stoer_wagner：全域最小カット（空でない真部分集合で分ける）
  { const n = random(7), edges = n ? randomArcs(n, random(11), 9) : [], r = check("stoer_wagner", {n, edges}).result;
    if (n < 2) assert.equal(r.result, "nullopt");
    else { let best = Infinity; for (let mask = 1; mask < (1 << n) - 1; mask++) best = Math.min(best, undirectedCut(edges, sideOf(n, mask)));
      assert.equal(r.cost, best); const side = fromBits(r.side); assert.ok(side.some(Boolean) && !side.every(Boolean)); assert.equal(undirectedCut(edges, side), best); } }
  // gomory_hu_tree：木の道の最小 = 2 頂点間の最小カット。木の辺を外した 2 つの側のカットがその辺の値
  { const n = between(1, 6), edges = randomArcs(n, random(11), 9), r = check("gomory_hu_tree", {n, edges}).result, tree = r.edges;
    assert.equal(tree.length, n - 1);
    const adj = range(n).map(() => []); tree.forEach(([v, p, c], i) => { adj[v].push([p, c, i]); adj[p].push([v, c, i]); });
    const walk = (from, skip) => { const seen = Array(n).fill(false), low = Array(n).fill(Infinity); seen[from] = true;
      for (const stack = [from]; stack.length;) { const v = stack.pop(); for (const [u, c, i] of adj[v]) if (i !== skip && !seen[u]) { seen[u] = true; low[u] = Math.min(low[v], c); stack.push(u); } } return {seen, low}; };
    for (let s = 0; s < n; s++) { const {low} = walk(s, -1); for (let t = s + 1; t < n; t++) assert.equal(low[t], minStCut(n, edges, s, t, undirectedCut), `gomory_hu ${s}-${t}`); }
    tree.forEach(([v, , c], i) => assert.equal(undirectedCut(edges, walk(v, i).seen), c)); }
  // bipartite_vertex_cover：被覆の大きさ = 最大マッチング（König）。全部の辺を覆い、独立集合はその補集合
  { const g = randomBipartite(5, 9), r = check("bipartite_vertex_cover", g).raw, best = Math.max(0, ...matchings(g.edges, bipartiteEnds).map(m => m.length));
    assert.equal(r.matching.cardinality, best); assert.equal(r.left_cover.length + r.right_cover.length, best);
    for (const [u, v] of g.edges) assert.ok(r.left_cover.includes(u) || r.right_cover.includes(v));
    assert.deepEqual([...r.left_cover, ...r.left_independent].sort((a, b) => a - b), range(g.left));
    assert.deepEqual([...r.right_cover, ...r.right_independent].sort((a, b) => a - b), range(g.right)); }
  // dulmage_mendelsohn：allowed_edge は「その辺を使う最大マッチングがある」
  { const g = randomBipartite(4, 9), r = check("dulmage_mendelsohn", g).raw, all = matchings(g.edges, bipartiteEnds), best = Math.max(...all.map(m => m.length));
    assert.equal(r.matching.cardinality, best);
    g.edges.forEach((e, i) => assert.equal(r.allowed_edge[i], all.some(m => m.length === best && m.includes(i)), `allowed ${i}`)); }
  // bipartite_edge_coloring：色の数 = 最大次数、同じ頂点の辺は別の色
  { const g = randomBipartite(5, 12), r = check("bipartite_edge_coloring", g).raw, deg = new Map();
    for (const e of g.edges) for (const k of bipartiteEnds(e)) deg.set(k, (deg.get(k) || 0) + 1);
    assert.equal(r.color_count, Math.max(0, ...deg.values()));
    const seen = new Set(); g.edges.forEach((e, i) => { assert.ok(r.color[i] >= 0 && r.color[i] < r.color_count); for (const k of bipartiteEnds(e)) { const key = `${k}/${r.color[i]}`; assert.ok(!seen.has(key)); seen.add(key); } }); }
  // maximum_weight_bipartite_matching：全マッチングの重みの最大（組まない頂点があってよい）
  { const g = randomBipartite(4, 9, () => between(-9, 20)), r = check("maximum_weight_bipartite_matching", g).raw;
    assert.equal(r.weight, Math.max(0, ...matchings(g.edges, bipartiteEnds).map(m => m.reduce((s, i) => s + g.edges[i][2], 0))));
    assert.equal(r.pairs.reduce((s, [u, v]) => s + Math.max(...g.edges.filter(e => e[0] === u && e[1] === v).map(e => e[2])), 0), r.weight); }
  // rank_maximal_matching：rank の小さい順に本数を並べた列（profile）が辞書順で最大
  { const g = randomBipartite(4, 9, () => between(1, 4)), r = check("rank_maximal_matching", g).raw, ranks = [...new Set(g.edges.map(e => e[2]))].sort((a, b) => a - b);
    const profile = m => ranks.map(k => m.filter(i => g.edges[i][2] === k).length), cmp = (a, b) => { for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) return a[i] - b[i]; return 0; };
    let best = ranks.map(() => 0); for (const m of matchings(g.edges, bipartiteEnds)) if (cmp(profile(m), best) > 0) best = profile(m);
    assert.deepEqual(r.profile, best); assert.deepEqual(r.ranks, ranks); assert.deepEqual(profile(r.edge_ids), best);
    r.edge_ids.forEach(i => { assert.equal(r.left_match[g.edges[i][0]], g.edges[i][1]); assert.equal(r.right_match[g.edges[i][1]], g.edges[i][0]); }); }
  // general_weighted_matching：一般グラフの全マッチングの重みの最大。辺は端点の組ごとに最大の重み（同じなら先の辺）
  { const n = random(8), edges = n ? Array.from({length: random(11)}, () => [random(n), random(n), between(-5, 20)]) : [], r = check("general_weighted_matching", {n, edges}).raw;
    const usable = range(edges.length).filter(i => edges[i][0] !== edges[i][1] && edges[i][2] > 0);
    const best = Math.max(0, ...matchings(usable.map(i => edges[i]), e => [e[0], e[1]]).map(m => m.reduce((s, i) => s + edges[usable[i]][2], 0)));
    assert.equal(r.weight, best);
    r.mate.forEach((u, v) => { if (u >= 0) { assert.equal(r.mate[u], v); const id = r.mate_edge[v], [a, b, c] = edges[id];
      assert.ok((a === v && b === u) || (a === u && b === v)); assert.equal(id, edges.findIndex(e => Math.min(e[0], e[1]) === Math.min(u, v) && Math.max(e[0], e[1]) === Math.max(u, v) && e[2] === c)); assert.ok(edges.every(e => Math.min(e[0], e[1]) !== Math.min(u, v) || Math.max(e[0], e[1]) !== Math.max(u, v) || e[2] <= c)); } });
    assert.equal(r.edge_ids.reduce((s, id) => s + edges[id][2], 0), r.weight); }
}

// 費用つきの流れ：流量を全部並べて、釣り合いと上下限を満たす中の最小費用。ポテンシャルは相補性（c + p[u] − p[v]）を満たす
function* flows(edges, at = 0, cur = []) {
  if (at === edges.length) { yield cur.slice(); return; }
  for (let f = edges[at][2]; f <= edges[at][3]; f++) { cur.push(f); yield* flows(edges, at + 1, cur); cur.pop(); }
}
function bruteCost(n, balance, edges) {
  let best = null;
  for (const f of flows(edges)) {
    const net = Array(n).fill(0); edges.forEach(([u, v], i) => { net[u] += f[i]; net[v] -= f[i]; });
    if (net.every((x, v) => x === balance[v])) { const cost = edges.reduce((s, e, i) => s + e[4] * f[i], 0); if (best === null || cost < best) best = cost; }
  }
  return best;
}
for (let trial = 0; trial < 120; trial++) {
  const n = between(1, 4), balance = range(n).map(() => between(-3, 3));
  if (random(3)) balance[random(n)] -= balance.reduce((a, b) => a + b, 0);
  if (balance.some(b => Math.abs(b) > 9)) balance.fill(0);
  const edges = Array.from({length: random(5)}, () => { const lo = between(-3, 2); return [random(n), random(n), lo, lo + random(4), between(-9, 9)]; });
  for (const id of ["min_cost_b_flow", "cost_scaling_b_flow", "min_cost_circulation"]) {
    const b = id === "min_cost_circulation" ? Array(n).fill(0) : balance, input = id === "min_cost_circulation" ? {n, edges} : {n, balance, edges};
    const out = check(id, input), best = bruteCost(n, b, edges);
    if (best === null) { assert.equal(out.result.result, "nullopt", `${id} infeasible`); continue; }
    const r = out.raw; assert.equal(r.cost, best, `${id} cost`);
    const net = Array(n).fill(0); edges.forEach(([u, v, lo, hi, c], i) => { assert.ok(r.flow[i] >= lo && r.flow[i] <= hi); net[u] += r.flow[i]; net[v] -= r.flow[i];
      const reduced = c + r.potential[u] - r.potential[v]; if (r.flow[i] < hi) assert.ok(reduced >= 0, `${id} reduced cost`); if (r.flow[i] > lo) assert.ok(reduced <= 0, `${id} reduced cost`); });
    assert.deepEqual(net, b);
  }
}
// lower_bound_flow：maximum_flow は実行可能な流れの中で始点から出る正味量が最大、feasible_flow・feasible_circulation は実行可能な 1 つ
for (let trial = 0; trial < 150; trial++) {
  const method = ["maximum_flow", "feasible_flow", "feasible_circulation"][random(3)], circ = method === "feasible_circulation", n = circ ? between(1, 4) : between(2, 4);
  const s = random(n), t = (s + 1 + random(Math.max(1, n - 1))) % n, edges = Array.from({length: random(5)}, () => { const lo = random(3) ? 0 : random(3); return [random(n), random(n), lo, lo + random(3)]; });
  const input = circ ? {method, n, edges} : {method, n, source: s, sink: t, edges}, out = check("lower_bound_flow", input);
  const valid = f => { const net = Array(n).fill(0); edges.forEach(([u, v], i) => { net[u] += f[i]; net[v] -= f[i]; }); return net.every((x, v) => x === 0 || (!circ && (v === s || v === t))) ? net[s] : null; };
  let best = null; for (const f of flows(edges.map(e => [e[0], e[1], e[2], e[3]]))) { const value = valid(f); if (value !== null && (best === null || value > best)) best = value; }
  if (best === null) { assert.equal(out.result.result, "nullopt"); continue; }
  const flow = circ ? (Array.isArray(out.raw) ? out.raw : out.raw.flow) : out.raw.flow;
  flow.forEach((f, i) => assert.ok(f >= edges[i][2] && f <= edges[i][3]));
  const value = valid(flow); assert.notEqual(value, null);
  if (!circ) assert.equal(out.raw.value, value);
  if (method === "maximum_flow") assert.equal(value, best);
}
// project_selection：2^n 通りの選び方を全部試す（必ず守る条件を満たすものの中で最小の費用）
for (let trial = 0; trial < 200; trial++) {
  const n = between(1, 4), ops = [];
  for (let k = between(1, 9); ops.length < k;) {
    const v = () => random(n), c = () => between(-9, 9), kind = random(8);
    if (kind === 0) ops.push(["add_cost", v(), c(), c()]);
    else if (kind === 1) ops.push(["add_profit", v(), c()]);
    else if (kind === 2) ops.push(["add_penalty", v(), v(), random(10)]);
    else if (kind === 3) ops.push(["imply", v(), v()]);
    else if (kind === 4) ops.push(["force", v(), random(2)]);
    else if (kind === 5) { const e = [c(), c(), c(), c()]; if (e[0] + e[3] <= e[1] + e[2]) ops.push(["add_pairwise", v(), v(), ...e]); }
    else ops.push(["solve"]);
  }
  const out = check("project_selection", {n, ops}), applied = [];
  ops.forEach((op, k) => {
    if (op[0] !== "solve") { applied.push(op); return; }
    let best = null;
    for (let mask = 0; mask < 1 << n; mask++) {
      const x = v => (mask >> v & 1) === 1; let cost = 0, ok = true;
      for (const [name, a, b, c, d, e, f] of applied) {
        if (name === "add_cost") cost += x(a) ? c : b;
        else if (name === "add_profit") cost -= x(a) ? b : 0;
        else if (name === "add_penalty") cost += x(a) && !x(b) && a !== b ? c : 0;
        else if (name === "imply") ok = ok && (!x(a) || x(b));
        else if (name === "force") ok = ok && x(a) === (b === 1);
        else if (name === "add_pairwise") cost += [[c, d], [e, f]][x(a) ? 1 : 0][x(b) ? 1 : 0];
      }
      if (ok && (best === null || cost < best)) best = cost;
    }
    if (best === null) { assert.equal(out.answers[k], "nullopt"); return; }
    const [cost, chosen] = out.answers[k].split(" ");
    assert.equal(Number(cost), best, `project_selection ${JSON.stringify(applied)}`);
    assert.equal(chosen.length, n);
  });
}
// dynamic_unit_flow：各操作の後の値 = 有効な辺（容量 1）だけの最小カット。min_cut は始点を含み終点を含まない最小カット
for (let trial = 0; trial < 150; trial++) {
  const n = between(2, 5), s = random(n), t = (s + 1 + random(n - 1)) % n, ops = [], arcs = [];
  for (let k = between(1, 10); ops.length < k;) {
    const kind = random(5);
    if (kind <= 1) { ops.push(["add_edge", random(n), random(n), random(4) ? 1 : 0]); arcs.push(null); }
    else if (kind === 2 && arcs.length) ops.push(["set_enabled", random(arcs.length), random(2)]);
    else if (kind === 3) ops.push(["value"]);
    else if (kind === 4) ops.push(["min_cut"]);
  }
  const out = check("dynamic_unit_flow", {n, source: s, sink: t, ops}), edges = [], on = [];
  ops.forEach((op, k) => {
    if (op[0] === "add_edge") { edges.push([op[1], op[2], 1]); on.push(op[3] === 1); }
    if (op[0] === "set_enabled") on[op[1]] = op[2] === 1;
    const live = edges.filter((e, i) => on[i]), value = minStCut(n, live, s, t);
    if (op[0] === "add_edge") assert.equal(out.answers[k], edges.length - 1);
    else if (op[0] === "min_cut") { const side = range(n).map(v => out.answers[k].includes(String(v))); assert.ok(side[s] && !side[t]); assert.equal(directedCut(live, side), value); }
    else assert.equal(out.answers[k], value, `dynamic_unit_flow ${JSON.stringify(ops.slice(0, k + 1))}`);
  });
}

// ---- docs/graph_flow/*.md の使用例 ------------------------------------------------
{
  assert.equal(V.run("push_relabel", {n: 3, source: 0, sink: 2, edges: [[0, 1, 5], [1, 2, 3], [0, 2, 1]]}).result.value, 4);
  assert.equal(V.run("stoer_wagner", {n: 3, edges: [[0, 1, 1], [1, 2, 2], [0, 2, 4]]}).result.cost, 3);
  assert.equal(V.run("gomory_hu_tree", {n: 3, edges: [[0, 1, 2], [1, 2, 3], [0, 2, 4]]}).result.edges.map(e => e[2]).sort((a, b) => a - b).join(" "), "5 6");
  const cover = V.run("bipartite_vertex_cover", {left: 3, right: 3, edges: [[0, 0], [1, 0], [2, 1]]}).raw;
  assert.equal(`${cover.matching.cardinality} ${cover.left_cover.length + cover.right_cover.length} ${cover.left_independent.length + cover.right_independent.length}`, "2 2 4");
  assert.equal(bits(V.run("dulmage_mendelsohn", {left: 2, right: 2, edges: [[0, 0], [0, 1], [1, 1]]}).raw.allowed_edge), "101");
  assert.equal(V.run("bipartite_edge_coloring", {left: 2, right: 2, edges: [[0, 0], [0, 1], [1, 0], [1, 1]]}).raw.color_count, 2);
  assert.equal(V.run("maximum_weight_bipartite_matching", {left: 2, right: 2, edges: [[0, 0, 5], [0, 1, 8], [1, 0, 7], [1, 1, -1]]}).raw.weight, 15);
  assert.equal(V.run("rank_maximal_matching", {left: 2, right: 2, edges: [[0, 0, 1], [0, 1, 2], [1, 0, 2]]}).raw.profile.join(" "), "1 0");
  for (const id of ["min_cost_b_flow", "cost_scaling_b_flow"]) { const r = V.run(id, {n: 2, balance: [2, -2], edges: [[0, 1, 0, 3, -4]]}).raw; assert.equal(`${r.cost} ${r.flow[0]}`, "-8 2"); }
  assert.equal(V.run("min_cost_circulation", {n: 2, edges: [[0, 1, 0, 3, -4], [1, 0, 0, 2, 1]]}).raw.cost, -6);
  const lb = V.run("lower_bound_flow", {method: "maximum_flow", n: 3, source: 0, sink: 2, edges: [[0, 1, 1, 4], [1, 2, 1, 3], [0, 2, 0, 2]]}).raw;
  assert.equal(`${lb.value} ${lb.flow.join(" ")}`, "5 3 3 2");
  assert.equal(V.run("project_selection", {n: 2, ops: [["add_profit", 0, 7], ["add_profit", 1, -2], ["imply", 0, 1], ["solve"]]}).answers[3], "-5 11");
  const dyn = V.run("dynamic_unit_flow", {n: 3, source: 0, sink: 2, ops: [["add_edge", 0, 1, 1], ["add_edge", 1, 2, 1], ["value"], ["set_enabled", 0, 0], ["add_edge", 0, 2, 1], ["value"]]}).answers;
  assert.equal(`${dyn[2]} ${dyn[3]} ${dyn[5]}`, "1 0 1");
  const gw = V.run("general_weighted_matching", {n: 3, edges: [[0, 1, 5], [1, 2, 7], [2, 0, 4]]}).raw;
  assert.equal(`${gw.weight} ${gw.edge_ids.length}`, "7 1");
}

// ---- 旧ページ（b_7_11・graph_a・graph_advanced）のブラウザテストが確かめていた入力 ----------------------
{
  assert.equal(V.run("push_relabel", {n: 2, source: 0, sink: 1, edges: [[0, 1, 5]]}).result.value, 5);
  assert.equal(V.run("project_selection", {n: 2, ops: [["add_cost", 0, 0, -7], ["add_cost", 1, 0, 2], ["imply", 0, 1], ["solve"]]}).answers[3], "-5 11");
  assert.equal(V.run("cost_scaling_b_flow", {n: 2, balance: [4, -4], edges: [[0, 1, 0, 3, 1]]}).result.result, "nullopt");
  const dyn = V.run("dynamic_unit_flow", {n: 2, source: 0, sink: 1, ops: [["add_edge", 0, 1, 1], ["value"], ["set_enabled", 0, 0], ["value"]]}).answers;
  assert.deepEqual([dyn[1], dyn[3]], [1, 0]);
}

// ---- 入力の誤り（C++ が例外や assert で止まる入力も、図では入力の誤りとして知らせる）--------
const errors = [
  ["push_relabel", {n: 3, source: 1, sink: 1, edges: []}, /別の頂点/],
  ["push_relabel", {n: 3, source: 0, sink: 2, edges: [[0, 1, -1]]}, /0 以上/],
  ["stoer_wagner", {n: 3, edges: [[0, 1, -2]]}, /負の容量/],
  ["gomory_hu_tree", {n: 3, edges: [[0, 3, 1]]}, /頂点は 0〜2/],
  ["bipartite_vertex_cover", {left: 2, right: 1, edges: [[0, 1]]}, /右は 0〜0/],
  ["dulmage_mendelsohn", {left: 6, right: 1, edges: []}, /左の頂点数/],
  ["rank_maximal_matching", {left: 1, right: 1, edges: [[0, 0, 0]]}, /rank は 1 以上/],
  ["maximum_weight_bipartite_matching", {left: 1, right: 1, edges: [[0, 0]]}, /3 個の整数/],
  ["min_cost_b_flow", {n: 2, balance: [0, 0], edges: [[0, 1, 3, 1, 0]]}, /下限 3 が上限 1 より大きい/],
  ["min_cost_b_flow", {n: 2, balance: [0], edges: []}, /頂点の数/],
  ["lower_bound_flow", {method: "best", n: 2, edges: []}, /maximum_flow/],
  ["lower_bound_flow", {method: "maximum_flow", n: 2, source: 0, sink: 0, edges: []}, /別の頂点/],
  ["project_selection", {n: 2, ops: [["add_penalty", 0, 1, -1]]}, /罰金は 0 以上/],
  ["project_selection", {n: 2, ops: [["add_pairwise", 0, 1, 0, 0, 0, 1]]}, /劣モジュラ/],
  ["project_selection", {n: 2, ops: [["select", 0]]}, /名前が分かりません/],
  ["dynamic_unit_flow", {n: 3, source: 0, sink: 2, ops: [["set_enabled", 0, 1]]}, /辺の番号/],
  ["general_weighted_matching", {n: 2, edges: [[0, 2, 1]]}, /頂点は 0〜1/],
  ["general_weighted_matching", {n: 9, edges: []}, /頂点数 n は 0〜8/],
];
for (const [id, input, pattern] of errors) assert.throws(() => V.run(id, input), pattern, id);

// ---- 手順どうしが状態を共有しない（後の手順を書き換えても前の手順は変わらない）-------------------
{ const out = V.run("general_weighted_matching", {n: 4, edges: [[0, 1, 5], [1, 2, 7], [2, 0, 4], [2, 3, 3]]}), first = JSON.stringify(out.steps[0]);
  out.steps[1].panels[0].graph.edges.push([0, 0, "x", ""]); out.steps[1].state.vertex_mate = 99;
  assert.equal(JSON.stringify(out.steps[0]), first); }

console.log(`graph_flow variants: ${CPP.length} + ${CPP_CORE.length} C++ outputs, ${runs} runs / ${steps} steps (brute force: cuts, matchings, flows, selections), docs examples and ${errors.length} input errors passed`);
