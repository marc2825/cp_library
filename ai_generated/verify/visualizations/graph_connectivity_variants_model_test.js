"use strict";
// graph_connectivity の新しいページ（visualizations/graph_connectivity）の 22 件を確かめる。
// ・model.js の 7 件と variants_model.js の 15 件の出力を、作業中に C++（graph_connectivity/*.hpp）で出した値（下の CPP_CORE・CPP）と比べる。
// ・variants_model.js の 15 件を、素朴な別実装（単純閉路・最小カット・順列・支配の定義・誘導部分グラフの全探索など）と乱択で比べる。
// ・docs/graph_connectivity/*.md の使用例が出す値と、入力の誤りを確かめる。
// model.js の 7 件の素朴な別実装との比較は graph_connectivity_model_test.js にある。
const assert = require("node:assert/strict");
const V = require("../../visualizations/graph_connectivity/variants_model.js");
const Core = require("../../visualizations/graph_connectivity/model.js");
let seed = 52021;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const range = n => Array.from({length: n}, (_, i) => i);
const vec = a => `[${a.join(",")}]`, vv = a => `[${a.map(vec).join(",")}]`;
const und = (n, edges, more = {}) => ({n, directed: "undirected", edges, ...more}), dir = (n, edges, more = {}) => ({n, directed: "directed", edges, ...more});
const randomEdges = (n, m, {loops = true, simple = false} = {}) => {
  const out = [], seen = new Set();
  for (let t = 0; out.length < m && t < 300; t++) {
    const u = random(n), v = random(n), key = `${Math.min(u, v)},${Math.max(u, v)}`;
    if ((!loops || simple) && u === v) continue;
    if (simple && seen.has(key)) continue;
    seen.add(key); out.push([u, v]);
  }
  return out;
};
const sameSets = (a, b) => assert.deepEqual(a.map(x => x.slice().sort((p, q) => p - q).join(" ")).sort(), b.map(x => x.slice().sort((p, q) => p - q).join(" ")).sort());

// ---- 手順の並び：操作列のある 2 件は組み立てを操作 −1、操作 k の手順を k に。ほかはすべて操作 0 の下に並べる --------
const WITH_OPS = new Set(["two_sat", "incremental_scc"]);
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
    assert.ok(!/undefined|NaN/.test(step.title + step.detail), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(step.state && typeof step.state === "object", `${id}: state`);
    assert.ok(Array.isArray(step.panels) && step.panels.length, `${id}: panels`);
    for (const panel of step.panels) if (panel.graph) for (const e of panel.graph.edges) assert.ok(e[0] < panel.graph.n && e[1] < panel.graph.n, `${id}: edge inside the figure`);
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
  const s = r.result, raw = r.raw || {};
  if (id === "block_cut_tree") return `${vv(s.blocks)} ${s.forest_size} ${s.forest_edge_count}`;
  if (id === "eulerian_trail") return s.trail === "nullopt" ? "nullopt" : `${vec(s.vertices)} ${vec(s.edge_ids)}`;
  if (id === "st_numbering") return s.result === "nullopt" ? "nullopt" : `${vec(s.order)} ${vec(s.rank)} [${s.oriented_edges.map(t => t.replace("→", ">")).join(",")}]`;
  if (id === "unicyclic_decomposition") return s.result === "nullopt" ? "nullopt" : `${vec(s.cycle)} ${vec(s.cycle_edge_ids)} ${vec(s.root)} ${vec(s.parent)} ${vec(raw.parent_edge)} ${vec(s.depth)} ${vv(raw.trees)}`;
  if (id === "cactus_decomposition") return `${s.is_cactus ? 1 : 0}` + raw.blocks.map(b => ` ${vec(b.vertices)}${vec(b.edge_ids)}${vec(b.cycle)}${vec(b.cycle_edge_ids)}`).join("");
  if (id === "three_edge_connected_components") return vv(s.groups.map(t => t.split(" ").map(Number)));
  if (id === "dominator_tree") return `${vec(s.idom)} ${vec(s.tin)} ${vec(s.tout)}`;
  if (id === "chordal_graph") return `${s.is_chordal ? 1 : 0} ${vec(s.perfect_elimination_order)} ${vec(s.color || [])} ${vec(s.maximum_clique)} ${s.chromatic_number || 0} ${vec(s.violation || [-1, -1, -1])}`;
  if (id === "tree_decomposition_width_2") return s.result === "nullopt" ? "nullopt" : `${vec(s.elimination_order)} ${vv(s.bags.map(b => b.split(" ").map(Number)))} [${s.forest.map(t => t.replace("−", "-")).join(",")}]`;
  if (id === "dag_reachability") return s.result ? "throw" : `${s.matrix.map(row => row + ",").join("")} ${(s.reachable || []).map(b => (b ? 1 : 0)).join("")}`;
  if (id === "spqr_tree") return s.result === "nullopt" ? "nullopt" : raw.nodes.map(nd => `${nd.kind}:${nd.edges.map(e => `(${e.join(",")})`).join("")}|`).join("") + raw.original_location.map(([a, b]) => `${a}.${b},`).join("") + ` [${raw.tree.map(([a, b]) => `${a}-${b}`).join(",")}]`;
  if (id === "tree_decomposition") return `${s.width} ${s.optimal ? 1 : 0} ${vec(s.elimination_order)} ${vv(s.bags.map(b => b.split(" ").map(Number)))} [${s.forest.map(t => t.replace("−", "-")).join(",")}]`;
  if (id === "cograph_canonical_form") {
    if (s.code === "nullopt") return "nullopt";
    if (s.code === "E") return "E [] -1 ";
    return `${s.code} ${vec(s.vertex_order)} ${raw.root} ` + raw.cotree.map(([k, v, c]) => `${{leaf: 0, union: 1, join: 2}[k]}/${v}/${vec(c)};`).join("");
  }
  if (id === "two_sat") return x.ops.map((op, k) => (op[0] === "solve" ? `${r.answers[k] === "nullopt" ? "nullopt" : r.answers[k].split(" ").map(t => t.split("=")[1]).join("")};` : "")).join("");
  if (id === "incremental_scc") return x.ops.map((op, k) => {
    const a = r.answers[k];
    if (op[0] !== "components") return `${typeof a === "boolean" ? (a ? 1 : 0) : a};`;
    const groups = a.split("} {").map(t => t.replace(/[{}]/g, "").split(" ").map(Number)), comp = [];
    groups.forEach((g, i) => g.forEach(v => { comp[v] = i; }));
    return `${vec(comp)}${vv(groups)};`;
  }).join("");
  throw new Error(id);
}
function coreAsCpp(mode, x) {
  const s = Core.trace(mode, x).state;
  if (mode === "scc" || mode === "components") return vec(s.component) + vv(s.groups);
  if (mode === "condensation") return `${vec(s.component)} [${s.dagArcs.map(a => `${a.from}-${a.to}`).join(",")}]${vec(s.dagArcs.map(a => a.original))}`;
  if (mode === "lowlink") return vec(s.ord) + vec(s.low) + vec(s.parent) + vec(s.parentEdge) + vec(s.subtree) + vec(s.articulation) + vec(s.bridgeEdges);
  return s.bipartite === false ? "nullopt" : vec(s.colors);
}

const CPP = [
  ["block_cut_tree",{"n":8,"directed":"undirected","edges":[[6,5],[2,6],[1,1],[2,6],[6,4],[5,7],[3,4],[0,2],[6,1],[0,1],[1,3],[5,4]]},"[[5,7],[2,6,0,1,3,4,5]] 10 9"],
  ["block_cut_tree",{"n":7,"directed":"undirected","edges":[[4,3],[1,6],[3,6],[2,0],[6,1],[0,3],[4,4],[2,2]]},"[[2,0],[4,3],[6,1],[3,6],[0,3],[5]] 13 11"],
  ["block_cut_tree",{"n":7,"directed":"undirected","edges":[[6,0],[1,4],[0,0],[5,5],[2,2]]},"[[6,0],[1,4],[2],[3],[5]] 12 7"],
  ["block_cut_tree",{"n":2,"directed":"undirected","edges":[[1,0],[0,0],[0,1],[1,1],[0,0],[1,1],[0,0],[1,1]]},"[[0,1]] 3 2"],
  ["block_cut_tree",{"n":6,"directed":"undirected","edges":[[1,5]]},"[[0],[1,5],[2],[3],[4]] 11 6"],
  ["block_cut_tree",{"n":3,"directed":"undirected","edges":[]},"[[0],[1],[2]] 6 3"],
  ["three_edge_connected_components",{"n":8,"directed":"undirected","edges":[[1,5],[5,1],[7,5],[3,7],[6,2],[7,5],[1,3],[0,3],[1,4],[4,2],[2,0],[4,6]]},"[[0],[1,3,5,7],[2,4],[6]]"],
  ["three_edge_connected_components",{"n":6,"directed":"undirected","edges":[[1,4],[2,3],[4,0],[3,0],[3,1],[1,1],[0,3],[3,3],[5,2],[0,5]]},"[[0,3],[1],[2],[4],[5]]"],
  ["three_edge_connected_components",{"n":2,"directed":"undirected","edges":[[0,0],[0,1],[1,1],[1,0],[0,1],[0,1],[1,1],[0,0],[1,0],[1,1],[0,1],[0,0]]},"[[0,1]]"],
  ["three_edge_connected_components",{"n":7,"directed":"undirected","edges":[[0,4],[6,5],[3,3],[3,4]]},"[[0],[1],[2],[3],[4],[5],[6]]"],
  ["three_edge_connected_components",{"n":8,"directed":"undirected","edges":[]},"[[0],[1],[2],[3],[4],[5],[6],[7]]"],
  ["three_edge_connected_components",{"n":2,"directed":"undirected","edges":[[1,1],[0,1]]},"[[0],[1]]"],
  ["cactus_decomposition",{"n":7,"directed":"undirected","edges":[[4,6],[0,2],[0,2],[5,0],[3,4],[5,6],[4,3],[4,4],[3,2],[1,3],[2,0],[4,0]]},"0 [4][7][4,4][7] [1,3][9][][] [2,0,4,3,5,6][10,11,6,3,5,0,4,8,2,1][][]"],
  ["cactus_decomposition",{"n":6,"directed":"undirected","edges":[[2,2],[5,3],[3,5],[0,5],[4,3],[0,0],[5,3],[3,5],[3,5]]},"0 [2][0][2,2][0] [0][5][0,0][5] [4,3][4][][] [3,5][8,7,6,2,1][][] [0,5][3][][] [1][][][]"],
  ["cactus_decomposition",{"n":6,"directed":"undirected","edges":[[0,1],[3,4],[0,3],[1,2],[1,4],[0,5]]},"1 [1,2][3][][] [0,3,4,1][2,1,4,0][0,3,4,1,0][2,1,4,0] [0,5][5][][]"],
  ["cactus_decomposition",{"n":5,"directed":"undirected","edges":[[2,4],[0,2],[0,1],[1,3],[0,2]]},"1 [2,4][0][][] [0,2][4,1][0,2,0][4,1] [1,3][3][][] [0,1][2][][]"],
  ["cactus_decomposition",{"n":3,"directed":"undirected","edges":[[2,1],[2,0],[2,0],[0,1]]},"0 [2,0,1][2,3,0,1][][]"],
  ["cactus_decomposition",{"n":1,"directed":"undirected","edges":[[0,0],[0,0]]},"1 [0][0][0,0][0] [0][1][0,0][1]"],
  ["unicyclic_decomposition",{"n":8,"directed":"undirected","edges":[[3,3],[1,4],[0,1],[2,3],[5,1],[2,6],[4,2],[0,1]]},"nullopt"],
  ["unicyclic_decomposition",{"n":8,"directed":"undirected","edges":[[7,1]]},"nullopt"],
  ["unicyclic_decomposition",{"n":8,"directed":"undirected","edges":[[0,4],[4,0],[1,2],[1,5],[2,6],[6,7],[0,1],[0,3]]},"[0,4,0] [1,0] [0,0,0,0,4,0,0,0] [-1,0,1,0,-1,1,2,6] [-1,6,2,7,-1,3,4,5] [0,1,2,1,0,2,3,4] [[0,1,3,2,5,6,7],[4]]"],
  ["unicyclic_decomposition",{"n":7,"directed":"undirected","edges":[[1,3],[0,1],[0,5],[4,6],[2,4],[5,5],[0,2]]},"[5,5] [5] [5,5,5,5,5,5,5] [5,0,0,1,2,-1,4] [2,1,6,0,4,-1,3] [1,2,2,3,3,0,4] [[5,0,1,2,3,4,6]]"],
  ["unicyclic_decomposition",{"n":5,"directed":"undirected","edges":[[1,3],[4,1],[1,2],[0,4],[0,1]]},"[0,1,4,0] [4,1,3] [0,1,1,1,4] [-1,-1,1,1,-1] [-1,-1,2,0,-1] [0,0,1,1,0] [[0],[1,3,2],[4]]"],
  ["unicyclic_decomposition",{"n":4,"directed":"undirected","edges":[[1,3],[2,2],[0,1],[1,2]]},"[2,2] [1] [2,2,2,2] [1,2,-1,1] [2,3,-1,0] [2,1,0,2] [[2,1,3,0]]"],
  ["unicyclic_decomposition",{"n":3,"directed":"undirected","edges":[[0,1],[2,2],[1,2]]},"[2,2] [1] [2,2,2] [1,2,-1] [0,2,-1] [2,1,0] [[2,1,0]]"],
  ["unicyclic_decomposition",{"n":2,"directed":"undirected","edges":[[1,0],[0,1]]},"[0,1,0] [1,0] [0,1] [-1,-1] [-1,-1] [0,0] [[0],[1]]"],
  ["eulerian_trail",{"n":6,"directed":"undirected","edges":[[3,5],[4,0],[5,4],[1,2],[0,3],[5,3],[1,5],[4,3],[5,2],[4,0]],"start":-1},"[0,4,5,3,0,4,3,5,1,2,5] [1,2,0,4,9,7,5,6,3,8]"],
  ["eulerian_trail",{"n":2,"directed":"undirected","edges":[[0,0],[0,0],[0,0],[1,0],[0,1],[0,0],[0,1],[0,1],[1,1]],"start":-1},"[0,0,0,0,1,0,0,1,1,0] [0,1,2,3,4,5,6,8,7]"],
  ["eulerian_trail",{"n":2,"directed":"undirected","edges":[[0,1],[0,1],[0,1],[1,0],[1,0],[1,0],[1,1]],"start":1},"[1,0,1,0,1,0,1,1] [0,1,2,3,4,5,6]"],
  ["eulerian_trail",{"n":3,"directed":"directed","edges":[[1,0],[1,1],[0,0],[0,2]],"start":1},"[1,1,0,0,2] [1,0,2,3]"],
  ["eulerian_trail",{"n":5,"directed":"directed","edges":[],"start":2},"[2] []"],
  ["eulerian_trail",{"n":0,"directed":"directed","edges":[],"start":-1},"[] []"],
  ["eulerian_trail",{"n":6,"directed":"directed","edges":[[3,0],[0,4],[4,1],[0,4],[1,5],[1,1],[4,3],[3,3],[0,0],[0,0]],"start":3},"nullopt"],
  ["eulerian_trail",{"n":3,"directed":"directed","edges":[[0,2],[2,2],[0,2],[2,2],[2,0],[2,2],[0,0]],"start":1},"nullopt"],
  ["st_numbering",{"n":8,"directed":"undirected","edges":[[6,0],[0,1],[1,3],[5,7],[3,7],[6,4],[3,2],[2,0],[7,0],[4,5],[0,7],[2,6]],"s":3,"t":6},"[3,1,2,7,5,4,0,6] [6,1,2,0,5,4,7,3] [0>6,1>0,3>1,7>5,3>7,4>6,3>2,2>0,7>0,5>4,7>0,2>6]"],
  ["st_numbering",{"n":7,"directed":"undirected","edges":[[1,6],[4,6],[4,6],[1,3],[4,6],[2,0],[6,5],[3,4],[0,1],[5,2]],"s":4,"t":3},"[4,6,5,2,0,1,3] [4,5,3,6,0,2,1] [6>1,4>6,4>6,1>3,4>6,2>0,6>5,4>3,0>1,5>2]"],
  ["st_numbering",{"n":5,"directed":"undirected","edges":[[4,2],[0,4],[1,0],[2,0],[3,1],[1,3],[2,3],[1,2],[4,2]],"s":1,"t":4},"[1,0,3,2,4] [1,0,3,2,4] [2>4,0>4,1>0,0>2,1>3,1>3,3>2,1>2,2>4]"],
  ["st_numbering",{"n":5,"directed":"undirected","edges":[[3,1],[2,4],[2,0],[3,4],[4,2],[0,1],[1,3]],"s":1,"t":4},"[1,0,2,3,4] [1,0,2,3,4] [1>3,2>4,0>2,3>4,2>4,1>0,1>3]"],
  ["st_numbering",{"n":5,"directed":"undirected","edges":[[2,3],[4,1],[1,0],[0,2],[3,4]],"s":4,"t":3},"[4,1,0,2,3] [2,1,3,4,0] [2>3,4>1,1>0,0>2,4>3]"],
  ["st_numbering",{"n":2,"directed":"undirected","edges":[[1,0],[0,1],[1,0],[0,1],[0,1]],"s":1,"t":0},"[1,0] [1,0] [1>0,1>0,1>0,1>0,1>0]"],
  ["st_numbering",{"n":8,"directed":"undirected","edges":[[0,2],[5,2],[2,0],[7,1],[0,3],[7,0],[3,4],[6,7],[2,4],[7,2],[6,4],[2,3]],"s":1,"t":7},"nullopt"],
  ["st_numbering",{"n":5,"directed":"undirected","edges":[[2,3],[2,0],[2,1],[1,3]],"s":4,"t":0},"nullopt"],
  ["spqr_tree",{"n":6,"directed":"undirected","edges":[[1,0],[5,3],[4,2],[5,4],[4,3],[2,3],[0,1],[3,0],[1,4]]},"P:(0,1,-1,0,4,3)(1,0,0,-1,-1,-1)(0,1,6,-1,-1,-1)|P:(3,4,-1,2,4,1)(3,4,-1,3,3,2)(3,4,-1,4,2,2)(4,3,4,-1,-1,-1)|S:(5,3,1,-1,-1,-1)(5,4,3,-1,-1,-1)(3,4,-1,4,1,2)|S:(4,2,2,-1,-1,-1)(2,3,5,-1,-1,-1)(3,4,-1,3,1,1)|S:(3,0,7,-1,-1,-1)(3,4,-1,2,1,0)(1,4,8,-1,-1,-1)(0,1,-1,0,0,0)|0.1,2.0,3.0,2.1,1.3,3.1,0.2,4.0,4.2, [0-4,1-4,1-3,1-2]"],
  ["spqr_tree",{"n":5,"directed":"undirected","edges":[[4,2],[3,0],[1,4],[3,4],[3,1],[4,2],[2,0],[0,3]]},"P:(0,3,-1,0,2,2)(3,0,1,-1,-1,-1)(0,3,7,-1,-1,-1)|P:(2,4,-1,2,2,1)(4,2,0,-1,-1,-1)(4,2,5,-1,-1,-1)|S:(2,0,6,-1,-1,-1)(2,4,-1,2,1,0)(0,3,-1,0,0,0)(3,4,-1,3,3,0)|P:(3,4,-1,3,2,3)(3,4,-1,4,4,2)(3,4,3,-1,-1,-1)|S:(1,4,2,-1,-1,-1)(3,1,4,-1,-1,-1)(3,4,-1,4,3,1)|1.1,0.1,4.0,3.2,4.1,1.2,2.0,0.2, [0-2,1-2,2-3,3-4]"],
  ["spqr_tree",{"n":5,"directed":"undirected","edges":[[2,0],[3,1],[0,3],[0,3],[1,4],[4,2],[2,0]]},"P:(0,3,-1,1,1,1)(0,3,2,-1,-1,-1)(0,3,3,-1,-1,-1)|S:(3,1,1,-1,-1,-1)(0,3,-1,1,0,0)(1,4,4,-1,-1,-1)(4,2,5,-1,-1,-1)(0,2,-1,2,2,0)|P:(0,2,-1,2,1,4)(2,0,0,-1,-1,-1)(2,0,6,-1,-1,-1)|2.1,1.0,0.1,0.2,1.2,1.3,2.2, [0-1,1-2]"],
  ["spqr_tree",{"n":3,"directed":"undirected","edges":[[0,2],[2,1],[2,0],[0,1],[0,2],[1,0],[2,1]]},"P:(0,1,-1,0,3,0)(0,1,3,-1,-1,-1)(1,0,5,-1,-1,-1)|P:(0,2,-1,1,3,1)(0,2,0,-1,-1,-1)(2,0,2,-1,-1,-1)(0,2,4,-1,-1,-1)|P:(1,2,-1,2,3,2)(2,1,1,-1,-1,-1)(2,1,6,-1,-1,-1)|S:(0,1,-1,0,0,0)(0,2,-1,1,1,0)(1,2,-1,2,2,0)|1.1,2.1,1.2,0.1,1.3,0.2,2.2, [0-3,1-3,2-3]"],
  ["spqr_tree",{"n":3,"directed":"undirected","edges":[[2,1],[1,0],[0,1],[0,2],[2,1]]},"P:(0,1,-1,0,2,1)(1,0,1,-1,-1,-1)(0,1,2,-1,-1,-1)|P:(1,2,-1,1,2,2)(2,1,0,-1,-1,-1)(2,1,4,-1,-1,-1)|S:(0,2,3,-1,-1,-1)(0,1,-1,0,0,0)(1,2,-1,1,1,0)|1.1,0.1,0.2,2.0,1.2, [0-2,1-2]"],
  ["spqr_tree",{"n":3,"directed":"undirected","edges":[[0,1],[2,0],[1,2]]},"S:(0,1,0,-1,-1,-1)(2,0,1,-1,-1,-1)(1,2,2,-1,-1,-1)|0.0,0.1,0.2, []"],
  ["spqr_tree",{"n":6,"directed":"undirected","edges":[[0,1],[2,1],[5,2],[4,2],[1,5],[5,3],[2,1],[1,5],[3,0]]},"nullopt"],
  ["spqr_tree",{"n":5,"directed":"undirected","edges":[[4,1],[4,0],[4,1],[4,0]]},"nullopt"],
  ["tree_decomposition",{"n":7,"directed":"undirected","edges":[[3,0],[1,2],[0,3],[0,2],[5,4],[4,2],[3,1],[2,6],[6,0],[1,6],[6,5],[3,4],[1,2],[6,4]],"method":"minimum"},"3 1 [0,1,2,3,4,5,6] [[0,2,3,6],[1,2,3,6],[2,3,4,6],[3,4,6],[4,5,6],[5,6],[6]] [0-2,1-2,2-3,3-4,4-5,5-6]"],
  ["tree_decomposition",{"n":2,"directed":"undirected","edges":[[1,1],[0,1],[0,1],[0,1],[0,0],[0,1],[0,1],[1,1],[0,0],[0,1],[1,0],[0,0],[1,0]],"method":"greedy"},"1 0 [0,1] [[0,1],[1]] [0-1]"],
  ["tree_decomposition",{"n":7,"directed":"undirected","edges":[[3,3],[6,3],[3,3],[5,4],[0,4],[6,2]],"method":"greedy"},"1 0 [1,0,2,3,6,4,5] [[0,4],[1],[2,6],[3,6],[4,5],[5],[6]] [0-4,2-6,3-6,4-5]"],
  ["tree_decomposition",{"n":5,"directed":"undirected","edges":[[2,1],[2,0],[1,2],[3,0],[2,2]],"method":"greedy"},"1 0 [4,1,2,0,3] [[0,3],[1,2],[2,0],[3],[4]] [1-2,2-0,0-3]"],
  ["tree_decomposition",{"n":7,"directed":"undirected","edges":[],"method":"minimum"},"0 1 [0,1,2,3,4,5,6] [[0],[1],[2],[3],[4],[5],[6]] []"],
  ["tree_decomposition",{"n":2,"directed":"undirected","edges":[[0,1]],"method":"minimum"},"1 1 [0,1] [[0,1],[1]] [0-1]"],
  ["cograph_canonical_form",{"n":7,"directed":"undirected","edges":[[6,4],[6,5],[5,4],[0,5],[3,6],[2,4],[3,2],[3,4],[1,5],[0,6],[1,2],[3,0],[0,2],[0,4],[6,2],[1,4],[3,5]],"colors":[]},"J(L0;U(J(L0;L0;L0;)L0;)U(L0;L0;)) [4,0,3,6,1,2,5] 10 0/0/[];0/3/[];0/6/[];2/-1/[0,1,2];0/1/[];1/-1/[3,4];0/2/[];0/5/[];1/-1/[6,7];0/4/[];2/-1/[9,5,8];"],
  ["cograph_canonical_form",{"n":4,"directed":"undirected","edges":[[3,2],[1,3],[1,2],[2,0],[1,0],[3,0]],"colors":[]},"J(L0;L0;L0;L0;) [0,1,2,3] 4 0/0/[];0/1/[];0/2/[];0/3/[];2/-1/[0,1,2,3];"],
  ["cograph_canonical_form",{"n":6,"directed":"undirected","edges":[[4,1],[0,4],[2,4]],"colors":[-1,1,0,1,-1,0]},"U(J(L-1;U(L-1;L0;L1;))L0;L1;) [4,0,2,1,5,3] 8 0/0/[];0/1/[];0/2/[];1/-1/[0,2,1];0/4/[];2/-1/[4,3];0/3/[];0/5/[];1/-1/[5,7,6];"],
  ["cograph_canonical_form",{"n":3,"directed":"undirected","edges":[[2,0],[2,1],[1,0]],"colors":[]},"J(L0;L0;L0;) [0,1,2] 3 0/0/[];0/1/[];0/2/[];2/-1/[0,1,2];"],
  ["cograph_canonical_form",{"n":2,"directed":"undirected","edges":[[0,1]],"colors":[-1,0]},"J(L-1;L0;) [0,1] 2 0/0/[];0/1/[];2/-1/[0,1];"],
  ["cograph_canonical_form",{"n":1,"directed":"undirected","edges":[],"colors":[0]},"L0; [0] 0 0/0/[];"],
  ["cograph_canonical_form",{"n":7,"directed":"undirected","edges":[[2,0],[5,4],[5,6],[2,5],[0,1],[1,3],[4,1],[6,2],[2,1],[5,3],[3,2]],"colors":[-1,0,-1,1,-1,0,0]},"nullopt"],
  ["cograph_canonical_form",{"n":7,"directed":"undirected","edges":[[2,6],[1,2],[5,4],[6,5],[0,4],[4,6],[6,1]],"colors":[]},"nullopt"],
  ["dominator_tree",{"n":8,"directed":"directed","edges":[[7,1],[7,5],[5,4],[2,6],[7,3],[2,2],[0,7],[3,7],[6,4],[4,0],[1,2],[0,4]],"root":6},"[4,7,1,7,6,7,6,0] [2,4,5,7,1,6,0,3] [8,6,6,8,8,7,8,8]"],
  ["dominator_tree",{"n":3,"directed":"directed","edges":[[0,1],[0,0],[2,2],[2,2],[0,0],[2,0],[0,2],[2,2],[1,0],[2,1],[2,0],[1,0]],"root":0},"[0,0,0] [0,1,2] [3,2,3]"],
  ["dominator_tree",{"n":4,"directed":"directed","edges":[[0,2],[0,3],[1,1],[1,0],[2,2],[3,2],[0,3],[1,1]],"root":2},"[-1,-1,2,-1] [-1,-1,0,-1] [-1,-1,1,-1]"],
  ["dominator_tree",{"n":7,"directed":"directed","edges":[[2,1],[2,4],[4,4]],"root":5},"[-1,-1,-1,-1,-1,5,-1] [-1,-1,-1,-1,-1,0,-1] [-1,-1,-1,-1,-1,1,-1]"],
  ["dominator_tree",{"n":1,"directed":"directed","edges":[[0,0],[0,0],[0,0],[0,0],[0,0],[0,0],[0,0]],"root":0},"[0] [0] [1]"],
  ["dominator_tree",{"n":1,"directed":"directed","edges":[[0,0],[0,0],[0,0],[0,0]],"root":0},"[0] [0] [1]"],
  ["chordal_graph",{"n":8,"directed":"undirected","edges":[[1,0],[7,0],[5,0],[1,5],[1,2],[3,2],[1,6],[1,4],[3,0],[2,5],[3,1],[7,5],[7,2],[1,7],[3,5],[3,7]]},"1 [6,4,2,7,5,3,1,0] [0,1,0,2,0,3,0,4] [1,3,5,7,2] 5 [-1,-1,-1]"],
  ["chordal_graph",{"n":6,"directed":"undirected","edges":[[3,2],[2,0],[3,5],[5,0],[5,4],[3,1],[2,1],[2,4],[3,4],[2,5],[5,1]]},"1 [4,3,1,5,2,0] [0,0,1,3,0,2] [2,3,5,4] 4 [-1,-1,-1]"],
  ["chordal_graph",{"n":5,"directed":"undirected","edges":[[4,3],[0,3],[2,0],[0,4],[0,1],[2,1]]},"1 [4,3,2,1,0] [0,1,2,1,2] [0,3,4] 3 [-1,-1,-1]"],
  ["chordal_graph",{"n":4,"directed":"undirected","edges":[[1,2],[1,0],[0,2],[2,3]]},"1 [3,2,1,0] [0,1,2,0] [0,1,2] 3 [-1,-1,-1]"],
  ["chordal_graph",{"n":2,"directed":"undirected","edges":[[1,0]]},"1 [1,0] [0,1] [0,1] 2 [-1,-1,-1]"],
  ["chordal_graph",{"n":1,"directed":"undirected","edges":[]},"1 [0] [0] [0] 1 [-1,-1,-1]"],
  ["tree_decomposition_width_2",{"n":8,"directed":"undirected","edges":[[4,6],[5,6],[2,7],[4,2],[7,0],[3,4],[1,2],[5,2],[5,7],[0,2]]},"[0,1,3,6,7,4,2,5] [[0,2,7],[1,2],[2,5],[3,4],[4,2,5],[5],[6,4,5],[7,2,5]] [0-7,1-2,2-5,3-4,4-2,6-4,7-2]"],
  ["tree_decomposition_width_2",{"n":5,"directed":"undirected","edges":[[4,0],[2,3],[1,2],[3,4],[2,4],[1,0]]},"[0,1,3,2,4] [[0,1,4],[1,2,4],[2,4],[3,2,4],[4]] [0-1,1-2,2-4,3-2]"],
  ["tree_decomposition_width_2",{"n":6,"directed":"undirected","edges":[[2,1],[2,4]]},"[0,1,2,3,4,5] [[0],[1,2],[2,4],[3],[4],[5]] [1-2,2-4]"],
  ["tree_decomposition_width_2",{"n":3,"directed":"undirected","edges":[[2,1],[2,0],[0,1]]},"[0,1,2] [[0,1,2],[1,2],[2]] [0-1,1-2]"],
  ["tree_decomposition_width_2",{"n":2,"directed":"undirected","edges":[[0,1]]},"[0,1] [[0,1],[1]] [0-1]"],
  ["tree_decomposition_width_2",{"n":1,"directed":"undirected","edges":[]},"[0] [[0]] []"],
  ["tree_decomposition_width_2",{"n":8,"directed":"undirected","edges":[[4,5],[1,6],[6,7],[3,0],[0,5],[0,2],[5,1],[0,7],[0,4],[3,7],[5,3],[0,6],[1,0]]},"nullopt"],
  ["tree_decomposition_width_2",{"n":7,"directed":"undirected","edges":[[2,6],[3,6],[5,2],[3,4],[1,0],[3,1],[5,4],[4,2],[6,0],[5,3],[5,6]]},"nullopt"],
  ["dag_reachability",{"n":8,"directed":"directed","edges":[[2,3],[2,4],[5,1],[3,5],[6,0],[3,7],[3,1],[1,4],[2,7],[3,7],[3,1],[7,4]],"queries":[[1,6],[3,0],[6,6],[7,6],[5,3],[7,6]]},"10000000,01001000,01111101,01011101,00001000,01001100,10000010,00001001, 001000"],
  ["dag_reachability",{"n":8,"directed":"directed","edges":[[1,6],[3,7],[0,1],[5,0],[2,7]],"queries":[[0,2],[7,5],[2,4]]},"11000010,01000010,00100001,00010001,00001000,11000110,00000010,00000001, 000"],
  ["dag_reachability",{"n":7,"directed":"directed","edges":[[2,6],[6,3],[2,5]],"queries":[[3,4],[2,6],[6,1],[4,6],[0,3],[6,3],[4,0],[0,1]]},"1000000,0100000,0011011,0001000,0000100,0000010,0001001, 01000100"],
  ["dag_reachability",{"n":7,"directed":"directed","edges":[[0,6]],"queries":[[6,1],[0,1]]},"1000001,0100000,0010000,0001000,0000100,0000010,0000001, 00"],
  ["dag_reachability",{"n":5,"directed":"directed","edges":[[3,0]],"queries":[[0,1],[0,1],[2,2],[4,1],[2,1],[0,2],[1,4]]},"10000,01000,00100,10010,00001, 0010000"],
  ["dag_reachability",{"n":2,"directed":"directed","edges":[],"queries":[[1,0],[1,1],[1,1],[0,0],[1,1],[1,1]]},"10,01, 011111"],
  ["dag_reachability",{"n":8,"directed":"directed","edges":[[6,4],[3,0],[3,4],[1,6],[1,1],[5,4],[6,7],[0,6],[4,2],[0,5],[5,7]],"queries":[]},"throw"],
  ["dag_reachability",{"n":8,"directed":"directed","edges":[[3,3]],"queries":[]},"throw"],
  ["two_sat",{"n":4,"ops":[["add_clause",3,0,2,1],["add_clause",1,1,1,0],["force",1,1],["imply",3,0,2,0],["add_clause",3,1,0,0],["imply",0,0,3,1],["force",0,1],["solve"]]},"1111;"],
  ["two_sat",{"n":2,"ops":[["force",0,1],["add_clause",0,0,1,0],["solve"],["add_clause",0,0,1,1],["imply",0,1,0,1],["solve"],["add_clause",0,0,0,0],["solve"]]},"10;nullopt;nullopt;"],
  ["two_sat",{"n":4,"ops":[["imply",1,0,1,1],["imply",3,1,3,0],["force",0,1],["solve"]]},"1100;"],
  ["two_sat",{"n":4,"ops":[["add_clause",0,1,3,1],["imply",0,1,3,1],["solve"]]},"0001;"],
  ["two_sat",{"n":2,"ops":[["add_clause",0,1,0,0],["solve"],["force",1,0],["solve"]]},"00;00;"],
  ["two_sat",{"n":2,"ops":[["force",0,1],["solve"]]},"10;"],
  ["incremental_scc",{"n":8,"ops":[["component_count"],["add_edge",4,0],["add_edge",7,1],["components"],["components"],["add_edge",6,1],["component_count"],["component_count"],["add_edge",2,5]]},"8;0;0;[6,7,0,1,2,3,4,5][[2],[3],[4],[5],[6],[7],[0],[1]];[6,7,0,1,2,3,4,5][[2],[3],[4],[5],[6],[7],[0],[1]];0;8;8;0;"],
  ["incremental_scc",{"n":5,"ops":[["same",0,3],["add_edge",0,3],["components"],["add_edge",2,2],["add_edge",2,0],["component_count"],["component_count"],["components"],["add_edge",3,2]]},"0;0;[0,1,2,4,3][[0],[1],[2],[4],[3]];0;0;5;5;[3,0,1,4,2][[1],[2],[4],[0],[3]];1;"],
  ["incremental_scc",{"n":6,"ops":[["add_edge",5,5],["add_edge",0,5],["component_count"],["add_edge",2,5],["components"],["add_edge",1,2]]},"0;0;6;0;[0,1,2,3,4,5][[0],[1],[2],[3],[4],[5]];0;"],
  ["incremental_scc",{"n":6,"ops":[["component_count"],["component_count"],["add_edge",3,1],["add_edge",5,5]]},"6;6;0;0;"],
  ["incremental_scc",{"n":4,"ops":[["same",3,2],["components"],["component_count"],["add_edge",3,3]]},"0;[0,1,2,3][[0],[1],[2],[3]];4;0;"],
  ["incremental_scc",{"n":5,"ops":[["add_edge",0,2]]},"0;"],
  ["chordal_graph",{"n":4,"directed":"undirected","edges":[[0,1],[1,2],[2,3],[3,0]]},"0 [3,2,1,0] [] [] 0 [3,2,0]"],
  ["chordal_graph",{"n":6,"directed":"undirected","edges":[[0,1],[1,2],[2,3],[3,4],[4,0],[0,2],[4,5],[5,3]]},"0 [5,4,3,2,1,0] [] [3,4,5] 0 [4,3,0]"],
  ["chordal_graph",{"n":6,"directed":"undirected","edges":[[0,1],[1,2],[2,0],[2,3],[3,4],[4,5],[5,3],[1,3]]},"1 [5,4,3,2,1,0] [0,1,2,0,1,2] [3,4,5] 3 [-1,-1,-1]"],
  ["dominator_tree",{"n":7,"directed":"directed","edges":[[0,1],[0,2],[1,3],[2,3],[3,4],[4,1],[5,6],[3,0]],"root":0},"[0,0,0,0,3,-1,-1] [0,1,4,2,3,-1,-1] [5,2,5,4,4,-1,-1]"],
  ["dominator_tree",{"n":6,"directed":"directed","edges":[[0,1],[1,2],[2,3],[3,1],[0,4],[4,3],[3,5]],"root":0},"[0,0,1,0,0,3] [0,1,2,3,5,4] [6,3,3,5,6,5]"],
  ["eulerian_trail",{"n":5,"directed":"undirected","edges":[[0,1],[1,2],[2,0],[2,3],[3,4],[4,2],[1,1]],"start":-1},"[0,1,1,2,3,4,2,0] [0,6,1,3,4,5,2]"],
  ["eulerian_trail",{"n":4,"directed":"undirected","edges":[[0,1],[1,2],[2,3]],"start":2},"nullopt"],
  ["three_edge_connected_components",{"n":6,"directed":"undirected","edges":[[0,1],[0,1],[1,2],[2,0],[0,2],[2,3],[3,4],[4,5],[5,3],[3,5],[4,3]]},"[[0,1,2],[3,4,5]]"],
  ["spqr_tree",{"n":6,"directed":"undirected","edges":[[0,1],[1,2],[2,3],[3,0],[0,2],[1,3],[3,4],[4,5],[5,0]]},"P:(0,3,-1,0,2,5)(0,3,-1,1,1,3)(3,0,3,-1,-1,-1)|S:(3,4,6,-1,-1,-1)(4,5,7,-1,-1,-1)(5,0,8,-1,-1,-1)(0,3,-1,1,0,1)|R:(0,1,0,-1,-1,-1)(1,2,1,-1,-1,-1)(2,3,2,-1,-1,-1)(0,2,4,-1,-1,-1)(1,3,5,-1,-1,-1)(0,3,-1,0,0,0)|2.0,2.1,2.2,0.2,2.3,2.4,1.0,1.1,1.2, [0-2,0-1]"],
  ["st_numbering",{"n":6,"directed":"undirected","edges":[[0,1],[1,2],[2,3],[3,4],[4,5],[5,0],[1,4]],"s":0,"t":3},"[0,5,4,1,2,3] [0,3,4,5,2,1] [0>1,1>2,2>3,4>3,5>4,0>5,4>1]"],
  ["cactus_decomposition",{"n":8,"directed":"undirected","edges":[[0,1],[1,2],[2,0],[2,3],[3,4],[4,5],[5,3],[5,6],[6,6],[6,7],[7,6]]},"1 [6][8][6,6][8] [7,6][10,9][6,7,6][10,9] [5,6][7][][] [5,3,4][6,5,4][3,5,4,3][6,5,4] [2,3][3][][] [2,0,1][2,1,0][0,2,1,0][2,1,0]"],
  ["tree_decomposition",{"n":6,"directed":"undirected","edges":[[0,1],[1,2],[2,3],[3,4],[4,5],[5,0],[0,3],[1,4]],"method":"greedy"},"3 0 [2,5,0,1,3,4] [[0,1,3,4],[1,3,4],[2,1,3],[3,4],[4],[5,0,4]] [2-1,5-0,0-1,1-3,3-4]"],
  ["tree_decomposition",{"n":6,"directed":"undirected","edges":[[0,1],[1,2],[2,3],[3,4],[4,5],[5,0],[0,3],[1,4]],"method":"minimum"},"3 1 [0,2,1,3,4,5] [[0,1,3,5],[1,3,4,5],[2,1,3],[3,4,5],[4,5],[5]] [0-1,2-1,1-3,3-4,4-5]"],
];
const CPP_CORE = [
  ["scc",{"n":6,"edges":[[0,1],[3,2],[5,0],[5,0],[2,4],[3,1],[5,4],[1,2],[3,1],[5,4]]},"[2,3,4,1,5,0][[5],[3],[0],[1],[2],[4]]"],
  ["scc",{"n":5,"edges":[[0,2],[2,0],[2,3],[3,0],[4,3],[2,2]]},"[2,1,2,2,0][[4],[1],[0,2,3]]"],
  ["scc",{"n":7,"edges":[[0,2],[1,4],[6,6],[6,6],[4,0],[4,2]]},"[5,3,6,2,4,1,0][[6],[5],[3],[1],[4],[0],[2]]"],
  ["scc",{"n":4,"edges":[[1,0],[0,0],[0,2],[1,0]]},"[2,1,3,0][[3],[1],[0],[2]]"],
  ["condensation",{"n":4,"edges":[[2,3],[3,3],[2,3],[3,1]],"deduplicate":false},"[3,2,0,1] [0-1,0-1,1-2][0,2,3]"],
  ["condensation",{"n":5,"edges":[[1,1],[4,3],[3,4],[2,3],[0,1],[2,1],[3,4],[4,4]],"deduplicate":true},"[2,3,0,1,1] [0-1,0-3,2-3][3,5,4]"],
  ["condensation",{"n":8,"edges":[[2,3],[4,7],[3,6],[1,5],[2,3],[6,3],[2,0],[0,6]],"deduplicate":false},"[5,3,2,6,0,4,6,1] [0-1,2-6,2-6,2-5,3-4,5-6][1,0,4,6,3,7]"],
  ["condensation",{"n":4,"edges":[[0,2],[1,0],[3,3],[3,1],[1,2],[0,3],[3,2],[0,0],[0,1],[1,0]],"deduplicate":true},"[0,0,1,0] [0-1][0]"],
  ["lowlink",{"n":4,"edges":[[2,0],[2,0],[0,1],[3,1],[1,2],[3,1],[3,0],[3,3],[2,1],[3,1],[0,0],[0,1]]},"[0,2,1,3][0,0,0,0][-1,2,0,1][-1,4,0,3][4,2,3,1][][]"],
  ["lowlink",{"n":5,"edges":[[2,0],[0,0],[3,4],[4,1],[3,4],[4,3],[2,4],[3,2],[2,0],[0,4],[2,1],[2,2]]},"[0,4,1,3,2][0,1,0,1,0][-1,4,0,4,2][-1,3,0,2,6][5,1,4,1,3][][]"],
  ["lowlink",{"n":4,"edges":[[1,0],[0,3],[1,1],[3,1],[2,3],[0,3],[0,3]]},"[0,1,3,2][0,0,3,0][-1,0,3,1][-1,0,4,3][4,3,1,2][3][4]"],
  ["lowlink",{"n":4,"edges":[[3,2],[1,1],[2,0],[1,1],[0,0],[0,1]]},"[0,3,1,2][0,3,1,2][-1,0,0,2][-1,5,2,0][4,1,2,1][0,2][0,2,5]"],
  ["bipartite",{"n":8,"edges":[[0,6],[5,3],[3,5],[6,3],[3,0],[4,1],[4,6],[6,5],[2,0]]},"nullopt"],
  ["bipartite",{"n":6,"edges":[[1,5],[5,4],[5,4],[3,0],[5,4],[0,3],[1,4]]},"nullopt"],
  ["bipartite",{"n":8,"edges":[[0,2],[5,0],[6,6],[2,6],[3,5],[4,3],[1,6],[1,2],[2,2],[0,6],[3,2],[6,5]]},"nullopt"],
  ["bipartite",{"n":7,"edges":[[1,3],[3,0],[5,6],[3,4],[3,3],[4,1]]},"nullopt"],
  ["components",{"n":7,"edges":[[0,1],[1,6],[3,6],[6,0]]},"[0,0,1,0,2,3,0][[0,6,3,1],[2],[4],[5]]"],
  ["components",{"n":6,"edges":[[4,2],[4,3],[4,5],[4,2],[5,1],[1,3],[2,1]]},"[0,1,1,1,1,1][[0],[1,2,4,3,5]]"],
  ["components",{"n":7,"edges":[[4,2],[2,4],[3,6],[6,0],[0,1],[6,2],[5,5],[5,0]]},"[0,0,0,0,0,0,0][[0,5,1,6,2,4,3]]"],
  ["components",{"n":5,"edges":[[4,3],[3,0],[4,4],[0,0],[2,1],[2,1],[1,0],[1,2]]},"[0,0,0,0,0][[0,1,2,3,4]]"],
  ["bipartite",{"n":6,"edges":[[0,1],[1,2],[2,3],[3,0],[4,5]]},"[0,1,0,1,0,1]"],
  ["bipartite",{"n":5,"edges":[[0,1],[0,1],[1,2],[3,4],[2,3]]},"[0,1,0,1,0]"],
  ["bipartite",{"n":7,"edges":[[0,3],[3,1],[1,4],[4,0],[2,5],[5,6]]},"[0,0,0,1,1,1,0]"],
  ["components",{"n":8,"edges":[[5,1],[1,7],[7,3],[0,6],[6,2],[4,4]]},"[0,1,0,1,2,1,0,1][[0,6,2],[1,7,3,5],[4]]"],
];

for (const [id, input, want] of CPP) assert.equal(asCpp(id, input), want, `${id} C++ ${JSON.stringify(input)}`);
for (const [mode, input, want] of CPP_CORE) assert.equal(coreAsCpp(mode, input), want, `${mode} C++ ${JSON.stringify(input)}`);

// ---- 素朴な別実装 ----------------------------------------------------------------------
// removedVertex を除き、removedEdges の辺を使わずに届く頂点
function reach(n, edges, from, {directed = false, removedVertex = -1, removedEdges = new Set()} = {}) {
  const seen = Array(n).fill(false);
  if (from === removedVertex) return seen;
  const stack = [from]; seen[from] = true;
  while (stack.length) {
    const v = stack.pop();
    edges.forEach(([a, b], id) => {
      if (removedEdges.has(id)) return;
      for (const [x, y] of directed ? [[a, b]] : [[a, b], [b, a]]) if (x === v && y !== removedVertex && !seen[y]) { seen[y] = true; stack.push(y); }
    });
  }
  return seen;
}
const isConnected = (n, edges) => !n || reach(n, edges, 0).every(Boolean);
// 単純閉路（辺の集合。自己ループは長さ 1、平行な 2 本は長さ 2）
function simpleCycles(n, edges) {
  const out = [];
  for (let mask = 1; mask < 1 << edges.length; mask++) {
    const ids = range(edges.length).filter(i => mask >> i & 1), degree = Array(n).fill(0);
    for (const i of ids) { degree[edges[i][0]]++; degree[edges[i][1]]++; }
    if (degree.some(d => d !== 0 && d !== 2)) continue;
    const vs = range(n).filter(v => degree[v]), seen = reach(n, ids.map(i => edges[i]), vs[0]);
    if (vs.every(v => seen[v])) out.push(ids);
  }
  return out;
}
function permutations(list) {
  if (list.length <= 1) return [list.slice()];
  const out = [];
  list.forEach((x, i) => { for (const rest of permutations([...list.slice(0, i), ...list.slice(i + 1)])) out.push([x, ...rest]); });
  return out;
}
const matrix = (n, edges) => { const a = range(n).map(() => Array(n).fill(false)); for (const [u, v] of edges) if (u !== v) a[u][v] = a[v][u] = true; return a; };
// 消去順序の幅（bag の大きさ − 1 の最大）の最小 = 木幅
function treewidth(n, edges) {
  if (!n) return -1;
  let best = Infinity;
  for (const order of permutations(range(n))) {
    const a = matrix(n, edges), alive = Array(n).fill(true);
    let width = 0;
    for (const v of order) {
      const near = range(n).filter(u => alive[u] && a[v][u]);
      width = Math.max(width, near.length);
      for (const x of near) for (const y of near) if (x !== y) a[x][y] = true;
      alive[v] = false;
    }
    best = Math.min(best, width);
  }
  return best;
}
// bag v（v を含む）・森の辺 "v−p" が木分解になっているか
function checkDecomposition(n, edges, bags, forest, maxWidth) {
  const parsed = bags.map(b => b.split(" ").map(Number)), adj = range(n).map(() => []);
  parsed.forEach((b, v) => { assert.equal(b[0], v); if (maxWidth !== undefined) assert.ok(b.length - 1 <= maxWidth); });
  for (const t of forest) { const [v, p] = t.split("−").map(Number); adj[v].push(p); adj[p].push(v); }
  for (const [x, y] of edges) if (x !== y) assert.ok(parsed.some(b => b.includes(x) && b.includes(y)), `edge ${x}-${y} covered`);
  for (let x = 0; x < n; x++) {
    const holders = range(n).filter(v => parsed[v].includes(x)), seen = new Set([holders[0]]), stack = [holders[0]];
    while (stack.length) { const v = stack.pop(); for (const w of adj[v]) if (!seen.has(w) && parsed[w].includes(x)) { seen.add(w); stack.push(w); } }
    assert.equal(seen.size, holders.length, `bags of ${x} are connected`);
  }
}

// Block-Cut Tree：同じ単純閉路に乗る辺を同じブロックに
for (let t = 0; t < 150; t++) {
  const n = random(8), edges = n ? randomEdges(n, random(10)) : [], r = check("block_cut_tree", und(n, edges)).result;
  const par = range(edges.length), find = x => (par[x] === x ? x : (par[x] = find(par[x])));
  for (const c of simpleCycles(n, edges)) for (const id of c) if (edges[id][0] !== edges[id][1]) par[find(id)] = find(c.find(i => edges[i][0] !== edges[i][1]));
  const classes = new Map();
  edges.forEach(([a, b], id) => { if (a !== b) { const k = find(id); if (!classes.has(k)) classes.set(k, new Set()); classes.get(k).add(a).add(b); } });
  const blocks = [...classes.values()].map(s => [...s]), used = new Set(blocks.flat());
  for (let v = 0; v < n; v++) if (!used.has(v)) blocks.push([v]);
  sameSets(r.blocks, blocks);
  assert.equal(r.forest_size, n + blocks.length); assert.equal(r.forest_edge_count, blocks.reduce((s, b) => s + b.length, 0));
}
// 3 重辺連結：どの 2 本を除いても連結のままの組
for (let t = 0; t < 120; t++) {
  const n = random(7), edges = n ? randomEdges(n, random(10)) : [], r = check("three_edge_connected_components", und(n, edges)).result;
  const cuts = [new Set()];
  for (let i = 0; i < edges.length; i++) { cuts.push(new Set([i])); for (let j = i + 1; j < edges.length; j++) cuts.push(new Set([i, j])); }
  const groups = [], owner = Array(n).fill(-1);
  for (let x = 0; x < n; x++) {
    if (owner[x] >= 0) continue;
    const g = range(n).filter(y => owner[y] < 0 && cuts.every(c => reach(n, edges, x, {removedEdges: c})[y]));
    for (const y of g) owner[y] = groups.length;
    groups.push(g);
  }
  sameSets(r.groups.map(g => g.split(" ").map(Number)), groups);
}
// サボテン分解：どの辺も高々 1 つの単純閉路に属するか。サボテンなら閉路のブロックは単純閉路と一致
for (let t = 0; t < 150; t++) {
  const n = random(8);
  let edges = [];
  if (n && random(2)) { for (let v = 1; v < n; v++) edges.push([random(v), v]); for (let i = random(4); i > 0; i--) edges.push([random(n), random(n)]); }
  else if (n) edges = randomEdges(n, random(10));
  const out = check("cactus_decomposition", und(n, edges.slice(0, 10))), cycles = simpleCycles(n, edges.slice(0, 10)), count = Array(10).fill(0);
  for (const c of cycles) for (const id of c) count[id]++;
  assert.equal(out.result.is_cactus, count.every(x => x <= 1));
  if (out.result.is_cactus) sameSets(out.raw.blocks.filter(b => b.cycle.length).map(b => b.cycle_edge_ids), cycles);
  for (const b of out.raw.blocks) if (b.cycle.length) { assert.equal(b.cycle[0], Math.min(...b.vertices)); assert.equal(b.cycle[0], b.cycle[b.cycle.length - 1]); }
}
// 単閉路グラフ：連結で辺の数 = 頂点の数のときだけ分解できる
for (let t = 0; t < 150; t++) {
  const n = 1 + random(7);
  let edges;
  if (random(3)) { edges = []; for (let v = 1; v < n; v++) edges.push([random(v), v]); edges.push([random(n), random(n)]); }
  else edges = randomEdges(n, random(9));
  const out = check("unicyclic_decomposition", und(n, edges)), ok = edges.length === n && isConnected(n, edges);
  assert.equal(out.result.result !== "nullopt", ok, JSON.stringify(edges));
  if (!ok) continue;
  const {cycle, cycle_edge_ids: ids, root, parent, depth} = out.result, cycles = simpleCycles(n, edges);
  assert.equal(cycles.length, 1); sameSets([ids], cycles);
  assert.equal(cycle.length, ids.length + 1);
  for (let v = 0; v < n; v++) {
    if (cycle.includes(v)) { assert.equal(root[v], v); assert.equal(depth[v], 0); assert.equal(parent[v], -1); continue; }
    const e = edges[out.raw.parent_edge[v]];
    assert.ok((e[0] === v && e[1] === parent[v]) || (e[1] === v && e[0] === parent[v]));
    assert.equal(depth[v], depth[parent[v]] + 1); assert.equal(root[v], root[parent[v]]);
  }
}
// Euler 路：全部の辺を 1 回ずつ使う路があるか（辺の順の全探索）
for (let t = 0; t < 200; t++) {
  const n = 1 + random(5), directed = !!random(2), edges = randomEdges(n, random(7)), start = random(2) ? random(n) : -1;
  const out = check("eulerian_trail", {n, directed: directed ? "directed" : "undirected", edges, start}).result;
  const from = s => {
    const used = Array(edges.length).fill(false);
    const dfs = (v, k) => k === edges.length || edges.some(([a, b], id) => {
      if (used[id]) return false;
      const next = a === v ? b : !directed && b === v ? a : -1;
      if (next < 0) return false;
      used[id] = true; const ok = dfs(next, k + 1); used[id] = false; return ok;
    });
    return dfs(s, 0);
  };
  const exists = start >= 0 ? from(start) : range(n).some(from);
  assert.equal(out.trail !== "nullopt", exists, JSON.stringify({n, directed, edges, start}));
  if (!exists) continue;
  assert.equal(out.vertices.length, edges.length + 1);
  if (start >= 0) assert.equal(out.vertices[0], start);
  assert.deepEqual(out.edge_ids.slice().sort((a, b) => a - b), range(edges.length));
  out.edge_ids.forEach((id, i) => { const [a, b] = edges[id], x = out.vertices[i], y = out.vertices[i + 1]; assert.ok((a === x && b === y) || (!directed && a === y && b === x)); });
}
// st-numbering：s が先頭・t が末尾で、ほかの頂点は前後に隣接点を持つ順序があるか（順列の全探索）
for (let t = 0; t < 200; t++) {
  const n = 2 + random(5), edges = randomEdges(n, random(9), {loops: false}), s = random(n);
  let tt = random(n - 1); if (tt >= s) tt++;
  const out = check("st_numbering", und(n, edges, {s, t: tt})).result;
  const good = order => {
    const rank = []; order.forEach((v, i) => { rank[v] = i; });
    return order[0] === s && order[n - 1] === tt && range(n).every(v => (v === s || edges.some(([a, b]) => (a === v && rank[b] < rank[v]) || (b === v && rank[a] < rank[v])))
      && (v === tt || edges.some(([a, b]) => (a === v && rank[b] > rank[v]) || (b === v && rank[a] > rank[v]))));
  };
  const exists = permutations(range(n)).some(good);
  assert.equal(out.result !== "nullopt", exists, JSON.stringify({n, edges, s, t: tt}));
  if (exists) { assert.ok(good(out.order)); out.oriented_edges.forEach(e => { const [a, b] = e.split("→").map(Number); assert.ok(out.rank[a] < out.rank[b]); }); }
}
// SPQR 木：2 重頂点連結なときだけ作り、元の辺はちょうど 1 回、仮想辺は 2 回ずつ現れ、木になる
for (let t = 0; t < 150; t++) {
  const n = 2 + random(5);
  let edges = randomEdges(n, random(10), {loops: false});
  if (random(2)) { const vs = range(n); edges = [...vs.map(v => [v, (v + 1) % n]).slice(0, n === 2 ? 1 : n), ...edges].slice(0, 9); }
  const out = check("spqr_tree", und(n, edges)), ok = edges.length > 0 && isConnected(n, edges) && range(n).every(x => reach(n, edges, x === 0 ? 1 : 0, {removedVertex: x}).filter(Boolean).length === n - 1);
  assert.equal(out.result.result !== "nullopt", ok, JSON.stringify(edges));
  if (!ok) continue;
  const nodes = out.raw.nodes, seen = Array(edges.length).fill(0), virtuals = new Map();
  nodes.forEach((node, i) => node.edges.forEach(([a, b, orig, vid, tn, te], j) => {
    if (orig >= 0) { seen[orig]++; assert.deepEqual(out.raw.original_location[orig], [i, j]); }
    else { virtuals.set(vid, (virtuals.get(vid) || 0) + 1); assert.deepEqual(nodes[tn].edges[te].slice(3, 6), [vid, i, j]); }
  }));
  assert.ok(seen.every(x => x === 1)); assert.ok([...virtuals.values()].every(x => x === 2));
  assert.equal(out.raw.tree.length, nodes.length - 1);
  for (const [a, b] of out.raw.tree) assert.ok(!(nodes[a].kind === nodes[b].kind && (nodes[a].kind === "S" || nodes[a].kind === "P")), "no S-S or P-P");
  for (const node of nodes) {
    const vs = new Set(node.edges.flatMap(e => [e[0], e[1]]));
    if (node.kind === "P") assert.equal(vs.size, 2);
    if (node.kind === "S") assert.equal(node.edges.length, vs.size);
  }
}
// 木分解：厳密版の幅は木幅、min-fill は木幅以上。どちらも木分解になっている
for (let t = 0; t < 80; t++) {
  const n = random(7), edges = n ? randomEdges(n, random(12)) : [], tw = treewidth(n, edges);
  for (const method of ["minimum", "greedy"]) {
    const r = check("tree_decomposition", und(n, edges, {method})).result;
    if (method === "minimum") assert.equal(r.width, tw, JSON.stringify(edges)); else assert.ok(r.width >= tw);
    if (n) checkDecomposition(n, edges, r.bags, r.forest, r.width);
  }
}
// 木幅 2 以下の木分解：木幅が 2 以下のときだけ作れる
for (let t = 0; t < 120; t++) {
  const n = random(7), edges = n ? randomEdges(n, random(2) ? random(n + 2) : random(12), {simple: true}) : [], r = check("tree_decomposition_width_2", und(n, edges)).result;
  assert.equal(r.result !== "nullopt", treewidth(n, edges) <= 2, JSON.stringify(edges));
  if (r.result !== "nullopt" && n) checkDecomposition(n, edges, r.bags, r.forest, 2);
}
// cograph：誘導 P4 がないときだけ標準形があり、頂点の番号を付け替えても同じ code
for (let t = 0; t < 150; t++) {
  const n = random(7), edges = n ? randomEdges(n, random(12), {simple: true}) : [], a = matrix(n, edges), colors = n && random(2) ? range(n).map(() => random(3)) : [];
  const out = check("cograph_canonical_form", und(n, edges, {colors})).result;
  let p4 = false;
  for (const [x, y, z, w] of n >= 4 ? permutations(range(n)).map(p => p.slice(0, 4)) : []) if (a[x][y] && a[y][z] && a[z][w] && !a[x][z] && !a[y][w] && !a[x][w]) p4 = true;
  assert.equal(out.code === "nullopt", p4, JSON.stringify(edges));
  if (p4) continue;
  const perm = permutations(range(n))[random(Math.max(1, [1, 1, 2, 6, 24, 120, 720][n]))] || [];
  const other = check("cograph_canonical_form", und(n, edges.map(([x, y]) => [perm[x], perm[y]]), {colors: colors.length ? range(n).map(v => colors[perm.indexOf(v)]) : []})).result;
  assert.equal(other.code, out.code);
  assert.deepEqual(out.vertex_order.slice().sort((p, q) => p - q), range(n));
}
// 支配木：u が v を支配 ⇔ u を除くと根から v へ届かない
for (let t = 0; t < 150; t++) {
  const n = 1 + random(7), edges = randomEdges(n, random(12)), root = random(n), r = check("dominator_tree", dir(n, edges, {root})).result;
  const base = reach(n, edges, root, {directed: true}), dom = range(n).map(v => range(n).filter(u => base[v] && (u === v || !reach(n, edges, root, {directed: true, removedVertex: u})[v])));
  for (let v = 0; v < n; v++) {
    if (!base[v]) { assert.equal(r.idom[v], -1); assert.equal(r.tin[v], -1); continue; }
    if (v === root) { assert.equal(r.idom[v], root); continue; }
    const strict = dom[v].filter(u => u !== v), idom = strict.find(d => strict.every(x => dom[d].includes(x)));
    assert.equal(r.idom[v], idom);
    for (let x = 0; x < n; x++) if (base[x]) assert.equal(r.tin[x] <= r.tin[v] && r.tin[v] < r.tout[x], dom[v].includes(x));
  }
}
// 弦グラフ：長さ 4 以上の誘導閉路がない。弦グラフなら色数 = 最大クリーク
for (let t = 0; t < 150; t++) {
  const n = random(8), edges = n ? randomEdges(n, random(15), {simple: true}) : [], a = matrix(n, edges), r = check("chordal_graph", und(n, edges)).result;
  let hole = false, clique = 0;
  for (let mask = 1; mask < 1 << n; mask++) {
    const vs = range(n).filter(v => mask >> v & 1);
    if (vs.every(x => vs.every(y => x === y || a[x][y]))) clique = Math.max(clique, vs.length);
    if (vs.length >= 4 && vs.every(x => vs.filter(y => a[x][y]).length === 2)) { const sub = edges.filter(([x, y]) => vs.includes(x) && vs.includes(y)); if (reach(n, sub, vs[0]).filter(Boolean).length === vs.length) hole = true; }
  }
  assert.equal(r.is_chordal, !hole, JSON.stringify(edges));
  if (r.is_chordal) {
    assert.equal(r.chromatic_number, clique); assert.equal(r.maximum_clique.length, clique);
    for (const [x, y] of edges) assert.notEqual(r.color[x], r.color[y]);
  } else { const [v, p, x] = r.violation; assert.ok(a[v][p] && a[v][x] && !a[p][x]); }
}
// Incremental SCC：各操作の後の成分は、そこまでの辺の推移閉包と同じ
for (let t = 0; t < 120; t++) {
  const n = 1 + random(7), ops = range(1 + random(10)).map(() => [["add_edge", random(n), random(n)], ["add_edge", random(n), random(n)], ["component_count"], ["same", random(n), random(n)], ["components"]][random(5)]);
  const out = check("incremental_scc", {n, ops}), edges = [];
  ops.forEach((op, k) => {
    const before = edges.map(e => e.slice());
    if (op[0] === "add_edge") edges.push([op[1], op[2]]);
    const closure = range(n).map(v => reach(n, edges, v, {directed: true})), same = (x, y) => closure[x][y] && closure[y][x];
    const count = range(n).filter(v => range(v).every(u => !same(u, v))).length;
    if (op[0] === "add_edge") { const old = range(n).map(v => reach(n, before, v, {directed: true})); assert.equal(out.answers[k], !(old[op[1]][op[2]] && old[op[2]][op[1]]) && same(op[1], op[2])); }
    if (op[0] === "component_count") assert.equal(out.answers[k], count);
    if (op[0] === "same") assert.equal(out.answers[k], same(op[1], op[2]));
    if (op[0] === "components") {
      const groups = out.answers[k].split("} {").map(s => s.replace(/[{}]/g, "").split(" ").map(Number)), comp = [];
      groups.forEach((g, i) => g.forEach(v => { comp[v] = i; }));
      assert.equal(groups.length, count);
      for (let x = 0; x < n; x++) for (let y = 0; y < n; y++) assert.equal(comp[x] === comp[y], same(x, y));
      for (const [x, y] of edges) assert.ok(comp[x] <= comp[y], "component ids follow a topological order");
    }
  });
}
// DAG の到達可能性：DFS と同じ。閉路があれば例外
for (let t = 0; t < 150; t++) {
  const n = 1 + random(7), perm = range(n).sort(() => random(3) - 1);
  const edges = randomEdges(n, random(12)).map(([x, y]) => (random(10) && perm.indexOf(x) > perm.indexOf(y) ? [y, x] : [x, y]));
  const queries = range(random(8)).map(() => [random(n), random(n)]), r = check("dag_reachability", dir(n, edges, {queries})).result;
  const closure = range(n).map(v => reach(n, edges, v, {directed: true})), cyclic = edges.some(([x, y]) => closure[y][x]);
  assert.equal(r.result !== undefined, cyclic);
  if (cyclic) continue;
  assert.deepEqual(r.matrix, closure.map(row => row.map(b => (b ? 1 : 0)).join("")));
  if (queries.length) assert.deepEqual(r.reachable, queries.map(([x, y]) => closure[x][y]));
}
// 2-SAT：割り当ての全探索で充足できるときだけ答え、答えは全部の節を満たす
for (let t = 0; t < 150; t++) {
  const n = 1 + random(4), ops = range(random(8)).map(() => [["add_clause", random(n), random(2), random(n), random(2)], ["force", random(n), random(2)], ["imply", random(n), random(2), random(n), random(2)], ["solve"]][random(4)]);
  const out = check("two_sat", {n, ops}), clauses = [];
  ops.forEach((op, k) => {
    if (op[0] === "add_clause") clauses.push([op[1], op[2], op[3], op[4]]);
    if (op[0] === "force") clauses.push([op[1], op[2], op[1], op[2]]);
    if (op[0] === "imply") clauses.push([op[1], 1 - op[2], op[3], op[4]]);
    if (op[0] !== "solve") return;
    const ok = x => clauses.every(([i, f, j, g]) => x[i] === f || x[j] === g);
    const exists = range(1 << n).some(mask => ok(range(n).map(i => mask >> i & 1)));
    assert.equal(out.answers[k] !== "nullopt", exists);
    if (exists) assert.ok(ok(out.answers[k].split(" ").map(s => Number(s.split("=")[1]))));
  });
}

// ---- docs/graph_connectivity/*.md の使用例 ------------------------------------------------
const docs = (id, input) => check(id, input).result;
assert.deepEqual([docs("block_cut_tree", und(4, [[0, 1], [1, 2], [2, 0], [1, 3]]))].map(r => [r.blocks.length, r.forest_size, r.forest_edge_count])[0], [2, 6, 5]);
assert.equal(check("two_sat", {n: 2, ops: [["force", 0, 1], ["imply", 0, 1, 1, 1], ["solve"]]}).answers[2], "x0=1 x1=1");
assert.deepEqual(docs("eulerian_trail", dir(3, [[0, 1], [1, 0], [0, 2]], {start: -1})).vertices, [0, 1, 0, 2]);
{ const r = docs("st_numbering", und(4, [[0, 1], [1, 2], [2, 3], [3, 0]], {s: 0, t: 2})); assert.deepEqual([r.order[0], r.order[3], r.oriented_edges.length], [0, 2, 4]); }
{ const r = docs("unicyclic_decomposition", und(5, [[0, 1], [1, 2], [2, 0], [1, 3], [3, 4]])); assert.deepEqual([r.cycle_edge_ids.length, r.root[4], r.depth[4]], [3, 1, 2]); }
{ const r = docs("spqr_tree", und(3, [[0, 1], [1, 2], [2, 0], [0, 1]])); assert.deepEqual([r.nodes, r.tree_edges], [2, 1]); }
{ const r = docs("tree_decomposition", und(4, [[0, 1], [1, 2], [2, 3], [3, 0]], {method: "minimum"})); assert.deepEqual([r.width, r.bags.length], [2, 4]); }
assert.equal(docs("cograph_canonical_form", und(3, [[0, 1], [1, 2]], {colors: []})).code, "J(L0;U(L0;L0;))");
{ const r = docs("dominator_tree", dir(3, [[0, 1], [1, 2], [0, 2]], {root: 0})); assert.deepEqual([r.idom[2], r.tin[1] <= r.tin[2] && r.tin[2] < r.tout[1]], [0, false]); }
assert.equal(docs("three_edge_connected_components", und(2, [[0, 1], [0, 1], [0, 1]])).groups.length, 1);
{ const r = docs("cactus_decomposition", und(4, [[0, 1], [1, 2], [2, 0], [2, 3]])); assert.deepEqual([r.is_cactus, r.blocks], [true, 2]); }
{ const r = docs("chordal_graph", und(3, [[0, 1], [1, 2], [0, 2]])); assert.deepEqual([r.is_chordal, r.chromatic_number], [true, 3]); }
{ const r = docs("tree_decomposition_width_2", und(4, [[0, 1], [1, 2], [2, 3], [3, 0]])); assert.equal(r.bags.length, 4); }
{ const r = check("incremental_scc", {n: 3, ops: [["add_edge", 0, 1], ["add_edge", 1, 2], ["add_edge", 2, 0], ["component_count"], ["same", 0, 2]]}); assert.deepEqual([r.answers[3], r.answers[4]], [1, true]); }
assert.deepEqual(docs("dag_reachability", dir(3, [[0, 1], [1, 2]], {queries: [[0, 2], [2, 0]]})).reachable, [true, false]);
// model.js の 7 件（docs の使用例）
{ const s = Core.trace("scc", {n: 5, edges: [[0, 1], [1, 0], [1, 2], [2, 3], [3, 2], [3, 4]]}).state; assert.deepEqual(s.groups, [[0, 1], [2, 3], [4]]); }
{ const merged = Core.trace("condensation", {n: 3, edges: [[0, 1], [1, 0], [0, 2], [1, 2]], deduplicate: true}).state, all = Core.trace("condensation", {n: 3, edges: [[0, 1], [1, 0], [0, 2], [1, 2]], deduplicate: false}).state;
  assert.deepEqual([merged.groups.length, merged.dagArcs.length, merged.dagArcs[0].original, all.dagArcs.length], [2, 1, 2, 2]); }
{ const s = Core.trace("lowlink", {n: 5, edges: [[0, 1], [1, 2], [2, 0], [1, 3], [3, 4], [3, 4]]}).state; assert.deepEqual([s.bridgeEdges, s.articulation], [[3], [1, 3]]); }
assert.deepEqual(Core.trace("bridges", {n: 3, edges: [[0, 1], [0, 1], [1, 2]]}).state.bridgeEdges, [2]);
assert.deepEqual(Core.trace("articulation", {n: 4, edges: [[0, 1], [0, 2], [0, 3]]}).state.articulation, [0]);
{ const s = Core.trace("components", {n: 5, edges: [[0, 1], [1, 2], [3, 4]]}).state; assert.deepEqual([s.groups.length, s.component[0] === s.component[2]], [2, true]); }
assert.equal(Core.trace("bipartite", {n: 5, edges: [[0, 1], [1, 2], [3, 4], [0, 2]]}).state.bipartite, false);

// ---- 入力の誤り（C++ が invalid_argument を投げる入力も、図では入力の誤りとして知らせる）--------
const errors = [
  ["st_numbering", und(3, [[0, 1]], {s: 1, t: 1}), /違う頂点/],
  ["st_numbering", und(3, [[0, 0]], {s: 0, t: 1}), /自己ループ/],
  ["spqr_tree", und(3, [[1, 1]]), /自己ループ/],
  ["chordal_graph", und(3, [[0, 1], [1, 0]]), /多重辺/],
  ["tree_decomposition_width_2", und(2, [[0, 0]]), /自己ループ/],
  ["cograph_canonical_form", und(3, [[0, 1]], {colors: [1, 2]}), /色は頂点の数/],
  ["cograph_canonical_form", und(8, []), /頂点数 n は 0〜7/],
  ["tree_decomposition", und(3, [], {method: "best"}), /minimum か greedy/],
  ["eulerian_trail", {n: 3, directed: "directed", edges: [], start: 3}, /start/],
  ["dominator_tree", dir(3, [], {root: 5}), /根 root/],
  ["dag_reachability", dir(3, [[0, 1]], {queries: [[0, 3]]}), /問い合わせ/],
  ["two_sat", {n: 2, ops: [["add_clause", 0, 2, 1, 1]]}, /f は 0〜1/],
  ["two_sat", {n: 2, ops: [["solve", 1]]}, /引数は 0 個/],
  ["incremental_scc", {n: 2, ops: [["merge", 0, 1]]}, /名前が分かりません/],
  ["block_cut_tree", und(2, [[0, 2]]), /頂点は 0〜1/],
  ["unicyclic_decomposition", und(3, [[0, 1], [1, 2], [2, 0], [0, 1], [1, 2], [2, 0], [0, 1], [1, 2], [2, 0]]), /辺は 0〜8 本/],
];
for (const [id, input, pattern] of errors) assert.throws(() => V.run(id, input), pattern, id);

// ---- 手順どうしが状態を共有しない（後の手順を書き換えても前の手順は変わらない）-------------------
{ const out = V.run("cactus_decomposition", und(4, [[0, 1], [1, 2], [2, 0], [2, 3]])), first = JSON.stringify(out.steps[0]);
  out.steps[1].panels[0].graph.edges.push([0, 0, "x", ""]); out.steps[1].state.blocks = 99;
  assert.equal(JSON.stringify(out.steps[0]), first); }

console.log(`graph_connectivity variants: ${CPP.length} + ${CPP_CORE.length} C++ outputs, ${runs} runs / ${steps} steps (brute force: cycles, cuts, permutations, dominators, induced subgraphs), docs examples and ${errors.length} input errors passed`);
