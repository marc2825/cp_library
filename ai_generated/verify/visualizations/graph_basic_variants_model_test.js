"use strict";
// graph_basic の新しいページ（visualizations/graph_basic）の 36 件を確かめる。
// ・model.js の 11 件と variants_model.js の 25 件の出力を、作業中に C++（include/graph_basic・include/graph）で出した値（下の CPP）と比べる。
// ・variants_model.js の 25 件を、素朴な別実装（Bellman–Ford・全探索・Kruskal など）と乱択で比べる。
// ・docs/graph_basic/*.md の使用例が出す値と、入力の誤りを確かめる。
// model.js の 11 件の素朴な別実装との比較は graph_basic_model_test.js にある。
const assert = require("node:assert/strict");
const V = require("../../visualizations/graph_basic/variants_model.js");
const Core = require("../../visualizations/graph_basic/model.js");
let seed = 37117;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const between = (lo, hi) => lo + random(hi - lo + 1);
const pick = list => list[random(list.length)];
const range = n => Array.from({length: n}, (_, i) => i);
const un = x => (x === "∞" ? null : x);
const list = x => (x === "空" ? [] : x);
const isNullopt = x => typeof x === "string" && x.startsWith("nullopt");
const kindOf = directed => (directed ? "directed" : "undirected");
const randomEdges = (n, m, lo, hi) => range(m).map(() => [random(n), random(n), between(lo, hi)]);

// ---- 手順の並び：操作列のある 3 件は組み立てを操作 −1、操作 k の手順を k に。ほかはすべて操作 0 の下に並べる --------
const WITH_OPS = new Set(["functional_graph", "incremental_msf", "segment_tree_graph"]);
let runs = 0, steps = 0;
function check(id, input) {
  const copy = JSON.stringify(input), out = V.run(id, input), withOps = WITH_OPS.has(id), count = withOps ? input.ops.length : 0;
  assert.equal(JSON.stringify(input), copy, `${id}: input must not change`);
  assert.ok(out.steps.length, `${id}: steps`);
  for (const step of out.steps) {
    if (withOps) assert.ok(step.op >= -1 && step.op < Math.max(count, 1), `${id}: step op ${step.op}`);
    else assert.equal(step.op, 0, `${id}: step op`);
    assert.equal(typeof step.title, "string");
    assert.ok(step.state && typeof step.state === "object", `${id}: state`);
    assert.ok(Array.isArray(step.panels) && step.panels.length, `${id}: panels`);
  }
  if (withOps) {
    assert.equal(out.steps[0].op, -1, `${id}: the first step builds the structure`);
    for (let k = 0; k < count; ++k) assert.ok(out.steps.some(step => step.op === k), `${id}: op ${k} has no step`);
    assert.deepEqual(Object.keys(out.answers).map(Number), range(count), `${id}: one answer per operation`);
  }
  out.steps.forEach((step, i) => assert.ok(!i || out.steps[i - 1].op <= step.op, `${id}: steps must follow the order of operations`));
  ++runs; steps += out.steps.length;
  return out;
}

// ---- C++ の出力（作業中に include/graph_basic・include/graph のコードで乱択の入力に対して出した値） -----------------------
// [比べる形, "m"（model.js の trace(mode).state）か "v"（variants_model.js の run）, 図解, 入力, C++ の値]
const last = out => out.steps[out.steps.length - 1];
const spOf = out => { const st = last(out).state; return {dist: st.dist.map(un), parent: st.parent, parentEdge: st.parent_edge}; };
const coreSp = st => ({dist: st.dist.map((d, i) => (st.negative[i] ? "-inf" : d)), parent: st.parent, parentEdge: st.parentEdge, negative: st.negative.map(Number)});
const cycleOf = (r, sep) => (r.edge_ids ? {vertices: r.cycle.split(sep).map(Number), edges: r.edge_ids, weight: r.weight} : null);
const pathOf = (r, sep) => (r.cost === undefined ? null : {cost: r.cost, vertices: r.vertices.split(sep).map(Number), edges: r.edge_ids});
const exchange = x => (x ? [x.cost, x.added, x.removed] : null);
const tree = out => (typeof out.result.cost === "number" ? {cost: out.result.cost, edges: out.result.edges} : null);
const EXTRACT = {
  bfs: coreSp, bellman: coreSp, dijkstra: coreSp, "zero-one": coreSp, floyd: coreSp,
  dfs: d => ({pre: d.order, post: d.postorder, parent: d.parent, parentEdge: d.parentEdge, tin: d.tin, tout: d.tout}),
  cycle: st => st.cycle, topo: st => (st.acyclic ? st.order : null),
  kruskal: st => ({edges: st.selected, cost: st.cost, components: st.componentCount}), prim: st => ({edges: st.selected, cost: st.cost, components: st.componentCount}),
  radix: spOf, dial: spOf, few: spOf, dag: out => (out.result.result !== undefined ? null : spOf(out)),
  yen: out => (out.result.paths === "空" ? [] : out.result.paths),
  johnson: out => (out.result.dist ? out.result.dist.map(row => row.map(un)) : null),
  comp: out => ({dist: out.result.dist.map(un), parent: out.result.parent}),
  fg: out => { const st = last(out).state; return {component: st.component, depth: st.depth, entry: st.entry, position: st.position}; },
  "fg jump": out => Object.values(out.answers), "fg min": out => Object.values(out.answers).map(x => (x === "nullopt" ? null : x)),
  neg: out => cycleOf(out.result, " → "), negs: out => cycleOf(out.result, " → "), negdist: out => last(out).state.distance.map(un),
  diff: out => (out.result.feasible ? {f: true, a: out.result.assignment} : {f: false, e: out.result.contradiction, w: out.result.weight}),
  mmc: out => (out.result.numerator === undefined ? null : {num: out.result.numerator, den: out.result.denominator, vertices: out.result.vertices.split(" → ").map(Number), edges: out.result.edge_ids}),
  sdc: out => pathOf(out.result, " → "), suc: out => pathOf(out.result, " − "),
  "snp dist": out => out.result.distance, "snp paths": out => out.allPaths,
  "ksw costs": out => out.result.costs, "ksw walks": out => (out.allPaths || []).map(p => ({vertices: p.vertices, edges: p.edges})),
  csr: out => { const st = last(out); return {offsets: st.state.offsets, arcs: st.panels.find(p => p.title.startsWith("arcs_")).rows.map(x => x.slice(1))}; },
  dmst: out => (typeof out.result.cost === "number" ? {cost: out.result.cost, parent: out.result.parent, pe: out.result.parent_edge} : null),
  sens: out => { const x = out.raw; return x ? {cost: x.mst.cost, forced: x.forced, forbidden: x.forbidden, rep: x.replacement, rem: x.removed, diff: exchange(x.different), strict: exchange(x.strictly)} : null; },
  sb0: tree, sb1: tree,
  bor: out => ({cost: out.result.cost, comp: out.result.components, edges: out.raw.map(e => [e.from, e.to, e.cost, e.id])}),
  inc: out => out.steps.filter(s => s.op >= 0).map((s, k) => [out.answers[k], s.state.cost, s.state.components]),
  mdst: out => { const x = out.result; return x.diameter !== undefined ? {diameter: x.diameter, radius: x.radius_twice ?? 0, offset: x.offset_twice ?? 0, cv: x.center_vertex ?? -1, ce: x.center_edge ?? -1, edges: x.edge_ids} : null; },
  man: out => ({cost: out.result.cost, edges: out.allEdges}),
  xor: out => ({cost: out.result.cost, edges: out.raw.map(e => [e.from, e.to, e.cost])}),
  stg: out => ({vc: out.raw.vertices.length, edges: out.raw.arcs.map(a => [a.from, a.to, a.cost, a.query]), dist: last(out).panels[1].rows.map(x => un(x[3])), q: Object.values(out.answers)}),
};
const CPP = [
  ["bfs", "m", "bfs", {"n":3,"directed":true,"edges":[[0,2,-5],[0,2,1],[1,0,-4],[1,1,5],[2,2,-5],[1,0,-4],[1,2,-5],[0,1,-5],[0,2,-3],[0,2,-1],[1,0,3]],"source":2,"type":2,"target":0,"scope":false}, {"dist":[null,null,0],"parent":[-1,-1,-1],"parentEdge":[-1,-1,-1],"negative":[0,0,0]}],
  ["bfs", "m", "bfs", {"n":7,"directed":false,"edges":[[2,6,-4],[3,3,-6],[1,6,-3],[1,2,-5],[0,2,3],[4,6,1],[6,3,0],[0,1,0],[1,4,-2],[3,1,-1],[2,6,2]],"source":0,"type":2,"target":0,"scope":false}, {"dist":[0,1,1,2,2,null,2],"parent":[-1,0,0,1,1,-1,2],"parentEdge":[-1,7,4,9,8,-1,0],"negative":[0,0,0,0,0,0,0]}],
  ["bfs", "m", "bfs", {"n":4,"directed":false,"edges":[[2,0,-1],[2,0,3],[3,2,-1],[2,2,-2],[0,1,-4],[3,2,6],[0,3,3],[3,2,3],[3,0,-6],[3,3,5],[2,3,-2]],"source":1,"type":2,"target":0,"scope":false}, {"dist":[1,0,2,2],"parent":[1,-1,0,0],"parentEdge":[4,-1,0,6],"negative":[0,0,0,0]}],
  ["bellman", "m", "bellman", {"n":3,"directed":true,"edges":[[0,2,-5],[0,2,1],[1,0,-4],[1,1,5],[2,2,-5],[1,0,-4],[1,2,-5],[0,1,-5],[0,2,-3],[0,2,-1],[1,0,3]],"source":2,"type":2,"target":0,"scope":false}, {"dist":[null,null,"-inf"],"parent":[-1,-1,2],"parentEdge":[-1,-1,4],"negative":[0,0,1]}],
  ["bellman", "m", "bellman", {"n":7,"directed":false,"edges":[[2,6,-4],[3,3,-6],[1,6,-3],[1,2,-5],[0,2,3],[4,6,1],[6,3,0],[0,1,0],[1,4,-2],[3,1,-1],[2,6,2]],"source":0,"type":2,"target":0,"scope":false}, {"dist":["-inf","-inf","-inf","-inf","-inf",null,"-inf"],"parent":[1,4,1,1,1,-1,3],"parentEdge":[7,8,3,9,8,-1,6],"negative":[1,1,1,1,1,0,1]}],
  ["bellman", "m", "bellman", {"n":4,"directed":false,"edges":[[2,0,-1],[2,0,3],[3,2,-1],[2,2,-2],[0,1,-4],[3,2,6],[0,3,3],[3,2,3],[3,0,-6],[3,3,5],[2,3,-2]],"source":1,"type":2,"target":0,"scope":false}, {"dist":["-inf","-inf","-inf","-inf"],"parent":[3,0,3,0],"parentEdge":[8,4,10,8],"negative":[1,1,1,1]}],
  ["dijkstra", "m", "dijkstra", {"n":7,"directed":false,"edges":[[6,2,1],[3,3,1],[5,6,0],[0,4,0],[5,5,1],[1,0,0],[3,5,0],[1,4,0],[4,1,0],[5,6,0],[4,0,1]],"source":5,"type":0,"target":0,"scope":false}, {"dist":[null,null,1,0,null,0,0],"parent":[-1,-1,6,5,-1,-1,5],"parentEdge":[-1,-1,0,6,-1,-1,2],"negative":[0,0,0,0,0,0,0]}],
  ["dijkstra", "m", "dijkstra", {"n":3,"directed":false,"edges":[[2,2,0],[2,1,1],[0,0,1],[1,0,0],[0,0,1],[0,2,0],[1,0,0],[0,2,0],[1,1,1],[0,0,0],[0,1,1]],"source":2,"type":0,"target":0,"scope":false}, {"dist":[0,0,0],"parent":[2,0,-1],"parentEdge":[5,3,-1],"negative":[0,0,0]}],
  ["dijkstra", "m", "dijkstra", {"n":5,"directed":false,"edges":[[0,3,4],[3,4,5],[4,1,4],[2,3,1],[1,1,2],[2,3,4],[0,4,0],[4,4,6],[2,1,5],[4,0,8],[4,3,7]],"source":3,"type":1,"target":0,"scope":false}, {"dist":[4,6,1,0,4],"parent":[3,2,3,-1,0],"parentEdge":[0,8,3,-1,6],"negative":[0,0,0,0,0]}],
  ["zero-one", "m", "zero-one", {"n":7,"directed":false,"edges":[[6,2,1],[3,3,1],[5,6,0],[0,4,0],[5,5,1],[1,0,0],[3,5,0],[1,4,0],[4,1,0],[5,6,0],[4,0,1]],"source":5,"type":0,"target":0,"scope":false}, {"dist":[null,null,1,0,null,0,0],"parent":[-1,-1,6,5,-1,-1,5],"parentEdge":[-1,-1,0,6,-1,-1,2],"negative":[0,0,0,0,0,0,0]}],
  ["zero-one", "m", "zero-one", {"n":3,"directed":false,"edges":[[2,2,0],[2,1,1],[0,0,1],[1,0,0],[0,0,1],[0,2,0],[1,0,0],[0,2,0],[1,1,1],[0,0,0],[0,1,1]],"source":2,"type":0,"target":0,"scope":false}, {"dist":[0,0,0],"parent":[2,0,-1],"parentEdge":[5,3,-1],"negative":[0,0,0]}],
  ["zero-one", "m", "zero-one", {"n":7,"directed":false,"edges":[[4,2,1],[1,2,1],[4,6,1],[2,0,0],[4,3,0],[2,2,1],[5,4,1],[1,4,0],[0,0,0],[3,4,1],[6,6,1]],"source":4,"type":0,"target":0,"scope":false}, {"dist":[1,0,1,0,0,1,1],"parent":[2,4,4,4,-1,4,4],"parentEdge":[3,7,0,4,-1,6,2],"negative":[0,0,0,0,0,0,0]}],
  ["dfs", "m", "dfs", {"n":3,"directed":true,"edges":[[0,2,-5],[0,2,1],[1,0,-4],[1,1,5],[2,2,-5],[1,0,-4],[1,2,-5],[0,1,-5],[0,2,-3],[0,2,-1],[1,0,3]],"source":2,"type":2,"target":0,"scope":false}, {"pre":[2,0,1],"post":[2,1,0],"parent":[-1,0,-1],"parentEdge":[-1,7,-1],"tin":[1,2,0],"tout":[3,3,1]}],
  ["dfs", "m", "dfs", {"n":7,"directed":false,"edges":[[2,6,-4],[3,3,-6],[1,6,-3],[1,2,-5],[0,2,3],[4,6,1],[6,3,0],[0,1,0],[1,4,-2],[3,1,-1],[2,6,2]],"source":0,"type":2,"target":0,"scope":false}, {"pre":[0,2,6,1,4,3,5],"post":[4,3,1,6,2,0,5],"parent":[-1,6,0,1,1,-1,2],"parentEdge":[-1,2,4,9,8,-1,0],"tin":[0,3,1,5,4,6,2],"tout":[6,6,6,6,5,7,6]}],
  ["dfs", "m", "dfs", {"n":4,"directed":false,"edges":[[2,0,-1],[2,0,3],[3,2,-1],[2,2,-2],[0,1,-4],[3,2,6],[0,3,3],[3,2,3],[3,0,-6],[3,3,5],[2,3,-2]],"source":1,"type":2,"target":0,"scope":false}, {"pre":[1,0,2,3],"post":[3,2,0,1],"parent":[1,-1,0,2],"parentEdge":[4,-1,0,2],"tin":[1,0,2,3],"tout":[4,4,4,4]}],
  ["floyd", "m", "floyd", {"n":3,"directed":true,"edges":[[0,2,-5],[0,2,1],[1,0,-4],[1,1,5],[2,2,-5],[1,0,-4],[1,2,-5],[0,1,-5],[0,2,-3],[0,2,-1],[1,0,3]],"source":0,"type":2,"target":0,"scope":false}, {"dist":["-inf","-inf","-inf"],"parent":[-1,-1,-1],"parentEdge":[-1,-1,-1],"negative":[1,1,1]}],
  ["floyd", "m", "floyd", {"n":3,"directed":true,"edges":[[0,2,-5],[0,2,1],[1,0,-4],[1,1,5],[2,2,-5],[1,0,-4],[1,2,-5],[0,1,-5],[0,2,-3],[0,2,-1],[1,0,3]],"source":1,"type":2,"target":0,"scope":false}, {"dist":["-inf","-inf","-inf"],"parent":[-1,-1,-1],"parentEdge":[-1,-1,-1],"negative":[1,1,1]}],
  ["floyd", "m", "floyd", {"n":3,"directed":true,"edges":[[0,2,-5],[0,2,1],[1,0,-4],[1,1,5],[2,2,-5],[1,0,-4],[1,2,-5],[0,1,-5],[0,2,-3],[0,2,-1],[1,0,3]],"source":2,"type":2,"target":0,"scope":false}, {"dist":[null,null,"-inf"],"parent":[-1,-1,-1],"parentEdge":[-1,-1,-1],"negative":[0,0,1]}],
  ["cycle", "m", "cycle", {"n":3,"directed":true,"edges":[[0,2,-5],[0,2,1],[1,0,-4],[1,1,5],[2,2,-5],[1,0,-4],[1,2,-5],[0,1,-5],[0,2,-3],[0,2,-1],[1,0,3]],"source":2,"type":2,"target":0,"scope":false}, {"vertices":[2],"edges":[4]}],
  ["cycle", "m", "cycle", {"n":7,"directed":false,"edges":[[2,6,-4],[3,3,-6],[1,6,-3],[1,2,-5],[0,2,3],[4,6,1],[6,3,0],[0,1,0],[1,4,-2],[3,1,-1],[2,6,2]],"source":0,"type":2,"target":0,"scope":false}, {"vertices":[2,6,1],"edges":[0,2,3]}],
  ["cycle", "m", "cycle", {"n":4,"directed":false,"edges":[[2,0,-1],[2,0,3],[3,2,-1],[2,2,-2],[0,1,-4],[3,2,6],[0,3,3],[3,2,3],[3,0,-6],[3,3,5],[2,3,-2]],"source":1,"type":2,"target":0,"scope":false}, {"vertices":[0,2],"edges":[0,1]}],
  ["topo", "m", "topological", {"n":3,"directed":true,"edges":[[0,2,-5],[0,2,1],[1,0,-4],[1,1,5],[2,2,-5],[1,0,-4],[1,2,-5],[0,1,-5],[0,2,-3],[0,2,-1],[1,0,3]],"source":2,"type":2,"target":0,"scope":false}, null],
  ["topo", "m", "topological", {"n":5,"directed":true,"edges":[[0,4,-2],[4,0,6],[4,3,-4],[4,0,-1],[3,1,2],[2,2,-4],[4,4,2],[0,3,0],[1,0,0],[0,1,-3],[1,4,2]],"source":2,"type":2,"target":0,"scope":false}, null],
  ["topo", "m", "topological", {"n":2,"directed":true,"edges":[[0,1,4],[1,1,-6],[0,0,0],[0,1,2],[1,0,3],[1,1,2],[0,0,-3],[1,1,1],[1,0,4],[0,1,-5],[1,1,-2]],"source":0,"type":2,"target":0,"scope":false}, null],
  ["kruskal", "m", "kruskal", {"n":7,"directed":false,"edges":[[2,6,-4],[3,3,-6],[1,6,-3],[1,2,-5],[0,2,3],[4,6,1],[6,3,0],[0,1,0],[1,4,-2],[3,1,-1],[2,6,2]],"source":0,"type":2,"target":0,"scope":false}, {"edges":[3,0,8,9,7],"cost":-12,"components":2}],
  ["kruskal", "m", "kruskal", {"n":4,"directed":false,"edges":[[2,0,-1],[2,0,3],[3,2,-1],[2,2,-2],[0,1,-4],[3,2,6],[0,3,3],[3,2,3],[3,0,-6],[3,3,5],[2,3,-2]],"source":1,"type":2,"target":0,"scope":false}, {"edges":[8,4,10],"cost":-12,"components":1}],
  ["kruskal", "m", "kruskal", {"n":4,"directed":false,"edges":[[1,2,6],[0,1,2],[0,1,5],[1,2,-2],[1,0,-6],[0,3,3],[2,2,4],[1,0,-3],[3,3,-3],[3,2,-6],[3,1,6]],"source":1,"type":2,"target":0,"scope":false}, {"edges":[4,9,3],"cost":-14,"components":1}],
  ["prim", "m", "prim", {"n":7,"directed":false,"edges":[[2,6,-4],[3,3,-6],[1,6,-3],[1,2,-5],[0,2,3],[4,6,1],[6,3,0],[0,1,0],[1,4,-2],[3,1,-1],[2,6,2]],"source":0,"type":2,"target":0,"scope":false}, {"edges":[7,3,0,8,9],"cost":-12,"components":2}],
  ["prim", "m", "prim", {"n":4,"directed":false,"edges":[[2,0,-1],[2,0,3],[3,2,-1],[2,2,-2],[0,1,-4],[3,2,6],[0,3,3],[3,2,3],[3,0,-6],[3,3,5],[2,3,-2]],"source":1,"type":2,"target":0,"scope":false}, {"edges":[8,4,10],"cost":-12,"components":1}],
  ["prim", "m", "prim", {"n":4,"directed":false,"edges":[[1,2,6],[0,1,2],[0,1,5],[1,2,-2],[1,0,-6],[0,3,3],[2,2,4],[1,0,-3],[3,3,-3],[3,2,-6],[3,1,6]],"source":1,"type":2,"target":0,"scope":false}, {"edges":[4,3,9],"cost":-14,"components":1}],
  ["radix", "v", "radix_heap_dijkstra", {"n":7,"directed":"undirected","edges":[[0,1,0],[1,1,2],[0,5,1],[0,6,1],[3,0,0],[3,0,2],[3,3,1],[4,0,0],[2,6,0],[3,3,1]],"source":4,"target":2}, {"dist":[0,0,1,0,0,1,1],"parent":[4,0,6,0,-1,0,0],"parentEdge":[7,0,8,4,-1,2,3]}],
  ["radix", "v", "radix_heap_dijkstra", {"n":2,"directed":"undirected","edges":[[1,1,2],[0,1,2],[0,0,2],[0,1,2],[0,0,2],[0,1,1],[1,1,0],[0,0,2],[0,0,2],[0,1,0]],"source":0,"target":0}, {"dist":[0,0],"parent":[-1,0],"parentEdge":[-1,9]}],
  ["radix", "v", "radix_heap_dijkstra", {"n":6,"directed":"undirected","edges":[[1,0,7],[2,5,7],[1,2,0],[2,2,2],[2,3,0],[0,4,3],[4,3,5],[3,2,4],[0,4,5],[3,4,6]],"source":2,"target":4}, {"dist":[7,0,0,0,5,7],"parent":[1,2,-1,2,3,2],"parentEdge":[0,2,-1,4,6,1]}],
  ["dial", "v", "dial_shortest_path", {"n":4,"directed":"undirected","edges":[[3,0,4],[0,1,0],[0,3,8],[3,2,6],[1,1,8],[0,3,3],[2,2,2],[2,1,0],[2,0,8],[0,3,4]],"source":1,"target":2,"max_weight":10}, {"dist":[0,0,0,3],"parent":[1,-1,1,0],"parentEdge":[1,-1,7,5]}],
  ["dial", "v", "dial_shortest_path", {"n":1,"directed":"undirected","edges":[[0,0,7],[0,0,1],[0,0,7],[0,0,0],[0,0,1],[0,0,1],[0,0,1],[0,0,8],[0,0,3],[0,0,4]],"source":0,"target":0,"max_weight":10}, {"dist":[0],"parent":[-1],"parentEdge":[-1]}],
  ["dial", "v", "dial_shortest_path", {"n":6,"directed":"undirected","edges":[[0,4,3],[0,2,3],[3,0,3],[0,0,7],[5,2,6],[4,0,2],[2,1,6],[4,4,3],[2,0,8],[0,4,2]],"source":0,"target":3,"max_weight":10}, {"dist":[0,9,3,3,2,9],"parent":[-1,2,0,0,0,2],"parentEdge":[-1,6,1,2,5,4]}],
  ["few", "v", "few_weight_shortest_path", {"n":7,"directed":"undirected","edges":[[0,1,0],[1,1,2],[0,5,1],[0,6,1],[3,0,0],[3,0,2],[3,3,1],[4,0,0],[2,6,0],[3,3,1]],"source":4,"target":2}, {"dist":[0,0,1,0,0,1,1],"parent":[4,0,6,0,-1,0,0],"parentEdge":[7,0,8,4,-1,2,3]}],
  ["few", "v", "few_weight_shortest_path", {"n":2,"directed":"undirected","edges":[[1,1,2],[0,1,2],[0,0,2],[0,1,2],[0,0,2],[0,1,1],[1,1,0],[0,0,2],[0,0,2],[0,1,0]],"source":0,"target":0}, {"dist":[0,0],"parent":[-1,0],"parentEdge":[-1,9]}],
  ["few", "v", "few_weight_shortest_path", {"n":6,"directed":"undirected","edges":[[1,0,7],[2,5,7],[1,2,0],[2,2,2],[2,3,0],[0,4,3],[4,3,5],[3,2,4],[0,4,5],[3,4,6]],"source":2,"target":4}, {"dist":[7,0,0,0,5,7],"parent":[1,2,-1,2,3,2],"parentEdge":[0,2,-1,4,6,1]}],
  ["yen", "v", "k_shortest_paths", {"n":7,"directed":"undirected","edges":[[0,1,0],[1,1,2],[0,5,1],[0,6,1],[3,0,0],[3,0,2],[3,3,1],[4,0,0],[2,6,0],[3,3,1]],"source":4,"target":2,"k":0}, []],
  ["yen", "v", "k_shortest_paths", {"n":2,"directed":"undirected","edges":[[1,1,2],[0,1,2],[0,0,2],[0,1,2],[0,0,2],[0,1,1],[1,1,0],[0,0,2],[0,0,2],[0,1,0]],"source":0,"target":0,"k":0}, []],
  ["yen", "v", "k_shortest_paths", {"n":6,"directed":"undirected","edges":[[1,0,7],[2,5,7],[1,2,0],[2,2,2],[2,3,0],[0,4,3],[4,3,5],[3,2,4],[0,4,5],[3,4,6]],"source":2,"target":4,"k":3}, ["5: 2→3→4（辺 4,6）","6: 2→3→4（辺 4,9）","9: 2→3→4（辺 7,6）"]],
  ["johnson", "v", "johnson", {"n":5,"directed":"undirected","edges":[[0,3,7],[2,2,-4],[3,1,3],[4,1,-4],[0,4,7],[1,2,-3],[1,0,-3],[4,4,6],[2,3,-1],[2,2,8]],"source":0,"target":0}, null],
  ["johnson", "v", "johnson", {"n":6,"directed":"undirected","edges":[[0,3,-2],[0,4,-3],[4,1,2],[1,5,0],[0,2,-3],[4,2,2],[0,1,-4],[1,0,8],[5,0,-1],[1,1,3]],"source":4,"target":0}, null],
  ["johnson", "v", "johnson", {"n":1,"directed":"undirected","edges":[[0,0,4],[0,0,-2],[0,0,2],[0,0,0],[0,0,-2],[0,0,-3],[0,0,-3],[0,0,7],[0,0,2],[0,0,7]],"source":0,"target":0}, null],
  ["comp", "v", "complement_bfs", {"n":5,"edges":[[0,3,7],[2,2,-4],[3,1,3],[4,1,-4],[0,4,7],[1,2,-3],[1,0,-3],[4,4,6],[2,3,-1],[2,2,8]],"source":0}, {"dist":[0,null,1,3,2],"parent":[-1,-1,0,4,2]}],
  ["comp", "v", "complement_bfs", {"n":6,"edges":[[0,3,-2],[0,4,-3],[4,1,2],[1,5,0],[0,2,-3],[4,2,2],[0,1,-4],[1,0,8],[5,0,-1],[1,1,3]],"source":4}, {"dist":[null,2,2,1,0,1],"parent":[-1,3,3,4,-1,4]}],
  ["comp", "v", "complement_bfs", {"n":1,"edges":[[0,0,4],[0,0,-2],[0,0,2],[0,0,0],[0,0,-2],[0,0,-3],[0,0,-3],[0,0,7],[0,0,2],[0,0,7]],"source":0}, {"dist":[0],"parent":[-1]}],
  ["fg", "v", "functional_graph", {"next":[2,0,1],"ops":[["jump",0,"3"],["jump",0,"18446744073709551615"],["jump",1,"10"],["jump",1,"18446744073709551615"],["jump",2,"17"],["jump",2,"18446744073709551615"]]}, {"component":[0,0,0],"depth":[0,0,0],"entry":[0,1,2],"position":[0,2,1]}],
  ["fg", "v", "functional_graph", {"next":[1,1,1],"ops":[["jump",0,"3"],["jump",0,"18446744073709551615"],["jump",1,"10"],["jump",1,"18446744073709551615"],["jump",2,"17"],["jump",2,"18446744073709551615"]]}, {"component":[0,0,0],"depth":[1,0,1],"entry":[1,1,1],"position":[0,0,0]}],
  ["fg", "v", "functional_graph", {"next":[1,0,1],"ops":[["jump",0,"3"],["jump",0,"18446744073709551615"],["jump",1,"10"],["jump",1,"18446744073709551615"],["jump",2,"17"],["jump",2,"18446744073709551615"]]}, {"component":[0,0,0],"depth":[0,0,1],"entry":[0,1,1],"position":[0,1,1]}],
  ["fg jump", "v", "functional_graph", {"next":[2,0,1],"ops":[["jump",0,"3"],["jump",0,"18446744073709551615"],["jump",1,"10"],["jump",1,"18446744073709551615"],["jump",2,"17"],["jump",2,"18446744073709551615"]]}, [0,0,0,1,0,2]],
  ["fg jump", "v", "functional_graph", {"next":[1,1,1],"ops":[["jump",0,"3"],["jump",0,"18446744073709551615"],["jump",1,"10"],["jump",1,"18446744073709551615"],["jump",2,"17"],["jump",2,"18446744073709551615"]]}, [1,1,1,1,1,1]],
  ["fg jump", "v", "functional_graph", {"next":[1,0,1],"ops":[["jump",0,"3"],["jump",0,"18446744073709551615"],["jump",1,"10"],["jump",1,"18446744073709551615"],["jump",2,"17"],["jump",2,"18446744073709551615"]]}, [1,1,1,0,1,1]],
  ["fg min", "v", "functional_graph", {"next":[3,0,1,5,2,2,4],"ops":[["min_steps",5,5],["min_steps",5,6],["min_steps",6,0],["min_steps",6,1],["min_steps",6,2],["min_steps",6,3],["min_steps",6,4],["min_steps",6,5],["min_steps",6,6]]}, [0,null,4,3,2,5,1,6,0]],
  ["fg min", "v", "functional_graph", {"next":[0,1,4,4,1,4,5],"ops":[["min_steps",5,5],["min_steps",5,6],["min_steps",6,0],["min_steps",6,1],["min_steps",6,2],["min_steps",6,3],["min_steps",6,4],["min_steps",6,5],["min_steps",6,6]]}, [0,null,null,3,null,null,2,1,0]],
  ["fg min", "v", "functional_graph", {"next":[1,2,4,3,5,4,3],"ops":[["min_steps",5,5],["min_steps",5,6],["min_steps",6,0],["min_steps",6,1],["min_steps",6,2],["min_steps",6,3],["min_steps",6,4],["min_steps",6,5],["min_steps",6,6]]}, [0,null,null,null,null,1,null,null,0]],
  ["dag", "v", "dag_shortest_path", {"n":1,"edges":[[0,0,-1],[0,0,-1],[0,0,2],[0,0,3],[0,0,-1],[0,0,8],[0,0,-3],[0,0,-2],[0,0,7],[0,0,5]],"source":0,"target":0}, null],
  ["dag", "v", "dag_shortest_path", {"n":5,"edges":[[4,3,-2],[0,1,-2],[4,4,-3],[0,3,-4],[0,4,6],[2,1,0],[3,1,2],[3,2,6],[0,0,1],[1,1,-3]],"source":0,"target":2}, null],
  ["dag", "v", "dag_shortest_path", {"n":4,"edges":[[1,1,6],[3,3,-2],[3,1,7],[2,3,-3],[0,0,0],[3,1,4],[1,2,-2],[0,2,-1],[0,2,-2],[3,3,4]],"source":1,"target":0}, null],
  ["neg", "v", "negative_cycle", {"n":5,"directed":"undirected","edges":[[0,3,-4],[2,3,-3],[2,2,-4],[1,1,-3],[2,2,0],[4,4,-1],[4,2,-2],[2,1,-3],[3,0,-4],[4,0,-1]],"source":-1}, {"vertices":[4,4],"edges":[5],"weight":-1}],
  ["neg", "v", "negative_cycle", {"n":2,"directed":"undirected","edges":[[1,0,5],[1,1,-2],[1,0,8],[1,1,-1],[1,1,-1],[1,1,1],[0,1,-1],[1,1,4],[0,0,-1],[1,0,-1]],"source":-1}, {"vertices":[1,1],"edges":[4],"weight":-1}],
  ["neg", "v", "negative_cycle", {"n":1,"directed":"undirected","edges":[[0,0,7],[0,0,-1],[0,0,2],[0,0,4],[0,0,-4],[0,0,-1],[0,0,8],[0,0,-3],[0,0,-2],[0,0,2]],"source":-1}, {"vertices":[0,0],"edges":[8],"weight":-2}],
  ["negdist", "v", "negative_cycle", {"n":2,"directed":"undirected","edges":[[0,1,2],[1,0,4],[0,1,7],[1,1,5],[1,1,1],[1,1,0],[1,1,7],[1,0,5],[0,0,4],[1,0,8]],"source":-1}, [0,0]],
  ["negdist", "v", "negative_cycle", {"n":5,"directed":"undirected","edges":[[4,1,0],[4,3,2],[2,3,1],[2,4,0],[4,2,1],[0,3,1],[3,4,2],[1,3,0],[2,0,2],[0,3,2]],"source":-1}, [0,0,0,0,0]],
  ["negdist", "v", "negative_cycle", {"n":6,"directed":"undirected","edges":[[2,2,5],[5,5,6],[0,5,8],[2,4,7],[5,0,1],[4,5,5],[2,5,0],[5,1,6],[3,1,4],[1,4,7]],"source":-1}, [0,0,0,0,0,0]],
  ["negs", "v", "negative_cycle", {"n":5,"directed":"undirected","edges":[[0,3,-4],[2,3,-3],[2,2,-4],[1,1,-3],[2,2,0],[4,4,-1],[4,2,-2],[2,1,-3],[3,0,-4],[4,0,-1]],"source":4}, {"vertices":[4,4],"edges":[5],"weight":-1}],
  ["negs", "v", "negative_cycle", {"n":2,"directed":"undirected","edges":[[1,0,5],[1,1,-2],[1,0,8],[1,1,-1],[1,1,-1],[1,1,1],[0,1,-1],[1,1,4],[0,0,-1],[1,0,-1]],"source":1}, {"vertices":[1,1],"edges":[4],"weight":-1}],
  ["negs", "v", "negative_cycle", {"n":1,"directed":"undirected","edges":[[0,0,7],[0,0,-1],[0,0,2],[0,0,4],[0,0,-4],[0,0,-1],[0,0,8],[0,0,-3],[0,0,-2],[0,0,2]],"source":0}, {"vertices":[0,0],"edges":[8],"weight":-2}],
  ["suc", "v", "shortest_undirected_cycle", {"n":2,"edges":[[0,1,2],[1,0,4],[0,1,7],[1,1,5],[1,1,1],[1,1,0],[1,1,7],[1,0,5],[0,0,4],[1,0,8]]}, {"cost":0,"vertices":[1,1],"edges":[5]}],
  ["suc", "v", "shortest_undirected_cycle", {"n":5,"edges":[[4,1,0],[4,3,2],[2,3,1],[2,4,0],[4,2,1],[0,3,1],[3,4,2],[1,3,0],[2,0,2],[0,3,2]]}, {"cost":1,"vertices":[4,2,3,1,4],"edges":[3,2,7,0]}],
  ["suc", "v", "shortest_undirected_cycle", {"n":6,"edges":[[2,2,5],[5,5,6],[0,5,8],[2,4,7],[5,0,1],[4,5,5],[2,5,0],[5,1,6],[3,1,4],[1,4,7]]}, {"cost":5,"vertices":[2,2],"edges":[0]}],
  ["snp dist", "v", "shortest_nonzero_path", {"n":2,"modulus":4,"edges":[[0,1,2,3],[1,0,4,0],[0,1,7,2],[1,1,5,1],[1,1,1,2],[1,1,0,3],[1,1,7,2],[1,0,5,3],[0,0,4,0],[1,0,8,3]],"source":0,"target":1}, [null,2]],
  ["snp dist", "v", "shortest_nonzero_path", {"n":5,"modulus":4,"edges":[[4,1,0,3],[4,3,2,1],[2,3,1,2],[2,4,0,2],[4,2,1,2],[0,3,1,0],[3,4,2,2],[1,3,0,0],[2,0,2,0],[0,3,2,0]],"source":3,"target":1}, [2,1,0,null,0]],
  ["snp dist", "v", "shortest_nonzero_path", {"n":6,"modulus":3,"edges":[[2,2,5,1],[5,5,6,2],[0,5,8,0],[2,4,7,0],[5,0,1,1],[4,5,5,0],[2,5,0,0],[5,1,6,0],[3,1,4,0],[1,4,7,1]],"source":0,"target":2}, [null,7,1,11,6,1]],
  ["snp paths", "v", "shortest_nonzero_path", {"n":2,"modulus":4,"edges":[[0,1,2,3],[1,0,4,0],[0,1,7,2],[1,1,5,1],[1,1,1,2],[1,1,0,3],[1,1,7,2],[1,0,5,3],[0,0,4,0],[1,0,8,3]],"source":0,"target":1}, [{"vertices":[],"edges":[]},{"vertices":[0,1],"edges":[0]}]],
  ["snp paths", "v", "shortest_nonzero_path", {"n":5,"modulus":4,"edges":[[4,1,0,3],[4,3,2,1],[2,3,1,2],[2,4,0,2],[4,2,1,2],[0,3,1,0],[3,4,2,2],[1,3,0,0],[2,0,2,0],[0,3,2,0]],"source":3,"target":1}, [{"vertices":[3,1,4,2,0],"edges":[7,0,3,8]},{"vertices":[3,2,4,1],"edges":[2,3,0]},{"vertices":[3,1,4,2],"edges":[7,0,3]},{"vertices":[],"edges":[]},{"vertices":[3,1,4],"edges":[7,0]}]],
  ["snp paths", "v", "shortest_nonzero_path", {"n":6,"modulus":3,"edges":[[2,2,5,1],[5,5,6,2],[0,5,8,0],[2,4,7,0],[5,0,1,1],[4,5,5,0],[2,5,0,0],[5,1,6,0],[3,1,4,0],[1,4,7,1]],"source":0,"target":2}, [{"vertices":[],"edges":[]},{"vertices":[0,5,1],"edges":[4,7]},{"vertices":[0,5,2],"edges":[4,6]},{"vertices":[0,5,1,3],"edges":[4,7,8]},{"vertices":[0,5,4],"edges":[4,5]},{"vertices":[0,5],"edges":[4]}]],
  ["ksw costs", "v", "k_shortest_walks", {"n":6,"directed":"undirected","edges":[[1,1,5],[3,1,1],[1,1,8],[5,0,0],[2,1,3],[3,0,2],[0,3,1],[3,3,1],[3,3,2],[1,1,5]],"source":1,"target":3,"k":10}, [1,2,3,3,3,3,3,3,3,3]],
  ["ksw costs", "v", "k_shortest_walks", {"n":6,"directed":"undirected","edges":[[0,0,6],[2,0,7],[1,4,5],[1,2,4],[1,2,1],[2,5,6],[4,0,1],[1,3,2],[0,4,2],[0,0,6]],"source":3,"target":3,"k":10}, [0,4,6,8,8,9,9,10,10,10]],
  ["ksw costs", "v", "k_shortest_walks", {"n":4,"directed":"undirected","edges":[[2,2,1],[0,0,1],[3,3,0],[3,1,2],[0,0,2],[3,3,0],[3,3,1],[0,2,2],[3,2,1],[2,2,0]],"source":3,"target":3,"k":10}, [0,0,0,0,0,0,0,0,0,0]],
  ["ksw walks", "v", "k_shortest_walks", {"n":6,"directed":"undirected","edges":[[1,1,5],[3,1,1],[1,1,8],[5,0,0],[2,1,3],[3,0,2],[0,3,1],[3,3,1],[3,3,2],[1,1,5]],"source":1,"target":3,"k":10}, [{"vertices":[1,3],"edges":[1]},{"vertices":[1,3,3],"edges":[1,7]},{"vertices":[1,3,1,3],"edges":[1,1,1]},{"vertices":[1,3,3,3],"edges":[1,7,7]},{"vertices":[1,3,3],"edges":[1,8]},{"vertices":[1,3,0,3],"edges":[1,6,6]},{"vertices":[1,3,0,5,0,3],"edges":[1,6,3,3,6]},{"vertices":[1,3,0,5,0,5,0,3],"edges":[1,6,3,3,3,3,6]},{"vertices":[1,3,0,5,0,5,0,5,0,3],"edges":[1,6,3,3,3,3,3,3,6]},{"vertices":[1,3,0,5,0,5,0,5,0,5,0,3],"edges":[1,6,3,3,3,3,3,3,3,3,6]}]],
  ["ksw walks", "v", "k_shortest_walks", {"n":6,"directed":"undirected","edges":[[0,0,6],[2,0,7],[1,4,5],[1,2,4],[1,2,1],[2,5,6],[4,0,1],[1,3,2],[0,4,2],[0,0,6]],"source":3,"target":3,"k":10}, [{"vertices":[3],"edges":[]},{"vertices":[3,1,3],"edges":[7,7]},{"vertices":[3,1,2,1,3],"edges":[7,4,4,7]},{"vertices":[3,1,3,1,3],"edges":[7,7,7,7]},{"vertices":[3,1,2,1,2,1,3],"edges":[7,4,4,4,4,7]},{"vertices":[3,1,2,1,3],"edges":[7,3,4,7]},{"vertices":[3,1,2,1,3],"edges":[7,4,3,7]},{"vertices":[3,1,3,1,2,1,3],"edges":[7,7,7,4,4,7]},{"vertices":[3,1,2,1,2,1,2,1,3],"edges":[7,4,4,4,4,4,4,7]},{"vertices":[3,1,2,1,3,1,3],"edges":[7,4,4,7,7,7]}]],
  ["ksw walks", "v", "k_shortest_walks", {"n":4,"directed":"undirected","edges":[[2,2,1],[0,0,1],[3,3,0],[3,1,2],[0,0,2],[3,3,0],[3,3,1],[0,2,2],[3,2,1],[2,2,0]],"source":3,"target":3,"k":10}, [{"vertices":[3],"edges":[]},{"vertices":[3,3],"edges":[2]},{"vertices":[3,3,3],"edges":[2,2]},{"vertices":[3,3,3,3],"edges":[2,2,2]},{"vertices":[3,3,3,3,3],"edges":[2,2,2,2]},{"vertices":[3,3,3,3,3,3],"edges":[2,2,2,2,2]},{"vertices":[3,3,3,3,3,3,3],"edges":[2,2,2,2,2,2]},{"vertices":[3,3,3,3,3,3,3,3],"edges":[2,2,2,2,2,2,2]},{"vertices":[3,3,3,3,3,3,3,3,3],"edges":[2,2,2,2,2,2,2,2]},{"vertices":[3,3,3,3,3,3,3,3,3,3],"edges":[2,2,2,2,2,2,2,2,2]}]],
  ["csr", "v", "csr_graph", {"n":4,"directed":"undirected","edges":[[1,2,0],[0,3,7],[0,1,6],[3,0,-1],[1,0,5],[0,2,-3],[2,1,-2],[2,1,-3]]}, {"offsets":[0,5,10,14,16],"arcs":[[0,3,7,1,14],[0,1,6,2,6],[0,3,-1,3,15],[0,1,5,4,7],[0,2,-3,5,11],[1,2,0,0,10],[1,0,6,2,1],[1,0,5,4,3],[1,2,-2,6,12],[1,2,-3,7,13],[2,1,0,0,5],[2,0,-3,5,4],[2,1,-2,6,8],[2,1,-3,7,9],[3,0,7,1,0],[3,0,-1,3,2]]}],
  ["csr", "v", "csr_graph", {"n":2,"directed":"undirected","edges":[[1,0,-3],[0,0,-4],[0,1,8],[0,1,-2],[0,0,8],[1,1,2],[0,1,4],[1,0,8]]}, {"offsets":[0,9,16],"arcs":[[0,1,-3,0,9],[0,0,-4,1,2],[0,0,-4,1,1],[0,1,8,2,10],[0,1,-2,3,11],[0,0,8,4,6],[0,0,8,4,5],[0,1,4,6,14],[0,1,8,7,15],[1,0,-3,0,0],[1,0,8,2,3],[1,0,-2,3,4],[1,1,2,5,13],[1,1,2,5,12],[1,0,4,6,7],[1,0,8,7,8]]}],
  ["csr", "v", "csr_graph", {"n":2,"directed":"undirected","edges":[[0,0,-2],[0,0,1],[0,1,8],[1,1,-4],[1,0,-2],[0,0,5],[1,1,5],[0,1,3]]}, {"offsets":[0,9,16],"arcs":[[0,0,-2,0,1],[0,0,-2,0,0],[0,0,1,1,3],[0,0,1,1,2],[0,1,8,2,9],[0,1,-2,4,12],[0,0,5,5,7],[0,0,5,5,6],[0,1,3,7,15],[1,0,8,2,4],[1,1,-4,3,11],[1,1,-4,3,10],[1,0,-2,4,5],[1,1,5,6,14],[1,1,5,6,13],[1,0,3,7,8]]}],
  ["diff", "v", "difference_constraints", {"n":3,"constraints":[[1,2,3],[0,2,1],[1,2,4],[1,2,6],[1,2,-3],[0,0,6],[0,1,-3],[1,1,7],[2,0,0],[0,1,-3]]}, {"f":false,"e":[6,4,8],"w":-6}],
  ["diff", "v", "difference_constraints", {"n":5,"constraints":[[0,4,1],[0,3,-2],[2,4,3],[4,2,5],[0,0,0],[0,4,0],[2,2,-3],[1,4,8],[2,4,-2],[1,4,2]]}, {"f":false,"e":[6],"w":-3}],
  ["diff", "v", "difference_constraints", {"n":1,"constraints":[[0,0,-4],[0,0,8],[0,0,-1],[0,0,3],[0,0,-3],[0,0,0],[0,0,8],[0,0,4],[0,0,2],[0,0,6]]}, {"f":false,"e":[4],"w":-3}],
  ["mmc", "v", "minimum_mean_cycle", {"n":3,"edges":[[1,2,3],[0,2,1],[1,2,4],[1,2,6],[1,2,-3],[0,0,6],[0,1,-3],[1,1,7],[2,0,0],[0,1,-3]]}, {"num":-2,"den":1,"vertices":[0,1,2,0],"edges":[6,4,8]}],
  ["mmc", "v", "minimum_mean_cycle", {"n":5,"edges":[[0,4,1],[0,3,-2],[2,4,3],[4,2,5],[0,0,0],[0,4,0],[2,2,-3],[1,4,8],[2,4,-2],[1,4,2]]}, {"num":-3,"den":1,"vertices":[2,2],"edges":[6]}],
  ["mmc", "v", "minimum_mean_cycle", {"n":1,"edges":[[0,0,-4],[0,0,8],[0,0,-1],[0,0,3],[0,0,-3],[0,0,0],[0,0,8],[0,0,4],[0,0,2],[0,0,6]]}, {"num":-4,"den":1,"vertices":[0,0],"edges":[0]}],
  ["sdc", "v", "shortest_directed_cycle", {"n":5,"edges":[[3,0,8],[0,3,0],[0,4,6],[2,0,1],[3,4,2],[0,4,5],[0,1,8],[3,2,3],[4,1,6],[2,0,8]]}, {"cost":4,"vertices":[0,3,2,0],"edges":[1,7,3]}],
  ["sdc", "v", "shortest_directed_cycle", {"n":6,"edges":[[2,3,0],[1,2,0],[2,1,1],[3,0,1],[5,5,2],[5,2,2],[5,5,2],[4,2,2],[5,4,1],[0,1,2]]}, {"cost":1,"vertices":[1,2,1],"edges":[1,2]}],
  ["sdc", "v", "shortest_directed_cycle", {"n":2,"edges":[[0,0,5],[1,1,6],[1,1,8],[1,0,7],[0,0,3],[1,1,7],[0,1,0],[1,0,6],[1,1,8],[1,0,3]]}, {"cost":3,"vertices":[0,0],"edges":[4]}],
  ["dmst", "v", "directed_mst", {"n":5,"edges":[[2,2,5],[0,1,5],[1,1,-4],[3,1,-2],[2,4,-1],[3,3,-3],[0,1,-3],[0,2,6],[0,4,4],[3,3,6]],"root":4}, null],
  ["dmst", "v", "directed_mst", {"n":3,"edges":[[2,2,6],[2,0,-4],[1,0,-3],[2,1,0],[1,1,-3],[1,1,-2],[1,0,6],[2,1,-2],[1,0,3],[1,2,7]],"root":2}, {"cost":-6,"parent":[2,2,2],"pe":[1,7,-1]}],
  ["dmst", "v", "directed_mst", {"n":6,"edges":[[3,0,-4],[3,3,-3],[4,1,8],[0,1,1],[0,5,0],[2,4,-2],[4,2,4],[2,4,3],[5,4,-2],[2,0,1]],"root":4}, null],
  ["sens", "v", "mst_sensitivity", {"n":5,"edges":[[2,2,5],[0,1,5],[1,1,-4],[3,1,-2],[2,4,-1],[3,3,-3],[0,1,-3],[0,2,6],[0,4,4],[3,3,6]]}, {"cost":-2,"forced":[null,6,null,-2,-2,null,-2,0,-2,null],"forbidden":[-2,-2,-2,null,5,-2,6,-2,0,-2],"rep":[-1,-1,-1,-1,7,-1,1,-1,7,-1],"rem":[-1,6,-1,-1,-1,-1,-1,8,-1,-1],"diff":[0,7,8],"strict":[0,7,8]}],
  ["sens", "v", "mst_sensitivity", {"n":3,"edges":[[2,2,6],[2,0,-4],[1,0,-3],[2,1,0],[1,1,-3],[1,1,-2],[1,0,6],[2,1,-2],[1,0,3],[1,2,7]]}, {"cost":-7,"forced":[null,-7,-7,-4,null,null,2,-6,-1,3],"forbidden":[-7,-5,-6,-7,-7,-7,-7,-7,-7,-7],"rep":[-1,7,7,-1,-1,-1,-1,-1,-1,-1],"rem":[-1,-1,-1,2,-1,-1,2,2,2,2],"diff":[-6,7,2],"strict":[-6,7,2]}],
  ["sens", "v", "mst_sensitivity", {"n":6,"edges":[[3,0,-4],[3,3,-3],[4,1,8],[0,1,1],[0,5,0],[2,4,-2],[4,2,4],[2,4,3],[5,4,-2],[2,0,1]]}, {"cost":-7,"forced":[-7,null,0,-7,-7,-7,-1,-2,-7,-6],"forbidden":[null,-7,-7,0,-6,-4,-7,-7,-4,-7],"rep":[-1,-1,-1,2,9,9,-1,-1,9,-1],"rem":[-1,-1,3,-1,-1,-1,5,5,-1,4],"diff":[-6,9,4],"strict":[-6,9,4]}],
  ["sb0", "v", "second_best_mst", {"n":5,"edges":[[2,2,5],[0,1,5],[1,1,-4],[3,1,-2],[2,4,-1],[3,3,-3],[0,1,-3],[0,2,6],[0,4,4],[3,3,6]],"strict":"any"}, {"cost":0,"edges":[3,4,6,7]}],
  ["sb0", "v", "second_best_mst", {"n":3,"edges":[[2,2,6],[2,0,-4],[1,0,-3],[2,1,0],[1,1,-3],[1,1,-2],[1,0,6],[2,1,-2],[1,0,3],[1,2,7]],"strict":"any"}, {"cost":-6,"edges":[1,7]}],
  ["sb0", "v", "second_best_mst", {"n":6,"edges":[[3,0,-4],[3,3,-3],[4,1,8],[0,1,1],[0,5,0],[2,4,-2],[4,2,4],[2,4,3],[5,4,-2],[2,0,1]],"strict":"any"}, {"cost":-6,"edges":[0,3,5,8,9]}],
  ["sb1", "v", "second_best_mst", {"n":5,"edges":[[2,2,5],[0,1,5],[1,1,-4],[3,1,-2],[2,4,-1],[3,3,-3],[0,1,-3],[0,2,6],[0,4,4],[3,3,6]],"strict":"strict"}, {"cost":0,"edges":[3,4,6,7]}],
  ["sb1", "v", "second_best_mst", {"n":3,"edges":[[2,2,6],[2,0,-4],[1,0,-3],[2,1,0],[1,1,-3],[1,1,-2],[1,0,6],[2,1,-2],[1,0,3],[1,2,7]],"strict":"strict"}, {"cost":-6,"edges":[1,7]}],
  ["sb1", "v", "second_best_mst", {"n":6,"edges":[[3,0,-4],[3,3,-3],[4,1,8],[0,1,1],[0,5,0],[2,4,-2],[4,2,4],[2,4,3],[5,4,-2],[2,0,1]],"strict":"strict"}, {"cost":-6,"edges":[0,3,5,8,9]}],
  ["bor", "v", "boruvka", {"n":5,"edges":[[2,2,5],[0,1,5],[1,1,-4],[3,1,-2],[2,4,-1],[3,3,-3],[0,1,-3],[0,2,6],[0,4,4],[3,3,6]]}, {"cost":-2,"comp":1,"edges":[[0,1,-3,6],[2,4,-1,4],[3,1,-2,3],[0,4,4,8]]}],
  ["bor", "v", "boruvka", {"n":3,"edges":[[2,2,6],[2,0,-4],[1,0,-3],[2,1,0],[1,1,-3],[1,1,-2],[1,0,6],[2,1,-2],[1,0,3],[1,2,7]]}, {"cost":-7,"comp":1,"edges":[[2,0,-4,1],[1,0,-3,2]]}],
  ["bor", "v", "boruvka", {"n":6,"edges":[[3,0,-4],[3,3,-3],[4,1,8],[0,1,1],[0,5,0],[2,4,-2],[4,2,4],[2,4,3],[5,4,-2],[2,0,1]]}, {"cost":-7,"comp":1,"edges":[[3,0,-4,0],[0,1,1,3],[2,4,-2,5],[5,4,-2,8],[0,5,0,4]]}],
  ["inc", "v", "incremental_msf", {"n":4,"ops":[["add_edge",0,2,2],["add_edge",3,2,-1],["add_edge",3,1,-3],["add_edge",0,1,-2],["add_edge",2,3,-1],["add_edge",1,3,2],["add_edge",0,1,6],["add_edge",2,2,-2],["add_edge",1,1,-1]]}, [["selected",2,3],["selected",1,2],["selected",-2,1],["selected（removed = 0）",-6,1],["not selected",-6,1],["not selected",-6,1],["not selected",-6,1],["not selected",-6,1],["not selected",-6,1]]],
  ["inc", "v", "incremental_msf", {"n":2,"ops":[["add_edge",0,0,-2],["add_edge",1,1,-3],["add_edge",0,1,8],["add_edge",1,0,-3],["add_edge",1,0,-3],["add_edge",0,0,0],["add_edge",1,1,-4],["add_edge",0,1,4],["add_edge",1,0,8]]}, [["not selected",0,2],["not selected",0,2],["selected",8,1],["selected（removed = 2）",-3,1],["not selected",-3,1],["not selected",-3,1],["not selected",-3,1],["not selected",-3,1],["not selected",-3,1]]],
  ["inc", "v", "incremental_msf", {"n":4,"ops":[["add_edge",3,0,-1],["add_edge",2,3,1],["add_edge",2,2,-3],["add_edge",1,3,-3],["add_edge",2,1,-4],["add_edge",0,2,8],["add_edge",3,2,4],["add_edge",3,1,6],["add_edge",0,1,4]]}, [["selected",-1,3],["selected",0,2],["not selected",0,2],["selected",-3,1],["selected（removed = 1）",-8,1],["not selected",-8,1],["not selected",-8,1],["not selected",-8,1],["not selected",-8,1]]],
  ["mdst", "v", "minimum_diameter_spanning_tree", {"n":5,"edges":[[4,1,2],[0,1,4],[3,4,7],[1,2,7],[1,4,2],[0,3,5],[1,2,4],[0,1,2],[2,2,4]]}, {"diameter":11,"radius":11,"offset":1,"cv":-1,"ce":7,"edges":[6,5,0,7]}],
  ["mdst", "v", "minimum_diameter_spanning_tree", {"n":4,"edges":[[3,2,1],[0,1,1],[2,3,1],[2,3,1],[0,3,0],[0,2,2],[3,2,2],[0,3,2],[1,3,0]]}, {"diameter":1,"radius":1,"offset":1,"cv":-1,"ce":0,"edges":[4,8,0]}],
  ["mdst", "v", "minimum_diameter_spanning_tree", {"n":1,"edges":[[0,0,0],[0,0,2],[0,0,1],[0,0,1],[0,0,0],[0,0,1],[0,0,0],[0,0,2],[0,0,2]]}, {"diameter":0,"radius":0,"offset":0,"cv":0,"ce":-1,"edges":[]}],
  ["man", "v", "manhattan_mst", {"points":[[-1,-2],[-5,-1],[-1,-2],[-3,-5],[-3,4],[-3,4],[-4,-3],[-4,0]]}, {"cost":17,"edges":[[2,0,0],[5,4,0],[7,1,2],[7,6,3],[3,6,3],[0,6,4],[4,7,5]]}],
  ["man", "v", "manhattan_mst", {"points":[[-2,3],[5,-3],[2,-1],[2,-2],[-3,-2],[-1,-1],[-5,-3],[-1,-3]]}, {"cost":21,"edges":[[2,3,1],[5,7,2],[4,6,3],[5,4,3],[2,5,3],[1,3,4],[5,0,5]]}],
  ["man", "v", "manhattan_mst", {"points":[[-1,4],[2,-1],[1,-3],[-4,1],[-5,-4],[4,-4],[-1,-2],[4,-5]]}, {"cost":29,"edges":[[5,7,1],[1,2,3],[2,6,3],[5,2,4],[6,4,6],[0,3,6],[3,4,6]]}],
  ["xor", "v", "xor_minimum_spanning_tree", {"values":[176,207,211,203,163,246,199,199]}, {"cost":158,"edges":[[0,4,19],[1,3,4],[2,6,20],[2,5,37],[6,7,0],[0,5,70],[1,6,8]]}],
  ["xor", "v", "xor_minimum_spanning_tree", {"values":[142,158,139,233,212,224,63,131]}, {"cost":325,"edges":[[0,2,5],[0,1,16],[3,5,9],[4,5,52],[1,6,161],[2,7,8],[1,4,74]]}],
  ["xor", "v", "xor_minimum_spanning_tree", {"values":[114,237,226,195,1,103,241,127]}, {"cost":334,"edges":[[0,7,13],[1,2,15],[2,3,33],[4,5,102],[0,5,21],[2,6,19],[0,6,131]]}],
  ["stg", "v", "segment_tree_graph", {"n":3,"ops":[["add_range_to_range",0,1,0,3,6],["add_edge",2,0,7],["add_range_to_range",1,3,0,3,6],["add_range_to_range",2,3,1,2,5],["add_edge",2,1,9],["add_range_to_range",1,2,0,1,7]],"source":2}, {"vc":13,"edges":[[3,2,0,-1],[2,4,0,-1],[5,0,0,-1],[0,6,0,-1],[5,1,0,-1],[1,6,0,-1],[7,5,0,-1],[6,8,0,-1],[7,3,0,-1],[4,8,0,-1],[0,9,0,-1],[9,5,6,0],[9,2,6,0],[2,0,7,1],[1,10,0,-1],[2,10,0,-1],[10,5,6,2],[10,2,6,2],[2,11,0,-1],[11,1,5,3],[2,1,9,4],[1,12,0,-1],[12,0,7,5]],"dist":[6,5,0,null,0,6,5,null,0,6,0,0,5],"q":[0,1,2,3,4,5]}],
  ["stg", "v", "segment_tree_graph", {"n":5,"ops":[["add_edge",1,3,7],["add_edge",1,4,0],["add_range_to_range",2,3,0,5,5],["add_range_to_range",2,2,0,0,8],["add_range_to_range",0,1,4,5,3],["add_range_to_point",0,3,4,6]],"source":4}, {"vc":19,"edges":[[5,4,0,-1],[4,6,0,-1],[7,2,0,-1],[2,8,0,-1],[7,3,0,-1],[3,8,0,-1],[9,0,0,-1],[0,10,0,-1],[9,1,0,-1],[1,10,0,-1],[11,5,0,-1],[6,12,0,-1],[13,9,0,-1],[10,14,0,-1],[13,7,0,-1],[8,14,0,-1],[15,13,0,-1],[14,16,0,-1],[15,11,0,-1],[12,16,0,-1],[1,3,7,0],[1,4,0,1],[2,17,0,-1],[17,13,5,2],[17,4,5,2],[0,18,0,-1],[18,4,3,4],[10,4,6,5],[2,4,6,5]],"dist":[null,null,null,null,0,null,0,null,null,null,null,null,0,null,null,null,0,null,null],"q":[0,1,2,3,4,5]}],
  ["stg", "v", "segment_tree_graph", {"n":5,"ops":[["add_edge",1,1,6],["add_point_to_range",3,1,1,9],["add_edge",1,4,2],["add_range_to_range",3,5,1,2,4],["add_range_to_range",5,5,0,0,3],["add_range_to_range",0,4,1,5,1]],"source":1}, {"vc":19,"edges":[[5,4,0,-1],[4,6,0,-1],[7,2,0,-1],[2,8,0,-1],[7,3,0,-1],[3,8,0,-1],[9,0,0,-1],[0,10,0,-1],[9,1,0,-1],[1,10,0,-1],[11,5,0,-1],[6,12,0,-1],[13,9,0,-1],[10,14,0,-1],[13,7,0,-1],[8,14,0,-1],[15,13,0,-1],[14,16,0,-1],[15,11,0,-1],[12,16,0,-1],[1,1,6,0],[1,4,2,2],[3,17,0,-1],[4,17,0,-1],[17,1,4,3],[14,18,0,-1],[18,1,1,5],[18,7,1,5],[18,4,1,5]],"dist":[null,0,1,1,1,null,1,1,1,null,0,null,1,null,0,null,0,1,0],"q":[0,1,2,3,4,5]}]
];
for (const [what, kind, id, input, want] of CPP) {
  const got = kind === "m" ? EXTRACT[what](Core.trace(id, structuredClone(input)).state) : EXTRACT[what](check(id, input));
  assert.deepEqual(JSON.parse(JSON.stringify(got)), want, `C++ ${what} ${id} ${JSON.stringify(input)}`);
}

// ---- 素朴な別実装 -------------------------------------------------------------------------------------------------
// 無向の辺は両向きの arc に。無向の自己ループは 1 本の arc（C++ の Graph と同じ）
function arcs(g) {
  const a = range(g.n).map(() => []);
  g.edges.forEach(([u, v, w], id) => { a[u].push([v, w, id]); if (!g.directed && u !== v) a[v].push([u, w, id]); });
  return a;
}
// sources から n 回まわす Bellman–Ford。届かなければ null、さらに緩むなら届く負閉路がある
function bellman(g, sources) {
  const a = arcs(g), d = Array(g.n).fill(null);
  for (const s of sources) d[s] = 0;
  const relax = () => { let changed = false; for (let u = 0; u < g.n; ++u) if (d[u] !== null) for (const [v, w] of a[u]) if (d[v] === null || d[u] + w < d[v]) { d[v] = d[u] + w; changed = true; } return changed; };
  for (let round = 0; round < g.n; ++round) relax();
  return {dist: d, negative: relax()};
}
// 頂点の列と辺番号の列が s から始まる歩道になっているか確かめ、重みの和を返す
function walkCost(g, s, vertices, edges) {
  assert.equal(vertices[0], s, "walk starts at s");
  assert.equal(vertices.length, edges.length + 1, "walk length");
  let cost = 0;
  edges.forEach((id, i) => {
    const [u, v, w] = g.edges[id], a = vertices[i], b = vertices[i + 1];
    assert.ok((u === a && v === b) || (!g.directed && u === b && v === a), `edge #${id} does not join ${a} and ${b}`);
    cost += w;
  });
  return cost;
}
// 有向の単純閉路（自己ループを含む）を辺番号の列ですべて。最小の頂点から始める
function directedCycles(g) {
  const a = arcs({...g, directed: true}), out = [];
  for (let s = 0; s < g.n; ++s) {
    const seen = new Set([s]), path = [];
    const dfs = v => { for (const [to, , id] of a[v]) { if (to === s) out.push([...path, id]); else if (to > s && !seen.has(to)) { seen.add(to); path.push(id); dfs(to); path.pop(); seen.delete(to); } } };
    dfs(s);
  }
  return out;
}
// 無向の単純閉路の最小の重み：辺の部分集合で、触れる頂点の次数がすべて 2 で連結なもの（自己ループは次数 2）
function shortestUndirectedCycle(g) {
  let best = null;
  for (let mask = 1; mask < 1 << g.edges.length; ++mask) {
    const degree = Array(g.n).fill(0), parent = range(g.n), find = x => (parent[x] === x ? x : (parent[x] = find(parent[x])));
    let cost = 0;
    g.edges.forEach(([u, v, w], id) => { if (mask >> id & 1) { degree[u]++; degree[v]++; parent[find(u)] = find(v); cost += w; } });
    const touched = range(g.n).filter(v => degree[v]);
    if (touched.every(v => degree[v] === 2) && new Set(touched.map(find)).size === 1 && (best === null || cost < best)) best = cost;
  }
  return best;
}
// s から出る単純路（頂点の重複なし）をすべてたどる
function simplePaths(g, s, visit) {
  const a = arcs(g), seen = new Set([s]), vertices = [s], edges = [];
  const dfs = v => {
    visit(v, vertices, edges);
    for (const [to, , id] of a[v]) if (!seen.has(to)) { seen.add(to); vertices.push(to); edges.push(id); dfs(to); seen.delete(to); vertices.pop(); edges.pop(); }
  };
  dfs(s);
}
const union = n => { const parent = range(n), find = x => (parent[x] === x ? x : (parent[x] = find(parent[x]))); return {find, unite: (a, b) => { a = find(a); b = find(b); if (a === b) return false; parent[a] = b; return true; }}; };
// Kruskal（重み、番号の順）。最小全域森の重み・成分の数・選んだ辺
function kruskal(n, edges) {
  const d = union(n), ids = range(edges.length).sort((a, b) => edges[a][2] - edges[b][2] || a - b), chosen = [];
  let cost = 0;
  for (const id of ids) if (d.unite(edges[id][0], edges[id][1])) { chosen.push(id); cost += edges[id][2]; }
  return {cost, components: n - chosen.length, ids: chosen};
}
// 全域木をすべて（n − 1 本の辺の組で閉路がないもの）
function spanningTrees(g) {
  const out = [], chosen = [], need = g.n - 1;
  const rec = start => {
    if (chosen.length === need) {
      const d = union(g.n);
      if (chosen.every(id => d.unite(g.edges[id][0], g.edges[id][1]))) out.push({ids: chosen.slice(), cost: chosen.reduce((s, id) => s + g.edges[id][2], 0)});
      return;
    }
    for (let i = start; i + (need - chosen.length) <= g.edges.length; ++i) { chosen.push(i); rec(i + 1); chosen.pop(); }
  };
  if (g.n >= 1) rec(0);
  return out;
}
function assertSpanningTree(g, ids, cost) {
  assert.equal(ids.length, g.n - 1, "a spanning tree has n − 1 edges");
  const d = union(g.n);
  for (const id of ids) assert.ok(d.unite(g.edges[id][0], g.edges[id][1]), `edge #${id} makes a cycle`);
  assert.equal(ids.reduce((s, id) => s + g.edges[id][2], 0), cost);
}
const minOf = values => (values.length ? Math.min(...values) : null);
const sameSet = (a, b) => a.length === b.length && [...a].sort((x, y) => x - y).every((x, i) => x === [...b].sort((p, q) => p - q)[i]);

// ---- 単一始点の最短路 4 件 ------------------------------------------------------------------------------------------
function checkShortestPath(id, input, g) {
  const out = check(id, input), want = bellman(g, [input.source]).dist, t = input.target;
  assert.deepEqual(out.result.dist.map(un), want, `${id} dist ${JSON.stringify(input)}`);
  const vertices = list(out.result.vertex_path), edges = list(out.result.edge_path);
  if (want[t] === null) assert.equal(vertices.length, 0);
  else { assert.equal(vertices.at(-1), t); assert.equal(walkCost(g, input.source, vertices, edges), want[t]); }
}
for (let trial = 0; trial < 150; ++trial) {
  const n = between(1, 8), directed = !random(2), C = between(0, 15), s = random(n), t = random(n);
  const small = {n, directed, edges: randomEdges(n, random(13), 0, C)};
  for (const id of ["radix_heap_dijkstra", "dial_shortest_path", "few_weight_shortest_path"]) checkShortestPath(id, {n, directed: kindOf(directed), edges: small.edges, source: s, target: t, max_weight: C}, small);
  const weights = [between(0, 999), between(0, 999), between(0, 999)], large = {n, directed, edges: range(random(13)).map(() => [random(n), random(n), pick(weights)])};
  for (const id of ["radix_heap_dijkstra", "few_weight_shortest_path"]) checkShortestPath(id, {n, directed: kindOf(directed), edges: large.edges, source: s, target: t}, large);
  // DAG：頂点を並べ替えた順に前から後ろへの辺だけ（ときどき逆向きの辺や自己ループも混ぜる）
  const order = range(n).sort(() => random(3) - 1), dag = {n, directed: true, edges: []};
  for (let i = 0, m = random(13); i < m; ++i) {
    const a = random(n), b = random(n), w = between(-9, 9);
    dag.edges.push(random(5) ? [order[Math.min(a, b)], order[Math.max(a, b)], w] : [order[a], order[b], w]);
  }
  if (dag.edges.some(([u, v]) => u === v) && random(2)) dag.edges = dag.edges.filter(([u, v]) => u !== v);
  const input = {n, edges: dag.edges, source: s, target: t};
  if (directedCycles(dag).length) assert.ok(isNullopt(check("dag_shortest_path", input).result.result), `dag with a cycle ${JSON.stringify(input)}`);
  else checkShortestPath("dag_shortest_path", input, dag);
}

// ---- 全点対・補グラフ・functional graph・Yen -------------------------------------------------------------------------
for (let trial = 0; trial < 150; ++trial) {
  const n = between(0, 6), directed = !random(2), g = {n, directed, edges: n ? randomEdges(n, random(10), directed ? -4 : 0, 9) : []};
  if (!directed && random(4) === 0 && n) g.edges.push([random(n), random(n), -1]);
  const out = check("johnson", {n, directed: kindOf(directed), edges: g.edges});
  if (bellman(g, range(n)).negative) assert.ok(isNullopt(out.result.result), `johnson ${JSON.stringify(g)}`);
  else assert.deepEqual(out.result.dist.map(row => row.map(un)), range(n).map(s => bellman(g, [s]).dist), `johnson ${JSON.stringify(g)}`);
}
for (let trial = 0; trial < 150; ++trial) {
  const n = between(1, 8), edges = range(random(17)).map(() => [random(n), random(n)]), source = random(n), out = check("complement_bfs", {n, edges, source});
  const has = (u, v) => edges.some(([a, b]) => (a === u && b === v) || (a === v && b === u)), dist = Array(n).fill(null), queue = [source];
  dist[source] = 0;
  for (const u of queue) for (let v = 0; v < n; ++v) if (v !== u && !has(u, v) && dist[v] === null) { dist[v] = dist[u] + 1; queue.push(v); }
  assert.deepEqual(out.result.dist.map(un), dist, `complement_bfs ${JSON.stringify({n, edges, source})}`);
  for (let v = 0; v < n; ++v) {
    const p = out.result.parent[v];
    if (!dist[v]) assert.equal(p, -1);
    else { assert.ok(p !== v && !has(p, v), "parent must be adjacent in the complement"); assert.equal(dist[p] + 1, dist[v]); }
  }
}
function jump(next, v, k) {
  const at = new Map(), path = [];
  for (let x = v, time = 0n; ; x = next[x], ++time) {
    if (time === k) return x;
    if (at.has(x)) { const c = at.get(x), length = BigInt(path.length - c); return path[c + Number((k - BigInt(c)) % length)]; }
    at.set(x, path.length); path.push(x);
  }
}
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 10), next = range(n).map(() => random(n)), ops = [], answers = {};
  for (let k = 0, len = random(11); k < len; ++k) {
    if (random(2)) {
      const v = random(n), steps = pick([String(random(25)), "18446744073709551615", String(BigInt.asUintN(64, BigInt(random(1 << 24)) << 40n | BigInt(random(1 << 24)) << 16n | BigInt(random(1 << 16))))]);
      answers[k] = jump(next, v, BigInt(steps)); ops.push(["jump", v, steps]);
    } else {
      const u = random(n), v = random(n);
      let x = u, answer = "nullopt";
      for (let time = 0; time <= n; ++time, x = next[x]) if (x === v) { answer = time; break; }
      answers[k] = answer; ops.push(["min_steps", u, v]);
    }
  }
  assert.deepEqual(check("functional_graph", {next, ops}).answers, answers, `functional_graph ${JSON.stringify({next, ops})}`);
}
const parseCostPath = text => { const [, cost, vertices, edges] = text.match(/^(-?\d+): ([\d→]+)（辺 (.+)）$/); return {cost: Number(cost), vertices: vertices.split("→").map(Number), edges: edges === "なし" ? [] : edges.split(",").map(Number)}; };
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 7), directed = !random(2), g = {n, directed, edges: randomEdges(n, between(3, 12), 0, 9)}, s = random(n), t = random(n), k = random(9);
  const out = check("k_shortest_paths", {n, directed: kindOf(directed), edges: g.edges, source: s, target: t, k}), costs = [];
  simplePaths(g, s, (v, vertices, edges) => { if (v === t) costs.push(edges.reduce((a, id) => a + g.edges[id][2], 0)); });
  const paths = out.result.paths === "空" ? [] : out.result.paths.map(parseCostPath);
  assert.deepEqual(paths.map(p => p.cost), costs.sort((a, b) => a - b).slice(0, k), `k_shortest_paths ${JSON.stringify({g, s, t, k})}`);
  for (const p of paths) { assert.equal(walkCost(g, s, p.vertices, p.edges), p.cost); assert.equal(p.vertices.at(-1), t); assert.equal(new Set(p.vertices).size, p.vertices.length); }
  assert.equal(new Set(paths.map(p => `${p.vertices}/${p.edges}`)).size, paths.length, "k_shortest_paths: paths must differ");
}

// ---- 負閉路・差分制約・最小平均閉路・最短閉路・非零路・k 最短歩道 --------------------------------------------------------
const assertCycle = (g, vertices, edges, weight) => { assert.equal(vertices[0], vertices.at(-1), "a cycle is closed"); assert.equal(walkCost(g, vertices[0], vertices, edges), weight); };
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 7), directed = !random(2), g = {n, directed, edges: randomEdges(n, random(13), directed ? -4 : -1, 9)}, source = between(-1, n - 1);
  const out = check("negative_cycle", {n, directed: kindOf(directed), edges: g.edges, source}), want = bellman(g, source < 0 ? range(n) : [source]);
  assert.equal(out.result.edge_ids !== undefined, want.negative, `negative_cycle ${JSON.stringify({g, source})}`);
  if (want.negative) {
    const vertices = out.result.cycle.split(" → ").map(Number);
    assertCycle(g, vertices, out.result.edge_ids, out.result.weight); assert.ok(out.result.weight < 0);
    if (source >= 0) assert.notEqual(want.dist[vertices[0]], null, "the cycle is reachable from source");
  } else assert.ok(isNullopt(out.result.cycle));
}
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 7), constraints = randomEdges(n, random(13), -5, 9), out = check("difference_constraints", {n, constraints}), g = {n, directed: true, edges: constraints};
  assert.equal(out.result.feasible, !bellman(g, range(n)).negative, `difference_constraints ${JSON.stringify(constraints)}`);
  if (out.result.feasible) for (const [f, t, b] of constraints) assert.ok(out.result.assignment[t] - out.result.assignment[f] <= b);
  else {
    const ids = out.result.contradiction;
    ids.forEach((id, i) => assert.equal(constraints[id][1], constraints[ids[(i + 1) % ids.length]][0], "the contradiction is a cycle of constraints"));
    assert.equal(ids.reduce((s, id) => s + constraints[id][2], 0), out.result.weight); assert.ok(out.result.weight < 0);
  }
}
const gcd = (a, b) => (b ? gcd(b, a % b) : Math.abs(a));
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 6), g = {n, directed: true, edges: randomEdges(n, random(11), -9, 9)}, out = check("minimum_mean_cycle", {n, edges: g.edges}), cycles = directedCycles(g);
  if (!cycles.length) { assert.ok(isNullopt(out.result.cycle)); continue; }
  let num = Infinity, den = 1;
  for (const c of cycles) { const s = c.reduce((a, id) => a + g.edges[id][2], 0); if (s * den < num * c.length) { num = s; den = c.length; } }
  const r = gcd(num, den);
  assert.deepEqual([out.result.numerator, out.result.denominator], [num / r, den / r], `minimum_mean_cycle ${JSON.stringify(g.edges)}`);
  const vertices = out.result.vertices.split(" → ").map(Number), edges = out.result.edge_ids;
  assert.equal(walkCost(g, vertices[0], vertices, edges) * den, num * edges.length); assert.equal(vertices[0], vertices.at(-1));
}
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 7), dg = {n, directed: true, edges: randomEdges(n, random(13), 0, 9)}, ug = {n, directed: false, edges: randomEdges(n, random(13), 0, 9)};
  const d = check("shortest_directed_cycle", {n, edges: dg.edges}).result, dWant = minOf(directedCycles(dg).map(c => c.reduce((a, id) => a + dg.edges[id][2], 0)));
  assert.equal(d.cost ?? null, dWant, `shortest_directed_cycle ${JSON.stringify(dg.edges)}`);
  if (dWant !== null) { const vertices = d.vertices.split(" → ").map(Number); assertCycle(dg, vertices, d.edge_ids, d.cost); assert.equal(new Set(vertices).size, vertices.length - 1); }
  const u = check("shortest_undirected_cycle", {n, edges: ug.edges}).result, uWant = shortestUndirectedCycle(ug);
  assert.equal(u.cost ?? null, uWant, `shortest_undirected_cycle ${JSON.stringify(ug.edges)}`);
  if (uWant !== null) { const vertices = u.vertices.split(" − ").map(Number); assertCycle(ug, vertices, u.edge_ids, u.cost); assert.equal(new Set(vertices).size, vertices.length - 1); assert.equal(new Set(u.edge_ids).size, u.edge_ids.length); }
}
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 7), modulus = between(2, 6), edges = range(random(11)).map(() => [random(n), random(n), between(0, 9), random(modulus)]), source = random(n), target = random(n);
  const out = check("shortest_nonzero_path", {n, modulus, edges, source, target}), g = {n, directed: false, edges: edges.map(([u, v, w]) => [u, v, w])}, best = Array(n).fill(null);
  const label = (vertices, ids) => ids.reduce((a, id, i) => (a + (edges[id][0] === vertices[i] ? edges[id][3] : modulus - edges[id][3])) % modulus, 0);
  simplePaths(g, source, (v, vertices, ids) => { const w = ids.reduce((a, id) => a + edges[id][2], 0); if (label(vertices, ids) && (best[v] === null || w < best[v])) best[v] = w; });
  assert.deepEqual(out.result.distance, best, `shortest_nonzero_path ${JSON.stringify({n, modulus, edges, source})}`);
  out.allPaths.forEach((p, v) => {
    if (best[v] === null) { assert.deepEqual(p, {vertices: [], edges: []}); return; }
    assert.equal(p.vertices.at(-1), v); assert.equal(walkCost(g, source, p.vertices, p.edges), best[v]);
    assert.equal(new Set(p.vertices).size, p.vertices.length); assert.ok(label(p.vertices, p.edges) !== 0);
  });
}
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 6), directed = !random(2), g = {n, directed, edges: randomEdges(n, random(11), 0, 9)}, s = random(n), t = random(n), k = random(11);
  const out = check("k_shortest_walks", {n, directed: kindOf(directed), edges: g.edges, source: s, target: t, k}), a = arcs(g), popped = Array(n).fill(0), costs = [], queue = [[0, s]];
  while (queue.length && costs.length < k) {
    queue.sort((x, y) => x[0] - y[0]);
    const [c, v] = queue.shift();
    if (popped[v]++ >= k) continue;
    if (v === t) costs.push(c);
    for (const [to, w] of a[v]) queue.push([c + w, to]);
  }
  assert.deepEqual(out.result.costs, costs, `k_shortest_walks ${JSON.stringify({g, s, t, k})}`);
  const walks = out.allPaths || [];
  assert.equal(walks.length, costs.length);
  walks.forEach((p, i) => { assert.equal(p.vertices.at(-1), t); assert.equal(walkCost(g, s, p.vertices, p.edges), costs[i]); });
  assert.equal(new Set(walks.map(p => `${p.vertices}/${p.edges}`)).size, walks.length, "k_shortest_walks: walks must differ");
}

// ---- CSR・有向最小全域木 ------------------------------------------------------------------------------------------------
for (let trial = 0; trial < 150; ++trial) {
  const n = between(0, 6), directed = !random(2), edges = n ? randomEdges(n, random(9), -9, 9) : [], out = check("csr_graph", {n, directed: kindOf(directed), edges});
  const offsets = out.result.offsets, rows = last(out).panels.find(p => p.title.startsWith("arcs_")).rows;
  assert.equal(out.result.edge_count, edges.length); assert.equal(out.result.arc_count, directed ? edges.length : 2 * edges.length);
  assert.equal(offsets.length, n + 1); assert.equal(offsets[0], 0); assert.equal(offsets[n], rows.length);
  const want = [];
  edges.forEach(([u, v, w], id) => { want.push([u, v, w, id]); if (!directed) want.push([v, u, w, id]); });
  assert.deepEqual(rows.map(([, ...arc]) => arc.slice(0, 4).join()).sort(), want.map(x => x.join()).sort(), "csr: arcs");
  rows.forEach(([pos, from, to, w, id, rev], i) => {
    assert.equal(pos, i);
    assert.ok(offsets[from] <= i && i < offsets[from + 1], "csr: the arc is in its vertex's range");
    if (i && rows[i - 1][1] === from) assert.ok(rows[i - 1][4] <= id, "csr: arcs of a vertex keep the input order");
    if (directed) assert.equal(rev, -1);
    else { assert.notEqual(rev, i); assert.equal(rows[rev][5], i); assert.equal(rows[rev][4], id); assert.deepEqual([rows[rev][1], rows[rev][2]], [to, from]); }
  });
}
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 6), root = random(n), edges = randomEdges(n, random(11), -9, 9), out = check("directed_mst", {n, edges, root});
  const incoming = range(n).map(v => (v === root ? [-1] : range(edges.length).filter(id => edges[id][1] === v && edges[id][0] !== v)));
  let best = null;
  const choice = Array(n).fill(-1);
  const rec = v => {
    if (v === n) {
      const ok = range(n).every(x => { for (let y = x, k = 0; k <= n; ++k) { if (y === root) return true; y = edges[choice[y]][0]; } return false; });
      if (ok) { const c = range(n).reduce((a, x) => a + (x === root ? 0 : edges[choice[x]][2]), 0); if (best === null || c < best) best = c; }
      return;
    }
    for (const id of incoming[v]) { choice[v] = id; rec(v + 1); }
  };
  rec(0);
  if (best === null) { assert.ok(isNullopt(out.result.cost), `directed_mst ${JSON.stringify({n, edges, root})}`); continue; }
  assert.equal(out.result.cost, best, `directed_mst ${JSON.stringify({n, edges, root})}`);
  const {parent, parent_edge: pe} = out.result;
  assert.equal(parent[root], root); assert.equal(pe[root], -1);
  let total = 0;
  for (let v = 0; v < n; ++v) if (v !== root) { assert.deepEqual([edges[pe[v]][0], edges[pe[v]][1]], [parent[v], v]); total += edges[pe[v]][2]; }
  assert.equal(total, best);
  for (let v = 0; v < n; ++v) { let y = v, k = 0; while (y !== root && k++ <= n) y = parent[y]; assert.equal(y, root, "directed_mst: every vertex reaches the root"); }
}

// ---- 無向の全域木：感度・二番目・Borůvka・xor・逐次・最小直径・Manhattan ------------------------------------------------
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 7), edges = randomEdges(n, random(11), -5, 5), g = {n, directed: false, edges}, trees = spanningTrees(g);
  const sens = check("mst_sensitivity", {n, edges}), any = check("second_best_mst", {n, edges, strict: "any"}), strict = check("second_best_mst", {n, edges, strict: "strict"});
  // 最小直径全域木は頂点 6 個・辺 9 本まで。重みは非負なので絶対値にする
  const md = n <= 6 && edges.length <= 9 ? check("minimum_diameter_spanning_tree", {n, edges: edges.map(([u, v, w]) => [u, v, Math.abs(w)])}) : null;
  if (!trees.length) {
    for (const out of [sens, any, strict, md].filter(Boolean)) assert.ok(isNullopt(out.result.result), `disconnected ${JSON.stringify(edges)}`);
    assert.equal(sens.raw, undefined);
    continue;
  }
  const best = minOf(trees.map(t => t.cost)), x = sens.raw, mst = x.mst.edges;
  assert.equal(x.mst.cost, best); assertSpanningTree(g, mst, best);
  edges.forEach((e, id) => {
    const forced = minOf(trees.filter(t => t.ids.includes(id)).map(t => t.cost)), forbidden = minOf(trees.filter(t => !t.ids.includes(id)).map(t => t.cost));
    assert.equal(sens.result.forced_cost[id], forced === null ? "∞" : forced, `forced_cost[${id}] ${JSON.stringify(edges)}`);
    assert.equal(sens.result.forbidden_cost[id], forbidden === null ? "nullopt" : forbidden, `forbidden_cost[${id}] ${JSON.stringify(edges)}`);
  });
  const differ = minOf(trees.filter(t => !sameSet(t.ids, mst)).map(t => t.cost)), heavier = minOf(trees.filter(t => t.cost > best).map(t => t.cost));
  for (const [got, want] of [[x.different, differ], [x.strictly, heavier]]) {
    assert.equal(got ? got.cost : null, want, `sensitivity exchange ${JSON.stringify(edges)}`);
    if (got) { const ids = mst.filter(id => id !== got.removed).concat(got.added); assert.ok(mst.includes(got.removed) && !mst.includes(got.added)); assertSpanningTree(g, ids, got.cost); }
  }
  const kruskalTree = kruskal(n, edges).ids;
  for (const [out, want, ok] of [[any, minOf(trees.filter(t => !sameSet(t.ids, kruskalTree)).map(t => t.cost)), ids => !sameSet(ids, kruskalTree)], [strict, heavier, (ids, c) => c > best]]) {
    if (want === null) { assert.ok(isNullopt(out.result.result ?? out.result.cost), `second_best_mst none ${JSON.stringify(edges)}`); continue; }
    assert.equal(out.result.cost, want, `second_best_mst ${JSON.stringify(edges)}`); assertSpanningTree(g, out.result.edges, want); assert.ok(ok(out.result.edges, want));
  }
  if (!md) continue;
  const mg = {n, directed: false, edges: edges.map(([u, v, w]) => [u, v, Math.abs(w)])};
  const diameter = ids => { const d = range(n).map(i => range(n).map(j => (i === j ? 0 : Infinity))); for (const id of ids) { const [u, v, w] = mg.edges[id]; d[u][v] = d[v][u] = w; } for (const k of range(n)) for (const i of range(n)) for (const j of range(n)) d[i][j] = Math.min(d[i][j], d[i][k] + d[k][j]); return Math.max(...d.flat()); };
  const wantDiameter = Math.min(...spanningTrees(mg).map(t => diameter(t.ids)));
  assert.equal(md.result.diameter, wantDiameter, `minimum_diameter_spanning_tree ${JSON.stringify(mg.edges)}`);
  assertSpanningTree(mg, md.result.edge_ids, md.result.edge_ids.reduce((s, id) => s + mg.edges[id][2], 0)); assert.equal(diameter(md.result.edge_ids), wantDiameter);
}
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 8), edges = randomEdges(n, random(13), -9, 9), out = check("boruvka", {n, edges}), want = kruskal(n, edges);
  assert.deepEqual([out.result.cost, out.result.components], [want.cost, want.components], `boruvka ${JSON.stringify(edges)}`);
  const d = union(n);
  for (const e of out.raw) { assert.deepEqual(edges[e.id], [e.from, e.to, e.cost]); assert.ok(d.unite(e.from, e.to)); }
  assert.equal(out.raw.length, n - want.components); assert.equal(out.raw.reduce((s, e) => s + e.cost, 0), want.cost);
  const values = range(random(9)).map(() => (random(2) ? random(256) : random(8))), xr = check("xor_minimum_spanning_tree", {values});
  const complete = [];
  values.forEach((a, i) => values.forEach((b, j) => { if (i < j) complete.push([i, j, a ^ b]); }));
  assert.equal(xr.result.cost, kruskal(values.length, complete).cost, `xor_minimum_spanning_tree ${values}`);
  assert.equal(xr.result.components, values.length ? 1 : 0); assert.equal(xr.raw.length, Math.max(values.length - 1, 0));
  const dx = union(values.length);
  for (const e of xr.raw) { assert.equal(e.cost, values[e.from] ^ values[e.to]); assert.ok(dx.unite(e.from, e.to)); }
  const points = range(random(9)).map(() => [between(-6, 6), between(-6, 6)]), man = check("manhattan_mst", {points}), pairs = [];
  points.forEach((p, i) => points.forEach((q, j) => { if (i < j) pairs.push([i, j, Math.abs(p[0] - q[0]) + Math.abs(p[1] - q[1])]); }));
  assert.equal(man.result.cost, kruskal(points.length, pairs).cost, `manhattan_mst ${JSON.stringify(points)}`);
  assert.equal(man.allEdges.length, Math.max(points.length - 1, 0));
  const dm = union(points.length);
  for (const [u, v, w] of man.allEdges) { assert.equal(w, Math.abs(points[u][0] - points[v][0]) + Math.abs(points[u][1] - points[v][1])); assert.ok(dm.unite(u, v)); }
}
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 8), ops = range(random(13)).map(() => ["add_edge", random(n), random(n), between(-9, 9)]), out = check("incremental_msf", {n, ops});
  let selected = [];
  ops.forEach((op, k) => {
    const prefix = ops.slice(0, k + 1).map(([, u, v, w]) => [u, v, w]), want = kruskal(n, prefix), step = out.steps.filter(s => s.op === k).at(-1).state;
    assert.deepEqual([step.cost, step.components], [want.cost, want.components], `incremental_msf after op ${k} ${JSON.stringify(ops)}`);
    const answer = out.answers[k], removed = /removed = (\d+)/.exec(answer);
    if (answer.startsWith("selected")) selected = selected.filter(id => !removed || id !== Number(removed[1])).concat(k);
    else assert.equal(answer, "not selected");
    assert.equal(selected.length, n - want.components);
    const d = union(n);
    for (const id of selected) assert.ok(d.unite(prefix[id][0], prefix[id][1]));
    assert.equal(selected.reduce((s, id) => s + prefix[id][2], 0), want.cost);
  });
  assert.ok(sameSet(out.result.selected_edges, selected));
}

// ---- 区間に辺を張るグラフ：元の頂点どうしに展開したグラフの最短路と比べる -------------------------------------------------
for (let trial = 0; trial < 200; ++trial) {
  const n = between(1, 8), source = random(n), ops = [], expanded = {n, directed: true, edges: []};
  const span = () => { const l = random(n + 1); return [l, l + random(n - l + 1)]; };
  for (let k = 0, len = random(7); k < len; ++k) {
    const name = pick(["add_edge", "add_point_to_range", "add_range_to_point", "add_range_to_range"]), c = between(0, 9);
    let from, to, op;
    if (name === "add_edge") { const u = random(n), v = random(n); op = [name, u, v, c]; from = [u]; to = [v]; }
    else if (name === "add_point_to_range") { const u = random(n), [l, r] = span(); op = [name, u, l, r, c]; from = [u]; to = range(r - l).map(i => l + i); }
    else if (name === "add_range_to_point") { const [l, r] = span(), v = random(n); op = [name, l, r, v, c]; from = range(r - l).map(i => l + i); to = [v]; }
    else { const [l1, r1] = span(), [l2, r2] = span(); op = [name, l1, r1, l2, r2, c]; from = range(r1 - l1).map(i => l1 + i); to = range(r2 - l2).map(i => l2 + i); }
    for (const u of from) for (const v of to) expanded.edges.push([u, v, c]);
    ops.push(op);
  }
  const out = check("segment_tree_graph", {n, source, ops});
  assert.deepEqual(out.result.dist.map(un), bellman(expanded, [source]).dist, `segment_tree_graph ${JSON.stringify({n, source, ops})}`);
  assert.deepEqual(Object.values(out.answers), range(ops.length));
}

// ---- docs/graph_basic/*.md の使用例が出す値 ---------------------------------------------------------------------------
const directed3 = edges => ({n: 3, directed: "directed", edges, source: 0, target: 2});
{
  let r = check("radix_heap_dijkstra", directed3([[0, 1, 7], [1, 2, 3], [0, 2, 15]])).result;
  assert.deepEqual([r.dist[2], r.vertex_path], [10, [0, 1, 2]]);
  assert.equal(check("dial_shortest_path", {...directed3([[0, 1, 7], [1, 2, 3], [0, 2, 15]]), max_weight: 15}).result.dist[2], 10);
  assert.deepEqual(check("few_weight_shortest_path", directed3([[0, 1, 2], [1, 2, 2], [0, 2, 100]])).result.dist, [0, 2, 4]);
  assert.equal(check("dag_shortest_path", {n: 3, edges: [[0, 1, -2], [1, 2, 3], [0, 2, 5]], source: 0, target: 2}).result.dist[2], 1);
  r = check("johnson", {n: 3, directed: "directed", edges: [[0, 1, -2], [1, 2, 3], [0, 2, 5]]}).result;
  assert.deepEqual([r.dist[0][2], r.dist[2][0]], [1, "∞"]);
  r = check("complement_bfs", {n: 4, edges: [[0, 1], [1, 2], [2, 3]], source: 0}).result;
  assert.deepEqual([r.dist[2], r.dist[1]], [1, 2]);
  assert.deepEqual(check("functional_graph", {next: [1, 2, 1, 2], ops: [["jump", 3, "4"], ["min_steps", 0, 2]]}).answers, {0: 1, 1: 2});
  assert.deepEqual(check("k_shortest_paths", {n: 4, directed: "directed", edges: [[0, 1, 1], [1, 3, 2], [0, 2, 2], [2, 3, 2]], source: 0, target: 3, k: 3}).result.paths.map(p => parseCostPath(p).cost), [3, 4]);
  // 1 -2 0
  assert.equal(check("negative_cycle", {n: 4, directed: "directed", edges: [[0, 1, 2], [2, 3, -3], [3, 2, 1]], source: -1}).result.weight, -2);
  assert.ok(isNullopt(check("negative_cycle", {n: 4, directed: "directed", edges: [[0, 1, 2], [2, 3, -3], [3, 2, 1]], source: 0}).result.cycle));
  // 0 -2 -1 と 1
  assert.deepEqual(check("difference_constraints", {n: 3, constraints: [[0, 1, -2], [1, 2, 1], [0, 2, 0]]}).result.assignment, [0, -2, -1]);
  assert.equal(check("difference_constraints", {n: 3, constraints: [[0, 1, -2], [1, 2, 1], [0, 2, 0], [2, 0, 0]]}).result.feasible, false);
  r = check("minimum_mean_cycle", {n: 3, edges: [[0, 1, 2], [1, 2, -4], [2, 0, 1]]}).result;
  assert.deepEqual([r.numerator, r.denominator, r.edge_ids.length], [-1, 3, 3]);
  assert.equal(check("shortest_directed_cycle", {n: 3, edges: [[0, 1, 2], [1, 2, 3], [2, 0, 4]]}).result.cost, 9);
  assert.equal(check("shortest_undirected_cycle", {n: 3, edges: [[0, 1, 2], [1, 2, 3], [2, 0, 4]]}).result.cost, 9);
  r = check("shortest_nonzero_path", {n: 3, modulus: 2, edges: [[0, 1, 1, 1], [1, 2, 1, 1], [0, 2, 5, 1]], source: 0, target: 2}).result;
  assert.deepEqual([r.distance[2], r.edge_ids.length], [5, 1]);
  const walks = check("k_shortest_walks", {n: 2, directed: "directed", edges: [[0, 1, 2], [1, 1, 1]], source: 0, target: 1, k: 3});
  assert.deepEqual([walks.result.costs, walks.allPaths[2].edges.length], [[2, 3, 4], 3]);
  const csr = check("csr_graph", {n: 3, directed: "undirected", edges: [[0, 1, 5], [1, 1, 2], [0, 1, 7]]});
  assert.deepEqual([csr.result.edge_count, csr.result.arc_count, csr.result.offsets[3] - csr.result.offsets[2]], [3, 6, 0]);
  assert.equal(check("directed_mst", {n: 3, edges: [[0, 1, 5], [0, 2, 7], [1, 2, 1], [2, 1, 1]], root: 0}).result.cost, 6);
  assert.equal(check("manhattan_mst", {points: [[0, 0], [2, 0], [2, 3]]}).result.cost, 5);
  r = check("mst_sensitivity", {n: 3, edges: [[0, 1, 1], [1, 2, 2], [0, 2, 4]]}).result;
  assert.deepEqual([r.forced_cost[2], r.forbidden_cost[1]], [5, 5]);
  assert.equal(check("second_best_mst", {n: 3, edges: [[0, 1, 1], [1, 2, 2], [0, 2, 4]], strict: "strict"}).result.cost, 5);
  assert.equal(check("xor_minimum_spanning_tree", {values: [0, 1, 4, 5]}).result.cost, 6);
  const inc = check("incremental_msf", {n: 4, ops: [["add_edge", 0, 1, 5], ["add_edge", 1, 2, 4], ["add_edge", 0, 2, 1], ["add_edge", 2, 3, 2]]});
  assert.deepEqual([range(4).map(k => inc.steps.filter(s => s.op === k).at(-1).state.cost), inc.result.selected_edges.length], [[5, 9, 5, 7], 3]);
  r = check("minimum_diameter_spanning_tree", {n: 3, edges: [[0, 1, 1], [1, 2, 1], [0, 2, 1]]}).result;
  assert.deepEqual([r.diameter, r.edge_ids.length], [2, 2]);
  assert.deepEqual(check("segment_tree_graph", {n: 4, source: 0, ops: [["add_point_to_range", 0, 1, 3, 2], ["add_range_to_point", 1, 3, 3, 5], ["add_range_to_range", 0, 2, 2, 4, 4]]}).result.dist, [0, 2, 2, 4]);
}

// ---- 入力の誤りと、手順どうしが値を共有しないこと --------------------------------------------------------------------
assert.throws(() => V.run("dial_shortest_path", {...directed3([[0, 1, 7]]), max_weight: 5}), /0〜5/);
assert.throws(() => V.run("radix_heap_dijkstra", directed3([[0, 1, -1]])), /非負/);
assert.throws(() => V.run("radix_heap_dijkstra", {n: 3, edges: [], source: 0, target: 0}), /有向グラフ」か「無向グラフ/);
assert.throws(() => V.run("k_shortest_paths", {...directed3([]), k: 9}), /k /);
assert.throws(() => V.run("negative_cycle", {n: 2, directed: "directed", edges: [[0, 2, 1]], source: -1}), /0〜1/);
assert.throws(() => V.run("difference_constraints", {n: 2, constraints: [[0, 1]]}), /from to bound/);
assert.throws(() => V.run("functional_graph", {next: [0], ops: [["jump", 0, "-1"]]}), /2\^64/);
assert.throws(() => V.run("functional_graph", {next: [0], ops: [["pow", 0, 1]]}), /jump、min_steps/);
assert.throws(() => V.run("shortest_nonzero_path", {n: 2, modulus: 3, edges: [[0, 1, 1, 3]], source: 0, target: 1}), /Z\/3Z/);
assert.throws(() => V.run("second_best_mst", {n: 2, edges: [], strict: "yes"}), /strict/);
assert.throws(() => V.run("xor_minimum_spanning_tree", {values: [256]}), /0〜255/);
assert.throws(() => V.run("manhattan_mst", {points: [[0, 21]]}), /−20〜20/);
assert.throws(() => V.run("incremental_msf", {n: 2, ops: [["link", 0, 1, 1]]}), /add_edge u v cost/);
assert.throws(() => V.run("segment_tree_graph", {n: 2, source: 0, ops: [["add_point_to_range", 0, 2, 1, 1]]}), /r /);
assert.throws(() => V.run("segment_tree_graph", {n: 2, source: 0, ops: [["add_edge", 0, 1]]}), /3 個/);
assert.throws(() => V.run("no_such_mode", {}), /未知の図解/);
{
  const out = V.run("boruvka", {n: 3, edges: [[0, 1, 1], [1, 2, 2]]}), first = JSON.stringify(out.steps[0]);
  out.steps[out.steps.length - 1].panels[0].graph.edges.push([0, 0, "x", ""]);
  assert.equal(JSON.stringify(out.steps[0]), first);
}
console.log(`graph_basic variants: ${runs} runs, ${steps} steps; ${CPP.length} C++ outputs, docs examples, Bellman–Ford/enumeration/Kruskal/expanded-graph oracles passed`);
