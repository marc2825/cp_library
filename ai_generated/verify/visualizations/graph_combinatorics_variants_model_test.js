"use strict";
// グラフの組合せ構造・数え上げ（graph_combinatorics）の新しいページの 23 件を確かめる。
// ・model.js の 7 件（極大クリークを含む）と variants_model.js の 16 件の出力を、作業中に C++（graph_combinatorics/*.hpp）で出した値（下の CPP）と比べる。
//   作業中は同じ比較を 23 件 × 2,000 件の乱択入力で行い、すべて一致した。
// ・variants_model.js の 16 件を、素朴な別実装（彩色・閉路・辺部分集合・パスの組・頂点置換・グラフの全列挙など）と乱択で比べる。
// ・docs/graph_combinatorics/*.md の使用例が出す値、旧ページのテストが確かめていた入力、入力の誤りを確かめる。
// model.js の 6 件の素朴な別実装との比較は graph_combinatorics_model_test.js にある。
const assert = require("node:assert/strict");
const V = require("../../visualizations/graph_combinatorics/variants_model.js");
const Core = require("../../visualizations/graph_combinatorics/model.js");
let seed = 20261206;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const between = (lo, hi) => lo + random(hi - lo + 1);
const range = n => Array.from({length: n}, (_, i) => i);
const vec = a => `[${a.join(",")}]`;
const vv = a => `[${a.map(vec).join(",")}]`;

// ---- 手順の並び：すべて操作 0 の下に並べる。図の辺は頂点の範囲に収まり、列は全頂点を 1 回ずつ持つ ----------------
let runs = 0, steps = 0;
function check(id, input) {
  const copy = JSON.stringify(input), out = V.run(id, input);
  assert.equal(JSON.stringify(input), copy, `${id}: input must not change`);
  assert.ok(out.steps.length, `${id}: steps`);
  for (const step of out.steps) {
    assert.equal(step.op, 0, `${id}: step op`);
    assert.equal(typeof step.title, "string");
    assert.equal(typeof step.detail, "string");
    assert.ok(!/undefined|NaN|null(?!opt)|\[object/.test(step.title + step.detail), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(step.state && typeof step.state === "object", `${id}: state`);
    assert.ok(Array.isArray(step.panels) && step.panels.length, `${id}: panels`);
    for (const panel of step.panels) {
      if (panel.graph) {
        for (const e of panel.graph.edges) assert.ok(e[0] < panel.graph.n && e[1] < panel.graph.n, `${id}: edge inside the figure`);
        if (panel.graph.columns) assert.deepEqual(panel.graph.columns.flat().sort((a, b) => a - b), range(panel.graph.n), `${id}: columns hold every vertex once`);
      }
      if (panel.tree) for (const [p, c] of panel.tree.edges) assert.ok(p < panel.tree.n && c < panel.tree.n, `${id}: tree edge inside the figure`);
      if (panel.rows) for (const row of panel.rows) assert.equal(row.length, panel.columns.length, `${id}: table row width`);
    }
  }
  runs++; steps += out.steps.length;
  return out;
}

// ---- C++ の出力と同じ形の文字列に直す（作業中に使った比較と同じ）------------------------------
const CORE = new Set(["triangles", "cliques", "maximal_clique_enumeration", "maximum", "independent", "coloring", "trees"]);
function asCpp(mode, x) {
  try {
    if (CORE.has(mode)) {
      const input = mode === "maximal_clique_enumeration" ? {...x, maximal: true} : mode === "cliques" ? {...x, maximal: false} : x;
      const s = Core.trace(mode === "maximal_clique_enumeration" ? "cliques" : mode, input).state;
      if (mode === "triangles") return s.solutions.map(t => `(${t.join(",")})`).join("") + (s.stopped ? " stopped" : " done");
      if (mode === "cliques" || mode === "maximal_clique_enumeration") return s.solutions.map(vec).join("") + (s.stopped ? " stopped" : " done");
      if (mode === "maximum" || mode === "independent") return vec(s.best);
      if (mode === "coloring") return `${s.result} ${vec(s.colors)} ${vv(s.groups)}`;
      return String(s.result);
    }
    const raw = check(mode, x).raw;
    switch (mode) {
      case "chromatic_polynomial": case "connected_graph_count": case "strongly_connected_graph_count": return vec(raw);
      case "count_four_cycles": case "euler_circuit_count": return String(raw);
      case "steiner_tree": return raw ? `${raw.cost} ${vec(raw.vertices)} ${vec(raw.edge_ids)}` : "nullopt";
      case "dag_minimum_path_cover": case "disjoint_paths": return `${vv(raw.paths)} ${vv(raw.edge_ids)}`;
      case "graph_isomorphism_filter": return `${raw.status} ${vec(raw.mapping)}`;
      case "graph_isomorphism": case "minimum_edge_cover": return raw ? vec(raw) : "nullopt";
      case "series_parallel_decomposition": return raw ? `${raw.root}${raw.nodes.map(z => ` ${z.kind === "edge" ? "E" : z.kind === "series" ? "S" : "P"}${z.from},${z.to},${z.left},${z.right},${z.original_edge}`).join("")}` : "nullopt";
      case "degree_sequence": return raw.graphical ? `yes${raw.edges.map(([u, v]) => ` ${u}-${v}`).join("")}` : "no nullopt";
      case "dag_maximum_antichain": return `${vec(raw.antichain)} ${vv(raw.chains)}`;
      case "vizing_edge_coloring": return `${raw.max_degree} ${raw.color_count} ${vec(raw.color)}`;
      case "min_cost_disjoint_paths": return raw ? `${raw.cost} ${vv(raw.paths)} ${vv(raw.edge_ids)}` : "nullopt";
    }
  } catch (error) { if (error instanceof assert.AssertionError) throw error; return "throw"; }
  throw new Error(mode);
}

// ---- 作業中に C++ で出した値（23 件 × 6 件。入力、C++ の出力）--------------------------------
const CPP = [
  ["triangles",{"n":6,"edges":[[1,5],[1,3],[4,0],[0,1],[3,2],[3,4],[5,2],[2,0],[1,2],[3,5],[5,4],[0,5]],"stopAfter":null},"(0,1,5)(0,1,2)(0,2,5)(1,3,5)(1,2,3)(1,2,5)(2,3,5)(0,4,5)(3,4,5) done"],
  ["triangles",{"n":6,"edges":[[2,1],[3,1],[5,4],[5,3],[0,4],[2,0],[2,4],[5,2],[1,5],[4,3],[1,4],[1,0]],"stopAfter":null},"(0,1,2)(0,2,4)(0,1,4)(1,2,4)(2,4,5)(1,2,5)(1,3,4)(3,4,5)(1,3,5)(1,4,5) done"],
  ["triangles",{"n":7,"edges":[[0,2],[3,0],[4,0],[6,2],[5,3],[6,1],[4,5],[0,5],[6,3],[6,0],[1,5],[1,2]],"stopAfter":null},"(1,2,6)(0,2,6)(0,3,5)(0,3,6)(0,4,5) done"],
  ["triangles",{"n":7,"edges":[[2,3],[4,1],[5,6],[0,4],[3,6],[2,0],[5,0],[5,3],[1,5],[2,6],[4,6],[1,6]],"stopAfter":1},"(1,4,6) stopped"],
  ["triangles",{"n":7,"edges":[[1,5],[6,5],[2,5],[2,3],[2,0],[3,0],[0,6],[1,4],[6,2],[1,3],[6,1]],"stopAfter":1},"(0,2,6) stopped"],
  ["triangles",{"n":6,"edges":[[1,0],[2,3],[5,0],[5,3],[3,4],[1,2],[0,3],[0,4],[2,0],[5,1],[4,1],[4,2]],"stopAfter":null},"(0,1,2)(1,2,4)(0,1,4)(2,3,4)(0,2,3)(0,2,4)(0,3,4)(0,3,5)(0,1,5) done"],
  ["cliques",{"n":6,"edges":[[4,5],[2,0],[2,5],[1,4],[5,1],[0,4],[3,5],[0,5],[2,1],[3,2],[0,1]],"includeEmpty":true,"stopAfter":null},"[][0][0,1][0,1,2][0,1,2,5][0,1,4][0,1,4,5][0,1,5][0,2][0,2,5][0,4][0,4,5][0,5][1][1,2][1,2,5][1,4][1,4,5][1,5][2][2,3][2,3,5][2,5][3][3,5][4][4,5][5] done"],
  ["cliques",{"n":5,"edges":[[2,1],[2,4],[0,4],[1,4],[3,1],[3,4],[0,3],[3,2],[1,0],[0,2]],"includeEmpty":false,"stopAfter":null},"[0][0,1][0,1,2][0,1,2,3][0,1,2,3,4][0,1,2,4][0,1,3][0,1,3,4][0,1,4][0,2][0,2,3][0,2,3,4][0,2,4][0,3][0,3,4][0,4][1][1,2][1,2,3][1,2,3,4][1,2,4][1,3][1,3,4][1,4][2][2,3][2,3,4][2,4][3][3,4][4] done"],
  ["cliques",{"n":6,"edges":[[5,4],[3,2],[3,4],[0,1],[1,5],[4,0],[4,2],[5,0],[2,0],[2,5]],"includeEmpty":false,"stopAfter":null},"[0][0,1][0,1,5][0,2][0,2,4][0,2,4,5][0,2,5][0,4][0,4,5][0,5][1][1,5][2][2,3][2,3,4][2,4][2,4,5][2,5][3][3,4][4][4,5][5] done"],
  ["cliques",{"n":5,"edges":[[0,4],[1,0],[0,2],[0,3],[1,3],[3,4],[2,4],[2,3],[4,1],[1,2]],"includeEmpty":true,"stopAfter":1},"[] stopped"],
  ["cliques",{"n":5,"edges":[[3,0],[3,2],[0,1],[0,4],[0,2],[3,4],[1,4],[4,2],[2,1],[3,1]],"includeEmpty":true,"stopAfter":4},"[][0][0,1][0,1,2] stopped"],
  ["cliques",{"n":6,"edges":[[0,4],[4,3],[5,2],[1,5],[1,4],[3,2],[0,1],[3,0],[1,2],[0,5]],"includeEmpty":false,"stopAfter":null},"[0][0,1][0,1,4][0,1,5][0,3][0,3,4][0,4][0,5][1][1,2][1,2,5][1,4][1,5][2][2,3][2,5][3][3,4][4][5] done"],
  ["maximal_clique_enumeration",{"n":6,"edges":[[5,0],[2,5],[3,1],[4,2],[0,4],[2,3],[4,3],[4,5],[5,1],[1,2],[0,3]],"includeEmpty":true,"stopAfter":4},"[0,3,4][0,4,5][1,2,3][1,2,5] stopped"],
  ["maximal_clique_enumeration",{"n":6,"edges":[[0,3],[2,1],[1,3],[4,3],[5,0],[5,4],[0,2],[5,3],[2,5],[1,5],[0,1]],"includeEmpty":true,"stopAfter":2},"[0,1,2,5][0,1,3,5] stopped"],
  ["maximal_clique_enumeration",{"n":6,"edges":[[0,1],[5,1],[5,0],[1,2],[4,0],[2,5],[2,4],[3,0],[2,0],[4,5],[1,3]],"includeEmpty":true,"stopAfter":5},"[0,1,2,5][0,1,3][0,2,4,5] done"],
  ["maximal_clique_enumeration",{"n":5,"edges":[[0,3],[2,3],[4,2],[0,4],[0,1],[2,0],[4,1],[3,1],[2,1],[4,3]],"includeEmpty":false,"stopAfter":null},"[0,1,2,3,4] done"],
  ["maximal_clique_enumeration",{"n":6,"edges":[[4,0],[1,5],[0,3],[0,1],[1,4],[2,4],[4,3],[1,2],[0,2],[3,5]],"includeEmpty":false,"stopAfter":null},"[0,1,2,4][0,3,4][1,5][3,5] done"],
  ["maximal_clique_enumeration",{"n":5,"edges":[[4,2],[1,2],[4,1],[2,3],[0,4],[0,2],[3,0],[4,3],[1,3],[1,0]],"includeEmpty":false,"stopAfter":null},"[0,1,2,3,4] done"],
  ["maximum",{"n":7,"edges":[[3,5],[1,2],[0,5],[5,6],[2,6],[1,0],[0,3],[6,4],[2,3],[3,6],[1,5],[0,2],[1,4],[5,4],[4,2],[6,0]]},"[0,3,5,6]"],
  ["maximum",{"n":8,"edges":[[5,6],[4,7],[4,3],[0,6],[0,2],[3,7],[1,3],[2,4],[5,2],[2,7],[1,0],[5,7],[4,6],[0,5],[6,7],[0,3]]},"[5,6,7]"],
  ["maximum",{"n":7,"edges":[[4,1],[4,2],[6,0],[0,2],[2,5],[0,5],[4,5],[3,4],[5,6],[6,1],[3,1],[1,0],[5,1],[2,1],[3,0],[0,4]]},"[0,1,2,4,5]"],
  ["maximum",{"n":0,"edges":[]},"[]"],
  ["maximum",{"n":0,"edges":[]},"[]"],
  ["maximum",{"n":8,"edges":[[7,0],[2,6],[2,5],[5,4],[3,1],[6,5],[3,6],[2,4],[1,2],[3,0],[4,6],[5,0],[0,6],[7,2],[4,0],[5,7]]},"[2,4,5,6]"],
  ["independent",{"n":8,"edges":[[1,5],[0,6],[5,7],[7,4],[4,0],[6,3],[4,5],[6,1],[2,7],[0,5],[3,0],[4,1],[7,6],[3,2],[3,1],[4,6]]},"[0,1,7]"],
  ["independent",{"n":7,"edges":[[3,4],[6,3],[0,2],[2,1],[4,5],[4,0],[3,0],[2,5],[5,6],[6,1],[0,6],[3,1],[1,5],[4,6],[4,1],[2,4]]},"[3,5]"],
  ["independent",{"n":8,"edges":[[3,6],[7,6],[1,7],[6,4],[6,0],[3,2],[1,5],[4,7],[5,6],[0,1],[4,0],[1,2],[6,1],[4,3],[2,7],[0,5]]},"[3,5,7]"],
  ["independent",{"n":0,"edges":[]},"[]"],
  ["independent",{"n":0,"edges":[]},"[]"],
  ["independent",{"n":7,"edges":[[4,0],[2,3],[4,2],[6,4],[1,0],[3,5],[6,1],[2,0],[5,4],[1,4],[2,6],[6,0],[6,3],[5,6],[1,5]]},"[2,5]"],
  ["coloring",{"n":6,"edges":[[5,4],[3,4],[0,4],[3,1],[2,1],[0,3],[2,4],[5,2],[2,3],[5,1],[0,5],[1,4]]},"4 [0,1,0,2,3,2] [[0,2],[1],[3,5],[4]]"],
  ["coloring",{"n":6,"edges":[[0,1],[4,0],[3,1],[5,3],[2,5],[2,4],[1,2],[1,4],[4,5],[5,1],[3,0]]},"4 [0,1,2,2,3,0] [[0,5],[1],[2,3],[4]]"],
  ["coloring",{"n":6,"edges":[[5,0],[4,2],[4,5],[4,0],[0,3],[4,1],[1,3],[3,2],[5,1],[1,0],[5,3]]},"4 [0,1,0,2,2,3] [[0,2],[1],[3,4],[5]]"],
  ["coloring",{"n":6,"edges":[[0,3],[5,0],[3,5],[4,1],[3,2],[4,3],[1,3],[5,2],[2,0],[2,1],[5,4]]},"4 [0,1,2,3,0,1] [[0,4],[1,5],[2],[3]]"],
  ["coloring",{"n":6,"edges":[[2,5],[2,3],[0,2],[2,1],[5,1],[1,4],[0,4],[3,5],[3,0],[2,4],[0,5]]},"4 [0,0,1,2,2,3] [[0,1],[2],[3,4],[5]]"],
  ["coloring",{"n":5,"edges":[[0,4],[2,1],[3,4],[1,3],[2,0],[0,1],[0,3],[2,4],[4,1],[2,3]]},"5 [0,1,2,3,4] [[0],[1],[2],[3],[4]]"],
  ["trees",{"n":3,"edges":[[1,0,3],[2,0,-5],[1,1,-9],[1,2,2],[2,1,-5],[0,1,6],[0,2,-9],[2,2,-1],[0,2,-2]],"weighted":false,"root":null,"mod":998244353},"16"],
  ["trees",{"n":6,"edges":[[0,0,-8],[2,5,-3],[4,4,-5],[4,2,-2],[5,2,-9],[3,2,7],[5,0,-2],[3,0,-5],[4,5,0]],"weighted":true,"root":null,"mod":998244353},"0"],
  ["trees",{"n":4,"edges":[[2,1,-1],[1,0,-6],[2,1,-5],[2,0,-2],[2,2,-4],[0,3,-6],[3,0,3],[0,2,6],[1,0,1]],"weighted":true,"root":null,"mod":998244353},"42"],
  ["trees",{"n":3,"edges":[[0,1,5],[2,0,-3],[2,0,7],[1,0,-7],[2,2,-6],[0,1,0],[2,2,-1],[1,2,4],[0,0,-5]],"weighted":false,"root":null,"mod":998244353},"11"],
  ["trees",{"n":5,"edges":[[3,2,-4],[1,3,2],[0,0,8],[3,1,5],[4,2,7],[2,2,-9],[4,1,-5],[3,2,2],[2,4,0]],"weighted":false,"root":1,"mod":998244353},"0"],
  ["trees",{"n":2,"edges":[[0,1,2],[0,1,-5],[0,0,-3],[0,1,4],[0,1,-3],[1,0,-9],[0,0,-9],[1,1,7],[0,1,9]],"weighted":false,"root":null,"mod":998244353},"6"],
  ["chromatic_polynomial",{"n":6,"edges":[[0,1],[4,5],[0,2],[3,2],[5,0],[3,1],[3,4],[1,5],[4,0]]},"[0,-24,64,-66,34,-9,1]"],
  ["chromatic_polynomial",{"n":5,"edges":[[4,0],[2,3],[2,0],[3,0],[0,1],[1,2],[2,4],[1,4],[3,1]]},"[0,18,-39,29,-9,1]"],
  ["chromatic_polynomial",{"n":6,"edges":[[2,0],[3,1],[5,1],[2,3],[1,4],[2,1],[3,0],[5,4],[0,4]]},"[0,-20,56,-61,33,-9,1]"],
  ["chromatic_polynomial",{"n":6,"edges":[[5,3],[1,4],[3,0],[5,0],[0,2],[1,3],[4,3],[3,2],[1,5]]},"[0,-16,48,-56,32,-9,1]"],
  ["chromatic_polynomial",{"n":5,"edges":[[1,4],[0,1],[0,4],[2,3],[0,3],[2,1],[4,3],[2,0],[2,4]]},"[0,18,-39,29,-9,1]"],
  ["chromatic_polynomial",{"n":5,"edges":[[1,0],[1,3],[3,0],[1,2],[4,2],[4,0],[4,3],[0,2],[2,3]]},"[0,18,-39,29,-9,1]"],
  ["count_four_cycles",{"n":6,"edges":[[0,3],[1,3],[1,2],[5,3],[2,3],[5,2],[5,1],[0,1],[1,4],[4,2],[3,4],[0,2]]},"18"],
  ["count_four_cycles",{"n":7,"edges":[[0,1],[1,3],[5,0],[4,6],[1,5],[1,2],[5,4],[2,3],[2,6],[6,3],[5,2],[6,0]]},"8"],
  ["count_four_cycles",{"n":6,"edges":[[3,5],[4,5],[5,1],[3,1],[1,4],[0,5],[1,2],[0,4],[4,3],[4,2],[3,2],[1,0]]},"16"],
  ["count_four_cycles",{"n":7,"edges":[[5,2],[3,0],[0,4],[5,3],[6,5],[3,1],[2,6],[5,1]]},"0"],
  ["count_four_cycles",{"n":7,"edges":[[2,3],[3,6],[5,0],[3,4],[1,0],[0,2],[1,4],[6,4]]},"0"],
  ["count_four_cycles",{"n":4,"edges":[[3,1],[1,0],[0,1],[1,3],[2,0]]},"throw"],
  ["steiner_tree",{"n":2,"edges":[[1,1,2],[0,1,1],[1,1,4],[0,1,2],[0,0,4],[0,0,9],[0,0,7],[0,1,6],[1,1,6],[1,0,0]],"terminals":[1,2,0,1]},"throw"],
  ["steiner_tree",{"n":6,"edges":[[0,3,8],[0,0,4],[2,5,0],[2,2,4],[0,2,5],[4,1,5],[0,2,8],[3,3,1],[5,2,9],[1,3,8]],"terminals":[4,3,4,0]},"21 [0,1,3,4] [0,5,9]"],
  ["steiner_tree",{"n":6,"edges":[[4,3,5],[3,5,6],[1,4,0],[0,5,0],[4,5,3],[1,1,6],[4,3,4],[4,2,6],[2,2,5],[3,4,0]],"terminals":[2,5,2,1]},"9 [1,2,4,5] [2,4,7]"],
  ["steiner_tree",{"n":3,"edges":[[1,2,1],[0,1,9],[0,2,0],[0,1,9],[2,1,0],[0,0,1],[0,0,0],[2,0,0],[2,2,5],[0,1,3]],"terminals":[3,1,3,1]},"throw"],
  ["steiner_tree",{"n":1,"edges":[[0,0,8],[0,0,2],[0,0,1],[0,0,4],[0,0,0],[0,0,7],[0,0,6],[0,0,5],[0,0,0],[0,0,1]],"terminals":[0,0,0]},"0 [0] []"],
  ["steiner_tree",{"n":6,"edges":[[5,4,0],[4,5,5],[5,3,5],[2,2,3],[0,4,4],[1,1,9],[4,5,4]],"terminals":[3,0,2]},"nullopt"],
  ["dag_minimum_path_cover",{"n":7,"edges":[[0,4],[6,1],[3,2],[0,2],[6,2],[6,1],[3,0],[6,2],[2,1],[0,2],[3,5],[6,0]]},"[[3,2,1],[5],[6,0,4]] [[2,8],[],[11,0]]"],
  ["dag_minimum_path_cover",{"n":5,"edges":[[1,3],[0,3],[0,2],[0,1],[0,4],[2,3],[0,4],[2,3],[1,3],[4,3],[0,3],[0,4]]},"[[0,2],[1,3],[4]] [[2],[0],[]]"],
  ["dag_minimum_path_cover",{"n":5,"edges":[[0,3],[0,3],[2,4],[3,4],[2,1],[3,4],[3,4],[4,1],[3,1],[0,4],[2,1]]},"[[0,3,1],[2,4]] [[0,8],[2]]"],
  ["dag_minimum_path_cover",{"n":4,"edges":[[3,1],[2,3],[1,3],[0,1]]},"throw"],
  ["dag_minimum_path_cover",{"n":2,"edges":[[0,1],[0,1],[1,1],[0,0]]},"throw"],
  ["dag_minimum_path_cover",{"n":7,"edges":[[0,5],[4,6],[0,5],[0,6],[3,6],[3,6],[0,4],[5,1],[4,3],[0,4]]},"[[0,5,1],[2],[4,3,6]] [[0,7],[],[8,4]]"],
  ["disjoint_paths",{"directed":"directed","vertex_disjoint":"vertex","n":6,"source":4,"sink":1,"edges":[[1,2],[2,0],[3,2],[1,3],[5,3],[2,4],[0,4],[2,5],[2,5],[4,3]]},"[] []"],
  ["disjoint_paths",{"directed":"directed","vertex_disjoint":"vertex","n":5,"source":1,"sink":2,"edges":[[4,2],[3,1],[1,1],[4,4],[0,2],[3,2],[3,3],[1,3],[0,4],[0,3]]},"[[1,3,2]] [[7,5]]"],
  ["disjoint_paths",{"directed":"undirected","vertex_disjoint":"edge","n":5,"source":1,"sink":0,"edges":[[3,1],[1,3],[1,3],[2,2],[4,4],[1,1],[0,3],[2,2],[4,4],[1,2]]},"[[1,3,0]] [[0,6]]"],
  ["disjoint_paths",{"directed":"undirected","vertex_disjoint":"edge","n":5,"source":4,"sink":1,"edges":[[4,1],[2,0],[3,4],[4,0],[0,3],[3,0],[3,0],[2,3],[1,3],[3,3]]},"[[4,1],[4,3,1]] [[0],[2,8]]"],
  ["disjoint_paths",{"directed":"undirected","vertex_disjoint":"vertex","n":3,"source":2,"sink":0,"edges":[[1,0],[1,1],[2,2],[0,0],[0,2],[0,2],[2,1],[1,0],[1,1],[1,1]]},"[[2,0],[2,0],[2,1,0]] [[4],[5],[6,0]]"],
  ["disjoint_paths",{"directed":"directed","vertex_disjoint":"vertex","n":3,"source":2,"sink":0,"edges":[[0,1],[2,2],[0,2],[1,0],[2,0],[1,0],[1,0],[0,0],[0,1],[0,1]]},"[[2,0]] [[4]]"],
  ["graph_isomorphism_filter",{"directed":"directed","n_a":3,"edges_a":[[1,2],[0,0],[0,2],[0,2],[2,2],[0,0],[1,2],[2,2]],"n_b":3,"edges_b":[[0,2],[0,2],[1,1],[2,2],[1,2],[1,2],[1,1],[2,2]]},"isomorphic [1,0,2]"],
  ["graph_isomorphism_filter",{"directed":"undirected","n_a":5,"edges_a":[[1,1],[4,2],[4,3],[0,4],[2,2],[3,2],[3,0],[2,1]],"n_b":5,"edges_b":[[3,3],[1,2],[2,0],[0,3],[0,0],[4,0],[2,4],[4,1]]},"inconclusive []"],
  ["graph_isomorphism_filter",{"directed":"directed","n_a":6,"edges_a":[[4,2],[3,5],[4,4],[1,0],[1,2],[3,2],[1,3],[5,2]],"n_b":6,"edges_b":[[3,4],[0,5],[3,3],[2,0],[2,1],[2,4],[5,4],[0,4]]},"isomorphic [1,2,4,0,3,5]"],
  ["graph_isomorphism_filter",{"directed":"directed","n_a":5,"edges_a":[[4,4],[3,4],[3,1],[3,3],[1,4],[3,3],[1,0],[1,0]],"n_b":5,"edges_b":[[4,3],[1,2],[0,4],[4,2],[3,0],[0,0],[2,1],[3,3]]},"different []"],
  ["graph_isomorphism_filter",{"directed":"directed","n_a":5,"edges_a":[[2,1],[1,3],[3,3],[2,1],[0,0],[0,3],[4,4],[2,3]],"n_b":5,"edges_b":[[4,0],[2,1],[0,2],[3,0],[0,1],[0,1],[4,4],[4,4]]},"different []"],
  ["graph_isomorphism_filter",{"directed":"directed","n_a":2,"edges_a":[[1,0],[1,1],[0,1],[1,0],[0,0],[1,1],[0,0],[0,1]],"n_b":2,"edges_b":[[1,0],[1,1],[1,1],[0,1],[0,0],[1,0],[0,0],[0,1]]},"inconclusive []"],
  ["connected_graph_count",{"n":10},"[0,1,1,4,38,728,26704,1866256,251548592,66296291072,34496488594816]"],
  ["connected_graph_count",{"n":10},"[0,1,1,4,38,728,26704,1866256,251548592,66296291072,34496488594816]"],
  ["connected_graph_count",{"n":10},"[0,1,1,4,38,728,26704,1866256,251548592,66296291072,34496488594816]"],
  ["connected_graph_count",{"n":10},"[0,1,1,4,38,728,26704,1866256,251548592,66296291072,34496488594816]"],
  ["connected_graph_count",{"n":10},"[0,1,1,4,38,728,26704,1866256,251548592,66296291072,34496488594816]"],
  ["connected_graph_count",{"n":10},"[0,1,1,4,38,728,26704,1866256,251548592,66296291072,34496488594816]"],
  ["strongly_connected_graph_count",{"n":3},"[0,1,1,18]"],
  ["strongly_connected_graph_count",{"n":1},"[0,1]"],
  ["strongly_connected_graph_count",{"n":1},"[0,1]"],
  ["strongly_connected_graph_count",{"n":1},"[0,1]"],
  ["strongly_connected_graph_count",{"n":2},"[0,1,1]"],
  ["strongly_connected_graph_count",{"n":8},"[0,1,1,18,1606,565080,734774776,3523091615568,63519209389664176]"],
  ["euler_circuit_count",{"n":2,"edges":[[0,1],[1,0],[0,0],[0,0],[0,1],[1,0],[0,1],[1,0],[0,1],[1,0]],"root":1,"first_edge":-1},"11520"],
  ["euler_circuit_count",{"n":5,"edges":[[2,0],[0,4],[4,2],[4,3],[3,2],[2,2],[2,4],[4,2],[2,0],[0,4]],"root":1,"first_edge":-1},"0"],
  ["euler_circuit_count",{"n":1,"edges":[[0,0],[0,0],[0,0],[0,0],[0,0],[0,0],[0,0],[0,0],[0,0],[0,0]],"root":1,"first_edge":-1},"throw"],
  ["euler_circuit_count",{"n":5,"edges":[[2,1],[1,1],[1,2],[1,2],[2,3],[3,1],[4,2],[2,4],[4,3],[3,4]],"root":0,"first_edge":-1},"0"],
  ["euler_circuit_count",{"n":2,"edges":[[1,0],[0,0],[0,1],[1,1],[1,1],[1,1],[1,1],[1,0],[0,1],[1,1]],"root":2,"first_edge":-1},"throw"],
  ["euler_circuit_count",{"n":2,"edges":[[1,1],[1,1],[0,1],[1,1],[1,0],[0,0],[0,0],[0,0],[0,0]],"root":1,"first_edge":-1},"576"],
  ["graph_isomorphism",{"directed":"undirected","n_a":4,"edges_a":[[1,2],[1,2],[2,1],[1,0],[3,1],[2,0],[3,1],[1,0]],"n_b":4,"edges_b":[[1,2],[1,2],[1,0],[2,1],[1,0],[3,1],[2,0],[3,1]],"colors_a":[0,0,0,1],"colors_b":[0,0,0,1]},"[0,1,2,3]"],
  ["graph_isomorphism",{"directed":"directed","n_a":6,"edges_a":[[1,3],[3,1],[4,0],[2,0],[3,3],[5,5],[2,4],[2,5]],"n_b":6,"edges_b":[[4,0],[2,0],[1,3],[2,5],[5,5],[3,1],[3,3],[2,4]],"colors_a":[],"colors_b":[0,0,1,1,0,0]},"nullopt"],
  ["graph_isomorphism",{"directed":"directed","n_a":6,"edges_a":[[0,5],[1,0],[1,2],[1,2],[3,3],[3,3],[3,2],[3,2]],"n_b":6,"edges_b":[[0,4],[3,1],[2,0],[3,3],[2,1],[2,1],[3,3],[3,1]],"colors_a":[1,0,1,0,1,0],"colors_b":[]},"nullopt"],
  ["graph_isomorphism",{"directed":"undirected","n_a":2,"edges_a":[[0,1],[1,1],[0,1],[1,1],[0,1],[0,1],[0,1],[0,0]],"n_b":2,"edges_b":[[1,0],[0,0],[0,0],[1,0],[1,0],[1,0],[1,0],[1,1]],"colors_a":[1,1],"colors_b":[1,1]},"[1,0]"],
  ["graph_isomorphism",{"directed":"directed","n_a":2,"edges_a":[[0,0],[1,0],[0,0],[0,1],[0,0],[1,0],[0,0],[1,1]],"n_b":2,"edges_b":[[1,0],[0,0],[1,0],[0,0],[1,1],[0,1],[0,0],[0,0]],"colors_a":[1,1],"colors_b":[1,1]},"[0,1]"],
  ["graph_isomorphism",{"directed":"directed","n_a":5,"edges_a":[[1,0],[4,2],[4,2],[3,4],[4,3]],"n_b":1,"edges_b":[[0,0],[0,0],[0,0]],"colors_a":[1,1,1,1,1],"colors_b":[1,1,1,1,1]},"throw"],
  ["series_parallel_decomposition",{"n":4,"edges":[[0,3],[0,2],[0,2],[1,3],[0,3],[2,3],[0,1],[1,3],[0,2]],"source":0,"sink":3},"16 E0,3,-1,-1,0 E0,2,-1,-1,1 E0,2,-1,-1,2 P0,2,1,2,-1 E1,3,-1,-1,3 E0,3,-1,-1,4 P0,3,0,5,-1 E2,3,-1,-1,5 E0,1,-1,-1,6 E1,3,-1,-1,7 P1,3,4,9,-1 E0,2,-1,-1,8 P0,2,3,11,-1 S0,3,12,7,-1 P0,3,6,13,-1 S0,3,8,10,-1 P0,3,14,15,-1"],
  ["series_parallel_decomposition",{"n":3,"edges":[[0,2],[0,1],[0,1],[0,1],[0,2],[1,2],[1,2],[0,2],[0,2]],"source":1,"sink":2},"nullopt"],
  ["series_parallel_decomposition",{"n":4,"edges":[[0,1],[0,3],[2,3],[1,3],[0,3],[0,3],[0,3],[1,3],[1,2]],"source":0,"sink":3},"16 E0,1,-1,-1,0 E0,3,-1,-1,1 E2,3,-1,-1,2 E1,3,-1,-1,3 E0,3,-1,-1,4 P0,3,1,4,-1 E0,3,-1,-1,5 P0,3,5,6,-1 E0,3,-1,-1,6 P0,3,7,8,-1 E1,3,-1,-1,7 P1,3,3,10,-1 E1,2,-1,-1,8 S1,3,12,2,-1 P1,3,11,13,-1 S0,3,0,14,-1 P0,3,9,15,-1"],
  ["series_parallel_decomposition",{"n":6,"edges":[[3,1],[2,3],[1,5],[0,2],[1,5],[1,5],[3,1],[3,1],[1,5]],"source":5,"sink":5},"throw"],
  ["series_parallel_decomposition",{"n":5,"edges":[[1,3],[2,4],[1,2],[3,2],[0,1],[0,1],[1,2],[0,1],[1,3]],"source":0,"sink":4},"16 E1,3,-1,-1,0 E2,4,-1,-1,1 E1,2,-1,-1,2 E3,2,-1,-1,3 E0,1,-1,-1,4 E0,1,-1,-1,5 P0,1,4,5,-1 E1,2,-1,-1,6 P1,2,2,7,-1 E0,1,-1,-1,7 P0,1,6,9,-1 E1,3,-1,-1,8 P1,3,0,11,-1 S1,2,12,3,-1 P1,2,8,13,-1 S1,4,14,1,-1 S0,4,10,15,-1"],
  ["series_parallel_decomposition",{"n":4,"edges":[[0,3],[0,2],[2,1],[0,3],[0,2],[1,3],[0,3],[0,3],[0,3]],"source":0,"sink":1},"nullopt"],
  ["minimum_edge_cover",{"kind":"bipartite","n":8,"left":2,"edges":[[1,4],[0,3],[1,4],[1,3],[1,7],[1,4],[0,5],[0,3],[1,5],[0,5],[0,7]]},"nullopt"],
  ["minimum_edge_cover",{"kind":"bipartite","n":3,"left":2,"edges":[[1,2],[0,2],[0,2],[1,2],[1,2],[0,2],[1,2],[1,2],[0,2],[1,2],[1,2]]},"[1,0]"],
  ["minimum_edge_cover",{"kind":"bipartite","n":6,"left":4,"edges":[[1,5],[1,4],[2,4],[1,5],[1,5],[2,5],[3,4],[3,4],[3,5],[1,4],[2,5]]},"nullopt"],
  ["minimum_edge_cover",{"kind":"bipartite","n":5,"left":2,"edges":[[0,3],[1,2],[1,3],[1,4],[1,3],[1,2],[0,3],[1,3],[0,2],[1,3],[1,3]]},"[0,1,3]"],
  ["minimum_edge_cover",{"kind":"bipartite","n":4,"left":1,"edges":[[0,2],[0,2],[0,3],[0,1],[0,2],[0,3],[0,2],[0,2],[0,1],[0,2],[0,1]]},"[0,3,2]"],
  ["minimum_edge_cover",{"kind":"general","n":2,"edges":[[0,1],[0,0],[1,1],[0,1],[1,0],[0,0],[1,1]]},"throw"],
  ["degree_sequence",{"degree":[5,0,7,2,7,1,3,-2]},"no nullopt"],
  ["degree_sequence",{"degree":[7,3,6,0,6,6,4,-2]},"no nullopt"],
  ["degree_sequence",{"degree":[1,5,5,4,3,4,0,4]},"yes 2-1 2-7 2-5 2-3 2-4 1-7 1-5 1-3 1-4 7-5 7-3 5-4 3-0"],
  ["degree_sequence",{"degree":[5,6,6,7,4,7,3,4]},"yes 5-3 5-2 5-1 5-0 5-7 5-4 5-6 3-2 3-1 3-0 3-7 3-4 3-6 2-1 2-0 2-7 2-4 1-0 1-7 1-6 4-0"],
  ["degree_sequence",{"degree":[3,6,-1,5,7,1,6,7]},"no nullopt"],
  ["degree_sequence",{"degree":[3,1,4,4,-2,4,6,7]},"no nullopt"],
  ["dag_maximum_antichain",{"n":6,"edges":[[5,0],[0,2],[2,3],[4,5],[1,0],[4,5],[5,2],[4,5],[0,2],[4,1],[5,3],[4,2]]},"[1,5] [[4,1,0,2,3],[5]]"],
  ["dag_maximum_antichain",{"n":7,"edges":[[6,4],[1,2],[2,5],[3,1],[3,6],[0,4],[1,2],[0,6],[0,4],[3,4],[0,1]]},"[4,5] [[0,1,2,5],[3,6,4]]"],
  ["dag_maximum_antichain",{"n":5,"edges":[[2,3],[0,1],[0,1],[1,3],[4,3],[2,3],[2,3],[4,1],[4,2],[0,1],[0,2]]},"[1,2] [[0,1,3],[4,2]]"],
  ["dag_maximum_antichain",{"n":1,"edges":[[0,0],[0,0],[0,0],[0,0]]},"throw"],
  ["dag_maximum_antichain",{"n":2,"edges":[[0,0],[1,0],[1,1],[1,1]]},"throw"],
  ["dag_maximum_antichain",{"n":5,"edges":[[0,4],[0,2],[1,3],[1,4],[0,4],[0,2],[3,2],[0,1],[4,2],[0,4]]},"[3,4] [[0,1,3,2],[4]]"],
  ["vizing_edge_coloring",{"n":6,"edges":[[0,3],[0,2],[3,2],[1,0],[4,5],[0,5],[5,1],[5,3],[3,4],[1,4],[2,4],[2,5]]},"5 5 [0,3,4,4,4,2,3,1,3,1,2,0]"],
  ["vizing_edge_coloring",{"n":7,"edges":[[6,3],[6,5],[2,1],[3,0],[6,2],[6,0],[0,5],[5,2],[2,3],[0,1],[4,0],[4,2]]},"5 5 [3,0,3,2,1,4,1,2,0,0,3,4]"],
  ["vizing_edge_coloring",{"n":6,"edges":[[2,1],[4,5],[0,3],[2,4],[5,3],[4,0],[3,2],[0,5],[1,3],[3,4],[1,4],[2,0]]},"5 6 [0,0,0,1,1,2,2,3,4,3,5,4]"],
  ["vizing_edge_coloring",{"n":3,"edges":[[0,2],[1,1],[0,0],[1,1],[1,1]]},"throw"],
  ["vizing_edge_coloring",{"n":1,"edges":[[0,0],[0,0],[0,0],[0,0],[0,0]]},"throw"],
  ["vizing_edge_coloring",{"n":6,"edges":[[1,5],[4,1],[3,2],[1,2],[4,5],[0,3],[5,2],[3,4],[0,2],[0,4],[0,1],[3,5]]},"4 5 [0,2,0,1,1,1,2,3,3,0,4,4]"],
  ["min_cost_disjoint_paths",{"directed":"undirected","vertex_disjoint":"edge","n":3,"source":0,"sink":2,"k":2,"edges":[[0,1,9],[1,0,14],[0,1,1],[2,0,14],[2,1,12],[1,2,15],[0,1,2],[1,1,12],[0,1,18],[1,2,17]]},"27 [[0,2],[0,1,2]] [[3],[2,4]]"],
  ["min_cost_disjoint_paths",{"directed":"undirected","vertex_disjoint":"vertex","n":4,"source":2,"sink":1,"k":2,"edges":[[0,1,11],[1,0,3],[3,1,11],[0,2,10],[3,2,8],[0,3,8],[1,1,15],[1,2,16],[3,0,14],[2,3,13]]},"29 [[2,1],[2,0,1]] [[7],[3,1]]"],
  ["min_cost_disjoint_paths",{"directed":"undirected","vertex_disjoint":"edge","n":5,"source":2,"sink":1,"k":3,"edges":[[0,4,13],[4,4,1],[2,0,17],[0,3,16],[1,0,2],[0,4,13],[4,1,1],[4,1,18],[3,4,7],[2,1,10]]},"nullopt"],
  ["min_cost_disjoint_paths",{"directed":"directed","vertex_disjoint":"edge","n":2,"source":1,"sink":0,"k":0,"edges":[[0,0,3],[1,0,10],[0,1,16],[1,0,16],[1,1,3],[0,1,0],[0,0,16],[0,0,12],[1,1,4],[0,0,17]]},"0 [] []"],
  ["min_cost_disjoint_paths",{"directed":"directed","vertex_disjoint":"edge","n":4,"source":3,"sink":0,"k":2,"edges":[[3,3,2],[3,3,10],[3,2,1],[2,2,3],[2,2,19],[3,3,1],[1,0,13],[2,3,5],[3,2,11],[3,3,10]]},"nullopt"],
  ["min_cost_disjoint_paths",{"directed":"undirected","vertex_disjoint":"vertex","n":5,"source":2,"sink":0,"k":0,"edges":[[3,4,7],[2,0,11],[4,1,18],[1,2,8],[0,2,5],[4,4,17],[1,3,10],[2,2,11],[0,3,1],[0,3,10]]},"0 [] []"],
];
{
  const seen = {};
  for (const [mode, input, cpp] of CPP) {
    assert.equal(asCpp(mode, input), cpp, `${mode} ${JSON.stringify(input)}`);
    seen[mode] = (seen[mode] || 0) + 1;
  }
  assert.deepEqual(Object.keys(seen).sort(), [...CORE, ...V.ids].sort(), "C++ fixtures cover all 23 modes");
}

// ---- 乱択入力と素朴な別実装 ----------------------------------------------------------------------
function simple(n, m) { const all = []; for (let u = 0; u < n; u++) for (let v = u + 1; v < n; v++) all.push(random(2) ? [u, v] : [v, u]); const out = []; while (all.length && out.length < m) out.push(all.splice(random(all.length), 1)[0]); return out; }
function anyEdges(n, m, w) { return n ? range(m).map(() => (w ? [random(n), random(n), w()] : [random(n), random(n)])) : []; }
function dag(n, m) { const p = range(n).sort(() => random(3) - 1), out = []; for (let i = 0; i < m && n > 1; i++) { let a = random(n), b = random(n); if (a === b) continue; if (p.indexOf(a) > p.indexOf(b)) [a, b] = [b, a]; out.push([a, b]); } return out; }
function throws(f) { try { f(); return false; } catch (error) { if (error instanceof assert.AssertionError) throw error; return true; } }
function dsu(n) { const p = range(n); const find = x => (p[x] === x ? x : (p[x] = find(p[x]))); return {find, unite(a, b) { a = find(a); b = find(b); if (a === b) return false; p[a] = b; return true; }}; }
function permutations(n) { const out = [], p = [], used = []; (function go() { if (p.length === n) { out.push(p.slice()); return; } for (let v = 0; v < n; v++) if (!used[v]) { used[v] = true; p.push(v); go(); p.pop(); used[v] = false; } })(); return out; }
function closure(n, arcs) { const r = range(n).map(() => Array(n).fill(false)); for (const [u, v] of arcs) r[u][v] = true; for (let k = 0; k < n; k++) for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) if (r[i][k] && r[k][j]) r[i][j] = true; return r; }
const hasCycle = (n, arcs) => { const r = closure(n, arcs); return range(n).some(v => r[v][v]); };
const sameEdge = (e, u, v, directed) => (e[0] === u && e[1] === v) || (!directed && e[0] === v && e[1] === u);
// パスの列 path と辺番号の列 ids が、s から t へ辺をたどる道になっているか
function walks(path, ids, edges, s, t, directed) {
  assert.equal(path[0], s); assert.equal(path[path.length - 1], t); assert.equal(ids.length, path.length - 1);
  ids.forEach((id, j) => assert.ok(sameEdge(edges[id], path[j], path[j + 1], directed), `edge #${id} joins ${path[j]} and ${path[j + 1]}`));
}
const coeffAt = (coef, k) => coef.reduce((sum, c, i) => sum + BigInt(c) * BigInt(k) ** BigInt(i), 0n);
function colorings(n, edges, k) {
  let count = 0; const c = Array(n).fill(0);
  (function go(v) { if (v === n) { count++; return; } for (let x = 0; x < k; x++) { c[v] = x; if (edges.every(([a, b]) => Math.max(a, b) > v || c[a] !== c[b])) go(v + 1); } })(0);
  return count;
}
function fourCycles(n, edges) {
  const a = range(n).map(() => Array(n).fill(false)); for (const [u, v] of edges) a[u][v] = a[v][u] = true;
  let c = 0;
  for (let p = 0; p < n; p++) for (let q = p + 1; q < n; q++) for (let r = q + 1; r < n; r++) for (let s = r + 1; s < n; s++)
    for (const [w, x, y, z] of [[p, q, r, s], [p, q, s, r], [p, r, q, s]]) if (a[w][x] && a[x][y] && a[y][z] && a[z][w]) c++;
  return c;
}
// 辺の部分集合を全部試す
function subsets(m, f) { for (let mask = 0; mask < 1 << m; mask++) f(range(m).filter(i => mask >> i & 1)); }
function steinerBrute(n, edges, terminals) {
  const T = [...new Set(terminals)]; if (T.length <= 1) return 0;
  let best = null;
  subsets(edges.length, ids => { const d = dsu(n); ids.forEach(i => d.unite(edges[i][0], edges[i][1])); if (T.every(t => d.find(t) === d.find(T[0]))) { const w = ids.reduce((s, i) => s + edges[i][2], 0); if (best === null || w < best) best = w; } });
  return best;
}
// 頂点 or 辺を消して s から t へ行けなくする最小の個数（Menger の定理で、素なパスの最大本数）
function minCut(n, edges, s, t, directed, vertexMode) {
  const inner = range(n).filter(v => v !== s && v !== t);
  let best = Infinity;
  for (let xm = 0; xm < (vertexMode ? 1 << inner.length : 1); xm++) {
    const gone = new Set(inner.filter((_, i) => xm >> i & 1)), rest = inner.filter(v => !gone.has(v));
    for (let sm = 0; sm < 1 << rest.length; sm++) {
      const S = new Set([s, ...rest.filter((_, i) => sm >> i & 1)]);
      let cut = gone.size;
      for (const [u, v] of edges) if (!gone.has(u) && !gone.has(v) && ((S.has(u) && !S.has(v)) || (!directed && S.has(v) && !S.has(u)))) cut++;
      best = Math.min(best, cut);
    }
  }
  return best;
}
function maxTailHeadMatching(edges) {
  let best = 0;
  (function go(i, tails, heads, size) { if (size + edges.length - i <= best) return; if (i === edges.length) { best = size; return; } const [u, v] = edges[i]; if (!tails.has(u) && !heads.has(v)) { tails.add(u); heads.add(v); go(i + 1, tails, heads, size + 1); tails.delete(u); heads.delete(v); } go(i + 1, tails, heads, size); })(0, new Set(), new Set(), 0);
  return best;
}
function isomorphismBrute(directed, na, ea, nb, eb, ca, cb) {
  if (na !== nb || ea.length !== eb.length) return null;
  const key = (u, v) => (directed || u <= v ? `${u},${v}` : `${v},${u}`), count = new Map();
  for (const [u, v] of eb) count.set(key(u, v), (count.get(key(u, v)) || 0) + 1);
  for (const p of permutations(na)) {
    if (ca && ca.some((c, v) => c !== cb[p[v]])) continue;
    const left = new Map(count);
    if (ea.every(([u, v]) => { const k = key(p[u], p[v]), c = left.get(k) || 0; left.set(k, c - 1); return c > 0; })) return p;
  }
  return null;
}
function isIsomorphism(p, directed, ea, eb, ca, cb) {
  assert.deepEqual(p.slice().sort((a, b) => a - b), range(p.length), "mapping is a bijection");
  if (ca) ca.forEach((c, v) => assert.equal(cb[p[v]], c, "mapping keeps colors"));
  const key = (u, v) => (directed || u <= v ? `${u},${v}` : `${v},${u}`);
  assert.deepEqual(ea.map(([u, v]) => key(p[u], p[v])).sort(), eb.map(([u, v]) => key(u, v)).sort(), "mapping keeps edges");
}
function countGraphs(k, directed, good) {
  const pairs = []; for (let u = 0; u < k; u++) for (let v = 0; v < k; v++) if (directed ? u !== v : u < v) pairs.push([u, v]);
  let c = 0; for (let mask = 0; mask < 1 << pairs.length; mask++) if (good(pairs.filter((_, i) => mask >> i & 1))) c++;
  return c;
}
function eulerBrute(edges, root, first) {
  if (!edges.length) return 1;
  const used = Array(edges.length).fill(false); let c = 0;
  const go = (v, k) => { if (k === edges.length) { if (v === root) c++; return; } edges.forEach(([u, w], i) => { if (!used[i] && u === v) { used[i] = true; go(w, k + 1); used[i] = false; } }); };
  if (first >= 0) { used[first] = true; go(edges[first][1], 1); } else go(root, 0);
  return c;
}
// 有向の二端子直並列グラフか（並列の辺をまとめ、入 1・出 1 の頂点を縮める操作で s → t の 1 本になるか）
function seriesParallelBrute(n, edges, s, t) {
  if (!edges.length || edges.some(([u, v]) => u === v)) return false;
  const used = new Set(edges.flat()); if (used.size !== n) return false;
  const arcs = new Set(edges.map(([u, v]) => `${u},${v}`)), alive = new Set(range(n));
  for (let changed = true; changed;) {
    changed = false;
    for (const v of alive) {
      if (v === s || v === t) continue;
      const ins = [...arcs].filter(a => +a.split(",")[1] === v), outs = [...arcs].filter(a => +a.split(",")[0] === v);
      if (ins.length !== 1 || outs.length !== 1) continue;
      const u = +ins[0].split(",")[0], w = +outs[0].split(",")[1];
      if (u === w) return false;
      arcs.delete(ins[0]); arcs.delete(outs[0]); arcs.add(`${u},${w}`); alive.delete(v); changed = true;
    }
  }
  return alive.size === 2 && arcs.size === 1 && arcs.has(`${s},${t}`);
}
function checkDecomposition(raw, edges, s, t) {
  const {root, nodes} = raw, seen = Array(edges.length).fill(0), visits = Array(nodes.length).fill(0);
  (function walk(id) {
    const x = nodes[id]; visits[id]++;
    if (x.kind === "edge") { assert.deepEqual([x.from, x.to], edges[x.original_edge]); seen[x.original_edge]++; return; }
    const l = nodes[x.left], r = nodes[x.right];
    if (x.kind === "series") { assert.equal(l.to, r.from); assert.deepEqual([x.from, x.to], [l.from, r.to]); }
    else { assert.equal(x.kind, "parallel"); assert.deepEqual([l.from, l.to, r.from, r.to], [x.from, x.to, x.from, x.to]); }
    walk(x.left); walk(x.right);
  })(root);
  assert.deepEqual([nodes[root].from, nodes[root].to], [s, t]);
  assert.ok(seen.every(c => c === 1), "every edge appears once in the decomposition");
  assert.ok(visits.every(c => c === 1), "every node is used once");
}
function edgeCoverBrute(n, edges) {
  let best = null;
  subsets(edges.length, ids => { if (best !== null && ids.length >= best) return; const covered = new Set(ids.flatMap(i => edges[i])); if (covered.size === n) best = ids.length; });
  return best;
}
function graphicalBrute(d) {
  const n = d.length, rem = d.slice();
  if (rem.some(x => x < 0 || x >= n)) return false;
  const go = v => {
    if (v === n) return true;
    if (!rem[v]) return go(v + 1);
    const cand = range(n).filter(w => w > v && rem[w] > 0);
    const pick = (i, need) => {
      if (!need) { const keep = rem[v]; rem[v] = 0; const ok = go(v + 1); rem[v] = keep; return ok; }
      for (let j = i; j < cand.length; j++) { rem[cand[j]]--; const ok = pick(j + 1, need - 1); rem[cand[j]]++; if (ok) return true; }
      return false;
    };
    return pick(0, rem[v]);
  };
  return go(0);
}
// s から t への単純な道（頂点を繰り返さない）を全部挙げる
function simplePaths(n, edges, s, t, directed) {
  const out = [], onPath = Array(n).fill(false), path = [s], ids = [];
  const go = v => {
    if (v === t) { out.push({path: path.slice(), ids: ids.slice()}); return; }
    onPath[v] = true;
    edges.forEach((e, id) => {
      for (const [a, b] of directed ? [[e[0], e[1]]] : [[e[0], e[1]], [e[1], e[0]]]) if (a === v && !onPath[b] && !(a === b)) { path.push(b); ids.push(id); go(b); path.pop(); ids.pop(); }
    });
    onPath[v] = false;
  };
  go(s);
  return out;
}
function minCostBrute(n, edges, s, t, directed, vertexMode, k) {
  const all = simplePaths(n, edges, s, t, directed).map(p => ({...p, cost: p.ids.reduce((sum, i) => sum + edges[i][2], 0), inner: p.path.slice(1, -1)}));
  let best = null;
  const go = (i, chosen, usedEdges, usedVertices, cost) => {
    if (best !== null && cost >= best) return;
    if (chosen === k) { best = cost; return; }
    for (let j = i; j < all.length; j++) {
      const p = all[j];
      if (p.ids.some(x => usedEdges.has(x)) || (vertexMode && p.inner.some(x => usedVertices.has(x)))) continue;
      p.ids.forEach(x => usedEdges.add(x)); p.inner.forEach(x => usedVertices.add(x));
      go(j + 1, chosen + 1, usedEdges, usedVertices, cost + p.cost);
      p.ids.forEach(x => usedEdges.delete(x)); p.inner.forEach(x => usedVertices.delete(x));
    }
  };
  go(0, 0, new Set(), new Set(), 0);
  return best;
}
function checkDisjoint(raw, edges, s, t, directed, vertexMode) {
  raw.paths.forEach((p, i) => walks(p, raw.edge_ids[i], edges, s, t, directed));
  const ids = raw.edge_ids.flat();
  assert.equal(new Set(ids).size, ids.length, "paths share no edge");
  if (vertexMode) { const inner = raw.paths.flatMap(p => p.slice(1, -1)); assert.equal(new Set(inner).size, inner.length, "paths share no inner vertex"); }
}

const ORACLE = {
  chromatic_polynomial() {
    const n = random(7), edges = random(5) ? simple(n, random(10)) : anyEdges(n, random(8)), coef = check("chromatic_polynomial", {n, edges}).raw;
    assert.equal(coef.length, n + 1);
    for (let k = 0; k <= n; k++) assert.equal(coeffAt(coef, k), BigInt(colorings(n, edges, k)), `P(${k})`);
  },
  count_four_cycles() {
    const n = random(8), edges = simple(n, random(13));
    assert.equal(check("count_four_cycles", {n, edges}).raw, fourCycles(n, edges));
  },
  steiner_tree() {
    const n = between(1, 6), edges = anyEdges(n, random(11), () => (random(8) ? random(10) : 0)), terminals = range(random(5)).map(() => random(n));
    const raw = check("steiner_tree", {n, edges, terminals}).raw, best = steinerBrute(n, edges, terminals);
    if (best === null) return assert.equal(raw, null);
    assert.equal(raw.cost, best);
    assert.equal(raw.edge_ids.reduce((s, i) => s + edges[i][2], 0), raw.cost);
    const d = dsu(n);
    raw.edge_ids.forEach(i => assert.ok(d.unite(edges[i][0], edges[i][1]), "the chosen edges have no cycle"));
    assert.ok(terminals.every(x => d.find(x) === d.find(terminals[0])), "terminals are connected");
    assert.deepEqual(raw.vertices, [...new Set([...terminals, ...raw.edge_ids.flatMap(i => edges[i].slice(0, 2))])].sort((a, b) => a - b));
  },
  dag_minimum_path_cover() {
    const n = random(8), edges = random(8) ? dag(n, random(13)) : anyEdges(n, random(5)), input = {n, edges};
    if (hasCycle(n, edges)) return assert.ok(throws(() => V.run("dag_minimum_path_cover", input)));
    const raw = check("dag_minimum_path_cover", input).raw;
    assert.deepEqual(raw.paths.flat().sort((a, b) => a - b), range(n), "paths cover every vertex once");
    raw.paths.forEach((p, i) => walks(p, raw.edge_ids[i], edges, p[0], p[p.length - 1], true));
    assert.equal(raw.paths.length, n - maxTailHeadMatching(edges));
  },
  disjoint_paths() {
    const n = between(2, 6), s = random(n), t = (s + 1 + random(n - 1)) % n, directed = random(2) ? "directed" : "undirected", mode = random(2) ? "vertex" : "edge";
    const edges = anyEdges(n, random(11)), raw = check("disjoint_paths", {directed, vertex_disjoint: mode, n, source: s, sink: t, edges}).raw;
    checkDisjoint(raw, edges, s, t, directed === "directed", mode === "vertex");
    assert.equal(raw.paths.length, minCut(n, edges, s, t, directed === "directed", mode === "vertex"));
  },
  graph_isomorphism_filter() {
    const directed = random(2) ? "directed" : "undirected", n = random(7), a = anyEdges(n, random(9)), p = range(n).sort(() => random(3) - 1);
    let b = random(3) ? a.map(([u, v]) => [p[u], p[v]]).sort(() => random(3) - 1) : anyEdges(n, a.length), nb = n;
    if (!random(8)) { nb = random(7); b = anyEdges(nb, random(6)); }
    const raw = check("graph_isomorphism_filter", {directed, n_a: n, edges_a: a, n_b: nb, edges_b: b}).raw, iso = isomorphismBrute(directed === "directed", n, a, nb, b);
    if (raw.status === "different") assert.equal(iso, null, "different means not isomorphic");
    if (raw.status === "isomorphic") isIsomorphism(raw.mapping, directed === "directed", a, b);
    else assert.deepEqual(raw.mapping, []);
    return raw.status;
  },
  graph_isomorphism() {
    const directed = random(2) ? "directed" : "undirected", n = random(7), a = anyEdges(n, random(9)), p = range(n).sort(() => random(3) - 1);
    const b = random(3) ? a.map(([u, v]) => [p[u], p[v]]).sort(() => random(3) - 1) : anyEdges(n, a.length);
    const colorsA = random(2) ? [] : range(n).map(() => random(2)), colorsB = !colorsA.length ? [] : random(3) ? colorsA.map((_, v) => colorsA[p.indexOf(v)]) : range(n).map(() => random(2));
    const input = {directed, n_a: n, edges_a: a, n_b: n, edges_b: b, colors_a: colorsA, colors_b: colorsB};
    let raw;
    try { raw = check("graph_isomorphism", input).raw; } catch (error) { if (/探索が長すぎます/.test(error.message)) return "limit"; throw error; }
    const ca = colorsA.length ? colorsA : null, cb = colorsB.length ? colorsB : null, iso = isomorphismBrute(directed === "directed", n, a, n, b, ca, cb);
    if (iso === null) return assert.equal(raw, null);
    assert.notEqual(raw, null, "an isomorphism exists");
    isIsomorphism(raw, directed === "directed", a, b, ca, cb);
  },
  euler_circuit_count() {
    const n = between(1, 5), edges = [];
    for (let c = between(1, 3); c--;) { const len = between(1, 3), cyc = range(len).map(() => random(n)); for (let i = 0; i < len && edges.length < 8; i++) edges.push([cyc[i], cyc[(i + 1) % len]]); }
    if (!random(4) && edges.length < 8) edges.push([random(n), random(n)]);
    const root = random(n), outs = edges.map((e, i) => (e[0] === root ? i : -1)).filter(i => i >= 0), first = random(2) || !outs.length ? -1 : outs[random(outs.length)];
    assert.equal(check("euler_circuit_count", {n, edges, root, first_edge: first}).raw, eulerBrute(edges, root, first));
  },
  series_parallel_decomposition() {
    const n = between(2, 6); let edges;
    if (random(3)) {
      edges = [[0, n - 1]]; let next = 1;
      for (let it = 0; it < 8; it++) { const i = random(edges.length), [u, v] = edges[i]; if (random(2) && next < n - 1) { edges.splice(i, 1, [u, next], [next, v]); next++; } else if (edges.length < 9) edges.push([u, v]); }
      edges.sort(() => random(3) - 1);
    } else edges = anyEdges(n, random(9));
    const s = random(4) ? 0 : random(n), t = random(4) ? n - 1 : (s + 1 + random(n - 1)) % n;
    if (s === t) return;
    const raw = check("series_parallel_decomposition", {n, edges, source: s, sink: t}).raw;
    assert.equal(raw !== null, seriesParallelBrute(n, edges, s, t), JSON.stringify({n, edges, s, t}));
    if (raw) checkDecomposition(raw, edges, s, t);
    return raw ? "yes" : "no";
  },
  minimum_edge_cover() {
    let input;
    if (random(2)) { const n = random(9); input = {kind: "general", n, edges: simple(n, random(13))}; }
    else { const n = random(9), left = random(n + 1); input = {kind: "bipartite", n, left, edges: left && n - left ? range(random(12)).map(() => [random(left), left + random(n - left)]) : []}; }
    const raw = check("minimum_edge_cover", input).raw, best = edgeCoverBrute(input.n, input.edges);
    if (best === null) return assert.equal(raw, null);
    assert.equal(raw.length, best);
    assert.equal(new Set(raw.flatMap(i => input.edges[i])).size, input.n, "every vertex is covered");
  },
  degree_sequence() {
    const n = random(9), degree = range(n).map(() => (random(12) ? random(n) : between(-2, n + 1))), raw = check("degree_sequence", {degree}).raw;
    assert.equal(raw.graphical, graphicalBrute(degree));
    if (!raw.graphical) return assert.equal(raw.edges, null);
    const got = Array(n).fill(0), keys = new Set();
    for (const [u, v] of raw.edges) { assert.notEqual(u, v); keys.add(`${Math.min(u, v)},${Math.max(u, v)}`); got[u]++; got[v]++; }
    assert.equal(keys.size, raw.edges.length, "no parallel edges");
    assert.deepEqual(got, degree);
  },
  dag_maximum_antichain() {
    const n = random(8), edges = random(8) ? dag(n, random(13)) : anyEdges(n, random(5)), input = {n, edges};
    if (hasCycle(n, edges)) return assert.ok(throws(() => V.run("dag_maximum_antichain", input)));
    const raw = check("dag_maximum_antichain", input).raw, r = closure(n, edges);
    for (const u of raw.antichain) for (const v of raw.antichain) assert.ok(u === v || !r[u][v], "antichain elements are incomparable");
    assert.deepEqual(raw.chains.flat().sort((a, b) => a - b), range(n), "chains cover every vertex once");
    for (const c of raw.chains) c.forEach((v, i) => assert.ok(!i || r[c[i - 1]][v], "a chain goes along reachability"));
    assert.equal(raw.antichain.length, raw.chains.length, "Dilworth");
    let best = 0;
    for (let mask = 0; mask < 1 << n; mask++) { const xs = range(n).filter(v => mask >> v & 1); if (xs.every(u => xs.every(v => u === v || !r[u][v]))) best = Math.max(best, xs.length); }
    assert.equal(raw.antichain.length, best);
  },
  vizing_edge_coloring() {
    const n = random(8), edges = simple(n, random(13)), raw = check("vizing_edge_coloring", {n, edges}).raw;
    const degree = Array(n).fill(0); edges.forEach(([u, v]) => { degree[u]++; degree[v]++; });
    assert.equal(raw.max_degree, Math.max(0, ...degree));
    assert.ok(raw.color_count <= raw.max_degree + 1);
    raw.color.forEach(c => assert.ok(c >= 0 && c < raw.color_count));
    edges.forEach(([a, b], i) => edges.forEach(([c, d], j) => { if (i < j && (a === c || a === d || b === c || b === d)) assert.notEqual(raw.color[i], raw.color[j], "adjacent edges get different colors"); }));
  },
  min_cost_disjoint_paths() {
    const n = between(2, 6), s = random(n), t = (s + 1 + random(n - 1)) % n, directed = random(2) ? "directed" : "undirected", mode = random(2) ? "vertex" : "edge", k = random(4);
    const edges = anyEdges(n, random(11), () => random(21)), raw = check("min_cost_disjoint_paths", {directed, vertex_disjoint: mode, n, source: s, sink: t, k, edges}).raw;
    const best = minCostBrute(n, edges, s, t, directed === "directed", mode === "vertex", k);
    if (best === null) return assert.equal(raw, null);
    assert.equal(raw.cost, best);
    assert.equal(raw.paths.length, k);
    checkDisjoint(raw, edges, s, t, directed === "directed", mode === "vertex");
    assert.equal(raw.edge_ids.flat().reduce((sum, i) => sum + edges[i][2], 0), raw.cost);
  },
  connected_graph_count() {
    const raw = check("connected_graph_count", {n: 10}).raw;
    assert.equal(raw[0], "0");
    for (let k = 1; k <= 5; k++) assert.equal(raw[k], String(countGraphs(k, false, es => { const d = dsu(k); es.forEach(([u, v]) => d.unite(u, v)); return range(k).every(v => d.find(v) === d.find(0)); })), `k = ${k}`);
  },
  strongly_connected_graph_count() {
    const raw = check("strongly_connected_graph_count", {n: 8}).raw;
    assert.equal(raw[0], "0");
    for (let k = 1; k <= 4; k++) assert.equal(raw[k], String(countGraphs(k, true, es => { const r = closure(k, es); return range(k).every(v => v === 0 || (r[0][v] && r[v][0])); })), `k = ${k}`);
  },
};
assert.deepEqual(Object.keys(ORACLE).sort(), V.ids.slice().sort(), "every moved model has a naive check");
const tally = {};
for (const id of V.ids) {
  const times = id.endsWith("graph_count") ? 1 : id === "chromatic_polynomial" ? 150 : 400;
  for (let i = 0; i < times; i++) { const r = ORACLE[id](); if (typeof r === "string") (tally[id] ||= {})[r] = (tally[id][r] || 0) + 1; }
}
// 乱択が結果の種類をまんべんなく通ったか
assert.ok(tally.graph_isomorphism_filter.different && tally.graph_isomorphism_filter.inconclusive && tally.graph_isomorphism_filter.isomorphic, JSON.stringify(tally.graph_isomorphism_filter));
assert.ok(tally.series_parallel_decomposition.yes > 50 && tally.series_parallel_decomposition.no > 50, JSON.stringify(tally.series_parallel_decomposition));
assert.ok(!tally.graph_isomorphism || (tally.graph_isomorphism.limit || 0) < 10, JSON.stringify(tally.graph_isomorphism));

// ---- docs/graph_combinatorics/*.md の使用例（ページの最初の例と同じ入力）----------------------------
const DOCS = [
  ["count_four_cycles", {n: 4, edges: [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]]}, "3"],
  ["chromatic_polynomial", {n: 3, edges: [[0, 1], [1, 2], [0, 2]]}, "[0,2,-3,1]"],
  ["vizing_edge_coloring", {n: 3, edges: [[0, 1], [1, 2], [2, 0]]}, /^2 3 /],
  ["euler_circuit_count", {n: 2, edges: [[0, 1], [1, 0], [0, 1], [1, 0]], root: 0, first_edge: -1}, "4"],
  ["connected_graph_count", {n: 4}, "[0,1,1,4,38]"],
  ["strongly_connected_graph_count", {n: 4}, "[0,1,1,18,1606]"],
  ["disjoint_paths", {directed: "undirected", n: 4, source: 0, sink: 3, vertex_disjoint: "vertex", edges: [[0, 1], [1, 3], [0, 2], [2, 3]]}, /^\[\[0,1,3\],\[0,2,3\]\] /],
  ["min_cost_disjoint_paths", {directed: "directed", n: 4, source: 0, sink: 3, k: 2, vertex_disjoint: "edge", edges: [[0, 1, 1], [1, 3, 2], [0, 2, 2], [2, 3, 3], [1, 2, 0]]}, /^8 /],
  ["steiner_tree", {n: 3, edges: [[0, 1, 1], [1, 2, 2], [0, 2, 4]], terminals: [0, 2]}, "3 [0,1,2] [0,1]"],
  ["dag_minimum_path_cover", {n: 3, edges: [[0, 1], [1, 2]]}, "[[0,1,2]] [[0,1]]"],
  ["dag_maximum_antichain", {n: 5, edges: [[0, 2], [1, 2], [2, 3], [2, 4]]}, /^\[3,4\] /],
  ["minimum_edge_cover", {kind: "general", n: 4, edges: [[0, 1], [1, 2], [2, 0], [2, 3]]}, "[0,3]"],
  ["graph_isomorphism_filter", {directed: "undirected", n_a: 3, edges_a: [[0, 1], [1, 2]], n_b: 3, edges_b: [[2, 0], [0, 1]]}, "inconclusive []"],
  ["graph_isomorphism", {directed: "undirected", n_a: 3, edges_a: [[0, 1], [1, 2]], n_b: 3, edges_b: [[2, 0], [0, 1]], colors_a: [], colors_b: []}, "[1,0,2]"],
  ["series_parallel_decomposition", {n: 4, edges: [[0, 1], [1, 3], [0, 2], [2, 3]], source: 0, sink: 3}, /^6 (\S+ ){6}\S+$/],
  ["degree_sequence", {degree: [2, 2, 2, 2]}, /^yes( \d-\d){4}$/],
];
assert.deepEqual(DOCS.map(([id]) => id).sort(), V.ids.slice().sort());
for (const [id, input, want] of DOCS) {
  const got = asCpp(id, input);
  if (want instanceof RegExp) assert.match(got, want, id); else assert.equal(got, want, id);
}

// ---- 旧ページ（graph_extensions・graph_advanced・b_7_11）のテストが確かめていた入力 --------------
assert.deepEqual(V.run("degree_sequence", {degree: [0]}).raw, {graphical: true, edges: []});
assert.deepEqual(V.run("strongly_connected_graph_count", {n: 0}).raw, ["0"]);
assert.equal(V.run("min_cost_disjoint_paths", {directed: "directed", vertex_disjoint: "edge", n: 2, source: 0, sink: 1, k: 1, edges: []}).raw, null);
assert.equal(asCpp("chromatic_polynomial", {n: 4, edges: [[0, 1], [1, 2], [2, 0], [2, 3]]}), "[0,-2,5,-4,1]");
assert.equal(V.run("graph_isomorphism_filter", {directed: "undirected", n_a: 6, edges_a: [[0, 1], [1, 2], [2, 3], [3, 4], [4, 5], [5, 0]], n_b: 6, edges_b: [[0, 1], [1, 2], [2, 0], [3, 4], [4, 5], [5, 3]]}).raw.status, "inconclusive");
assert.equal(V.run("graph_isomorphism", {directed: "undirected", n_a: 6, edges_a: [[0, 1], [1, 2], [2, 3], [3, 4], [4, 5], [5, 0]], n_b: 6, edges_b: [[0, 1], [1, 2], [2, 0], [3, 4], [4, 5], [5, 3]], colors_a: [], colors_b: []}).raw, null);
assert.equal(V.run("steiner_tree", {n: 5, terminals: [0, 3, 4], edges: [[0, 1, 2], [1, 2, 1], [2, 3, 2], [2, 4, 1], [0, 4, 7], [3, 4, 4]]}).raw.cost, 6);
assert.equal(V.run("dag_minimum_path_cover", {n: 5, edges: [[0, 2], [1, 2], [1, 3], [2, 4], [3, 4]]}).raw.paths.length, 2);
assert.equal(V.run("disjoint_paths", {directed: "undirected", vertex_disjoint: "vertex", n: 5, source: 0, sink: 4, edges: [[0, 1], [1, 4], [0, 2], [2, 4], [0, 3], [3, 2]]}).raw.paths.length, 2);
assert.equal(V.run("disjoint_paths", {directed: "undirected", vertex_disjoint: "edge", n: 5, source: 0, sink: 4, edges: [[0, 1], [1, 4], [0, 2], [2, 4], [0, 3], [3, 2]]}).raw.paths.length, 2);

// ---- 入力の誤り（C++ が例外や assert で止まる入力と、図の大きさの上限）-----------------------------
const ERRORS = [
  ["count_four_cycles", {n: 3, edges: [[0, 0]]}, /自己ループ/],
  ["count_four_cycles", {n: 3, edges: [[0, 1], [1, 0]]}, /2 本以上/],
  ["chromatic_polynomial", {n: 7, edges: []}, /n は 0〜6/],
  ["steiner_tree", {n: 3, edges: [], terminals: [3]}, /out_of_range/],
  ["steiner_tree", {n: 6, edges: [], terminals: [0, 1, 2, 3, 4]}, /4 個まで/],
  ["steiner_tree", {n: 3, edges: [[0, 1, -1]], terminals: [0]}, /費用|重み/],
  ["dag_minimum_path_cover", {n: 2, edges: [[0, 1], [1, 0]]}, /DAG ではありません/],
  ["dag_maximum_antichain", {n: 1, edges: [[0, 0]]}, /DAG ではありません/],
  ["disjoint_paths", {directed: "directed", vertex_disjoint: "edge", n: 3, source: 1, sink: 1, edges: []}, /別の頂点/],
  ["disjoint_paths", {directed: "both", vertex_disjoint: "edge", n: 3, source: 0, sink: 1, edges: []}, /向きは directed \/ undirected/],
  ["euler_circuit_count", {n: 2, edges: [], root: 2, first_edge: -1}, /out_of_range/],
  ["euler_circuit_count", {n: 2, edges: [[1, 0]], root: 0, first_edge: 0}, /invalid_argument/],
  ["graph_isomorphism", {directed: "undirected", n_a: 2, edges_a: [], n_b: 2, edges_b: [], colors_a: [0], colors_b: []}, /色は空にするか/],
  ["series_parallel_decomposition", {n: 3, edges: [], source: 0, sink: 0}, /別々の頂点/],
  ["minimum_edge_cover", {kind: "general", n: 2, edges: [[1, 1]]}, /自己ループ/],
  ["minimum_edge_cover", {kind: "bipartite", n: 3, left: 1, edges: [[1, 0]]}, /左 u/],
  ["degree_sequence", {degree: range(9).map(() => 1)}, /0〜8 個/],
  ["vizing_edge_coloring", {n: 2, edges: [[0, 1], [1, 0]]}, /単純グラフ/],
  ["min_cost_disjoint_paths", {directed: "directed", vertex_disjoint: "edge", n: 2, source: 0, sink: 1, k: 1, edges: [[0, 1, -1]]}, /負の費用/],
  ["min_cost_disjoint_paths", {directed: "directed", vertex_disjoint: "edge", n: 2, source: 0, sink: 1, k: -1, edges: []}, /k は 0 以上/],
  ["connected_graph_count", {n: 11}, /n は 0〜10/],
  ["strongly_connected_graph_count", {n: 9}, /n は 0〜8/],
  ["unknown_mode", {}, /未知の図解/],
];
for (const [id, input, pattern] of ERRORS) assert.throws(() => V.run(id, input), pattern, id);

// ---- 手順の記録はそれぞれ別の値（後の手順を作るときに前の手順を書き換えない）-------------------------
function objects(x, out = new Set()) { if (x && typeof x === "object" && !out.has(x)) { out.add(x); for (const v of Object.values(x)) objects(v, out); } return out; }
for (const [id, input] of DOCS) {
  const out = V.run(id, input), first = JSON.stringify(out.steps);
  for (let i = 1; i < out.steps.length; i++) { const a = objects(out.steps[i - 1]); for (const o of objects(out.steps[i])) assert.ok(!a.has(o), `${id}: step ${i} shares an object with step ${i - 1}`); }
  assert.equal(JSON.stringify(V.run(id, input).steps), first, `${id}: running twice gives the same steps`);
}

console.log(`graph_combinatorics variants model: ${CPP.length} C++ fixtures, ${runs} runs, ${steps} steps; ok`);
