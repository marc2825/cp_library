"use strict";
// DP・最適化（dp_optimization）ページの図解のうち、移してきた 30 件（variants_model.js 19 件・convex_model.js 5 件・search_model.js 6 件）と、
// 元からある model.js 12 件の検査。
// 1. C++ の記録（FIXTURES）：dp_optimization/*.hpp・data_structure/ConvexHullTrick.hpp・set_function/*.hpp を compile して同じ入力で動かした出力と、
//    JS のモデルの結果が一致する（C++ が例外を投げる入力では JS も例外にする）。長方形の同点は C++ と同じ長方形を選ぶ。
// 2. 総当たりの答え（ORACLES）：ランダムな入力で、定義どおりに数えた値と一致する
// 3. 手順の形（check）、docs の使用例、誤った入力、手順の複製の独立
const assert = require("node:assert/strict");
const V = require("../../visualizations/dp_optimization/variants_model.js");
const C = require("../../visualizations/dp_optimization/convex_model.js");
const S = require("../../visualizations/dp_optimization/search_model.js");
const Core = require("../../visualizations/dp_optimization/model.js");
let seed = 20261206;
const random = k => { seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0; return (seed >>> 8) % k; };
const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
const run = id => input => (C.MODES.includes(id) ? C : S.MODES.includes(id) ? S : V).run(id, input);

// ---- 手順の形 ---------------------------------------------------------------------------
let checkedSteps = 0;
function check(id, input, res) {
  assert.ok(res.steps.length >= 1, `${id}: 手順がない`);
  const opCount = (input.ops || []).length;
  let last = -1;
  res.steps.forEach((step, i) => {
    assert.ok(typeof step.title === "string" && step.title.length, `${id}: 題がない`);
    assert.equal(typeof step.detail, "string");
    assert.ok(Number.isInteger(step.op) && step.op >= -1 && step.op <= Math.max(0, opCount - 1), `${id}: op ${step.op}`);
    assert.ok(step.op >= last, `${id}: op が戻った`);
    if (!i && res.steps.length > 1) assert.equal(step.op, -1, `${id}: 最初の手順は初期状態（op −1）`);
    last = step.op;
    assert.equal(typeof step.state, "object");
    assert.ok(step.panels.some(p => p.place !== "details"), `${id}: 図のない手順 ${i}`);
    for (const panel of step.panels) {
      assert.ok(typeof panel.title === "string" && panel.title.length);
      if (panel.graph) {
        const g = panel.graph;
        assert.ok(Number.isInteger(g.n) && g.n >= 0);
        for (const e of g.edges) assert.ok(e[0] >= 0 && e[0] < g.n && e[1] >= 0 && e[1] < g.n, `${id}: 辺の端点 ${e}`);
        for (const key of ["labels", "sub", "top", "classes"]) if (g[key]) assert.equal(g[key].length, g.n, `${id}: ${key} の長さ`);
        for (const v of g.active || []) assert.ok(v >= 0 && v < g.n, `${id}: active ${v}`);
        for (const e of g.activeEdges || []) assert.ok(e >= 0 && e < g.edges.length, `${id}: activeEdges ${e}`);
      } else if (panel.strip) {
        assert.ok(Array.isArray(panel.strip));
        if (panel.labels) assert.equal(panel.labels.length, panel.strip.length, `${id}: strip の labels`);
      } else if (panel.grid) {
        const width = panel.grid.length ? panel.grid[0].length : (panel.colLabels || []).length;
        for (const row of panel.grid) assert.equal(row.length, width, `${id}: grid の行の長さ`);
        if (panel.rowLabels) assert.equal(panel.rowLabels.length, panel.grid.length, `${id}: rowLabels`);
        if (panel.colLabels) assert.equal(panel.colLabels.length, width, `${id}: colLabels`);
        for (const [r, c] of panel.hot || []) assert.ok(r >= 0 && r < panel.grid.length && c >= 0 && c < width, `${id}: grid の hot`);
      } else if (panel.levels) {
        const {cols, rows} = panel.levels;
        for (const row of rows) for (const cell of row) assert.ok(cell.start >= 0 && cell.span >= 1 && cell.start + cell.span <= cols, `${id}: levels の範囲`);
      } else {
        assert.ok(Array.isArray(panel.columns) && Array.isArray(panel.rows), `${id}: 表の形`);
        for (const row of panel.rows) assert.equal(row.length, panel.columns.length, `${id}: 表の列の数`);
        for (const r of panel.hot || []) assert.ok(r >= 0 && r < panel.rows.length, `${id}: 表の hot`);
      }
    }
  });
  checkedSteps += res.steps.length;
  return res;
}

// ---- C++ の記録 -------------------------------------------------------------------------
// 結果の取り出し方（C++ の出力と同じ形にする）
const json = s => (s === "nullopt" || s === "なし" ? null : JSON.parse(String(s).replace(/ /g, "")));
const search = r => (r.raw === null ? null : {cost: r.raw.cost, states: r.raw.states, actions: r.raw.actions, expanded: r.raw.expanded});
const answers = r => Object.values(r.answers).map(String);
const EXTRACT = {
  bit_parallel_lcs: r => r.raw.length,
  myers_edit_distance: r => r.raw.distance,
  optimal_solution_count: (r, input) => (input.kind === "knapsack" ? {value: r.raw.value, count: r.raw.count} : [r.raw.length, r.raw.count]),
  knapsack_reconstruction: (r, input) => (input.kind === "subset" ? (r.raw.ids === undefined ? null : r.raw.ids) : {best_value: r.result.best_value, best_weight: r.result.best_weight, counts: json(r.result.counts)}),
  small_weight_knapsack: r => String(r.raw.best),
  branch_bound_knapsack: r => ({value: r.raw.value, weight: r.raw.weight, items: r.raw.items, visited: r.raw.visited}),
  knuth_optimization: r => ({value: r.raw.value, order: r.raw.order}),
  monotone_minima: r => r.raw.answer, smawk: r => r.raw.answer, larsch: r => r.raw.answers,
  monge_shortest_path: r => ({distance: r.raw.distance, parent: r.raw.parent, path: r.raw.path}),
  monge_shortest_path_k_edges: r => (r.raw === null || r.raw.cost === undefined ? null : {cost: r.raw.cost, vertices: r.raw.vertices}),
  monge_matrix_product: r => ({value: r.raw.value, argmin: r.raw.argmin}),
  min_plus_convolution: r => r.raw,
  aliens_trick: r => (r.raw === null ? null : {value: r.raw.value, penalty: r.raw.penalty, relaxed: r.result.relaxed}),
  divide_conquer_dp: r => ({value: r.raw.value, parts: r.raw.parts}),
  dynamic_finite_state_dp: answers, online_offline_dp: r => r.raw, four_russians: r => r.raw,
  convex_hull_trick_dp: r => r.raw, li_chao_dp: r => r.raw, li_chao_tree: answers, slope_trick: answers, weighted_slope_trick: answers,
  a_star: search, ida_star: search, bidirectional_search: search,
  frontier_dp: r => String(r.raw),
  exact_cover: (r, input) => ({count: r.raw.count, solve: (() => { const s = run("exact_cover")({...input, task: "solve"}).raw.solutions; return s.length ? s[0] : null; })()}),
  sat_solver: r => (Array.isArray(r.raw) ? r.raw.map(b => (b ? 1 : 0)) : null),
};
// model.js（12 件）は最後の場面から取り出す
const lastFrame = input => { const r = Core.run(input); return r.frames[r.frames.length - 1]; };
const CORE = {
  lis: f => ({length: f.result, indices: f.selected, ending: f.ending}),
  lcs: f => ({length: f.result, matches: f.matches}),
  edit: f => ({distance: f.result, steps: f.operations.map(s => [s.kind, s.i, s.j])}),
  "zero-one": f => ({best: f.result, dp: f.dp}), unbounded: f => ({best: f.result, dp: f.dp}), bounded: f => ({best: f.result, dp: f.dp}),
  bitset: f => f.bits.map((b, s) => (b ? s : -1)).filter(s => s >= 0),
  interval: f => ({value: f.result, merges: f.merges || []}),
  digit: f => f.result,
  subset: (f, input) => (input.kind === "tsp" ? {exists: f.result === "なし" ? 0 : 1, cost: f.result === "なし" ? 0 : f.result, vertices: f.route} : input.kind === "submasks" ? f.submasks : f.values),
  rectangle: f => ({area: f.best.area, left: f.best.left, right: f.best.right, height: f.best.height}),
  grid: f => ({area: f.best.area, top: f.best.top, left: f.best.left, bottom: f.best.bottom, right: f.best.right}),
};
// [図解, 入力, C++ の出力]（"error" は C++ が例外を投げた入力）
const FIXTURES = [
  ["bit_parallel_lcs", {"a":"aabbba","b":"ababba"}, 5],
  ["bit_parallel_lcs", {"a":"cbab","b":""}, 0],
  ["bit_parallel_lcs", {"a":"aaa","b":"cbacca"}, 2],
  ["bit_parallel_lcs", {"a":"ccba","b":"aaaa"}, 1],
  ["myers_edit_distance", {"a":"aabbba","b":"ababba"}, 2],
  ["myers_edit_distance", {"a":"cbab","b":""}, 4],
  ["myers_edit_distance", {"a":"baab","b":"aaaaa"}, 3],
  ["myers_edit_distance", {"a":"ba","b":"aaaaaaa"}, 6],
  ["optimal_solution_count", {"kind":"lis","values":[4,-2,3,2,-1],"strict":"non_strict"}, [2,3]],
  ["optimal_solution_count", {"kind":"lis","values":[0,-1],"strict":"non_strict"}, [1,2]],
  ["optimal_solution_count", {"kind":"lis","values":[-2,2,4,3],"strict":"strict"}, [3,2]],
  ["optimal_solution_count", {"kind":"lis","values":[-1,-2,-1],"strict":"strict"}, [2,1]],
  ["optimal_solution_count", {"kind":"lcs","a":"aabbba","b":"ababba"}, [5,5]],
  ["optimal_solution_count", {"kind":"lcs","a":"cbab","b":""}, [0,1]],
  ["optimal_solution_count", {"kind":"lcs","a":"aaa","b":"cbacca"}, [2,3]],
  ["optimal_solution_count", {"kind":"lcs","a":"baab","b":"aaaaa"}, [2,10]],
  ["optimal_solution_count", {"kind":"knapsack","capacity":10,"items":[[4,10]]}, {"value":10,"count":1}],
  ["optimal_solution_count", {"kind":"knapsack","capacity":11,"items":[[4,10],[2,3],[3,-2],[3,3],[5,10]]}, {"value":23,"count":1}],
  ["optimal_solution_count", {"kind":"knapsack","capacity":5,"items":[[-1,8],[5,1]]}, "error"],
  ["optimal_solution_count", {"kind":"knapsack","capacity":2,"items":[[2,0],[2,8],[0,11],[6,10]]}, {"value":19,"count":1}],
  ["knapsack_reconstruction", {"kind":"zero_one","capacity":10,"items":[[4,10]]}, {"best_value":10,"best_weight":4,"counts":[1]}],
  ["knapsack_reconstruction", {"kind":"zero_one","capacity":11,"items":[[4,10],[2,3],[3,-2],[3,3],[5,10]]}, {"best_value":23,"best_weight":11,"counts":[1,1,0,0,1]}],
  ["knapsack_reconstruction", {"kind":"zero_one","capacity":5,"items":[[-1,8],[5,1]]}, "error"],
  ["knapsack_reconstruction", {"kind":"zero_one","capacity":2,"items":[[2,0],[2,8],[0,11],[6,10]]}, {"best_value":19,"best_weight":2,"counts":[0,1,1,0]}],
  ["knapsack_reconstruction", {"kind":"unbounded","capacity":10,"items":[[1,3],[6,-3]]}, {"best_value":30,"best_weight":10,"counts":[10,0]}],
  ["knapsack_reconstruction", {"kind":"unbounded","capacity":11,"items":[[6,10],[3,8],[1,-1],[1,11]]}, {"best_value":121,"best_weight":11,"counts":[0,0,0,11]}],
  ["knapsack_reconstruction", {"kind":"unbounded","capacity":5,"items":[]}, {"best_value":0,"best_weight":0,"counts":[]}],
  ["knapsack_reconstruction", {"kind":"unbounded","capacity":2,"items":[[1,7]]}, {"best_value":14,"best_weight":2,"counts":[2]}],
  ["knapsack_reconstruction", {"kind":"bounded","capacity":10,"items":[]}, {"best_value":0,"best_weight":0,"counts":[]}],
  ["knapsack_reconstruction", {"kind":"bounded","capacity":11,"items":[[3,1,0],[3,-3,3]]}, {"best_value":0,"best_weight":0,"counts":[0,0]}],
  ["knapsack_reconstruction", {"kind":"bounded","capacity":2,"items":[[4,10,3],[3,4,0],[3,5,2]]}, {"best_value":0,"best_weight":0,"counts":[0,0,0]}],
  ["knapsack_reconstruction", {"kind":"bounded","capacity":9,"items":[[-1,9,2]]}, "error"],
  ["knapsack_reconstruction", {"kind":"subset","capacity":6,"weights":[],"target":10}, null],
  ["knapsack_reconstruction", {"kind":"subset","capacity":12,"weights":[],"target":0}, []],
  ["knapsack_reconstruction", {"kind":"subset","capacity":8,"weights":[11,-1,0,7,11],"target":10}, "error"],
  ["knapsack_reconstruction", {"kind":"subset","capacity":23,"weights":[11,1,2,5,8],"target":2}, [2]],
  ["small_weight_knapsack", {"capacity":10,"items":[[4,10]]}, "10"],
  ["small_weight_knapsack", {"capacity":11,"items":[[4,10],[2,3],[3,-2],[3,3],[5,10]]}, "23"],
  ["small_weight_knapsack", {"capacity":5,"items":[[-1,8],[5,1]]}, "error"],
  ["small_weight_knapsack", {"capacity":2,"items":[[2,0],[2,8],[0,11],[6,10]]}, "19"],
  ["branch_bound_knapsack", {"capacity":10,"items":[[4,10]]}, {"value":10,"weight":4,"items":[0],"visited":3}],
  ["branch_bound_knapsack", {"capacity":11,"items":[[4,10],[2,3],[3,-2],[3,3],[5,10]]}, {"value":23,"weight":11,"items":[0,1,4],"visited":7}],
  ["branch_bound_knapsack", {"capacity":5,"items":[[-1,8],[5,1]]}, "error"],
  ["branch_bound_knapsack", {"capacity":2,"items":[[2,0],[2,8],[0,11],[6,10]]}, {"value":19,"weight":2,"items":[1,2],"visited":3}],
  ["knuth_optimization", {"a":[20,6,12,19]}, {"value":112,"order":[[1,2,3],[1,3,4],[0,1,4]]}],
  ["knuth_optimization", {"a":[14,27]}, {"value":41,"order":[[0,1,2]]}],
  ["knuth_optimization", {"a":[]}, {"value":0,"order":[]}],
  ["knuth_optimization", {"a":[28,14,16,19,10,13,9]}, {"value":299,"order":[[1,2,3],[0,1,3],[3,4,5],[5,6,7],[3,5,7],[0,3,7]]}],
  ["monotone_minima", {"matrix":[[2,0,-4,1,4],[7,3,-2,3,4]]}, [2,2]],
  ["monotone_minima", {"matrix":[[0,-6,-4,5,5]]}, [1]],
  ["monotone_minima", {"matrix":[[-3,-6],[-4,-2],[2,-1],[-2,3],[-2,1]]}, [0,0,1,1,1]],
  ["monotone_minima", {"matrix":[[0,4,0,5,4],[-2,-5,2,-1,2],[0,-5,3,4,-2]]}, [0,1,1]],
  ["smawk", {"matrix":[[2,0,-4,1,4],[7,3,-2,3,4]]}, [2,2]],
  ["smawk", {"matrix":[[0,-6,-4,5,5]]}, [1]],
  ["smawk", {"matrix":[[-3,-6],[-4,-2],[2,-1],[-2,3],[-2,1]]}, [1,1,1,1,1]],
  ["smawk", {"matrix":[[0,4,0,5,4],[-2,-5,2,-1,2],[0,-5,3,4,-2]]}, [0,1,1]],
  ["larsch", {"matrix":[[10,null,null,null,null],[4,0,null,null,null],[12,8,4,null,null],[8,2,-2,3,null],[17,10,4,9,7]]}, [0,1,2,2,2]],
  ["larsch", {"matrix":[]}, []],
  ["larsch", {"matrix":[[-8,null,null,null,null,null],[-1,3,null,null,null,null],[-7,-3,-2,null,null,null],[2,4,5,-3,null,null],[2,4,3,-5,-1,null],[-1,1,0,-10,-6,-3]]}, [0,0,0,3,3,3]],
  ["larsch", {"matrix":[[-3]]}, [0]],
  ["monge_shortest_path", {"x":[-10,-10,0,1,8],"w":[3,2,4,3,6]}, {"distance":[0,2,104,108,163],"parent":[0,0,0,2,3],"path":[0,2,3,4]}],
  ["monge_shortest_path", {"x":[5],"w":[8]}, {"distance":[0],"parent":[0],"path":[0]}],
  ["monge_shortest_path", {"x":[-8,-5,-2,1,3,9,10,10],"w":[6,0,0,7,6,7,5,0]}, {"distance":[0,9,18,34,44,87,93,88],"parent":[0,0,1,2,3,4,5,5],"path":[0,1,2,3,4,5,7]}],
  ["monge_shortest_path", {"x":[-10,-5,5,8],"w":[1,8,0,1]}, {"distance":[0,33,133,143],"parent":[0,0,1,2],"path":[0,1,2,3]}],
  ["monge_shortest_path_k_edges", {"x":[-10,-10,0,1,8],"w":[3,2,4,3,6],"k":0}, null],
  ["monge_shortest_path_k_edges", {"x":[-8,-5,-2,1,3,9,10,10],"w":[6,0,0,7,6,7,5,0],"k":4}, {"cost":98,"vertices":[0,1,2,4,7]}],
  ["monge_shortest_path_k_edges", {"x":[-10,-5,5,8],"w":[1,8,0,1],"k":3}, {"cost":143,"vertices":[0,1,2,3]}],
  ["monge_shortest_path_k_edges", {"x":[-8],"w":[9],"k":0}, {"cost":0,"vertices":[0]}],
  ["monge_matrix_product", {"a":[[-4,-3,1,2],[-4,5,5,-6],[5,4,-4,-6],[-6,4,6,5]],"b":[[-3],[-3],[-2],[-4]]}, {"value":[[-7],[-10],[-10],[-9]],"argmin":[[0],[3],[3],[0]]}],
  ["monge_matrix_product", {"a":[[0,3,6],[1,0,6]],"b":[[2,-3,-3,6],[-4,3,-6,3],[1,0,5,4]]}, {"value":[[-1,6,-3,6],[-4,3,-6,3]],"argmin":[[1,1,1,1],[1,1,1,1]]}],
  ["monge_matrix_product", {"a":[[-5,-3],[1,-6],[-6,6]],"b":[[-5,-3],[1,-1]]}, {"value":[[-10,-8],[-5,-7],[-11,-9]],"argmin":[[0,0],[1,1],[0,0]]}],
  ["monge_matrix_product", {"a":[],"b":[[3],[1],[1],[5]]}, {"value":[],"argmin":[]}],
  ["min_plus_convolution", {"kind":"arbitrary_convex","a":[-5,-4,8,9,8,5],"b":[1,-5,3,3,-9,9]}, [-4,-10,-9,-1,-1,-13,-1,0,-1,-4,14]],
  ["min_plus_convolution", {"kind":"max_plus_concave_concave","a":[-4,-1,-5],"b":[2,-1]}, [-2,1,-2,-6]],
  ["min_plus_convolution", {"kind":"concave_concave","a":[-1,3,-1],"b":[3,0]}, [2,-1,2,-1]],
  ["min_plus_convolution", {"kind":"max_plus_concave_concave","a":[-2,2,5,5,4,0],"b":[3,6,6,6,3,-1]}, [1,5,8,11,11,11,11,10,7,3,-1]],
  ["aliens_trick", {"f":[-13,4,18,15,4,2,18,13,-20],"k":9,"low":2,"high":8}, null],
  ["aliens_trick", {"f":[-13,8],"k":6,"low":-5,"high":-9}, "error"],
  ["aliens_trick", {"f":[-3,-19,19,-15,-13],"k":0,"low":-10,"high":25}, {"value":-3,"penalty":25,"relaxed":"-3（count 0）"}],
  ["aliens_trick", {"f":[13,-1,-3],"k":2,"low":-20,"high":9}, {"value":-3,"penalty":2,"relaxed":"1（count 2）"}],
  ["divide_conquer_dp", {"a":[17,2,14,17,1,19],"groups":1}, {"value":4900,"parts":[[0,6]]}],
  ["divide_conquer_dp", {"a":[],"groups":2}, {"value":null,"parts":null}],
  ["divide_conquer_dp", {"a":[3,18,14,2,3,7,20],"groups":2}, {"value":2249,"parts":[[0,3],[3,7]]}],
  ["divide_conquer_dp", {"a":[16,2,20],"groups":1}, {"value":1444,"parts":[[0,3]]}],
  ["dynamic_finite_state_dp", {"states":2,"transitions":["4 1 / -2 -2","6 - / - -1","-2 - / 4 -3","6 7 / 1 2","6 - / 0 7","-3 0 / 4 7"],"ops":[["set",5,"7 3 / - 0"],["all_product"]]}, ["6 2 / 3 -1"]],
  ["dynamic_finite_state_dp", {"states":3,"transitions":["7 - - / 4 -3 0 / 4 - 1","- 3 - / -3 - 1 / -1 7 3","7 0 - / 1 3 6 / 2 - 2","3 5 0 / - 1 2 / 2 -3 -","5 -1 1 / 0 2 - / -2 - 5"],"ops":[["set",1,"2 3 -3 / 3 -3 6 / - 1 4"],["product",5,6],["set",4,"- -3 -3 / - 5 -3 / 2 - 1"],["restore",0,1,0,1]]}, "error"],
  ["dynamic_finite_state_dp", {"states":2,"transitions":["-1 -1 / -1 -2","0 - / - -","-2 - / 7 6","-1 6 / - -","5 - / - 7","0 2 / 1 3"],"ops":[]}, []],
  ["dynamic_finite_state_dp", {"states":2,"transitions":["- - / 5 1"],"ops":[["all_product"]]}, ["- - / 5 1"]],
  ["online_offline_dp", {"initial":[67,78,17],"kernel":[10,34]}, [67,2356,80121]],
  ["online_offline_dp", {"initial":[97],"kernel":[85,68,58]}, [97]],
  ["online_offline_dp", {"initial":[37,8,82,97,84,57,69],"kernel":[]}, [37,8,82,97,84,57,69]],
  ["online_offline_dp", {"initial":[52,51],"kernel":[38,83]}, [52,4367]],
  ["four_russians", {"a":["10","00","00","00","00","00"],"b":["10","11"],"block_bits":5}, [[1,0],[0,0],[0,0],[0,0],[0,0],[0,0]]],
  ["four_russians", {"a":["0101","0011","0001","1010","1001","1110"],"b":["0110","1011","0010","1010"],"block_bits":11}, [[1,0,1,1],[1,0,1,0],[1,0,1,0],[0,1,1,0],[1,1,1,0],[1,1,1,1]]],
  ["four_russians", {"a":[],"b":["011","001","101","101","000","100"],"block_bits":5}, []],
  ["four_russians", {"a":["0001","1010"],"b":["0001000","0110011","0001001","1101101"],"block_bits":10}, [[1,1,0,1,1,0,1],[0,0,0,1,0,0,1]]],
  ["convex_hull_trick_dp", {"h":[24,10,41,28,25,40,5],"c":11}, [0,207,300,27,12,182,243]],
  ["convex_hull_trick_dp", {"h":[32,42,35,22,25,8],"c":15}, [0,115,24,115,64,326]],
  ["convex_hull_trick_dp", {"h":[18,22,44,13,45],"c":78}, [0,94,656,103,701]],
  ["convex_hull_trick_dp", {"h":[43,43,31,48,29,17,6],"c":87}, [0,87,231,112,283,514,722]],
  ["li_chao_dp", {"h":[24,10,41,28,25,40,5],"c":11}, [0,207,300,27,12,182,243]],
  ["li_chao_dp", {"h":[32,42,35,22,25,8],"c":15}, [0,115,24,115,64,326]],
  ["li_chao_dp", {"h":[18,22,44,13,45],"c":78}, [0,94,656,103,701]],
  ["li_chao_dp", {"h":[43,43,31,48,29,17,6],"c":87}, [0,87,231,112,283,514,722]],
  ["li_chao_tree", {"xs":[-13,19,3],"ops":[]}, []],
  ["li_chao_tree", {"xs":[14,15,16],"ops":[["add_line",1,4],["add_segment",-7,6,5,-20],["query",15],["add_line",0,19],["query",16],["query",16]]}, ["19","19","19"]],
  ["li_chao_tree", {"xs":[-5,16,7,3],"ops":[["add_segment",13,14,-9,8],["query",-5],["query",11],["add_segment",-6,4,-3,13],["add_line",10,0],["query",16],["add_segment",-2,-3,10,19],["add_line",5,6]]}, "error"],
  ["li_chao_tree", {"xs":[-18,-12,20,15],"ops":[["query",-12],["add_segment",-1,14,-4,-17],["add_line",6,-12],["add_segment",10,18,3,13],["add_line",-9,19],["add_segment",17,27,-8,0],["query",20]]}, ["nullopt","-161"]],
  ["slope_trick", {"ops":[["add_constant",0],["argmin"]]}, ["[−∞, +∞]"]],
  ["slope_trick", {"ops":[["shift",-4,-2],["add_abs",4],["suffix_min"],["suffix_min"],["shift",3,9]]}, []],
  ["slope_trick", {"ops":[["add_abs",-2],["add_x_minus_a",1],["prefix_min"],["add_abs",10],["add_abs",2],["argmin"],["shift",-1,5],["add_abs",3],["shift",0,3],["add_a_minus_x",-6],["prefix_min"],["add_a_minus_x",2]]}, ["[2, 10]"]],
  ["slope_trick", {"ops":[["evaluate",-1],["add_constant",7],["minimum"],["add_x_minus_a",-10],["argmin"],["evaluate",10]]}, ["0","7","[−∞, -10]","27"]],
  ["weighted_slope_trick", {"ops":[["add_abs",5,3],["prefix_min"],["shift",5,11],["prefix_min"],["add_a_minus_x",-1,3],["evaluate",-1],["add_a_minus_x",4,0]]}, ["33"]],
  ["weighted_slope_trick", {"ops":[["reflect"],["add_constant",-4],["minimum"],["suffix_min"],["breakpoint_count"],["add_abs",-10,4],["suffix_min"],["evaluate",5],["add_a_minus_x",2,4],["argmin"],["suffix_min"],["reflect"]]}, ["-4","0","56","[-10, 2]"]],
  ["weighted_slope_trick", {"ops":[["suffix_min"],["prefix_min"],["suffix_min"],["argmin"],["add_a_minus_x",-9,0],["prefix_min"],["shift",0,5],["prefix_min"],["shift",2,6],["prefix_min"],["breakpoint_count"],["argmin"]]}, ["[−∞, +∞]","0","[−∞, +∞]"]],
  ["weighted_slope_trick", {"ops":[["add_x_minus_a",-5,1],["add_constant",-4],["suffix_min"],["add_x_minus_a",2,0],["add_constant",3],["add_x_minus_a",-7,2],["minimum"],["shift",5,5],["shift",2,0],["add_constant",8],["minimum"],["argmin"]]}, "error"],
  ["a_star", {"n":3,"edges":[[2,2,2],[1,2,6],[2,1,3],[2,1,4],[1,2,5],[2,1,5],[2,1,1]],"h":[0,0,1],"start":2,"goal":1}, {"cost":1,"states":[2,1],"actions":[6],"expanded":1}],
  ["a_star", {"n":7,"edges":[[6,1,0],[1,3,8],[6,1,2],[6,6,7],[3,6,8],[2,0,1],[0,2,3],[1,3,7],[0,1,0],[1,2,6],[3,0,6],[5,6,4]],"h":[0,0,0,2,7,0,1],"start":3,"goal":1}, {"cost":6,"states":[3,0,1],"actions":[10,8],"expanded":2}],
  ["a_star", {"n":4,"edges":[],"h":[9,2,0,8],"start":1,"goal":2}, null],
  ["a_star", {"n":7,"edges":[[4,1,7],[2,5,1],[4,5,2],[3,0,8],[5,4,6],[5,6,6],[6,5,8],[1,0,7]],"h":[0,6,5,2,3,6,16],"start":0,"goal":0}, {"cost":0,"states":[0],"actions":[],"expanded":0}],
  ["ida_star", {"n":3,"edges":[[2,2,2],[1,2,6],[2,1,3],[2,1,4],[1,2,5],[2,1,5],[2,1,1]],"h":[0,0,1],"start":2,"goal":1}, {"cost":1,"states":[2,1],"actions":[6],"expanded":1}],
  ["ida_star", {"n":7,"edges":[[6,1,0],[1,3,8],[6,1,2],[6,6,7],[3,6,8],[2,0,1],[0,2,3],[1,3,7],[0,1,0],[1,2,6],[3,0,6],[5,6,4]],"h":[0,0,0,2,7,0,1],"start":3,"goal":1}, {"cost":6,"states":[3,0,1],"actions":[10,8],"expanded":3}],
  ["ida_star", {"n":4,"edges":[],"h":[9,2,0,8],"start":1,"goal":2}, null],
  ["ida_star", {"n":7,"edges":[[4,1,7],[2,5,1],[4,5,2],[3,0,8],[5,4,6],[5,6,6],[6,5,8],[1,0,7]],"h":[0,6,5,2,3,6,16],"start":0,"goal":0}, {"cost":0,"states":[0],"actions":[],"expanded":0}],
  ["bidirectional_search", {"n":4,"edges":[[2,1],[2,3],[2,3],[3,2],[2,1],[3,3],[2,2],[1,2]],"start":3,"target":2}, {"cost":1,"states":[3,2],"actions":[3],"expanded":1}],
  ["bidirectional_search", {"n":8,"edges":[[3,4],[6,6],[2,4],[7,3],[6,3],[6,1]],"start":2,"target":6}, null],
  ["bidirectional_search", {"n":3,"edges":[[2,0],[2,1],[0,1],[2,2],[1,1],[1,2],[0,2],[2,1],[2,2],[1,1],[1,1],[0,1]],"start":0,"target":2}, {"cost":1,"states":[0,2],"actions":[6],"expanded":1}],
  ["bidirectional_search", {"n":8,"edges":[[5,4],[7,5],[2,0],[7,4],[1,4],[1,5],[4,4],[3,5]],"start":1,"target":4}, {"cost":1,"states":[1,4],"actions":[4],"expanded":1}],
  ["frontier_dp", {"n":4,"edges":[[2,0],[2,1],[1,2],[0,2],[3,0],[3,0],[0,1],[3,2],[1,0]],"kind":"degree","source":0,"target":1,"degrees":[1,1,1,0]}, "0"],
  ["frontier_dp", {"n":4,"edges":[[2,3],[1,2],[0,1],[2,1],[0,1],[3,1],[3,1],[0,1],[0,3]],"kind":"path","source":2,"target":3,"degrees":[0,1,2,1]}, "6"],
  ["frontier_dp", {"n":2,"edges":[[0,1],[0,1],[0,1],[0,1],[0,1],[1,0]],"kind":"cycle","source":0,"target":1,"degrees":[1,0]}, "15"],
  ["frontier_dp", {"n":4,"edges":[[2,3],[2,0],[3,1],[1,0]],"kind":"cycle","source":1,"target":0,"degrees":[0,2,1,2]}, "1"],
  ["exact_cover", {"primary":4,"secondary":0,"rows":[[0],[0],[0,4]]}, "error"],
  ["exact_cover", {"primary":6,"secondary":1,"rows":[[1],[1],[1],[1,4]]}, {"count":0,"solve":null}],
  ["exact_cover", {"primary":1,"secondary":0,"rows":[[0],[0],[0],[0]]}, {"count":4,"solve":[0]}],
  ["exact_cover", {"primary":2,"secondary":1,"rows":[[1,2],[1,0],[0,2],[1],[1,0,2],[0,2],[0,1],[1,0]]}, {"count":6,"solve":[1]}],
  ["sat_solver", {"variables":4,"clauses":[],"assumptions":[]}, [1,1,1,1]],
  ["sat_solver", {"variables":4,"clauses":[[3,4,2],[],[4,-4]],"assumptions":[4]}, null],
  ["sat_solver", {"variables":6,"clauses":[[-2,5,0],[2,1,-2],[-3,-4,2]],"assumptions":[3]}, "error"],
  ["sat_solver", {"variables":3,"clauses":[],"assumptions":[-2]}, [1,0,1]],
  ["lis", {"a":[],"strict":false,"decreasing":true}, {"length":0,"indices":[],"ending":[]}],
  ["lis", {"a":[3],"strict":false,"decreasing":true}, {"length":1,"indices":[0],"ending":[1]}],
  ["lis", {"a":[0,2,3],"strict":true,"decreasing":true}, {"length":1,"indices":[2],"ending":[1,1,1]}],
  ["lis", {"a":[0,-3],"strict":true,"decreasing":false}, {"length":1,"indices":[1],"ending":[1,1]}],
  ["lcs", {"a":"a","b":"acbbb"}, {"length":1,"matches":[[0,0]]}],
  ["lcs", {"a":"","b":"cb"}, {"length":0,"matches":[]}],
  ["lcs", {"a":"aaa","b":"babaaa"}, {"length":3,"matches":[[0,3],[1,4],[2,5]]}],
  ["lcs", {"a":"a","b":"aaaaa"}, {"length":1,"matches":[[0,4]]}],
  ["edit", {"a":"a","b":"acbbb"}, {"distance":4,"steps":[["Keep",0,0],["Insert",1,1],["Insert",1,2],["Insert",1,3],["Insert",1,4]]}],
  ["edit", {"a":"","b":"cb"}, {"distance":2,"steps":[["Insert",0,0],["Insert",0,1]]}],
  ["edit", {"a":"aaa","b":"babaaa"}, {"distance":3,"steps":[["Insert",0,0],["Insert",0,1],["Insert",0,2],["Keep",0,3],["Keep",1,4],["Keep",2,5]]}],
  ["edit", {"a":"c","b":"aaa"}, {"distance":3,"steps":[["Insert",0,0],["Insert",0,1],["Replace",0,2]]}],
  ["zero-one", {"items":[[4,12],[6,4],[0,-3],[1,8],[1,17]],"capacity":11}, {"best":37,"dp":[0,17,25,null,12,29,37,21,29,null,16,33]}],
  ["zero-one", {"items":[[5,12],[8,1],[5,4],[5,0],[3,-5]],"capacity":2}, {"best":0,"dp":[0,null,null]}],
  ["zero-one", {"items":[[3,5],[5,3],[4,5],[4,7]],"capacity":24}, {"best":20,"dp":[0,null,null,5,7,3,null,12,12,10,null,17,15,15,null,null,20,null,null,null,null,null,null,null,null]}],
  ["zero-one", {"items":[[7,-4],[5,9],[8,-1]],"capacity":20}, {"best":9,"dp":[0,null,null,null,null,9,null,-4,-1,null,null,null,5,8,null,-5,null,null,null,null,4]}],
  ["unbounded", {"items":[[5,-2],[5,3],[4,4],[7,17],[3,17]],"capacity":11}, {"best":51,"dp":[0,null,null,17,4,3,34,21,20,51,38,37]}],
  ["unbounded", {"items":[[4,3]],"capacity":2}, {"best":0,"dp":[0,null,null]}],
  ["unbounded", {"items":[[3,0],[2,16],[6,12]],"capacity":24}, {"best":192,"dp":[0,null,16,0,32,16,48,32,64,48,80,64,96,80,112,96,128,112,144,128,160,144,176,160,192]}],
  ["unbounded", {"items":[[4,11],[4,-5],[5,17],[5,12],[7,11],[8,12]],"capacity":20}, {"best":68,"dp":[0,null,null,null,11,17,null,11,22,28,34,22,33,39,45,51,44,50,56,62,68]}],
  ["bounded", {"items":[[5,18,2],[8,7,2],[1,3,0],[2,1,3],[3,-3,0]],"capacity":11}, {"best":36,"dp":[0,null,1,null,2,18,3,19,7,20,36,21]}],
  ["bounded", {"items":[[7,-1,2]],"capacity":2}, {"best":0,"dp":[0,null,null]}],
  ["bounded", {"items":[[6,8,2],[7,17,0]],"capacity":24}, {"best":16,"dp":[0,null,null,null,null,null,8,null,null,null,null,null,16,null,null,null,null,null,null,null,null,null,null,null,null]}],
  ["bounded", {"items":[[2,-4,2],[7,-3,3],[1,-3,1]],"capacity":20}, {"best":0,"dp":[0,-3,-4,-7,-8,-11,null,-3,-6,-7,-10,-11,-14,null,-6,-9,-10,-13,-14,-17,null]}],
  ["bitset", {"a":[77,18,30,74,32,55,43,76,8,50],"capacity":157}, [0,8,18,26,30,32,38,40,43,48,50,51,55,56,58,61,62,63,68,69,70,73,74,75,76,77,80,81,82,83,84,85,87,88,90,91,92,93,94,95,98,99,100,101,102,103,104,105,106,107,108,109,111,112,113,114,115,116,117,119,120,122,123,124,125,126,127,128,129,130,131,132,133,134,135,136,137,138,139,140,141,142,143,144,145,146,147,148,149,150,151,152,153,154,155,156,157]],
  ["bitset", {"a":[45,23,38,63,42,33,71,72],"capacity":172}, [0,23,33,38,42,45,56,61,63,65,68,71,72,75,78,80,83,86,87,94,95,96,98,101,103,104,105,106,108,109,110,113,114,116,117,119,120,124,125,127,128,131,132,133,134,135,136,137,138,139,140,141,142,143,146,147,148,149,150,151,152,154,155,157,158,159,161,164,165,166,167,168,169,170,172]],
  ["bitset", {"a":[],"capacity":90}, [0]],
  ["bitset", {"a":[16,61,1,66,4,67,35,38,14,58],"capacity":94}, [0,1,4,5,14,15,16,17,18,19,20,21,30,31,34,35,36,38,39,40,42,43,49,50,51,52,53,54,55,56,57,58,59,61,62,63,65,66,67,68,69,70,71,72,73,74,75,76,77,78,79,80,81,82,83,84,85,86,87,88,89,90,91,92,93,94]],
  ["interval", {"a":[19,17]}, {"value":36,"merges":[[0,1,2]]}],
  ["interval", {"a":[12,17,11,7,11,37]}, {"value":229,"merges":[[0,1,2],[3,4,5],[2,3,5],[0,2,5],[0,5,6]]}],
  ["interval", {"a":[6]}, {"value":0,"merges":[]}],
  ["interval", {"a":[12,38,24,0,38]}, {"value":248,"merges":[[0,1,2],[2,3,4],[2,4,5],[0,2,5]]}],
  ["digit", {"upper":"627569","divisor":5,"includeZero":false}, 125513],
  ["digit", {"upper":"142982","divisor":3,"includeZero":true}, 47661],
  ["digit", {"upper":"501117","divisor":8,"includeZero":false}, 62627],
  ["digit", {"upper":"849413","divisor":7,"includeZero":true}, 121354],
  ["subset", {"kind":"tsp","matrix":[[null]],"start":0}, {"exists":1,"cost":0,"vertices":[0]}],
  ["subset", {"kind":"tsp","matrix":[[null,null],[3,null]],"start":1}, {"exists":0,"cost":0,"vertices":[]}],
  ["subset", {"kind":"tsp","matrix":[[null,null,13,15],[15,null,1,0],[null,3,null,13],[null,0,null,null]],"start":0}, {"exists":1,"cost":41,"vertices":[0,2,3,1,0]}],
  ["subset", {"kind":"tsp","matrix":[[null,13,-3,10,3,null],[10,null,7,0,6,8],[3,13,null,8,-4,null],[4,13,14,null,null,7],[null,null,-5,-1,null,8],[2,7,12,null,9,null]],"start":0}, {"exists":1,"cost":12,"vertices":[0,2,4,5,1,3,0]}],
  ["subset", {"kind":"zeta","a":[0,9,10,1,9,-9,-4,3]}, [0,9,10,20,9,9,15,19]],
  ["subset", {"kind":"zeta","a":[4,-3,-6,8,-2,-6,-9,0]}, [4,1,-2,3,2,-7,-13,-14]],
  ["subset", {"kind":"zeta","a":[5,6,6,-3,-9,3,2,-1,-9,8,-5,-6,5,-2,4,8]}, [5,11,11,14,-4,5,4,9,-4,10,-3,2,-8,7,-1,12]],
  ["subset", {"kind":"zeta","a":[-6,-6]}, [-6,-12]],
  ["subset", {"kind":"mobius","a":[0,9,10,1,9,-9,-4,3]}, [0,9,10,-18,9,-27,-23,43]],
  ["subset", {"kind":"mobius","a":[4,-3,-6,8,-2,-6,-9,0]}, [4,-7,-10,21,-6,3,3,-8]],
  ["subset", {"kind":"mobius","a":[5,6,6,-3,-9,3,2,-1,-9,8,-5,-6,5,-2,4,8]}, [5,1,1,-10,-14,11,10,-5,-14,16,3,-8,28,-35,-15,34]],
  ["subset", {"kind":"mobius","a":[-6,-6]}, [-6,0]],
  ["subset", {"kind":"submasks","mask":12}, [12,8,4,0]],
  ["subset", {"kind":"submasks","mask":1}, [1,0]],
  ["subset", {"kind":"submasks","mask":7}, [7,6,5,4,3,2,1,0]],
  ["subset", {"kind":"submasks","mask":19}, [19,18,17,16,3,2,1,0]],
  ["rectangle", {"a":[1,4,5,3,0,3,5,0,0,0]}, {"area":9,"left":1,"right":4,"height":3}],
  ["rectangle", {"a":[5,3,1,5,0,4]}, {"area":6,"left":0,"right":2,"height":3}],
  ["rectangle", {"a":[3,5,1,4,5]}, {"area":8,"left":3,"right":5,"height":4}],
  ["rectangle", {"a":[0,0,4,1,1,5]}, {"area":5,"left":5,"right":6,"height":5}],
  ["grid", {"grid":[[0,0,0,0,1],[1,0,1,0,1],[0,0,1,0,0],[1,1,0,0,1]]}, {"area":4,"top":0,"left":0,"bottom":1,"right":4}],
  ["grid", {"grid":[[0,0,0,1,0],[0,0,0,0,0]]}, {"area":6,"top":0,"left":0,"bottom":2,"right":3}],
  ["grid", {"grid":[[0],[1],[0],[0],[1]]}, {"area":2,"top":2,"left":0,"bottom":4,"right":1}],
  ["grid", {"grid":[[1,0,1,0,0,1,1],[0,0,1,1,0,0,0],[0,0,1,0,0,0,1]]}, {"area":4,"top":1,"left":0,"bottom":3,"right":2}],
  ["rectangle", {"a":[2,0,4,1,5,4,1,4,4,2,0]}, {"area":8,"left":2,"right":10,"height":1}],
  ["rectangle", {"a":[3,0,2,3,3,0,3,0]}, {"area":6,"left":2,"right":5,"height":2}],
  ["grid", {"grid":[[1,0,0,0,1,1],[0,1,0,0,0,1],[0,0,0,0,0,0]]}, {"area":6,"top":2,"left":0,"bottom":3,"right":6}],
  ["grid", {"grid":[[0,1,1,0],[1,0,1,1],[0,0,1,0]]}, {"area":2,"top":2,"left":0,"bottom":3,"right":2}],
];
const seenModes = new Set();
for (const [id, input, want] of FIXTURES) {
  seenModes.add(id);
  let got;
  try {
    if (CORE[id]) { got = CORE[id](lastFrame({...input, mode: id}), input); }
    else got = EXTRACT[id](check(id, input, run(id)(input)), input);
  } catch (e) {
    if (want !== "error" || /(Cannot|undefined|not a function|is not)/.test(e.message)) { console.error("FIXTURE", id, JSON.stringify(input)); throw e; }
    got = "error";
  }
  assert.deepEqual(got, want, `${id} ${JSON.stringify(input)}`);
}
for (const id of [...V.MODES, ...C.MODES, ...S.MODES, ...Core.MODES]) assert.ok(seenModes.has(id), `${id} の C++ 記録がない`);

// ---- 総当たりの答え ---------------------------------------------------------------------
const subsets = n => range(0, 1 << n).map(mask => range(0, n).filter(i => mask >> i & 1));
const convexSeq = (n, lo = -4, hi = 4) => { const d = range(0, Math.max(0, n - 1)).map(() => lo + random(hi - lo + 1)).sort((a, b) => a - b); const s = [random(9) - 4]; d.forEach(x => s.push(s[s.length - 1] + x)); return s; };
const mongeMatrix = (r, c) => { const f = convexSeq(r + c + 1), ro = range(0, r).map(() => random(9)), co = range(0, c).map(() => random(9)); return range(0, r).map(i => range(0, c).map(j => f[i - j + c] + ro[i] + co[j])); };
const leftmostMin = row => row.reduce((best, x, j) => (x < row[best] ? j : best), 0);
function shortest(n, edges, s, weighted) { // Bellman–Ford（費用は非負）
  const d = range(0, n).map(() => Infinity); d[s] = 0;
  for (let it = 0; it < n; it++) for (const [u, v, w] of edges) if (d[u] + (weighted ? w : 1) < d[v]) d[v] = d[u] + (weighted ? w : 1);
  return d;
}
function brutePieces(n, edges, required) { // 指定次数・使う頂点が連結な辺部分集合の数
  if (!required.some(x => x)) return range(0, n).every(v => !required[v]) ? 1 : 0;
  let count = 0;
  for (const set of subsets(edges.length)) {
    const deg = range(0, n).map(() => 0), parent = range(0, n);
    const find = x => (parent[x] === x ? x : (parent[x] = find(parent[x])));
    for (const e of set) { const [u, v] = edges[e]; deg[u]++; deg[v]++; parent[find(u)] = find(v); }
    if (deg.some((d, v) => d !== required[v])) continue;
    const used = range(0, n).filter(v => deg[v]);
    if (new Set(used.map(find)).size === 1) count++;
  }
  return count;
}
function slopeOracle(weighted) {
  const L = 400, xs = range(-L, L + 1), at = x => x + L;
  let f = xs.map(() => 0);
  const ops = [];
  for (let i = 0, q = 1 + random(10); i < q; i++) {
    const kinds = ["add_constant", "add_a_minus_x", "add_x_minus_a", "add_abs", "prefix_min", "suffix_min", "shift", "evaluate", "argmin", "minimum", ...(weighted ? ["reflect"] : [])];
    const name = kinds[random(kinds.length)], a = random(21) - 10, w = weighted ? random(4) : 1;
    if (name === "add_constant" || name === "evaluate") ops.push([name, a]);
    else if (name.startsWith("add_")) ops.push(weighted ? [name, a, w] : [name, a]);
    else if (name === "shift") ops.push([name, a % 5, a % 5 + random(5)]);
    else ops.push([name]);
  }
  const want = {};
  ops.forEach((op, k) => {
    const [name, a, b] = op, w = weighted && name.startsWith("add_") && name !== "add_constant" ? b : 1;
    if (name === "add_constant") f = f.map(v => v + a);
    if (name === "add_a_minus_x" || name === "add_abs") f = f.map((v, i) => v + w * Math.max(0, a - xs[i]));
    if (name === "add_x_minus_a" || name === "add_abs") f = f.map((v, i) => v + w * Math.max(0, xs[i] - a));
    if (name === "prefix_min") { let m = Infinity; f = f.map(v => (m = Math.min(m, v))); }
    if (name === "suffix_min") { let m = Infinity; f = f.slice().reverse().map(v => (m = Math.min(m, v))).reverse(); }
    if (name === "shift") f = xs.map(x => Math.min(...range(x - b, x - a + 1).map(y => (Math.abs(y) <= L ? f[at(y)] : Infinity))));
    if (name === "reflect") f = xs.map(x => f[at(-x)]);
    const inner = range(at(-150), at(150) + 1), min = Math.min(...inner.map(i => f[i]));
    if (name === "evaluate") want[k] = f[at(a)];
    if (name === "minimum") want[k] = min;
    if (name === "argmin") { const hits = inner.filter(i => f[i] === min); want[k] = `[${hits[0] === at(-150) ? "−∞" : xs[hits[0]]}, ${hits[hits.length - 1] === at(150) ? "+∞" : xs[hits[hits.length - 1]]}]`; }
  });
  const r = check(weighted ? "weighted_slope_trick" : "slope_trick", {ops}, C.run(weighted ? "weighted_slope_trick" : "slope_trick", {ops}));
  for (const k of Object.keys(want)) assert.equal(String(r.answers[k]), String(want[k]), `${weighted ? "weighted " : ""}slope ${JSON.stringify(ops)} の ${k}`);
}
const ORACLES = {
  knapsack() {
    const capacity = random(11), items = range(0, random(6)).map(() => [random(6), random(13) - 3]);
    const values = subsets(items.length).filter(s => s.reduce((t, i) => t + items[i][0], 0) <= capacity).map(s => s.reduce((t, i) => t + items[i][1], 0));
    const best = Math.max(...values), ways = values.filter(v => v === best).length;
    assert.deepEqual(EXTRACT.optimal_solution_count(check("optimal_solution_count", {kind: "knapsack", capacity, items}, V.run("optimal_solution_count", {kind: "knapsack", capacity, items})), {kind: "knapsack"}), {value: best, count: ways});
    const rec = V.run("knapsack_reconstruction", {kind: "zero_one", capacity, items: items.slice(0, 5)});
    if (items.length <= 5) { const counts = json(rec.result.counts); assert.equal(rec.result.best_value, best); assert.equal(counts.reduce((t, c, i) => t + c * items[i][1], 0), best); assert.ok(counts.reduce((t, c, i) => t + c * items[i][0], 0) <= capacity); }
    assert.equal(V.run("small_weight_knapsack", {capacity, items}).raw.best, best);
    assert.equal(V.run("branch_bound_knapsack", {capacity, items}).raw.value, best);
    const bounded = items.slice(0, 4).map(([w, v]) => [w, v, random(3)]);
    const go = (i, cap) => (i === bounded.length ? 0 : Math.max(...range(0, bounded[i][2] + 1).filter(c => c * bounded[i][0] <= cap).map(c => c * bounded[i][1] + go(i + 1, cap - c * bounded[i][0]))));
    assert.equal(V.run("knapsack_reconstruction", {kind: "bounded", capacity, items: bounded}).result.best_value, go(0, capacity));
  },
  sequences() {
    const word = () => range(0, random(7)).map(() => "ab"[random(2)]).join(""), a = word(), b = word();
    const dp = range(0, a.length + 1).map(() => range(0, b.length + 1).map(() => 0)), ed = range(0, a.length + 1).map((_, i) => range(0, b.length + 1).map((_, j) => i + j));
    for (let i = 1; i <= a.length; i++) for (let j = 1; j <= b.length; j++) { dp[i][j] = a[i - 1] === b[j - 1] ? dp[i - 1][j - 1] + 1 : Math.max(dp[i - 1][j], dp[i][j - 1]); ed[i][j] = Math.min(ed[i - 1][j] + 1, ed[i][j - 1] + 1, ed[i - 1][j - 1] + (a[i - 1] !== b[j - 1])); }
    assert.equal(check("bit_parallel_lcs", {a, b}, V.run("bit_parallel_lcs", {a, b})).raw.length, dp[a.length][b.length]);
    assert.equal(check("myers_edit_distance", {a, b}, V.run("myers_edit_distance", {a, b})).raw.distance, ed[a.length][b.length]);
    const L = dp[a.length][b.length];
    const pairs = subsets(a.length).filter(s => s.length === L).reduce((t, I) => t + subsets(b.length).filter(J => J.length === L && I.every((x, k) => a[x] === b[J[k]])).length, 0);
    assert.deepEqual(EXTRACT.optimal_solution_count(V.run("optimal_solution_count", {kind: "lcs", a, b}), {kind: "lcs"}), [L, L ? pairs : 1]);
    const values = range(0, random(8)).map(() => random(5)), strict = random(2) === 1;
    const inc = subsets(values.length).filter(s => s.every((x, k) => !k || (strict ? values[s[k - 1]] < values[x] : values[s[k - 1]] <= values[x])));
    const len = Math.max(...inc.map(s => s.length));
    assert.deepEqual(EXTRACT.optimal_solution_count(V.run("optimal_solution_count", {kind: "lis", values, strict: strict ? "strict" : "non_strict"}), {kind: "lis"}), [len, inc.filter(s => s.length === len).length]);
  },
  monge() {
    const r = 1 + random(5), c = 1 + random(7), m = mongeMatrix(r, c).map(row => row.map(x => Math.max(-99, Math.min(99, x))));
    const want = m.map(leftmostMin);
    if (m.every(row => row.every(x => Math.abs(x) < 99))) {
      assert.deepEqual(check("monotone_minima", {matrix: m}, V.run("monotone_minima", {matrix: m})).raw.answer, want);
      assert.deepEqual(check("smawk", {matrix: m}, V.run("smawk", {matrix: m})).raw.answer, want);
    }
    const n = random(7), f = convexSeq(2 * n + 1, -3, 6), low = range(0, n).map(i => range(0, n).map(j => (j > i ? null : f[i - j + n])));
    if (low.every(row => row.every(x => x === null || Math.abs(x) < 99))) assert.deepEqual(check("larsch", {matrix: low}, V.run("larsch", {matrix: low})).raw.answers, low.map(row => leftmostMin(row.map(x => (x === null ? Infinity : x)))));
    const x = range(0, 1 + random(7)).map(() => random(21) - 10).sort((p, q) => p - q), w = x.map(() => random(10)), N = x.length - 1, cost = (i, j) => (x[j] - x[i]) ** 2 + w[j];
    const best = range(0, N + 1).map(() => Infinity); best[0] = 0;
    for (let j = 1; j <= N; j++) for (let i = 0; i < j; i++) best[j] = Math.min(best[j], best[i] + cost(i, j));
    assert.deepEqual(check("monge_shortest_path", {x, w}, V.run("monge_shortest_path", {x, w})).raw.distance, best);
    const k = random(N + 2);
    let layer = range(0, N + 1).map(v => (v ? Infinity : 0));
    for (let e = 0; e < k; e++) layer = range(0, N + 1).map(j => Math.min(Infinity, ...range(0, j).map(i => layer[i] + cost(i, j))));
    const r2 = check("monge_shortest_path_k_edges", {x, w, k}, V.run("monge_shortest_path_k_edges", {x, w, k}));
    const got = EXTRACT.monge_shortest_path_k_edges(r2);
    assert.equal(got === null ? Infinity : got.cost, layer[N]);
    const kinds = ["arbitrary_convex", "convex_arbitrary", "convex_convex", "arbitrary_concave", "concave_arbitrary", "concave_concave", "max_plus_concave_concave"], kind = kinds[random(7)];
    const shape = s => (s === "convex" ? convexSeq(1 + random(6)) : s === "concave" ? convexSeq(1 + random(6)).map(v => -v) : range(0, 1 + random(6)).map(() => random(19) - 9));
    const parts = kind.replace("max_plus_", "").split("_"), a = shape(parts[0]), b = shape(parts[1]), max = kind.startsWith("max");
    const want2 = range(0, a.length + b.length - 1).map(s => (max ? Math.max : Math.min)(...range(0, a.length).filter(i => s - i >= 0 && s - i < b.length).map(i => a[i] + b[s - i])));
    assert.deepEqual(check("min_plus_convolution", {kind, a, b}, V.run("min_plus_convolution", {kind, a, b})).raw, want2);
    const F = convexSeq(1 + random(9), -10, 10), kk = random(F.length);
    assert.equal(check("aliens_trick", {f: F, k: kk, low: -99, high: 99}, V.run("aliens_trick", {f: F, k: kk, low: -99, high: 99})).raw.value, F[kk]);
  },
  partitions() {
    const a = range(0, random(8)).map(() => random(15)), groups = random(4), n = a.length, pre = [0];
    a.forEach(v => pre.push(pre[pre.length - 1] + v));
    let dp = range(0, n + 1).map(r => (r ? Infinity : 0));
    for (let g = 0; g < groups; g++) dp = range(0, n + 1).map(r => Math.min(Infinity, ...range(0, r).map(l => dp[l] + (pre[r] - pre[l]) ** 2)));
    const got = check("divide_conquer_dp", {a, groups}, V.run("divide_conquer_dp", {a, groups})).raw.value;
    assert.equal(got === null ? Infinity : got, dp[n]);
    const iv = range(0, n + 1).map(() => range(0, n + 1).map(() => 0));
    for (let len = 2; len <= n; len++) for (let l = 0; l + len <= n; l++) iv[l][l + len] = Math.min(...range(l + 1, l + len).map(k => iv[l][k] + iv[k][l + len])) + pre[l + len] - pre[l];
    assert.equal(check("knuth_optimization", {a}, V.run("knuth_optimization", {a})).raw.value, n ? iv[0][n] : 0);
    const h = range(0, random(8)).map(() => random(30)), Cc = random(20), best = h.map(() => 0);
    for (let i = 1; i < h.length; i++) best[i] = Math.min(...range(0, i).map(j => best[j] + (h[i] - h[j]) ** 2 + Cc));
    assert.deepEqual(check("convex_hull_trick_dp", {h, c: Cc}, C.run("convex_hull_trick_dp", {h, c: Cc})).raw, best);
    assert.deepEqual(check("li_chao_dp", {h, c: Cc}, C.run("li_chao_dp", {h, c: Cc})).raw, best);
  },
  matrices() {
    const s = 1 + random(3), mat = () => range(0, s).map(() => range(0, s).map(() => (random(4) ? random(11) - 3 : null))), text = m => m.map(r => r.map(x => (x === null ? "-" : x)).join(" ")).join(" / ");
    const mul = (A, B) => range(0, s).map(i => range(0, s).map(j => { let best = null; for (let k = 0; k < s; k++) if (A[i][k] !== null && B[k][j] !== null && (best === null || A[i][k] + B[k][j] < best)) best = A[i][k] + B[k][j]; return best; }));
    const ms = range(0, 1 + random(5)).map(mat), l = random(ms.length), r = l + random(ms.length - l + 1);
    const id = range(0, s).map(i => range(0, s).map(j => (i === j ? 0 : null))), prod = ms.slice(l, r).reduce(mul, id);
    const src = random(s), dst = random(s);
    const res = check("dynamic_finite_state_dp", {states: s, transitions: ms.map(text), ops: [["product", l, r], ["restore", l, r, src, dst]]}, V.run("dynamic_finite_state_dp", {states: s, transitions: ms.map(text), ops: [["product", l, r], ["restore", l, r, src, dst]]}));
    assert.equal(res.answers[0], text(prod));
    assert.equal(res.answers[1] === "nullopt" ? null : Number(res.answers[1].split(":")[0]), prod[src][dst]);
    const bits = (rr, cc) => range(0, rr).map(() => range(0, cc).map(() => random(2)).join("")), k = random(7), A = bits(random(6), k), B = bits(k, random(8));
    const n2 = B.length ? B[0].length : 0;
    assert.deepEqual(check("four_russians", {a: A, b: B, block_bits: random(5)}, V.run("four_russians", {a: A, b: B, block_bits: random(5)})).raw, A.map(row => range(0, n2).map(j => (range(0, k).some(t => row[t] === "1" && B[t][j] === "1") ? 1 : 0))));
    const initial = range(0, random(8)).map(() => random(100)), kernel = range(0, random(8)).map(() => random(100)), MOD = 998244353n, want = initial.map(BigInt);
    for (let i = 0; i < want.length; i++) { for (let j = 0; j < i; j++) if (i - j < kernel.length) want[i] += want[j] * BigInt(kernel[i - j]); want[i] %= MOD; }
    assert.deepEqual(check("online_offline_dp", {initial, kernel}, V.run("online_offline_dp", {initial, kernel})).raw, want.map(Number));
  },
  li_chao_tree() {
    const xs = range(0, 1 + random(6)).map(() => random(21) - 10), lines = [], ops = [], want = {};
    for (let i = 0, q = 1 + random(9); i < q; i++) {
      const t = random(3);
      if (t === 0) { const line = [random(11) - 5, random(21) - 10]; ops.push(["add_line", ...line]); lines.push([-Infinity, Infinity, ...line]); }
      else if (t === 1) { const l = random(21) - 10, r = l + random(10), line = [random(11) - 5, random(21) - 10]; ops.push(["add_segment", l, r, ...line]); lines.push([l, r, ...line]); }
      else { const x = xs[random(xs.length)], ys = lines.filter(([l, r]) => l <= x && x < r).map(([, , a, b]) => a * x + b); want[ops.length] = ys.length ? Math.min(...ys) : "nullopt"; ops.push(["query", x]); }
    }
    const r = check("li_chao_tree", {xs, ops}, C.run("li_chao_tree", {xs, ops}));
    for (const k of Object.keys(want)) assert.equal(String(r.answers[k]), String(want[k]));
  },
  slope_trick: () => slopeOracle(false),
  weighted_slope_trick: () => slopeOracle(true),
  search() {
    const n = 1 + random(6), edges = range(0, random(10)).map(() => [random(n), random(n), random(8)]), goal = random(n), start = random(n);
    const back = shortest(n, edges.map(([u, v, w]) => [v, u, w]), goal, true), h = back.map(d => (d === Infinity ? random(5) : random(d + 1)));
    const d = shortest(n, edges, start, true)[goal];
    for (const id of ["a_star", "ida_star"]) {
      const r = check(id, {n, edges, h, start, goal}, S.run(id, {n, edges, h, start, goal}));
      assert.equal(r.raw === null ? Infinity : r.raw.cost, d, `${id} ${JSON.stringify({n, edges, h, start, goal})}`);
      if (r.raw) assert.equal(r.raw.actions.reduce((t, e) => t + edges[e][2], 0), d);
    }
    const plain = edges.map(([u, v]) => [u, v]), target = random(n);
    const r = check("bidirectional_search", {n, edges: plain, start, target}, S.run("bidirectional_search", {n, edges: plain, start, target}));
    assert.equal(r.raw === null ? Infinity : r.raw.cost, shortest(n, plain, start, false)[target]);
  },
  frontier_dp() {
    const n = random(6) + 1, edges = [];
    if (n >= 2) for (let i = 0, k = random(9); i < k; i++) { const u = random(n); let v = random(n); if (v === u) v = (u + 1) % n; edges.push([u, v]); }
    const kind = ["path", "cycle", "degree"][random(3)], source = random(n), target = random(n), degrees = range(0, n).map(() => random(3));
    const got = check("frontier_dp", {n, edges, kind, source, target, degrees}, S.run("frontier_dp", {n, edges, kind, source, target, degrees})).raw;
    let want;
    if (kind === "degree") want = brutePieces(n, edges, degrees);
    else if (kind === "cycle") want = brutePieces(n, edges, range(0, n).map(() => 2));
    else if (source === target) want = n === 1 ? 1 : 0;
    else want = brutePieces(n, edges, range(0, n).map(v => (v === source || v === target ? 1 : 2)));
    assert.equal(got, want, JSON.stringify({n, edges, kind, source, target, degrees}));
  },
  exact_cover() {
    const primary = 1 + random(5), secondary = random(3), rows = range(0, random(8)).map(() => [...new Set([random(primary), ...range(0, random(3)).map(() => random(primary + secondary))])]);
    const count = subsets(rows.length).filter(s => { const c = range(0, primary + secondary).map(() => 0); s.forEach(r => rows[r].forEach(x => c[x]++)); return c.every((v, x) => (x < primary ? v === 1 : v <= 1)); }).length;
    const r = check("exact_cover", {primary, secondary, rows}, S.run("exact_cover", {primary, secondary, rows}));
    assert.equal(r.raw.count, count);
  },
  sat_solver() {
    const variables = 1 + random(5), clauses = range(0, random(9)).map(() => range(0, 1 + random(3)).map(() => (1 + random(variables)) * (random(2) ? 1 : -1))), assumptions = range(0, random(3)).map(() => (1 + random(variables)) * (random(2) ? 1 : -1));
    const ok = bits => [...clauses, ...assumptions.map(x => [x])].every(c => c.some(x => (x > 0) === !!bits[Math.abs(x) - 1]));
    const sat = range(0, 1 << variables).some(m => ok(range(0, variables).map(v => m >> v & 1)));
    const r = check("sat_solver", {variables, clauses, assumptions}, S.run("sat_solver", {variables, clauses, assumptions}));
    assert.equal(Array.isArray(r.raw), sat);
    if (sat) assert.ok(ok(r.raw.map(b => (b ? 1 : 0))));
  },
};
let oracleRuns = 0;
for (const [name, oracle] of Object.entries(ORACLES)) for (let trial = 0; trial < 120; trial++) { try { oracle(); } catch (e) { console.error("ORACLE", name, trial); throw e; } oracleRuns++; }

// ---- docs の使用例 ------------------------------------------------------------------------
const M6 = range(0, 4).map(r => range(0, 6).map(c => (r - c) ** 2));
const DOCS = [
  ["bit_parallel_lcs", {a: "abcbdab", b: "bdcaba"}, r => assert.equal(r.raw.length, 4)],
  ["myers_edit_distance", {a: "kitten", b: "sitting"}, r => assert.equal(r.raw.distance, 3)],
  ["optimal_solution_count", {kind: "lis", values: [1, 2, 2, 3], strict: "strict"}, r => assert.deepEqual([r.raw.length, r.raw.count], [3, 2])],
  ["optimal_solution_count", {kind: "lcs", a: "aa", b: "a"}, r => assert.deepEqual([r.raw.length, r.raw.count], [1, 2])],
  ["optimal_solution_count", {kind: "knapsack", capacity: 2, items: [[1, 1], [1, 1], [2, 2]]}, r => assert.deepEqual([r.raw.value, r.raw.count], [2, 2])],
  ["knapsack_reconstruction", {kind: "zero_one", capacity: 5, items: [[0, 3], [2, 4], [3, 5], [2, 4]]}, r => assert.deepEqual([r.result.best_value, json(r.result.counts)], [12, [1, 1, 1, 0]])],
  ["knapsack_reconstruction", {kind: "subset", capacity: 5, weights: [2, 3, 2], target: 5}, r => assert.deepEqual(r.raw.ids, [0, 1])],
  ["small_weight_knapsack", {capacity: 7, items: [[2, 5], [2, 4], [2, 1], [3, 7], [3, 6], [0, 2]]}, r => assert.equal(r.raw.best, 18)],
  ["branch_bound_knapsack", {capacity: 7, items: [[3, 4], [4, 5], [5, 9]]}, r => assert.equal(r.raw.value, 9)],
  ["knuth_optimization", {a: [10, 20, 30]}, r => assert.equal(r.raw.value, 90)],
  ["divide_conquer_dp", {a: [1, 2, 3], groups: 2}, r => assert.deepEqual([r.raw.value, r.result.partitions], [18, "0:2 2:3"])],
  ["monotone_minima", {matrix: M6}, r => assert.deepEqual(r.raw.answer, [0, 1, 2, 3])],
  ["smawk", {matrix: M6}, r => assert.deepEqual(r.raw.answer, [0, 1, 2, 3])],
  ["larsch", {matrix: range(0, 3).map(i => range(0, 3).map(j => (j > i ? null : (i - j) ** 2)))}, r => assert.deepEqual(r.raw.answers, [0, 1, 2])],
  ["monge_shortest_path", {x: [0, 1, 2, 3, 4], w: [0, 0, 0, 0, 0]}, r => assert.equal(r.raw.distance[4], 4)],
  ["monge_shortest_path_k_edges", {x: [0, 1, 2, 3, 4, 5], w: [0, 0, 0, 0, 0, 0], k: 2}, r => assert.equal(r.raw.cost, 13)],
  ["monge_matrix_product", {a: [[0, 4, 2], [3, 0, 5]], b: range(0, 3).map(k => range(0, 3).map(j => (k - j) ** 2))}, r => assert.deepEqual(r.raw.value, [[0, 1, 2], [1, 0, 1]])],
  ["min_plus_convolution", {kind: "arbitrary_convex", a: [3, 0, 4], b: [0, 1, 4]}, r => assert.deepEqual(r.raw, [3, 0, 1, 4, 8])],
  ["min_plus_convolution", {kind: "arbitrary_concave", a: [3, 1, 4], b: [0, 3, 4]}, r => assert.equal(r.raw[2], 4)],
  ["aliens_trick", {f: range(0, 7).map(k => (k - 3) ** 2), k: 2, low: -20, high: 20}, r => assert.equal(r.raw.value, 1)],
  ["dynamic_finite_state_dp", {states: 2, transitions: ["0 3 / 2 1", "1 0 / 4 2"], ops: [["all_product"], ["set", 0, "2 5 / 2 1"], ["all_product"], ["restore", 0, 2, 0, 1]]},
    r => assert.deepEqual([r.answers[0].split(" ")[1], r.answers[2].split(" ")[1], r.answers[3]], ["0", "2", "2: 0 0 1"])],
  ["online_offline_dp", {initial: [1, 0, 0, 0, 0], kernel: [0, 1, 1, 1, 1]}, r => assert.deepEqual(r.raw, [1, 1, 2, 4, 8])],
  ["four_russians", {a: ["101", "010"], b: ["01", "10", "11"], block_bits: 2}, r => assert.deepEqual(r.raw, [[1, 1], [1, 0]])],
  ["convex_hull_trick_dp", {h: [10, 30, 20], c: 10}, r => assert.equal(r.raw[2], 110)],
  ["li_chao_dp", {h: [10, 30, 20], c: 10}, r => assert.equal(r.raw[2], 110)],
  ["li_chao_tree", {xs: [0, 1, 2, 3], ops: [["add_line", 2, 1], ["add_line", -1, 5], ["add_segment", 1, 3, 0, -7], ["query", 0], ["query", 2], ["query", 3]]}, r => assert.deepEqual(Object.values(r.answers), [1, -7, 2])],
  ["slope_trick", {ops: [["add_abs", 1], ["add_abs", 5], ["shift", -1, 2], ["minimum"], ["argmin"]]}, r => assert.deepEqual(Object.values(r.answers), [4, "[0, 7]"])],
  ["weighted_slope_trick", {ops: [["add_abs", 1, 2], ["add_abs", 5, 3], ["shift", -1, 2], ["reflect"], ["minimum"], ["argmin"], ["evaluate", 0]]}, r => assert.deepEqual(Object.values(r.answers), [8, "[-7, -4]", 12])],
  ["frontier_dp", {n: 4, edges: [[0, 1], [1, 2], [2, 3], [3, 0]], kind: "path", source: 0, target: 3}, r => assert.equal(r.raw, 1)],
  ["frontier_dp", {n: 4, edges: [[0, 1], [1, 2], [2, 3], [3, 0]], kind: "cycle"}, r => assert.equal(r.raw, 1)],
  ["exact_cover", {primary: 3, rows: [[0, 1], [2], [0], [1, 2]], task: "enumerate"}, r => assert.equal(r.raw.count, 2)],
  ["exact_cover", {primary: 3, rows: [[0, 1], [2], [0], [1, 2]], task: "solve"}, r => assert.deepEqual(r.raw.solutions[0], [0, 1])],
  ["sat_solver", {variables: 3, clauses: [[1, 2], [-1, 3], [-2, 3], [-3, 2]]}, r => assert.ok(Array.isArray(r.raw))],
  ["sat_solver", {variables: 3, clauses: [[1, 2], [-1, 3], [-2, 3], [-3, 2]], assumptions: [-3]}, r => assert.equal(r.raw, null)],
  ["a_star", {n: 4, edges: [[0, 1, 5], [0, 2, 1], [1, 3, 10], [2, 1, 1]], h: [0, 0, 11, 0], start: 0, goal: 3}, r => assert.deepEqual([r.raw.cost, ...r.raw.states], [12, 0, 2, 1, 3])],
  ["ida_star", {n: 4, edges: [[0, 1, 5], [0, 2, 1], [1, 3, 10], [2, 1, 1]], h: [0, 0, 11, 0], start: 0, goal: 3}, r => assert.deepEqual([r.raw.cost, ...r.raw.states], [12, 0, 2, 1, 3])],
  ["bidirectional_search", {n: 5, edges: [[0, 1], [0, 2], [1, 3], [2, 3], [3, 4]], start: 0, target: 4}, r => assert.deepEqual([r.raw.cost, ...r.raw.states], [3, 0, 1, 3, 4])],
];
for (const [id, input, test] of DOCS) { try { test(check(id, input, run(id)(input))); } catch (e) { console.error("DOCS", id); throw e; } }

// ---- 誤った入力・C++ が例外を投げる入力 ---------------------------------------------------
const ERRORS = [
  ["bit_parallel_lcs", {a: "a".repeat(65), b: "a"}], ["myers_edit_distance", {a: "é", b: ""}],
  ["optimal_solution_count", {kind: "other"}], ["optimal_solution_count", {kind: "knapsack", capacity: 3, items: [[-1, 2]]}],
  ["knapsack_reconstruction", {kind: "unbounded", capacity: 3, items: [[0, 2]]}], ["knapsack_reconstruction", {kind: "bounded", capacity: 3, items: [[1, 2, -1]]}],
  ["knapsack_reconstruction", {kind: "subset", capacity: 5, weights: [-1], target: 1}], ["small_weight_knapsack", {capacity: 3, items: [[-1, 1]]}],
  ["branch_bound_knapsack", {capacity: -1, items: []}], ["knuth_optimization", {a: [1, -1]}],
  ["monotone_minima", {matrix: [[1, 2], [3]]}], ["larsch", {matrix: [[1, 2], [3, 4]]}], ["larsch", {matrix: [[null]]}],
  ["monge_shortest_path", {x: [2, 1], w: [0, 0]}], ["monge_shortest_path", {x: [0, 1], w: [0]}], ["monge_shortest_path_k_edges", {x: [0, 1], w: [0, 0], k: -1}],
  ["monge_matrix_product", {a: [[1, 2]], b: [[1]]}], ["min_plus_convolution", {kind: "other", a: [1], b: [1]}],
  ["aliens_trick", {f: [0, 1], k: -1, low: 0, high: 1}], ["aliens_trick", {f: [0, 1], k: 1, low: 2, high: 1}], ["divide_conquer_dp", {a: [1], groups: 5}],
  ["dynamic_finite_state_dp", {states: 2, transitions: ["0 1"], ops: []}], ["dynamic_finite_state_dp", {states: 1, transitions: ["0"], ops: [["product", 1, 0]]}],
  ["dynamic_finite_state_dp", {states: 1, transitions: ["0"], ops: [["restore", 0, 1, 1, 0]]}], ["dynamic_finite_state_dp", {states: 1, transitions: ["0"], ops: [["set", 1, "0"]]}],
  ["online_offline_dp", {initial: [100], kernel: []}], ["four_russians", {a: ["10"], b: ["1"], block_bits: 1}], ["four_russians", {a: [], b: [], block_bits: 13}],
  ["convex_hull_trick_dp", {h: [51], c: 0}], ["li_chao_tree", {xs: [0], ops: [["query", 1]]}], ["li_chao_tree", {xs: [], ops: [["query", 0]]}],
  ["slope_trick", {ops: [["shift", 2, 1]]}], ["slope_trick", {ops: [["other"]]}], ["weighted_slope_trick", {ops: [["add_abs", 0, -1]]}], ["weighted_slope_trick", {ops: [["shift", 1, 0]]}],
  ["frontier_dp", {n: 2, edges: [[0, 0]], kind: "cycle"}], ["frontier_dp", {n: 0, edges: [], kind: "path", source: 0, target: 0}], ["frontier_dp", {n: 2, edges: [], kind: "degree", degrees: [3, 0]}],
  ["exact_cover", {primary: 2, secondary: 1, rows: [[2]]}], ["exact_cover", {primary: 2, rows: [[0, 0]]}], ["exact_cover", {primary: 2, rows: [[]]}],
  ["sat_solver", {variables: 2, clauses: [[0]]}], ["sat_solver", {variables: 2, clauses: [[3]]}], ["sat_solver", {variables: 2, clauses: [], assumptions: [-3]}],
  ["a_star", {n: 2, edges: [[0, 1, 1]], h: [1, 1], start: 0, goal: 1}], ["ida_star", {n: 2, edges: [[0, 1, 1]], h: [1, 1], start: 0, goal: 1}], ["a_star", {n: 2, edges: [[0, 1, -1]], h: [0, 0], start: 0, goal: 1}],
  ["bidirectional_search", {n: 2, edges: [[0, 2]], start: 0, target: 1}],
];
for (const [id, input] of ERRORS) assert.throws(() => run(id)(input), Error, `${id} ${JSON.stringify(input)} は例外になるはず`);

// ---- 手順の複製の独立 ---------------------------------------------------------------------
for (const [id, input] of DOCS) {
  const res = run(id)(input), before = JSON.stringify(res.steps.slice(1)), first = res.steps[0];
  first.panels.forEach(p => { if (p.graph) p.graph.edges.push([0, 0, "x", ""]); if (p.rows) p.rows.push(["x"]); if (p.strip) p.strip.push("x"); if (p.grid) p.grid.push(["x"]); if (p.levels) p.levels.rows.push([]); });
  Object.keys(first.state).forEach(k => { first.state[k] = "changed"; });
  assert.equal(JSON.stringify(res.steps.slice(1)), before, `${id}: 手順の複製が独立していない`);
}
// 旧 dp_extensions のブラウザテストが確かめていた入力（値は C++ の出力）
const OLD_EDITED = [
  [V, "bit_parallel_lcs", {a: "aaaa", b: "aa"}, r => r.raw.length, 2],
  [V, "myers_edit_distance", {a: "", b: "abc"}, r => r.raw.distance, 3],
  [S, "exact_cover", {primary: 1, secondary: 0, rows: [], task: "enumerate"}, r => r.raw.count, 0],
  [S, "sat_solver", {variables: 1, clauses: [[1], [-1]], assumptions: []}, r => r.raw, null],
  [S, "frontier_dp", {n: 3, edges: [[0, 1], [1, 2]], kind: "path", source: 0, target: 2}, r => r.raw, 1],
  [S, "frontier_dp", {n: 3, edges: [[0, 1], [1, 2]], kind: "cycle"}, r => r.raw, 0],
  [C, "weighted_slope_trick", {ops: [["add_abs", 3, 2], ["minimum"], ["argmin"], ["evaluate", 0]]}, r => Object.values(r.answers), [0, "[3, 3]", 6]],
  [V, "dynamic_finite_state_dp", {states: 1, transitions: ["2", "3"], ops: [["all_product"], ["set", 0, "4"], ["all_product"], ["restore", 0, 2, 0, 0], ["product", 1, 1]]}, r => Object.values(r.answers), ["5", "7", "7: 0 0 0", "0"]],
];
for (const [model, id, input, pick, want] of OLD_EDITED) assert.deepEqual(pick(model.run(id, input)), want, `${id} ${JSON.stringify(input)}`);
console.log(`dp_optimization variants: ${FIXTURES.length} C++ fixtures (${seenModes.size} modes incl. model.js), ${oracleRuns} brute-force runs, ${DOCS.length} docs examples, ${ERRORS.length} errors, ${OLD_EDITED.length} old edited inputs, ${checkedSteps} steps checked, snapshot independence passed`);
