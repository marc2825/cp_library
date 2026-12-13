"use strict";
// 木（tree）ページの図解のうち、tree/variants_model.js（静的な 14 件）と tree/dynamic_model.js（動的な 6 件）の検査。
// 1. C++ の記録（FIXTURES）：tree/*.hpp を compile して同じ入力で動かした出力と、JS のモデルの結果が一致する
//    （動的な木は各操作の答えに加え、最後の内部構造：splay・treap の子と親、反転の印、rake 用 splay の節点の使い回しまで）。
//    tree/model.js（根付き木・LCA・オイラーツアー・直径・全方位木 DP・ダブリング・木 DP）の 7 件も同じく C++ と比べる。
// 2. 総当たりの答え（ORACLES）：ランダムな木・森と操作列で、定義どおりに数えた値と一致する
// 3. 手順の形（check）、docs の使用例、誤った入力、手順の複製の独立
const assert = require("node:assert/strict");
const V = require("../../visualizations/tree/variants_model.js");
const D = require("../../visualizations/tree/dynamic_model.js");
const Core = require("../../visualizations/tree/model.js");
let seed = 20261206;
const random = k => { seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0; return seed % k; };
const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
const run = id => input => (D.ids.includes(id) ? D.run(id, input) : V.run(id, input));

// ---- 手順の形 ---------------------------------------------------------------------------
let checkedSteps = 0;
function check(id, input, res) {
  assert.ok(res.steps.length >= 1, `${id}: 手順がない`);
  const opCount = (input.ops || []).length;
  let last = -1;
  for (const step of res.steps) {
    assert.ok(typeof step.title === "string" && step.title.length, `${id}: 題がない`);
    assert.equal(typeof step.detail, "string");
    assert.ok(Number.isInteger(step.op) && step.op >= -1 && step.op <= Math.max(0, opCount - 1), `${id}: op ${step.op}`);
    assert.ok(step.op >= last, `${id}: op が戻った`);
    last = step.op;
    assert.equal(typeof step.state, "object");
    for (const panel of step.panels) {
      assert.ok(typeof panel.title === "string" && panel.title.length);
      if (panel.graph) {
        const g = panel.graph;
        assert.ok(Number.isInteger(g.n) && g.n >= 0);
        for (const e of g.edges) assert.ok(e[0] >= 0 && e[0] < g.n && e[1] >= 0 && e[1] < g.n, `${id}: 辺の端点 ${e}`);
        for (const key of ["labels", "sub", "top", "classes"]) if (g[key]) assert.equal(g[key].length, g.n, `${id}: ${key} の長さ`);
        for (const v of g.active || []) assert.ok(v >= 0 && v < g.n, `${id}: active ${v}`);
        for (const e of g.activeEdges || []) assert.ok(e >= 0 && e < g.edges.length);
      } else if (panel.strip) assert.ok(Array.isArray(panel.strip));
      else {
        assert.ok(Array.isArray(panel.columns) && Array.isArray(panel.rows), `${id}: 表の形`);
        for (const row of panel.rows) assert.equal(row.length, panel.columns.length, `${id}: 表の列の数`);
      }
    }
  }
  checkedSteps += res.steps.length;
  return res;
}

// ---- C++ の記録 -------------------------------------------------------------------------
// [図解, 入力, C++ の出力]。出力の形は asCpp と同じ（"ERR" は C++ が例外を投げた入力）
const FIXTURES = [
  ["heavy_light_decomposition", {"n":5,"edges":[[0,1],[1,2],[1,3],[3,4]],"root":0,"ops":[["path",0,4],["subtree",1],["path",2,4],["lca",2,4],["path_edges",2,4]]}, "0 1 4 2 3|0 0 2 0 0|1 3 -1 4 -1|0,4,0|1,5|4,5,1 1,4,0|1|4,5,1 2,4,0"],
  ["heavy_light_decomposition", {"n":8,"edges":[[0,1],[0,2],[1,3],[1,4],[2,5],[4,6],[4,7]],"root":0,"ops":[["path",3,7],["path_edges",3,7],["lca",3,7],["subtree",1]]}, "0 1 6 5 2 7 3 4|0 0 2 3 0 2 0 7|1 4 5 -1 6 -1 -1 -1|5,6,1 1,3,0 4,5,0|5,6,1 2,3,0 4,5,0|1|1,6"],
  ["heavy_light_decomposition", {"n":6,"edges":[[0,1],[1,2],[3,4],[4,5]],"root":3,"ops":[["lca",1,4],["path",2,0],["path_edges",5,3],["path",2,3]]}, "3 4 5 0 1 2|0 0 0 3 3 3|1 2 -1 4 5 -1|-1|3,6,1|1,3,1|ERR"],
  ["heavy_light_decomposition", {"n":9,"edges":[[6,4],[2,4],[3,1],[6,7],[2,0],[2,5],[8,6],[0,1]],"root":4,"ops":[["path",0,8],["path_edges",1,5],["lca",7,3],["subtree",6]]}, "2 3 1 4 0 5 6 7 8|4 4 4 4 4 5 6 6 8|1 3 0 -1 2 -1 7 -1 -1|0,3,1 6,7,0 8,9,0|2,4,1 5,6,0|4|6,9"],
  ["heavy_light_decomposition", {"n":1,"edges":[],"root":0,"ops":[["path",0,0],["path_edges",0,0],["lca",0,0]]}, "0|0|-1|0,1,0||0"],
  ["centroid_decomposition", {"n":7,"edges":[[0,1],[1,2],[2,3],[3,4],[4,5],[5,6]]}, "1 3 1 -1 5 3 5|2 1 2 0 2 1 2|1 3 1 7 1 3 1|3"],
  ["centroid_decomposition", {"n":8,"edges":[[0,1],[0,2],[1,3],[1,4],[2,5],[4,6],[4,7]]}, "2 -1 1 1 1 2 4 4|2 0 1 1 1 2 2 2|1 8 3 1 3 1 1 1|1"],
  ["centroid_decomposition", {"n":6,"edges":[[0,1],[1,2],[3,4],[4,5]]}, "1 -1 1 4 -1 4|1 0 1 1 0 1|1 3 1 1 3 1|4 1"],
  ["centroid_decomposition", {"n":9,"edges":[[6,4],[2,4],[3,1],[6,7],[2,0],[2,5],[8,6],[0,1]]}, "1 2 -1 1 6 2 2 6 6|2 1 0 2 2 1 1 2 2|1 3 9 1 1 1 4 1 1|2"],
  ["centroid_decomposition", {"n":1,"edges":[]}, "-1|0|1|0"],
  ["virtual_tree", {"n":5,"edges":[[0,1],[1,2],[1,3],[3,4]],"root":0,"important":[2,4,4]}, "1 2 4|-1 0 0|0|0 1 2|0 1 1"],
  ["dsu_on_tree", {"n":4,"edges":[[0,1],[0,2],[1,3]],"root":0,"colors":[]}, "4 2 1 1|5|5"],
  ["tree_hash", {"n":3,"edges":[[0,1],[0,2]],"root":0,"kind":"rooted"}, "3,637281608,419749840 1,1,1 1,1,1|1 0 0|-1 0 0|0"],
  ["tree_hash", {"n":3,"edges":[[0,1],[0,2]],"root":0,"kind":"unrooted"}, "3,637281608,419749840"],
  ["tree_center", {"n":3,"edges":[[0,1,2],[1,2,5]],"kind":"unweighted"}, "1|1"],
  ["tree_center", {"n":3,"edges":[[0,1,2],[1,2,5]],"kind":"weighted"}, "1|5|7|-1|1|2|1|7"],
  ["prufer_code", {"kind":"decode","n":5,"code":[3,3,1]}, "0-3 2-3 3-1 1-4"],
  ["prufer_code", {"kind":"encode","n":5,"edges":[[0,3],[2,3],[3,1],[1,4]]}, "3 3 1"],
  ["rerooted_subtree", {"n":5,"edges":[[0,1],[0,2],[1,3],[1,4]],"root":0,"ops":[["intervals",3,1]]}, "0 1 4 2 3|0 0 2 0 4|[0, 2) [3, 5)"],
  ["tree_isomorphism", {"n":3,"edges":[[0,1],[1,2]],"m":3,"edges_b":[[2,0],[0,1]]}, "1|1 0 2"],
  ["tree_distance_distribution", {"n":3,"edges":[[0,1],[1,2]]}, "0 2 1"],
  ["contour_query", {"n":3,"edges":[[0,1],[1,2]],"kind":"sum","ops":[["add",0,5],["add",2,7],["sum",1,1,2]]}, "|2:12"],
  ["static_top_tree", {"n":3,"edges":[[0,1],[1,2]],"root":0,"values":[1,2,3],"ops":[["set_vertex",1,5],["component_prod",0]]}, "vertex,-1,-1,4,0,0,-1 vertex,-1,-1,3,1,1,-1 vertex,-1,-1,3,2,2,-1 compress,1,2,4,1,2,1 compress,0,3,-1,0,2,0|2 1 0 3 4|4|1:9"],
  ["dynamic_rerooting", {"n":3,"edges":[[0,1,2],[1,2,3]],"values":[1,1,1],"ops":[["query",0],["set_vertex",2,2],["query",1]]}, "|0:7|2:8"],
  ["dynamic_tree_diameter", {"n":3,"edges":[[0,1,2],[1,2,3]],"ops":[["set_edge",0,7],["diameter"]]}, "|1:10 0 2"],
  ["link_cut_tree", {"monoid":"concat","values":["a","b","c"],"ops":[["link",0,1],["link",1,2],["path_prod",2,0],["cut",1,2],["connected",0,2]]}, "0:true|1:true|2:\"cba\"|3:true|4:false#-1,-1,1,0 -1,0,-1,0 -1,-1,-1,0"],
  ["link_cut_tree", {"monoid":"sum","values":["1","2","3"],"ops":[["link",0,1],["link",1,2],["path_prod",0,2],["cut",1,2],["connected",0,2]]}, "0:true|1:true|2:6|3:true|4:false#-1,-1,1,0 -1,0,-1,0 -1,-1,-1,0"],
  ["euler_tour_tree", {"n":3,"values":[1,2,3],"ops":[["link",0,1],["link",1,2],["component_prod",2],["cut",0,1],["component_prod",2]]}, "0:true|1:true|2:6|3:true|4:5#-1,-1,-1 -1,-1,6 5,-1,6 -1,-1,-1 -1,-1,-1 -1,-1,2 2,1,-1"],
  ["dynamic_top_tree", {"n":4,"values":[1,2,3,4],"ops":[["link",0,1],["link",1,2],["link",1,3],["component_cluster",0],["cut",1,3],["link",2,3],["component_cluster",0],["subtree_cluster",0,2]]}, "0:true|1:true|2:true|3:len3 m10 上16 下10|4:true|5:true|6:len4 m10 上20 下10|7:len1 m7 上4 下4#-1,1,2,0,-1,-1 -1,-1,0,0,-1,-1 0,-1,-1,0,2,-1 -1,-1,2,1,-1,2#1,2,-1 -1,-1,-1 -1,-1,-1#0 1"],
  ["lazy_top_tree", {"n":4,"values":[1,2,3,4],"ops":[["link",0,1],["link",1,2],["link",1,3],["path_apply",0,2,2,1],["subtree_apply",0,1,0,5],["path_cluster",0,2],["cut",1,3],["link",0,3],["component_cluster",0]]}, "0:true|1:true|2:true|3:true|4:true|5:spine 13 off 5|6:true|7:true|8:spine 8 off 10#-1,3,-1,0,2,-1 -1,-1,0,1,1,2 -1,-1,1,0,-1,1 -1,-1,0,1,-1,-1#-1,1,-1 -1,-1,-1 -1,-1,-1#0"],
  ["dynamic_subtree_aggregate", {"n":4,"values":[1,2,3,4],"ops":[["link",0,1],["link",1,2],["link",1,3],["subtree_apply",0,1,10],["subtree_prod",0,1],["cut",1,3],["link",0,3],["subtree_prod",3,0],["path_prod",2,3]]}, "0:true|1:true|2:true|3:true|4:39|5:true|6:true|7:26|8:40#1,-1,2,1,-1,-1 -1,-1,0,0,-1,-1 -1,0,3,0,-1,-1 2,-1,-1,0,-1,-1#-1,-1,-1 -1,-1,-1 -1,-1,-1#0 1 2"],
  ["fully_dynamic_tree_dp", {"n":4,"values":[1,1,1,1],"ops":[["link",0,1],["link",1,2],["link",1,3],["query",0],["cut",1,3],["link",2,3],["query",3],["set_vertex",1,0],["query",0]]}, "0:true|1:true|2:true|3:9|4:true|5:true|6:8|8:6#-1,1,-1,0,-1,-1 -1,2,0,1,-1,-1 3,-1,1,0,-1,-1 -1,-1,2,0,-1,-1#-1,-1,-1 -1,-1,-1 -1,-1,-1#1 0 2"],
  ["rooted", {"n":4,"edges":[[0,1,1],[1,2,1],[1,3,1]],"root":0}, "-1 0 1 1|0 1 2 2|4 3 1 1|0 1 2 3|4 4 3 4|0 1 2 3|2 3 1 0|0 1 2 2|0"],
  ["lca", {"n":4,"edges":[[0,1,2],[1,2,3],[1,3,5]],"root":0,"s":2,"t":3,"k":1}, "1|8|2 1 3|1"],
  ["euler", {"n":4,"edges":[[0,1,1],[1,2,1],[1,3,1]],"root":0}, "0 1 2 1 3 1 0|0 1 1 2 2 0|0 1 2 4|6 5 2 4"],
  ["diameter", {"n":4,"edges":[[0,1,2],[1,2,3],[1,3,5]]}, "8|3 1 2|2 1"],
  ["rerooting", {"n":4,"edges":[[0,1,1],[1,2,1],[1,3,1]],"root":0}, "4,5 4,3 4,5 4,5"],
  ["dp", {"n":4,"edges":[[0,1,1],[1,2,1],[1,3,1]],"root":0}, "5,4 4,1 1,1 1,1"],
  ["lifting", {"n":4,"next":[1,2,0,-1],"s":0,"k":"1000000000000000000"}, "1|60"],
  ["virtual_tree", {"n":8,"edges":[[4,1],[5,7],[5,3],[0,3],[2,1],[0,1],[6,1]],"root":0,"important":[2]}, "2|-1|0|0|1"],
  ["dsu_on_tree", {"n":6,"edges":[[3,0],[1,5],[1,0],[2,4]],"root":1,"colors":[1,0,3,2,1,0]}, "2 3 2 1 1 1|7|7"],
  ["tree_hash", {"n":9,"edges":[[6,2],[0,5],[7,2],[6,8],[4,2],[2,3],[2,0],[0,1]],"root":2,"kind":"rooted"}, "3,637281608,419749840 1,1,1 9,530098574,885960857 1,1,1 1,1,1 1,1,1 2,463191711,481706490 1,1,1 1,1,1|1 0 2 0 0 0 1 0 0|2 0 -1 2 2 0 2 2 6|2"],
  ["tree_center", {"n":0,"edges":[],"kind":"weighted"}, "|0|0|-1|-1|-1|-1|0"],
  ["prufer_code", {"kind":"decode","n":4,"code":[2,1]}, "0-2 2-1 1-3"],
  ["rerooted_subtree", {"n":5,"edges":[[2,0],[0,4],[1,0],[2,3]],"root":1,"ops":[["intervals",4,3],["intervals",4,1],["intervals",4,0]]}, "1 0 2 3 4|1 1 1 1 4|[3, 4)|[0, 1)|[0, 4)"],
  ["tree_isomorphism", {"n":0,"edges":[],"m":0,"edges_b":[]}, "1|"],
  ["tree_distance_distribution", {"n":6,"edges":[[0,1],[4,2],[2,3],[2,0],[2,5]]}, "0 5 7 3 0 0"],
  ["contour_query", {"n":4,"edges":[[0,1],[3,1],[0,2]],"kind":"sum","ops":[["set",2,-9],["get",3]]}, "|1:0"],
  ["static_top_tree", {"n":6,"edges":[[3,2],[1,4],[2,1],[0,1],[5,2]],"root":4,"values":[4,-9,-6,-5,5,4],"ops":[["component_prod",1],["component_prod",1],["component_prod",3],["component_prod",3],["component_prod",3]]}, "vertex,-1,-1,7,0,0,-1 vertex,7,-1,8,1,1,-1 vertex,6,-1,9,2,2,-1 vertex,-1,-1,9,3,3,-1 vertex,-1,-1,8,4,4,-1 vertex,-1,-1,6,5,5,-1 edge,5,-1,2,2,2,4 edge,0,-1,1,1,1,3 compress,4,1,10,4,1,1 compress,2,3,10,2,3,0 compress,8,9,-1,4,3,2|3 5 6 2 0 7 1 4 8 9 10|10|0:-7|1:-7|2:-7|3:-7|4:-7"],
  ["dynamic_rerooting", {"n":7,"edges":[[4,2,-2],[0,6,9],[2,0,0],[0,3,5],[5,2,-1],[0,1,4]],"values":[3,0,3,4,3,0,5],"ops":[["query",4]]}, "|0:35"],
  ["dynamic_tree_diameter", {"n":6,"edges":[[3,2,6],[2,5,9],[2,1,0],[0,1,5],[4,1,6]],"ops":[["set_edge",3,-1],["set_edge",3,8]]}, "|0:ERR"],
  ["rooted", {"n":8,"edges":[[0,1,1],[3,0,9],[2,7,4],[2,0,8],[0,6,-5],[4,0,6],[0,5,3]],"root":4}, "4 0 0 0 -1 0 0 2|1 2 2 2 0 2 2 3|7 1 2 1 8 1 1 1|1 2 4 3 0 7 6 5|8 3 6 4 8 8 7 6|4 0 1 3 2 7 6 5|1 3 7 2 6 5 0 4|6 7 14 15 0 9 1 18|4"],
  ["euler", {"n":8,"edges":[[0,1,1],[3,0,9],[2,7,4],[2,0,8],[0,6,-5],[4,0,6],[0,5,3]],"root":4}, "4 0 1 0 3 0 2 7 2 0 6 0 5 0 4|5 0 0 1 1 3 2 2 3 4 4 6 6 5|1 2 6 4 0 12 10 7|13 2 8 4 14 12 10 7"],
  ["rerooting", {"n":8,"edges":[[0,1,1],[3,0,9],[2,7,4],[2,0,8],[0,6,-5],[4,0,6],[0,5,3]],"root":4}, "8,34 8,40 8,66 8,88 8,70 8,52 8,4 8,90"],
  ["dp", {"n":8,"edges":[[0,1,1],[3,0,9],[2,7,4],[2,0,8],[0,6,-5],[4,0,6],[0,5,3]],"root":4}, "48,2 1,1 2,1 1,1 50,48 1,1 1,1 1,1"],
  ["lca", {"n":8,"edges":[[0,1,1],[3,0,9],[2,7,4],[2,0,8],[0,6,-5],[4,0,6],[0,5,3]],"root":4,"s":3,"t":6,"k":13}, "0|4|3 0 6|-1"],
  ["diameter", {"n":1,"edges":[]}, "0|0|"],
  ["lifting", {"n":4,"next":[0,0,0,-1],"s":2,"k":"0"}, "2|1"],
  ["link_cut_tree", {"monoid":"sum","values":["-9","8","-7","5","-7","1","-3","-2"],"ops":[["make_root",6],["set",7,"3"],["link",4,3],["make_root",0],["path_prod",1,4],["link",6,5],["get",2],["connected",3,6],["link",0,7],["link",1,4]]}, "2:true|4:nullopt|5:true|6:-7|7:false|8:true|9:true#-1,-1,7,1 -1,-1,4,1 -1,-1,-1,0 -1,4,-1,0 -1,-1,3,0 -1,6,-1,0 -1,-1,5,0 -1,-1,-1,0"],
  ["euler_tour_tree", {"n":6,"values":[0,-5,6,-1,-9,8],"ops":[["set",5,-4]]}, "#-1,-1,-1 -1,-1,-1 -1,-1,-1 -1,-1,-1 -1,-1,-1 -1,-1,-1"],
  ["dynamic_top_tree", {"n":8,"values":[0,5,6,5,0,3,0,1],"ops":[["component_cluster",3]]}, "0:len1 m5 上0 下0#-1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1##"],
  ["lazy_top_tree", {"n":7,"values":[-6,3,-3,7,3,1,-5],"ops":[["link",5,4],["path_cluster",0,6],["path_cluster",1,3]]}, "0:true|1:nullopt|2:nullopt#-1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,5,-1,0,-1,-1 -1,-1,4,0,-1,-1 -1,-1,-1,0,-1,-1##"],
  ["dynamic_subtree_aggregate", {"n":3,"values":[7,9,5],"ops":[["link",1,2],["link",0,1],["path_prod",2,0]]}, "0:true|1:true|2:21#2,-1,-1,0,-1,-1 -1,-1,2,0,-1,-1 -1,1,0,0,-1,-1#-1,-1,-1#0"],
  ["fully_dynamic_tree_dp", {"n":8,"values":[2,1,0,3,2,1,0,3],"ops":[["connected",3,6],["set_vertex",7,4],["connected",3,6],["link",0,7],["subtree_query",4,3]]}, "0:false|2:false|3:true|4:nullopt#-1,-1,7,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,0,-1,0,-1,-1##"],
  ["virtual_tree", {"n":9,"edges":[[2,0],[2,4],[5,3],[0,6],[7,0],[6,8],[3,1],[0,1]],"root":7,"important":[2,3]}, "0 2 3|-1 0 0|0|0 1 2|0 1 1"],
  ["dsu_on_tree", {"n":4,"edges":[[3,1],[0,2]],"root":3,"colors":[]}, "2 1 1 2|4|4"],
  ["tree_hash", {"n":7,"edges":[[5,1],[4,6],[4,0],[0,1],[2,0],[0,3]],"root":6,"kind":"rooted"}, "5,654116022,219030718 2,463191711,481706490 1,1,1 1,1,1 6,584748212,633507641 1,1,1 7,362547754,318476988|2 1 0 0 3 0 4|4 0 0 0 6 1 -1|6"],
  ["tree_center", {"n":6,"edges":[[3,1,2],[3,5,9],[2,0,8],[0,1,5],[4,0,0]],"kind":"weighted"}, "1|13|24|-1|3|1|0|2"],
  ["prufer_code", {"kind":"decode","n":2,"code":[]}, "0-1"],
  ["rerooted_subtree", {"n":3,"edges":[[2,0],[0,1]],"root":0,"ops":[]}, "0 2 1|0 1 0"],
  ["tree_isomorphism", {"n":7,"edges":[[2,0],[0,3],[5,4],[2,6],[4,0],[0,1]],"m":7,"edges_b":[[0,1],[5,0],[0,3],[2,1],[1,6],[4,3]]}, "0|"],
  ["tree_distance_distribution", {"n":8,"edges":[[0,1],[3,0],[1,7],[5,1],[0,2],[4,0],[0,6]]}, "0 7 13 8 0 0 0 0"],
  ["contour_query", {"n":6,"edges":[[0,1],[5,1],[1,3],[2,0],[2,4]],"kind":"sum","ops":[["sum",4,3,0],["sum",0,-1,0],["sum",2,-1,0],["sum",2,6,0]]}, "|0:0|1:0|2:0|3:0"],
  ["static_top_tree", {"n":1,"edges":[],"root":0,"values":[3],"ops":[["component_prod",0]]}, "vertex,-1,-1,-1,0,0,-1|0|0|0:3"],
  ["dynamic_rerooting", {"n":7,"edges":[[2,0,6],[3,5,7],[6,4,-3],[1,3,4],[4,2,7],[0,1,3]],"values":[1,4,3,0,1,2,5],"ops":[["set_edge_cost",4,4]]}, ""],
  ["dynamic_tree_diameter", {"n":1,"edges":[],"ops":[["component_diameter",0],["component_diameter",0],["diameter"],["component_diameter",0]]}, "|0:0 0 0|1:0 0 0|2:0 0 0|3:0 0 0"],
  ["rooted", {"n":7,"edges":[[2,3,8],[4,3,-2],[0,1,-3],[2,1,3],[0,6,-4]],"root":5}, "-1 0 1 2 3 -1 0|0 1 2 3 4 0 1|6 4 3 2 1 1 1|1 2 3 4 5 0 6|7 6 6 6 6 1 7|5 0 1 2 3 4 6|5 4 3 2 1 6 0|0 -3 0 8 6 0 -4|5 0"],
  ["euler", {"n":7,"edges":[[2,3,8],[4,3,-2],[0,1,-3],[2,1,3],[0,6,-4]],"root":5}, "5 0 1 2 3 4 3 2 1 0 6 0|2 3 0 1 1 0 3 2 4 4|1 2 3 4 5 0 10|11 8 7 6 5 0 10"],
  ["rerooting", {"n":7,"edges":[[2,3,8],[4,3,-2],[0,1,-3],[2,1,3],[0,6,-4]],"root":5}, "6,7 6,13 6,13 6,29 6,21 1,0 6,-9"],
  ["dp", {"n":7,"edges":[[2,3,8],[4,3,-2],[0,1,-3],[2,1,3],[0,6,-4]],"root":5}, "16,5 5,3 3,2 2,1 1,1 1,1 1,1"],
  ["lca", {"n":7,"edges":[[2,3,8],[4,3,-2],[0,1,-3],[2,1,3],[0,6,-4]],"root":5,"s":4,"t":3,"k":5}, "3|-2|4 3|-1"],
  ["diameter", {"n":6,"edges":[[2,0,6],[1,3,7],[4,0,4],[0,5,1],[1,0,0]]}, "13|3 1 0 2|1 4 0"],
  ["lifting", {"n":2,"next":[1,1],"s":0,"k":"18"}, "1|5"],
  ["link_cut_tree", {"monoid":"sum","values":["7","5"],"ops":[["link",1,0],["link",0,1],["make_root",0],["link",0,1],["cut",1,0],["link",0,1],["cut",1,0],["link",0,1],["kth_on_path",0,1,1],["link",0,1]]}, "0:true|1:false|3:false|4:true|5:true|6:true|7:true|8:1|9:false#-1,1,-1,0 -1,-1,0,0"],
  ["euler_tour_tree", {"n":3,"values":[9,4,1],"ops":[["link",1,0],["cut",0,1],["link",0,2],["get",0],["link",1,2],["make_root",2],["connected",0,1],["link",1,0],["make_root",2]]}, "0:true|1:true|2:true|3:9|4:true|6:true|7:false#-1,8,6 -1,7,8 -1,-1,6 -1,-1,-1 -1,-1,-1 -1,-1,8 2,0,-1 -1,-1,1 5,1,0"],
  ["dynamic_top_tree", {"n":8,"values":[6,3,2,5,6,7,2,9],"ops":[["get_vertex",3]]}, "0:5#-1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1##"],
  ["lazy_top_tree", {"n":7,"values":[9,-4,3,7,6,3,8],"ops":[["component_cluster",2],["cut",4,5],["component_cluster",5],["cut",0,4],["path_apply",1,0,-2,-1]]}, "0:spine 3 off 0|1:false|2:spine 3 off 0|3:false|4:false#-1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1##"],
  ["dynamic_subtree_aggregate", {"n":8,"values":[9,6,0,0,8,-4,-3,-4],"ops":[["link",4,3],["cut",5,0],["subtree_prod",1,4],["path_prod",5,0],["link",2,1],["link",3,6],["path_prod",7,2],["set",3,-7],["connected",7,2]]}, "0:true|1:false|2:nullopt|3:nullopt|4:true|5:true|6:nullopt|8:false#-1,-1,-1,0,-1,-1 -1,-1,2,0,-1,-1 1,-1,-1,0,-1,-1 6,-1,-1,0,0,-1 -1,-1,3,0,-1,0 -1,-1,-1,0,-1,-1 -1,-1,3,0,-1,-1 -1,-1,-1,0,-1,-1#-1,-1,-1#"],
  ["fully_dynamic_tree_dp", {"n":2,"values":[0,3],"ops":[["link",0,1],["get_vertex",0],["connected",1,0]]}, "0:true|1:0|2:true#1,-1,-1,0,-1,-1 -1,-1,0,0,-1,-1#-1,-1,-1#0"],
  ["virtual_tree", {"n":2,"edges":[[1,0]],"root":0,"important":[]}, "||||"],
  ["dsu_on_tree", {"n":9,"edges":[[4,0],[4,5],[2,0],[6,7],[6,4],[0,1],[8,0],[0,3]],"root":3,"colors":[]}, "8 1 1 9 4 1 2 1 1|13|13"],
  ["tree_hash", {"n":5,"edges":[[2,0],[0,1],[4,0],[1,3]],"root":3,"kind":"rooted"}, "3,637281608,419749840 4,629461892,532645725 1,1,1 5,560094082,947122648 1,1,1|1 2 0 3 0|1 3 0 -1 0|3"],
  ["tree_center", {"n":4,"edges":[[0,3,-3],[2,0,8],[0,1,9]],"kind":"unweighted"}, "1|0"],
  ["prufer_code", {"kind":"encode","n":2,"edges":[]}, "ERR"],
  ["rerooted_subtree", {"n":9,"edges":[[6,4],[2,4],[3,1],[6,7],[2,0],[2,5],[8,6],[0,1]],"root":4,"ops":[["intervals",0,5],["intervals",8,8],["intervals",7,6]]}, "2 3 1 4 0 5 6 7 8|4 4 4 4 4 5 6 6 8|[5, 6)|[0, 9)|[0, 7) [8, 9)"],
  ["tree_isomorphism", {"n":5,"edges":[[2,0],[0,1],[4,0],[1,3]],"m":5,"edges_b":[[0,1],[2,1],[2,3],[4,1]]}, "1|1 2 0 3 4"],
  ["tree_distance_distribution", {"n":7,"edges":[[2,0],[2,3],[4,0],[2,6],[5,1],[0,1]]}, "0 6 7 6 2 0 0"],
  ["contour_query", {"n":4,"edges":[[1,3],[2,0],[0,1]],"kind":"sum","ops":[["sum",0,-2,5],["sum",0,4,1],["sum",0,1,4],["sum",0,-2,2],["sum",0,-2,1],["sum",0,4,4]]}, "|0:0|1:0|2:0|3:0|4:0|5:0"],
  ["static_top_tree", {"n":5,"edges":[[2,0],[0,4],[1,0],[2,3]],"root":0,"values":[9,-1,5,-2,7],"ops":[["component_prod",1]]}, "vertex,7,-1,9,0,0,-1 vertex,-1,-1,6,1,1,-1 vertex,-1,-1,8,2,2,-1 vertex,-1,-1,8,3,3,-1 vertex,-1,-1,5,4,4,-1 edge,4,-1,7,0,0,1 edge,1,-1,7,0,0,2 rake,5,6,0,0,0,-1 compress,2,3,9,2,3,3 compress,0,8,-1,0,3,0|3 2 4 1 5 6 7 0 8 9|9|0:18"],
  ["dynamic_rerooting", {"n":7,"edges":[[2,0,1],[2,4,0],[6,2,-3],[1,3,-2],[1,0,0],[2,5,-4]],"values":[3,4,1,4,3,4,5],"ops":[["set_vertex",0,3],["query",4],["query",2],["set_vertex",1,0]]}, "|1:-28|2:-28"],
  ["dynamic_tree_diameter", {"n":6,"edges":[[2,1,1],[0,1,0],[4,1,1],[1,3,4]],"ops":[]}, ""],
  ["rooted", {"n":11,"edges":[[2,0,6],[4,6,1],[9,0,-5],[2,3,6],[1,0,6],[6,8,4],[5,0,-4],[6,10,-2],[4,2,7],[4,7,6]],"root":3}, "2 0 3 -1 2 0 4 4 6 0 6|2 3 1 0 2 3 3 3 4 3 4|4 1 10 11 5 1 3 1 1 1 1|2 4 1 0 6 5 7 10 8 3 9|6 5 11 11 11 6 10 11 9 4 10|3 2 0 9 1 5 4 6 8 10 7|9 1 5 0 8 10 6 7 4 2 3|12 18 6 0 13 8 14 19 18 7 12|3"],
  ["euler", {"n":11,"edges":[[2,0,6],[4,6,1],[9,0,-5],[2,3,6],[1,0,6],[6,8,4],[5,0,-4],[6,10,-2],[4,2,7],[4,7,6]],"root":3}, "3 2 0 9 0 1 0 5 0 2 4 6 8 6 10 6 4 7 4 2 3|3 0 2 2 4 4 6 6 0 8 1 5 5 7 7 1 9 9 8 3|2 5 1 0 10 7 11 17 12 3 14|8 5 19 20 18 7 15 17 12 3 14"],
  ["rerooting", {"n":11,"edges":[[2,0,6],[4,6,1],[9,0,-5],[2,3,6],[1,0,6],[6,8,4],[5,0,-4],[6,10,-2],[4,2,7],[4,7,6]],"root":3}, "11,91 11,145 11,73 11,127 11,80 11,55 11,85 11,134 11,121 11,46 11,67"],
  ["dp", {"n":11,"edges":[[2,0,6],[4,6,1],[9,0,-5],[2,3,6],[1,0,6],[6,8,4],[5,0,-4],[6,10,-2],[4,2,7],[4,7,6]],"root":3}, "8,1 1,1 126,80 206,126 10,4 1,1 4,1 1,1 1,1 1,1 1,1"],
  ["lca", {"n":11,"edges":[[2,0,6],[4,6,1],[9,0,-5],[2,3,6],[1,0,6],[6,8,4],[5,0,-4],[6,10,-2],[4,2,7],[4,7,6]],"root":3,"s":8,"t":8,"k":12}, "8|0|8|-1"],
  ["diameter", {"n":11,"edges":[[0,1,2],[4,3,7],[1,3,4],[9,3,1],[0,5,4],[10,3,1],[4,7,6],[2,1,3],[1,6,4],[8,3,3]]}, "23|7 4 3 1 0 5|6 1 2 0 4"],
  ["lifting", {"n":9,"next":[4,-1,6,5,2,7,8,3,4],"s":3,"k":"26"}, "7|5"],
  ["link_cut_tree", {"monoid":"sum","values":["-9","6"],"ops":[["link",1,0],["link",0,1],["link",1,0],["connected",1,0],["connected",1,0],["link",0,1],["cut",1,0],["path_prod",1,0]]}, "0:true|1:false|2:false|3:true|4:true|5:false|6:true|7:nullopt#-1,-1,-1,0 -1,-1,-1,0"],
  ["euler_tour_tree", {"n":6,"values":[-6,6,-7,6,-3,-9],"ops":[["connected",1,4],["component_prod",5],["make_root",0],["set",5,-2],["component_prod",5],["make_root",4],["set",1,-5]]}, "0:false|1:-9|4:-2#-1,-1,-1 -1,-1,-1 -1,-1,-1 -1,-1,-1 -1,-1,-1 -1,-1,-1"],
  ["dynamic_top_tree", {"n":2,"values":[0,1],"ops":[["subtree_cluster",1,0],["connected",1,0],["component_cluster",1],["link",1,0],["make_root",1],["link",1,0],["link",0,1]]}, "0:nullopt|1:false|2:len1 m1 上0 下0|3:true|5:false|6:false#-1,-1,1,0,-1,0 -1,-1,-1,0,0,-1#-1,-1,-1#"],
  ["lazy_top_tree", {"n":7,"values":[0,6,-3,6,1,3,3],"ops":[["component_cluster",4],["make_root",1],["link",0,6],["link",1,2],["link",2,5],["get_vertex",0],["link",2,6],["subtree_apply",0,4,2,-4],["make_root",2]]}, "0:spine 1 off 0|2:true|3:true|4:true|5:0|6:true|7:false#-1,-1,6,0,-1,1 -1,-1,2,0,-1,0 -1,6,-1,0,2,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,2,1,-1,2 -1,-1,2,1,1,-1#-1,-1,2 -1,-1,-1 0,-1,-1 -1,1,-1#3"],
  ["dynamic_subtree_aggregate", {"n":4,"values":[-6,1,-2,-9],"ops":[["path_prod",3,2],["path_prod",3,2],["subtree_prod",3,2],["subtree_prod",3,2],["link",0,3],["get",0],["path_prod",1,0],["link",2,1],["subtree_apply",2,1,5]]}, "0:nullopt|1:nullopt|2:nullopt|3:nullopt|4:true|5:-6|6:nullopt|7:true|8:true#3,-1,-1,0,-1,-1 2,-1,-1,0,-1,-1 -1,-1,1,0,-1,-1 -1,-1,0,0,-1,-1#-1,-1,-1#0"],
  ["fully_dynamic_tree_dp", {"n":4,"values":[2,1,0,3],"ops":[["link",0,3],["link",1,0],["query",1],["subtree_query",2,1],["subtree_query",2,1],["subtree_query",2,1],["cut",3,2]]}, "0:true|1:true|2:10|3:nullopt|4:nullopt|5:nullopt|6:false#-1,-1,1,0,-1,-1 0,-1,3,1,-1,-1 -1,-1,-1,0,-1,-1 -1,1,-1,0,-1,-1#-1,-1,-1#0"],
  ["virtual_tree", {"n":10,"edges":[[5,8],[8,2],[0,6],[7,2],[1,2],[5,3],[2,4],[9,3],[0,1]],"root":1,"important":[3]}, "3|-1|0|0|1"],
  ["dsu_on_tree", {"n":7,"edges":[[2,0],[0,6],[4,0],[0,5],[1,0],[2,3]],"root":6,"colors":[1,0,3,2,1,0,3]}, "4 1 2 1 1 1 4|10|10"],
  ["tree_hash", {"n":0,"edges":[],"root":0,"kind":"unrooted"}, "0,0,0"],
  ["tree_center", {"n":1,"edges":[],"kind":"unweighted"}, "0|0"],
  ["prufer_code", {"kind":"encode","n":8,"edges":[[0,3],[7,2],[0,1],[5,1],[3,6],[2,1],[1,4]]}, "1 1 3 0 1 2"],
  ["rerooted_subtree", {"n":4,"edges":[[2,1],[2,3],[1,0]],"root":2,"ops":[["intervals",0,3],["intervals",2,1]]}, "2 1 0 3|2 2 2 3|[3, 4)|[1, 3)"],
  ["tree_isomorphism", {"n":6,"edges":[[1,3],[2,1],[0,1],[5,3],[3,4]],"m":6,"edges_b":[[4,1],[0,4],[2,4],[5,1],[1,3]]}, "1|3 1 5 4 0 2"],
  ["tree_distance_distribution", {"n":8,"edges":[[0,1],[3,1],[3,5],[2,0],[5,7],[6,0],[0,4]]}, "0 7 9 5 4 3 0 0"],
  ["contour_query", {"n":4,"edges":[[0,1],[3,0],[0,2]],"kind":"sum","ops":[["sum",0,6,3],["sum",0,1,2]]}, "|0:0|1:0"],
  ["static_top_tree", {"n":5,"edges":[[2,0],[0,1],[4,0],[0,3]],"root":4,"values":[-8,4,4,-9,-2],"ops":[["component_prod",1]]}, "vertex,7,-1,8,0,0,-1 vertex,-1,-1,5,1,1,-1 vertex,-1,-1,8,2,2,-1 vertex,-1,-1,6,3,3,-1 vertex,-1,-1,9,4,4,-1 edge,1,-1,7,0,0,1 edge,3,-1,7,0,0,3 rake,5,6,0,0,0,-1 compress,0,2,9,0,2,0 compress,4,8,-1,4,2,2|2 1 3 5 6 7 0 4 8 9|9|0:-11"],
  ["dynamic_rerooting", {"n":7,"edges":[[1,3,5],[5,2,7],[0,1,6],[4,2,0],[0,3,0],[2,0,1],[4,6,0]],"values":[2,1,2,1,0,3,2],"ops":[["set_vertex",6,4],["set_vertex",5,5],["query",3],["set_vertex",5,2],["set_edge_cost",5,1],["set_edge_cost",3,7]]}, "ERR"],
  ["dynamic_tree_diameter", {"n":2,"edges":[],"ops":[["component_diameter",0],["diameter"]]}, "|0:0 0 0|1:0 0 0"],
  ["rooted", {"n":3,"edges":[[2,0,-3],[0,1,4]],"root":1}, "1 -1 0|1 0 2|2 3 1|1 0 2|3 3 3|1 0 2|2 0 1|4 0 1|1"],
  ["euler", {"n":3,"edges":[[2,0,-3],[0,1,4]],"root":1}, "1 0 2 0 1|1 0 0 1|1 0 2|3 4 2"],
  ["rerooting", {"n":3,"edges":[[2,0,-3],[0,1,4]],"root":1}, "3,1 3,5 3,-2"],
  ["dp", {"n":3,"edges":[[2,0,-3],[0,1,4]],"root":1}, "2,1 3,2 1,1"],
  ["lca", {"n":3,"edges":[[2,0,-3],[0,1,4]],"root":1,"s":0,"t":1,"k":10}, "1|4|0 1|-1"],
  ["diameter", {"n":7,"edges":[[3,5,0],[6,1,7],[0,1,2],[2,1,3],[1,3,6],[4,3,9]]}, "22|4 3 1 6|5 4 1"],
  ["lifting", {"n":9,"next":[2,7,2,7,4,3,2,7,6],"s":2,"k":"18446744073709551615"}, "2|64"],
  ["link_cut_tree", {"monoid":"sum","values":["-1","-8","7","6","7","-4"],"ops":[["kth_on_path",4,5,2],["link",0,3],["get",0],["connected",1,2],["set",3,"5"],["path_prod",3,4],["path_prod",3,4],["set",1,"-9"]]}, "0:-1|1:true|2:-1|3:false|5:nullopt|6:nullopt#-1,-1,3,0 -1,-1,-1,0 -1,-1,-1,0 -1,-1,-1,0 -1,-1,-1,0 -1,-1,-1,0"],
  ["euler_tour_tree", {"n":4,"values":[1,-1,-2,1],"ops":[["link",2,1],["make_root",2],["set",3,1],["set",3,0],["component_prod",3]]}, "0:true|4:0#-1,-1,-1 -1,5,4 -1,-1,4 -1,-1,-1 2,1,-1 -1,-1,1"],
  ["dynamic_top_tree", {"n":7,"values":[5,4,3,2,3,6,3],"ops":[["get_vertex",1],["component_cluster",3],["link",5,0],["cut",3,3],["link",2,4]]}, "0:4|1:len1 m2 上0 下0|2:true|3:false|4:true#-1,5,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,4,0,-1,-1 -1,-1,-1,0,-1,-1 -1,2,-1,0,-1,-1 -1,-1,0,0,-1,-1 -1,-1,-1,0,-1,-1##"],
  ["lazy_top_tree", {"n":7,"values":[-6,-7,0,1,9,-7,4],"ops":[["link",5,4],["link",4,2],["set_vertex",0,9],["link",0,6],["cut",0,2],["component_apply",0,3,0],["subtree_apply",1,0,2,-4]]}, "0:true|1:true|3:true|4:false|6:false#-1,-1,-1,0,2,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,1,-1 -1,-1,-1,0,-1,-1 -1,-1,2,0,0,1 -1,-1,4,0,-1,0 -1,-1,0,1,-1,2#-1,-1,-1 -1,-1,-1 -1,-1,-1#"],
  ["dynamic_subtree_aggregate", {"n":3,"values":[5,-8,-8],"ops":[["link",0,0],["link",1,2],["link",1,1],["link",1,0],["component_prod",0]]}, "0:false|1:true|2:false|3:true|4:-11#-1,-1,-1,0,1,-1 -1,-1,0,0,0,1 -1,-1,1,1,-1,0#-1,-1,-1 -1,-1,-1#"],
  ["fully_dynamic_tree_dp", {"n":7,"values":[1,0,3,2,1,0,3],"ops":[["query",3],["cut",4,2],["connected",6,4],["connected",6,0],["query",4],["cut",3,1],["query",5]]}, "0:3|1:false|2:false|3:false|4:2|5:false|6:1#-1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1##"],
  ["virtual_tree", {"n":3,"edges":[[2,0],[0,1]],"root":2,"important":[1]}, "1|-1|0|0|1"],
  ["dsu_on_tree", {"n":1,"edges":[],"root":0,"colors":[3]}, "1|1|1"],
  ["tree_hash", {"n":8,"edges":[[0,1],[6,4],[2,3],[7,5],[4,5],[4,0],[0,2]],"root":3,"kind":"unrooted"}, "8,715364266,271219185"],
  ["tree_center", {"n":2,"edges":[[1,0,2]],"kind":"weighted"}, "0 1|2|2|-1|0|1|0|2"],
  ["prufer_code", {"kind":"decode","n":6,"code":[4,1,4,1]}, "0-4 2-1 3-4 4-1 1-5"],
  ["rerooted_subtree", {"n":3,"edges":[[2,0],[0,1]],"root":0,"ops":[["intervals",2,1],["intervals",1,1]]}, "0 2 1|0 1 0|[2, 3)|[0, 3)"],
  ["tree_isomorphism", {"n":1,"edges":[],"m":1,"edges_b":[]}, "1|0"],
  ["tree_distance_distribution", {"n":0,"edges":[]}, ""],
  ["contour_query", {"n":4,"edges":[[0,1],[3,2],[0,2]],"kind":"sum","ops":[]}, ""],
  ["static_top_tree", {"n":1,"edges":[],"root":0,"values":[-5],"ops":[["component_prod",0],["component_prod",0],["component_prod",0],["component_prod",0],["component_prod",0]]}, "vertex,-1,-1,-1,0,0,-1|0|0|0:-5|1:-5|2:-5|3:-5|4:-5"],
  ["dynamic_rerooting", {"n":7,"edges":[[2,0,2],[0,1,5],[6,4,-1],[1,3,0],[4,2,7],[3,5,4]],"values":[5,4,3,4,5,2,1],"ops":[["set_edge_cost",2,0]]}, ""],
  ["dynamic_tree_diameter", {"n":1,"edges":[],"ops":[["component_diameter",0],["component_diameter",0],["component_diameter",0],["component_diameter",0],["component_diameter",0]]}, "|0:0 0 0|1:0 0 0|2:0 0 0|3:0 0 0|4:0 0 0"],
  ["rooted", {"n":3,"edges":[[2,0,0],[0,1,-2]],"root":2}, "2 0 -1|1 2 0|2 1 3|1 2 0|3 3 3|2 0 1|1 0 2|0 -2 0|2"],
  ["euler", {"n":3,"edges":[[2,0,0],[0,1,-2]],"root":2}, "2 0 1 0 2|0 1 1 0|1 2 0|3 2 4"],
  ["rerooting", {"n":3,"edges":[[2,0,0],[0,1,-2]],"root":2}, "3,-2 3,-4 3,-2"],
  ["dp", {"n":3,"edges":[[2,0,0],[0,1,-2]],"root":2}, "2,1 1,1 3,2"],
  ["lca", {"n":3,"edges":[[2,0,0],[0,1,-2]],"root":2,"s":1,"t":0,"k":4}, "0|-2|1 0|-1"],
  ["diameter", {"n":9,"edges":[[3,7,0],[2,1,9],[2,3,4],[8,1,1],[2,5,4],[6,3,3],[0,1,2],[4,1,7]]}, "23|6 3 2 1 4|5 2 1 7"],
  ["lifting", {"n":3,"next":[2,1,0],"s":1,"k":"18446744073709551613"}, "1|64"],
  ["link_cut_tree", {"monoid":"sum","values":["-9","0"],"ops":[["link",1,0],["connected",1,0],["connected",1,0],["path_prod",1,0],["link",0,1],["link",1,0],["connected",1,0],["link",0,1]]}, "0:true|1:true|2:true|3:-9|4:false|5:false|6:true|7:false#-1,1,-1,0 -1,-1,0,0"],
  ["euler_tour_tree", {"n":3,"values":[8,-1,-8],"ops":[["connected",0,0],["connected",2,0],["link",1,1],["link",0,1],["component_prod",2],["get",0],["component_prod",2]]}, "0:true|1:false|2:false|3:true|4:-8|5:8|6:-8#-1,4,-1 3,-1,4 -1,-1,-1 -1,-1,1 1,-1,0"],
  ["dynamic_top_tree", {"n":1,"values":[7],"ops":[["link",0,0],["cut",0,0],["component_cluster",0],["cut",0,0],["path_cluster",0,0]]}, "0:false|1:false|2:len1 m7 上0 下0|3:false|4:len1 m7 上0 下0#-1,-1,-1,0,-1,-1##"],
  ["lazy_top_tree", {"n":2,"values":[7,6],"ops":[["component_cluster",1],["get_vertex",0],["set_vertex",1,5]]}, "0:spine 6 off 0|1:7#-1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1##"],
  ["dynamic_subtree_aggregate", {"n":8,"values":[-3,-6,7,2,-5,1,3,-9],"ops":[["path_prod",3,6],["link",0,7],["link",1,4]]}, "0:nullopt|1:true|2:true#-1,-1,7,0,-1,-1 -1,-1,4,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,0,-1,0,-1,-1##"],
  ["fully_dynamic_tree_dp", {"n":4,"values":[2,1,0,3],"ops":[["link",0,3],["subtree_query",0,3],["make_root",0]]}, "0:true|1:4#-1,-1,-1,0,0,-1 -1,-1,-1,0,-1,-1 -1,-1,-1,0,-1,-1 -1,-1,0,0,-1,0#-1,-1,-1#"]
];
const join = xs => xs.join(" ");
const errText = x => (typeof x === "string" && x.startsWith("例外") ? "ERR" : x);
const answersText = answers => Object.keys(answers).map(k => `${k}:${answers[k]}`).join("|");
const opAnswers = answers => Object.keys(answers).map(k => `|${k}:${errText(answers[k])}`).join("");
const CORE = new Set(["rooted", "lca", "euler", "rerooting", "dp", "diameter", "lifting"]);
function asCpp(mode, x) {
  if (CORE.has(mode)) {
    const tr = Core.run({mode, ...x, k: x.k === undefined ? "0" : String(x.k)}), f = tr.frames.at(-1), t = tr.tree;
    if (mode === "rooted") return [t.parent, t.depth, t.sub, t.tin, t.tout, t.pre, t.post, t.dist, t.roots].map(join).join("|");
    if (mode === "lca") { if (f.result === -1) return "-1"; const d = t.dist; return [f.result, d[x.s] + d[x.t] - 2 * d[f.result], join(f.path), x.k < f.path.length ? f.path[x.k] : -1].join("|"); }
    if (mode === "euler") return [t.walk, t.edgeWalk, t.first, t.last].map(join).join("|");
    if (mode === "rerooting") return f.answers.map(a => `${a.count},${a.sum}`).join(" ");
    if (mode === "dp") return f.values.map(a => `${a.white},${a.black}`).join(" ");
    if (mode === "diameter") return [f.result, join(f.path), join(f.path.slice(1).map((v, i) => t.adj[f.path[i]].find(e => e.to === v).id))].join("|");
    return `${f.result}|${f.up.length}`;
  }
  const res = check(mode, x, run(mode)(x)), raw = res.raw;
  if (mode === "link_cut_tree" || mode === "euler_tour_tree") return `${answersText(res.answers)}#${raw.nodes.map(a => a.join(",")).join(" ")}`;
  if (D.ids.includes(mode)) {
    const s = raw.structure;
    return `${answersText(res.answers)}#${s.vertices.map(a => a.join(",")).join(" ")}#${s.rake.map(a => a.join(",")).join(" ")}#${s.spare.join(" ")}`;
  }
  switch (mode) {
    case "virtual_tree": return [raw.vertices, raw.parent, raw.roots, raw.edge_length, raw.marked].map(join).join("|");
    case "dsu_on_tree": return `${join(raw.answer)}|${raw.adds}|${raw.removes}`;
    case "tree_hash": return x.kind === "unrooted" ? raw.hash.join(",") : `${raw.hash.map(h => h.join(",")).join(" ")}|${join(raw.height)}|${join(raw.parent)}|${join(raw.roots)}`;
    case "tree_center": return x.kind === "weighted" ? [join(raw.vertices), raw.vertex_radius, raw.radius_twice, raw.vertex, raw.edge_id, raw.from, raw.to, raw.offset_twice].join("|") : `${raw.radius}|${join(raw.vertices)}`;
    case "prufer_code": return x.kind === "encode" ? join(raw.code) : raw.edges.map(([u, v]) => `${u}-${v}`).join(" ");
    case "rerooted_subtree": return [join(raw.pos), join(raw.head), ...x.ops.map((_, k) => errText(raw.answers[k]))].join("|");
    case "heavy_light_decomposition": return [join(raw.pos), join(raw.head), join(raw.heavy), ...x.ops.map((_, k) => raw.answers[k])].join("|");
    case "centroid_decomposition": return [raw.parent, raw.level, raw.component_size, raw.roots].map(join).join("|");
    case "tree_isomorphism": return `${raw.isomorphic}|${join(raw.mapping)}`;
    case "tree_distance_distribution": return join(raw.answer);
    case "contour_query": case "dynamic_rerooting": return opAnswers(raw.answers);
    case "dynamic_tree_diameter": return Object.keys(raw.answers).map(k => `|${k}:${errText(raw.answers[k]).replace(/^(\S+) \((\d+), (\d+)\)$/, "$1 $2 $3")}`).join("");
    case "static_top_tree": return `${raw.nodes.map(a => a.join(",")).join(" ")}|${join(raw.order)}|${join(raw.roots)}${opAnswers(raw.answers)}`;
  }
  throw new Error(mode);
}
const seenModes = new Set();
for (const [mode, input, expected] of FIXTURES) {
  seenModes.add(mode);
  let got;
  try { got = asCpp(mode, input); } catch (e) { if (!/C\+\+|invalid_argument|閉路|連結/.test(e.message)) throw e; got = "ERR"; }
  assert.equal(String(got), expected, `${mode} ${JSON.stringify(input)}`);
}
assert.equal(seenModes.size, V.ids.length + D.ids.length + CORE.size, "どの図解にも C++ の記録がある");

// ---- 総当たり ---------------------------------------------------------------------------
// 森：辺の集合と、BFS の距離（辺の数・重み）、根からの部分木
function forest(n, {connected = false, weighted = false, wlo = 0, whi = 9} = {}) {
  const edges = [];
  for (let v = 1; v < n; v++) if (connected || random(6)) edges.push([v, random(v)]);
  for (let i = edges.length - 1; i > 0; i--) { const j = random(i + 1); [edges[i], edges[j]] = [edges[j], edges[i]]; }
  return edges.map(([u, v]) => (random(2) ? [u, v] : [v, u])).map(([u, v]) => (weighted ? [u, v, wlo + random(whi - wlo + 1)] : [u, v]));
}
function adjOf(n, edges) { const adj = range(0, n).map(() => []); edges.forEach(([u, v, w = 1]) => { adj[u].push([v, w]); adj[v].push([u, w]); }); return adj; }
function bfs(adj, s, weighted = false) {
  const dist = Array(adj.length).fill(null), parent = Array(adj.length).fill(-1), order = [s];
  dist[s] = 0;
  for (let i = 0; i < order.length; i++) for (const [to, w] of adj[order[i]]) if (dist[to] === null) { dist[to] = dist[order[i]] + (weighted ? w : 1); parent[to] = order[i]; order.push(to); }
  return {dist, parent, order};
}
// 根 r で見た v の部分木：r から v への道の先にある頂点（v 自身を含む）
function subtreeOf(adj, r, v) { const {parent, order} = bfs(adj, r); return order.filter(u => { for (let x = u; x !== -1; x = parent[x]) if (x === v) return true; return false; }); }
function pathOf(adj, u, v) { if (!Number.isInteger(v) || v < 0 || v >= adj.length) return null; const {parent, dist} = bfs(adj, u); if (dist[v] === null) return null; const p = []; for (let x = v; x !== -1; x = parent[x]) p.push(x); return p.reverse(); }
// RootedTree の根：root の成分は root、ほかの成分は番号が最小の頂点
function forestRoots(adj, root) {
  const n = adj.length, rootOf = Array(n).fill(-1);
  for (const s of [root, ...range(0, n)]) if (rootOf[s] === -1) for (const u of bfs(adj, s).order) rootOf[u] = s;
  return rootOf;
}
const canon = (adj, v, p) => `(${adj[v].filter(([u]) => u !== p).map(([u]) => canon(adj, u, v)).sort().join("")})`;
const permutations = n => (n === 0 ? [[]] : permutations(n - 1).flatMap(p => range(0, n).map(i => [...p.slice(0, i), n - 1, ...p.slice(i)])));
let oracleRuns = 0;
const ORACLES = {
  heavy_light_decomposition() {
    const n = 1 + random(10), edges = forest(n), root = random(n), adj = adjOf(n, edges), rootOf = forestRoots(adj, root);
    const names = ["path", "path_edges", "lca", "subtree"];
    const ops = range(0, 1 + random(5)).map(() => { const name = names[random(4)]; return name === "subtree" ? [name, random(n)] : [name, random(n), random(n)]; });
    const raw = check("heavy_light_decomposition", {ops}, V.run("heavy_light_decomposition", {n, edges, root, ops})).raw, at = [];
    raw.pos.forEach((p, v) => { at[p] = v; });
    assert.deepEqual([...at].sort((a, b) => a - b), range(0, n), "pos は順列");
    const {parent, dist} = (() => { const parent = Array(n).fill(-1), dist = Array(n).fill(0); for (const r of new Set(rootOf)) { const b = bfs(adj, r); b.order.forEach(v => { parent[v] = b.parent[v]; dist[v] = b.dist[v]; }); } return {parent, dist}; })();
    // heavy path：重い子は pos が親の次。軽い辺の数は log2(n) 以下
    range(0, n).forEach(v => { if (raw.heavy[v] !== -1) { assert.equal(parent[raw.heavy[v]], v); assert.equal(raw.pos[raw.heavy[v]], raw.pos[v] + 1); } });
    range(0, n).forEach(v => { let light = 0; for (let x = v; parent[x] !== -1; x = parent[x]) if (raw.heavy[parent[x]] !== x) light++; assert.ok(2 ** light <= n, "軽い辺は log n 本以下"); });
    ops.forEach(([name, u, v], k) => {
      const answer = raw.answers[k];
      if (name === "subtree") { const [l, r] = answer.split(",").map(Number); assert.deepEqual(at.slice(l, r).sort((a, b) => a - b), subtreeOf(adj, rootOf[u], u).sort((a, b) => a - b)); return; }
      const path = rootOf[u] === rootOf[v] ? pathOf(adj, u, v) : null;
      if (name === "lca") { assert.equal(Number(answer), path ? path.reduce((best, x) => (dist[x] < dist[best] ? x : best), path[0]) : -1); return; }
      if (!path) { assert.equal(answer, "ERR"); return; }
      const segs = answer ? answer.split(" ").map(s => s.split(",").map(Number)) : [];
      const walk = segs.flatMap(([l, r, rev]) => (rev ? range(l, r).reverse() : range(l, r)).map(i => at[i]));
      const top = path.reduce((best, x) => (dist[x] < dist[best] ? x : best), path[0]);
      assert.deepEqual(walk, name === "path" ? path : path.filter(x => x !== top), "u から v への順");
      segs.forEach(([l, r]) => assert.ok(l < r, "空の区間は返さない"));
    });
  },
  centroid_decomposition() {
    const n = 1 + random(10), edges = forest(n), adj = adjOf(n, edges);
    const raw = check("centroid_decomposition", {}, V.run("centroid_decomposition", {n, edges})).raw;
    // 重心分解木の祖先：自分より level が小さい重心を取り除くと、自分の成分は親の重心の成分の一部
    const componentOf = (c) => { const removed = new Set(); for (let x = raw.parent[c]; x !== -1; x = raw.parent[x]) removed.add(x);
      const seen = new Set([c]), q = [c]; for (let i = 0; i < q.length; i++) for (const [to] of adj[q[i]]) if (!removed.has(to) && !seen.has(to)) { seen.add(to); q.push(to); } return [...seen]; };
    range(0, n).forEach(c => {
      const comp = componentOf(c);
      assert.equal(raw.component_size[c], comp.length, "component_size は成分の大きさ");
      const parts = adj[c].filter(([to]) => comp.includes(to)).map(([to]) => { const seen = new Set([c, to]), q = [to]; for (let i = 0; i < q.length; i++) for (const [x] of adj[q[i]]) if (comp.includes(x) && !seen.has(x)) { seen.add(x); q.push(x); } return seen.size - 1; });
      assert.ok(parts.every(s => 2 * s <= comp.length), "重心：残る部分は半分以下");
      assert.equal(raw.level[c], raw.parent[c] === -1 ? 0 : raw.level[raw.parent[c]] + 1);
      assert.ok(2 ** raw.level[c] <= n, "段数は log2(n) + 1 以下");
    });
    assert.deepEqual([...raw.roots].sort((a, b) => a - b), range(0, n).filter(c => raw.parent[c] === -1));
  },
  virtual_tree() {
    const n = 1 + random(10), edges = forest(n), root = random(n), important = range(0, random(7)).map(() => random(n));
    const res = check("virtual_tree", {n, edges, root, important}, V.run("virtual_tree", {n, edges, root, important})), raw = res.raw, adj = adjOf(n, edges), rootOf = forestRoots(adj, root);
    const anc = v => { const {parent} = bfs(adj, rootOf[v]), list = []; for (let x = v; x !== -1; x = parent[x]) list.push(x); return list; };
    const lca = (a, b) => (rootOf[a] !== rootOf[b] ? -1 : anc(a).find(x => anc(b).includes(x)));
    const set = new Set(important);
    for (const a of important) for (const b of important) { const w = lca(a, b); if (w !== -1) set.add(w); }
    assert.deepEqual([...raw.vertices].sort((a, b) => a - b), [...set].sort((a, b) => a - b), "LCA で閉じた集合");
    raw.vertices.forEach((v, i) => {
      const up = anc(v).slice(1).find(x => set.has(x));
      assert.equal(raw.parent[i] === -1 ? -1 : raw.vertices[raw.parent[i]], up === undefined ? -1 : up, "一番近い祖先が親");
      if (raw.parent[i] !== -1) { assert.ok(raw.parent[i] < i); assert.equal(raw.edge_length[i], anc(v).indexOf(raw.vertices[raw.parent[i]])); }
      assert.equal(raw.marked[i], Number(important.includes(v)));
    });
    assert.deepEqual(raw.roots, raw.parent.map((p, i) => (p === -1 ? i : -1)).filter(i => i >= 0));
  },
  dsu_on_tree() {
    const n = 1 + random(10), edges = forest(n), root = random(n), colors = range(0, n).map(() => random(4));
    const raw = check("dsu_on_tree", {}, V.run("dsu_on_tree", {n, edges, root, colors})).raw, adj = adjOf(n, edges), rootOf = forestRoots(adj, root);
    for (let v = 0; v < n; v++) assert.equal(raw.answer[v], new Set(subtreeOf(adj, rootOf[v], v).map(u => colors[u])).size);
    // 足す回数 = Σ (1 + 根までに通る軽い辺の数)。重い子は部分木が真に大きい最初の子（子は DFS の順）
    const t = V.rootedTree({n, edges: edges.map(([u, v]) => [u, v, 1]), adj: V.helpers.adjacency({n, edges: edges.map(([u, v]) => [u, v, 1])})}, root), heavy = Array(n).fill(-1);
    for (const v of t.preorder) { const p = t.parent[v]; if (p !== -1 && (heavy[p] === -1 || t.size[v] > t.size[heavy[p]])) heavy[p] = v; }
    let adds = 0;
    for (let v = 0; v < n; v++) { adds++; for (let x = v; t.parent[x] !== -1; x = t.parent[x]) if (heavy[t.parent[x]] !== x) adds++; }
    assert.equal(raw.adds, adds); assert.equal(raw.removes, adds);
  },
  tree_hash() {
    const n = 1 + random(9), edges = forest(n, {connected: true}), adj = adjOf(n, edges), root = random(n);
    const raw = check("tree_hash", {}, V.run("tree_hash", {n, edges, root, kind: "rooted"})).raw, {parent} = bfs(adj, root);
    const shape = v => canon(adj, v, parent[v]);
    for (let u = 0; u < n; u++) for (let v = 0; v < n; v++) assert.equal(raw.hash[u].join() === raw.hash[v].join(), shape(u) === shape(v), "同じ形 ⇔ 同じハッシュ");
    const perm = range(0, n); for (let i = n - 1; i > 0; i--) { const j = random(i + 1); [perm[i], perm[j]] = [perm[j], perm[i]]; }
    const other = edges.map(([u, v]) => [perm[u], perm[v]]);
    assert.deepEqual(V.run("tree_hash", {n, edges, kind: "unrooted"}).raw.hash, V.run("tree_hash", {n, edges: other, kind: "unrooted"}).raw.hash, "番号を付け替えても同じ");
    const edges2 = forest(n, {connected: true}), adj2 = adjOf(n, edges2), unrootedCanon = a => range(0, n).map(v => canon(a, v, -1)).sort()[0];
    assert.equal(V.run("tree_hash", {n, edges, kind: "unrooted"}).raw.hash.join() === V.run("tree_hash", {n, edges: edges2, kind: "unrooted"}).raw.hash.join(), unrootedCanon(adj) === unrootedCanon(adj2));
  },
  tree_center() {
    const n = 1 + random(9), edges = forest(n, {connected: true, weighted: true}), adj = adjOf(n, edges);
    const unit = V.run("tree_center", {n, edges, kind: "unweighted"}).raw, w = check("tree_center", {}, V.run("tree_center", {n, edges, kind: "weighted"})).raw;
    const ecc = weighted => range(0, n).map(v => Math.max(...bfs(adj, v, weighted).dist));
    const e1 = ecc(false), e2 = ecc(true), m1 = Math.min(...e1), m2 = Math.min(...e2), diameter = Math.max(...e2);
    assert.equal(unit.radius, m1); assert.deepEqual(unit.vertices, range(0, n).filter(v => e1[v] === m1));
    assert.equal(w.vertex_radius, m2); assert.deepEqual(w.vertices, range(0, n).filter(v => e2[v] === m2)); assert.equal(w.radius_twice, diameter);
    if (w.vertex !== -1) assert.equal(2 * e2[w.vertex], diameter);
    else {
      const [a, b, cost] = edges[w.edge_id];
      assert.ok([a, b].includes(w.from) && [a, b].includes(w.to) && w.from !== w.to && w.offset_twice > 0 && w.offset_twice < 2 * cost);
      const df = bfs(adj, w.from, true).dist, dt = bfs(adj, w.to, true).dist;
      assert.equal(Math.max(...range(0, n).map(u => Math.min(2 * df[u] + w.offset_twice, 2 * dt[u] + 2 * cost - w.offset_twice))), diameter, "辺の途中の点の離心度の 2 倍");
    }
  },
  prufer_code() {
    const n = 1 + random(9), edges = forest(n, {connected: true});
    const code = check("prufer_code", {}, V.run("prufer_code", {kind: "encode", n, edges})).raw.code;
    assert.equal(code.length, Math.max(0, n - 2));
    for (let v = 0; v < n; v++) if (n >= 2) assert.equal(code.filter(x => x === v).length, adjOf(n, edges)[v].length - 1, "出現回数 = 次数 − 1");
    const back = V.run("prufer_code", {kind: "decode", n, code}).raw.edges.map(([u, v]) => `${Math.min(u, v)}-${Math.max(u, v)}`).sort();
    assert.deepEqual(back, edges.map(([u, v]) => `${Math.min(u, v)}-${Math.max(u, v)}`).sort(), "decode(encode(木)) = 木");
    const random2 = range(0, Math.max(0, n - 2)).map(() => random(n)), decoded = V.run("prufer_code", {kind: "decode", n, code: random2}).raw.edges;
    assert.equal(decoded.length, n - 1);
    assert.deepEqual(V.run("prufer_code", {kind: "encode", n, edges: decoded}).raw.code, random2, "encode(decode(列)) = 列");
  },
  rerooted_subtree() {
    const n = 1 + random(10), edges = forest(n), root = random(n), adj = adjOf(n, edges), ops = range(0, 1 + random(4)).map(() => ["intervals", random(n), random(n)]);
    const res = check("rerooted_subtree", {ops}, V.run("rerooted_subtree", {n, edges, root, ops})), at = [];
    res.raw.pos.forEach((p, v) => { at[p] = v; });
    ops.forEach(([, r, v], k) => {
      if (bfs(adj, r).dist[v] === null) { assert.equal(res.answers[k], "例外 invalid_argument"); return; }
      const got = [...res.answers[k].matchAll(/\[(\d+), (\d+)\)/g)].flatMap(m => at.slice(Number(m[1]), Number(m[2])));
      assert.deepEqual(got.sort((a, b) => a - b), subtreeOf(adj, r, v).sort((a, b) => a - b), "根 r で見た v の部分木");
    });
  },
  tree_isomorphism() {
    const n = random(7), a = forest(n, {connected: true}), perm = range(0, n);
    for (let i = n - 1; i > 0; i--) { const j = random(i + 1); [perm[i], perm[j]] = [perm[j], perm[i]]; }
    const b = random(2) ? a.map(([u, v]) => [perm[u], perm[v]]) : forest(n, {connected: true});
    const raw = check("tree_isomorphism", {}, V.run("tree_isomorphism", {n, edges: a, m: n, edges_b: b})).raw, key = es => es.map(([u, v]) => `${Math.min(u, v)}-${Math.max(u, v)}`).sort().join();
    const iso = permutations(n).some(p => key(a.map(([u, v]) => [p[u], p[v]])) === key(b));
    assert.equal(raw.isomorphic, Number(iso));
    if (iso) assert.equal(key(a.map(([u, v]) => [raw.mapping[u], raw.mapping[v]])), key(b), "mapping で辺が対応する");
  },
  tree_distance_distribution() {
    const n = random(11), edges = forest(n), adj = adjOf(n, edges), expected = Array(n).fill(0);
    for (let u = 0; u < n; u++) bfs(adj, u).dist.forEach((d, v) => { if (v > u && d !== null) expected[d]++; });
    assert.deepEqual(check("tree_distance_distribution", {}, V.run("tree_distance_distribution", {n, edges})).raw.answer, expected);
  },
  contour_query() {
    const n = 1 + random(10), edges = forest(n), adj = adjOf(n, edges), kind = random(2) ? "add" : "sum", ops = [];
    for (let i = 0; i < 10; i++) { const v = random(n), t = random(4); ops.push(kind === "sum" ? (t === 0 ? ["add", v, random(19) - 9] : t === 1 ? ["set", v, random(19) - 9] : t === 2 ? ["get", v] : ["sum", v, random(9) - 2, random(9) - 2]) : (random(2) ? ["range_add", v, random(9) - 2, random(9) - 2, random(19) - 9] : ["get", v])); }
    const res = check("contour_query", {ops}, V.run("contour_query", {n, edges, kind, ops})), value = Array(n).fill(0), dist = range(0, n).map(v => bfs(adj, v).dist);
    ops.forEach(([name, v, a, b, c], k) => {
      const inRange = (u, l, r) => dist[v][u] !== null && l <= dist[v][u] && dist[v][u] < r;
      if (name === "add") value[v] += a; else if (name === "set") value[v] = a;
      else if (name === "sum") assert.equal(res.answers[k], range(0, n).filter(u => inRange(u, a, b)).reduce((s, u) => s + value[u], 0));
      else if (name === "range_add") { for (let u = 0; u < n; u++) if (inRange(u, a, b)) value[u] += c; }
      else assert.equal(res.answers[k], value[v]);
    });
  },
  static_top_tree() {
    const n = 1 + random(8), edges = forest(n), adj = adjOf(n, edges), values = range(0, n).map(() => random(19) - 9), ops = range(0, 8).map(() => (random(2) ? ["set_vertex", random(n), random(19) - 9] : ["component_prod", random(n)]));
    const res = check("static_top_tree", {ops}, V.run("static_top_tree", {n, edges, root: random(n), values: values.slice(), ops}));
    ops.forEach(([name, v, x], k) => { if (name === "set_vertex") values[v] = x; else assert.equal(res.answers[k], bfs(adj, v).order.reduce((s, u) => s + values[u], 0)); });
    assert.equal(res.raw.nodes.filter(x => x[0] === "vertex").length, n);
  },
  dynamic_rerooting() {
    const n = 1 + random(8), edges = forest(n, {weighted: true, wlo: -5}), values = range(0, n).map(() => random(6)), ops = [];
    for (let i = 0; i < 9; i++) { const t = random(3); ops.push(t === 0 || !edges.length ? ["query", random(n)] : t === 1 ? ["set_vertex", random(n), random(6)] : ["set_edge_cost", random(edges.length), random(15) - 5]); }
    const res = check("dynamic_rerooting", {ops}, V.run("dynamic_rerooting", {n, edges: edges.map(e => e.slice()), values: values.slice(), ops}));
    ops.forEach(([name, a, b], k) => {
      if (name === "set_vertex") values[a] = b; else if (name === "set_edge_cost") edges[a][2] = b;
      else { const d = bfs(adjOf(n, edges), a, true).dist; assert.equal(res.answers[k], d.reduce((s, x, u) => s + (x === null ? 0 : values[u] * x), 0)); }
    });
  },
  dynamic_tree_diameter() {
    const n = 1 + random(8), edges = forest(n, {weighted: true}), ops = [];
    for (let i = 0; i < 9; i++) { const t = random(3); ops.push(t === 0 && edges.length ? ["set_edge", random(edges.length), random(12) - 1] : t === 1 ? ["diameter"] : ["component_diameter", random(n)]); }
    const res = check("dynamic_tree_diameter", {ops}, V.run("dynamic_tree_diameter", {n, edges: edges.map(e => e.slice()), ops}));
    ops.forEach(([name, a, b], k) => {
      if (name === "set_edge") { if (b < 0) assert.equal(res.answers[k], "例外 invalid_argument"); else edges[a][2] = b; return; }
      const adj = adjOf(n, edges), dist = range(0, n).map(v => bfs(adj, v, true).dist), [, len, first, second] = res.answers[k].match(/^(\d+) \((\d+), (\d+)\)$/).map(Number);
      const pool = name === "diameter" ? range(0, n) : bfs(adj, a).order;
      assert.equal(len, Math.max(...pool.flatMap(u => pool.map(v => dist[u][v] ?? -1))));
      assert.ok(first <= second && dist[first][second] === len && pool.includes(first));
    });
  },
  link_cut_tree() {
    const n = 1 + random(8), monoid = random(2) ? "concat" : "sum", val = () => (monoid === "concat" ? "abcde"[random(5)] : String(random(19) - 9));
    const values = range(0, n).map(val), ops = [];
    for (let i = 0; i < 10; i++) { const r = random(10), u = random(n), v = random(n); ops.push(r < 4 ? ["link", u, v] : r < 5 ? ["cut", u, v] : [["connected", u, v], ["make_root", u], ["set", u, val()], ["get", u], ["path_prod", u, v], ["kth_on_path", u, v, random(6)]][random(6)]); }
    const res = check("link_cut_tree", {ops}, D.run("link_cut_tree", {monoid, values, ops})), cur = values.slice(), edges = [], show = x => (monoid === "concat" ? `"${x}"` : String(x));
    const has = (u, v) => edges.findIndex(([a, b]) => (a === u && b === v) || (a === v && b === u));
    ops.forEach(([name, u, v, x], k) => {
      const adj = adjOf(n, edges), path = pathOf(adj, u, v);
      if (name === "link") { assert.equal(res.answers[k], String(!path)); if (!path) edges.push([u, v]); }
      else if (name === "cut") { const i = has(u, v); assert.equal(res.answers[k], String(i >= 0)); if (i >= 0) edges.splice(i, 1); }
      else if (name === "connected") assert.equal(res.answers[k], String(!!path));
      else if (name === "set") cur[u] = v;
      else if (name === "get") assert.equal(res.answers[k], show(cur[u]));
      else if (name === "path_prod") assert.equal(res.answers[k], path ? show(monoid === "concat" ? path.map(w => cur[w]).join("") : path.reduce((s, w) => s + Number(cur[w]), 0)) : "nullopt");
      else if (name === "kth_on_path") assert.equal(res.answers[k], path && x < path.length ? path[x] : -1);
    });
  },
  euler_tour_tree() {
    const n = 1 + random(6), values = range(0, n).map(() => random(19) - 9), ops = [];
    for (let i = 0; i < 10; i++) { const r = random(10), u = random(n), v = random(n); ops.push(r < 4 ? ["link", u, v] : r < 5 ? ["cut", u, v] : [["connected", u, v], ["make_root", u], ["set", u, random(19) - 9], ["get", u], ["component_prod", u], ["component_size", u]][random(6)]); }
    const res = check("euler_tour_tree", {ops}, D.run("euler_tour_tree", {n, values: values.slice(), ops})), edges = [];
    const has = (u, v) => edges.findIndex(([a, b]) => (a === u && b === v) || (a === v && b === u));
    ops.forEach(([name, u, v], k) => {
      const adj = adjOf(n, edges), comp = bfs(adj, u).order;
      if (name === "link") { const ok = !comp.includes(v); assert.equal(res.answers[k], String(ok)); if (ok) edges.push([u, v]); }
      else if (name === "cut") { const i = has(u, v); assert.equal(res.answers[k], String(i >= 0)); if (i >= 0) edges.splice(i, 1); }
      else if (name === "connected") assert.equal(res.answers[k], String(comp.includes(v)));
      else if (name === "set") values[u] = v;
      else if (name === "get") assert.equal(res.answers[k], values[u]);
      else if (name === "component_prod") assert.equal(res.answers[k], comp.reduce((s, w) => s + values[w], 0));
      else if (name === "component_size") assert.equal(res.answers[k], comp.length);
    });
  }
};
// Top Tree の 4 件：森を総当たりで追いかけ、根付きの部分木・パス・成分の値と比べる
function topTreeOracle(mode, makeOps, verify) {
  const n = 1 + random(8), values = range(0, n).map(() => (mode === "fully_dynamic_tree_dp" ? random(4) : mode === "dynamic_top_tree" ? random(10) : random(19) - 9)), ops = [];
  for (let i = 0; i < 10; i++) { const r = random(10), u = random(n), v = random(n); ops.push(r < 4 ? ["link", u, v] : r < 5 ? ["cut", u, v] : makeOps(u, v)); }
  const res = check(mode, {ops}, D.run(mode, {n, values: values.slice(), ops})), edges = [], cur = values.slice();
  const has = (u, v) => edges.findIndex(([a, b]) => (a === u && b === v) || (a === v && b === u));
  ops.forEach((op, k) => {
    const [name, u, v] = op, adj = adjOf(n, edges), path = pathOf(adj, u, v);
    if (name === "link") { assert.equal(res.answers[k], String(!path)); if (!path) edges.push([u, v]); }
    else if (name === "cut") { const i = has(u, v); assert.equal(res.answers[k], String(i >= 0)); if (i >= 0) edges.splice(i, 1); }
    else if (name === "connected") assert.equal(res.answers[k], String(!!path));
    else if (name !== "make_root") verify({op, answer: res.answers[k], adj, path, cur, n});
  });
}
const nums = text => (text.match(/-?\d+/g) || []).map(Number);
const distSum = (adj, from, set, cur) => { const d = bfs(adj, from).dist; return set.reduce((s, x) => s + cur[x] * d[x], 0); };
ORACLES.dynamic_top_tree = () => topTreeOracle("dynamic_top_tree", (u, v) => [["set_vertex", u, random(10)], ["get_vertex", u], ["path_cluster", u, v], ["component_cluster", u], ["subtree_cluster", u, v]][random(5)],
  ({op: [name, u, v], answer, adj, path, cur}) => {
    if (name === "set_vertex") { cur[u] = v; return; }
    if (name === "get_vertex") { assert.equal(answer, String(cur[u])); return; }
    if ((name === "path_cluster" || name === "subtree_cluster") && !path) { assert.equal(answer, "nullopt"); return; }
    const comp = bfs(adj, u).order, mass = s => s.reduce((a, x) => a + cur[x], 0), [len, m, top, bottom] = nums(answer);
    if (name === "path_cluster") assert.deepEqual([len, m, top, bottom], [path.length, mass(comp), distSum(adj, u, comp, cur), distSum(adj, v, comp, cur)]);
    else if (name === "component_cluster") assert.deepEqual([m, top], [mass(comp), distSum(adj, u, comp, cur)]);
    else { const sub = subtreeOf(adj, u, v); assert.deepEqual([len, m, top, bottom], [1, mass(sub), distSum(adj, v, sub, cur), distSum(adj, v, sub, cur)]); }
  });
ORACLES.lazy_top_tree = () => topTreeOracle("lazy_top_tree", (u, v) => [["set_vertex", u, random(19) - 9], ["get_vertex", u], ["path_apply", u, v, random(5) - 2, random(9) - 4], ["subtree_apply", u, v, random(5) - 2, random(9) - 4],
  ["component_apply", u, random(5) - 2, random(9) - 4], ["path_cluster", u, v], ["component_cluster", u], ["subtree_cluster", u, v]][random(8)],
  ({op: [name, u, v, a, b], answer, adj, path, cur}) => {
    const total = s => s.reduce((x, y) => x + cur[y], 0), apply = (s, f, g) => s.forEach(x => { cur[x] = f * cur[x] + g; });
    if (name === "set_vertex") cur[u] = v;
    else if (name === "get_vertex") assert.equal(answer, String(cur[u]));
    else if (name === "component_apply") apply(bfs(adj, u).order, v, a);
    else if (name === "component_cluster") assert.equal(nums(answer).reduce((x, y) => x + y, 0), total(bfs(adj, u).order));
    else if (!path) assert.equal(answer, name.endsWith("apply") ? "false" : "nullopt");
    else if (name === "path_apply") { assert.equal(answer, "true"); apply(path, a, b); }
    else if (name === "subtree_apply") { assert.equal(answer, "true"); apply(subtreeOf(adj, u, v), a, b); }
    else {
      const [spine, off] = nums(answer), comp = bfs(adj, u).order;
      if (name === "path_cluster") assert.deepEqual([spine, off], [total(path), total(comp) - total(path)]);
      else assert.deepEqual([spine, off], [cur[v], total(subtreeOf(adj, u, v)) - cur[v]]);
    }
  });
ORACLES.dynamic_subtree_aggregate = () => topTreeOracle("dynamic_subtree_aggregate", (u, v) => [["set", u, random(19) - 9], ["get", u], ["subtree_prod", u, v], ["subtree_apply", u, v, random(19) - 9], ["component_prod", u],
  ["component_apply", u, random(19) - 9], ["path_prod", u, v], ["path_apply", u, v, random(19) - 9]][random(8)],
  ({op: [name, u, v, x], answer, adj, path, cur}) => {
    const total = s => s.reduce((a, y) => a + cur[y], 0), add = (s, d) => s.forEach(y => { cur[y] += d; });
    if (name === "set") cur[u] = v;
    else if (name === "get") assert.equal(answer, String(cur[u]));
    else if (name === "component_prod") assert.equal(answer, total(bfs(adj, u).order));
    else if (name === "component_apply") add(bfs(adj, u).order, v);
    else if (!path) assert.equal(answer, name.endsWith("apply") ? "false" : "nullopt");
    else if (name === "subtree_prod") assert.equal(answer, total(subtreeOf(adj, u, v)));
    else if (name === "subtree_apply") { assert.equal(answer, "true"); add(subtreeOf(adj, u, v), x); }
    else if (name === "path_prod") assert.equal(answer, total(path));
    else { assert.equal(answer, "true"); add(path, x); }
  });
ORACLES.fully_dynamic_tree_dp = () => topTreeOracle("fully_dynamic_tree_dp", (u, v) => [["set_vertex", u, random(5)], ["get_vertex", u], ["query", u], ["subtree_query", u, v]][random(4)],
  ({op: [name, u, v], answer, adj, path, cur}) => {
    // 重み付きの独立集合の数：選んだ頂点の重みの積の和（mod 998244353）
    const count = s => { let total = 0n; for (let mask = 0; mask < 1 << s.length; mask++) { const pick = s.filter((_, i) => (mask >> i) & 1); if (pick.some(a => adj[a].some(([b]) => pick.includes(b)))) continue; total += pick.reduce((p, a) => p * BigInt(cur[a]), 1n); } return String(total % 998244353n); };
    if (name === "set_vertex") cur[u] = v;
    else if (name === "get_vertex") assert.equal(answer, String(cur[u]));
    else if (name === "query") assert.equal(answer, count(bfs(adj, u).order));
    else assert.equal(answer, path ? count(subtreeOf(adj, u, v)) : "nullopt");
  });
for (const id of [...V.ids, ...D.ids]) {
  assert.ok(ORACLES[id], `${id} の総当たりがない`);
  for (let trial = 0; trial < 150; trial++) { ORACLES[id](); oracleRuns++; }
}

// ---- docs の使用例 ------------------------------------------------------------------------
const DOCS = [
  ["heavy_light_decomposition", {n: 5, edges: [[0, 1], [1, 2], [1, 3], [3, 4]], root: 0, ops: [["path", 0, 4], ["subtree", 1], ["path", 2, 4], ["lca", 2, 4]]}, r => {
    const value = [5, 1, 4, 2, 3], at = []; r.raw.pos.forEach((p, v) => { at[p] = v; });
    const sum = a => a.split(" ").filter(Boolean).reduce((s, x) => { const [l, rr] = x.split(",").map(Number); return s + at.slice(l, rr).reduce((t, v) => t + value[v], 0); }, 0);
    assert.deepEqual([sum(r.raw.answers[0]), sum(r.raw.answers[1]), r.answers[3]], [11, 10, 1]);
  }],
  ["centroid_decomposition", {n: 7, edges: range(0, 6).map(v => [v, v + 1])}, r => {
    assert.deepEqual([r.raw.roots[0], r.raw.component_size[r.raw.roots[0]]], [3, 7]);
    const chain = []; for (let c = 6; c !== -1; c = r.raw.parent[c]) chain.push(`${c}:${r.raw.level[c]}`);
    assert.equal(chain.join(" "), "6:2 5:1 3:0");
  }],
  ["virtual_tree", {n: 5, edges: [[0, 1], [1, 2], [1, 3], [3, 4]], root: 0, important: [2, 4, 4]}, r => assert.equal(r.raw.vertices.map((v, i) => `${v}:${r.raw.parent[i]}`).join(" "), "1:-1 2:0 4:0")],
  ["dsu_on_tree", {n: 4, edges: [[0, 1], [0, 2], [1, 3]], root: 0, colors: []}, r => assert.deepEqual(r.raw.answer, [4, 2, 1, 1])],
  ["tree_hash", {n: 3, edges: [[0, 1], [0, 2]], root: 0, kind: "rooted"}, r => assert.deepEqual(r.raw.hash[1], r.raw.hash[2])],
  ["tree_hash", {n: 3, edges: [[0, 1], [0, 2]], kind: "unrooted"}, r => assert.equal(r.raw.hash[0], 3)],
  ["tree_center", {n: 3, edges: [[0, 1, 2], [1, 2, 5]], kind: "unweighted"}, r => assert.equal(r.raw.vertices[0], 1)],
  ["tree_center", {n: 3, edges: [[0, 1, 2], [1, 2, 5]], kind: "weighted"}, r => assert.deepEqual([r.raw.vertices[0], r.raw.vertex_radius, r.raw.edge_id, r.raw.offset_twice, r.raw.radius_twice], [1, 5, 1, 7, 7])],
  ["prufer_code", {kind: "decode", n: 5, code: [3, 3, 1]}, r => assert.deepEqual(V.run("prufer_code", {kind: "encode", n: 5, edges: r.raw.edges}).raw.code, [3, 3, 1])],
  ["prufer_code", {kind: "decode", n: 2, code: []}, r => assert.equal(r.raw.edges.length, 1)],
  ["rerooted_subtree", {n: 5, edges: [[0, 1], [0, 2], [1, 3], [1, 4]], root: 0, ops: [["intervals", 3, 1]]}, r => {
    const at = []; r.raw.pos.forEach((p, v) => { at[p] = v; });
    assert.equal([...r.answers[0].matchAll(/\[(\d+), (\d+)\)/g)].flatMap(m => at.slice(Number(m[1]), Number(m[2]))).reduce((s, v) => s + v + 1, 0), 11);
  }],
  ["tree_isomorphism", {n: 3, edges: [[0, 1], [1, 2]], m: 3, edges_b: [[2, 0], [0, 1]]}, r => assert.equal(r.raw.isomorphic, 1)],
  ["contour_query", {n: 3, edges: [[0, 1], [1, 2]], kind: "sum", ops: [["add", 0, 5], ["add", 2, 7], ["sum", 1, 1, 2]]}, r => assert.equal(r.answers[2], 12)],
  ["tree_distance_distribution", {n: 3, edges: [[0, 1], [1, 2]]}, r => assert.deepEqual(r.raw.answer.slice(1), [2, 1])],
  ["static_top_tree", {n: 3, edges: [[0, 1], [1, 2]], root: 0, values: [1, 2, 3], ops: [["set_vertex", 1, 5], ["component_prod", 0]]}, r => assert.equal(r.answers[1], 9)],
  ["dynamic_rerooting", {n: 3, edges: [[0, 1, 2], [1, 2, 3]], values: [1, 1, 1], ops: [["query", 0], ["set_vertex", 2, 2], ["query", 1]]}, r => assert.deepEqual([r.answers[0], r.answers[2]], [7, 8])],
  ["dynamic_tree_diameter", {n: 3, edges: [[0, 1, 2], [1, 2, 3]], ops: [["set_edge", 0, 7], ["diameter"]]}, r => assert.equal(r.answers[1], "10 (0, 2)")],
  ["link_cut_tree", {monoid: "concat", values: ["a", "b", "c"], ops: [["link", 0, 1], ["link", 1, 2], ["path_prod", 2, 0], ["cut", 1, 2], ["connected", 0, 2]]}, r => assert.deepEqual([r.answers[2], r.answers[4]], ['"cba"', "false"])],
  ["link_cut_tree", {monoid: "sum", values: ["1", "2", "3"], ops: [["link", 0, 1], ["link", 1, 2], ["path_prod", 0, 2], ["cut", 1, 2], ["connected", 0, 2]]}, r => assert.deepEqual([r.answers[2], r.answers[4]], ["6", "false"])],
  ["euler_tour_tree", {n: 3, values: [1, 2, 3], ops: [["link", 0, 1], ["link", 1, 2], ["component_prod", 2], ["cut", 0, 1], ["component_prod", 2]]}, r => assert.deepEqual([r.answers[2], r.answers[4]], [6, 5])],
  ["dynamic_top_tree", {n: 4, values: [1, 2, 3, 4], ops: [["link", 0, 1], ["link", 1, 2], ["link", 1, 3], ["component_cluster", 0], ["cut", 1, 3], ["link", 2, 3], ["component_cluster", 0], ["subtree_cluster", 0, 2]]},
    r => assert.deepEqual([nums(r.answers[3])[2], nums(r.answers[6])[2], nums(r.answers[7])[1]], [16, 20, 7])],
  ["lazy_top_tree", {n: 4, values: [1, 2, 3, 4], ops: [["link", 0, 1], ["link", 1, 2], ["link", 1, 3], ["path_apply", 0, 2, 2, 1], ["subtree_apply", 0, 1, 0, 5], ["path_cluster", 0, 2], ["cut", 1, 3], ["link", 0, 3], ["component_cluster", 0]]},
    r => assert.deepEqual([nums(r.answers[5])[0], nums(r.answers[8]).reduce((a, b) => a + b, 0)], [13, 18])],
  ["dynamic_subtree_aggregate", {n: 4, values: [1, 2, 3, 4], ops: [["link", 0, 1], ["link", 1, 2], ["link", 1, 3], ["subtree_apply", 0, 1, 10], ["subtree_prod", 0, 1], ["cut", 1, 3], ["link", 0, 3], ["subtree_prod", 3, 0], ["path_prod", 2, 3]]},
    r => assert.deepEqual([r.answers[4], r.answers[7], r.answers[8]], [39, 26, 40])],
  ["fully_dynamic_tree_dp", {n: 4, values: [1, 1, 1, 1], ops: [["link", 0, 1], ["link", 1, 2], ["link", 1, 3], ["query", 0], ["cut", 1, 3], ["link", 2, 3], ["query", 3], ["set_vertex", 1, 0], ["query", 0]]},
    r => assert.deepEqual([r.answers[3], r.answers[6], r.answers[8]], ["9", "8", "6"])]
];
for (const [id, input, test] of DOCS) { try { test(check(id, input, run(id)(input))); } catch (e) { console.error("DOCS", id); throw e; } }

// ---- 誤った入力・C++ が例外を投げる入力 ---------------------------------------------------
const ERRORS = [
  ["heavy_light_decomposition", {n: 0, edges: [], root: 0, ops: []}], ["heavy_light_decomposition", {n: 3, edges: [[0, 1], [1, 2], [2, 0]], root: 0, ops: []}],
  ["heavy_light_decomposition", {n: 3, edges: [[0, 1]], root: 3, ops: []}], ["heavy_light_decomposition", {n: 3, edges: [[0, 1]], root: 0, ops: [["path", 0, 3]]}],
  ["heavy_light_decomposition", {n: 3, edges: [[0, 1]], root: 0, ops: [["subtree", 0, 1]]}], ["heavy_light_decomposition", {n: 11, edges: [], root: 0, ops: []}],
  ["centroid_decomposition", {n: 0, edges: []}], ["centroid_decomposition", {n: 3, edges: [[0, 1], [1, 2], [2, 0]]}], ["centroid_decomposition", {n: 2, edges: [[0, 0]]}],
  ["virtual_tree", {n: 0, edges: [], root: 0, important: []}], ["virtual_tree", {n: 3, edges: [[0, 1], [1, 2], [2, 0]], root: 0, important: [1]}],
  ["virtual_tree", {n: 3, edges: [[0, 1]], root: 3, important: []}], ["virtual_tree", {n: 3, edges: [[0, 1]], root: 0, important: [3]}],
  ["dsu_on_tree", {n: 3, edges: [[0, 1]], root: 0, colors: [1, 2]}], ["dsu_on_tree", {n: 2, edges: [[0, 0]], root: 0, colors: []}],
  ["tree_hash", {n: 3, edges: [[0, 1]], kind: "unrooted"}], ["tree_hash", {n: 2, edges: [[0, 1], [0, 1]], root: 0, kind: "rooted"}], ["tree_hash", {n: 2, edges: [], kind: "other"}],
  ["tree_center", {n: 3, edges: [[0, 1, 1]], kind: "unweighted"}], ["tree_center", {n: 2, edges: [[0, 1, -1]], kind: "weighted"}],
  ["prufer_code", {kind: "encode", n: 0, edges: []}], ["prufer_code", {kind: "encode", n: 3, edges: [[0, 1]]}], ["prufer_code", {kind: "decode", n: 0, code: []}],
  ["prufer_code", {kind: "decode", n: 4, code: [1]}], ["prufer_code", {kind: "decode", n: 3, code: [3]}],
  ["rerooted_subtree", {n: 3, edges: [[0, 1]], root: 0, ops: [["intervals", 0, 5]]}], ["rerooted_subtree", {n: 3, edges: [[0, 1]], root: 0, ops: [["other", 0]]}],
  ["tree_isomorphism", {n: 3, edges: [[0, 1]], m: 3, edges_b: [[0, 1], [1, 2]]}], ["tree_isomorphism", {n: 3, edges: [[0, 1], [1, 2]], m: 3, edges_b: [[0, 1]]}], ["tree_isomorphism", {n: 9, edges: [], m: 0, edges_b: []}],
  ["tree_distance_distribution", {n: 3, edges: [[0, 1], [1, 2], [0, 2]]}], ["tree_distance_distribution", {n: 11, edges: []}],
  ["contour_query", {n: 3, edges: [[0, 1]], kind: "sum", ops: [["range_add", 0, 0, 1, 1]]}], ["contour_query", {n: 3, edges: [[0, 1]], kind: "add", ops: [["sum", 0, 0, 1]]}],
  ["contour_query", {n: 3, edges: [[0, 1]], kind: "sum", ops: [["add", 3, 1]]}],
  ["static_top_tree", {n: 3, edges: [[0, 1]], root: 0, values: [1, 2], ops: []}], ["static_top_tree", {n: 9, edges: [], root: 0, values: range(0, 9), ops: []}],
  ["dynamic_rerooting", {n: 2, edges: [[0, 1, 1]], values: [1, 1], ops: [["set_edge_cost", 1, 3]]}], ["dynamic_rerooting", {n: 2, edges: [[0, 1, 1]], values: [-1, 1], ops: []}],
  ["dynamic_tree_diameter", {n: 2, edges: [[0, 1, -1]], ops: []}], ["dynamic_tree_diameter", {n: 0, edges: [], ops: []}],
  ["link_cut_tree", {monoid: "concat", values: [], ops: []}], ["link_cut_tree", {monoid: "sum", values: ["x"], ops: []}], ["link_cut_tree", {monoid: "max", values: ["1"], ops: []}],
  ["link_cut_tree", {monoid: "concat", values: ["a"], ops: [["set", 0, 1]]}], ["link_cut_tree", {monoid: "concat", values: ["abcd"], ops: []}],
  ["euler_tour_tree", {n: 2, values: [1], ops: []}], ["euler_tour_tree", {n: 7, values: range(0, 7), ops: []}], ["euler_tour_tree", {n: 2, values: [1, 2], ops: [["link", 0, 2]]}],
  ["dynamic_top_tree", {n: 2, values: [1, -1], ops: []}], ["lazy_top_tree", {n: 2, values: [1, 2], ops: [["path_apply", 0, 1, 10, 0]]}],
  ["dynamic_subtree_aggregate", {n: 2, values: [1, 2], ops: [["subtree_prod", 0]]}], ["fully_dynamic_tree_dp", {n: 2, values: [1, 2], ops: [["query", 2]]}],
  ["fully_dynamic_tree_dp", {n: 2, values: [1, 2], ops: range(0, 11).map(() => ["query", 0])}]
];
for (const [id, input] of ERRORS) assert.throws(() => run(id)(input), Error, `${id} ${JSON.stringify(input)} は例外になるはず`);

// ---- 手順の複製が独立している ---------------------------------------------------------------
for (const id of [...V.ids, ...D.ids]) {
  const input = DOCS.find(([x]) => x === id)[1], res = run(id)(input), before = JSON.stringify(res.steps.slice(1));
  const first = res.steps[0];
  first.panels.forEach(p => { if (p.graph) p.graph.edges.push([0, 0, "x", ""]); if (p.rows) p.rows.push(["x"]); if (p.strip) p.strip.push("x"); });
  Object.keys(first.state).forEach(k => { first.state[k] = "changed"; });
  assert.equal(JSON.stringify(res.steps.slice(1)), before, `${id}: 手順の複製が独立していない`);
}
console.log(`tree variants: ${FIXTURES.length} C++ fixtures (${seenModes.size} modes incl. tree/model.js), ${oracleRuns} brute-force runs, ${DOCS.length} docs examples, ${ERRORS.length} errors, ${checkedSteps} steps checked, snapshot independence passed`);
