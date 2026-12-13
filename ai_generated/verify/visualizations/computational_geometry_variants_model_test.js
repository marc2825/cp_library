"use strict";
// 計算幾何（computational_geometry）のページの 41 件を確かめる。
// ・作業中に C++（computational_geometry/*.hpp、all.hpp を読み込むドライバ）で出した値（下の CPP）と比べる。作業中は同じ比較を
//   乱択入力で約 5 万件（例外を含む）行い、すべて一致した。浮動小数点の値は相対 1e-7 まで、共通接線は法線がほぼ縦の直線の向きを揃えて比べる。
// ・ページの例がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP）。
// ・素朴な別実装と乱択で比べる：全点対・全格子点・単位格子の塗りつぶし・総当たりの包含判定・空の外接円・オイラーの公式など。
// ・入力の誤り、手順の形（図の座標が有限か）と独立性を確かめる。
// 基本の 12 件の計算そのものは computational_geometry_model_test.js（model.js）で確かめ、ここでは C++ の値と手順の形を確かめる。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/computational_geometry/";
global.NTModular = require("../../visualizations/number_theory_basic/modular_model.js");
global.OfflineQueryVariants = require("../../visualizations/offline_query/variants_model.js");
for (const [name, file] of [["CGKernel", "kernel"], ["GeometryModel", "model"], ["CGCore", "core_model"], ["CGCircles", "circle_model"], ["CGHulls", "hull_model"],
  ["CGRegions", "region_model"], ["CGStructures", "structure_model"], ["CGMisc", "misc_model"]]) global[name] = require(DIR + file + ".js");
global.Figures = {};
let page;
global.Viewer = {start: p => { page = p; }};
require(DIR + "app.js");
assert.equal(page.modes.length, 41);
const byId = Object.fromEntries(page.modes.map(m => [m.id, m]));
const copy = x => JSON.parse(JSON.stringify(x));
let seed = 20261213;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const ri = (lo, hi) => lo + random(hi - lo + 1);
const S = String;

let runs = 0, steps = 0;
const finite = v => typeof v === "number" && Number.isFinite(v);
function checkSteps(id, out) {
  assert.ok(out.steps.length, `${id}: steps`);
  assert.equal(out.steps[0].op, -1, `${id}: first step`);
  let lastOp = -1;
  for (const step of out.steps) {
    // 操作の列を読む図解（動的凸包・三角形の問い合わせ・長方形の追加）は、手順に操作の番号を付けて時間軸で分ける
    assert.ok(Number.isInteger(step.op) && step.op >= lastOp, `${id}: op ${step.op}`);
    lastOp = step.op;
    assert.ok(step.title && step.detail, `${id}: title and detail (${step.title})`);
    assert.ok(!/undefined|NaN|Infinity|\[object/.test(step.title + step.detail + JSON.stringify(step.state)), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(step.panels.some(p => p.geo || p.strip || p.columns), `${id}: a figure (${step.title})`);
    for (const panel of step.panels) {
      if (panel.geo) {
        const g = panel.geo;
        assert.ok(g.view.length === 4 && g.view.every(finite) && g.view[0] <= g.view[2] && g.view[1] <= g.view[3], `${id}: view ${g.view}`);
        for (const p of g.points) assert.ok(finite(p.x) && finite(p.y), `${id}: point (${step.title})`);
        for (const s of [...g.segments, ...g.lines]) assert.ok([s.x1, s.y1, s.x2, s.y2].every(finite), `${id}: segment (${step.title})`);
        for (const c of g.circles) assert.ok(finite(c.x) && finite(c.y) && finite(c.r) && c.r >= 0, `${id}: circle (${step.title})`);
        for (const q of g.polygons) assert.ok(q.points.every(([x, y]) => finite(x) && finite(y)), `${id}: polygon (${step.title})`);
      } else if (panel.columns) {
        for (const row of panel.rows) { assert.equal(row.length, panel.columns.length, `${id}: table row width (${panel.title})`); for (const v of row) assert.ok(typeof v === "string" || typeof v === "number"); }
      }
    }
    steps++;
  }
  runs++;
  return out;
}
const run = (id, input) => checkSteps(id, byId[id].run(copy(input)));
const excOf = e => { const m = /C\+\+ は (\w+) を投げます/.exec(e.message); if (!m) throw e; return `EXC ${m[1]}`; };
// C++ ドライバと同じ書式の値の列（数は文字列）。C++ の例外は「EXC 種類」
function raw(id, input) {
  let out;
  try { out = byId[id].run(copy(input)); } catch (e) { return excOf(e); }
  checkSteps(id, out);
  return out.raw.map(v => (typeof v === "number" ? S(v) : v)).join(" ");
}
const close = (a, b) => { const x = Number(a), y = Number(b); if (Number.isNaN(x) || Number.isNaN(y)) return a === b; return Math.abs(x - y) <= 1e-7 * Math.max(1, Math.abs(x), Math.abs(y)); };
// 共通接線：法線の x が丸め誤差ほどの直線は long double と double で向き（n と −n）と並び順が変わるので、y > 0 の向きに揃えて並べ替えて比べる
function tangents(t) {
  const head = t.slice(0, 2), lines = [];
  for (let i = 2; i + 7 <= t.length; i += 7) {
    let [nx, ny, off, ...rest] = t.slice(i, i + 7).map(Number);
    if (Math.abs(nx) <= 1e-12 && ny < 0) { nx = -nx; ny = -ny; off = -off; }
    if (Math.abs(nx) <= 1e-12) nx = 0;
    lines.push([nx, ny, off, ...rest]);
  }
  lines.sort((x, y) => x[0] - y[0] || x[1] - y[1] || x[2] - y[2]);
  return [...head, ...lines.flat().map(S)];
}
function same(id, got, want) {
  let a = got.split(" "), b = want.split(" ");
  if (id === "circle_tangents" && !got.startsWith("EXC") && !want.startsWith("EXC")) { a = tangents(a); b = tangents(b); }
  return a.length === b.length && a.every((x, i) => close(x, b[i]));
}

// ---- C++ の出力（作業中の乱択比較から、種類ごとに答え 3 件と例外の種類ごとに 1 件を選んだもの）------------------------------------
// 値の列は driver の書式：交点・凸包などは「個数 x y …」、有理数は「n」か「n/d」、円の面積などは浮動小数点。
const CPP = [
  ["vectors",{"arithmetic":"exact","epsilon":"1e-10","line":"-1 -6 -1 4","query":"1 -4"},"20 -20 -1"],
  ["vectors",{"arithmetic":"exact","epsilon":"1e-10","line":"1 2 2 2","query":"1 2"},"0 0 0"],
  ["vectors",{"arithmetic":"exact","epsilon":"1e-10","line":"-1 -6 0 -6","query":"4 3"},"5 9 1"],
  ["segments",{"arithmetic":"exact","epsilon":"1e-10","line":"4 -2 -4 -4","other":"-3 -4 -12 -6"},"0"],
  ["segments",{"arithmetic":"exact","epsilon":"1e-10","line":"-1 -5 6 -1","other":"-4 4 6 -1"},"1"],
  ["segments",{"arithmetic":"exact","epsilon":"1e-10","line":"-1 -1 -2 -6","other":"-1 -1 2 3"},"1"],
  ["lines",{"arithmetic":"exact","epsilon":"1e-10","line":"2 -3 5 -2","other":"3 4 6 -2"},"unique 41/7 -12/7"],
  ["lines",{"arithmetic":"exact","epsilon":"1e-10","line":"-2 4 -4 5","other":"1 -6 -6 1"},"unique -16 11"],
  ["lines",{"arithmetic":"exact","epsilon":"1e-10","line":"-5 0 4 -4","other":"4 1 13 -3"},"parallel"],
  ["lines",{"arithmetic":"exact","epsilon":"1e-10","line":"0 2 0 2","other":"-5 4 3 4"},"EXC invalid_argument"],
  ["projection",{"arithmetic":"exact","epsilon":"1e-10","line":"4 1 -5 -6","query":"3 6"},"29/5 12/5 104/5 26"],
  ["projection",{"arithmetic":"exact","epsilon":"1e-10","line":"6 5 -6 -1","query":"5 6"},"28/5 24/5 9/5 9/5"],
  ["projection",{"arithmetic":"exact","epsilon":"1e-10","line":"-3 -1 -1 6","query":"4 4"},"-61/53 290/53 1521/53 1521/53"],
  ["projection",{"arithmetic":"exact","epsilon":"1e-10","line":"1 1 1 1","query":"0 1"},"EXC invalid_argument"],
  ["robust_predicates",{"arithmetic":"floating","a":"0 0","b":"1 0","c":"0 1","d":"1 1"},"1 0"],
  ["robust_predicates",{"arithmetic":"exact","a":"-4 -1","b":"2 -3","c":"8 -5","d":"0 0"},"0 1"],
  ["robust_predicates",{"arithmetic":"exact","a":"0 -4","b":"-1 4","c":"3 1","d":"-3 -3"},"-1 -1"],
  ["hull",{"arithmetic":"floating","epsilon":"1e-10","points":"2 2\n3 2\n2 3","keep":false},"3 2 2 3 2 2 3"],
  ["hull",{"arithmetic":"exact","epsilon":"1e-10","points":"6 6\n1 1\n4 -6\n3 3","keep":true},"4 1 1 4 -6 6 6 3 3"],
  ["hull",{"arithmetic":"floating","epsilon":"0.5","points":"0 1\n1 0\n0 0\n1 3","keep":true},"4 0 0 1 0 1 3 0 1"],
  ["angle",{"arithmetic":"exact","epsilon":"1e-10","points":""},"0"],
  ["angle",{"arithmetic":"exact","epsilon":"1e-10","points":"1 4"},"1 1 4"],
  ["angle",{"arithmetic":"exact","epsilon":"1e-10","points":"0 1"},"1 0 1"],
  ["convex",{"arithmetic":"exact","epsilon":"1e-10","points":"3 1\n-2 2\n-1 -3","query":"3 1"},"1"],
  ["convex",{"arithmetic":"floating","epsilon":"1e-10","points":"1 2\n0 1","query":"6 -2"},"0"],
  ["convex",{"arithmetic":"floating","epsilon":"0","points":"3 3\n0 1","query":"0.25 5"},"0"],
  ["cut",{"arithmetic":"exact","epsilon":"1e-10","points":"0 0\n4 0\n4 3\n0 3","line":"2 1 -6 -6"},"3 6/7 0 4 0 4 11/4 121/28"],
  ["cut",{"arithmetic":"exact","epsilon":"1e-10","points":"0 0\n4 0\n4 3\n0 3","line":"3 -2 -6 6"},"3 0 0 3/4 0 0 2/3 1/4"],
  ["cut",{"arithmetic":"exact","epsilon":"1e-10","points":"0 0\n4 0\n4 3\n0 3","line":"4 -6 2 2"},"4 0 0 5/2 0 7/4 3 0 3 51/8"],
  ["cut",{"arithmetic":"exact","epsilon":"1e-10","points":"0 0\n4 0\n4 3\n0 3","line":"1 4 1 4"},"EXC invalid_argument"],
  ["calipers",{"arithmetic":"exact","epsilon":"1e-10","points":"0 0\n2 0\n1 2"},"5 0 2"],
  ["calipers",{"arithmetic":"exact","epsilon":"1e-10","points":"0 0\n1 0\n1 1\n0 1"},"2 0 2"],
  ["calipers",{"arithmetic":"floating","epsilon":"0.5","points":"0 0\n2 0\n1 2"},"5 0 2"],
  ["farthest_pair",{"points":[["-5","-4"],["-4","-4"],["-2","1"],["4","1"],["3","0"],["4","-5"]]},"106 0 3"],
  ["farthest_pair",{"points":[["4","1"],["0","4"],["-4","-1"],["1","-4"]]},"68 2 0"],
  ["farthest_pair",{"points":[["7","0"],["-3","6"],["-2","-7"]]},"170 1 2"],
  ["convex_layers",{"points":[]},""],
  ["convex_layers",{"points":[["0","-1"]]},"0"],
  ["convex_layers",{"points":[["3","-5"],["3","-1"],["4","5"],["-2","-5"],["6","-3"],["2","3"],["-5","0"]]},"0 1 0 0 0 1 0"],
  ["minkowski_sum",{"a":[["3","1"],["0","3"],["-3","1"],["-2","-2"],["2","-2"]],"b":[["-1","-5"]]},"5 -4 -4 -3 -7 1 -7 2 -4 -1 -2"],
  ["minkowski_sum",{"a":[["1","-3"],["5","2"],["3","3"],["-5","4"]],"b":[["-5","-4"],["-1","-3"],["3","-1"]]},"7 -10 0 -4 -7 0 -6 4 -4 8 1 6 2 -2 3"],
  ["minkowski_sum",{"a":[["7","1"],["-5","5"],["-2","-7"]],"b":[["-4","-4"]]},"3 -9 1 -6 -11 3 -3"],
  ["convex_polygon_intersection",{"a":[["4","-4"],["3","2"],["-4","-3"]],"b":[["2","1"],["-1","1"],["-1","-2"]]},"4 -1 -2 2 1 8/5 1 -1 -6/7"],
  ["convex_polygon_intersection",{"a":[["-1","0"]],"b":[["-3","2"],["1","2"],["1","6"],["-3","6"]]},"0"],
  ["convex_polygon_intersection",{"a":[["4","-4"],["1","1"],["-5","-4"]],"b":[["1","0"],["1","0"],["1","1"],["1","1"]]},"2 1 0 1 1"],
  ["convex_farthest_neighbors",{"vertices":[["1","-1"]]},"0 0"],
  ["convex_farthest_neighbors",{"vertices":[["3","0"],["-1","3"],["-3","-1"],["0","-3"]]},"2 37 3 37 0 37 1 37"],
  ["convex_farthest_neighbors",{"vertices":[["2","0"],["6","0"],["6","4"],["2","4"]]},"2 32 3 32 0 32 1 32"],
  ["convex_farthest_neighbors",{"vertices":[["0","0"],["0","0"],["0","2"],["0","2"]]},"EXC invalid_argument"],
  ["half_plane_intersection",{"lines":[],"lower":"-2 5","upper":"-2 9"},"2 -2 5 -2 9 0"],
  ["half_plane_intersection",{"lines":[],"lower":"4 5","upper":"8 5"},"2 4 5 8 5 0"],
  ["half_plane_intersection",{"lines":[["5","-2","2","1"],["5","-1","-3","4"]],"lower":"-2 5","upper":"4 5"},"0 0"],
  ["half_plane_intersection",{"lines":[],"lower":"-2 3","upper":"2 0"},"EXC invalid_argument"],
  ["dynamic_convex_hull",{"block_size":"2","ops":[["erase","-2","1"],["insert","1","3"]]},"0 -"],
  ["dynamic_convex_hull",{"block_size":"1","ops":[["support","-1","1"],["insert","-1","2"],["insert","3","-3"]]},"nullopt - -"],
  ["dynamic_convex_hull",{"block_size":"128","ops":[["insert","3","0"],["contains","-1","2"]]},"- 0"],
  ["dynamic_convex_hull",{"block_size":"0","ops":[]},"EXC invalid_argument"],
  ["geometry3d",{"points":[["1","1","3"],["-2","2","0"],["1","1","3"],["3","1","3"],["1","3","2"],["-2","-2","0"],["1","-1","0"]]},"3 8 0,1,2 0,3,1 1,3,4 2,1,4 0,2,5 2,4,5 3,0,5 4,3,5 - 41/3"],
  ["geometry3d",{"points":[["0","1","1"]]},"0 0 0 0"],
  ["geometry3d",{"points":[]},"-1 0 - 0"],
  ["area",{"arithmetic":"exact","epsilon":"1e-10","points":"5 0\n1 5\n-3 4\n-5 0\n-1 -5\n4 -3"},"127 127/2"],
  ["area",{"arithmetic":"exact","epsilon":"1e-10","points":"5 1\n-3 4\n-1 -5"},"66 33"],
  ["area",{"arithmetic":"exact","epsilon":"1e-10","points":""},"0 0"],
  ["inside",{"arithmetic":"floating","epsilon":"1e-10","points":"5 0\n-3 4\n-2 -5","query":"1 5"},"0"],
  ["inside",{"arithmetic":"exact","epsilon":"1e-10","points":"0 0","query":"-5 4"},"0"],
  ["inside",{"arithmetic":"exact","epsilon":"1e-10","points":"3 3","query":"1 -4"},"0"],
  ["polygon_centroid",{"polygon":[["-3","0"],["3","2"]]},"nullopt"],
  ["polygon_centroid",{"polygon":[["2","-4"],["4","-4"],["4","-1"],["2","-1"]]},"3 -5/2"],
  ["polygon_centroid",{"polygon":[["-1","-4"],["3","-4"],["3","0"],["-1","0"]]},"1 -2"],
  ["pick",{"polygon":[["-1","-2"],["3","-2"],["3","1"],["-1","1"]]},"6 14"],
  ["pick",{"polygon":[["4","1"],["-1","4"],["-4","-1"],["0","-4"]]},"32 4"],
  ["pick",{"polygon":[["2","-5"],["-5","-3"],["-1","-3"]]},"2 6"],
  ["pick",{"polygon":[]},"EXC invalid_argument"],
  ["pick",{"polygon":[["-2","1"],["2","1"],["2","1"],["-2","1"]]},"EXC domain_error"],
  ["rational_lattice",{"vertices":[],"max_columns":"1000000"},"0 0"],
  ["rational_lattice",{"vertices":[["11/3","6"]],"max_columns":"6"},"0 0"],
  ["rational_lattice",{"vertices":[],"max_columns":"0"},"0 0"],
  ["rational_lattice",{"vertices":[["10/4","-5"],["6/4","-4"]],"max_columns":"0"},"EXC length_error"],
  ["triangle_point_count",{"points":[["1","-3"],["-3","2"],["-4","1"],["-1","0"],["-3","-4"],["-2","-4"],["-3","1"],["-4","3"],["-3","0"],["3","-3"],["-5","1"],["-1","-2"],["-2","-1"],["-1","0"],["3","-2"],["-6","6"],["-4","-5"],["2","5"],["-2","2"],["0","3"],["-3","-1"],["-2","2"],["-2","-3"],["5","-5"]],"queries":[["3","-1","-2","5","7","-1","0"]]},"1"],
  ["triangle_point_count",{"points":[["-4","-4"],["0","-1"],["2","3"],["-2","0"],["-5","4"],["-3","2"],["3","4"],["3","-2"]],"queries":[["-2","3","-1","-4","-4","-3","1"],["-2","-6","-6","-5","3","5","1"],["-6","7","2","-1","5","-7","0"]]},"1 3 0"],
  ["triangle_point_count",{"points":[["0","-1"],["-2","-3"],["1","-3"],["2","-3"],["-4","1"],["-1","1"],["-1","3"],["5","0"],["-3","3"],["4","0"]],"queries":[["6","5","0","-7","-7","-1","0"],["-2","-6","7","-5","-5","-3","0"]]},"4 0"],
  ["polygon_triangulation",{"polygon":[["0","0"],["4","0"],["4","4"],["2","2"],["0","4"]]},"3 1,2,3 3,4,0 0,1,3"],
  ["polygon_triangulation",{"polygon":[["1","1"],["-2","2"],["-1","0"],["2","-2"]]},"2 3,0,1 1,2,3"],
  ["polygon_triangulation",{"polygon":[["-1","-3"]]},"0"],
  ["polygon_triangulation",{"polygon":[["-1","3"],["2","-3"],["1","1"],["-2","3"],["1","2"]]},"EXC invalid_argument"],
  ["polygon_union_area",{"polygons":[["0","-1","2","-1","2","3","0","3"]]},"8"],
  ["polygon_union_area",{"polygons":[["3","0","0","4","-3","0","1","-4"]]},"24"],
  ["polygon_union_area",{"polygons":[["0","0","2","0"],["0","-3","2","-3","2","0","0","0"]]},"6"],
  ["minimum_enclosing_circle",{"points":[["-4","0"],["-4","3"]],"seed":"0","epsilon":"1e-10"},"-4 1.5 1.5"],
  ["minimum_enclosing_circle",{"points":[],"seed":"0","epsilon":"0"},"nullopt"],
  ["minimum_enclosing_circle",{"points":[["0","3"],["1","5"]],"seed":"317731857","epsilon":"0"},"0.5 4 1.1180339887498949"],
  ["minimum_enclosing_circle",{"points":[["1","0"],["5","1"],["1","5"]],"seed":"1","epsilon":"-0.5"},"EXC invalid_argument"],
  ["circle_intersection",{"kind":"circles","a":"-2 4 2","b":"3 -4 0","epsilon":"0.5"},"0 0"],
  ["circle_intersection",{"kind":"circles","a":"3 -3 0","b":"4 4 0","epsilon":"0"},"0 0"],
  ["circle_intersection",{"kind":"circles","a":"4 3 0","b":"-2 -1 3","epsilon":"0"},"0 0"],
  ["circle_intersection",{"kind":"line","a":"4 0 3","line":"0 3 0 3","epsilon":"-1"},"EXC invalid_argument"],
  ["circle_tangents",{"kind":"circles","a":"1 1 1","b":"1 1 0","epsilon":"1e-10"},"0 0"],
  ["circle_tangents",{"kind":"point","a":"-4 -4 0","point":"-2 -5","epsilon":"0"},"0 1 0.44721359549995793 0.89442719099991586 -5.3665631459994954 -2 -5 -4 -4"],
  ["circle_tangents",{"kind":"point","a":"1 -1 2","point":"-3 5","epsilon":"1e-10"},"0 2 0.64556191118563566 0.76370794079042381 1.881853970395212 -3 5 2.2911238223712713 0.52741588158084751 0.95325421887794337 0.30216947925196225 -1.3489152603740189 -3 5 -0.90650843775588674 -1.6043389585039245"],
  ["circle_tangents",{"kind":"circles","a":"3 3 -2","b":"0 0 3","epsilon":"1e-10"},"EXC invalid_argument"],
  ["triangle_centers",{"a":"4 1","b":"3 1","c":"4 5","epsilon":"1e-10"},"3.5 3 2.0615528128088303 3.5615528128088303 1.4384471871911697 0.43844718719116971 3.6666666666666665 2.3333333333333335 4 1"],
  ["triangle_centers",{"a":"0 4","b":"5 -3","c":"4 -2","epsilon":"0"},"20 13 21.931712199461309 4.0902182874092654 -1.9260386958853 0.11609250249903327 3 -0.33333333333333331 -31 -27"],
  ["triangle_centers",{"a":"-5 0","b":"5 3","c":"-3 3","epsilon":"0"},"1 -1.8333333333333333 6.2738434082395704 -2.4173776167232806 1.9113601187697717 1.0886398812302283 -1 2 -5 9.6666666666666661"],
  ["circle_polygon_area",{"circle":"-1 2 2","polygon":[["4","-1"]]},"0"],
  ["circle_polygon_area",{"circle":"0 4 4","polygon":[]},"0"],
  ["circle_polygon_area",{"circle":"1 4 0","polygon":[["0","4"],["-1","3"]]},"0"],
  ["circle_intersection_area",{"a":"-4 1 0","b":"-4 1 5"},"0"],
  ["circle_intersection_area",{"a":"3 2 0","b":"3 2 1"},"0"],
  ["circle_intersection_area",{"a":"1 1 3","b":"1 2 0"},"0"],
  ["circle_intersection_area",{"kind":"circles","a":"2 3 -3","b":"3 3 0","epsilon":"1e-10"},"EXC invalid_argument"],
  ["circle_union_area",{"circles":[["-2","4","0"],["1","1","0"],["-3","-4","2"]]},"12.566370614359172"],
  ["circle_union_area",{"circles":[]},"0"],
  ["circle_union_area",{"circles":[["0","-4","3"]]},"28.274333882308138"],
  ["closest",{"arithmetic":"exact","epsilon":"1e-10","points":""},"nullopt"],
  ["closest",{"arithmetic":"floating","epsilon":"0.5","points":"-1 -2"},"nullopt"],
  ["closest",{"arithmetic":"exact","epsilon":"1e-10","points":"0 0"},"nullopt"],
  ["delaunay",{"points":[["4","1"],["0","4"],["-4","0"],["0","-4"]]},"4 3,2,0,1 2 2,1,3 1,2,0 5 0,1 0,2 1,2 1,3 2,3"],
  ["delaunay",{"points":[["2","0"],["0","2"],["-2","-2"]]},"3 2,1,0 1 0,2,1 3 0,1 0,2 1,2"],
  ["delaunay",{"points":[]},"0  0 0"],
  ["voronoi",{"points":[["2","1"],["3","1"],["3","2"],["2","2"]],"lower":"-6 -6","upper":"5 4"},"4 ray 5/2 3/2 -1 0 0 1 ray 5/2 3/2 0 -1 0 2 ray 5/2 3/2 0 1 1 3 ray 5/2 3/2 1 0 2 3 4 -6,-6;5/2,-6;5/2,3/2;-6,3/2 5/2,4;-6,4;-6,3/2;5/2,3/2 5/2,-6;5,-6;5,3/2;5/2,3/2 5,3/2;5,4;5/2,4;5/2,3/2"],
  ["voronoi",{"points":[["1","-4"],["2","-4"],["2","0"],["1","0"]],"lower":"-4 -5","upper":"4 3"},"4 ray 3/2 -2 -4 0 0 1 ray 3/2 -2 0 -1 0 2 ray 3/2 -2 0 1 1 3 ray 3/2 -2 4 0 2 3 4 -4,-5;3/2,-5;3/2,-2;-4,-2 3/2,3;-4,3;-4,-2;3/2,-2 3/2,-5;4,-5;4,-2;3/2,-2 4,-2;4,3;3/2,3;3/2,-2"],
  ["voronoi",{"points":[["0","0"],["0","2"],["1","0"],["2","2"]],"lower":"-5 -5","upper":"4 6"},"5 ray 1/2 1 -2 0 0 1 ray 1/2 1 0 -1 0 2 segment 1 5/4 -1/2 -1/4 1 2 ray 1 5/4 0 2 1 3 ray 1 5/4 2 -1 2 3 4 -5,-5;1/2,-5;1/2,1;-5,1 1,6;-5,6;-5,1;1/2,1;1,5/4 1/2,-5;4,-5;4,-1/4;1,5/4;1/2,1 4,-1/4;4,6;1,6;1,5/4"],
  ["voronoi",{"points":[],"lower":"-5 -3","upper":"-8 4"},"EXC invalid_argument"],
  ["segment_arrangement",{"segments":[["0","0","1","1"],["0","0","2","2"],["1","3","3","2"],["0","2","2","0"]],"max_pairs":"2000000","max_candidates":"20000000"},"7 0 0 0 2 1 1 1 3 2 0 2 2 3 2 5 0 2 0,1 1 2 3 2 4 3 2 5 1 3 6 2"],
  ["segment_arrangement",{"segments":[],"max_pairs":"1","max_candidates":"6"},"0 0"],
  ["segment_arrangement",{"segments":[["0","2","2","0"]],"max_pairs":"2000000","max_candidates":"6"},"2 0 2 2 0 1 0 1 0"],
  ["segment_arrangement",{"segments":[["1","1","1","1"],["-2","3","1","4"],["1","1","1","1"],["0","0","2","2"]],"max_pairs":"2000000","max_candidates":"2"},"EXC length_error"],
  ["planar_embedding",{"points":[["6","0"],["0","5"],["-6","0"],["1","-5"]],"edges":[]},"1 0 - 0,1,2,3 0 0"],
  ["planar_embedding",{"points":[["1","-2"],["2","-2"],["2","1"],["1","1"]],"edges":[]},"1 0 - 0,1,2,3 0 0"],
  ["planar_embedding",{"points":[["4","1"],["-2","3"],["-2","-3"]],"edges":[["0","2"]]},"1 1 0,1 1 0 1 0 0"],
  ["planar_embedding",{"points":[["0","0"],["0","0"]],"edges":[]},"EXC invalid_argument"],
  ["rectangle_area",{"rectangles":[["3","-3","3","0"],["-3","-2","1","-2"],["-5","2","-5","2"]]},"0"],
  ["rectangle_area",{"rectangles":[["-4","3","-4","8"]]},"0"],
  ["rectangle_area",{"rectangles":[["-4","3","0","3"],["-5","-4","-5","-4"],["-5","0","-5","3"]]},"0"],
  ["rectangle_area",{"rectangles":[["0","0","-1","2"],["2","2","2","2"]]},"EXC invalid_argument"],
  ["rectangle_perimeter",{"rectangles":[["-4","-4","-3","1"]]},"12"],
  ["rectangle_perimeter",{"rectangles":[["2","1","7","2"]]},"12"],
  ["rectangle_perimeter",{"rectangles":[]},"0"],
  ["rectangle_perimeter",{"rectangles":[["0","0","-1","2"]]},"EXC invalid_argument"],
  ["origin_rectangle_union",{"rectangles":[["3","1"],["6","3"]]},"3 18"],
  ["origin_rectangle_union",{"rectangles":[["4","6"]]},"24"],
  ["origin_rectangle_union",{"rectangles":[]},""],
  ["origin_rectangle_union",{"rectangles":[["3","5"],["-1","3"]]},"EXC invalid_argument"],
];
const EXAMPLE_CPP = {
  "vectors": ["5 5 1","12 0 -2","-4 0 2","0.5 9.9999999999999998e-13 0","EXC invalid_argument"],
  "segments": ["1","0","1","0","0"],
  "lines": ["unique 4/3 4/3","parallel","coincident","unique 1.5 0.5"],
  "projection": ["8/5 4/5 9/5 9/5","24/5 12/5 16/5 13","0.82499999999999996 0.27500000000000002 3.3062499999999999 3.3062499999999999"],
  "robust_predicates": ["1 1","1 0","-1 -1","0 1"],
  "hull": ["4 0 0 2 0 2 2 0 2","5 0 0 2 0 4 0 4 2 0 2","2 0 0 3 0","4 -1 1.5 0 0 2.5 0.5 1 3","1 1 1"],
  "angle": ["5 0 0 1 0 0 1 -1 0 0 -1","5 2 2 1 1 3 3 -1 0 0 -3","4 1 0.5 -0.5 1 -1 -0.25 0.5 -1"],
  "convex": ["2","0","1","2"],
  "cut": ["4 2 1/3 2 2 0 2 0 1 8/3","4 0 0 1 0 1 2 0 2 2","4 0 0 2 0 2 2 0 2 4","4 2 1.75 2 2 0 2 0 0.5 1.75"],
  "calipers": ["25 0 2","100 0 3","18 0 1","0 0 0"],
  "farthest_pair": ["25 0 1","144 3 0","25 0 2","0 0 0"],
  "convex_layers": ["0 0 0 0 1","0 0 0 0 1 1 1 1 2 0","0 0 0 1 1"],
  "minkowski_sum": ["3 2 3 3 3 2 4","5 0 0 3 0 3 1 1 3 0 3","4 0 0 2 0 3 2 1 2","0"],
  "convex_polygon_intersection": ["4 2 0 3 0 3 2 2 2","3 1 1 3 1 1 3","2 2 0 2 2","0"],
  "convex_farthest_neighbors": ["1 16 3 25 0 13 1 25","2 8 3 8 0 8 1 8","1 25 0 25 1 25"],
  "half_plane_intersection": ["4 1 0 1 1 -1 1 -1 0 2","3 0 0 4 0 0 4 8","0 0","EXC invalid_argument"],
  "dynamic_convex_hull": ["- - - - 1 3:0,0;4,0;0,3 4,0","- - - - - 1 2 1 0 4:0,0;4,0;4,4;0,4","nullopt - 0 2,3","EXC invalid_argument"],
  "geometry3d": ["3 12 0,1,2 0,4,1 0,2,4 2,1,3 1,4,5 3,1,5 2,3,6 4,2,6 5,4,6 3,5,7 5,6,7 6,3,7 - 1","3 4 0,1,2 0,2,4 1,0,4 2,1,4 - 32/3","2 2 0,3,4 0,4,1 0,3,4,1 0","1 0 0,2 0"],
  "area": ["3 3/2","-24 12","14 7","8 4"],
  "inside": ["2","1","0","0"],
  "polygon_centroid": ["2 1","19/14 19/14","1 1","nullopt"],
  "pick": ["2 10","7 12","9 16"],
  "rational_lattice": ["12 4 0 0 3 0 3 2 0 2","4 3 1 1 3 1 2 2","0 0","EXC length_error"],
  "triangle_point_count": ["4 1","11 3 5","4 0"],
  "polygon_triangulation": ["3 1,2,3 3,4,0 0,1,3","4 0,5,4 0,4,3 3,2,1 3,1,0","2 4,0,2 2,3,4"],
  "polygon_union_area": ["9","137/12","36","1"],
  "minimum_enclosing_circle": ["1 1 1.4142135623730951","2 0.83333333333333337 2.1666666666666665","1.5 1.5 2.1213203435596424","nullopt"],
  "circle_intersection": ["0 1 1 0","0 2 1.5 -1.3228756555322954 1.5 1.3228756555322954","1 0","0 2 -1.7320508075688772 1 1.7320508075688772 1","EXC invalid_argument"],
  "circle_tangents": ["0 4 -0 1 -1 0 -1 4 -1 0 1 1 0 1 4 1 0.5 -0.8660254037844386 1 0.5 -0.8660254037844386 3.5 0.8660254037844386 0.5 0.8660254037844386 1 0.5 0.8660254037844386 3.5 -0.8660254037844386","0 3 0.33333333333333331 -0.94280904158206336 -1 -0.33333333333333331 0.94280904158206336 2.3333333333333335 1.8856180831641267 0.33333333333333331 0.94280904158206336 -1 -0.33333333333333331 -0.94280904158206336 2.3333333333333335 -1.8856180831641267 1 0 1 1 0 1 0","1 0","0 2 0.5 -0.8660254037844386 1 2 0 0.5 -0.8660254037844386 0.5 0.8660254037844386 1 2 0 0.5 0.8660254037844386"],
  "triangle_centers": ["2 1.5 2.5 1 1 1 1.3333333333333333 1 0 0","3 1.7 3.4481879299133333 2.4910202848508276 1.6865028404270379 1.6865028404270379 2.6666666666666665 1.6666666666666667 2 1.6000000000000001","3 -2 3.6055512754639891 1.1575970243901552 0.47949238726514076 0.47949238726514076 2.3333333333333335 0.33333333333333331 1 5","nullopt"],
  "circle_polygon_area": ["3.1415926535897931","7.9680385635518665","3.7599212152605692","3.1415926535897931","0"],
  "circle_intersection_area": ["3.1415926535897931","4.9134787944350276","0","3.1415926535897931"],
  "circle_union_area": ["6.2831853071795862","22.467982847148203","28.274333882308138"],
  "closest": ["2 0 2","0 1 3","5 6 7","nullopt"],
  "delaunay": ["5 0,3,4,1,2 4 3,4,2 0,3,2 4,1,2 1,0,2 8 0,1 0,2 0,3 1,2 1,4 2,3 2,4 3,4","4 0,2,3,1 2 0,2,3 0,3,1 5 0,1 0,2 0,3 1,3 2,3","6 1,4,5,3,0,2 5 2,1,4 2,4,5 5,3,2 3,0,2 1,2,0 10 0,1 0,2 0,3 1,2 1,4 2,3 2,4 2,5 3,5 4,5","3 0,1,2 0 2 0,1 1,2"],
  "voronoi": ["3 ray 2 7/4 -2 1 0 1 ray 2 7/4 0 -2 0 2 ray 2 7/4 2 1 1 2 3 0,0;2,0;2,7/4;0,11/4 4,11/4;4,4;0,4;0,11/4;2,7/4 2,0;4,0;4,11/4;2,7/4","4 ray 2 2 -2 0 0 1 ray 2 2 0 -2 0 2 ray 2 2 0 2 1 3 ray 2 2 2 0 2 3 4 0,0;2,0;2,2;0,2 2,4;0,4;0,2;2,2 2,0;4,0;4,2;2,2 4,2;4,4;2,4;2,2","2 line 1 0 0 2 0 1 line 3 0 0 2 1 2 3 -1,-2;1,-2;1,2;-1,2 1,-2;3,-2;3,2;1,2 3,-2;5,-2;5,2;3,2","EXC invalid_argument"],
  "segment_arrangement": ["7 0 0 0 2 0 4 2 2 4 0 4 2 4 4 6 0 3 0 1 3 2 2 3 1 3 4 1 3 5 2 3 6 0","7 0 0 2 0 3 -2 3 0 3 2 4 0 6 0 6 0 1 0 1 3 0,1 2 3 2 3 4 2 3 5 0,1 5 6 1","7 0 0 0 1 2/3 1 2 3 10/3 1 4 0 4 1 8 0 2 2 0 5 0 1 2 3 2 3 2 2 4 3 3 4 1 4 5 1 4 6 3","EXC length_error"],
  "planar_embedding": ["3 1 1,7,5,3 - 0 2 0,2,4,6;9,15,13,11 - 32 1 8,10,12,14 - 4 8 1 0 1 0 1 0 1 0 2 1 2 1 2 1 2 1","3 1 1,7,5,3 - 0 1 0,2,9 - 8 1 4,6,8 - 8 5 1 0 1 0 2 0 2 0 2 1","1 1 0,2,3,4,5,1 - 0 3 0 0 0 0 0 0","EXC invalid_argument"],
  "rectangle_area": ["9","5","17","1","EXC invalid_argument"],
  "rectangle_perimeter": ["14","16","12","16"],
  "origin_rectangle_union": ["6 8 9","4 7 9 10 11","16 16 16","EXC invalid_argument"],
};

for (const [id, input, want] of CPP) assert.ok(same(id, raw(id, input), want), `${id} ${JSON.stringify(input)}: ${raw(id, input)} != ${want}`);
let EXAMPLE_COUNT = 0;
for (const mode of page.modes) {
  const want = EXAMPLE_CPP[mode.id];
  assert.ok(want && want.length === mode.examples.length, `${mode.id}: EXAMPLE_CPP`);
  mode.examples.forEach((ex, i) => {
    const got = raw(mode.id, ex.input);
    assert.ok(same(mode.id, got, want[i]), `${mode.id} ${ex.name}: ${got} != ${want[i]}`);
    if (want[i].startsWith("EXC")) assert.ok(ex.name.includes(want[i].slice(4)), `${mode.id} ${ex.name}: the name tells ${want[i]}`);
    EXAMPLE_COUNT++;
  });
}

// ---- 素朴な別実装との比較 ---------------------------------------------------------------------------------------------
let brute = 0;
const L = ps => ps.map(p => p.map(S));
const T = p => p.join(" ");
const key = p => p.join(",");
const uniq = ps => [...new Map(ps.map(p => [key(p), p])).values()];
const pts = (n, lo, hi) => Array.from({length: n}, () => [ri(lo, hi), ri(lo, hi)]);
const cross3 = (a, b, c) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
const d2 = (a, b) => (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2;
const onSeg = (a, b, p) => cross3(a, b, p) === 0 && Math.min(a[0], b[0]) <= p[0] && p[0] <= Math.max(a[0], b[0]) && Math.min(a[1], b[1]) <= p[1] && p[1] <= Math.max(a[1], b[1]);
const inTri = (a, b, c, p) => { const s = [cross3(a, b, p), cross3(b, c, p), cross3(c, a, p)]; return s.every(x => x >= 0) || s.every(x => x <= 0); };
// 凸包の頂点（辺の途中の点を除く）を総当たりで：他の 2 点の線分上か、他の 3 点の三角形に入る点は頂点でない
function hullVertices(points) {
  const p = uniq(points);
  const covered = i => {
    const q = p[i], o = p.filter((_, j) => j !== i);
    for (let a = 0; a < o.length; a++) for (let b = a + 1; b < o.length; b++) {
      if (onSeg(o[a], o[b], q)) return true;
      for (let c = b + 1; c < o.length; c++) if (cross3(o[a], o[b], o[c]) && inTri(o[a], o[b], o[c], q)) return true;
    }
    return false;
  };
  return p.filter((_, i) => !covered(i));
}
// 反時計回りに並べる（頂点だけの集合を重心のまわりの偏角で）
function ccwOrder(vs) {
  if (vs.length < 3) return [...vs].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const cx = vs.reduce((s, p) => s + p[0], 0) / vs.length, cy = vs.reduce((s, p) => s + p[1], 0) / vs.length;
  return [...vs].sort((a, b) => Math.atan2(a[1] - cy, a[0] - cx) - Math.atan2(b[1] - cy, b[0] - cx));
}
// 閉じた凸包に入るか（1 = 周上、2 = 内側、0 = 外側）
function locate(hull, q) {
  const h = ccwOrder(hull);
  if (!h.length) return 0;
  if (h.length === 1) return key(h[0]) === key(q) ? 1 : 0;
  if (h.length === 2) return onSeg(h[0], h[1], q) ? 1 : 0;
  let edge = false;
  for (let i = 0; i < h.length; i++) { const c = cross3(h[i], h[(i + 1) % h.length], q); if (c < 0) return 0; if (c === 0) edge = true; }
  return edge ? 1 : 2;
}
const area2 = p => Math.abs(p.reduce((s, a, i) => { const b = p[(i + 1) % p.length]; return s + a[0] * b[1] - a[1] * b[0]; }, 0));
// 有理数（BigInt）。"n" か "n/d" を読む
const gcd = (a, b) => { if (a < 0n) a = -a; if (b < 0n) b = -b; while (b) [a, b] = [b, a % b]; return a; };
const fr = (n, d = 1n) => { if (d < 0n) { n = -n; d = -d; } const g = gcd(n, d) || 1n; return [n / g, d / g]; };
const fparse = s => { const [n, d] = s.split("/"); return fr(BigInt(n), d === undefined ? 1n : BigInt(d)); };
const fsub = (a, b) => fr(a[0] * b[1] - b[0] * a[1], a[1] * b[1]), fmul = (a, b) => fr(a[0] * b[0], a[1] * b[1]);
const fcross = (a, b, c) => { const v = fsub(fmul(fsub(b[0], a[0]), fsub(c[1], a[1])), fmul(fsub(b[1], a[1]), fsub(c[0], a[0]))); return Math.sign(Number(v[0])); };
const fpts = toks => Array.from({length: toks.length / 2}, (_, i) => [fparse(toks[2 * i]), fparse(toks[2 * i + 1])]);
// 有理数の凸多角形（反時計回り）に入るか
function finside(poly, q) {
  if (!poly.length) return false;
  if (poly.length === 1) return poly[0][0][0] * q[0][1] === q[0][0] * poly[0][0][1] && poly[0][1][0] * q[1][1] === q[1][0] * poly[0][1][1];
  if (poly.length === 2) {
    if (fcross(poly[0], poly[1], q)) return false;
    const lo = i => (Number(poly[0][i][0]) / Number(poly[0][i][1]) <= Number(poly[1][i][0]) / Number(poly[1][i][1]) ? 0 : 1), v = (p, i) => Number(p[i][0]) / Number(p[i][1]);
    return [0, 1].every(i => v(poly[lo(i)], i) - 1e-12 <= v(q, i) && v(q, i) <= v(poly[1 - lo(i)], i) + 1e-12);
  }
  for (let i = 0; i < poly.length; i++) if (fcross(poly[i], poly[(i + 1) % poly.length], q) < 0) return false;
  return true;
}
const half = (x, y) => [fr(BigInt(x), 2n), fr(BigInt(y), 2n)];
const near = (a, b, why, tol = 1e-9) => assert.ok(Math.abs(a - b) <= tol * Math.max(1, Math.abs(a), Math.abs(b)), `${why}: ${a} != ${b}`);
const out = (id, input) => { const r = byId[id].run(copy(input)); checkSteps(id, r); return r; };
const rawOf = (id, input) => out(id, input).raw.map(S);

for (let trial = 0; trial < 60; trial++) {
  // 凸包の層：残った点の閉じた凸包の周上の点を 1 層として除く
  {
    const P = pts(ri(1, 12), -4, 4), want = new Array(P.length).fill(-1);
    let alive = P.map((_, i) => i), depth = 0;
    while (alive.length) { const h = hullVertices(alive.map(i => P[i])); const next = []; for (const i of alive) if (locate(h, P[i]) === 1) want[i] = depth; else next.push(i); alive = next; depth++; }
    assert.deepEqual(rawOf("convex_layers", {points: L(P)}).map(Number), want, `convex_layers ${JSON.stringify(P)}`); brute++;
  }
  // ミンコフスキー和：全組の和の凸包の頂点
  {
    const A = pts(ri(1, 6), -3, 3), B = pts(ri(1, 6), -3, 3), r = rawOf("minkowski_sum", {a: L(A), b: L(B)});
    const got = Array.from({length: Number(r[0])}, (_, i) => [Number(r[1 + 2 * i]), Number(r[2 + 2 * i])]);
    const want = hullVertices(A.flatMap(a => B.map(b => [a[0] + b[0], a[1] + b[1]])));
    assert.deepEqual(new Set(got.map(key)), new Set(want.map(key)), "minkowski_sum");
    if (got.length >= 3) for (let i = 0; i < got.length; i++) assert.ok(cross3(got[i], got[(i + 1) % got.length], got[(i + 2) % got.length]) > 0, "minkowski_sum ccw");
    brute++;
  }
  // 最遠点対：全点対
  {
    const P = pts(ri(1, 12), -6, 6), r = rawOf("farthest_pair", {points: L(P)});
    let best = 0; for (const a of P) for (const b of P) best = Math.max(best, d2(a, b));
    const [d, i, j] = r.map(Number);
    assert.equal(d, best); assert.equal(d2(P[i], P[j]), best);
    assert.equal(P.findIndex(p => key(p) === key(P[i])), i); assert.equal(P.findIndex(p => key(p) === key(P[j])), j); brute++;
  }
  // Pick：箱の中の全格子点を数える（星形の単純多角形）
  {
    const n = ri(3, 8), angles = Array.from({length: n}, (_, k) => (2 * Math.PI * (k + random(100) / 200)) / n);
    const poly = uniq(angles.map(t => { const rr = ri(2, 5); return [Math.round(rr * Math.cos(t)), Math.round(rr * Math.sin(t))]; }));
    const simple = poly.length >= 3 && area2(poly) > 0 && poly.every((a, i) => poly.every((b, j) => { if (Math.abs(i - j) <= 1 || (i === 0 && j === poly.length - 1) || (j === 0 && i === poly.length - 1)) return true;
      const c = poly[(i + 1) % poly.length], d = poly[(j + 1) % poly.length]; const s1 = cross3(a, c, b), s2 = cross3(a, c, d), s3 = cross3(b, d, a), s4 = cross3(b, d, c);
      return !((s1 * s2 < 0 && s3 * s4 < 0) || onSeg(a, c, b) || onSeg(b, d, a)); }));
    if (simple) {
      let I = 0, Bd = 0;
      for (let x = -6; x <= 6; x++) for (let y = -6; y <= 6; y++) {
        const q = [x, y];
        if (poly.some((a, i) => onSeg(a, poly[(i + 1) % poly.length], q))) { Bd++; continue; }
        let inside = false;
        for (let i = 0; i < poly.length; i++) { const a = poly[i], b = poly[(i + 1) % poly.length]; if ((a[1] > y) !== (b[1] > y) && x < a[0] + ((b[0] - a[0]) * (y - a[1])) / (b[1] - a[1])) inside = !inside; }
        if (inside) I++;
      }
      assert.deepEqual(rawOf("pick", {polygon: L(poly)}).map(Number), [I, Bd], `pick ${JSON.stringify(poly)}`); brute++;
    }
  }
  // 半平面の共通部分：半整数の格子点が全部の半平面と箱に入る ⇔ 結果の多角形に入る
  {
    const lines = Array.from({length: ri(0, 4)}, () => { let a, b; do { a = [ri(-3, 3), ri(-3, 3)]; b = [ri(-3, 3), ri(-3, 3)]; } while (key(a) === key(b)); return [...a, ...b]; });
    const lo = [ri(-4, 0), ri(-4, 0)], hi = [ri(0, 4), ri(0, 4)], r = rawOf("half_plane_intersection", {lines: L(lines), lower: T(lo), upper: T(hi)});
    const poly = fpts(r.slice(1, 1 + 2 * Number(r[0])));
    for (let x = 2 * lo[0] - 1; x <= 2 * hi[0] + 1; x++) for (let y = 2 * lo[1] - 1; y <= 2 * hi[1] + 1; y++) {
      const want = 2 * lo[0] <= x && x <= 2 * hi[0] && 2 * lo[1] <= y && y <= 2 * hi[1] && lines.every(([ax, ay, bx, by]) => (2 * bx - 2 * ax) * (y - 2 * ay) - (2 * by - 2 * ay) * (x - 2 * ax) >= 0);
      assert.equal(finside(poly, half(x, y)), want, `half_plane_intersection ${JSON.stringify([lines, lo, hi])} at ${x / 2},${y / 2}`);
    }
    brute++;
  }
  // 凸多角形の共通部分：半整数の格子点が両方の凸包に入る ⇔ 結果に入る
  {
    const A = pts(ri(1, 6), -3, 3), B = pts(ri(1, 6), -3, 3), r = rawOf("convex_polygon_intersection", {a: L(A), b: L(B)});
    const poly = fpts(r.slice(1, 1 + 2 * Number(r[0]))), ha = hullVertices(A.map(p => p.map(v => 2 * v))), hb = hullVertices(B.map(p => p.map(v => 2 * v)));
    for (let x = -7; x <= 7; x++) for (let y = -7; y <= 7; y++) assert.equal(finside(poly, half(x, y)), locate(ha, [x, y]) > 0 && locate(hb, [x, y]) > 0, `convex_polygon_intersection at ${x / 2},${y / 2}`);
    brute++;
  }
  // 凸多角形の各頂点の最遠点：全点対
  {
    const h = ccwOrder(hullVertices(pts(ri(3, 10), -6, 6)));
    if (h.length >= 3) {
      const start = h.reduce((m, p, i) => (p[0] < h[m][0] || (p[0] === h[m][0] && p[1] < h[m][1]) ? i : m), 0), v = [...h.slice(start), ...h.slice(0, start)];
      const r = rawOf("convex_farthest_neighbors", {vertices: L(v)}).map(Number);
      v.forEach((p, i) => { const best = Math.max(...v.map(q => d2(p, q))); assert.equal(r[2 * i + 1], best); assert.equal(d2(p, v[r[2 * i]]), best); });
      brute++;
    }
  }
  // 長方形の和集合：単位格子の塗りつぶし（面積は塗った数、周長は片側だけ塗られた辺の数）
  {
    const R = Array.from({length: ri(0, 4)}, () => { const x = [ri(-4, 4), ri(-4, 4)].sort((u, v) => u - v), y = [ri(-4, 4), ri(-4, 4)].sort((u, v) => u - v); return [x[0], y[0], x[1], y[1]]; }), cells = new Set();
    for (const [x1, y1, x2, y2] of R) for (let x = x1; x < x2; x++) for (let y = y1; y < y2; y++) cells.add(`${x},${y}`);
    let per = 0; for (const c of cells) { const [x, y] = c.split(",").map(Number); for (const [u, w] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) if (!cells.has(`${x + u},${y + w}`)) per++; }
    assert.deepEqual(rawOf("rectangle_area", {rectangles: L(R)}).map(Number), [cells.size]);
    assert.deepEqual(rawOf("rectangle_perimeter", {rectangles: L(R)}).map(Number), [per]);
    assert.equal(Number(out("polygon_union_area", {polygons: R.map(([a, b, c, d]) => [a, b, c, b, c, d, a, d].map(S))}).raw[0]), cells.size, "polygon_union_area of rectangles");
    // 原点を角とする長方形：追加するたびの面積
    const O = Array.from({length: ri(1, 6)}, () => [ri(0, 5), ri(0, 5)]), seen = new Set(), areas = [];
    for (const [x, y] of O) { for (let i = 0; i < x; i++) for (let j = 0; j < y; j++) seen.add(`${i},${j}`); areas.push(seen.size); }
    assert.deepEqual(rawOf("origin_rectangle_union", {rectangles: L(O)}).map(Number), areas);
    brute += 4;
  }
  // 有理凸多角形の格子点：6 倍した整数の座標で、どの頂点の三角形・線分・点にも入らない格子点は外
  {
    const V = Array.from({length: ri(1, 6)}, () => [ri(-12, 12), ri(-12, 12)].map(v => [v, [1, 2, 3, 6][random(4)]])).map(p => p.map(([n, d]) => (Math.round((n * 6) / d) / 6)));
    const V6 = V.map(p => p.map(v => Math.round(v * 6))), text = v => { const n = Math.round(v * 6), g = (a, b) => (b ? g(b, a % b) : Math.abs(a)), k = g(n, 6); return 6 / k === 1 ? S(n / k) : `${n / k}/${6 / k}`; };
    const inside = [];
    const h6 = hullVertices(V6);
    for (let x = -13; x <= 13; x++) for (let y = -13; y <= 13; y++) if (locate(h6, [6 * x, 6 * y]) > 0) inside.push([x, y]);
    const r = rawOf("rational_lattice", {vertices: V.map(p => p.map(text)), max_columns: "1000000"});
    assert.equal(Number(r[0]), inside.length, `rational_lattice ${JSON.stringify(V)}`);
    const got = Array.from({length: Number(r[1])}, (_, i) => [Number(r[2 + 2 * i]), Number(r[3 + 2 * i])]);
    assert.deepEqual(new Set(got.map(key)), new Set(hullVertices(inside).map(key)), "integer_hull");
    brute++;
  }
  // 三角形内の点の数：向きの符号で総当たり
  {
    const P = pts(ri(0, 40), -5, 5), Q = Array.from({length: ri(1, 4)}, () => [...pts(3, -5, 5).flat(), random(2)]);
    const want = Q.map(([ax, ay, bx, by, cx, cy, closed]) => P.filter(p => {
      const a = [ax, ay], b = [bx, by], c = [cx, cy];
      if (!cross3(a, b, c)) return closed && (onSeg(a, b, p) || onSeg(b, c, p) || onSeg(c, a, p));
      const s = [cross3(a, b, p), cross3(b, c, p), cross3(c, a, p)];
      return closed ? s.every(x => x >= 0) || s.every(x => x <= 0) : s.every(x => x > 0) || s.every(x => x < 0);
    }).length);
    assert.deepEqual(rawOf("triangle_point_count", {points: L(P), queries: L(Q)}).map(Number), want, `triangle_point_count ${JSON.stringify([P, Q])}`); brute++;
  }
  // 線分の arrangement：頂点は端点と交点、辺は各線分の上の頂点を順に結んだ組（重なりは 1 本）
  {
    const segs = Array.from({length: ri(1, 6)}, () => [ri(-3, 3), ri(-3, 3), ri(-3, 3), ri(-3, 3)]), vs = new Map();
    const addV = p => { const k = p.map(f => `${f[0]}/${f[1]}`).join(","); vs.set(k, p); return k; };
    for (const [x1, y1, x2, y2] of segs) { addV([fr(BigInt(x1)), fr(BigInt(y1))]); addV([fr(BigInt(x2)), fr(BigInt(y2))]); }
    for (let i = 0; i < segs.length; i++) for (let j = i + 1; j < segs.length; j++) {
      const [ax, ay, bx, by] = segs[i].map(BigInt), [cx, cy, dx, dy] = segs[j].map(BigInt), den = (bx - ax) * (dy - cy) - (by - ay) * (dx - cx);
      if (!den) continue;
      const tn = (cx - ax) * (dy - cy) - (cy - ay) * (dx - cx), un = (cx - ax) * (by - ay) - (cy - ay) * (bx - ax);
      const inside = (n, d) => (d > 0n ? 0n <= n && n <= d : d <= n && n <= 0n);
      if (inside(tn, den) && inside(un, den)) addV([fr(ax * den + tn * (bx - ax), den), fr(ay * den + tn * (by - ay), den)]);
    }
    const edges = new Set();
    for (const [x1, y1, x2, y2] of segs) {
      if (x1 === x2 && y1 === y2) continue;
      const a = [fr(BigInt(x1)), fr(BigInt(y1))], b = [fr(BigInt(x2)), fr(BigInt(y2))], on = [];
      for (const [k, p] of vs) if (!fcross(a, b, p)) { const t = (Number(p[0][0]) / Number(p[0][1]) - x1) * (x2 - x1) + (Number(p[1][0]) / Number(p[1][1]) - y1) * (y2 - y1); if (t >= -1e-12 && t <= d2([x1, y1], [x2, y2]) + 1e-12) on.push([t, k]); }
      on.sort((u, w) => u[0] - w[0]);
      for (let k = 0; k + 1 < on.length; k++) edges.add([on[k][1], on[k + 1][1]].sort().join("|"));
    }
    const r = out("segment_arrangement", {segments: L(segs), max_pairs: "2000000", max_candidates: "20000000"}).result;
    assert.equal(Number(r.vertices), vs.size, `segment_arrangement vertices ${JSON.stringify(segs)}`);
    assert.equal(Number(r.edges), edges.size, `segment_arrangement edges ${JSON.stringify(segs)}`); brute++;
  }
  // 平面埋め込み：交わらない辺だけを足したグラフで、V − E + F = 1 + 連結成分の数、双対辺は E 本
  {
    const P = uniq(pts(ri(2, 9), -4, 4)), E = [];
    const crosses = (a, b, c, d) => { const s1 = cross3(a, b, c), s2 = cross3(a, b, d), s3 = cross3(c, d, a), s4 = cross3(c, d, b); return s1 * s2 < 0 && s3 * s4 < 0; };
    for (let k = 0; k < 14; k++) {
      const u = random(P.length), v = random(P.length);
      if (u === v || E.some(([x, y]) => (x === u && y === v) || (x === v && y === u))) continue;
      if (P.some((p, i) => i !== u && i !== v && onSeg(P[u], P[v], p))) continue;
      if (E.some(([x, y]) => (x !== u && x !== v && y !== u && y !== v && crosses(P[u], P[v], P[x], P[y])) || (cross3(P[u], P[v], P[x]) === 0 && cross3(P[u], P[v], P[y]) === 0 && (onSeg(P[u], P[v], P[x]) && x !== u && x !== v || onSeg(P[u], P[v], P[y]) && y !== u && y !== v)))) continue;
      E.push([u, v]);
    }
    const parent = P.map((_, i) => i), find = x => (parent[x] === x ? x : (parent[x] = find(parent[x])));
    for (const [u, v] of E) parent[find(u)] = find(v);
    const C = new Set(P.map((_, i) => find(i))).size, r = out("planar_embedding", {points: L(P), edges: L(E)}).result;
    assert.equal(P.length - E.length + Number(r.faces), 1 + C, `planar_embedding Euler ${JSON.stringify([P, E])}`);
    assert.equal(Number(r.dual_edges), E.length); brute++;
  }
  // 多角形の三角形分割：三角形は n − 2 個（一直線の頂点を除く）、どれも反時計回りで、面積の和は多角形の面積
  {
    const n = ri(3, 9), center = [0.5, 0.25];
    const P = uniq(Array.from({length: n}, (_, k) => { const t = (2 * Math.PI * k) / n + random(60) / 100, rr = ri(2, 6); return [Math.round(rr * Math.cos(t)), Math.round(rr * Math.sin(t))]; }));
    const ang = p => Math.atan2(p[1] - center[1], p[0] - center[0]);
    P.sort((a, b) => ang(a) - ang(b));
    const distinct = P.every((p, i) => { const q = P[(i + 1) % P.length]; return Math.abs(ang(p) - ang(q)) > 1e-9; });
    if (distinct && P.length >= 3 && area2(P) > 0) {
      const r = rawOf("polygon_triangulation", {polygon: L(P)}), k = Number(r[0]), tris = r.slice(1, 1 + k).map(t => t.split(",").map(Number));
      const corner = P.filter((p, i) => cross3(P[(i + P.length - 1) % P.length], p, P[(i + 1) % P.length]) !== 0).length;
      assert.equal(k, corner - 2, `polygon_triangulation count ${JSON.stringify(P)}`);
      let sum = 0; for (const [a, b, c] of tris) { const s = cross3(P[a], P[b], P[c]); assert.ok(s > 0, "triangle ccw"); sum += s; }
      assert.equal(sum, area2(P)); brute++;
    }
  }
  // Delaunay：どの三角形の外接円も他の点を真に含まない。三角形は 2n − b − 2 個（b は凸包の周上の点）、面積の和は凸包の面積
  {
    const P = uniq(pts(ri(3, 10), -4, 4)), r = rawOf("delaunay", {points: L(P)}), sorted = [...P].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    const nt = Number(r[2]), tris = r.slice(3, 3 + nt).map(t => t.split(",").map(Number));
    const h = hullVertices(P);
    if (h.length >= 3) {
      const b = P.filter(p => locate(h, p) === 1).length;
      assert.equal(nt, 2 * P.length - b - 2, `delaunay count ${JSON.stringify(P)}`);
      let sum = 0;
      for (const [i, j, k] of tris) {
        const [a, bb, c] = [sorted[i], sorted[j], sorted[k]]; sum += cross3(a, bb, c);
        for (const d of sorted) {
          const m = [a, bb, c].map(p => [p[0] - d[0], p[1] - d[1]]), det = m.reduce((s, [x, y], t) => { const [x1, y1] = m[(t + 1) % 3], [x2, y2] = m[(t + 2) % 3]; return s + (x * x + y * y) * (x1 * y2 - x2 * y1); }, 0);
          assert.ok(det <= 0, `delaunay empty circle ${JSON.stringify([a, bb, c, d])}`);
        }
      }
      assert.equal(sum, area2(ccwOrder(h))); brute++;
    } else assert.equal(nt, 0);
  }
  // Voronoi：領域の面積の和は矩形の面積、領域の数はサイトの数
  {
    const P = uniq(pts(ri(1, 8), -4, 4)), lo = [ri(-6, -4), ri(-6, -4)], hi = [ri(4, 6), ri(4, 6)], r = out("voronoi", {points: L(P), lower: T(lo), upper: T(hi)}).result;
    assert.equal(Number(r.cells), P.length);
    near(Number(fparse(r.area)[0]) / Number(fparse(r.area)[1]), (hi[0] - lo[0]) * (hi[1] - lo[1]), "voronoi area"); brute++;
  }
  // 動的凸包：多重集合を直接持ち、hull・support・contains を総当たりで
  {
    const ops = [], multiset = [], want = [];
    for (let k = 0; k < 14; k++) {
      const t = random(6), p = [ri(-4, 4), ri(-4, 4)];
      if (t <= 1) { ops.push(`insert ${T(p)}`); multiset.push(p); want.push("-"); }
      else if (t === 2) { const q = multiset.length && random(2) ? multiset[random(multiset.length)] : p; ops.push(`erase ${T(q)}`); const i = multiset.findIndex(x => key(x) === key(q)); if (i >= 0) multiset.splice(i, 1); want.push(i >= 0 ? "1" : "0"); }
      else if (t === 3) { ops.push(`support ${T(p)}`); want.push(multiset.length ? `max ${Math.max(...multiset.map(x => x[0] * p[0] + x[1] * p[1]))} ${T(p)}` : "nullopt"); }
      else if (t === 4) { ops.push("hull"); const h = hullVertices(multiset); want.push(`hull ${h.map(key).sort().join(";")}`); }
      else { ops.push(`contains ${T(p)}`); want.push(S(locate(hullVertices(multiset), p))); }
    }
    const got = rawOf("dynamic_convex_hull", {block_size: S(ri(1, 4)), ops});
    want.forEach((w, i) => {
      if (w.startsWith("max ")) { const [, best, dx, dy] = w.split(" ").map(Number), [x, y] = got[i].split(",").map(Number); assert.equal(x * dx + y * dy + 0, best + 0, `support ${ops[i]}`); }
      else if (w.startsWith("hull ")) { const [n, list] = got[i].split(":"); const vs = n === "0" ? [] : list.split(";"); assert.equal(vs.sort().join(";"), w.slice(5), `hull ${JSON.stringify(ops)}`); }
      else assert.equal(got[i], w, `${ops[i]} ${JSON.stringify(ops)}`);
    });
    brute++;
  }
  // 頑健な判定（整数）：行列式を BigInt で直接
  {
    const [a, b, c, d] = pts(4, -1000, 1000).map(p => p.map(BigInt)), sign = v => (v > 0n ? 1 : v < 0n ? -1 : 0);
    const o = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    const rows = [a, b, c].map(p => [p[0] - d[0], p[1] - d[1]]).map(([x, y]) => [x, y, x * x + y * y]);
    const det = rows[0][0] * (rows[1][1] * rows[2][2] - rows[1][2] * rows[2][1]) - rows[0][1] * (rows[1][0] * rows[2][2] - rows[1][2] * rows[2][0]) + rows[0][2] * (rows[1][0] * rows[2][1] - rows[1][1] * rows[2][0]);
    assert.deepEqual(rawOf("robust_predicates", {arithmetic: "exact", a: T(a), b: T(b), c: T(c), d: T(d)}), [S(sign(o)), S(sign(det))]); brute++;
  }
  // 三次元の凸包：直方体（中の点も足す）の体積は辺の積、四面体は |行列式| / 6
  {
    const w = ri(1, 4), h = ri(1, 4), dpt = ri(1, 4), o = [ri(-3, 3), ri(-3, 3), ri(-3, 3)], P = [];
    for (const x of [0, w]) for (const y of [0, h]) for (const z of [0, dpt]) P.push([o[0] + x, o[1] + y, o[2] + z]);
    for (let k = 0; k < 3; k++) P.push([o[0] + ri(0, w), o[1] + ri(0, h), o[2] + ri(0, dpt)]);
    const r = out("geometry3d", {points: L(P)}).result;
    assert.equal(r.dimension, "3"); assert.equal(r.volume, S(w * h * dpt)); brute++;
    const t = [[0, 0, 0], [ri(1, 5), ri(-2, 2), 0], [ri(-2, 2), ri(1, 5), 0], [ri(-2, 2), ri(-2, 2), ri(1, 5)]];
    const det = t[1][0] * (t[2][1] * t[3][2] - t[2][2] * t[3][1]) - t[1][1] * (t[2][0] * t[3][2] - t[2][2] * t[3][0]) + t[1][2] * (t[2][0] * t[3][1] - t[2][1] * t[3][0]);
    if (det) { const v = out("geometry3d", {points: L(t)}).result.volume.split("/").map(Number); near(v.length > 1 ? v[0] / v[1] : v[0], Math.abs(det) / 6, "tetrahedron"); brute++; }
  }
}

// ---- 円（浮動小数点）：性質と別の式 ------------------------------------------------------------------------------------------
for (let trial = 0; trial < 80; trial++) {
  // 最小包含円：2 点を直径とする円と 3 点を通る円のうち、全点を含む最小の円
  {
    const P = pts(ri(1, 9), -6, 6), r = rawOf("minimum_enclosing_circle", {points: L(P), seed: S(ri(0, 1e9)), epsilon: "1e-10"}).map(Number);
    const cands = [];
    for (const a of P) for (const b of P) cands.push([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, Math.sqrt(d2(a, b)) / 2]);
    for (const a of P) for (const b of P) for (const c of P) {
      const dd = 2 * cross3(a, b, c); if (!dd) continue;
      const ux = b[0] - a[0], uy = b[1] - a[1], vx = c[0] - a[0], vy = c[1] - a[1], uu = ux * ux + uy * uy, vv = vx * vx + vy * vy;
      const x = a[0] + (vy * uu - uy * vv) / dd, y = a[1] + (ux * vv - vx * uu) / dd; cands.push([x, y, Math.hypot(x - a[0], y - a[1])]);
    }
    const best = Math.min(...cands.filter(([x, y, rr]) => P.every(p => Math.hypot(p[0] - x, p[1] - y) <= rr + 1e-9)).map(c => c[2]));
    near(r[2], best, "minimum_enclosing_circle radius");
    for (const p of P) assert.ok(Math.hypot(p[0] - r[0], p[1] - r[1]) <= r[2] + 1e-9); brute++;
  }
  // 2 円：交点は両方の円周上、個数は d と r₁ ± r₂ の比較、共通接線の個数と接すること、共通部分の面積は別の式
  {
    const a = [ri(-3, 3), ri(-3, 3), ri(1, 4)], b = [ri(-3, 3), ri(-3, 3), ri(1, 4)], D2 = d2(a, b), sum2 = (a[2] + b[2]) ** 2, dif2 = (a[2] - b[2]) ** 2;
    const ci = rawOf("circle_intersection", {kind: "circles", a: T(a), b: T(b), epsilon: "1e-10"}).map(Number);
    const count = D2 === 0 ? 0 : D2 > sum2 || D2 < dif2 ? 0 : D2 === sum2 || D2 === dif2 ? 1 : 2;
    assert.equal(ci[0], D2 === 0 && a[2] === b[2] ? 1 : 0); assert.equal(ci[1], count, `circle_intersection count ${a} ${b}`);
    for (let k = 0; k < ci[1]; k++) for (const c of [a, b]) near(Math.hypot(ci[2 + 2 * k] - c[0], ci[3 + 2 * k] - c[1]), c[2], "on circle", 1e-7);
    const tg = rawOf("circle_tangents", {kind: "circles", a: T(a), b: T(b), epsilon: "1e-10"}).map(Number);
    const tcount = D2 === 0 ? 0 : D2 > sum2 ? 4 : D2 === sum2 ? 3 : D2 > dif2 ? 2 : D2 === dif2 ? 1 : 0;
    assert.equal(tg[1], tcount, `circle_tangents count ${a} ${b}`);
    for (let k = 0; k < tg[1]; k++) {
      const [nx, ny, off] = tg.slice(2 + 7 * k, 5 + 7 * k);
      near(Math.hypot(nx, ny), 1, "unit normal");
      for (const c of [a, b]) near(Math.abs(nx * c[0] + ny * c[1] - off), c[2], "tangent distance", 1e-7);
    }
    const d = Math.sqrt(D2), [r1, r2] = [a[2], b[2]];
    const lens = d >= r1 + r2 ? 0 : d <= Math.abs(r1 - r2) ? Math.PI * Math.min(r1, r2) ** 2
      : r1 * r1 * Math.acos((d * d + r1 * r1 - r2 * r2) / (2 * d * r1)) + r2 * r2 * Math.acos((d * d + r2 * r2 - r1 * r1) / (2 * d * r2)) - 0.5 * Math.sqrt((-d + r1 + r2) * (d + r1 - r2) * (d - r1 + r2) * (d + r1 + r2));
    near(Number(rawOf("circle_intersection_area", {a: T(a), b: T(b)})[0]), lens, "circle_intersection_area", 1e-7);
    near(Number(rawOf("circle_union_area", {circles: L([a, b])})[0]), Math.PI * (r1 * r1 + r2 * r2) - lens, "circle_union_area", 1e-7);
    brute += 4;
  }
  // 三角形の中心：外心は等距離、内接円の半径は 2 × 面積 / 周長、垂心は (H − A)·(B − C) = 0
  {
    const [A, B, C] = pts(3, -5, 5), r = rawOf("triangle_centers", {a: T(A), b: T(B), c: T(C), epsilon: "1e-10"});
    if (!cross3(A, B, C)) assert.deepEqual(r, ["nullopt"]);
    else {
      const v = r.map(Number), per = Math.sqrt(d2(A, B)) + Math.sqrt(d2(B, C)) + Math.sqrt(d2(C, A));
      for (const p of [A, B, C]) near(Math.hypot(p[0] - v[0], p[1] - v[1]), v[2], "circumcircle", 1e-7);
      near(v[5], Math.abs(cross3(A, B, C)) / per, "inradius", 1e-7);
      near(v[6], (A[0] + B[0] + C[0]) / 3, "centroid x", 1e-7); near(v[7], (A[1] + B[1] + C[1]) / 3, "centroid y", 1e-7);
      for (const [p, q, s] of [[A, B, C], [B, C, A]]) near((v[8] - p[0]) * (q[0] - s[0]) + (v[9] - p[1]) * (q[1] - s[1]), 0, "orthocenter", 1e-7);
    }
    brute++;
  }
  // 円と多角形：円を含む大きな正方形は πr²、中心を通る縦の直線で切った長方形は半分、円に入る小さな三角形はその面積、接する辺
  {
    const c = [ri(-3, 3), ri(-3, 3), ri(1, 4)], R = 20, area = q => Number(rawOf("circle_polygon_area", {circle: T(c), polygon: L(q)})[0]);
    near(area([[c[0] - R, c[1] - R], [c[0] + R, c[1] - R], [c[0] + R, c[1] + R], [c[0] - R, c[1] + R]]), Math.PI * c[2] ** 2, "circle in square", 1e-7);
    near(area([[c[0], c[1] - R], [c[0] + R, c[1] - R], [c[0] + R, c[1] + R], [c[0], c[1] + R]]), (Math.PI * c[2] ** 2) / 2, "half circle", 1e-7);
    const tri = [[c[0], c[1]], [c[0] + 0.5, c[1]], [c[0], c[1] + 0.5]];
    near(area(tri), 0.125, "small triangle", 1e-7);
    // 辺が円に接するとき（高さ² がちょうど 0）、接する辺は円の外側。正方形に内接する円は π r²、外から接する円は 0
    // （以前の C++ は接点を円の内側と数えて 4r²・正の面積を返していた）
    const k = c[2], sq = [[c[0] - k, c[1] - k], [c[0] + k, c[1] - k], [c[0] + k, c[1] + k], [c[0] - k, c[1] + k]];
    near(area(sq), Math.PI * k * k, "inscribed circle", 1e-7);
    near(area(sq.map(([x, y]) => [x, y + 2 * k])), 0, "circle touching from outside", 1e-7); brute += 5;
  }
}

// 多角形の重心：長方形は中心、平行移動すると重心も同じだけ動く、向きを逆にしても同じ
for (let trial = 0; trial < 40; trial++) {
  const x = ri(-5, 5), y = ri(-5, 5), w = ri(1, 6), h = ri(1, 6), cen = q => rawOf("polygon_centroid", {polygon: L(q)});
  assert.deepEqual(cen([[x, y], [x + w, y], [x + w, y + h], [x, y + h]]).map(s => { const [n, d] = s.split("/").map(Number); return d ? n / d : n; }), [x + w / 2, y + h / 2]);
  const P = ccwOrder(hullVertices(pts(ri(3, 8), -5, 5)));
  if (P.length >= 3) {
    const t = [ri(-3, 3), ri(-3, 3)], base = cen(P).map(fparse), moved = cen(P.map(p => [p[0] + t[0], p[1] + t[1]])).map(fparse);
    assert.deepEqual(moved, base.map((f, i) => fr(f[0] + BigInt(t[i]) * f[1], f[1])));
    assert.deepEqual(cen([...P].reverse()).map(fparse), base);
  }
  brute += 3;
}

// ---- 入力の誤り（C++ の例外ではなく、図の入力の範囲）---------------------------------------------------------------------
const ERRORS = [
  ["minimum_enclosing_circle", {points: L(pts(17, 0, 3)), seed: "1", epsilon: "1e-10"}, /16 行/],
  ["minimum_enclosing_circle", {points: [["1", "x"]], seed: "1", epsilon: "1e-10"}, /数/],
  ["minimum_enclosing_circle", {points: [], seed: "-1", epsilon: "1e-10"}, /seed/],
  ["circle_intersection", {kind: "circles", a: "0 0", b: "1 1 1", epsilon: "1e-10"}, /3 個/],
  ["triangle_centers", {a: "0 0", b: "1 0", c: "0 1", epsilon: "abc"}, /EPS/],
  ["farthest_pair", {points: [["0.5", "1"]]}, /整数/],
  ["half_plane_intersection", {lines: [["0", "0", "1", "0"]], lower: "-1001 0", upper: "1 1"}, /1000/],
  ["rational_lattice", {vertices: [["1/0", "1"]], max_columns: "10"}, /分母/],
  ["rational_lattice", {vertices: [["101", "0"]], max_columns: "10"}, /100/],
  ["triangle_point_count", {points: [], queries: [["0", "0", "1", "0", "0", "1"]]}, /7 個/],
  ["polygon_union_area", {polygons: [["0", "0", "1"]]}, /組/],
  ["dynamic_convex_hull", {block_size: "2", ops: ["push 1 2"]}, /分かりません/],
  ["dynamic_convex_hull", {block_size: "2", ops: ["hull 1"]}, /引数/],
  ["geometry3d", {points: [["0", "0", "101"]]}, /100/],
  ["robust_predicates", {arithmetic: "exact", a: "0.5 0", b: "1 0", c: "0 1", d: "1 1"}, /整数/],
  ["vectors", {arithmetic: "exact", epsilon: "1e-10", line: "0 0 1.5 0", query: "1 1"}, /整数/],
  ["hull", {arithmetic: "exact", epsilon: "1e-10", points: L(pts(21, 0, 9)), keep: "no"}, /20/],
];
for (const [id, input, pattern] of ERRORS) {
  assert.throws(() => byId[id].run(copy(input)), e => pattern.test(e.message) && !/C\+\+ は/.test(e.message), `${id} ${JSON.stringify(input)}`);
}

// ---- 手順の独立性と、同じ入力で同じ手順 ---------------------------------------------------------------------------------------
function objects(x, seen = new Set()) { if (x && typeof x === "object" && !seen.has(x)) { seen.add(x); for (const v of Object.values(x)) objects(v, seen); } return seen; }
for (const mode of page.modes) {
  const input = copy(mode.examples[0].input), before = JSON.stringify(input), r = mode.run(input), first = JSON.stringify(r.steps);
  assert.equal(JSON.stringify(input), before, `${mode.id}: input unchanged`);
  for (let i = 1; i < r.steps.length; i++) { const prev = objects(r.steps[i - 1]); for (const o of objects(r.steps[i])) assert.ok(!prev.has(o), `${mode.id}: step ${i} shares an object`); }
  assert.equal(JSON.stringify(mode.run(input).steps), first);
  assert.ok(mode.title && mode.keywords && mode.fields.length && mode.points.length && mode.omissions.length && mode.doc && mode.source, `${mode.id}: page fields`);
}
console.log(`computational geometry variants model: ${CPP.length} C++ fixtures, ${EXAMPLE_COUNT} examples, ${brute} brute-force checks, ${ERRORS.length} input errors, ${runs} runs, ${steps} steps; ok`);
