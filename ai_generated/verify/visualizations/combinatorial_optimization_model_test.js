"use strict";
// 組合せ最適化（combinatorial_optimization）のページの 17 件を確かめる。
// ・作業中に C++（combinatorial_optimization/*.hpp を読み込むドライバ）で出した値（下の CPP）と比べる。作業中は同じ比較を
//   乱択入力で約 3 万件（例外を含む）行い、すべて一致した。分数計画（double）だけは相対 1e-12 まで許して比べる。
// ・ページの例がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP）。
// ・素朴な別実装と乱択で比べる：割り当ての全列挙・頂点の部分集合の DP・辺の流量の総当たり・部分集合の総当たり（マトロイド）・
//   頂点の列挙と双対・Farkas・ray の証拠（線形計画）・格子点の総当たり（整数計画）・全順列の貪欲基・部分集合の最小値（劣モジュラ）。
// ・入力の誤り、手順の形と独立性、欄の往復、旧ページの #モードの転送を確かめる。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/combinatorial_optimization/";
global.NTModular = require("../../visualizations/number_theory_basic/modular_model.js");
global.CGKernel = require("../../visualizations/computational_geometry/kernel.js");
for (const [name, file] of [["COAssign", "assignment_model"], ["COMatroid", "matroid_model"], ["COLinear", "lp_model"]]) global[name] = require(DIR + file + ".js");
global.document = {documentElement: {dataset: {}}};
require("../../visualizations/assets/viewer.js");
const {readField} = global.Viewer;
global.Figures = {};
let page, replaced = null, hashSet = null;
global.Viewer = {start: p => { page = p; }};
global.location = {hash: "", replace: url => { replaced = url; }};
global.history = {replaceState: (a, b, url) => { hashSet = url; }};
require(DIR + "app.js");
assert.equal(page.modes.length, 17);
assert.equal(new Set(page.modes.map(m => m.id)).size, 17);
const byId = Object.fromEntries(page.modes.map(m => [m.id, m]));
// 旧ページの #モード：bipartite はフロー・マッチングの図解へ、ほかの 3 つは新しい名前へ
for (const [hash, want] of [["#bipartite", ["../graph_flow/index.html#matching", null]], ["#assignment", [null, "#assignment_problem"]],
  ["#matching", [null, "#general_matching"]], ["#flow", [null, "#min_cost_flow"]], ["#hungarian", [null, null]]]) {
  replaced = hashSet = null; location.hash = hash;
  delete require.cache[require.resolve(DIR + "app.js")];
  require(DIR + "app.js");
  assert.deepEqual([replaced, hashSet], want, hash);
}
location.hash = "";
const copy = x => JSON.parse(JSON.stringify(x));
let seed = 20261213;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const ri = (lo, hi) => lo + random(hi - lo + 1);
const chance = p => random(1000) < p * 1000;
const range = n => Array.from({length: n}, (_, i) => i);
const S = String;

let runs = 0, steps = 0;
function checkSteps(id, out) {
  assert.ok(out.steps.length >= 2, `${id}: steps`);
  for (const step of out.steps) {
    assert.ok(step.title && step.detail, `${id}: title and detail (${step.title})`);
    assert.ok(!/undefined|NaN|\[object/.test(step.title + step.detail + JSON.stringify(step.state)), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(step.panels.some(p => p.graph || p.geo || p.strip || p.grid || p.columns), `${id}: a figure (${step.title})`);
    for (const panel of step.panels) {
      if (panel.columns) for (const row of panel.rows) assert.equal(row.length, panel.columns.length, `${id}: table row width (${panel.title})`);
      if (panel.graph && panel.graph.n) for (const [u, v] of panel.graph.edges) assert.ok(u >= 0 && v >= 0 && u < panel.graph.n && v < panel.graph.n, `${id}: edge ${u}-${v} (${panel.title})`);
      if (panel.grid) assert.ok(panel.grid.every(r => r.length === panel.grid[0].length), `${id}: grid width (${panel.title})`);
    }
    steps++;
  }
  runs++;
  return out;
}
const run = (id, input) => checkSteps(id, byId[id].run(copy(input)));
const excOf = e => { const m = /C\+\+ は (\w+) を投げます/.exec(e.message); if (!m) throw e; return `EXC ${m[1]}`; };
// C++ ドライバと同じ書式の値の列（「|」で区切る。C++ の inf は Infinity と書く）。C++ の例外は「EXC 種類」
function raw(id, input) {
  let out;
  try { out = run(id, input); } catch (e) { return excOf(e); }
  return out.raw.map(S).join(" ");
}
const close = (a, b) => { if (a === b) return true; const x = Number(a), y = Number(b); return !Number.isNaN(x) && !Number.isNaN(y) && Math.abs(x - y) <= 1e-12 * Math.max(1, Math.abs(y)); };
const norm = s => s.replace(/\s+/g, " ").trim();
function same(id, got, want) {
  if (id !== "fractional_programming") return norm(got) === norm(want);
  const a = norm(got).split(" "), b = norm(want).split(" ");
  return a.length === b.length && a.every((x, i) => close(x, b[i]));
}

// ---- C++ の出力（作業中の乱択比較から、種類ごとに答え 3 件と例外の種類ごとに 1 件を選んだもの）------------------------------------
// 値の列は driver の書式：「|」で区切り、有理数は「n/d」、割当の nullopt は「nullopt」。
const CPP = [
  ["hungarian",{"matrix":[["7","5","2","4"],["6","9","-1","-1"]]},"1 | 2 3 | -1 -1 0 1 | 2 -1 | 0 0 0 0"],
  ["hungarian",{"matrix":[["1","x","-3"],["9","-4","7"],["8","9","9"]]},"1 | 2 1 0 | 2 1 0 | -3 -4 8 | 0 0 0"],
  ["hungarian",{"matrix":[["-5","-1","x"],["x","6","9"]]},"1 | 0 1 | 0 1 -1 | -5 6 | 0 0 0"],
  ["hungarian",{"matrix":[["4611686018427387904","-4611686018427387904","-4611686018427387904","x","4611686018427387904"],["4611686018427387904","4611686018427387904","4611686018427387904","-4611686018427387904","4611686018427387904"],["x","-4611686018427387904","x","x","4611686018427387904"]]},"EXC overflow_error"],
  ["assignment_problem",{"matrix":[["-3","-2","5","x"],["0","0","4","-1"]],"objective":"maximize"},"5 | 2 0 | 1 -1 0 -1 | 1 0 | 0 0 4 0"],
  ["assignment_problem",{"matrix":[["5","-5","3","5"],["5","x","x","2"],["x","4","x","-5"],["1","1","x","3"]],"objective":"maximize"},"15 | 2 0 1 3 | 1 2 0 3 | 3 3 4 1 | 2 0 0 2"],
  ["assignment_problem",{"matrix":[[],[],[]],"objective":"maximize"},"nullopt"],
  ["general_matching",{"n":"9","edges":[["7","6"]]},"1 | -1 -1 -1 -1 -1 -1 7 6 -1"],
  ["general_matching",{"n":"8","edges":[["6","0"],["7","1"]]},"2 | 6 7 -1 -1 -1 -1 0 1"],
  ["general_matching",{"n":"4","edges":[["2","0"],["3","1"],["0","2"]]},"2 | 2 3 0 1"],
  ["general_matching",{"n":"2","edges":[["0","0"],["1","2"],["1","1"],["0","0"]]},"EXC out_of_range"],
  ["min_cost_flow",{"n":"3","edges":[["0","2","1","4"],["2","1","1","-3"],["1","1","1","3"],["1","0","1","0"],["1","0","1","-3"],["1","0","1","4"]],"source":"2","sink":"1","limit":"4","method":"flow"},"EXC domain_error"],
  ["min_cost_flow",{"n":"3","edges":[["1","1","0","5"],["0","1","0","4"],["0","2","0","-1"]],"source":"1","sink":"2","limit":"0","method":"slope"},"0:0 | 0 0 0"],
  ["min_cost_flow",{"n":"4","edges":[["1","0","3","-2"],["1","0","3","2"],["1","0","3","3"],["1","0","3","2"]],"source":"1","sink":"2","limit":"1","method":"flow"},"0 0 | 0 0 0 0"],
  ["min_cost_flow",{"n":"6","edges":[["2","3","2","-1"],["0","5","2","0"],["0","3","2","5"],["4","5","2","3"],["4","3","2","5"],["2","3","2","0"],["4","1","2","4"]],"source":"0","sink":"2","limit":"","method":"slope"},"0:0 | 0 0 0 0 0 0 0"],
  ["min_cost_flow",{"n":"2","edges":[["0","1","2","1"],["0","1","2","-2"],["0","1","2","0"],["0","1","2","-2"],["0","1","2","4"]],"source":"0","sink":"0","limit":"","method":"flow"},"EXC invalid_argument"],
  ["matroid_intersection",{"n":"6","first":"graphic 1 / 0-0 0-0 0-0 0-0 0-0 0-0","second":"uniform 2"},"0 | | 8"],
  ["matroid_intersection",{"n":"0","first":"uniform 1","second":"graphic 1 / "},"0 | | 2"],
  ["matroid_intersection",{"n":"6","first":"partition 1 2 0 1 0 1 / 1 1 0","second":"graphic 1 / 0-0 0-0 0-0 0-0 0-0 0-0"},"0 | | 13"],
  ["matroid_intersection",{"n":"0","first":"uniform -1","second":"partition / 1 1"},"EXC invalid_argument"],
  ["matroid_intersection",{"n":"2","first":"graphic 1 / 0-0","second":"graphic 3 / 0-0 2-0"},"EXC out_of_range"],
  ["graphic_matroid",{"vertices":"1","edges":"0-0 0-0 0-0 0-0","queries":["-","0 3 2","0"]},"1 0 0"],
  ["graphic_matroid",{"vertices":"1","edges":"0-0 0-0 0-0 0-0","queries":["3 0 1","1 0","1 3 2 0"]},"0 0 0"],
  ["graphic_matroid",{"vertices":"4","edges":"1-0 3-2 1-0","queries":["0","0 1","0","1"]},"1 1 1 1"],
  ["graphic_matroid",{"vertices":"3","edges":"0-0 0-1 2-0 1-0 2-1","queries":["0 2 3 5","1 3 2 4","5"]},"EXC out_of_range"],
  ["partition_matroid",{"groups":"2 2 2 0 2 2","capacities":"0 2 2","queries":["3 1","1 3 2","4","2 4 3"]},"0 0 1 0"],
  ["partition_matroid",{"groups":"1 0 1 0 1","capacities":"0 1","queries":["4 2 1"]},"0"],
  ["partition_matroid",{"groups":"1 0 1 0 1","capacities":"1 1","queries":["4 3","2","3 4"]},"1 1 1"],
  ["partition_matroid",{"groups":"","capacities":"2 0 0","queries":["0"]},"EXC out_of_range"],
  ["maximum_weight_independent_set",{"kind":"matroid","weights":"-3 -3","matroid":"graphic 3 / 1-0"},"0 |"],
  ["maximum_weight_independent_set",{"kind":"matroid","weights":"5","matroid":"partition 0 / 2 1"},"5 | 0"],
  ["maximum_weight_independent_set",{"kind":"matroid","weights":"2","matroid":"graphic 3 / 0-1"},"2 | 0"],
  ["maximum_weight_independent_set",{"kind":"matroid","weights":"-3 0","matroid":"uniform -1"},"EXC invalid_argument"],
  ["maximum_weight_independent_set",{"kind":"matroid","weights":"0 0 6 5 9","matroid":"graphic 3 / 2-1 1-2 0-0 1-0"},"EXC out_of_range"],
  ["maximum_weight_independent_set",{"kind":"graph","n":"6","weights":"-1 -2 9 4 -1 2","edges":["0 1","0 1"]},"15 | 2 3 5"],
  ["maximum_weight_independent_set",{"kind":"graph","n":"6","weights":"-1 6 1 8 -1 6","edges":["0 1"]},"21 | 1 2 3 5"],
  ["maximum_weight_independent_set",{"kind":"graph","n":"4","weights":"9 0 7 -2","edges":[]},"16 | 0 2"],
  ["linear_matroid_parity",{"modulus":"5","method":"randomized","trials":"0","seed":"45831385","pairs":["1 -1 0 -3 | -2 1 1 -1","-2 -1 1 0 | -2 3 0 3","3 -1 -2 0 | 0 0 3 3"]},"EXC invalid_argument"],
  ["linear_matroid_parity",{"modulus":"7","method":"randomized","trials":"4","seed":"327436548","pairs":["3 1 3 -1 | 0 -2 2 -3","-1 -1 -3 1 | 0 -1 0 0","-2 0 -2 3 | 0 -1 -3 0","1 -3 1 1 | 3 2 2 -1"]},"2 | 0 2"],
  ["linear_matroid_parity",{"modulus":"3","method":"randomized","trials":"1","seed":"294725854","pairs":[]},"0 |"],
  ["linear_matroid_parity",{"modulus":"7","method":"randomized","trials":"1","seed":"385253620","pairs":["0 3 | 3 2","-1 3 | -3 3","2 0 | 2 -1","1 0 | -3 -2"]},"1 | 0"],
  ["matroid_union",{"n":"4","matroids":["partition 0 1 0 1 / 2 1","graphic 2 / 1-0 1-0 1-0 1-0","partition 0 1 0 1 / 2 0"]},"4 1 | 0 0 0 1 | 11"],
  ["matroid_union",{"n":"5","matroids":["uniform 4","partition 0 0 0 0 0 / 0","uniform 1"]},"5 1 | 0 0 0 0 2 | 14"],
  ["matroid_union",{"n":"6","matroids":["partition 0 1 0 1 0 1 / 1 2","partition 1 0 1 0 1 0 / 1 2","uniform -1"]},"EXC invalid_argument"],
  ["matroid_union",{"n":"6","matroids":["partition 0 1 0 1 0 1 / 2 2","partition 1 0 1 0 1 0 / 1 2","partition 0 1 0 1 0 1 / 0 0"]},"6 1 | 0 0 0 0 1 1 | 19"],
  ["matroid_union",{"n":"5","matroids":["uniform 4","partition 0 1 0 1 / 0 1"]},"EXC out_of_range"],
  ["weighted_matroid_intersection",{"weights":"9 8 0","first":"uniform 0","second":"partition 1 1 0 / 2 0 2"},"0 | | 0 | 8"],
  ["weighted_matroid_intersection",{"weights":"","first":"partition / 1 1","second":"partition / 0 2"},"0 | | 0 | 2"],
  ["weighted_matroid_intersection",{"weights":"1 3 4","first":"uniform 0","second":"partition 0 0 / 0"},"EXC out_of_range"],
  ["weighted_matroid_intersection",{"weights":"6 9 6 4 7","first":"partition 1 0 1 0 1 / 2 1","second":"uniform 0"},"0 | | 0 | 12"],
  ["weighted_matroid_intersection",{"weights":"-2 8 -2 6 2","first":"uniform -1","second":"graphic 3 / 2-1 1-1 0-2 1-2"},"EXC invalid_argument"],
  ["linear_program",{"A":[["-2","3"]],"b":"-5/3","c":"-2 -1","variables":"nonnegative","max_pivots":"100000"},"optimal -5/3 | 5/6 0/1 | 1/1 | | 1"],
  ["linear_program",{"A":[],"b":"","c":"0 0 -3","variables":"free","max_pivots":"100000"},"unbounded 0/1 | 0/1 0/1 0/1 | | 0/1 0/1 -1/1 | 0"],
  ["linear_program",{"A":[["0","-1"],["-1","-1"]],"b":"2 4","c":"-1 -2","variables":"free","max_pivots":"100000"},"optimal 6/1 | -2/1 -2/1 | 1/1 1/1 | | 2"],
  ["low_dimensional_lp",{"dimension":"2","A":[["1","-3"],["2","-1"]],"b":"2 0","c":"2 1","max_bases":"100000"},"unbounded 2/1 | 1/2 1/1 | 1/2 1/1 | 9"],
  ["low_dimensional_lp",{"dimension":"1","A":[["1"],["2"]],"b":"0 0","c":"-1","max_bases":"3"},"unbounded 1/1 | -1/1 | -1/1 | 3"],
  ["low_dimensional_lp",{"dimension":"1","A":[["2"],["1"],["-1"]],"b":"6 6 -2","c":"-1","max_bases":"4"},"iteration_limit -2/1 | 2/1 | | 4"],
  ["integer_program",{"A":[["-3","4","-1"]],"b":"13/1","c":"0 3 2","lower":"-2 1 0","upper":"2 1 1","max_nodes":"10000","max_pivots":"100000"},"optimal 5/1 | -2 1 1 | 5/1 | 1"],
  ["integer_program",{"A":[["0"],["3"]],"b":"12/2 14/3","c":"-2","lower":"-2","upper":"1","max_nodes":"10000","max_pivots":"100000"},"optimal 4/1 | -2 | 4/1 | 1"],
  ["integer_program",{"A":[["-2"],["1"],["0"]],"b":"9/1 7/1 6/1","c":"1","lower":"1","upper":"2","max_nodes":"10000","max_pivots":"100000"},"optimal 2/1 | 2 | 2/1 | 1"],
  ["fractional_programming",{"points":[["2","1"]],"method":"bisection","start":"3","lower":"-1","upper":"5","denominator_lower_bound":"2","max_iterations":"128"},"EXC invalid_argument"],
  ["fractional_programming",{"points":[["5","1"],["8","1"]],"method":"dinkelbach","start":"-1","lower":"1","upper":"5","denominator_lower_bound":"1","max_iterations":"128"},"converged 8 8 8 1"],
  ["fractional_programming",{"points":[],"method":"dinkelbach","start":"-1","lower":"-3","upper":"-3","denominator_lower_bound":"1","max_iterations":"128"},"infeasible - -Infinity Infinity 1"],
  ["fractional_programming",{"points":[["7","4"],["6","1"]],"method":"dinkelbach","start":"3","lower":"1","upper":"5","denominator_lower_bound":"1","max_iterations":"128"},"converged 6 6 6 1"],
  ["base_polyhedron",{"weights":"3 5 -1 1/2","objective":"maximize","modular":"0 2 1 0","cover":[],"edges":[]},"9/1 0/1 | 0/1 2/1 1/1 0/1 | 1 0 3 2 | 0/1 2/1 2/1 2/1 3/1 | 5"],
  ["base_polyhedron",{"weights":"-2 -1/3 1/4","objective":"maximize","modular":"-2 0 0","cover":[],"edges":["2 1 0","1 0 1"]},"17/3 0/1 | -3/1 1/1 0/1 | 2 1 0 | 0/1 0/1 1/1 -2/1 | 4"],
  ["base_polyhedron",{"weights":"","objective":"minimize","modular":"","cover":[],"edges":[]},"0/1 0/1 | | | 0/1 | 1"],
  ["submodular_optimization",{"method":"minimize","n":"1","max_iterations":"256","max_pivots":"100000","modular":"","cover":["1 3"],"edges":["0 0 1","0 0 1","0 0 1","0 0 0"]},"optimal 0/1 0/1 | | 0 1 2"],
  ["submodular_optimization",{"method":"minimize","n":"0","max_iterations":"256","max_pivots":"100000","modular":"","cover":[],"edges":[]},"optimal 0/1 0/1 | | 0 1 1"],
  ["submodular_optimization",{"method":"minimize","n":"2","max_iterations":"0","max_pivots":"100000","modular":"2 3","cover":[],"edges":["1 0 2","1 0 2","1 0 0"]},"iteration_limit 0/1 -1/1 | | 0 1 3"],
  ["submodular_optimization",{"method":"greedy","n":"1","k":"4","modular":"","cover":["-"],"edges":[]},"0/1 | 0 | 2"],
  ["submodular_optimization",{"method":"greedy","n":"1","k":"4","modular":"3","cover":["2"],"edges":[]},"4/1 | 0 | 2"],
  ["submodular_optimization",{"method":"greedy","n":"1","k":"0","modular":"","cover":["2 0"],"edges":[]},"0/1 | | 1"],
  ["submodular_optimization",{"method":"greedy","n":"4","k":"5","modular":"0 2 0 2","cover":["1 3","3 1","2 0 3","2"],"edges":["0 3 1"]},"EXC invalid_argument"],
];
const EXAMPLE_CPP = {
  "hungarian": ["5 | 1 0 2 | 1 0 2 | 3 2 2 | 0 -2 0","-14 | 0 1 | 0 1 -1 | -5 -9 | 0 0 0","9 | 0 1 2 | 0 1 2 | 3 2 6 | -2 0 0","nullopt","EXC overflow_error"],
  "assignment_problem": ["9 | 0 2 | 0 -1 1 | 5 4 | 0 0 0","15 | 1 0 | 1 0 -1 | 8 7 | 0 0 0","nullopt","-7 | 1 0 2 | 1 0 2 | -1 -4 -5 | 3 0 0"],
  "general_matching": ["2 | 1 0 3 2","3 | 1 0 3 2 5 4","4 | 1 0 3 2 5 4 9 -1 -1 6","2 | 1 0 3 2 -1 -1","EXC out_of_range"],
  "min_cost_flow": ["0:0 2:4 3:9 | 2 2 1 1","1 2 | 1 1 0 0","2 2 | 1 1 0 1 1 0 1 1","EXC domain_error","EXC invalid_argument"],
  "matroid_intersection": ["2 | 0 1 | 13","3 | 0 2 4 | 26","3 | 0 3 4 | 21","EXC invalid_argument"],
  "graphic_matroid": ["1 0","0 1 0 1","EXC out_of_range"],
  "partition_matroid": ["1 0","0 1 1","EXC invalid_argument"],
  "maximum_weight_independent_set": ["8 | 1 2","12 | 0 2 4","9 | 2 4","7 | 0 3","EXC invalid_argument"],
  "linear_matroid_parity": ["2 | 0 1","2 | 0 2","2 | 0 2","1 | 0","EXC invalid_argument"],
  "matroid_union": ["5 1 | 0 1 0 0 1 | 13","6 1 | 0 0 0 1 1 1 | 20","3 0 | 0 1 1 -1 | 17"],
  "weighted_matroid_intersection": ["13 | 1 2 | 0 8 13 | 38","7 | 0 3 | 0 5 7 | 38","11 | 0 2 4 | 0 5 9 11 | 68"],
  "linear_program": ["optimal 10/1 | 2/1 2/1 | 2/1 1/1 0/1 | | 2","optimal -2/1 | 2/1 0/1 | 1/1 0/1 0/1 | | 1","infeasible - | | 1/1 1/1 | | 1","unbounded 1/1 | 1/1 0/1 | | 1/1 1/1 | 1","optimal 7/1 | -3/1 4/1 | 0/1 2/1 1/1 | | 2"],
  "low_dimensional_lp": ["optimal 8/1 | 4/1 0/1 | | 21","unbounded 1/1 | 0/1 1/1 | 1/1 1/1 | 5","optimal 3/1 | 3/1 -1/1 | | 10","infeasible - | | | 15","optimal 1/1 | -1/1 | | 4"],
  "integer_program": ["optimal 9/1 | 3 0 | 9/1 | 7","optimal 16/1 | 0 4 | 16/1 | 5","infeasible - | | - | 3","node_limit - | | 83/5 | 2"],
  "fractional_programming": ["converged 2.5 2.5 2.5 2","converged 2.5 2.5 2.5000000000022737 42","invalid_bracket 2.5 3 5 1","infeasible - -Infinity Infinity 1","EXC invalid_argument"],
  "base_polyhedron": ["9/1 0/1 | 2/1 1/1 1/1 | 0 1 2 | 0/1 2/1 3/1 4/1 | 4","7/1 0/1 | 1/1 1/1 2/1 | 2 1 0 | 0/1 2/1 3/1 4/1 | 4","21/2 0/1 | 3/1 -5/1 2/1 | 2 0 1 | 0/1 2/1 5/1 0/1 | 4"],
  "submodular_optimization": ["optimal -1/1 -1/1 | 1 | 2 2 12","optimal 0/1 0/1 | | 4 4 20","iteration_limit -2/1 -7/1 | 0 1 2 | 1 2 8","6/1 | 0 2 | 8","EXC invalid_argument"],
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
    // 欄に表示した値を読み直しても同じ値になる（例の値は欄の形で書く）
    for (const field of mode.fields) {
      assert.ok(field.key in ex.input, `${mode.id} ${ex.name}: field ${field.key}`);
      const v = ex.input[field.key];
      const shown = field.type === "lines" ? v.map(x => (Array.isArray(x) ? x.join(" ") : x)).join("\n") : field.type === "matrix" ? v.map(r => r.join(" ")).join("\n") : S(v);
      assert.deepEqual(readField(field, shown), v, `${mode.id} ${ex.name}: ${field.key} round trip`);
    }
    for (const key of Object.keys(ex.input)) assert.ok(mode.fields.some(f => f.key === key), `${mode.id} ${ex.name}: extra key ${key}`);
    EXAMPLE_COUNT++;
  });
}

// ---- 素朴な別実装との比較 ---------------------------------------------------------------------------------------------
let brute = 0;
const {q} = CGKernel;
const Q = s => { const [n, d] = S(s).split("/"); return q(BigInt(n), BigInt(d || 1)); };
const ZERO = q(0n);
// raw を「|」で区切った組に分ける（最小費用流の「流量 費用」のような空白入りの値も 1 語ずつに）
const groups = r => { const out = [[]]; for (const t of r.flatMap(x => S(x).split(" ").filter(Boolean))) if (t === "|") out.push([]); else out[out.length - 1].push(t); return out; };
const call = (id, input) => { try { return run(id, input); } catch (e) { return {exc: excOf(e)}; } };
const subsets = n => range(1 << n).map(mask => range(n).filter(i => mask >> i & 1));

// 割当：行から列への単射を全部試す（x は使えない組）
function bestAssignment(cost, maximize) {
  const n = cost.length, m = n ? cost[0].length : 0;
  let best = null;
  const used = Array(m).fill(false), pick = [];
  const go = (i, sum) => {
    if (i === n) { if (best === null || (maximize ? sum > best : sum < best)) best = sum; return; }
    for (let j = 0; j < m; j++) if (!used[j] && cost[i][j] !== "x") { used[j] = true; pick.push(j); go(i + 1, sum + BigInt(cost[i][j])); pick.pop(); used[j] = false; }
  };
  go(0, 0n);
  return best;
}
for (let t = 0; t < 400; t++) {
  const n = ri(0, 4), m = n ? ri(n > 1 ? n - 1 : 0, 5) : 0, maximize = chance(0.5);
  const matrix = range(n).map(() => range(m).map(() => (chance(0.2) ? "x" : S(ri(-6, 9)))));
  const id = t % 2 ? "hungarian" : "assignment_problem";
  const input = id === "hungarian" ? {matrix} : {matrix, objective: maximize ? "maximize" : "minimize"};
  const want = bestAssignment(matrix, id === "assignment_problem" && maximize);
  const r = groups(run(id, input).raw);
  if (want === null) { assert.deepEqual(r, [["nullopt"]], JSON.stringify(input)); brute++; continue; }
  const [[cost], rowTo, colTo, u, v] = r;
  assert.equal(BigInt(cost), want, JSON.stringify(input));
  assert.equal(rowTo.length, n);
  rowTo.forEach((j, i) => { assert.notEqual(matrix[i][j], "x"); assert.equal(colTo[j], S(i)); });
  assert.equal(rowTo.reduce((s, j, i) => s + BigInt(matrix[i][j]), 0n), want);
  if (id === "hungarian") {
    // 双対の解：使える組で u + v ≤ 費用、割り当てた組で等号
    for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) if (matrix[i][j] !== "x") {
      const slack = BigInt(matrix[i][j]) - BigInt(u[i]) - BigInt(v[j]);
      assert.ok(slack >= 0n && (rowTo[i] !== S(j) || slack === 0n), `${JSON.stringify(input)} dual ${i} ${j}`);
    }
  }
  brute++;
}

// 一般グラフの最大マッチング：最小番号の頂点を使わないか、隣と組にするかの全探索
for (let t = 0; t < 300; t++) {
  const n = ri(0, 9), edges = n ? range(ri(0, 13)).map(() => [random(n), random(n)]) : [];
  const adj = range(n).map(() => new Set());
  for (const [a, b] of edges) if (a !== b) { adj[a].add(b); adj[b].add(a); }
  const memo = new Map();
  const best = mask => {
    if (!mask) return 0;
    if (memo.has(mask)) return memo.get(mask);
    const v = 31 - Math.clz32(mask & -mask), rest = mask & ~(1 << v);
    let r = best(rest);
    for (const w of adj[v]) if (rest >> w & 1) r = Math.max(r, 1 + best(rest & ~(1 << w)));
    memo.set(mask, r);
    return r;
  };
  const [[card], mate] = groups(run("general_matching", {n: S(n), edges: edges.map(e => e.map(S))}).raw);
  assert.equal(Number(card), best((1 << n) - 1), JSON.stringify(edges));
  let pairs = 0;
  mate.forEach((w, v) => { if (w !== "-1") { assert.equal(mate[Number(w)], S(v)); assert.ok(adj[v].has(Number(w))); pairs++; } });
  assert.equal(pairs, 2 * Number(card));
  brute++;
}

// 最小費用流：辺の流量を全部試し、各流量の最小費用を出す。流量の上限が 0 なら何もせず 0 を返し、
// そうでなければ負の閉路（流量 0 のまま費用を下げられる）があると domain_error（つながっていない成分の閉路も含む）
for (let t = 0; t < 300; t++) {
  const n = ri(2, 4), edges = range(ri(0, 5)).map(() => [random(n), random(n), ri(0, 2), ri(-2, 4)]);
  const s = random(n), sink = (s + 1 + random(n - 1)) % n, method = chance(0.5) ? "flow" : "slope", limit = chance(0.5) ? "" : S(ri(0, 4));
  const minCost = new Map();
  const flows = Array(edges.length).fill(0);
  const go = i => {
    if (i === edges.length) {
      const net = Array(n).fill(0);
      let cost = 0;
      edges.forEach(([a, b, , c], k) => { net[a] -= flows[k]; net[b] += flows[k]; cost += c * flows[k]; });
      if (net.some((x, v) => v !== s && v !== sink && x !== 0) || net[s] > 0) return;
      const f = -net[s];
      if (!minCost.has(f) || cost < minCost.get(f)) minCost.set(f, cost);
      return;
    }
    for (let x = 0; x <= edges[i][2]; x++) { flows[i] = x; go(i + 1); }
  };
  go(0);
  const input = {n: S(n), edges: edges.map(e => e.map(S)), source: S(s), sink: S(sink), limit, method};
  const r = call("min_cost_flow", input);
  if (limit === "0") { assert.deepEqual(r.raw.map(S), [method === "flow" ? "0 0" : "0:0", "|", ...edges.map(() => "0")], JSON.stringify(input)); brute++; continue; }
  if (minCost.get(0) < 0) { assert.equal(r.exc, "EXC domain_error", JSON.stringify(input)); brute++; continue; }
  assert.ok(!r.exc, `${JSON.stringify(input)}: ${r.exc}`);
  const maxFlow = Math.max(...minCost.keys()), want = limit === "" ? maxFlow : Math.min(maxFlow, Number(limit));
  const g = groups(r.raw);
  const edgeFlows = g[1].map(Number);
  assert.equal(edgeFlows.length, edges.length);
  edgeFlows.forEach((x, k) => assert.ok(x >= 0 && x <= edges[k][2]));
  if (method === "flow") {
    const [f, c] = g[0].map(Number);
    assert.deepEqual([f, c], [want, minCost.get(want)], JSON.stringify(input));
  } else {
    // 折れ点の (流量, 費用) は最小費用の折れ線の上にあり、最後が送れる流量
    const points = g[0].join(" ").split(" ").map(p => p.split(":").map(Number));
    assert.deepEqual(points[0], [0, 0]);
    for (const [f, c] of points) assert.equal(c, minCost.get(f), JSON.stringify(input));
    assert.equal(points[points.length - 1][0], want);
    for (let f = 0; f <= want; f++) {
      const k = points.findIndex(p => p[0] >= f), [f1, c1] = points[k], [f0, c0] = points[Math.max(0, k - 1)];
      const c = f1 === f ? c1 : c0 + (c1 - c0) * (f - f0) / (f1 - f0);
      assert.ok(Math.abs(c - minCost.get(f)) < 1e-9, `${JSON.stringify(input)} slope at ${f}`);
    }
  }
  brute++;
}

// マトロイド：一様・分割・グラフ的マトロイドの独立性を別に書き、部分集合を総当たりする
function oracle(spec, n) {
  const [kind, ...rest] = spec.trim().split(/\s+/);
  if (kind === "uniform") { const k = Number(rest[0]); return set => set.length <= k; }
  const text = spec.trim().slice(kind.length), [left, right] = text.split("/").map(x => x.trim().split(/\s+/).filter(Boolean));
  if (kind === "partition") { const caps = right.map(Number), g = left.map(Number); return set => caps.every((c, k) => set.filter(e => g[e] === k).length <= c); }
  const V = Number(left[0]), es = right.map(x => x.split("-").map(Number));
  assert.equal(es.length, n);
  return set => { const p = range(V); const find = x => (p[x] === x ? x : (p[x] = find(p[x]))); for (const e of set) { const [a, b] = es[e].map(find); if (a === b) return false; p[a] = b; } return true; };
}
function spec(n) {
  const k = random(3);
  if (k === 0) return `uniform ${ri(0, 4)}`;
  if (k === 1) { const caps = range(ri(1, 3)).map(() => ri(0, 2)); return `partition ${range(n).map(() => random(caps.length)).join(" ")} / ${caps.join(" ")}`; }
  const v = ri(1, 4);
  return `graphic ${v} / ${range(n).map(() => `${random(v)}-${random(v)}`).join(" ")}`;
}
const setOf = g => g.map(Number);
for (let t = 0; t < 250; t++) {
  const n = ri(0, 6), a = spec(n), b = spec(n), A = oracle(a, n), B = oracle(b, n), weights = range(n).map(() => ri(-3, 9));
  const all = subsets(n);
  // 共通の独立集合の最大の大きさ
  const [[size], sel] = groups(run("matroid_intersection", {n: S(n), first: a, second: b}).raw);
  const common = all.filter(s => A(s) && B(s));
  assert.equal(Number(size), Math.max(...common.map(s => s.length)), `${a} ; ${b}`);
  assert.ok(A(setOf(sel)) && B(setOf(sel)) && sel.length === Number(size));
  // 大きさごとの最大の重み（重み付き交差）
  const wg = groups(run("weighted_matroid_intersection", {weights: weights.join(" "), first: a, second: b}).raw);
  const bySize = [];
  for (const s of common) { const w = s.reduce((x, e) => x + weights[e], 0); bySize[s.length] = Math.max(bySize[s.length] ?? -Infinity, w); }
  assert.deepEqual(wg[2].map(Number), bySize, `${weights} ${a} ; ${b}`);
  assert.equal(Number(wg[0][0]), Math.max(...bySize));
  assert.ok(A(setOf(wg[1])) && B(setOf(wg[1])) && setOf(wg[1]).reduce((x, e) => x + weights[e], 0) === Number(wg[0][0]));
  // 最大重みの独立集合（マトロイドの貪欲）
  const mw = groups(run("maximum_weight_independent_set", {kind: "matroid", weights: weights.join(" "), matroid: a}).raw);
  assert.equal(Number(mw[0][0]), Math.max(...all.filter(A).map(s => s.reduce((x, e) => x + weights[e], 0))), `${weights} ${a}`);
  assert.ok(A(setOf(mw[1])));
  // マトロイド和：要素をどのマトロイドに入れるか（入れないか）を全部試す
  const specs = range(ri(1, 3)).map(() => spec(n)), Ms = specs.map(x => oracle(x, n));
  let best = 0;
  for (let code = 0; code < (Ms.length + 1) ** n; code++) {
    const parts = Ms.map(() => []);
    let c = code;
    for (let e = 0; e < n; e++) { const j = c % (Ms.length + 1); c = Math.floor(c / (Ms.length + 1)); if (j < Ms.length) parts[j].push(e); }
    if (parts.every((p, j) => Ms[j](p))) best = Math.max(best, parts.reduce((x, p) => x + p.length, 0));
  }
  const ug = groups(run("matroid_union", {n: S(n), matroids: specs.map(x => x.split(/\s+/))}).raw);
  assert.equal(Number(ug[0][0]), best, specs.join(" ; "));
  assert.equal(ug[0][1], best === n ? "1" : "0");
  assert.ok(Ms.every((M, j) => M(ug[1].flatMap((x, e) => (x === S(j) ? [e] : [])))));
  // グラフ的・分割マトロイドの問い合わせ
  if (a.startsWith("graphic") || a.startsWith("partition")) {
    const queries = range(ri(1, 4)).map(() => all[random(all.length)]);
    const [left, right] = a.slice(a.indexOf(" ") + 1).split("/").map(x => x.trim());
    const input = a.startsWith("graphic") ? {vertices: left, edges: right, queries: queries.map(s => (s.length ? s.map(S).join(" ") : "-"))}
      : {groups: left, capacities: right, queries: queries.map(s => (s.length ? s.map(S).join(" ") : "-"))};
    input.queries = input.queries.map(x => (x.includes(" ") ? x.split(" ") : x));
    const answers = run(a.startsWith("graphic") ? "graphic_matroid" : "partition_matroid", input).raw.map(S);
    assert.deepEqual(answers, queries.map(s => (A(s) ? "1" : "0")), `${a} ${JSON.stringify(queries)}`);
  }
  brute += 5;
}

// 一般グラフの最大重み独立集合（分枝限定）：頂点の部分集合を総当たり
for (let t = 0; t < 200; t++) {
  const n = ri(0, 8), weights = range(n).map(() => ri(-2, 9)), edges = n > 1 ? range(ri(0, 12)).map(() => { const a = random(n); return [a, (a + 1 + random(n - 1)) % n]; }) : [];
  let best = 0;
  for (const s of subsets(n)) if (edges.every(([a, b]) => !(s.includes(a) && s.includes(b)))) best = Math.max(best, s.reduce((x, e) => x + weights[e], 0));
  const g = groups(run("maximum_weight_independent_set", {kind: "graph", n: S(n), weights: weights.join(" "), edges: edges.map(e => e.map(S))}).raw);
  assert.equal(Number(g[0][0]), best, `${weights} ${JSON.stringify(edges)}`);
  assert.ok(edges.every(([a, b]) => !(g[1].includes(S(a)) && g[1].includes(S(b)))));
  brute++;
}

// 線形マトロイドパリティ：組の部分集合を総当たりし、選んだ 2|S| 本の階数（mod p）を調べる
function rankMod(rows, p) {
  const a = rows.map(r => r.map(x => ((x % p) + p) % p));
  let r = 0;
  const d = a.length ? a[0].length : 0;
  for (let c = 0; c < d && r < a.length; c++) {
    const k = a.findIndex((row, i) => i >= r && row[c]);
    if (k < 0) continue;
    [a[r], a[k]] = [a[k], a[r]];
    for (let i = 0; i < a.length; i++) if (i !== r && a[i][c]) { const f = Number(BigInt(a[i][c]) * BigInt(inv(a[r][c], p)) % BigInt(p)); a[i] = a[i].map((x, j) => Number(((BigInt(x) - BigInt(f) * BigInt(a[r][j])) % BigInt(p) + BigInt(p)) % BigInt(p))); }
    r++;
  }
  return r;
}
function inv(x, p) { let r = 1n, b = BigInt(x), e = BigInt(p - 2); const P = BigInt(p); for (; e; e >>= 1n, b = b * b % P) if (e & 1n) r = r * b % P; return Number(r); }
for (let t = 0; t < 150; t++) {
  const p = [2, 3, 5, 7, 998244353][random(5)], d = ri(1, 5), pairs = range(ri(0, 5)).map(() => [range(d).map(() => ri(-3, 3)), range(d).map(() => ri(-3, 3))]);
  const text = pairs.map(([u, v]) => [...u.map(S), "|", ...v.map(S)]);
  let best = 0;
  for (const s of subsets(pairs.length)) if (rankMod(s.flatMap(i => pairs[i]), p) === 2 * s.length) best = Math.max(best, s.length);
  const exact = groups(run("linear_matroid_parity", {pairs: text, method: "exact", modulus: S(p), trials: "1", seed: "1"}).raw);
  assert.equal(Number(exact[0][0]), best, `${p} ${JSON.stringify(pairs)}`);
  const rand = groups(run("linear_matroid_parity", {pairs: text, method: "randomized", modulus: S(p), trials: S(ri(1, 4)), seed: S(random(1e6))}).raw);
  const chosen = setOf(rand[1]);
  assert.ok(Number(rand[0][0]) <= best && chosen.length === Number(rand[0][0]) && rankMod(chosen.flatMap(i => pairs[i]), p) === 2 * chosen.length, `${p} ${JSON.stringify(pairs)}`);
  brute++;
}

// 線形計画：最適なら主・双対の実行可能性と値の一致、実行不能なら Farkas の証拠、非有界なら ray を確かめる。
// 非負の変数では、制約と x ≥ 0 から D 本を等号にした頂点を全部試した最大値とも比べる
const dotQ = (a, x) => a.reduce((s, v, j) => s.add(v.mul(x[j])), ZERO);
function solve(rows, rhs) {
  const n = rows.length, a = rows.map((r, i) => [...r, rhs[i]]);
  for (let c = 0; c < n; c++) {
    const k = a.findIndex((row, i) => i >= c && row[c].sign());
    if (k < 0) return null;
    [a[c], a[k]] = [a[k], a[c]];
    for (let i = 0; i < n; i++) if (i !== c && a[i][c].sign()) { const f = a[i][c].div(a[c][c]); a[i] = a[i].map((x, j) => x.sub(f.mul(a[c][j]))); }
  }
  return range(n).map(i => a[i][n].div(a[i][i]));
}
function* choose(n, k, from = 0, acc = []) { if (acc.length === k) { yield acc.slice(); return; } for (let i = from; i < n; i++) { acc.push(i); yield* choose(n, k, i + 1, acc); acc.pop(); } }
for (let t = 0; t < 250; t++) {
  const m = ri(0, 3), n = ri(1, 3), free = chance(0.3);
  const A = range(m).map(() => range(n).map(() => ri(-3, 3))), b = range(m).map(() => (chance(0.3) ? `${ri(-5, 6)}/${ri(1, 3)}` : S(ri(-2, 6)))), c = range(n).map(() => ri(-3, 3));
  const input = {A: A.map(r => r.map(S)), b: b.join(" "), c: c.join(" "), variables: free ? "free" : "nonnegative", max_pivots: "100000"};
  const g = groups(run("linear_program", input).raw), status = g[0][0];
  const AQ = A.map(r => r.map(x => q(BigInt(x)))), bQ = b.map(Q), cQ = c.map(x => q(BigInt(x)));
  const feasible = x => AQ.every((r, i) => dotQ(r, x).cmp(bQ[i]) <= 0) && (free || x.every(v => v.sign() >= 0));
  const colDot = (y, j) => AQ.reduce((s, r, i) => s.add(r[j].mul(y[i])), ZERO);
  if (status === "optimal") {
    const x = g[1].map(Q), y = g[2].map(Q), value = Q(g[0][1]);
    assert.ok(feasible(x) && dotQ(cQ, x).eq(value), JSON.stringify(input));
    assert.ok(y.length === m && y.every(v => v.sign() >= 0) && dotQ(bQ, y).eq(value), `${JSON.stringify(input)} dual`);
    for (let j = 0; j < n; j++) assert.ok(free ? colDot(y, j).eq(cQ[j]) : colDot(y, j).cmp(cQ[j]) >= 0, `${JSON.stringify(input)} dual column ${j}`);
  } else if (status === "infeasible") {
    const y = g[2].map(Q);
    assert.ok(y.length === m && y.every(v => v.sign() >= 0) && dotQ(bQ, y).sign() < 0, `${JSON.stringify(input)} farkas`);
    for (let j = 0; j < n; j++) assert.ok(free ? colDot(y, j).sign() === 0 : colDot(y, j).sign() >= 0, `${JSON.stringify(input)} farkas column ${j}`);
  } else {
    assert.equal(status, "unbounded", JSON.stringify(input));
    const x = g[1].map(Q), ray = g[3].map(Q);
    assert.ok(feasible(x) && AQ.every(r => dotQ(r, ray).sign() <= 0) && (free || ray.every(v => v.sign() >= 0)) && dotQ(cQ, ray).sign() > 0, `${JSON.stringify(input)} ray`);
  }
  if (!free) {
    // x ≥ 0 の多面体は頂点を持つので、実行可能なら最適値は頂点のどれか
    const rows = [...AQ, ...range(n).map(j => range(n).map(k => q(j === k ? -1n : 0n)))], rhs = [...bQ, ...range(n).map(() => ZERO)];
    let best = null;
    for (const idx of choose(rows.length, n)) { const x = solve(idx.map(i => rows[i]), idx.map(i => rhs[i])); if (x && feasible(x)) { const v = dotQ(cQ, x); if (!best || v.cmp(best) > 0) best = v; } }
    assert.equal(best === null, status === "infeasible", JSON.stringify(input));
    if (status === "optimal") assert.ok(best.eq(Q(g[0][1])), JSON.stringify(input));
  }
  // 低次元の線形計画（変数は自由）：自由変数の線形計画と同じ答え。非有界なら ray を確かめる
  if (n <= 3) {
    const low = groups(run("low_dimensional_lp", {dimension: S(n), A: input.A, b: input.b, c: input.c, max_bases: "100000"}).raw);
    const ref = free ? g : groups(run("linear_program", {...input, variables: "free"}).raw);
    assert.equal(low[0][0], ref[0][0], `${JSON.stringify(input)} low dimensional`);
    if (low[0][0] === "optimal") assert.ok(Q(low[0][1]).eq(Q(ref[0][1])));
    if (low[0][0] !== "infeasible") assert.ok(AQ.every((r, i) => dotQ(r, low[1].map(Q)).cmp(bQ[i]) <= 0));
    if (low[0][0] === "unbounded") { const ray = low[2].map(Q); assert.ok(AQ.every(r => dotQ(r, ray).sign() <= 0) && dotQ(cQ, ray).sign() > 0); }
  }
  brute += 2;
}

// 整数計画：箱の中の格子点を全部試す
for (let t = 0; t < 200; t++) {
  const m = ri(1, 3), n = ri(1, 3);
  const A = range(m).map(() => range(n).map(() => ri(-3, 4))), b = range(m).map(() => `${ri(-2, 14)}/${ri(1, 3)}`), c = range(n).map(() => ri(-3, 4));
  const lower = range(n).map(() => ri(-2, 1)), upper = lower.map(x => x + ri(0, 3));
  const input = {A: A.map(r => r.map(S)), b: b.join(" "), c: c.join(" "), lower: lower.join(" "), upper: upper.join(" "), max_nodes: "10000", max_pivots: "100000"};
  let best = null;
  const x = Array(n).fill(0);
  const go = j => {
    if (j === n) { if (A.every((r, i) => Q(r.reduce((s, v, k) => s + v * x[k], 0)).cmp(Q(b[i])) <= 0)) { const v = c.reduce((s, w, k) => s + w * x[k], 0); if (best === null || v > best) best = v; } return; }
    for (x[j] = lower[j]; x[j] <= upper[j]; x[j]++) go(j + 1);
  };
  go(0);
  const g = groups(run("integer_program", input).raw);
  if (best === null) assert.equal(g[0][0], "infeasible", JSON.stringify(input));
  else {
    assert.equal(g[0][0], "optimal", JSON.stringify(input));
    assert.ok(Q(g[0][1]).eq(q(BigInt(best))), JSON.stringify(input));
    const sol = g[1].map(Number);
    assert.ok(sol.every((v, k) => v >= lower[k] && v <= upper[k]) && c.reduce((s, w, k) => s + w * sol[k], 0) === best);
  }
  brute++;
}

// 分数計画：Dinkelbach の比は点の比の最大値と一致し、二分探索は 1e-9 まで近づく
for (let t = 0; t < 200; t++) {
  const points = range(ri(1, 5)).map(() => [ri(-4, 9), [1, 2, 4][random(3)]]), method = chance(0.5) ? "dinkelbach" : "bisection";
  const ratio = Math.max(...points.map(([a, d]) => a / d));
  const input = {points: points.map(p => p.map(S)), method, start: S(ri(-2, 3)), lower: "-5", upper: "10", denominator_lower_bound: "1", max_iterations: "128"};
  const g = groups(run("fractional_programming", input).raw)[0];
  assert.equal(g[0], "converged", JSON.stringify(input));
  assert.ok(Math.abs(Number(g[1]) - ratio) <= (method === "dinkelbach" ? 1e-12 : 1e-9) * Math.max(1, Math.abs(ratio)), `${JSON.stringify(input)}: ${g[1]} != ${ratio}`);
  brute++;
}

// 劣モジュラ関数 F(S) = Σ w + カット + 被覆
function setFunction(n, modular, edges, cover) {
  return s => {
    let v = q(0n);
    for (const e of s) if (modular.length) v = v.add(Q(modular[e]));
    for (const [a, b, w] of edges) if (s.includes(a) !== s.includes(b)) v = v.add(Q(w));
    if (cover.length) v = v.add(q(BigInt(new Set(s.flatMap(e => cover[e])).size)));
    return v;
  };
}
function* permutations(xs) { if (xs.length <= 1) { yield xs; return; } for (let i = 0; i < xs.length; i++) for (const p of permutations([...xs.slice(0, i), ...xs.slice(i + 1)])) yield [xs[i], ...p]; }
for (let t = 0; t < 200; t++) {
  const n = ri(0, 4), modular = chance(0.6) ? range(n).map(() => S(ri(-3, 3))) : [], cover = chance(0.6) ? range(n).map(() => range(4).filter(() => chance(0.4))) : [];
  const edges = n ? range(ri(0, 3)).map(() => [random(n), random(n), S(ri(0, 3))]) : [];
  const F = setFunction(n, modular, edges, cover), all = subsets(n), coverText = cover.map(s => (s.length ? (s.length > 1 ? s.map(S) : S(s[0])) : "-"));
  // 基多面体の貪欲：x(V) = F(V)、x(S) ≤ F(S)、全順列の貪欲基（基多面体の頂点）のうち最良、F の鎖が Lovász 拡張
  const weights = range(n).map(() => (chance(0.3) ? `${ri(-5, 5)}/${ri(1, 3)}` : S(ri(-3, 5)))), maximize = chance(0.5);
  const bg = groups(run("base_polyhedron", {weights: weights.join(" "), objective: maximize ? "maximize" : "minimize", modular: modular.join(" "), cover: coverText, edges: edges.map(e => e.map(S))}).raw);
  const base = bg[1].map(Q), wQ = weights.map(Q), order = setOf(bg[2]);
  assert.ok(base.reduce((s, v) => s.add(v), ZERO).eq(F(range(n))));
  for (const s of all) assert.ok(s.reduce((x, e) => x.add(base[e]), ZERO).cmp(F(s)) <= 0, `base ${s}`);
  const value = Q(bg[0][0]);
  assert.ok(dotQ(wQ, base).eq(value));
  for (const p of permutations(range(n))) {
    const y = Array(n).fill(ZERO); let prev = F([]);
    p.forEach((e, k) => { const cur = F(p.slice(0, k + 1)); y[e] = cur.sub(prev); prev = cur; });
    const v = dotQ(wQ, y);
    assert.ok(maximize ? v.cmp(value) <= 0 : v.cmp(value) >= 0, `greedy base is optimal ${weights}`);
  }
  bg[3].map(Q).forEach((v, k) => assert.ok(v.eq(F(order.slice(0, k)))));
  // 最小化（切除平面）：最適なら部分集合の最小値と一致し、反復の上限で止まったら 下界 ≤ 最小値 ≤ 値
  const mg = groups(run("submodular_optimization", {method: "minimize", n: S(n), k: "0", modular: modular.join(" "), edges: edges.map(e => e.map(S)), cover: coverText, max_iterations: S(chance(0.2) ? ri(0, 2) : 256), max_pivots: "100000"}).raw);
  const min = all.map(F).reduce((a, b) => (b.cmp(a) < 0 ? b : a));
  const sel = setOf(mg[1]);
  assert.ok(F(sel).eq(Q(mg[0][1])));
  if (mg[0][0] === "optimal") assert.ok(Q(mg[0][1]).eq(min) && Q(mg[0][2]).eq(min), `minimize ${JSON.stringify([modular, edges, cover])}`);
  else { assert.equal(mg[0][0], "iteration_limit"); assert.ok(Q(mg[0][2]).cmp(min) <= 0 && min.cmp(Q(mg[0][1])) <= 0); }
  // 単調な関数（被覆 + 非負のモジュラ）の大きさ k 以下の貪欲：F(貪欲) ≥ (1 − 1/e)·最適
  if (cover.length && n) {
    const k = ri(0, n), nonneg = modular.map(x => S(Math.abs(Number(x)))), G = setFunction(n, nonneg, [], cover);
    const gg = groups(run("submodular_optimization", {method: "greedy", n: S(n), k: S(k), modular: nonneg.join(" "), edges: [], cover: coverText, max_iterations: "256", max_pivots: "100000"}).raw);
    const chosen = setOf(gg[1]), opt = Math.max(...all.filter(s => s.length <= k).map(s => G(s).num()));
    assert.ok(chosen.length <= k && G(chosen).eq(Q(gg[0][0])) && G(chosen).num() >= (1 - 1 / Math.E) * opt - 1e-12, `greedy ${JSON.stringify([nonneg, cover, k])}`);
  }
  brute += 3;
}

// ---- 入力の誤り（C++ の例外ではなく、図の入力の誤りとして断る）-----------------------------------------------------------------
const ERRORS = [
  ["hungarian", {matrix: [["1", "2", "3", "4", "5", "6", "7"]]}, /6 列/],
  ["hungarian", {matrix: [["a"]]}, /整数/],
  ["general_matching", {n: "13", edges: []}, /12/],
  ["min_cost_flow", {n: "3", edges: [["0", "1", "1"]], source: "0", sink: "2", limit: "", method: "flow"}, /4 個/],
  ["matroid_intersection", {n: "2", first: "free 2", second: "uniform 1"}, /uniform・partition・graphic/],
  ["graphic_matroid", {vertices: "2", edges: "0-1 1", queries: ["0"]}, /u-v/],
  ["matroid_union", {n: "2", matroids: range(5).map(() => ["uniform", "1"])}, /4 個/],
  ["linear_matroid_parity", {pairs: ["1 0 0 1"], method: "exact", modulus: "5", trials: "1", seed: "1"}, /\|/],
  ["linear_matroid_parity", {pairs: [], method: "exact", modulus: "11", trials: "1", seed: "1"}, /法/],
  ["linear_program", {A: [["1", "2"]], b: "1", c: "1 1", variables: "nonnegative", max_pivots: "100001"}, /max_pivots は/],
  ["low_dimensional_lp", {dimension: "2", A: [["1"]], b: "1", c: "1 1", max_bases: "10"}, /2 個/],
  ["integer_program", {A: [["1"]], b: "1", c: "1", lower: "0", upper: "1", max_nodes: "10001", max_pivots: "10"}, /max_nodes は/],
  ["fractional_programming", {points: [["1"]], method: "dinkelbach", start: "0", lower: "0", upper: "1", denominator_lower_bound: "1", max_iterations: "10"}, /2 個/],
  ["base_polyhedron", {weights: "1 2", objective: "maximize", modular: "1", cover: [], edges: []}, /モジュラ/],
  ["submodular_optimization", {method: "minimize", n: "2", k: "0", modular: "", edges: [["0", "5", "1"]], cover: [], max_iterations: "10", max_pivots: "10"}, /辺の v は/],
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
  for (const file of [mode.doc, mode.source]) assert.ok(require("node:fs").existsSync(require("node:path").join(__dirname, DIR, file)), `${mode.id}: ${file}`);
}
console.log(`combinatorial optimization model: ${CPP.length} C++ fixtures, ${EXAMPLE_COUNT} examples, ${brute} brute-force checks, ${ERRORS.length} input errors, ${runs} runs, ${steps} steps; ok`);
