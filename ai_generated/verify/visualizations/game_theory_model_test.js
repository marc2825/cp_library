"use strict";
// ゲーム理論（game_theory）のページの 10 件を確かめる。
// ・作業中に C++（game_theory/all.hpp を読み込むドライバ）で出した値（下の CPP）と比べる。作業中は同じ比較を乱択入力で
//   約 9 万件（例外を含む）行い、すべて一致した。
// ・ページの例がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP）。
// ・素朴な別実装と乱択で比べる：山・駒の局面の総当たり（Nim・Misère Nim・DAG ゲーム）、メモ化した再帰の mex（Grundy 数）、
//   定義どおりの漸化式の延長（周期）、勝ち負けと remoteness の定義の不動点（閉路のあるゲーム）、mex の定義の表と体の公理（nim 積・nimber）、
//   ゲーム木を実際に指す勝敗（partizan game）、大きな有理数での値の評価（Q(ω)）。
// ・入力の誤り、手順の形と独立性、欄の往復、旧ページの #モードの転送を確かめる。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/game_theory/";
global.NTModular = require("../../visualizations/number_theory_basic/modular_model.js");
global.CGKernel = require("../../visualizations/computational_geometry/kernel.js");
for (const [name, file] of [["GTImpartial", "impartial_model"], ["GTNimber", "nimber_model"], ["GTPartizan", "partizan_model"]]) global[name] = require(DIR + file + ".js");
global.document = {documentElement: {dataset: {}}};
require("../../visualizations/assets/viewer.js");
const {readField} = global.Viewer;
global.Figures = {};
let page, hashSet = null;
global.Viewer = {start: p => { page = p; }};
global.location = {hash: ""};
global.history = {replaceState: (a, b, url) => { hashSet = url; }};
require(DIR + "app.js");
assert.equal(page.modes.length, 10);
assert.equal(new Set(page.modes.map(m => m.id)).size, 10);
const byId = Object.fromEntries(page.modes.map(m => [m.id, m]));
// 旧ページの #モード：misere・dag は新しい名前へ
for (const [hash, want] of [["#misere", "#misere_nim"], ["#dag", "#dag_game"], ["#nim", null], ["#grundy", null]]) {
  hashSet = null; location.hash = hash;
  delete require.cache[require.resolve(DIR + "app.js")];
  require(DIR + "app.js");
  assert.equal(hashSet, want, hash);
}
location.hash = "";
const copy = x => JSON.parse(JSON.stringify(x));
let seed = 20261213;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const ri = (lo, hi) => lo + random(hi - lo + 1);
const chance = p => random(1000) < p * 1000;
const range = n => Array.from({length: n}, (_, i) => i);
const S = String;
const big64 = () => { let x = 0n; for (let i = 0; i < 4; ++i) x = (x << 16n) | BigInt(random(65536)); return x; };

let runs = 0, steps = 0;
function checkSteps(id, out) {
  assert.ok(out.steps.length >= 1, `${id}: steps`);
  for (const step of out.steps) {
    assert.ok(step.title && step.detail, `${id}: title and detail (${step.title})`);
    assert.ok(!/undefined|NaN|\[object/.test(step.title + step.detail + JSON.stringify(step.state)), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(step.panels.some(p => p.graph || p.strip || p.grid || p.columns), `${id}: a figure (${step.title})`);
    for (const panel of step.panels) {
      if (panel.columns) for (const row of panel.rows) assert.equal(row.length, panel.columns.length, `${id}: table row width (${panel.title})`);
      if (panel.columns && panel.hot) for (const r of panel.hot) assert.ok(Number.isInteger(r) && r >= 0 && r < panel.rows.length, `${id}: table hot ${r} (${panel.title})`);
      if (panel.graph && panel.graph.n) {
        for (const [u, v] of panel.graph.edges) assert.ok(u >= 0 && v >= 0 && u < panel.graph.n && v < panel.graph.n, `${id}: edge ${u}-${v} (${panel.title})`);
        for (const e of panel.graph.activeEdges || []) assert.ok(e >= 0 && e < panel.graph.edges.length, `${id}: active edge ${e} (${panel.title})`);
        if (panel.graph.columns) assert.deepEqual(panel.graph.columns.flat().sort((a, b) => a - b), range(panel.graph.n), `${id}: every vertex in one column (${panel.title})`);
      }
      if (panel.grid) assert.ok(panel.grid.every(r => r.length === panel.grid[0].length), `${id}: grid width (${panel.title})`);
      if (panel.strip && panel.hot) for (const i of panel.hot) assert.ok(i >= 0 && i < panel.strip.length, `${id}: strip hot ${i} (${panel.title})`);
    }
    steps++;
  }
  runs++;
  return out;
}
const run = (id, input) => checkSteps(id, byId[id].run(copy(input)));
const excOf = e => { const m = /C\+\+ は (\w+) を投げます/.exec(e.message); if (!m) throw e; return `EXC ${m[1]}`; };
function raw(id, input) {
  try { return run(id, input).raw; } catch (e) { return excOf(e); }
}
const rowsOf = m => m.map(r => (r.length ? r.map(S) : ["-"]));

// ---- C++ の出力（作業中の乱択比較から、関数ごとに答え 4〜8 件と例外の種類ごとに 1 件を選んだもの）---------------------------
// 値の列は driver の書式：「|」で区切り、有理数は「n/d」、nullopt は「-」。C++ の例外は「EXC 種類」。
const CPP = [
  ["nim",{"piles":""},"0 0 -"],
  ["misere_nim",{"piles":"13 18446744073709551612 2 10771342523184606223"},"1 1 10771342523184606208 7675401550524945404"],
  ["grundy",{"method":"calculate_grundy","moves":[]},"|"],
  ["grundy",{"method":"grundy_mex","values":"619007164 1 1751542063 5 5"},"0"],
  ["dag_game",{"moves":[["4","5"],["5","4"],["-"],["0","1","2"],["-"],["-"]],"tokens":"0 0"},"0 0 -"],
  ["periodic_grundy",{"method":"subtraction_grundy","moves":"4 3","max_terms":"7","index":"163"},"0 0 0 1 1 1 2|-|EXC out_of_range"],
  ["periodic_grundy",{"method":"detect_grundy_period","values":"4 1 0 3 2 1 3 2 1 3 2 1 3 2 1 3 2 1 3 2 1","min_repetitions":"0","max_period":""},"EXC invalid_argument"],
  ["graph_game",{"moves":[["0","3","5"],["6"],["6","5","0"],["4"],["5","5"],["-"],["-"]]},"WWWLWLL|5 6 5 -1 5 -1 -1|1 1 1 2 1 0 0"],
  ["nim_product",{"a":"57","b":"352084239056896"},"16103554674589696"],
  ["nimber",{"operation":"multiply","a":"18446744073709551614","b":"0","e":"10"},"0"],
  ["omega_rational",{"operation":"negate","x_numerator":"-4 -4/1 0","x_denominator":"0 -3 -2","y_numerator":"3 2/4 0","y_denominator":"2 3/3"},"((-2/1)*w^1 + (-2/1))/((1/1)*w^2 + (3/2)*w^1)|-1|11|0/1"],
  ["nim",{"piles":"3 0 25 1565635838476288 63 65536"},"1565635838541861 1 3 65573 1565635838410715"],
  ["misere_nim",{"piles":"16777216 18 8"},"1 0 26 16777190"],
  ["grundy",{"method":"calculate_grundy","moves":[["1"],["-"],["-"]]},"1 0 0|0 2 1"],
  ["grundy",{"method":"grundy_mex","values":"8 4 3 1"},"0"],
  ["dag_game",{"moves":[["-"],["0","3"],["3","0"],["-"],["1","2"]],"tokens":"0 4"},"0 0 -"],
  ["periodic_grundy",{"method":"subtraction_grundy","moves":"8","max_terms":"32","index":"163"},"0 0 0 0 0 0 0 0 1 1 1 1 1 1 1 1 0 0 0 0 0 0 0 0 1 1 1 1 1 1 1 1|0 16|0"],
  ["periodic_grundy",{"method":"detect_grundy_period","values":"2 2 3 2 2 2 3 2 2 2 3 2 2 2 3 2","min_repetitions":"5","max_period":"9"},"-"],
  ["graph_game",{"moves":[["2","1","3"],["6","4","3"],["4","5","3","1","6","0","7"],["4","0"],["7","4","2","1","1"],["7"],["3"],["7","6"]]},"DDDDDDDD|2 6 4 4 7 7 3 7|-1 -1 -1 -1 -1 -1 -1 -1"],
  ["nim_product",{"a":"18","b":"9"},"158"],
  ["nimber",{"operation":"add","a":"6","b":"0","e":"8"},"6"],
  ["partizan_game",{"calls":["add 0 0","subtract 0 0","add 0 0","subtract 0 0","0 0 | 0 0 0","1 1 0 | 0","2 0 | ","less_equal 1 3","add 1 1","integer 0"],"max_nodes":"100000","max_birthday":"128"},"0;0;0;0;1;2;3;1;4;0|5"],
  ["omega_rational",{"operation":"divide","x_numerator":"0","x_denominator":"","y_numerator":"2","y_denominator":"4 -3 2"},"EXC domain_error"],
  ["nim",{"piles":"13"},"13 1 0 0 13"],
  ["misere_nim",{"piles":"6 17295071592700430068"},"1 1 6 17295071592700430062"],
  ["grundy",{"method":"calculate_grundy","moves":[["1","2","1"],["5"],["-"]]},"EXC out_of_range"],
  ["grundy",{"method":"grundy_mex","values":"4 5 5 0 0 2 8 2 8"},"1"],
  ["dag_game",{"moves":[["5"],["5"],["0","5","7"],["5"],["5","1"],["-"],["7"],["3"]],"tokens":""},"0 0 -"],
  ["periodic_grundy",{"method":"subtraction_grundy","moves":"","max_terms":"84","index":"118"},"0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0|0 1|0"],
  ["periodic_grundy",{"method":"detect_grundy_period","values":"2 4 3 1 3 1 3 1 3 1","min_repetitions":"5","max_period":"7"},"-"],
  ["graph_game",{"moves":[["0"],["0"]]},"DD|0 0|-1 -1"],
  ["nim_product",{"a":"4503599627370496","b":"35184372088832"},"3170534140460713903"],
  ["nimber",{"operation":"multiply","a":"524853593505792","b":"5","e":"2"},"1482661365284864"],
  ["omega_rational",{"operation":"subtract","x_numerator":"0 1","x_denominator":"1 -4","y_numerator":"","y_denominator":"0 2/1 0 0"},"((-1/4)*w^1)/((1/1)*w^1 + (-1/4))|-1|10|-1/4"],
  ["nim",{"piles":"18446744073709551613 10 2 5124800961327613694 235 0 15373295449378582642 86"},"7906603985713908164 1 0 10540140087995643449 7906603985713908164"],
  ["misere_nim",{"piles":"234505214361600 281474976710656 18446744073709551614 9223372036854775808 18446744073709551614 53 4189312"},"1 2 9222856056659514187 9223888017050037427"],
  ["grundy",{"method":"grundy_mex","values":""},"0"],
  ["dag_game",{"moves":[["1","2"],["-"],["-"],["1","2"]],"tokens":"2 3 3"},"0 0 -"],
  ["periodic_grundy",{"method":"subtraction_grundy","moves":"9 -2","max_terms":"0","index":"43"},"EXC invalid_argument"],
  ["periodic_grundy",{"method":"detect_grundy_period","values":"","min_repetitions":"5","max_period":"1"},"-"],
  ["graph_game",{"moves":[["-"],["-"],["-"],["-"],["-"],["-"],["-"],["-"]]},"LLLLLLLL|-1 -1 -1 -1 -1 -1 -1 -1|0 0 0 0 0 0 0 0"],
  ["nim_product",{"a":"495682175631360","b":"202"},"57093996698140672"],
  ["nimber",{"operation":"sqrt","a":"4","b":"1213555844229581048","e":"3"},"7"],
  ["omega_rational",{"operation":"subtract","x_numerator":"0 2 -5/3 4","x_denominator":"0 2","y_numerator":"","y_denominator":"1"},"((2/1)*w^2 + (-5/6)*w^1 + (1/1))/((1/1))|1|00|-"],
  ["grundy",{"method":"calculate_grundy","moves":[["1","2"],["-"],["0"]]},"EXC invalid_argument"],
  ["dag_game",{"moves":[],"tokens":"0 0"},"EXC out_of_range"],
  ["periodic_grundy",{"method":"subtraction_grundy","moves":"5 5 7 9","max_terms":"41","index":"41158671597568"},"0 0 0 0 0 1 1 1 1 1 2 2 2 2 0 0 0 0 0 1 1 1 1 1 2 2 2 2 0 0 0 0 0 1 1 1 1 1 2 2 2|0 14|0"],
  ["periodic_grundy",{"method":"detect_grundy_period","values":"0 3 0 3 0 3 0 3 0 3 0 3 0 3 0 3 0 3 0 3 0 3 0 3 0","min_repetitions":"5","max_period":""},"0 2"],
  ["nimber",{"operation":"power","a":"15","b":"242","e":"6"},"10"],
  ["omega_rational",{"operation":"compare","x_numerator":"5/2 0 -3","x_denominator":"-1 1","y_numerator":"-3 0/2","y_denominator":"0 3 0"},"((-3/1)*w^3 + (7/2)*w^1 + (-1/1))/((1/1)*w^2 + (-1/1)*w^1)|-1|00|-|less"],
  ["nim",{"piles":"1 -5 2 8 7 -4"},"EXC invalid_argument"],
  ["nimber",{"operation":"inverse","a":"4","b":"140737488355328","e":"4"},"15"],
  ["omega_rational",{"operation":"subtract","x_numerator":"-1","x_denominator":"2/2 -1 3 -4/2","y_numerator":"1/1 -2 -4","y_denominator":"-3"},"((-4/3)*w^5 + (4/3)*w^4 + (2/3)*w^3 + (-1/6)*w^2 + (1/2)*w^1 + (1/3))/((1/1)*w^3 + (-3/2)*w^2 + (1/2)*w^1 + (-1/2))|-1|00|-"],
  ["grundy",{"method":"calculate_grundy","moves":[["1","4"],["-"],["5"],["6"],["-"],["-"],["5"]]},"1 0 1 0 0 0 1|0 2 3 1 4 6 5"],
  ["nimber",{"operation":"power","a":"2958864955182415872","b":"9025087601953976551","e":"19"},"18304850116286850762"],
  ["partizan_game",{"calls":[" | 0","0 0 1 | 1 1","negate 0","compare 1 0","add 2 0","add 0 1","integer -5","integer -3"],"max_nodes":"100000","max_birthday":"128"},"1;2;0;less;2;1;6;4|7"],
  ["omega_rational",{"operation":"multiply","x_numerator":"","x_denominator":"-4 4 0 0","y_numerator":"4 4 0 -1","y_denominator":"4 4/4"},"(0)/((1/1))|0|11|0/1"],
  ["grundy",{"method":"calculate_grundy","moves":[["-"],["-"]]},"0 0|0 1"],
  ["nimber",{"operation":"inverse","a":"67108864","b":"18446744073709551614","e":"13"},"2276034473"],
  ["partizan_game",{"calls":["0 0 | "],"max_nodes":"1","max_birthday":"128"},"EXC length_error"],
  ["omega_rational",{"operation":"compare","x_numerator":"","x_denominator":"0 1","y_numerator":"0 -2 -3 2","y_denominator":"0 1"},"((-2/1)*w^2 + (3/1)*w^1 + (2/1))/((1/1))|-1|00|-|less"],
  ["nimber",{"operation":"sqrt","a":"6971992976426652155","b":"2","e":"1"},"5027611315763726219"],
  ["partizan_game",{"calls":["subtract 0 0","integer 3","integer -3","6 | 0 3 5","compare 6 5","add 0 6","add 7 4","less_equal 3 12","12 11 10 | ","compare 4 13"],"max_nodes":"100000","max_birthday":"128"},"0;3;6;7;less;6;12;0;13;less|14"],
  ["omega_rational",{"operation":"add","x_numerator":"1/4 4/2 2","x_denominator":"2 2/2 1","y_numerator":"-2 -3 0","y_denominator":"0 1 0 2/3"},"((2/1)*w^5 + (2/1)*w^4 + (-5/4)*w^3 + (-9/2)*w^2 + (-93/8)*w^1 + (-6/1))/((1/1)*w^5 + (1/1)*w^4 + (7/2)*w^3 + (3/2)*w^2 + (3/1)*w^1)|1|10|2/1"],
  ["nimber",{"operation":"subtract","a":"166","b":"8","e":"197"},"174"],
  ["omega_rational",{"operation":"negate","x_numerator":"","x_denominator":"0 0 0/3 -4","y_numerator":"-5/1 -4/1","y_denominator":"-3 -1/3"},"(0)/((1/1))|0|11|0/1"],
  ["nimber",{"operation":"power","a":"10","b":"119","e":"6"},"10"],
  ["omega_rational",{"operation":"compare","x_numerator":"","x_denominator":"5/4","y_numerator":"-2 0 3","y_denominator":"0 2 1/4 -2"},"((3/2)*w^2 + (-1/1))/((1/1)*w^3 + (-1/8)*w^2 + (-1/1)*w^1)|1|11|0/1|greater"],
  ["nimber",{"operation":"add","a":"11686183947073338938","b":"1","e":"94"},"11686183947073338939"],
  ["omega_rational",{"operation":"negate","x_numerator":"-3 1 1 -2","x_denominator":"-5/3 -3/1 0","y_numerator":"3/4","y_denominator":"5/1 -4"},"((-2/3)*w^3 + (1/3)*w^2 + (1/3)*w^1 + (-1/1))/((1/1)*w^1 + (5/9))|-1|00|-"],
  ["nimber",{"operation":"multiply","a":"1","b":"4","e":"11"},"4"],
  ["partizan_game",{"calls":["compare 0 0","add 0 0","add 0 0","integer 3"],"max_nodes":"100000","max_birthday":"128"},"equal;0;0;3|4"],
  ["omega_rational",{"operation":"divide","x_numerator":"4 1 3","x_denominator":"5/2 -2 5/4","y_numerator":"-3/2","y_denominator":"0 -1 -3/2 0"},"((12/5)*w^4 + (12/5)*w^3 + (56/15)*w^2 + (32/15)*w^1)/((1/1)*w^2 + (-8/5)*w^1 + (2/1))|1|00|-"],
  ["nimber",{"operation":"power","a":"213","b":"12","e":"2"},"166"],
  ["omega_rational",{"operation":"normalize","x_numerator":"","x_denominator":"5/2 2/3 -3","y_numerator":"-3 4/3","y_denominator":"-4 4 0"},"(0)/((1/1))|0|11|0/1"],
  ["nimber",{"operation":"add","a":"12","b":"196","e":"18446744073709551612"},"200"],
  ["partizan_game",{"calls":["0 | ","integer -2"],"max_nodes":"100000","max_birthday":"128"},"1;3|4"],
  ["omega_rational",{"operation":"subtract","x_numerator":"0 1","x_denominator":"2/3 4","y_numerator":"","y_denominator":"-5/2 0 0 -2"},"((1/4)*w^1)/((1/1)*w^1 + (1/6))|1|10|1/4"],
  ["misere_nim",{"piles":"-5"},"EXC invalid_argument"],
  ["grundy",{"method":"grundy_mex","values":"7 8 -2 5 -1 5 2 0 -3"},"EXC invalid_argument"],
  ["nimber",{"operation":"subtract","a":"6","b":"0","e":"5"},"6"],
  ["partizan_game",{"calls":["less_equal 0 0","add 0 0","0 0 0 | 0 0","integer 2","outcome 1"],"max_nodes":"100000","max_birthday":"128"},"1;0;1;3;next_wins|4"],
  ["omega_rational",{"operation":"subtract","x_numerator":"0 0 -4","x_denominator":"-1 3/1 -1/2 -3","y_numerator":"-3 2/3","y_denominator":"-4/4"},"((2/3)*w^4 + (-26/9)*w^3 + (1/6)*w^2 + (29/9)*w^1 + (-1/1))/((1/1)*w^3 + (1/6)*w^2 + (-1/1)*w^1 + (1/3))|1|00|-"],
  ["nimber",{"operation":"multiply","a":"6","b":"7783704627120324500","e":"9007199254740992"},"6415629880530818078"],
  ["omega_rational",{"operation":"divide","x_numerator":"0 -4 0/1","x_denominator":"2/3 0 3","y_numerator":"1 4/2 0 -3","y_denominator":"1 3 0"},"((4/3)*w^2 + (4/9)*w^1)/((1/1)*w^5 + (-4/9)*w^3 + (-1/3)*w^2 + (-4/27)*w^1 + (-2/27))|1|11|0/1"],
  ["nimber",{"operation":"add","a":"0","b":"0","e":"19"},"0"],
  ["omega_rational",{"operation":"negate","x_numerator":"","x_denominator":"0 -3 -1/1 -5/1","y_numerator":"-1 -4","y_denominator":"0 -3 5/1 0"},"(0)/((1/1))|0|11|0/1"],
  ["nimber",{"operation":"subtract","a":"246","b":"966676879245312","e":"18446744073709551612"},"966676879245558"],
  ["omega_rational",{"operation":"divide","x_numerator":"-4","x_denominator":"-1 -1/3 -1/4 3/2","y_numerator":"0 0 4 3/3","y_denominator":"0 0 3"},"((-8/1))/((1/1)*w^4 + (23/6)*w^3 + (-8/9)*w^2 + (-14/9)*w^1 + (-8/3))|-1|11|0/1"],
  ["nimber",{"operation":"divide","a":"15","b":"8750825975957537805","e":"16"},"6350619636167070595"],
  ["partizan_game",{"calls":["compare 0 0","compare 0 0","less_equal 0 0","negate 0","less_equal 0 0","0 | 0 0","add 0 0","1 0 1 | 1 1","integer 1"],"max_nodes":"100000","max_birthday":"128"},"equal;equal;1;0;1;1;0;2;3|4"],
  ["omega_rational",{"operation":"add","x_numerator":"4 0","x_denominator":"-1 2 -3/4","y_numerator":"0 0/4","y_denominator":"-2 4/3 0 -5/1"},"((-16/3))/((1/1)*w^2 + (-8/3)*w^1 + (4/3))|-1|11|0/1"],
  ["omega_rational",{"operation":"normalize","x_numerator":"3 1 0 -4/1","x_denominator":"0/4 0 -2 2","y_numerator":"","y_denominator":"4"},"((-2/1)*w^2 + (-2/1)*w^1 + (-3/2))/((1/1)*w^2)|-1|10|-2/1"],
  ["nimber",{"operation":"subtract","a":"12","b":"37933285376","e":"536870912"},"37933285388"],
  ["omega_rational",{"operation":"subtract","x_numerator":"","x_denominator":"4","y_numerator":"-4 -4/4","y_denominator":"3 4"},"((1/4)*w^1 + (1/1))/((1/1)*w^1 + (3/4))|1|10|1/4"],
  ["omega_rational",{"operation":"divide","x_numerator":"0 -2/4 0","x_denominator":"0 -1/3","y_numerator":"0 0 3/2 0","y_denominator":"1"},"((1/1))/((1/1)*w^2)|1|11|0/1"],
  ["omega_rational",{"operation":"subtract","x_numerator":"-4","x_denominator":"2 3/2","y_numerator":"","y_denominator":"2"},"((-8/3))/((1/1)*w^1 + (4/3))|-1|11|0/1"],
  ["omega_rational",{"operation":"compare","x_numerator":"4","x_denominator":"0 4/3","y_numerator":"5/2 1 -1","y_denominator":"-1 -2/2 0"},"((-1/1)*w^3 + (1/1)*w^2 + (11/2)*w^1 + (3/1))/((1/1)*w^2 + (1/1)*w^1)|-1|00|-|less"],
  ["omega_rational",{"operation":"normalize","x_numerator":"0 3","x_denominator":"0 0 5/4 0","y_numerator":"-4","y_denominator":"0 1"},"((12/5))/((1/1)*w^1)|1|11|0/1"],
  ["omega_rational",{"operation":"negate","x_numerator":"5/2 -2 3/1 -1","x_denominator":"0 0 0 -4","y_numerator":"1","y_denominator":"-1 -2"},"((-1/4)*w^3 + (3/4)*w^2 + (-1/2)*w^1 + (5/8))/((1/1)*w^3)|-1|10|-1/4"],
  ["partizan_game",{"calls":["add 0 0","integer -2","0 0 | 1 2","add 3 1","compare 3 5","add 3 0","subtract 3 4","7 5 | 15 17 17"],"max_nodes":"100000","max_birthday":"128"},"0;2;3;5;greater;3;17;18|19"],
  ["omega_rational",{"operation":"subtract","x_numerator":"0 0 0","x_denominator":"3","y_numerator":"4/4 5/3 0/2 -3","y_denominator":"-2 0"},"((-3/2)*w^3 + (5/6)*w^1 + (1/2))/((1/1))|-1|00|-"],
  ["omega_rational",{"operation":"divide","x_numerator":"-2 -2 -4 3/1","x_denominator":"-4","y_numerator":"-5/4 0 2/4","y_denominator":"1 1 3/4 -2"},"((3/1)*w^6 + (-41/8)*w^5 + (-2/1)*w^4 + (-3/4)*w^3 + (15/4)*w^2 + (2/1)*w^1 + (1/1))/((1/1)*w^2 + (-5/2))|1|00|-"],
  ["graph_game",{"moves":[["-"],["-2"]]},"EXC out_of_range"],
  ["nimber",{"operation":"inverse","a":"15","b":"495747072","e":"17"},"4"],
  ["omega_rational",{"operation":"add","x_numerator":"2/2 -3 0 -4","x_denominator":"2/3","y_numerator":"4/1 0 2 4","y_denominator":"2"},"((-4/1)*w^3 + (1/1)*w^2 + (-9/2)*w^1 + (7/2))/((1/1))|-1|00|-"],
  ["nimber",{"operation":"divide","a":"15","b":"0","e":"4"},"EXC domain_error"],
  ["omega_rational",{"operation":"normalize","x_numerator":"-1/4","x_denominator":"3 4","y_numerator":"","y_denominator":"1"},"((-1/16))/((1/1)*w^1 + (3/4))|-1|11|0/1"],
  ["nimber",{"operation":"sqrt","a":"13","b":"10","e":"2"},"8"],
  ["partizan_game",{"calls":["less_equal 0 0","subtract 0 0","0 0 0 | 0 0","compare 0 1","subtract 0 0","add 1 2"],"max_nodes":"100000","max_birthday":"128"},"EXC out_of_range"],
  ["omega_rational",{"operation":"compare","x_numerator":"0 -4 -2 0","x_denominator":"","y_numerator":"-3/3 0","y_denominator":"4/2 0 3 -4"},"EXC domain_error"],
  ["omega_rational",{"operation":"compare","x_numerator":"3","x_denominator":"-2","y_numerator":"-1 -4/2 -3","y_denominator":"3"},"((1/1)*w^2 + (2/3)*w^1 + (-7/6))/((1/1))|1|00|-|greater"],
  ["nimber",{"operation":"divide","a":"209","b":"8","e":"7"},"138"],
  ["omega_rational",{"operation":"compare","x_numerator":"","x_denominator":"0 -1","y_numerator":"2 4/4","y_denominator":"-4 4 0"},"((-1/4)*w^1 + (-1/2))/((1/1)*w^1 + (-1/1))|-1|10|-1/4|less"],
  ["nimber",{"operation":"inverse","a":"524288","b":"18446744073709551612","e":"13"},"421075225"],
  ["omega_rational",{"operation":"divide","x_numerator":"","x_denominator":"-1 4 -1 0","y_numerator":"-1/1 0 0","y_denominator":"-2"},"(0)/((1/1))|0|11|0/1"],
  ["omega_rational",{"operation":"compare","x_numerator":"0 0 2","x_denominator":"0 -1 2","y_numerator":"-3 -2/1","y_denominator":"0 -4/2 3"},"((1/1)*w^3 + (2/3)*w^1 + (-1/2))/((1/1)*w^3 + (-7/6)*w^2 + (1/3)*w^1)|1|10|1/1|greater"],
  ["nimber",{"operation":"divide","a":"10","b":"18446744073709551615","e":"5"},"47463683588096"],
  ["omega_rational",{"operation":"normalize","x_numerator":"0 -1","x_denominator":"4 -2","y_numerator":"-1 -4/2","y_denominator":"1"},"((1/2)*w^1)/((1/1)*w^1 + (-2/1))|1|10|1/2"],
  ["nimber",{"operation":"divide","a":"268435456","b":"208","e":"82"},"234881024"],
  ["omega_rational",{"operation":"multiply","x_numerator":"-3/3","x_denominator":"1","y_numerator":"","y_denominator":"-5/2"},"(0)/((1/1))|0|11|0/1"],
  ["omega_rational",{"operation":"divide","x_numerator":"","x_denominator":"2/1 0 0 4","y_numerator":"0 -4 2 1","y_denominator":"3/4 0 3/2"},"(0)/((1/1))|0|11|0/1"],
  ["omega_rational",{"operation":"divide","x_numerator":"","x_denominator":"1 -2 4/3 -4/1","y_numerator":"4 4/4 -2","y_denominator":"-5/3 0/1 -2"},"(0)/((1/1))|0|11|0/1"],
  ["omega_rational",{"operation":"normalize","x_numerator":"1/1","x_denominator":"0 0 0 1","y_numerator":"0 -3 0 0","y_denominator":"0 3"},"((1/1))/((1/1)*w^3)|1|11|0/1"],
  ["omega_rational",{"operation":"multiply","x_numerator":"-2/3","x_denominator":"0 1 0 -1","y_numerator":"4","y_denominator":"-2 -1"},"((-8/3))/((1/1)*w^4 + (2/1)*w^3 + (-1/1)*w^2 + (-2/1)*w^1)|-1|11|0/1"],
  ["omega_rational",{"operation":"multiply","x_numerator":"-3 0 -4 -1","x_denominator":"1 -1 -4/1 4","y_numerator":"","y_denominator":"-2 -4 4 -3"},"(0)/((1/1))|0|11|0/1"],
  ["omega_rational",{"operation":"negate","x_numerator":"2 0 0 0","x_denominator":"3/3 -2 1","y_numerator":"0 -3 -1","y_denominator":"4 -4 0"},"((-2/1))/((1/1)*w^2 + (-2/1)*w^1 + (1/1))|-1|11|0/1"],
  ["omega_rational",{"operation":"add","x_numerator":"-4/1 4 1/1 2","x_denominator":"0/2 5/4 -3","y_numerator":"0 -2/3 0 0","y_denominator":"2"},"((-1/1)*w^3 + (-7/36)*w^2 + (-4/3)*w^1 + (4/3))/((1/1)*w^2 + (-5/12)*w^1)|-1|00|-"],
  ["omega_rational",{"operation":"compare","x_numerator":"3/3","x_denominator":"3/2","y_numerator":"0 0","y_denominator":"2"},"((2/3))/((1/1))|1|10|2/3|greater"],
  ["omega_rational",{"operation":"add","x_numerator":"-3 0 4 -3","x_denominator":"","y_numerator":"","y_denominator":"4/2 1"},"EXC domain_error"],
  ["omega_rational",{"operation":"negate","x_numerator":"0 2/2 -4 -2","x_denominator":"0 0 3","y_numerator":"4/4 2 2","y_denominator":"3/1 4 4"},"((2/3)*w^2 + (4/3)*w^1 + (-1/3))/((1/1)*w^1)|1|00|-"],
  ["omega_rational",{"operation":"multiply","x_numerator":"-4 0","x_denominator":"2 -2/4","y_numerator":"3/3 1 -3/4","y_denominator":"-3 0 -3/2 4/3"},"((-9/2)*w^2 + (6/1)*w^1 + (6/1))/((1/1)*w^4 + (-41/8)*w^3 + (9/2)*w^2 + (-9/4)*w^1 + (9/1))|-1|11|0/1"],
  ["nimber",{"operation":"sqrt","a":"137438953472","b":"6","e":"12"},"247230831360"],
  ["omega_rational",{"operation":"multiply","x_numerator":"","x_denominator":"0 3","y_numerator":"0 0","y_denominator":"-4 -2"},"(0)/((1/1))|0|11|0/1"],
  ["omega_rational",{"operation":"multiply","x_numerator":"-3 0","x_denominator":"4 2","y_numerator":"-3 4","y_denominator":"-2 0 2 0"},"((-3/1)*w^1 + (9/4))/((1/1)*w^3 + (2/1)*w^2 + (-1/1)*w^1 + (-2/1))|-1|11|0/1"],
  ["omega_rational",{"operation":"multiply","x_numerator":"0","x_denominator":"3 2","y_numerator":"","y_denominator":"0 2"},"(0)/((1/1))|0|11|0/1"],
  ["omega_rational",{"operation":"negate","x_numerator":"-4/3","x_denominator":"-2 -5/4 1 -1","y_numerator":"","y_denominator":"5/4 -3 -4"},"((-4/3))/((1/1)*w^3 + (-1/1)*w^2 + (5/4)*w^1 + (2/1))|-1|11|0/1"],
  ["nimber",{"operation":"inverse","a":"0","b":"7562014588977176198","e":"0"},"EXC domain_error"],
  ["omega_rational",{"operation":"normalize","x_numerator":"0 -3","x_denominator":"-2","y_numerator":"-4 -4","y_denominator":"1/2"},"((3/2)*w^1)/((1/1))|1|00|-"],
  ["omega_rational",{"operation":"add","x_numerator":"3","x_denominator":"0 1","y_numerator":"","y_denominator":"0 -3 1 4"},"((3/1))/((1/1)*w^1)|1|11|0/1"],
  ["omega_rational",{"operation":"add","x_numerator":"-2 4 3/3","x_denominator":"0 1","y_numerator":"","y_denominator":"2/3 2 0"},"((1/1)*w^2 + (4/1)*w^1 + (-2/1))/((1/1)*w^1)|1|00|-"],
  ["omega_rational",{"operation":"add","x_numerator":"0","x_denominator":"4/3 -4 3","y_numerator":"-1/4 0","y_denominator":"0 2 4/3"},"((-3/16))/((1/1)*w^2 + (3/2)*w^1)|-1|11|0/1"],
  ["omega_rational",{"operation":"normalize","x_numerator":"","x_denominator":"-4","y_numerator":"4/4 0","y_denominator":"-4/2 -1"},"(0)/((1/1))|0|11|0/1"],
  ["omega_rational",{"operation":"add","x_numerator":"","x_denominator":"2","y_numerator":"3 2/3 3","y_denominator":"0 5/1 2 -4"},"((-3/4)*w^2 + (-1/6)*w^1 + (-3/4))/((1/1)*w^3 + (-1/2)*w^2 + (-5/4)*w^1)|-1|11|0/1"],
  ["partizan_game",{"calls":["0 0 | 0"],"max_nodes":"0","max_birthday":"128"},"EXC invalid_argument"],
  ["omega_rational",{"operation":"multiply","x_numerator":"1 0 0/4","x_denominator":"1","y_numerator":"0 0 3","y_denominator":""},"EXC domain_error"],
  ["omega_rational",{"operation":"normalize","x_numerator":"0/4 3 0 -4/3","x_denominator":"","y_numerator":"4/2 0 0","y_denominator":"0/2 1 4/2"},"EXC domain_error"],
  ["omega_rational",{"operation":"subtract","x_numerator":"","x_denominator":"0 -1 0/1 0","y_numerator":"0","y_denominator":""},"EXC domain_error"],
];
const EXAMPLE_CPP = {
  nim: ["2 1 0 1 2","0 0 -","0 0 -","9223372036854775806 1 0 9223372036854775809 9223372036854775806","EXC invalid_argument"],
  misere_nim: ["1 2 1 4","1 -","0 -","1 2 0 1","1 1 3 1","0 -"],
  grundy: ["0 1 2 0|3 2 1 0","1","2 1 0 1 0|0 3 1 4 2","EXC invalid_argument","EXC out_of_range"],
  dag_game: ["3 1 1 2 1","0 0 -","0 0 -","3 1 1 4 0","EXC out_of_range"],
  periodic_grundy: ["0 1 0 1 2 3 2 0 1 0 1 2 3 2 0 1 0 1 2 3 2 0 1 0 1 2 3 2 0 1 0 1 2 3 2 0 1 0 1 2|0 7|1","1 2","0 0 1 1 0 2 1 3 0 2 1 0 0 1 1 0 2 1 3 0 2 1 0 0 1 1 0 2 1 3 0 2 1 0 0 1 1 0 2 1 3 0 2 1 0 0 1 1 0 2 1 3 0 2 1 0 0 1 1 0|0 11|0","0 1 0 1 2 3 2 0|-|EXC out_of_range","0 0 0 0 0|0 1|0","EXC invalid_argument"],
  graph_game: ["WLD|1 -1 2|1 0 -1","WLWL|1 -1 3 -1|3 2 1 0","DDWLWL|1 0 3 -1 3 -1|-1 -1 1 0 1 2","LWLWL|-1 2 -1 4 -1|4 3 2 1 0","EXC out_of_range"],
  partizan_game: ["1;fuzzy;2;equal|3","1;2;left_wins;fuzzy;5;left_wins|6","1;2;5;equal;7;9;right_wins|10","1;2;equal;0;1|3","EXC length_error"],
  omega_rational: ["(0)/((1/1))|0|11|0/1|equal","((1/1))/((1/1)*w^1)|1|11|0/1|greater","((1/1)*w^1 + (1/1))/((1/1)*w^1)|1|10|1/1","((1/2)*w^1 + (-3/1))/((1/1))|1|00|-","EXC domain_error"],
  nim_product: ["1","24","6442450944","6003825479439729717","0"],
  nimber: ["3","0","3","1","14","EXC domain_error"],
};

for (const [id, input, want] of CPP) assert.equal(raw(id, input), want, `${id} ${JSON.stringify(input)}`);
let EXAMPLE_COUNT = 0;
for (const mode of page.modes) {
  const want = EXAMPLE_CPP[mode.id];
  assert.ok(want && want.length === mode.examples.length, `${mode.id}: EXAMPLE_CPP`);
  mode.examples.forEach((ex, i) => {
    assert.equal(raw(mode.id, ex.input), want[i], `${mode.id} ${ex.name}`);
    if (want[i].startsWith("EXC")) assert.ok(ex.name.includes(want[i].slice(4)), `${mode.id} ${ex.name}: the name tells ${want[i]}`);
    // 欄に表示した値を読み直しても同じ値になる（例の値は欄の形で書く）
    for (const field of mode.fields) {
      assert.ok(field.key in ex.input, `${mode.id} ${ex.name}: field ${field.key}`);
      const v = ex.input[field.key];
      const shown = field.type === "lines" ? v.map(x => (Array.isArray(x) ? x.join(" ") : x)).join("\n") : S(v);
      assert.deepEqual(readField(field, shown), v, `${mode.id} ${ex.name}: ${field.key} round trip`);
    }
    for (const key of Object.keys(ex.input)) assert.ok(mode.fields.some(f => f.key === key), `${mode.id} ${ex.name}: extra key ${key}`);
    EXAMPLE_COUNT++;
  });
}

// ---- 素朴な別実装との比較 ---------------------------------------------------------------------------------------------
let brute = 0;
// Nim・Misère Nim：山の石数の組を総当たりで解く（misère は石がない局面を手番側の勝ちとする）
function nimSolver(misere) {
  const memo = new Map();
  const win = piles => {
    const key = piles.join(",");
    if (memo.has(key)) return memo.get(key);
    let moves = 0, r = false;
    for (let i = 0; i < piles.length && !r; i++) for (let k = 0; k < piles[i] && !r; k++) {
      moves++;
      const next = piles.slice(); next[i] = k;
      const empty = next.every(x => x === 0);
      // 通常：最後を取ったら勝ち（相手は空で負け）。misère：最後を取ったら負け
      if (misere ? !empty && !win(next) : !win(next)) r = true;
    }
    if (!moves && misere) r = true;
    memo.set(key, r);
    return r;
  };
  return win;
}
for (const [id, misere] of [["nim", false], ["misere_nim", true]]) {
  const win = nimSolver(misere);
  for (let t = 0; t < 300; t++) {
    const piles = range(ri(0, 4)).map(() => ri(0, 5));
    const r = run(id, {piles: piles.join(" ")}).raw.split(" ");
    const [w, ...move] = misere ? r : r.slice(1);
    if (!misere) assert.equal(Number(r[0]), piles.reduce((a, b) => a ^ b, 0));
    assert.equal(w === "1", win(piles), `${id} ${piles}`);
    if (move[0] === "-") assert.ok(!win(piles) || piles.every(x => x === 0), `${id} ${piles}: a winning position needs a move`);
    else {
      const [i, rem, removed] = move.map(Number), next = piles.slice();
      assert.ok(rem < piles[i] && rem + removed === piles[i]);
      next[i] = rem;
      const empty = next.every(x => x === 0);
      assert.ok(misere ? !empty && !win(next) : !win(next), `${id} ${piles}: the move must leave a losing position`);
    }
    brute++;
  }
}
// ランダムな DAG（番号の大きい頂点への辺を、ランダムな順で並べた番号に付ける）
function randomDag(n, density) {
  const perm = range(n), pos = Array(n);
  for (let i = n - 1; i > 0; i--) { const j = random(i + 1); [perm[i], perm[j]] = [perm[j], perm[i]]; }
  perm.forEach((v, i) => { pos[v] = i; });
  return range(n).map(u => range(n).filter(v => pos[v] > pos[u] && chance(density)));
}
const mexOf = xs => { let x = 0; while (xs.includes(x)) x++; return x; };
function grundyByRecursion(moves) {
  const g = Array(moves.length).fill(null);
  const at = v => (g[v] !== null ? g[v] : (g[v] = mexOf(moves[v].map(at))));
  return range(moves.length).map(at);
}
// Grundy 数：メモ化した再帰の mex と比べ、topological_order で辺が前から後ろへ向くことを確かめる
for (let t = 0; t < 300; t++) {
  const n = ri(0, 9), moves = randomDag(n, chance(0.5) ? 0.3 : 0.6);
  const [values, order] = run("grundy", {method: "calculate_grundy", moves: rowsOf(moves)}).raw.split("|").map(s => (s ? s.split(" ").map(Number) : []));
  assert.deepEqual(values, grundyByRecursion(moves));
  assert.deepEqual([...order].sort((a, b) => a - b), range(n));
  moves.forEach((r, u) => r.forEach(v => assert.ok(order.indexOf(u) < order.indexOf(v))));
  const vs = range(ri(0, 8)).map(() => (chance(0.1) ? ri(9, 1e9) : ri(0, 6)));
  assert.equal(Number(run("grundy", {method: "grundy_mex", values: vs.join(" ")}).raw), mexOf(vs));
  brute += 2;
}
// DAG ゲーム：駒の位置の組を総当たりで解く
for (let t = 0; t < 200; t++) {
  const n = ri(1, 6), moves = randomDag(n, 0.5), tokens = range(ri(0, 3)).map(() => random(n));
  const memo = new Map();
  const win = ps => { const key = ps.join(","); if (!memo.has(key)) memo.set(key, ps.some((v, i) => moves[v].some(to => { const q = ps.slice(); q[i] = to; return !win(q); }))); return memo.get(key); };
  const [sum, w, ...move] = run("dag_game", {moves: rowsOf(moves), tokens: tokens.join(" ")}).raw.split(" ");
  const g = grundyByRecursion(moves);
  assert.equal(Number(sum), tokens.reduce((a, v) => a ^ g[v], 0));
  assert.equal(w === "1", win(tokens));
  if (move[0] !== "-") {
    const [c, from, to] = move.map(Number), next = tokens.slice();
    assert.equal(tokens[c], from);
    assert.ok(moves[from].includes(to));
    next[c] = to;
    assert.ok(!win(next));
  } else assert.ok(!win(tokens));
  brute++;
}
// 周期：漸化式を max_terms の 3 倍まで直接延ばして value(index) と比べ、証明した周期が最も早く始まることを総当たりで確かめる
for (let t = 0; t < 300; t++) {
  const moves = [...new Set(range(ri(0, 3)).map(() => ri(1, 7)))], terms = ri(1, 70);
  const ext = [0];
  for (let n = 1; n < 3 * terms + 5; n++) ext.push(mexOf(moves.filter(m => m <= n).map(m => ext[n - m])));
  const index = ri(0, 3 * terms + 4);
  const [vals, per, value] = run("periodic_grundy", {method: "subtraction_grundy", moves: moves.join(" "), max_terms: S(terms), index: S(index)}).raw.split("|");
  assert.deepEqual(vals.split(" ").map(Number), ext.slice(0, terms));
  const M = moves.length ? Math.max(...moves) : 0;
  // 証明できる組：周期 p で一致する部分の長さが M 以上（手がなければ {0, 1}）
  let best = null;
  if (!moves.length) best = [0, 1];
  else for (let p = 1; p < terms; p++) {
    let s = terms - p;
    while (s > 0 && ext[s - 1] === ext[s - 1 + p]) s--;
    if (terms - p - s >= M && (!best || s < best[0])) best = [s, p];
  }
  assert.equal(per, best ? best.join(" ") : "-", `${moves} ${terms}`);
  if (best || index < terms) assert.equal(Number(value), ext[index], `${moves} ${terms} value(${index})`);
  else assert.equal(value, "EXC out_of_range");
  // 観測列の周期の候補：始まり s と周期 p を総当たり
  const len = ri(0, 30), pre = ri(0, 5), p0 = ri(1, 4), base = range(p0).map(() => ri(0, 2));
  const values = range(len).map(i => (i < pre ? ri(0, 3) : base[(i - pre) % p0])), minRep = ri(2, 4), maxP = chance(0.5) ? "" : S(ri(0, 6));
  let cand = null;
  for (let p = 1; p <= Math.min(maxP === "" ? Infinity : Number(maxP), Math.floor(len / minRep)); p++) {
    let s = len - p;
    while (s > 0 && values[s - 1] === values[s - 1 + p]) s--;
    if (Math.floor((len - s) / p) >= minRep && (!cand || s < cand[0])) cand = [s, p];
  }
  assert.equal(run("periodic_grundy", {method: "detect_grundy_period", values: values.join(" "), min_repetitions: S(minRep), max_period: maxP}).raw, cand ? cand.join(" ") : "-");
  brute += 2;
}
// 閉路のあるゲーム：勝ち負けと remoteness の定義（勝ち = 負けへの最短 + 1、負け = 移動先の最長 + 1）の不動点と比べる
for (let t = 0; t < 300; t++) {
  const n = ri(0, 8), moves = range(n).map(() => range(n).filter(() => chance(0.25)));
  const status = Array(n).fill("D"), rem = Array(n).fill(-1);
  for (let changed = true; changed;) {
    changed = false;
    for (let u = 0; u < n; u++) if (status[u] === "D") {
      const lose = moves[u].filter(v => status[v] === "L");
      if (lose.length) { status[u] = "W"; rem[u] = 1 + Math.min(...lose.map(v => rem[v])); changed = true; }
      else if (moves[u].every(v => status[v] === "W")) { status[u] = "L"; rem[u] = moves[u].length ? 1 + Math.max(...moves[u].map(v => rem[v])) : 0; changed = true; }
    }
  }
  // 1 回の走査で決めると remoteness が大きく出ることがあるので、決まった局面だけを使って定義どおりに計算し直す
  for (let changed = true; changed;) {
    changed = false;
    for (let u = 0; u < n; u++) {
      const want = status[u] === "W" ? 1 + Math.min(...moves[u].filter(v => status[v] === "L").map(v => rem[v])) : status[u] === "L" ? (moves[u].length ? 1 + Math.max(...moves[u].map(v => rem[v])) : 0) : -1;
      if (want !== rem[u]) { rem[u] = want; changed = true; }
    }
  }
  const [st, mv, rm] = run("graph_game", {moves: rowsOf(moves)}).raw.split("|");
  assert.equal(st, status.join(""), JSON.stringify(moves));
  assert.deepEqual(rm ? rm.split(" ").map(Number) : [], rem, JSON.stringify(moves));
  (mv ? mv.split(" ").map(Number) : []).forEach((v, u) => {
    if (status[u] === "W") assert.ok(moves[u].includes(v) && status[v] === "L" && rem[v] === rem[u] - 1);
    else if (status[u] === "L") assert.equal(v, -1);
    else assert.equal(v, moves[u].find(w => status[w] === "D") ?? -1);
  });
  brute++;
}
// nim 積：0〜63 の表を mex の定義から作って比べ、64 ビットの乱数で体の公理を確かめる
const {nimProduct} = GTNimber;
const table = range(64).map(() => Array(64).fill(0));
for (let a = 0; a < 64; a++) for (let b = 0; b < 64; b++) {
  const seen = new Set();
  for (let x = 0; x < a; x++) for (let y = 0; y < b; y++) seen.add(table[x][b] ^ table[a][y] ^ table[x][y]);
  table[a][b] = mexOf([...seen]);
}
for (let a = 0; a < 64; a++) for (let b = 0; b < 64; b++) assert.equal(nimProduct(BigInt(a), BigInt(b)), BigInt(table[a][b]));
brute += 64 * 64;
const nim = (a, b) => BigInt(run("nim_product", {a: S(a), b: S(b)}).raw);
const nb = (operation, a, b = 0n, e = 0n) => BigInt(run("nimber", {operation, a: S(a), b: S(b), e: S(e)}).raw);
for (let t = 0; t < 150; t++) {
  const a = big64(), b = big64(), c = chance(0.5) ? big64() : BigInt(ri(0, 300));
  assert.equal(nim(a, b), nim(b, a));
  assert.equal(nim(nim(a, b), c), nimProduct(a, nimProduct(b, c)));
  assert.equal(nim(a, b ^ c), nimProduct(a, b) ^ nimProduct(a, c));
  assert.equal(nim(a, 1n), a);
  if (t < 40) {
    if (a) { const inv = nb("inverse", a); assert.equal(nimProduct(a, inv), 1n); }
    const s = nb("sqrt", a); assert.equal(nimProduct(s, s), a);
    if (b) assert.equal(nimProduct(nb("divide", a, b), b), a);
    const e = BigInt(ri(0, 9)); let p = 1n; for (let i = 0n; i < e; i++) p = nimProduct(p, a);
    assert.equal(nb("power", a, 0n, e), p);
    assert.equal(nb("add", a, b), a ^ b);
  }
  brute++;
}
// partizan game：arena の表（最後の手順）からゲーム木を実際に指して、outcome の結果と比べる。和と負号の恒等式も確かめる
function arenaOf(out) {
  const last = out.steps[out.steps.length - 1].panels.find(p => p.title === "arena のノード");
  return last.rows.map(([, text]) => { const [l, r] = text.slice(1, -1).split("|").map(s => s.trim() ? s.trim().split(",").map(Number) : []); return {left: l, right: r}; });
}
function playOutcome(nodes, id) {
  const memo = new Map();
  // first = "L" なら Left が先に指して Left が勝つか、"R" なら Right が先に指して Right が勝つか
  const wins = (g, first) => {
    const key = g + first;
    if (memo.has(key)) return memo.get(key);
    const r = (first === "L" ? nodes[g].left : nodes[g].right).some(o => !wins(o, first === "L" ? "R" : "L"));
    memo.set(key, r);
    return r;
  };
  const l = wins(id, "L"), r = wins(id, "R");
  return l && !r ? "left_wins" : r && !l ? "right_wins" : l ? "next_wins" : "previous_wins";
}
for (let t = 0; t < 200; t++) {
  const calls = [];
  let known = 1;
  const id = () => random(known);
  for (let k = ri(1, 6); k > 0; k--) {
    const op = ["make", "make", "integer", "add", "negate"][random(5)];
    calls.push(op === "make" ? `${range(ri(0, 2)).map(id).join(" ")} | ${range(ri(0, 2)).map(id).join(" ")}` : op === "integer" ? `integer ${ri(-3, 3)}` : op === "add" ? `add ${id()} ${id()}` : `negate ${id()}`);
    known = Number(run("partizan_game", {calls, max_nodes: "100000", max_birthday: "128"}).raw.split("|").pop());
  }
  const a = id(), b = id();
  const queries = [...calls, `outcome ${a}`, `subtract ${a} ${a}`, `add ${a} ${b}`, `add ${b} ${a}`, `compare ${a} ${b}`, `compare ${b} ${a}`];
  const out = run("partizan_game", {calls: queries, max_nodes: "100000", max_birthday: "128"});
  const res = out.raw.split("|")[0].split(";"), nodes = arenaOf(out), base = calls.length;
  assert.equal(res[base], playOutcome(nodes, a), JSON.stringify(queries));
  assert.equal(playOutcome(nodes, Number(res[base + 1])), "previous_wins");  // G − G = 0（後手の勝ち）
  assert.equal(res[base + 2], res[base + 3]);  // 和は ID の対で memo するので同じ ID
  const flip = {less: "greater", greater: "less", equal: "equal", fuzzy: "fuzzy"};
  assert.equal(res[base + 5], flip[res[base + 4]]);
  brute++;
}
for (let k = -5; k <= 5; k++) {
  const r = run("partizan_game", {calls: [`integer ${k}`, `outcome ${k ? 1 : 0}`.replace(/outcome 1/, `outcome ${Math.abs(k)}`)], max_nodes: "100000", max_birthday: "128"}).raw;
  assert.equal(r.split("|")[0].split(";")[1], k > 0 ? "left_wins" : k < 0 ? "right_wins" : "previous_wins", `integer ${k}`);
  brute++;
}
// Q(ω)：t = 10^9 で値を有理数として評価し、比較・標準部分と比べる。和・積の逆演算で元に戻ることも確かめる
const {q} = CGKernel;
const Qp = s => { const [n, d] = S(s).split("/"); return q(BigInt(n), BigInt(d || 1)); };
const evalAt = (p, x) => p.reduceRight((acc, c) => acc.mul(x).add(c), q(0n));
const T = q(10n ** 9n);
const coef = () => (chance(0.3) ? "0" : chance(0.7) ? S(ri(-4, 4)) : `${ri(-5, 5)}/${ri(1, 4)}`);
const polyOf = nonzero => { const p = range(ri(nonzero ? 1 : 0, 3)).map(coef); if (nonzero && p.every(c => Qp(c).n === 0n)) p[p.length - 1] = "1"; return p; };
const omegaRaw = (operation, xn, xd, yn = [], yd = ["1"]) => run("omega_rational", {operation, x_numerator: xn.join(" "), x_denominator: xd.join(" "), y_numerator: yn.join(" "), y_denominator: yd.join(" ")}).raw;
for (let t = 0; t < 200; t++) {
  const xn = polyOf(false), xd = polyOf(true), yn = polyOf(false), yd = polyOf(true);
  const value = evalAt(xn.map(Qp), T).div(evalAt(xd.map(Qp), T)).sub(evalAt(yn.map(Qp), T).div(evalAt(yd.map(Qp), T)));
  const r = omegaRaw("compare", xn, xd, yn, yd).split("|");
  assert.equal(r[4], value.sign() < 0 ? "less" : value.sign() > 0 ? "greater" : "equal", JSON.stringify([xn, xd, yn, yd]));
  const n = omegaRaw("normalize", xn, xd).split("|");
  if (n[3] !== "-") {
    // 有限なら、t = 10^9 での値と標準部分の差は 10^-3 より小さい
    const diff = evalAt(xn.map(Qp), T).div(evalAt(xd.map(Qp), T)).sub(Qp(n[3]));
    assert.ok(diff.abs().cmp(q(1n, 1000n)) < 0, JSON.stringify([xn, xd]));
  } else assert.ok(evalAt(xn.map(Qp), T).div(evalAt(xd.map(Qp), T)).abs().cmp(q(10n ** 6n)) > 0);
  // (x + y) − y = x、(x · y) / y = x（y ≠ 0）：約分した形は一つなので to_string が一致する
  const back = text => {
    let depth = 0, cut = -1;
    for (let i = 0; i < text.length && cut < 0; i++) { if (text[i] === "(") depth++; else if (text[i] === ")") { depth--; if (!depth) cut = i; } }
    return [text.slice(1, cut), text.slice(cut + 3, -1)].map(side => {
      const p = [];
      for (const m of side.matchAll(/\((-?\d+)\/(\d+)\)(?:\*w\^(\d+))?/g)) { const k = Number(m[3] || 0); while (p.length <= k) p.push("0"); p[k] = `${m[1]}/${m[2]}`; }
      return p;
    });
  };
  const [sn, sd] = back(omegaRaw("add", xn, xd, yn, yd).split("|")[0]);
  assert.equal(omegaRaw("subtract", sn, sd, yn, yd).split("|")[0], n[0], JSON.stringify([xn, xd, yn, yd]));
  if (yn.some(c => Qp(c).n !== 0n)) {
    const [pn, pd] = back(omegaRaw("multiply", xn, xd, yn, yd).split("|")[0]);
    assert.equal(omegaRaw("divide", pn, pd, yn, yd).split("|")[0], n[0], JSON.stringify([xn, xd, yn, yd]));
    brute++;
  }
  assert.equal(omegaRaw("normalize", xn.map(c => S(Qp(c).mul(q(3n)))), xd.map(c => S(Qp(c).mul(q(3n))))).split("|")[0], n[0]);
  brute += 2;
}

// ---- 入力の誤り（C++ の例外ではなく、図の入力の誤り）--------------------------------------------------------------------
const ERRORS = [
  ["nim", {piles: "1 x"}, /整数/], ["nim", {piles: range(13).join(" ")}, /12 個まで/], ["nim", {piles: "18446744073709551616"}, /2\^64 − 1 以下/],
  ["grundy", {method: "calculate_grundy", moves: range(11).map(() => ["-"])}, /10 個まで/], ["grundy", {method: "calculate_grundy", moves: [["a"]]}, /整数/],
  ["grundy", {method: "grundy_mex", values: range(17).join(" ")}, /16 個まで/], ["grundy", {method: "other"}, /calculate_grundy か grundy_mex/],
  ["dag_game", {moves: [["-"]], tokens: range(13).map(() => 0).join(" ")}, /12 個まで/],
  ["periodic_grundy", {method: "subtraction_grundy", moves: "1", max_terms: "201", index: "0"}, /max_terms は 0〜200/],
  ["periodic_grundy", {method: "subtraction_grundy", moves: "1", max_terms: "10", index: "-1"}, /index は 0〜2\^64 − 1/],
  ["periodic_grundy", {method: "detect_grundy_period", values: range(49).join(" "), min_repetitions: "3", max_period: ""}, /48 個まで/],
  ["graph_game", {moves: range(4).map(() => range(11).map(S))}, /40 本まで/],
  ["nim_product", {a: "-1", b: "1"}, /a は 0〜2\^64 − 1/], ["nimber", {operation: "power", a: "2", b: "0", e: "x"}, /e は/], ["nimber", {operation: "root", a: "1"}, /演算/],
  ["partizan_game", {calls: ["foo 1"], max_nodes: "10", max_birthday: "1"}, /make（L… \| R…）/], ["partizan_game", {calls: ["add 1"], max_nodes: "10", max_birthday: "1"}, /引数は 2 個/],
  ["partizan_game", {calls: range(13).map(() => "integer 0"), max_nodes: "10", max_birthday: "1"}, /12 個まで/],
  ["partizan_game", {calls: ["integer 3", "integer -3", "3 | 6", "0 | 7", "7 | 0", "add 7 8", "add 38 9", "add 143 7", "add 336 8"], max_nodes: "100000", max_birthday: "256"}, /500 個まで/],
  ["omega_rational", {operation: "normalize", x_numerator: "1 2 3 4 5 6 7", x_denominator: "1"}, /6 個まで/], ["omega_rational", {operation: "normalize", x_numerator: "1/0", x_denominator: "1"}, /分母が 0/],
  ["omega_rational", {operation: "normalize", x_numerator: "2000000", x_denominator: "1"}, /10\^6 以下/],
];
for (const [id, input, re] of ERRORS) assert.throws(() => byId[id].run(copy(input)), e => re.test(e.message) && !/C\+\+ は/.test(e.message), `${id} ${JSON.stringify(input)}`);

// ---- 同じ入力なら同じ手順（前の実行の状態を持ち越さない）・入力を書き換えない ------------------------------------------------
for (const mode of page.modes) for (const ex of mode.examples) {
  const before = JSON.stringify(ex.input);
  let a, b;
  try { a = JSON.stringify(mode.run(copy(ex.input))); b = JSON.stringify(mode.run(copy(ex.input))); } catch (e) { continue; }
  assert.equal(a, b, `${mode.id} ${ex.name}: deterministic`);
  assert.equal(JSON.stringify(ex.input), before);
}

console.log(`game theory model: ${CPP.length} C++ fixtures, ${EXAMPLE_COUNT} examples, ${brute} brute-force checks, ${ERRORS.length} input errors, ${runs} runs / ${steps} steps passed`);
