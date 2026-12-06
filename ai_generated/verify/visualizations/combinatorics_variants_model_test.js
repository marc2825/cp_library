"use strict";
// 組合せ論（combinatorics）の新しいページの 32 件を確かめる。
// ・model.js の 7 件・sequences_model.js の 16 件・structure_model.js の 9 件の出力を、作業中に C++（combinatorics/*.hpp）で出した値（下の CPP）と比べる。
//   作業中は同じ比較を乱択入力で基本の 7 件 × 400 件、数の表・変換の 16 件 × 2400 件、素数・素冪の法と Young 図形の 9 件 × 600 件
//   （例外を全種類含む）行い、すべて一致した。
// ・ページの例（各モードの最初の例は docs の使用例）がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP）。
// ・素朴な別実装（順列・集合分割・括弧列・単調列の全列挙、有理数の Bernoulli 数、定義どおりの変換など）と乱択で比べる。
// ・旧ページ（math_a・b_12_15・number_theory_extensions・combinatorics_extensions）のテストが確かめていた入力、入力の誤り、手順の独立性を確かめる。
// model.js の 7 件の素朴な別実装との比較は combinatorics_model_test.js にある。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/combinatorics/";
const Core = require(DIR + "model.js"), SQ = require(DIR + "sequences_model.js"), ST = require(DIR + "structure_model.js");
const NM = require("../../visualizations/number_theory_basic/modular_model.js");
let seed = 20261206;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const between = (lo, hi) => lo + random(hi - lo + 1);
const range = n => Array.from({length: n}, (_, i) => i);
const S = x => String(x);
const CORE_IDS = new Set(Core.MODES);
const model = id => (SQ.MODES.includes(id) ? SQ : ST);

// ---- 手順の形：最初の操作は −1、操作の列を持つモードは操作の番号。表・格子の行は列の数とそろい、強調は範囲内 ----------
let runs = 0, steps = 0;
function checkSteps(id, out, ops) {
  assert.ok(out.steps.length, `${id}: steps`);
  assert.equal(out.steps[0].op, -1, `${id}: first step`);
  for (const step of out.steps) {
    assert.ok(Number.isInteger(step.op) && step.op >= -1 && step.op < Math.max(1, ops), `${id}: step op ${step.op}`);
    assert.equal(typeof step.title, "string");
    assert.equal(typeof step.detail, "string");
    assert.ok(!/undefined|NaN|Infinity|\[object|null/.test(step.title + step.detail), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(step.state && typeof step.state === "object", `${id}: state`);
    assert.ok(Array.isArray(step.panels) && step.panels.length, `${id}: panels`);
    for (const panel of step.panels) {
      const hot = panel.hot || [];
      if (panel.strip) {
        for (const key of ["labels", "states"]) if (panel[key]) assert.equal(panel[key].length, panel.strip.length, `${id}: strip ${key} (${panel.title})`);
        for (const i of hot) assert.ok(i >= 0 && i < panel.strip.length, `${id}: strip hot ${i} (${panel.title})`);
      } else if (panel.grid) {
        const width = Math.max(0, ...panel.grid.map(row => row.length));
        for (const row of panel.grid) assert.equal(row.length, width, `${id}: grid row width (${panel.title})`);
        if (panel.rowLabels) assert.equal(panel.rowLabels.length, panel.grid.length, `${id}: grid row labels (${panel.title})`);
        if (panel.colLabels && panel.grid.length) assert.equal(panel.colLabels.length, width, `${id}: grid column labels (${panel.title})`);
        for (const [r, c] of hot) assert.ok(r >= 0 && r < panel.grid.length && c >= 0 && c < width, `${id}: grid hot ${r},${c} (${panel.title})`);
      } else {
        assert.ok(Array.isArray(panel.columns) && Array.isArray(panel.rows), `${id}: panel kind`);
        for (const row of panel.rows) assert.equal(row.length, panel.columns.length, `${id}: table row width (${panel.title})`);
        for (const i of hot) assert.ok(i >= 0 && i < panel.rows.length, `${id}: table hot ${i}`);
      }
    }
  }
  // 操作の列を持つモードは、操作の手順が操作の順に並ぶ（構築の手順は −1）
  if (ops) for (let i = 1; i < out.steps.length; i++) assert.ok(out.steps[i].op >= out.steps[i - 1].op, `${id}: op order`);
  JSON.stringify(out.steps); JSON.stringify(out.result); // BigInt を残さない（画面へそのまま渡す）
  runs++; steps += out.steps.length;
}
function check(id, input) {
  const copy = JSON.stringify(input), out = model(id).run(id, input);
  assert.equal(JSON.stringify(input), copy, `${id}: input must not change`);
  checkSteps(id, out, (input.ops || []).length);
  return out;
}
// C++ ドライバと同じ 1 行の文字列。C++ が例外を投げる入力は "EXC 種類"
const caught = e => { const m = /C\+\+ は (\w+) を投げます/.exec(e.message); if (m) return `EXC ${m[1]}`; throw e; };
function raw(id, input) {
  if (CORE_IDS.has(id)) return coreRaw(id, input);
  try { return check(id, input).raw; } catch (e) { return caught(e); }
}
// 基本の 7 件は model.js の場面の最後。factorial は「階乗 逆階乗」（逆元が無ければ "-"）
function coreRaw(id, input) {
  try {
    const {frames} = Core.run({...input, mode: id, ...(id === "inclusion" ? {modulus: "0"} : {})}), end = frames[frames.length - 1];
    return id === "factorial" ? `${end.result} ${end.inverseAvailable === false ? "-" : end.invfact[input.n]}` : S(end.result);
  } catch (e) { return caught(e); }
}

// ---- C++ の出力（作業中の乱択比較から、モードごとに例外の種類と値を散らして選んだもの）--------------------------
const CPP = [
  ["factorial", {"bound":6,"modulus":"998244353","n":-2}, "EXC out_of_range"],
  ["factorial", {"bound":1,"modulus":"-7","n":10}, "EXC invalid_argument"],
  ["factorial", {"bound":10,"modulus":"9223372036854775783","n":7}, "5040 5696896260065261312"],
  ["factorial", {"bound":13,"modulus":"2","n":4}, "0 -"],
  ["factorial", {"bound":10,"modulus":"2","n":1}, "1 -"],
  ["factorial", {"bound":11,"modulus":"1000000007","n":9}, "362880 831947206"],
  ["factorial", {"bound":8,"modulus":"7","n":3}, "6 -"],
  ["factorial", {"bound":11,"modulus":"1000000007","n":8}, "40320 487524805"],
  ["binomial", {"backend":"factorial","bound":13,"modulus":"12","n":1,"k":5}, "EXC domain_error"],
  ["binomial", {"backend":"pascal","bound":1,"modulus":"-7","n":10,"k":2}, "EXC invalid_argument"],
  ["binomial", {"backend":"pascal","bound":7,"modulus":"9223372036854775807","n":13,"k":9}, "EXC out_of_range"],
  ["binomial", {"backend":"factorial","bound":10,"modulus":"9223372036854775783","n":7,"k":13}, "0"],
  ["binomial", {"backend":"factorial","bound":11,"modulus":"1000000007","n":9,"k":6}, "84"],
  ["binomial", {"backend":"pascal","bound":8,"modulus":"9223372036854775783","n":7,"k":1}, "7"],
  ["binomial", {"backend":"pascal","bound":11,"modulus":"2","n":3,"k":1}, "1"],
  ["binomial", {"backend":"factorial","bound":11,"modulus":"1000000007","n":8,"k":3}, "56"],
  ["binomial", {"backend":"pascal","bound":14,"modulus":"30","n":12,"k":10}, "6"],
  ["combination", {"backend":"factorial","bound":13,"modulus":"12","n":1,"k":5}, "EXC domain_error"],
  ["combination", {"backend":"pascal","bound":1,"modulus":"-7","n":10,"k":2}, "EXC invalid_argument"],
  ["combination", {"backend":"pascal","bound":7,"modulus":"9223372036854775807","n":13,"k":9}, "EXC out_of_range"],
  ["combination", {"backend":"factorial","bound":10,"modulus":"9223372036854775783","n":7,"k":13}, "0"],
  ["combination", {"backend":"factorial","bound":11,"modulus":"1000000007","n":9,"k":6}, "84"],
  ["combination", {"backend":"pascal","bound":8,"modulus":"9223372036854775783","n":7,"k":1}, "7"],
  ["combination", {"backend":"pascal","bound":11,"modulus":"2","n":3,"k":1}, "1"],
  ["combination", {"backend":"factorial","bound":11,"modulus":"1000000007","n":8,"k":3}, "56"],
  ["combination", {"backend":"pascal","bound":14,"modulus":"30","n":12,"k":10}, "6"],
  ["multiset", {"backend":"factorial","bound":10,"modulus":"9223372036854775783","n":7,"k":13}, "EXC out_of_range"],
  ["multiset", {"backend":"factorial","bound":13,"modulus":"12","n":1,"k":5}, "EXC domain_error"],
  ["multiset", {"backend":"pascal","bound":1,"modulus":"-7","n":10,"k":2}, "EXC invalid_argument"],
  ["multiset", {"backend":"pascal","bound":13,"modulus":"2","n":4,"k":-3}, "0"],
  ["multiset", {"backend":"pascal","bound":10,"modulus":"2","n":1,"k":10}, "1"],
  ["multiset", {"backend":"pascal","bound":8,"modulus":"9223372036854775783","n":7,"k":1}, "7"],
  ["multiset", {"backend":"factorial","bound":11,"modulus":"1000000007","n":8,"k":3}, "120"],
  ["multiset", {"backend":"pascal","bound":13,"modulus":"30","n":2,"k":11}, "12"],
  ["multiset", {"backend":"pascal","bound":10,"modulus":"1000000007","n":2,"k":5}, "6"],
  ["catalan", {"backend":"factorial","bound":10,"modulus":"9223372036854775783","n":7}, "EXC out_of_range"],
  ["catalan", {"backend":"factorial","bound":13,"modulus":"12","n":1}, "EXC domain_error"],
  ["catalan", {"backend":"pascal","bound":1,"modulus":"-7","n":10}, "EXC invalid_argument"],
  ["catalan", {"backend":"pascal","bound":13,"modulus":"2","n":4}, "0"],
  ["catalan", {"backend":"pascal","bound":10,"modulus":"2","n":1}, "1"],
  ["catalan", {"backend":"pascal","bound":13,"modulus":"30","n":2}, "2"],
  ["catalan", {"backend":"factorial","bound":9,"modulus":"998244353","n":4}, "14"],
  ["permutation", {"bound":13,"modulus":"2","n":4,"k":-3}, "EXC domain_error"],
  ["permutation", {"bound":1,"modulus":"-7","n":10,"k":2}, "EXC invalid_argument"],
  ["permutation", {"bound":1,"modulus":"1000000007","n":6,"k":4}, "EXC out_of_range"],
  ["permutation", {"bound":10,"modulus":"9223372036854775783","n":7,"k":13}, "0"],
  ["permutation", {"bound":11,"modulus":"1000000007","n":9,"k":6}, "60480"],
  ["permutation", {"bound":8,"modulus":"9223372036854775783","n":7,"k":1}, "7"],
  ["permutation", {"bound":11,"modulus":"1000000007","n":8,"k":3}, "336"],
  ["permutation", {"bound":11,"modulus":"13","n":7,"k":5}, "11"],
  ["inclusion", {"target":"complement","universe":0,"sets":["-"]}, "0"],
  ["inclusion", {"target":"complement","universe":8,"sets":[["2","6"],["1","2","3","7"]]}, "3"],
  ["inclusion", {"target":"union","universe":6,"sets":[["0","1"]]}, "2"],
  ["inclusion", {"target":"union","universe":4,"sets":[["3"],["0","2","3"],["0","1","2"],["3"]]}, "4"],
  ["inclusion", {"target":"union","universe":7,"sets":[["0","2","3","4","5"],["1","4","6"],["0","2","3","5"],["1","3","6"],["0","4"]]}, "7"],
  ["inclusion", {"target":"union","universe":5,"sets":[["0","3"],["1","3"],["1","3","4"],["0","1","2","4"]]}, "5"],
  ["stirling", {"kind":"second","n":6,"k":0,"modulus":"-5"}, "EXC invalid_argument"],
  ["stirling", {"kind":"signed","n":8,"k":0,"modulus":"12"}, "1 / 0 1 / 0 11 1 / 0 2 9 1 / 0 6 11 6 1 / 0 0 10 11 2 1 / 0 0 10 3 1 9 1 / 0 0 0 4 9 7 3 1 / 0 0 0 8 1 8 10 8 1"],
  ["stirling", {"kind":"signed","n":5,"k":0,"modulus":"998244353"}, "1 / 0 1 / 0 998244352 1 / 0 2 998244350 1 / 0 998244347 11 998244347 1 / 0 24 998244303 35 998244343 1"],
  ["stirling", {"kind":"first","n":6,"k":0,"modulus":"1"}, "0 / 0 0 / 0 0 0 / 0 0 0 0 / 0 0 0 0 0 / 0 0 0 0 0 0 / 0 0 0 0 0 0 0"],
  ["stirling", {"kind":"second","n":8,"k":0,"modulus":"100"}, "1 / 0 1 / 0 1 1 / 0 1 3 1 / 0 1 7 6 1 / 0 1 15 25 10 1 / 0 1 31 90 65 15 1 / 0 1 63 1 50 40 21 1 / 0 1 27 66 1 50 66 28 1"],
  ["stirling", {"kind":"second","n":9,"k":0,"modulus":"1000000007"}, "1 / 0 1 / 0 1 1 / 0 1 3 1 / 0 1 7 6 1 / 0 1 15 25 10 1 / 0 1 31 90 65 15 1 / 0 1 63 301 350 140 21 1 / 0 1 127 966 1701 1050 266 28 1 / 0 1 255 3025 7770 6951 2646 462 36 1"],
  ["stirling", {"kind":"signed","n":10,"k":0,"modulus":"1000000"}, "1 / 0 1 / 0 999999 1 / 0 2 999997 1 / 0 999994 11 999994 1 / 0 24 999950 35 999990 1 / 0 999880 274 999775 85 999985 1 / 0 720 998236 1624 999265 175 999979 1 / 0 994960 13068 986868 6769 998040 322 999972 1 / 0 40320 890416 118124 932716 22449 995464 546 999964 1 / 0 637120 26576 827300 723680 730675 63273 990550 870 999955 1"],
  ["bell", {"n":18,"modulus":"-5"}, "EXC invalid_argument"],
  ["bell", {"n":6,"modulus":"2"}, "1 1 0 1 1 0 1"],
  ["bell", {"n":11,"modulus":"9223372036854775807"}, "1 1 2 5 15 52 203 877 4140 21147 115975 678570"],
  ["bell", {"n":10,"modulus":"12"}, "1 1 2 5 3 4 11 1 0 3 7"],
  ["bell", {"n":19,"modulus":"1000000007"}, "1 1 2 5 15 52 203 877 4140 21147 115975 678570 4213597 27644437 190899322 382958538 480142077 864869230 76801385 742164233"],
  ["bell", {"n":18,"modulus":"1000000"}, "1 1 2 5 15 52 203 877 4140 21147 115975 678570 213597 644437 899322 958545 142147 869804 806159"],
  ["bell", {"n":12,"modulus":"6"}, "1 1 2 5 3 4 5 1 0 3 1 0 1"],
  ["partition_numbers", {"n":23,"modulus":"-5"}, "EXC invalid_argument"],
  ["partition_numbers", {"n":20,"modulus":"998244353"}, "1 1 2 3 5 7 11 15 22 30 42 56 77 101 135 176 231 297 385 490 627"],
  ["partition_numbers", {"n":15,"modulus":"1"}, "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["partition_numbers", {"n":3,"modulus":"12"}, "1 1 2 3"],
  ["partition_numbers", {"n":0,"modulus":"1000000007"}, "1"],
  ["partition_numbers", {"n":9,"modulus":"1"}, "0 0 0 0 0 0 0 0 0 0"],
  ["partition_numbers", {"n":21,"modulus":"1000000"}, "1 1 2 3 5 7 11 15 22 30 42 56 77 101 135 176 231 297 385 490 627 792"],
  ["derangements", {"n":19,"modulus":"0"}, "EXC invalid_argument"],
  ["derangements", {"n":7,"modulus":"12"}, "1 0 1 2 9 8 1 6"],
  ["derangements", {"n":22,"modulus":"6"}, "1 0 1 2 3 2 1 0 1 2 3 2 1 0 1 2 3 2 1 0 1 2 3"],
  ["derangements", {"n":10,"modulus":"100"}, "1 0 1 2 9 44 65 54 33 96 61"],
  ["derangements", {"n":5,"modulus":"998244353"}, "1 0 1 2 9 44"],
  ["derangements", {"n":3,"modulus":"1000000"}, "1 0 1 2"],
  ["derangements", {"n":10,"modulus":"1"}, "0 0 0 0 0 0 0 0 0 0 0"],
  ["burnside", {"modulus":"1","fixed":["9223372036854775808","27","8","12","2"]}, "EXC invalid_argument"],
  ["burnside", {"modulus":"0","fixed":["1","4","8","0"]}, "EXC domain_error"],
  ["burnside", {"modulus":"97","fixed":["8","6","3"]}, "38"],
  ["burnside", {"modulus":"1000000007","fixed":["2","1","8","1"]}, "3"],
  ["burnside", {"modulus":"97","fixed":["3","12","3","12","27"]}, "89"],
  ["burnside", {"modulus":"1000000007","fixed":["8","4"]}, "6"],
  ["burnside", {"modulus":"1","fixed":["0","6","12","4","1"]}, "0"],
  ["burnside", {"modulus":"0","fixed":["9223372036854775808","2","6","4"]}, "2305843009213693955"],
  ["polya", {"group":["1 0","1 0","0 1","1 0","0 1"],"colors":4,"modulus":"6","weights":[1,-2,1,-1]}, "EXC invalid_argument"],
  ["polya", {"group":["0 1","1 0","0 1"],"colors":4,"modulus":"12","weights":[0,-1,2]}, "EXC domain_error"],
  ["polya", {"group":["1 0"],"colors":3,"modulus":"998244353","weights":[]}, "0 0 1:1 | 3 -"],
  ["polya", {"group":["1 0 3 2","2 1 0 3"],"colors":5,"modulus":"7","weights":[1,-2,4,-1,-1]}, "0 0 2 0 0:1,0 2 1 0 0:1 | 5 2"],
  ["polya", {"group":["3 1 2 0","3 1 2 0","1 2 0 3"],"colors":1,"modulus":"998244353","weights":[]}, "0 1 0 1 0:1,0 2 1 0 0:2 | 1 -"],
  ["polya", {"group":["0 4 3 1 2","2 4 1 0 3"],"colors":1,"modulus":"998244353","weights":[-2,4,0,1,-2,0]}, "0 0 0 0 0 1:1,0 1 0 0 1 0:1 | 1 998244349"],
  ["polya", {"group":["0 1","1 0","1 0"],"colors":1,"modulus":"7","weights":[]}, "0 0 1:2,0 2 0:1 | 1 -"],
  ["polya", {"group":["0 2 1"],"colors":1,"modulus":"1","weights":[]}, "0 1 1 0:1 | 0 -"],
  ["eulerian_numbers", {"n":5,"k":0,"modulus":"0"}, "EXC invalid_argument"],
  ["eulerian_numbers", {"n":2,"k":0,"modulus":"1"}, "0 / 0 0 / 0 0 0"],
  ["eulerian_numbers", {"n":9,"k":0,"modulus":"9223372036854775807"}, "1 / 1 0 / 1 1 0 / 1 4 1 0 / 1 11 11 1 0 / 1 26 66 26 1 0 / 1 57 302 302 57 1 0 / 1 120 1191 2416 1191 120 1 0 / 1 247 4293 15619 15619 4293 247 1 0 / 1 502 14608 88234 156190 88234 14608 502 1 0"],
  ["eulerian_numbers", {"n":6,"k":0,"modulus":"97"}, "1 / 1 0 / 1 1 0 / 1 4 1 0 / 1 11 11 1 0 / 1 26 66 26 1 0 / 1 57 11 11 57 1 0"],
  ["eulerian_numbers", {"n":5,"k":0,"modulus":"4611686018427387904"}, "1 / 1 0 / 1 1 0 / 1 4 1 0 / 1 11 11 1 0 / 1 26 66 26 1 0"],
  ["eulerian_numbers", {"n":10,"k":0,"modulus":"1"}, "0 / 0 0 / 0 0 0 / 0 0 0 0 / 0 0 0 0 0 / 0 0 0 0 0 0 / 0 0 0 0 0 0 0 / 0 0 0 0 0 0 0 0 / 0 0 0 0 0 0 0 0 0 / 0 0 0 0 0 0 0 0 0 0 / 0 0 0 0 0 0 0 0 0 0 0"],
  ["eulerian_numbers", {"n":5,"k":0,"modulus":"6"}, "1 / 1 0 / 1 1 0 / 1 4 1 0 / 1 5 5 1 0 / 1 2 0 2 1 0"],
  ["bernoulli_numbers", {"n":1,"modulus":"12"}, "EXC domain_error"],
  ["bernoulli_numbers", {"n":-1,"modulus":"7"}, "EXC invalid_argument"],
  ["bernoulli_numbers", {"n":2,"modulus":"998244353"}, "1 499122176 166374059"],
  ["bernoulli_numbers", {"n":12,"modulus":"1"}, "0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["bernoulli_numbers", {"n":5,"modulus":"998244353"}, "1 499122176 166374059 0 565671800 0"],
  ["bernoulli_numbers", {"n":2,"modulus":"1"}, "0 0 0"],
  ["bernoulli_numbers", {"n":7,"modulus":"998244353"}, "1 499122176 166374059 0 565671800 0 308980395 0"],
  ["bernoulli_numbers", {"n":4,"modulus":"97"}, "1 48 81 0 42"],
  ["narayana", {"bound":13,"modulus":"-3","n":12,"k":4}, "EXC invalid_argument"],
  ["narayana", {"bound":13,"modulus":"100","n":-2,"k":0}, "EXC domain_error"],
  ["narayana", {"bound":1,"modulus":"998244353","n":10,"k":4}, "EXC out_of_range"],
  ["narayana", {"bound":1,"modulus":"6","n":6,"k":8}, "0"],
  ["stirling_transform", {"modulus":"0","direction":"forward","a":["-394","117","-802"]}, "EXC invalid_argument"],
  ["stirling_transform", {"modulus":"12","direction":"forward","a":["-131","-651","281","175","-265","-621","-736"]}, "1 9 2 7 1 0 2"],
  ["stirling_transform", {"modulus":"1000000","direction":"inverse","a":["606","461","793","358","-146","400","521"]}, "606 461 332 998901 3663 985804 63523"],
  ["stirling_transform", {"modulus":"12","direction":"forward","a":["73","397","849"]}, "1 1 10"],
  ["stirling_transform", {"modulus":"97","direction":"inverse","a":["403","-473","-689","-946"]}, "15 12 75 78"],
  ["stirling_transform", {"modulus":"1000000","direction":"inverse","a":["889","-243"]}, "889 999757"],
  ["stirling_transform", {"modulus":"998244353","direction":"inverse","a":["238","638","807","-995","-822","-992","-2"]}, "238 638 169 998242213 10197 998191718 313441"],
  ["binomial_transform", {"modulus":"-5","direction":"inverse","a":["697","-985","356","823","-454"]}, "EXC invalid_argument"],
  ["binomial_transform", {"modulus":"1000000007","direction":"forward","a":["-9223372036854775808","-131","-890","424"]}, "708828003 708827872 708826851 708825364"],
  ["binomial_transform", {"modulus":"2","direction":"forward","a":["445"]}, "1"],
  ["binomial_transform", {"modulus":"1000000","direction":"inverse","a":[]}, ""],
  ["binomial_transform", {"modulus":"97","direction":"inverse","a":["758","941","366","547","309","-274"]}, "79 86 18 59 27 58"],
  ["binomial_transform", {"modulus":"1000000","direction":"forward","a":["254"]}, "254"],
  ["binomial_transform", {"modulus":"1","direction":"inverse","a":["-691"]}, "0"],
  ["factorial_basis", {"kind":"power_to_rising","modulus":"-5","a":["-577","710","891"]}, "EXC invalid_argument"],
  ["factorial_basis", {"kind":"falling_to_power","modulus":"1","a":["618"]}, "0"],
  ["factorial_basis", {"kind":"power_to_falling","modulus":"1000000","a":["-909","91"]}, "999091 91"],
  ["factorial_basis", {"kind":"power_to_rising","modulus":"1","a":[]}, ""],
  ["factorial_basis", {"kind":"power_to_rising","modulus":"9223372036854775807","a":["-918","-99","316","-11"]}, "9223372036854774889 9223372036854775381 349 9223372036854775796"],
  ["factorial_basis", {"kind":"power_to_falling","modulus":"1","a":["-217","-752","-11","-586","-378","830"]}, "0 0 0 0 0 0"],
  ["factorial_basis", {"kind":"rising_to_power","modulus":"97","a":["240","813"]}, "46 37"],
  ["binomial_prefix_sum", {"bound":6,"modulus":"97","ops":[["sum",7,9,1],["prefix",11,10],["sum",1,10,1],["prefix",9,1]]}, "EXC out_of_range"],
  ["binomial_prefix_sum", {"bound":2,"modulus":"0","ops":[]}, "EXC invalid_argument"],
  ["binomial_prefix_sum", {"bound":10,"modulus":"998244353","ops":[["prefix",9,8]]}, "511"],
  ["binomial_prefix_sum", {"bound":7,"modulus":"2","ops":[["sum",8,14,1],["sum",10,15,7],["prefix",6,4]]}, "0 0 1"],
  ["binomial_prefix_sum", {"bound":5,"modulus":"97","ops":[["sum",0,1,0]]}, "0"],
  ["binomial_prefix_sum", {"bound":6,"modulus":"1000000007","ops":[]}, ""],
  ["binomial_prefix_sum", {"bound":9,"modulus":"4611686018427387904","ops":[["sum",1,9,9],["sum",13,13,13]]}, "0 0"],
  ["binomial_prefix_sum", {"bound":9,"modulus":"1000000","ops":[["sum",6,0,4]]}, "42"],
  ["lagrange_inversion", {"n":1,"phi":[3,-3],"f":[-1,1,2,5,-5]}, "3"],
  ["lagrange_inversion", {"n":5,"phi":[0],"f":[0,-1,4,-3,2,2]}, "0"],
  ["lagrange_inversion", {"n":8,"phi":[3,-5,4,4],"f":[0,-5,5]}, "32720070"],
  ["lagrange_inversion", {"n":1,"phi":[5,-3,1,4,2],"f":[-3,-1,0]}, "998244348"],
  ["lagrange_inversion", {"n":7,"phi":[3,-5,0,4],"f":[0,1,-5,4,-4,-1]}, "752088"],
  ["lagrange_inversion", {"n":1,"phi":[-3,-1,5],"f":[0,-5,-4,2,-5]}, "15"],
  ["shift_sample_points", {"samples":[-162],"first":5,"count":1}, "998244191"],
  ["shift_sample_points", {"samples":[],"first":-3,"count":3}, "0 0 0"],
  ["shift_sample_points", {"samples":[382,193,-896,-671,-245],"first":6,"count":1}, "998224476"],
  ["shift_sample_points", {"samples":[-225,-512,-927,270],"first":6,"count":0}, ""],
  ["shift_sample_points", {"samples":[-962,-175,491,-749,-951],"first":-1,"count":1}, "4644"],
  ["shift_sample_points", {"samples":[99,704,-776,514,-828],"first":1,"count":1}, "704"],
  ["combinatorial_transforms", {"kind":"euler_inverse","a":[-10,3,-8,1,9,3,-1,10]}, "EXC invalid_argument"],
  ["combinatorial_transforms", {"kind":"euler_inverse","a":[1,-5,-10,-3,2,-7]}, "0 998244348 998244333 998244260 998243895 998241877"],
  ["combinatorial_transforms", {"kind":"lah_inverse","a":[-1,1,-10,-2,-7,-1]}, "998244352 1 998244341 64 998243986 2419"],
  ["combinatorial_transforms", {"kind":"euler_inverse","a":[1,6,9,-10]}, "0 6 998244341 6"],
  ["combinatorial_transforms", {"kind":"euler","a":[0,10,8,9,7,8]}, "1 10 63 309 1288 4767"],
  ["combinatorial_transforms", {"kind":"euler","a":[0,1,1,1,-3]}, "1 1 2 3 1"],
  ["combinatorial_transforms", {"kind":"lah","a":[-6,-9,6,9,-3,2,7,9]}, "998244347 998244344 998244341 998244344 105 1382 14287 147723"],
  ["prime_power_binomial", {"modulus":"998244353","n":"47","k":"20"}, "EXC length_error"],
  ["prime_power_binomial", {"modulus":"0","n":"57","k":"18"}, "EXC invalid_argument"],
  ["prime_power_binomial", {"modulus":"6","n":"10","k":"100"}, "0"],
  ["prime_power_binomial", {"modulus":"27","n":"123456789","k":"5"}, "9"],
  ["prime_power_binomial", {"modulus":"36","n":"28","k":"12"}, "27"],
  ["prime_power_binomial", {"modulus":"999983","n":"100","k":"30"}, "230119"],
  ["prime_power_binomial", {"modulus":"614889782588491410","n":"53","k":"5"}, "2869685"],
  ["prime_power_binomial", {"modulus":"2","n":"9223372036854775807","k":"5"}, "1"],
  ["large_factorial", {"n":"1473","p":2000000011}, "EXC invalid_argument"],
  ["large_factorial", {"n":"505","p":1009}, "270"],
  ["large_factorial", {"n":"0","p":11}, "1"],
  ["large_factorial", {"n":"1008","p":1009}, "1008"],
  ["large_factorial", {"n":"1277","p":3}, "0"],
  ["large_factorial", {"n":"552","p":999983}, "196626"],
  ["large_factorial", {"n":"999982","p":999983}, "999982"],
  ["q_binomial", {"p":1,"q":"1","n":"17","k":"69"}, "EXC invalid_argument"],
  ["q_binomial", {"p":2000003,"q":"2","n":"5","k":"56"}, "EXC length_error"],
  ["q_binomial", {"p":5,"q":"10","n":"22","k":"8"}, "1 1 0"],
  ["q_binomial", {"p":17,"q":"-1000000007","n":"1000000000000","k":"8"}, "0 0 16"],
  ["q_binomial", {"p":17,"q":"2","n":"17","k":"1000000000000"}, "0 0 8"],
  ["q_binomial", {"p":11,"q":"10","n":"20","k":"100"}, "0 0 2"],
  ["q_binomial", {"p":1009,"q":"3","n":"54","k":"35"}, "414 487 168"],
  ["q_binomial", {"p":3,"q":"4","n":"64","k":"48"}, "0 0 3"],
  ["stirling_small_prime", {"p":-3,"n":"1000000000000","k":"126"}, "EXC invalid_argument"],
  ["stirling_small_prime", {"p":1423,"n":"107","k":"999999999999999999"}, "EXC length_error"],
  ["stirling_small_prime", {"p":1409,"n":"87","k":"13"}, "56 56 1029"],
  ["stirling_small_prime", {"p":5,"n":"69","k":"36"}, "2 3 0"],
  ["stirling_small_prime", {"p":1409,"n":"0","k":"118"}, "0 0 0"],
  ["stirling_small_prime", {"p":11,"n":"9223372036854775807","k":"101"}, "0 0 5"],
  ["stirling_small_prime", {"p":7,"n":"180","k":"5"}, "0 0 1"],
  ["stirling_small_prime", {"p":3,"n":"167","k":"166"}, "1 2 1"],
  ["unlabeled_trees", {"n":2001}, "EXC length_error"],
  ["unlabeled_trees", {"n":9}, "0 1 1 2 4 9 20 48 115 286 | 0 1 1 1 2 3 6 11 23 47"],
  ["unlabeled_trees", {"n":14}, "0 1 1 2 4 9 20 48 115 286 719 1842 4766 12486 32973 | 0 1 1 1 2 3 6 11 23 47 106 235 551 1301 3159"],
  ["unlabeled_trees", {"n":13}, "0 1 1 2 4 9 20 48 115 286 719 1842 4766 12486 | 0 1 1 1 2 3 6 11 23 47 106 235 551 1301"],
  ["unlabeled_trees", {"n":4}, "0 1 1 2 4 | 0 1 1 1 2"],
  ["unlabeled_trees", {"n":12}, "0 1 1 2 4 9 20 48 115 286 719 1842 4766 | 0 1 1 1 2 3 6 11 23 47 106 235 551"],
  ["unlabeled_trees", {"n":25}, "0 1 1 2 4 9 20 48 115 286 719 1842 4766 12486 32973 87811 235381 634847 1721159 4688676 12826228 35221832 97055181 268282855 743724984 2067174645 | 0 1 1 1 2 3 6 11 23 47 106 235 551 1301 3159 7741 19320 48629 123867 317955 823065 2144505 5623756 14828074 39299897 104636890"],
  ["young_tableaux", {"shape":[2,1,-1,1]}, "EXC invalid_argument"],
  ["young_tableaux", {"shape":[4]}, "1 | 1 1 1 1 | 1,2,3,4"],
  ["young_tableaux", {"shape":[3,3]}, "5 | 2 2 2 | 1,2,3/4,5,6 1,2,4/3,5,6 1,2,5/3,4,6 1,3,4/2,5,6 1,3,5/2,4,6"],
  ["young_tableaux", {"shape":[2,1,1,1]}, "4 | 4 1 | 1,2/3/4/5 1,3/2/4/5 1,4/2/3/5 1,5/2/3/4"],
  ["young_tableaux", {"shape":[]}, "1 |  | "],
  ["young_tableaux", {"shape":[3]}, "1 | 1 1 1 | 1,2,3"],
  ["young_tableaux", {"shape":[2,2,1]}, "5 | 3 2 | 1,2/3,4/5 1,2/3,5/4 1,3/2,4/5 1,3/2,5/4 1,4/2,5/3"],
  ["hook_length", {"shape":[3],"modulus":"0","alphabet":"1"}, "EXC invalid_argument"],
  ["hook_length", {"shape":[4],"modulus":"1000000007","alphabet":"5"}, "4 3 2 1 | 1 1 70"],
  ["hook_length", {"shape":[3,3],"modulus":"2","alphabet":"2"}, "4 3 2 / 3 2 1 | 5 1 1"],
  ["hook_length", {"shape":[2,1,1,1],"modulus":"1","alphabet":"3"}, "5 1 / 3 / 2 / 1 | 4 0 0"],
  ["hook_length", {"shape":[],"modulus":"7","alphabet":"2"}, " | 1 1 1"],
  ["hook_length", {"shape":[4],"modulus":"1","alphabet":"5"}, "4 3 2 1 | 1 0 70"],
  ["hook_length", {"shape":[3,3],"modulus":"7","alphabet":"3"}, "4 3 2 / 3 2 1 | 5 5 10"],
  ["rsk", {"word":["4","5","3","-9223372036854775808"]}, "-9223372036854775808 5 / 3 / 4 | 1 2 / 3 / 4 | 4 5 3 -9223372036854775808"],
  ["rsk", {"word":[]}, " |  | "],
  ["rsk", {"word":["-9223372036854775808","5"]}, "-9223372036854775808 5 | 1 2 | -9223372036854775808 5"],
  ["rsk", {"word":["-9223372036854775808","-9223372036854775808"]}, "-9223372036854775808 -9223372036854775808 | 1 2 | -9223372036854775808 -9223372036854775808"],
  ["rsk", {"word":["-9223372036854775808","2","3"]}, "-9223372036854775808 2 3 | 1 2 3 | -9223372036854775808 2 3"],
  ["rsk", {"word":["-9223372036854775808","0","0","5","-1","-9223372036854775808","3","-3","-9223372036854775808"]}, "-9223372036854775808 -9223372036854775808 -9223372036854775808 3 / -3 0 / -1 5 / 0 | 1 2 3 4 / 5 7 / 6 8 / 9 | -9223372036854775808 0 0 5 -1 -9223372036854775808 3 -3 -9223372036854775808"],
  ["bounded_monotone", {"lower":["0","7","0"],"upper":["1","11"],"strict":"1"}, "EXC invalid_argument"],
  ["bounded_monotone", {"lower":["0","0","5","-2","5"],"upper":["0","5","10","-3","8"],"strict":"1"}, "0"],
  ["bounded_monotone", {"lower":["-1","-1","2"],"upper":["2","5","7"],"strict":"0"}, "108"],
  ["bounded_monotone", {"lower":[],"upper":[],"strict":"1"}, "1"],
  ["bounded_monotone", {"lower":["5","5"],"upper":["7","6"],"strict":"0"}, "3"],
  ["bounded_monotone", {"lower":["7"],"upper":["11"],"strict":"0"}, "5"],
  ["bounded_monotone", {"lower":["4"],"upper":["5"],"strict":"1"}, "2"],
];
assert.equal(new Set(CPP.map(([id]) => id)).size, 32);
for (const [id, input, want] of CPP) assert.equal(raw(id, input), want, `${id} ${JSON.stringify(input)}`);

// ---- ページの例：すべて C++ と同じ値（最初の例は docs の使用例）------------------------------------------
global.CombinatoricsModel = Core; global.NTModular = NM; global.CombSequences = SQ; global.CombStructure = ST;
global.Figures = {LEGEND: {now: ["now", "いま見ている所"], changed: ["changed", "変わった所"]}};
let page; global.Viewer = {start: p => { page = p; }};
require(DIR + "app.js");
assert.equal(page.modes.length, 32);
const EXAMPLE_CPP = {
  factorial: ["120 808333339","1 -","6 -","0 0","2432902008176640000 2543070789258371004"],
  binomial: ["10","8","0","155117520"],
  permutation: ["60","720","2"],
  combination: ["10","1","11"],
  catalan: ["42","2","1","9694845"],
  multiset: ["15","0","1","8"],
  binomial_prefix_sum: ["16","154 256 256 0","2 0"],
  prime_power_binomial: ["0","584000","0","12"],
  large_factorial: ["782","373341033","1","0"],
  q_binomial: ["2 0 3","7 0 13","1 1 0","785 0 168"],
  inclusion: ["4","1","7","4"],
  derangements: ["1 0 1 2 9 44","1 0 1 2 9 44 265 1854 14833 133496 1334961 14684570 176214841 290792918 71100825 66512367 64197866 91363714 644546846 246389989 927799753","1 0 1 2 9 8 1 6 1 8 9"],
  burnside: ["4","6","438911752"],
  polya: ["0 0 0 1:2,0 3 0 0:1 | 4 15","0 0 0 0 1:2,0 0 2 0 0:1,0 4 0 0 0:1 | 24 -","0 0 0 1:2,0 1 1 0:3,0 3 0 0:1 | 10 -"],
  stirling: ["1 / 0 1 / 0 1 1 / 0 2 3 1 / 0 6 11 6 1 / 0 24 50 35 10 1","1 / 0 1 / 0 1 1 / 0 1 3 1 / 0 1 7 6 1 / 0 1 15 25 10 1","1 / 0 1 / 0 998244352 1 / 0 2 998244350 1 / 0 998244347 11 998244347 1 / 0 24 998244303 35 998244343 1 / 0 998244233 274 998244128 85 998244338 1","1 / 0 1 / 0 1 1 / 0 1 3 1 / 0 1 7 6 1 / 0 1 5 5 0 1 / 0 1 1 0 5 5 1 / 0 1 3 1 0 0 1 1 / 0 1 7 6 1 0 6 8 1"],
  bell: ["1 1 2 5 15 52","1","1 1 2 5 15 52 203 877 140 147 975 570 597 437 322 545"],
  partition_numbers: ["1 1 2 3 5 7 11 15 22 30 42","1 1 2 3 5 7 11 15 22 30 42 56 77 101 135 176 231 297 385 490 627 792 1002 1255 1575 1958 2436 3010 3718 4565 5604 6842 8349 10143 12310 14883 17977 21637 26015 31185 37338 44583 53174 63261 75175 89134 105558 124754 147273 173525 204226 239943 281589 329931 386155 451276 526823 614154 715220 831820 966467 1121505 1300156 1505499 1741630 2012558 2323520 2679689 3087735 3554345 4087968 4697205 5392783 6185689 7089500 8118264 9289091 10619863 12132164 13848650 15796476 18004327 20506255 23338469 26543660 30167357 34262962 38887673 44108109 49995925 56634173 64112359 72533807 82010177 92669720 104651419 118114304 133230930 150198136 169229875 190569292","0 0 0 0 0 0"],
  eulerian_numbers: ["1 / 1 0 / 1 1 0 / 1 4 1 0 / 1 11 11 1 0","1 / 1 0 / 1 1 0 / 1 4 1 0 / 1 11 11 1 0 / 1 26 66 26 1 0 / 1 57 302 302 57 1 0 / 1 120 1191 2416 1191 120 1 0 / 1 247 4293 15619 15619 4293 247 1 0 / 1 502 14608 88234 156190 88234 14608 502 1 0 / 1 1013 47840 455192 1310354 1310354 455192 47840 1013 1 0","1 / 1 0 / 1 1 0 / 1 4 1 0 / 1 11 11 1 0 / 1 26 66 26 1 0 / 1 57 2 2 57 1 0 / 1 20 91 16 91 20 1 0 / 1 47 93 19 19 93 47 1 0 / 1 2 8 34 90 34 8 2 1 0 / 1 13 40 92 54 54 92 40 13 1 0 / 1 36 37 88 14 48 14 88 37 36 1 0 / 1 83 71 85 74 86 86 74 85 71 83 1 0"],
  bernoulli_numbers: ["1 50 17","1 499122176 166374059 0 565671800 0 308980395 0 565671800 0 892369952 0 247549973","1 3 6 0 3 0"],
  narayana: ["20","1","0"],
  stirling_small_prime: ["0 0 1","6 6 1","1 1 0"],
  unlabeled_trees: ["0 1 1 2 4 9 20 48 115 | 0 1 1 1 2 3 6 11 23","0 1 1 2 4 9 20 48 115 286 719 1842 4766 12486 32973 87811 235381 634847 1721159 4688676 12826228 35221832 97055181 268282855 743724984 2067174645 5759636510 16083734329 45007066269 126186554308 354426847597 997171512998 2809934352700 7929819784355 22409533673568 63411730258053 179655930440464 509588049810620 1447023384581029 4113254119923150 11703780079612453 | 0 1 1 1 2 3 6 11 23 47 106 235 551 1301 3159 7741 19320 48629 123867 317955 823065 2144505 5623756 14828074 39299897 104636890 279793450 751065460 2023443032 5469566585 14830871802 40330829030 109972410221 300628862480 823779631721 2262366343746 6226306037178 17169677490714 47436313524262 131290543779126 363990257783343","0 | 0"],
  stirling_transform: ["1 1 2 5 15","1 1 1 1 1","3 11 3 0 2 11"],
  binomial_transform: ["1 3 8 20","1 2 3 4","7 4 8 6 2"],
  factorial_basis: ["0 1 1","0 1 998244350 1","0 2 998244350 1"],
  lagrange_inversion: ["14","14","7"],
  shift_sample_points: ["9 16 25","998244351 0 1 2","0 0 0"],
  combinatorial_transforms: ["0 1 3 13 73 501","1 1 2 3 5 7","0 1 1 1 1 1","0 1 1 1 1 1"],
  young_tableaux: ["5 | 2 2 1 | 1,2,3/4,5 1,2,4/3,5 1,2,5/3,4 1,3,4/2,5 1,3,5/2,4","16 | 3 2 1 | 1,2,3/4,5/6 1,2,3/4,6/5 1,2,4/3,5/6 1,2,4/3,6/5 1,2,5/3,4/6 1,2,6/3,4/5 1,2,5/3,6/4 1,2,6/3,5/4 1,3,4/2,5/6 1,3,4/2,6/5 1,3,5/2,4/6 1,3,6/2,4/5 1,3,5/2,6/4 1,3,6/2,5/4 1,4,5/2,6/3 1,4,6/2,5/3","1 | 4 | 1/2/3/4","1 |  | "],
  hook_length: ["4 3 1 / 2 1 | 5 1 15","7 6 5 4 / 6 5 4 3 / 5 4 3 2 / 4 3 2 1 | 24024 24024 70","4 3 / 3 2 / 2 1 | 5 5 0"],
  rsk: ["1 1 5 / 3 4 | 1 3 5 / 2 4 | 3 1 4 1 5","1 / 2 / 3 / 4 / 5 | 1 / 2 / 3 / 4 / 5 | 5 4 3 2 1","1 1 2 3 / 2 2 | 1 2 4 6 / 3 5 | 2 2 1 2 1 3"],
  bounded_monotone: ["45","15","0"],
};
for (const mode of page.modes) assert.deepEqual(mode.examples.map(ex => raw(mode.id, JSON.parse(JSON.stringify(ex.input)))), EXAMPLE_CPP[mode.id], mode.id);
assert.equal(Object.keys(EXAMPLE_CPP).length, 32);
// 基本の 7 件は、画面と同じ関数（app.js）を通しても同じ値で、手順の形もそろう（例と、例外にならない C++ の入力）
const pageMode = id => page.modes.find(m => m.id === id);
const viaPage = (id, input) => {
  const out = pageMode(id).run(JSON.parse(JSON.stringify(input)));
  checkSteps(id, out, 0);
  return id === "factorial" ? `${out.result.value} ${/^\d+$/.test(out.result.inverse) ? out.result.inverse : "-"}` : out.result.value;
};
for (const mode of page.modes) if (CORE_IDS.has(mode.id)) for (const ex of mode.examples) assert.equal(viaPage(mode.id, ex.input), raw(mode.id, ex.input), mode.id);
for (const [id, input, want] of CPP) if (CORE_IDS.has(id) && !want.startsWith("EXC")) assert.equal(viaPage(id, input), want, `${id} via page`);

// ---- 素朴な別実装との乱択比較 ---------------------------------------------------------------------
const P998 = 998244353n;
const nmod = (a, m) => ((a % m) + m) % m;
const pow = (a, e, m) => { let r = 1n % m; a = nmod(a, m); for (; e > 0n; e >>= 1n, a = a * a % m) if (e & 1n) r = r * a % m; return r; };
const inv = (a, p) => pow(a, p - 2n, p);
const MODS = [998244353n, 1000000007n, 12n, 1n, 2n, 97n, 1000000n];
const pickMod = () => MODS[random(MODS.length)];
const FACT = [1n]; for (let i = 1; i <= 300; i++) FACT.push(FACT[i - 1] * BigInt(i));
const C = (n, k) => (k < 0 || k > n ? 0n : FACT[n] / FACT[k] / FACT[n - k]);
function permutations(n) {
  const out = [], p = range(n);
  (function go(k) { if (k === n) { out.push(p.slice()); return; } for (let i = k; i < n; i++) { [p[k], p[i]] = [p[i], p[k]]; go(k + 1); [p[k], p[i]] = [p[i], p[k]]; } })(0);
  return out;
}
const cycleCount = p => { const seen = Array(p.length).fill(false); let c = 0; for (let i = 0; i < p.length; i++) if (!seen[i]) { c++; for (let j = i; !seen[j]; j = p[j]) seen[j] = true; } return c; };
function blockCounts(n) { // 集合分割ごとのブロック数（制限成長列を全列挙）
  const out = [];
  (function go(i, blocks) { if (i === n) { out.push(blocks); return; } for (let v = 0; v <= (i ? blocks : 0); v++) go(i + 1, Math.max(blocks, v + 1)); })(0, 0);
  return out;
}
const PERMS = range(8).map(permutations), BLOCKS = range(9).map(blockCounts);
const tally = (xs, size) => { const t = Array(size).fill(0n); for (const x of xs) t[x]++; return t; };
const FIRST = range(8).map(n => tally(PERMS[n].map(cycleCount), n + 1)), SECOND = range(9).map(n => tally(BLOCKS[n], n + 1));
const mods = (row, m) => row.map(x => S(nmod(x, m))).join(" ");
for (let t = 0; t < 60; t++) {
  const n = between(0, 7), m = pickMod(), kind = ["first", "signed", "second"][random(3)];
  const table = range(n + 1).map(i => (kind === "second" ? SECOND[i] : FIRST[i].map((x, k) => (kind === "signed" && (i - k) % 2 ? -x : x))));
  assert.equal(raw("stirling", {kind, n, k: between(0, n), modulus: S(m)}), table.map(r => mods(r, m)).join(" / "), `stirling ${kind} ${n} ${m}`);
}
for (let t = 0; t < 30; t++) {
  const n = between(0, 8), m = pickMod();
  assert.equal(raw("bell", {n, modulus: S(m)}), range(n + 1).map(i => S(BigInt(BLOCKS[i].length) % m)).join(" "), `bell ${n}`);
  const d = Math.min(n, 7);
  assert.equal(raw("derangements", {n: d, modulus: S(m)}), range(d + 1).map(i => S(BigInt(PERMS[i].filter(p => p.every((x, j) => x !== j)).length) % m)).join(" "), `derangements ${d}`);
  const e = Math.min(n, 7), ascents = p => p.filter((x, j) => j + 1 < p.length && x < p[j + 1]).length;
  const rowsA = range(e + 1).map(i => tally(PERMS[i].map(ascents), i + 1));
  assert.equal(raw("eulerian_numbers", {n: e, k: 0, modulus: S(m)}), rowsA.map(r => mods(r, m)).join(" / "), `eulerian ${e}`);
}
{ // 分割数：硬貨の DP（1〜n の各部分を何個使うか）
  const p = Array(101).fill(0n); p[0] = 1n;
  for (let part = 1; part <= 100; part++) for (let s = part; s <= 100; s++) p[s] += p[s - part];
  for (let t = 0; t < 30; t++) { const n = between(0, 100), m = pickMod(); assert.equal(raw("partition_numbers", {n, modulus: S(m)}), mods(p.slice(0, n + 1), m), `partitions ${n}`); }
}
{ // Narayana：括弧列を全列挙して山を数える
  for (let n = 0; n <= 8; n++) {
    const peaks = Array(n + 1).fill(0n);
    for (let mask = 0; mask < 1 << (2 * n); mask++) {
      let level = 0, ok = true, count = 0;
      for (let i = 0; i < 2 * n && ok; i++) { const up = (mask >> i) & 1; level += up ? 1 : -1; ok = level >= 0; if (up && i + 1 < 2 * n && !((mask >> (i + 1)) & 1)) count++; }
      if (ok && level === 0) peaks[count]++;
    }
    for (let k = 0; k <= n; k++) assert.equal(raw("narayana", {bound: n + between(0, 3), modulus: "998244353", n, k}), S(peaks[k]), `narayana ${n} ${k}`);
  }
}
{ // Bernoulli 数：有理数で B_m = −(1/(m+1)) Σ_{k<m} C(m+1, k) B_k
  const gcd = (a, b) => { a = a < 0n ? -a : a; while (b) [a, b] = [b, a % b]; return a; };
  const B = [[1n, 1n]];
  for (let m = 1; m <= 30; m++) {
    let num = 0n, den = 1n;
    for (let k = 0; k < m; k++) { const [a, b] = B[k], c = C(m + 1, k); num = num * b + c * a * den; den *= b; const g = gcd(num, den); num /= g; den /= g; }
    num = -num; den *= BigInt(m + 1); const g = gcd(num, den); B.push([num / g, den / g]);
  }
  for (let t = 0; t < 20; t++) {
    const p = [998244353n, 1000000007n, 101n, 37n][random(4)], n = between(0, Math.min(30, Number(p) - 2));
    assert.equal(raw("bernoulli_numbers", {n, modulus: S(p)}), B.slice(0, n + 1).map(([a, b]) => S(nmod(a, p) * inv(b, p) % p)).join(" "), `bernoulli ${n} ${p}`);
  }
}
// 群の作用を全列挙：首飾り（回転・裏返し）の固定点の数と、軌道の数（色の重みつき）
function action(n, dihedral) {
  const g = range(n).map(r => range(n).map(i => (i + r) % n));
  if (dihedral) for (let r = 0; r < n; r++) g.push(range(n).map(i => (r - i + n) % n));
  return g;
}
for (let t = 0; t < 24; t++) {
  const n = between(1, 6), colors = between(1, 3), group = action(n, random(2) === 1), all = [];
  for (let code = 0; code < colors ** n; code++) all.push(range(n).map(i => Math.floor(code / colors ** i) % colors));
  const key = c => c.join(""), apply = (p, c) => p.map(i => c[i]);
  const fixed = group.map(p => all.filter(c => key(apply(p, c)) === key(c)).length);
  const reps = all.filter(c => group.every(p => key(apply(p, c)) >= key(c)));
  assert.equal(raw("burnside", {fixed: fixed.map(S), modulus: "0"}), S(reps.length), `burnside ${n} ${colors}`);
  assert.equal(raw("burnside", {fixed: fixed.map(S), modulus: "998244353"}), S(reps.length), `burnside mod ${n} ${colors}`);
  const u = range(colors).map(() => BigInt(between(0, 5))), weights = range(n + 1).map(i => S(u.reduce((s, x) => s + x ** BigInt(i), 0n)));
  const weighted = reps.reduce((s, c) => s + c.reduce((a, x) => a * u[x], 1n), 0n) % P998;
  assert.equal(raw("polya", {group: group.map(p => p.join(" ")), colors: S(colors), weights, modulus: "998244353"}).split(" | ")[1], `${reps.length} ${weighted}`, `polya ${n} ${colors}`);
}
// 数列の変換：定義どおりの和と、変換して逆変換すると元に戻ること
const seq = (len, lo = -1000, hi = 1000) => range(len).map(() => S(between(lo, hi)));
for (let t = 0; t < 40; t++) {
  const len = between(0, 8), a = seq(len), m = pickMod(), A = a.map(BigInt);
  const st = range(len).map(n => S(nmod(range(n + 1).reduce((s, k) => s + SECOND[n][k] * A[k], 0n), m))).join(" ");
  assert.equal(raw("stirling_transform", {a, direction: "forward", modulus: S(m)}), st, `stirling transform ${a}`);
  const bt = range(len).map(n => S(nmod(range(n + 1).reduce((s, k) => s + C(n, k) * A[k], 0n), m))).join(" ");
  assert.equal(raw("binomial_transform", {a, direction: "forward", modulus: S(m)}), bt, `binomial transform ${a}`);
  const back = (id, b) => raw(id, {a: b ? b.split(" ") : [], direction: "inverse", modulus: S(m)});
  assert.equal(back("stirling_transform", st), mods(A, m), "stirling inverse");
  assert.equal(back("binomial_transform", bt), mods(A, m), "binomial inverse");
  // 基底の変換は、x = 0..len の値が等しい（冪の多項式と階乗冪の多項式）
  for (const rising of [false, true]) {
    const name = rising ? "rising" : "falling", fall = (x, j) => range(j).reduce((s, i) => s * (rising ? x + BigInt(i) : x - BigInt(i)), 1n);
    const b = raw("factorial_basis", {kind: `power_to_${name}`, a, modulus: S(m)}), B2 = b ? b.split(" ").map(BigInt) : [];
    for (let x = 0n; x <= BigInt(len); x++) assert.equal(nmod(B2.reduce((s, c, j) => s + c * fall(x, j), 0n), m), nmod(A.reduce((s, c, k) => s + c * x ** BigInt(k), 0n), m), `basis ${name} ${a}`);
    assert.equal(raw("factorial_basis", {kind: `${name}_to_power`, a: b ? b.split(" ") : [], modulus: S(m)}), mods(A, m), `basis back ${name}`);
  }
  const ops = range(between(0, 8)).map(() => (random(2) ? ["prefix", between(0, 12), between(0, 15)] : ["sum", between(0, 12), between(0, 15), between(0, 15)]));
  const bound = between(0, 14), want = ops.some(o => o[1] > bound && (o[0] === "prefix" || (o[2] < o[3] && o[3] > 0))) ? null
    : ops.map(([name, n, x, y]) => S(nmod(range(n + 1).filter(j => (name === "prefix" ? j <= x : j >= x && j < y)).reduce((s, j) => s + C(n, j), 0n), m))).join(" ");
  const got = raw("binomial_prefix_sum", {bound, modulus: S(m), ops});
  if (want === null) assert.equal(got, "EXC out_of_range", `prefix sum ${bound} ${JSON.stringify(ops)}`);
  else assert.equal(got, want, `prefix sum ${bound} ${JSON.stringify(ops)}`);
}
{ // Lagrange 反転：g = x·φ(g) を n 回の代入で作り、F(g) の x^n の係数を読む（法 998244353）
  const mul = (a, b, n) => { const c = Array(n).fill(0n); a.forEach((x, i) => b.forEach((y, j) => { if (i + j < n) c[i + j] = (c[i + j] + x * y) % P998; })); return c; };
  const compose = (f, g, n) => { let out = Array(n).fill(0n), power = [1n, ...Array(n - 1).fill(0n)]; for (const c of f) { out = out.map((x, i) => (x + c * power[i]) % P998); power = mul(power, g, n); } return out; };
  for (let t = 0; t < 30; t++) {
    const n = between(0, 8), phi = range(between(0, 4)).map(() => between(-3, 3)), f = range(between(0, 4)).map(() => between(-3, 3));
    let g = Array(n + 1).fill(0n);
    for (let i = 0; i <= n; i++) g = [0n, ...compose(phi.map(x => nmod(BigInt(x), P998)), g, n + 1)].slice(0, n + 1);
    const want = compose(f.map(x => nmod(BigInt(x), P998)), g, n + 1)[n];
    assert.equal(raw("lagrange_inversion", {n, phi: phi.map(S), f: f.map(S)}), S(want), `lagrange ${n} ${phi} ${f}`);
  }
}
for (let t = 0; t < 30; t++) { // 標本点のずらし：Newton の前進差分 f(x) = Σ Δ^k f(0)·C(x, k)
  const ys = range(between(0, 6)).map(() => BigInt(between(-50, 50))), first = BigInt(between(-20, 20)) * (random(3) ? 1n : 99824435n), count = between(0, 6);
  const diffs = []; let cur = ys.slice(); while (cur.length) { diffs.push(cur[0]); cur = cur.slice(1).map((y, i) => y - cur[i]); }
  const at = x => diffs.reduce((s, d, k) => (s + nmod(d, P998) * (range(k).reduce((a, i) => a * nmod(x - BigInt(i), P998) % P998, 1n) * inv(FACT[k] % P998, P998) % P998)) % P998, 0n);
  assert.equal(raw("shift_sample_points", {samples: ys.map(S), first: S(first), count}), range(count).map(i => S(at(first + BigInt(i)))).join(" "), `shift ${ys} ${first}`);
}
for (let t = 0; t < 30; t++) { // Lah・Euler 変換：定義どおり（Lah 数と、(1 − x^k)^(−a) の一般の二項展開）
  const n = between(1, 8), a = range(n).map(() => between(-5, 5)), A = a.map(x => nmod(BigInt(x), P998));
  const L = (i, j) => (i === 0 && j === 0 ? 1n : i === 0 || j === 0 ? 0n : C(i - 1, j - 1) * FACT[i] / FACT[j]);
  for (const inverse of [false, true]) assert.equal(raw("combinatorial_transforms", {kind: inverse ? "lah_inverse" : "lah", a: a.map(S)}),
    range(n).map(i => S(nmod(range(i + 1).reduce((s, j) => s + (inverse && (i - j) % 2 ? -1n : 1n) * L(i, j) * A[j], 0n), P998))).join(" "), `lah ${a}`);
  const e = [0, ...a.slice(1)], E = e.map(x => nmod(BigInt(x), P998));
  let prod = [1n, ...Array(n - 1).fill(0n)];
  for (let k = 1; k < n; k++) {
    const series = Array(n).fill(0n); let c = 1n; // Σ_j C(a + j − 1, j) x^(kj)
    for (let j = 0; k * j < n; j++) { series[k * j] = c; c = c * ((E[k] + BigInt(j)) % P998) % P998 * inv(BigInt(j + 1), P998) % P998; }
    const next = Array(n).fill(0n); prod.forEach((x, i) => series.forEach((y, j) => { if (i + j < n) next[i + j] = (next[i + j] + x * y) % P998; })); prod = next;
  }
  const euler = raw("combinatorial_transforms", {kind: "euler", a: e.map(S)});
  assert.equal(euler, prod.map(S).join(" "), `euler ${e}`);
  assert.equal(raw("combinatorial_transforms", {kind: "euler_inverse", a: euler.split(" ")}), E.map(S).join(" "), `euler inverse ${e}`);
}
// 素数・素冪の法
for (let t = 0; t < 40; t++) {
  const m = BigInt([between(1, 100), between(1, 1e6), 72, 1000000, 9973 * 4, 2 ** 20][random(6)]), n = between(0, 150), k = between(0, 160);
  assert.equal(raw("prime_power_binomial", {modulus: S(m), n: S(n), k: S(k)}), S(C(n, k) % m), `ppb ${m} ${n} ${k}`);
}
const PRIMES = [2, 3, 5, 7, 11, 13, 97, 1009, 10007, 998244353, 1000000007, 1999999973];
for (let t = 0; t < 30; t++) {
  const p = BigInt(PRIMES[random(PRIMES.length)]), n = random(2) ? BigInt(between(0, 3000)) : p - 1n - BigInt(between(0, 3000));
  if (n < 0n) continue;
  if (n < 3001n) { let f = 1n; for (let i = 2n; i <= n && f; i++) f = f * i % p; assert.equal(raw("large_factorial", {n: S(n), p: Number(p)}), S(f), `large factorial ${n} ${p}`); }
  else { // (p−1−m)! ≡ (−1)^(m+1) / m!（Wilson）を、m! の直接の積で確かめる
    const m = p - 1n - n; let g = 1n; for (let i = 2n; i <= m; i++) g = g * i % p;
    assert.equal(raw("large_factorial", {n: S(n), p: Number(p)}), S(nmod((m % 2n ? 1n : -1n) * inv(g, p), p)), `large factorial wilson ${n} ${p}`);
  }
}
for (let t = 0; t < 40; t++) { // q 二項係数：q-Pascal C_q(n, k) = C_q(n−1, k−1) + q^k·C_q(n−1, k)
  const p = BigInt([2, 3, 5, 7, 11, 13, 101][random(7)]), q = BigInt(between(-30, 30)), n = between(0, 40), k = between(0, 42), Q = nmod(q, p);
  const rows = [[1n]];
  for (let i = 1; i <= n; i++) rows.push(range(i + 1).map(j => ((j ? rows[i - 1][j - 1] : 0n) + (j < i ? pow(Q, BigInt(j), p) * rows[i - 1][j] : 0n)) % p));
  const value = k > n ? 0n : rows[n][k] % p;
  let fact = 1n % p; for (let i = 1; i <= n; i++) fact = fact * (range(i).reduce((s, j) => s + pow(Q, BigInt(j), p), 0n) % p) % p;
  let order = 0n; if (Q === 1n) order = p; else if (Q) { order = 1n; for (let x = Q; x !== 1n; x = x * Q % p) order++; }
  assert.equal(raw("q_binomial", {p: Number(p), q: S(q), n: S(n), k: S(k)}), `${value} ${Q ? fact : 1n} ${order}`, `q binomial ${p} ${q} ${n} ${k}`);
}
{ // 小さな素数を法とする Stirling 数：表と同じ値
  const first = [[1n]], second = [[1n]];
  for (let n = 1; n <= 60; n++) {
    first.push(range(n + 1).map(k => (k ? first[n - 1][k - 1] : 0n) + (k < n ? BigInt(n - 1) * first[n - 1][k] : 0n)));
    second.push(range(n + 1).map(k => (k ? second[n - 1][k - 1] : 0n) + (k < n ? BigInt(k) * second[n - 1][k] : 0n)));
  }
  for (let t = 0; t < 60; t++) {
    const p = BigInt([2, 3, 5, 7, 11, 13][random(6)]), n = between(0, 60), k = between(0, 62);
    const c = k > n ? 0n : first[n][k] % p, s = (n - k) % 2 && c ? p - c : c, s2 = k > n ? 0n : second[n][k] % p;
    assert.equal(raw("stirling_small_prime", {p: Number(p), n: S(n), k: S(k)}), `${c} ${s} ${s2}`, `stirling small prime ${p} ${n} ${k}`);
  }
}
{ // ラベルなし木：OEIS A000081（根付き）と A000055（根なし。C++ は 0 個の頂点を 0 とする）
  const rooted = "0 1 1 2 4 9 20 48 115 286 719 1842 4766 12486 32973 87811 235381 634847 1721159 4688676 12826228";
  const unrooted = "0 1 1 1 2 3 6 11 23 47 106 235 551 1301 3159 7741 19320 48629 123867 317955 823065";
  assert.equal(raw("unlabeled_trees", {n: 20}), `${rooted} | ${unrooted}`);
}
// Young 図形：標準盤と半標準盤を全列挙して数える。RSK は盤の性質と Schensted の定理を確かめる
const SHAPES = [[], [1], [2], [1, 1], [2, 1], [3], [2, 2], [3, 1], [2, 1, 1], [3, 2], [3, 1, 1], [2, 2, 1], [4, 2], [3, 3], [3, 2, 1], [2, 2, 2], [4, 1, 1, 1]];
const standard = shape => {
  const n = shape.reduce((a, b) => a + b, 0), out = [];
  for (const p of permutations(n)) {
    let at = 0; const t = shape.map(len => p.slice(at, (at += len)).map(x => x + 1));
    if (t.every((row, r) => row.every((x, c) => (!c || row[c - 1] < x) && (!r || t[r - 1][c] < x)))) out.push(t.map(row => row.join(",")).join("/"));
  }
  return out;
};
for (const shape of SHAPES) {
  const want = standard(shape), got = raw("young_tableaux", {shape: shape.map(S)}).split(" | ");
  assert.equal(got[0], S(want.length), `young count ${shape}`);
  assert.deepEqual(got[2].split(" ").filter(Boolean).sort(), want.filter(Boolean).sort(), `young list ${shape}`);
  for (const N of [0, 1, 2, 3]) {
    let semi = 0; const cells = shape.flatMap((len, r) => range(len).map(c => [r, c])), t = shape.map(len => Array(len).fill(0));
    (function go(i) { if (i === cells.length) { semi++; return; } const [r, c] = cells[i]; for (let v = 1; v <= N; v++) if ((!c || t[r][c - 1] <= v) && (!r || t[r - 1][c] < v)) { t[r][c] = v; go(i + 1); } })(0);
    const hook = raw("hook_length", {shape: shape.map(S), modulus: "7", alphabet: S(N)}).split(" | ")[1].split(" ");
    assert.deepEqual(hook, [S(want.length || 1), S((want.length || 1) % 7), S(semi)], `hook ${shape} ${N}`);
  }
}
for (let t = 0; t < 60; t++) {
  const word = range(between(0, 10)).map(() => between(-2, 3)), [P, Q, back] = raw("rsk", {word: word.map(S)}).split(" | ");
  const rowsOf = text => (text ? text.split(" / ").map(r => r.split(" ").map(Number)) : []), p = rowsOf(P), q = rowsOf(Q);
  assert.deepEqual(p.map(r => r.length), q.map(r => r.length), "rsk shape");
  assert.ok(p.every((row, r) => row.every((x, c) => (!c || row[c - 1] <= x) && (!r || p[r - 1][c] < x))), "P semistandard");
  assert.deepEqual(q.flat().sort((a, b) => a - b), range(word.length).map(i => i + 1), "Q labels");
  assert.ok(q.every((row, r) => row.every((x, c) => (!c || row[c - 1] < x) && (!r || q[r - 1][c] < x))), "Q standard");
  assert.equal(back, word.join(" "), "inverse rsk");
  const longest = less => { const best = word.map(() => 1); word.forEach((x, i) => { for (let j = 0; j < i; j++) if (less(word[j], x)) best[i] = Math.max(best[i], best[j] + 1); }); return Math.max(0, ...best); };
  assert.equal((p[0] || []).length, longest((a, b) => a <= b), "first row = longest nondecreasing");
  assert.equal(p.length, longest((a, b) => a > b), "rows = longest decreasing");
}
for (let t = 0; t < 60; t++) { // 境界つき単調列：全列挙
  const n = between(0, 5), strict = random(2), lo = range(n).map(() => between(-3, 4)), hi = lo.map(x => x + between(-1, 4));
  let count = 0;
  (function go(i, prev) { if (i === n) { count++; return; } for (let x = lo[i]; x <= hi[i]; x++) if (i === 0 || (strict ? x > prev : x >= prev)) go(i + 1, x); })(0, 0);
  assert.equal(raw("bounded_monotone", {lower: lo.map(S), upper: hi.map(S), strict: S(strict)}), S(count), `monotone ${lo} ${hi} ${strict}`);
}

// ---- 旧ページのテストが確かめていた入力（C++ の出力）----------------------------------------------------
// math_a のブラウザのテスト：Montmort 数 mod 1000
assert.equal(raw("derangements", {n: 5, modulus: "1000"}), "1 0 1 2 9 44");
// b_12_15 のブラウザのテスト：N(4, 2) = C(4,2)·C(4,1)/4 = 6
assert.equal(raw("narayana", {bound: 4, modulus: "101", n: 4, k: 2}), "6");
// number_theory_extensions のブラウザのテスト：C(10, 3) mod 72
assert.equal(raw("prime_power_binomial", {modulus: "72", n: "10", k: "3"}), "48");
// combinatorics_extensions のブラウザのテストの変更入力
assert.equal(raw("q_binomial", {p: 3, q: "0", n: "6", k: "2"}), "1 1 0");
assert.equal(raw("bounded_monotone", {lower: ["0", "0"], upper: ["2", "2"], strict: "1"}), "3");
assert.equal(raw("stirling_small_prime", {p: 5, n: "6", k: "2"}), "4 4 1");
assert.equal(raw("unlabeled_trees", {n: 3}), "0 1 1 2 | 0 1 1 1");
assert.equal(raw("rsk", {word: ["3", "2", "1"]}), "1 / 2 / 3 | 1 / 2 / 3 | 3 2 1");
assert.equal(raw("young_tableaux", {shape: ["2", "1"]}), "2 | 2 1 | 1,2/3 1,3/2");
assert.equal(raw("hook_length", {shape: ["2", "1"], modulus: "2", alphabet: "2"}), "3 1 / 1 | 2 0 2");
assert.equal(raw("combinatorial_transforms", {kind: "lah", a: ["0", "1", "0"]}), "0 1 2");
assert.equal(raw("combinatorial_transforms", {kind: "euler", a: ["0", "1", "0"]}), "1 1 1");
assert.equal(raw("combinatorial_transforms", {kind: "euler_inverse", a: ["1", "1", "1"]}), "0 1 0");

// ---- 入力の誤り（C++ が例外を投げる入力と、図の大きさの上限）-------------------------------------------
const ERRORS = [
  ["stirling", {kind: "first", n: 21, k: 0, modulus: "7"}, /20 まで/],
  ["stirling", {kind: "third", n: 3, k: 0, modulus: "7"}, /first \/ signed \/ second/],
  ["stirling", {kind: "second", n: 3, k: 0, modulus: "0"}, /invalid_argument/],
  ["stirling", {kind: "second", n: 3, k: 4, modulus: "7"}, /k ?は 0〜3/],
  ["bell", {n: 41, modulus: "7"}, /40 まで/],
  ["bell", {n: -1, modulus: "7"}, /invalid_argument/],
  ["partition_numbers", {n: 101, modulus: "7"}, /100 まで/],
  ["derangements", {n: 61, modulus: "7"}, /60 まで/],
  ["burnside", {fixed: [], modulus: "0"}, /invalid_argument/],
  ["burnside", {fixed: ["1", "2"], modulus: "0"}, /domain_error/],
  ["burnside", {fixed: ["18446744073709551615", "1"], modulus: "0"}, /overflow_error/],
  ["burnside", {fixed: ["1", "1", "1"], modulus: "3"}, /domain_error/],
  ["burnside", {fixed: ["9223372036854775808"], modulus: "5"}, /invalid_argument/],
  ["burnside", {fixed: ["1"], modulus: "-1"}, /invalid_argument/],
  ["burnside", {fixed: Array(25).fill("1"), modulus: "0"}, /1〜24 個|0〜24 個/],
  ["polya", {group: [], colors: "2", weights: [], modulus: "7"}, /invalid_argument/],
  ["polya", {group: [["0", "0"]], colors: "2", weights: [], modulus: "7"}, /invalid_argument/],
  ["polya", {group: [["0", "1"], "0"], colors: "2", weights: [], modulus: "7"}, /invalid_argument/],
  ["polya", {group: [["0", "1"]], colors: "-1", weights: [], modulus: "7"}, /invalid_argument/],
  ["polya", {group: [["0", "1"], ["1", "0"]], colors: "2", weights: [], modulus: "2"}, /domain_error/],
  ["polya", {group: [["0", "1"]], colors: "2", weights: ["1", "2"], modulus: "7"}, /invalid_argument/],
  ["polya", {group: Array(25).fill("0"), colors: "2", weights: [], modulus: "7"}, /24 個/],
  ["eulerian_numbers", {n: 21, k: 0, modulus: "7"}, /20 まで/],
  ["bernoulli_numbers", {n: 6, modulus: "7"}, /domain_error/],
  ["bernoulli_numbers", {n: 31, modulus: "7"}, /30 まで/],
  ["narayana", {bound: 3, modulus: "998244353", n: 5, k: 2}, /out_of_range/],
  ["narayana", {bound: 7, modulus: "7", n: 1, k: 1}, /domain_error/],
  ["stirling_transform", {a: Array(17).fill("1"), direction: "forward", modulus: "7"}, /16 項/],
  ["binomial_transform", {a: ["1"], direction: "forward", modulus: "0"}, /invalid_argument/],
  ["factorial_basis", {kind: "power_to_x", a: ["1"], modulus: "7"}, /power_to_falling/],
  ["binomial_prefix_sum", {bound: 3, modulus: "7", ops: [["prefix", 4, 1]]}, /out_of_range/],
  ["binomial_prefix_sum", {bound: 31, modulus: "7", ops: []}, /30 まで/],
  ["binomial_prefix_sum", {bound: -1, modulus: "7", ops: []}, /invalid_argument/],
  ["binomial_prefix_sum", {bound: 3, modulus: "7", ops: [["choose", 1, 1]]}, /名前が分かりません/],
  ["lagrange_inversion", {n: 31, phi: [], f: []}, /0〜30/],
  ["shift_sample_points", {samples: Array(17).fill("1"), first: "0", count: 1}, /16 項/],
  ["shift_sample_points", {samples: ["1"], first: "0", count: 17}, /0〜16/],
  ["combinatorial_transforms", {kind: "euler", a: ["1"]}, /invalid_argument/],
  ["combinatorial_transforms", {kind: "euler_inverse", a: ["0"]}, /invalid_argument/],
  ["combinatorial_transforms", {kind: "lah", a: Array(21).fill("1")}, /20 項/],
  ["prime_power_binomial", {modulus: "0", n: "1", k: "1"}, /invalid_argument/],
  ["prime_power_binomial", {modulus: "2000003", n: "1", k: "1"}, /length_error/],
  ["prime_power_binomial", {modulus: "18446744073709551616", n: "1", k: "1"}, /2\^64 − 1/],
  ["large_factorial", {n: "5", p: 4}, /invalid_argument/],
  ["large_factorial", {n: "5", p: 2000000011}, /invalid_argument/],
  ["large_factorial", {n: "3000000", p: 1000000007}, /10\^6/],
  ["q_binomial", {p: 4, q: "2", n: "1", k: "1"}, /invalid_argument/],
  ["q_binomial", {p: 2000003, q: "2", n: "1", k: "1"}, /length_error/],
  ["stirling_small_prime", {p: 1423, n: "1", k: "1"}, /length_error/],
  ["stirling_small_prime", {p: 9, n: "1", k: "1"}, /invalid_argument/],
  ["unlabeled_trees", {n: 2001}, /length_error/],
  ["unlabeled_trees", {n: 41}, /40 まで/],
  ["young_tableaux", {shape: ["2", "3"]}, /invalid_argument/],
  ["young_tableaux", {shape: ["0"]}, /invalid_argument/],
  ["young_tableaux", {shape: ["11"]}, /10 個/],
  ["young_tableaux", {shape: ["1000001"]}, /length_error/],
  ["hook_length", {shape: ["3"], modulus: "0", alphabet: "2"}, /invalid_argument/],
  ["hook_length", {shape: ["61"], modulus: "7", alphabet: "2"}, /60 個/],
  ["rsk", {word: Array(17).fill("1")}, /0〜16 個/],
  ["bounded_monotone", {lower: ["0"], upper: [], strict: "0"}, /invalid_argument/],
  ["bounded_monotone", {lower: ["0"], upper: ["1000000"], strict: "0"}, /length_error/],
  ["bounded_monotone", {lower: ["0"], upper: ["50"], strict: "0"}, /40/],
];
for (const [id, input, pattern] of ERRORS) assert.throws(() => model(id).run(id, input), pattern, id);
for (const m of [SQ, ST]) assert.throws(() => m.run("unknown_mode", {}), /未対応の図解/);
assert.equal(new Set(ERRORS.map(([id]) => id)).size, 25);

// ---- 手順の記録はそれぞれ別の値（後の手順を作るときに前の手順を書き換えない）-------------------------
function objects(x, out = new Set()) { if (x && typeof x === "object" && !out.has(x)) { out.add(x); for (const v of Object.values(x)) objects(v, out); } return out; }
for (const mode of page.modes) {
  const input = JSON.parse(JSON.stringify(mode.examples[0].input)), out = mode.run(input), first = JSON.stringify(out.steps);
  for (let i = 1; i < out.steps.length; i++) { const a = objects(out.steps[i - 1]); for (const o of objects(out.steps[i])) assert.ok(!a.has(o), `${mode.id}: step ${i} shares an object with step ${i - 1}`); }
  assert.equal(JSON.stringify(mode.run(input).steps), first, `${mode.id}: running twice gives the same steps`);
}

console.log(`combinatorics variants model: ${CPP.length} C++ fixtures, ${Object.values(EXAMPLE_CPP).flat().length} examples, ${runs} runs, ${steps} steps; ok`);
