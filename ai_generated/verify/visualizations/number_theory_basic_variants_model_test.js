"use strict";
// 基本数論（number_theory_basic）の新しいページの 34 件を確かめる。
// ・modular_model.js の 13 件と arithmetic_model.js の 13 件の出力を、作業中に C++（number_theory_basic/*.hpp ほか）で出した値（下の CPP）と比べる。
//   作業中は同じ比較を 34 件 × 81〜750 件（計 15,681 件、例外 716 件を含む）の乱択入力で行い、すべて一致した。
// ・ページの例（各モードの最初の例は docs の使用例）がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP）。
// ・26 件を、素朴な別実装（全探索・Pascal の三角形・直接の総和・x の全列挙など）と乱択で比べる。
// ・旧ページ（number_theory_extensions・b_12_15・math_a）のテストが確かめていた入力、入力の誤り、手順の独立性を確かめる。
// model.js の 8 件（GCD・累乗・篩など）の素朴な別実装との比較は number_theory_basic_model_test.js にある。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/number_theory_basic/";
const Core = require(DIR + "model.js"), NM = require(DIR + "modular_model.js"), NA = require(DIR + "arithmetic_model.js");
let seed = 20261206;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const between = (lo, hi) => lo + random(hi - lo + 1);
const range = n => Array.from({length: n}, (_, i) => i);
const S = x => String(x);
const model = id => (NM.MODES.includes(id) ? NM : NA);

// ---- 手順の形：最初の操作は −1、操作の列を持つモードは操作の番号。表の行は列の数とそろい、強調は範囲内 ----------
let runs = 0, steps = 0;
function check(id, input) {
  const copy = JSON.stringify(input), out = model(id).run(id, input);
  assert.equal(JSON.stringify(input), copy, `${id}: input must not change`);
  assert.ok(out.steps.length, `${id}: steps`);
  const ops = (input.ops || []).length;
  for (const step of out.steps) {
    assert.ok(Number.isInteger(step.op) && step.op >= -1 && step.op < Math.max(1, ops), `${id}: step op ${step.op}`);
    assert.equal(typeof step.title, "string");
    assert.equal(typeof step.detail, "string");
    assert.ok(!/undefined|NaN|Infinity|\[object/.test(step.title + step.detail), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(step.state && typeof step.state === "object", `${id}: state`);
    assert.ok(Array.isArray(step.panels) && step.panels.length, `${id}: panels`);
    for (const panel of step.panels) {
      const hot = panel.hot || [];
      if (panel.strip) {
        for (const key of ["labels", "states"]) if (panel[key]) assert.equal(panel[key].length, panel.strip.length, `${id}: strip ${key}`);
        for (const i of hot) assert.ok(i >= 0 && i < panel.strip.length, `${id}: strip hot ${i}`);
      } else if (panel.grid) {
        const width = panel.grid[0] ? panel.grid[0].length : 0;
        for (const row of panel.grid) assert.equal(row.length, width, `${id}: grid row width`);
        if (panel.rowLabels) assert.equal(panel.rowLabels.length, panel.grid.length, `${id}: grid row labels`);
        if (panel.colLabels) assert.equal(panel.colLabels.length, width, `${id}: grid column labels`);
        for (const [r, c] of hot) assert.ok(r >= 0 && r < panel.grid.length && c >= 0 && c < width, `${id}: grid hot ${r},${c}`);
      } else {
        assert.ok(Array.isArray(panel.columns) && Array.isArray(panel.rows), `${id}: panel kind`);
        for (const row of panel.rows) assert.equal(row.length, panel.columns.length, `${id}: table row width (${panel.title})`);
        for (const i of hot) assert.ok(i >= 0 && i < panel.rows.length, `${id}: table hot ${i}`);
      }
    }
  }
  JSON.stringify(out.steps); JSON.stringify(out.result); // BigInt を残さない（画面へそのまま渡す）
  runs++; steps += out.steps.length;
  return out;
}
// C++ ドライバと同じ 1 行の文字列。C++ が例外を投げる入力は "EXC 種類"
function raw(id, input) {
  try { return check(id, input).raw; } catch (e) {
    const m = /C\+\+ は (\w+) を投げます/.exec(e.message);
    if (m) return `EXC ${m[1]}`;
    throw e;
  }
}
function coreRaw(id, input) {
  const {frames} = Core.run({mode: id, ...input}), end = frames[frames.length - 1];
  if (id === "gcd") return `${end.r0} ${end.lcm === null ? "nullopt" : end.lcm}`;
  if (id === "extended") return `${end.r0} ${end.x0} ${end.y0}`;
  if (id === "pow") return end.result;
  if (id === "inverse") return end.result === "なし" ? "nullopt" : end.result;
  if (id === "sieve") return end.primes.join(" ");
  if (id === "spf") { const t = end.table.join(" "); return input.query > 0 ? `${t} | ${end.factors.map(([p, e]) => `${p}^${e}`).join(" ")}` : t; }
  if (id === "factor") return end.result === "1" ? "" : end.result.replace(/ × /g, " ");
  return end.divisors.join(" ");
}
const CORE_IDS = new Set(Core.MODES);

// ---- C++ の出力（作業中の乱択比較から、モードごとに例外・nullopt・大きな値を含む 7 件、基本の 8 件は 4 件）--------
const CPP = [
  ["linear_congruence", {a: "47", b: "-31", modulus: "0"}, "EXC invalid_argument"],
  ["linear_congruence", {a: "-4470690672714466753", b: "7699117675034899069", modulus: "2665601597892150540"}, "nullopt"],
  ["linear_congruence", {a: "-7", b: "-16", modulus: "15"}, "13 15 1"],
  ["linear_congruence", {a: "-39", b: "-17", modulus: "53"}, "48 53 1"],
  ["linear_congruence", {a: "9139915997211374985", b: "-5455510965632896177", modulus: "6642853836270707693"}, "5057803139868859607 6642853836270707693 1"],
  ["linear_congruence", {a: "8", b: "-32", modulus: "33"}, "29 33 1"],
  ["linear_congruence", {a: "-47", b: "26", modulus: "19"}, "14 19 1"],
  ["crt", {residues: ["-28", "-42", "21", "-42"], moduli: ["29", "1", "29", "24", "7"]}, "EXC invalid_argument"],
  ["crt", {residues: ["-13", "48", "35"], moduli: ["27778394291964705", "60404889804166049", "180950261579362305"]}, "EXC overflow_error"],
  ["crt", {residues: ["-37", "13", "29"], moduli: ["14", "28", "10"]}, "nullopt"],
  ["crt", {residues: ["27", "38"], moduli: ["28", "27"]}, "335 756"],
  ["crt", {residues: ["46"], moduli: ["351525882073391361"]}, "46 351525882073391361"],
  ["crt", {residues: ["8"], moduli: ["96914374582628097"]}, "8 96914374582628097"],
  ["crt", {residues: ["18", "-32", "-34"], moduli: ["11", "23", "25"]}, "5166 6325"],
  ["garner", {residues: ["-57", "-38", "17", "17"], moduli: ["41", "17", "17", "11"], target: "998244353"}, "EXC invalid_argument"],
  ["garner", {residues: ["-15", "-50"], moduli: ["13", "1000003"], target: "12"}, "10"],
  ["garner", {residues: ["-1", "-39", "-42"], moduli: ["5", "11", "4"], target: "12"}, "10"],
  ["garner", {residues: ["37", "57"], moduli: ["25", "3"], target: "1000000007"}, "12"],
  ["garner", {residues: ["-51", "55"], moduli: ["3", "29"], target: "1000000007"}, "84"],
  ["garner", {residues: ["-52", "-44"], moduli: ["11", "5"], target: "100"}, "36"],
  ["garner", {residues: ["21", "16", "-2", "35"], moduli: ["1000003", "7", "27", "5"], target: "998244353"}, "298000915"],
  ["batch_inversion", {values: ["23", "26", "24", "14"], modulus: "0"}, "EXC invalid_argument"],
  ["batch_inversion", {values: ["31", "42"], modulus: "31"}, "nullopt"],
  ["batch_inversion", {values: ["43", "25", "9", "41", "49"], modulus: "26"}, "23 25 3 7 17"],
  ["batch_inversion", {values: ["14698817384197522931"], modulus: "16745101387720356198"}, "13160620875355061813"],
  ["batch_inversion", {values: ["18", "34", "6", "24"], modulus: "23"}, "9 21 4 1"],
  ["batch_inversion", {values: ["43", "28", "32", "47", "35"], modulus: "19"}, "4 17 3 17 6"],
  ["batch_inversion", {values: ["46", "32", "26", "7"], modulus: "33"}, "28 32 14 19"],
  ["mod_tetration", {a: "1", height: "2", modulus: "-2"}, "EXC invalid_argument"],
  ["mod_tetration", {a: "7", height: "2", modulus: "1707"}, "769"],
  ["mod_tetration", {a: "7", height: "4", modulus: "1226"}, "675"],
  ["mod_tetration", {a: "8900470155894830292", height: "12078703803735746047", modulus: "350420446442"}, "189570523396"],
  ["mod_tetration", {a: "4", height: "4", modulus: "910102368937"}, "91549323105"],
  ["mod_tetration", {a: "6", height: "6", modulus: "672003508345"}, "156099944521"],
  ["mod_tetration", {a: "11422706990331633590", height: "1", modulus: "1378"}, "776"],
  ["integer_kth_root", {n: "45", k: "0"}, "EXC invalid_argument"],
  ["integer_kth_root", {n: "1065989076633371333", k: "4"}, "32132"],
  ["integer_kth_root", {n: "259501490248213", k: "2"}, "16109049"],
  ["integer_kth_root", {n: "29392394462755904", k: "6"}, "555"],
  ["integer_kth_root", {n: "1956078116062", k: "2"}, "1398598"],
  ["integer_kth_root", {n: "419912870", k: "1"}, "419912870"],
  ["integer_kth_root", {n: "237162224626124", k: "7"}, "113"],
  ["mod_sqrt", {a: "736", p: "561"}, "EXC invalid_argument"],
  ["mod_sqrt", {a: "6784894977158356868", p: "1031"}, "nullopt"],
  ["mod_sqrt", {a: "666", p: "1601"}, "248"],
  ["mod_sqrt", {a: "82", p: "4283"}, "1041"],
  ["mod_sqrt", {a: "-2624065803076081467", p: "769"}, "287"],
  ["mod_sqrt", {a: "-389287744868155093", p: "4051"}, "1442"],
  ["mod_sqrt", {a: "682", p: "3779"}, "1753"],
  ["primitive_root", {p: "1"}, "EXC invalid_argument"],
  ["primitive_root", {p: "999999937"}, "11"],
  ["primitive_root", {p: "8017"}, "5"],
  ["primitive_root", {p: "4457"}, "3"],
  ["primitive_root", {p: "1999"}, "3"],
  ["primitive_root", {p: "7477"}, "2"],
  ["primitive_root", {p: "1861"}, "2"],
  ["multiplicative_order", {a: "27", modulus: "0"}, "EXC invalid_argument"],
  ["multiplicative_order", {a: "62", modulus: "820"}, "40 nullopt"],
  ["multiplicative_order", {a: "20", modulus: "755"}, "300 nullopt"],
  ["multiplicative_order", {a: "36", modulus: "693"}, "30 nullopt"],
  ["multiplicative_order", {a: "56", modulus: "384"}, "32 nullopt"],
  ["multiplicative_order", {a: "67", modulus: "41501779998"}, "1210692 1210692"],
  ["multiplicative_order", {a: "4341872393225833480", modulus: "685"}, "136 nullopt"],
  ["lucas", {prime: "9", n: "6", k: "88"}, "EXC invalid_argument"],
  ["lucas", {prime: "31", n: "331828566197091627", k: "7871514313476932983"}, "0"],
  ["lucas", {prime: "31", n: "119", k: "99"}, "24"],
  ["lucas", {prime: "7", n: "159", k: "70"}, "0"],
  ["lucas", {prime: "31", n: "183", k: "127"}, "12"],
  ["lucas", {prime: "37", n: "9889267664171786185", k: "2796028013156478037"}, "0"],
  ["lucas", {prime: "13", n: "50", k: "179"}, "0"],
  ["discrete_log", {a: "-6918602038075330425", b: "-9088653021995468348", modulus: "-1"}, "EXC invalid_argument"],
  ["discrete_log", {a: "-14", b: "7", modulus: "190"}, "nullopt"],
  ["discrete_log", {a: "63", b: "-6", modulus: "2959"}, "848"],
  ["discrete_log", {a: "-13", b: "-3", modulus: "7291"}, "2869"],
  ["discrete_log", {a: "73", b: "-25", modulus: "43"}, "37"],
  ["discrete_log", {a: "20", b: "56", modulus: "5596"}, "616"],
  ["discrete_log", {a: "60", b: "35", modulus: "9629"}, "140"],
  ["discrete_log_table", {base: "15351030538839287345", modulus: "0", ops: [["query", 97], ["query", 235], ["query", 398], ["query", 153], ["query", 255], ["query", 211]]}, "EXC invalid_argument"],
  ["discrete_log_table", {base: "59", modulus: "145", ops: [["query", 389], ["query", 49], ["query", 390], ["query", 245], ["query", 76], ["query", 3]]}, "-1 -1 -1 -1 -1 -1"],
  ["discrete_log_table", {base: "58", modulus: "45", ops: [["query", 398], ["query", 207], ["query", 57], ["query", 17], ["query", 196], ["query", 203]]}, "-1 -1 -1 -1 8 -1"],
  ["discrete_log_table", {base: "7", modulus: "38", ops: [["query", 341], ["query", 22], ["query", 127], ["query", 186], ["query", 156], ["query", 56]]}, "-1 -1 -1 -1 -1 -1"],
  ["discrete_log_table", {base: "25", modulus: "268", ops: [["query", 324], ["query", 182], ["query", 112], ["query", 96], ["query", 97], ["query", 304]]}, "-1 -1 -1 -1 -1 -1"],
  ["discrete_log_table", {base: "19", modulus: "44", ops: [["query", 263], ["query", 111], ["query", 175], ["query", 201], ["query", 347], ["query", 148]]}, "5 -1 5 6 3 -1"],
  ["discrete_log_table", {base: "21", modulus: "111", ops: [["query", 64], ["query", 20], ["query", 163], ["query", 183], ["query", 118], ["query", 356]]}, "-1 -1 -1 -1 -1 -1"],
  ["mod_kth_root", {a: "10881588448016540683", k: "8934345643468559077", prime: "15"}, "EXC invalid_argument"],
  ["mod_kth_root", {a: "21", k: "22", prime: "43"}, "0 22 42 2 | 21 22"],
  ["mod_kth_root", {a: "37", k: "7", prime: "181"}, "0 20 1 1 | 20"],
  ["mod_kth_root", {a: "64", k: "4", prime: "41"}, "0 19 32 4 | 7 19 22 34"],
  ["mod_kth_root", {a: "51", k: "14261321867646951997", prime: "127"}, "0 77 1 1 | 77"],
  ["mod_kth_root", {a: "96", k: "8", prime: "163"}, "0 14 162 2 | 14 149"],
  ["mod_kth_root", {a: "91", k: "19", prime: "151"}, "0 123 1 1 | 123"],
  ["segmented_sieve", {left: "95", right: "94", ops: [["factorization", 96], ["factorization", 95]]}, "EXC invalid_argument"],
  ["segmented_sieve", {left: "62", right: "81", ops: [["factorization", 82]]}, "EXC out_of_range"],
  ["segmented_sieve", {left: "278", right: "309", ops: [["factorization", 285], ["factorization", 286], ["factorization", 290]]}, "281 283 293 307 | 3 1 5 1 19 1 | 2 1 11 1 13 1 | 2 1 5 1 29 1"],
  ["segmented_sieve", {left: "91", right: "122", ops: [["factorization", 101], ["factorization", 108]]}, "97 101 103 107 109 113 | 101 1 | 2 2 3 3"],
  ["segmented_sieve", {left: "222", right: "252", ops: [["factorization", 225], ["factorization", 247]]}, "223 227 229 233 239 241 251 | 3 2 5 2 | 13 1 19 1"],
  ["segmented_sieve", {left: "506143481932", right: "506143481937", ops: [["factorization", 506143481932], ["factorization", 506143481935]]}, " | 2 2 11 1 17 1 19 1 1439 1 24749 1 | 5 1 7 2 13 1 23 1 29 1 89 1 2677 1"],
  ["segmented_sieve", {left: "226", right: "249", ops: [["factorization", 238], ["factorization", 242], ["factorization", 237]]}, "227 229 233 239 241 | 2 1 7 1 17 1 | 2 1 11 2 | 3 1 79 1"],
  ["euler_phi", {limit: "-1", n: "571869547620"}, "EXC invalid_argument"],
  ["euler_phi", {limit: "35", n: "1955"}, "1408 24"],
  ["euler_phi", {limit: "33", n: "52882818310"}, "17319456000 20"],
  ["euler_phi", {limit: "56", n: "765793631676"}, "252549980160 24"],
  ["euler_phi", {limit: "58", n: "1677"}, "1008 28"],
  ["euler_phi", {limit: "9", n: "382067001508"}, "190219851360 6"],
  ["euler_phi", {limit: "56", n: "350595244818"}, "88803993600 24"],
  ["mobius", {limit: "-1", n: "113709908032"}, "EXC invalid_argument"],
  ["mobius", {limit: "30", n: "16755399240"}, "0 -1"],
  ["mobius", {limit: "23", n: "436"}, "0 -1"],
  ["mobius", {limit: "2", n: "1490"}, "-1 -1"],
  ["mobius", {limit: "0", n: "1463"}, "-1 0"],
  ["mobius", {limit: "25", n: "1698"}, "-1 0"],
  ["mobius", {limit: "2", n: "1340"}, "0 -1"],
  ["prime_count", {n: "2149"}, "324"],
  ["prime_count", {n: "965"}, "162"],
  ["prime_count", {n: "2621"}, "381"],
  ["prime_count", {n: "1442"}, "228"],
  ["prime_count", {n: "1902"}, "291"],
  ["prime_count", {n: "2075"}, "312"],
  ["prime_count", {n: "1524"}, "241"],
  ["quotient_enumeration", {n: "56"}, "1 1 56 | 2 2 28 | 3 3 18 | 4 4 14 | 5 5 11 | 6 6 9 | 7 7 8 | 8 8 7 | 9 9 6 | 10 11 5 | 12 14 4 | 15 18 3 | 19 28 2 | 29 56 1"],
  ["quotient_enumeration", {n: "106"}, "1 1 106 | 2 2 53 | 3 3 35 | 4 4 26 | 5 5 21 | 6 6 17 | 7 7 15 | 8 8 13 | 9 9 11 | 10 10 10 | 11 11 9 | 12 13 8 | 14 15 7 | 16 17 6 | 18 21 5 | 22 26 4 | 27 35 3 | 36 53 2 | 54 106 1"],
  ["quotient_enumeration", {n: "136"}, "1 1 136 | 2 2 68 | 3 3 45 | 4 4 34 | 5 5 27 | 6 6 22 | 7 7 19 | 8 8 17 | 9 9 15 | 10 10 13 | 11 11 12 | 12 12 11 | 13 13 10 | 14 15 9 | 16 17 8 | 18 19 7 | 20 22 6 | 23 27 5 | 28 34 4 | 35 45 3 | 46 68 2 | 69 136 1"],
  ["quotient_enumeration", {n: "59"}, "1 1 59 | 2 2 29 | 3 3 19 | 4 4 14 | 5 5 11 | 6 6 9 | 7 7 8 | 8 8 7 | 9 9 6 | 10 11 5 | 12 14 4 | 15 19 3 | 20 29 2 | 30 59 1"],
  ["quotient_enumeration", {n: "107"}, "1 1 107 | 2 2 53 | 3 3 35 | 4 4 26 | 5 5 21 | 6 6 17 | 7 7 15 | 8 8 13 | 9 9 11 | 10 10 10 | 11 11 9 | 12 13 8 | 14 15 7 | 16 17 6 | 18 21 5 | 22 26 4 | 27 35 3 | 36 53 2 | 54 107 1"],
  ["quotient_enumeration", {n: "119"}, "1 1 119 | 2 2 59 | 3 3 39 | 4 4 29 | 5 5 23 | 6 6 19 | 7 7 17 | 8 8 14 | 9 9 13 | 10 10 11 | 11 11 10 | 12 13 9 | 14 14 8 | 15 17 7 | 18 19 6 | 20 23 5 | 24 29 4 | 30 39 3 | 40 59 2 | 60 119 1"],
  ["quotient_enumeration", {n: "112"}, "1 1 112 | 2 2 56 | 3 3 37 | 4 4 28 | 5 5 22 | 6 6 18 | 7 7 16 | 8 8 14 | 9 9 12 | 10 10 11 | 11 11 10 | 12 12 9 | 13 14 8 | 15 16 7 | 17 18 6 | 19 22 5 | 23 28 4 | 29 37 3 | 38 56 2 | 57 112 1"],
  ["floor_sum", {n: "2074477568", m: "695470593", a: "-366864556584691351", b: "-1455074446872876376"}, "EXC overflow_error"],
  ["floor_sum", {n: "-1", m: "22", a: "0", b: "53"}, "EXC invalid_argument"],
  ["floor_sum", {n: "30", m: "5", a: "-75", b: "75"}, "-6075"],
  ["floor_sum", {n: "26", m: "9", a: "-100", b: "26"}, "-3548"],
  ["floor_sum", {n: "28", m: "25", a: "-12", b: "67"}, "-120"],
  ["floor_sum", {n: "3", m: "25", a: "55", b: "-1811297100687114441"}, "-217355652082453728"],
  ["floor_sum", {n: "29", m: "6", a: "-67", b: "-36"}, "-4720"],
  ["floor_sum_polynomial", {n: "-1", m: "11", a: "24", b: "-20", degree: "2"}, "EXC invalid_argument"],
  ["floor_sum_polynomial", {n: "10", m: "15", a: "16", b: "45", degree: "4"}, "10 75 645 6075 60693 45 420 4140 42468 285 2880 30048 2025 21408 15333"],
  ["floor_sum_polynomial", {n: "9", m: "14", a: "13", b: "33", degree: "3"}, "9 51 333 2367 36 255 1895 204 1555 1296"],
  ["floor_sum_polynomial", {n: "14", m: "16", a: "-18", b: "1", degree: "4"}, "14 -109 1139 -13399 168311 91 -965 11405 -143537 819 -9715 122467 8281 -104537 89271"],
  ["floor_sum_polynomial", {n: "29", m: "2", a: "-47", b: "13", degree: "4"}, "29 -9360 4142090 -2060622810 1093380206654 406 -178745 88785305 -47073269999 7714 -3825535 2026663359 164836 -87255539 3756718"],
  ["floor_sum_polynomial", {n: "30", m: "13", a: "-26", b: "23", degree: "4"}, "30 -840 32510 -1413720 65570654 435 -16675 723115 -33492187 8555 -369895 17107651 189225 -8738773 4463999"],
  ["floor_sum_polynomial", {n: "571335793000", m: "83712578", a: "644861281", b: "403385878", degree: "1"}, "571335793000 1257269715201382977053164 163212294181183756603500"],
  ["mod_sum_polynomial", {left: "-1", right: "-2", a: "-7", b: "-16", m: "3", p: "2", q: "3"}, "EXC invalid_argument"],
  ["mod_sum_polynomial", {left: "15", right: "31", a: "9", b: "-33", m: "13", p: "3", q: "0"}, "205200"],
  ["mod_sum_polynomial", {left: "464518839", right: "935994321", a: "-20", b: "28", m: "16382576", p: "2", q: "1"}, "1965745581062438969213043666456416"],
  ["mod_sum_polynomial", {left: "4", right: "10", a: "-30", b: "-46", m: "17", p: "3", q: "2"}, "168265"],
  ["mod_sum_polynomial", {left: "1", right: "18", a: "-18", b: "-1", m: "9", p: "3", q: "2"}, "1498176"],
  ["mod_sum_polynomial", {left: "10", right: "28", a: "-47", b: "12", m: "10", p: "3", q: "1"}, "554115"],
  ["mod_sum_polynomial", {left: "-424256325", right: "-8866787", a: "-27", b: "-1", m: "588256360", p: "1", q: "0"}, "-89957404903095897"],
  ["min_mod_linear", {left: "-10", right: "-11", a: "1", b: "39", m: "18"}, "EXC invalid_argument"],
  ["min_mod_linear", {left: "-2", right: "-2", a: "27", b: "49", m: "11"}, "nullopt"],
  ["min_mod_linear", {left: "-20", right: "-18", a: "5", b: "41", m: "12"}, "1 -20"],
  ["min_mod_linear", {left: "-14", right: "16", a: "-50", b: "21", m: "4"}, "1 -14"],
  ["min_mod_linear", {left: "-410270453", right: "-363327147", a: "-845382691", b: "-748264254", m: "840153844"}, "5 -399888601"],
  ["min_mod_linear", {left: "-11", right: "11", a: "-22", b: "8", m: "4"}, "0 -10"],
  ["min_mod_linear", {left: "-929494620", right: "-739350409", a: "214508534", b: "875338078", m: "646424830"}, "0 -803297042"],
  ["continued_fraction", {numerator: "-977", denominator: "0", bound: "123"}, "EXC domain_error"],
  ["continued_fraction", {numerator: "317", denominator: "-36", bound: "-2"}, "EXC invalid_argument"],
  ["continued_fraction", {numerator: "268482208", denominator: "-182693482", bound: "80"}, "-2 1 1 7 1 2 1 1 5 1 1 1 4 2 2 3 1 10 2 3 1 3 | -97/66"],
  ["continued_fraction", {numerator: "-339400828", denominator: "263652563", bound: "132"}, "-2 1 2 2 12 2 2 2 2 1 1 17 1 24 2 1 1 1 1 1 1 2 | -112/87"],
  ["continued_fraction", {numerator: "-914", denominator: "52", bound: "138"}, "-18 2 2 1 3 | -457/26"],
  ["continued_fraction", {numerator: "967", denominator: "-74", bound: "138"}, "-14 1 13 1 4 | -967/74"],
  ["continued_fraction", {numerator: "665", denominator: "87", bound: "118"}, "7 1 1 1 4 6 | 665/87"],
  ["pell_equation", {D: "201", sign: "0", exponent: "2"}, "EXC invalid_argument"],
  ["pell_equation", {D: "299", sign: "-1", exponent: "3"}, "nullopt"],
  ["pell_equation", {D: "1837", sign: "1", exponent: "0"}, "11896195389280834861151 277557847295851334520 | 1 0"],
  ["pell_equation", {D: "134", sign: "1", exponent: "2"}, "145925 12606 | 42588211249 3679061100"],
  ["pell_equation", {D: "269", sign: "1", exponent: "6"}, "13449 820 | 189360737442218218585040801 11545527930095370280825080"],
  ["pell_equation", {D: "1058", sign: "1", exponent: "6"}, "131836323 4053146 | 168019802134529020067676914738440478110633605571601 5165562672302061846506761710264338363803174504020"],
  ["pell_equation", {D: "217", sign: "1", exponent: "5"}, "3844063 260952 | 13429890324095468173938627689764063 911680360039229116129595136549048"],
  ["gaussian_integer", {a: ["34", "20"], b: ["0", "0"]}, "EXC domain_error"],
  ["gaussian_integer", {a: ["-36", "-32"], b: ["3", "29"]}, "-1 1 -4 -6 | 1 1"],
  ["gaussian_integer", {a: ["-19", "22"], b: ["33", "-38"]}, "-1 0 14 -16 | 1 0"],
  ["gaussian_integer", {a: ["-559589386", "-376090944"], b: ["-4430056", "89034796"]}, "-4 6 -43100834 6628576 | 2 0"],
  ["gaussian_integer", {a: ["41", "44"], b: ["-37", "12"]}, "-1 -1 -8 19 | 1 0"],
  ["gaussian_integer", {a: ["23", "-17"], b: ["46", "-45"]}, "0 0 23 -17 | 1 0"],
  ["gaussian_integer", {a: ["-17", "35"], b: ["50", "-4"]}, "0 1 -21 -15 | 1 1"],
  ["sum_two_squares", {n: "64501"}, "50 249 | 174 185"],
  ["sum_two_squares", {n: "28373"}, "22 167 | 98 137"],
  ["sum_two_squares", {n: "3425"}, "17 56 | 20 55 | 32 49"],
  ["sum_two_squares", {n: "94133"}, "73 298 | 158 263 | 182 247"],
  ["sum_two_squares", {n: "89945"}, "64 293 | 196 227"],
  ["sum_two_squares", {n: "22457"}, "16 149 | 56 139"],
  ["sum_two_squares", {n: "11765"}, "23 106 | 34 103 | 62 89 | 71 82"],
  ["gcd", {a: "699439794095082563", b: "0"}, "699439794095082563 0"],
  ["gcd", {a: "8069479834539367641", b: "19"}, "1 nullopt"],
  ["gcd", {a: "-26", b: "-2772318394455499819"}, "1 nullopt"],
  ["gcd", {a: "-2", b: "6573512176453233040"}, "2 6573512176453233040"],
  ["extended", {a: "-7197153622737188081", b: "0"}, "7197153622737188081 -1 0"],
  ["extended", {a: "9223372036854775807", b: "11"}, "1 -3 2515465100960393402"],
  ["extended", {a: "-19", b: "8459196387367044914"}, "1 4006987762437021275 9"],
  ["extended", {a: "47", b: "9223372036854775807"}, "1 784967832923810707 -4"],
  ["pow", {a: "10", exponent: "14", modulus: "3458703532437478564"}, "100000000000000"],
  ["pow", {a: "-22", exponent: "194881896664090174", modulus: "3282662238422669043"}, "1280959970188710391"],
  ["pow", {a: "-5411662257583254332", exponent: "29", modulus: "887"}, "316"],
  ["pow", {a: "1477079135452515699", exponent: "5915440391009824316", modulus: "7449112856554562616"}, "5999333315232059217"],
  ["inverse", {a: "-5851480714134718630", modulus: "4126074241002650385"}, "nullopt"],
  ["inverse", {a: "33", modulus: "5945332347188929628"}, "180161586278452413"],
  ["inverse", {a: "22", modulus: "1863733488369145267"}, "762436427060104882"],
  ["inverse", {a: "8181242079364459745", modulus: "96"}, "65"],
  ["sieve", {limit: 74}, "2 3 5 7 11 13 17 19 23 29 31 37 41 43 47 53 59 61 67 71 73"],
  ["sieve", {limit: 62}, "2 3 5 7 11 13 17 19 23 29 31 37 41 43 47 53 59 61"],
  ["sieve", {limit: 60}, "2 3 5 7 11 13 17 19 23 29 31 37 41 43 47 53 59"],
  ["sieve", {limit: 63}, "2 3 5 7 11 13 17 19 23 29 31 37 41 43 47 53 59 61"],
  ["spf", {limit: 65, query: 53}, "0 1 2 3 2 5 2 7 2 3 2 11 2 13 2 3 2 17 2 19 2 3 2 23 2 5 2 3 2 29 2 31 2 3 2 5 2 37 2 3 2 41 2 43 2 3 2 47 2 7 2 3 2 53 2 5 2 3 2 59 2 61 2 3 2 5 | 53^1"],
  ["spf", {limit: 78, query: 9}, "0 1 2 3 2 5 2 7 2 3 2 11 2 13 2 3 2 17 2 19 2 3 2 23 2 5 2 3 2 29 2 31 2 3 2 5 2 37 2 3 2 41 2 43 2 3 2 47 2 7 2 3 2 53 2 5 2 3 2 59 2 61 2 3 2 5 2 67 2 3 2 71 2 73 2 3 2 7 2 | 3^2"],
  ["spf", {limit: 77, query: 18}, "0 1 2 3 2 5 2 7 2 3 2 11 2 13 2 3 2 17 2 19 2 3 2 23 2 5 2 3 2 29 2 31 2 3 2 5 2 37 2 3 2 41 2 43 2 3 2 47 2 7 2 3 2 53 2 5 2 3 2 59 2 61 2 3 2 5 2 67 2 3 2 71 2 73 2 3 2 7 | 2^1 3^2"],
  ["spf", {limit: 74, query: 44}, "0 1 2 3 2 5 2 7 2 3 2 11 2 13 2 3 2 17 2 19 2 3 2 23 2 5 2 3 2 29 2 31 2 3 2 5 2 37 2 3 2 41 2 43 2 3 2 47 2 7 2 3 2 53 2 5 2 3 2 59 2 61 2 3 2 5 2 67 2 3 2 71 2 73 2 | 2^2 11^1"],
  ["factor", {n: "6444"}, "2^2 3^2 179^1"],
  ["factor", {n: "2770"}, "2^1 5^1 277^1"],
  ["factor", {n: "5745"}, "3^1 5^1 383^1"],
  ["factor", {n: "2871"}, "3^2 11^1 29^1"],
  ["divisors", {n: "5200"}, "1 2 4 5 8 10 13 16 20 25 26 40 50 52 65 80 100 104 130 200 208 260 325 400 520 650 1040 1300 2600 5200"],
  ["divisors", {n: "540"}, "1 2 3 4 5 6 9 10 12 15 18 20 27 30 36 45 54 60 90 108 135 180 270 540"],
  ["divisors", {n: "8944"}, "1 2 4 8 13 16 26 43 52 86 104 172 208 344 559 688 1118 2236 4472 8944"],
  ["divisors", {n: "1430"}, "1 2 5 10 11 13 22 26 55 65 110 130 143 286 715 1430"],
];
assert.equal(new Set(CPP.map(([id]) => id)).size, 34);
for (const [id, input, want] of CPP) assert.equal(CORE_IDS.has(id) ? coreRaw(id, input) : raw(id, input), want, `${id} ${JSON.stringify(input)}`);

// ---- ページの例：すべて C++ と同じ値（最初の例は docs の使用例）------------------------------------------
global.NumberTheoryModel = Core; global.NTModular = NM; global.NTArithmetic = NA;
global.Figures = {LEGEND: {now: ["now", "いま見ている所"], changed: ["changed", "変わった所"]}};
let page; global.Viewer = {start: p => { page = p; }};
require(DIR + "app.js");
assert.equal(page.modes.length, 34);
const EXAMPLE_CPP = {
  linear_congruence: ["6 7 2", "nullopt", "0 1 5", "1 5 2"],
  crt: ["8 18", "nullopt", "23 105", "0 1"],
  garner: ["11", "7", "40"],
  batch_inversion: ["11 13 7", "nullopt", "499122177 332748118 748683265 598946612 166374059", ""],
  integer_kth_root: ["5", "4294967295", "3981", "1"],
  mod_tetration: ["536", "387", "0", "166259765625"],
  mod_sqrt: ["6", "nullopt", "3", "116190042"],
  mod_kth_root: ["0 10 13 4 | 6 7 10 11", "0 2 7 3 | 2 3 14", "0 0 1 0 | ", "1 1 3 6 | 0 1 2 3 4 5 6"],
  primitive_root: ["3", "6", "3", "1"],
  multiplicative_order: ["4 4", "12 12", "4 nullopt", "16 16"],
  discrete_log: ["4", "4", "nullopt", "2180"],
  discrete_log_table: ["0 1 2 3 -1", "0 3 50 21", "0 1 -1"],
  segmented_sieve: ["101 103 107 109 | 2 2 3 3", "2 3 5 7 11 13 17 19 |  | 2 2 3 1", "999999999989 | 999999999989 1"],
  euler_phi: ["12 4", "96 16", "400000000000 4"],
  mobius: ["-1 0", "0 -1", "1 0"],
  prime_count: ["25", "168", "2"],
  quotient_enumeration: ["1 1 10 | 2 2 5 | 3 3 3 | 4 5 2 | 6 10 1", "1 1 36 | 2 2 18 | 3 3 12 | 4 4 9 | 5 5 7 | 6 6 6 | 7 7 5 | 8 9 4 | 10 12 3 | 13 18 2 | 19 36 1", "1 1 1000 | 2 2 500 | 3 3 333 | 4 4 250 | 5 5 200 | 6 6 166 | 7 7 142 | 8 8 125 | 9 9 111 | 10 10 100 | 11 11 90 | 12 12 83 | 13 13 76 | 14 14 71 | 15 15 66 | 16 16 62 | 17 17 58 | 18 18 55 | 19 19 52 | 20 20 50 | 21 21 47 | 22 22 45 | 23 23 43 | 24 24 41 | 25 25 40 | 26 26 38 | 27 27 37 | 28 28 35 | 29 29 34 | 30 30 33 | 31 31 32 | 32 32 31 | 33 33 30 | 34 34 29 | 35 35 28 | 36 37 27 | 38 38 26 | 39 40 25 | 41 41 24 | 42 43 23 | 44 45 22 | 46 47 21 | 48 50 20 | 51 52 19 | 53 55 18 | 56 58 17 | 59 62 16 | 63 66 15 | 67 71 14 | 72 76 13 | 77 83 12 | 84 90 11 | 91 100 10 | 101 111 9 | 112 125 8 | 126 142 7 | 143 166 6 | 167 200 5 | 201 250 4 | 251 333 3 | 334 500 2 | 501 1000 1", ""],
  floor_sum: ["3", "-30", "61728398814815084"],
  floor_sum_polynomial: ["6 8 18 15 31 55", "10 -18 48 45 -116 285", "8 19 65 253 1061 28 95 367 1529 140 535 2211 784 3209 4676", "1000000000000 61501045018168809009 5043171404919921442349571459 499999999999500000000000 41000696762015953735346327062302 333333333332833333333333500000000000"],
  mod_sum_polynomial: ["1215", "58", "250000499989901277500073181250"],
  min_mod_linear: ["0 9", "0 -2", "0 832298139", "nullopt"],
  lucas: ["4", "0", "6", "82063"],
  continued_fraction: ["3 7 16 | 311/99", "3 7 15 1 292 | 355/113", "-3 1 2 | -5/2", "3 | 3/1"],
  pell_equation: ["3 2 | 99 70", "1766319049 226153980 | 1766319049 226153980", "18 5 | 649 180", "nullopt"],
  gaussian_integer: ["4 0 1 0 | 1 0", "1 -1 -2 -1 | 2 1", "1 1 -1 -1 | 1 1", "8 -1 0 0 | 8 1"],
  sum_two_squares: ["1 8 | 4 7", "7 74 | 14 73 | 22 71 | 25 70 | 41 62 | 50 55", "", "0 1000000 | 75840 997120 | 280000 960000 | 352000 936000 | 537600 843200 | 600000 800000 | 658944 752192"],
};
for (const mode of page.modes) {
  if (CORE_IDS.has(mode.id)) continue;
  assert.deepEqual(mode.examples.map(ex => raw(mode.id, JSON.parse(JSON.stringify(ex.input)))), EXAMPLE_CPP[mode.id], mode.id);
}
assert.equal(Object.keys(EXAMPLE_CPP).length, 26);

// ---- 素朴な別実装との乱択比較 ---------------------------------------------------------------------
const nmod = (a, m) => ((a % m) + m) % m;
const gcdN = (a, b) => { a = Math.abs(a); b = Math.abs(b); while (b) [a, b] = [b, a % b]; return a; };
const powN = (a, e, m) => { let r = 1 % m; for (let i = 0; i < e; i++) r = r * nmod(a, m) % m; return r; };
const order = (a, m) => { for (let k = 1, x = nmod(a, m); ; k++, x = x * nmod(a, m) % m) if (x === 1 % m) return k; };
const isPrime = n => { if (n < 2) return false; for (let d = 2; d * d <= n; d++) if (n % d === 0) return false; return true; };
const PRIMES = range(400).filter(isPrime);
const factor = n => { const f = []; for (let p = 2; p * p <= n; p++) if (n % p === 0) { let e = 0; while (n % p === 0) { n /= p; e++; } f.push([p, e]); } if (n > 1) f.push([n, 1]); return f; };
const floorDiv = (a, b) => { const q = a / b; return (a % b !== 0n && (a < 0n) !== (b < 0n)) ? q - 1n : q; };
const bigU64 = () => { let x = 0n; for (let i = 0; i < 4; i++) x = (x << 16n) | BigInt(random(65536)); return x; };

for (let t = 0; t < 300; t++) {
  const a = between(-30, 30), b = between(-30, 30), m = between(1, 30), sols = range(m).filter(x => nmod(a * x - b, m) === 0);
  assert.equal(raw("linear_congruence", {a: S(a), b: S(b), modulus: S(m)}), sols.length ? `${sols[0]} ${sols.length > 1 ? sols[1] - sols[0] : m} ${sols.length}` : "nullopt");
}
for (let t = 0; t < 300; t++) {
  const k = between(0, 3), ms = range(k).map(() => between(1, 12)), rs = range(k).map(() => between(-20, 20));
  const L = ms.reduce((l, m) => l / gcdN(l, m) * m, 1), x = range(L).find(x => ms.every((m, i) => nmod(x - rs[i], m) === 0));
  assert.equal(raw("crt", {residues: rs.map(S), moduli: ms.map(S)}), x === undefined ? "nullopt" : `${x} ${L}`);
}
for (let t = 0; t < 300; t++) {
  const ms = []; for (let k = between(1, 3); ms.length < k;) { const m = between(1, 15); if (ms.every(x => gcdN(x, m) === 1)) ms.push(m); }
  const rs = ms.map(() => between(-20, 20)), target = between(1, 50), P = ms.reduce((a, b) => a * b, 1);
  const x = range(P).find(x => ms.every((m, i) => nmod(x - rs[i], m) === 0));
  assert.equal(raw("garner", {residues: rs.map(S), moduli: ms.map(S), target: S(target)}), S(x % target));
}
for (let t = 0; t < 300; t++) {
  const m = between(1, 40), vs = range(between(0, 5)).map(() => between(0, 40)), inv = vs.map(v => range(m).find(x => v * x % m === 1 % m));
  assert.equal(raw("batch_inversion", {values: vs.map(S), modulus: S(m)}), inv.includes(undefined) ? "nullopt" : inv.join(" "));
}
for (let t = 0; t < 300; t++) {
  const a = BigInt(between(0, 5)), h = between(0, 3), m = BigInt(t % 3 ? between(1, 1000) : between(1, 1e9) * 1000 + between(0, 999));
  let tower = 1n; for (let i = 0; i < h; i++) tower = a ** tower;
  assert.equal(raw("mod_tetration", {a: S(a), height: S(h), modulus: S(m)}), S(tower % m));
}
for (let t = 0; t < 300; t++) {
  const n = t % 2 ? bigU64() : BigInt(between(0, 5000)), k = BigInt(between(1, 70)), r = BigInt(raw("integer_kth_root", {n: S(n), k: S(k)}));
  assert.ok(r ** k <= n && (r + 1n) ** k > n, `integer_kth_root ${n} ${k} -> ${r}`);
}
for (let t = 0; t < 300; t++) {
  const p = PRIMES[random(PRIMES.length)], a = between(-300, 300), got = raw("mod_sqrt", {a: S(a), p: S(p)});
  const roots = range(p).filter(x => x * x % p === nmod(a, p));
  if (got === "nullopt") assert.equal(roots.length, 0, `mod_sqrt ${a} ${p}`); else assert.ok(roots.includes(Number(got)), `mod_sqrt ${a} ${p} -> ${got}`);
}
for (const p of range(2000).filter(isPrime)) assert.equal(raw("primitive_root", {p: S(p)}), S(range(p).find(g => g && order(g, p) === p - 1)));
for (let t = 0; t < 300; t++) {
  const m = between(1, 300), a = between(0, 400), lambda = Math.max(...range(m).filter(u => gcdN(u, m) === 1).map(u => order(u, m)));
  assert.equal(raw("multiplicative_order", {a: S(a), modulus: S(m)}), `${lambda} ${gcdN(a, m) === 1 ? order(a, m) : "nullopt"}`);
}
const pascal = [[1n]]; for (let n = 1; n <= 70; n++) pascal.push(range(n + 1).map(k => (pascal[n - 1][k - 1] || 0n) + (pascal[n - 1][k] || 0n)));
for (let t = 0; t < 300; t++) {
  const p = PRIMES[random(15)], n = between(0, 70), k = between(0, 75);
  assert.equal(raw("lucas", {prime: S(p), n: S(n), k: S(k)}), S(k > n ? 0n : pascal[n][k] % BigInt(p)));
}
for (let t = 0; t < 300; t++) {
  const m = between(1, 60), a = between(-80, 80), b = between(-80, 80), x = range(2 * m + 2).find(x => powN(a, x, m) === nmod(b, m));
  assert.equal(raw("discrete_log", {a: S(a), b: S(b), modulus: S(m)}), x === undefined ? "nullopt" : S(x));
}
for (let t = 0; t < 200; t++) {
  const m = between(1, 60), base = between(0, 60), qs = range(between(0, 8)).map(() => random(m));
  const want = qs.map(q => { const x = range(2 * m + 2).find(x => powN(base, x, m) === q); return x === undefined ? -1 : x; });
  assert.equal(raw("discrete_log_table", {base: S(base), modulus: S(m), ops: qs.map(q => ["query", q])}), want.join(" "));
}
for (let t = 0; t < 300; t++) {
  const p = PRIMES[random(46)], a = between(0, 3 * p), k = between(0, 2 * p), roots = range(p).filter(x => powN(x, k, p) === a % p);
  const [head, list] = raw("mod_kth_root", {a: S(a), k: S(k), prime: S(p)}).split(" | "), [zero, , , count] = head.split(" ");
  assert.equal(list, roots.join(" "), `mod_kth_root ${a} ${k} ${p}`);
  assert.equal(zero, roots.includes(0) ? "1" : "0");
  assert.equal(Number(count), roots.filter(x => x).length);
}
for (let t = 0; t < 300; t++) {
  const left = between(0, 200), right = left + between(0, 60), xs = right > Math.max(left, 1) ? range(between(0, 3)).map(() => between(Math.max(left, 1), right - 1)) : [];
  const parts = [range(right - left).map(i => left + i).filter(isPrime).join(" "), ...xs.map(x => factor(x).flat().join(" "))];
  assert.equal(raw("segmented_sieve", {left: S(left), right: S(right), ops: xs.map(x => ["factorization", x])}), parts.join(" | "));
}
const phi = n => range(n).filter(i => gcdN(i + 1, n) === 1).length;
const mu = n => { const f = factor(n); return f.some(([, e]) => e > 1) ? 0 : f.length % 2 ? -1 : 1; };
for (let t = 0; t < 200; t++) {
  const limit = between(0, 60), n = between(1, 600);
  assert.equal(raw("euler_phi", {limit: S(limit), n: S(n)}), `${phi(n)} ${limit ? phi(limit) : 0}`);
  assert.equal(raw("mobius", {limit: S(limit), n: S(n)}), `${mu(n)} ${limit ? mu(limit) : 0}`);
}
for (let t = 0; t < 60; t++) { const n = t < 10 ? t : between(0, 3000); assert.equal(raw("prime_count", {n: S(n)}), S(range(n + 1).filter(isPrime).length)); }
for (let n = 0; n <= 150; n++) {
  const blocks = []; for (let l = 1; l <= n;) { const q = Math.floor(n / l), r = Math.floor(n / q); blocks.push(`${l} ${r} ${q}`); l = r + 1; }
  assert.equal(raw("quotient_enumeration", {n: S(n)}), blocks.join(" | "));
}
for (let t = 0; t < 300; t++) {
  const n = between(0, 40), m = BigInt(between(1, 30)), a = BigInt(between(-100, 100)), b = BigInt(between(-100, 100));
  let sum = 0n; for (let i = 0n; i < BigInt(n); i++) sum += floorDiv(a * i + b, m);
  assert.equal(raw("floor_sum", {n: S(n), m: S(m), a: S(a), b: S(b)}), S(sum));
}
for (let t = 0; t < 200; t++) {
  const n = between(0, 15), m = BigInt(between(1, 12)), a = BigInt(between(-20, 20)), b = BigInt(between(-20, 20)), d = between(0, 4), want = [];
  for (let p = 0; p <= d; p++) for (let q = 0; p + q <= d; q++) { let s = 0n; for (let i = 0n; i < BigInt(n); i++) s += i ** BigInt(p) * floorDiv(a * i + b, m) ** BigInt(q); want.push(s); }
  assert.equal(raw("floor_sum_polynomial", {n: S(n), m: S(m), a: S(a), b: S(b), degree: S(d)}), want.join(" "));
}
for (let t = 0; t < 200; t++) {
  const left = between(-10, 10), right = between(left, 12), a = BigInt(between(-20, 20)), b = BigInt(between(-20, 20)), m = BigInt(between(1, 12)), p = between(0, 6), q = between(0, 6 - p);
  let s = 0n; for (let i = BigInt(left); i < BigInt(right); i++) s += i ** BigInt(p) * (((a * i + b) % m + m) % m) ** BigInt(q);
  assert.equal(raw("mod_sum_polynomial", {left: S(left), right: S(right), a: S(a), b: S(b), m: S(m), p: S(p), q: S(q)}), S(s));
}
for (let t = 0; t < 300; t++) {
  const left = between(-20, 20), right = between(left, 22), a = between(-50, 50), b = between(-50, 50), m = between(1, 20);
  let best = null; for (let i = left; i < right; i++) { const v = nmod(a * i + b, m); if (!best || v < best[0]) best = [v, i]; }
  assert.equal(raw("min_mod_linear", {left: S(left), right: S(right), a: S(a), b: S(b), m: S(m)}), best ? best.join(" ") : "nullopt");
}
for (let t = 0; t < 300; t++) {
  const num = BigInt(between(-200, 200)), den = BigInt(between(1, 50) * (random(2) ? 1 : -1)), bound = BigInt(between(1, 30));
  const [terms, approx] = raw("continued_fraction", {numerator: S(num), denominator: S(den), bound: S(bound)}).split(" | ");
  let [p, q] = [1n, 0n]; for (const x of terms.split(" ").map(BigInt).reverse()) [p, q] = [x * p + q, p];
  assert.equal(p * den, q * num, `continued_fraction ${num}/${den}`);
  const [ap, aq] = approx.split("/").map(BigInt), dist = (x, y) => { const v = x * den - y * num; return [v < 0n ? -v : v, y * (den < 0n ? -den : den)]; };
  assert.ok(aq >= 1n && aq <= bound);
  const [dn, dd] = dist(ap, aq);
  for (let y = 1n; y <= bound; y++) { const f = floorDiv(num * y, den); for (const x of [f, f + 1n]) { const [en, ed] = dist(x, y); assert.ok(dn * ed <= en * dd, `continued_fraction ${num}/${den} bound ${bound}: ${ap}/${aq} vs ${x}/${y}`); } }
}
for (let D = 2n; D <= 120n; D++) {
  if (BigInt(Math.round(Math.sqrt(Number(D)))) ** 2n === D) continue;
  for (const sign of [1n, -1n]) {
    const e = between(0, 4), got = raw("pell_equation", {D: S(D), sign: S(sign), exponent: S(e)});
    let first = null; for (let y = 1n; y <= 20000n && !first; y++) { const x2 = D * y * y + sign, x = BigInt(Math.round(Math.sqrt(Number(x2)))); for (const c of [x - 1n, x, x + 1n]) if (c > 0n && c * c === x2) first = [c, y]; }
    if (got === "nullopt") { assert.equal(first, null, `pell ${D} ${sign}`); continue; }
    const [[x, y], [tx, ty]] = got.split(" | ").map(s => s.split(" ").map(BigInt));
    assert.equal(x * x - D * y * y, sign);
    if (first) assert.deepEqual([x, y], first, `pell ${D} ${sign}`); else assert.ok(y > 20000n);
    let [X, Y] = [1n, 0n]; for (let i = 0; i < e; i++) [X, Y] = [X * x + D * Y * y, X * y + Y * x];
    assert.deepEqual([tx, ty], [X, Y], `pell ${D} ${sign} ^${e}`);
  }
}
const norm = ([r, i]) => r * r + i * i, mul = ([a, b], [c, d]) => [a * c - b * d, a * d + b * c];
const divides = (g, z) => { const n = norm(g), [r, i] = mul(z, [g[0], -g[1]]); return n === 0n ? norm(z) === 0n : r % n === 0n && i % n === 0n; };
function gaussGcd(a, b) { while (norm(b)) { const n = norm(b), [r, i] = mul(a, [b[0], -b[1]]), q = [floorDiv(2n * r + n, 2n * n), floorDiv(2n * i + n, 2n * n)], qb = mul(q, b); [a, b] = [b, [a[0] - qb[0], a[1] - qb[1]]]; } return a; }
for (let t = 0; t < 300; t++) {
  const a = [between(-50, 50), between(-50, 50)].map(BigInt), b = [between(-50, 50), between(-50, 50)].map(BigInt);
  if (!norm(b)) continue;
  const [q, r, g] = raw("gaussian_integer", {a: a.map(S), b: b.map(S)}).replace(" | ", " ").split(" ").map(BigInt).reduce((acc, x, i) => (acc[i >> 1].push(x), acc), [[], [], []]);
  const qb = mul(q, b);
  assert.deepEqual([qb[0] + r[0], qb[1] + r[1]], a, `gaussian a = bq + r`);
  assert.ok(2n * norm(r) <= norm(b), "gaussian remainder is small");
  assert.ok(divides(g, a) && divides(g, b), "gaussian gcd divides");
  assert.equal(norm(g), norm(gaussGcd(a, b)), "gaussian gcd norm");
}
for (let t = 0; t < 300; t++) {
  const n = t < 100 ? t : t < 200 ? between(0, 100000) : between(0, 1e6) * 1e6 + between(0, 999999), pairs = [];
  for (let x = 0; 2 * x * x <= n; x++) { const y = Math.round(Math.sqrt(n - x * x)); if (y * y === n - x * x) pairs.push(`${x} ${y}`); }
  assert.equal(raw("sum_two_squares", {n: S(n)}), pairs.join(" | "));
}

// ---- 旧ページ（number_theory_extensions）のブラウザのテストが確かめていた変更入力（C++ の出力）----------------
for (const [id, input, want] of [
  ["min_mod_linear", {left: "0", right: "4", a: "-1", b: "2", m: "5"}, "0 2"],
  ["mod_kth_root", {a: "1", k: "0", prime: "3"}, "1 1 2 2 | 0 1 2"],
  ["continued_fraction", {numerator: "-1", denominator: "2", bound: "1"}, "-1 2 | -1/1"],
  ["pell_equation", {D: "3", sign: "-1", exponent: "1"}, "nullopt"],
  ["sum_two_squares", {n: "0"}, "0 0"],
  ["mod_sum_polynomial", {left: "0", right: "5", a: "1", b: "0", m: "2", p: "0", q: "1"}, "2"],
]) assert.equal(raw(id, input), want, id);

// ---- 入力の誤り（C++ が例外を投げる入力と、図の大きさの上限）-------------------------------------------
const ERRORS = [
  ["linear_congruence", {a: "1", b: "1", modulus: "0"}, /invalid_argument/],
  ["linear_congruence", {a: "1.5", b: "1", modulus: "3"}, /整数にしてください/],
  ["linear_congruence", {a: "9223372036854775808", b: "1", modulus: "3"}, /−2\^63〜2\^63 − 1/],
  ["crt", {residues: ["1", "2"], moduli: ["3"]}, /個数をそろえて/],
  ["crt", {residues: ["1", "2"], moduli: ["4611686018427387847", "4611686018427387817"]}, /overflow_error/],
  ["garner", {residues: ["1", "2"], moduli: ["4", "6"], target: "7"}, /互いに素ではありません/],
  ["garner", {residues: ["1"], moduli: ["3"], target: "0"}, /target_mod/],
  ["batch_inversion", {values: ["1"], modulus: "0"}, /法が 0/],
  ["mod_tetration", {a: "2", height: "3", modulus: "1000000000001"}, /10\^12/],
  ["integer_kth_root", {n: "8", k: "0"}, /invalid_argument/],
  ["integer_kth_root", {n: "18446744073709551616", k: "2"}, /2\^64 − 1/],
  ["mod_sqrt", {a: "2", p: "15"}, /素数にしてください/],
  ["primitive_root", {p: "1"}, /素数ではありません/],
  ["primitive_root", {p: "1000000000039"}, /10\^12/],
  ["multiplicative_order", {a: "2", modulus: "0"}, /法が 0/],
  ["lucas", {prime: "4", n: "5", k: "2"}, /素数にしてください/],
  ["lucas", {prime: "100003", n: "5", k: "2"}, /100000/],
  ["discrete_log", {a: "2", b: "3", modulus: "0"}, /invalid_argument/],
  ["discrete_log", {a: "2", b: "3", modulus: "10007"}, /10000/],
  ["discrete_log_table", {base: "2", modulus: "11", ops: range(9).map(() => ["query", 1])}, /0〜8 個/],
  ["discrete_log_table", {base: "2", modulus: "11", ops: [["find", 1]]}, /名前が分かりません/],
  ["discrete_log_table", {base: "2", modulus: "11", ops: [["query", 1, 2]]}, /引数は 1 個/],
  ["mod_kth_root", {a: "2", k: "2", prime: "15"}, /素数にしてください/],
  ["mod_kth_root", {a: "2", k: "2", prime: "20011"}, /20000/],
  ["segmented_sieve", {left: "10", right: "5", ops: []}, /left > right/],
  ["segmented_sieve", {left: "0", right: "61", ops: []}, /60 まで/],
  ["segmented_sieve", {left: "10", right: "20", ops: [["factorization", 25]]}, /out_of_range/],
  ["segmented_sieve", {left: "0", right: "20", ops: [["factorization", 0]]}, /domain_error/],
  ["euler_phi", {limit: "-1", n: "5"}, /上限 limit が負/],
  ["euler_phi", {limit: "10", n: "0"}, /euler_phi\(0\)/],
  ["euler_phi", {limit: "61", n: "5"}, /60/],
  ["mobius", {limit: "10", n: "0"}, /mobius\(0\)/],
  ["prime_count", {n: "3001"}, /3000/],
  ["quotient_enumeration", {n: "1001"}, /1000/],
  ["floor_sum", {n: "-1", m: "3", a: "1", b: "1"}, /invalid_argument/],
  ["floor_sum", {n: "4294967295", m: "1", a: "4294967295", b: "0"}, /overflow_error/],
  ["floor_sum_polynomial", {n: "3", m: "0", a: "1", b: "1", degree: "1"}, /m > 0/],
  ["floor_sum_polynomial", {n: "3", m: "2", a: "1", b: "1", degree: "7"}, /0〜6/],
  ["mod_sum_polynomial", {left: "0", right: "3", a: "1", b: "1", m: "2", p: "4", q: "3"}, /p \+ q ≤ 6/],
  ["min_mod_linear", {left: "0", right: "3", a: "1", b: "1", m: "0"}, /法 m は正/],
  ["continued_fraction", {numerator: "1", denominator: "0", bound: "5"}, /domain_error/],
  ["continued_fraction", {numerator: "1", denominator: "3", bound: "0"}, /bound は 1 以上/],
  ["pell_equation", {D: "4", sign: "1", exponent: "1"}, /平方数でない/],
  ["pell_equation", {D: "2001", sign: "1", exponent: "1"}, /2000/],
  ["gaussian_integer", {a: ["1", "2"], b: ["0", "0"]}, /domain_error/],
  ["gaussian_integer", {a: ["1"], b: ["1", "0"]}, /実部 虚部/],
  ["gaussian_integer", {a: ["1000000001", "0"], b: ["1", "0"]}, /10\^9/],
  ["sum_two_squares", {n: "1000000000001"}, /10\^12/],
];
for (const [id, input, pattern] of ERRORS) assert.throws(() => model(id).run(id, input), pattern, id);
for (const m of [NM, NA]) assert.throws(() => m.run("unknown_mode", {}), /未対応の図解/);

// ---- 手順の記録はそれぞれ別の値（後の手順を作るときに前の手順を書き換えない）-------------------------
function objects(x, out = new Set()) { if (x && typeof x === "object" && !out.has(x)) { out.add(x); for (const v of Object.values(x)) objects(v, out); } return out; }
for (const mode of page.modes) {
  if (CORE_IDS.has(mode.id)) continue;
  const input = JSON.parse(JSON.stringify(mode.examples[0].input)), out = model(mode.id).run(mode.id, input), first = JSON.stringify(out.steps);
  for (let i = 1; i < out.steps.length; i++) { const a = objects(out.steps[i - 1]); for (const o of objects(out.steps[i])) assert.ok(!a.has(o), `${mode.id}: step ${i} shares an object with step ${i - 1}`); }
  assert.equal(JSON.stringify(model(mode.id).run(mode.id, input).steps), first, `${mode.id}: running twice gives the same steps`);
}

console.log(`number_theory_basic variants model: ${CPP.length} C++ fixtures, ${Object.values(EXAMPLE_CPP).flat().length} examples, ${runs} runs, ${steps} steps; ok`);
