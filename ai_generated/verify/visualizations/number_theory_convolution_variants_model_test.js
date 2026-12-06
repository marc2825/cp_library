"use strict";
// 高度な数論（number_theory_convolution）の新しいページの 21 件を確かめる。
// ・summatory_model.js の 12 件・factor_model.js の 2 件・model.js の 7 件の出力を、作業中に C++（number_theory_convolution/*.hpp）で出した値（下の CPP）と比べる。
//   作業中は同じ比較を乱択入力で 14 件 × 600 件・変換と畳み込み 7 件 × 600 件・素数判定と素因数分解 816 件 × 2 seed（例外 747 件を含む）行い、すべて一致した。
// ・ページの例（各モードの最初の例は docs の使用例）がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP）。
// ・14 件を、素朴な別実装（約数の直接の列挙・試し割り・定義どおりの Dirichlet 積など）と乱択で比べる。
// ・旧ページ（number_theory_extensions・b_12_15・advanced）のテストが確かめていた入力、入力の誤り、手順の独立性を確かめる。
// model.js の 7 件（ゼータ・メビウス変換と畳み込み）の素朴な別実装との比較は number_theory_convolution_model_test.js にある。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/number_theory_convolution/";
const Core = require(DIR + "model.js"), NS = require(DIR + "summatory_model.js"), NF = require(DIR + "factor_model.js");
const NM = require("../../visualizations/number_theory_basic/modular_model.js");
let seed = 20261206;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const between = (lo, hi) => lo + random(hi - lo + 1);
const range = n => Array.from({length: n}, (_, i) => i);
const S = x => String(x);
const model = id => (NS.MODES.includes(id) ? NS : NF);
const CORE_IDS = new Set(Core.MODES), CONV = new Set(["dirichlet", "gcd", "lcm"]);

// ---- 手順の形：最初の操作は −1、操作の列を持つモードは操作の番号。表の行は列の数とそろい、強調は範囲内 ----------
let runs = 0, steps = 0;
function check(id, input) {
  const copy = JSON.stringify(input), out = model(id).run(id, input);
  assert.equal(JSON.stringify(input), copy, `${id}: input must not change`);
  assert.ok(out.steps.length, `${id}: steps`);
  const ops = (input.ops || []).length;
  assert.equal(out.steps[0].op, -1, `${id}: first step`);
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
  return out;
}
// C++ ドライバと同じ 1 行の文字列。C++ が例外を投げる入力は "EXC 種類"
const caught = e => { const m = /C\+\+ は (\w+) を投げます/.exec(e.message); if (m) return `EXC ${m[1]}`; throw e; };
function raw(id, input) {
  if (CORE_IDS.has(id)) return coreRaw(id, input);
  try { return check(id, input).raw; } catch (e) { return caught(e); }
}
function coreRaw(id, input) {
  try {
    const {frames} = Core.run({mode: id, ...input}), end = frames[frames.length - 1], out = end.output.slice(1).join(" ");
    return CONV.has(id) ? out : `${out} | ${end.output[0]}`;
  } catch (e) { return caught(e); }
}

// ---- C++ の出力（作業中の乱択比較から、モードごとに例外・nullopt・大きな値を含む 7 件）--------------------------
const CPP = [
  ["divisor_count_sum", {n: "2577"}, "20646"],
  ["divisor_count_sum", {n: "1"}, "1"],
  ["divisor_count_sum", {n: "2"}, "3"],
  ["divisor_count_sum", {n: "3000"}, "24496"],
  ["divisor_count_sum", {n: "0"}, "0"],
  ["divisor_count_sum", {n: "5"}, "10"],
  ["divisor_count_sum", {n: "4"}, "8"],
  ["summatory_totient", {precompute: "0", ops: [["query", 0], ["query", 1]]}, "EXC invalid_argument"],
  ["summatory_totient", {precompute: "31", ops: [["query", 954], ["query", 3000], ["query", 15], ["query", 1246], ["query", 0], ["query", 3000], ["query", 3000], ["query", 3000]]}, "276854 2736188 72 471998 0 2736188 2736188 2736188 | 102"],
  ["summatory_totient", {precompute: "9", ops: [["query", 1899]]}, "1096738 | 77"],
  ["summatory_totient", {precompute: "1", ops: [["query", 142]]}, "6162 | 21"],
  ["summatory_totient", {precompute: "1", ops: [["query", 0], ["query", 1019], ["query", 1], ["query", 0]]}, "0 316144 1 0 | 61"],
  ["summatory_totient", {precompute: "2", ops: [["query", 1210], ["query", 3000], ["query", 1], ["query", 1], ["query", 47], ["query", 10], ["query", 0], ["query", 0]]}, "445126 2736188 1 1 696 32 0 0 | 120"],
  ["summatory_totient", {precompute: "48", ops: [["query", 3000], ["query", 0], ["query", 0]]}, "2736188 0 0 | 60"],
  ["mertens", {precompute: "0", ops: []}, "EXC invalid_argument"],
  ["mertens", {precompute: "1", ops: [["query", 3000], ["query", 1126], ["query", 0], ["query", 10], ["query", 0], ["query", 1], ["query", 2423], ["query", 1346]]}, "-6 -11 0 -1 0 1 -15 3 | 155"],
  ["mertens", {precompute: "1259", ops: [["query", 10]]}, "-1 | 0"],
  ["mertens", {precompute: "2", ops: [["query", 10], ["query", 0], ["query", 0], ["query", 3000]]}, "-1 0 0 -6 | 106"],
  ["mertens", {precompute: "2", ops: [["query", 2303], ["query", 1], ["query", 1], ["query", 1], ["query", 3000], ["query", 10], ["query", 10], ["query", 10]]}, "-2 1 1 1 -6 -1 -1 -1 | 133"],
  ["mertens", {precompute: "4", ops: [["query", 2156], ["query", 995], ["query", 0], ["query", 0], ["query", 0], ["query", 3000], ["query", 3000]]}, "-2 2 0 0 0 -6 -6 | 141"],
  ["mertens", {precompute: "2677", ops: [["query", 46], ["query", 3000], ["query", 0], ["query", 3000], ["query", 3000], ["query", 0]]}, "-2 -6 0 -6 -6 0 | 1"],
  ["prime_counting", {n: "4", ops: [["count_quotient", 0], ["count_quotient", 1], ["count_quotient", 1712], ["count_quotient", 0], ["count_quotient", 2430], ["count_quotient", 4]]}, "EXC invalid_argument"],
  ["prime_counting", {n: "3000", ops: [["count_quotient", 1000], ["count_quotient", 187], ["count_quotient", 1000], ["count_quotient", 120], ["count_quotient", 150], ["count_quotient", 214], ["count_quotient", 1500], ["count_quotient", 76]]}, "430 168 42 168 30 35 47 239 21"],
  ["prime_counting", {n: "5", ops: [["count_quotient", 0], ["count_quotient", 0], ["count_quotient", 2215], ["count_quotient", 1], ["count_quotient", 1011], ["count_quotient", 1], ["count_quotient", 5], ["count_quotient", 1]]}, "EXC invalid_argument"],
  ["prime_counting", {n: "5", ops: [["count_quotient", 5], ["count_quotient", 1], ["count_quotient", 5], ["count_quotient", 0], ["count_quotient", 5], ["count_quotient", 1], ["count_quotient", 0], ["count_quotient", 2]]}, "3 3 0 3 0 3 0 0 1"],
  ["prime_counting", {n: "0", ops: [["count_quotient", 74], ["count_quotient", 2882], ["count_quotient", 2166], ["count_quotient", 2632], ["count_quotient", 2567], ["count_quotient", 2323]]}, "EXC invalid_argument"],
  ["prime_counting", {n: "17", ops: [["count_quotient", 4], ["count_quotient", 5], ["count_quotient", 17], ["count_quotient", 1], ["count_quotient", 3]]}, "7 2 3 7 0 2"],
  ["prime_counting", {n: "3", ops: [["count_quotient", 2695], ["count_quotient", 2327], ["count_quotient", 1], ["count_quotient", 264], ["count_quotient", 1], ["count_quotient", 0]]}, "EXC invalid_argument"],
  ["multiplicative_function_sum", {limit: -2, kind: "mu"}, "EXC invalid_argument"],
  ["multiplicative_function_sum", {limit: 50, kind: "sigma"}, "0 1 3 4 7 6 12 8 15 13 18 12 28 14 24 24 31 18 39 20 42 32 36 24 60 31 42 40 56 30 72 32 63 48 54 48 91 38 60 56 90 42 96 44 84 78 72 48 124 57 93 | 0 1 4 8 15 21 33 41 56 69 87 99 127 141 165 189 220 238 277 297 339 371 407 431 491 522 564 604 660 690 762 794 857 905 959 1007 1098 1136 1196 1252 1342 1384 1480 1524 1608 1686 1758 1806 1930 1987 2080"],
  ["multiplicative_function_sum", {limit: 48, kind: "id"}, "0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31 32 33 34 35 36 37 38 39 40 41 42 43 44 45 46 47 48 | 0 1 3 6 10 15 21 28 36 45 55 66 78 91 105 120 136 153 171 190 210 231 253 276 300 325 351 378 406 435 465 496 528 561 595 630 666 703 741 780 820 861 903 946 990 1035 1081 1128 1176"],
  ["multiplicative_function_sum", {limit: 31, kind: "mu"}, "0 1 -1 -1 0 -1 1 -1 0 0 1 -1 0 -1 1 1 0 -1 0 -1 0 1 1 -1 0 0 1 0 0 -1 -1 -1 | 0 1 0 -1 -1 -2 -1 -2 -2 -2 -1 -2 -2 -3 -2 -1 -1 -2 -2 -3 -3 -2 -1 -2 -2 -2 -1 -1 -1 -2 -3 -4"],
  ["multiplicative_function_sum", {limit: 14, kind: "mu"}, "0 1 -1 -1 0 -1 1 -1 0 0 1 -1 0 -1 1 | 0 1 0 -1 -1 -2 -1 -2 -2 -2 -1 -2 -2 -3 -2"],
  ["multiplicative_function_sum", {limit: 33, kind: "mu"}, "0 1 -1 -1 0 -1 1 -1 0 0 1 -1 0 -1 1 1 0 -1 0 -1 0 1 1 -1 0 0 1 0 0 -1 -1 -1 0 1 | 0 1 0 -1 -1 -2 -1 -2 -2 -2 -1 -2 -2 -3 -2 -1 -1 -2 -2 -3 -3 -2 -1 -2 -2 -2 -1 -1 -1 -2 -3 -4 -4 -3"],
  ["multiplicative_function_sum", {limit: 0, kind: "one"}, "0 | 0"],
  ["square_free_counting", {n: "3600"}, "2192"],
  ["square_free_counting", {n: "0"}, "0"],
  ["square_free_counting", {n: "1"}, "1"],
  ["square_free_counting", {n: "4"}, "3"],
  ["square_free_counting", {n: "8"}, "6"],
  ["square_free_counting", {n: "3"}, "3"],
  ["square_free_counting", {n: "3361"}, "2047"],
  ["dirichlet_prefix_product", {n: "423", f: "square", g: "square"}, "423:174066746 211:19593221 141:5455094 105:2166631 84:1077509 70:597230 60:375212 52:232464 47:160593 42:120247 38:83889 35:63711 32:49831 30:41765 28:32883 26:25263 24:20684 23:16076 22:15018 21:13082 20:11318 19:8918 18:8196 17:6252 16:5674 15:4394 14:3494 13:2710 12:2372 11:1508 10:1266 9:866 8:623 7:367 6:269 5:125 4:75 3:27 2:9 1:1"],
  ["dirichlet_prefix_product", {n: "1", f: "one", g: "mobius"}, "1:1"],
  ["dirichlet_prefix_product", {n: "95", f: "double", g: "double"}, "95:1788 47:752 31:452 23:304 19:240 15:180 13:148 11:116 10:108 9:92 8:80 7:64 6:56 5:40 4:32 3:20 2:12 1:4"],
  ["dirichlet_prefix_product", {n: "11", f: "mobius", g: "one"}, "11:1 5:1 3:1 2:1 1:1"],
  ["dirichlet_prefix_product", {n: "20", f: "mobius", g: "epsilon"}, "20:-3 10:-1 6:-1 5:-2 4:-1 3:-1 2:0 1:1"],
  ["dirichlet_prefix_product", {n: "1000", f: "mobius", g: "one"}, "1000:1 500:1 333:1 250:1 200:1 166:1 142:1 125:1 111:1 100:1 90:1 83:1 76:1 71:1 66:1 62:1 58:1 55:1 52:1 50:1 47:1 45:1 43:1 41:1 40:1 38:1 37:1 35:1 34:1 33:1 32:1 31:1 30:1 29:1 28:1 27:1 26:1 25:1 24:1 23:1 22:1 21:1 20:1 19:1 18:1 17:1 16:1 15:1 14:1 13:1 12:1 11:1 10:1 9:1 8:1 7:1 6:1 5:1 4:1 3:1 2:1 1:1"],
  ["dirichlet_prefix_product", {n: "20", f: "one", g: "double"}, "20:132 10:54 6:28 5:20 4:16 3:10 2:6 1:2"],
  ["dirichlet_inverse", {f: ["-2", "-4", "-1000000000000000000", "1", "3", "-1", "5", "3", "5", "5"]}, "nullopt"],
  ["dirichlet_inverse", {f: ["1", "-1000000000000000000", "-1000000000000000000", "-4", "-5", "-5", "3", "-1", "-1000000000000000000", "5", "-2", "3", "-5", "-3", "-3"]}, "1 1000000000000000000 1000000000000000000 1000000000000000000000000000000000004 5 2000000000000000000000000000000000005 -3 1000000000000000000000000000000000008000000000000000001 1000000000000000001000000000000000000 9999999999999999995 2 3000000000000000000000000000000000017999999999999999997 5 -5999999999999999997 10000000000000000003"],
  ["dirichlet_inverse", {f: ["2", "-4", "-2", "-1000000000000000000", "-3", "-1", "-1", "1", "-2", "2", "-2", "-3", "2", "-2", "4", "0", "-3", "3", "-5", "-1000000000000000000", "3", "-3", "-5", "-4", "0", "-1", "4", "0", "-2"]}, "nullopt"],
  ["dirichlet_inverse", {f: ["-1", "-4", "3"]}, "-1 4 -3"],
  ["dirichlet_inverse", {f: ["1", "2", "2", "-1000000000000000000", "0", "-3", "3", "5", "4", "4", "-2", "5", "-1"]}, "1 -2 -2 1000000000000000004 0 11 -3 -4000000000000000013 0 -4 2 -4000000000000000041 1"],
  ["dirichlet_inverse", {f: ["0"]}, "nullopt"],
  ["dirichlet_inverse", {f: ["-1", "4", "5", "2", "-4", "5", "1", "0", "-1000000000000000000", "-1", "-3", "1000000000000000000", "-2", "-1", "0", "-3", "3", "3"]}, "-1 -4 -5 -18 4 -45 -1 -80 999999999999999975 33 3 -1000000000000000300 2 -7 40 -353 -3 7999999999999999647"],
  ["dirichlet_prefix_inverse", {n: "571", f: "double"}, "nullopt"],
  ["dirichlet_prefix_inverse", {n: "943", f: "mobius"}, "943:943 471:471 314:314 235:235 188:188 157:157 134:134 117:117 104:104 94:94 85:85 78:78 72:72 67:67 62:62 58:58 55:55 52:52 49:49 47:47 44:44 42:42 41:41 39:39 37:37 36:36 34:34 33:33 32:32 31:31 30:30 29:29 28:28 27:27 26:26 25:25 24:24 23:23 22:22 21:21 20:20 19:19 18:18 17:17 16:16 15:15 14:14 13:13 12:12 11:11 10:10 9:9 8:8 7:7 6:6 5:5 4:4 3:3 2:2 1:1"],
  ["dirichlet_prefix_inverse", {n: "97", f: "double"}, "nullopt"],
  ["dirichlet_prefix_inverse", {n: "30", f: "one"}, "30:-3 15:-1 10:-1 7:-2 6:-1 5:-2 4:-1 3:-1 2:0 1:1"],
  ["dirichlet_prefix_inverse", {n: "0", f: "id"}, ""],
  ["dirichlet_prefix_inverse", {n: "84", f: "epsilon"}, "84:1 42:1 28:1 21:1 16:1 14:1 12:1 10:1 9:1 8:1 7:1 6:1 5:1 4:1 3:1 2:1 1:1"],
  ["dirichlet_prefix_inverse", {n: "1000", f: "double"}, "nullopt"],
  ["prime_sum", {n: "516", weight: "2"}, "516:7547076 258:1061826 172:318194 129:138834 103:86606 86:48466 73:35336 64:20477 57:13275 51:10466 46:8257 43:8257 39:4727 36:3358 34:3358 32:3358 30:2397 28:1556 27:1556 25:1556 24:1556 23:1556 22:1027 21:1027 20:1027 19:1027 18:666 17:666 16:377 15:377 14:377 13:377 12:208 11:208 10:87 9:87 8:87 7:87 6:38 5:38 4:13 3:13 2:4 1:0"],
  ["prime_sum", {n: "10", weight: "0"}, "10:4 5:3 3:2 2:1 1:0"],
  ["prime_sum", {n: "3", weight: "0"}, "3:2 1:0"],
  ["prime_sum", {n: "17", weight: "1"}, "17:58 8:17 5:10 4:5 3:5 2:2 1:0"],
  ["prime_sum", {n: "76", weight: "1"}, "76:712 38:197 25:100 19:77 15:41 12:28 10:17 9:17 8:17 7:17 6:10 5:10 4:5 3:5 2:2 1:0"],
  ["prime_sum", {n: "445", weight: "0"}, "445:86 222:47 148:34 111:29 89:24 74:21 63:18 55:16 49:15 44:14 40:12 37:12 34:11 31:11 29:10 27:9 26:9 24:9 23:9 22:8 21:8 20:8 19:8 18:7 17:7 16:6 15:6 14:6 13:6 12:5 11:5 10:4 9:4 8:4 7:4 6:3 5:3 4:2 3:2 2:1 1:0"],
  ["prime_sum", {n: "2", weight: "2"}, "2:4 1:0"],
  ["min25_sieve", {n: "674", kind: "sigma"}, "674:373791 337:93518 224:41380 168:23355 134:14795 112:10399 96:7657 84:5869 74:4520 67:3699 61:3076 56:2616 51:2152 48:1930 44:1608 42:1480 39:1252 37:1136 35:1007 33:905 32:857 30:762 29:690 28:660 26:564 25:522 24:491 23:431 22:407 21:371 20:339 19:297 18:277 17:238 16:220 15:189 14:165 13:141 12:127 11:99 10:87 9:69 8:56 7:41 6:33 5:21 4:15 3:8 2:4 1:1"],
  ["min25_sieve", {n: "4", kind: "sigma"}, "4:15 2:4 1:1"],
  ["min25_sieve", {n: "4", kind: "mu"}, "4:-1 2:0 1:1"],
  ["min25_sieve", {n: "5", kind: "sigma"}, "5:21 2:4 1:1"],
  ["min25_sieve", {n: "17", kind: "id"}, "17:153 8:36 5:15 4:10 3:6 2:3 1:1"],
  ["min25_sieve", {n: "3", kind: "phi"}, "3:4 1:1"],
  ["min25_sieve", {n: "18", kind: "phi"}, "18:102 9:28 6:12 4:6 3:4 2:2 1:1"],
  ["multiplicative_summatory", {n: "599", kind: "phi"}, "599:109340 299:27318 199:12152 149:6818 119:4354 99:3004 85:2230 74:1696 66:1328 59:1086 54:900 49:754 46:650 42:542 39:474 37:432 35:384 33:344 31:308 29:270 28:242 27:230 26:212 24:180 23:172 22:150 21:140 20:128 19:120 18:102 17:96 16:80 15:72 14:64 13:58 12:46 11:42 10:32 9:28 8:22 7:18 6:12 5:10 4:6 3:4 2:2 1:1"],
  ["multiplicative_summatory", {n: "17", kind: "tau"}, "17:52 8:20 5:10 4:8 3:5 2:3 1:1"],
  ["multiplicative_summatory", {n: "10", kind: "tau"}, "10:27 5:10 3:5 2:3 1:1"],
  ["multiplicative_summatory", {n: "16", kind: "id"}, "16:136 8:36 5:15 4:10 3:6 2:3 1:1"],
  ["multiplicative_summatory", {n: "5", kind: "mu"}, "5:-2 2:0 1:1"],
  ["multiplicative_summatory", {n: "17", kind: "id"}, "17:153 8:36 5:15 4:10 3:6 2:3 1:1"],
  ["multiplicative_summatory", {n: "4", kind: "mu"}, "4:-1 2:0 1:1"],
  ["divisor-zeta", {a: ["-8", "-5", "6", "3", "-9223372036854775808", "7", "-6", "6", "-1", "-4", "5"], zero: "0", modulus: "0"}, "EXC overflow_error"],
  ["divisor-zeta", {a: ["4611686018427387904", "9", "-3", "8", "-6", "-3", "8", "-9", "9", "3"], zero: "-2", modulus: "0"}, "4611686018427387904 4611686018427387913 4611686018427387901 4611686018427387921 4611686018427387898 4611686018427387907 4611686018427387912 4611686018427387912 4611686018427387910 4611686018427387910 | -2"],
  ["divisor-zeta", {a: ["-9", "10", "-10", "6", "-10", "3", "-4", "-5", "-2", "-9", "10", "2"], zero: "1", modulus: "2"}, "1 1 1 1 1 0 1 0 1 0 1 0 | 1"],
  ["divisor-zeta", {a: ["-7", "7", "4", "-9", "-9", "3", "4611686018427387904", "-3", "8", "2"], zero: "-4", modulus: "998244353"}, "998244346 0 998244350 998244344 998244337 7 732135147 998244341 5 998244346 | 998244349"],
  ["divisor-zeta", {a: ["9223372036854775807", "9223372036854775807", "5", "7", "9223372036854775807"], zero: "4", modulus: "2147483647"}, "1 2 6 9 2 | 4"],
  ["divisor-zeta", {a: ["-7", "1", "9", "-9", "4", "-3", "5", "5", "2"], zero: "1", modulus: "2147483647"}, "2147483640 2147483641 2 2147483632 2147483644 0 2147483645 2147483637 4 | 1"],
  ["divisor-zeta", {a: ["5", "6", "-5", "-3", "-5", "-4", "10"], zero: "-9", modulus: "12"}, "5 11 0 8 0 2 3 | 3"],
  ["divisor-mobius", {a: ["-4", "-3", "-9223372036854775808", "-5", "10", "9223372036854775807", "8", "3"], zero: "2", modulus: "0"}, "EXC overflow_error"],
  ["divisor-mobius", {a: ["9223372036854775807", "6", "8", "3", "2", "-5", "9", "2", "5", "-4", "10"], zero: "-6", modulus: "0"}, "9223372036854775807 -9223372036854775801 -9223372036854775799 -3 -9223372036854775805 9223372036854775788 -9223372036854775798 -1 -3 9223372036854775795 -9223372036854775797 | -6"],
  ["divisor-mobius", {a: ["1", "-4", "6", "-7"], zero: "-10", modulus: "2"}, "1 1 1 1 | 0"],
  ["divisor-mobius", {a: ["4", "0", "-9"], zero: "6", modulus: "0"}, "4 -4 -13 | 6"],
  ["divisor-mobius", {a: ["6", "-10"], zero: "1", modulus: "1"}, "0 0 | 0"],
  ["divisor-mobius", {a: ["4611686018427387904"], zero: "2", modulus: "1"}, "0 | 0"],
  ["divisor-mobius", {a: ["9223372036854775807", "9", "1", "-2", "0", "5", "-4"], zero: "10", modulus: "12"}, "7 2 6 1 5 2 1 | 10"],
  ["multiple-zeta", {a: ["-7", "-6", "9", "2", "-6", "-3", "9223372036854775807", "9223372036854775807"], zero: "9", modulus: "0"}, "EXC overflow_error"],
  ["multiple-zeta", {a: ["-1", "-2", "1", "-10", "-5", "-8", "10", "3037000499", "-5", "-9"], zero: "-7", modulus: "2147483647"}, "889516823 889516823 2147483635 889516842 2147483633 2147483639 10 889516852 2147483642 2147483638 | 2147483640"],
  ["multiple-zeta", {a: ["6", "3", "-1", "2", "-2", "-3037000500", "4611686018427387904", "3", "-5", "-1"], zero: "-9", modulus: "998244353"}, "689867718 955976919 955976906 5 998244350 955976912 732135154 3 998244348 998244352 | 998244344"],
  ["multiple-zeta", {a: ["3", "-3037000500", "-2", "-6", "-5", "-4", "7", "-3037000500"], zero: "-9", modulus: "0"}, "-6074001007 -6074001010 -6 -3037000506 -5 -4 7 -3037000500 | -9"],
  ["multiple-zeta", {a: ["-5"], zero: "4611686018427387904", modulus: "12"}, "7 | 4"],
  ["multiple-zeta", {a: ["4", "8", "-9223372036854775808", "7", "5", "-9223372036854775808"], zero: "2", modulus: "0"}, "EXC overflow_error"],
  ["multiple-zeta", {a: ["9223372036854775807", "9223372036854775807", "5", "7", "9223372036854775807"], zero: "4", modulus: "2147483647"}, "15 8 5 7 1 | 4"],
  ["multiple-mobius", {a: ["3", "1", "8", "7", "-7", "3", "-6", "-6", "4", "-9223372036854775808"], zero: "-9", modulus: "0"}, "EXC overflow_error"],
  ["multiple-mobius", {a: ["6", "3", "-1", "2", "-2", "-3037000500", "4611686018427387904", "3", "-5", "-1"], zero: "-9", modulus: "998244353"}, "223841763 42267443 42267445 998244352 998244352 955976912 732135154 3 998244348 998244352 | 998244344"],
  ["multiple-mobius", {a: ["-5", "5"], zero: "-1", modulus: "0"}, "-10 5 | -1"],
  ["multiple-mobius", {a: ["9223372036854775807", "9", "1", "-2", "0", "5", "-4"], zero: "10", modulus: "12"}, "6 6 8 10 0 5 8 | 10"],
  ["multiple-mobius", {a: [], zero: "9", modulus: "2147483647"}, " | 9"],
  ["multiple-mobius", {a: ["4611686018427387904"], zero: "2", modulus: "1"}, "0 | 0"],
  ["multiple-mobius", {a: ["-3037000500", "10", "-10", "10", "10", "-5", "7", "-9223372036854775808", "-1"], zero: "0", modulus: "2147483647"}, "1257966772 5 2147483643 12 10 2147483642 7 2147483645 2147483646 | 0"],
  ["dirichlet", {a: ["2", "9223372036854775807", "-2", "3"], b: ["7", "-9223372036854775808", "-5", "-5", "0"], modulus: "0"}, "EXC overflow_error"],
  ["dirichlet", {a: ["-3037000500", "3037000499", "10", "-10", "-9", "-9", "-4", "-7", "6", "-4"], b: ["4", "-8", "7", "-6", "-1", "9", "-6", "-8", "1", "7", "3"], modulus: "0"}, "-12148002000 36444005996 -21259003460 -6074001032 3037000464 -6074001123 18222002984 6074001058 -3037000406 -24296003943 -9111001500"],
  ["dirichlet", {a: ["-5", "5"], b: ["4611686018427387904", "3037000499", "4611686018427387904", "7", "-10", "0", "9", "3", "4", "-6", "2"], modulus: "0"}, "EXC overflow_error"],
  ["dirichlet", {a: ["4", "0", "-9"], b: ["-2", "-5", "9223372036854775807", "-4", "-2", "-1", "-5", "6"], modulus: "0"}, "EXC overflow_error"],
  ["dirichlet", {a: ["-10", "5", "-4", "9223372036854775807", "-3", "-9", "5", "8", "7", "-7", "5"], b: ["-6", "7", "-10", "8", "-3", "5", "7", "5"], modulus: "2"}, "0 0 0 1 0 0 0 1 0 0 0"],
  ["dirichlet", {a: ["5", "6", "-5", "-3", "-5", "-4", "10"], b: ["-7", "6", "-5"], modulus: "12"}, "1 0 10 9 11 4 2"],
  ["dirichlet", {a: ["7", "8", "5", "3", "-3", "7", "-5", "5", "-1", "3"], b: ["5", "-3", "10", "-10", "-10", "-3037000500", "-9", "-9223372036854775808"], modulus: "998244353"}, "35 19 95 998244274 998244268 702372366 998244265 730795663 45 998244297"],
  ["gcd", {a: ["7", "-6", "9", "4", "-9", "4", "10", "-1", "3", "4", "4", "-10"], b: ["-3037000500", "-1", "1", "4", "4611686018427387904", "5", "-8", "2", "-10", "7", "6"], modulus: "0"}, "EXC overflow_error"],
  ["gcd", {a: ["-10", "3037000499", "-5", "-10", "-6", "-6", "9", "-5"], b: ["-1", "-3", "-3", "-4", "-9", "-10", "-6", "-7", "-8", "-3", "-5", "3037000499"], modulus: "0"}, "-118443018270 9223371948927235870 -15185002324 -45555007355 72 -18222002934 -54 35 0 0 0 0"],
  ["gcd", {a: ["-3037000500", "10", "10", "-3", "-1", "6", "2", "-3", "-6", "8", "-1", "-7"], b: ["1", "-3037000500", "-10", "-4", "6", "-7", "-5", "-10", "0", "8"], modulus: "998244353"}, "331802153 533302106 998244295 152 34 7 998244343 30 0 64 0 0"],
  ["gcd", {a: ["5", "-9", "-1", "-7"], b: ["1", "3", "-7", "9", "-3", "-1", "6"], modulus: "998244353"}, "72 998244240 8 998244290 0 0 0"],
  ["gcd", {a: [], b: ["-4", "-5", "9", "-10", "-1"], modulus: "0"}, "0 0 0 0 0"],
  ["gcd", {a: ["1", "6", "-10", "-6", "-4", "3", "9", "1", "10", "3037000499", "5"], b: ["-6"], modulus: "0"}, "-18222003084 0 0 0 0 0 0 0 0 0 0"],
  ["gcd", {a: ["-10", "5", "-4", "9223372036854775807", "-3", "-9", "5", "8", "7", "-7", "5"], b: ["-6", "7", "-10", "8", "-3", "5", "7", "5"], modulus: "2"}, "0 0 1 1 0 1 1 0 0 0 0"],
  ["lcm", {a: ["4611686018427387904", "-6", "-4", "5", "0", "1"], b: ["1", "1", "-1", "-5", "-10", "-2", "10", "9223372036854775807"], modulus: "0"}, "EXC overflow_error"],
  ["lcm", {a: ["-3037000500", "3037000499", "10", "-10", "-9", "-9", "-4", "-7", "6", "-4"], b: ["4", "-8", "7", "-6", "-1", "9", "-6", "-8", "1", "7", "3"], modulus: "0"}, "-12148002000 12148002004 -21259003390 106 3037000473 21259003386 18222003008 214 -3037000418 -3037000505 -9111001500"],
  ["lcm", {a: ["9"], b: ["9", "2", "-3", "9", "-5", "2", "-9", "1", "-4", "-8", "5"], modulus: "0"}, "81 18 -27 81 -45 18 -81 9 -36 -72 45"],
  ["lcm", {a: ["9", "-4", "0", "6"], b: ["10"], modulus: "12"}, "6 8 0 0"],
  ["lcm", {a: ["-3037000500", "10", "10", "-3", "-1", "6", "2", "-3", "-6", "8", "-1", "-7"], b: ["1", "-3037000500", "-10", "-4", "6", "-7", "-5", "-10", "0", "8"], modulus: "998244353"}, "955976912 188825747 422674320 295872056 744639700 617837048 211337197 549476702 54 364232990 998244352 295872214"],
  ["lcm", {a: ["9223372036854775807", "9", "1", "-2", "0", "5", "-4"], b: ["-10", "-2", "4", "-8", "3"], modulus: "12"}, "2 10 10 8 9 6 4"],
  ["lcm", {a: ["3", "-3037000500", "-2", "-6", "-5", "-4", "7", "-3037000500"], b: ["-8", "-8", "-6", "-5", "-4"], modulus: "0"}, "-24 48592007976 10 15185002611 48 18222003104 -56 63777010500"],
  ["primality", {n: "10502185504980095528"}, "0"],
  ["primality", {n: "16878640"}, "0"],
  ["primality", {n: "70352635757069"}, "0"],
  ["primality", {n: "259483167"}, "0"],
  ["primality", {n: "6295353648774757093"}, "0"],
  ["primality", {n: "3758210370012121669"}, "0"],
  ["primality", {n: "13463073147604588866"}, "0"],
  ["rho", {n: "0", seed: "7497839"}, "EXC invalid_argument"],
  ["rho", {n: "488743272237295616", seed: "9349831677252169498"}, "2 2 2 2 2 2 2 2 2 2 2 238644175897117"],
  ["rho", {n: "6156372155729025376", seed: "7497839"}, "2 2 2 2 2 7639 25184792494637"],
  ["rho", {n: "2510535597795730893", seed: "7497839"}, "3 836845199265243631"],
  ["rho", {n: "998244359987710471", seed: "7497839"}, "998244353 1000000007"],
  ["rho", {n: "2231032248", seed: "415091005194377837"}, "2 2 2 3 3 3 3 151 151 151"],
  ["rho", {n: "20397", seed: "7497839"}, "3 13 523"],
];
assert.equal(new Set(CPP.map(([id]) => id)).size, 21);
for (const [id, input, want] of CPP) assert.equal(raw(id, input), want, `${id} ${JSON.stringify(input)}`);

// ---- ページの例：すべて C++ と同じ値（最初の例は docs の使用例）------------------------------------------
global.ArithmeticConvolutionModel = Core; global.NTModular = NM; global.NTCSummatory = NS; global.NTCFactor = NF;
global.Figures = {LEGEND: {now: ["now", "いま見ている所"], changed: ["changed", "変わった所"]}};
let page; global.Viewer = {start: p => { page = p; }};
require(DIR + "app.js");
assert.equal(page.modes.length, 21);
const EXAMPLE_CPP = {
  "divisor-zeta": ["1 3 4 7 6 12 | 99", "1 2 2 3 2 4 2 4 3 4 2 6 | 0", "11 4 7 7 11 7 | 0", "9223372036854775806 -1 9223372036854775807 | 0"],
  "divisor-mobius": ["1 1 2 2 4 2 | 0", "1 1 1 1 1 1 1 1 1 1 1 1 | 0", "2 998244350 1 1 998244349 4 | 5", "9223372036854775807 -9223372036854775808 0 | 0"],
  "multiple-zeta": ["21 12 9 4 5 6 | 0", "12 6 4 3 2 2 1 1 1 1 1 1 | 0", "0 -9223372036854775808 1 | 99"],
  "multiple-mobius": ["1 2 3 4 5 6 | 0", "1 1 1 1 1 1 1 1 1 1 1 1 | 0", "-9223372036854775808 9223372036854775807 0 | 0"],
  dirichlet: ["1 2 2 3 2 4", "1 3 4 7 6 12 8 15", "-2 5 -3 4 2 2", "9223372030926249001 6074000998"],
  gcd: ["284 90 39 12 10 6", "8 5 2 6 0 7", "43 11 3 3 1 1 1 1"],
  lcm: ["6 27 34 65 42 125", "1 3 3 5 3 9 3 7 5 9 3 15", "9223372036854775806 -9223372036854775807 -9223372036854775806"],
  dirichlet_inverse: ["1 -1 -1 0 -1 1 -1 0 0 1", "1 -2 -3 0 -5 6 -7 0 0 10 -11 0", "-1 -2 0 -5 -3", "nullopt"],
  multiplicative_function_sum: ["0 1 2 2 3 2 4 2 4 3 4 | 0 1 3 5 8 10 14 16 20 23 27", "0 1 1 2 2 4 2 6 4 6 4 10 4 12 6 8 8 16 6 18 8 12 10 22 8 20 12 18 12 28 8 | 0 1 2 4 6 10 12 18 22 28 32 42 46 58 64 72 80 96 102 120 128 140 150 172 180 200 212 230 242 270 278", "0 1 -1 -1 0 -1 1 -1 0 0 1 -1 0 -1 1 1 0 -1 0 -1 0 1 1 -1 0 0 1 0 0 -1 -1 | 0 1 0 -1 -1 -2 -1 -2 -2 -2 -1 -2 -2 -3 -2 -1 -1 -2 -2 -3 -3 -2 -1 -2 -2 -2 -1 -1 -1 -2 -3", "0 1 3 4 7 6 12 8 15 13 18 12 28 14 24 24 31 18 39 20 42 32 36 24 60 31 42 40 56 30 72 32 63 48 54 48 91 38 60 56 90 42 96 44 84 78 72 48 124 57 93 72 98 54 120 72 120 80 90 60 168 | 0 1 4 8 15 21 33 41 56 69 87 99 127 141 165 189 220 238 277 297 339 371 407 431 491 522 564 604 660 690 762 794 857 905 959 1007 1098 1136 1196 1252 1342 1384 1480 1524 1608 1686 1758 1806 1930 1987 2080 2152 2250 2304 2424 2496 2616 2696 2786 2846 3014"],
  divisor_count_sum: ["27", "482", "140", "0"],
  summatory_totient: ["32 | 0", "3044 | 15", "3044 774 3044 | 11"],
  mertens: ["-1 | 2", "2 | 52", "-8 1 0 | 21"],
  square_free_counting: ["7", "61", "2192"],
  dirichlet_prefix_product: ["20:66 10:27 6:14 5:10 4:8 3:5 2:3 1:1", "100:1 50:1 33:1 25:1 20:1 16:1 14:1 12:1 11:1 10:1 9:1 8:1 7:1 6:1 5:1 4:1 3:1 2:1 1:1", "60:3014 30:762 20:339 15:189 12:127 10:87 8:56 7:41 6:33 5:21 4:15 3:8 2:4 1:1"],
  dirichlet_prefix_inverse: ["20:-3 10:-1 6:-1 5:-2 4:-1 3:-1 2:0 1:1", "100:100 50:50 33:33 25:25 20:20 16:16 14:14 12:12 11:11 10:10 9:9 8:8 7:7 6:6 5:5 4:4 3:3 2:2 1:1", "nullopt"],
  prime_counting: ["25 4", "430 430 168 16", "25 11 4 0"],
  prime_sum: ["100:1060 50:328 33:160 25:100 20:77 16:41 14:41 12:28 11:28 10:17 9:17 8:17 7:17 6:10 5:10 4:5 3:5 2:2 1:0", "1000:168 500:95 333:67 250:53 200:46 166:38 142:34 125:30 111:29 100:25 90:24 83:23 76:21 71:20 66:18 62:18 58:16 55:16 52:15 50:15 47:15 45:14 43:14 41:13 40:12 38:12 37:12 35:11 34:11 33:11 32:11 31:11 30:10 29:10 28:9 27:9 26:9 25:9 24:9 23:9 22:8 21:8 20:8 19:8 18:7 17:7 16:6 15:6 14:6 13:6 12:5 11:5 10:4 9:4 8:4 7:4 6:3 5:3 4:2 3:2 2:1 1:0", "3000:1160180025 1500:162330634 1000:49345379 750:21687143 600:11348904 500:7034986 428:4260645 375:2980501 333:2097414 300:1598425 272:1276797 250:932776 230:763285 214:609586 200:565065 187:412925 176:348123 166:290305 157:263736 150:216286 142:194085 136:155995 130:138834 125:122705 120:122705 115:122705 111:109936 107:98055 103:86606 100:65796 96:56387 93:56387 90:56387 88:48466 85:48466 83:48466 81:41577 78:35336 76:35336 75:35336 73:35336 71:30007 69:24966 68:24966 66:20477 65:20477 63:20477 62:20477 61:20477 60:16756 58:13275 57:13275 56:13275 55:13275 54:13275 53:13275 52:10466 51:10466 50:10466 49:10466 48:10466 47:10466 46:8257 45:8257 44:8257 43:8257 42:6408 41:6408 40:4727 39:4727 38:4727 37:4727 36:3358 35:3358 34:3358 33:3358 32:3358 31:3358 30:2397 29:2397 28:1556 27:1556 26:1556 25:1556 24:1556 23:1556 22:1027 21:1027 20:1027 19:1027 18:666 17:666 16:377 15:377 14:377 13:377 12:208 11:208 10:87 9:87 8:87 7:87 6:38 5:38 4:13 3:13 2:4 1:0"],
  "min25_sieve": ["100:3044 50:774 33:344 25:200 20:128 16:80 14:64 12:46 11:42 10:32 9:28 8:22 7:18 6:12 5:10 4:6 3:4 2:2 1:1", "1000:7069 500:3190 333:1988 250:1421 200:1098 166:876 142:727 125:623 111:542 100:482 90:425 83:379 76:344 71:314 66:292 62:267 58:247 55:231 52:217 50:207 47:188 45:182 43:170 41:160 40:158 38:146 37:142 35:131 34:127 33:123 32:119 31:113 30:111 29:103 28:101 27:95 26:91 25:87 24:84 23:76 22:74 21:70 20:66 19:60 18:58 17:52 16:50 15:45 14:41 13:37 12:35 11:29 10:27 9:23 8:20 7:16 6:14 5:10 4:8 3:5 2:3 1:1", "3000:-6 1500:-3 1000:2 750:-2 600:4 500:-6 428:0 375:-3 333:0 300:-5 272:-3 250:-1 230:1 214:0 200:-8 187:-3 176:-4 166:0 157:-2 150:0 142:-2 136:-1 130:-2 125:-1 120:-3 115:-5 111:-4 107:-3 103:-2 100:1 96:2 93:0 90:-2 88:-1 85:-3 83:-4 81:-4 78:-3 76:-3 75:-3 73:-4 71:-3 69:-1 68:-2 66:-1 65:0 63:-1 62:-1 61:-2 60:-1 58:0 57:-1 56:-2 55:-2 54:-3 53:-3 52:-2 51:-2 50:-3 49:-3 48:-3 47:-3 46:-2 45:-3 44:-3 43:-3 42:-2 41:-1 40:0 39:0 38:-1 37:-2 36:-1 35:-1 34:-2 33:-3 32:-4 31:-4 30:-3 29:-2 28:-1 27:-1 26:-1 25:-2 24:-2 23:-2 22:-1 21:-2 20:-3 19:-3 18:-2 17:-2 16:-1 15:-1 14:-2 13:-3 12:-2 11:-2 10:-1 9:-2 8:-2 7:-2 6:-1 5:-2 4:-1 3:-1 2:0 1:1"],
  multiplicative_summatory: ["100:482 50:207 33:123 25:87 20:66 16:50 14:41 12:35 11:29 10:27 9:23 8:20 7:16 6:14 5:10 4:8 3:5 2:3 1:1", "1000:823081 500:205883 333:91276 250:51482 200:33044 166:22707 142:16615 125:12840 111:10151 100:8299 90:6733 83:5645 76:4784 71:4137 66:3631 62:3172 58:2786 55:2496 52:2250 50:2080 47:1806 45:1686 43:1524 41:1384 40:1342 38:1196 37:1136 35:1007 34:959 33:905 32:857 31:794 30:762 29:690 28:660 27:604 26:564 25:522 24:491 23:431 22:407 21:371 20:339 19:297 18:277 17:238 16:220 15:189 14:165 13:141 12:127 11:99 10:87 9:69 8:56 7:41 6:33 5:21 4:15 3:8 2:4 1:1", "3000:2736188 1500:684182 1000:304192 750:171018 600:109500 500:76116 428:55802 375:42838 333:33816 300:27398 272:22602 250:19024 230:16154 214:13974 200:12232 187:10704 176:9450 166:8396 157:7560 150:6858 142:6162 136:5634 130:5154 125:4796 120:4386 115:4072 111:3788 107:3532 103:3278 100:3044 96:2806 93:2656 90:2480 88:2368 85:2230 83:2142 81:2020 78:1856 76:1772 75:1736 73:1660 71:1564 69:1470 68:1426 66:1328 65:1308 63:1228 62:1192 61:1162 60:1102 58:1028 57:1000 56:964 55:940 54:900 53:882 52:830 51:806 50:774 49:754 48:712 47:696 46:650 45:628 44:604 43:584 42:542 41:530 40:490 39:474 38:450 37:432 36:396 35:384 34:360 33:344 32:324 31:308 30:278 29:270 28:242 27:230 26:212 25:200 24:180 23:172 22:150 21:140 20:128 19:120 18:102 17:96 16:80 15:72 14:64 13:58 12:46 11:42 10:32 9:28 8:22 7:18 6:12 5:10 4:6 3:4 2:2 1:1"],
  primality: ["1", "0", "0", "0"],
  rho: ["1000000007 1000000009", "2 2 2 2 3 3 5 7 11", "3 5 17 257 641 65537 6700417", "4294967291 4294967291"],
};
for (const mode of page.modes) assert.deepEqual(mode.examples.map(ex => raw(mode.id, JSON.parse(JSON.stringify(ex.input)))), EXAMPLE_CPP[mode.id], mode.id);
assert.equal(Object.keys(EXAMPLE_CPP).length, 21);
// 変換と畳み込みは、画面と同じ関数（app.js）を通しても同じ値
for (const mode of page.modes) if (CORE_IDS.has(mode.id)) for (const ex of mode.examples) {
  const out = mode.run(JSON.parse(JSON.stringify(ex.input))), want = raw(mode.id, ex.input);
  assert.equal(CONV.has(mode.id) ? out.result.values : `${out.result.values} | ${out.result.zero}`, want.replace(/^ \| /, "（空） | ") || "（空）", mode.id);
}

// ---- 素朴な別実装との乱択比較 ---------------------------------------------------------------------
const LIMIT = 3600;
const factor = n => { const f = []; for (let p = 2; p * p <= n; p++) if (n % p === 0) { let e = 0; while (n % p === 0) { n /= p; e++; } f.push([p, e]); } if (n > 1) f.push([n, 1]); return f; };
const isPrime = n => n >= 2 && factor(n).length === 1 && factor(n)[0][1] === 1;
const divisors = n => range(n).map(i => i + 1).filter(d => n % d === 0);
const mu = n => (n === 1 ? 1 : factor(n).some(([, e]) => e > 1) ? 0 : factor(n).length % 2 ? -1 : 1);
const MU = range(LIMIT + 1).map(n => (n ? mu(n) : 0)), PRIME = range(LIMIT + 1).map(isPrime);
const PHI = range(LIMIT + 1).map(n => factor(n).reduce((r, [p, e]) => r * (p - 1) * p ** (e - 1), n ? 1 : 0));
const TAU = range(LIMIT + 1).map(n => (n ? divisors(n).length : 0));
const quotients = n => [...new Set(range(n).map(i => Math.floor(n / (i + 1))))].sort((a, b) => b - a);
const prefixAt = (values, n) => { const pre = [0n]; for (let k = 1; k <= n; k++) pre.push(pre[k - 1] + values[k]); return quotients(n).map(q => `${q}:${pre[q]}`).join(" "); };
const MULT = {phi: n => PHI[n], tau: n => TAU[n], sigma: n => divisors(n).reduce((a, b) => a + b, 0), mu: n => MU[n], id: n => n, one: () => 1};
const PREFIX = {one: () => 1, id: n => n, square: n => n * n, epsilon: n => (n === 1 ? 1 : 0), mobius: n => MU[n], double: () => 2};
const pickN = (hi, small = 40) => (random(4) ? between(0, small) : random(3) ? between(0, hi) : hi);
for (let t = 0; t < 120; t++) {
  const n = pickN(3000);
  assert.equal(raw("divisor_count_sum", {n: S(n)}), S(TAU.slice(1, n + 1).reduce((a, b) => a + b, 0)));
}
for (const [id, table] of [["summatory_totient", PHI], ["mertens", MU]]) for (let t = 0; t < 120; t++) {
  const P = between(1, random(2) ? 60 : 3000), xs = range(between(0, 8)).map(() => pickN(3000, 200));
  const want = xs.map(x => S(table.slice(1, x + 1).reduce((a, b) => a + b, 0))).join(" ");
  assert.equal(raw(id, {precompute: S(P), ops: xs.map(x => ["query", x])}).split(" | ")[0], want, `${id} ${P} ${xs}`);
}
for (let t = 0; t < 120; t++) {
  const n = pickN(3000, 200), qs = n ? quotients(n) : [], xs = range(between(0, 8)).map(() => (qs.length && random(5) ? qs[random(qs.length)] : between(0, 3000)));
  const pi = x => PRIME.slice(0, x + 1).filter(Boolean).length;
  const want = xs.some(x => x && !qs.includes(x)) ? "EXC invalid_argument" : [n, ...xs].map(x => S(pi(x))).join(" ");
  assert.equal(raw("prime_counting", {n: S(n), ops: xs.map(x => ["count_quotient", x])}), want, `prime_counting ${n} ${xs}`);
}
for (let t = 0; t < 120; t++) {
  const limit = between(0, 60), kind = Object.keys(MULT)[random(6)], values = range(limit + 1).map(n => (n ? MULT[kind](n) : 0));
  let s = 0; const prefix = values.map(v => (s += v));
  assert.equal(raw("multiplicative_function_sum", {limit, kind}), `${values.join(" ")} | ${prefix.join(" ")}`, `${kind} ${limit}`);
}
for (let t = 0; t < 120; t++) {
  const n = pickN(3600);
  assert.equal(raw("square_free_counting", {n: S(n)}), S(range(n).filter(i => MU[i + 1] !== 0).length));
}
const dirichlet = (f, g, n) => { const h = Array(n + 1).fill(0n); for (let i = 1; i <= n; i++) for (let j = 1; i * j <= n; j++) h[i * j] += f[i] * g[j]; return h; };
const table = (kind, n) => range(n + 1).map(k => (k ? BigInt(PREFIX[kind](k)) : 0n));
const inverse = f => { // f(1) = ±1 のとき f * g = ε となる g（整数）
  if (f[1] !== 1n && f[1] !== -1n) return null;
  const g = Array(f.length).fill(0n); g[1] = f[1];
  for (let n = 2; n < f.length; n++) { let s = 0n; for (let d = 2; d <= n; d++) if (n % d === 0) s += f[d] * g[n / d]; g[n] = -s * f[1]; }
  return g;
};
for (let t = 0; t < 120; t++) {
  const n = pickN(1000, 60), f = Object.keys(PREFIX)[random(6)], g = Object.keys(PREFIX)[random(6)];
  assert.equal(raw("dirichlet_prefix_product", {n: S(n), f, g}), prefixAt(dirichlet(table(f, n), table(g, n), n), n), `${f} * ${g} ${n}`);
  const h = Object.keys(PREFIX)[random(6)], inv = inverse(table(h, Math.max(n, 1)));
  assert.equal(raw("dirichlet_prefix_inverse", {n: S(n), f: h}), inv ? prefixAt(inv, n) : n ? "nullopt" : "", `inverse ${h} ${n}`);
}
for (let t = 0; t < 200; t++) {
  const k = between(0, 30), f = range(k).map(i => BigInt(i ? between(-5, 5) : [1, -1, 1, -1, 2, 0, -3][random(7)]));
  const g = inverse([0n, ...f]);
  assert.equal(raw("dirichlet_inverse", {f: f.map(S)}), !k ? "" : g ? g.slice(1).join(" ") : "nullopt", `dirichlet_inverse ${f}`);
  if (g) { const e = dirichlet([0n, ...f], g, k); assert.ok(e.slice(1).every((x, i) => x === (i ? 0n : 1n)), "f * g = ε"); }
}
for (let t = 0; t < 120; t++) {
  const n = pickN(3000, 200), w = random(3), values = range(n + 1).map(p => (PRIME[p] ? BigInt(p) ** BigInt(w) : 0n));
  assert.equal(raw("prime_sum", {n: S(n), weight: S(w)}), prefixAt(values, n), `prime_sum ${n} ${w}`);
}
for (const id of ["min25_sieve", "multiplicative_summatory"]) for (let t = 0; t < 80; t++) {
  const n = pickN(3000, 200), kind = Object.keys(MULT)[random(6)];
  assert.equal(raw(id, {n: S(n), kind}), prefixAt(range(n + 1).map(k => BigInt(k ? MULT[kind](k) : 0)), n), `${id} ${kind} ${n}`);
}
// 64 ビットの素数判定と素因数分解：小さい数は試し割り、大きい数は小さい素数の積と既知の素数で
const U64 = (1n << 64n) - 1n;
for (let n = 0; n <= 3000; n++) assert.equal(raw("primality", {n: S(n)}), PRIME[n] ? "1" : "0", `primality ${n}`);
const BIG_PRIMES = ["1000000007", "1000000009", "998244353", "4294967291", "4294967311", "18446744073709551557", "9223372036854775783", "2305843009213693951"];
for (const p of BIG_PRIMES) assert.equal(raw("primality", {n: p}), "1", p);
for (const n of ["3215031751", "3825123056546413051", "341550071728321", "18446744073709551615", "4294967297", "561", "1000000016000000063"]) assert.equal(raw("primality", {n}), "0", n);
for (let t = 0; t < 120; t++) {
  const n = BigInt(between(1, 1e6)) * BigInt(between(1, 1e6)), seedText = S(between(0, 1e9));
  const want = factor(Number(n)).flatMap(([p, e]) => range(e).map(() => S(p))).join(" ");
  assert.equal(raw("rho", {n: S(n), seed: seedText}), want, `rho ${n}`);
}
for (let t = 0; t < 40; t++) {
  const a = BIG_PRIMES[random(BIG_PRIMES.length)], b = BIG_PRIMES[random(4)], n = BigInt(a) * BigInt(b);
  if (n > U64) continue;
  assert.equal(raw("rho", {n: S(n), seed: S(t)}), [a, b].sort((x, y) => (BigInt(x) < BigInt(y) ? -1 : 1)).join(" "), `rho ${a} × ${b}`);
}

// ---- 旧ページのテストが確かめていた入力（C++ の出力）----------------------------------------------------
// number_theory_extensions のブラウザのテスト：Min_25 で τ の総和（旧ページの kind "divisors"）
assert.equal(raw("min25_sieve", {n: "10", kind: "tau"}).split(" ")[0], "10:27");
// b_12_15 のブラウザのテスト：Mertens と素数の個数の使用例
assert.equal(raw("mertens", {precompute: "4", ops: [["query", 10]]}), "-1 | 2");
assert.equal(raw("prime_counting", {n: "100", ops: [["count_quotient", 10]]}), "25 4");

// ---- 入力の誤り（C++ が例外を投げる入力と、図の大きさの上限）-------------------------------------------
const ERRORS = [
  ["divisor_count_sum", {n: "3001"}, /0〜3000/],
  ["divisor_count_sum", {n: "1.5"}, /整数にしてください/],
  ["summatory_totient", {precompute: "0", ops: [["query", 5]]}, /invalid_argument/],
  ["summatory_totient", {precompute: "5", ops: [["query", 3001]]}, /1 番目の操作/],
  ["summatory_totient", {precompute: "5", ops: range(9).map(() => ["query", 1])}, /0〜8 個/],
  ["mertens", {precompute: "-1", ops: []}, /invalid_argument/],
  ["mertens", {precompute: "5", ops: [["find", 1]]}, /名前が分かりません/],
  ["prime_counting", {n: "100", ops: [["count_quotient", 30]]}, /floor\(N\/i\) の形ではありません（C\+\+ は invalid_argument/],
  ["prime_counting", {n: "3001", ops: []}, /0〜3000/],
  ["multiplicative_function_sum", {limit: -1, kind: "phi"}, /invalid_argument/],
  ["multiplicative_function_sum", {limit: 61, kind: "phi"}, /60/],
  ["multiplicative_function_sum", {limit: 5, kind: "lambda"}, /phi \/ tau/],
  ["square_free_counting", {n: "3601"}, /0〜3600/],
  ["dirichlet_prefix_product", {n: "1001", f: "one", g: "one"}, /0〜1000/],
  ["dirichlet_prefix_product", {n: "10", f: "two", g: "one"}, /one \/ id/],
  ["dirichlet_inverse", {f: Array(31).fill("1")}, /0〜30 個/],
  ["dirichlet_inverse", {f: ["1", "-1000000000000000001"]}, /−10\^18〜10\^18/],
  ["dirichlet_prefix_inverse", {n: "1001", f: "one"}, /0〜1000/],
  ["prime_sum", {n: "3001", weight: "1"}, /0〜3000/],
  ["prime_sum", {n: "10", weight: "3"}, /重みは/],
  ["min25_sieve", {n: "3001", kind: "phi"}, /0〜3000/],
  ["multiplicative_summatory", {n: "10", kind: "x"}, /phi \/ tau/],
  ["primality", {n: "18446744073709551616"}, /2\^64 − 1/],
  ["primality", {n: "-1"}, /0〜2\^64 − 1/],
  ["rho", {n: "0", seed: "1"}, /invalid_argument/],
  ["rho", {n: "12", seed: "18446744073709551616"}, /seed/],
];
for (const [id, input, pattern] of ERRORS) assert.throws(() => model(id).run(id, input), pattern, id);
for (const m of [NS, NF]) assert.throws(() => m.run("unknown_mode", {}), /未対応の図解/);
for (const id of ["divisor-zeta", "divisor-mobius", "multiple-mobius", "lcm"]) assert.equal(coreRaw(id, {a: ["9223372036854775807", "-9223372036854775808", "1"], ...(CONV.has(id) ? {b: ["1", "0", "-1"]} : {zero: "0"}), modulus: "0"}), "EXC overflow_error", id);
assert.equal(coreRaw("dirichlet", {a: ["3037000500"], b: ["3037000500"], modulus: "0"}), "EXC overflow_error");

// ---- 手順の記録はそれぞれ別の値（後の手順を作るときに前の手順を書き換えない）-------------------------
function objects(x, out = new Set()) { if (x && typeof x === "object" && !out.has(x)) { out.add(x); for (const v of Object.values(x)) objects(v, out); } return out; }
for (const mode of page.modes) {
  if (CORE_IDS.has(mode.id)) continue;
  const input = JSON.parse(JSON.stringify(mode.examples[0].input)), out = model(mode.id).run(mode.id, input), first = JSON.stringify(out.steps);
  for (let i = 1; i < out.steps.length; i++) { const a = objects(out.steps[i - 1]); for (const o of objects(out.steps[i])) assert.ok(!a.has(o), `${mode.id}: step ${i} shares an object with step ${i - 1}`); }
  assert.equal(JSON.stringify(model(mode.id).run(mode.id, input).steps), first, `${mode.id}: running twice gives the same steps`);
}

console.log(`number_theory_convolution variants model: ${CPP.length} C++ fixtures, ${Object.values(EXAMPLE_CPP).flat().length} examples, ${runs} runs, ${steps} steps; ok`);
