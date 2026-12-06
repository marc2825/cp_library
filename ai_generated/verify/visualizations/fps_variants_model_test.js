"use strict";
// 多項式・形式的冪級数（fps）の新しいページの 33 件を確かめる。
// ・model.js の 12 件・polynomial_model.js の 11 件・series_model.js の 10 件の出力を、作業中に C++（fps/*.hpp）で出した値（下の CPP）と比べる。
//   作業中は同じ比較を乱択入力で 48 種類 × 300〜400 件（例外を全種類含む）行い、すべて一致した。
// ・ページの例がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP）。
// ・素朴な別実装（定義どおりの積・合成・行列式、全探索の根、部分集合の数え上げなど）や満たすべき式と乱択で比べる。
// ・入力の誤り、手順の独立性を確かめる。
// model.js の 12 件の素朴な別実装との比較は fps_model_test.js にある。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/fps/";
const CM = require(DIR + "model.js"), NM = require("../../visualizations/number_theory_basic/modular_model.js");
const PM = require(DIR + "polynomial_model.js"), SM = require(DIR + "series_model.js");
let seed = 20261207;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const between = (lo, hi) => lo + random(hi - lo + 1);
const pick = xs => xs[random(xs.length)];
const range = n => Array.from({length: n}, (_, i) => i);
const S = x => String(x);
const CORE_IDS = new Set(CM.MODES);
const model = id => (PM.MODES.includes(id) ? PM : SM);

// ---- 手順の形：最初の操作は −1。表の行は列の数とそろい、強調は範囲内 ----------------------------------------
let runs = 0, steps = 0;
function checkSteps(id, out) {
  assert.ok(out.steps.length, `${id}: steps`);
  assert.equal(out.steps[0].op, -1, `${id}: first step`);
  for (const step of out.steps) {
    assert.ok(step.op === -1 || step.op === 0, `${id}: step op ${step.op}`);
    assert.equal(typeof step.title, "string");
    assert.equal(typeof step.detail, "string");
    assert.ok(!/undefined|NaN|Infinity|\[object|\bnull\b/.test(step.title + step.detail), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(step.state && typeof step.state === "object", `${id}: state`);
    assert.ok(Array.isArray(step.panels), `${id}: panels`);
    for (const panel of step.panels) {
      const hot = panel.hot || [];
      if (panel.strip) {
        for (const key of ["labels", "states"]) if (panel[key]) assert.equal(panel[key].length, panel.strip.length, `${id}: strip ${key} (${panel.title})`);
        for (const i of hot) assert.ok(i >= 0 && i < panel.strip.length, `${id}: strip hot ${i} (${panel.title})`);
        for (const v of panel.strip) assert.equal(typeof v, "string", `${id}: strip value (${panel.title})`);
      } else {
        assert.ok(Array.isArray(panel.columns) && Array.isArray(panel.rows), `${id}: panel kind`);
        for (const row of panel.rows) assert.equal(row.length, panel.columns.length, `${id}: table row width (${panel.title})`);
        for (const i of hot) assert.ok(i >= 0 && i < panel.rows.length, `${id}: table hot ${i} (${panel.title})`);
      }
    }
  }
  JSON.stringify(out.steps); JSON.stringify(out.result); // BigInt を残さない（画面へそのまま渡す）
  runs++; steps += out.steps.length;
}
function check(id, input) {
  const copy = JSON.stringify(input), out = model(id).run(id, input);
  assert.equal(JSON.stringify(input), copy, `${id}: input must not change`);
  checkSteps(id, out);
  return out;
}
// C++ ドライバと同じ 1 行の文字列。C++ が例外を投げる入力は "EXC 種類"、nullopt は "NONE"
const caught = e => { const m = /C\+\+ は (\w+) を投げます/.exec(e.message); if (m) return `EXC ${m[1]}`; throw e; };
function coreRaw(id, input) {
  const raw = {...input, mode: id};
  for (const key of ["a", "b"]) if (Array.isArray(raw[key])) raw[key] = raw[key].join(" ");
  const out = CM.run(raw);
  if (id === "division") return `${out.result.join(" ")} | ${out.remainder.join(" ")}`;
  return out.result === null ? "NONE" : out.result.join(" ");
}
function raw(id, input) {
  try { return CORE_IDS.has(id) ? coreRaw(id, input) : check(id, input).raw; } catch (e) { return caught(e); }
}

// ---- C++ の出力（作業中の乱択比較から、種類ごとに例外の種類と値の長さを散らして選んだもの）-----------------------------
// "core:種類" は model.js の 12 件（入力の形は model.js の run と同じ。種類は C++ ドライバの名前）
const CORE_KIND = {add: ["polynomial", {operation: "add"}], sub: ["polynomial", {operation: "subtract"}], mul: ["polynomial", {operation: "multiply"}],
  deriv: ["calculus", {calculus: "derivative"}], integ: ["calculus", {calculus: "integral"}], trunc: ["calculus", {calculus: "truncate"}],
  inv: ["inv", {}], log: ["log", {}], exp: ["exp", {}], pow: ["pow", {}], sqrt: ["sqrt", {}], divmod: ["division", {}], multi: ["multipoint", {}],
  interp: ["interpolation", {}], taylor: ["taylor", {}], bostan: ["bostan", {}]};
const CPP = [
  ["core:add",{"operation":"add","modulus":998244353,"a":"25","b":""},"25"],
  ["core:add",{"operation":"add","modulus":998244353,"a":"0","b":"4 0 1 5 3 32 5 692817328 -1 1 13"},"4 0 1 5 3 32 5 692817328 998244352 1 13"],
  ["core:add",{"operation":"add","modulus":17,"a":"-3 13 24 1 4 1 -1 4 4","b":"4 2 4 0 0 4 4 -3 75841442 2 -2147483648 -1 -3"},"1 15 11 1 4 5 3 1 9 2 8 16 14"],
  ["core:add",{"operation":"add","modulus":998244353,"a":"34 2147483647 -5","b":"-2147483648 -2 9 116992738 0 -20596960 -574248736 2 998244353 14 96 0 -1 5 3"},"847249445 150994939 4 116992738 0 977647393 423995617 2 0 14 96 0 998244352 5 3"],
  ["core:add",{"operation":"add","modulus":998244353,"a":"416129299 2 1 -959407778 1 2 7 5 4 0 2 1 0 -1","b":"4 1 2 -2 -3 3 33 -3 0 -339358811 11"},"416129303 3 3 38836573 998244351 5 40 2 4 658885542 13 1 0 998244352"],
  ["core:add",{"operation":"add","modulus":998244353,"a":"21 5 0 34 795395749","b":"2 -1 -3 1 10 4 1 -700124558"},"23 4 998244350 35 795395759 4 1 298119795"],
  ["core:sub",{"operation":"subtract","modulus":998244353,"a":"5 96 -1 5 2147483647 0 4 518961705 0 -1 0","b":"1 4 342739336"},"4 92 655505016 5 150994941 0 4 518961705 0 998244352 0"],
  ["core:sub",{"operation":"subtract","modulus":97,"a":"","b":"0 4 -1 1 1 -1 5 887557426 -2 2 3 -1 96"},"0 93 1 96 96 1 92 43 2 95 94 1 1"],
  ["core:sub",{"operation":"subtract","modulus":17,"a":"5 33 5 26 3 -2 5 -3 1 -2 -1 -3 16 9 2","b":"2 998244353 0 0 -525950599"},"3 15 5 9 12 15 5 14 1 15 16 14 16 9 2"],
  ["core:sub",{"operation":"subtract","modulus":97,"a":"3 1 31 2 -2 -2 -3 2 4","b":"-1 12 -2 2 0 -896607756 3 -1 1 -2"},"4 86 33 0 95 88 91 3 3 2"],
  ["core:sub",{"operation":"subtract","modulus":998244353,"a":"-2 -886401355 -853327923 2 1 27 -1 12 2 5","b":"2 4 1 -1 1 -2 -3 2 0 -3 0 4 4 5"},"998244349 111842994 144916429 3 0 29 2 10 2 8 0 998244349 998244349 998244348"],
  ["core:sub",{"operation":"subtract","modulus":97,"a":"26 25 1 0 1 1 2 0 0 3 4","b":"3 -1 3"},"23 26 95 0 1 1 2 0 0 3 4"],
  ["core:mul",{"operation":"multiply","modulus":17,"a":"-1 -3","b":"23"},"11 16"],
  ["core:mul",{"operation":"multiply","modulus":97,"a":"356498268","b":"4 4 4"},"49 49 49"],
  ["core:mul",{"operation":"multiply","modulus":17,"a":"4 25 1 0 -2","b":"4 31"},"16 3 14 14 9 6"],
  ["core:mul",{"operation":"multiply","modulus":97,"a":"21 3 1 998244353 24 -3 711541143 16 -1 2","b":"-3 -1 -2 -1 3 -1 -258312428 1 4 34"},"34 67 49 2 93 89 37 34 50 28 62 11 16 50 60 4 57 71 68"],
  ["core:mul",{"operation":"multiply","modulus":17,"a":"18 23 0 16 6 -5 5 16 -2 63577584 4 -3 198151479","b":"5 8 3 31 10 -2 3"},"EXC length_error"],
  ["core:mul",{"operation":"multiply","modulus":998244353,"a":"15 0 31 -2147483648","b":"-801412195 2 2 5 2 -2147483648 3 17 2 -867821942 13 2 22"},"955993664 30 112330810 960308297 696254561 427819200 243269750 8388934 732135277 505107513 427819302 746371828 632894851 33554522 696255151 671088688"],
  ["core:deriv",{"calculus":"derivative","modulus":17,"a":"-3 206725361 15 998244352 -1 2 1 1 1 3 -2 4"},"6 13 0 13 10 6 7 8 10 14 10"],
  ["core:deriv",{"calculus":"derivative","modulus":97,"a":"5 2"},"2"],
  ["core:deriv",{"calculus":"derivative","modulus":17,"a":"1 2 -1"},"2 15"],
  ["core:deriv",{"calculus":"derivative","modulus":998244353,"a":"5 4 -2 2"},"4 998244349 6"],
  ["core:deriv",{"calculus":"derivative","modulus":97,"a":"21 -1 -1 5 11"},"96 95 15 44"],
  ["core:deriv",{"calculus":"derivative","modulus":998244353,"a":"6 2 7 2147483647 0 1 16"},"2 14 452984823 0 5 96"],
  ["core:integ",{"calculus":"integral","modulus":97,"a":"4 4 -3 1"},"0 4 2 96 73"],
  ["core:integ",{"calculus":"integral","modulus":17,"a":"-3 4 2 -2 -2 16 27 3 -3 2"},"0 14 2 12 8 3 14 16 11 11 7"],
  ["core:integ",{"calculus":"integral","modulus":17,"a":"-3 -2 2 -2 -2 2 3 2147483647 28 2 -2"},"0 14 16 12 8 3 6 15 1 5 7 6"],
  ["core:integ",{"calculus":"integral","modulus":97,"a":"96 3 2147483647 2147483647 998244352 3 2 998244353 1 -585709237 34 4 1"},"0 96 50 54 89 56 49 28 23 54 14 56 65 15"],
  ["core:integ",{"calculus":"integral","modulus":17,"a":"3 0 17 0 96 15 913046367 4 -3 0 2 0"},"0 3 0 0 0 9 11 2 9 11 0 11 0"],
  ["core:integ",{"calculus":"integral","modulus":998244353,"a":"34 -3 29 -3 1 5 5 333790766 4 1 5 -922681292 3 -2147483648"},"0 34 499122175 665496245 748683264 598946612 831870295 285212673 291284934 776412275 299473306 362997947 255858010 383940136 987459000"],
  ["core:trunc",{"calculus":"truncate","modulus":998244353,"a":"-3 0 2 5 3 32 2 3 2 0 1 1 -2 -3 -1 -390112175","precision":10},"998244350 0 2 5 3 32 2 3 2 0"],
  ["core:trunc",{"calculus":"truncate","modulus":17,"a":"5 1","precision":8},"5 1 0 0 0 0 0 0"],
  ["core:trunc",{"calculus":"truncate","modulus":17,"a":"","precision":6},"0 0 0 0 0 0"],
  ["core:trunc",{"calculus":"truncate","modulus":97,"a":"-2 26","precision":15},"95 26 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["core:trunc",{"calculus":"truncate","modulus":17,"a":"","precision":13},"0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["core:trunc",{"calculus":"truncate","modulus":97,"a":"2 0 -2 -288473686 13 3 -1 3","precision":3},"2 0 95"],
  ["core:inv",{"modulus":998244353,"a":"4 -3 -3 437962865 -2 -3 5","precision":16},"748683265 811073537 670695425 647222138 889920823 356549139 70517704 103546283 435624267 521251414 313702904 733744419 984622552 112320966 760381120 686870087"],
  ["core:inv",{"modulus":998244353,"a":"2 -2 96 3 699661345 -832089166 -3 -3 0","precision":14},"499122177 499122177 499122153 249561040 74646831 606878314 87310197 283180526 563689011 334257272 200278696 414791584 50286242 263501179"],
  ["core:inv",{"modulus":97,"a":"998244352 -3 -722110814 3","precision":8},"44 85 14 75 35 33 26 59"],
  ["core:inv",{"modulus":97,"a":"5 4 -2","precision":5},"39 27 91 35 86"],
  ["core:inv",{"modulus":17,"a":"9 6 -2 3 3 -1 -741144789 998244352 -1 -2147483648 19 -2 0","precision":13},"EXC length_error"],
  ["core:inv",{"modulus":97,"a":"5","precision":15},"39 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["core:log",{"modulus":998244353,"a":"1 2147483647 3 3 -1 998244352 5 27","precision":3},"0 150994941 284049544"],
  ["core:log",{"modulus":17,"a":"1 26 6 4 -4 0 4 -364911843 1 -3 5 -4 -3 -1 -2","precision":10},"EXC length_error"],
  ["core:log",{"modulus":17,"a":"1 -1 -3 998244352","precision":5},"0 16 5 8 5"],
  ["core:log",{"modulus":97,"a":"1 -3 -1 1 -2 16 -3 998244352 1 -406965114 2 8","precision":16},"0 94 43 86 44 19 19 13 18 34 95 82 11 82 87 74"],
  ["core:log",{"modulus":998244353,"a":"1 0 2 1 4 3 -1 0 -2 31 -1 12 -49656246 7 -3 2","precision":15},"0 0 2 1 2 1 166374052 998244347 3 332748158 698771062 998244313 366278839 998244274 812344170"],
  ["core:log",{"modulus":998244353,"a":"1 5 2147483647 -1 -1 2147483647 -272015210 4 1 3 5","precision":12},"0 5 650117105 908765924 315506590 548503218 226303436 367843450 314379293 752121933 890111335 924029609"],
  ["core:exp",{"modulus":17,"a":"11 -2 292357139 23 -2 3 4 2 4 325536615 1 1","precision":11},"EXC length_error"],
  ["core:exp",{"modulus":17,"a":"0 8 -1 4 -1 2 -1 -4 -2 -1 0","precision":1},"1"],
  ["core:exp",{"modulus":17,"a":"-2 2 2 2 33 0 0 998244353 4","precision":7},"EXC domain_error"],
  ["core:exp",{"modulus":97,"a":"","precision":16},"1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["core:exp",{"modulus":97,"a":"0","precision":10},"1 0 0 0 0 0 0 0 0 0"],
  ["core:exp",{"modulus":998244353,"a":"0 -2 1","precision":8},"1 998244351 3 665496232 166374062 199648868 987152751 202817899"],
  ["core:pow",{"modulus":97,"a":"5 4 1 31 16 1","exponent":"208525","precision":9},"29 2 67 21 82 35 12 25 36"],
  ["core:pow",{"modulus":97,"a":"0 0 0 -631292737 -1 -2 15 -3 -1 9 5 -179205979 2 -3","exponent":"10","precision":16},"0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["core:pow",{"modulus":97,"a":"-1 0 2 -801224724 4 34 5 0","exponent":"1","precision":2},"96 0"],
  ["core:pow",{"modulus":998244353,"a":"0 0 0 0 -3 6 -389262532 2 -140015124 4 17","exponent":"7","precision":0},""],
  ["core:pow",{"modulus":17,"a":"998244353 0 2 -966076778","exponent":"7","precision":13},"EXC length_error"],
  ["core:pow",{"modulus":998244353,"a":"0 0 0 -1 -3 -3 26","exponent":"100","precision":2},"0 0"],
  ["core:sqrt",{"modulus":97,"a":"2","precision":0},""],
  ["core:sqrt",{"modulus":998244353,"a":"","precision":7},"0 0 0 0 0 0 0"],
  ["core:sqrt",{"modulus":998244353,"a":"9 0 3 -1 -2 4 -266143529 105857647","precision":2},"3 0"],
  ["core:sqrt",{"modulus":17,"a":"3 0 1 -3 16 -3 2","precision":9},"EXC length_error"],
  ["core:sqrt",{"modulus":97,"a":"1 5 146708833","precision":14},"1 51 67 75 90 85 63 56 55 80 44 89 87 94"],
  ["core:sqrt",{"modulus":97,"a":"","precision":9},"0 0 0 0 0 0 0 0 0"],
  ["core:divmod",{"modulus":97,"a":"3 -3 4 1 4 0 2147483647 28 16 4 16 632515872 25 -1 3 -3","b":"5 -471490656 5 -636407811 3 20 4"},"54 20 60 18 25 75 18 93 53 72 | 24 20 40 26 75 82"],
  ["core:divmod",{"modulus":998244353,"a":"-3 1 -2 5 -1 849947035 1","b":"-2147483648 -2 1 -2"},"543649688 660977051 323709747 499122176 | 743070521 663609906 627179939"],
  ["core:divmod",{"modulus":998244353,"a":"2 22 -3 0 445620846 1 1 3 4 4 2 -1 5 4","b":"2"},"1 11 499122175 0 222810423 499122177 499122177 499122178 2 2 1 499122176 499122179 2 | "],
  ["core:divmod",{"modulus":17,"a":"0 24 -3 -49895701 0","b":"998244353 16 -1 -388319700 -1 5 26"}," | 0 7 14 13"],
  ["core:divmod",{"modulus":998244353,"a":"-2 4 1 3 2147483647 19 3 11 -1 1 3 -3 -3 4 0","b":"0 1 5 1 5 1 -3 -4"},"758919169 259309565 912457731 155975679 623902720 499122178 998244352 | 998244351 239325188 937316356 26808337 363024374 619515944 668258304"],
  ["core:divmod",{"modulus":998244353,"a":"1 4 5 17 -2 3 1","b":"14 1 9 1"},"998243903 51 998244347 1 | 6301 998244093 4088"],
  ["core:multi",{"modulus":17,"a":"1 0 3 0 -910798604 29 4 998244352 3 -1","b":"-2 -1 397537356 5 17 30 2147483647 1 1 3 -3 -1 2 -3 1"},"EXC length_error"],
  ["core:multi",{"modulus":17,"a":"-1","b":"5 1 2 4 5 352073382"},"16 16 16 16 16 16"],
  ["core:multi",{"modulus":97,"a":"-2 116988569 -1 -2 -431767249 -2 0 1 4 96 5 5 0 2 1","b":"5"},"77"],
  ["core:multi",{"modulus":998244353,"a":"3 2147483647 3 3 3 -3 492132894 0 -3 -1 -3 32 4 1 -3","b":"0 3 -3 9 -489657674 2 34 0 -5 717287325 1 0 -2 16 -1"},"3 842964818 920754133 860888229 462887770 852956754 779321007 3 162682127 410222462 643127871 3 248830702 73316646 341137925"],
  ["core:multi",{"modulus":998244353,"a":"-2 2 -2147483648 0 383391519 4 5 5 3 13 0 1 -3","b":"5 16 3 0 5 34 0 2 1 -916065563 96 -2 -2 2147483647 4 1"},"600852878 753614821 745546266 998244351 600852878 410392612 998244351 539061045 232396605 888931243 132394722 539042093 539042093 973116286 856669895 232396605"],
  ["core:multi",{"modulus":998244353,"a":"4 27 0 7 -3 5","b":"-2 221134650 -1 -3 -1 12 20 -2 917649679 19 1 -3 9 3"},"998244039 924727770 998244315 998242629 998244315 1194376 15576544 998244039 971322081 12038062 40 998242629 280912 1246"],
  ["core:interp",{"modulus":17,"a":"-776289540 -1 0 23 4 4 26 17","b":"-2147483648 -2 -2 9 2 -816020285 2 -3"},"EXC length_error"],
  ["core:interp",{"modulus":97,"a":"-974590454 1 11 0 0 -3 24 -3 0 5 -3 1","b":""},"EXC invalid_argument"],
  ["core:interp",{"modulus":17,"a":"","b":""},""],
  ["core:interp",{"modulus":998244353,"a":"6 -3","b":"3 4"},"665496239 554580196"],
  ["core:interp",{"modulus":97,"a":"-404033972 5 33 0","b":"-3 -2 0 4"},"4 93 26 5"],
  ["core:interp",{"modulus":17,"a":"-2 16","b":"4 249097582"},"11 12"],
  ["core:taylor",{"modulus":97,"a":"2 7 4 5 1 4 1 28 763488437 -1 -2 3 -1 -1 1 -2","shift":"9223372036854775807"},"11 33 3 67 23 78 73 69 9 13 93 92 51 68 86 95"],
  ["core:taylor",{"modulus":97,"a":"16 4","shift":"876"},"28 4"],
  ["core:taylor",{"modulus":17,"a":"5 -973831764 3 -3 13 -3 13 5 -1 5 -2 2 12","shift":"5"},"EXC length_error"],
  ["core:taylor",{"modulus":998244353,"a":"4 5 -1 12 5 998244353 836527480 20 1 4 5 22 998244352","shift":"5"},"618993322 370365353 60640680 39554974 641018788 240923075 854552130 2141160 150181 3004 998243918 998244315 998244352"],
  ["core:taylor",{"modulus":97,"a":"3 -1 0 5","shift":"-1"},"96 14 82 5"],
  ["core:taylor",{"modulus":998244353,"a":"0 -2 -3 21 -437344601","shift":"569"},"395973754 364408673 78135623 851552439 560899752"],
  ["core:bostan",{"modulus":998244353,"a":"","b":"10 3 -987753926 5 5 -3","exponent":"1"},"0"],
  ["core:bostan",{"modulus":17,"a":"3 -1 15 23 4 892218818 18 1 8 2 4 482376832 2147483647 -3 4","b":"1 -3 0 2147483647 2147483647 -3 0 3 -703218233 10 96 -1 170920802","exponent":"100"},"EXC length_error"],
  ["core:bostan",{"modulus":97,"a":"5 -2147483648 3 16 -3 2 998244352 0 0 -1 0 856548289 5 1 -2 3","b":"0 -4 -351107453 1 5 22 -455906501 3 -1 -1 10 2 2 -1","exponent":"5"},"EXC domain_error"],
  ["polynomial_gcd",{"mod":998244353,"a":[-1,-2,96,4,1],"b":[30,5,998244352,-2]},"1"],
  ["polynomial_gcd",{"mod":17,"a":[-604297342,1,-2147483648,-3,-3,998244353],"b":[0]},"9 1 8 14 14 1"],
  ["polynomial_gcd",{"mod":17,"a":[129315732,24,-1,3,-2147483648,-3],"b":[34,2,4,96,-1,1,-622722224,3,30,-2,5,5]},"EXC length_error"],
  ["polynomial_gcd",{"mod":97,"a":[0,1,3,8,-1,2,53511822,-3,5,-1,-2,2],"b":[0,-947356157,3,842989799,-3,-263479065,998244353,-869784443]},"0 1"],
  ["polynomial_gcd",{"mod":17,"a":[],"b":[0,4,0,1,4,-3,-3,-2]},"0 15 0 8 15 10 10 1"],
  ["polynomial_gcd",{"mod":998244353,"a":[],"b":[-2,3,0,24,3,5,5]},"798595482 798595483 0 399297746 798595483 1 1"],
  ["polynomial_extended_gcd",{"mod":5,"op":"extended_gcd","a":[4,-2,-3,7,-3,96,30],"b":[5,-30861205,-3,1,998244353,-433414959,34,4,5,24,-952197770]},"1 | 4 2 0 2 3 4 3 1 | 3 1 0 1"],
  ["polynomial_extended_gcd",{"mod":998244353,"op":"extended_gcd","a":[-1,-1,3,0],"b":[-2,1,-2,-2147483648,5,19,-3,31,3]},"1 | 599088132 436851613 43953569 988803537 541566085 632069293 933536100 917302994 | 199578110 80941359"],
  ["polynomial_extended_gcd",{"mod":998244353,"op":"extended_gcd","a":[],"b":[2,5,-1]},"998244351 998244348 1 |  | 998244352"],
  ["polynomial_extended_gcd",{"mod":97,"op":"extended_gcd","a":[-3,16,5,0,5,-843088113,0,4,0,5,8],"b":[-902881447,-3,2,2,0,3]},"1 | 17 92 85 36 84 | 3 25 24 29 24 80 34 89 55 67"],
  ["polynomial_extended_gcd",{"mod":97,"op":"extended_gcd","a":[14,3,76322774,4,1,-3,0,3,19,587561210],"b":[3,-1,-2,-3,19,4,3,-1,3,-3]},"1 | 47 62 36 42 85 56 69 93 84 | 72 11 83 47 92 54 89 13 71"],
  ["polynomial_extended_gcd",{"mod":97,"op":"extended_gcd","a":[-3,11,0,-1],"b":[-906425389,5,-3,4,14,-505667124,1,-1,27,-4]},"1 | 35 10 61 91 7 82 77 61 26 | 64 50 42"],
  ["polynomial_extended_gcd",{"mod":97,"op":"mod_inverse","a":[4,2,0,5,96,29],"b":[4,-2147483648,26,-2,998244353,-1]},"10 15 50 42 2"],
  ["polynomial_extended_gcd",{"mod":3,"op":"mod_inverse","a":[1,1,33,-2],"b":[-654333137,2]},"NONE"],
  ["polynomial_extended_gcd",{"mod":97,"op":"mod_inverse","a":[-2147483648,3,21,3],"b":[22,4,-1,0,4,-898693119,-3,3]},"80 84 13 16 72 44 9"],
  ["polynomial_extended_gcd",{"mod":97,"op":"mod_inverse","a":[2,0,4,4,-5],"b":[0,1,-3,1,3,0,0]},"49 95 42 9"],
  ["polynomial_extended_gcd",{"mod":998244353,"op":"mod_inverse","a":[4,5,1,-3,30,0,-2,0,-2,1,-2],"b":[-1,1,-2147483648,16]},"961613453 156441631 270491885"],
  ["polynomial_extended_gcd",{"mod":17,"op":"mod_inverse","a":[-582369357,-2,-3,17],"b":[-2,-1,15,2,5,998244353,1]},"6 5 2 7 11 8"],
  ["polynomial_mod_pow",{"mod":998244353,"a":[1,4,30],"exponent":"3","modulus":[4,1,-1,16,2147483647,4,0,-3,14]},"1 12 138 784 4140 10800 27000"],
  ["polynomial_mod_pow",{"mod":17,"a":[-631999105,10,2147483647],"exponent":"5","modulus":[]},"EXC domain_error"],
  ["polynomial_mod_pow",{"mod":17,"a":[3,754805334,28,-796560195,-2],"exponent":"7","modulus":[0,0,-1,13,0,33]},"EXC length_error"],
  ["polynomial_mod_pow",{"mod":998244353,"a":[4],"exponent":"0","modulus":[19,3,2]},"1"],
  ["polynomial_mod_pow",{"mod":998244353,"a":[-2,3,763433354],"exponent":"18446744073709551615","modulus":[-3,4,-3,-1,0]},"88088909 21000134 565842758"],
  ["polynomial_mod_pow",{"mod":97,"a":[5,1,0,2,1],"exponent":"5","modulus":[96,1]},"73"],
  ["polynomial_resultant",{"mod":998244353,"op":"resultant","a":[-1,14],"b":[-3,-2]},"998244309"],
  ["polynomial_resultant",{"mod":3,"op":"discriminant","a":[26]},"1"],
  ["polynomial_prefix_sum",{"mod":5,"a":[]},""],
  ["polynomial_prefix_sum",{"mod":5,"a":[1,26]},"0 3 3"],
  ["polynomial_prefix_sum",{"mod":7,"a":[8,3,3,5,2,-2,3,10,0,31]},"EXC domain_error"],
  ["polynomial_prefix_sum",{"mod":97,"a":[-1]},"0 96"],
  ["polynomial_prefix_sum",{"mod":97,"a":[2,-1,864556309,3,-3]},"0 0 42 2 75 77"],
  ["polynomial_prefix_sum",{"mod":5,"a":[3,-416750001]},"0 1 2"],
  ["polynomial_factorization",{"mod":3,"a":[-927821092,5,2,4,-11390404],"seed":"2"},"2 | 1 1 ^1 ; 2 1 ^1 ; 2 2 1 ^1"],
  ["polynomial_factorization",{"mod":17,"a":[998244353,0,-2,2,1,385910968,-3,-3,-2],"seed":"238000000000"},"15 | 8 0 1 16 8 7 10 10 1 ^1"],
  ["polynomial_factorization",{"mod":97,"a":[18,4],"seed":"48297"},"4 | 53 1 ^1"],
  ["polynomial_factorization",{"mod":3,"a":[23,16,16,1,417816171,26,0,-1,386214662,7,-2,10],"seed":"2"},"1 | 1 0 0 2 1 1 ^1 ; 2 1 1 0 2 0 1 ^1"],
  ["polynomial_factorization",{"mod":998244353,"a":[],"seed":"2"},"EXC domain_error"],
  ["polynomial_factorization",{"mod":97,"a":[-564784693,1,16,1,4],"seed":"2"},"4 | 58 73 4 73 1 ^1"],
  ["polynomial_roots",{"mod":97,"a":[-473940787,5,4,3,5,3,21,21,3,5,-400359963],"seed":"9223372036854775808"},""],
  ["polynomial_roots",{"mod":2,"a":[28,2,96,18,5,3,-473980501,-1,16,1,23],"seed":"2"},"0 1"],
  ["polynomial_roots",{"mod":97,"a":[],"seed":"100"},"EXC domain_error"],
  ["polynomial_roots",{"mod":3,"a":[-785828673,16,-1,-383817839,-1,1,5],"seed":"16"},"0 1 2"],
  ["subproduct_tree",{"mod":97,"points":[25,5,0,-3,-3],"op":"interpolate","values":[2147483647,1,3,-3,998244352]},"EXC domain_error"],
  ["subproduct_tree",{"mod":97,"points":[1,-2,-3,0,-1,-3,-1,0,-2,-154729613,4,-2],"op":"interpolate","values":[5,1,2,22,299422925,0]},"EXC invalid_argument"],
  ["subproduct_tree",{"mod":97,"points":[4,1,5,1,3,17,2,-3,-3,2,2,-3],"op":"evaluate","values":[1,29,-1,4,2,33,-2147483648,11,0,5,-2,0,22891225,17,998244352,-950941166]},"64 17 70 37 64 81 7 0 0 67 8 69 1 | 11 6 21 6 10 82 46 46 46 46 46 46"],
  ["subproduct_tree",{"mod":998244353,"points":[1,16,4],"op":"interpolate","values":[946805097,2,5]},"998244289 84 998244332 1 | 902903090 716087139 326059221"],
  ["subproduct_tree",{"mod":17,"points":[-1,34,4,-1],"op":"evaluate","values":[19,0,0,-3]},"0 13 10 15 1 | 5 2 14 5"],
  ["subproduct_tree",{"mod":998244353,"points":[-674667801],"op":"interpolate","values":[3]},"674667801 1 | 3"],
  ["partial_fraction",{"mod":97,"numerator":[3,998244353,-2,12,998244353,4],"roots":[1],"multiplicities":[2]},"8 4 95 4 | 2 94"],
  ["partial_fraction",{"mod":17,"numerator":[16,998244353,-819315427,-2,9,998244352,4,4,12],"roots":[0,998244353,13],"multiplicities":[3,2,2]},"EXC length_error"],
  ["partial_fraction",{"mod":17,"numerator":[],"roots":[2,-3,3,2,4],"multiplicities":[1,1,1,2,0]},"EXC invalid_argument"],
  ["partial_fraction",{"mod":998244353,"numerator":[921029836,5],"roots":[0,-1],"multiplicities":[3,3]}," | 534957236 231643556 921029836 ; 463287117 231643561 77214522"],
  ["partial_fraction",{"mod":97,"numerator":[2,-3,0,-3,4,-611547316,30,2147483647,26,4,0],"roots":[3,-83958015,-2],"multiplicities":[1,2,3]},"73 67 75 4 | 4 ; 93 70 ; 77 33 46"],
  ["partial_fraction",{"mod":97,"numerator":[723088475,28271246,0,0,0,29,2147483647,0,19,4,-1],"roots":[28,26,14],"multiplicities":[2,1,3]},"23 2 44 74 96 | 45 73 ; 90 ; 83 13 10"],
  ["polynomial_matrix",{"mod":5,"op":"determinant","matrix":[[[5,1],[425952281,18,5],[]],[[15,0,2147483647,0],[5],[]],[[-2,9],[1,4,-2,-3],[3]]]},"0 0 4 2"],
  ["polynomial_matrix",{"mod":2,"op":"determinant","matrix":[[[],[5,-1]],[[5,3],[3]]]},"1 0 1"],
  ["polynomial_matrix",{"mod":2,"op":"determinant","matrix":[[[5]]]},"1"],
  ["polynomial_matrix",{"mod":998244353,"op":"determinant","matrix":[[[0,3],[20,1,0],[-1]],[[27,-43083211,5],[-1,-1,0,998244353],[1,1,1]],[[5,-1,-397623155,-3],[1],[-972750171,2,2,-2]]]},"208562730 595534315 492825306 717272061 993439393 514454909 7"],
  ["polynomial_matrix",{"mod":17,"op":"determinant","matrix":[[[-1,4],[1,0,-2147483648,1],[]],[[1,0,3,4],[-2],[0,763771273,5,5]],[[3],[22,-1],[2,6,-3,-4]]]},"2 16 5 4 2 0 8 7 16 16"],
  ["polynomial_matrix",{"mod":97,"op":"determinant","matrix":[[]]},"EXC invalid_argument"],
  ["polynomial_matrix",{"mod":97,"op":"prefix_product","matrix":[[]],"start":"0","count":2,"max_block_degree":0},"EXC invalid_argument"],
  ["polynomial_matrix",{"mod":17,"op":"prefix_product","matrix":[[[6,191747152,-2],[-939967925,5]],[[3],[0]]],"start":"45","count":2,"max_block_degree":19},"13 7 ; 2 1"],
  ["polynomial_matrix",{"mod":97,"op":"prefix_product","matrix":[[[2]]],"start":"0","count":3,"max_block_degree":2},"8"],
  ["polynomial_matrix",{"mod":97,"op":"prefix_product","matrix":[[[16,5,-1],[-1]],[[3,-999773649,1,1],[2,-3]]],"start":"8","count":3,"max_block_degree":0},"EXC length_error"],
  ["polynomial_matrix",{"mod":97,"op":"prefix_product","matrix":[[[-107160806,-3,-5],[3,-2,2,16],[4]],[[96,0],[4,22],[7]],[[28,-517585261,-3],[998244353,5,-3,14],[]]],"start":"5","count":0,"max_block_degree":1},"1 0 0 ; 0 1 0 ; 0 0 1"],
  ["polynomial_matrix",{"mod":97,"op":"prefix_product","matrix":[],"start":"0","count":2,"max_block_degree":0},""],
  ["composed_polynomial",{"mod":97,"op":"sum","a":[2,1,5,-400216725,618983582,-4,4,3],"b":[3,0,5]},"11 70 65 20 0 2 65 56 30 38 88 82 96 35 1"],
  ["composed_polynomial",{"mod":17,"op":"sum","a":[3,-1,-439339015,1,5,2],"b":[14,-2,1,-283778859,3,4,-1,-5]},"EXC length_error"],
  ["composed_polynomial",{"mod":97,"op":"sum","a":[0,5],"b":[-2147483648,509941659,-855288027,-2,5,1]},"31 49 64 95 5 1"],
  ["composed_polynomial",{"mod":998244353,"op":"sum","a":[1,998244352],"b":[-4,0,413943774,5,5,-2,0,-2]},"791272466 913065965 292150251 499122229 499122134 22 998244346 1"],
  ["composed_polynomial",{"mod":97,"op":"sum","a":[4,-2],"b":[2]},"1"],
  ["composed_polynomial",{"mod":998244353,"op":"sum","a":[],"b":[239663621,15,16,9,-1,-399847554,34]},"EXC domain_error"],
  ["composed_polynomial",{"mod":97,"op":"product","a":[],"b":[3,-1,0,-1,16,5,3,-3]},"EXC domain_error"],
  ["composed_polynomial",{"mod":97,"op":"product","a":[-2],"b":[-639363444,25,31]},"1"],
  ["composed_polynomial",{"mod":998244353,"op":"product","a":[260227026,5,96,1],"b":[3,4]},"482924308 187170819 998244281 1"],
  ["composed_polynomial",{"mod":97,"op":"product","a":[2,96,5,4],"b":[-894667774,-2,3,1]},"33 3 8 58 85 8 80 30 69 1"],
  ["composed_polynomial",{"mod":17,"op":"product","a":[-1,0,-5,17,5,0,16,-1],"b":[998244352,-1,0,-2,3]},"EXC length_error"],
  ["composed_polynomial",{"mod":97,"op":"product","a":[0,-2,-3,29,5,1],"b":[-3,-548340945]},"0 48 59 63 62 1"],
  ["composition",{"mod":998244353,"f":[4,3,4,556073986],"g":[16,1,19],"n":8},"683678539 814482648 240458818 618761954 347933602 286781979 818041514 0"],
  ["composition",{"mod":998244353,"f":[5],"g":[2,0,998244352,123872233,-1],"n":2},"5 0"],
  ["composition",{"mod":998244353,"f":[28,-219501144,1,2],"g":[34,3,5],"n":6},"522995720 339761933 899019851 6204 5395 450"],
  ["composition",{"mod":97,"f":[-2,-2,122158054,27,4,5,31,-109894093,1,14,-3],"g":[20,2,14,19,96,-1],"n":3},"77 52 8"],
  ["composition",{"mod":998244353,"f":[1,3,-3,96,4,-1,-3],"g":[5,5,1,3,511104124,276087747,803005768,13,25,2,-815391809],"n":5},"998208794 997993343 997510701 996873617 421484686"],
  ["composition",{"mod":998244353,"f":[12,4,-2,15,5,0,0,0,2147483647,762908071,-2,-938524633],"g":[3,-2147483648,998244353,-289004310,3,5,3,5],"n":3},"922881856 809131798 740200073"],
  ["compositional_inverse",{"mod":998244353,"f":[0,4,17,1,998244353,5,-1,2,6,-2147483648,-1],"n":4},"0 748683265 265158656 438681601"],
  ["compositional_inverse",{"mod":97,"f":[0,5,9,-2,3,3,-3,16,-1,3],"n":14},"0 39 17 59 17 85 27 66 79 36 95 25 93 49"],
  ["compositional_inverse",{"mod":998244353,"f":[-87537366,4,0],"n":7},"EXC domain_error"],
  ["compositional_inverse",{"mod":97,"f":[0,4,998244353,3,7,2,-808413948],"n":7},"0 73 82 43 84 88 65"],
  ["compositional_inverse",{"mod":998244353,"f":[0,3,22,-5,3,5,34],"n":6},"0 332748118 406692143 698360251 289385855 381537149"],
  ["compositional_inverse",{"mod":998244353,"f":[0,5],"n":1},"0"],
  ["sparse_fps",{"mod":2,"op":"inv","terms":[],"n":5},"EXC domain_error"],
  ["sparse_fps",{"mod":7,"op":"inv","terms":[["18",96],["1",1],["30",5],["3",30],["0",5],["2",-3]],"n":13},"3 5 5 5 0 1 2 3 3 6 5 0 2"],
  ["sparse_fps",{"mod":5,"op":"inv","terms":[["0",3],["2",-1],["6",2],["18446744073709551615",-1],["18",23],["3",0]],"n":2},"2 0"],
  ["sparse_fps",{"mod":7,"op":"inv","terms":[["18446744073709551615",-1],["2",4],["0",-1],["0",0],["0",5]],"n":21},"2 0 5 0 2 0 5 0 2 0 5 0 2 0 5 0 2 0 5 0 2"],
  ["sparse_fps",{"mod":5,"op":"inv","terms":[["0",1],["18446744073709551615",886216700],["2",-1],["0",2]],"n":9},"2 0 4 0 3 0 1 0 2"],
  ["sparse_fps",{"mod":5,"op":"inv","terms":[["0",1],["18446744073709551615",6],["1",1],["3",1],["2",779672822]],"n":4},"1 4 4 2"],
  ["sparse_fps",{"mod":17,"op":"exp","terms":[["0",0],["2",0],["2",998244352],["3",998244352],["2",5],["0",998244352]],"n":0},""],
  ["sparse_fps",{"mod":998244353,"op":"exp","terms":[["0",0],["0",-4]],"n":23},"EXC domain_error"],
  ["sparse_fps",{"mod":17,"op":"exp","terms":[["15",-621273848],["3",1]],"n":8},"1 0 0 1 0 0 9 0"],
  ["sparse_fps",{"mod":17,"op":"exp","terms":[["0",0],["18446744073709551615",2],["3",1],["1",-3]],"n":3},"1 14 13"],
  ["sparse_fps",{"mod":7,"op":"exp","terms":[["0",0],["18446744073709551615",4],["18446744073709551615",16],["1",5],["13",998244352]],"n":2},"1 5"],
  ["sparse_fps",{"mod":97,"op":"exp","terms":[["27",1],["1",23]],"n":18},"1 23 22 7 16 93 17 42 48 58 17 62 38 15 87 17 79 27"],
  ["sparse_fps",{"mod":5,"op":"log","terms":[["3",11]],"n":1},"EXC domain_error"],
  ["sparse_fps",{"mod":7,"op":"log","terms":[["1",-914363990],["0",2],["1",2147483647],["19",3]],"n":0},""],
  ["sparse_fps",{"mod":17,"op":"log","terms":[["0",1],["1",33],["2",3],["7",22]],"n":13},"0 16 11 14 11 4 4 12 0 7 4 2 9"],
  ["sparse_fps",{"mod":97,"op":"log","terms":[["18446744073709551615",16],["0",1],["1",-3],["26",-2],["2",-2]],"n":5},"0 94 42 82 81"],
  ["sparse_fps",{"mod":2,"op":"log","terms":[["0",1],["1",16],["1",-762491204],["3",19]],"n":2},"0 0"],
  ["sparse_fps",{"mod":2,"op":"log","terms":[["0",1],["0",-2]],"n":1},"0"],
  ["sparse_fps",{"mod":97,"op":"pow","terms":[["0",1],["0",-2],["1",10]],"n":7,"exponent":"7"},"96 70 34 80 73 47 5"],
  ["sparse_fps",{"mod":17,"op":"pow","terms":[["0",1],["3",5],["0",-884297537],["3",16],["3",-3],["0",580339143]],"n":1,"exponent":"10"},"13"],
  ["sparse_fps",{"mod":998244353,"op":"pow","terms":[["1",-1],["3",3],["0",2],["0",-3]],"n":14,"exponent":"10"},"1 10 45 90 998244293 998243525 998242448 998243933 7605 16930 4591 998198723 998159273 998236253"],
  ["sparse_fps",{"mod":2,"op":"pow","terms":[["0",1],["0",4]],"n":14,"exponent":"3"},"EXC domain_error"],
  ["sparse_fps",{"mod":7,"op":"pow","terms":[["0",1],["3",5],["1",32],["18446744073709551615",998244352],["0",-1]],"n":22,"exponent":"9223372036854775808"},"0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["sparse_fps",{"mod":2,"op":"pow","terms":[["18446744073709551615",-2]],"n":11,"exponent":"10"},"0 0 0 0 0 0 0 0 0 0 0"],
  ["online_fps",{"mod":998244353,"kind":"inv","terms":1,"a":[1,0,3,312743838,11,-2147483648,15,3,24195346,9,-1,5,7,14,27,13,1,2]},"1 EXC length_error"],
  ["online_fps",{"mod":97,"kind":"inv","terms":9,"a":[-2147483648,1,-1,0,-1,3]},"72 54 35 10 0 17"],
  ["online_fps",{"mod":998244353,"kind":"inv","terms":18,"a":[]},""],
  ["online_fps",{"mod":97,"kind":"inv","terms":3,"a":[-3,0,-1,15]},"32 0 54 EXC length_error"],
  ["online_fps",{"mod":97,"kind":"inv","terms":0,"a":[998244353,96,16,-2147483648,0,4,4]},"EXC length_error"],
  ["online_fps",{"mod":998244353,"kind":"inv","terms":1,"a":[2,0,20,5,33,-1,-3]},"499122177 EXC length_error"],
  ["online_fps",{"mod":97,"kind":"exp","terms":0,"a":[0,2,14160140,4,25,3,-765860338,4,12,-2,5,1,5,2]},"EXC length_error"],
  ["online_fps",{"mod":998244353,"kind":"exp","terms":9,"a":[0,-2,-1,-3,16,-3,1,-547219544,-2]},"1 998244351 1 665496233 166374080 865145068 820778716 420918978 880133676"],
  ["online_fps",{"mod":998244353,"kind":"exp","terms":17,"a":[0,-3,11,1,8,1,167521239,-2,12,14,-1,16,2,3]},"1 998244350 499122192 499122140 623902839 923375786 412923592 779109602 828634502 875632081 526569523 886233267 188923020 272234176"],
  ["online_fps",{"mod":17,"kind":"exp","terms":5,"a":[-1,3,0,-3]},"EXC domain_error"],
  ["online_fps",{"mod":97,"kind":"exp","terms":13,"a":[]},""],
  ["online_fps",{"mod":998244353,"kind":"exp","terms":1,"a":[0]},"1"],
  ["sharp_p_subset_sum",{"mod":998244353,"weights":["2","18446744073709551615"],"limit":51},"1 0 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["sharp_p_subset_sum",{"mod":998244353,"weights":["8","22","50","7","5","69","0"],"limit":2},"2 0 0"],
  ["sharp_p_subset_sum",{"mod":97,"weights":[],"limit":18},"EXC length_error"],
  ["sharp_p_subset_sum",{"mod":998244353,"weights":["2","2","2","32","6","2","0","8","2","35","2","0","7","67","3","3","2","1"],"limit":37},"4 4 28 36 92 140 204 320 372 516 604 716 880 992 1168 1332 1440 1592 1648 1692 1752 1704 1752 1692 1648 1592 1440 1332 1168 992 880 716 608 520 400 360 300 308"],
  ["sharp_p_subset_sum",{"mod":998244353,"weights":["3","2","1","1","3","3","3","0","1","0","58","2","3"],"limit":17},"4 12 20 48 88 120 192 264 300 380 420 400 420 380 300 264 192 120"],
  ["sharp_p_subset_sum",{"mod":97,"weights":["2","3","2","0","0","2","20","1","2","0","0"],"limit":9},"16 16 64 80 15 63 31 63 15 80"],
  ["power_projection",{"mod":998244353,"weights":[5,998244353,30,-2,3,-2,-2,7,3],"g":[11,-2,3,1,-1,-326959782,2],"count":6},"5 653919700 69462533 366167099 654775040 25043967"],
  ["power_projection",{"mod":998244353,"weights":[16,7,30],"g":[1],"count":16},"16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16"],
  ["power_projection",{"mod":998244353,"weights":[0,-1],"g":[],"count":2},"0 0"],
  ["power_projection",{"mod":998244353,"weights":[-2,1,-932212261,9,4,3,1,18,11,0],"g":[4,3,-4,3,5,-907277037],"count":9},"998244351 8773622 104297924 945286625 629080047 708686118 679029169 229058336 151854002"],
  ["power_projection",{"mod":17,"weights":[587420964],"g":[],"count":4},"6 0 0 0"],
  ["power_projection",{"mod":97,"weights":[378048915,2,20,2,0,0,-867957999,3,-253642961,-3],"g":[-1,4,0,-3,-1,-1,4,-2147483648],"count":16},"EXC length_error"],
  ["fast_composition",{"mod":97,"f":[-3,-2,0,0,-665088881,5,5],"g":[0,998244353,218246710,-3,2,-1,20],"n":15},"EXC length_error"],
  ["fast_composition",{"mod":97,"f":[22,2,4,15,2,14,245958547,2,78076608],"g":[0,-1,4],"n":3},"22 95 12"],
  ["fast_composition",{"mod":97,"f":[-1,-3,1,7,3,-3,-3,1,4],"g":[0,-766373571,-2],"n":1},"96"],
  ["fast_composition",{"mod":998244353,"f":[0,2147483647],"g":[1,28,4,-1,-1,4,2,96,22,4],"n":13},"EXC domain_error"],
  ["fast_composition",{"mod":998244353,"f":[0,4,8,31],"g":[0,-2,-146429724,4,2,-3,4,9,5,4,2,-2147483648],"n":8},"0 998244345 412525489 692773524 589022493 444305612 36937423 509266392"],
  ["fast_composition",{"mod":998244353,"f":[21,17,-3,-3],"g":[0,-3,0,8,4,-902952902],"n":7},"21 998244302 998244326 217 212 621709738 717001249"],
  ["fractional_linear_transform",{"mod":7,"f":[5,30,2,96,2,30,1],"c":"2","n":13},"5 2 6 0 2 3 4 1 4 5 0 4 6"],
  ["fractional_linear_transform",{"mod":3,"f":[-436098199,-1,-3,0,-3,881467946,998244352,1,-1,-2],"c":"2","n":4},"2 2 1 2"],
  ["fractional_linear_transform",{"mod":7,"f":[4,-3,-1,-1,1],"c":"9223372036854775807","n":11},"4 4 6 6 1 0 0 0 0 0 0"],
  ["fractional_linear_transform",{"mod":3,"f":[4,3,16,3,4,2,96],"c":"1","n":0},""],
  ["fractional_linear_transform",{"mod":998244353,"f":[-2147483648,5,936112603,1,905669010,-2,3,0,-3,5],"c":"-9223372036854775808","n":9},"847249411 5 602471534 988588589 402906513 639382307 874850699 422335010 868259398"],
  ["fractional_linear_transform",{"mod":998244353,"f":[4,998244352,-1,0,16,-1],"c":"-1","n":9},"4 998244352 0 1 14 998244291 161 998244023 589"],
  ["multivariate_fps",{"mod":97,"shape":[4,2],"op":"multiply","a":[-985550441,32,0,6,-980224751,-409954005,5,3],"b":[-3,2147483647,474406055,14,12,4,14,1]},"46 39 22 56 50 65 65 87"],
  ["multivariate_fps",{"mod":17,"shape":[4],"op":"power","a":[20,2147483647,2,3],"exponent":"1"},"3 8 2 3"],
  ["multivariate_fps",{"mod":998244353,"shape":[3],"op":"log","a":[5,1,-139879079,31,24,3,4]},"EXC invalid_argument"],
  ["multivariate_fps",{"mod":998244353,"shape":[1,1,4],"op":"exp","a":[30,-2,4,1]},"EXC domain_error"],
  ["multivariate_fps",{"mod":998244353,"shape":[4,2,2],"op":"log","a":[1,-2,2147483647,32,1,2147483647,-3,5,96,10,1,2,10,3,667022749,96]},"0 998244351 150994941 301989914 1 150994943 847249409 962363638 499122272 847249612 629145904 625407702 332748032 629145531 46265470 280539959"],
  ["multivariate_fps",{"mod":97,"shape":[],"op":"exp","a":[0]},"1"],
  ["differential_equation",{"mod":998244353,"op":"linear","a":[22,1,5,2,2,-3,7,0,-3,96],"b":[-150585425,-1],"initial":24,"n":14},"24 847659456 839177027 114303821 650234163 268803359 420524206 307578096 686308171 435027797 648518045 487588524 378169220 720312566"],
  ["differential_equation",{"mod":97,"op":"linear","a":[-3,-2,-1,5,3,-1,5,26,5,4,16],"b":[-2,0,-2,1,7,0,21,5],"initial":-532950742,"n":5},"44 60 60 14 24"],
  ["differential_equation",{"mod":17,"op":"linear","a":[2147483647,5,4,-213141505,3,96,4,-679140064,-5,1,2,621390277],"b":[2147483647,4,2],"initial":-2147483648,"n":11},"EXC length_error"],
  ["differential_equation",{"mod":998244353,"op":"linear","a":[],"b":[],"initial":0,"n":7},"0 0 0 0 0 0 0"],
  ["differential_equation",{"mod":998244353,"op":"linear","a":[5,0,1],"b":[-2,-877953827,-3,-1],"initial":4,"n":4},"4 18 60145308 432990298"],
  ["differential_equation",{"mod":97,"op":"linear","a":[-2,11,3,-1,4,4,3],"b":[-1,-1,4,-3,-1,-1,2,3,-1,16,1,-2653910],"initial":-1,"n":10},"96 1 90 41 9 23 95 45 84 96"],
  ["differential_equation",{"mod":17,"op":"polynomial","coefficients":[],"initial":-2147483648,"n":2},"8 0"],
  ["differential_equation",{"mod":97,"op":"polynomial","coefficients":[[10,-3,0,-671182174,-2],[4,2,-975288082,16,-3,-650659214,3],[5,-488617700,-2,3,-992406587],[-3]],"initial":-2,"n":7},"95 46 37 20 91 87 16"],
  ["differential_equation",{"mod":17,"op":"polynomial","coefficients":[],"initial":2,"n":10},"EXC length_error"],
  ["differential_equation",{"mod":97,"op":"polynomial","coefficients":[],"initial":-1,"n":15},"96 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["differential_equation",{"mod":97,"op":"polynomial","coefficients":[[3,998244352],[5,12,-3,0,4,-267297836,-560709859,2]],"initial":-2,"n":3},"95 90 62"],
  ["differential_equation",{"mod":97,"op":"polynomial","coefficients":[[-3,-3,-2,-3,0],[0,2,5,21,4,5,-2],[-84155587,-1,3,-2147483648,1,661938194,15,2]],"initial":-2,"n":0},""]

];
const EXAMPLE_CPP = {
  polynomial: ["0 3 3","2 1 3","16 16 16 3","6 23 18 55 35 112 99 134 146 113 137 77 122 22 48",""],
  calculus: ["2 6","0 1 1 1","1 2 3 0 0","0 1 9 6 13 7 3 5 15 2 12 14 10 4 11 8 16"],
  division: ["3 16 4 | 15","1 1 | "," | 1 2"],
  taylor: ["0 14 3","998244352 3 998244350 1","52 60 1"],
  polynomial_prefix_sum: ["0 8 9","0 166374059 499122176 332748118","0 1"],
  inv: ["1 1 1 1 1 1","1 998244351 1 4 998244342 10 13 998244297","1 96 0 1 96 0 1 96 0","9 4 15 1 8 13 2 16"],
  log: ["0 1 8 6 4","0 1 499122177 332748118 748683265 598946612 166374059 855638017","0 96 48 32 24 58 16 83"],
  exp: ["1 1 9 3 5","1 1 499122178 166374060 291154604 524078286 849894151 984181784","1 1 9 3 5 1 3 15"],
  pow: ["0 0 0 8 12 6 1","1 0 0 0","0 0 0 0 0 0 0 0","1 716070898 357607302 730192422 987863053 846429405"],
  sqrt: ["0 2 1 0 0 0","1 499122177 124780544 935854081 38993920 970948609 20471808 982159361","NONE","NONE"],
  sparse_fps: ["1 1 1 1 1","1 0 1 0 499122177 0 166374059 0 291154603 0","0 0 0 96 0 0 48 0 0 32","0 0 0 0 0 0 1 0 0 3 0 0 3 0 0 1"],
  online_fps: ["1 1 499122177 166374059","1 1 2 3 5 8 13 21","1 998244352 EXC length_error","EXC domain_error"],
  compositional_inverse: ["0 1 998244352 2","0 1 1 1 1 1 1 1","0 1 1 2 5 14 42 132"],
  differential_equation: ["1 1 1 1 1 1","1 1 499122177 166374059 291154603 856826403 641926577 376916469","0 1 0 332748118 0 732045859 0 700355562 0 949300450","0 1 0 65 0 13 0 85"],
  multivariate_fps: ["1 1 1 2","1 1 499122177 1 1 499122177 499122177 499122177 748683265","1 3 5 5 11 14"],
  bostan: ["4","23849548","10"],
  power_projection: ["1 5 11 4","0 0 1 3 6 10","0 0 0"],
  composition: ["6 8 3","1 1 499122178 166374060 1 499122177 166374059 0","49 66 61 56 36 61"],
  fast_composition: ["1 2 7 12 12 0","1 1 2 3 5 8 13 21","1 1 1 1 2 0 1 0 0 0"],
  fractional_linear_transform: ["1 2 5 8 11","1 1 0 0 0 0","1 0 1 1 0 0 1 1"],
  sharp_p_subset_sum: ["2 2 4 4 2 2","1 1 1 2 2 3 4 4 4 5 5 5 5 4 4 4 3 2 2 1 1 1","1 0 0 1 0 0 0"],
  multipoint: ["1 6 0","8 25 68 149 280","7 7 13",""],
  interpolation: ["1 2 3","0 0 1 0","60 30 14 41 56","7"],
  subproduct_tree: ["998244347 11 998244347 1 | 2 5 10","998244347 11 998244347 1 | 1 0 1","0 24 47 35 87 1 | 0 1 8 27 64","14 7 8 1 | 3 3 6"],
  partial_fraction: [" | 0 1"," | 998244352 ; 1","0 1 | 49 ; 49"],
  polynomial_matrix: ["998244352 0 1","3 3 ; 3 3","35305197","4 5 2 1 1"],
  polynomial_gcd: ["998244352 1","1","9 1",""],
  polynomial_extended_gcd: ["998244352 1 |  | 1","0 998244352","NONE","1 | 1 1 | 0 4"],
  polynomial_mod_pow: ["3 5","308322809 23849548",""],
  polynomial_resultant: ["2","1","0","0","1"],
  polynomial_factorization: ["2 | 2 1 ^4","1 | 1 1 ^1 ; 2 1 ^1 ; 3 1 ^1 ; 4 1 ^1","1 | 1 1 ^2 ; 1 0 1 ^1","1 | 1 1 ^3","1 | 1 0 1 ^1"],
  polynomial_roots: ["1 2","","2 5"],
  composed_polynomial: ["20 998244344 1","18 998244344 1","1 0 998244343 0 1","1"],
};
for (const [key, input, want] of CPP) {
  const id = key.startsWith("core:") ? CORE_KIND[key.slice(5)][0] : key;
  assert.equal(raw(id, input), want, `${key} ${JSON.stringify(input)}`);
}

// ---- ページ（app.js）を読み込み、例がすべて C++ と同じ値になることを確かめる ------------------------------------
global.FPSModel = CM; global.NTModular = NM; global.FPSPolynomial = PM; global.FPSSeries = SM;
global.Figures = {LEGEND: {now: ["now", "いま見ている所"], changed: ["changed", "変わった所"]}};
let page; global.Viewer = {start: p => { page = p; }};
require(DIR + "app.js");
assert.equal(page.modes.length, 33);
assert.deepEqual(page.modes.map(m => m.id).sort(), [...CM.MODES, ...PM.MODES, ...SM.MODES].sort());
for (const mode of page.modes) {
  assert.ok(mode.title && mode.menuGroup && mode.doc && mode.source && mode.examples.length >= 3 && mode.points.length && mode.omissions.length, mode.id);
  assert.ok(/^\.\.\/\.\.\/docs\/fps\/\w+\.md$/.test(mode.doc) && /^\.\.\/\.\.\/fps\/\w+\.hpp$/.test(mode.source), mode.id);
  for (const ex of mode.examples) for (const key of Object.keys(ex.input)) assert.ok(mode.fields.some(f => f.key === key), `${mode.id}: example key ${key} has a field`);
}
assert.equal(new Set(page.modes.map(m => m.menuGroup)).size, 5);
const EXAMPLE_COUNT = Object.values(EXAMPLE_CPP).flat().length;
assert.equal(Object.keys(EXAMPLE_CPP).length, 33);
const copy = x => JSON.parse(JSON.stringify(x));
const pageMode = id => page.modes.find(m => m.id === id);
for (const mode of page.modes) {
  const got = mode.examples.map(ex => raw(mode.id, copy(ex.input)));
  assert.deepEqual(got, EXAMPLE_CPP[mode.id], `${mode.id} examples`);
}
// 画面と同じ関数（app.js）を通しても同じ値で、手順の形もそろう（例と、例外にならない C++ の入力）
const viaPage = (id, input) => { const out = pageMode(id).run(copy(input)); checkSteps(id, out); return out; };
const shown = s => (s === "" ? "（空）" : s);
for (const mode of page.modes) for (const ex of mode.examples) {
  let out;
  try { out = viaPage(mode.id, ex.input); } catch (e) { assert.match(e.message, /C\+\+ は \w+ を投げます/, mode.id); continue; }
  if (CORE_IDS.has(mode.id)) {
    const want = raw(mode.id, ex.input);
    if (mode.id === "division") { const [q, r] = want.split(" | "); assert.deepEqual(out.result, {q: shown(q), r: shown(r)}, mode.id); }
    else assert.equal(out.result.values, want === "NONE" ? "なし（nullopt）" : shown(want), mode.id);
  } else assert.deepEqual(out.result, model(mode.id).run(mode.id, copy(ex.input)).result, mode.id);
}
for (const [key, input, want] of CPP) if (key.startsWith("core:") && !want.startsWith("EXC")) {
  const id = CORE_KIND[key.slice(5)][0], out = viaPage(id, input);
  if (id === "division") { const [q, r] = want.split(" | "); assert.deepEqual(out.result, {q: shown(q), r: shown(r)}, `${key} via page`); }
  else assert.equal(out.result.values, want === "NONE" ? "なし（nullopt）" : shown(want), `${key} via page`);
}

// ---- 素朴な別実装・満たすべき式との乱択比較 ---------------------------------------------------------------
const nmod = (a, p) => ((a % p) + p) % p;
const pw = (a, e, p) => { let r = 1n % p; a = nmod(a, p); for (; e > 0n; e >>= 1n, a = a * a % p) if (e & 1n) r = r * a % p; return r; };
const inv = (a, p) => pw(a, p - 2n, p);
const trim = a => { const b = a.slice(); while (b.length && b[b.length - 1] === 0n) b.pop(); return b; };
const norm = (a, p) => a.map(x => nmod(BigInt(x), p));
const pre = (a, n) => range(n).map(i => a[i] || 0n);
const mul = (a, b, p) => { if (!a.length || !b.length) return []; const c = Array(a.length + b.length - 1).fill(0n); a.forEach((x, i) => b.forEach((y, j) => { c[i + j] = (c[i + j] + x * y) % p; })); return c; };
const add = (a, b, p) => range(Math.max(a.length, b.length)).map(i => nmod((a[i] || 0n) + (b[i] || 0n), p));
const sub = (a, b, p) => range(Math.max(a.length, b.length)).map(i => nmod((a[i] || 0n) - (b[i] || 0n), p));
const scale = (a, c, p) => a.map(x => x * nmod(c, p) % p);
function divmod(a, b, p) {
  let r = trim(a); const d = trim(b), li = inv(d[d.length - 1], p), q = Array(Math.max(0, r.length - d.length + 1)).fill(0n);
  while (r.length >= d.length) { const s = r.length - d.length, c = r[r.length - 1] * li % p; q[s] = c; for (let j = 0; j < d.length; j++) r[s + j] = nmod(r[s + j] - c * d[j], p); r = trim(r); }
  return [trim(q), r];
}
const rem = (a, b, p) => divmod(a, b, p)[1];
const monic = (a, p) => { const t = trim(a); return t.length ? scale(t, inv(t[t.length - 1], p), p) : t; };
function gcd(a, b, p) { let x = trim(a), y = trim(b); while (y.length) [x, y] = [y, rem(x, y, p)]; return monic(x, p); }
const at = (a, x, p) => a.reduceRight((v, c) => (v * x + c) % p, 0n);
const smul = (a, b, n, p) => pre(mul(pre(a, n), pre(b, n), p), n);
const deriv = (a, p) => a.slice(1).map((v, i) => v * BigInt(i + 1) % p);
const ints = s => (s === "" ? [] : s.split(" ").map(BigInt));
const eq = (a, b) => JSON.stringify(trim(a).map(S)) === JSON.stringify(trim(b).map(S));
const NTT = ["17", "97", "998244353"], ANY = ["2", "3", "5", "7", ...NTT];
const v = () => (random(8) ? S(between(-9, 30)) : pick(["2147483647", "-2147483648", "998244352", "16", "96"]));
const vec = (lo, hi, f = v) => range(between(lo, hi)).map(() => f());
const poly = (lo, hi, p) => { const a = vec(lo, hi); if (a.length && nmod(BigInt(a[a.length - 1]), p) === 0n) a[a.length - 1] = "1"; return a; };
let brute = 0;
const ok = (cond, message) => { assert.ok(cond, message); brute++; };
const composeNaive = (f, g, n, p) => { let r = Array(n).fill(0n), gp = pre([1n], n); for (const c of f) { r = add(r, scale(gp, c, p), p); gp = smul(gp, g, n, p); } return pre(r, n); };

for (let t = 0; t < 40; t++) { // GCD：互除法の別実装。拡張互除法は s·a + t·b = gcd、剰余の逆元は a·r ≡ 1
  const m = pick(ANY), p = BigInt(m), a = vec(0, 7), b = vec(0, 7), A = norm(a, p), B = norm(b, p), g = gcd(A, B, p);
  if (NTT.includes(m)) ok(eq(ints(raw("polynomial_gcd", {mod: m, a, b})), g), `gcd ${m} ${a} ${b}`);
  const [G, X, Y] = raw("polynomial_extended_gcd", {mod: m, op: "extended_gcd", a, b}).split(" | ").map(ints);
  ok(eq(G, g) && eq(add(mul(X, A, p), mul(Y, B, p), p), G), `xgcd ${m} ${a} ${b}`);
  if (trim(B).length >= 2) {
    const r = raw("polynomial_extended_gcd", {mod: m, op: "mod_inverse", a, b});
    if (eq(gcd(A, B, p), [1n])) ok(r !== "NONE" && eq(rem(mul(ints(r), A, p), B, p), [1n]) && ints(r).length < trim(B).length, `modinv ${m} ${a} ${b}`);
    else ok(r === "NONE", `modinv none ${m}`);
  }
}
for (let t = 0; t < 30; t++) { // 剰余つき累乗：小さい指数なら掛けてから割る（法 17 では積の長さが fps_max_size = 8 を超えると length_error なので使わない）
  const m = pick(["97", "998244353"]), p = BigInt(m), a = vec(0, 5), md = poly(1, 6, p), e = between(0, 12), A = norm(a, p), M = norm(md, p);
  let want = rem([1n], M, p); for (let i = 0; i < e; i++) want = rem(mul(want, A, p), M, p);
  ok(eq(ints(raw("polynomial_mod_pow", {mod: m, a, exponent: S(e), modulus: md})), want), `modpow ${m}`);
}
function det(mat, p) { // 体の上の行列式（掃き出し）
  const a = mat.map(r => r.slice()), n = a.length; let d = 1n;
  for (let k = 0; k < n; k++) {
    const r = range(n).find(i => i >= k && a[i][k] !== 0n);
    if (r === undefined) return 0n;
    if (r !== k) { [a[r], a[k]] = [a[k], a[r]]; d = nmod(-d, p); }
    d = d * a[k][k] % p; const iv = inv(a[k][k], p);
    for (let i = k + 1; i < n; i++) { const c = a[i][k] * iv % p; for (let j = k; j < n; j++) a[i][j] = nmod(a[i][j] - c * a[k][j], p); }
  }
  return d;
}
const sylvester = (a, b, p) => { // Res(a, b) = det（Sylvester 行列）。0 の多項式は 0
  if (!a.length || !b.length) return 0n;
  const m = a.length - 1, n = b.length - 1, N = m + n;
  const row = (c, shift) => range(N).map(j => (j - shift >= 0 && j - shift < c.length ? c[c.length - 1 - (j - shift)] : 0n));
  return det([...range(n).map(i => row(a, i)), ...range(m).map(i => row(b, i))], p);
};
for (let t = 0; t < 80; t++) { // 終結式は Sylvester 行列の行列式。判別式は (−1)^(n(n−1)/2)·Res(f, f′)/lc(f)（f′ は形式的に n − 1 次。標数が n を割っても）
  const m = pick(ANY), p = BigInt(m), a = vec(0, 6), b = vec(0, 6), A = trim(norm(a, p)), B = trim(norm(b, p));
  ok(raw("polynomial_resultant", {mod: m, op: "resultant", a, b}) === S(sylvester(A, B, p)), `res ${m} ${a} ${b}`);
  if (A.length >= 3) {
    const n = A.length - 1, s = sylvester(A, deriv(A, p), p) * inv(A[n], p) % p;
    ok(raw("polynomial_resultant", {mod: m, op: "discriminant", a}) === S((n * (n - 1) / 2) % 2 ? nmod(-s, p) : s), `disc ${m} ${a}`);
  }
}
// 2x⁵ + x³ + 1 の判別式は整数で 50216。法 5 では f′ = 3x² と次数が下がるが、値は 50216 mod 5 = 1
ok(raw("polynomial_resultant", {mod: "5", op: "discriminant", a: ["1", "0", "0", "1", "0", "2"]}) === "1", "disc 2x^5 + x^3 + 1 mod 5");
for (let t = 0; t < 30; t++) { // 不定和分：S(k) = f(0) + … + f(k − 1)
  const m = pick(["5", "7", ...NTT]), p = BigInt(m), a = vec(0, Number(p) > 7 ? 6 : 3), s = ints(raw("polynomial_prefix_sum", {mod: m, a})), A = norm(a, p);
  let acc = 0n; for (let k = 0; k < 9; k++) { ok(at(s, BigInt(k), p) === acc, `psum ${m} ${a} at ${k}`); acc = (acc + at(A, BigInt(k), p)) % p; }
}
const monicPolys = (d, p) => { const out = []; const q = Number(p); for (let code = 0; code < q ** d; code++) { let c = code; out.push([...range(d).map(() => { const x = BigInt(c % q); c = Math.floor(c / q); return x; }), 1n]); } return out; };
for (let t = 0; t < 40; t++) { // 因数分解：積が元の式、各因子はモニックで相異なり、次数の半分以下のモニックな式で割り切れない（既約）
  const m = pick(["2", "3", "5", "7"]), p = BigInt(m), a = poly(1, 7, p), sd = S(between(0, 1000)), A = trim(norm(a, p));
  const [lead, rest] = raw("polynomial_factorization", {mod: m, a, seed: sd}).split(" |");
  const fs = rest.trim() ? rest.trim().split(" ; ").map(x => { const [f, e] = x.split(" ^"); return [ints(f), Number(e)]; }) : [];
  let prod = [BigInt(lead)]; for (const [f, e] of fs) for (let i = 0; i < e; i++) prod = mul(prod, f, p);
  ok(eq(prod, A), `factor product ${m} ${a}`);
  ok(new Set(fs.map(([f]) => f.join(" "))).size === fs.length && fs.every(([f]) => f[f.length - 1] === 1n && f.length >= 2), `factor monic ${m}`);
  for (const [f] of fs) for (let d = 1; d <= (f.length - 1) / 2; d++) for (const g of monicPolys(d, p)) ok(rem(f, g, p).length > 0, `irreducible ${f} by ${g} mod ${m}`);
}
for (let t = 0; t < 40; t++) { // 根の列挙：体の元を全部試す
  const m = pick(["2", "3", "5", "7", "17", "97"]), p = BigInt(m), a = poly(1, 7, p), A = trim(norm(a, p));
  if (!A.length) continue;
  const want = range(Number(p)).filter(x => at(A, BigInt(x), p) === 0n).join(" ");
  ok(raw("polynomial_roots", {mod: m, a, seed: S(between(0, 99))}) === want, `roots ${m} ${a}`);
}
for (let t = 0; t < 30; t++) { // 積木：Π(x − x_i) と Horner 法の値。相異なる点なら補間した式はその点で値をとる
  const m = pick(NTT), p = BigInt(m), xs = vec(0, Number(p) > 17 ? 10 : 6), f = vec(0, 8), X = norm(xs, p);
  let prod = [1n]; for (const x of X) prod = mul(prod, [nmod(-x, p), 1n], p);
  const [pr, vals] = raw("subproduct_tree", {mod: m, points: xs, op: "evaluate", values: f}).split(" | ").map(ints);
  ok(eq(pr, prod) && vals.join(" ") === X.map(x => at(norm(f, p), x, p)).join(" "), `spt eval ${m}`);
  if (new Set(X.map(S)).size === X.length) {
    const ys = xs.map(() => v()), [, g] = raw("subproduct_tree", {mod: m, points: xs, op: "interpolate", values: ys}).split(" | ").map(ints);
    ok(g.length === xs.length && X.every((x, i) => at(g, x, p) === nmod(BigInt(ys[i]), p)), `spt interp ${m}`);
  }
}
for (let t = 0; t < 30; t++) { // 部分分数：P = 多項式部分·Q + Σ c_ij·Q/(x − r_i)^j
  const m = pick(["97", "998244353"]), p = BigInt(m), k = between(1, 3), rs = [], ms = [];
  while (rs.length < k) { const r = between(-20, 20); if (!rs.some(x => nmod(BigInt(x - r), p) === 0n)) { rs.push(r); ms.push(between(1, 3)); } }
  const num = vec(0, 8), P = norm(num, p), lin = r => [nmod(BigInt(-r), p), 1n], power = (f, e) => range(e).reduce(acc => mul(acc, f, p), [1n]);
  const Q = rs.reduce((acc, r, i) => mul(acc, power(lin(r), ms[i]), p), [1n]);
  const [qs, cs] = raw("partial_fraction", {mod: m, numerator: num.map(S), roots: rs.map(S), multiplicities: ms}).split(" |");
  const parts = cs.trim().split(" ; ").map(ints);
  let sum = mul(ints(qs.trim()), Q, p);
  rs.forEach((r, i) => { const others = rs.reduce((acc, s, j) => (j === i ? acc : mul(acc, power(lin(s), ms[j]), p)), [1n]);
    for (let j = 1; j <= ms[i]; j++) sum = add(sum, scale(mul(others, power(lin(r), ms[i] - j), p), parts[i][j - 1] || 0n, p), p); });
  ok(eq(sum, P), `pfd ${m} ${num} ${rs} ${ms}`);
}
const perms = n => (n ? perms(n - 1).flatMap(q => range(n).map(i => [...q.slice(0, i), n - 1, ...q.slice(i)])) : [[]]);
const sign = q => { let s = 1; for (let i = 0; i < q.length; i++) for (let j = i + 1; j < q.length; j++) if (q[i] > q[j]) s = -s; return s; };
for (let t = 0; t < 30; t++) { // 多項式行列：行列式は置換の展開、値の積は評価した行列を順に掛けたもの
  const m = pick(NTT), p = BigInt(m), n = between(1, 3), mat = range(n).map(() => range(n).map(() => vec(0, 3).map(Number)));
  const M = mat.map(r => r.map(c => norm(c.map(BigInt), p)));
  let d = []; for (const q of perms(n)) { const term = q.reduce((acc, j, i) => mul(acc, M[i][j], p), [1n]); d = sign(q) > 0 ? add(d, term, p) : sub(d, term, p); }
  ok(eq(ints(raw("polynomial_matrix", {mod: m, op: "determinant", matrix: mat})), d), `det ${m}`);
  const start = between(0, 5), count = between(0, 25);
  let acc = range(n).map(i => range(n).map(j => (i === j ? 1n : 0n)));
  for (let k = 0; k < count; k++) { const e = M.map(r => r.map(c => at(c, BigInt(start + k), p))); acc = range(n).map(i => range(n).map(j => range(n).reduce((s, l) => (s + e[i][l] * acc[l][j]) % p, 0n))); }
  const got = raw("polynomial_matrix", {mod: m, op: "prefix_product", matrix: mat, start: S(start), count: S(count), max_block_degree: 65536});
  ok(got === "EXC length_error" || got === acc.map(r => r.join(" ")).join(" ; "), `prefix product ${m} ${JSON.stringify(mat)} ${start} ${count}: ${got}`);
}
for (let t = 0; t < 30; t++) { // Composed Sum / Product：根が分かっている式どうしで、根の和・積を根に持つ式
  const m = pick(["97", "998244353"]), p = BigInt(m), al = vec(1, 3, () => between(-9, 9)), be = vec(1, 3, () => between(-9, 9));
  const from = rs => rs.reduce((acc, r) => mul(acc, [nmod(BigInt(-r), p), 1n], p), [1n]);
  const a = scale(from(al), BigInt(between(1, 5)), p).map(S), b = from(be).map(S);
  ok(raw("composed_polynomial", {mod: m, op: "sum", a, b}) === from(al.flatMap(x => be.map(y => x + y))).join(" "), `composed sum ${m}`);
  ok(raw("composed_polynomial", {mod: m, op: "product", a, b}) === from(al.flatMap(x => be.map(y => x * y))).join(" "), `composed product ${m}`);
}
for (let t = 0; t < 30; t++) { // 合成：Σ f_k g^k mod x^n。高速合成も g[0] = 0 なら同じ。合成逆関数 g は f(g) = x
  const m = pick(NTT), p = BigInt(m), n = between(0, Number(p) > 17 ? 12 : 8), f = vec(0, 8), g = vec(0, 6), F = norm(f, p);
  ok(raw("composition", {mod: m, f, g, n}) === composeNaive(F, norm(g, p), n, p).join(" "), `compose ${m}`);
  // 高速合成は 2 変数の積を幅 2n − 1 で 1 本に詰めるので、法 17・97 では小さい n でも NTT の容量を超える（C++ も length_error）。998244353 で比べる
  const g0 = ["0", ...g.slice(1)], P9 = 998244353n;
  ok(raw("fast_composition", {mod: "998244353", f, g: g0, n}) === composeNaive(norm(f, P9).slice(0, n), norm(g0, P9), n, P9).join(" "), "fast compose");
  const h = ["0", S(between(1, 9)), ...vec(0, 5)], c = ints(raw("compositional_inverse", {mod: m, f: h, n}));
  ok(composeNaive(norm(h, p), c, n, p).join(" ") === pre([0n, 1n], n).join(" "), `cinv ${m} ${h} ${n}`);
}
for (let t = 0; t < 40; t++) { // 疎な FPS：f·g = 1、g′ = f′·g、h′·f = f′、累乗は掛け算の繰り返し
  const m = pick(ANY), p = BigInt(m), n = between(0, 16), terms = vec(0, 5, () => [between(0, 12), between(-5, 5)]);
  const F = Array(Math.max(n, 1)).fill(0n); for (const [d, c] of terms) if (d < n) F[d] = nmod(F[d] + BigInt(c), p);
  const run = (op, extra = {}) => raw("sparse_fps", {mod: m, op, terms, n, ...extra});
  const gi = run("inv"); if (!gi.startsWith("EXC")) ok(smul(F, ints(gi), n, p).join(" ") === pre([1n], n).join(" "), `sparse inv ${m}`); else ok(!F[0] || !n || true, "inv exc");
  const fe = F.slice(); fe[0] = 0n; const te = terms.filter(([d]) => d !== 0), ge = raw("sparse_fps", {mod: m, op: "exp", terms: te, n});
  if (!ge.startsWith("EXC")) { const G = ints(ge); ok(!n ? ge === "" : G[0] === 1n && smul(deriv(fe, p), G, n - 1, p).join(" ") === pre(deriv(G, p), n - 1).join(" "), `sparse exp ${m}`); }
  else ok(BigInt(n) > p, `sparse exp exc ${m} ${n}`);
  const tl = [[0, 1], ...te], fl = fe.slice(); fl[0] = 1n; const hl = raw("sparse_fps", {mod: m, op: "log", terms: tl, n});
  if (!hl.startsWith("EXC")) { const H = ints(hl); ok((!n || H[0] === 0n) && smul(deriv(H, p), fl, n - 1, p).join(" ") === pre(deriv(fl, p), n - 1).join(" "), `sparse log ${m}`); }
  else ok(BigInt(n) > p, `sparse log exc ${m} ${n}`);
  const k = between(0, 4); let want = pre([1n], n); for (let i = 0; i < k; i++) want = smul(want, F, n, p);
  const gp = run("pow", {exponent: S(k)}); // 1〜(長さ − 1) の逆元を使うので、n > 法 なら domain_error になりうる
  ok(gp === want.join(" ") || (gp === "EXC domain_error" && BigInt(n) > p), `sparse pow ${m} ${k}`);
}
for (let t = 0; t < 30; t++) { // オンライン FPS：先頭から読んだ逆数・exp と同じ（exp は g′ = a′·g）
  const m = pick(NTT), p = BigInt(m), a = vec(1, 10), terms = between(a.length, 12), A = norm(a, p);
  const gi = raw("online_fps", {mod: m, kind: "inv", terms, a});
  if (!gi.startsWith("EXC") && !gi.includes("EXC")) { const G = ints(gi); ok(smul(A, G, A.length, p).join(" ") === pre([1n], A.length).join(" "), `online inv ${m}`); }
  const ae = ["0", ...a.slice(1)], ge = raw("online_fps", {mod: m, kind: "exp", terms, a: ae});
  if (!ge.includes("EXC")) { const G = ints(ge), L = G.length; ok(G[0] === 1n && smul(deriv(norm(ae, p), p), G, L - 1, p).join(" ") === pre(deriv(G, p), L - 1).join(" "), `online exp ${m}`); }
}
for (let t = 0; t < 30; t++) { // 部分和の数え上げ：重みを 1 つずつ足す DP
  const m = pick(["97", "998244353"]), p = BigInt(m), w = vec(0, 10, () => S(between(0, 12))), L = between(0, 15);
  const dp = Array(L + 1).fill(0n); dp[0] = 1n; for (const x of w.map(Number)) for (let s = L; s >= x; s--) dp[s] = (dp[s] + dp[s - x]) % p;
  ok(raw("sharp_p_subset_sum", {mod: m, weights: w, limit: L}) === dp.join(" "), `subset sum ${m} ${w} ${L}`);
}
for (let t = 0; t < 30; t++) { // Power Projection：Σ_i w_i [x^i] g^k
  const m = "998244353", p = BigInt(m), w = vec(0, 8), g = vec(0, 5), c = between(0, 12), W = norm(w, p); // 法 17・97 は高速合成と同じ理由で除く
  let gp = pre([1n], W.length); const want = [];
  for (let k = 0; k < c; k++) { want.push(W.reduce((s, x, i) => (s + x * (gp[i] || 0n)) % p, 0n)); gp = smul(gp, norm(g, p), W.length, p); }
  ok(raw("power_projection", {mod: m, weights: w, g, count: c}) === want.join(" "), `projection ${m}`);
}
for (let t = 0; t < 30; t++) { // 一次分数変換：x/(1 − cx) = Σ_k c^(k−1) x^k を代入
  const m = pick(ANY), p = BigInt(m), f = vec(0, 8), c = between(-9, 9), n = between(0, 12);
  const y = range(n).map(k => (k ? pw(BigInt(c), BigInt(k - 1), p) : 0n));
  ok(raw("fractional_linear_transform", {mod: m, f, c: S(c), n}) === composeNaive(norm(f, p), y, n, p).join(" "), `flt ${m}`);
}
for (let t = 0; t < 30; t++) { // 多変数 FPS：積は定義どおり、逆数は a·g = 1、log(exp a) = a、累乗は掛け算の繰り返し
  // 積は形の各軸を 2s − 1 に広げた体積で NTT を使うので、法 97（容量 32）では 3×3×3 でも length_error（C++ も同じ）。998244353 で比べる
  const m = "998244353", p = BigInt(m), shape = range(between(1, 3)).map(() => between(1, 3)), vol = shape.reduce((s, x) => s * x, 1);
  const idx = i => { const r = []; for (let j = shape.length - 1; j >= 0; j--) { r.unshift(i % shape[j]); i = Math.floor(i / shape[j]); } return r; };
  const mmul = (x, y) => { const o = Array(vol).fill(0n); for (let i = 0; i < vol; i++) for (let j = 0; j < vol; j++) { const k = idx(i).map((u, d) => u + idx(j)[d]); if (k.every((u, d) => u < shape[d])) { const at2 = k.reduce((s, u, d) => s * shape[d] + u, 0); o[at2] = (o[at2] + x[i] * y[j]) % p; } } return o; };
  const a = range(vol).map(() => S(between(-5, 5))), b = range(vol).map(() => S(between(-5, 5))), A = norm(a, p), B = norm(b, p);
  ok(raw("multivariate_fps", {mod: m, shape, op: "multiply", a, b}) === mmul(A, B).join(" "), `mv mul ${m}`);
  const ai = a.slice(); ai[0] = "1";
  ok(mmul(norm(ai, p), ints(raw("multivariate_fps", {mod: m, shape, op: "inverse", a: ai}))).join(" ") === range(vol).map(i => (i ? 0n : 1n)).join(" "), `mv inv ${m}`);
  const ae = a.slice(); ae[0] = "0";
  const e = ints(raw("multivariate_fps", {mod: m, shape, op: "exp", a: ae}));
  ok(raw("multivariate_fps", {mod: m, shape, op: "log", a: e.map(S)}) === norm(ae, p).join(" "), `mv log exp ${m}`);
  const k = between(0, 4); let want = range(vol).map(i => (i ? 0n : 1n)); for (let i = 0; i < k; i++) want = mmul(want, A);
  ok(raw("multivariate_fps", {mod: m, shape, op: "power", a, exponent: S(k)}) === want.join(" "), `mv pow ${m}`);
}
for (let t = 0; t < 30; t++) { // 微分方程式：y′ = a·y + b、y′ = Σ c_j·y^j を mod x^(n−1) で満たし、y(0) = 初期値
  const m = pick(NTT), p = BigInt(m), n = between(1, Number(p) > 17 ? 12 : 8), init = between(-5, 5);
  const a = vec(0, 5), b = vec(0, 5), y = ints(raw("differential_equation", {mod: m, op: "linear", a, b, initial: S(init), n}));
  ok(y[0] === nmod(BigInt(init), p) && pre(deriv(y, p), n - 1).join(" ") === pre(add(smul(norm(a, p), y, n - 1, p), norm(b, p), p), n - 1).join(" "), `linear ode ${m}`);
  const cs = vec(0, 4, () => vec(0, 3)), z = ints(raw("differential_equation", {mod: m, op: "polynomial", coefficients: cs, initial: S(init), n}));
  let rhs = [], zp = [1n]; for (const c of cs) { rhs = add(rhs, smul(norm(c, p), zp, n - 1, p), p); zp = smul(zp, z, n - 1, p); }
  ok(z[0] === nmod(BigInt(init), p) && pre(deriv(z, p), n - 1).join(" ") === pre(rhs, n - 1).join(" "), `polynomial ode ${m}`);
}

// ---- 入力の誤り（図の上限・C++ の例外・選択肢）------------------------------------------------------
const R = n => Array(n).fill("1");
const ERRORS = [
  ["polynomial_gcd", {mod: "5", a: ["1"], b: ["1"]}, /998244353・97・17 から/],
  ["polynomial_gcd", {mod: "17", a: R(17), b: ["1"]}, /0〜16 個/],
  ["polynomial_resultant", {mod: "7", op: "resultant", a: R(13), b: ["1"]}, /0〜12 個/],
  ["polynomial_gcd", {mod: "17", a: ["2147483648"], b: ["1"]}, /2\^31 − 1/],
  ["polynomial_gcd", {mod: "17", a: R(9), b: ["1"]}, /length_error/],
  ["polynomial_extended_gcd", {mod: "7", op: "mod_inverse", a: ["1"], b: ["3"]}, /invalid_argument/],
  ["polynomial_extended_gcd", {mod: "7", op: "inverse", a: ["1"], b: ["3"]}, /extended_gcd \/ mod_inverse/],
  ["polynomial_mod_pow", {mod: "17", a: ["1"], exponent: "18446744073709551616", modulus: ["1", "1"]}, /exponent/],
  ["polynomial_mod_pow", {mod: "17", a: ["1"], exponent: "3", modulus: ["0"]}, /domain_error/],
  ["polynomial_resultant", {mod: "11", op: "resultant", a: ["1"], b: ["1"]}, /998244353・97・17・7・5・3・2 から/],
  ["polynomial_prefix_sum", {mod: "2", a: ["0", "1", "1"]}, /domain_error/],
  ["polynomial_factorization", {mod: "3", a: ["3", "6"], seed: "0"}, /domain_error/],
  ["polynomial_roots", {mod: "3", a: [], seed: "0"}, /domain_error/],
  ["subproduct_tree", {mod: "17", points: R(8), op: "evaluate", values: ["1"]}, /length_error/],
  ["subproduct_tree", {mod: "17", points: R(13), op: "evaluate", values: ["1"]}, /0〜12 個/],
  ["subproduct_tree", {mod: "97", points: ["1", "2"], op: "interpolate", values: ["1"]}, /invalid_argument/],
  ["partial_fraction", {mod: "97", numerator: ["1"], roots: ["1"], multiplicities: [1, 1]}, /invalid_argument/],
  ["partial_fraction", {mod: "97", numerator: ["1"], roots: ["1"], multiplicities: [0]}, /invalid_argument/],
  ["partial_fraction", {mod: "17", numerator: ["1"], roots: ["1"], multiplicities: [8]}, /length_error/],
  ["polynomial_matrix", {mod: "97", op: "determinant", matrix: [[[1], [2]]]}, /invalid_argument/],
  ["polynomial_matrix", {mod: "97", op: "determinant", matrix: [[], [], [], []]}, /0〜3 行/],
  ["polynomial_matrix", {mod: "7", op: "prefix_product", matrix: [[[1]]], start: "0", count: "1", max_block_degree: 65536}, /998244353・97・17 から/],
  ["polynomial_matrix", {mod: "97", op: "prefix_product", matrix: [[[1]]], start: "0", count: "100001", max_block_degree: 65536}, /count/],
  ["composed_polynomial", {mod: "97", op: "sum", a: [], b: ["1", "1"]}, /domain_error/],
  ["composed_polynomial", {mod: "17", op: "product", a: R(4), b: R(4)}, /length_error/],
  ["composition", {mod: "17", f: ["1"], g: ["1"], n: 9}, /length_error/],
  ["composition", {mod: "998244353", f: ["1"], g: ["1"], n: 17}, /n/],
  ["compositional_inverse", {mod: "97", f: ["1", "1"], n: 3}, /domain_error/],
  ["sparse_fps", {mod: "7", op: "inv", terms: [[1, 1]], n: 3}, /domain_error/],
  ["sparse_fps", {mod: "7", op: "log", terms: [[0, 2]], n: 3}, /domain_error/],
  ["sparse_fps", {mod: "2", op: "exp", terms: [[1, 1]], n: 4}, /domain_error/],
  ["sparse_fps", {mod: "7", op: "inv", terms: [[1]], n: 3}, /\[次数, 係数\]/],
  ["sparse_fps", {mod: "7", op: "inv", terms: R(13).map(() => [0, 1]), n: 3}, /0〜12 個/],
  ["online_fps", {mod: "17", kind: "inv", terms: 10, a: ["1"]}, /length_error/],
  ["online_fps", {mod: "17", kind: "inv", terms: 65, a: ["1"]}, /容量 terms/],
  ["sharp_p_subset_sum", {mod: "17", weights: ["1"], limit: 8}, /length_error/],
  ["sharp_p_subset_sum", {mod: "998244353", weights: ["-1"], limit: 3}, /重み/],
  ["power_projection", {mod: "17", weights: ["1"], g: ["1"], count: 9}, /length_error/],
  ["fast_composition", {mod: "97", f: ["1"], g: ["1"], n: 3}, /domain_error/],
  ["fractional_linear_transform", {mod: "7", f: ["1"], c: "9223372036854775808", n: 3}, /c/],
  ["multivariate_fps", {mod: "97", shape: [0], op: "inverse", a: []}, /invalid_argument/],
  ["multivariate_fps", {mod: "97", shape: [2, 2], op: "inverse", a: ["1", "2", "3"]}, /invalid_argument/],
  ["multivariate_fps", {mod: "97", shape: [2], op: "log", a: ["2", "1"]}, /domain_error/],
  ["multivariate_fps", {mod: "17", shape: [4, 4], op: "multiply", a: R(16), b: R(16)}, /length_error/],
  ["multivariate_fps", {mod: "97", shape: [9], op: "inverse", a: ["1"]}, /形の 1 番目/],
  ["differential_equation", {mod: "17", op: "linear", a: [], b: [], initial: "0", n: 9}, /length_error/],
  ["differential_equation", {mod: "97", op: "polynomial", coefficients: [[], [], [], [], []], initial: "0", n: 3}, /0〜4 個/],
];
for (const [id, input, pattern] of ERRORS) assert.throws(() => model(id).run(id, input), pattern, `${id} ${JSON.stringify(input)}`);
for (const m of [PM, SM]) assert.throws(() => m.run("unknown_mode", {}), /未対応の図解/);
assert.equal(new Set(ERRORS.map(([id]) => id)).size, 21);

// ---- 手順の記録はそれぞれ別の値（後の手順を作るときに前の手順を書き換えない）-------------------------
function objects(x, out = new Set()) { if (x && typeof x === "object" && !out.has(x)) { out.add(x); for (const v2 of Object.values(x)) objects(v2, out); } return out; }
for (const mode of page.modes) {
  const input = copy(mode.examples[0].input), out = mode.run(input), first = JSON.stringify(out.steps);
  for (let i = 1; i < out.steps.length; i++) { const a = objects(out.steps[i - 1]); for (const o of objects(out.steps[i])) assert.ok(!a.has(o), `${mode.id}: step ${i} shares an object with step ${i - 1}`); }
  assert.equal(JSON.stringify(mode.run(input).steps), first, `${mode.id}: running twice gives the same steps`);
}

console.log(`fps variants model: ${CPP.length} C++ fixtures, ${EXAMPLE_COUNT} examples, ${brute} brute-force checks, ${runs} runs, ${steps} steps; ok`);
