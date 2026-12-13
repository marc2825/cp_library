"use strict";
// 数値解析（numerical_analysis）のページの 11 件を確かめる。
// ・long_double.js（x87 の long double の再現）を、正確な有理数・double・JS の Math と比べる。作業中は四則・fma・sqrt・frexp・ldexp・
//   10 進の読み書き・比較を C++ と約 8 万件照合し、すべてビット単位で一致した（exp・log1p は glibc の x87 命令と約 9% で 1 ulp 違う）。
// ・作業中に C++（numerical_analysis/all.hpp を読み込むドライバ）で出した値（下の CPP・EXAMPLE_CPP）と比べる。long double は
//   仮数 64 ビットと指数で書いた正規形（M p E = M·2^E）で、ビット単位で一致すること。作業中は同じ比較を乱択入力で約 3,000 件行い、
//   すべて一致した。exp・log1p を使う入力だけは 10^−12 程度の差を許す（glibc と最後の 1 ulp が違うことがあるため）。
// ・ページの最初の例（C++ の使用例）が、解説の出力（std::setprecision(6)）と同じ値になることを確かめる。
// ・別の方法と比べる：整数の根を持つ二次式・多項式の根、√k への収束、3 次以下の多項式の Simpson 則、多項式の適応 Simpson 則、
//   補償和と正確な和、log-sum-exp と double の計算、almost_equal と正確な定義、三重対角の解の残差。
// ・入力の誤り、手順の形と独立性、欄の往復を確かめる。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/numerical_analysis/";
global.NTModular = require("../../visualizations/number_theory_basic/modular_model.js");
const LD = global.LongDouble = require(DIR + "long_double.js");
global.NACommon = require(DIR + "common_model.js");
for (const [name, file] of [["NARoots", "roots_model"], ["NAIntegration", "integration_model"], ["NAArithmetic", "arithmetic_model"]]) global[name] = require(DIR + file + ".js");
global.document = {documentElement: {dataset: {}}};
require("../../visualizations/assets/viewer.js");
const {readField} = global.Viewer;
global.Figures = {};
let page;
global.Viewer = {start: p => { page = p; }};
global.location = {hash: ""};
global.history = {replaceState() {}};
require(DIR + "app.js");
assert.equal(page.modes.length, 11);
assert.equal(new Set(page.modes.map(m => m.id)).size, 11);
const byId = Object.fromEntries(page.modes.map(m => [m.id, m]));
const copy = x => JSON.parse(JSON.stringify(x));
let seed = 20261213;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const ri = (lo, hi) => lo + random(hi - lo + 1);
const pick = a => a[random(a.length)];
const range = n => Array.from({length: n}, (_, i) => i);
const R = LD.R;
let checks = 0;

// ---- long double ----------------------------------------------------------------------------------
const exact = x => { const [n, d] = LD.rational(x); return R.of(n, d); };
const randomDouble = () => { const v = (random(2) ? -1 : 1) * (random(1 << 20) + 1) * 2 ** ri(-60, 40) / (random(1 << 10) + 1); return v; };
for (let i = 0; i < 3000; ++i) {
  const a = randomDouble(), b = randomDouble(), x = LD.fromNumber(a), y = LD.fromNumber(b);
  assert.equal(LD.toNumber(x), a);
  // 53 ビットどうしの積は 106 ビットになりうるが、21 ビット × 21 ビットの整数部分の積は正確
  const p = LD.fromInt(random(1 << 21)), q = LD.fromInt(random(1 << 21));
  assert.equal(R.cmp(exact(LD.mul(p, q)), R.mul(exact(p), exact(q))), 0);
  // double の演算と、long double の結果を double に丸めた値は 1 ulp 以内（二重丸め）
  for (const [l, d] of [[LD.add(x, y), a + b], [LD.sub(x, y), a - b], [LD.mul(x, y), a * b], [LD.div(x, y), a / b], [LD.sqrt(LD.abs(x)), Math.sqrt(Math.abs(a))]]) {
    const v = LD.toNumber(l);
    assert.ok(Math.abs(v - d) <= Math.abs(d) * 2 ** -52, `${v} vs ${d}`);
  }
  // fma は 1 回だけ丸める：a·b + c の正確な値との差は 0.5 ulp 以下
  const c = LD.fromNumber(randomDouble()), f = LD.fma(x, y, c), want = R.add(R.mul(exact(x), exact(y)), exact(c));
  if (!R.isZero(want)) {
    const err = R.abs(R.sub(exact(f), want)), [fm, fe] = LD.frexp(f);
    assert.ok(R.cmp(err, R.of(1n << BigInt(Math.max(0, fe - 65)), 1n << BigInt(Math.max(0, 65 - fe)))) <= 0, "fma half ulp");
    assert.ok(LD.lt(LD.abs(fm), LD.fromInt(1)));
  }
  // 10 進：最短の文字列を読み直すと同じ値、%g は double の toPrecision と同じ桁
  assert.ok(LD.same(LD.parse(LD.str(x)), x));
  const pr = ri(1, 15);
  assert.equal(Number(LD.g(x, pr)), Number(a.toPrecision(pr)), `g ${a} ${pr}`);
  // frexp / ldexp
  const [m, e] = LD.frexp(x);
  assert.ok(LD.same(LD.ldexp(m, e), x));
  // exp・log1p は JS の Math と近い
  const s = (random(2000) - 1000) / 37;
  assert.ok(Math.abs(LD.toNumber(LD.exp(LD.fromNumber(s))) - Math.exp(s)) <= Math.exp(s) * 2 ** -50);
  const t = Math.abs(a) % 50;
  assert.ok(Math.abs(LD.toNumber(LD.log1p(LD.fromNumber(t))) - Math.log1p(t)) <= Math.abs(Math.log1p(t)) * 2 ** -50 + 1e-300);
  checks += 12;
}
// 端の値：非正規化数・溢れ・符号つきの 0・NaN
assert.equal(LD.key(LD.parse("4e-4951")), "9223372036854775808p-16508"); // 最小の非正規化数 2^−16445
assert.equal(LD.key(LD.parse("1e-4952")), "0");
assert.equal(LD.key(LD.parse("1.2e4932")), "inf");
assert.equal(LD.key(LD.add(LD.zero(true), LD.zero(true))), "-0");
assert.equal(LD.key(LD.sub(LD.fromInt(1), LD.fromInt(1))), "0");
assert.equal(LD.key(LD.div(LD.fromInt(1), LD.zero(true))), "-inf");
assert.equal(LD.key(LD.mul(LD.inf(), LD.zero())), "nan");
assert.equal(LD.key(LD.sqrt(LD.zero(true))), "-0");
assert.equal(LD.eq(LD.NAN, LD.NAN), false);
assert.equal(LD.str(LD.parse("0.1")), "0.1");
assert.equal(LD.g(LD.parse("1.41421356237"), 6), "1.41421");
assert.equal(LD.g(LD.parse("1e-5"), 6), "1e-05");
checks += 12;

// ---- C++ との突き合わせ ----------------------------------------------------------------------------
const run = (id, input) => {
  try { return byId[id].run(copy(input)).raw; } catch (e) {
    const m = /C\+\+ は (\w+) を投げます/.exec(e.message);
    if (!m) throw e;
    return `error ${m[1]}`;
  }
};
const keyNum = t => { const m = /^(-?)(\d+)p(-?\d+)$/.exec(t); return m ? LD.toNumber(LD.round(m[1] === "-", BigInt(m[2]), 1n, Number(m[3]))) : null; };
// 数は相対 10^−12、または行の中の最大の数の 10^−12 倍まで（推定誤差は近い 2 つの値の差なので、1 ulp の違いが相対的に大きくなる）
const nearly = (a, b) => {
  const x = a.split(" "), y = b.split(" ");
  if (x.length !== y.length) return false;
  const scale = Math.max(0, ...x.map(keyNum).filter(v => v !== null && Number.isFinite(v)).map(Math.abs));
  return x.every((t, i) => { if (t === y[i]) return true; const u = keyNum(t), v = keyNum(y[i]); return u !== null && v !== null && Math.abs(u - v) <= 1e-12 * Math.max(Math.abs(u), Math.abs(v), scale); });
};
const usesExp = (id, input) => id === "log_sum_exp" || input.kind === "exp";
const same = (id, input, got, want) => got === want || (usesExp(id, input) && nearly(got, want));
const CPP = [
  ["quadratic",{"a":"8.29","b":"-2","c":"9"},"converged 0 0"],
  ["quadratic",{"a":"-4","b":"-3","c":"-4"},"converged 0 0"],
  ["quadratic",{"a":"-5.303e248","b":"-4","c":"6e25"},"converged 0 2 -14922202519394204589p-434 14922202519394204590p-434"],
  ["quadratic",{"a":"6","b":"-1","c":"-7"},"converged 0 2 -9223372036854775808p-63 10760600709663905109p-63"],
  ["quadratic",{"a":"-6","b":"-8e7","c":"-7"},"converged 0 2 -14660155037013237126p-40 -13539969179683935613p-87"],
  ["quadratic",{"a":"-0.9803","b":"6.13","c":"-9"},"converged 0 2 10862405964843484340p-62 17975332781417749824p-62"],
  ["quadratic",{"a":"inf","b":"0","c":"5"},"error invalid_argument"],
  ["quadratic",{"a":"-3","b":"-9","c":"5"},"converged 0 2 -16044318591110523876p-62 17674084286626881317p-65"],
  ["quadratic",{"a":"-2","b":"-5","c":"-6"},"converged 0 0"],
  ["quadratic",{"a":"2","b":"-5","c":"-2"},"converged 0 2 -12941536855771317656p-65 13146907153039884467p-62"],
  ["quadratic",{"a":"4.86","b":"7.49","c":"9"},"converged 0 0"],
  ["quadratic",{"a":"2","b":"7","c":"2"},"converged 0 2 -14693480342002843698p-62 -11579365779944111727p-65"],
  ["quadratic",{"a":"3","b":"0","c":"-9"},"converged 0 2 -15975348984942515101p-63 15975348984942515102p-63"],
  ["quadratic",{"a":"2","b":"5","c":"6"},"converged 0 0"],
  ["quadratic",{"a":"9","b":"-7","c":"-6"},"converged 0 2 -9509112713450910437p-64 11928290163168058625p-63"],
  ["quadratic",{"a":"9","b":"-3","c":"4"},"converged 0 0"],
  ["quadratic",{"a":"-8","b":"1","c":"9"},"converged 0 2 -9223372036854775808p-63 10376293541461622784p-63"],
  ["quadratic",{"a":"2","b":"0","c":"-1"},"converged 0 2 -13043817825332782212p-64 13043817825332782213p-64"],
  ["quadratic",{"a":"8e19","b":"6","c":"9"},"converged 0 0"],
  ["quadratic",{"a":"9","b":"-7","c":"6"},"converged 0 0"],
  ["quadratic",{"a":"-5","b":"5","c":"-4"},"converged 0 0"],
  ["quadratic",{"a":"2.31","b":"-8","c":"8"},"converged 0 0"],
  ["quadratic",{"a":"9","b":"6","c":"-7"},"converged 0 2 -11770335895840113411p-63 11242842409207192411p-64"],
  ["quadratic",{"a":"7","b":"-7","c":"-6"},"converged 0 2 -10186450011484097880p-64 14316597042596824748p-63"],
  ["quadratic",{"a":"5","b":"1","c":"4"},"converged 0 0"],
  ["bisection",{"kind":"rational","p":"-7e-20 -3 5 5","q":"-2 2 3","lower":"0","upper":"-2.10","x_absolute":"0","x_relative":"1e-6","value_tolerance":"1e-6","max_iterations":"128","max_evaluations":"512"},"error invalid_argument"],
  ["bisection",{"kind":"sqrt","p":"5 3 4 3","q":"","lower":"-3","upper":"7","x_absolute":"0","x_relative":"1e-18","value_tolerance":"0.001","max_iterations":"128","max_evaluations":"20"},"non_finite none -13835058055282163712p-62 nan -13835058055282163712p-62 16140901064495857664p-61 0 1 0"],
  ["bisection",{"kind":"rational","p":"0 4","q":"0","lower":"0","upper":"3","x_absolute":"1e-9","x_relative":"1e-12","value_tolerance":"0.001","max_iterations":"15","max_evaluations":"512"},"non_finite none 0 nan 0 13835058055282163712p-62 0 1 0"],
  ["bisection",{"kind":"poly","p":"1 -4 4 4.7","q":"","lower":"0.2900","upper":"6.86","x_absolute":"1e-12","x_relative":"1e-6","value_tolerance":"1e-12","max_iterations":"128","max_evaluations":"35"},"invalid_bracket none 15818083043205940511p-61 15123934434407093932p-53 10699111562751539937p-65 15818083043205940511p-61 0 2 0"],
  ["bisection",{"kind":"poly","p":"5","q":"","lower":"0.8011","upper":"0","x_absolute":"1e-12","x_relative":"1e-18","value_tolerance":"-4","max_iterations":"7","max_evaluations":"512"},"error invalid_argument"],
  ["bisection",{"kind":"sqrt","p":"4","q":"","lower":"-1","upper":"2","x_absolute":"1e-12","x_relative":"0","value_tolerance":"1e-18","max_iterations":"128","max_evaluations":"512"},"invalid_bracket none 9223372036854775808p-62 9223372036854775808p-62 -9223372036854775808p-63 9223372036854775808p-62 0 2 0"],
  ["bisection",{"kind":"sqrt","p":"2 5","q":"","lower":"-1","upper":"-5e-6","x_absolute":"1e-12","x_relative":"0","value_tolerance":"0","max_iterations":"128","max_evaluations":"512"},"non_finite none -9223372036854775808p-63 nan -9223372036854775808p-63 -12089258196146291747p-81 0 1 0"],
  ["bisection",{"kind":"exp","p":"5.290e175 -3","q":"","lower":"0","upper":"8","x_absolute":"0.001","x_relative":"0","value_tolerance":"1e-12","max_iterations":"128","max_evaluations":"512"},"non_finite none 0 nan 0 9223372036854775808p-60 0 1 0"],
  ["bisection",{"kind":"poly","p":"1 3","q":"","lower":"-6.87","upper":"3.4","x_absolute":"1e-9","x_relative":"1e-9","value_tolerance":"0","max_iterations":"128","max_evaluations":"512"},"converged interval -12297829376001950348p-65 10422410407057555456p-94 -12297829420111264478p-65 -12297829376001950348p-65 33 35 1"],
  ["bisection",{"kind":"exp","p":"4 -2","q":"","lower":"-3","upper":"4","x_absolute":"0.001","x_relative":"1e-9","value_tolerance":"0.001","max_iterations":"10","max_evaluations":"512"},"invalid_bracket none 9223372036854775808p-61 10811644900062766015p-69 -13835058055282163712p-62 9223372036854775808p-61 0 2 0"],
  ["bisection",{"kind":"rational","p":"4","q":"0 2 2","lower":"-0.537","upper":"4","x_absolute":"0.001","x_relative":"0.001","value_tolerance":"1e-6","max_iterations":"128","max_evaluations":"512"},"converged interval -12686748236693744070p-75 -13415442279877933833p-51 -12686748236693744070p-75 16472942457822629704p-76 13 15 1"],
  ["bisection",{"kind":"sqrt","p":"-0.1723 -3 -1 -2","q":"","lower":"-4","upper":"-2.69","x_absolute":"0","x_relative":"0.001","value_tolerance":"0","max_iterations":"128","max_evaluations":"512"},"invalid_bracket none -12405435389569673462p-62 14508832191409638933p-61 -9223372036854775808p-61 -12405435389569673462p-62 0 2 0"],
  ["bisection",{"kind":"exp","p":"3","q":"","lower":"-2","upper":"5","x_absolute":"1e-18","x_relative":"1e-300","value_tolerance":"1e-12","max_iterations":"128","max_evaluations":"512"},"invalid_bracket none 11529215046068469760p-61 11578523725158952855p-59 -9223372036854775808p-62 11529215046068469760p-61 0 2 0"],
  ["bisection",{"kind":"poly","p":"0","q":"","lower":"-2","upper":"3","x_absolute":"1e-18","x_relative":"0.001","value_tolerance":"5e-6","max_iterations":"128","max_evaluations":"512"},"converged exact -9223372036854775808p-62 0 -9223372036854775808p-62 13835058055282163712p-62 0 1 0"],
  ["bisection",{"kind":"rational","p":"2","q":"0 -8e-14","lower":"-5","upper":"0","x_absolute":"0","x_relative":"1e-6","value_tolerance":"1e-9","max_iterations":"128","max_evaluations":"512"},"non_finite none -11529215046068469760p-61 10485760000000000000p-21 -11529215046068469760p-61 0 0 2 0"],
  ["bisection",{"kind":"exp","p":"-4.461e-40 -5.75 0 2","q":"","lower":"3","upper":"8","x_absolute":"1e-12","x_relative":"0.001","value_tolerance":"-6","max_iterations":"128","max_evaluations":"512"},"error invalid_argument"],
  ["bisection",{"kind":"poly","p":"1 2 7.796e-213","q":"","lower":"-5.62","upper":"-1","x_absolute":"0","x_relative":"1e-18","value_tolerance":"1e-18","max_iterations":"128","max_evaluations":"19"},"invalid_bracket none -9223372036854775808p-63 -9223372036854775808p-63 -12958837711780960010p-61 -9223372036854775808p-63 0 2 0"],
  ["bisection",{"kind":"exp","p":"-4 -2","q":"","lower":"-2.5","upper":"-2","x_absolute":"0","x_relative":"1e-18","value_tolerance":"1e-9","max_iterations":"128","max_evaluations":"512"},"invalid_bracket none -9223372036854775808p-62 9223372036854775808p-63 -11529215046068469760p-62 -9223372036854775808p-62 0 2 0"],
  ["bisection",{"kind":"poly","p":"4 -4 -1 3","q":"","lower":"-1","upper":"1","x_absolute":"0","x_relative":"0","value_tolerance":"0.001","max_iterations":"128","max_evaluations":"13"},"invalid_bracket none 9223372036854775808p-63 9223372036854775808p-62 -9223372036854775808p-63 9223372036854775808p-63 0 2 0"],
  ["bisection",{"kind":"poly","p":"-3","q":"","lower":"-6","upper":"6","x_absolute":"0.001","x_relative":"0","value_tolerance":"1e-12","max_iterations":"24","max_evaluations":"512"},"invalid_bracket none 13835058055282163712p-61 -13835058055282163712p-62 -13835058055282163712p-61 13835058055282163712p-61 0 2 0"],
  ["bisection",{"kind":"exp","p":"1","q":"","lower":"-1","upper":"5","x_absolute":"1e-9","x_relative":"1e-6","value_tolerance":"1e-12","max_iterations":"128","max_evaluations":"512"},"invalid_bracket none 11529215046068469760p-61 12535862302449814171p-62 -9223372036854775808p-63 11529215046068469760p-61 0 2 0"],
  ["bisection",{"kind":"sqrt","p":"0 -1","q":"","lower":"0","upper":"5.94","x_absolute":"1e-18","x_relative":"0.001","value_tolerance":"1e-9","max_iterations":"128","max_evaluations":"38"},"converged exact 0 0 0 13696707474729342075p-61 0 1 0"],
  ["bisection",{"kind":"poly","p":"-1","q":"","lower":"-1","upper":"1","x_absolute":"1e-6","x_relative":"1e-6","value_tolerance":"2","max_iterations":"4","max_evaluations":"512"},"converged residual -9223372036854775808p-63 -9223372036854775808p-63 -9223372036854775808p-63 9223372036854775808p-63 0 1 0"],
  ["bisection",{"kind":"poly","p":"-1.26 2 0.4301 -4","q":"","lower":"-0.2941","upper":"0.8749","x_absolute":"0","x_relative":"1e-12","value_tolerance":"0.001","max_iterations":"20","max_evaluations":"512"},"invalid_bracket none 16139056390088486709p-64 -17153155130021328834p-63 -10850374864155958261p-65 16139056390088486709p-64 0 2 0"],
  ["bisection",{"kind":"exp","p":"-4 1 -4","q":"","lower":"1","upper":"1e4000","x_absolute":"0","x_relative":"1e-6","value_tolerance":"0.001","max_iterations":"0","max_evaluations":"12"},"converged residual 9223372036854775808p-63 17224963321871758685p-74 9223372036854775808p-63 15112535690209234017p13224 0 1 0"],
  ["brent",{"kind":"rational","p":"-3","q":"5 -1","lower":"-5","upper":"6.79","x_absolute":"3.86","x_relative":"0.5","value_tolerance":"1e-6","max_iterations":"10","max_evaluations":"10"},"converged interval 16509835945970048696p-63 -17239947732438833286p-64 16509835945970048696p-63 15656674032560981934p-61 2 4 1"],
  ["brent",{"kind":"rational","p":"4 -4 -1","q":"5 -1.15","lower":"-0.3879","upper":"-3e-21","x_absolute":"0","x_relative":"1e-18","value_tolerance":"1e-18","max_iterations":"20","max_evaluations":"512"},"invalid_bracket none -16333553612205046246p-132 14757395258967641293p-64 -14310984052383870144p-65 -16333553612205046246p-132 0 2 0"],
  ["brent",{"kind":"exp","p":"0 2 1 -0.7556","q":"","lower":"-4","upper":"0","x_absolute":"1e-18","x_relative":"0.001","value_tolerance":"1e-18","max_iterations":"128","max_evaluations":"512"},"invalid_bracket none 0 9223372036854775808p-63 -9223372036854775808p-61 0 0 2 0"],
  ["brent",{"kind":"rational","p":"4 -7.41 -5","q":"-5","lower":"0","upper":"7","x_absolute":"1e-6","x_relative":"1e-6","value_tolerance":"-1","max_iterations":"128","max_evaluations":"512"},"error invalid_argument"],
  ["brent",{"kind":"sqrt","p":"-1 1","q":"","lower":"-6","upper":"4","x_absolute":"1e-6","x_relative":"1e-18","value_tolerance":"1e-9","max_iterations":"128","max_evaluations":"512"},"non_finite none -13835058055282163712p-61 nan -13835058055282163712p-61 9223372036854775808p-61 0 1 0"],
  ["brent",{"kind":"sqrt","p":"-1e11 -4 -1 2","q":"","lower":"0","upper":"1","x_absolute":"0.001","x_relative":"1e-18","value_tolerance":"1.8","max_iterations":"5","max_evaluations":"19"},"non_finite none 0 nan 0 9223372036854775808p-63 0 1 0"],
  ["brent",{"kind":"sqrt","p":"3 4","q":"","lower":"-1","upper":"1","x_absolute":"0.001","x_relative":"6","value_tolerance":"0","max_iterations":"128","max_evaluations":"512"},"non_finite none -9223372036854775808p-63 nan -9223372036854775808p-63 9223372036854775808p-63 0 1 0"],
  ["brent",{"kind":"sqrt","p":"0.6523 3 3","q":"","lower":"-2","upper":"7","x_absolute":"1e-18","x_relative":"0","value_tolerance":"0","max_iterations":"128","max_evaluations":"512"},"invalid_bracket none 16140901064495857664p-61 14972553513463104910p-60 -9223372036854775808p-62 16140901064495857664p-61 0 2 0"],
  ["brent",{"kind":"rational","p":"-1","q":"-4 0 2","lower":"-5","upper":"-1","x_absolute":"1e-9","x_relative":"0.5","value_tolerance":"0.001","max_iterations":"128","max_evaluations":"512"},"converged interval -18062436905507269291p-63 -10052341141397068808p-65 -18062436905507269291p-63 -9223372036854775808p-63 3 5 1"],
  ["brent",{"kind":"poly","p":"-5 3","q":"","lower":"-5","upper":"8","x_absolute":"1e-6","x_relative":"0","value_tolerance":"1e-12","max_iterations":"128","max_evaluations":"27"},"converged residual 15372286728091293012p-63 -9223372036854775808p-124 15372286728091293012p-63 9223372036854775808p-60 1 3 1"],
  ["brent",{"kind":"exp","p":"5 -3","q":"","lower":"-9e13","upper":"3","x_absolute":"1e-12","x_relative":"0.001","value_tolerance":"1e-12","max_iterations":"128","max_evaluations":"512"},"non_finite none -11796480000000000000p-17 nan -11796480000000000000p-17 13835058055282163712p-62 0 1 0"],
  ["brent",{"kind":"rational","p":"-4 -5.84 7.0 2","q":"1 0 -6","lower":"-0.4613","upper":"1","x_absolute":"1e-9","x_relative":"1e-9","value_tolerance":"1e-6","max_iterations":"128","max_evaluations":"512"},"invalid_bracket none 9223372036854775808p-63 12396212017532818688p-66 -17018966082404432321p-65 9223372036854775808p-63 0 2 0"],
  ["brent",{"kind":"exp","p":"5 4.31 -1 -5","q":"","lower":"-4","upper":"4","x_absolute":"0.001","x_relative":"1e-18","value_tolerance":"1e-18","max_iterations":"128","max_evaluations":"512"},"converged residual 9223372036854775808p-61 11674576105771188910p-516 -9223372036854775808p-61 9223372036854775808p-61 0 2 0"],
  ["brent",{"kind":"exp","p":"9.271e-128","q":"","lower":"1","upper":"6","x_absolute":"1e-6","x_relative":"1e-6","value_tolerance":"4","max_iterations":"128","max_evaluations":"512"},"converged residual 9223372036854775808p-63 9223372036854775808p-63 9223372036854775808p-63 13835058055282163712p-61 0 1 0"],
  ["brent",{"kind":"sqrt","p":"-4 -2","q":"","lower":"-5","upper":"5","x_absolute":"0.001","x_relative":"1e-9","value_tolerance":"1e-12","max_iterations":"128","max_evaluations":"7"},"non_finite none -11529215046068469760p-61 11296277599074481128p-62 -11529215046068469760p-61 11529215046068469760p-61 0 2 0"],
  ["brent",{"kind":"poly","p":"-3 4 -3 -3","q":"","lower":"-3","upper":"2","x_absolute":"1e-12","x_relative":"0","value_tolerance":"1e-12","max_iterations":"128","max_evaluations":"512"},"converged residual -17967059705210166358p-63 -9753802834372984832p-105 -17967092717048117057p-63 -17967059705210166358p-63 10 12 1"],
  ["brent",{"kind":"poly","p":"0 -4 6.93 -1","q":"","lower":"-2","upper":"1","x_absolute":"1e-18","x_relative":"1e-6","value_tolerance":"1e-18","max_iterations":"8","max_evaluations":"512"},"invalid_bracket none 9223372036854775808p-63 17801108031129717308p-63 -9223372036854775808p-62 9223372036854775808p-63 0 2 0"],
  ["brent",{"kind":"rational","p":"-3 1","q":"4 -2","lower":"-6","upper":"3","x_absolute":"0.001","x_relative":"0.001","value_tolerance":"0","max_iterations":"30","max_evaluations":"512"},"converged exact 13835058055282163712p-62 -0 -13835058055282163712p-61 13835058055282163712p-62 0 2 0"],
  ["brent",{"kind":"sqrt","p":"-1","q":"","lower":"-5","upper":"7","x_absolute":"1e-18","x_relative":"1e-9","value_tolerance":"0.001","max_iterations":"128","max_evaluations":"512"},"non_finite none -11529215046068469760p-61 nan -11529215046068469760p-61 16140901064495857664p-61 0 1 0"],
  ["brent",{"kind":"poly","p":"3 2 3 2","q":"","lower":"-4","upper":"3","x_absolute":"1e-12","x_relative":"1e-9","value_tolerance":"1e-18","max_iterations":"128","max_evaluations":"40"},"converged residual -13835058055282163711p-63 13835058055282163712p-124 -13836817535565557617p-63 -13835058055282163711p-63 14 16 1"],
  ["brent",{"kind":"poly","p":"-3 -5 4.23","q":"","lower":"6.20","upper":"8","x_absolute":"1e-12","x_relative":"1e-12","value_tolerance":"6e27","max_iterations":"128","max_evaluations":"512"},"converged residual 14296226657124902502p-61 9266693062390378083p-56 14296226657124902502p-61 9223372036854775808p-60 0 1 0"],
  ["brent",{"kind":"rational","p":"-7.98","q":"2","lower":"-4","upper":"-1","x_absolute":"1e-12","x_relative":"0","value_tolerance":"1e-12","max_iterations":"128","max_evaluations":"23"},"invalid_bracket none -9223372036854775808p-63 -18400627213525277737p-62 -9223372036854775808p-61 -9223372036854775808p-63 0 2 0"],
  ["brent",{"kind":"poly","p":"0 -2 0 0.5078","q":"","lower":"-1","upper":"2","x_absolute":"1e-9","x_relative":"0","value_tolerance":"1e-9","max_iterations":"128","max_evaluations":"512"},"invalid_bracket none 9223372036854775808p-62 18417229283191616384p-68 -9223372036854775808p-63 9223372036854775808p-62 0 2 0"],
  ["brent",{"kind":"poly","p":"6e2","q":"","lower":"1","upper":"8","x_absolute":"1e-18","x_relative":"1e-300","value_tolerance":"1e-18","max_iterations":"128","max_evaluations":"512"},"invalid_bracket none 9223372036854775808p-60 10808639105689190400p-54 9223372036854775808p-63 9223372036854775808p-60 0 2 0"],
  ["brent",{"kind":"sqrt","p":"2 -9e25","q":"","lower":"6e-26","upper":"3","x_absolute":"0.001","x_relative":"1e-6","value_tolerance":"1e-6","max_iterations":"128","max_evaluations":"512"},"non_finite none 10704357695294699108p-147 nan 10704357695294699108p-147 13835058055282163712p-62 0 1 0"],
  ["newton",{"kind":"exp","p":"2 -4 -7.374e198 -3","q":"","start":"3","value_tolerance":"1e-12","max_iterations":"29","max_evaluations":"512"},"converged exact 13835058055282163712p-62 0 13835058055282163712p-62 13835058055282163712p-62 0 1 0"],
  ["newton",{"kind":"poly","p":"-3 -5","q":"","start":"4","value_tolerance":"0","max_iterations":"13","max_evaluations":"12"},"converged exact -11068046444225730970p-64 0 -11068046444225730970p-64 -11068046444225730970p-64 2 5 0"],
  ["newton",{"kind":"exp","p":"-5 -1 4 9e1","q":"","start":"0","value_tolerance":"0.001","max_iterations":"128","max_evaluations":"512"},"converged residual -17056031186879183871p-65 16712785216568563005p-82 -17056031186879183871p-65 -17056031186879183871p-65 97 195 0"],
  ["newton",{"kind":"poly","p":"-1 1","q":"","start":"-2","value_tolerance":"1e-12","max_iterations":"128","max_evaluations":"32"},"converged exact 9223372036854775808p-63 0 9223372036854775808p-63 9223372036854775808p-63 1 3 0"],
  ["newton",{"kind":"rational","p":"4 -4","q":"-5.28 -3","start":"-5","value_tolerance":"1e-9","max_iterations":"128","max_evaluations":"512"},"zero_derivative none -10330180207358244262p10 12297829382473034411p-63 -10330180207358244262p10 -10330180207358244262p10 6 14 0"],
  ["newton",{"kind":"rational","p":"-1 0 -5 2","q":"-5","start":"3","value_tolerance":"0.001","max_iterations":"128","max_evaluations":"512"},"converged residual 11876975823301539162p-62 -9963285980784479437p-77 11876975823301539162p-62 11876975823301539162p-62 3 7 0"],
  ["newton",{"kind":"poly","p":"3 1 1 -5","q":"","start":"-1","value_tolerance":"0","max_iterations":"128","max_evaluations":"40"},"converged exact 9223372036854775808p-63 0 9223372036854775808p-63 9223372036854775808p-63 13 27 0"],
  ["newton",{"kind":"poly","p":"-1","q":"","start":"-3","value_tolerance":"1e-12","max_iterations":"128","max_evaluations":"15"},"zero_derivative none -13835058055282163712p-62 -9223372036854775808p-63 -13835058055282163712p-62 -13835058055282163712p-62 0 2 0"],
  ["newton",{"kind":"exp","p":"4 -1 4 5","q":"","start":"2","value_tolerance":"1e-6","max_iterations":"128","max_evaluations":"512"},"max_iterations none 13847344259246569914p-61 12949398115918115676p1704 13847344259246569914p-61 13847344259246569914p-61 128 257 0"],
  ["newton",{"kind":"rational","p":"-3 -5 -6e30","q":"-3 -2","start":"0","value_tolerance":"1e-18","max_iterations":"16","max_evaluations":"512"},"max_iterations none -13834213681888493760p-77 16369905492173195758p10 -13834213681888493760p-77 -13834213681888493760p-77 16 33 0"],
  ["newton",{"kind":"poly","p":"0 4 3","q":"","start":"-3","value_tolerance":"1e-6","max_iterations":"128","max_evaluations":"512"},"converged residual -12297829465861945561p-63 11192270270928700006p-88 -12297829465861945561p-63 -12297829465861945561p-63 5 11 0"],
  ["newton",{"kind":"poly","p":"-3 4 2","q":"","start":"-5","value_tolerance":"-1","max_iterations":"128","max_evaluations":"16"},"error invalid_argument"],
  ["newton",{"kind":"poly","p":"5 -2","q":"","start":"-4","value_tolerance":"0.001","max_iterations":"128","max_evaluations":"512"},"converged exact 11529215046068469760p-62 0 11529215046068469760p-62 11529215046068469760p-62 1 3 0"],
  ["newton",{"kind":"exp","p":"-5 5","q":"","start":"-4","value_tolerance":"0.001","max_iterations":"128","max_evaluations":"512"},"converged residual -9223372036854775808p-61 17605060376357596802p-100 -9223372036854775808p-61 -9223372036854775808p-61 0 1 0"],
  ["newton",{"kind":"poly","p":"-4 -1","q":"","start":"-1","value_tolerance":"1e-6","max_iterations":"128","max_evaluations":"512"},"converged exact -9223372036854775808p-61 0 -9223372036854775808p-61 -9223372036854775808p-61 1 3 0"],
  ["newton",{"kind":"poly","p":"-2","q":"","start":"4","value_tolerance":"0","max_iterations":"10","max_evaluations":"512"},"zero_derivative none 9223372036854775808p-61 -9223372036854775808p-62 9223372036854775808p-61 9223372036854775808p-61 0 2 0"],
  ["newton",{"kind":"poly","p":"1 0.5076","q":"","start":"6","value_tolerance":"1e-9","max_iterations":"29","max_evaluations":"512"},"converged exact -18170551688051173776p-63 0 -18170551688051173776p-63 -18170551688051173776p-63 1 3 0"],
  ["newton",{"kind":"rational","p":"2 5.24 2 4","q":"-4.62 2","start":"6","value_tolerance":"0","max_iterations":"128","max_evaluations":"512"},"converged exact -14544444740273225351p-65 -0 -14544444740273225351p-65 -14544444740273225351p-65 8 17 0"],
  ["newton",{"kind":"rational","p":"-3 -1 5 -3","q":"-9.81","start":"-5","value_tolerance":"0.001","max_iterations":"20","max_evaluations":"512"},"converged residual -10981193860022114287p-64 -17119145217010640609p-83 -10981193860022114287p-64 -10981193860022114287p-64 7 15 0"],
  ["newton",{"kind":"exp","p":"-4","q":"","start":"-4","value_tolerance":"0.001","max_iterations":"128","max_evaluations":"10"},"zero_derivative none -9223372036854775808p-61 10811644900062766015p-69 -9223372036854775808p-61 -9223372036854775808p-61 0 2 0"],
  ["newton",{"kind":"sqrt","p":"0.2188 -3","q":"","start":"0","value_tolerance":"0","max_iterations":"128","max_evaluations":"512"},"non_finite none 0 17257320983547977781p-65 0 0 0 3 0"],
  ["newton",{"kind":"poly","p":"3 -6e24 1","q":"","start":"-2","value_tolerance":"1e-9","max_iterations":"128","max_evaluations":"512"},"converged exact 11150372599265311571p-144 0 11150372599265311571p-144 11150372599265311571p-144 2 5 0"],
  ["newton",{"kind":"sqrt","p":"-2 3 1","q":"","start":"-2","value_tolerance":"1e-6","max_iterations":"128","max_evaluations":"512"},"non_finite none -9223372036854775808p-62 nan -9223372036854775808p-62 -9223372036854775808p-62 0 1 0"],
  ["newton",{"kind":"sqrt","p":"0 2e-3","q":"","start":"5","value_tolerance":"1e-6","max_iterations":"128","max_evaluations":"512"},"non_finite none 11529215046068469760p-61 14757395258967641293p-67 11529215046068469760p-61 11529215046068469760p-61 0 3 0"],
  ["newton",{"kind":"poly","p":"1 1 7.68","q":"","start":"5","value_tolerance":"1e-18","max_iterations":"128","max_evaluations":"512"},"max_iterations none -13198445018612733908p-67 17930139732506594276p-64 -13198445018612733908p-67 -13198445018612733908p-67 128 257 0"],
  ["polynomial_roots",{"coefficients":"-18 57 -136 76 -10 1","absolute":"0","relative":"0.001","max_subdivisions":"12","max_degree":"64"},"max_iterations 0 1 12 1 897/512 1863/1024 1 16469663837293903872p-63"],
  ["polynomial_roots",{"coefficients":"6 31 -22.5 1","absolute":"0.001","relative":"1e-6","max_subdivisions":"20","max_degree":"64"},"max_iterations 0 3 20 3 -5643/32768 -11253/65536 1 -12688329000162951168p-66 0/1 33/8 1 9511602413006487552p-62 33/2 33/1 1 14267403619509731328p-59"],
  ["polynomial_roots",{"coefficients":"0 8 4 1","absolute":"1e-9","relative":"0.001","max_subdivisions":"100000","max_degree":"64"},"converged 0 1 1 1 0/1 0/1 1 0"],
  ["polynomial_roots",{"coefficients":"3 34.5 14 -13 1","absolute":"1e-6","relative":"0.001","max_subdivisions":"100000","max_degree":"64"},"converged 0 4 54 4 -142131/131072 -71029/65536 1 -9999011519553077248p-63 -94973/1048576 -23725/262144 1 -13361124563245596672p-67 43435/16384 86943/32768 1 12231002531752312832p-62 94389/8192 47231/4096 1 13289207706696024064p-60"],
  ["polynomial_roots",{"coefficients":"2 -3 1","absolute":"1e-9","relative":"1e-6","max_subdivisions":"100000","max_degree":"0"},"error length_error"],
  ["polynomial_roots",{"coefficients":"","absolute":"0.001","relative":"1e-9","max_subdivisions":"100000","max_degree":"64"},"converged 1 0 0 0"],
  ["polynomial_roots",{"coefficients":"-3 5 2 0 3","absolute":"0.001","relative":"0","max_subdivisions":"100000","max_degree":"64"},"converged 0 2 25 2 -4895/4096 -7337/6144 1 -11018431788330866005p-63 5863/12288 979/2048 1 17619582942149170517p-65"],
  ["polynomial_roots",{"coefficients":"-24 -20 -31.5 7.5 -3","absolute":"0.001","relative":"1e-12","max_subdivisions":"0","max_degree":"64"},"converged 0 0 0 0"],
  ["polynomial_roots",{"coefficients":"5.99 5 -5 4 -5","absolute":"1e-18","relative":"0.31","max_subdivisions":"100000","max_degree":"64"},"converged 0 2 9 2 -27652822287995224719/46116860184273879040 -9217607429331741573/18446744073709551616 1 -10139368172264915725p-64 27652822287995224719/23058430092136939520 9217607429331741573/5764607523034234880 1 12904650401064438202p-63"],
  ["polynomial_roots",{"coefficients":"-5 -4 -4","absolute":"0.001","relative":"0","max_subdivisions":"100000","max_degree":"64"},"converged 0 0 0 0"],
  ["polynomial_roots",{"coefficients":"1.5 1","absolute":"1e-18","relative":"1e-9","max_subdivisions":"100000","max_degree":"64"},"converged 0 1 33 1 -6442450945/4294967296 -12884901883/8589934592 1 -13835058053671550976p-63"],
  ["polynomial_roots",{"coefficients":"4 1 -2","absolute":"1e-12","relative":"1e-12","max_subdivisions":"100000","max_degree":"4"},"converged 0 2 83 2 -652087724823/549755813888 -326043862411/274877906944 1 -10940216610295644160p-63 463482815883/274877906944 926965631767/549755813888 1 15551902628723032064p-63"],
  ["polynomial_roots",{"coefficients":"4 -2 -3","absolute":"1e-6","relative":"0.5","max_subdivisions":"100000","max_degree":"64"},"converged 0 2 5 2 -5/3 -5/6 1 -11529215046068469760p-63 5/6 5/3 1 11529215046068469760p-63"],
  ["polynomial_roots",{"coefficients":"-9 0 1","absolute":"1e-12","relative":"1e-6","max_subdivisions":"100000","max_degree":"64"},"converged 0 2 45 2 -6291461/2097152 -12582911/4194304 1 -13835063003084488704p-62 12582911/4194304 6291461/2097152 1 13835063003084488704p-62"],
  ["polynomial_roots",{"coefficients":"-5","absolute":"1e-12","relative":"1e-18","max_subdivisions":"100000","max_degree":"64"},"converged 0 0 0 0"],
  ["polynomial_roots",{"coefficients":"","absolute":"1e-9","relative":"1e-300","max_subdivisions":"100000","max_degree":"64"},"converged 1 0 0 0"],
  ["polynomial_roots",{"coefficients":"0 -4 2 0 9e-25 2 -3e25","absolute":"0","relative":"1e-12","max_subdivisions":"100000","max_degree":"64"},"converged 0 2 59 2 -3816260118945000000000000254417341263/360287970189639680000000000000000000000000 -22897560713655000000000001526504047577/2161727821137838080000000000000000000000000 1 -12805244065540997118p-80 0/1 0/1 1 0"],
  ["polynomial_roots",{"coefficients":"0 -5 -5 7e-15 0","absolute":"1e-6","relative":"1e-12","max_subdivisions":"100000","max_degree":"64"},"converged 0 3 111 3 -536373676524705290248571251503640166439/536373439303061100429649832442352107520 -134093338001537907955233954099343998837/134093359825765275107412458110588026880 1 -9223373325892882966p-63 0/1 0/1 1 0 71362384635233290156859591779771085301530505/99907338489417191674867613696 649037107316855270870212528342182/908651950243594835 1 11702857142851853780p-14"],
  ["polynomial_roots",{"coefficients":"18 -33 -12 -3","absolute":"0","relative":"1e-18","max_subdivisions":"100000","max_degree":"64"},"converged 0 1 66 1 16962003719516116885/36893488147419103232 8481001859758058449/18446744073709551616 1 16962003719516116888p-65"],
  ["polynomial_roots",{"coefficients":"","absolute":"1e-12","relative":"1e-18","max_subdivisions":"100000","max_degree":"64"},"converged 1 0 0 0"],
  ["polynomial_roots",{"coefficients":"0 -5e-16","absolute":"0.001","relative":"0.001","max_subdivisions":"100000","max_degree":"64"},"converged 0 1 1 1 0/1 0/1 1 0"],
  ["polynomial_roots",{"coefficients":"-24 42 1 1","absolute":"1e-9","relative":"1e-12","max_subdivisions":"100000","max_degree":"64"},"converged 0 1 37 1 9617133251/17179869184 4808566631/8589934592 1 10326318204485369856p-64"],
  ["polynomial_roots",{"coefficients":"12 -19.5 -4 -7 1","absolute":"1e-6","relative":"1e-6","max_subdivisions":"100000","max_degree":"2"},"error length_error"],
  ["polynomial_roots",{"coefficients":"-72 -15 2 -3","absolute":"1e-18","relative":"1e-9","max_subdivisions":"19","max_degree":"64"},"max_iterations 0 1 19 1 -35399/16384 -283179/131072 1 -9963704002161934336p-62"],
  ["polynomial_roots",{"coefficients":"-1.5 -0.5 1","absolute":"1e-6","relative":"1e-12","max_subdivisions":"100000","max_degree":"64"},"converged 0 2 45 2 -8388611/8388608 -2097151/2097152 1 -18446742974197923840p-64 6291453/4194304 12582913/8388608 1 13835055306503094272p-63"],
  ["simpson",{"kind":"poly","p":"3 1","q":"","lower":"-2","upper":"4","subdivisions":"22"},"converged 13835058055282163713p-59 none 23 11"],
  ["simpson",{"kind":"rational","p":"-2 -2","q":"5.77 -2","lower":"2","upper":"1","subdivisions":"24"},"converged 17869651006362655528p-63 none 25 12"],
  ["simpson",{"kind":"sqrt","p":"-5 -6 5 -5","q":"","lower":"-2","upper":"4","subdivisions":"16"},"non_finite 0 none 5 0"],
  ["simpson",{"kind":"poly","p":"-4","q":"","lower":"2","upper":"4","subdivisions":"24"},"converged -9223372036854775808p-60 none 25 12"],
  ["simpson",{"kind":"poly","p":"4.17 4 5","q":"","lower":"-3","upper":"4","subdivisions":"30"},"converged 14040902582250511183p-56 none 31 15"],
  ["simpson",{"kind":"exp","p":"-1 -4 -3","q":"","lower":"-1","upper":"2","subdivisions":"34"},"converged 10444473299200887940p-63 none 35 17"],
  ["simpson",{"kind":"poly","p":"-4.582e171 0 -3 3","q":"","lower":"2","upper":"3.92","subdivisions":"8"},"converged -10498288813166391490p508 none 9 4"],
  ["simpson",{"kind":"rational","p":"-7.7 -1.7e-202 8.58","q":"0 -8e27 2","lower":"-1","upper":"1","subdivisions":"12"},"converged 9768717541187458742p-91 none 13 6"],
  ["simpson",{"kind":"rational","p":"5e5 -3","q":"5 -5 0","lower":"9.69","upper":"3.27","subdivisions":"2"},"converged 9679015270786967734p-46 none 3 1"],
  ["simpson",{"kind":"rational","p":"-1 0 -5 -4","q":"6e-10 -5 -2","lower":"0","upper":"1","subdivisions":"6"},"converged -12725828879485547651p-37 none 7 3"],
  ["simpson",{"kind":"rational","p":"-1 4 -1","q":"5 -5","lower":"-2","upper":"-1","subdivisions":"8"},"converged -13610262253915269369p-64 none 9 4"],
  ["simpson",{"kind":"exp","p":"4 -5 0 4","q":"","lower":"-3","upper":"2","subdivisions":"2"},"converged 10945993206856375378p-26 none 3 1"],
  ["simpson",{"kind":"exp","p":"2 -5 -3 -5","q":"","lower":"1","upper":"4","subdivisions":"6"},"converged 13460745601542406604p-82 none 7 3"],
  ["simpson",{"kind":"rational","p":"-4","q":"-4","lower":"-0.4773","upper":"4","subdivisions":"34"},"converged 10323950905152471932p-61 none 35 17"],
  ["simpson",{"kind":"exp","p":"1.38 -2 0 5","q":"","lower":"-1","upper":"1","subdivisions":"36"},"converged 15296161593458414770p-60 none 37 18"],
  ["simpson",{"kind":"rational","p":"3 -4 -5","q":"3 -5 -1","lower":"0","upper":"1","subdivisions":"20"},"converged 10303066680918352082p-62 none 21 10"],
  ["simpson",{"kind":"sqrt","p":"5 0","q":"","lower":"-2","upper":"-1","subdivisions":"36"},"converged 10312043428088987147p-62 none 37 18"],
  ["simpson",{"kind":"poly","p":"-4 -5","q":"","lower":"2","upper":"2","subdivisions":"34"},"converged 0 none 0 0"],
  ["simpson",{"kind":"exp","p":"6 -5 -2 2","q":"","lower":"-2","upper":"1","subdivisions":"8"},"converged 17400769436616437520p-53 none 9 4"],
  ["simpson",{"kind":"exp","p":"5.59","q":"","lower":"-0.2","upper":"-1","subdivisions":"26"},"converged -15433907675855236210p-56 none 27 13"],
  ["simpson",{"kind":"poly","p":"0.7452 2 -5","q":"","lower":"0","upper":"4","subdivisions":"34"},"converged -12636865166261087879p-57 none 35 17"],
  ["simpson",{"kind":"exp","p":"-2","q":"","lower":"-3","upper":"1","subdivisions":"18"},"converged 9985981336035155199p-64 none 19 9"],
  ["simpson",{"kind":"exp","p":"-5 2 -2.42","q":"","lower":"1","upper":"0","subdivisions":"32"},"converged -9864529256947760327p-70 none 33 16"],
  ["simpson",{"kind":"exp","p":"0.77","q":"","lower":"-2","upper":"1","subdivisions":"8"},"converged 14940245753476785144p-61 none 9 4"],
  ["simpson",{"kind":"poly","p":"-5 5 0","q":"","lower":"1","upper":"-1","subdivisions":"8"},"converged 11529215046068469760p-60 none 9 4"],
  ["adaptive_simpson",{"kind":"sqrt","p":"-2","q":"","lower":"-1","upper":"3","absolute":"1e-300","relative":"1e-12","max_evaluations":"4000","max_depth":"50"},"non_finite 0 inf 1 0"],
  ["adaptive_simpson",{"kind":"rational","p":"-5 -4","q":"2 1","lower":"2","upper":"0","absolute":"1e-6","relative":"0.01","max_evaluations":"28","max_depth":"50"},"converged 13651688635025646146p-61 17989967553789124062p-76 5 1"],
  ["adaptive_simpson",{"kind":"sqrt","p":"5 4 -4 -4","q":"","lower":"-3","upper":"2","absolute":"0.001","relative":"0","max_evaluations":"100000","max_depth":"8"},"non_finite 0 inf 3 0"],
  ["adaptive_simpson",{"kind":"poly","p":"-2 -4","q":"","lower":"-2","upper":"1","absolute":"0.5","relative":"1e-12","max_evaluations":"500","max_depth":"3"},"converged 0 0 5 1"],
  ["adaptive_simpson",{"kind":"sqrt","p":"-2","q":"","lower":"3","upper":"2","absolute":"0.1","relative":"1e-12","max_evaluations":"24","max_depth":"50"},"non_finite 0 inf 1 0"],
  ["adaptive_simpson",{"kind":"rational","p":"-5","q":"5","lower":"-2","upper":"3.25","absolute":"0.001","relative":"1e-9","max_evaluations":"4000","max_depth":"0"},"converged -12105675798371893248p-61 0 5 1"],
  ["adaptive_simpson",{"kind":"poly","p":"4","q":"","lower":"0","upper":"-1","absolute":"0.5","relative":"0.01","max_evaluations":"500","max_depth":"3"},"converged -9223372036854775808p-61 0 5 1"],
  ["adaptive_simpson",{"kind":"poly","p":"3","q":"","lower":"-3","upper":"0","absolute":"1e-300","relative":"1e-12","max_evaluations":"500","max_depth":"3"},"converged 10376293541461622784p-60 0 5 1"],
  ["adaptive_simpson",{"kind":"exp","p":"-5 3 0 2","q":"","lower":"6","upper":"4","absolute":"0.001","relative":"1e-6","max_evaluations":"4000","max_depth":"3"},"max_depth -11472420758421531221p573 13111191065530565095p569 33 8"],
  ["adaptive_simpson",{"kind":"sqrt","p":"-1","q":"","lower":"2","upper":"-7.97","absolute":"0.5","relative":"0","max_evaluations":"4000","max_depth":"8"},"non_finite 0 inf 1 0"],
  ["adaptive_simpson",{"kind":"rational","p":"2","q":"-6 -2","lower":"-3","upper":"2","absolute":"1e-12","relative":"0","max_evaluations":"19","max_depth":"50"},"non_finite 0 inf 1 0"],
  ["adaptive_simpson",{"kind":"rational","p":"4 0","q":"2","lower":"-2","upper":"9.46","absolute":"0.001","relative":"1e-6","max_evaluations":"100000","max_depth":"3"},"converged 13212480442794466346p-59 0 5 1"],
  ["adaptive_simpson",{"kind":"rational","p":"-2","q":"2 -1","lower":"1","upper":"2","absolute":"1e-9","relative":"1e-9","max_evaluations":"500","max_depth":"8"},"non_finite 0 inf 3 0"],
  ["adaptive_simpson",{"kind":"sqrt","p":"-2 4","q":"","lower":"-1","upper":"4","absolute":"1e-12","relative":"1e-12","max_evaluations":"4000","max_depth":"50"},"non_finite 0 inf 1 0"],
  ["adaptive_simpson",{"kind":"poly","p":"2 0.4696 -0.9849 9.655e-103","q":"","lower":"-1","upper":"0","absolute":"0.001","relative":"0.01","max_evaluations":"4000","max_depth":"50"},"converged 13253063279756627359p-63 0 5 1"],
  ["adaptive_simpson",{"kind":"poly","p":"4.80 5 5 6","q":"","lower":"-2","upper":"-9.78","absolute":"1e-9","relative":"3","max_evaluations":"500","max_depth":"50"},"converged 13899196122487812236p-50 0 5 1"],
  ["adaptive_simpson",{"kind":"poly","p":"2","q":"","lower":"1","upper":"0","absolute":"0.1","relative":"1e-9","max_evaluations":"4000","max_depth":"1"},"converged -9223372036854775808p-62 0 5 1"],
  ["adaptive_simpson",{"kind":"poly","p":"-2.11 5 -6 -0.551","q":"","lower":"-3","upper":"4","absolute":"1e-6","relative":"1e-9","max_evaluations":"39","max_depth":"3"},"converged -14654803259456141395p-56 9838263505978427529p-123 5 1"],
  ["adaptive_simpson",{"kind":"poly","p":"5 -5e-5 4","q":"","lower":"-6.45","upper":"1","absolute":"1e-6","relative":"0","max_evaluations":"4000","max_depth":"0"},"converged 14280584697102924076p-55 9838263505978427529p-122 5 1"],
  ["adaptive_simpson",{"kind":"poly","p":"5 1 0","q":"","lower":"1","upper":"-1","absolute":"1e-12","relative":"0","max_evaluations":"23","max_depth":"8"},"converged -11529215046068469760p-60 0 5 1"],
  ["adaptive_simpson",{"kind":"poly","p":"-2","q":"","lower":"-3","upper":"5.51","absolute":"1e-6","relative":"1e-12","max_evaluations":"4000","max_depth":"8"},"converged -9811362004204267766p-59 0 5 1"],
  ["adaptive_simpson",{"kind":"exp","p":"9.89 5 -4","q":"","lower":"0","upper":"1","absolute":"1e-6","relative":"0.5","max_evaluations":"4000","max_depth":"50"},"converged 9571758685833851363p-47 14285848264253728222p-56 5 1"],
  ["adaptive_simpson",{"kind":"exp","p":"1 -5 5 1","q":"","lower":"2","upper":"0","absolute":"0.1","relative":"0","max_evaluations":"27","max_depth":"0"},"max_depth -15264695049496317357p-39 17442538408409487985p-43 5 1"],
  ["adaptive_simpson",{"kind":"sqrt","p":"-8.61 -2 1","q":"","lower":"-3","upper":"2","absolute":"1e-9","relative":"0.5","max_evaluations":"100000","max_depth":"50"},"non_finite 0 inf 2 0"],
  ["adaptive_simpson",{"kind":"exp","p":"0.7262 1 3","q":"","lower":"-2","upper":"0","absolute":"0.001","relative":"1e-12","max_evaluations":"4000","max_depth":"50"},"converged 9882165266096177680p-51 18214130497366453828p-74 113 28"],
  ["summation",{"values":"1e20 -1e30 1.1e4932 -1e20 -1e4930 -6 2"},"16900410822784890361p16320 16900410822784890361p16320 16900410822784890361p16320"],
  ["summation",{"values":"1.1e4932 -1e20 1.642e-137 2.615e-102 -4 4.64"},"17055460463360898529p16320 17055460463360898529p16320 17055460463360898529p16320"],
  ["summation",{"values":"1e30 1e4000 -1e30 nan -7e-4 -1.4"},"error invalid_argument"],
  ["summation",{"values":"9e-8 1e-20 4.604e130 1e4930 1"},"9923176996864522781p16314 9923176996864522781p16314 9923176996864522781p16314"],
  ["summation",{"values":"0 9.57"},"11033458799087525560p-60 11033458799087525560p-60 11033458799087525560p-60"],
  ["summation",{"values":"1e-20 -6.593e169 1e-20 7.602e282 -0.6918 1e-20"},"15088694435023383864p876 15088694435023383864p876 15088694435023383864p876"],
  ["summation",{"values":"-4e29"},"-11641532182693481445p35 -11641532182693481445p35 -11641532182693481445p35"],
  ["summation",{"values":"6 1e-20 3 4.57"},"15645144817514913464p-60 15645144817514913465p-60 15645144817514913464p-60"],
  ["summation",{"values":"-1e30 5.508e221 0"},"14054223306405222908p673 14054223306405222908p673 14054223306405222908p673"],
  ["summation",{"values":"1.1e4932 1.42"},"17055460463360898529p16320 17055460463360898529p16320 17055460463360898529p16320"],
  ["summation",{"values":"-7e1 -6e-2 -5 1"},"-10673170828897885880p-57 -10673170828897885880p-57 -10673170828897885880p-57"],
  ["summation",{"values":"1e30 -1.44 -7.19 1.63 7e-26 8.14 3"},"14551915228366851807p36 14551915228366851807p36 14551915228366851807p36"],
  ["summation",{"values":"1.158e10 7.440e163 0.9615 1 -0.7916"},"11916398582529816702p481 11916398582529816702p481 11916398582529816702p481"],
  ["summation",{"values":"4.964e-91"},"9326532304711446515p-363 9326532304711446515p-363 9326532304711446515p-363"],
  ["summation",{"values":"1.1e4932 0.4497 3.12 1e4930 -1e20 5 -4 4"},"17210510103936906697p16320 17210510103936906697p16320 17210510103936906697p16320"],
  ["summation",{"values":"-1.39 -0.8505 1 1e4930 2.69"},"9923176996864522781p16314 9923176996864522781p16314 9923176996864522781p16314"],
  ["summation",{"values":"1.1e4932 4.496e-262"},"17055460463360898529p16320 17055460463360898529p16320 17055460463360898529p16320"],
  ["summation",{"values":"-1 2 1e30 -7.438e-62"},"14551915228366851807p36 14551915228366851807p36 14551915228366851807p36"],
  ["summation",{"values":"5.99 -1e6 3e30"},"10913936421275138855p38 10913936421275138855p38 10913936421275138855p38"],
  ["summation",{"values":"1.1e4932"},"17055460463360898529p16320 17055460463360898529p16320 17055460463360898529p16320"],
  ["summation",{"values":"-7.89 3 3.58 0.1 1e13 1e20 -0.86 -4"},"12500001249999999999p3 12500001249999999999p3 12500001250000000000p3"],
  ["summation",{"values":""},"0 0 0"],
  ["summation",{"values":"-2"},"-9223372036854775808p-62 -9223372036854775808p-62 -9223372036854775808p-62"],
  ["summation",{"values":""},"0 0 0"],
  ["summation",{"values":"-4.754e270 -3e20 -1e20 -1e4930"},"-9923176996864522781p16314 -9923176996864522781p16314 -9923176996864522781p16314"],
  ["log_sum_exp",{"values":""},"-inf"],
  ["log_sum_exp",{"values":"-9.564e72 0.6156 -11400 -11400 -11400"},"11355815651775599975p-64"],
  ["log_sum_exp",{"values":"1000 -3 1000 -1000"},"18026885139018314718p-54"],
  ["log_sum_exp",{"values":"-11400 11356 1e4000 -1000 -43 -1000 5"},"15112535690209234017p13224"],
  ["log_sum_exp",{"values":"-1000 1000 1e4000 -1000"},"15112535690209234017p13224"],
  ["log_sum_exp",{"values":"11356 -47"},"12785719342104838144p-50"],
  ["log_sum_exp",{"values":"9e0 11356 1e4000 -1000 8.46"},"15112535690209234017p13224"],
  ["log_sum_exp",{"values":"nan 0 -11400 0.8837 -inf -inf -3 45"},"error invalid_argument"],
  ["log_sum_exp",{"values":"-1000 11356"},"12785719342104838144p-50"],
  ["log_sum_exp",{"values":"1e4000 -11400 -19 3.3 1e4000 1000"},"15112535690209234017p13224"],
  ["log_sum_exp",{"values":"32 -46"},"9223372036854775808p-58"],
  ["log_sum_exp",{"values":"-27 -5.11 -11400 1e4000 11356 -1000 1000"},"15112535690209234017p13224"],
  ["log_sum_exp",{"values":"-15 27"},"15564440312192434176p-59"],
  ["log_sum_exp",{"values":"-8"},"-9223372036854775808p-60"],
  ["log_sum_exp",{"values":"1e4000"},"15112535690209234017p13224"],
  ["log_sum_exp",{"values":"-11400 -6.88 -1000 1"},"9226859961471498062p-63"],
  ["log_sum_exp",{"values":""},"-inf"],
  ["log_sum_exp",{"values":"11356 0.9050 -20 11356 -11400 1000"},"12786499756450858814p-50"],
  ["log_sum_exp",{"values":"-11400 1000"},"18014398509481984000p-54"],
  ["log_sum_exp",{"values":"1000 -11400 1e4000 1e4000 1e4000 1000 1e4000 -0.100"},"15112535690209234017p13224"],
  ["log_sum_exp",{"values":"1000 1000 -1000 11356 11356 inf"},"inf"],
  ["log_sum_exp",{"values":"inf -36 6.62 1000 5e1 -inf"},"inf"],
  ["log_sum_exp",{"values":"-1000 1e4000 11356 9.588e91 -11400 1e4000 -1000 11356"},"15112535690209234017p13224"],
  ["log_sum_exp",{"values":"1e4000 -11400 nan 11356 1000 inf -6.9 -0.995"},"error invalid_argument"],
  ["log_sum_exp",{"values":"-1000 3.87 1e4000 3 1000"},"15112535690209234017p13224"],
  ["tolerance",{"a":"3","b":"3.0000000000002998","absolute":"0.001","relative":"0.001"},"1"],
  ["tolerance",{"a":"-5","b":"-5.000000000000499","absolute":"1e-9","relative":"1e-6"},"1"],
  ["tolerance",{"a":"4","b":"-1","absolute":"0.001","relative":"1e-9"},"0"],
  ["tolerance",{"a":"3","b":"3","absolute":"1e-6","relative":"1e-18"},"1"],
  ["tolerance",{"a":"3.96","b":"3.9600000039600003","absolute":"1e-6","relative":"0"},"1"],
  ["tolerance",{"a":"-5e-17","b":"-3.686e-237","absolute":"1e-18","relative":"1e-9"},"0"],
  ["tolerance",{"a":"2","b":"1.999999999998","absolute":"1e-18","relative":"0.1441"},"1"],
  ["tolerance",{"a":"-1","b":"0.5944","absolute":"1e-6","relative":"1e-18"},"0"],
  ["tolerance",{"a":"-0.162","b":"-0.162","absolute":"1e-18","relative":"1e-18"},"1"],
  ["tolerance",{"a":"6.99","b":"3.20","absolute":"1e-6","relative":"1e-18"},"0"],
  ["tolerance",{"a":"8e0","b":"-9.399e76","absolute":"0.001","relative":"0"},"0"],
  ["tolerance",{"a":"2.449e-264","b":"-2.39","absolute":"0.001","relative":"1e-6"},"0"],
  ["tolerance",{"a":"0.4526","b":"-5","absolute":"0.001","relative":"1e-9"},"0"],
  ["tolerance",{"a":"-5","b":"-5","absolute":"0.001","relative":"1e-9"},"1"],
  ["tolerance",{"a":"7.88","b":"inf","absolute":"1e-18","relative":"0.001"},"0"],
  ["tolerance",{"a":"0","b":"0","absolute":"1e-12","relative":"0.001"},"1"],
  ["tolerance",{"a":"3","b":"3","absolute":"1e-18","relative":"1e-12"},"1"],
  ["tolerance",{"a":"6","b":"6","absolute":"0.001","relative":"1e-6"},"1"],
  ["tolerance",{"a":"0.4593","b":"0.4593","absolute":"0","relative":"1e-6"},"1"],
  ["tolerance",{"a":"-8e15","b":"-8000007999999999","absolute":"1e-9","relative":"-0"},"0"],
  ["tolerance",{"a":"-9.34","b":"-9e27","absolute":"1e-9","relative":"0"},"0"],
  ["tolerance",{"a":"5","b":"-4","absolute":"1e-18","relative":"1e-9"},"0"],
  ["tolerance",{"a":"-2","b":"-2","absolute":"1e-12","relative":"1e-12"},"1"],
  ["tolerance",{"a":"3e-23","b":"3e-23","absolute":"1e-9","relative":"0.001"},"1"],
  ["tolerance",{"a":"-3","b":"-3.79","absolute":"0","relative":"0"},"0"],
  ["tridiagonal",{"lower":"","diagonal":"","upper":"","rhs":"","absolute":"1e-12","relative":"0"},"converged 0 0 converged 0"],
  ["tridiagonal",{"lower":"-3 -2 2 0","diagonal":"-1 -1 -3.66 1 2","upper":"0 1 -3 3","rhs":"-2 4 2 -4 -3","absolute":"0","relative":"0"},"converged 5 3 converged 5 9223372036854775819p-62 -16869954368879599150p-58 -13987650607362481708p-58 14059708201400409644p-57 -13835058055282163712p-63"],
  ["tridiagonal",{"lower":"2 1 1 -1","diagonal":"-2 3 -1 -1 1","upper":"-1 2 0.3679 1","rhs":"0 -3 -2 1e-19 -4","absolute":"1e-9","relative":"0"},"converged 5 1 converged 5 12682136550675316736p-62 -12682136550675316736p-61 18446744073709551615p-62 11751714167642501114p-59 9445871158428807162p-59"],
  ["tridiagonal",{"lower":"","diagonal":"-3","upper":"","rhs":"0","absolute":"1e-12","relative":"0"},"converged 1 0 converged 1 -0"],
  ["tridiagonal",{"lower":"","diagonal":"","upper":"","rhs":"","absolute":"0","relative":"0"},"converged 0 0 converged 0"],
  ["tridiagonal",{"lower":"0 -0.6297 4","diagonal":"3 -4 -3.627e-90 -4.63","upper":"-1 -6.31 4","rhs":"4 2 2 -2","absolute":"0","relative":"0"},"converged 4 1 converged 4 10807160998370468036p-63 -17888020609230796497p-65 -11333851577382037274p-70 15630722429301393478p-65"],
  ["tridiagonal",{"lower":"-2 -2","diagonal":"-1 5.9 4 3","upper":"2 0.1654 -3","rhs":"-6 4 -3 -1","absolute":"1e-6","relative":"0"},"error invalid_argument"],
  ["tridiagonal",{"lower":"-1 -1 3 -4 3 0","diagonal":"1 0 -0.442 -2 -3 -3 4","upper":"0 -3 3 -4 -1 -4","rhs":"-1 -4 -1 1 -3 -4 4","absolute":"0","relative":"0"},"converged 7 3 converged 7 -9223372036854775808p-63 -11406236752243739413p-63 15372286728091293013p-63 -18446744073709551612p-65 11529215046068469759p-63 11529215046068469759p-63 9223372036854775808p-63"],
  ["tridiagonal",{"lower":"","diagonal":"","upper":"","rhs":"","absolute":"0","relative":"1e-9"},"converged 0 0 converged 0"],
  ["tridiagonal",{"lower":"-3 -1e-4940 4 0","diagonal":"-0.9487 -2 -4 1 2 2","upper":"-2 -2 0 4 4","rhs":"-3 0 -2 -1 -3 -3","absolute":"0","relative":"0"},"error invalid_argument"],
  ["tridiagonal",{"lower":"3 1 -2 -2","diagonal":"-3 0 4 0 2","upper":"0 -6.90 -9.513e56 0","rhs":"-9.17 3 -1 0.3903 2","absolute":"0","relative":"0"},"singular 4 2 singular 0"],
  ["tridiagonal",{"lower":"2 -4 -0.1590 3 -4","diagonal":"-3 3 -4 0 0 0.6426","upper":"-2 4 -2 3 -5","rhs":"4 1 0.1162 2 -3 2","absolute":"0","relative":"0"},"converged 6 3 converged 6 9529314582735446300p-60 -16599814883316863402p-60 15946868494543272290p-61 17185776532672796705p-60 9529650812079690931p-63 11003218822367786209p-60"],
  ["tridiagonal",{"lower":"3 2 -1","diagonal":"2 4 2 -5","upper":"6e16 -4 0","rhs":"-1 -1 -3 0","absolute":"0","relative":"1e-18"},"converged 4 1 converged 4 -10760600709663905861p-62 10153824967801441599p-117 -13835058055282164276p-63 11068046444225731421p-65"],
  ["tridiagonal",{"lower":"-6 0","diagonal":"-8e19 5 1","upper":"-3 4","rhs":"2 2.33 0","absolute":"0","relative":"0"},"converged 3 0 converged 3 -14453493534966861235p-128 17192365476697302103p-65 0"],
  ["tridiagonal",{"lower":"-3 3 1 -2","diagonal":"1 2 3 0.8085 0","upper":"3 -4 3 2e-11","rhs":"-1 0 2 3.450e101 3","absolute":"0","relative":"0"},"converged 5 2 converged 5 -9838263505978427529p-62 13937539966802772334p-65 16499587754817987835p-63 -13835058055282163712p-63 16539426225856598250p309"],
  ["tridiagonal",{"lower":"5 3 2 1","diagonal":"-6 -1 -7e28 0 0","upper":"-2 -5.58 -4 3","rhs":"-4 -5e25 -4 2 3","absolute":"0","relative":"0"},"converged 5 2 converged 5 -11920928955078125000p19 17881393432617187500p20 15179035123509573902p-74 13835058055282163712p-62 12287947198147832865p-64"],
  ["tridiagonal",{"lower":"-3 0 -4 -2e6 -3","diagonal":"-2 2 2 -4 2 5.38","upper":"3 -2 4.37 0 3","rhs":"-2 3 3e-16 3 -5 2 1","absolute":"0","relative":"1e-12"},"error invalid_argument"],
  ["tridiagonal",{"lower":"-4 -4","diagonal":"-2 -4 -3","upper":"4 4","rhs":"4 -2 -4","absolute":"0","relative":"0"},"converged 3 1 converged 3 -17027763760347278412p-66 16318273603666141813p-64 11351842506898185608p-66"],
  ["tridiagonal",{"lower":"-4 -3 -4 4 2","diagonal":"3 -0 1.61 -4 4 4","upper":"-3 1 4 -6.157e40 1","rhs":"2 0 3 -3 2 -3","absolute":"0.001","relative":"0"},"converged 6 3 converged 6 -9384244804939452130p-64 -10841037093706243271p-63 -9384244804939452130p-62 12682136550675316736p-64 13685097021976091258p-196 -13835058055282163712p-64"],
  ["tridiagonal",{"lower":"3 -3e14 -3","diagonal":"3 2 3 -1","upper":"-5.89 1.27 -2.50","rhs":"-1 3 3 2 1","absolute":"1e-18","relative":"0"},"error invalid_argument"],
  ["tridiagonal",{"lower":"","diagonal":"4","upper":"","rhs":"-2","absolute":"0","relative":"1e-18"},"converged 1 0 converged 1 -9223372036854775808p-64"],
  ["tridiagonal",{"lower":"1 -3 0 -4 3 -0.84","diagonal":"-4 -4 2 -7.41 1 -4 3","upper":"-4 1.98 -1.385e-30 2 1 -3","rhs":"1e-29 -1 1 3 -0.60 2 0","absolute":"0","relative":"0"},"converged 7 1 converged 7 -18083261431863057990p-64 18083261431863057990p-64 18174132092324681397p-63 -12057641369511198368p-63 -15419251609378413121p-62 -11463042740700416358p-62 -12838607869584466322p-64"],
  ["tridiagonal",{"lower":"3 -2 -1 -4e23","diagonal":"-1 -3 4 -1 -4","upper":"3 3 0 1","rhs":"-3 4 -2 -1 3","absolute":"1e-6","relative":"0"},"converged 5 2 converged 5 14757395258967641292p-63 -17216961135462248175p-65 -13527612320720337851p-64 13705666319930278806p-140 -15987178197214944734p-63"],
  ["tridiagonal",{"lower":"-4 -4","diagonal":"4 4 4","upper":"4 2","rhs":"3 2 -4 1","absolute":"0","relative":"0"},"error invalid_argument"],
  ["tridiagonal",{"lower":"4 1 -3 -4e30","diagonal":"-1 -9.504e167 2 2 1","upper":"1 0.3452 -1 -1","rhs":"-2 -4 -2 -4 -0.8845","absolute":"1e-18","relative":"1e-6"},"singular 0 0 singular 0"],
];
const EXAMPLE_CPP = {
  quadratic: ["converged 0 2 9223372036854775808p-62 13835058055282163712p-62","converged 0 2 -16384000000000000000p-14 -10384593717069655257p-113","converged 0 1 9223372036854775808p-63","converged 0 0","converged 0 2 18446744073709551615p-64 9223372036854775809p-62","converged 0 1 13835058055282163712p-63","converged 1 0","non_finite 0 0","error invalid_argument"],
  bisection: ["converged residual 13043817825334984704p-63 13699008884507672576p-104 13043817825301430272p-63 13043817825334984704p-63 39 41 1","invalid_bracket none 9223372036854775808p-62 9223372036854775808p-62 -9223372036854775808p-62 9223372036854775808p-62 0 2 0","converged interval 9223372036854775808p-104 9223372036854775808p-22 -9223372036854775808p-105 9223372036854775808p-104 42 44 1","stagnation none 13043817825332782212p-63 -9223372036854775808p-126 13043817825332782212p-63 13043817825332782213p-63 64 66 1","max_iterations none 13042424520864956416p-63 -16140901064495857664p-75 13042424520864956416p-63 13060438919374438400p-63 10 12 1","invalid_bracket none 9223372036854775808p-63 12535862302449814171p-62 -9223372036854775808p-63 9223372036854775808p-63 0 2 0","error invalid_argument"],
  brent: ["converged residual 13043817825333165038p-63 9524356747888689152p-106 13043815589794071440p-63 13043817825333165038p-63 6 8 1","converged residual 9659413782305119467p-62 11087862282586161152p-112 9659413717380341394p-62 9659413782305119467p-62 5 7 1","converged residual 9230250290773775046p-63 9588163606671785984p-115 17918138456524034560p-64 9230250290773775046p-63 13 15 1","non_finite none 9223372036854775808p-63 9223372036854775808p-63 -9223372036854775808p-63 9223372036854775808p-63 1 4 1","max_evaluations none 13088404128489158052p-63 16169554170369987328p-70 12297829382473034410p-63 13088404128489158052p-63 3 5 1","converged exact 0 0 0 9223372036854775808p-64 0 1 0"],
  newton: ["converged residual 13043817825332782212p-63 -9223372036854775808p-126 13043817825332782212p-63 13043817825332782212p-63 5 11 0","zero_derivative none 0 -9223372036854775808p-62 0 0 0 2 0","max_iterations none 0 9223372036854775808p-62 0 0 10 21 0","stagnation none 13043817825332782212p-63 -9223372036854775808p-126 13043817825332782212p-63 13043817825332782212p-63 5 12 0","max_iterations none 12885589911299976289p-50 13203988589788244395p-77 12885589911299976289p-50 12885589911299976289p-50 12 25 0","converged residual 9223380832947798016p-63 9223372036854775808p-103 9223380832947798016p-63 9223380832947798016p-63 20 41 0"],
  polynomial_roots: ["converged 0 3 4 3 -2/1 -2/1 1 -9223372036854775808p-62 0/1 0/1 1 0 1/1 1/1 1 9223372036854775808p-63","converged 0 2 4 2 -2/1 -2/1 1 -9223372036854775808p-62 1/1 1/1 1 9223372036854775808p-63","converged 0 2 25 2 -1449/1024 -181/128 1 -13046928120492326912p-63 181/128 1449/1024 1 13046928120492326912p-63","max_iterations 0 3 2 3 -2/1 -2/1 1 -9223372036854775808p-62 0/1 0/1 1 0 0/1 4/1 1 9223372036854775808p-62","converged 0 0 0 0","converged 1 0 0 0","error length_error"],
  simpson: ["converged 9223372036854775808p-65 none 9 4","converged 15848693956981724801p-63 none 5 2","converged 9656438202104935859p-64 none 9 4","converged 12274430092733447441p-64 none 17 8","converged -9223372036854775808p-65 none 9 4","error invalid_argument"],
  adaptive_simpson: ["converged 15848352568044852653p-63 11269853621877648043p-102 257 64","converged 10133908529830331136p-64 14967198799992716220p-83 77 19","converged 12297827408289082544p-64 10439273524777645269p-86 73 18","max_depth 12277281846895143614p-64 11680785046307522013p-76 17 4","max_evaluations 15848352570039987830p-63 11247964487410446063p-86 17 4","converged 9223372036854775808p-62 0 5 1","non_finite 0 inf 2 0"],
  summation: ["0 9223372036854775808p-63 0","9223372036854775809p-63 9223372036854775809p-63 9223372036854775808p-63","0 9223372036854775808p-62 0","9223372036854775808p-63 9223372036854775808p-63 9223372036854775809p-63","error overflow_error","error invalid_argument"],
  log_sum_exp: ["18026885139018314718p-54","16240133426483447806p-65","16801780824667190969p-136","12112701125728291048p-63","-inf","inf","error invalid_argument"],
  tolerance: ["1","0","1","1","1","0","error invalid_argument"],
  tridiagonal: ["converged 3 1 converged 3 9223372036854775808p-63 9223372036854775808p-62 13835058055282163712p-62","converged 4 0 converged 4 9223372036854775808p-63 9223372036854775808p-63 9223372036854775809p-63 9223372036854775809p-63","singular 1 0 singular 0","singular 0 0 singular 0","converged 1 0 converged 1 9223372036854775808p-64","error invalid_argument"],
};
for (const [id, input, want] of CPP) { const got = run(id, input); assert.ok(same(id, input, got, want), `${id} ${JSON.stringify(input)}\n  got  ${got}\n  want ${want}`); }
let exampleCount = 0;
for (const mode of page.modes) {
  const want = EXAMPLE_CPP[mode.id];
  assert.ok(want && want.length === mode.examples.length, `${mode.id}: EXAMPLE_CPP`);
  mode.examples.forEach((ex, i) => {
    const got = run(mode.id, ex.input);
    assert.ok(same(mode.id, ex.input, got, want[i]), `${mode.id} ${ex.name}: ${got} / ${want[i]}`);
    if (want[i].startsWith("error")) assert.ok(ex.name.includes(want[i].slice(6)), `${mode.id} ${ex.name}: the name tells ${want[i]}`);
    for (const field of mode.fields) {
      assert.ok(field.key in ex.input, `${mode.id} ${ex.name}: field ${field.key}`);
      assert.deepEqual(readField(field, String(ex.input[field.key])), ex.input[field.key].trim(), `${mode.id} ${ex.name}: ${field.key} round trip`);
    }
    for (const key of Object.keys(ex.input)) assert.ok(mode.fields.some(f => f.key === key), `${mode.id} ${ex.name}: extra key ${key}`);
    exampleCount++;
  });
}
// 最初の例（C++ の使用例）は解説の出力（std::setprecision(6)）と同じ
const manifest = require("../numerical_analysis/manifest.json").algorithms;
const fromKey = t => { const m = /^(-?)(\d+)p(-?\d+)$/.exec(t); return m ? LD.round(m[1] === "-", BigInt(m[2]), 1n, Number(m[3])) : LD.parse(t); };
const printed = {
  quadratic: w => w.slice(3), bisection: w => [w[2]], brent: w => [w[2]], newton: w => [w[2]], simpson: w => [w[1]], adaptive_simpson: w => [w[1]],
  summation: w => w.slice(0, 2), log_sum_exp: w => [w[0]], polynomial_roots: w => w.slice(5).filter((_, i) => i % 4 === 3), tridiagonal: w => w.slice(5),
};
for (const algo of manifest) {
  const mode = byId[algo.mode], words = run(algo.mode, mode.examples[0].input).split(" ");
  const out = algo.mode === "tolerance" ? words[0] : printed[algo.mode](words).map(t => LD.g(fromKey(t), 6)).join(" ");
  assert.equal(out + "\n", algo.output, `${algo.mode}: documented output`);
  checks++;
}

// ---- 別の方法と比べる ----------------------------------------------------------------------------
const num = s => LD.toNumber(LD.parse(s));
const close = (a, b, tol, what) => { assert.ok(Math.abs(a - b) <= tol * Math.max(1, Math.abs(b)), `${what}: ${a} vs ${b}`); checks++; };
const R_ = (id, input) => byId[id].run(copy(input)).result;
// 二次方程式：整数の根、判別式の符号と根の個数
for (let r1 = -12; r1 <= 12; ++r1) for (let r2 = r1; r2 <= 12; ++r2) for (const k of [1, -3]) {
  const res = R_("quadratic", {a: String(k), b: String(-k * (r1 + r2)), c: String(k * r1 * r2)});
  const roots = res.roots === "（なし）" ? [] : res.roots.split(" ").map(Number), want = r1 === r2 ? [r1] : [r1, r2];
  assert.equal(roots.length, want.length);
  roots.forEach((v, i) => close(v, want[i], 1e-18, "quadratic root"));
}
for (let i = 0; i < 400; ++i) {
  const a = ri(-6, 6), b = ri(-9, 9), c = ri(-6, 6), res = R_("quadratic", {a: String(a), b: String(b), c: String(c)});
  const n = res.roots === "（なし）" ? 0 : res.roots.split(" ").length, d = b * b - 4 * a * c;
  const want = a ? (d > 0 ? 2 : d === 0 ? 1 : 0) : b ? 1 : 0;
  assert.equal(n, want, `${a} ${b} ${c}`);
  assert.equal(res.all_real, String(!a && !b && !c));
  checks++;
}
// 二分法・Brent 法・Newton 法：x² − k の根 √k
for (let k = 1; k <= 60; ++k) for (const id of ["bisection", "brent", "newton"]) {
  const base = {kind: "poly", p: `${-k} 0 1`, q: "1", value_tolerance: "1e-15", max_iterations: "200", max_evaluations: "500"};
  const res = R_(id, id === "newton" ? {...base, start: String(k)} : {...base, lower: "0", upper: String(k + 1), x_absolute: "1e-15", x_relative: "1e-15"});
  assert.equal(res.status, "converged", `${id} ${k}`);
  close(num(res.root), Math.sqrt(k), 1e-14, `${id} sqrt ${k}`);
  if (id !== "newton") assert.ok(num(res.lower) <= Math.sqrt(k) * (1 + 1e-15) && num(res.upper) >= Math.sqrt(k) * (1 - 1e-15));
}
// 多項式の根：整数・半整数の根（重根を含む）を区間がちょうど 1 個ずつ含む
const fromRoots = roots => { let c = [R.of(1)]; for (const r of roots) { const n = range(c.length + 1).map(() => R.of(0)); c.forEach((v, i) => { n[i + 1] = R.add(n[i + 1], v); n[i] = R.sub(n[i], R.mul(r, v)); }); c = n; } return c; };
for (let i = 0; i < 120; ++i) {
  const roots = range(ri(1, 6)).map(() => R.of(ri(-8, 8), pick([1, 1, 2])));
  const coef = fromRoots(roots).map(v => R.mul(v, R.of(64))); // 根の分母は 2 以下、次数は 6 以下なので整数になる
  assert.ok(coef.every(v => v.d === 1n));
  const res = byId.polynomial_roots.run({coefficients: coef.map(R.str).join(" "), absolute: "1e-9", relative: "0", max_subdivisions: "100000", max_degree: "64"}).raw.split(" ");
  const distinct = [...new Map(roots.map(r => [R.str(r), r])).values()];
  assert.equal(Number(res[2]), distinct.length);
  const intervals = range(Number(res[4])).map(k => [res[5 + 4 * k], res[6 + 4 * k], Number(res[7 + 4 * k])].map((s, j) => (j < 2 ? R.of(...s.split("/").map(BigInt)) : s)));
  for (const r of distinct) {
    const inside = intervals.filter(([lo, hi]) => (R.cmp(lo, hi) === 0 ? R.cmp(lo, r) === 0 : R.cmp(lo, r) < 0 && R.cmp(r, hi) <= 0));
    assert.equal(inside.length, 1, `root ${R.str(r)} in exactly one interval`);
    checks++;
  }
}
// Simpson 則：3 次以下の多項式は正確（丸めを除く）。適応 Simpson：7 次以下の多項式
for (let i = 0; i < 150; ++i) {
  const deg = ri(0, 3), c = range(deg + 1).map(() => ri(-5, 5)), lo = ri(-3, 1), hi = lo + ri(1, 4), n = 2 * ri(1, 10);
  const F = x => c.reduce((s, v, k) => s + v * x ** (k + 1) / (k + 1), 0), want = F(hi) - F(lo);
  close(num(R_("simpson", {kind: "poly", p: c.join(" "), q: "1", lower: String(lo), upper: String(hi), subdivisions: String(n)}).value), want, 1e-15, "simpson");
  if (i % 4) continue;
  const deg2 = ri(0, 7), c2 = range(deg2 + 1).map(() => ri(-5, 5)), F2 = x => c2.reduce((s, v, k) => s + v * x ** (k + 1) / (k + 1), 0);
  const res = R_("adaptive_simpson", {kind: "poly", p: c2.join(" "), q: "1", lower: "0", upper: "1", absolute: "1e-10", relative: "1e-10", max_evaluations: "4000", max_depth: "50"});
  assert.equal(res.status, "converged");
  close(num(res.value), F2(1) - F2(0), 1e-9, "adaptive simpson");
}
// 補償和：正確な和との差は小さい（Neumaier は |誤差| ≤ 2u|和| + O(nu²)Σ|x|）
for (let i = 0; i < 300; ++i) {
  const values = range(ri(1, 12)).map(() => `${pick(["", "-"])}${ri(1, 999)}e${ri(-25, 25)}`), res = R_("summation", {values: values.join(" ")});
  let sum = R.of(0), abs = R.of(0);
  for (const v of values) { const q = exact(LD.parse(v)); sum = R.add(sum, q); abs = R.add(abs, R.abs(q)); }
  const err = R.abs(R.sub(exact(LD.parse(res.compensated)), sum));
  assert.ok(R.cmp(err, R.add(R.mul(R.abs(sum), R.of(1, 1n << 62n)), R.mul(abs, R.of(values.length, 1n << 120n)))) <= 0, `compensated ${values}`);
  checks++;
}
// log-sum-exp：double で素朴に計算した値と近い
for (let i = 0; i < 200; ++i) {
  const values = range(ri(1, 10)).map(() => ri(-300, 300) / 10);
  close(num(R_("log_sum_exp", {values: values.join(" ")}).log_sum_exp), Math.log(values.reduce((s, x) => s + Math.exp(x), 0)), 1e-14, "log_sum_exp");
}
// almost_equal：|a − b| ≤ absolute + relative·max(|a|, |b|) と同じ（境目の近くを除く）
for (let i = 0; i < 2000; ++i) {
  const a = `${ri(-50, 50)}e${ri(-3, 3)}`, b = pick([a, `${ri(-50, 50)}e${ri(-3, 3)}`, String(num(a) * (1 + ri(-100, 100) * 1e-9))]);
  const t = [pick(["0", "1e-9", "0.5", "3"]), pick(["0", "1e-8", "0.01", "0.5"])];
  const x = exact(LD.parse(a)), y = exact(LD.parse(b)), scale = R.cmp(R.abs(x), R.abs(y)) < 0 ? R.abs(y) : R.abs(x);
  const lhs = R.abs(R.sub(x, y)), rhs = R.add(exact(LD.parse(t[0])), R.mul(exact(LD.parse(t[1])), scale)), gap = R.sub(lhs, rhs);
  if (!R.isZero(rhs) && R.cmp(R.abs(gap), R.mul(rhs, R.of(1, 10n ** 12n))) < 0) continue;
  assert.equal(R_("tolerance", {a, b, absolute: t[0], relative: t[1]}).almost_equal, String(R.cmp(lhs, rhs) <= 0), `${a} ${b} ${t}`);
  checks++;
}
// 三重対角：解の残差 |Ax − b| が小さい
for (let i = 0; i < 150; ++i) {
  const n = ri(1, 9), e = () => String(ri(-9, 9)), D = range(n).map(e), L = range(n - 1).map(e), U = range(n - 1).map(e), B = range(n).map(e);
  const res = R_("tridiagonal", {lower: L.join(" "), diagonal: D.join(" "), upper: U.join(" "), rhs: B.join(" "), absolute: "0", relative: "0"});
  if (res.status !== "converged") { assert.equal(res.status, "singular"); continue; }
  const x = res.solution.split(" ").map(num);
  for (let r = 0; r < n; ++r) {
    const terms = [Number(D[r]) * x[r], r ? Number(L[r - 1]) * x[r - 1] : 0, r + 1 < n ? Number(U[r]) * x[r + 1] : 0];
    const size = terms.reduce((s, v) => s + Math.abs(v), Math.abs(Number(B[r])));
    assert.ok(Math.abs(terms.reduce((s, v) => s + v, 0) - Number(B[r])) <= 1e-9 * size, `tridiagonal residual ${JSON.stringify({D, L, U, B})}`);
  }
  checks++;
}

// ---- 手順の形 --------------------------------------------------------------------------------------
let runs = 0, steps = 0;
function checkSteps(id, out) {
  assert.ok(out.steps.length >= 2, `${id}: steps`);
  for (const step of out.steps) {
    assert.ok(step.title && step.detail, `${id}: title and detail`);
    assert.ok(!/undefined|NaN|\[object/.test(step.title + step.detail + JSON.stringify(step.state)), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(step.panels.some(p => p.geo || p.strip || p.grid), `${id}: a figure (${step.title})`);
    for (const panel of step.panels) {
      if (panel.columns) for (const row of panel.rows) assert.equal(row.length, panel.columns.length, `${id}: table row width (${panel.title})`);
      if (panel.geo) {
        assert.ok(panel.geo.view.every(Number.isFinite) && panel.geo.view[0] < panel.geo.view[2] && panel.geo.view[1] < panel.geo.view[3], `${id}: plot view ${panel.geo.view}`);
        for (const g of panel.geo.polygons) assert.ok(g.points.every(([x, y]) => Number.isFinite(x) && Number.isFinite(y)), `${id}: polygon points`);
      }
      if (panel.grid) for (const row of panel.grid) assert.equal(row.length, panel.grid[0].length, `${id}: grid width`);
      assert.ok(!/undefined|NaN|\[object/.test(JSON.stringify(panel.rows || panel.strip || panel.grid || [])), `${id}: panel text (${panel.title})`);
    }
  }
  assert.ok(out.result && typeof out.result === "object");
  runs++; steps += out.steps.length;
}
for (const mode of page.modes) for (const ex of mode.examples) { try { checkSteps(mode.id, mode.run(copy(ex.input))); } catch (e) { if (!/C\+\+ は/.test(e.message)) throw e; } }
for (const [id, input] of CPP) { try { checkSteps(id, byId[id].run(copy(input))); } catch (e) { if (!/C\+\+ は/.test(e.message)) throw e; } }

// ---- 入力の誤り（C++ の例外ではなく、ページが受け付けない入力） -------------------------------------------------
const ex0 = id => copy(byId[id].examples[0].input);
const ERRORS = [
  ["quadratic", {...ex0("quadratic"), a: "1/2"}, /数として読めません/], ["quadratic", {...ex0("quadratic"), b: ""}, /入力してください/],
  ["bisection", {...ex0("bisection"), kind: "sin"}, /関数の形/], ["bisection", {...ex0("bisection"), p: "1 2 3 4 5 6 7 8 9 10"}, /1〜9 個/],
  ["bisection", {...ex0("bisection"), p: "1 inf"}, /有限の数/], ["bisection", {...ex0("bisection"), max_iterations: "-1"}, /整数/],
  ["bisection", {...ex0("bisection"), x_absolute: "0", x_relative: "0", value_tolerance: "0", max_iterations: "100000", max_evaluations: "100000", lower: "0", upper: "1e300"}, /反復 400 回まで/],
  ["newton", {...ex0("newton"), start: "abc"}, /数として読めません/], ["newton", {...ex0("newton"), max_evaluations: "1.5"}, /整数/],
  ["polynomial_roots", {...ex0("polynomial_roots"), coefficients: range(12).join(" ")}, /0〜11 個/],
  ["polynomial_roots", {...ex0("polynomial_roots"), coefficients: "-2 0 1", absolute: "0", relative: "0"}, /分割 1000 回まで/],
  ["simpson", {...ex0("simpson"), subdivisions: "130"}, /128 まで/],
  ["adaptive_simpson", {...ex0("adaptive_simpson"), absolute: "0", relative: "0"}, /評価 4000 回まで/],
  ["summation", {values: range(41).join(" ")}, /0〜40 個/], ["log_sum_exp", {values: "1 x"}, /数として読めません/],
  ["tolerance", {...ex0("tolerance"), relative: ""}, /入力してください/], ["tridiagonal", {...ex0("tridiagonal"), diagonal: range(13).join(" ")}, /0〜12 個/],
];
for (const [id, input, re] of ERRORS) assert.throws(() => byId[id].run(copy(input)), e => re.test(e.message) && !/C\+\+ は/.test(e.message), `${id} ${JSON.stringify(input)}`);

// ---- 同じ入力なら同じ手順・入力を書き換えない ----------------------------------------------------------
for (const mode of page.modes) for (const ex of mode.examples) {
  const before = JSON.stringify(ex.input);
  let a, b;
  try { a = JSON.stringify(mode.run(copy(ex.input))); b = JSON.stringify(mode.run(copy(ex.input))); } catch (e) { continue; }
  assert.equal(a, b, `${mode.id} ${ex.name}: deterministic`);
  assert.equal(JSON.stringify(ex.input), before);
}

console.log(`numerical analysis model: ${CPP.length} C++ fixtures, ${exampleCount} examples, ${checks} long double / independent checks, ${ERRORS.length} input errors, ${runs} runs / ${steps} steps passed`);
