"use strict";
// 集合関数（set_function）の新しいページの 16 件を確かめる。
// ・model.js の 7 件と variants_model.js の 9 件の出力を、作業中に C++（set_function/*.hpp）で出した値（下の CPP）と比べる。
//   作業中は同じ比較を乱択入力で 25,000 件ほど（variants 9 種類 20,000 件・基本 7 件 5,000 件。例外を全種類含む）行い、すべて一致した。
// ・ページの例がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP）。
// ・素朴な別実装（定義どおりの部分集合畳み込み・全組の交差・分割の全列挙・冪の直接計算など）や満たすべき式と乱択で比べる。
// ・旧ページ（b_16_20・polynomial_extensions）のブラウザテストが変えていた入力、入力の誤り、手順の独立性を確かめる。
// model.js の 7 件の定義どおりの計算との比較は set_function_model_test.js にある。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/set_function/";
const CM = require(DIR + "model.js"), VM = require(DIR + "variants_model.js");
let seed = 20261207;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const pick = xs => xs[random(xs.length)];
const range = n => Array.from({length: n}, (_, i) => i);
const S = x => String(x);

// ---- 手順の形：最初の操作は −1。表の行は列の数とそろい、強調は範囲内。どの手順にも図が 1 つ以上ある ---------------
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
    assert.ok(Array.isArray(step.panels) && step.panels.length, `${id}: panels (${step.title})`);
    for (const panel of step.panels) {
      const hot = panel.hot || [];
      assert.ok(!/undefined|NaN/.test(panel.title), `${id}: panel title ${panel.title}`);
      if (panel.strip) {
        for (const key of ["labels", "states"]) if (panel[key]) assert.equal(panel[key].length, panel.strip.length, `${id}: strip ${key} (${panel.title})`);
        for (const i of hot) assert.ok(i >= 0 && i < panel.strip.length, `${id}: strip hot ${i} (${panel.title})`);
        for (const v of panel.strip) assert.equal(typeof v, "string", `${id}: strip value (${panel.title})`);
      } else if (panel.grid) {
        for (const row of panel.grid) assert.equal(row.length, panel.grid[0].length, `${id}: grid row width (${panel.title})`);
        if (panel.colLabels) assert.equal(panel.colLabels.length, panel.grid[0].length, `${id}: grid column labels (${panel.title})`);
        if (panel.rowLabels) assert.equal(panel.rowLabels.length, panel.grid.length, `${id}: grid row labels (${panel.title})`);
        for (const [r, c] of hot) assert.ok(r >= 0 && r < panel.grid.length && c >= 0 && c < panel.grid[0].length, `${id}: grid hot (${panel.title})`);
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
  const copy = JSON.stringify(input), out = VM.run(id, input);
  assert.equal(JSON.stringify(input), copy, `${id}: input must not change`);
  checkSteps(id, out);
  return out;
}
// C++ ドライバと同じ 1 行の文字列。C++ が例外を投げる入力は "EXC 種類"
const caught = e => { const m = /C\+\+ は (\w+) を投げます/.exec(e.message); if (m) return `EXC ${m[1]}`; throw e; };
function raw(id, input) {
  try { return id.startsWith("core:") ? CM.run(input).result.map(S).join(" ") : check(id, input).raw; } catch (e) { return caught(e); }
}

// ---- C++ の出力（作業中の乱択比較から、種類ごとに値と例外の種類を散らして選んだもの）-----------------------------
// "core:種類" は model.js の 7 件（入力の形は model.js の run と同じ。係数の型 12・998244353・1 は C++ では加減算だけの mod 型）。
// ranked_zeta_transform は「ゼータの表 | 戻した表」（表は行を / で区切る）、intersection_convolution・set_partition（by_blocks）も表
const CPP = [
  ["core:sos",{"mode":"sos","bits":"1","mask":"0","includeEmpty":true,"values":"20 3","modulus":"integer","operation":"max","focus":"0"},"20 20"],
  ["core:sos",{"mode":"sos","bits":"2","mask":"0","includeEmpty":true,"values":"-12 16 1 11","modulus":"integer","operation":"max","focus":"0"},"-12 16 1 16"],
  ["core:sos",{"mode":"sos","bits":"0","mask":"0","includeEmpty":true,"values":"12","modulus":"integer","operation":"or","focus":"0"},"12"],
  ["core:sos",{"mode":"sos","bits":"4","mask":"0","includeEmpty":true,"values":"-12 14 -16 0 -4 1 20 -12 -1 -5 19 2 -7 -14 -2 -20","modulus":"integer","operation":"max","focus":"0"},"-12 14 -12 14 -4 14 20 20 -1 14 19 19 -1 14 20 20"],
  ["core:sos",{"mode":"sos","bits":"3","mask":"0","includeEmpty":true,"values":"-12 9 -8 12 9 -3 -12 -19","modulus":"integer","operation":"max","focus":"0"},"-12 9 -8 12 9 9 9 12"],
  ["core:sos",{"mode":"sos","bits":"4","mask":"0","includeEmpty":true,"values":"-17 6 -4611686018427387904 16 -19 -9223372036854775808 12 2 -2 4611686018427387904 -15 4 5 -18 20 20","modulus":"integer","operation":"sum","focus":"0"},"EXC overflow_error"],
  ["core:sos",{"mode":"sos","bits":"3","mask":"0","includeEmpty":true,"values":"10 -14 -9223372036854775808 4 17 9223372036854775807 9223372036854775807 8","modulus":"integer","operation":"sum","focus":"0"},"EXC overflow_error"],
  ["core:superset-mobius",{"mode":"superset-mobius","bits":"3","mask":"0","includeEmpty":true,"values":"17 -13 12 -16 -2 13 3 -19","modulus":"integer","operation":"sum","focus":"0"},"39 -29 6 3 -37 32 22 -19"],
  ["core:superset-mobius",{"mode":"superset-mobius","bits":"1","mask":"0","includeEmpty":true,"values":"13 -5","modulus":"12","operation":"sum","focus":"0"},"6 7"],
  ["core:superset-mobius",{"mode":"superset-mobius","bits":"0","mask":"0","includeEmpty":true,"values":"-9223372036854775808","modulus":"integer","operation":"sum","focus":"0"},"-9223372036854775808"],
  ["core:superset-mobius",{"mode":"superset-mobius","bits":"1","mask":"0","includeEmpty":true,"values":"9 13","modulus":"integer","operation":"sum","focus":"0"},"-4 13"],
  ["core:superset-mobius",{"mode":"superset-mobius","bits":"4","mask":"0","includeEmpty":true,"values":"-17 19 -15 -1 19 -18 -11 6 15 -3 -15 -4 1 3 -3 19","modulus":"1","operation":"sum","focus":"0"},"0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["core:superset-mobius",{"mode":"superset-mobius","bits":"4","mask":"0","includeEmpty":true,"values":"-20 -15 -16 3 3 -9223372036854775808 9 -9223372036854775808 -4611686018427387904 -7 4611686018427387904 -11 -4 -4611686018427387904 20 -9","modulus":"integer","operation":"sum","focus":"0"},"EXC overflow_error"],
  ["core:superset-mobius",{"mode":"superset-mobius","bits":"4","mask":"0","includeEmpty":true,"values":"-4611686018427387904 -18 19 9 6 4611686018427387904 -14 17 -9223372036854775808 9223372036854775807 20 -9223372036854775808 4611686018427387904 16 -18 4611686018427387904","modulus":"integer","operation":"sum","focus":"0"},"EXC overflow_error"],
  ["core:submask",{"mode":"submask","bits":"20","mask":"271875","includeEmpty":false,"values":"","modulus":"integer","operation":"sum","focus":"0"},"271875 271874 271873 271872 271363 271362 271361 271360 270851 270850 270849 270848 270339 270338 270337 270336 263683 263682 263681 263680 263171 263170 263169 263168 262659 262658 262657 262656 262147 262146 262145 262144 9731 9730 9729 9728 9219 9218 9217 9216 8707 8706 8705 8704 8195 8194 8193 8192 1539 1538 1537 1536 1027 1026 1025 1024 515 514 513 512 3 2 1"],
  ["core:submask",{"mode":"submask","bits":"0","mask":"0","includeEmpty":false,"values":"","modulus":"integer","operation":"sum","focus":"0"},""],
  ["core:submask",{"mode":"submask","bits":"4","mask":"12","includeEmpty":true,"values":"","modulus":"integer","operation":"sum","focus":"0"},"12 8 4 0"],
  ["core:submask",{"mode":"submask","bits":"0","mask":"0","includeEmpty":true,"values":"","modulus":"integer","operation":"sum","focus":"0"},"0"],
  ["core:submask",{"mode":"submask","bits":"1","mask":"0","includeEmpty":false,"values":"","modulus":"integer","operation":"sum","focus":"0"},""],
  ["core:supermask",{"mode":"supermask","bits":"20","mask":"262111","includeEmpty":true,"values":"","modulus":"integer","operation":"sum","focus":"0"},"262111 262143 524255 524287 786399 786431 1048543 1048575"],
  ["core:supermask",{"mode":"supermask","bits":"4","mask":"15","includeEmpty":true,"values":"","modulus":"integer","operation":"sum","focus":"0"},"15"],
  ["core:supermask",{"mode":"supermask","bits":"1","mask":"0","includeEmpty":true,"values":"","modulus":"integer","operation":"sum","focus":"0"},"0 1"],
  ["core:supermask",{"mode":"supermask","bits":"6","mask":"43","includeEmpty":true,"values":"","modulus":"integer","operation":"sum","focus":"0"},"43 47 59 63"],
  ["core:supermask",{"mode":"supermask","bits":"1","mask":"1","includeEmpty":true,"values":"","modulus":"integer","operation":"sum","focus":"0"},"1"],
  ["core:supermask",{"mode":"supermask","bits":"7","mask":"223","includeEmpty":true,"values":"","modulus":"integer","operation":"sum","focus":"0"},"EXC invalid_argument"],
  ["core:supermask",{"mode":"supermask","bits":"0","mask":"1","includeEmpty":true,"values":"","modulus":"integer","operation":"sum","focus":"0"},"EXC invalid_argument"],
  ["core:subset-zeta",{"mode":"subset-zeta","bits":"3","mask":"0","includeEmpty":true,"values":"4611686018427387904 16 -7 12 6 -4611686018427387904 5 9223372036854775807","modulus":"integer","operation":"sum","focus":"0"},"EXC overflow_error"],
  ["core:subset-zeta",{"mode":"subset-zeta","bits":"1","mask":"0","includeEmpty":true,"values":"10 5","modulus":"998244353","operation":"sum","focus":"0"},"10 15"],
  ["core:subset-zeta",{"mode":"subset-zeta","bits":"0","mask":"0","includeEmpty":true,"values":"4611686018427387904","modulus":"1","operation":"sum","focus":"0"},"0"],
  ["core:subset-zeta",{"mode":"subset-zeta","bits":"1","mask":"0","includeEmpty":true,"values":"-2 3","modulus":"998244353","operation":"sum","focus":"0"},"998244351 1"],
  ["core:subset-zeta",{"mode":"subset-zeta","bits":"4","mask":"0","includeEmpty":true,"values":"5 11 6 16 -4 12 -14 -17 8 -19 -5 -8 -14 6 -16 0","modulus":"integer","operation":"sum","focus":"0"},"5 16 11 38 1 24 -7 15 13 5 14 14 -5 5 -34 -33"],
  ["core:subset-zeta",{"mode":"subset-zeta","bits":"3","mask":"0","includeEmpty":true,"values":"17 1 15 -4 6 -19 -15 9","modulus":"integer","operation":"sum","focus":"0"},"17 18 32 29 23 5 23 10"],
  ["core:subset-zeta",{"mode":"subset-zeta","bits":"3","mask":"0","includeEmpty":true,"values":"4611686018427387904 -1 4611686018427387904 -10 3 -9223372036854775808 -13 -9223372036854775808","modulus":"integer","operation":"sum","focus":"0"},"EXC overflow_error"],
  ["core:subset-mobius",{"mode":"subset-mobius","bits":"2","mask":"0","includeEmpty":true,"values":"7 9223372036854775807 -3 11","modulus":"1","operation":"sum","focus":"0"},"0 0 0 0"],
  ["core:subset-mobius",{"mode":"subset-mobius","bits":"0","mask":"0","includeEmpty":true,"values":"14","modulus":"1","operation":"sum","focus":"0"},"0"],
  ["core:subset-mobius",{"mode":"subset-mobius","bits":"0","mask":"0","includeEmpty":true,"values":"11","modulus":"integer","operation":"sum","focus":"0"},"11"],
  ["core:subset-mobius",{"mode":"subset-mobius","bits":"3","mask":"0","includeEmpty":true,"values":"-19 16 6 19 18 -8 -18 17","modulus":"1","operation":"sum","focus":"0"},"0 0 0 0 0 0 0 0"],
  ["core:subset-mobius",{"mode":"subset-mobius","bits":"3","mask":"0","includeEmpty":true,"values":"18 -19 -15 -18 -7 -2 -10 9223372036854775807","modulus":"12","operation":"sum","focus":"0"},"6 11 3 10 11 6 6 2"],
  ["core:subset-mobius",{"mode":"subset-mobius","bits":"1","mask":"0","includeEmpty":true,"values":"-4611686018427387904 9223372036854775807","modulus":"integer","operation":"sum","focus":"0"},"EXC overflow_error"],
  ["core:subset-mobius",{"mode":"subset-mobius","bits":"4","mask":"0","includeEmpty":true,"values":"-9223372036854775808 -4611686018427387904 9223372036854775807 -18 -9 -9223372036854775808 -1 -14 -9223372036854775808 10 4 -6 -12 -13 9223372036854775807 -4","modulus":"integer","operation":"sum","focus":"0"},"EXC overflow_error"],
  ["core:superset-zeta",{"mode":"superset-zeta","bits":"2","mask":"0","includeEmpty":true,"values":"18 -12 0 9223372036854775807","modulus":"998244353","operation":"sum","focus":"0"},"466025960 466025942 466025954 466025954"],
  ["core:superset-zeta",{"mode":"superset-zeta","bits":"1","mask":"0","includeEmpty":true,"values":"19 15","modulus":"integer","operation":"sum","focus":"0"},"34 15"],
  ["core:superset-zeta",{"mode":"superset-zeta","bits":"0","mask":"0","includeEmpty":true,"values":"-20","modulus":"integer","operation":"sum","focus":"0"},"-20"],
  ["core:superset-zeta",{"mode":"superset-zeta","bits":"1","mask":"0","includeEmpty":true,"values":"11 -13","modulus":"integer","operation":"sum","focus":"0"},"-2 -13"],
  ["core:superset-zeta",{"mode":"superset-zeta","bits":"3","mask":"0","includeEmpty":true,"values":"-16 -13 13 -16 -2 11 10 3","modulus":"998244353","operation":"sum","focus":"0"},"998244343 998244338 10 998244340 22 14 13 3"],
  ["core:superset-zeta",{"mode":"superset-zeta","bits":"2","mask":"0","includeEmpty":true,"values":"-12 -8 19 9223372036854775807","modulus":"integer","operation":"sum","focus":"0"},"EXC overflow_error"],
  ["core:superset-zeta",{"mode":"superset-zeta","bits":"1","mask":"0","includeEmpty":true,"values":"-9223372036854775808 -17","modulus":"integer","operation":"sum","focus":"0"},"EXC overflow_error"],
  ["ranked_zeta_transform",{"f":["714","99"],"mobius":"yes"},"714 714 / 0 99 | 714 0 / 0 99"],
  ["ranked_zeta_transform",{"f":["-537"],"mobius":"yes"},"-537 | -537"],
  ["ranked_zeta_transform",{"f":["-241","-4611686018427387904","498","-3037000500","-662","747","-731","-9223372036854775808"],"mobius":"yes"},"-241 -241 -241 -241 -241 -241 -241 -241 / 0 -4611686018427387904 498 -4611686018427387406 -662 -4611686018427388566 -164 -4611686018427388068 / 0 0 0 -3037000500 0 747 -731 -3037000484 / 0 0 0 0 0 0 0 -9223372036854775808 | -241 0 0 0 0 0 0 0 / 0 -4611686018427387904 498 0 -662 0 0 0 / 0 0 0 -3037000500 0 747 -731 0 / 0 0 0 0 0 0 0 -9223372036854775808"],
  ["ranked_zeta_transform",{"f":["-688"],"mobius":"no"},"-688"],
  ["ranked_zeta_transform",{"f":["147","15"],"mobius":"no"},"147 147 / 0 15"],
  ["ranked_zeta_transform",{"f":["-697","3037000500","912","517"],"mobius":"yes"},"-697 -697 -697 -697 / 0 3037000500 912 3037001412 / 0 0 0 517 | -697 0 0 0 / 0 3037000500 912 0 / 0 0 0 517"],
  ["ranked_zeta_transform",{"f":["322","-595","801","-679","621","-45","397","-544"],"mobius":"no"},"322 322 322 322 322 322 322 322 / 0 -595 801 206 621 26 1422 827 / 0 0 0 -679 0 -45 397 -327 / 0 0 0 0 0 0 0 -544"],
  ["ranked_zeta_transform",{"f":["752"],"mobius":"yes"},"752 | 752"],
  ["ranked_zeta_transform",{"f":["553","313"],"mobius":"no"},"553 553 / 0 313"],
  ["ranked_zeta_transform",{"f":["-777","432","-441","428"],"mobius":"no"},"-777 -777 -777 -777 / 0 432 -441 -9 / 0 0 0 428"],
  ["ranked_zeta_transform",{"f":["-4611686018427387904","-804","-514","-63","3037000500","4611686018427387904","594","963","9223372036854775807","398","266","9223372036854775807","3037000500","-9223372036854775808","-193","3037000500"],"mobius":"no"},"EXC overflow_error"],
  ["ranked_zeta_transform",{"f":["502","134","9","-9223372036854775808","-539"],"mobius":"no"},"EXC invalid_argument"],
  ["ranked_zeta_transform",{"f":["637","-709","-29","291","-796","559"],"mobius":"no"},"EXC invalid_argument"],
  ["ranked_zeta_transform",{"f":["389","400","-4611686018427387904","648","9223372036854775807","596","9","-468"],"mobius":"no"},"EXC overflow_error"],
  ["subset_convolution",{"a":["-758"],"b":["-826"]},"626108"],
  ["subset_convolution",{"a":["775","-165","-221","692","-841","-752","-74","-363","35","-753","-841","523","751","-896","230","-317"],"b":["-20","-806","645","287","634","975","-229","-721","-754","467","197","-913","263","-835","-472","17"]},"-15500 -621350 504295 280286 508170 1343901 -858554 -957240 -585050 473185 358704 -1173309 845109 -1546922 -595218 433805"],
  ["subset_convolution",{"a":["660","-650","-298","225","392","-951","141","-23","-835","546","-936","296","-457","689","651","654"],"b":["-864","-583","-216","110","-634","462","553","-215","-329","-456","652","-813","442","581","890","-249"]},"-570240 176820 114912 192334 -757128 1310148 347416 -595471 504300 -72049 1517426 -818359 1086990 -830512 332796 -3094321"],
  ["subset_convolution",{"a":["-179","-863"],"b":["887","425"]},"-158773 -841556"],
  ["subset_convolution",{"a":["-157","698","-203","-311"],"b":["-821","-381","211","656"]},"128897 -513241 133536 376960"],
  ["subset_convolution",{"a":["54","712"],"b":["-647","-819"]},"-34938 -504890"],
  ["subset_convolution",{"a":["997"],"b":["715"]},"712855"],
  ["subset_convolution",{"a":["594","-256","355","468","718","-178","623","29","-669","714","-465","-668","939","-700","-84","-710"],"b":["-426","-23","569","252","-527","128","326","-417","-267","716","-869","-408","-235","-143","-411","816"]},"-253044 95394 186756 -203509 -618906 270258 149703 -479379 126396 204879 -793542 642277 -378747 351525 -520806 1676211"],
  ["subset_convolution",{"a":["-603","506"],"b":["966","765"]},"-582498 27501"],
  ["subset_convolution",{"a":[],"b":[]},"EXC invalid_argument"],
  ["subset_convolution",{"a":["940","552","112","588"],"b":["-243","-449","767","602"]},"-228420 -556196 693764 796092"],
  ["subset_convolution",{"a":["-559","386","469","578"],"b":["-115","177"]},"EXC invalid_argument"],
  ["subset_convolution",{"a":["667","-780","-366","-573","947","-401","-209","150"],"b":["-83","-707","4611686018427387904","-702","894","990","-450","-48"]},"EXC overflow_error"],
  ["subset_convolution",{"a":["-830"],"b":["9223372036854775807"]},"EXC overflow_error"],
  ["fast_subset_convolution",{"a":["0","3","-4","0"],"b":["5","5","4","0"],"mod":"5"},"0 0 0 2"],
  ["fast_subset_convolution",{"a":["1","-1","1","-1","3","2","-3","4"],"b":["5","-5","-4","2","-3","-3","2","5"],"mod":"97"},"5 87 1 93 12 92 69 36"],
  ["fast_subset_convolution",{"a":["-1934518250","1239137839","-35773152","372591165","1361855748","-401485438","-1776899374","719185396"],"b":["1510913637","343937156","-997481908","-1467646067","-370730281","1560956585","-1891910650","-271365317"],"mod":"5"},"0 3 1 1 1 3 0 1"],
  ["fast_subset_convolution",{"a":["0"],"b":["2"],"mod":"2"},"0"],
  ["fast_subset_convolution",{"a":["822895655","211535491","-47167386","1940585848","-1397701574","851728897","-1995915613","1162274925"],"b":["-1859924664","-103425875","448995437","-1492050358","533977318","-48088415","-189336358","1871829068"],"mod":"97"},"46 49 79 13 18 69 71 63"],
  ["fast_subset_convolution",{"a":["-4","0","2","-4","5","5","-4","5"],"b":["-5","0","-5","5","2","3","5","2"],"mod":"97"},"20 0 10 0 64 60 76 62"],
  ["fast_subset_convolution",{"a":["200548668"],"b":["1973910645"],"mod":"5"},"0"],
  ["fast_subset_convolution",{"a":["-105193404","335290685","1823133904","-526255480"],"b":["569015152","-1106933134","-432392393","-1153160071"],"mod":"5"},"2 1 0 3"],
  ["fast_subset_convolution",{"a":["-2093589643","1129018489"],"b":["-1790684677","-267078010"],"mod":"2"},"1 1"],
  ["fast_subset_convolution",{"a":["-974045546","-1504034969","-680847300","972866378"],"b":["-1826102400","-2052779701","-704089299","-707650437"],"mod":"17"},"5 10 16 14"],
  ["fast_subset_convolution",{"a":["-4","4","-2","2","-1","2"],"b":["2","3","-2","-2","0","4"],"mod":"7"},"EXC invalid_argument"],
  ["fast_subset_convolution",{"a":["-4","-5","-4","5","0"],"b":["-2","-4","3","5"],"mod":"3"},"EXC invalid_argument"],
  ["intersection_convolution",{"f":["0","-2"],"g":["0","5"],"mod":"17"},"0 0 / 0 7"],
  ["intersection_convolution",{"f":["-1993821365"],"g":["2004500875"],"mod":"998244353"},"771763605"],
  ["intersection_convolution",{"f":["3","1"],"g":["-2","0"],"mod":"2"},"0 0 / 0 0"],
  ["intersection_convolution",{"f":["-1006818208","-1470450600"],"g":["618720560","294683635"],"mod":"17"},"9 2 / 0 1"],
  ["intersection_convolution",{"f":["-112745608","-1472964500","1141422064","204279787","400513379","1653859418","-586841706","-875440467"],"g":["-779252785","2121755925","-378709217","64330008","-1373197053","189835456","-682353820","-752427400"],"mod":"1"},"0 0 0 0 0 0 0 0 / 0 0 0 0 0 0 0 0 / 0 0 0 0 0 0 0 0 / 0 0 0 0 0 0 0 0"],
  ["intersection_convolution",{"f":["-2","-1","-2","1","1","4","4","-3","-4","-1","4","4","-4","-4","5","-4"],"g":["1","-5","-5","-2","-3","1","3","1","3","1","-4","4","-4","2","2","-4"],"mod":"5"},"3 4 3 0 2 0 4 0 0 4 1 4 4 3 3 0 / 0 0 0 1 2 3 0 1 3 2 1 3 2 0 3 3 / 0 0 0 3 0 4 2 3 0 4 4 1 1 1 3 1 / 0 0 0 0 0 0 0 2 0 0 0 1 0 2 0 1 / 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1"],
  ["intersection_convolution",{"f":["5","-1"],"g":["1","-4"],"mod":"17"},"5 13 / 0 4"],
  ["intersection_convolution",{"f":["0","4","5","-3"],"g":["-3","2","-5","5"],"mod":"7"},"0 2 6 6 / 0 1 3 5 / 0 0 0 6"],
  ["intersection_convolution",{"f":["0","4","4","5"],"g":["1","4","4","4"],"mod":"3"},"0 1 1 1 / 0 1 1 0 / 0 0 0 2"],
  ["intersection_convolution",{"f":["475857575","1026975939","-169334188","-453979483"],"g":["707654423","497827632","-754159435","-28477128"],"mod":"5"},"0 2 1 0 / 0 3 0 1 / 0 0 0 4"],
  ["intersection_convolution",{"f":["5","2","2"],"g":["0","2","0"],"mod":"17"},"EXC invalid_argument"],
  ["intersection_convolution",{"f":["-26170112","-1849457176","-827842633"],"g":["1720056344","-518256229","1707878412"],"mod":"5"},"EXC invalid_argument"],
  ["online_subset_convolution",{"bits":"4","a":["-4","0","0","-2","1","-5","0","3","4","-5","-4","-3"],"b":["1","0","-5","-5","1","1","-3","-3","5","-3","1","2"],"mod":"998244353"},"998244349 0 20 18 998244350 998244344 7 33 998244337 7 998244325 998244337"],
  ["online_subset_convolution",{"bits":"0","a":["-111683888"],"b":["1916761558"],"mod":"998244353"},"59955430"],
  ["online_subset_convolution",{"bits":"3","a":["-5","-3","-5","5","-1"],"b":["-2","2","4","-3","-5"],"mod":"7"},"3 3 4 4 6"],
  ["online_subset_convolution",{"bits":"30","a":["3","0","2","1","5","-5","-1","-5"],"b":["-5","-1","-5","1","1","0","-2","5"],"mod":"5"},"EXC length_error"],
  ["online_subset_convolution",{"bits":"1","a":["1203512742"],"b":["-1575993246"],"mod":"998244353"},"831559103"],
  ["online_subset_convolution",{"bits":"0","a":[],"b":[],"mod":"97"},""],
  ["online_subset_convolution",{"bits":"3","a":["670310818","-607225854"],"b":["-1929363771","-775164279"],"mod":"2"},"0 0"],
  ["online_subset_convolution",{"bits":"0","a":["-5","-4"],"b":["-5","0"],"mod":"2"},"EXC length_error"],
  ["online_subset_convolution",{"bits":"0","a":["5"],"b":["2"],"mod":"17"},"10"],
  ["online_subset_convolution",{"bits":"3","a":["-1026357174","-661557945","1376734395","-929161321","1727790593"],"b":["1045020956","-886421751","-89670804","-1266299735","-1358565887"],"mod":"998244353"},"955876545 198852631 768438766 96038856 46144535"],
  ["online_subset_convolution",{"bits":"2","a":["0","0","-2"],"b":["-2","-1","-3"],"mod":"998244353"},"0 0 4"],
  ["online_subset_convolution",{"bits":"2","a":["32751182","-1317359821"],"b":["1996706525","-1236323759"],"mod":"3"},"1 0"],
  ["set_power_series",{"f":["0","1918640514","1004997684","-1772781180","-355531658","1114745750","-1755245833","314762600","-2086680129","799197579","-1528198526","578931614","1706723975","-1448333646","-1556272785","-1006516601"],"operation":"exp","mod":"17"},"1 12 14 0 1 2 16 4 1 0 15 11 0 15 4 3"],
  ["set_power_series",{"f":["0","52293059","1779941553","-767762543"],"operation":"exp","mod":"998244353"},"1 52293059 781697200 423018420"],
  ["set_power_series",{"f":["-562620612","-1366693900","-593840337","-980086768"],"operation":"log","mod":"5"},"EXC domain_error"],
  ["set_power_series",{"f":["1"],"operation":"exp","mod":"2"},"EXC domain_error"],
  ["set_power_series",{"f":["0"],"operation":"exp","mod":"97"},"1"],
  ["set_power_series",{"f":["-2","0","-2"],"operation":"log","mod":"3"},"EXC invalid_argument"],
  ["set_power_series",{"f":["4","-4"],"operation":"inv","mod":"97"},"73 73"],
  ["set_power_series",{"f":["2"],"operation":"inv","mod":"17"},"9"],
  ["set_power_series",{"f":["-16","-1","5","0"],"operation":"log","mod":"17"},"0 16 5 5"],
  ["set_power_series",{"f":["1","4","2","-1"],"operation":"log","mod":"998244353"},"0 4 2 998244344"],
  ["set_power_series",{"f":["-4","-3","-5","-3","3","0"],"operation":"inv","mod":"998244353"},"EXC invalid_argument"],
  ["set_power_series",{"f":["0","-5"],"operation":"exp","mod":"998244353"},"1 998244348"],
  ["set_power_series",{"f":["2","4"],"operation":"inv","mod":"5"},"3 4"],
  ["set_power_series",{"f":["-2","0","3","-2","5","4","2","0","-1","-4","1","-2","3","-2","5","0"],"operation":"inv","mod":"998244353"},"499122176 0 748683264 499122177 249561087 998244352 249561084 499122176 748683265 1 499122177 3 499122177 499122183 623902722 249561118"],
  ["sps_composition",{"outer":["2","4"],"inner":["1","5","0","-2"],"mod":"3"},"0 2 0 1"],
  ["sps_composition",{"outer":["-4"],"inner":["-2","-3","-4","3","-2","4","-4","1","-5","-2","4","-3","-5","-4","2","-4"],"mod":"5"},"1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["sps_composition",{"outer":["-486438331","-1687589055","1722536993","-1713832714","1317127541"],"inner":["-1278422494","412097062","1632005708","1030814059"],"mod":"17"},"0 4 14 13"],
  ["sps_composition",{"outer":["2","-3","-2","-4"],"inner":["-2"],"mod":"3"},"2"],
  ["sps_composition",{"outer":[],"inner":["-439226102","-1511849294","1931046248","-2009840526","401785295","-1230797974","521331117","667101182","615271008","300666512","1863248652","-8309413","-60473330","-654725700","1150122107","-1681417478"],"mod":"5"},"0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["sps_composition",{"outer":["501335235","-1975043681","-1008645243","-1196816531"],"inner":["-256576882","-1303512452","-1387945123","1021818506"],"mod":"97"},"9 14 15 0"],
  ["sps_composition",{"outer":["5","-3","2","-3","0","2"],"inner":["-1","4","-1","-1","-3","0","-3","1"],"mod":"3"},"2 0 0 0 0 0 0 0"],
  ["sps_composition",{"outer":["3","0","-3","-3","2","4"],"inner":["-5"],"mod":"97"},"14"],
  ["sps_composition",{"outer":["-3","-4","1","-5","1"],"inner":["-5","0","0","1","-5"],"mod":"5"},"EXC invalid_argument"],
  ["sps_composition",{"outer":["-1","-4"],"inner":["-4","5","0","1","-5","4","-5","-5"],"mod":"97"},"15 77 0 93 20 81 20 20"],
  ["sps_composition",{"outer":["-5","2","1","-2","4","0","2"],"inner":["-1"],"mod":"5"},"2"],
  ["sps_composition",{"outer":["-2","3","-4","5","-4","-4","5","5"],"inner":["-4","-4","3","-4","-3"],"mod":"998244353"},"EXC invalid_argument"],
  ["set_partition",{"weights":["5","1","5","0","4"],"api":"by_blocks","mod":"17"},"EXC invalid_argument"],
  ["set_partition",{"weights":["-4","-2"],"api":"sum","mod":"17"},"1 15"],
  ["set_partition",{"weights":["-2"],"api":"by_blocks","mod":"2"},"1"],
  ["set_partition",{"weights":["1","-4","-1","3"],"api":"sum","mod":"5"},"1 1 4 2"],
  ["set_partition",{"weights":["-1587955530","1604387249"],"api":"by_blocks","mod":"5"},"1 0 / 0 4"],
  ["set_partition",{"weights":["-2","-5","-4"],"api":"sum","mod":"2"},"EXC invalid_argument"],
  ["set_partition",{"weights":["1756723823"],"api":"sum","mod":"7"},"1"],
  ["set_partition",{"weights":["5","-1","2","0","-3","1","2","4"],"api":"by_blocks","mod":"97"},"1 0 0 0 0 0 0 0 / 0 96 2 0 94 1 2 4 / 0 0 0 95 0 3 91 0 / 0 0 0 0 0 0 0 6"],
  ["set_partition",{"weights":["2"],"api":"sum","mod":"5"},"1"],
  ["set_partition",{"weights":["-1"],"api":"sum","mod":"7"},"1"],
  ["set_partition",{"weights":["-2","-3","3","2"],"api":"by_blocks","mod":"3"},"1 0 0 0 / 0 0 0 2 / 0 0 0 0"],
  ["set_partition",{"weights":["2","-4","5","-4","-1","4","4","5","2","-1","-2","-2","-2","2","-2","-3"],"api":"sum","mod":"2"},"1 0 1 0 1 0 1 1 0 1 0 1 0 1 0 0"],
  ["sps_power_projection",{"weights":["-3"],"f":["2"],"count":"5","mod":"2"},"1 0 0 0 0"],
  ["sps_power_projection",{"weights":["1","2","-2","1","-2","5","-1","4"],"f":["5","-3"],"count":"0","mod":"5"},"EXC invalid_argument"],
  ["sps_power_projection",{"weights":["124424349","-95281663"],"f":["-1948877880","-783537537"],"count":"3","mod":"998244353"},"124424349 661970280 628583816"],
  ["sps_power_projection",{"weights":["-699891854","-312187007","1393745451","304656960"],"f":["-2004943248","-1583210328","1398103059","-499708040"],"count":"9","mod":"5"},"1 2 4 3 1 2 4 3 1"],
  ["sps_power_projection",{"weights":["-2077371882","-209262335"],"f":["-92974062"],"count":"8","mod":"3"},"EXC invalid_argument"],
  ["sps_power_projection",{"weights":["-4"],"f":["-1"],"count":"1","mod":"5"},"1"],
  ["sps_power_projection",{"weights":["1202306541","1922619655","1588721339","1824143240"],"f":["1663514381","1024731182","-1171296026","-766999265"],"count":"1","mod":"3"},"0"],
  ["sps_power_projection",{"weights":["-1","-5","-2","-5","-4","-5","2","1"],"f":["5","-4","-5","-1","0","5","-5","2"],"count":"2","mod":"998244353"},"998244352 998244350"],
  ["sps_power_projection",{"weights":["813736106","-1239159072","-1274631937","1111373331"],"f":["460773837","-911973206","-484867982","-1310009639"],"count":"0","mod":"7"},""],
  ["sps_power_projection",{"weights":["2","-3","-1","-5","2","-1","5","5","-1","1","-2","-4","-2","5","4","-1"],"f":["-4","4","0","0","-3","5","4","1","0","-5","-1","1","-2","1","-2","5"],"count":"3","mod":"998244353"},"2 998244336 486"],
  ["sps_power_projection",{"weights":["1971634539","1486577759","-1500800777","1732187549"],"f":["874142779","-1942667947","1483135962","-525414188"],"count":"9","mod":"998244353"},"973390186 430025406 320141615 321662308 311976293 408416095 273674304 891711662 605514692"],
  ["sps_power_projection",{"weights":["4","5","5","2","-2","4","-1","0","1","3","-5","5","-1","2","2","5"],"f":["2","-5","-5","-1","-1","2","0","2","-1","0","0","5","4","-5","3","0"],"count":"7","mod":"97"},"4 79 46 14 10 35 15"],
];
for (const [id, input, want] of CPP) assert.equal(raw(id, input), want, `${id} ${JSON.stringify(input)}`);
assert.equal(new Set(CPP.map(([id]) => id.replace(/^core:/, ""))).size, 16);

// ページの例の C++ の出力（作業中にドライバで求めた。形は CPP と同じ）
const EXAMPLE_CPP = {
  "submask": ["10 8 2 0","10 8 2","0","7 6 5 4 3 2 1 0","9223372036854775809 9223372036854775808 1 0"],
  "supermask": ["2 3 6 7 10 11 14 15","7","0","18446744073709551612 18446744073709551613 18446744073709551614 18446744073709551615"],
  "sos": ["3 4 7 10","3 3 4 4","5 3 5 1 5 2 5 1","1 3 5 15"],
  "subset-zeta": ["1 3 4 10","1 3 4 10 6 14 16 36","-1 1 -4 2 -6 2 -16 4","5 0 2 8","7"],
  "subset-mobius": ["1 2 3 4","1 2 3 4 5 6 7 8","5 998244349 998244350 5"],
  "superset-zeta": ["10 6 7 4","36 20 22 12 26 14 15 8","0 0 0 0"],
  "superset-mobius": ["1 2 3 4","1 2 3 4 5 6 7 8"],
  "ranked_zeta_transform": ["1 1 1 1 / 0 2 3 5 / 0 0 0 4 | 1 0 0 0 / 0 2 3 0 / 0 0 0 4","1 1 1 1 1 1 1 1 / 0 2 3 5 5 7 8 10 / 0 0 0 4 0 6 7 17 / 0 0 0 0 0 0 0 8 | 1 0 0 0 0 0 0 0 / 0 2 3 0 5 0 0 0 / 0 0 0 4 0 6 7 0 / 0 0 0 0 0 0 0 8","3 3 3 3 3 3 3 3 / 0 -1 4 3 5 4 9 8 / 0 0 0 -1 0 -9 2 -8 / 0 0 0 0 0 0 0 -6","5 | 5"],
  "subset_convolution": ["5 16 22 60","1 3 4 10 6 14 16 36","2 3 1 9 -2 -9 6 -8","1000000000000000000 2000000000000000000"],
  "fast_subset_convolution": ["1 3 4 10","8 23 30 70 44 94 3 10","5 3 2 1","1 0 0 0 0 0 0 0"],
  "intersection_convolution": ["1 3 4 10 / 0 2 3 13 / 0 0 0 4","1 2 5 8 8 12 30 40 / 0 0 6 8 15 18 67 80 / 0 0 0 0 0 0 28 32 / 0 0 0 0 0 0 0 0","3 5 4 2 / 0 4 9 3 / 0 0 0 6"],
  "online_subset_convolution": ["1 3 4 10","2 5 6 14 11 23 18 61","1 3 5 14 10","8"],
  "set_power_series": ["1 2 3 11","1 1 1 2 1 2 2 5","0 2 3 5","49 24 72 24 24 96 47 66"],
  "sps_composition": ["1 2 2 2","15 17 51 59 17 14 76 77","0 1 1 3","0 0 0 0"],
  "set_partition": ["1 0 0 0 0 0 0 0 / 0 1 1 1 1 1 1 1 / 0 0 0 1 0 1 1 3 / 0 0 0 0 0 0 0 1","1 1 1 2 1 2 2 5","1 0 0 0 0 0 0 0 / 0 1 1 2 1 2 2 3 / 0 0 0 1 0 1 1 6 / 0 0 0 0 0 0 0 1","1 0 0 0 / 0 5 7 3 / 0 0 0 11"],
  "sps_power_projection": ["1 9 12 0 0","1 12 78 89 81 40",""],
};

// ---- ページ（app.js）を偽の Viewer で読み込み、例がすべて C++ と同じ値になることを確かめる -----------------------
global.SetFunctionModel = CM;
global.NTModular = require("../../visualizations/number_theory_basic/modular_model.js");
global.SetFunctionVariants = VM;
global.Figures = {};
let page;
global.Viewer = {start: p => { page = p; }};
require(DIR + "app.js");
const copy = x => JSON.parse(JSON.stringify(x));
const E = s => (s === "（空）" ? "" : s);
let EXAMPLE_COUNT = 0;
for (const mode of page.modes) {
  const want = EXAMPLE_CPP[mode.id];
  assert.ok(want && want.length === mode.examples.length, `${mode.id}: EXAMPLE_CPP`);
  mode.examples.forEach((ex, k) => {
    const out = mode.run(copy(ex.input)), r = out.result, cpp = want[k];
    checkSteps(mode.id, out);
    if (mode.id === "ranked_zeta_transform") {
      assert.equal(VM.run(mode.id, copy(ex.input)).raw, cpp, `${mode.id} #${k}`);
      assert.equal(r.table, cpp.split(" | ")[0], `${mode.id} #${k}`);
    } else if (r.sets !== undefined) assert.equal(E(r.sets), cpp, `${mode.id} #${k}`);
    else assert.equal(E(r.values !== undefined ? r.values : r.table), cpp, `${mode.id} #${k}`);
    EXAMPLE_COUNT++;
  });
  // 最初の例は解説の使用例と同じ呼び出し
  assert.match(mode.examples[0].name, /^C\+\+ の使用例/, `${mode.id}: first example`);
  for (const key of Object.keys(mode.run(copy(mode.examples[0].input)).result)) assert.ok(mode.resultLabels[key], `${mode.id}: label for ${key}`);
}
assert.equal(page.modes.length, 16);
assert.deepEqual([...new Set(page.modes.map(m => m.menuGroup))], ["部分集合・上位集合の列挙", "ゼータ・メビウス変換", "部分集合畳み込み", "集合冪級数（SPS）"]);

// ---- 素朴な別実装と乱択で比べる ------------------------------------------------------------------------
const B = BigInt, md = (x, p) => (p ? ((x % p) + p) % p : x);
const pop = s => { let c = 0; for (; s; s &= s - 1) ++c; return c; };
const ints = (n, lo = -9, hi = 9) => range(n).map(() => S(lo + random(hi - lo + 1)));
// 交わらない部分集合の畳み込み（定義どおり）。p = 0n なら整数のまま
function conv(a, b, p) {
  return a.map((_, s) => { let v = 0n; for (let t = s; ; t = (t - 1) & s) { v += a[t] * b[s ^ t]; if (!t) break; } return md(v, p); });
}
const unit = (n, p) => range(n).map(s => md(s ? 0n : 1n, p));
const PRIMES = ["2", "3", "5", "7", "17", "97", "998244353"], ANY = [...PRIMES, "12", "1"];
let brute = 0;
for (let trial = 0; trial < 60; ++trial) {
  const bits = random(5), n = 1 << bits;
  // Ranked Zeta：z[r][S] = Σ_{T ⊆ S, |T| = r} f[T]、戻すと元の f
  {
    const f = ints(n, -1000, 1000), out = check("ranked_zeta_transform", {f, mobius: "yes"}).raw.split(" | ");
    const want = range(bits + 1).map(r => range(n).map(s => { let v = 0n; for (let t = s; ; t = (t - 1) & s) { if (pop(t) === r) v += B(f[t]); if (!t) break; } return v; }).join(" ")).join(" / ");
    assert.equal(out[0], want, "ranked zeta");
    const back = out[1].split(" / ").map(row => row.split(" "));
    assert.deepEqual(range(n).map(s => back[pop(s)][s]), f.map(x => S(B(x))), "ranked mobius restores f");
    brute += 2;
  }
  // 部分集合畳み込み（long long・素数 mod）
  {
    const a = ints(n, -1000, 1000), b = ints(n, -1000, 1000);
    assert.equal(check("subset_convolution", {a, b}).raw, conv(a.map(B), b.map(B), 0n).join(" "), "subset convolution");
    const mod = pick(PRIMES), p = B(mod);
    assert.equal(check("fast_subset_convolution", {a, b, mod}).raw, conv(a.map(x => md(B(x), p)), b.map(x => md(B(x), p)), p).join(" "), "subset convolution mod");
    brute += 2;
  }
  // 交差の大きさ別：A ∪ B = S、|A ∩ B| = k の組をすべて数える
  {
    const mod = pick(ANY), p = B(mod), f = ints(n), g = ints(n), want = range(bits + 1).map(() => Array(n).fill(0n));
    for (let A = 0; A < n; ++A) for (let C = 0; C < n; ++C) want[pop(A & C)][A | C] += B(f[A]) * B(g[C]);
    assert.equal(check("intersection_convolution", {f, g, mod}).raw, want.map(row => row.map(v => md(v, p)).join(" ")).join(" / "), "intersection");
    brute++;
  }
  // オンライン：返す値は、そこまでの値の部分集合畳み込み
  {
    const mod = pick(PRIMES), p = B(mod), k = random(n) + 1, a = ints(k), b = ints(k);
    const full = conv(range(n).map(i => (i < k ? md(B(a[i]), p) : 0n)), range(n).map(i => (i < k ? md(B(b[i]), p) : 0n)), p);
    assert.equal(check("online_subset_convolution", {bits: S(bits), a, b, mod}).raw, full.slice(0, k).join(" "), "online");
    brute++;
  }
  // SPS：inv は f·g = 1。exp・log は、どの要素 i についても「i を含む側 = i を含む側の f × i を含まない側」の式
  {
    const mod = pick(PRIMES), p = B(mod), f = ints(n).map(x => md(B(x), p));
    const side = (g, i, has) => range(n >> 1).map(r => { const lowMask = (1 << i) - 1, s = ((r & ~lowMask) << 1) | (r & lowMask); return g[has ? s | (1 << i) : s]; });
    const g0 = f.slice(); if (!g0[0]) g0[0] = 1n;
    const inv = check("set_power_series", {f: g0.map(S), operation: "inv", mod}).raw.split(" ").map(B);
    assert.deepEqual(conv(g0, inv, p), unit(n, p), "sps inv");
    const e0 = f.slice(); e0[0] = 0n;
    const exp = check("set_power_series", {f: e0.map(S), operation: "exp", mod}).raw.split(" ").map(B);
    assert.equal(exp[0], md(1n, p), "exp constant");
    for (let i = 0; i < bits; ++i) assert.deepEqual(side(exp, i, true), conv(side(e0, i, true), side(exp, i, false), p), `sps exp along ${i}`);
    const l0 = f.slice(); l0[0] = 1n;
    const log = check("set_power_series", {f: l0.map(S), operation: "log", mod}).raw.split(" ").map(B);
    assert.equal(log[0], 0n, "log constant");
    for (let i = 0; i < bits; ++i) assert.deepEqual(conv(side(l0, i, false), side(log, i, true), p), side(l0, i, true), `sps log along ${i}`);
    brute += 3;
  }
  // 合成：Σ outer[k]·inner^k（冪を定義どおりに掛ける）。Power Projection：Σ weights·f^k
  {
    const mod = pick(PRIMES), p = B(mod), outer = ints(random(7)), inner = ints(n), x = inner.map(v => md(B(v), p));
    let term = unit(n, p), want = Array(n).fill(0n);
    for (const c of outer) { want = want.map((v, s) => md(v + B(c) * term[s], p)); term = conv(term, x, p); }
    assert.equal(check("sps_composition", {outer, inner, mod}).raw, want.join(" "), "sps compose");
    const weights = ints(n), count = random(9), w = weights.map(v => md(B(v), p));
    term = unit(n, p);
    const moments = range(count).map(() => { const v = md(w.reduce((sum, wi, s) => sum + wi * term[s], 0n), p); term = conv(term, x, p); return v; });
    assert.equal(check("sps_power_projection", {weights, f: inner, count: S(count), mod}).raw, moments.join(" "), "sps projection");
    brute += 2;
  }
  // 集合分割：分割を全列挙して、ブロック数ごとに重みの積を足す
  {
    const mod = pick(ANY), p = B(mod), weights = ints(n), want = range(bits + 1).map(() => Array(n).fill(0n));
    const walk = (mask, rest, k, prod) => {
      if (!rest) { want[k][mask] += prod; return; }
      const low = rest & -rest, others = rest ^ low;
      for (let sub = others; ; sub = (sub - 1) & others) { walk(mask, others ^ sub, k + 1, prod * B(weights[sub | low])); if (!sub) break; }
    };
    for (let mask = 0; mask < n; ++mask) walk(mask, mask, 0, 1n);
    const table = want.map((row, k) => row.map((v, s) => (k === 0 && s === 0 ? S(v) : S(md(v, p)))).join(" ")).join(" / ");
    assert.equal(check("set_partition", {api: "by_blocks", weights, mod}).raw, table, "set partition by blocks");
    if (PRIMES.includes(mod)) {
      assert.equal(check("set_partition", {api: "sum", weights, mod}).raw, range(n).map(s => md(want.reduce((t, row) => t + row[s], 0n), p)).join(" "), "set partition sum");
      brute++;
    }
    brute++;
  }
}

// ---- 旧ページ（b_16_20・polynomial_extensions）のブラウザテストが変えていた入力 ----------------------------------------
assert.equal(check("set_power_series", {f: ["0", "2", "3", "5"], operation: "exp", mod: "17"}).raw, "1 2 3 11");
assert.equal(check("online_subset_convolution", {bits: "2", a: ["2", "2", "3", "4"], b: ["1", "1", "1", "1"], mod: "998244353"}).raw, "2 4 5 11");
assert.equal(check("intersection_convolution", {f: ["1", "2", "3", "4"], g: ["2", "1", "1", "1"], mod: "998244353"}).raw, "2 5 7 14 / 0 2 3 13 / 0 0 0 4");
assert.equal(check("sps_power_projection", {weights: ["1", "1", "1", "1"], f: ["0", "2", "3", "4"], count: "4", mod: "998244353"}).raw, "1 9 12 0");

// ---- 入力の誤り（図の上限・C++ の例外・選択肢）------------------------------------------------------
const R = n => Array(n).fill("1");
const ERRORS = [
  ["ranked_zeta_transform", {f: R(3), mobius: "yes"}, /invalid_argument/],
  ["ranked_zeta_transform", {f: [], mobius: "yes"}, /invalid_argument/],
  ["ranked_zeta_transform", {f: R(32), mobius: "yes"}, /16 項/],
  ["ranked_zeta_transform", {f: ["0", "9223372036854775807", "1", "0"], mobius: "no"}, /overflow_error/],
  ["ranked_zeta_transform", {f: ["9223372036854775808"], mobius: "no"}, /long long/],
  ["ranked_zeta_transform", {f: R(2), mobius: "maybe"}, /yes \/ no/],
  ["subset_convolution", {a: R(2), b: R(4)}, /invalid_argument/],
  ["subset_convolution", {a: ["3037000500", "0"], b: ["3037000500", "0"]}, /overflow_error/],
  ["fast_subset_convolution", {a: R(4), b: R(4), mod: "12"}, /static_assert/],
  ["fast_subset_convolution", {a: R(4), b: R(4), mod: "11"}, /から選んで/],
  ["fast_subset_convolution", {a: ["2147483648"], b: ["1"], mod: "17"}, /int/],
  ["intersection_convolution", {f: R(4), g: R(2), mod: "12"}, /invalid_argument/],
  ["intersection_convolution", {f: R(6), g: R(6), mod: "1"}, /invalid_argument/],
  ["online_subset_convolution", {bits: "25", a: R(1), b: R(1), mod: "17"}, /length_error/],
  ["online_subset_convolution", {bits: "1", a: R(3), b: R(3), mod: "17"}, /length_error/],
  ["online_subset_convolution", {bits: "2", a: R(2), b: R(3), mod: "17"}, /同じ個数/],
  ["online_subset_convolution", {bits: "4", a: R(18), b: R(18), mod: "17"}, /17 個/],
  ["online_subset_convolution", {bits: "65", a: R(1), b: R(1), mod: "17"}, /bits/],
  ["set_power_series", {f: ["0", "1"], operation: "inv", mod: "17"}, /domain_error/],
  ["set_power_series", {f: ["1", "1"], operation: "exp", mod: "17"}, /domain_error/],
  ["set_power_series", {f: ["2", "1"], operation: "log", mod: "17"}, /domain_error/],
  ["set_power_series", {f: ["0", "1"], operation: "log", mod: "17"}, /domain_error/],
  ["set_power_series", {f: R(3), operation: "exp", mod: "17"}, /invalid_argument/],
  ["set_power_series", {f: R(2), operation: "sqrt", mod: "17"}, /inv \/ exp \/ log/],
  ["sps_composition", {outer: R(2), inner: R(3), mod: "17"}, /invalid_argument/],
  ["sps_composition", {outer: R(9), inner: R(2), mod: "17"}, /8 項/],
  ["set_partition", {api: "sum", weights: R(4), mod: "12"}, /static_assert/],
  ["set_partition", {api: "by_blocks", weights: R(5), mod: "12"}, /invalid_argument/],
  ["set_partition", {api: "count", weights: R(4), mod: "17"}, /by_blocks \/ sum/],
  ["sps_power_projection", {weights: R(2), f: R(4), count: "3", mod: "17"}, /invalid_argument/],
  ["sps_power_projection", {weights: R(3), f: R(3), count: "3", mod: "17"}, /invalid_argument/],
  ["sps_power_projection", {weights: R(2), f: R(2), count: "33", mod: "17"}, /count/],
];
for (const [id, input, pattern] of ERRORS) assert.throws(() => VM.run(id, input), pattern, `${id} ${JSON.stringify(input)}`);
assert.throws(() => VM.run("unknown_mode", {}), /未対応の図解/);
assert.equal(new Set(ERRORS.map(([id]) => id)).size, 9);
// 基本の 7 件のページ側の検査（長さが 2 冪でない係数列は C++ と同じ invalid_argument）
for (const id of ["sos", "subset-zeta", "subset-mobius", "superset-zeta", "superset-mobius"]) {
  const mode = page.modes.find(m => m.id === id), input = copy(mode.examples[0].input);
  assert.throws(() => mode.run({...input, values: R(3)}), /invalid_argument/, id);
  assert.throws(() => mode.run({...input, values: []}), /invalid_argument/, id);
  assert.throws(() => mode.run({...input, values: R(32)}), /16 項/, id);
}
assert.throws(() => page.modes.find(m => m.id === "supermask").run({mask: "8", bits: 3}), /invalid_argument/);
assert.throws(() => page.modes.find(m => m.id === "supermask").run({mask: "0", bits: 65}), /invalid_argument/);

// ---- 手順の記録はそれぞれ別の値（後の手順を作るときに前の手順を書き換えない）-------------------------
function objects(x, out = new Set()) { if (x && typeof x === "object" && !out.has(x)) { out.add(x); for (const v2 of Object.values(x)) objects(v2, out); } return out; }
for (const mode of page.modes) {
  const input = copy(mode.examples[0].input), out = mode.run(input), first = JSON.stringify(out.steps);
  for (let i = 1; i < out.steps.length; i++) { const a = objects(out.steps[i - 1]); for (const o of objects(out.steps[i])) assert.ok(!a.has(o), `${mode.id}: step ${i} shares an object with step ${i - 1}`); }
  assert.equal(JSON.stringify(mode.run(input).steps), first, `${mode.id}: running twice gives the same steps`);
}

console.log(`set_function variants model: ${CPP.length} C++ fixtures, ${EXAMPLE_COUNT} examples, ${brute} brute-force checks, ${runs} runs, ${steps} steps; ok`);
