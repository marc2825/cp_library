"use strict";
// 線形漸化式・母関数（linear_recurrence）の新しいページの 14 件を確かめる。
// ・model.js の 4 件と variants_model.js の 10 件の出力を、作業中に C++（linear_recurrence/*.hpp）で出した値（下の CPP）と比べる。
//   作業中は同じ比較を乱択入力で 10 種類 × 1,000 件ほど（例外を全種類含む）行い、すべて一致した。
// ・ページの例がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP）。
// ・素朴な別実装（逐次の延長・定義どおりの積と和・全探索の最短漸化式・掃き出しの階数など）や満たすべき式と乱択で比べる。
// ・旧ページ（polynomial_extensions）のブラウザテストが変えていた入力、入力の誤り、手順の独立性を確かめる。
// model.js の 4 件の素朴な別実装との比較は linear_recurrence_model_test.js にある。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/linear_recurrence/";
const CM = require(DIR + "model.js"), VM = require(DIR + "variants_model.js");
let seed = 20261207;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const between = (lo, hi) => lo + random(hi - lo + 1);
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
      if (panel.strip) {
        for (const key of ["labels", "states"]) if (panel[key]) assert.equal(panel[key].length, panel.strip.length, `${id}: strip ${key} (${panel.title})`);
        for (const i of hot) assert.ok(i >= 0 && i < panel.strip.length, `${id}: strip hot ${i} (${panel.title})`);
        for (const v of panel.strip) assert.equal(typeof v, "string", `${id}: strip value (${panel.title})`);
      } else if (panel.grid) {
        for (const row of panel.grid) assert.equal(row.length, panel.grid[0].length, `${id}: grid row width (${panel.title})`);
        if (panel.colLabels) assert.equal(panel.colLabels.length, panel.grid[0].length, `${id}: grid column labels (${panel.title})`);
        if (panel.rowLabels) assert.equal(panel.rowLabels.length, panel.grid.length, `${id}: grid row labels (${panel.title})`);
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
function coreRaw(mode, input) {
  const o = CM.run({...input, mode});
  if (mode === "berlekamp") return `${o.result.join(" ")} | ${o.target}`;
  if (mode === "matrix" && input.source === "custom") return o.result.join(" ");
  if (mode === "kitamasa" && o.weights) return `${o.result[0]} | ${o.weights.join(" ")}`;
  return String(o.result[0]);
}
function raw(id, input) {
  try { return id.startsWith("core:") ? coreRaw(id.slice(5), input) : check(id, input).raw; } catch (e) { return caught(e); }
}

// ---- C++ の出力（作業中の乱択比較から、種類ごとに例外の種類と値の長さを散らして選んだもの）-----------------------------
// "core:種類" は model.js の 4 件（入力の形は model.js の run と同じ）。kitamasa は「a[n] | kitamasa_coefficients」、
// berlekamp は「berlekamp_massey | linear_recurrence_from_prefix」。variants の rational_generating_function は
// 「numerator | denominator | 結果」、holonomic の推定は「p[0] / p[1] / …」か "none"
const CPP = [
  ["infer_nth",{"samples":[],"n":"0","mod":"7"}," | 0"],
  ["p_recursive",{"initial":["0","-387607319"],"p":[[1,-1],[6],[-1,-2147483648,0]],"count":16,"mod":"998244353"},"0 610637034 669089145 272733114 408156759 230854663 335154320 313281090 373155606 617667070 157626037 556143307 310527073 600304333 814288746 912797106"],
  ["egf",{"operation":"to_ordinary","a":["0","152","2147483647"],"b":["-22"],"n":6,"mod":"97"},"0 55 81"],
  ["coefficient_extraction",{"operation":"product","factors":[[-1,3,-744844587,0,704,-1],[0,712588061,1],[399,2147483647,2147483647,950,395,-302389821],[2147483647,-2147483648,557417576,-1,-1],[1,-1,2147483647,-777874248,1,355231526],[-794474680,1,-1,662,-1,-2147483648]],"degree":12,"mod":"998244353"},"117437036"],
  ["rational_generating_function",{"operation":"coefficient","p":["-2147483648","2147483647","1"],"q":["2"],"index":"45","count":0,"p2":["-2147483648","-2","-1","-1"],"q2":["-1","2147483647","-1","2147483647"],"mod":"97"},"64 81 49 | 1 | 0"],
  ["polynomial_geometric_sum",{"polynomial":["-2147483648","2147483647"],"ratio":"-2147483648","count":"1","mod":"998244353"},"847249411"],
  ["holonomic",{"operation":"infer","samples":["0","65","94","25","18","55","14","23","68","4","35","65"],"order":1,"degree":0,"mod":"97"},"none"],
  ["reeds_sloane",{"samples":[],"modulus":"1"},""],
  ["labelled",{"operation":"sequence","f":["0","867","0","425"],"n":1,"mod":"998244353"},"1"],
  ["recurrence_slice",{"initial":["0","2147483647","-1","655"],"coefficients":["-53","0","510","-40"],"start":"18446744073709551605","count":11,"mod":"97"},"22 8 61 44 92 15 96 11 89 90 7"],
  ["infer_nth",{"samples":["2147483647","1","388","0","2","-3","-2","-1","-3","1","0","-2147483648","2147483647"],"n":"5","mod":"3"},"0 0 1 2 1 1 1 | 0"],
  ["p_recursive",{"initial":[],"p":[[-1,1],[-1],[1,804,1],[-1,164,1]],"count":5,"mod":"97"},"EXC invalid_argument"],
  ["egf",{"operation":"log","a":["1","2147483647","0"],"b":["895"],"n":11,"mod":"998244353"},"0 150994941 568099082 426339788 154986306 795980994 126577490 648441404 328433558 654592917 546405249"],
  ["coefficient_extraction",{"operation":"coefficients","p":[],"q":["1","-2147483648","1","1"],"n":5,"mod":"998244353"},"0 0 0 0 0"],
  ["rational_generating_function",{"operation":"add","p":["-1"],"q":["3","-1","664"],"index":"0","count":0,"p2":["1","-4","-1"],"q2":["3","1","-3"],"mod":"97"},"32 | 1 32 92 | 0 20 85 93 34 | 1 0 37 31 5"],
  ["polynomial_geometric_sum",{"polynomial":["1","0","88","-12","-2147483648","0","34"],"ratio":"-2147483648","count":"25","mod":"97"},"15"],
  ["holonomic",{"operation":"nth","initial":["0"],"p":[[-2147483648,1,-2147483648],[1,1]],"index":"47","budget":50,"mod":"17"},"EXC length_error"],
  ["reeds_sloane",{"samples":["-2147483648","921","743","0","0"],"modulus":"30"},"15 9 3"],
  ["labelled",{"operation":"cycle","f":["0","2","465"],"n":9,"mod":"97"},"0 2 79 92 27 45 6 88 64"],
  ["recurrence_slice",{"initial":["-3","-871737475","-259757609","111274260","1","-1"],"coefficients":["-2147483648","-1","2147483647","-1","2147483647","2147483647"],"start":"14","count":4,"mod":"998244353"},"575306140 701208830 442114158 365585544"],
  ["infer_nth",{"samples":["2147483647","0","1","1","-1","1","-1","-1"],"n":"7","mod":"2"},"1 0 0 | 1"],
  ["p_recursive",{"initial":["1","-1"],"p":[[1,2147483647],[-1],[0,-1,-2147483648]],"count":18,"mod":"3"},"EXC domain_error"],
  ["egf",{"operation":"to_ordinary","a":["59","-1"],"b":["-2147483648","-1","3","-28","0","2147483647","-1","-37"],"n":0,"mod":"97"},"59 96"],
  ["coefficient_extraction",{"operation":"product","factors":[],"degree":12,"mod":"998244353"},"0"],
  ["rational_generating_function",{"operation":"coefficient","p":["1","2","1","0"],"q":["3","-3","0"],"index":"1","count":0,"p2":["0","-1","-3"],"q2":["1"],"mod":"998244353"},"332748118 665496236 332748118 | 1 998244352 | 1"],
  ["polynomial_geometric_sum",{"polynomial":["0","-1","-578359106","-2147483648","-2147483648"],"ratio":"2","count":"2","mod":"998244353"},"235790724"],
  ["holonomic",{"operation":"infer","samples":["58","31","66","51","82","88","31","88","13","75","54","94","73","71","52","81","74","18","22","14","9"],"order":3,"degree":2,"mod":"97"},"53 / 40 /  / 1"],
  ["reeds_sloane",{"samples":["2147483647","1","2147483647","-2","-1","465","-1"],"modulus":"12"},"1 7 5 1"],
  ["labelled",{"operation":"cycle","f":["74715606","-2147483648","699","2147483647","1","930","2147483647","80"],"n":2,"mod":"998244353"},"EXC domain_error"],
  ["recurrence_slice",{"initial":["-350104639","488655738","253","814","0"],"coefficients":["2147483647","-1","258","-2147483648","2147483647"],"start":"18446744073709551600","count":1,"mod":"998244353"},"381560420"],
  ["infer_nth",{"samples":["2","3"],"n":"0","mod":"5"},"4 | 2"],
  ["p_recursive",{"initial":["-1","560"],"p":[[602,1],[-2147483648],[1,5,601]],"count":4,"mod":"998244353"},"998244352 560 704642470 101592732"],
  ["egf",{"operation":"to_ordinary","a":["0","0","0"],"b":["2","248","-2147483648","-2","-2147483648","-1","-1","1","1","0"],"n":9,"mod":"3"},"0 0 0"],
  ["coefficient_extraction",{"operation":"coefficients","p":["2147483647","-2147483648","1"],"q":["2","325","446","4","1","-1","-9","7"],"n":8,"mod":"17"},"4 0 1 8 5 13 4 2"],
  ["rational_generating_function",{"operation":"prefix","p":[],"q":["3","8","3"],"index":"0","count":5,"p2":["-3","9","4","-12"],"q2":["1","-3"],"mod":"97"}," | 1 | 0 0 0 0 0"],
  ["polynomial_geometric_sum",{"polynomial":["0","-2147483648","-4","26","2147483647","197","1"],"ratio":"16","count":"1","mod":"97"},"0"],
  ["holonomic",{"operation":"infer","samples":["3","3","3","3","3","3","3","3","3","3","3","3","3","3","3","3","3","3","3"],"order":3,"degree":0,"mod":"7"},"6 /  /  / 1"],
  ["reeds_sloane",{"samples":["-2147483648","-312","1","0","0","-2147483648","-1","-802","-1","1"],"modulus":"2000000001"},"EXC invalid_argument"],
  ["labelled",{"operation":"cycle","f":[],"n":7,"mod":"998244353"},"0 0 0 0 0 0 0"],
  ["recurrence_slice",{"initial":[],"coefficients":[],"start":"18446744073709551603","count":15,"mod":"998244353"},"EXC invalid_argument"],
  ["infer_nth",{"samples":["-2147483648","4","-1","1","-2147483648","1","1","923","-1","13","-1","815","-2"],"n":"76","mod":"17"},"12 6 8 9 2 13 | 10"],
  ["p_recursive",{"initial":["3"],"p":[[],[1]],"count":19,"mod":"998244353"},"3 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["egf",{"operation":"log","a":["-1","-1","11"],"b":["2147483647","-2","79","-2"],"n":13,"mod":"97"},"EXC domain_error"],
  ["coefficient_extraction",{"operation":"product","factors":[[896,0,524296289,2147483647,-880225974],[502,-2147483648,2147483647,0,-1,-2147483648,-2147483648,-1],[0,1,2147483647,-2,-3,-2147483648]],"degree":9,"mod":"998244353"},"811920175"],
  ["rational_generating_function",{"operation":"coefficient","p":["5","-2147483648","544","-1"],"q":["-13","-2147483648","-1","2"],"index":"1","count":0,"p2":["-1","-4","2"],"q2":["2","-4","4"],"mod":"17"},"14 2 0 4 | 1 2 4 9 | 8"],
  ["polynomial_geometric_sum",{"polynomial":["170"],"ratio":"633464176","count":"2","mod":"998244353"},"876764319"],
  ["holonomic",{"operation":"infer","samples":["1","0","0"],"order":3,"degree":0,"mod":"2"},"EXC invalid_argument"],
  ["reeds_sloane",{"samples":[],"modulus":"12"},""],
  ["labelled",{"operation":"set","f":["0","71","-2147483648","0","-2147483648"],"n":1,"mod":"97"},"1"],
  ["recurrence_slice",{"initial":["-1","-2147483648","2147483647","0"],"coefficients":["91","69","-2147483648","-1"],"start":"18446744073709551596","count":7,"mod":"97"},"74 5 28 20 50 3 47"],
  ["infer_nth",{"samples":["6","1","6","1","6","1","6"],"n":"5","mod":"7"},"6 | 1"],
  ["p_recursive",{"initial":["-1","-1"],"p":[[-2,-1],[-2147483648],[1,0,3]],"count":2,"mod":"7"},"6 6"],
  ["egf",{"operation":"multiply","a":["-2147483648","2147483647","1","-1","375"],"b":["1","13","-2147483648","11","-2147483648"],"n":0,"mod":"17"},""],
  ["coefficient_extraction",{"operation":"product","factors":[[1,1,2147483647]],"degree":15,"mod":"97"},"0"],
  ["rational_generating_function",{"operation":"coefficient","p":["1","-67"],"q":["0","1"],"index":"30200637531993257","count":0,"p2":["-1","0","-3"],"q2":["2","3","-2"],"mod":"97"},"EXC domain_error"],
  ["polynomial_geometric_sum",{"polynomial":["1","-1","2147483647","49","-1","0"],"ratio":"2147483647","count":"45","mod":"97"},"31"],
  ["holonomic",{"operation":"nth","initial":["2147483647"],"p":[[1,-1,0],[2,0]],"index":"3","budget":1,"mod":"97"},"EXC length_error"],
  ["reeds_sloane",{"samples":["3","-2147483648","410","0"],"modulus":"4662"},"3452 3572"],
  ["labelled",{"operation":"cycle","f":[],"n":0,"mod":"97"},""],
  ["recurrence_slice",{"initial":["340948084","2147483647","2147483647"],"coefficients":["1","1","0"],"start":"1","count":11,"mod":"998244353"},"150994941 150994941 301989882 452984823 754974705 209715175 964689880 176160702 142606229 318766931 461373160"],
  ["infer_nth",{"samples":["1","5","6","0","0","4","4","1","3","2","1","5","5"],"n":"0","mod":"7"},"1 1 3 | 1"],
  ["p_recursive",{"initial":["2","1"],"p":[[-2147483648,-3],[3],[863,-3,2]],"count":6,"mod":"3"},"2 1 2 2 1 2"],
  ["egf",{"operation":"log","a":["1","-34"],"b":["0"],"n":13,"mod":"97"},"0 63 8 59 4 59 39 2 88 74 43 70 87"],
  ["coefficient_extraction",{"operation":"product","factors":[[1,-880462795,-2147483648],[479858937,926919241,-2147483648,688637166,728,-1,-1,-2147483648],[],[],[1,0,-2147483648,-1,695,1],[1,0,-71069881,-3,-753866463]],"degree":11,"mod":"998244353"},"0"],
  ["rational_generating_function",{"operation":"add","p":["900","0"],"q":["1","2147483647","0","-10"],"index":"0","count":0,"p2":["-2147483648"],"q2":["2"],"mod":"17"},"16 | 1 8 0 7 | 3 15 0 11 | 1 8 0 7"],
  ["polynomial_geometric_sum",{"polynomial":["2147483647"],"ratio":"2","count":"1","mod":"998244353"},"150994941"],
  ["reeds_sloane",{"samples":["23","632","-2147483648","-3","923","-1","2147483647","2147483647","0"],"modulus":"2"},"1 1 1 0 1"],
  ["labelled",{"operation":"cycle","f":["0"],"n":16,"mod":"998244353"},"0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["recurrence_slice",{"initial":["-2147483648","0","1","-1"],"coefficients":["1","0","-6","2147483647"],"start":"5","count":2,"mod":"17"},"6 3"],
  ["infer_nth",{"samples":["2","1","2","1","2"],"n":"4","mod":"3"},"2 | 2"],
  ["p_recursive",{"initial":["0","1"],"p":[[42,0],[0],[-1,-1,1]],"count":15,"mod":"7"},"0 1 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["egf",{"operation":"to_ordinary","a":["-1","0","1"],"b":["2147483647","1","2147483647"],"n":3,"mod":"5"},"4 0 3"],
  ["coefficient_extraction",{"operation":"product","factors":[[-1,231,-2147483648],[442,0,0,0,38,-5,-1,0],[]],"degree":6,"mod":"17"},"0"],
  ["rational_generating_function",{"operation":"add","p":["1","0","-5","-12"],"q":["3","-11","9","-9"],"index":"0","count":0,"p2":["1","-2147483648"],"q2":["3"],"mod":"998244353"},"332748118 1 332748119 | 1 332748117 1 | 665496236 726080628 920882747 615164588 | 1 332748117 1"],
  ["polynomial_geometric_sum",{"polynomial":["-3","1","0","72"],"ratio":"-2147483648","count":"2","mod":"97"},"33"],
  ["holonomic",{"operation":"infer","samples":["4","4","2","4","4","2","4","4","2","4","4","2","4","4","2","4","4","2","4","4","2"],"order":1,"degree":0,"mod":"5"},"none"],
  ["labelled",{"operation":"sequence","f":[],"n":8,"mod":"17"},"1 0 0 0 0 0 0 0"],
  ["recurrence_slice",{"initial":["914","1","1","-1","-2147483648"],"coefficients":["-1"],"start":"1","count":5,"mod":"97"},"EXC invalid_argument"],
  ["infer_nth",{"samples":["-2147483648","2147483647","928"],"n":"1","mod":"5"},"1 3 | 2"],
  ["p_recursive",{"initial":["1"],"p":[[],[-5]],"count":5,"mod":"17"},"1 0 0 0 0"],
  ["egf",{"operation":"log","a":["0","248","0","0","1","-1","1","-1","0","2"],"b":["114","12","0","11","-1","3","2147483647","-2147483648","1"],"n":7,"mod":"17"},"EXC domain_error"],
  ["coefficient_extraction",{"operation":"product","factors":[[-2147483648,2147483647,1,0,1,849,2147483647,-1],[1,3,1,1],[0,-2147483648,2147483647,0,-1,667,-2147483648,-1],[1,-2147483648,-7]],"degree":11,"mod":"97"},"3"],
  ["rational_generating_function",{"operation":"prefix","p":["574239792","1","2147483647","430"],"q":["2"],"index":"0","count":10,"p2":["-1","1","10","-12"],"q2":["1","-3"],"mod":"998244353"},"287119896 499122177 574619647 215 | 1 | 287119896 499122177 574619647 215 0 0 0 0 0 0"],
  ["polynomial_geometric_sum",{"polynomial":["0","1","1","-2147483648","-2147483648"],"ratio":"-2147483648","count":"0","mod":"97"},"0"],
  ["holonomic",{"operation":"infer","samples":["0"],"order":1,"degree":1,"mod":"17"},"EXC invalid_argument"],
  ["reeds_sloane",{"samples":["2147483647","317"],"modulus":"2000000000"},"1104636611"],
  ["labelled",{"operation":"set","f":["-2"],"n":9,"mod":"97"},"EXC domain_error"],
  ["recurrence_slice",{"initial":["0","529108401"],"coefficients":["-1","-709746073"],"start":"13","count":14,"mod":"998244353"},"111083114 843657142 157442681 53657332 759498417 527455527 813341036 184494310 440715054 588302693 725138830 368059868 445116930 19893793"],
  ["infer_nth",{"samples":["0"],"n":"20","mod":"998244353"}," | 0"],
  ["p_recursive",{"initial":["-1","-2147483648"],"p":[[474,-2147483648],[6],[0,-5,0]],"count":12,"mod":"5"},"EXC domain_error"],
  ["egf",{"operation":"to_ordinary","a":["-92","0","2","1","475","1","-2147483648","-1","911","-1","0","-1","20","268","0","55","-2147483648","0"],"b":["1","2147483647","-2147483648"],"n":16,"mod":"97"},"5 0 1 81 40 38 67 73 17 32 0 92 73 26 0 23 88 0"],
  ["coefficient_extraction",{"operation":"coefficients","p":["304","-1","0","2147483647","-1","-2147483648","0","4","960"],"q":["3","2147483647"],"n":0,"mod":"17"},""],
  ["rational_generating_function",{"operation":"prefix","p":["-78451409","2147483647","926"],"q":["1"],"index":"0","count":7,"p2":["-2","-1","6","0"],"q2":["3","2","-4","8"],"mod":"998244353"},"919792944 150994941 926 | 1 | 919792944 150994941 926 0 0 0 0"],
  ["polynomial_geometric_sum",{"polynomial":["419672026","1"],"ratio":"-2147483648","count":"0","mod":"998244353"},"0"],
  ["reeds_sloane",{"samples":["-1","-399","382","308","-2147483648","801","2147483647"],"modulus":"36"},"33 14 35 19"],
  ["labelled",{"operation":"set","f":["0","-2147483648","16","-3","13","490","10","-1","0","1"],"n":6,"mod":"17"},"1 8 14 12 12 15"],
  ["coefficient_extraction",{"operation":"product","factors":[],"degree":7,"mod":"998244353"},"0"],
  ["rational_generating_function",{"operation":"coefficient","p":[],"q":["303","2147483647","2147483647","518"],"index":"18446744073709551615","count":0,"p2":["279","0","421","2147483647"],"q2":["3"],"mod":"998244353"}," | 1 | 0"],
  ["holonomic",{"operation":"nth","initial":["199"],"p":[[-1],[1,0]],"index":"347","budget":8,"mod":"998244353"},"199"],
  ["reeds_sloane",{"samples":["429","-471","1"],"modulus":"9"},"1 0 0"],
  ["recurrence_slice",{"initial":["-1","-2147483648","871970436","1","-1"],"coefficients":["478588624","-1","-1","2147483647","-516531314"],"start":"820","count":4,"mod":"998244353"},"958974892 372097231 507757010 8088176"],
  ["coefficient_extraction",{"operation":"coefficients","p":[],"q":["1","-2147483648","0","3","-1","1","-2147483648"],"n":10,"mod":"17"},"EXC length_error"],
  ["reeds_sloane",{"samples":["-620","168","744","0","982","0","-574","185","2147483647","-2147483648","-1","109"],"modulus":"16"},"13 11 10 14 1 6 6 0"],
  ["labelled",{"operation":"sequence","f":["0","43","0"],"n":2,"mod":"97"},"1 43"],
  ["p_recursive",{"initial":[],"p":[[3,2147483647]],"count":17,"mod":"5"},"EXC invalid_argument"],
  ["reeds_sloane",{"samples":["-2147483648","965","-2147483648","1","1","17","1","-1"],"modulus":"8"},"3 0 6 6"],
  ["labelled",{"operation":"set","f":["0","915"],"n":13,"mod":"97"},"1 42 9 29 62 94 76 68 66 17 52 31 60"],
  ["recurrence_slice",{"initial":["-3","0","2147483647"],"coefficients":["-2147483648","-1","767"],"start":"18446744073709551605","count":15,"mod":"998244353"},"EXC length_error"],
  ["p_recursive",{"initial":["-1"],"p":[[],[-2147483648]],"count":17,"mod":"17"},"16 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["egf",{"operation":"to_ordinary","a":["25","400","349","-2147483648","-2147483648","43","54","-1","-1","-1","1","0","1","0"],"b":["2147483647","0","1"],"n":7,"mod":"97"},"25 12 29 86 70 82 51 73 94 32 55 0 57 0"],
  ["reeds_sloane",{"samples":["0","0","339","-1","-2147483648","1","-1","-1","861"],"modulus":"1322"},"629 709 1036 952 411"],
  ["labelled",{"operation":"cycle","f":["0"],"n":4,"mod":"97"},"0 0 0 0"],
  ["recurrence_slice",{"initial":["-204783813","699998578","-2147483648","317060714"],"coefficients":["-1","2147483647","2147483647","541"],"start":"556082754486632457","count":2,"mod":"998244353"},"640828110 307963715"],
  ["egf",{"operation":"exp","a":["0","-1","0","2"],"b":["0","-2147483648","1","2147483647","219"],"n":9,"mod":"17"},"EXC length_error"],
  ["p_recursive",{"initial":["1","2147483647"],"p":[[2,-2147483648],[-1],[2,1,-2147483648]],"count":0,"mod":"17"},""],
  ["egf",{"operation":"log","a":["1","-2147483648","0","3","0","-12"],"b":["1","-9","0","525","2147483647","187","-1","6","-1"],"n":0,"mod":"17"},""],
  ["coefficient_extraction",{"operation":"product","factors":[[-2147483648,1,-2147483648,763,77,721],[],[8,0,2147483647,28,-1,-1,3,-85],[993,-2147483648,2147483647,2147483647,0,-3,-47,-88]],"degree":16,"mod":"97"},"EXC length_error"],
  ["recurrence_slice",{"initial":["-1"],"coefficients":["2147483647"],"start":"737","count":2,"mod":"97"},"53 50"],
  ["egf",{"operation":"log","a":["1","3","-1","-33","0","-2147483648","27"],"b":["3","-2147483648","-2147483648","54","1"],"n":15,"mod":"97"},"0 3 87 30 90 42 16 23 71 35 29 19 16 92 60"],
  ["holonomic",{"operation":"nth","initial":["-1","0"],"p":[[],[0],[2147483647,1,1]],"index":"1","budget":1,"mod":"998244353"},"0"],
  ["recurrence_slice",{"initial":["0","-1","-3","2147483647","646218998","1"],"coefficients":["647778692","0","2147483647","622790441","1","601"],"start":"18446744073709551611","count":10,"mod":"998244353"},"EXC length_error"],
  ["egf",{"operation":"multiply","a":["0","776","493","-10","1","2","1","-2147483648","-2147483648","2147483647"],"b":["1","8"],"n":2,"mod":"17"},"0 11"],
  ["labelled",{"operation":"cycle","f":["0","606","-1","-2","2147483647"],"n":10,"mod":"17"},"EXC length_error"],
  ["holonomic",{"operation":"infer","samples":["1","0","0","0","0","0","0","0","0","0","0","0","0","0","0","0","0"],"order":3,"degree":1,"mod":"2"}," /  /  / 1"],
  ["reeds_sloane",{"samples":["-2147483648"],"modulus":"-3"},"EXC invalid_argument"],
  ["p_recursive",{"initial":["-2147483648","2147483647"],"p":[[2147483647,2147483647],[3],[-5,1,3]],"count":7,"mod":"17"},"8 8 4 4 5 14 1"],
  ["polynomial_geometric_sum",{"polynomial":["2147483647","0","-2147483648","-1","554","1","-2147483648","2147483647"],"ratio":"-1","count":"23","mod":"17"},"EXC length_error"],
  ["p_recursive",{"initial":["-2","504"],"p":[[762,0],[-1],[603,0,2147483647]],"count":2,"mod":"998244353"},"998244351 504"],
  ["holonomic",{"operation":"nth","initial":["-3"],"p":[[1,-2147483648,-2147483648],[1,1,-1]],"index":"5","budget":65536,"mod":"97"},"46"],
  ["rational_generating_function",{"operation":"add","p":["-2147483648","1","1","2147483647"],"q":["493","-2147483648"],"index":"0","count":0,"p2":["2147483647"],"q2":["3","715","-1"],"mod":"17"},"EXC domain_error"],
  ["holonomic",{"operation":"infer","samples":["0","0","0","0","0","0","0","0","0"],"order":3,"degree":0,"mod":"2"}," /  /  / 1"],
  ["holonomic",{"operation":"infer","samples":["2","1","2","2","1","2","2","1","2","2","1","2","2","1","2"],"order":3,"degree":2,"mod":"5"},"4 /  /  / 1"],
  ["labelled",{"operation":"cycle","f":["0","294","-1","2147483647","-3"],"n":0,"mod":"17"},""],
  ["coefficient_extraction",{"operation":"coefficients","p":["1","1","168","2147483647","-1","1","-2","2147483647","1","623","-2147483648","1"],"q":[],"n":2,"mod":"998244353"},"EXC domain_error"],
  ["holonomic",{"operation":"nth","initial":["516179250","-985339933","1"],"p":[[2147483647,-4,-2],[-1,0,353],[0,1,1],[3,1]],"index":"1","budget":8,"mod":"998244353"},"12904420"],
  ["polynomial_geometric_sum",{"polynomial":["-1","-1","-2147483648","917","2147483647","3","-1"],"ratio":"1","count":"5","mod":"17"},"EXC length_error"],
  ["holonomic",{"operation":"infer","samples":["8","9","8","9"],"order":1,"degree":0,"mod":"17"},"1 / 1"],
  ["coefficient_extraction",{"operation":"coefficients","p":["-1","41"],"q":[],"n":0,"mod":"97"},""],
  ["labelled",{"operation":"set","f":["0","243","10","-2147483648","-15","1","11","-2147483648","16","2147483647","9","-2147483648"],"n":10,"mod":"17"},"EXC length_error"],
  ["egf",{"operation":"multiply","a":["-2","-1","-2147483648","11","307"],"b":[],"n":9,"mod":"17"},"EXC length_error"],
  ["p_recursive",{"initial":["0","2"],"p":[[-3,0],[1],[-1,-3,0]],"count":0,"mod":"3"},""],
  ["holonomic",{"operation":"nth","initial":["2147483647","-28"],"p":[[1,3],[-3],[-2147483648,1,2147483647]],"index":"9","budget":65536,"mod":"97"},"EXC domain_error"],
  ["rational_generating_function",{"operation":"prefix","p":["-3","-4","1"],"q":["3"],"index":"0","count":9,"p2":["-1","1","-8"],"q2":["3"],"mod":"17"},"EXC length_error"],
  ["recurrence_slice",{"initial":["-3","-1","65","-3"],"coefficients":["-1","985","0","1"],"start":"443","count":0,"mod":"97"},""],
  ["recurrence_slice",{"initial":["-3","-1","0","1","1","-1"],"coefficients":["2147483647","-2147483648","-2147483648","1","-2147483648","1"],"start":"18446744073709551606","count":0,"mod":"17"},""],
  ["coefficient_extraction",{"operation":"coefficients","p":["2","3","-2147483648","0","0","-1","1","2147483647","-11","2147483647"],"q":[],"n":6,"mod":"17"},"EXC domain_error"],
  ["holonomic",{"operation":"nth","initial":["-2147483648","-2147483648","1"],"p":[[269],[2147483647,720,3],[-1,0,2147483647],[0,-2147483648,-1]],"index":"17","budget":65536,"mod":"998244353"},"EXC domain_error"],
  ["rational_generating_function",{"operation":"prefix","p":[],"q":["2"],"index":"0","count":10,"p2":["-2","-4","4"],"q2":["3"],"mod":"17"},"EXC length_error"],
  ["core:matrix",{"source":"recurrence","a":"","b":"","n":"1","modulus":"1","matrix":""},"EXC invalid_argument"],
  ["core:bostan",{"source":"recurrence","a":"","b":"-1 0 -2147483648","n":"0","modulus":"97","matrix":""},"EXC invalid_argument"],
  ["core:matrix",{"source":"custom","a":"-1 -1 -1","b":"","n":"12","modulus":"1","matrix":"0 0 0\n1 -2147483648 1\n0 -2147483648 2147483647"},"0 0 0"],
  ["core:berlekamp",{"a":"","b":"","n":"30","modulus":"2","source":"recurrence","matrix":""}," | 0"],
  ["core:kitamasa",{"source":"recurrence","a":"2147483647 0 -1 0","b":"0 0 1 -2147483648","n":"7756512","modulus":"1","matrix":""},"0 | 0 0 0 0"],
  ["core:kitamasa",{"source":"recurrence","a":"-2147483648 13 -14 -10","b":"-2147483648 0 -1 1","n":"1","modulus":"17","matrix":""},"13"],
  ["core:kitamasa",{"source":"recurrence","a":"-2147483648 -2147483648","b":"-1 -11513304","n":"4075778","modulus":"1000000007","matrix":""},"189530099 | 451649302 959645610"],
  ["core:berlekamp",{"a":"0 0 0 2147483647","b":"","n":"3","modulus":"2","source":"recurrence","matrix":""},"0 0 0 1 | 1"],
  ["core:matrix",{"source":"custom","a":"1 0 1","b":"","n":"18446744073709551615","modulus":"998244353","matrix":"2147483647 1 8183452\n-3 -12256889 2147483647\n2147483647 -2147483648 2"},"99656244 619547962 551139283"],
  ["core:bostan",{"source":"recurrence","a":"-1","b":"4","n":"18446744073709551615","modulus":"17","matrix":""},"4"],
  ["core:bostan",{"source":"recurrence","a":"-1 -1574679","b":"1 2147483647","n":"0","modulus":"998244353","matrix":""},"998244352"],
  ["core:kitamasa",{"source":"recurrence","a":"0 1 2147483647 0","b":"0 3 1 -1","n":"1","modulus":"2","matrix":""},"1"],
  ["core:berlekamp",{"a":"1 2 2147483647 1 -1 -67 3 -2147483648 -2147483648 0 0 1 0 0 -2147483648 -2147483648 1 -72","b":"","n":"0","modulus":"97","source":"recurrence","matrix":""},"73 25 90 38 78 6 82 10 71 | 1"],
  ["core:berlekamp",{"a":"0 -1 -1 1 -2147483648 -15 -2147483648 3","b":"","n":"18446744073709551615","modulus":"17","source":"recurrence","matrix":""},"5 5 9 0 | 9"],
  ["core:matrix",{"source":"custom","a":"-1","b":"","n":"0","modulus":"17","matrix":"1"},"16"],
  ["core:bostan",{"source":"rational","a":"-5904038 2147483647 -1 2 -1 -2147483648 2147483647 -5094378","b":"2 -3 1 2147483647 2147483647 2147483647 -1","n":"57","modulus":"998244353","matrix":""},"162734216"],
  ["core:berlekamp",{"a":"-1 -1 1","b":"","n":"0","modulus":"1000000007","source":"recurrence","matrix":""},"1 1000000005 | 1000000006"],
  ["core:matrix",{"source":"custom","a":"","b":"","n":"0","modulus":"2","matrix":"0"},"EXC invalid_argument"],
  ["core:matrix",{"source":"recurrence","a":"-3 0 0 1 -2147483648","b":"1 0 0 0 1","n":"8781003","modulus":"1","matrix":""},"0"],
  ["core:kitamasa",{"source":"recurrence","a":"","b":"","n":"2179617","modulus":"1000000007","matrix":""},"EXC invalid_argument"],
  ["core:berlekamp",{"a":"-14 2147483647 2147483647","b":"","n":"18446744073709551615","modulus":"17","source":"recurrence","matrix":""},"14 5 | 12"],
  ["core:kitamasa",{"source":"recurrence","a":"3478143 -12745632 1 -941463 5042102","b":"2147483647 13584956 -16043236","n":"1","modulus":"1000000007","matrix":""},"EXC invalid_argument"],
  ["core:matrix",{"source":"recurrence","a":"-1 0 -1 0 1 2147483647","b":"-2147483648 -2147483648 0 -2147483648 -2147483648 -2147483648","n":"1","modulus":"2","matrix":""},"0"],
  ["core:bostan",{"source":"rational","a":"-1 -2147483648 0 10 12 -1 1 -2147483648 2147483647 -2147483648 2147483647 -2147483648","b":"3 1 0 -3 -2 -3 2147483647 2147483647 -1 -4 0","n":"0","modulus":"17","matrix":""},"EXC length_error"],
  ["core:bostan",{"source":"rational","a":"-2147483648 -16 -1 -4","b":"0 -2147483648 9 -14 -2147483648 0 -1","n":"39","modulus":"17","matrix":""},"EXC domain_error"],
  ["core:matrix",{"source":"custom","a":"-2147483648 -1","b":"","n":"18446744073709551615","modulus":"12","matrix":"0 -2147483648\n2147483647 -2147483648"},"4 4"],
  ["core:bostan",{"source":"recurrence","a":"0 -2147483648 2147483647 1","b":"0 0 -5170384 1","n":"2","modulus":"998244353","matrix":""},"150994941"],
  ["core:berlekamp",{"a":"2147483647","b":"","n":"3","modulus":"1000000007","source":"recurrence","matrix":""},"147483633 | 176796891"],
  ["core:berlekamp",{"a":"0 0 2147483647 -2147483648","b":"","n":"0","modulus":"998244353","source":"recurrence","matrix":""},"604270581 0 150994941 | 0"],
  ["core:bostan",{"source":"recurrence","a":"","b":"","n":"30","modulus":"998244353","matrix":""},"EXC invalid_argument"],
  ["core:kitamasa",{"source":"recurrence","a":"-14553470 0 11086019 -1 1 -15804191","b":"-2147483648 0 510837 -1 2147483647 848552","n":"4815486","modulus":"998244353","matrix":""},"420552425 | 100456327 142818682 984623160 616212754 551461676 166170162"],
  ["core:bostan",{"source":"rational","a":"2147483647 1 2147483647 0 -11 2147483647 -1 6 2147483647 -2147483648","b":"2147483647 1","n":"2","modulus":"17","matrix":""},"EXC length_error"],
  ["core:kitamasa",{"source":"recurrence","a":"0 2147483647 11 3 1","b":"-1 -1 2 -2147483648 5","n":"0","modulus":"17","matrix":""},"0"],
  ["core:matrix",{"source":"recurrence","a":"","b":"","n":"11","modulus":"17","matrix":""},"EXC invalid_argument"],
  ["core:matrix",{"source":"custom","a":"54","b":"","n":"1","modulus":"97","matrix":"78"},"41"],
  ["core:bostan",{"source":"recurrence","a":"-1","b":"2147483647","n":"29","modulus":"97","matrix":""},"2"],
  ["core:matrix",{"source":"custom","a":"-3 0 -1 1","b":"","n":"18446744073709551615","modulus":"1000000007","matrix":"0 -8156570 7288581 -766338\n0 8312717 2147483647 0\n15682421 -2147483648 -2147483648 0\n1038638 -15555324 -10383301 2"},"610425685 215221672 818240724 589175887"],
  ["core:bostan",{"source":"rational","a":"1 3 -1 -1 -1 2147483647 1 0 -2147483648 -1 -1 70","b":"2 -14 2147483647","n":"2","modulus":"97","matrix":""},"91"],
  ["core:kitamasa",{"source":"recurrence","a":"-10951255 2147483647 -1 -1","b":"14712096 1 0 16739267","n":"1","modulus":"1000000007","matrix":""},"147483633"],
  ["core:bostan",{"source":"recurrence","a":"0 25","b":"1 -1","n":"0","modulus":"97","matrix":""},"0"],
  ["core:matrix",{"source":"recurrence","a":"-2 -6","b":"1 -2147483648","n":"25","modulus":"12","matrix":""},"6"],
  ["core:kitamasa",{"source":"recurrence","a":"-61 2147483647 2147483647 2147483647 -1 0","b":"-1 1 -1 2147483647 23 1","n":"18446744073709551615","modulus":"97","matrix":""},"12 | 19 67 90 25 86 83"],
  ["core:matrix",{"source":"custom","a":"0","b":"","n":"0","modulus":"17","matrix":"-2"},"0"],
  ["core:matrix",{"source":"custom","a":"2147483647 1 3","b":"","n":"18446744073709551615","modulus":"17","matrix":"1 0 -1\n0 -1 4\n-5 10 8"},"13 1 12"],
  ["core:matrix",{"source":"custom","a":"-2147483648","b":"","n":"0","modulus":"17","matrix":""},"EXC invalid_argument"],
  ["core:matrix",{"source":"recurrence","a":"-1 0 0 2147483647 2147483647 0","b":"-1 -2147483648 2147483647 -1 0 0","n":"1","modulus":"2","matrix":""},"0"],
  ["core:matrix",{"source":"recurrence","a":"2147483647 0 1 0 2147483647 2147483647","b":"2147483647 0 -1 0 0 0","n":"1","modulus":"1","matrix":""},"0"],
  ["core:bostan",{"source":"recurrence","a":"0 -2147483648 -1 -1","b":"-8 -7 -2147483648 1","n":"4","modulus":"17","matrix":""},"11"],
  ["core:matrix",{"source":"recurrence","a":"2","b":"-1","n":"1","modulus":"12","matrix":""},"10"],
  ["core:matrix",{"source":"recurrence","a":"0","b":"-1","n":"18446744073709551615","modulus":"1","matrix":""},"0"],
  ["core:matrix",{"source":"recurrence","a":"11756692 -13916524 -1 1 -6490074 0","b":"1 -1 1 0 9932095 0","n":"14449225","modulus":"998244353","matrix":""},"395589975"],
  ["core:bostan",{"source":"recurrence","a":"-1","b":"1","n":"0","modulus":"17","matrix":""},"16"],
  ["core:bostan",{"source":"recurrence","a":"0 1 -1 0","b":"0 -2147483648 0 -2147483648","n":"59","modulus":"998244353","matrix":""},"113926200"],
  ["core:bostan",{"source":"rational","a":"2147483647 -1 -2147483648 -1 0","b":"-3 1 -4 -16 -2147483648 1 3 0","n":"0","modulus":"17","matrix":""},"3"],
  ["core:bostan",{"source":"rational","a":"1 3 2147483647 1 0 -27 -9 -1 1","b":"4 1 15 49 2147483647 0 3 0 2147483647","n":"0","modulus":"97","matrix":""},"73"],
  ["core:bostan",{"source":"rational","a":"0 -3","b":"-33 -49 -2147483648 0 -76 -2147483648","n":"18446744073709551615","modulus":"97","matrix":""},"31"],
  ["core:bostan",{"source":"rational","a":"1 1 -1 -1 -1","b":"1 2 1 80 3 -89 2 -2147483648","n":"18446744073709551615","modulus":"97","matrix":""},"30"],
  ["core:bostan",{"source":"rational","a":"-2147483648 2147483647 -2147483648 -2147483648 -1 2 -2147483648 -1 0 -19","b":"3 -1 63 -75 1 3 2147483647 2147483647 1 -2 -89 38","n":"2","modulus":"97","matrix":""},"46"],
  ["core:bostan",{"source":"rational","a":"-2147483648 0 0 11 1 1 -5 1 2147483647 -3 40","b":"1 0","n":"44","modulus":"97","matrix":""},"0"],
  ["core:bostan",{"source":"rational","a":"-1 -2147483648 -2147483648 0 0","b":"","n":"0","modulus":"97","matrix":""},"EXC domain_error"],
];
for (const [id, input, want] of CPP) assert.equal(raw(id, input), want, `${id} ${JSON.stringify(input)}`);
assert.equal(new Set(CPP.map(([id]) => id.replace(/^core:/, ""))).size, 14);

// ページの例の C++ の出力（作業中にドライバで求めた。形は CPP と同じ）
const EXAMPLE_CPP = {
  matrix: ["55","5 1","15","15","1"],
  kitamasa: ["55 | 34 55","4 | 0 4","7 | 10 7","15 | 16 6 8","15 | 3 15"],
  bostan: ["55","55","2","15"],
  recurrence_slice: ["55 89 144 233 377 610","89 39 96","711050757 391511481 104317885 495829366","682155965 366067577 732135154 466025955 932051910 865859467 733474581 468704809"],
  berlekamp: ["1 1 | 55","0 0 1 | 0","0 | 0"," | 0","0 1 1 | 0"],
  infer_nth: ["1 1 | 6765","2 | 75497471","44 67 81 | 4"," | 0","0 1 1 | 0"],
  reeds_sloane: ["1 1","6 7 0 5 10 3","5 3 1","1 1",""],
  p_recursive: ["1 1 2 6 24 120","1 1 2 5 14 42 132 429 1430 4862 16796 58786","1 1 2 4 9 21 51 127 323 835 2188 5798","1 1 4 6 5 1 6"],
  holonomic: ["3628800","998244352 998244352 / 1","346517073","96 / 96 / 1","none"],
  rational_generating_function: ["1 | 1 998244352 998244352 | 13","1 1 | 1 | 1 1 0 0 0","1 | 1 998244352 | 2 | 1 0 998244352","1 | 1 8 | 6 6 | 1 8"],
  coefficient_extraction: ["3","1 1 2 3 5 8 13 21 34 55","5",""],
  polynomial_geometric_sum: ["34","328350","258475838","5"],
  egf: ["1 2 4 8 16","1 1 2 5 15 52 203 877","1 1 3 13 75 541 4683","0 1 1 4 38 728","1 1 4 6 5 1 6"],
  combinatorial_composition: ["1 1 1 1 1","0 1 499122177 332748118 748683265 598946612","1 1 1 831870295 374341633 632221424 539329241 136862470","1 1 1 665496236 915057324 316110712 870690908 597362097"],
};

// ---- ページ（app.js）を偽の Viewer で読み込み、例がすべて C++ と同じ値になることを確かめる -----------------------
global.LinearRecurrenceModel = CM;
global.NTModular = require("../../visualizations/number_theory_basic/modular_model.js");
global.FPSPolynomial = require("../../visualizations/fps/polynomial_model.js");
global.LinearRecurrenceVariants = VM;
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
    if (mode.id === "berlekamp" || mode.id === "infer_nth") {
      const [c, v] = cpp.split(" | ");
      if (r.recurrence !== "（推定しません）") assert.equal(E(r.recurrence), c, `${mode.id} #${k}`);
      assert.equal(r.value, v, `${mode.id} #${k}`);
    } else if (mode.id === "kitamasa") assert.equal(`${r.value} | ${r.weights}`, cpp, `${mode.id} #${k}`);
    else if (mode.id === "matrix") assert.equal(r.state !== undefined ? r.state : r.value, cpp, `${mode.id} #${k}`);
    else if (mode.id === "rational_generating_function" || mode.id === "holonomic" && r.relation !== undefined) {
      assert.equal(VM.run(mode.id === "holonomic" ? "holonomic" : mode.id, copy(ex.input)).raw, cpp, `${mode.id} #${k}`);
    } else if (mode.id === "reeds_sloane") assert.equal(E(r.recurrence), cpp, `${mode.id} #${k}`);
    else assert.equal(r.values !== undefined ? E(r.values) : r.value, cpp, `${mode.id} #${k}`);
    EXAMPLE_COUNT++;
  });
  // 最初の例は解説の使用例と同じ呼び出し
  assert.match(mode.examples[0].name, /^C\+\+ の使用例/, `${mode.id}: first example`);
}
assert.equal(page.modes.length, 14);

// ---- 素朴な別実装と乱択で比べる ------------------------------------------------------------------------
const B = BigInt, md = (x, p) => ((x % p) + p) % p;
const powm = (a, e, p) => { let r = 1n % p; a = md(a, p); for (; e > 0n; e >>= 1n, a = a * a % p) if (e & 1n) r = r * a % p; return r; };
const invm = (a, p) => powm(a, p - 2n, p);
const num = xs => xs.map(B);
const ints = (len, p) => range(len).map(() => S(pick([0, 1, -1, between(-30, 30), between(0, Number(p > 1000000n ? 1000000n : p) - 1), 2147483647, -2147483648])));
const evalp = (a, x, p) => a.reduceRight((v, c) => md(v * x + c, p), 0n);
const mulp = (a, b, p) => { if (!a.length || !b.length) return []; const c = Array(a.length + b.length - 1).fill(0n); a.forEach((x, i) => b.forEach((y, j) => { c[i + j] = md(c[i + j] + x * y, p); })); return c; };
const trimp = a => { a = a.slice(); while (a.length && !a[a.length - 1]) a.pop(); return a; };
function series(P, Q, n, p) { // P/Q mod x^n（Q[0] ≠ 0）を係数の比較で
  const q0 = invm(Q[0], p), A = [];
  for (let t = 0; t < n; t++) { let v = t < P.length ? P[t] : 0n; for (let i = 1; i < Q.length && i <= t; i++) v -= Q[i] * A[t - i]; A.push(md(v * q0, p)); }
  return A;
}
function solvable(rows, rhs, p) { // rows·x = rhs が解をもつか（掃き出し）
  const m = rows.map((r, i) => [...r, rhs[i]]), cols = rows.length ? rows[0].length : 0;
  let rank = 0;
  for (let c = 0; c < cols && rank < m.length; c++) {
    const piv = m.findIndex((r, i) => i >= rank && r[c]);
    if (piv < 0) continue;
    [m[rank], m[piv]] = [m[piv], m[rank]];
    const iv = invm(m[rank][c], p);
    m[rank] = m[rank].map(x => x * iv % p);
    for (let i = 0; i < m.length; i++) if (i !== rank && m[i][c]) { const f = m[i][c]; m[i] = m[i].map((x, j) => md(x - f * m[rank][j], p)); }
    rank++;
  }
  return m.every((r, i) => i < rank || !r[cols]);
}
function rankOf(rows, p) {
  const m = rows.map(r => r.slice()), cols = rows.length ? rows[0].length : 0;
  let rank = 0;
  for (let c = 0; c < cols && rank < m.length; c++) {
    const piv = m.findIndex((r, i) => i >= rank && r[c]);
    if (piv < 0) continue;
    [m[rank], m[piv]] = [m[piv], m[rank]];
    const iv = invm(m[rank][c], p);
    m[rank] = m[rank].map(x => x * iv % p);
    for (let i = rank + 1; i < m.length; i++) if (m[i][c]) { const f = m[i][c]; m[i] = m[i].map((x, j) => md(x - f * m[rank][j], p)); }
    rank++;
  }
  return rank;
}
const fits = (s, c, p) => s.every((x, t) => t < c.length || x === md(c.reduce((v, cj, j) => v + cj * s[t - 1 - j], 0n), p));
const extend = (init, c, n, p) => { const a = init.slice(); while (a.length <= n) a.push(md(c.reduce((v, cj, j) => v + cj * a[a.length - 1 - j], 0n), p)); return a[n]; };
const parse = s => (s === "" ? [] : s.split(" ").map(B));
const ANY = ["2", "3", "5", "7", "17", "97", "998244353"], NTT = ["17", "97", "998244353"];
const fromRecurrence = (len, p) => { const d = between(1, 3), c = range(d).map(() => B(random(Number(p > 1000n ? 1000n : p)))), a = range(d).map(() => B(random(50))); while (a.length < len) a.push(md(c.reduce((v, cj, j) => v + cj * a[a.length - 1 - j], 0n), p)); return a.slice(0, len).map(S); };
let brute = 0;

for (let t = 0; t < 60; t++) { // 推定と第 N 項：最短（それより短い式は解をもたない）、観測を満たす、逐次の延長と同じ
  const mod = pick(ANY), p = B(mod), len = between(0, 16), samples = random(3) ? fromRecurrence(len, p) : ints(len, p), n = between(0, 60);
  const out = check("infer_nth", {samples, n: S(n), mod}), [cs, vs] = out.raw.split(" | "), c = parse(cs), s = num(samples).map(x => md(x, p));
  assert.ok(fits(s, c, p), `infer fits ${samples} mod ${mod}`);
  for (let L = 0; L < c.length; L++) assert.ok(!solvable(range(len - L).map(i => range(L).map(j => s[L + i - 1 - j])), range(len - L).map(i => s[L + i]), p), `infer minimal ${samples} L=${L}`);
  assert.equal(B(vs), n < len ? s[n] : c.length ? extend(s.slice(0, c.length), c, n, p) : 0n, `infer value ${samples} n=${n}`);
  brute++;
}
for (let t = 0; t < 40; t++) { // P-recursive：Σ_j p_j(t)·a[t + j] = 0。割れなかったら p_r(t) = 0 になる t がある
  const mod = pick(ANY), p = B(mod), r = between(1, 3), polys = range(r + 1).map(() => range(between(0, 3)).map(() => between(-5, 5))), count = between(0, 20), initial = ints(r, p);
  if (random(3)) polys[r] = [between(1, 4), between(0, 2)];
  try {
    const a = parse(check("p_recursive", {initial, p: polys, count, mod}).raw);
    assert.equal(a.length, count);
    range(Math.min(r, count)).forEach(i => assert.equal(a[i], md(B(initial[i]), p)));
    for (let k = 0; k + r < count; k++) assert.equal(md(range(r + 1).reduce((v, j) => v + evalp(num(polys[j]), B(k), p) * a[k + j], 0n), p), 0n, `p_recursive t=${k}`);
  } catch (e) {
    assert.equal(caught(e), "EXC domain_error");
    assert.ok(range(Math.max(0, count - r)).some(k => !evalp(num(polys[r]), B(k), p)), "p_recursive: a vanishing leading coefficient");
  }
  brute++;
}
const binom = (n, k) => { let v = 1n; for (let i = 0n; i < B(k); i++) v = v * (B(n) - i) / (i + 1n); return v; };
for (let t = 0; t < 40; t++) { // EGF：積は Σ C(k, i)·a_i·b_(k−i)、逆数は a·g = 1、exp は g′ = a′·g、log は a′ = h′·a（いずれも EGF の積）
  const mod = pick(NTT), p = B(mod), op = pick(["multiply", "inv", "log", "exp", "to_ordinary", "from_ordinary"]), n = between(0, 8), a = ints(between(0, 8), p), b = ints(between(0, 8), p);
  if (op === "inv" && a.length) a[0] = S(between(1, 5));
  if (op === "log") a[0] = "1";
  if (op === "exp" && a.length) a[0] = "0";
  const g = parse(check("egf", {operation: op, a, b, n, mod}).raw), A = range(Math.max(n, a.length)).map(i => (i < a.length ? md(B(a[i]), p) : 0n)), Bv = range(n).map(i => (i < b.length ? md(B(b[i]), p) : 0n));
  const egfMul = (x, y, k) => md(range(k + 1).reduce((v, i) => v + binom(k, i) % p * x[i] % p * y[k - i], 0n), p);
  let fact = 1n;
  if (op === "multiply") range(n).forEach(k => assert.equal(g[k], egfMul(A, Bv, k)));
  else if (op === "inv") range(n).forEach(k => assert.equal(egfMul(A, g, k), k ? 0n : 1n));
  else if (op === "exp") { if (n) assert.equal(g[0], 1n); range(n - 1).forEach(k => assert.equal(g[k + 1], egfMul(A.slice(1).concat([0n]), g, k))); }
  else if (op === "log") { if (n) assert.equal(g[0], 0n); range(n - 1).forEach(k => assert.equal(A[k + 1], egfMul(g.slice(1).concat([0n]), A, k))); }
  else range(a.length).forEach(k => { if (k) fact = fact * B(k) % p; assert.equal(g[k], op === "to_ordinary" ? md(A[k] * invm(fact, p), p) : md(A[k] * fact, p)); });
  brute++;
}
for (let t = 0; t < 40; t++) { // 係数抽出：Q·A ≡ P (mod x^n)、積の係数は全部展開した積の係数
  const mod = pick(NTT), p = B(mod);
  if (random(2)) {
    const P = ints(between(0, 8), p), Q = ints(between(1, 8), p), n = between(0, 8);
    Q[0] = S(between(1, 9));
    const A = parse(check("coefficient_extraction", {operation: "coefficients", p: P, q: Q, n, mod}).raw), prod = mulp(num(Q).map(x => md(x, p)), A, p);
    range(n).forEach(k => assert.equal(prod[k] || 0n, k < P.length ? md(B(P[k]), p) : 0n));
  } else {
    const factors = range(between(0, 5)).map(() => range(between(0, 5)).map(() => between(-9, 9))), degree = between(0, 7);
    const full = factors.reduce((acc, f) => mulp(acc, num(f).map(x => md(x, p)), p), [1n]);
    assert.equal(check("coefficient_extraction", {operation: "product", factors, degree, mod}).raw, S(full[degree] || 0n));
  }
  brute++;
}
function gcdp(a, b, p) { a = trimp(a); b = trimp(b); while (b.length) { let r = a.slice(); while (r.length >= b.length) { const f = r[r.length - 1] * invm(b[b.length - 1], p) % p, sh = r.length - b.length; b.forEach((x, i) => { r[sh + i] = md(r[sh + i] - f * x, p); }); r = trimp(r); } a = b; b = r; } return a; }
for (let t = 0; t < 40; t++) { // 有理母関数：約分は P·den = num·Q で既約、分母の定数項 1。係数・先頭の項・和・積は級数どうしの計算と同じ
  const mod = pick(NTT), p = B(mod), make = () => { const c = range(between(0, 2)).map(() => between(-3, 3)), P = range(between(0, 3)).map(() => between(-9, 9)), Q = range(between(1, 3)).map(() => between(-9, 9)); Q[0] = between(1, 5); if (c.length) c[0] = between(1, 3); const mi = (x, y) => { if (!x.length || !y.length) return []; const z = Array(x.length + y.length - 1).fill(0n); x.forEach((u, i) => y.forEach((v, j) => { z[i + j] += B(u) * B(v); })); return z; }; return c.length ? [mi(P, c), mi(Q, c)] : [num(P), num(Q)]; };
  const [P, Q] = make(), [P2, Q2] = make(), op = pick(["coefficient", "prefix", "add", "multiply"]), index = between(0, 30), count = between(0, 8);
  const input = {operation: op, p: P.map(S), q: Q.map(S), index: S(index), count, p2: P2.map(S), q2: Q2.map(S), mod};
  let out;
  try { out = check("rational_generating_function", input).raw.split(" | "); } catch (e) { assert.equal(caught(e), "EXC domain_error"); assert.equal(md(Q[0], p) * md(Q2[0], p) % p, 0n); continue; }
  const pm = x => trimp(x.map(v => md(v, p))), nu = parse(out[0]), de = parse(out[1]);
  assert.equal(de[0], 1n);
  assert.equal(gcdp(nu, de, p).length <= 1, true, "reduced");
  assert.deepEqual(trimp(mulp(pm(P), de, p)), trimp(mulp(nu, pm(Q), p)), "same fraction");
  const s1 = series(pm(P), pm(Q), 12, p);
  if (op === "coefficient") assert.equal(B(out[2]), series(pm(P), pm(Q), index + 1, p)[index]);
  else if (op === "prefix") assert.deepEqual(parse(out[2]), s1.slice(0, count));
  else {
    const s2 = series(pm(P2), pm(Q2), 12, p), h = series(parse(out[2]), parse(out[3]), 12, p);
    assert.deepEqual(h, op === "add" ? s1.map((v, i) => md(v + s2[i], p)) : mulp(s1, s2, p).slice(0, 12));
  }
  brute++;
}
for (let t = 0; t < 40; t++) { // 多項式重みの等比和：直接の和
  const mod = pick(NTT), p = B(mod), P = ints(between(0, mod === "17" ? 6 : 7), p), ratio = pick([0, 1, -1, 2, between(-100, 100)]), count = between(0, 60);
  let want = 0n, w = 1n;
  for (let k = 0; k < count; k++) { want = md(want + evalp(num(P).map(x => md(x, p)), B(k), p) * w, p); w = md(w * B(ratio), p); }
  assert.equal(check("polynomial_geometric_sum", {polynomial: P, ratio: S(ratio), count: S(count), mod}).raw, S(want));
  brute++;
}
for (let t = 0; t < 40; t++) { // Holonomic の推定：返した式は全部の行を満たし p[order] ≠ 0。なしなら、p[order] = 0 の解しかない（階数で判定）
  const mod = pick(ANY), p = B(mod), order = between(1, 3), degree = between(0, 2), len = between(order, 20);
  let s;
  if (random(2)) { s = [1n]; const c = between(1, 3); for (let i = 1; i < len; i++) s.push(md(s[i - 1] * B(i + c), p)); } else s = random(2) ? num(fromRecurrence(len, p)) : num(ints(len, p)).map(x => md(x, p));
  const cols = (order + 1) * (degree + 1), rows = len - order, input = {operation: "infer", samples: s.map(S), order, degree, mod};
  if (rows < cols - 1) { assert.throws(() => VM.run("holonomic", input), /invalid_argument/); continue; }
  const out = check("holonomic", input).raw, M = range(rows).map(r => { const row = []; for (let j = 0; j <= order; j++) for (let k = 0; k <= degree; k++) row.push(md(s[r + j] * powm(B(r), B(k), p), p)); return row; });
  if (out === "none") assert.equal(rankOf(M, p), rankOf(M.map(row => row.slice(0, cols - degree - 1)), p) + degree + 1, "holonomic none");
  else {
    const ps = out.split(" / ").map(parse);
    assert.equal(ps.length, order + 1);
    assert.ok(trimp(ps[order]).length, "p[order] ≠ 0");
    for (let r = 0; r < rows; r++) assert.equal(md(range(order + 1).reduce((v, j) => v + evalp(ps[j], B(r), p) * s[r + j], 0n), p), 0n, `holonomic row ${r}`);
  }
  brute++;
}
for (let t = 0; t < 40; t++) { // Holonomic の大きな添字：逐次に割り出した値と同じ。割れないときは p_r(t) = 0 の t がある
  const mod = pick(NTT), p = B(mod), r = between(1, 3), polys = range(r + 1).map(() => range(between(0, 3)).map(() => between(-5, 5))), initial = ints(r, p), index = between(0, mod === "998244353" ? 300 : 30);
  if (random(3)) polys[r] = [between(1, 4), between(0, 2)];
  const input = {operation: "nth", initial, p: polys, index: S(index), budget: 65536, mod};
  let got;
  try { got = check("holonomic", input).raw; } catch (e) { got = caught(e); }
  const a = num(initial).map(x => md(x, p));
  let want = null;
  for (let k = 0; a.length <= index; k++) {
    const lead = evalp(num(polys[r]), B(k), p);
    if (!lead) { want = "EXC domain_error"; break; }
    a.push(md(-range(r).reduce((v, j) => v + evalp(num(polys[j]), B(k), p) * a[k + j], 0n) * invm(lead, p), p));
  }
  if (got === "EXC length_error") assert.notEqual(mod, "998244353"); // 法 17・97 の容量（固定の例は CPP で確かめる）
  else assert.equal(got, want || S(a[index]), `holonomic nth ${JSON.stringify(input)}`);
  brute++;
}
for (let t = 0; t < 30; t++) { // Reeds–Sloane：全探索した最短の長さと同じで、観測を満たす
  const m = pick([4, 6, 8, 9]), len = between(0, 5), samples = range(len).map(() => S(between(-20, 20))), s = num(samples).map(x => md(x, B(m)));
  const c = parse(check("reeds_sloane", {samples, modulus: S(m)}).raw);
  assert.ok(c.every(x => x >= 0n && x < B(m)) && fits(s, c, B(m)), `reeds_sloane fits ${samples} mod ${m}`);
  let best = null;
  for (let L = 0; best === null; L++) for (let code = 0; code < m ** L && best === null; code++) { let x = code; const cc = range(L).map(() => { const v = B(x % m); x = Math.floor(x / m); return v; }); if (fits(s, cc, B(m))) best = L; }
  assert.equal(c.length, best, `reeds_sloane minimal ${samples} mod ${m}`);
  brute++;
}
for (let t = 0; t < 40; t++) { // SET・SEQ・CYC：g′ = f′·g、g·(1 − f) = 1、(1 − f)·g′ = f′
  const mod = pick(NTT), p = B(mod), f = ints(between(0, 7), p), n = between(0, 8), op = pick(["set", "sequence", "cycle"]);
  if (f.length) f[0] = "0";
  const g = parse(check("labelled", {operation: op, f, n, mod}).raw), F = range(n + 1).map(i => (i < f.length ? md(B(f[i]), p) : 0n));
  const der = a => a.slice(1).map((x, i) => md(x * B(i + 1), p)), one = F.map((x, i) => md((i ? 0n : 1n) - x, p));
  if (op === "set") { if (n) assert.equal(g[0], 1n); const lhs = der(g), rhs = mulp(der(F), g, p); range(n - 1).forEach(k => assert.equal(lhs[k], rhs[k] || 0n)); }
  else if (op === "sequence") { const pr = mulp(g, one, p); range(n).forEach(k => assert.equal(pr[k] || 0n, k ? 0n : 1n)); }
  else { if (n) assert.equal(g[0], 0n); const lhs = mulp(one, der(g), p), rhs = der(F); range(n - 1).forEach(k => assert.equal(lhs[k] || 0n, rhs[k])); }
  brute++;
}
for (let t = 0; t < 40; t++) { // 連続する項：逐次に延ばした a[start..start+count)
  const mod = pick(NTT), p = B(mod), d = between(1, 4), initial = ints(d, p), c = ints(d, p), start = between(0, 100), count = between(0, mod === "17" ? 7 : 10);
  const a = num(initial).map(x => md(x, p)), cc = num(c).map(x => md(x, p));
  while (a.length < start + count) a.push(md(cc.reduce((v, cj, j) => v + cj * a[a.length - 1 - j], 0n), p));
  assert.equal(check("recurrence_slice", {initial, coefficients: c, start: S(start), count, mod}).raw, a.slice(start, start + count).join(" "));
  brute++;
}

// ---- 旧ページ（polynomial_extensions）のブラウザテストが変えていた入力 ----------------------------------------
assert.equal(check("holonomic", {operation: "nth", initial: ["1"], p: [[-1, -1], [1]], index: "9", budget: 65536, mod: "998244353"}).raw, "362880");
assert.equal(check("reeds_sloane", {samples: ["0", "0", "0"], modulus: "9"}).raw, "");
assert.equal(check("labelled", {operation: "set", f: ["0", "1"], n: 5, mod: "998244353"}).raw, "1 1 499122177 166374059 291154603");
assert.equal(check("recurrence_slice", {initial: ["0", "1"], coefficients: ["1", "1"], start: "12", count: 6, mod: "998244353"}).raw, "144 233 377 610 987 1597");

// ---- 入力の誤り（図の上限・C++ の例外・選択肢）------------------------------------------------------
const R = n => Array(n).fill("1");
const ERRORS = [
  ["infer_nth", {samples: R(17), n: "1", mod: "17"}, /0〜16 個/],
  ["infer_nth", {samples: ["1"], n: "18446744073709551616", mod: "17"}, /項番号 n/],
  ["infer_nth", {samples: ["1"], n: "1", mod: "11"}, /998244353・97・17・7・5・3・2 から/],
  ["p_recursive", {initial: ["1", "1"], p: [[1], [1]], count: 3, mod: "7"}, /invalid_argument/],
  ["p_recursive", {initial: [], p: [[1]], count: 3, mod: "7"}, /invalid_argument/],
  ["p_recursive", {initial: ["1"], p: [[0, 1], [1, -1]], count: 3, mod: "7"}, /domain_error/],
  ["p_recursive", {initial: ["1"], p: [[1], [1]], count: 41, mod: "7"}, /項数 count/],
  ["egf", {operation: "multiply", a: ["1"], b: ["1"], n: 9, mod: "17"}, /length_error/],
  ["egf", {operation: "inv", a: ["0", "1"], n: 3, mod: "97"}, /domain_error/],
  ["egf", {operation: "to_ordinary", a: R(8), n: 0, mod: "7"}, /domain_error/],
  ["egf", {operation: "exp", a: ["0"], n: 3, mod: "7"}, /998244353・97・17 から/],
  ["coefficient_extraction", {operation: "coefficients", p: ["1"], q: ["0", "1"], n: 2, mod: "17"}, /domain_error/],
  ["coefficient_extraction", {operation: "coefficients", p: ["1"], q: ["1"], n: 9, mod: "17"}, /length_error/],
  ["coefficient_extraction", {operation: "product", factors: [[1, 1]], degree: 8, mod: "17"}, /length_error/],
  ["rational_generating_function", {operation: "coefficient", p: ["1"], q: ["0", "1"], index: "1", mod: "17"}, /domain_error/],
  ["rational_generating_function", {operation: "coefficient", p: ["1"], q: [], index: "1", mod: "17"}, /domain_error/],
  ["rational_generating_function", {operation: "add", p: ["1"], q: ["1", "1", "1", "1", "1"], p2: ["1"], q2: ["1", "2", "1", "1", "1"], mod: "17"}, /length_error/],
  ["polynomial_geometric_sum", {polynomial: R(7), ratio: "2", count: "5", mod: "17"}, /length_error/],
  ["polynomial_geometric_sum", {polynomial: ["1"], ratio: "2147483648", count: "5", mod: "17"}, /公比 ratio/],
  ["holonomic", {operation: "infer", samples: ["1", "2", "3"], order: 0, degree: 1, mod: "7"}, /invalid_argument/],
  ["holonomic", {operation: "infer", samples: ["1", "2", "3"], order: 1, degree: 1, mod: "7"}, /invalid_argument/],
  ["holonomic", {operation: "nth", initial: ["1"], p: [[1]], index: "3", budget: 65536, mod: "998244353"}, /invalid_argument/],
  ["holonomic", {operation: "nth", initial: ["1"], p: [[1], [0, 1]], index: "3", budget: 65536, mod: "998244353"}, /domain_error/],
  ["holonomic", {operation: "nth", initial: ["1"], p: [[-1, -1], [1]], index: "100", budget: 65536, mod: "17"}, /length_error/],
  ["holonomic", {operation: "nth", initial: ["1"], p: [[-1, -1], [1]], index: "10", budget: 0, mod: "998244353"}, /length_error/],
  ["holonomic", {operation: "nth", initial: ["1"], p: [[-1, -1], [1]], index: "5001", budget: 65536, mod: "998244353"}, /添字 index/],
  ["holonomic", {operation: "nth", initial: ["1"], p: [[-1, -1], [1]], index: "3", budget: 65536, mod: "7"}, /998244353・97・17 から/],
  ["reeds_sloane", {samples: ["1"], modulus: "0"}, /invalid_argument/],
  ["reeds_sloane", {samples: ["1"], modulus: "2000000001"}, /invalid_argument/],
  ["reeds_sloane", {samples: ["1"], modulus: "2147483648"}, /法 modulus/],
  ["labelled", {operation: "set", f: ["1"], n: 0, mod: "97"}, /domain_error/],
  ["labelled", {operation: "cycle", f: ["0", "1"], n: 9, mod: "17"}, /length_error/],
  ["labelled", {operation: "union", f: ["0"], n: 3, mod: "97"}, /構成/],
  ["recurrence_slice", {initial: ["1"], coefficients: [], start: "0", count: 3, mod: "97"}, /invalid_argument/],
  ["recurrence_slice", {initial: ["1"], coefficients: ["1"], start: "18446744073709551615", count: 2, mod: "97"}, /length_error/],
  ["recurrence_slice", {initial: ["1"], coefficients: ["1"], start: "0", count: 9, mod: "17"}, /length_error/],
  ["recurrence_slice", {initial: ["1"], coefficients: ["1"], start: "0", count: 17, mod: "998244353"}, /項数 count/],
];
for (const [id, input, pattern] of ERRORS) assert.throws(() => VM.run(id, input), pattern, `${id} ${JSON.stringify(input)}`);
assert.throws(() => VM.run("unknown_mode", {}), /未対応の図解/);
assert.equal(new Set(ERRORS.map(([id]) => id)).size, 10);

// ---- 手順の記録はそれぞれ別の値（後の手順を作るときに前の手順を書き換えない）-------------------------
function objects(x, out = new Set()) { if (x && typeof x === "object" && !out.has(x)) { out.add(x); for (const v2 of Object.values(x)) objects(v2, out); } return out; }
for (const mode of page.modes) {
  const input = copy(mode.examples[0].input), out = mode.run(input), first = JSON.stringify(out.steps);
  for (let i = 1; i < out.steps.length; i++) { const a = objects(out.steps[i - 1]); for (const o of objects(out.steps[i])) assert.ok(!a.has(o), `${mode.id}: step ${i} shares an object with step ${i - 1}`); }
  assert.equal(JSON.stringify(mode.run(input).steps), first, `${mode.id}: running twice gives the same steps`);
}

console.log(`linear_recurrence variants model: ${CPP.length} C++ fixtures, ${EXAMPLE_COUNT} examples, ${brute} brute-force checks, ${runs} runs, ${steps} steps; ok`);
