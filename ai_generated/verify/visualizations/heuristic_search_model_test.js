"use strict";
// 探索・ヒューリスティック（heuristic_search）のページの 22 件を確かめる。
// ・作業中に C++（heuristic_search/all.hpp を読み込むドライバ）で出した値（下の CPP）と比べる。作業中は同じ比較を乱択入力で
//   約 55 万件（例外を含む）行い、すべて一致した。C++ が long double で計算する値（温度の調整・近傍の重み・表引きの閾値・
//   バンディットとパラメータ調整の平均）は相対 10^−9、連続分布の値は相対 10^−15 程度（JS の Math.log と glibc の log の差）まで許す。
//   バンディットの腕の選び方は long double の丸めまで再現しているので完全に一致する。
// ・ページの例がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP）。
// ・素朴な別実装と乱択で比べる：SplitMix64 の既知の値と別実装、alias 表が表す確率（整数で正確に）、IndexSet・Undo・tabu search・
//   ビームサーチの素朴な実装、巡回路の長さの再計算、局所最適・最良値・平均の定義、並列と逐次の多点スタートの一致、
//   chokudai search が探索し尽くしたときの深さごとの最適値（総当たり）。
// ・入力の誤り、手順の形と独立性、欄の往復、旧ページの #モードの転送を確かめる。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/heuristic_search/";
global.NTModular = require("../../visualizations/number_theory_basic/modular_model.js");
for (const [name, file] of [["HSBasics", "basics_model"], ["HSAnnealing", "annealing_model"], ["HSBeam", "beam_model"]]) global[name] = require(DIR + file + ".js");
global.document = {documentElement: {dataset: {}}};
require("../../visualizations/assets/viewer.js");
const {readField} = global.Viewer;
global.Figures = {};
let page, hashSet = null;
global.Viewer = {start: p => { page = p; }};
global.location = {hash: ""};
global.history = {replaceState: (a, b, url) => { hashSet = url; }};
require(DIR + "app.js");
assert.equal(page.modes.length, 22);
assert.equal(new Set(page.modes.map(m => m.id)).size, 22);
const byId = Object.fromEntries(page.modes.map(m => [m.id, m]));
// 旧ページの #モード：annealing・beam・local は新しい名前へ
for (const [hash, want] of [["#annealing", "#simulated_annealing"], ["#beam", "#beam_search"], ["#local", "#local_search"], ["#random", null], ["#timer", null]]) {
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
const pick = a => a[random(a.length)];
const S = String;

let runs = 0, steps = 0;
function checkSteps(id, out) {
  assert.ok(out.steps.length >= 1, `${id}: steps`);
  for (const step of out.steps) {
    assert.ok(step.title && step.detail, `${id}: title and detail (${step.title})`);
    assert.ok(!/undefined|NaN|\[object/.test(step.title + step.detail + JSON.stringify(step.state)), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(step.panels.some(p => p.graph || p.geo || p.strip || p.grid), `${id}: a figure (${step.title})`);
    for (const panel of step.panels) {
      if (panel.columns) for (const row of panel.rows) assert.equal(row.length, panel.columns.length, `${id}: table row width (${panel.title})`);
      if (panel.columns && panel.hot) for (const r of panel.hot) assert.ok(Number.isInteger(r) && r >= 0 && r < panel.rows.length, `${id}: table hot ${r} (${panel.title})`);
      if (panel.graph && panel.graph.n) {
        const g = panel.graph;
        for (const [u, v] of g.edges) assert.ok(u >= 0 && v >= 0 && u < g.n && v < g.n && u !== v, `${id}: edge ${u}-${v} (${panel.title})`);
        if (g.tree) assert.equal(g.edges.length, g.n - 1, `${id}: a tree (${panel.title})`);
        for (const key of ["labels", "sub", "classes"]) if (g[key]) assert.equal(g[key].length, g.n, `${id}: graph ${key} (${panel.title})`);
      }
      if (panel.geo) for (const sgm of panel.geo.segments) assert.ok([sgm.x1, sgm.y1, sgm.x2, sgm.y2].every(Number.isFinite), `${id}: segment (${panel.title})`);
      if (panel.grid) assert.ok(panel.grid.every(r => r.length === panel.grid[0].length), `${id}: grid width (${panel.title})`);
      if (panel.strip && panel.hot) for (const i of panel.hot) assert.ok(i >= 0 && i < panel.strip.length, `${id}: strip hot ${i} (${panel.title})`);
      if (panel.strip && panel.labels) assert.equal(panel.labels.length, panel.strip.length, `${id}: strip labels (${panel.title})`);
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
// C++ が long double で計算する値は相対 10^−9、連続分布は相対 10^−14 まで許す（ほかは同じ double であること）
const LOOSE = {distribution_sampling: 1e-14, temperature_control: 1e-9, neighborhood_manager: 1e-9, fast_annealing_acceptance: 1e-9, multi_armed_bandit: 1e-9, parameter_tuning: 1e-9};
const NUM = /^[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?$|^[-+]?inf$/;
function same(id, got, want) {
  if (got === want) return true;
  const inf = x => x.replace(/Infinity/g, "inf");
  const a = inf(got).split(/[|;, ]/), b = inf(want).split(/[|;, ]/);
  if (a.length !== b.length) return false;
  return a.every((x, i) => {
    if (x === b[i]) return true;
    if (!NUM.test(x) || !NUM.test(b[i])) return false;
    const p = Number(x), q = Number(b[i]);
    if (p === q) return true; // 同じ double（C++ は 17 桁、JS は最短の表記）
    return LOOSE[id] !== undefined && Math.abs(p - q) <= LOOSE[id] * Math.max(1, Math.abs(p), Math.abs(q));
  });
}

// ---- C++ の出力（作業中の乱択比較から、関数ごとに答え 3〜6 件と例外の種類ごとに 1 件を選んだもの）---------------------------
// 値の列は driver の書式：「|」「;」で区切る。焼きなましの仲間は「最良の状態 最良値 現在の状態 現在の値 反復 評価 採用 終了理由|現在の状態の推移」。
// C++ の例外は「EXC 種類」。
const CPP = [
  ["random",{"seed":"265385295","calls":["real",["uniform","3"],["uniform","3"],["integer","-7","4"],["integer","-19","-13"],"raw",["integer","15","24"],["shuffle","0"],"raw",["shuffle","12"],["uniform","3"]]},"7213617084898620;1;1;3;-13;4161314077700451541;16;;7742312811434722858;5 8 7 11 0 6 1 3 4 2 10 9;0"],
  ["random",{"seed":"291256436","calls":["raw","real"]},"3136468655041089446;2726587026230172"],
  ["random",{"seed":"852394447","calls":[]},""],
  ["random",{"seed":"727081462","calls":["real",["uniform","18446744073709551615"],["uniform","9"],["shuffle","14"],["integer","-9223372036854775808","9223372036854775807"],"real",["shuffle","2"],["shuffle","4"],["integer","8","33"],["uniform","9223372036854775809"],"raw"]},"3214200876898994;11980604989774868123;0;1 3 7 0 13 9 2 8 5 4 11 12 6 10;-7341340409661536386;5408436179972646;0 1;0 3 2 1;19;5492696770787292495;14996316170819864037"],
  ["random",{"seed":"511956588","calls":[["shuffle","11"],["shuffle","16"],["uniform","9223372036854775809"],["uniform","9223372036854775809"],"real","raw","real","raw",["uniform","10"],"raw"]},"1 2 9 5 3 4 10 7 0 8 6;6 11 8 13 10 9 1 15 2 4 0 7 14 5 12 3;6023106577525690374;6337077741855677072;8869832965273351;13254639342265048807;1945993042188248;7009406693336256030;8;2212579442489980995"],
  ["random",{"seed":"699236122","calls":["raw",["integer","-11","-8"],"raw",["shuffle","9"],["integer","-2","2"],"real","raw",["integer","-9223372036854775808","9223372036854775807"],["integer","-1","18"],"raw"]},"5995998050978855852;-10;13121835751866273878;6 4 8 2 5 3 1 0 7;-1;1528960486410513;4622767098330591398;-8285628857445914106;7;3736865877701282227"],
  ["random",{"seed":"880076322","calls":[["integer","-20","-21"],["uniform","8"],["uniform","9223372036854775809"],"raw"]},"EXC invalid_argument"],
  ["timer",{"limit":"10","ops":["reset"]},"0 10 0 0;0 10 0 0"],
  ["timer",{"limit":"inf","ops":[["advance","0"]]},"0 inf 0 0;0 inf 0 0"],
  ["timer",{"limit":"1","ops":[["advance","0.25"],["advance","1"],["advance","0.5"],["reset","0"],"reset",["reset","-1"],"reset",["advance","0.5"]]},"EXC invalid_argument"],
  ["timer",{"limit":"1.5","ops":[["advance","0.5"],["advance","2.75"],"reset"]},"0 1.5 0 0;0.5 1 0 0.33333333333333331;3.25 0 1 1;0 1.5 0 0"],
  ["timer",{"limit":"10","ops":[["advance","0"],["reset","0"],["advance","2.75"],["advance","2.75"],"reset",["advance","0"],["advance","0.25"],["reset","2"]]},"0 10 0 0;0 10 0 0;0 0 1 1;2.75 0 1 1;5.5 0 1 1;0 0 1 1;0 0 1 1;0.25 0 1 1;0 2 0 0"],
  ["timer",{"limit":"1.5","ops":["reset",["reset","2"],["advance","0.5"],["advance","1"],["advance","1"],["advance","1"],["advance","0.5"],"reset",["advance","2.75"],["advance","2.75"]]},"0 1.5 0 0;0 1.5 0 0;0 2 0 0;0.5 1.5 0 0.25;1.5 0.5 0 0.75;2.5 0 1 1;3.5 0 1 1;4 0 1 1;0 2 0 0;2.75 0 1 1;5.5 0 1 1"],
  ["timer",{"limit":"10","ops":[["advance","0"],["advance","0"]]},"0 10 0 0;0 10 0 0;0 10 0 0"],
  ["distribution_sampling",{"method":"truncated","params":"-1 0 0","count":"20","seed":"59200177"},"EXC invalid_argument"],
  ["distribution_sampling",{"method":"truncated","params":"2 0 3","count":"10","seed":"398400518"},"0.18677868469690084 0.87804064792805159 0.23731292648928243 0.68906446044475389 0.033911712652994405 1.1862346289085819 0.049359760533909218 0.25663447437948839 0.21001868297222351 0.14717471177562716"],
  ["distribution_sampling",{"method":"alias","weights":"9 5 5 1 0 4 5 3","count":"15","seed":"268546242"},"32 16 8 8 0 0 0 24|0 0 1 0 6 2 5 6|6 5 1 0 1 0 0 6 5 7 0 3 0 6 2"],
  ["distribution_sampling",{"method":"exponential","params":"0.5","count":"18","seed":"18446744073709551615"},"0.22422670680984846 0.18292134942349733 3.0329704468824308 1.7055314665799644 0.6974967448401862 0.38554003919541091 0.11819602914510371 2.761190418508173 0.52400087179507671 8.8156998000455751 8.4757904044358181 0.43015706631684208 9.929881103317264 0.28891445638903468 3.1384449122268836 0.78455627257551297 1.7914193543058845 3.299817611447101"],
  ["distribution_sampling",{"method":"exponential","params":"2","count":"2","seed":"119333909"},"0.064344254667567685 0.03608188370385388"],
  ["distribution_sampling",{"method":"normal","params":"10 0","count":"0","seed":"60017476"},""],
  ["distribution_sampling",{"method":"normal","params":"-3.5 0","count":"6","seed":"988677498"},"-3.5 -3.5 -3.5 -3.5 -3.5 -3.5"],
  ["distribution_sampling",{"method":"without_replacement","weights":"4 2.228","count":"1","seed":"295859013"},"0"],
  ["distribution_sampling",{"method":"normal","params":"-3.5 2","count":"12","seed":"18446744073709551615"},"-2.6922036579115827 -3.9943398597604349 -6.6156229714592651 -1.9428310023491162 -2.7447605395000556 -4.9898323183044786 -3.5061729655678766 -2.8124347223161186 -2.0564803295558978 -3.3893001887027001 -1.4768570367264098 -8.9598584384487339"],
  ["distribution_sampling",{"method":"exponential","params":"2","count":"16","seed":"605825288"},"0.56564719210474135 0.13974652929320588 0.47516446339979401 0.200083610903314 0.3033012324704038 0.75520267361447257 0.044859660638331023 0.18291897449507308 2.0151571660422229 0.053523746980584638 0.097929390955525303 0.28940162784132389 0.51468930768697796 1.3356322688575335 0.62620965643314286 0.075294575817025242"],
  ["distribution_sampling",{"method":"alias","weights":"4 18446744073709551615 0 1 3","count":"5","seed":"38285140"},"EXC overflow_error"],
  ["distribution_sampling",{"method":"alias","weights":"0 1 0 0 0 0 0","count":"4","seed":"643789821"},"0 1 0 0 0 0 0|1 1 1 1 1 1 1|1 1 1 1"],
  ["distribution_sampling",{"method":"alias","weights":"9 5 9 0","count":"10","seed":"986570076"},"23 20 13 0|0 0 0 2|2 0 1 2 0 2 0 0 2 0"],
  ["distribution_sampling",{"method":"without_replacement","weights":"4.097 0 2.110 3","count":"2","seed":"371591756"},"2 0"],
  ["distribution_sampling",{"method":"truncated","params":"2 0.5 3","count":"1","seed":"194909261"},"0.57491621473257382"],
  ["distribution_sampling",{"method":"without_replacement","weights":"2 0.289 5 2.407 0 1.700 8","count":"1","seed":"533476927"},"2"],
  ["distribution_sampling",{"method":"truncated","params":"2 0 3","count":"13","seed":"836474812"},"0.79033327761964989 0.028723009424944136 0.052224558475026141 0.16307983528797476 0.5518040797799747 0.051749410086983361 0.16524677565111409 0.4227423440526088 0.43335230460374452 0.050514171617263758 0.4722582827729544 0.97603329208795764 1.4262538439277532"],
  ["index_set",{"universe":"14","ops":["sample",["position","4"]],"seed":"485977394"},"none;-1|"],
  ["index_set",{"universe":"16","ops":[["erase","15"],["insert","0"],["insert","7"],["insert","15"],["erase","9"],["erase","14"],["erase","12"],["insert","15"],["at","1"],["erase","12"],["insert","13"],["at","1"]],"seed":"0"},"0;1;1;1;0;0;0;0;7;0;1;7|0 7 15 13"],
  ["index_set",{"universe":"0","ops":[["erase","0"],["position","0"],["insert","0"],["position","0"],["insert","0"],["insert","0"],["insert","0"],["insert","0"],["insert","0"]],"seed":"316303478"},"EXC out_of_range"],
  ["index_set",{"universe":"10","ops":[["insert","6"],"sample",["insert","7"],"clear"],"seed":"535855090"},"1;6;1;-|"],
  ["index_set",{"universe":"5","ops":[["insert","1"],"clear","clear","sample","sample",["erase","0"],["insert","2"],["insert","1"],["insert","2"]],"seed":"830083925"},"1;-;-;none;none;0;1;1;0|2 1"],
  ["index_set",{"universe":"13","ops":[["contains","0"],["position","0"],["insert","6"],["contains","10"],["erase","3"],"clear",["insert","0"],["insert","11"],["position","0"],["contains","1"],["contains","5"],["insert","3"],["insert","8"],["contains","2"],["erase","2"],"sample"],"seed":"394387695"},"0;-1;1;0;0;-;1;1;0;0;0;1;1;0;0;0|0 11 3 8"],
  ["index_set",{"universe":"12","ops":["sample",["insert","6"],"sample",["insert","11"],["at","1"],"sample",["insert","2"],"clear",["position","6"]],"seed":"214054611"},"none;1;6;1;11;6;1;-;-1|"],
  ["index_set",{"universe":"-4","ops":[["position","0"],"sample",["at","0"],"sample","clear",["erase","-1"],["position","0"]],"seed":"939395033"},"EXC invalid_argument"],
  ["zobrist_hash",{"positions":"11","values":"4","seed":"991398111","state":"0 3 3 2 3 1 0 1 1 3 0","ops":[["change","10","0"],["change","2","3"],["change","2","0"],["change","3","1"],["change","1","3"],["change","6","3"],["change","9","3"]]},"2281568700787150430;2281568700787150430;2281568700787150430;6223255883369139717;15131240254449932238;15131240254449932238;11982251314878220269;11982251314878220269|11982251314878220269"],
  ["zobrist_hash",{"positions":"8","values":"10","seed":"852950686","state":"7 4 2 9 5 3 4 7","ops":[["change","1","2"],["change","4","5"],["change","5","1"],["change","1","8"],["change","5","4"],["change","1","8"],["change","5","2"],["change","2","5"]]},"5831690947541461128;706077313304914209;706077313304914209;16669855890134267041;2370023584798021216;168772448666885622;168772448666885622;726923748849830682;3088139615598874656|3088139615598874656"],
  ["zobrist_hash",{"positions":"12","values":"16","seed":"302011761","state":"4 11 1 3 14 0 1 13 5 4 6 8","ops":[["change","9","7"],["change","9","14"],["change","1","15"],["change","10","8"],["change","6","14"],["change","8","1"]]},"6939897220984476622;7569461376459746060;13686001912131751130;6728145705912554292;4089303389225496930;13943591506587419978;14486903762313003680|14486903762313003680"],
  ["zobrist_hash",{"positions":"10","values":"12","seed":"939130332","state":"4 1 11 6 0 11 5 1 10 7","ops":[["change","3","5"],["change","8","11"]]},"10015003445391096644;5269466413891575940;12806729742422472148|12806729742422472148"],
  ["zobrist_hash",{"positions":"13","values":"9","seed":"375169139","state":"1 1 3 4 1 0 -1 6 0 5 4 0 7","ops":[["change","5","1"],["change","0","2"],["change","4","7"],["change","7","1"],["change","8","3"],["change","6","6"],["change","10","5"]]},"EXC out_of_range"],
  ["zobrist_hash",{"positions":"12","values":"8","seed":"48587903","state":"0 6 2 6 7 2 3 0 4 7 6 0","ops":[["change","11","2"],["change","7","6"],["change","4","5"],["change","5","3"],["change","8","3"],["change","3","3"]]},"8371404119205440527;3186265710916282149;3658787886664350880;11960275161243405517;10253386494555102998;10667738607849644750;17985676384702025725|17985676384702025725"],
  ["zobrist_hash",{"positions":"15","values":"10","seed":"736690671","state":"1 4 3 9 5 3 4 6 4 3 2 0 8 8 6","ops":[["change","0","5"],["change","13","6"],["change","2","6"],["change","9","9"],["change","7","8"],["change","11","0"],["change","2","6"],["change","0","8"]]},"419625981507462703;7495915905237429899;16589584861139100557;11589609496832880636;8242302814977202078;9587957253025541803;9587957253025541803;9587957253025541803;2482635881179993284|2482635881179993284"],
  ["zobrist_hash",{"positions":"14","values":"0","seed":"139474254","state":"0 0 0 0 0 0 0 0 0 0 0 0 0 0","ops":[["change","7","0"],["change","1","0"],["change","11","0"],["change","8","0"]]},"EXC invalid_argument"],
  ["undo_manager",{"array":"0 3 -5 2 1","ops":[["set","1","-7"],"begin","commit",["set","4","-6"],["set","4","-2"],"undo","undo",["set","0","-4"],["set","4","7"]]},"0,-7,-5,2,1:1;0,-7,-5,2,1:1;0,-7,-5,2,-6:2;0,-7,-5,2,-2:3;0,-7,-5,2,-6:2;0,-7,-5,2,1:1;-4,-7,-5,2,1:2;-4,-7,-5,2,7:3"],
  ["undo_manager",{"array":"4 9 6 8","ops":[["set","2","-2"],"begin","clear","abort",["set","0","-3"],["set","2","4"],["set","1","1"],["set","1","-5"],"snapshot","snapshot",["set","2","6"],"clear","undo","undo"]},"EXC logic_error"],
  ["undo_manager",{"array":"-9 9 -5 1 3 5 2 -4","ops":["undo","snapshot","undo",["set","0","-3"],"snapshot",["set","1","-9"]]},"EXC out_of_range"],
  ["undo_manager",{"array":"7 -5 6 4","ops":[["set","1","-7"],["set","0","-1"],["set","0","-1"],["set","0","-8"],["set","2","2"]]},"7,-7,6,4:1;-1,-7,6,4:2;-1,-7,6,4:3;-8,-7,6,4:4;-8,-7,2,4:5"],
  ["undo_manager",{"array":"6 -2 8","ops":["snapshot"]},"6,-2,8:0"],
  ["undo_manager",{"array":"2","ops":[["set","0","-4"],"begin","commit",["set","0","0"],"undo","undo","begin",["set","0","6"],["set","0","-9"],["set","0","2"],"begin","begin","abort","commit","commit"]},"-4:1;-4:1;0:2;-4:1;2:0;6:1;-9:2;2:3;2:3;2:3;2:3"],
  ["undo_manager",{"array":"-4","ops":[["set","0","-5"],"clear","begin",["set","0","3"],"abort"]},"-5:1;-5:0;3:1;-5:0"],
  ["undo_manager",{"array":"3 -8 9 3","ops":[["set","1","-2"],["set","2","1"],"clear","begin","commit"]},"3,-2,9,3:1;3,-2,1,3:2;3,-2,1,3:0;3,-2,1,3:0"],
  ["undo_manager",{"array":"-3 -6 -8","ops":["snapshot",["set","2","-8"],["set","1","5"],"snapshot",["set","0","7"],["set","2","-7"],"snapshot","clear","begin","commit",["rollback","2"],"undo",["set","0","-7"]]},"EXC invalid_argument"],
  ["local_search",{"scores":"13 1 9 12","start":"3","reach":"2","mode":"first","goal":"minimize","iterations":"0"},"3 12 3 12 0 1 0 iteration_limit|"],
  ["local_search",{"scores":"4","start":"0","reach":"1","mode":"best","goal":"maximize","iterations":"3"},"0 4 0 4 1 1 0 local_optimum|"],
  ["local_search",{"scores":"9 -7 -13 -1","start":"3","reach":"2","mode":"first","goal":"maximize","iterations":"16"},"3 -1 3 -1 1 3 0 local_optimum|"],
  ["local_search",{"scores":"4 20 -14 -3 -15 -7 -20 1","start":"6","reach":"2","mode":"best","goal":"minimize","iterations":"1"},"6 -20 6 -20 1 4 0 local_optimum|"],
  ["local_search",{"scores":"-1 -16 -20 12 -3","start":"3","reach":"2","mode":"first","goal":"minimize","iterations":"20"},"2 -20 2 -20 2 6 1 local_optimum|2"],
  ["local_search",{"scores":"-5 19 0 1","start":"2","reach":"3","mode":"best","goal":"maximize","iterations":"14"},"1 19 1 19 2 7 1 local_optimum|1"],
  ["simulated_annealing",{"scores":"20","start":"0","reach":"3","seed":"1","iterations":"34","start_temperature":"0.1","end_temperature":"0.01","cooling":"geometric","goal":"maximize"},"0 20 0 20 34 35 34 iteration_limit|0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["simulated_annealing",{"scores":"-12 16 -9 12 10 6","start":"3","reach":"3","seed":"833661009","iterations":"29","start_temperature":"10","end_temperature":"10","cooling":"geometric","goal":"minimize"},"0 -12 2 -9 29 30 8 iteration_limit|5 5 3 5 5 3 5 2 2 2 0 0 0 0 0 0 0 0 0 0 2 2 2 2 2 2 2 2 2"],
  ["simulated_annealing",{"scores":"6","start":"0","reach":"2","seed":"51652866","iterations":"6","start_temperature":"1","end_temperature":"0.5","cooling":"linear","goal":"minimize"},"0 6 0 6 6 7 6 iteration_limit|0 0 0 0 0 0"],
  ["simulated_annealing",{"scores":"6","start":"0","reach":"1","seed":"980639376","iterations":"4","start_temperature":"1","end_temperature":"10","cooling":"geometric","goal":"minimize"},"0 6 0 6 4 5 4 iteration_limit|0 0 0 0"],
  ["simulated_annealing",{"scores":"-14 -10 7 3","start":"2","reach":"2","seed":"88118992","iterations":"21","start_temperature":"0.5","end_temperature":"0.1","cooling":"linear","goal":"maximize"},"2 7 2 7 21 22 0 iteration_limit|2 2 2 2 2 2 2 2 2 2 2 2 2 2 2 2 2 2 2 2 2"],
  ["simulated_annealing",{"scores":"7 -19 -5 0 -14 -10 9 8 -18","start":"1","reach":"3","seed":"605736458","iterations":"17","start_temperature":"0.01","end_temperature":"10","cooling":"geometric","goal":"maximize"},"0 7 0 7 17 18 2 iteration_limit|2 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0"],
  ["simulated_annealing",{"scores":"3 -1 8 18 -2 -14 -10 -4 15","start":"7","reach":"3","seed":"885216736","iterations":"40","start_temperature":"3.7","end_temperature":"-1","cooling":"linear","goal":"maximize"},"EXC invalid_argument"],
  ["tabu_search",{"scores":"-11 15 14 -8 -14 13 3 2","start":"1","reach":"1","tenure":"3","iterations":"24","goal":"maximize"},"1 15 7 2 7 14 6 exhausted|2 3 4 5 6 7"],
  ["tabu_search",{"scores":"-20 -10 11 -16 -17 -7 11 20 19 2 -8","start":"7","reach":"2","tenure":"1","iterations":"7","goal":"maximize"},"7 20 8 19 7 29 7 iteration_limit|8 7 8 7 8 7 8"],
  ["tabu_search",{"scores":"-8 -12 -9 -13 -1 -4 6 8 -18 -8 -20 20","start":"5","reach":"1","tenure":"1","iterations":"14","goal":"minimize"},"3 -13 3 -13 14 29 14 iteration_limit|4 3 2 3 2 3 2 3 2 3 2 3 2 3"],
  ["tabu_search",{"scores":"-20 -16 -14 -5 9 -11 -13 -7","start":"4","reach":"3","tenure":"1","iterations":"16","goal":"maximize"},"4 9 4 9 16 97 16 iteration_limit|3 4 3 4 3 4 3 4 3 4 3 4 3 4 3 4"],
  ["tabu_search",{"scores":"2 19","start":"0","reach":"2","tenure":"5","iterations":"11","goal":"maximize"},"1 19 1 19 2 3 1 exhausted|1"],
  ["tabu_search",{"scores":"11 8","start":"1","reach":"3","tenure":"1","iterations":"8","goal":"minimize"},"1 8 1 8 8 9 8 iteration_limit|0 1 0 1 0 1 0 1"],
  ["tsp_neighborhood",{"points":[["-46","-12"],["-6","-3"],["37","18"],["20","-1"]],"tour":"1 0 3 2","ops":[["2opt","1","4"],["oropt","2","2","0"],["2opt","4","4"]]},"181;0 181 1,2,3,0;48 229 1,3,0,2;0 229 1,3,0,2"],
  ["tsp_neighborhood",{"points":[["34","34"],["-9","-2"],["-48","3"],["8","-44"],["-33","9"],["45","-11"],["44","-43"],["46","-26"]],"tour":"2 7 4 5 0 1 3 6","ops":[]},"551"],
  ["tsp_neighborhood",{"points":[["40","6"],["-35","-36"],["-40","-44"],["-14","-12"],["25","11"],["3","-21"],["-30","-14"]],"tour":"6 3 1 5 0 2 4","ops":[["2opt","5","5"],["2opt","1","5"],["2opt","0","1"],["oropt","3","2","5"],["oropt","0","2","5"],["oropt","1","4","0"],["2opt","5","6"],["oropt","6","1","3"],["oropt","4","1","1"],["2opt","7","7"]]},"374;0 374 6,3,1,5,0,2,4;4 378 6,0,5,1,3,2,4;0 378 6,0,5,1,3,2,4;-64 314 6,0,5,2,1,3,4;-80 234 5,2,1,3,6,0,4;0 234 5,2,1,3,6,0,4;0 234 5,2,1,3,6,0,4;80 314 5,2,1,3,4,6,0;63 377 5,2,4,1,3,6,0;0 377 5,2,4,1,3,6,0"],
  ["tsp_neighborhood",{"points":[["41","31"]],"tour":"0","ops":[["oropt","0","1","1"],["2opt","0","1"],["2opt","0","1"],["2opt","1","1"],["oropt","0","0","0"],["2opt","0","0"],["oropt","0","1","1"],["2opt","1","1"],["2opt","0","1"]]},"EXC invalid_argument"],
  ["tsp_neighborhood",{"points":[["27","-24"],["14","-47"],["25","-35"],["34","34"],["-33","-2"],["-11","42"],["43","24"]],"tour":"0 2 6 4 3 1 5","ops":[["oropt","0","5","5"],["2opt","4","6"],["oropt","3","4","2"],["2opt","6","7"],["oropt","3","3","0"],["2opt","1","6"],["oropt","4","1","2"],["oropt","3","4","2"],["oropt","0","4","5"]]},"480;-87 393 1,0,2,6,4,3,5;-64 329 1,0,2,6,3,4,5;0 329 1,0,2,6,3,4,5;0 329 1,0,2,6,3,4,5;89 418 1,6,3,4,0,2,5;-89 329 1,2,0,4,3,6,5;61 390 1,2,0,3,4,6,5;0 390 1,2,0,3,4,6,5;-53 337 4,6,1,2,0,3,5"],
  ["tsp_neighborhood",{"points":[["46","-18"],["-48","22"],["-19","-17"],["-13","1"],["22","-34"],["-23","-3"],["-49","-14"]],"tour":"4 1 0 2 3 6 5","ops":[["2opt","2","3"],["oropt","0","2","4"]]},"398;0 398 4,1,0,2,3,6,5;-40 358 0,2,3,4,1,6,5"],
  ["tsp_neighborhood",{"points":[["41","37"],["7","-26"],["13","34"],["27","13"]],"tour":"1 2 3 0","ops":[["2opt","0","2"],["2opt","1","3"],["2opt","1","3"],["oropt","3","1","1"],["2opt","0","3"],["2opt","1","3"],["2opt","4","4"],["oropt","1","2","0"],["oropt","0","3","3"],["oropt","3","1","0"],["oropt","1","1","0"]]},"185;-25 160 2,1,3,0;9 169 2,3,1,0;-9 160 2,1,3,0;25 185 2,1,0,3;0 185 0,1,2,3;-25 160 0,2,1,3;0 160 0,2,1,3;0 160 0,2,1,3;0 160 0,2,1,3;25 185 0,3,2,1;0 185 0,3,2,1"],
  ["tsp_neighborhood",{"points":[["-8","42"],["39","-42"],["-16","-25"]],"tour":"1 0 2","ops":[["2opt","0","3"],["oropt","2","1","0"],["oropt","2","1","1"],["2opt","2","2"],["2opt","2","2"],["oropt","0","2","2"],["2opt","3","0"],["2opt","3","3"],["oropt","2","1","3"],["2opt","0","2"]]},"EXC out_of_range"],
  ["incremental_score",{"points":[["-15","-29"],["-12","25"],["-12","23"],["9","-1"],["42","22"],["16","50"],["-4","-36"]],"tour":"2 3 6 5 4 1 0","seed":"837148074","iterations":"25","start_temperature":"0.5","end_temperature":"100","cooling":"linear"},"223 356 25 26 21|2 5 4 3 6 0 1|0 2 4 5 6 3 1"],
  ["incremental_score",{"points":[["-32","-6"]],"tour":"0","seed":"33487284","iterations":"39","start_temperature":"0.01","end_temperature":"1.5","cooling":"geometric"},"0 0 39 40 39|0|0"],
  ["incremental_score",{"points":[["-29","38"],["13","-35"],["-46","24"],["-18","-37"],["11","-27"],["30","-41"],["-24","-50"]],"tour":"6 2 0 5 3 4 1","seed":"706193136","iterations":"27","start_temperature":"100","end_temperature":"100","cooling":"geometric"},"288 327 27 28 21|6 2 0 3 4 5 1|3 5 0 2 6 4 1"],
  ["incremental_score",{"points":[["-24","26"],["28","-21"],["-45","-35"],["-26","34"],["-35","10"],["17","-37"],["35","-25"]],"tour":"6 3 4 5 0 2 1","seed":"751943843","iterations":"36","start_temperature":"1.5","end_temperature":"10","cooling":"linear"},"242 242 36 37 10|6 5 2 4 3 0 1|6 1 0 3 4 2 5"],
  ["incremental_score",{"points":[["-28","15"],["20","5"],["41","-41"],["10","27"],["33","-36"],["-36","-44"],["13","-46"],["43","14"]],"tour":"0 6 2 1 7 5 4 3","seed":"224742702","iterations":"35","start_temperature":"0.5","end_temperature":"0.5","cooling":"linear"},"284 284 35 36 8|0 3 1 7 2 4 6 5|0 3 1 7 2 4 6 5"],
  ["incremental_score",{"points":[["-27","-27"],["35","-5"],["-15","40"],["5","13"],["-35","12"],["21","8"],["-19","24"],["36","42"]],"tour":"0 4 2 1 3 5 7 6","seed":"863251570","iterations":"5","start_temperature":"5","end_temperature":"5","cooling":"geometric"},"340 340 5 6 3|0 4 2 1 3 5 7 6|0 4 2 1 3 5 7 6"],
  ["incremental_score",{"points":[["-31","45"],["6","41"],["-2","3"]],"tour":"0 2 1","seed":"18446744073709551615","iterations":"8","start_temperature":"0","end_temperature":"0.01","cooling":"linear"},"EXC invalid_argument"],
  ["fast_annealing_acceptance",{"bits":"5","points":[["-19","16"],["45","-36"]],"tour":"1 0","seed":"837292235","iterations":"7","start_temperature":"0.1","end_temperature":"1","cooling":"geometric"},"164 164 7 8 7|1 0|0 1|4.1588830833596719 0.015748356968139169 0.015625"],
  ["fast_annealing_acceptance",{"bits":"6","points":[["-16","1"],["-36","-4"],["-29","40"],["24","45"],["-48","13"]],"tour":"3 4 0 2 1","seed":"762753845","iterations":"13","start_temperature":"1.5","end_temperature":"0.01","cooling":"linear"},"187 187 13 14 6|1 0 3 2 4|1 0 3 2 4|4.8520302639196172 0.0078431774610258929 0.0078125"],
  ["fast_annealing_acceptance",{"bits":"25","points":[["-10","19"]],"tour":"0","seed":"775964433","iterations":"6","start_temperature":"3.7","end_temperature":"5","cooling":"linear"},"EXC invalid_argument"],
  ["fast_annealing_acceptance",{"bits":"4","points":[["-40","-45"],["-28","41"],["-25","27"],["31","36"],["8","-30"],["-38","47"],["44","5"]],"tour":"4 5 0 1 3 6 2","seed":"385366572","iterations":"27","start_temperature":"2","end_temperature":"100","cooling":"linear"},"385 453 27 28 19|1 3 6 2 4 0 5|4 2 5 0 1 6 3|3.4657359027997265 0.031748698314580301 0.03125"],
  ["fast_annealing_acceptance",{"bits":"4","points":[["-23","-4"],["33","12"],["24","-44"]],"tour":"0 1 2","seed":"435987559","iterations":"20","start_temperature":"1","end_temperature":"2","cooling":"linear"},"177 177 20 21 20|0 1 2|0 2 1|3.4657359027997265 0.031748698314580301 0.03125"],
  ["fast_annealing_acceptance",{"bits":"6","points":[["-5","-16"],["-16","-35"],["12","-47"],["-50","13"],["33","12"],["-35","19"],["-20","28"]],"tour":"5 1 6 3 0 2 4","seed":"750299095","iterations":"27","start_temperature":"1.5","end_temperature":"5","cooling":"geometric"},"290 304 27 28 12|0 4 5 6 3 1 2|0 4 5 6 3 2 1|4.8520302639196172 0.0078431774610258929 0.0078125"],
  ["fast_annealing_acceptance",{"bits":"11","points":[["28","38"],["20","-5"],["16","9"],["-5","-41"]],"tour":"3 2 1 0","seed":"432303128","iterations":"38","start_temperature":"3.7","end_temperature":"1.5","cooling":"geometric"},"173 173 38 39 29|1 3 2 0|1 3 2 0|8.3177661667193437 0.00024417043217391446 0.000244140625"],
  ["temperature_control",{"method":"controller","temperature":"10","target":"0.1","gain":"2","minimum":"1e-3","maximum":"50","ops":[["observe","1","1"],["observe","1","1"],["observe","1","1"],"update",["observe","1","0"]]},"1;2;3;1.6529888822158654;1"],
  ["temperature_control",{"method":"calibrate","losses":"1e-3 12345.5 15.509 95","target":"0.01"},"0.00031066746727980591"],
  ["temperature_control",{"method":"calibrate","losses":"99 19.210 12 53 1e-3 35 43 12345.5","target":"0.01"},"0.00039592535098871605"],
  ["temperature_control",{"method":"controller","temperature":"0.5","target":"0.5","gain":"0","minimum":"0.01","maximum":"20","ops":["update",["observe","0","0"],"update",["observe","0","1"],["observe","1","0"],"update",["observe","1","0"],["observe","0","1"],["observe","1","1"],["observe","1","0"],"update","update","update",["observe","1","1"]]},"0.5;0;0.5;0;1;0.5;1;1;2;3;0.5;0.5;0.5;1"],
  ["temperature_control",{"method":"controller","temperature":"100","target":"0.3","gain":"2","minimum":"0.5","maximum":"1000","ops":[["observe","0","0"],["observe","1","1"],["observe","1","1"],"update","update","update",["observe","0","1"],"update",["observe","0","1"],["observe","0","1"],["observe","1","1"],["observe","1","0"],"update","update","update"]},"0;1;2;24.659696394160648;24.659696394160648;24.659696394160648;0;24.659696394160648;0;0;1;2;16.529888822158654;16.529888822158654;16.529888822158654"],
  ["temperature_control",{"method":"calibrate","losses":"25 42.846 1e-3 2.738 12345.5 94","target":"0.01"},"0.00035544046023668175"],
  ["temperature_control",{"method":"controller","temperature":"100","target":"0.1","gain":"0","minimum":"0.5","maximum":"50","ops":[["observe","1","0"]]},"EXC invalid_argument"],
  ["neighborhood_manager",{"method":"manager","weights":"0.1 0 0.3","ops":[["set","1","0"],"select","select","select",["observe","1","1","0"]],"seed":"569682938"},"0.4;2;2;2;-|0,0,0 1,1,0 0,0,0"],
  ["neighborhood_manager",{"method":"managed","scores":"17 4 11 -5 17 15 4","start":"2","moves":"4 1 1 3","weights":"0.3 0.1 2.64 4","seed":"0","iterations":"19","start_temperature":"0.5","end_temperature":"10","cooling":"geometric","goal":"minimize"},"3 -5 3 -5 19 20 3 iteration_limit|2 2 1 1 1 1 1 1 1 1 1 1 1 1 0 3 3 3 3|0,0,0 1,0,0 10,2,1 8,1,1"],
  ["neighborhood_manager",{"method":"manager","weights":"0 0.1 0.3","ops":[["set","1","2.5"],"select",["observe","2","0","0"],["observe","2","1","1"],["observe","0","0","0"],["observe","2","1","0"],["observe","0","1","1"],["observe","1","1","1"],"select","select","select","select","select",["adapt","1","0"]],"seed":"907906"},"2.8;1;-;-;-;-;-;-;1;1;1;1;1;0,0.66666666666666667,0.4|2,1,1 1,1,1 3,2,1"],
  ["neighborhood_manager",{"method":"managed","scores":"-11","start":"0","moves":"1 3","weights":"3 0.1","seed":"933715260","iterations":"17","start_temperature":"10","end_temperature":"1","cooling":"geometric","goal":"maximize"},"0 -11 0 -11 17 18 17 iteration_limit|0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0|17,17,0 0,0,0"],
  ["neighborhood_manager",{"method":"managed","scores":"-5 -1 0","start":"0","moves":"4","weights":"0.3","seed":"564683853","iterations":"17","start_temperature":"10","end_temperature":"0.01","cooling":"linear","goal":"minimize"},"0 -5 0 -5 17 18 17 iteration_limit|0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0|17,17,0"],
  ["neighborhood_manager",{"method":"manager","weights":"0.1 4","ops":["select",["adapt","0.5","0.2"],"select"],"seed":"946176149"},"1;0.5,0.5;1|0,0,0 0,0,0"],
  ["neighborhood_manager",{"method":"manager","weights":"1.44 2.03 3 1","ops":["select",["observe","2","1","1"],"select",["adapt","2","0"],"select","select",["adapt","2","0.01"],["adapt","0.5","0.01"],["set","2","2.5"],"select",["observe","4","0","0"],"select","select",["adapt","0.5","0.2"],"select",["observe","1","1","0"]],"seed":"301276570"},"EXC out_of_range"],
  ["neighborhood_manager",{"method":"manager","weights":"0.1","ops":[["observe","0","0","0"],"select",["set","0","0"],["observe","0","1","0"],"select","select","select"],"seed":"508064802"},"EXC domain_error"],
  ["neighborhood_manager",{"method":"managed","scores":"20 -9 -14 -8 9 -2 11 17 3 -6","start":"3","moves":"3 3 3","weights":"0.1 0 2","seed":"165353284","iterations":"22","start_temperature":"5","end_temperature":"-1","cooling":"geometric","goal":"maximize"},"EXC invalid_argument"],
  ["multi_start_sa",{"scores":"-16 14 17 -2 16 11 11 20 -9 -18 -13 -13","reach":"1","starts":"6","seed":"328016492","iterations":"15","start_temperature":"10","end_temperature":"1.5","cooling":"linear","goal":"maximize","workers":"1"},"4 16 4 7;7 20 7 4;7 20 7 4;7 20 7 10;4 16 4 3;7 20 7 4|1"],
  ["multi_start_sa",{"scores":"10 12 -12 -15 4 -6 -2 -17 11 -1","reach":"1","starts":"2","seed":"631525699","iterations":"6","start_temperature":"0.1","end_temperature":"3.7","cooling":"linear","goal":"minimize","workers":"1"},"5 -6 5 2;3 -15 3 0|1"],
  ["multi_start_sa",{"scores":"16 -1 -14 12 -12 -6","reach":"1","starts":"3","seed":"200518346","iterations":"3","start_temperature":"10","end_temperature":"0.01","cooling":"geometric","goal":"minimize","workers":"1"},"2 -14 2 1;4 -12 4 1;2 -14 2 2|0"],
  ["multi_start_sa",{"scores":"-3 6","reach":"2","starts":"4","seed":"857587082","iterations":"25","start_temperature":"100","end_temperature":"1.5","cooling":"geometric","goal":"minimize","workers":"1"},"0 -3 0 13;0 -3 0 16;0 -3 0 11;0 -3 0 12|0"],
  ["multi_start_sa",{"scores":"5","reach":"1","starts":"3","seed":"324690530","iterations":"15","start_temperature":"0.01","end_temperature":"2","cooling":"linear","goal":"maximize","workers":"1"},"0 5 0 15;0 5 0 15;0 5 0 15|0"],
  ["multi_start_sa",{"scores":"-19 12 9 17 -18 16 -16","reach":"1","starts":"1","seed":"327908801","iterations":"16","start_temperature":"1","end_temperature":"1","cooling":"linear","goal":"maximize","workers":"1"},"5 16 5 1|0"],
  ["multi_start_sa",{"scores":"-15 -16 12 11 -6 1 0 11 -17 -3 0 -13","reach":"3","starts":"3","seed":"201411558","iterations":"9","start_temperature":"0","end_temperature":"1","cooling":"geometric","goal":"minimize","workers":"1"},"EXC invalid_argument"],
  ["parallel_search",{"scores":"-14 19 5","reach":"3","starts":"2","seed":"0","iterations":"5","start_temperature":"3.7","end_temperature":"10","cooling":"geometric","goal":"maximize","workers":"2"},"1 19 1 1;1 19 1 1|0 2"],
  ["parallel_search",{"scores":"20 -17 8 9 -1 -8 -2 5","reach":"1","starts":"6","seed":"463592341","iterations":"16","start_temperature":"0.01","end_temperature":"0.5","cooling":"linear","goal":"maximize","workers":"8"},"0 20 0 0;3 9 3 1;7 5 7 0;3 9 3 4;3 9 3 2;0 20 0 0|0 6"],
  ["parallel_search",{"scores":"5 14 20 8 11 12 17","reach":"3","starts":"3","seed":"710467058","iterations":"11","start_temperature":"1.5","end_temperature":"1.5","cooling":"linear","goal":"minimize","workers":"6"},"0 5 3 4;0 5 3 3;4 11 5 2|0 3"],
  ["parallel_search",{"scores":"-5 -5 -15 8 -19 -15 11 -10","reach":"3","starts":"5","seed":"18446744073709551615","iterations":"1","start_temperature":"100","end_temperature":"0.1","cooling":"geometric","goal":"minimize","workers":"1"},"5 -15 5 1;7 -10 6 1;0 -5 1 1;2 -15 3 1;4 -19 4 1|4 5"],
  ["parallel_search",{"scores":"-1 -9 19 -4 -3 14 -19","reach":"1","starts":"1","seed":"50506725","iterations":"14","start_temperature":"10","end_temperature":"0.5","cooling":"geometric","goal":"minimize","workers":"0"},"EXC invalid_argument"],
  ["parallel_search",{"scores":"4 2 11 -8 -11 -12","reach":"2","starts":"2","seed":"210979355","iterations":"15","start_temperature":"3.7","end_temperature":"0.1","cooling":"linear","goal":"maximize","workers":"2"},"2 11 2 4;2 11 2 7|0 2"],
  ["parallel_search",{"scores":"-8 12 12 7 3 5 8 3 -9","reach":"2","starts":"5","seed":"244006752","iterations":"24","start_temperature":"1","end_temperature":"10","cooling":"geometric","goal":"maximize","workers":"8"},"6 8 5 13;1 12 5 13;2 12 6 12;2 12 2 11;1 12 7 11|1 5"],
  ["multi_armed_bandit",{"probabilities":"1","policy":"epsilon","exploration":"0","epsilon":"0","seed":"299264730","rounds":"32"},"0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0|1|32"],
  ["multi_armed_bandit",{"probabilities":"1 0.75 0.98 0.5 0.5","policy":"epsilon","exploration":"1","epsilon":"0","seed":"576188881","rounds":"24"},"0 1 2 3 4 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0|1 1 1 1 0|20 1 1 1 1"],
  ["multi_armed_bandit",{"probabilities":"0 0.5 1 0","policy":"epsilon","exploration":"1.4142135623730950488","epsilon":"0.5","seed":"987125356","rounds":"31"},"0 1 2 3 2 2 1 2 2 1 2 2 3 0 2 2 0 2 3 1 2 3 2 2 2 0 0 0 0 2 2|0 0.25 1 0|7 4 16 4"],
  ["multi_armed_bandit",{"probabilities":"0.25 0 0 0.25","policy":"epsilon","exploration":"3","epsilon":"0.3","seed":"770381822","rounds":"3"},"0 1 2|0 0 0 0|1 1 1 0"],
  ["multi_armed_bandit",{"probabilities":"0.5 0.5 0.25 0.94","policy":"ucb1","exploration":"3","epsilon":"0.3","seed":"861930178","rounds":"26"},"0 1 2 3 0 1 3 2 3 0 1 2 3 0 1 3 1 3 2 3 0 3 0 1 2 3|0.66666666666666667 0.66666666666666667 0.4 1|6 6 5 9"],
  ["multi_armed_bandit",{"probabilities":"0.79 0.25 0 0","policy":"epsilon","exploration":"0","epsilon":"1","seed":"320940628","rounds":"30"},"0 1 2 3 3 3 2 1 3 2 3 2 1 2 2 0 2 1 0 3 3 0 0 0 0 2 3 1 2 1|0.71428571428571429 0.33333333333333333 0 0|7 6 9 8"],
  ["multi_armed_bandit",{"probabilities":"","policy":"ucb1","exploration":"0.5","epsilon":"0.3","seed":"453522966","rounds":"9"},"EXC invalid_argument"],
  ["parameter_tuning",{"axes":[["100","0.5","2"],["5","3.7"]],"seeds":"209220775 946434141 407449995 682524691","scores":"-16 -7 -18 17 0","start":"3","reach":"3","iterations":"8","cooling":"linear","goal":"maximize"},"6 0|17 17 17 17 17 17|17 17 17 17;17 17 17 17;17 17 17 17;17 17 17 17;17 17 17 17;17 17 17 17"],
  ["parameter_tuning",{"axes":[["1","10"],"0.01"],"seeds":"179465056 695018550 851142723 135927465","scores":"-3 -1 -9 18 7 -19 -2 -16 0 9 -15 -10","start":"3","reach":"3","iterations":"16","cooling":"geometric","goal":"minimize"},"2 0|-19 -16.5|-19 -19 -19 -19;-19 -19 -9 -19"],
  ["parameter_tuning",{"axes":[["5","1"],["100","1.5","3.7"]],"seeds":"","scores":"-13","start":"0","reach":"1","iterations":"9","cooling":"geometric","goal":"minimize"},"EXC invalid_argument"],
  ["parameter_tuning",{"axes":[["0.1","0.5","3.7"],["0.01","0.1","2"]],"seeds":"1","scores":"4","start":"0","reach":"2","iterations":"22","cooling":"geometric","goal":"minimize"},"9 0|4 4 4 4 4 4 4 4 4|4;4;4;4;4;4;4;4;4"],
  ["parameter_tuning",{"axes":["0.01","2"],"seeds":"18446744073709551615","scores":"-4 7 9 -17 4 1 16 -10 -12 19 3","start":"9","reach":"2","iterations":"18","cooling":"linear","goal":"maximize"},"1 0|19|19"],
  ["parameter_tuning",{"axes":[["5","100","1"],["0.5","1.5","10"]],"seeds":"0","scores":"15 -8 -12 14 -2 -19 -15 14 10 -18 -2","start":"1","reach":"3","iterations":"18","cooling":"geometric","goal":"minimize"},"9 0|-19 -19 -19 -19 -19 -19 -19 -19 -19|-19;-19;-19;-19;-19;-19;-19;-19;-19"],
  ["parameter_tuning",{"axes":[["2","0.1"],["0.5","5","0.5"]],"seeds":"206798711","scores":"-17","start":"0","reach":"1","iterations":"14","cooling":"linear","goal":"maximize"},"6 0|-17 -17 -17 -17 -17 -17|-17;-17;-17;-17;-17;-17"],
  ["beam_search",{"start":"19","moves":"-8 1 -4","target":"13","width":"2","depth":"0","goal":"maximize"},"19:36|0 1 depth_limit"],
  ["beam_search",{"start":"8","moves":"3 4","target":"21","width":"4","depth":"1","goal":"maximize"},"11:100 12:81|1 3 depth_limit"],
  ["beam_search",{"start":"7","moves":"8 -3 1","target":"2","width":"2","depth":"1","goal":"maximize"},"15:169 8:36|1 4 depth_limit"],
  ["beam_search",{"start":"16","moves":"-3 0 3","target":"-16","width":"3","depth":"0","goal":"maximize"},"16:1024|0 1 depth_limit"],
  ["beam_search",{"start":"14","moves":"6 -6 8 0","target":"21","width":"4","depth":"6","goal":"maximize"},"-22:1849 -16:1369 -16:1369 -16:1369|6 85 depth_limit"],
  ["beam_search",{"start":"13","moves":"7 -3 8 3","target":"-17","width":"3","depth":"1","goal":"minimize"},"10:729 16:1089 20:1369|1 5 depth_limit"],
  ["beam_search",{"start":"28","moves":"3 0","target":"-3","width":"0","depth":"4","goal":"maximize"},"EXC invalid_argument"],
  ["beam_search_unique",{"start":"4","moves":"4 -8","target":"22","width":"4","depth":"6","goal":"minimize"},"28:36 16:36 4:324 -8:900|6 37 depth_limit"],
  ["beam_search_unique",{"start":"27","moves":"0 -2","target":"-30","width":"4","depth":"1","goal":"maximize"},"27:3249 25:3025|1 3 depth_limit"],
  ["beam_search_unique",{"start":"-22","moves":"3 -3","target":"7","width":"1","depth":"5","goal":"minimize"},"-7:196|5 11 depth_limit"],
  ["beam_search_unique",{"start":"17","moves":"-8 2 7 3","target":"20","width":"4","depth":"2","goal":"maximize"},"1:361 31:121 11:81 12:64|2 21 depth_limit"],
  ["beam_search_unique",{"start":"14","moves":"4 -8 -8 -6","target":"20","width":"3","depth":"5","goal":"maximize"},"-26:2116 -24:1936 -22:1764|5 53 depth_limit"],
  ["beam_search_unique",{"start":"-1","moves":"-2","target":"24","width":"2","depth":"0","goal":"maximize"},"-1:625|0 1 depth_limit"],
  ["beam_search_unique",{"start":"15","moves":"-4 0","target":"-14","width":"0","depth":"5","goal":"minimize"},"EXC invalid_argument"],
  ["delta_beam_search",{"start":"-19","moves":"-2 1","target":"-14","width":"2","depth":"3","goal":"minimize"},"-16 4|1 1 1|3 11 7 depth_limit|-19"],
  ["delta_beam_search",{"start":"12","moves":"-4","target":"5","width":"2","depth":"5","goal":"minimize"},"-8 169|-4 -4 -4 -4 -4|5 6 6 depth_limit|12"],
  ["delta_beam_search",{"start":"-7","moves":"-2 -4 3","target":"-10","width":"4","depth":"1","goal":"maximize"},"-4 36|3|1 4 4 depth_limit|-7"],
  ["delta_beam_search",{"start":"-15","moves":"7 5 0 0","target":"-24","width":"4","depth":"0","goal":"maximize"},"-15 81||0 1 1 depth_limit|-15"],
  ["delta_beam_search",{"start":"25","moves":"0 8 -8 7","target":"8","width":"1","depth":"1","goal":"minimize"},"17 81|-8|1 5 2 depth_limit|25"],
  ["delta_beam_search",{"start":"16","moves":"8 -4 0","target":"9","width":"1","depth":"0","goal":"minimize"},"16 49||0 1 1 depth_limit|16"],
  ["delta_beam_search",{"start":"3","moves":"6 -3","target":"-25","width":"0","depth":"2","goal":"maximize"},"EXC invalid_argument"],
  ["chokudai_search",{"start":"27","moves":"3","target":"-4","depth":"2","expansions_per_depth":"3","max_expansions":"14","max_nodes":"7","goal":"minimize"},"27:961 30:1156 33:1369|2 2 3 0 exhausted"],
  ["chokudai_search",{"start":"-8","moves":"6 2 0","target":"8","depth":"5","expansions_per_depth":"2","max_expansions":"20","max_nodes":"29","goal":"maximize"},"-8:256 -8:256 -8:256 -8:256 -8:256 -8:256|5 10 29 13 node_limit"],
  ["chokudai_search",{"start":"17","moves":"-4 0 4","target":"1","depth":"0","expansions_per_depth":"2","max_expansions":"19","max_nodes":"43","goal":"maximize"},"17:256|0 0 1 0 exhausted"],
  ["chokudai_search",{"start":"26","moves":"-3 2 -2","target":"-28","depth":"3","expansions_per_depth":"1","max_expansions":"17","max_nodes":"3","goal":"minimize"},"26:2916 23:2601 - -|1 1 3 2 node_limit"],
  ["chokudai_search",{"start":"-14","moves":"-5","target":"-19","depth":"0","expansions_per_depth":"2","max_expansions":"7","max_nodes":"42","goal":"minimize"},"-14:25|0 0 1 0 exhausted"],
  ["chokudai_search",{"start":"-9","moves":"3 -5 6 -7","target":"-16","depth":"6","expansions_per_depth":"1","max_expansions":"8","max_nodes":"20","goal":"minimize"},"-9:49 -16:0 -13:9 -18:4 -15:1 -12:16 -|5 5 20 15 node_limit"],
  ["chokudai_search",{"start":"-23","moves":"-6 8 6 -8","target":"-13","depth":"6","expansions_per_depth":"0","max_expansions":"13","max_nodes":"23","goal":"minimize"},"EXC invalid_argument"],
];
const EXAMPLE_CPP = {
  random: ["16294208416658607535;7960286522194355700;-7;2 3 1 0","3694763184872335752;2084015055746161920;2512858195355979526","6208106161835633;8401538150448359;-3;10;1","7266964230113668128;16834447057089888969","EXC invalid_argument"],
  timer: ["0 1.8999999999999999 0 0;0.5 1.3999999999999999 0 0.26315789473684209;0 0 1 1","0 1.5 0 0;0.5 1 0 0.33333333333333331;1.5 0 1 1;1.75 0 1 1","0 2 0 0;1.5 0.5 0 0.75;0 2 0 0;0.5 1.5 0 0.25;0 1 0 0;1 0 1 1","0 inf 0 0;3 inf 0 0;103 inf 0 0","EXC invalid_argument"],
  distribution_sampling: ["3 6 3|2 1 1|1 1 1 2 2 1","3 1 0","0.28408475519163967 0.14666113608291917 0.014712987434545107 0.4055609981147264 0.40566736057905844","1.0800767431856106 1.3660144209701794 1.9038180222249363 0.92343959636902828 0.92332746483078898","9.9435005078082899 7.8687647031713475 9.544160954264731 10.166188336943002 10.206181903371482","EXC invalid_argument"],
  index_set: ["1;1;1;1;2;1;1|2 1","1;1;1;1;1;1;0|0 7 5","1;0;0;1;0|","none;1;2;-;none|","EXC out_of_range"],
  zobrist_hash: ["6334156291659836460;4996028566168557710;6334156291659836460|6334156291659836460","14632507033012129529;16496891950651899487;5583987869419274066;7106661709915344884|7106661709915344884","18088112781994555327;18088112781994555327|18088112781994555327","EXC invalid_argument","EXC invalid_argument"],
  undo_manager: ["1,2:0;3,2:1;3,4:2;3,4:2;1,2:0","5,2,3:1;5,7,3:2;5,7,9:3;5,2,3:1","1,0,0:1;1,2,0:2;1,2,3:3;1,2,0:2;1,0,0:1","2,1:1;2,3:2;2,1:1;2,1:1","EXC out_of_range"],
  local_search: ["3 0 3 0 6 13 5 local_optimum|7 6 5 4 3","1 3 1 3 2 4 1 local_optimum|1","7 0 7 0 5 17 4 local_optimum|1 3 5 7","4 0 4 0 3 11 2 local_optimum|2 4","8 3 8 3 1 2 0 local_optimum|"],
  simulated_annealing: ["2 4 2 4 12 13 6 iteration_limit|7 7 6 5 4 4 4 4 3 3 2 2","1 3 1 3 20 21 7 iteration_limit|1 2 1 1 1 1 2 1 1 1 2 1 1 1 1 1 1 1 1 1","1 3 1 3 20 21 1 iteration_limit|1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1","4 5 4 5 20 21 9 iteration_limit|4 5 4 4 4 4 4 4 3 4 5 4 3 4 4 4 4 4 4 4","EXC invalid_argument"],
  tabu_search: ["0 0 1 1 3 4 3 iteration_limit|1 0 1","7 0 8 3 9 17 8 exhausted|1 2 3 4 5 6 7 8","3 0 0 3 4 13 3 exhausted|3 2 0","1 1 2 3 3 5 2 exhausted|1 2","3 2 2 4 6 12 6 iteration_limit|1 2 3 2 3 2"],
  tsp_neighborhood: ["24;-4 20 0,2,1,3;4 24 0,1,2,3","20;-4 16 0,1,2,3","34;-4 30 0,1,2,4,3,5;0 30 2,4,3,0,1,5","34;0 34 5,4,3,2,1,0","EXC out_of_range"],
  incremental_score: ["24 24 30 31 22|3 0 5 1 2 4|2 1 5 0 3 4","16 16 10 11 9|3 0 1 2|2 1 0 3","24 24 30 31 18|2 1 5 0 3 4|3 0 5 1 2 4","44 44 0 1 0|0 2 1 3 5 4|0 2 1 3 5 4","EXC invalid_argument"],
  fast_annealing_acceptance: ["24 24 30 31 22|3 0 5 1 2 4|2 1 5 0 3 4|3.4657359027997265 0.031748698314580301 0.03125","24 24 30 31 22|3 0 5 1 2 4|2 1 5 0 3 4|9.010913347279289 0.00012207776368698224 0.0001220703125","24 24 30 31 18|2 1 5 0 3 4|3 0 5 1 2 4|1.3862943611198906 0.28768207245178093 0.25","EXC invalid_argument"],
  temperature_control: ["2.8853900817779268","4.4130506213068024","1;2;3;3;11.81360412865646;1;2;7.1653131057378925","1;1000;1;1000","EXC invalid_argument"],
  neighborhood_manager: ["1|0,0,0 0,0,0","0;1;-;-;-;0.33333333333333333,0.66666666666666667,0.33333333333333333;1;1;0|1,0,0 1,1,1 1,1,0","5 1 5 1 20 21 8 iteration_limit|1 3 4 1 1 3 1 1 1 1 1 1 1 1 3 3 3 3 3 5|9,2,1 5,5,2 6,1,0","EXC domain_error","EXC invalid_argument"],
  multi_start_sa: ["1 3 1 3;5 1 5 0;3 2 3 1;7 0 7 2|3","2 4 2 0;2 4 2 0;1 3 1 0|2","1 3 1 3|0","2 4 2 2;4 5 4 1;4 5 4 0;6 7 6 3|3","EXC invalid_argument"],
  parallel_search: ["1 3 1 3;5 1 5 0;3 2 3 1;7 0 7 2|3 4","1 3 1 3;5 1 5 0;3 2 3 1;7 0 7 2|3 4","6 7 6 1;8 3 8 1;6 7 6 3;6 7 6 1;6 7 6 1;0 6 0 0|0 6","EXC invalid_argument"],
  multi_armed_bandit: ["0 1|1 0|1 1","0 1 2 2 2 2 2 0 1 1 2 2 2 1 1 0 2 1 1 1|0 0.625 0.66666666666666667|3 8 9","0 1 2 1 2 2 2 2 2 2 1 2 2 2 1 2 2 2 2 0|0 0.5 0.85714285714285714|2 4 14","0 1 2 2 2 2 2 2 2 2 2 2|0 0 0.9|1 1 10","EXC invalid_argument"],
  parameter_tuning: ["6 3|2.6666666666666667 2.6666666666666667 2.6666666666666667 2.3333333333333333 2.6666666666666667 2.3333333333333333|3 3 2;3 3 2;3 3 2;3 2 2;3 3 2;3 2 2","6 0|6 6 6 6 6 6|6 6 6;6 6 6;6 6 6;6 6 6;6 6 6;6 6 6","6 1|3 2 2 2 2 2|3;2;2;2;2;2","EXC invalid_argument"],
  beam_search: ["5:0 5:0 5:0|4 19 depth_limit","5:0|4 9 depth_limit","3:0 3:0 3:0 3:0|2 13 depth_limit","0:25|0 1 exhausted","EXC invalid_argument"],
  beam_search_unique: ["1:121 2:144 3:169|1 5 depth_limit","8:0 7:1 6:4|4 19 depth_limit","3:0 4:1 2:1|2 10 depth_limit","EXC invalid_argument"],
  delta_beam_search: ["5 0|2 2 2 -1|4 19 12 depth_limit|0","4 1|2 2 2 -1 -1|5 11 6 depth_limit|0","-3 64|-1 -1 -1|3 13 9 depth_limit|0","0 25||0 1 1 exhausted|0","EXC invalid_argument"],
  chokudai_search: ["0:25 2:9 4:1 6:1 5:0|4 12 25 3 expansion_limit","0:25 2:9 4:1 6:1 5:0|4 15 31 0 exhausted","0:25 2:9 4:1 6:1 5:0|4 5 9 2 node_limit","0:25 1:16 2:9 3:4|3 3 4 0 exhausted","EXC invalid_argument"],
};

for (const [id, input, want] of CPP) assert.ok(same(id, raw(id, input), want), `${id} ${JSON.stringify(input)}\n  got  ${raw(id, input)}\n  want ${want}`);
let EXAMPLE_COUNT = 0;
for (const mode of page.modes) {
  const want = EXAMPLE_CPP[mode.id];
  assert.ok(want && want.length === mode.examples.length, `${mode.id}: EXAMPLE_CPP`);
  mode.examples.forEach((ex, i) => {
    assert.ok(same(mode.id, raw(mode.id, ex.input), want[i]), `${mode.id} ${ex.name}: ${raw(mode.id, ex.input)} / ${want[i]}`);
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
const M64 = (1n << 64n) - 1n;
// SplitMix64（Vigna の splitmix64.c をそのまま BigInt で）。seed 0 の最初の 2 個は既知の値
function splitmix(seed0) {
  let x = BigInt(seed0);
  return () => {
    x = (x + 0x9e3779b97f4a7c15n) & M64;
    let z = x;
    z = ((z ^ (z >> 30n)) * 0xbf58476d1ce4e5b9n) & M64;
    z = ((z ^ (z >> 27n)) * 0x94d049bb133111ebn) & M64;
    return z ^ (z >> 31n);
  };
}
{
  const g = splitmix(0);
  assert.equal(g(), 16294208416658607535n);
  assert.equal(g(), 7960286522194355700n);
}
for (let t = 0; t < 200; t++) {
  const sd = S(chance(0.1) ? M64 : BigInt(ri(0, 1e9))), g = splitmix(sd), calls = [], want = [];
  const uniform = b => { const th = ((1n << 64n) - b) % b; for (;;) { const v = g(); if (v >= th) return v % b; } };
  for (let k = ri(0, 10); k > 0; k--) {
    const c = random(5);
    if (c === 0) { calls.push(["raw"]); want.push(S(g())); }
    else if (c === 1) { const b = chance(0.3) ? (1n << 63n) + BigInt(ri(1, 9)) : BigInt(ri(1, 50)); calls.push(["uniform", S(b)]); want.push(S(uniform(b))); }
    else if (c === 2) { const lo = ri(-20, 20), hi = lo + ri(0, 30); calls.push(["integer", S(lo), S(hi)]); want.push(S(BigInt(lo) + uniform(BigInt(hi - lo + 1)))); }
    else if (c === 3) { calls.push(["real"]); want.push(S(g() >> 11n)); }
    else { const n = ri(0, 8), a = range(n); for (let i = n; i > 1; i--) { const j = Number(uniform(BigInt(i))); [a[i - 1], a[j]] = [a[j], a[i - 1]]; } calls.push(["shuffle", S(n)]); want.push(a.join(" ")); }
  }
  assert.equal(run("random", {seed: sd, calls: calls.map(c => (c.length === 1 && calls.every(x => x.length === 1) ? c[0] : c))}).raw, want.join(";"), JSON.stringify(calls));
  brute++;
}
// Timer：経過・残り・期限・進み具合の定義
for (let t = 0; t < 200; t++) {
  const L0 = chance(0.1) ? Infinity : ri(0, 8) / 4;
  let lim = L0, now = 0, start = 0;
  const ops = [], snaps = [];
  const snap = () => { const e = now - start; snaps.push([e, Math.max(0, lim - e), e >= lim ? 1 : 0, lim === 0 ? 1 : lim === Infinity ? 0 : Math.min(1, e / lim)]); };
  snap();
  for (let k = ri(0, 8); k > 0; k--) {
    if (chance(0.6)) { const d = ri(0, 8) / 4; ops.push(["advance", S(d)]); now += d; }
    else if (chance(0.5)) { ops.push(["reset"]); start = now; }
    else { const l = ri(0, 8) / 4; ops.push(["reset", S(l)]); lim = l; start = now; }
    snap();
  }
  const got = run("timer", {limit: L0 === Infinity ? "inf" : S(L0), ops}).raw.split(";").map(r => r.split(" ").map(Number));
  assert.deepEqual(got, snaps);
  brute++;
}
// alias 表：列 c を選ぶ確率 1/n、列の中で threshold/total が c、残りが alias[c]。値 i の確率が w_i / total になる（整数で正確に）
for (let t = 0; t < 300; t++) {
  const w = range(ri(1, 10)).map(() => (chance(0.2) ? 0n : BigInt(ri(1, 20))));
  if (w.every(x => x === 0n)) w[0] = 1n;
  const total = w.reduce((a, b) => a + b, 0n), n = BigInt(w.length);
  const [th, al] = run("distribution_sampling", {method: "alias", weights: w.join(" "), params: "", count: "0", seed: "1"}).raw.split("|").map(p => p.split(" ").map(BigInt));
  const mass = w.map(() => 0n);
  th.forEach((x, c) => { assert.ok(x >= 0n && x <= total); mass[c] += x; mass[Number(al[c])] += total - x; });
  w.forEach((x, i) => assert.equal(mass[i], x * n, `alias ${w}`));
  brute++;
}
// 非復元抽出：正の重みの要素だけを、重複なく count 個
for (let t = 0; t < 200; t++) {
  const w = range(ri(0, 10)).map(() => (chance(0.3) ? 0 : ri(1, 9)));
  const pos = w.filter(x => x > 0).length, k = ri(0, pos);
  const r = run("distribution_sampling", {method: "without_replacement", weights: w.join(" "), params: "", count: S(k), seed: S(ri(0, 1e6))}).raw;
  const got = r ? r.split(" ").map(Number) : [];
  assert.equal(got.length, k);
  assert.equal(new Set(got).size, k);
  assert.ok(got.every(i => w[i] > 0));
  brute++;
}
// IndexSet：密な配列と位置の表を素朴に持つ
for (let t = 0; t < 300; t++) {
  const n = ri(0, 10), ops = [], want = [], dense = [], pos = Array(n).fill(-1);
  for (let k = ri(0, 14); k > 0; k--) {
    const c = random(5), x = n ? ri(0, n - 1) : 0;
    if (!n && c < 4) continue;
    if (c === 0) { ops.push(["insert", S(x)]); if (pos[x] < 0) { pos[x] = dense.length; dense.push(x); want.push("1"); } else want.push("0"); }
    else if (c === 1) { ops.push(["erase", S(x)]); if (pos[x] >= 0) { const i = pos[x], last = dense.pop(); if (last !== x) { dense[i] = last; pos[last] = i; } pos[x] = -1; want.push("1"); } else want.push("0"); }
    else if (c === 2) { ops.push(["contains", S(x)]); want.push(pos[x] >= 0 ? "1" : "0"); }
    else if (c === 3) { if (!dense.length) continue; const p = ri(0, dense.length - 1); ops.push(["at", S(p)]); want.push(S(dense[p])); }
    else { ops.push(["clear"]); dense.length = 0; pos.fill(-1); want.push("-"); }
  }
  assert.equal(run("index_set", {universe: S(n), ops, seed: "1"}).raw, `${want.join(";")}|${dense.join(" ")}`, JSON.stringify(ops));
  brute++;
}
// Zobrist：差分で更新した値 = 盤面から計算し直した値、元の値に戻すと元のハッシュ
for (let t = 0; t < 200; t++) {
  const P = ri(1, 8), V = ri(1, 8), state = range(P).map(() => ri(0, V - 1)), ops = range(ri(1, 6)).map(() => ["change", S(ri(0, P - 1)), S(ri(0, V - 1))]);
  const back = ops.slice().reverse().map(([, p]) => p).filter((p, i, a) => a.indexOf(p) === i);
  const after = state.slice();
  for (const [, p, v] of ops) after[Number(p)] = Number(v);
  const restore = back.map(p => ["change", p, S(state[Number(p)])]);
  const [hs, full] = run("zobrist_hash", {positions: S(P), values: S(V), seed: S(ri(0, 1e6)), state: state.join(" "), ops: ops.concat(restore)}).raw.split("|");
  const h = hs.split(";");
  assert.equal(h[h.length - 1], full);
  assert.equal(h[h.length - 1], h[0], "restoring the board restores the hash");
  brute++;
}
// Undo（トランザクションなし）：状態の列をそのまま持つ素朴な版。snapshot はそのときの最新の記録（の番号）を指し、
// その記録が今の履歴に残っているときだけ戻せる（undo した後に set すると、前の snapshot は使えない）
for (let t = 0; t < 300; t++) {
  const a = range(ri(1, 5)).map(() => ri(-5, 5)), ops = [], want = [], hist = [{id: 0, state: a.slice()}], snaps = [];
  let nextId = 1;
  for (let k = ri(0, 12); k > 0; k--) {
    const c = random(4), cur = hist[hist.length - 1].state;
    if (c === 0) { const i = ri(0, a.length - 1), v = ri(-5, 5); ops.push(["set", S(i), S(v)]); const nx = cur.slice(); nx[i] = v; hist.push({id: nextId++, state: nx}); }
    else if (c === 1) { ops.push(["snapshot"]); snaps.push(hist[hist.length - 1].id); }
    else if (c === 2) {
      const ok = snaps.map((id, i) => [hist.findIndex(h => h.id === id), i]).filter(([at]) => at >= 0);
      if (!ok.length) continue;
      const [at, i] = pick(ok); ops.push(["rollback", S(i)]); hist.length = at + 1;
    } else { if (hist.length === 1) continue; ops.push(["undo"]); hist.pop(); }
    want.push(`${hist[hist.length - 1].state.join(",")}:${hist.length - 1}`);
  }
  assert.equal(run("undo_manager", {array: a.join(" "), ops}).raw, want.join(";"), JSON.stringify([a, ops]));
  brute++;
}
// TSP：差分 = 適用後の長さ − 適用前の長さ（長さは素朴に計算し直す）
const dist = pts => (a, b) => Math.round(Math.sqrt((pts[a][0] - pts[b][0]) ** 2 + (pts[a][1] - pts[b][1]) ** 2));
const cost = (tour, d) => tour.reduce((s, v, i) => s + d(v, tour[(i + 1) % tour.length]), 0);
const tspCase = () => {
  const n = ri(1, 8), pts = range(n).map(() => [ri(-30, 30), ri(-30, 30)]), tour = range(n);
  for (let i = n - 1; i > 0; i--) { const j = ri(0, i); [tour[i], tour[j]] = [tour[j], tour[i]]; }
  return {n, pts, tour};
};
for (let t = 0; t < 300; t++) {
  const {n, pts, tour} = tspCase(), d = dist(pts), ops = [];
  for (let k = ri(0, 6); k > 0; k--) {
    if (chance(0.5)) { const l = ri(0, n), r = ri(l, n); ops.push(["2opt", S(l), S(r)]); }
    else { const f = ri(0, n - 1), c = ri(1, n - f); const out = range(n).filter(i => i < f || i >= f + c); if (c === n || !out.length) continue; ops.push(["oropt", S(f), S(c), S(pick(out))]); }
  }
  const r = run("tsp_neighborhood", {points: pts.map(p => p.map(S)), tour: tour.join(" "), ops}).raw.split(";");
  let prev = Number(r[0]);
  assert.equal(prev, cost(tour, d));
  for (const row of r.slice(1)) {
    const [delta, c, tr] = row.split(" "), tt = tr.split(",").map(Number);
    assert.deepEqual(tt.slice().sort((x, y) => x - y), range(n));
    assert.equal(Number(c), cost(tt, d));
    assert.equal(Number(delta), Number(c) - prev);
    prev = Number(c);
  }
  brute++;
}
// 局所探索・焼きなまし・tabu search（位置の評価値の表）
const landscape = () => range(ri(1, 10)).map(() => ri(-9, 9));
const nbOf = (n, reach) => p => { const o = []; for (let d = 1; d <= reach; d++) { if (p - d >= 0) o.push(p - d); if (p + d < n) o.push(p + d); } return o; };
const better = (a, b, goal) => (goal === "minimize" ? a < b : a > b);
const parse = r => { const [sm, path] = r.split("|"); const w = sm.split(" "); return {best: +w[0], bestScore: +w[1], cur: +w[2], curScore: +w[3], it: +w[4], ev: +w[5], acc: +w[6], term: w[7], path: path ? path.split(" ").map(Number) : []}; };
for (let t = 0; t < 300; t++) {
  const sc = landscape(), n = sc.length, start = ri(0, n - 1), reach = ri(1, 3), goal = pick(["minimize", "maximize"]), mode = pick(["first", "best"]);
  const r = parse(run("local_search", {scores: sc.join(" "), start: S(start), reach: S(reach), mode, goal, iterations: "50"}).raw);
  assert.equal(r.term, "local_optimum");
  for (const q of nbOf(n, reach)(r.cur)) assert.ok(!better(sc[q], sc[r.cur], goal), `local optimum ${sc} ${r.cur}`);
  let prev = start;
  for (const p of r.path) { assert.ok(better(sc[p], sc[prev], goal)); assert.ok(nbOf(n, reach)(prev).includes(p)); prev = p; }
  assert.equal(r.best, r.cur);
  brute++;
}
const saInput = o => ({scores: landscape().join(" "), start: "0", reach: S(ri(1, 3)), seed: S(ri(0, 1e6)), iterations: S(ri(0, 30)), start_temperature: pick(["0.5", "2", "10"]), end_temperature: pick(["0.1", "1"]), cooling: pick(["geometric", "linear"]), goal: pick(["minimize", "maximize"]), ...o});
for (let t = 0; t < 300; t++) {
  const input = saInput({}), sc = input.scores.split(" ").map(Number);
  const r = parse(run("simulated_annealing", input).raw);
  const seen = [0].concat(r.path).map(p => sc[p]);
  assert.equal(r.bestScore, input.goal === "minimize" ? Math.min(...seen) : Math.max(...seen));
  assert.equal(r.cur, r.path.length ? r.path[r.path.length - 1] : 0);
  assert.equal(r.it, Number(input.iterations));
  assert.equal(r.ev, r.it + 1);
  let prev = 0;
  for (const p of r.path) { assert.ok(p === prev || nbOf(sc.length, Number(input.reach))(prev).includes(p)); prev = p; }
  brute++;
}
// tabu search：禁止の期限を素朴に持つ版
for (let t = 0; t < 300; t++) {
  const sc = landscape(), n = sc.length, start = ri(0, n - 1), reach = ri(1, 3), tenure = ri(0, 5), iters = ri(0, 15), goal = pick(["minimize", "maximize"]);
  const until = {}, path = [];
  if (tenure) until[start] = tenure;
  let cur = start, best = start, it = 0, ev = 1, term = "iteration_limit";
  for (let step = 0; step < iters; step++) {
    let ch = -1;
    for (const q of nbOf(n, reach)(cur)) {
      ev++;
      if (until[q] !== undefined && until[q] > step && !better(sc[q], sc[best], goal)) continue;
      if (ch < 0 || better(sc[q], sc[ch], goal)) ch = q;
    }
    it++;
    if (ch < 0) { term = "exhausted"; break; }
    cur = ch; path.push(ch);
    if (better(sc[ch], sc[best], goal)) best = ch;
    if (tenure) until[ch] = step + tenure + 1;
  }
  const r = parse(run("tabu_search", {scores: sc.join(" "), start: S(start), reach: S(reach), tenure: S(tenure), iterations: S(iters), goal}).raw);
  assert.deepEqual([r.best, r.cur, r.it, r.ev, r.term, r.path.join(" ")], [best, cur, it, ev, term, path.join(" ")], JSON.stringify([sc, start, reach, tenure, iters, goal]));
  brute++;
}
// 差分評価・表引きの焼きなまし：返した評価値 = 返した巡回路の長さ（計算し直す）
for (let t = 0; t < 200; t++) {
  const {pts, tour} = tspCase(), d = dist(pts), fast = chance(0.5);
  const input = {points: pts.map(p => p.map(S)), tour: tour.join(" "), seed: S(ri(0, 1e6)), iterations: S(ri(0, 30)), start_temperature: pick(["1", "5", "20"]), end_temperature: pick(["0.1", "1"]), cooling: pick(["geometric", "linear"])};
  if (fast) input.bits = S(ri(1, 12));
  const [sm, bt, ct] = run(fast ? "fast_annealing_acceptance" : "incremental_score", input).raw.split("|");
  const [b, c, it, ev] = sm.split(" ").map(Number), best = bt.split(" ").map(Number), curT = ct.split(" ").map(Number);
  assert.equal(b, cost(best, d)); assert.equal(c, cost(curT, d));
  assert.ok(b <= cost(tour, d) && b <= c);
  assert.equal(ev, it + 1);
  brute++;
}
// 多点スタート：並列でも逐次と同じ結果。最良の run は最良値が最良（同点なら先）
for (let t = 0; t < 150; t++) {
  const goal = pick(["minimize", "maximize"]);
  const base = {scores: landscape().join(" "), reach: S(ri(1, 3)), starts: S(ri(1, 6)), seed: S(ri(0, 1e6)), iterations: S(ri(0, 15)), start_temperature: "3", end_temperature: "0.1", cooling: "geometric", goal};
  const seq = run("multi_start_sa", base).raw, par = run("parallel_search", {...base, workers: S(ri(1, 8))}).raw;
  assert.equal(par, `${seq} ${base.starts}`);
  const [rs, bi] = seq.split("|"), bests = rs.split(";").map(x => Number(x.split(" ")[1]));
  let want = 0;
  bests.forEach((x, i) => { if (better(x, bests[want], goal)) want = i; });
  assert.equal(Number(bi), want);
  brute++;
}
// 温度：較正した温度での平均採択率 = 目標、コントローラは log T を gain × (目標 − 採択率) だけ動かす
for (let t = 0; t < 200; t++) {
  const losses = range(ri(1, 6)).map(() => ri(1, 50) / 4), target = ri(1, 99) / 100;
  const T = Number(run("temperature_control", {method: "calibrate", losses: losses.join(" "), target: S(target), temperature: "1", gain: "1", minimum: "1", maximum: "1", ops: []}).raw);
  const rate = losses.reduce((s, l) => s + Math.exp(-l / T), 0) / losses.length;
  assert.ok(Math.abs(rate - target) < 1e-9, `${losses} ${target}`);
  const T0 = ri(1, 50), gain = ri(0, 4) / 2, mn = 0.5, mx = 60, ops = [], want = [];
  let temp = T0, at = 0, ac = 0;
  for (let k = ri(0, 10); k > 0; k--) {
    if (chance(0.3)) {
      ops.push(["update"]);
      if (at) { temp = Math.min(mx, Math.max(mn, Math.exp(Math.min(Math.log(mx), Math.max(Math.log(mn), Math.log(temp) + gain * (0.3 - ac / at)))))); at = ac = 0; }
      want.push(temp);
    } else { const w = ri(0, 1), a = ri(0, 1); ops.push(["observe", S(w), S(a)]); if (w) { at++; if (a) ac++; } want.push(at); }
  }
  const got = run("temperature_control", {method: "controller", losses: "", target: "0.3", temperature: S(T0), gain: S(gain), minimum: S(mn), maximum: S(mx), ops}).raw;
  const values = got ? got.split(";").map(Number) : [];
  assert.equal(values.length, want.length);
  values.forEach((x, i) => assert.ok(Math.abs(x - want[i]) <= 1e-12 * Math.max(1, Math.abs(x)), `${ops} ${got}`));
  brute++;
}
// 近傍の重み：選ぶのは重みが正の近傍だけ。adapt の重みは (改善/2 + prior/2) / (試行/2 + prior)（下限 floor）
for (let t = 0; t < 200; t++) {
  const k = ri(1, 6), w = range(k).map(() => (chance(0.3) ? 0 : ri(1, 5)));
  if (w.every(x => x === 0)) w[ri(0, k - 1)] = 1;
  const stats = w.map(() => [0, 0, 0]), ops = [];
  for (let j = ri(0, 10); j > 0; j--) {
    if (chance(0.5)) ops.push(["select"]);
    else { const id = ri(0, k - 1), a = ri(0, 1), imp = a ? ri(0, 1) : 0; ops.push(["observe", S(id), S(a), S(imp)]); stats[id][0]++; stats[id][1] += a; stats[id][2] += imp; }
  }
  ops.push(["adapt", "1", "0.05"]);
  const [res, st] = run("neighborhood_manager", {method: "manager", weights: w.join(" "), seed: S(ri(0, 1e6)), ops}).raw.split("|");
  const out = res.split(";");
  ops.forEach((op, i) => { if (op[0] === "select") assert.ok(w[Number(out[i])] > 0); });
  const adapted = out[out.length - 1].split(",").map(Number);
  w.forEach((x, i) => {
    const want = x > 0 ? Math.max(0.05, (stats[i][2] / 2 + 0.5) / (stats[i][0] / 2 + 1)) : 0;
    assert.ok(Math.abs(adapted[i] - want) < 1e-12);
  });
  assert.equal(st, stats.map(s => s.join(",")).join(" "));
  brute++;
}
// バンディット：最初は 0, 1, … の順。平均 × 回数は整数（報酬は 0 か 1）、回数の和は rounds
for (let t = 0; t < 200; t++) {
  const k = ri(1, 5), rounds = ri(0, 30), policy = pick(["ucb1", "epsilon"]);
  const [arms, means, pulls] = run("multi_armed_bandit", {probabilities: range(k).map(() => ri(0, 10) / 10).join(" "), policy, exploration: pick(["0", "0.5", "1", "1.4142135623730950488", "3"]), epsilon: pick(["0", "0.2", "1"]), seed: S(ri(0, 1e6)), rounds: S(rounds)}).raw.split("|");
  const a = arms ? arms.split(" ").map(Number) : [], p = pulls.split(" ").map(Number), m = means.split(" ").map(Number);
  assert.deepEqual(a.slice(0, k), range(Math.min(k, rounds)));
  assert.equal(p.reduce((x, y) => x + y, 0), rounds);
  p.forEach((c, i) => { assert.equal(c, a.filter(x => x === i).length); assert.ok(Math.abs(m[i] * c - Math.round(m[i] * c)) < 1e-9); });
  brute++;
}
// パラメータ調整：平均は行の平均、最良は平均が最良の設定（同点は先）
for (let t = 0; t < 100; t++) {
  const goal = pick(["minimize", "maximize"]);
  const [head, means, rows] = run("parameter_tuning", {axes: [range(ri(1, 3)).map(() => pick(["0.5", "2", "8"])), range(ri(1, 2)).map(() => pick(["0.1", "1"]))], seeds: range(ri(1, 3)).map(() => S(ri(0, 1e6))).join(" "),
    scores: landscape().join(" "), start: "0", reach: S(ri(1, 2)), iterations: S(ri(0, 12)), cooling: "geometric", goal}).raw.split("|");
  const m = means.split(" ").map(Number), sc = rows.split(";").map(r => r.split(" ").map(Number));
  sc.forEach((r, i) => assert.ok(Math.abs(m[i] - r.reduce((x, y) => x + y, 0) / r.length) < 1e-9));
  let want = 0;
  m.forEach((x, i) => { if (better(x, m[want], goal)) want = i; });
  assert.equal(Number(head.split(" ")[1]), want);
  brute++;
}
// ビームサーチ：素朴な版（安定ソートして幅で切る、重複除去は値の先着）
const toyCase = () => ({start: ri(-10, 10), moves: range(ri(0, 3)).map(() => ri(-4, 4)), target: ri(-10, 10), width: ri(1, 4), depth: ri(0, 5), goal: pick(["minimize", "maximize"])});
const toyInput = c => ({start: S(c.start), moves: c.moves.join(" "), target: S(c.target), width: S(c.width), depth: S(c.depth), goal: c.goal});
const sq = (v, c) => (v - c.target) ** 2;
function naiveBeam(c, unique) {
  let front = [c.start], depth = 0, ev = 1, term = "depth_limit";
  for (let d = 0; d < c.depth; d++) {
    const next = [];
    for (const v of front) for (const m of c.moves) { ev++; next.push(v + m); }
    if (!next.length) { term = "exhausted"; break; }
    const order = next.map((v, i) => [v, i]).sort((x, y) => (sq(x[0], c) !== sq(y[0], c) ? (better(sq(x[0], c), sq(y[0], c), c.goal) ? -1 : 1) : x[1] - y[1])).map(x => x[0]);
    front = unique ? order.filter((v, i) => order.indexOf(v) === i).slice(0, c.width) : order.slice(0, c.width);
    depth++;
  }
  return {front, depth, ev, term};
}
for (let t = 0; t < 400; t++) {
  const c = toyCase(), unique = chance(0.5), want = naiveBeam(c, unique);
  assert.equal(run(unique ? "beam_search_unique" : "beam_search", toyInput(c)).raw, `${want.front.map(v => `${v}:${sq(v, c)}`).join(" ")}|${want.depth} ${want.ev} ${want.term}`, JSON.stringify(c));
  // 差分のビームサーチ：最良は beam_search の先頭と同じ（この問題では評価値 = 親 + 差分）、手順の和 = 最良 − 開始
  const [bs, mv, info, restored] = run("delta_beam_search", toyInput(c)).raw.split("|");
  const plain = naiveBeam(c, false);
  assert.equal(bs, `${plain.front[0]} ${sq(plain.front[0], c)}`);
  assert.equal((mv ? mv.split(" ").map(Number) : []).reduce((x, y) => x + y, 0), plain.front[0] - c.start);
  assert.equal(info.split(" ")[0], S(plain.depth));
  assert.equal(restored, S(c.start));
  brute += 2;
}
// chokudai search：キューが空になるまで探索したら、深さごとの最良は総当たりの最適値
for (let t = 0; t < 200; t++) {
  const c = toyCase(), maxDepth = ri(0, 3);
  const r = run("chokudai_search", {start: S(c.start), moves: c.moves.join(" "), target: S(c.target), depth: S(maxDepth), expansions_per_depth: S(ri(1, 3)), max_expansions: "20", max_nodes: "60", goal: c.goal}).raw;
  const [best, info] = r.split("|"), term = info.split(" ")[4];
  if (term !== "exhausted") continue;
  let layer = [c.start];
  best.split(" ").forEach((b, d) => {
    if (d) layer = layer.flatMap(v => c.moves.map(m => v + m));
    if (!layer.length) { assert.equal(b, "-"); return; }
    const opt = layer.map(v => sq(v, c)).reduce((x, y) => (better(y, x, c.goal) ? y : x));
    assert.equal(Number(b.split(":")[1]), opt, `${JSON.stringify(c)} depth ${d}`);
  });
  brute++;
}

// ---- 入力の誤り（C++ の例外ではなく、図の入力の誤り）--------------------------------------------------------------------
const ERRORS = [
  ["random", {seed: "-1", calls: []}, /seed は 0〜2\^64 − 1/], ["random", {seed: "1", calls: range(13).map(() => "raw")}, /12 行まで/],
  ["random", {seed: "1", calls: ["uinteger 1 2"]}, /呼び出しが分かりません/], ["random", {seed: "1", calls: [["shuffle", "17"]]}, /0〜16/],
  ["timer", {limit: "x", ops: []}, /数に/], ["timer", {limit: "1", ops: [["advance", "-1"]]}, /時計は戻せません/],
  ["distribution_sampling", {method: "alias", weights: range(17).join(" "), params: "", count: "1", seed: "1"}, /16 個まで/],
  ["distribution_sampling", {method: "exponential", weights: "", params: "1 2", count: "1", seed: "1"}, /rate の 1 個/],
  ["index_set", {universe: "17", ops: [], seed: "1"}, /-5〜16/],
  ["zobrist_hash", {positions: "17", values: "1", seed: "1", state: "", ops: []}, /0〜16/],
  ["undo_manager", {array: "1", ops: ["rollback 0"]}, /snapshot #0 はまだありません/],
  ["tsp_neighborhood", {points: range(11).map(i => [S(i), "0"]), tour: range(11).join(" "), ops: []}, /10 個まで/],
  ["tsp_neighborhood", {points: [["0", "0"], ["1", "1"]], tour: "0 0", ops: []}, /1 回ずつ/],
  ["local_search", {scores: range(25).join(" "), start: "0", reach: "1", mode: "best", goal: "minimize", iterations: "1"}, /1〜24 個/],
  ["local_search", {scores: "1 2", start: "2", reach: "1", mode: "best", goal: "minimize", iterations: "1"}, /開始位置は 0〜1/],
  ["simulated_annealing", {...saInput({}), cooling: "cubic"}, /geometric か linear/], ["simulated_annealing", saInput({iterations: "61"}), /0〜60/],
  ["tabu_search", {scores: "1", start: "0", reach: "4", tenure: "1", iterations: "1", goal: "minimize"}, /1〜3/],
  ["fast_annealing_acceptance", {bits: "13", points: [["0", "0"]], tour: "0", seed: "1", iterations: "1", start_temperature: "1", end_temperature: "1", cooling: "linear"}, /12 以下/],
  ["temperature_control", {method: "calibrate", losses: "1e-9", target: "0.5"}, /10\^-6 以上/],
  ["neighborhood_manager", {method: "managed", weights: "1 1", seed: "1", ops: [], scores: "1 2", start: "0", moves: "1", iterations: "1", start_temperature: "1", end_temperature: "1", cooling: "linear", goal: "minimize"}, /と同じにしてください/],
  ["multi_armed_bandit", {probabilities: "1.5", policy: "ucb1", exploration: "1", epsilon: "0", seed: "1", rounds: "1"}, /0〜1/],
  ["multi_armed_bandit", {probabilities: "0.5", policy: "softmax", exploration: "1", epsilon: "0", seed: "1", rounds: "1"}, /ucb1 か epsilon/],
  ["parameter_tuning", {axes: [["1"]], seeds: "1", scores: "1", start: "0", reach: "1", iterations: "1", cooling: "linear", goal: "minimize"}, /2 行/],
  ["beam_search", {...toyInput(toyCase()), moves: "1 2 3 4 5"}, /4 個まで/], ["beam_search", {...toyInput(toyCase()), width: "5"}, /0〜4/],
  ["chokudai_search", {start: "0", moves: "1", target: "0", depth: "1", expansions_per_depth: "1", max_expansions: "21", max_nodes: "1", goal: "minimize"}, /0〜20/],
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

console.log(`heuristic search model: ${CPP.length} C++ fixtures, ${EXAMPLE_COUNT} examples, ${brute} brute-force checks, ${ERRORS.length} input errors, ${runs} runs / ${steps} steps passed`);
