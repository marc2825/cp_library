"use strict";
// 文字列アルゴリズム（string_algorithm）の新しいページの 32 件のうち、移してきた 24 件（automaton_model.js の 9 件・index_model.js の 9 件・
// matching_model.js の 6 件）を確かめる。
// ・作業中に C++（string_algorithm/*.hpp）で出した値（下の CPP）と比べる。作業中は同じ比較を乱択入力で 5 万件近く
//   （新しい 24 件と基本の 8 件それぞれ 1,500 件ほど。例外の種類も含む）行い、すべて一致した。
// ・ページの例 127 個がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP。基本の 8 件の例も含む）。
// ・素朴な別実装（部分文字列・部分列・回文の全列挙、回転の整列、LCS の DP、定義どおりの Z・border・周期・run など）と乱択で比べる。
// ・入力の誤り、手順の形と独立性を確かめる。基本の 8 件（model.js）の定義どおりの計算との比較は string_algorithm_model_test.js にある。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/string_algorithm/";
const A = require(DIR + "automaton_model.js"), I = require(DIR + "index_model.js"), M = require(DIR + "matching_model.js");
const model = id => (A.MODES.includes(id) ? A : I.MODES.includes(id) ? I : M);
const VARIANTS = new Set([...A.MODES, ...I.MODES, ...M.MODES]);
let seed = 20261208;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const ri = (lo, hi) => lo + random(hi - lo + 1);
const pick = xs => xs[random(xs.length)];
const chance = q => random(1000) < q * 1000;
const range = n => Array.from({length: n}, (_, i) => i);
const S = String;
const word = (lo, hi, alpha = pick(["ab", "ab", "abc", "a"])) => { let s = ""; for (let k = ri(lo, hi); k-- > 0;) s += alpha[random(alpha.length)]; return s; };
const sub = s => { const l = ri(0, s.length), r = ri(l, Math.min(s.length, l + 4)); return s.slice(l, r); };

// ---- 手順の形：最初の操作は −1、ほかは 0。表の行は列の数とそろい、強調は範囲内。どの手順にも図が 1 つ以上ある ---------
let runs = 0, steps = 0;
function checkSteps(id, out) {
  assert.ok(out.steps.length, `${id}: steps`);
  assert.equal(out.steps[0].op, -1, `${id}: first step`);
  for (const step of out.steps) {
    assert.ok(step.op === -1 || step.op === 0, `${id}: step op ${step.op}`);
    assert.equal(typeof step.title, "string");
    assert.equal(typeof step.detail, "string");
    assert.ok(!/undefined|NaN|\[object|\bnull\b/.test(step.title + step.detail), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(step.state && typeof step.state === "object", `${id}: state`);
    assert.ok(Array.isArray(step.panels) && step.panels.length, `${id}: panels (${step.title})`);
    for (const panel of step.panels) {
      const hot = panel.hot || [];
      assert.ok(!/undefined|NaN/.test(panel.title), `${id}: panel title ${panel.title}`);
      if (panel.strip) {
        for (const v of panel.strip) assert.equal(typeof v, "string", `${id}: strip value (${panel.title})`);
        if (panel.labels) assert.equal(panel.labels.length, panel.strip.length, `${id}: strip labels (${panel.title})`);
        for (const i of hot) assert.ok(i >= 0 && i < panel.strip.length, `${id}: strip hot ${i} (${panel.title})`);
      } else if (panel.grid) {
        for (const row of panel.grid) { assert.equal(row.length, panel.grid[0].length, `${id}: grid row width (${panel.title})`); for (const v of row) assert.equal(typeof v, "string"); }
        if (panel.grid.length && panel.colLabels) assert.equal(panel.colLabels.length, panel.grid[0].length, `${id}: grid column labels (${panel.title})`);
        if (panel.rowLabels) assert.equal(panel.rowLabels.length, panel.grid.length, `${id}: grid row labels (${panel.title})`);
        for (const [r, c] of hot) assert.ok(r >= 0 && r < panel.grid.length && c >= 0 && c < panel.grid[0].length, `${id}: grid hot (${panel.title})`);
      } else {
        assert.ok(Array.isArray(panel.columns) && Array.isArray(panel.rows), `${id}: panel kind`);
        for (const row of panel.rows) { assert.equal(row.length, panel.columns.length, `${id}: table row width (${panel.title})`); for (const v of row) assert.equal(typeof v, "string", `${id}: table cell (${panel.title})`); }
        for (const i of hot) assert.ok(i >= 0 && i < panel.rows.length, `${id}: table hot ${i} (${panel.title})`);
      }
    }
  }
  JSON.stringify(out.steps); JSON.stringify(out.result);
  runs++; steps += out.steps.length;
}
function check(id, input) {
  const copy = JSON.stringify(input), out = model(id).run(id, input);
  assert.equal(JSON.stringify(input), copy, `${id}: input must not change`);
  checkSteps(id, out);
  return out;
}
const caught = e => { const m = /（C\+\+ は (\w+) を投げます）/.exec(e.message); if (m) return `EXC ${m[1]}`; throw e; };
function raw(id, input) { try { return check(id, input).raw; } catch (e) { return caught(e); } }
const ok = (id, input) => { const t = raw(id, input); assert.ok(!t.startsWith("EXC"), `${id} ${JSON.stringify(input)}: ${t}`); return t; };
const parts = t => t.split(" | ");
const ints = t => (t === "-" ? [] : t.split(" ").map(Number));

// ---- C++ の出力（作業中の乱択比較から、種類ごとに答え 3 件と例外 1〜2 件を選んだもの）--------------------------------
// raw の書式：複数の戻り値は " | " で区切る（空の列は "-"、文字列は UTF-8 の 16 進）。例：suffix_automaton は
// 「状態の数 | contains | first_occurrence | count | distinct | LCS（first second length）」、aho_corasick は「節点の数 | 回数 | ID:終わり」。
const CPP = [
  ["suffix_automaton",{"text":"aaéa","pattern":"a","other":"aaa"},"6 | 1 | 0 | 3 | 13 | 0 0 2"],
  ["suffix_automaton",{"text":"aabaabaaaa","pattern":"abbcb","other":"aaaaaa"},"12 | 0 | nullopt | 0 | 34 | 6 0 4"],
  ["suffix_automaton",{"text":"###","pattern":"###","other":"aaaaaaaaaa"},"4 | 1 | 0 | 1 | 3 | 0 0 0"],
  ["suffix_automaton_utilities",{"text":"abb","pattern":"cb","k":"0"},"5 | 61 | -"],
  ["suffix_automaton_utilities",{"text":"aaaaaaa","pattern":"","k":"3"},"7 | 61616161 | 0 1 2 3 4 5 6 7"],
  ["suffix_automaton_utilities",{"text":"cba","pattern":"#a#b#","k":"2"},"6 | 6261 | -"],
  ["generalized_suffix_automaton",{"documents":["a","cb","bcabbcca","abbcba"],"pattern":"","k":"0"},"31 | 1 | 21 | 0:0 0:1 1:0 1:1 1:2 2:0 2:1 2:2 2:3 2:4 2:5 2:6 2:7 2:8 3:0 3:1 3:2 3:3 3:4 3:5 3:6 | 0 1 2 3 | 38 | 61"],
  ["generalized_suffix_automaton",{"documents":["zyz","","zzyyxxz"],"pattern":"y","k":"13"},"18 | 1 | 3 | 0:1 2:2 2:3 | 0 2 | 26 | 7a"],
  ["generalized_suffix_automaton",{"documents":[],"pattern":"aa","k":"0"},"1 | 0 | 0 | - | - | 0 | nullopt"],
  ["longest_common_substring",{"first":"aaaaa","second":"aaaaaaaaaaa"},"0 0 5"],
  ["longest_common_substring",{"first":"éaaa","second":"aaéaé"},"0 2 3"],
  ["longest_common_substring",{"first":"#a#abbabaa","second":"baab#b#a"},"7 0 3"],
  ["aho_corasick",{"patterns":["","z","xyyx","xx"],"text":"xzxzyyxzxx"},"7 | 11 3 0 1 | 0:0 0:1 1:2 0:2 0:3 1:4 0:4 0:5 0:6 0:7 1:8 0:8 0:9 3:10 0:10"],
  ["aho_corasick",{"patterns":["a","a"],"text":"aaaaaaaaaaa"},"2 | 11 11 | 0:1 1:1 0:2 1:2 0:3 1:3 0:4 1:4 0:5 1:5 0:6 1:6 0:7 1:7 0:8 1:8 0:9 1:9 0:10 1:10 0:11 1:11"],
  ["aho_corasick",{"patterns":["","aba","","aa","a","abb"],"text":"aa"},"6 | 3 0 3 1 2 0 | 0:0 2:0 4:1 0:1 2:1 3:2 4:2 0:2 2:2"],
  ["subsequence_automaton",{"text":"aaaaaaaaaaa","pattern":"aaa","start":"9","modulus":"2","include_empty":"no"},"nullopt | 1"],
  ["subsequence_automaton",{"text":"aabbabbabaaa","pattern":"","start":"10","modulus":"1","include_empty":"no"},"- | 0"],
  ["subsequence_automaton",{"text":"aab#a","pattern":"##a","start":"2","modulus":"7","include_empty":"no"},"nullopt | 0"],
  ["subsequence_automaton",{"text":"baa","pattern":"aabaab","start":"-1","modulus":"998244353","include_empty":"yes"},"EXC out_of_range"],
  ["subsequence_automaton",{"text":"bab","pattern":"a","start":"3","modulus":"0","include_empty":"yes"},"EXC invalid_argument"],
  ["eertree",{"text":"bab "},"4 | 1:1:0 1:1:1 3:2:2 1:1:3 | 2 1 1 1"],
  ["eertree",{"text":"##abbb#aabbab#"},"9 | 1:1:0 2:2:1 1:1:2 1:1:3 2:5:4 3:6:5 2:4:8 4:4:11 3:5:12 | 4 1 4 6 3 1 1 1 1"],
  ["eertree",{"text":"baaaabaab"},"9 | 1:1:0 1:1:1 2:3:2 3:4:3 4:5:4 6:2:5 3:3:6 5:4:7 4:2:8 | 3 6 4 2 1 1 1 1 1"],
  ["double_ended_eertree",{"operations":[["push_front","c"],"pop_back",["push_front","b"],"pop_front",["push_back","c"],["push_front","b"]]},"1 1 1 1 1 | 0 0 0 0 0 99 | 1 1 1 1 1 | 0 0 0 0 0 98 | 1 1 1 1 1 | 2 2 2 1 1"],
  ["double_ended_eertree",{"operations":[["push_front","a"],"pop_front"]},"1 1 1 1 1 | 0 0 0 0 0 97"],
  ["double_ended_eertree",{"operations":[["push_front","b"],["push_back","b"],["push_front","b"],["push_front","b"],"pop_back",["push_back","a"],["push_front","b"]]},"1 1 1 1 1 | 2 2 3 2 2 | 3 3 6 3 3 | 4 4 10 4 4 | 3 3 6 3 3 98 | 4 4 7 3 1 | 5 5 11 4 1"],
  ["double_ended_eertree",{"operations":["pop_front",["push_front","a"],["push_front","a"],["push_back","a"],"pop_back",["push_front","a"]]},"EXC out_of_range"],
  ["palindrome_partition",{"text":"babbaaba"},"0 1 2 1 2 2 3 2 3 | 0:1 1:5 5:8"],
  ["palindrome_partition",{"text":"aaaaaaaaaa"},"0 1 1 1 1 1 1 1 1 1 1 | 0:10"],
  ["palindrome_partition",{"text":"aaaaa"},"0 1 1 1 1 1 | 0:5"],
  ["suffix_tree",{"text":"ééa","pattern":"é"},"8 | -1:0:0:0:5 0:1:4:5:4 3:2:4:5:3 0:1:3:4:-1 3:4:2:5:1 6:3:4:5:2 0:2:2:4:-1 6:5:2:5:0 | 1 | 0 2"],
  ["suffix_tree",{"text":"b abbba  ","pattern":"a#bbb"},"13 | -1:0:0:0:9 0:1:8:9:8 1:2:8:9:7 1:8:2:9:1 5:3:7:9:6 0:1:6:7:-1 5:7:3:9:2 8:9:1:9:0 0:1:0:1:-1 8:4:6:9:5 11:5:6:9:4 8:2:5:6:-1 11:6:5:9:3 | 0 | -"],
  ["suffix_tree",{"text":"aa#bbbab#","pattern":"a#"},"13 | -1:0:0:0:9 0:1:8:9:8 1:7:3:9:2 4:8:2:9:1 0:1:1:2:-1 4:9:1:9:0 4:3:7:9:6 8:2:8:9:7 0:1:7:8:-1 8:4:6:9:5 11:5:6:9:4 8:2:5:6:-1 11:6:5:9:3 | 1 | 1"],
  ["burrows_wheeler",{"text":"aaaaaa"},"98 98 98 98 98 98 0 | 6 | 616161616161"],
  ["burrows_wheeler",{"text":"b  "},"33 33 99 0 | 3 | 622020"],
  ["burrows_wheeler",{"text":"babbaaabbbbb"},"99 99 98 99 98 99 99 0 99 98 99 99 98 | 7 | 626162626161616262626262"],
  ["fm_index",{"text":"bb ","pattern":"b","sample_rate":"3"},"2 4 | 2 | 0 1"],
  ["fm_index",{"text":"bbaaabbabb","pattern":"a","sample_rate":"4"},"1 5 | 4 | 2 3 4 7"],
  ["fm_index",{"text":"cbacbaacc","pattern":"","sample_rate":"2"},"0 10 | 10 | 0 1 2 3 4 5 6 7 8 9"],
  ["fm_index",{"text":"bb","pattern":"","sample_rate":"0"},"EXC invalid_argument"],
  ["lempel_ziv",{"text":" bab"},"-1:1:32 -1:1:98 -1:1:97 1:1"],
  ["lempel_ziv",{"text":"bb"},"-1:1:98 0:1"],
  ["lempel_ziv",{"text":"abbaaaaabbabaabb"},"-1:1:97 -1:1:98 1:1 0:1 3:4 1:3 2:3 1:2"],
  ["runs_enumeration",{"text":"ccbccaaccbbb"},"1:0:2 1:3:5 1:5:7 1:7:9 1:9:12"],
  ["runs_enumeration",{"text":"aaaaaaaaa"},"1:0:9"],
  ["runs_enumeration",{"text":"aaaabbbbbbbabab"},"1:0:4 1:4:11 2:10:15"],
  ["multi_string_compare",{"strings":["#","a#a#","babb","#ba"],"queries":[["3","2","2","0","0","1"],["3","3","3","0","0","1"],["0","0","0","0","0","1"]]},"0 -1 | 0 -1 | 0 -1"],
  ["multi_string_compare",{"strings":["c","aacba"],"queries":[["1","4","4","1","0","5"],["1","2","4","1","0","1"],["0","1","1","1","5","5"]]},"0 -1 | 0 1 | 0 0"],
  ["multi_string_compare",{"strings":["xzzxyxzz","z"],"queries":[["1","0","1","1","1","1"],["0","7","7","1","0","1"],["0","5","7","1","0","0"]]},"0 1 | 0 -1 | 0 1"],
  ["multi_string_compare",{"strings":["ba#a"],"queries":[["0","2","3","0","3","4"],["0","4","4","0","4","4"],["0","0","0","0","3","4"],["1","1","1","0","1","3"],["0","1","4","0","2","4"]]},"EXC out_of_range"],
  ["substring_period",{"text":"abbbbbbaabaaaaab","left":"9","right":"13","period":"2"},"0 | 4 | 1"],
  ["substring_period",{"text":"aababba","left":"5","right":"7","period":"2"},"1 | 2 | 1"],
  ["substring_period",{"text":"aaaaa","left":"1","right":"2","period":"1"},"1 | 1 | 1"],
  ["substring_period",{"text":"aa","left":"0","right":"0","period":"1"},"EXC invalid_argument"],
  ["substring_period",{"text":"aaaaaaaaaaaaaa","left":"1","right":"0","period":"0"},"EXC out_of_range"],
  ["lyndon_factorization",{"text":"aabbbbaabaaab"},"0:6 6:9 9:13"],
  ["lyndon_factorization",{"text":"bababbababbb"},"0:1 1:12"],
  ["lyndon_factorization",{"text":"bbb"},"0:1 1:2 2:3"],
  ["wildcard_pattern_matching",{"text":"?baab?b?","pattern":"","wildcard":"a"},"0 1 2 3 4 5 6 7 8"],
  ["wildcard_pattern_matching",{"text":"bcbacaabbcbcbaa","pattern":"?a","wildcard":"a"},"3 5 6 13"],
  ["wildcard_pattern_matching",{"text":"??a?a???aa??","pattern":"b","wildcard":"a"},"2 4 8 9"],
  ["rolling_hash_2d",{"grid":["baab"],"other":["babb","baab","aabb"],"row_base":"1000000006","column_base":"22677368","top":1,"bottom":1,"left":0,"right":2,"other_top":2,"other_bottom":2,"other_left":2,"other_right":2},"0 0 | 0 0 | 0"],
  ["rolling_hash_2d",{"grid":["cca"],"other":["cca"],"row_base":"1000000006","column_base":"972663749","top":0,"bottom":1,"left":1,"right":3,"other_top":0,"other_bottom":1,"other_left":0,"other_right":2},"266374319 266374125 | 266374321 266374127 | 0"],
  ["rolling_hash_2d",{"grid":[""],"other":[""],"row_base":"518868687","column_base":"972663749","top":0,"bottom":1,"left":0,"right":0,"other_top":0,"other_bottom":1,"other_left":0,"other_right":0},"0 0 | 0 0 | 1"],
  ["rolling_hash_2d",{"grid":["a"],"other":["a"],"row_base":"525247317","column_base":"569165248","top":1,"bottom":1,"left":0,"right":0,"other_top":1,"other_bottom":1,"other_left":0,"other_right":2},"EXC out_of_range"],
  ["rolling_hash_2d",{"grid":[],"other":["aa","a"],"row_base":"388646657","column_base":"867772503","top":0,"bottom":0,"left":0,"right":0,"other_top":2,"other_bottom":2,"other_left":2,"other_right":2},"EXC invalid_argument"],
  ["dynamic_rolling_hash",{"text":"bca","base":"911382323","operations":[["insert","0","a"],["lcp","1","3","4","4"],["set","3","c"],["get","1","4"],["erase","3"]]},"ok | 0 | ok | 530899463 68589651 | ok || 616263"],
  ["dynamic_rolling_hash",{"text":"babaabba","base":"257","operations":[["set","6","b"]]},"ok || 6261626161626261"],
  ["dynamic_rolling_hash",{"text":"baa","base":"778163638","operations":[]},"- || 626161"],
  ["dynamic_rolling_hash",{"text":"aabc","base":"257","operations":[["reverse","1","2"],["reverse","0","5"],["get","0","2"],["equal","4","4","1","4"]]},"EXC out_of_range"],
  ["dynamic_rolling_hash",{"text":"caaa","base":"100","operations":[["get","1","0"]]},"EXC invalid_argument"],
  ["border_tree",{"text":"aaa","prefix":"0","border":"0","include_self":"no","include_empty":"no"},"0 0 1 2 | - | - | 1 | 4 3 2 1"],
  ["border_tree",{"text":"abb","prefix":"3","border":"3","include_self":"yes","include_empty":"no"},"0 0 0 0 | 3 | 3 | 1 | 4 1 1 1"],
  ["border_tree",{"text":"bccbacbaabbb","prefix":"12","border":"10","include_self":"no","include_empty":"no"},"0 0 0 0 1 0 0 1 0 0 1 1 1 | 1 | 11 12 | 0 | 13 6 1 1 1 1 1 1 1 1 1 1 1"],
  ["border_tree",{"text":"aaac","prefix":"5","border":"0","include_self":"no","include_empty":"no"},"EXC out_of_range"],
  ["online_z",{"text":"aaabaab","append":"abba","position":"9"},"0 | 11 2 1 0 2 1 0 1 0 0 1"],
  ["online_z",{"text":"","append":"a","position":"0"},"1 | 1"],
  ["online_z",{"text":"abcaacbcbac","append":"c","position":"4"},"1 | 12 0 0 1 1 0 0 0 0 1 0 0"],
  ["online_z",{"text":"aa","append":"aaaaa","position":"8"},"EXC out_of_range"],
  ["semi_local_lcs",{"a":"aaaaaa","b":"aaaaa","left":"5","right":"5","first_left":"2","first_right":"3","i":"4","j":"2"},"0 1 3 2 0"],
  ["semi_local_lcs",{"a":"bbab","b":"ab","left":"2","right":"2","first_left":"4","first_right":"4","i":"2","j":"1"},"0 0 1 1 0"],
  ["semi_local_lcs",{"a":"bcccacac","b":"ba","left":"0","right":"1","first_left":"1","first_right":"5","i":"0","j":"2"},"1 1 0 2 0"],
  ["semi_local_lcs",{"a":"bbaab","b":"bbb","left":"0","right":"0","first_left":"3","first_right":"3","i":"6","j":"0"},"EXC out_of_range"],
];
const EXAMPLE_CPP = {
  "z": ["12 1 0 0 3 1 0 0 2 2 1 0","6 5 4 3 2 1","1","-"],
  "prefix": ["0 0 1 2 3 0 1","0 1 0 1 2 2 3","0 0 1 2 3 4 5 6","-"],
  "kmp": ["0 2 4","0 1 2","4","-"],
  "border_tree": ["0 0 0 1 2 3 4 | 2 4 | 2 4 6 | 1 | 7 3 3 2 2 1 1","0 0 1 0 1 2 3 4 5 | 0 1 2 5 8 | 3 6 7 8 | 1 | 9 6 3 2 2 2 1 1 1","0 0 0 0 1 2 | 2 | 3 5 | 0 | 6 2 2 1 1 1","EXC out_of_range"],
  "online_z": ["4 | 6 0 4 0 2 0","3 | 6 1 0 3 1 0","0 | 3 0 0","EXC out_of_range"],
  "wildcard_pattern_matching": ["0 2 4","0","0 1 2 3","-"],
  "hash": ["835043316 835066741 | 550960214 745570123 | 0 | 4","490740096 746433278 | 490740096 746433278 | 1 | 4","412777545 412776687 | 412777545 412776687 | 1 | 5","EXC invalid_argument"],
  "rolling_hash_2d": ["50382975 437864808 | 50382975 437864808 | 1","0 0 | 0 0 | 0","315467129 315466951 | 321046836 321046646 | 0","EXC invalid_argument"],
  "dynamic_rolling_hash": ["ok | ok | ok | 930744684 777765152 || 7a627861","209211443 209210585 | ok | 209211443 209210585 | 0 || 6162636261","1 | ok | 1 || 616162","EXC out_of_range"],
  "suffix": ["5 3 1 0 4 2","10 7 4 1 0 9 8 6 3 5 2","3 2 1 0","-"],
  "lcp": ["1 3 0 0 2","1 4 1 1 0 3 0 0 0 2","-","-"],
  "suffix_tree": ["7 | -1:0:0:0:6 0:1:5:6:5 1:3:4:6:3 2:5:4:6:1 0:6:0:6:0 0:2:4:6:4 5:4:4:6:2 | 1 | 1 3","10 | -1:0:0:0:8 0:1:7:8:7 1:4:5:8:4 2:7:5:8:1 0:8:0:8:0 7:2:7:8:6 5:5:5:8:3 0:1:3:4:-1 7:3:6:8:5 8:6:5:8:2 | 1 | 2 5","4 | -1:0:0:0:3 0:1:2:3:2 1:2:2:3:1 2:3:2:3:0 | 1 | 0 1 2","4 | -1:0:0:0:3 0:3:0:3:0 0:2:1:3:1 0:1:2:3:2 | 0 | -"],
  "burrows_wheeler": ["98 111 111 99 0 98 98 | 4 | 62616e616e61","98 115 101 0 115 100 98 98 98 98 99 99 | 3 | 6162726163616461627261","98 98 98 98 0 | 4 | 61616161","0 | 0 | -"],
  "fm_index": ["2 4 | 2 | 1 3","2 4 | 2 | 0 7","0 4 | 4 | 0 1 2 3","EXC invalid_argument"],
  "lempel_ziv": ["-1:1:97 0:4 -1:1:98 0:6","-1:1:97 -1:1:98 0:6","-1:1:97 0:7","-"],
  "multi_string_compare": ["3 -1","3 0 | 2 -1 | 0 -1","0 0 | 0 1","EXC out_of_range"],
  "substring_period": ["1 | 2 | 3","1 | 5 | 1","1 | 1 | 6","EXC invalid_argument"],
  "runs_enumeration": ["2:0:6","1:4:6 2:0:5 2:5:12 3:2:8 5:0:10","1:0:2 1:3:5 1:6:8 3:0:8","-"],
  "trie": ["1 1 2 1 2 3 1 1 0 1 | 3","1 1 1 1 0 0 | 0","1 0 1 | 1"],
  "aho_corasick": ["6 | 2 1 | 1:3 0:3 0:5","10 | 1 1 0 1 | 1:4 0:4 3:6","2 | 3 2 2 | 0:0 1:1 2:1 0:1 1:2 2:2 0:2","4 | 4 3 2 | 0:1 1:2 0:2 2:3 1:3 0:3 2:4 1:4 0:4"],
  "suffix_automaton": ["8 | 1 | 1 | 2 | 12 | 1 0 4","10 | 1 | 1 | 2 | 15 | 0 2 4","4 | 1 | 0 | 4 | 5 | 0 0 0","4 | 0 | nullopt | 0 | 6 | 0 0 0"],
  "suffix_automaton_utilities": ["15 | 616e61 | 1 3","6 | 63 | 2","3 | nullopt | 0 1 2","7 | 62 | 0 2"],
  "generalized_suffix_automaton": ["22 | 1 | 3 | 0:1 0:3 2:0 | 0 2 | 19 | 61","9 | 1 | 2 | 0:0 1:1 | 0 1 | 4 | 6261","6 | 1 | 4 | 0:0 0:1 0:2 1:0 | 0 1 | 3 | 61","1 | 0 | 0 | - | - | 0 | nullopt"],
  "longest_common_substring": ["1 0 5","3 0 3","0 0 0","0 0 0"],
  "subsequence_automaton": ["1 2 4 | 20","nullopt | 7","- | 4","EXC invalid_argument"],
  "manacher": ["1 1 1 1 1 2 1 | 0 0 2 0 2 0 0 | 1","1 1 1 1 1 2 1 | 0 0 2 0 2 0 0 | 0","1 2 1 4 1 2 1 | 0 0 0 0 0 0 0 | 1","EXC out_of_range"],
  "eertree": ["5 | 1:1:0 1:1:1 3:2:2 3:3:3 5:4:4 | 3 2 2 1 1","7 | 1:1:0 1:1:1 3:2:2 1:1:3 3:2:4 5:3:5 7:4:6 | 4 2 2 1 1 1 1","4 | 1:1:0 2:2:1 3:3:2 4:4:3 | 4 3 2 1","0 | - | -"],
  "double_ended_eertree": ["1 1 1 1 1 | 2 2 2 1 1 | 3 3 4 2 1 | 4 4 6 2 3 | 3 3 4 3 3 97 | 4 4 6 3 3","1 1 1 1 1 | 2 2 2 1 1 | 3 3 4 3 3 | 4 4 6 3 3 | 5 5 9 5 5","1 1 1 1 1 | 2 2 3 2 2 | 1 1 1 1 1 97 | 0 0 0 0 0 97","EXC out_of_range"],
  "palindrome_partition": ["0 1 2 1 2 3 2 | 0:3 3:6","0 1 2 1 2 3 2 1 | 0:7","0 1 1 1 1 1 | 0:5","0 | -"],
  "lyndon_factorization": ["0:1 1:3 3:5 5:6","0:2 2:4 4:6 6:7","0:1 1:2 2:3","-"],
  "minimum_rotation": ["3","0","0","0"],
  "semi_local_lcs": ["2 3 2 0 2","3 3 3 0 3","0 0 0 1 0","EXC out_of_range"],
};

for (const [id, input, want] of CPP) assert.equal(raw(id, input), want, `${id} ${JSON.stringify(input)}`);

// ---- 素朴な別実装 ------------------------------------------------------------------------------------------
const enc = new TextEncoder();
const B = s => [...enc.encode(s)];
const hex = a => a.map(b => b.toString(16).padStart(2, "0")).join("");
const cmpBytes = (a, b) => { for (let k = 0; k < a.length && k < b.length; ++k) if (a[k] !== b[k]) return a[k] - b[k]; return a.length - b.length; };
const subs = a => { const set = new Map(); for (let i = 0; i < a.length; ++i) for (let j = i + 1; j <= a.length; ++j) set.set(hex(a.slice(i, j)), a.slice(i, j)); return [...set.values()].sort(cmpBytes); };
const occ = (t, p) => range(t.length - p.length + 1).filter(i => p.every((c, k) => t[i + k] === c));
const isPal = a => a.every((c, k) => c === a[a.length - 1 - k]);
const lcs = (x, y) => { const dp = Array.from({length: x.length + 1}, () => Array(y.length + 1).fill(0)); for (let i = 1; i <= x.length; ++i) for (let j = 1; j <= y.length; ++j) dp[i][j] = x[i - 1] === y[j - 1] ? dp[i - 1][j - 1] + 1 : Math.max(dp[i - 1][j], dp[i][j - 1]); return dp[x.length][y.length]; };
const zArr = a => a.map((_, i) => { if (!i) return a.length; let k = 0; while (i + k < a.length && a[k] === a[i + k]) ++k; return k; });
const borderLen = a => { for (let k = a.length - 1; k > 0; --k) if (a.slice(0, k).every((c, i) => c === a[a.length - k + i])) return k; return 0; };
let brute = 0;

for (let trial = 0; trial < 250; ++trial) {
  // Suffix Automaton：contains・first・count・distinct は部分文字列の全列挙、最長共通部分文字列は全組
  {
    const t = word(0, 10), p = chance(0.6) ? sub(t) : word(0, 4), o = word(0, 10), tb = B(t), pb = B(p), ob = B(o);
    const [, contains, first, count, distinct, lcsText] = parts(ok("suffix_automaton", {text: t, pattern: p, other: o}));
    const at = occ(tb, pb);
    assert.equal(contains, at.length ? "1" : "0"); assert.equal(first, at.length ? S(at[0]) : "nullopt"); assert.equal(Number(count), at.length);
    assert.equal(Number(distinct), subs(tb).length);
    const [fl, sl, len] = lcsText.split(" ").map(Number);
    let best = [0, 0, 0];
    for (let j = 0; j < ob.length; ++j) for (let i = 0; i < tb.length; ++i) { let k = 0; while (i + k < tb.length && j + k < ob.length && tb[i + k] === ob[j + k]) ++k; if (k > best[2] || (k === best[2] && k && (j < best[1] || (j === best[1] && i < best[0])))) best = [i, j, k]; }
    // first_left は SAM の first_end から決まる：同じ文字列の最初の出現
    if (best[2]) best[0] = occ(tb, ob.slice(best[1], best[1] + best[2]))[0];
    assert.deepEqual([fl, sl, len], best, `lcs ${t} ${o}`);
    assert.equal(ok("longest_common_substring", {first: t, second: o}), lcsText);
  }
  // SAM の補助索引・一般化 SAM：k 番目は異なる部分文字列の整列、出現は直接の照合
  {
    const t = word(0, 8), p = chance(0.6) ? sub(t) : word(0, 3), all = subs(B(t)), k = ri(0, all.length + 1);
    const [distinct, kth, occs] = parts(ok("suffix_automaton_utilities", {text: t, pattern: p, k: S(k)}));
    assert.equal(Number(distinct), all.length); assert.equal(kth, k < all.length ? hex(all[k]) : "nullopt");
    assert.deepEqual(ints(occs), occ(B(t), B(p)));
    const alpha = pick(["ab", "abc"]), docs = range(ri(0, 3)).map(() => word(0, 6, alpha)), q = chance(0.6) && docs.length ? sub(pick(docs)) : word(0, 3, alpha);
    const union = new Map();
    for (const d of docs) for (const x of subs(B(d))) union.set(hex(x), x);
    const sorted = [...union.values()].sort(cmpBytes), kk = ri(0, sorted.length + 1);
    const [, gContains, gCount, gOcc, gDocs, gDistinct, gKth] = parts(ok("generalized_suffix_automaton", {documents: docs, pattern: q, k: S(kk)}));
    const want = docs.flatMap((d, i) => occ(B(d), B(q)).map(pos => `${i}:${pos}`));
    assert.equal(gOcc, want.length ? want.join(" ") : "-"); assert.equal(Number(gCount), want.length);
    assert.equal(gContains, docs.length && (want.length || !q.length) ? "1" : "0");
    const containing = [...new Set(want.map(x => Number(x.split(":")[0])))];
    assert.equal(gDocs, containing.length ? containing.join(" ") : "-");
    assert.equal(Number(gDistinct), sorted.length); assert.equal(gKth, kk < sorted.length ? hex(sorted[kk]) : "nullopt");
  }
  // Aho–Corasick：pattern ごとの出現回数と（ID, 終わり）の集合
  {
    const alpha = pick(["ab", "abc"]), t = word(0, 12, alpha), pats = range(ri(0, 5)).map(() => (chance(0.5) ? sub(t) : word(0, 3, alpha)));
    const [, counts, matches] = parts(ok("aho_corasick", {patterns: pats.map(x => (x ? x : '""')), text: t}));
    assert.deepEqual(ints(counts), pats.map(x => occ(B(t), B(x)).length));
    const got = matches === "-" ? [] : matches.split(" "), want = pats.flatMap((x, id) => occ(B(t), B(x)).map(i => `${id}:${i + B(x).length}`));
    assert.deepEqual([...got].sort(), want.sort());
  }
  // 部分列：照合は貪欲な最初の位置、数は全部分集合の列挙（mod）
  {
    const alpha = pick(["ab", "abc"]), t = word(0, 9, alpha), p = word(0, 4, alpha), start = ri(0, B(t).length), mod = pick([1n, 2n, 7n, 1000000007n]), inc = pick(["yes", "no"]);
    const [match, distinct] = parts(ok("subsequence_automaton", {text: t, pattern: p, start: S(start), modulus: S(mod), include_empty: inc}));
    const tb = B(t);
    let at = start, pos = [];
    for (const c of B(p)) { while (at < tb.length && tb[at] !== c) ++at; if (at === tb.length) { pos = null; break; } pos.push(at++); }
    assert.equal(match, pos === null ? "nullopt" : pos.length ? pos.join(" ") : "-");
    const set = new Set();
    for (let mask = 0; mask < 1 << tb.length; ++mask) set.add(hex(tb.filter((_, i) => mask >> i & 1)));
    const total = BigInt(set.size - (inc === "no" ? 1 : 0));
    assert.equal(BigInt(distinct), ((total % mod) + mod) % mod, `distinct ${t}`);
  }
  // 回文木・最小回文分割・両端回文木：回文の全列挙と DP
  {
    const t = word(0, 12, pick(["ab", "aba", "abc", "a"])), tb = B(t);
    const pals = new Map();
    for (let i = 0; i < tb.length; ++i) for (let j = i + 1; j <= tb.length; ++j) if (isPal(tb.slice(i, j))) { const h = hex(tb.slice(i, j)); pals.set(h, (pals.get(h) || 0) + 1); }
    const [distinct, nodes, counts] = parts(ok("eertree", {text: t}));
    assert.equal(Number(distinct), pals.size);
    const lens = nodes === "-" ? [] : nodes.split(" ").map(x => x.split(":").map(Number));
    // 節点 i の回文 = 長さと first_end から取り出す
    const got = lens.map(([len, , end], i) => [hex(tb.slice(end - len + 1, end + 1)), ints(counts)[i]]);
    assert.deepEqual(new Map(got), pals, `eertree ${t}`);
    const dp = Array(tb.length + 1).fill(Infinity);
    dp[0] = 0;
    for (let i = 1; i <= tb.length; ++i) for (let j = 0; j < i; ++j) if (isPal(tb.slice(j, i))) dp[i] = Math.min(dp[i], dp[j] + 1);
    const [minimum, intervals] = parts(ok("palindrome_partition", {text: t}));
    assert.deepEqual(ints(minimum), dp);
    const iv = intervals === "-" ? [] : intervals.split(" ").map(x => x.split(":").map(Number));
    assert.equal(iv.length, dp[tb.length]);
    let at = 0;
    for (const [l, r] of iv) { assert.ok(l === at && r > l && isPal(tb.slice(l, r))); at = r; }
    assert.equal(at, tb.length);
    const ops = [], cur = [];
    for (let k = ri(0, 10); k-- > 0;) {
      if (cur.length && chance(0.3)) { const back = chance(0.5); ops.push(back ? "pop_back" : "pop_front"); if (back) cur.pop(); else cur.shift(); }
      else { const c = pick(["a", "b"]), back = chance(0.5); ops.push(`${back ? "push_back" : "push_front"} ${c}`); if (back) cur.push(c.charCodeAt(0)); else cur.unshift(c.charCodeAt(0)); }
    }
    const outs = ok("double_ended_eertree", {operations: ops}), states = outs === "-" ? [] : outs.split(" | ").map(ints);
    const sim = [];
    for (const op of ops) {
      if (op === "pop_back") sim.pop(); else if (op === "pop_front") sim.shift(); else if (op.startsWith("push_back")) sim.push(op.charCodeAt(op.length - 1)); else sim.unshift(op.charCodeAt(op.length - 1));
      const set = new Set();
      let total = 0, lp = 0, ls = 0;
      for (let i = 0; i < sim.length; ++i) for (let j = i + 1; j <= sim.length; ++j) if (isPal(sim.slice(i, j))) { set.add(hex(sim.slice(i, j))); ++total; if (!i) lp = Math.max(lp, j); if (j === sim.length) ls = Math.max(ls, j - i); }
      const st = states.shift();
      assert.deepEqual(st.slice(0, 5), [sim.length, set.size, total, lp, ls], `deque eertree ${ops}`);
    }
  }
  brute += 6;
}

for (let trial = 0; trial < 250; ++trial) {
  const t = word(0, 10), tb = B(t), p = chance(0.6) ? sub(t) : word(0, 4), pb = B(p);
  // 接尾辞木・FM-index・BWT・LZ77・Lyndon・最小巡回シフト・Runs
  {
    const [, nodes, contains, occs] = parts(ok("suffix_tree", {text: t, pattern: p}));
    assert.deepEqual(ints(occs), occ(tb, pb)); assert.equal(contains, occ(tb, pb).length ? "1" : "0");
    const starts = nodes.split(" ").map(x => Number(x.split(":")[4])).filter(x => x >= 0 && x < tb.length).sort((a, b) => a - b);
    assert.deepEqual(starts, range(tb.length), `suffix tree ${t}: every suffix ends at a node`);
    const rate = ri(1, 4), [interval, count, locate] = parts(ok("fm_index", {text: t, pattern: p, sample_rate: S(rate)}));
    const [l, r] = interval.split(" ").map(Number);
    assert.equal(r - l, occ(tb, pb).length); assert.equal(Number(count), occ(tb, pb).length); assert.deepEqual(ints(locate), occ(tb, pb));
    const s = [...tb.map(c => c + 1), 0], rot = range(s.length).sort((i, j) => cmpBytes([...s.slice(i), ...s.slice(0, i)], [...s.slice(j), ...s.slice(0, j)]));
    const [last, primary, inv] = parts(ok("burrows_wheeler", {text: t}));
    assert.deepEqual(ints(last), rot.map(i => s[(i + s.length - 1) % s.length])); assert.equal(Number(primary), rot.indexOf(0)); assert.equal(inv, tb.length ? hex(tb) : "-");
    const factors = ok("lempel_ziv", {text: t});
    const back = [];
    for (const f of factors === "-" ? [] : factors.split(" ")) {
      const [src, len, lit] = f.split(":").map(Number), i = back.length;
      let best = 0, bestSrc = -1;
      for (let q = 0; q < i; ++q) { let k = 0; while (i + k < tb.length && tb[q + k] === tb[i + k]) ++k; if (k > best) { best = k; bestSrc = q; } }
      // 長さは最長。参照元は順位が隣の候補から選ぶので、全体で最小の位置とは限らない（一致していればよい）
      void bestSrc;
      if (src < 0) { assert.equal(best, 0); back.push(lit); } else { assert.equal(len, best); assert.ok(src < i && tb.slice(src, src + len).every((c, k) => c === tb[i + k])); for (let k = 0; k < len; ++k) back.push(back[src + k]); }
    }
    assert.deepEqual(back, tb, `lz77 ${t}`);
    const ly = ok("lyndon_factorization", {text: t}), fs = ly === "-" ? [] : ly.split(" ").map(x => x.split(":").map(Number));
    let at = 0;
    const isLyndon = w => range(w.length).slice(1).every(k => cmpBytes(w, w.slice(k)) < 0);
    fs.forEach(([a, b], k) => { assert.ok(a === at && isLyndon(tb.slice(a, b))); if (k) assert.ok(cmpBytes(tb.slice(fs[k - 1][0], fs[k - 1][1]), tb.slice(a, b)) >= 0); at = b; });
    assert.equal(at, tb.length);
    const rots = range(tb.length).map(i => [...tb.slice(i), ...tb.slice(0, i)]);
    const minRot = tb.length ? range(tb.length).reduce((m, i) => (cmpBytes(rots[i], rots[m]) < 0 ? i : m), 0) : 0;
    assert.equal(Number(ok("minimum_rotation", {text: t})), minRot);
    const runsText = ok("runs_enumeration", {text: t}), want = [];
    const minPeriod = w => range(w.length + 1).slice(1).find(q => w.every((c, k) => k + q >= w.length || c === w[k + q]));
    for (let q = 1; 2 * q <= tb.length; ++q) for (let i = 0; i + q < tb.length;) {
      if (tb[i] !== tb[i + q]) { ++i; continue; }
      let j = i; while (j + q < tb.length && tb[j] === tb[j + q]) ++j;
      if (j - i >= q && minPeriod(tb.slice(i, j + q)) === q) want.push(`${q}:${i}:${j + q}`);
      i = j;
    }
    assert.equal(runsText, want.length ? want.join(" ") : "-", `runs ${t}`);
  }
  // 区間の周期・複数文字列の比較・ワイルドカード照合・Border Tree・Online Z・Semi-local LCS
  {
    if (tb.length) {
      const l = ri(0, tb.length - 1), r = ri(l + 1, tb.length), q = ri(1, r - l), w = tb.slice(l, r);
      const isP = d => w.every((c, k) => k + d >= w.length || c === w[k + d]);
      const rep = range(w.length + 1).slice(1).find(d => w.length % d === 0 && isP(d));
      assert.equal(ok("substring_period", {text: t, left: S(l), right: S(r), period: S(q)}), `${isP(q) ? 1 : 0} | ${rep} | ${w.length / rep}`);
    }
    const strs = range(ri(1, 3)).map(() => word(0, 6)), qs = range(ri(0, 4)).map(() => { const a = ri(0, strs.length - 1), b = ri(0, strs.length - 1), x = B(strs[a]).length, y = B(strs[b]).length, l = ri(0, x), u = ri(0, y); return [a, l, ri(l, x), b, u, ri(u, y)]; });
    const ans = ok("multi_string_compare", {strings: strs.map(s => s || '""'), queries: qs.map(x => x.map(S))});
    const wantQ = qs.map(([a, l, r, b, x, y]) => { const u = B(strs[a]).slice(l, r), v = B(strs[b]).slice(x, y); let k = 0; while (k < u.length && k < v.length && u[k] === v[k]) ++k; return `${k} ${Math.sign(cmpBytes(u, v))}`; });
    assert.equal(ans, wantQ.length ? wantQ.join(" | ") : "-");
    const wt = word(0, 12, pick(["ab?", "a?"])), wp = word(0, 5, pick(["ab?", "a?"])), wtb = B(wt), wpb = B(wp);
    const wild = range(wtb.length - wpb.length + 1).filter(i => wpb.every((c, k) => c === 63 || wtb[i + k] === 63 || c === wtb[i + k]));
    assert.equal(ok("wildcard_pattern_matching", {text: wt, pattern: wp, wildcard: "?"}), wild.length ? wild.join(" ") : "-");
    const bt = word(0, 12, pick(["ab", "a", "aab"])), btb = B(bt), pre = ri(0, btb.length), bor = ri(0, pre);
    const [parents, borders, periods, isBorder, occs] = parts(ok("border_tree", {text: bt, prefix: S(pre), border: S(bor), include_self: "no", include_empty: "no"}));
    assert.deepEqual(ints(parents), range(btb.length + 1).map(k => borderLen(btb.slice(0, k))));
    const allBorders = range(pre).slice(1).filter(k => btb.slice(0, k).every((c, i) => c === btb[pre - k + i]));
    assert.deepEqual(ints(borders), allBorders);
    assert.deepEqual(ints(periods), pre ? [...allBorders.map(k => pre - k).reverse(), pre] : []);
    assert.equal(isBorder, bor === pre || bor === 0 || allBorders.includes(bor) ? "1" : "0");
    assert.deepEqual(ints(occs), range(btb.length + 1).map(k => (k ? occ(btb, btb.slice(0, k)).length : btb.length + 1)));
    const zt = word(0, 10, pick(["ab", "a"])), za = word(0, 5, pick(["ab", "a"])), allz = B(zt + za), pos = ri(0, allz.length);
    assert.equal(ok("online_z", {text: zt, append: za, position: S(pos)}), `${pos < allz.length ? zArr(allz)[pos] : 0} | ${allz.length ? zArr(allz).join(" ") : "-"}`);
    const a = word(0, 7), b = word(0, 7), ab = B(a), bb = B(b), m = ab.length, n = bb.length, bl = ri(0, n), br = ri(bl, n), al = ri(0, m), ar = ri(al, m), i0 = ri(0, m), j0 = ri(0, n);
    assert.equal(ok("semi_local_lcs", {a, b, left: S(bl), right: S(br), first_left: S(al), first_right: S(ar), i: S(i0), j: S(j0)}),
      [lcs(ab, bb.slice(bl, br)), lcs(ab.slice(al, ar), bb), lcs(ab.slice(0, i0), bb.slice(j0)), lcs(ab.slice(i0), bb.slice(0, j0)), lcs(ab.slice(0, i0), bb.slice(bl, br))].join(" "), `semi-local ${a} ${b}`);
  }
  // 二次元ハッシュ・動的ハッシュ：多項式の定義どおりの計算と、列の直接の操作
  {
    const P = [1000000007n, 1000000009n], rb = BigInt(ri(257, 100000)), cb = BigInt(ri(257, 100000));
    const w = ri(1, 3), grid = range(ri(1, 3)).map(() => word(w, w, "ab")), top = ri(0, grid.length), bottom = ri(top, grid.length), left = ri(0, w), right = ri(left, w);
    const direct = P.map(p => { let h = 0n; for (let i = top; i < bottom; ++i) { let row = 0n; for (let j = left; j < right; ++j) row = (row * cb + BigInt(grid[i].charCodeAt(j)) + 1n) % p; h = (h * rb + row) % p; } return S(h); }).join(" ");
    const [h] = parts(ok("rolling_hash_2d", {grid, other: grid, row_base: S(rb), column_base: S(cb), top, bottom, left, right, other_top: top, other_bottom: bottom, other_left: left, other_right: right}));
    assert.equal(h, top === bottom || left === right ? "0 0" : direct, `2d hash ${grid}`);
    let seq = B(word(0, 6, "ab"));
    const base = BigInt(ri(257, 100000)), ops = [], wantOut = [];
    const hashOf = (l, r) => P.map(p => { let x = 0n; for (let i = l; i < r; ++i) x = (x * base + BigInt(seq[i]) + 1n) % p; return S(x); }).join(" ");
    const start = String.fromCharCode(...seq);
    for (let k = ri(0, 6); k-- > 0;) {
      const kind = pick(["insert", "erase", "reverse", "get"]);
      if (kind === "insert") { const p = ri(0, seq.length), c = pick(["a", "b"]); ops.push(`insert ${p} ${c}`); seq.splice(p, 0, c.charCodeAt(0)); wantOut.push("ok"); }
      else if (kind === "erase" && seq.length) { const p = ri(0, seq.length - 1); ops.push(`erase ${p}`); seq.splice(p, 1); wantOut.push("ok"); }
      else if (kind === "reverse") { const l = ri(0, seq.length), r = ri(l, seq.length); ops.push(`reverse ${l} ${r}`); seq.splice(l, r - l, ...seq.slice(l, r).reverse()); wantOut.push("ok"); }
      else { const l = ri(0, seq.length), r = ri(l, seq.length); ops.push(`get ${l} ${r}`); wantOut.push(hashOf(l, r)); }
    }
    assert.equal(ok("dynamic_rolling_hash", {text: start, base: S(base), operations: ops}), `${wantOut.length ? wantOut.join(" | ") : "-"} || ${seq.length ? hex(seq) : "-"}`);
  }
  brute += 13;
}

// ---- 入力の誤り：図の上限・書式は日本語の説明、C++ の例外は「C++ は … を投げます」 --------------------------------------
const ERRORS = [
  ["subsequence_automaton", {text: "ab", pattern: "a", start: "3", modulus: "7"}, /out_of_range/],
  ["subsequence_automaton", {text: "ab", pattern: "a", start: "0", modulus: "0"}, /invalid_argument/],
  ["fm_index", {text: "ab", pattern: "a", sample_rate: "0"}, /invalid_argument/],
  ["multi_string_compare", {strings: ["ab"], queries: [["0", "0", "3", "0", "0", "1"]]}, /out_of_range/],
  ["multi_string_compare", {strings: ["ab"], queries: [["0", "0"]]}, /6 つの整数/],
  ["substring_period", {text: "abc", left: "0", right: "2", period: "3"}, /invalid_argument/],
  ["substring_period", {text: "abc", left: "2", right: "1", period: "1"}, /out_of_range/],
  ["rolling_hash_2d", {grid: ["ab", "c"], other: [], top: 0, bottom: 0, left: 0, right: 0}, /invalid_argument/],
  ["rolling_hash_2d", {grid: ["ab"], other: ["ab"], row_base: "256", top: 0, bottom: 0, left: 0, right: 0}, /invalid_argument/],
  ["rolling_hash_2d", {grid: ["ab"], other: ["ab"], top: 0, bottom: 2, left: 0, right: 0}, /out_of_range/],
  ["dynamic_rolling_hash", {text: "ab", operations: ["erase 2"]}, /out_of_range/],
  ["dynamic_rolling_hash", {text: "ab", base: "100", operations: []}, /invalid_argument/],
  ["dynamic_rolling_hash", {text: "ab", operations: ["insert 0 xy"]}, /1 バイト/],
  ["dynamic_rolling_hash", {text: "ab", operations: ["fly 0"]}, /操作は/],
  ["border_tree", {text: "ab", prefix: "3", border: "0"}, /out_of_range/],
  ["border_tree", {text: "ab", prefix: "1", border: "2"}, /out_of_range/],
  ["online_z", {text: "ab", append: "", position: "3"}, /out_of_range/],
  ["semi_local_lcs", {a: "ab", b: "ba", left: "0", right: "3"}, /out_of_range/],
  ["double_ended_eertree", {operations: ["pop_front"]}, /out_of_range/],
  ["double_ended_eertree", {operations: ["push_back"]}, /1 文字/],
  ["double_ended_eertree", {operations: ["push_back あ"]}, /1 バイト/],
  ["wildcard_pattern_matching", {text: "ab", pattern: "a", wildcard: "??"}, /1 バイト/],
  ["suffix_automaton", {text: "a".repeat(13)}, /12 バイト/],
  ["aho_corasick", {patterns: ["a", "b", "c", "d", "e", "f", "g"], text: "a"}, /6 個/],
  ["suffix_automaton_utilities", {text: "a", k: "-1"}, /kは/],
];
for (const [id, input, pattern] of ERRORS) assert.throws(() => check(id, input), pattern, `${id} ${JSON.stringify(input)}`);

// ---- ページ（app.js）を偽の Viewer で読み込み、例がすべて C++ と同じ値になることを確かめる -----------------------
global.StringAlgorithmModel = require(DIR + "model.js");
global.NTModular = require("../../visualizations/number_theory_basic/modular_model.js");
global.StringAutomata = A; global.StringIndexes = I; global.StringMatching = M;
global.Figures = {};
let page;
global.Viewer = {start: p => { page = p; }};
require(DIR + "app.js");
const copy = x => JSON.parse(JSON.stringify(x));
assert.equal(page.modes.length, 32);
const CORE = global.StringAlgorithmModel, j = xs => (xs.length ? xs.join(" ") : "-");
// 基本の 8 件の raw（C++ ドライバの書式）。C++ の例外（範囲・base）はページの検査が投げる
function coreRaw(id, input) {
  const mode = page.modes.find(m => m.id === id);
  try { mode.run(copy(input)); } catch (e) { return caught(e); }
  const ops = (input.operations || []).map(x => (Array.isArray(x) ? x.join(" ") : String(x))).join("\n");
  const r = CORE.run({mode: id, format: "text", s: input.s || "", pattern: input.pattern || "", other: input.other || "", left: S(input.left ?? 0), right: S(input.right ?? 0),
    otherLeft: S(input.other_left ?? 0), otherRight: S(input.other_right ?? 0), base: S(input.base ?? "911382323"), operations: ops}).result;
  if (id === "manacher") return `${j(r.odd)} | ${j(r.even)} | ${r.palindrome ? 1 : 0}`;
  if (id === "hash") return `${r.hash.join(" ")} | ${r.otherHash.join(" ")} | ${r.equal ? 1 : 0} | ${r.lcp}`;
  if (id === "trie") return `${j(r.answers.map(a => a.value))} | ${r.size}`;
  return j(r);
}
let EXAMPLE_COUNT = 0;
for (const mode of page.modes) {
  assert.ok(mode.examples.length >= 3, `${mode.id}: examples`);
  const want = EXAMPLE_CPP[mode.id];
  assert.ok(want && want.length === mode.examples.length, `${mode.id}: EXAMPLE_CPP`);
  mode.examples.forEach((ex, i) => {
    const got = VARIANTS.has(mode.id) ? raw(mode.id, copy(ex.input)) : coreRaw(mode.id, ex.input);
    assert.equal(got, want[i], `${mode.id} ${ex.name}`);
    if (want[i].startsWith("EXC")) assert.throws(() => mode.run(copy(ex.input)), new RegExp(`C\\+\\+ は ${want[i].slice(4)} を投げます`), `${mode.id} ${ex.name}`);
    else checkSteps(mode.id, mode.run(copy(ex.input)));
    EXAMPLE_COUNT++;
  });
}
assert.deepEqual(new Set(Object.keys(EXAMPLE_CPP)), new Set(page.modes.map(m => m.id)));

// ---- 手順の記録はそれぞれ別の値（後の手順を作るときに前の手順を書き換えない）-------------------------
function objects(x, out = new Set()) { if (x && typeof x === "object" && !out.has(x)) { out.add(x); for (const v of Object.values(x)) objects(v, out); } return out; }
for (const mode of page.modes) {
  const input = copy(mode.examples[0].input), out = mode.run(input), first = JSON.stringify(out.steps);
  for (let i = 1; i < out.steps.length; i++) { const prev = objects(out.steps[i - 1]); for (const o of objects(out.steps[i])) assert.ok(!prev.has(o), `${mode.id}: step ${i} shares an object with step ${i - 1}`); }
  assert.equal(JSON.stringify(mode.run(input).steps), first, `${mode.id}: running twice gives the same steps`);
}

console.log(`string_algorithm variants model: ${CPP.length} C++ fixtures, ${EXAMPLE_COUNT} examples, ${brute} brute-force checks, ${runs} runs, ${steps} steps; ok`);
