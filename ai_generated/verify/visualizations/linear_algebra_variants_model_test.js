"use strict";
// 線形代数（linear_algebra）の新しいページの 26 件のうち、移してきた 21 件（field_model.js の 12 件・integer_model.js の 9 件）を確かめる。
// ・作業中に C++（linear_algebra/*.hpp）で出した値（下の CPP）と比べる。作業中は同じ比較を乱択入力で 4 万件以上
//   （21 種類それぞれ 2,000 件以上。例外の種類も含む）行い、すべて一致した。
// ・ページの例がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP。double は値として比べる）。
// ・素朴な別実装（順列の展開による行列式・パーマネント、完全マッチングの列挙、全探索による解の個数、多項式の直接計算など）や
//   満たすべき式（A·A⁻¹ = I、A·basis = basis·form、L·A·R = D など）と乱択で比べる。
// ・入力の誤り、手順の形と独立性を確かめる。基本の 5 件（model.js）は linear_algebra_model_test.js が確かめる。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/linear_algebra/";
const LF = require(DIR + "field_model.js"), LI = require(DIR + "integer_model.js");
const FIELD = new Set(LF.MODES), INTEGER = new Set(LI.MODES);
let seed = 20261207;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const ri = (lo, hi) => lo + random(hi - lo + 1);
const pick = xs => xs[random(xs.length)];
const chance = q => random(1000) < q * 1000;
const range = n => Array.from({length: n}, (_, i) => i);
const S = x => String(x);
const B = x => BigInt(x);
const md = (x, m) => ((x % m) + m) % m;
const PRIMES = ["998244353", "1000000007", "101", "97", "17", "7", "5", "3", "2"];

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
        for (const i of hot) assert.ok(i >= 0 && i < panel.strip.length, `${id}: strip hot ${i} (${panel.title})`);
      } else if (panel.grid) {
        for (const row of panel.grid) {
          assert.equal(row.length, panel.grid[0].length, `${id}: grid row width (${panel.title})`);
          for (const v of row) assert.equal(typeof v, "string", `${id}: grid value (${panel.title})`);
        }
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
  const copy = JSON.stringify(input), out = (FIELD.has(id) ? LF : LI).run(id, input);
  assert.equal(JSON.stringify(input), copy, `${id}: input must not change`);
  checkSteps(id, out);
  return out;
}
// C++ ドライバと同じ 1 行の文字列。C++ が例外を投げる入力は "EXC 種類"
const caught = e => { const m = /（C\+\+ は (\w+) を投げます）/.exec(e.message); if (m) return `EXC ${m[1]}`; throw e; };
function raw(id, input) { try { return check(id, input).raw; } catch (e) { return caught(e); } }
// double は C++ が %.17g、JS が最短の表記で書くので、数として同じなら同じとみなす
const tokens = t => t.replace(/;/g, " ;").split(" ");
const same = (x, y) => x === y || (tokens(x).length === tokens(y).length &&
  tokens(x).every((t, i) => t === tokens(y)[i] || (!Number.isNaN(Number(t)) && Number(t) === Number(tokens(y)[i]))));

// ---- C++ の出力（作業中の乱択比較から、種類ごとに答え 3 件と例外 1〜2 件を選んだもの）--------------------------------
// raw の書式：行列は行を "; " で区切る（空は "(0x0)"）。複数の戻り値は " | " で区切る（空の列は "-"）。
// gf2_gauss は「status | rank | pivots | particular | basis」（ビットは x0 から）、frobenius は「不変因子（/ 区切り）| form | basis | inverse」、
// sparse_matrix は「offsets | columns | values | y」、smith は「D | L | R | rank」、integer / congruence は「解けるか | particular | 零空間 | (orders)」、
// hermite は「form | left | pivots」、low_rank_update は「更新後の逆行列 | 行列式の比」、finite_extension_field は「monic にした法 | 結果」。
const CPP = [
  // 法 1 の black_box_power_apply（#3 の精査で直した：monic を「最高次が 1 % Mod」と読み、零ベクトルを返す）
  ["black_box",{"op":"power","mod":"1","a":[["1","2"],["3","4"]],"v":["1","1"],"exponent":"5","annihilator":["-2","-5","1"]},"0 0"],
  ["black_box",{"op":"power","mod":"12","a":[["1","2"],["3","4"]],"v":["1","1"],"exponent":"5","annihilator":["-2","-5","1"]},"11 7"],
  ["inverse",{"mod":"1000000007","epsilon":"0","a":[["-3"]]},"666666671"],
  ["inverse",{"mod":"2","epsilon":"0","a":[["0","3","2147483647","2"],["0","3","2147483647","2"],["-2","-1","2","170029548"],["3","-3","1","-1"]]},"nullopt"],
  ["inverse",{"mod":"double","epsilon":"1e-300","a":[["1"]]},"1"],
  ["inverse",{"mod":"double","epsilon":"-1","a":[]},"EXC invalid_argument"],
  ["gf2_gauss",{"bits":3,"variables":"3","a":[],"b":[]},"multiple | 0 | - | 000 | 100 010 001"],
  ["gf2_gauss",{"bits":4,"variables":"4","a":[["1","0","1","1"],["1","0","1","1"],["1","1","1","0"],["1","0","0","0"]],"b":["1","0","0","0"]},"no_solution | 3 | 0 1 2 | 0000 | -"],
  ["gf2_gauss",{"bits":4,"variables":"4","a":[["1","0","1","0"],["0","1","1","1"],["0","0","1","0"],["0","0","1","0"],["0","0","1","0"]],"b":["1","0","1","1","1"]},"multiple | 3 | 0 1 2 | 0110 | 0101"],
  ["gf2_gauss",{"bits":5,"variables":"6","a":[["0","0","1","0","1"],["1","1","0","1","0"],["0","0","1","0","1"],["0","1","1","0","0"],["0","0","0","1","1"]],"b":["0","1","1","0","0","0"]},"EXC invalid_argument"],
  ["space_intersection",{"kind":"mod","mod":"998244353","a":[["0","3","-1"],["-2","-2","3"]],"b":[["2","0","-1"],["2","0","-1"],["-2","-3","-1"]]},"1 | 499122175 1 915057325"],
  ["space_intersection",{"kind":"mod","mod":"17","a":[["-1","-2"],["-1","-1"],["-2","0"]],"b":[["-1","-2"]]},"1 | 1 2"],
  ["space_intersection",{"kind":"mod","mod":"101","a":[["1","0","1"]],"b":[["-3","-2147483648","-3"]]},"0 | (0x0)"],
  ["space_intersection",{"kind":"mod","mod":"2","a":[],"b":[["-1","1","-2"],["-3","-2","-3"]]},"EXC invalid_argument"],
  ["characteristic_polynomial",{"mod":"1000000007","a":[["2","0"],["0","0"]]},"0 1000000005 1"],
  ["characteristic_polynomial",{"mod":"7","a":[]},"1"],
  ["characteristic_polynomial",{"mod":"7","a":[["3","3","2"],["2","-1","-1"],["3","3","2"]]},"0 6 3 1"],
  ["characteristic_polynomial",{"mod":"97","a":[["2","2","-3"],["2","2","-3"],["3","-2","1"],["2","1","-1"]]},"EXC invalid_argument"],
  ["characteristic_polynomial_fast",{"mod":"7","a":[],"attempts":"2","seed":"2114631067313630321","cutoff":"2"},"1 | 0 | 0"],
  ["characteristic_polynomial_fast",{"mod":"17","a":[["-1","-3"],["-1","-3"]],"attempts":"0","seed":"3712039049495238481","cutoff":"1"},"0 4 1 | 0 | 0"],
  ["characteristic_polynomial_fast",{"mod":"7","a":[["2"]],"attempts":"3","seed":"17992177059072373326","cutoff":"32"},"5 1 | 0 | 0"],
  ["characteristic_polynomial_fast",{"mod":"17","a":[["-1","-3","3","0"],["-2","1","-2","2"],["-1","3","0","2147483647"],["-1","-3","3","0"]],"attempts":"0","seed":"2914619679557615698","cutoff":"0"},"EXC invalid_argument"],
  ["minimal_polynomial",{"mod":"17","a":[["3","0","2"],["3","3","-3"],["-986209390","1","3"]]},"3 15 8 1"],
  ["minimal_polynomial",{"mod":"2","a":[]},"1"],
  ["minimal_polynomial",{"mod":"101","a":[["-3","-1","-1","2","-1"],["-3","3","3","-2","0"],["-1","0","1","-1","-3"],["-2147483648","1","-2","-1","3"],["-2","2147483647","-2","-1","-2"]]},"58 14 90 49 2 1"],
  ["minimal_polynomial",{"mod":"1000000007","a":[["-3","-3"],["-3","-3"],["-3","2"]]},"EXC invalid_argument"],
  ["frobenius_normal_form",{"mod":"3","a":[["2","0","0"],["0","-1","0"],["0","0","2"]]},"1 1 / 1 1 / 1 1 | 2 0 0; 0 2 0; 0 0 2 | 1 0 0; 0 1 0; 0 0 1 | 1 0 0; 0 1 0; 0 0 1"],
  ["frobenius_normal_form",{"mod":"2","a":[["-1","1","0"],["-2","0","2"],["1","0","2147483647"]]},"0 1 0 1 | 0 0 0; 1 0 1; 0 1 0 | 0 1 1; 1 0 0; 0 0 1 | 0 1 0; 1 0 1; 0 0 1"],
  ["frobenius_normal_form",{"mod":"2","a":[["-1"]]},"1 1 | 1 | 1 | 1"],
  ["frobenius_normal_form",{"mod":"5","a":[["1442819458"],["1442819458"]]},"EXC invalid_argument"],
  ["sparse_matrix",{"mod":"998244353","rows":"4","cols":"3","entries":[["3","2","-2"],["2","2","3"],["2","2","1"],["2","1","3"]],"x":["0","3","1"]},"0 0 0 3 4 | 2 2 1 2 | 3 1 3 -2 | 0 0 13 998244351"],
  ["sparse_matrix",{"mod":"101","rows":"3","cols":"2","entries":[["2","1","0"],["1","0","-1"],["0","0","1"],["2","0","-1"],["0","0","1"]],"x":["0","-2"]},"0 2 3 5 | 0 0 0 1 0 | 1 1 -1 0 -1 | 0 0 0"],
  ["sparse_matrix",{"mod":"7","rows":"2","cols":"4","entries":[],"x":["-1","-2","0","-1"]},"0 0 0 | - | - | 0 0"],
  ["sparse_matrix",{"mod":"1000000007","rows":"1","cols":"3","entries":[["0","0","-1"],["0","1","0"],["0","2","-2"],["0","2","2"]],"x":["-3","0"]},"EXC invalid_argument"],
  ["sparse_matrix",{"mod":"17","rows":"3","cols":"0","entries":[["0","0","2147483647"]],"x":[]},"EXC out_of_range"],
  ["black_box",{"op":"power","mod":"7","a":[["0"]],"v":["1"],"exponent":"15470996708473364407","annihilator":["0","1"]},"0"],
  ["black_box",{"op":"solve","mod":"2","a":[["2","-3","3","-2"],["3","2147483647","1","1"],["-1","0","-3","1"],["-1585396094","0","2","0"]],"b":["3","-1","2","-2"],"annihilator":["0","1","1","0","1"]},"nullopt"],
  ["black_box",{"op":"krylov","mod":"17","a":[],"left":[],"right":[],"count":"5"},"0 0 0 0 0"],
  ["black_box",{"op":"krylov","mod":"998244353","a":[["3"]],"left":[],"right":["0"],"count":"6"},"EXC invalid_argument"],
  ["black_box",{"op":"power","mod":"5","a":[["2"]],"v":["3"],"exponent":"9","annihilator":["0","-1","1"]},"EXC domain_error"],
  ["wiedemann",{"op":"solve","mod":"101","a":[],"b":[],"attempts":"3","seed":"20261018"},"-"],
  ["wiedemann",{"op":"solve","mod":"3","a":[["0","-2","-3"],["-2","2","-3"],["3","1","-2"]],"b":["-1","3","1"],"attempts":"4","seed":"16418750204284547038"},"2 2 2"],
  ["wiedemann",{"op":"solve","mod":"7","a":[["0"]],"b":["0"],"attempts":"3","seed":"20261018"},"0"],
  ["wiedemann",{"op":"solve","mod":"3","a":[["-1","-3"],["-3","-2"]],"b":["-2"],"attempts":"1","seed":"20261018"},"EXC invalid_argument"],
  ["low_rank_update",{"mod":"1000000007","inverse":[["-1"]],"u":[["0"]],"v":[["1"]]},"1000000006 | 1"],
  ["low_rank_update",{"mod":"998244353","inverse":[],"u":[],"v":[]},"(0x0) | 1"],
  ["low_rank_update",{"mod":"1000000007","inverse":[["0"]],"u":[["-3"]],"v":[["1"]]},"0 | 1"],
  ["low_rank_update",{"mod":"1000000007","inverse":[["0"]],"u":[["2","-2"],["2147483647","-2"]],"v":[["-1","0"]]},"EXC invalid_argument"],
  ["finite_extension_field",{"mod":"5","op":"divide","modulus":["2","0","1","0"],"a":["2147483647","1","-3","2"],"b":["0","2","0","3"],"exponent":"15625816753572876005"},"2 0 1 | 2 1"],
  ["finite_extension_field",{"mod":"17","op":"inverse","modulus":["0","-1","0"],"a":["-3","0","-2","-2"],"b":["1","3","0","1","3"],"exponent":"1"},"0 1 | 11"],
  ["finite_extension_field",{"mod":"5","op":"inverse","modulus":["2","0","1","0"],"a":["2","-3","2","-1"],"b":["1"],"exponent":"5"},"2 0 1 | 3 1"],
  ["finite_extension_field",{"mod":"7","op":"multiply","modulus":["0","-1","0","-2","1"],"a":["1","0","2","-3","1"],"b":["3","1","2"],"exponent":"1296979969560943870"},"EXC invalid_argument"],
  ["finite_extension_field",{"mod":"7","op":"divide","modulus":["1","0","1"],"a":[],"b":[],"exponent":"14578916876669583396"},"EXC domain_error"],
  ["determinant_any_mod",{"modulus":"1000000007","a":[["2","0"],["-3","3"]]},"6"],
  ["determinant_any_mod",{"modulus":"1","a":[["3","-5","-6","8"],["3","-5","-6","8"],["-8","8","-3","1109842248909834025809108791216"],["-4","0","9","-2"]]},"0"],
  ["determinant_any_mod",{"modulus":"12","a":[]},"1"],
  ["determinant_any_mod",{"modulus":"0","a":[["-351724113423187246664810068664","0","2","9"],["-632951416565925034689683629358","184062844608954354758126125858","-1","900565674506227159557076012197"],["-4","4","6","-1"],["0","-8","-5","-1"]]},"EXC invalid_argument"],
  ["determinant_integer",{"a":[["-5","0"],["-866249839458583901","5"]]},"-25"],
  ["determinant_integer",{"a":[["2","3"],["2","4"]]},"2"],
  ["determinant_integer",{"a":[["3","-727850401880046064","3","2"],["3","-727850401880046064","3","2"],["1","-4","3","834970341881606784"],["1144718525052635736","2","-2","-5"]]},"0"],
  ["determinant_integer",{"a":[["-2","1","-5","0","1085860196651885602"],["-4","505502430536078053","5","3","-2"],["189843766590768721","-4","-752397825002434055","-3","-327706605522147589"],["5","0","-4","-5","-3"]]},"EXC invalid_argument"],
  ["semiring_matrix",{"semiring":"min","op":"power","a":[["inf","5","4","4611686018427387904"],["1","inf","-1","inf"],["4","-4","-5","-4"],["-1","0","2","inf"]],"exponent":"8"},"-26 -30 -31 -30; -31 -35 -36 -35; -35 -39 -40 -39; -28 -32 -33 -32"],
  ["semiring_matrix",{"semiring":"max","op":"product","a":[["-4611686018427387904","0","-1","2"],["inf","-4","-4611686018427387904","-3"],["-1","-1","inf","3"],["-1","inf","1","2"]],"b":[["1","4","4"],["-3","inf","inf"],["-2","inf","2"],["inf","0","2"]]},"-3 2 4; -7 -3 -1; 0 3 5; 0 3 4"],
  ["semiring_matrix",{"semiring":"boolean","op":"product","a":[],"b":[]},"(0x0)"],
  ["semiring_matrix",{"semiring":"boolean","op":"product","a":[["1"]],"b":[]},"EXC invalid_argument"],
  ["semiring_matrix",{"semiring":"max","op":"power","a":[["-2","0","-5"],["inf","4","5"],["inf","5","inf"]],"exponent":"11765737696125267468"},"EXC overflow_error"],
  ["pfaffian",{"mod":"2","a":[["0","-2"],["2","0"]]},"0"],
  ["pfaffian",{"mod":"17","a":[["0","0","2","5","-5","-4"],["0","0","0","-3","3","0"],["-2","0","0","-1","-3","-5"],["-5","3","1","0","1","0"],["22","-3","3","16","0","-4"],["4","17","5","0","4","0"]]},"7"],
  ["pfaffian",{"mod":"17","a":[]},"1"],
  ["pfaffian",{"mod":"7","a":[["1"]]},"EXC invalid_argument"],
  ["permanent",{"type":"BigInt","max_dimension":"24","a":[["-4","-1","-3"],["2","-2","-1"],["-2","3","-2"]]},"-32"],
  ["permanent",{"type":"BigInt","max_dimension":"24","a":[["1"]]},"1"],
  ["permanent",{"type":"BigInt","max_dimension":"3","a":[["-1","2"],["1","0"]]},"2"],
  ["permanent",{"type":"BigInt","max_dimension":"3","a":[["2","0","-1","-3"],["-2","1","0","-2"],["1","-4","-1","3"],["-4","4","-3","-4"]]},"EXC length_error"],
  ["permanent",{"type":"long long","max_dimension":"24","a":[["4","-2"],["4","-2"],["1","1"]]},"EXC invalid_argument"],
  ["hafnian",{"type":"BigInt","max_dimension":"22","a":[["2","4"],["4","-3"]]},"4"],
  ["hafnian",{"type":"long long","max_dimension":"22","a":[["3","2","4","1","3"],["2","2","1","1099511627776","4"],["4","1","-1","-4","-3"],["1","1099511627776","-4","3","2"],["3","4","-3","2","1"]]},"0"],
  ["hafnian",{"type":"BigInt","max_dimension":"4","a":[]},"1"],
  ["hafnian",{"type":"BigInt","max_dimension":"0","a":[["-4"]]},"EXC length_error"],
  ["hafnian",{"type":"long long","max_dimension":"22","a":[["-2","2","-1","-3","2"],["3","-3","-4","4","1099511627776"],["-1","-4","-4","-3","0"],["-3","4","-3","-3","1"],["2","1099511627776","0","1","3"]]},"EXC invalid_argument"],
  ["smith_normal_form",{"op":"congruence","a":[["-1","-4"],["2","3"],["1","-3"]],"b":["3","6","4"],"modulus":"5"},"0 | - | - | -"],
  ["smith_normal_form",{"op":"congruence","a":[],"b":[],"modulus":"10"},"1 | - | - | -"],
  ["smith_normal_form",{"op":"smith","a":[["-3","4","-3"]],"b":[],"modulus":"1"},"1 0 0 | 1 | 1 4 3; 1 3 3; 0 0 1 | 1"],
  ["smith_normal_form",{"op":"congruence","a":[["-2","-4","2"],["3","5","1"]],"b":["-8","6","6"],"modulus":"18"},"EXC invalid_argument"],
  ["hermite_normal_form",{"a":[]},"(0x0) | (0x0) | -"],
  ["hermite_normal_form",{"a":[["-3","4"]]},"3 -4 | -1 | 0"],
  ["hermite_normal_form",{"a":[["5","9","3"],["4","3","6"],["2","-8","7"]]},"1 0 27; 0 1 82; 0 0 87 | -11 17 -6; -36 55 -20; -38 58 -21 | 0 1 2"],
  ["gf2_polynomial",{"op":"inverse","a":"2","b":"1185877173512681854029424199435","exponent":"5225790144694385968"},"592938586756340927014712099717"],
  ["gf2_polynomial",{"op":"divmod","a":"7","b":"2","exponent":"37"},"3 1"],
  ["gf2_polynomial",{"op":"is_irreducible","a":"1151450521378023258599703670878","b":"1046410961161612453848198094507","exponent":"12116196683241910786"},"0"],
  ["gf2_polynomial",{"op":"power","a":"48","b":"0","exponent":"18235672636022642665"},"EXC invalid_argument"],
  ["gf2_polynomial",{"op":"divmod","a":"3","b":"0","exponent":"17421411996050513458"},"EXC domain_error"],
];
const EXAMPLE_CPP = {
  "semiring_matrix": ["2 inf; inf 2","4 6 9; inf 4 7; 6 inf 4","5 9; 2 6","0 1 0; 0 0 1; 1 0 0","EXC overflow_error"],
  "sparse_matrix": ["0 2 3 | 1 1 2 | 2 3 -1 | 40 -9","0 2 3 4 | 1 1 2 0 | 2 3 -1 4 | 10 94 4","0 0 0 1 | 1 | 5 | 0 0 5","EXC out_of_range"],
  "inverse": ["998244351 1; 499122178 499122176","-0.20000000000000001 0.40000000000000002 0.19999999999999998; 0.19999999999999996 0.60000000000000009 -0.20000000000000001; 0.60000000000000009 -1.2000000000000002 0.40000000000000002","nullopt","nullopt"],
  "gf2_gauss": ["multiple | 2 | 0 1 | 10000000 | 11100000","unique | 3 | 0 1 2 | 100 | -","no_solution | 1 | 0 | 00 | -","EXC invalid_argument"],
  "space_intersection": ["1 | 0 1 0","1 | 6","1 | 5 1 6","0 | (0x0)"],
  "low_rank_update": ["332748118 0; 0 1 | 3","65 0 0; 26 78 58; 90 77 59 | 15","nullopt | 0"],
  "determinant_any_mod": ["4","999910","16759509262808736489","0"],
  "determinant_integer": ["1","4","-3","0"],
  "pfaffian": ["28","2","0","EXC invalid_argument"],
  "permanent": ["58","24","EXC overflow_error","EXC length_error"],
  "hafnian": ["94","15","0","EXC invalid_argument"],
  "characteristic_polynomial": ["998244351 998244348 1","14 7 6 1","42 18 70 93 1","-17 23 -9 1"],
  "characteristic_polynomial_fast": ["998244351 998244348 1 | 1 | 1","998244351 998244348 1 | 0 | 0","156 998244267 39 998244339 1 | 1 | 1","89 12 91 1 | 0 | 2"],
  "minimal_polynomial": ["0 0 1","85 16 90 1","12 1","998244351 998244348 1"],
  "frobenius_normal_form": ["1 3 1 | 0 4; 1 2 | 0 1; 1 1 | 4 1; 1 0","5 1 / 5 1 | 2 0; 0 2 | 1 0; 0 1 | 1 0; 0 1","95 1 / 4 93 1 | 2 0 0; 0 0 93; 0 1 4 | 0 0 1; 0 1 2; 1 96 95 | 0 1 1; 95 1 0; 1 0 0","16 15 14 1 | 0 0 1; 1 0 2; 0 1 3 | 15 1 0; 1 0 0; 0 0 1 | 0 1 0; 1 2 0; 0 0 1"],
  "smith_normal_form": ["2 0; 0 6 | 1 0; -2 1 | 1 -2; 0 1 | 2","1 | 1 1 | -","1 | 0 0 | 3 0; 4 1 | 2 6","2 0 0; 0 6 0; 0 0 12 | 1 0 0; 2 -1 -1; 3 -4 -3 | 1 -2 2; 0 1 -2; 0 0 1 | 3","0 | - | -"],
  "hermite_normal_form": ["2 8; 0 10 | 0 1; -1 2 | 0 1","1 8 14; 0 13 22 | 3 -1; 5 -2 | 0 1","1 0 1; 0 2 2; 0 0 0 | 0 0 1; 1 0 -1; -2 1 0 | 0 1","3 5; 0 6 | 1 1; 2 1 | 0 1"],
  "black_box": ["2 3","55 34","EXC domain_error","1 2","0 1 1 2 3 5 8 13"],
  "wiedemann": ["5 8","74 47 55","nullopt","96 96 1"],
  "gf2_polynomial": ["49","3 2","1","202","1"],
  "finite_extension_field": ["1 0 1 | 1 0","1 0 1 | 2 1","1 1 0 1 | 1 0 0","EXC invalid_argument"],
};

for (const [id, input, want] of CPP) assert.ok(same(raw(id, input), want), `${id} ${JSON.stringify(input)}: ${raw(id, input)} / C++ ${want}`);
assert.deepEqual(new Set(CPP.map(([id]) => id)), new Set([...FIELD, ...INTEGER]));

// ---- 素朴な別実装 ------------------------------------------------------------------------------------------
const rows = t => (t === "(0x0)" ? [] : t.split("; ").map(r => r.split(" ").map(B)));
const vec = t => (t === "-" || t === "" ? [] : t.split(" ").map(B));
const parts = t => t.split(" | ");
const big = M => M.map(r => r.map(B));
const matS = (r, c, f) => range(r).map(() => range(c).map(() => S(f())));
const small = (k = 4) => ri(-k, k);
const eye = n => range(n).map(i => range(n).map(j => (i === j ? 1n : 0n)));
const mul = (X, Y, m) => X.map(r => range(Y.length ? Y[0].length : 0).map(j => { let s = 0n; r.forEach((x, k) => { s += x * Y[k][j]; }); return m ? md(s, m) : s; }));
const apply = (X, v, m) => X.map(r => { let s = 0n; r.forEach((x, k) => { s += x * v[k]; }); return m ? md(s, m) : s; });
const reduce = (M, m) => M.map(r => r.map(x => md(x, m)));
const transpose = M => (M.length ? M[0].map((_, j) => M.map(r => r[j])) : []);
const powmod = (b, e, m) => { let r = 1n % m; b = md(b, m); while (e > 0n) { if (e & 1n) r = r * b % m; b = b * b % m; e >>= 1n; } return r; };
// Σ_σ sign(σ)·Π A[i][σ(i)]（signed = false でパーマネント）。σ(i) = j と決めたとき、使った列のうち j より大きいものの数が転倒数
function expand(A, signed) {
  const n = A.length, used = Array(n).fill(false);
  let total = 0n;
  const go = (i, prod, sign) => {
    if (i === n) { total += signed ? sign * prod : prod; return; }
    for (let j = 0; j < n; ++j) if (!used[j]) {
      let inv = 0;
      for (let k = j + 1; k < n; ++k) if (used[k]) inv++;
      used[j] = true; go(i + 1, prod * A[i][j], inv % 2 ? -sign : sign); used[j] = false;
    }
  };
  go(0, 1n, 1n);
  return total;
}
const det = A => expand(A, true);
// 完全マッチングの列挙：残りの最小の頂点 i の相手 j を決める（Pfaffian は j が残りの何番目かで符号が変わる）
function matchingSum(A, signed) {
  const go = rest => {
    if (!rest.length) return 1n;
    const [i, ...others] = rest;
    let total = 0n;
    others.forEach((j, idx) => { const t = A[i][j] * go(others.filter(x => x !== j)); total += signed && idx % 2 ? -t : t; });
    return total;
  };
  return A.length % 2 ? 0n : go(range(A.length));
}
function rankMod(M, p) {
  const a = reduce(M, p), cols = a.length ? a[0].length : 0;
  let rank = 0;
  for (let c = 0; c < cols && rank < a.length; ++c) {
    const piv = a.findIndex((r, i) => i >= rank && r[c] !== 0n);
    if (piv < 0) continue;
    [a[rank], a[piv]] = [a[piv], a[rank]];
    const inv = powmod(a[rank][c], p - 2n, p);
    for (let i = 0; i < a.length; ++i) if (i !== rank && a[i][c]) { const f = a[i][c] * inv % p; a[i] = a[i].map((x, k) => md(x - f * a[rank][k], p)); }
    rank++;
  }
  return rank;
}
const BIGP = 1000000007n;
// 多項式（昇冪、BigInt）
const ptrim = a => { const b = a.slice(); while (b.length && b[b.length - 1] === 0n) b.pop(); return b; };
const pmul = (a, b, p) => { if (!a.length || !b.length) return []; const r = Array(a.length + b.length - 1).fill(0n); a.forEach((x, i) => b.forEach((y, j) => { r[i + j] = md(r[i + j] + x * y, p); })); return ptrim(r); };
function pmod(a, f, p) {
  let r = ptrim(a.map(x => md(x, p)));
  const g = ptrim(f.map(x => md(x, p))), inv = powmod(g[g.length - 1], p - 2n, p);
  while (r.length >= g.length) { const c = r[r.length - 1] * inv % p, sh = r.length - g.length; g.forEach((x, i) => { r[sh + i] = md(r[sh + i] - c * x, p); }); r = ptrim(r); }
  return r;
}
const peval = (a, t, p) => a.reduceRight((acc, c) => md(acc * t + c, p), 0n);
function matPoly(c, A, p) { // Σ c_i A^i
  const n = A.length;
  let acc = range(n).map(() => Array(n).fill(0n)), power = eye(n);
  for (const ci of c) { acc = acc.map((r, i) => r.map((x, j) => md(x + ci * power[i][j], p))); power = mul(power, A, p); }
  return acc;
}
const zeroMatrix = M => M.every(r => r.every(x => x === 0n));
// 構造のある行列（重なる固有値・Jordan 塊・スカラー行列）
function structured(n) {
  const M = matS(n, n, () => 0), vals = [ri(-2, 2), ri(-2, 2)], kind = ri(0, 3);
  for (let i = 0; i < n; ++i) {
    M[i][i] = S(kind === 0 ? vals[0] : pick(vals));
    if (kind >= 2 && i + 1 < n && chance(0.6)) M[i][i + 1] = "1";
  }
  if (kind === 3) for (let i = 0; i < n; ++i) for (let j = 0; j < n; ++j) if (chance(0.15)) M[i][j] = S(small(3));
  return M;
}
let brute = 0;
const ok = (id, input) => { const t = raw(id, input); return t.startsWith("EXC") ? null : t; };

// 逆行列：nullopt ⇔ det ≡ 0。それ以外は A·A⁻¹ = I（double は整数の行列で、誤差 1e-6 まで）
for (let t = 0; t < 300; ++t) {
  const mod = pick(PRIMES), p = B(mod), n = ri(0, 4), a = matS(n, n, () => small(5));
  if (n >= 2 && chance(0.3)) a[1] = a[0].slice();
  const out = ok("inverse", {mod, a}), A = big(a);
  if (out === "nullopt") assert.equal(md(det(A), p), 0n, `inverse ${mod} ${a}`);
  else { assert.notEqual(md(det(A), p), 0n); assert.deepEqual(mul(A, rows(out), p), eye(n), `inverse ${mod} ${a}`); }
  const dbl = ok("inverse", {mod: "double", epsilon: "1e-9", a});
  if (dbl === "nullopt") assert.equal(det(A), 0n, `inverse double ${a}`);
  else {
    assert.notEqual(det(A), 0n);
    const X = dbl === "(0x0)" ? [] : dbl.split("; ").map(r => r.split(" ").map(Number));
    for (let i = 0; i < n; ++i) for (let j = 0; j < n; ++j) assert.ok(Math.abs(a[i].reduce((s, x, k) => s + Number(x) * X[k][j], 0) - (i === j ? 1 : 0)) < 1e-6, `inverse double ${a}`);
  }
  brute++;
}
// GF(2) の連立方程式：x0〜x(variables−1) の全探索で解の集合を作り、status・rank・particular・basis と比べる
for (let t = 0; t < 300; ++t) {
  const bits = ri(1, 6), variables = ri(0, bits), r = ri(0, 5);
  const a = matS(r, bits, () => 0).map(row => row.map((_, j) => (j < variables ? S(ri(0, 1)) : "0")));
  if (r >= 2 && chance(0.3)) a[1] = a[0].slice();
  const b = range(r).map(() => S(ri(0, 1)));
  const [status, rank, , particular, basis] = parts(ok("gf2_gauss", {bits: S(bits), variables: S(variables), a, b}));
  const satisfies = (x, rhs) => a.every((row, i) => row.reduce((s, v, j) => s ^ (Number(v) & (x >> j) & 1), 0) === (rhs ? Number(b[i]) : 0));
  const sols = range(1 << variables).filter(x => satisfies(x, true));
  const asNumber = s => [...s].reduce((x, c, j) => x | (Number(c) << j), 0);
  if (!sols.length) { assert.equal(status, "no_solution"); brute++; continue; }
  assert.equal(status, sols.length === 1 ? "unique" : "multiple", `gf2 ${a} ${b}`);
  assert.equal(1 << (variables - Number(rank)), sols.length);
  const base = basis === "-" ? [] : basis.split(" ").map(asNumber);
  assert.equal(base.length, variables - Number(rank));
  const span = new Set([0]);
  for (const v of base) { assert.ok(satisfies(v, false)); for (const x of [...span]) span.add(x ^ v); }
  assert.deepEqual([...span].map(x => x ^ asNumber(particular)).sort((x, y) => x - y), sols, `gf2 ${a} ${b}`);
  brute++;
}
// 部分空間の交差：dim = dim U + dim W − dim(U + W)、結果の各ベクトルは両方に入り、互いに独立。xor 版は全要素の集合で比べる
for (let t = 0; t < 300; ++t) {
  const mod = pick(PRIMES), p = B(mod), d = ri(1, 4), a = matS(ri(0, 3), d, () => small(3)), b = matS(ri(0, 3), d, () => small(3));
  if (a.length && b.length && chance(0.4)) b[0] = a[0].slice();
  const out = ok("space_intersection", {kind: "mod", mod, a, b});
  if (out === null) continue;
  const [k, text] = parts(out), R = k === "0" ? [] : rows(text), A = big(a), W = big(b);
  assert.equal(Number(k), rankMod(A, p) + rankMod(W, p) - rankMod([...A, ...W], p), `intersection ${mod} ${a} / ${b}`);
  assert.equal(rankMod(R, p), R.length);
  for (const v of R) { assert.equal(rankMod([...A, v], p), rankMod(A, p)); assert.equal(rankMod([...W, v], p), rankMod(W, p)); }
  const xa = range(ri(0, 4)).map(() => S(ri(0, 63))), xb = range(ri(0, 4)).map(() => S(ri(0, 63)));
  if (xa.length && xb.length && chance(0.4)) xb[0] = xa[0];
  const spanOf = xs => { const s = new Set([0n]); for (const v of xs) for (const x of [...s]) s.add(x ^ B(v)); return s; };
  const [kx, list] = parts(ok("space_intersection", {kind: "xor", xa, xb})), both = [...spanOf(xa)].filter(x => spanOf(xb).has(x));
  const got = spanOf(list === "-" ? [] : list.split(" "));
  assert.equal(got.size, 2 ** Number(kx));
  assert.deepEqual([...got].sort(), both.sort(), `xor intersection ${xa} / ${xb}`);
  brute += 2;
}
// 特性多項式：t = 0〜n で det(tI − A) と一致（Hessenberg 法・Krylov 法の両方。double は整数の行列で相対誤差 1e-6 まで）
const charOf = (A, p) => { const n = A.length; return range(n + 1).map(x => md(det(A.map((r, i) => r.map((v, j) => (i === j ? B(x) : 0n) - v))), p)); };
for (let t = 0; t < 250; ++t) {
  const mod = pick(PRIMES), p = B(mod), n = ri(0, 5), a = chance(0.4) ? structured(n) : matS(n, n, () => small(4)), A = big(a);
  const c = vec(ok("characteristic_polynomial", {mod, a}));
  assert.equal(c.length, n + 1); assert.equal(c[n], 1n);
  const want = charOf(A, p);
  range(n + 1).forEach(x => assert.equal(peval(c, B(x), p), want[x], `charpoly ${mod} ${a}`));
  const fast = ok("characteristic_polynomial_fast", {mod, a, attempts: S(ri(0, 3)), seed: S(ri(0, 1e9)), cutoff: S(pick([1, 2, 32]))});
  assert.equal(parts(fast)[0], c.join(" "), `charpoly fast ${mod} ${a}`);
  const real = ok("characteristic_polynomial", {mod: "double", a}).split(" ").map(Number);
  range(n + 1).forEach(x => {
    const exact = Number(det(A.map((r, i) => r.map((v, j) => (i === j ? B(x) : 0n) - v)))), value = real.reduceRight((s, ci) => s * x + ci, 0);
    assert.ok(Math.abs(value - exact) <= 1e-6 * Math.max(1, Math.abs(exact)), `charpoly double ${a}: ${value} / ${exact}`);
  });
  brute += 3;
}
// 最小多項式：monic、m(A) = 0、I, A, …, A^(d−1) は独立（だから最小）、特性多項式を割り切る
for (let t = 0; t < 250; ++t) {
  const mod = pick(PRIMES), p = B(mod), n = ri(0, 5), a = chance(0.6) ? structured(n) : matS(n, n, () => small(3)), A = big(a);
  const m = vec(ok("minimal_polynomial", {mod, a})), dgr = m.length - 1;
  assert.equal(m[dgr], 1n);
  assert.ok(zeroMatrix(matPoly(m, reduce(A, p), p)), `minimal ${mod} ${a}`);
  let power = eye(n);
  const flat = [];
  for (let i = 0; i < dgr; ++i) { flat.push(power.flat()); power = mul(power, reduce(A, p), p); }
  if (n) assert.equal(rankMod(flat, p), dgr, `minimal ${mod} ${a}`);
  assert.deepEqual(pmod(vec(ok("characteristic_polynomial", {mod, a})), m, p), []);
  brute++;
}
// Frobenius 標準形：basis·inverse = I、A·basis = basis·form、form は不変因子の同伴行列を並べたもの、
// 不変因子は前が後を割り切り、積は特性多項式
for (let t = 0; t < 250; ++t) {
  const mod = pick(PRIMES), p = B(mod), n = ri(0, 4), a = chance(0.6) ? structured(n) : matS(n, n, () => small(3)), A = reduce(big(a), p);
  const [fs, form, basis, inverse] = parts(ok("frobenius_normal_form", {mod, a})), F = rows(form), P = rows(basis), Q = rows(inverse);
  const factors = fs === "-" ? [] : fs.split(" / ").map(vec);
  assert.deepEqual(mul(P, Q, p), eye(n)); assert.deepEqual(mul(A, P, p), mul(P, F, p), `frobenius ${mod} ${a}`);
  const companion = range(n).map(() => Array(n).fill(0n));
  let offset = 0;
  for (const f of factors) {
    const d = f.length - 1;
    assert.equal(f[d], 1n);
    for (let j = 0; j < d; ++j) { if (j + 1 < d) companion[offset + j + 1][offset + j] = 1n; companion[offset + j][offset + d - 1] = md(-f[j], p); }
    offset += d;
  }
  assert.equal(offset, n); assert.deepEqual(F, companion, `frobenius form ${mod} ${a}`);
  for (let i = 0; i + 1 < factors.length; ++i) assert.deepEqual(pmod(factors[i + 1], factors[i], p), []);
  assert.deepEqual(factors.reduce((x, f) => pmul(x, f, p), [1n]), vec(ok("characteristic_polynomial", {mod, a})));
  brute++;
}
// 疎行列：y = A x を密な行列で計算した値と比べる（法 12・1 と long long も）。offsets は単調で、最後が値の個数
for (let t = 0; t < 300; ++t) {
  const mod = pick([...PRIMES, "12", "1", "long long"]), r = ri(0, 4), c = ri(0, 4), k = r && c ? ri(0, 7) : 0;
  const entries = range(k).map(() => [S(ri(0, r - 1)), S(ri(0, c - 1)), S(small(9))]), x = range(c).map(() => S(small(9)));
  const out = ok("sparse_matrix", {mod, rows: S(r), cols: S(c), entries, x});
  const [offsets, , values, y] = parts(out), dense = range(r).map(() => Array(c).fill(0n)), m = mod === "long long" ? null : B(mod);
  for (const [i, j, v] of entries) dense[i][j] += B(v);
  assert.deepEqual(vec(y), apply(dense, x.map(B), m), `sparse ${mod} ${JSON.stringify(entries)} ${x}`);
  const off = vec(offsets);
  assert.equal(off.length, r + 1); assert.ok(off.every((v, i) => !i || off[i - 1] <= v)); assert.equal(Number(off[r]), vec(values).length);
  brute++;
}
// ブラックボックス：annihilator に特性多項式を渡すと、power は A^e v、solve の答えは A x = b（det ≠ 0 なら必ず答えがある）。
// krylov は uᵀ A^i v。Wiedemann の solve の答えは A x = b、polynomial は列 uᵀ A^i v（i < 2n）を消す多項式
for (let t = 0; t < 250; ++t) {
  const mod = pick(PRIMES), p = B(mod), n = ri(1, 4), a = matS(n, n, () => small(4)), A = reduce(big(a), p);
  const annihilator = vec(ok("characteristic_polynomial", {mod, a})).map(S), v = range(n).map(() => S(small(9))), e = ri(0, 12);
  let want = v.map(B).map(x => md(x, p));
  for (let i = 0; i < e; ++i) want = apply(A, want, p);
  assert.deepEqual(vec(ok("black_box", {op: "power", mod, a, v, exponent: S(e), annihilator})), want, `black_box power ${mod} ${a}`);
  const b = range(n).map(() => S(small(9))), x = ok("black_box", {op: "solve", mod, a, b, annihilator});
  if (x === "nullopt") assert.equal(md(det(A), p), 0n); else assert.deepEqual(apply(A, vec(x), p), b.map(B).map(y => md(y, p)));
  const left = range(n).map(() => S(small(9))), right = range(n).map(() => S(small(9))), cnt = ri(0, 6);
  const seq = [];
  for (let i = 0, w = right.map(B); i < Math.max(cnt, 2 * n); ++i, w = apply(A, w, p)) seq.push(md(left.map(B).reduce((s, u, j) => s + u * w[j], 0n), p));
  assert.deepEqual(vec(ok("black_box", {op: "krylov", mod, a, left, right, count: S(cnt)})), seq.slice(0, cnt));
  const w = ok("wiedemann", {op: "solve", mod, a, b, attempts: S(ri(1, 4)), seed: S(ri(0, 1e9))});
  if (w !== "nullopt") assert.deepEqual(apply(A, vec(w), p), b.map(B).map(y => md(y, p)), `wiedemann ${mod} ${a}`);
  const poly = vec(ok("wiedemann", {op: "polynomial", mod, a, left, right})), dgr = poly.length - 1;
  assert.ok(dgr <= n && poly[dgr] === 1n);
  for (let i = 0; i + dgr < 2 * n; ++i) assert.equal(md(poly.reduce((s, ci, j) => s + ci * seq[i + j], 0n), p), 0n, `wiedemann polynomial ${mod} ${a}`);
  brute += 5;
}
// 低ランク更新：入力は A⁻¹。比 = det(I + Vᵀ A⁻¹ U)（行列式の補題）、nullopt ⇔ 比 ≡ 0、
// 答え X は X·(A + UVᵀ) = I、右から A⁻¹ を掛けて X·(I + UVᵀA⁻¹) = A⁻¹
for (let t = 0; t < 300; ++t) {
  const mod = pick(PRIMES), p = B(mod), n = ri(1, 3), k = ri(1, 2);
  const inverse = matS(n, n, () => small(4)), u = matS(n, k, () => small(3)), v = matS(n, k, () => small(3));
  const [X, ratio] = parts(ok("low_rank_update", {mod, inverse, u, v})), I = big(inverse), U = big(u), V = big(v);
  const K = mul(mul(transpose(V), I), U).map((r, i) => r.map((x, j) => x + (i === j ? 1n : 0n)));
  assert.equal(B(ratio), md(det(K), p), `low rank ${mod}`);
  if (X === "nullopt") assert.equal(B(ratio), 0n);
  else assert.deepEqual(mul(rows(X), mul(mul(U, transpose(V)), I).map((r, i) => r.map((x, j) => x + (i === j ? 1n : 0n))), p), reduce(I, p));
  brute++;
}
// 有限体の拡大：法 f を monic にし、演算は f で割った余りの多項式の計算と比べる（逆元・除算は掛けて戻す）
for (let t = 0; t < 300; ++t) {
  const mod = pick(["2", "3", "5", "7", "17"]), p = B(mod), dgr = ri(1, 3);
  const f = range(dgr + 1).map(() => S(ri(0, Number(p) - 1)));
  f[dgr] = S(ri(1, Number(p) - 1));
  const a = range(dgr).map(() => S(ri(0, Number(p) - 1))), b = range(dgr).map(() => S(ri(0, Number(p) - 1))), op = pick(["add", "subtract", "multiply", "divide", "inverse", "power"]), e = ri(0, 12);
  const out = raw("finite_extension_field", {mod, op, modulus: f, a, b, exponent: S(e)}), F = f.map(B), A = a.map(B), Bv = b.map(B);
  // 次数 3 以下なら、可約 ⇔ 根がある。可約な法は invalid_argument、0 の逆元は domain_error
  const reducible = dgr >= 2 && range(Number(p)).some(x => peval(F, B(x), p) === 0n);
  const zero = (op === "inverse" && A.every(x => !x)) || (op === "divide" && Bv.every(x => !x));
  assert.equal(out, reducible ? "EXC invalid_argument" : zero ? "EXC domain_error" : out, `extension ${mod} ${op} ${f} ${a} ${b}`);
  if (out.startsWith("EXC")) { brute++; continue; }
  const [monic, result] = parts(out), R = ptrim(vec(result));
  assert.deepEqual(pmul(vec(monic), [F[dgr]], p), ptrim(reduce([F], p)[0]));
  assert.equal(vec(result).length, dgr);
  const wants = {add: () => pmod(A.map((x, i) => x + Bv[i]), F, p), subtract: () => pmod(A.map((x, i) => x - Bv[i]), F, p), multiply: () => pmod(pmul(A, Bv, p), F, p),
    power: () => { let r = pmod([1n], F, p); for (let i = 0; i < e; ++i) r = pmod(pmul(r, A, p), F, p); return r; }};
  if (wants[op]) assert.deepEqual(R, wants[op](), `extension ${mod} ${op} ${f} ${a} ${b}`);
  else if (op === "inverse") assert.deepEqual(pmod(pmul(A, R, p), F, p), [1n]);
  else assert.deepEqual(pmod(pmul(R, Bv, p), F, p), pmod(A, F, p));
  brute++;
}
// 行列式（任意の法・整数）、Pfaffian（完全マッチングの符号つきの和、Pf² = det）、パーマネント（順列の展開）、ハフニアン（完全マッチング）
for (let t = 0; t < 300; ++t) {
  const n = ri(0, 5), a = matS(n, n, () => (chance(0.15) ? B(ri(-1e9, 1e9)) * B(ri(-1e9, 1e9)) : small(9))), A = big(a);
  const m = pick([1n, 2n, 12n, 97n, 360n, B(ri(2, 1e6)), 1000000007n * 998244353n]);
  assert.equal(B(ok("determinant_any_mod", {modulus: S(m), a})), md(det(A), m), `det mod ${m} ${a}`);
  assert.equal(B(ok("determinant_integer", {a})), det(A), `det integer ${a}`);
  const small4 = matS(n, n, () => small(4)), s4 = big(small4);
  assert.equal(B(ok("permanent", {type: pick(["BigInt", "long long"]), a: small4})), expand(s4, false), `permanent ${small4}`);
  const k = ri(0, 6), sym = range(k).map(() => Array(k).fill("0")), skew = range(k).map(() => Array(k).fill("0"));
  for (let i = 0; i < k; ++i) for (let j = i; j < k; ++j) { const x = small(4); sym[i][j] = sym[j][i] = S(x); if (i < j) { skew[i][j] = S(x); skew[j][i] = S(-x); } }
  assert.equal(B(ok("hafnian", {type: pick(["BigInt", "long long"]), a: sym})), matchingSum(big(sym), false), `hafnian ${sym}`);
  const mod = pick(PRIMES), p = B(mod), pf = B(ok("pfaffian", {mod, a: skew}));
  assert.equal(pf, md(matchingSum(big(skew), true), p), `pfaffian ${mod} ${skew}`);
  assert.equal(pf * pf % p, md(det(big(skew)), p));
  brute += 5;
}
// 半環の行列：積は三重ループ、累乗は単位行列から e 回掛ける（inf は到達できない）
const SEMI = {
  min: {zero: null, one: 0n, add: (x, y) => (x === null ? y : y === null ? x : x < y ? x : y), times: (x, y) => (x === null || y === null ? null : x + y)},
  max: {zero: null, one: 0n, add: (x, y) => (x === null ? y : y === null ? x : x > y ? x : y), times: (x, y) => (x === null || y === null ? null : x + y)},
  boolean: {zero: 0n, one: 1n, add: (x, y) => x | y, times: (x, y) => x & y},
};
for (let t = 0; t < 300; ++t) {
  const kind = pick(["min", "max", "boolean"]), R = SEMI[kind], val = () => (kind === "boolean" ? S(ri(0, 1)) : chance(0.25) ? "inf" : S(small(6)));
  const parse = x => (x === "inf" ? null : B(x)), show = x => (x === null ? "inf" : S(x));
  const smul = (X, Y) => X.map(r => range(Y[0].length).map(j => r.reduce((s, x, k) => R.add(s, R.times(x, Y[k][j])), R.zero)));
  const n = ri(1, 4), c = ri(1, 4), a = matS(n, n, val), b = matS(n, c, val), e = ri(0, 6);
  let power = range(n).map(i => range(n).map(j => (i === j ? R.one : R.zero)));
  for (let i = 0; i < e; ++i) power = smul(power, a.map(r => r.map(parse)));
  assert.equal(ok("semiring_matrix", {semiring: kind, op: "power", a, exponent: S(e)}), power.map(r => r.map(show).join(" ")).join("; "), `semiring ${kind} ${a} ^${e}`);
  assert.equal(ok("semiring_matrix", {semiring: kind, op: "product", a, b}), smul(a.map(r => r.map(parse)), b.map(r => r.map(parse))).map(r => r.map(show).join(" ")).join("; "));
  brute += 2;
}
// Smith 標準形：L·A·R = D、|det L| = |det R| = 1、D は対角で正の d_i が前から割り切る。
// 合同式は Z_m^列 の全探索で解の個数を数えて Π orders と比べ、整数の系は A x = b と零空間を確かめる
for (let t = 0; t < 300; ++t) {
  const r = ri(1, 3), c = ri(1, 3), a = matS(r, c, () => small(6)), A = big(a);
  if (r >= 2 && chance(0.3)) a[1] = a[0].slice();
  const [D, L, Rm, rk] = parts(ok("smith_normal_form", {op: "smith", a: a})), Dm = rows(D), Lm = rows(L), Rr = rows(Rm), rank = Number(rk), A2 = big(a);
  assert.deepEqual(mul(mul(Lm, A2), Rr), Dm, `smith ${a}`);
  assert.equal(det(Lm) ** 2n, 1n); assert.equal(det(Rr) ** 2n, 1n);
  assert.equal(rank, rankMod(A2, BIGP));
  for (let i = 0; i < r; ++i) for (let j = 0; j < c; ++j) if (i !== j) assert.equal(Dm[i][j], 0n);
  for (let i = 0; i < Math.min(r, c); ++i) {
    if (i < rank) { assert.ok(Dm[i][i] > 0n); if (i + 1 < rank) assert.equal(Dm[i + 1][i + 1] % Dm[i][i], 0n); } else assert.equal(Dm[i][i], 0n);
  }
  const b = range(r).map(() => S(small(9))), m = B(ri(1, 12));
  const [solvable, particular, generators, orders] = parts(ok("smith_normal_form", {op: "congruence", a, b, modulus: S(m)}));
  let count = 0;
  for (let code = 0; code < Number(m) ** c; ++code) {
    const x = range(c).map(j => B(Math.floor(code / Number(m) ** j) % Number(m)));
    if (apply(A2, x, m).every((y, i) => y === md(B(b[i]), m))) count++;
  }
  assert.equal(solvable, count ? "1" : "0", `congruence ${a} ${b} mod ${m}`);
  if (count) {
    assert.deepEqual(apply(A2, vec(particular), m), b.map(y => md(B(y), m)));
    for (const g of generators === "-" ? [] : rows(generators)) assert.ok(apply(A2, g, m).every(y => y === 0n));
    assert.equal(vec(orders).reduce((s, o) => s * o, 1n), B(count));
  }
  const [isolv, ix, kernel] = parts(ok("smith_normal_form", {op: "integer", a, b}));
  if (isolv === "1") {
    assert.deepEqual(apply(A2, vec(ix)), b.map(B));
    const ker = kernel === "-" ? [] : rows(kernel);
    assert.equal(ker.length, c - rank);
    for (const k of ker) assert.ok(apply(A2, k).every(y => y === 0n));
  }
  void A;
  brute += 3;
}
// Hermite 標準形：left·A = form、|det left| = 1（同じ格子）、階段形で pivot は正、pivot の上は 0 以上 pivot 未満、残りの行は 0
for (let t = 0; t < 300; ++t) {
  const r = ri(1, 4), c = ri(1, 4), a = matS(r, c, () => small(9));
  if (r >= 2 && chance(0.3)) a[1] = a[0].slice();
  const [form, left, pv] = parts(ok("hermite_normal_form", {a})), H = rows(form), U = rows(left), pivots = vec(pv).map(Number), A = big(a);
  assert.deepEqual(mul(U, A), H, `hermite ${a}`);
  assert.equal(det(U) ** 2n, 1n);
  assert.equal(pivots.length, rankMod(A, BIGP));
  pivots.forEach((col, i) => {
    assert.ok(i === 0 || pivots[i - 1] < col);
    assert.ok(H[i][col] > 0n);
    for (let j = 0; j < col; ++j) assert.equal(H[i][j], 0n);
    for (let k = 0; k < i; ++k) assert.ok(H[k][col] >= 0n && H[k][col] < H[i][col]);
    for (let k = i + 1; k < r; ++k) assert.equal(H[k][col], 0n);
  });
  for (let i = pivots.length; i < r; ++i) assert.ok(H[i].every(x => x === 0n));
  brute++;
}
// GF(2) の多項式：ビットの配列での繰り上がり無しの積・割り算と比べる。拡張 Euclid は x·a + y·b = g で g が a・b を割り切る
// （だから g は最大公約式）。既約判定は次数 deg/2 以下のすべての多項式で割ってみる
const bitsOf = x => [...x.toString(2)].reverse().map(Number);
const fromBits = bs => bs.reduceRight((x, v) => (x << 1n) | B(v), 0n);
const clmul = (x, y) => { const X = bitsOf(x), Y = bitsOf(y), out = Array(X.length + Y.length).fill(0); X.forEach((u, i) => Y.forEach((v, j) => { out[i + j] ^= u & v; })); return fromBits(out); };
const deg2 = x => (x === 0n ? -1 : x.toString(2).length - 1);
const rem2 = (x, y) => { const X = bitsOf(x); for (let i = X.length - 1; i >= deg2(y); --i) if (X[i]) bitsOf(y).forEach((v, j) => { X[i - deg2(y) + j] ^= v; }); return fromBits(X); };
for (let t = 0; t < 400; ++t) {
  const a = B(ri(0, 4095)), b = B(pick([0, 1, 2, 3, ri(0, 4095), ri(0, 63)])), e = ri(0, 20);
  assert.equal(B(ok("gf2_polynomial", {op: "multiply", a: S(a), b: S(b)})), clmul(a, b));
  if (b) {
    const [q, r] = ok("gf2_polynomial", {op: "divmod", a: S(a), b: S(b)}).split(" ").map(B);
    assert.ok(deg2(r) < deg2(b)); assert.equal(clmul(q, b) ^ r, a);
  }
  const [g, x, y] = ok("gf2_polynomial", {op: "extended_gcd", a: S(a), b: S(b)}).split(" ").map(B);
  assert.equal(clmul(x, a) ^ clmul(y, b), g, `xgcd ${a} ${b}`);
  if (g) { assert.equal(rem2(a, g), 0n); assert.equal(rem2(b, g), 0n); } else assert.ok(!a && !b);
  assert.equal(B(ok("gf2_polynomial", {op: "gcd", a: S(a), b: S(b)})), g);
  if (deg2(b) >= 1) {
    const inv = ok("gf2_polynomial", {op: "inverse", a: S(a), b: S(b)});
    if (inv === "nullopt") assert.notEqual(g, 1n); else { assert.equal(g, 1n); assert.equal(rem2(clmul(a, B(inv)), b), 1n); assert.ok(deg2(B(inv)) < deg2(b)); }
    let want = rem2(1n, b);
    for (let i = 0; i < e; ++i) want = rem2(clmul(want, a), b);
    assert.equal(B(ok("gf2_polynomial", {op: "power", a: S(a), b: S(b), exponent: S(e)})), want);
  }
  const d = deg2(a);
  let irreducible = d >= 1;
  for (let q = 2n; irreducible && deg2(q) <= d / 2; ++q) if (rem2(a, q) === 0n) irreducible = false;
  assert.equal(ok("gf2_polynomial", {op: "is_irreducible", a: S(a)}), irreducible ? "1" : "0", `irreducible ${a}`);
  brute += 6;
}

// ---- 入力の誤り：図の上限・書式は日本語の説明、C++ の例外は「C++ は … を投げます」、素数でない法はコンパイルできない旨 --------
const ERRORS = [
  ["inverse", {mod: "998244353", a: [["1", "2"], ["3", "4"], ["5", "6"]]}, /invalid_argument/],
  ["inverse", {mod: "12", a: [["1"]]}, /static_assert/],
  ["inverse", {mod: "13", a: [["1"]]}, /から選んで/],
  ["inverse", {mod: "998244353", a: [["1", "x"]]}, /成分/],
  ["inverse", {mod: "998244353", a: [[]]}, /値の無い行/],
  ["gf2_gauss", {bits: "3", a: [["1", "0"]], b: ["1"]}, /Bits = 3/],
  ["gf2_gauss", {bits: "3", variables: "2", a: [["0", "0", "1"]], b: ["1"]}, /invalid_argument/],
  ["space_intersection", {kind: "mod", mod: "97", a: [["1", "2"]], b: [["1", "2", "3"]]}, /invalid_argument/],
  ["characteristic_polynomial", {mod: "97", a: [["1", "2"]]}, /invalid_argument/],
  ["frobenius_normal_form", {mod: "97", a: matS(5, 5, () => 1)}, /4×4/],
  ["sparse_matrix", {mod: "97", rows: "2", cols: "2", entries: [["2", "0", "1"]], x: ["1", "1"]}, /out_of_range|invalid_argument/],
  ["black_box", {op: "power", mod: "97", a: [["1"]], v: ["1", "2"], exponent: "3", annihilator: ["1", "1"]}, /invalid_argument/],
  ["low_rank_update", {mod: "97", inverse: [["1"]], u: [["1", "2"]], v: [["1"]]}, /invalid_argument/],
  ["finite_extension_field", {mod: "3", op: "inverse", modulus: ["1", "0", "1"], a: ["0", "0"], b: ["1", "0"]}, /domain_error/],
  ["determinant_integer", {a: [["1", "2"]]}, /invalid_argument/],
  ["semiring_matrix", {semiring: "min", op: "product", a: [["1", "2"]], b: [["1", "2"]]}, /invalid_argument/],
  ["pfaffian", {mod: "97", a: [["1", "0"], ["0", "0"]]}, /invalid_argument/],
  ["permanent", {type: "BigInt", max_dimension: "2", a: matS(3, 3, () => 1)}, /length_error|invalid_argument/],
  ["hafnian", {type: "long long", a: matS(4, 4, () => 2n ** 40n), max_dimension: "22"}, /overflow_error/],
  ["smith_normal_form", {op: "congruence", a: [["1"]], b: ["1"], modulus: "0"}, /invalid_argument/],
  ["gf2_polynomial", {op: "multiply", a: "-1", b: "1"}, /invalid_argument/],
  ["gf2_polynomial", {op: "inverse", a: "3", b: "1"}, /invalid_argument/],
];
for (const [id, input, pattern] of ERRORS) assert.throws(() => check(id, input), pattern, `${id} ${JSON.stringify(input)}`);

// ---- ページ（app.js）を偽の Viewer で読み込み、例がすべて C++ と同じ値になることを確かめる -----------------------
global.LinearAlgebraModel = require(DIR + "model.js");
global.NTModular = require("../../visualizations/number_theory_basic/modular_model.js");
global.LinearAlgebraField = LF;
global.LinearAlgebraInteger = LI;
global.Figures = {};
let page;
global.Viewer = {start: p => { page = p; }};
require(DIR + "app.js");
const copy = x => JSON.parse(JSON.stringify(x));
assert.equal(page.modes.length, 26);
assert.equal(new Set(page.modes.map(m => m.id)).size, 26);
let EXAMPLE_COUNT = 0;
for (const mode of page.modes) {
  assert.ok(mode.examples.length >= 2, `${mode.id}: examples`);
  const want = EXAMPLE_CPP[mode.id];
  if (!FIELD.has(mode.id) && !INTEGER.has(mode.id)) {
    assert.equal(want, undefined);
    for (const ex of mode.examples) { try { checkSteps(mode.id, mode.run(copy(ex.input))); } catch (e) { assert.match(e.message, /C\+\+ は \w+ を投げます/, `${mode.id} ${ex.name}`); } }
    continue;
  }
  assert.ok(want && want.length === mode.examples.length, `${mode.id}: EXAMPLE_CPP`);
  mode.examples.forEach((ex, i) => {
    assert.ok(same(raw(mode.id, copy(ex.input)), want[i]), `${mode.id} ${ex.name}: ${raw(mode.id, copy(ex.input))} / C++ ${want[i]}`);
    if (want[i].startsWith("EXC")) assert.throws(() => mode.run(copy(ex.input)), new RegExp(`C\\+\\+ は ${want[i].slice(4)} を投げます`), `${mode.id} ${ex.name}`);
    else checkSteps(mode.id, mode.run(copy(ex.input)));
    EXAMPLE_COUNT++;
  });
}
assert.deepEqual(new Set(Object.keys(EXAMPLE_CPP)), new Set([...FIELD, ...INTEGER]));

// ---- 手順の記録はそれぞれ別の値（後の手順を作るときに前の手順を書き換えない）-------------------------
function objects(x, out = new Set()) { if (x && typeof x === "object" && !out.has(x)) { out.add(x); for (const v of Object.values(x)) objects(v, out); } return out; }
for (const mode of page.modes) {
  const input = copy(mode.examples[0].input), out = mode.run(input), first = JSON.stringify(out.steps);
  for (let i = 1; i < out.steps.length; i++) { const prev = objects(out.steps[i - 1]); for (const o of objects(out.steps[i])) assert.ok(!prev.has(o), `${mode.id}: step ${i} shares an object with step ${i - 1}`); }
  assert.equal(JSON.stringify(mode.run(input).steps), first, `${mode.id}: running twice gives the same steps`);
}

console.log(`linear_algebra variants model: ${CPP.length} C++ fixtures, ${EXAMPLE_COUNT} examples, ${brute} brute-force checks, ${runs} runs, ${steps} steps; ok`);
