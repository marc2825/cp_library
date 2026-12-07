"use strict";
// 構文解析（parsing）のページの 3 件（式の構文解析と評価・DFA/NFA の操作・正規表現から NFA）を確かめる。
// ・作業中に C++（parsing/*.hpp）で出した値（下の CPP。ParseError の種類と位置を含む）と比べる。作業中は同じ比較を乱択入力で
//   約 1 万 6 千件（3 件それぞれ 5 千件ほど。例外を含む）行い、すべて一致した。
// ・ページの例がすべて C++ と同じ値になることを確かめる（EXAMPLE_CPP）。
// ・素朴な別実装と乱択で比べる：式は乱択した木を直接評価した値（結合の向き・優先順位も）、DFA/NFA は語の直接の模擬・
//   長さ 6 までの全語での言語の一致・Myhill–Nerode による最小状態数・0〜上限の直接の数え上げ、正規表現は JavaScript の RegExp。
// ・入力の誤り、手順の形と独立性を確かめる。
const assert = require("node:assert/strict");
const DIR = "../../visualizations/parsing/";
const P = require(DIR + "model.js");
let seed = 20261209;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const ri = (lo, hi) => lo + random(hi - lo + 1);
const pick = xs => xs[random(xs.length)];
const chance = q => random(1000) < q * 1000;
const range = n => Array.from({length: n}, (_, i) => i);
const S = String;

let runs = 0, steps = 0;
function checkSteps(id, out) {
  assert.ok(out.steps.length, `${id}: steps`);
  assert.equal(out.steps[0].op, -1, `${id}: first step`);
  for (const step of out.steps) {
    assert.ok(step.op === -1 || step.op === 0);
    assert.ok(!/undefined|NaN|\[object|\bnull\b/.test(step.title + step.detail), `${id}: text ${step.title} ${step.detail}`);
    assert.ok(Array.isArray(step.panels) && step.panels.length, `${id}: panels (${step.title})`);
    for (const panel of step.panels) {
      const hot = panel.hot || [];
      if (panel.strip) {
        for (const v of panel.strip) assert.equal(typeof v, "string");
        if (panel.labels) assert.equal(panel.labels.length, panel.strip.length);
        for (const i of hot) assert.ok(i >= 0 && i < panel.strip.length, `${id}: strip hot ${i} (${panel.title})`);
      } else {
        assert.ok(Array.isArray(panel.columns) && Array.isArray(panel.rows), `${id}: panel kind`);
        for (const row of panel.rows) { assert.equal(row.length, panel.columns.length, `${id}: table row width (${panel.title})`); for (const v of row) assert.equal(typeof v, "string"); }
        for (const i of hot) assert.ok(i >= 0 && i < panel.rows.length, `${id}: table hot ${i} (${panel.title})`);
      }
    }
  }
  JSON.stringify(out.steps); JSON.stringify(out.result);
  runs++; steps += out.steps.length;
}
function check(id, input) {
  const copy = JSON.stringify(input), out = P.run(id, input);
  assert.equal(JSON.stringify(input), copy, `${id}: input must not change`);
  checkSteps(id, out);
  return out;
}
function raw(id, input) {
  try { return check(id, input).raw; } catch (e) {
    const pe = /ParseError::(\w+)、byte (\d+)/.exec(e.message), m = /（C\+\+ は (\w+) を投げます）/.exec(e.message);
    if (pe) return `EXC ParseError ${pe[1]} ${pe[2]}`;
    if (m) return `EXC ${m[1]}`;
    throw e;
  }
}
const ok = (id, input) => { const t = raw(id, input); assert.ok(!t.startsWith("EXC"), `${id} ${JSON.stringify(input)}: ${t}`); return t; };

// ---- C++ の出力（作業中の乱択比較から、種類ごとに答え 4 件と例外 3 件ほどを選んだもの）--------------------------------
// raw の書式：expression_parser は「節点の数 | 種類:begin:end:token:left:right:演算 … | 根 | 値」（ParseError は「EXC ParseError 種類 位置」）、
// automata は DFA を「状態の数 開始 受理のビット 遷移の行」で書き、regex_nfa は「状態の数 | 開始 | 受理 | 辺の数 辺の並びの値 | 一致」。
const CPP = [
  ["expression_parser",{"expression":"18 %5","variables":["x 0","y 2","z 1"],"max_nodes":"1000000","max_depth":"256","max_exponent":"1000000"},"3 | 0:0:2:0:-1:-1:0 0:4:5:4:-1:-1:0 3:0:5:3:0:1:37 | 2 | 3"],
  ["expression_parser",{"expression":"92827","variables":["x 5","y 1","z 3"],"max_nodes":"1000000","max_depth":"256","max_exponent":"1000000"},"1 | 0:0:5:0:-1:-1:0 | 0 | 92827"],
  ["expression_parser",{"expression":"007","variables":["x -5","y -2","z 2"],"max_nodes":"1000000","max_depth":"256","max_exponent":"1000000"},"1 | 0:0:3:0:-1:-1:0 | 0 | 7"],
  ["expression_parser",{"expression":"+z -y+ z %007","variables":["x 5","y 2","z 2"],"max_nodes":"1000000","max_depth":"3","max_exponent":"1"},"8 | 1:1:2:1:-1:-1:0 2:0:2:0:0:-1:43 1:4:5:4:-1:-1:0 3:0:5:3:1:2:45 1:7:8:7:-1:-1:0 0:10:13:10:-1:-1:0 3:7:13:9:4:5:37 3:0:13:5:3:6:43 | 7 | 2"],
  ["expression_parser",{"expression":"(y)/ y+17%x%6*(007)","variables":["y -3","z 4"],"max_nodes":"1000000","max_depth":"256","max_exponent":"1000000"},"EXC ParseError unknown_identifier 10"],
  ["expression_parser",{"expression":"(52566^ 11+ 35348 ^83284- -4/x)","variables":["x 0","y 3","z 2"],"max_nodes":"1000000","max_depth":"0","max_exponent":"1000000"},"EXC ParseError depth_limit 1"],
  ["expression_parser",{"expression":"++15(% 007^007","variables":["x -5","y -2","z 1"],"max_nodes":"1000000","max_depth":"256","max_exponent":"0"},"EXC ParseError unexpected_token 4"],
  ["automata",{"op":"product","max_states":"1000000","alphabet":"3","states":"3","start":"2","edges":["0 0 2","0 1 0","0 2 -1","1 1 -1","1 2 1","2 0 1","2 1 2","2 2 1"],"accepting":"0 1 2","words":["0 0","2 1"],"states_b":"3","start_b":"1","edges_b":["0 1 2","1 0 -1","2 0 -1","2 1 1","2 2 -1"],"accepting_b":"0 2","boolean":"symmetric_difference"},"4 0 1110 1,2,1 3,3,1 1,2,1 3,3,3 | 2,1 1,-1 2,-1 -1,-1 | 0 0"],
  ["automata",{"op":"digits","max_states":"1000000","alphabet":"10","states":"2","start":"0","edges":["0 0 1","0 1 -1","0 2 -1","0 4 -1","0 5 0","0 6 -1","0 7 0","0 9 0","1 0 0","1 1 -1","1 2 1","1 3 -1","1 5 1","1 6 -1","1 7 1","1 8 -1","1 9 0"],"accepting":"","words":["-"],"upper":"100","canonical":"yes"},"0"],
  ["automata",{"op":"dfa","max_states":"1000000","alphabet":"3","states":"3","start":"2","edges":["0 0 2","0 1 0","0 2 2","1 0 1","2 0 1","2 1 -1","2 2 0"],"accepting":"0","words":["-","0","-","1 1"]},"0 0 0 0 | 4 2 0111 2,0,2 1,3,3 1,3,0 3,3,3 | 3 0 001 1,1,2 1,1,1 0,2,0 | 2 1 0 | 2 1,3 0"],
  ["automata",{"op":"nfa","max_states":"1000000","alphabet":"2","states":"4","start":"2","edges":["1 0 1","2 1 0","2 0 0","2 -1 1","0 0 0","2 0 2","2 0 3"],"accepting":"1","words":["0 1","1 1 1","0"]},"0 0 1 | 4 0 1100 1,2 1,2 2,3 3,3 | 1,2 0,1,2,3 0 ∅ | 2 0 10 0,1 1,1"],
  ["automata",{"op":"product","max_states":"1000000","alphabet":"3","states":"0","start":"0","edges":[],"accepting":"","words":[],"states_b":"4","start_b":"0","edges_b":["0 0 2","0 1 1","1 0 0","1 1 -1","2 0 3","2 1 -1","3 0 0"],"accepting_b":"1 2 3","boolean":"symmetric_difference"},"EXC invalid_argument"],
  ["automata",{"op":"product","max_states":"1","alphabet":"3","states":"1","start":"0","edges":["0 1 0","0 2 0"],"accepting":"0","words":["-","0 0","-"],"states_b":"3","start_b":"0","edges_b":["0 1 2","0 2 0","1 1 2","2 0 -1"],"accepting_b":"2","boolean":"unite"},"EXC length_error"],
  ["automata",{"op":"digits","max_states":"1000000","alphabet":"10","states":"3","start":"2","edges":["0 0 1","0 2 1","0 3 2","0 4 1","0 5 -1","0 6 0","0 7 1","0 8 -1","0 9 -1","1 0 3","1 1 1","1 2 -1","1 3 2","1 4 1","1 5 1","1 6 1","1 7 0","1 8 1","1 9 0","2 0 1","2 1 0","2 2 1","2 3 -1","2 4 2","2 5 -1","2 6 0","2 7 2","2 8 2"],"accepting":"0","words":["6 4 1 1 7"],"upper":"8114","canonical":"yes"},"EXC out_of_range"],
  ["regex_nfa",{"pattern":"(cb?)ac|c","max_nodes":"1000000","max_depth":"256","words":["acA","ca","\nA"]},"15 | 13 | 14 | 15 72954690 | 0 0 0"],
  ["regex_nfa",{"pattern":"","max_nodes":"1000000","max_depth":"256","words":["cb","ac"]},"3 | 1 | 2 | 1 1011 | 0 0"],
  ["regex_nfa",{"pattern":"bc?","max_nodes":"1000000","max_depth":"1","words":["AAc\n","c..a","\"\""]},"7 | 1 | 6 | 6 428152983 | 0 0 0"],
  ["regex_nfa",{"pattern":"(()?)|(|[ab]+a)b","max_nodes":"1000000","max_depth":"256","words":[".bb","A\n"]},"19 | 17 | 18 | 22 214455010 | 0 0"],
  ["regex_nfa",{"pattern":".b|((b)+(b.?|[a*)|cb","max_nodes":"1000000","max_depth":"256","words":["Ac.A","b\nbb.","bcb"]},"EXC ParseError expected_closing 20"],
  ["regex_nfa",{"pattern":"\\xZ1**","max_nodes":"1000000","max_depth":"256","words":["b\nAa",".b.","\n"]},"EXC ParseError invalid_escape 2"],
  ["regex_nfa",{"pattern":"()c(|c**c)","max_nodes":"1000000","max_depth":"256","words":["c\n"]},"EXC ParseError unexpected_token 7"],
];
const EXAMPLE_CPP = {
  "expression_parser": ["11 | 0:1:2:1:-1:-1:0 0:3:4:3:-1:-1:0 3:1:4:2:0:1:94 2:0:4:0:2:-1:45 0:7:8:7:-1:-1:0 1:10:11:10:-1:-1:0 0:12:13:12:-1:-1:0 3:10:13:11:5:6:43 4:9:14:9:7:-1:0 3:7:14:8:4:8:42 3:0:14:5:3:9:43 | 10 | 11","12 | 0:0:1:0:-1:-1:0 0:2:3:2:-1:-1:0 0:4:5:4:-1:-1:0 3:2:5:3:1:2:94 3:0:5:1:0:3:94 0:8:9:8:-1:-1:0 3:0:9:6:4:5:37 0:13:14:13:-1:-1:0 2:12:14:12:7:-1:45 0:17:18:17:-1:-1:0 3:12:18:15:8:9:47 3:0:18:10:6:10:45 | 11 | 3","EXC ParseError expected_closing 6","EXC ParseError division_by_zero 2","EXC ParseError unknown_identifier 0"],
  "automata": ["0 0 1 0 1 | 4 0 0011 1,0 1,2 3,2 3,2 | 0 0,1 0,2 0,1,2 | 3 0 001 1,0 1,2 2,2","1 1 0 | 5 0 11101 1,2 3,4 3,4 3,3 4,4 | 4 0 0010 1,1 2,3 2,2 3,3 | 0 1 1 2 | 0 1,2 3 4","4 0 0010 1,2 0,3 1,2 0,3 | 0,0 1,0 0,1 1,1 | 1 0 1","34","EXC out_of_range"],
  "regex_nfa": ["15 | 9 | 14 | 17 370093841 | 1 1 0 1 1","9 | 3 | 8 | 265 944712282 | 1 1 1 1","11 | 1 | 10 | 10 976222557 | 1 1 0","EXC ParseError unexpected_token 2"],
};

for (const [id, input, want] of CPP) assert.equal(raw(id, input), want, `${id} ${JSON.stringify(input)}`);

let brute = 0;
// ---- 式：乱択した木を、結合の向きと優先順位に合わせてかっこを付けて文字列にし、木を直接評価した値と比べる ------------------
const PREC = {"+": 1, "-": 1, "*": 2, "/": 2, "%": 2, "^": 4};
function tree(depth) {
  if (depth > 3 || chance(0.3)) return {leaf: chance(0.75) ? BigInt(ri(0, 30)) : pick(["x", "y"])};
  if (chance(0.15)) return {unary: pick(["-", "+"]), child: tree(depth + 1)};
  return {op: pick(["+", "-", "*", "/", "%", "^"]), left: tree(depth + 1), right: tree(depth + 1)};
}
const VARS = {x: BigInt(ri(-4, 4)), y: BigInt(ri(1, 3))};
function value(t) {
  if (t.leaf !== undefined) return typeof t.leaf === "bigint" ? t.leaf : VARS[t.leaf];
  if (t.unary) { const v = value(t.child); return v === null || v === undefined ? v : t.unary === "-" ? -v : v; }
  const a = value(t.left), b = value(t.right);
  if (a === null || b === null) return null; // C++ が ParseError を投げる
  if (a === undefined || b === undefined) return undefined; // 図の上限（指数 256）を超える
  if (t.op === "+") return a + b; if (t.op === "-") return a - b; if (t.op === "*") return a * b;
  if (t.op === "/" || t.op === "%") return b ? (t.op === "/" ? a / b : a % b) : null;
  if (b < 0n) return null;
  return b > 256n ? undefined : a ** b;
}
// 子に要るかっこ：左の子は自分より弱い（^ は同じでも）とき、右の子は自分以下（^ は自分より弱い）とき。単項の子は 3 未満なら
const strength = t => (t.leaf !== undefined ? 9 : t.unary ? 3 : PREC[t.op]);
function render(t) {
  if (t.leaf !== undefined) return S(t.leaf);
  const wrap = (c, need) => (need ? `(${render(c)})` : render(c));
  if (t.unary) return t.unary + wrap(t.child, strength(t.child) < 3 || (t.child.unary && true));
  const p = PREC[t.op], left = strength(t.left), right = strength(t.right);
  const leftNeed = t.op === "^" ? left <= p : left < p, rightNeed = t.op === "^" ? right < p : right <= p;
  return `${wrap(t.left, leftNeed)} ${t.op} ${wrap(t.right, rightNeed)}`;
}
for (let trial = 0; trial < 600; ++trial) {
  const t = tree(0), text = render(t), want = value(t);
  if (Buffer.byteLength(text) > 40 || want === undefined) continue;
  const got = raw("expression_parser", {expression: text, variables: [`x ${VARS.x}`, `y ${VARS.y}`]});
  if (want === null) assert.ok(got.startsWith("EXC ParseError"), `${text}: ${got}`);
  else assert.equal(BigInt(got.split(" | ")[3]), want, `expression ${text}`);
  brute++;
}
// 結合の向きと単項の符号
assert.equal(ok("expression_parser", {expression: "2^3^2"}).split(" | ")[3], "512");
assert.equal(ok("expression_parser", {expression: "10-4-3"}).split(" | ")[3], "3");
assert.equal(ok("expression_parser", {expression: "-2^2"}).split(" | ")[3], "-4");
assert.equal(ok("expression_parser", {expression: "-7/2"}).split(" | ")[3], "-3");
assert.equal(ok("expression_parser", {expression: "-7%2"}).split(" | ")[3], "-1");

// ---- DFA / NFA：長さ 6 までの全語で言語を比べ、最小状態数は Myhill–Nerode で数える -----------------------------------------
const words = alphabet => { const out = [[]]; for (let len = 1; len <= 5; ++len) { const prev = out.filter(w => w.length === len - 1); for (const w of prev) for (let c = 0; c < alphabet; ++c) out.push([...w, c]); } return out; };
function randomDFA(alphabet) {
  const states = ri(1, 4), t = range(states).map(() => range(alphabet).map(() => (chance(0.8) ? ri(0, states - 1) : -1))), acc = range(states).filter(() => chance(0.4));
  return {states, start: ri(0, states - 1), t, acc, run(w) { let q = this.start; for (const c of w) { if (q < 0) return false; q = this.t[q][c]; } return q >= 0 && this.acc.includes(q); },
    input(suffix = "") { return {[`states${suffix}`]: S(this.states), [`start${suffix}`]: S(this.start), [`edges${suffix}`]: this.t.flatMap((r, q) => r.map((to, c) => `${q} ${c} ${to}`)), [`accepting${suffix}`]: this.acc.map(S)}; }};
}
const parseDFA = text => { const [n, start, acc, ...rows] = text.split(" "); const t = rows.map(r => r.split(",").map(Number)); return {n: Number(n), start: Number(start), acc: [...acc].map(Number), t,
  run(w) { let q = this.start; for (const c of w) { if (q < 0) return false; q = this.t[q][c]; } return q >= 0 && this.acc[q] === 1; }}; };
for (let trial = 0; trial < 200; ++trial) {
  const alphabet = ri(1, 3), a = randomDFA(alphabet), all = words(alphabet), sample = all.filter(() => chance(0.2)).slice(0, 8);
  const [accepts, comp, min, map] = ok("automata", {op: "dfa", alphabet: S(alphabet), ...a.input(), words: sample.map(w => (w.length ? w.join(" ") : "-"))}).split(" | ");
  assert.deepEqual(accepts === "-" ? [] : accepts.split(" ").map(Number), sample.map(w => (a.run(w) ? 1 : 0)));
  const c = parseDFA(comp), m = parseDFA(min);
  for (const w of all) { assert.equal(c.run(w), !a.run(w), "complement"); assert.equal(m.run(w), a.run(w), "minimized language"); }
  // Myhill–Nerode：到達できる状態を、長さ 6 までの後続の語での受理の並びで分ける（4 状態なら長さ 3 で十分）
  const reach = new Set([a.start]);
  for (const w of all) { let q = a.start; for (const ch of w) { if (q < 0) break; q = a.t[q][ch]; } reach.add(q); }
  const sig = q => all.map(w => { let r = q; for (const ch of w) { if (r < 0) break; r = a.t[r][ch]; } return r >= 0 && a.acc.includes(r) ? 1 : 0; }).join("");
  assert.equal(m.n, new Set([...reach].map(sig)).size, `minimal size ${JSON.stringify(a.t)}`);
  assert.equal(map.split(" ").length, a.states);
  // 積
  const b = randomDFA(alphabet), bo = pick(["intersection", "unite", "difference", "symmetric_difference"]);
  const prod = parseDFA(ok("automata", {op: "product", alphabet: S(alphabet), ...a.input(), ...b.input("_b"), boolean: bo, words: []}).split(" | ")[0]);
  const f = {intersection: (x, y) => x && y, unite: (x, y) => x || y, difference: (x, y) => x && !y, symmetric_difference: (x, y) => x !== y}[bo];
  for (const w of all) assert.equal(prod.run(w), f(a.run(w), b.run(w)), `product ${bo}`);
  // NFA：状態の集合を直接たどる
  const states = ri(1, 4), edges = range(ri(0, 7)).map(() => [ri(0, states - 1), ri(-1, alphabet - 1), ri(0, states - 1)]), acc = range(states).filter(() => chance(0.4)), start = ri(0, states - 1);
  const closure = set => { const out = new Set(set), st = [...set]; while (st.length) { const q = st.pop(); for (const [x, s, y] of edges) if (x === q && s === -1 && !out.has(y)) { out.add(y); st.push(y); } } return out; };
  const nrun = w => { let cur = closure([start]); for (const ch of w) { const next = []; for (const [x, s, y] of edges) if (cur.has(x) && s === ch) next.push(y); cur = closure(next); } return [...cur].some(q => acc.includes(q)); };
  const [, det, , mdet] = ok("automata", {op: "nfa", alphabet: S(alphabet), states: S(states), start: S(start), edges: edges.map(e => e.join(" ")), accepting: acc.map(S), words: []}).split(" | ");
  const d = parseDFA(det), md = parseDFA(mdet);
  for (const w of all) { assert.equal(d.run(w), nrun(w), "determinize"); assert.equal(md.run(w), nrun(w), "determinize then minimize"); }
  brute += 4;
}
// 桁 DP：0〜上限の整数を DFA で直接読む
for (let trial = 0; trial < 120; ++trial) {
  const states = ri(1, 3), t = range(states).map(() => range(10).map(() => (chance(0.85) ? ri(0, states - 1) : -1))), acc = range(states).filter(() => chance(0.5)), start = ri(0, states - 1);
  const upper = ri(0, 999), canonical = chance(0.5);
  let want = 0;
  for (let x = 0; x <= upper; ++x) {
    const digits = canonical ? S(x) : S(x).padStart(S(upper).length, "0");
    let q = start;
    for (const ch of digits) { if (q < 0) break; q = t[q][Number(ch)]; }
    if (q >= 0 && acc.includes(q)) ++want;
  }
  assert.equal(Number(ok("automata", {op: "digits", alphabet: "10", states: S(states), start: S(start), edges: t.flatMap((r, q) => r.map((to, c) => `${q} ${c} ${to}`)), accepting: acc.map(S), upper: S(upper), canonical: canonical ? "yes" : "no"})), want, `digits ${upper}`);
  brute++;
}

// ---- 正規表現：JavaScript の RegExp（全体一致、s フラグで . は改行にも一致）と比べる --------------------------------------
const atom = d => { const r = random(100); if (d < 2 && r < 20) return `(${re(d + 1)})`; if (r < 35) return pick(["[ab]", "[^a]", "[a-c]", "."]); return pick(["a", "b", "c"]); };
const rep = d => atom(d) + (chance(0.3) ? pick(["*", "+", "?"]) : "");
const re = d => range(ri(1, 2)).map(() => range(ri(0, 3)).map(() => rep(d)).join("")).join("|");
for (let trial = 0; trial < 400; ++trial) {
  const pattern = re(0);
  if (Buffer.byteLength(pattern) > 24) continue;
  const ws = range(ri(1, 5)).map(() => range(ri(0, 5)).map(() => pick(["a", "b", "c", "\n"])).join(""));
  const got = ok("regex_nfa", {pattern, words: ws.map(w => (w ? w : '""'))}).split(" | ")[4];
  const js = new RegExp(`^(?:${pattern})$`, "s");
  assert.equal(got, ws.map(w => (js.test(w) ? 1 : 0)).join(" "), `regex ${JSON.stringify(pattern)}`);
  brute++;
}

// ---- 入力の誤り ---------------------------------------------------------------------------------------------
const ERRORS = [
  ["expression_parser", {expression: "1 +"}, /ParseError::expected_operand、byte 3/],
  ["expression_parser", {expression: "(1"}, /expected_closing/],
  ["expression_parser", {expression: "1 2"}, /ParseError::unexpected_token、byte 2/],
  ["expression_parser", {expression: "2^-1"}, /negative_exponent/],
  ["expression_parser", {expression: "2^9", max_exponent: "8"}, /exponent_limit/],
  ["expression_parser", {expression: "((1))", max_depth: 1}, /depth_limit/],
  ["expression_parser", {expression: "1+2", max_nodes: 2}, /node_limit/],
  ["expression_parser", {expression: "2^300"}, /256/],
  ["expression_parser", {expression: "1", variables: ["x"]}, /名前 整数/],
  ["automata", {op: "dfa", alphabet: "2", states: "0", start: "0"}, /invalid_argument/],
  ["automata", {op: "dfa", alphabet: "2", states: "2", start: "0", edges: ["0 2 1"]}, /out_of_range/],
  ["automata", {op: "dfa", alphabet: "2", states: "1", start: "0", edges: [], words: ["2"]}, /out_of_range/],
  ["automata", {op: "nfa", alphabet: "2", states: "1", start: "0", edges: ["0 -2 0"]}, /out_of_range/],
  ["automata", {op: "nfa", alphabet: "2", states: "2", start: "0", edges: ["0 0 1", "1 0 0", "0 1 0", "1 1 1"], max_states: "1"}, /length_error/],
  ["automata", {op: "digits", alphabet: "2", states: "1", start: "0", upper: "10"}, /invalid_argument/],
  ["automata", {op: "fly"}, /操作は/],
  ["regex_nfa", {pattern: "a**"}, /ParseError::unexpected_token、byte 2/],
  ["regex_nfa", {pattern: "[b-a]"}, /invalid_range/],
  ["regex_nfa", {pattern: "\\x4"}, /invalid_escape/],
  ["regex_nfa", {pattern: "(a"}, /expected_closing/],
  ["regex_nfa", {pattern: "a", max_nodes: 1}, /node_limit/],
  ["regex_nfa", {pattern: "a".repeat(25)}, /24 バイト/],
];
for (const [id, input, pattern] of ERRORS) assert.throws(() => check(id, input), pattern, `${id} ${JSON.stringify(input)}`);

// ---- ページ（app.js）の例がすべて C++ と同じ値 ------------------------------------------------------------------
global.ParsingModel = P;
global.NTModular = require("../../visualizations/number_theory_basic/modular_model.js");
global.Figures = {};
let page;
global.Viewer = {start: p => { page = p; }};
require(DIR + "app.js");
const copy = x => JSON.parse(JSON.stringify(x));
assert.equal(page.modes.length, 3);
let EXAMPLE_COUNT = 0;
for (const mode of page.modes) {
  const want = EXAMPLE_CPP[mode.id];
  assert.ok(want && want.length === mode.examples.length, `${mode.id}: EXAMPLE_CPP`);
  mode.examples.forEach((ex, i) => {
    assert.equal(raw(mode.id, copy(ex.input)), want[i], `${mode.id} ${ex.name}`);
    if (want[i].startsWith("EXC")) assert.throws(() => mode.run(copy(ex.input)), /C\+\+ は \w+ を投げます/);
    else checkSteps(mode.id, mode.run(copy(ex.input)));
    EXAMPLE_COUNT++;
  });
}
function objects(x, out = new Set()) { if (x && typeof x === "object" && !out.has(x)) { out.add(x); for (const v of Object.values(x)) objects(v, out); } return out; }
for (const mode of page.modes) {
  const input = copy(mode.examples[0].input), out = mode.run(input), first = JSON.stringify(out.steps);
  for (let i = 1; i < out.steps.length; i++) { const prev = objects(out.steps[i - 1]); for (const o of objects(out.steps[i])) assert.ok(!prev.has(o), `${mode.id}: step ${i} shares an object`); }
  assert.equal(JSON.stringify(mode.run(input).steps), first);
}
console.log(`parsing model: ${CPP.length} C++ fixtures, ${EXAMPLE_COUNT} examples, ${brute} brute-force checks, ${runs} runs, ${steps} steps; ok`);
