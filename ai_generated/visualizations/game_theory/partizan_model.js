/* ゲーム理論：有限の partizan game の arena（partizan_game.hpp）と、超現実数の部分体 Q(ω)（omega_rational.hpp）の 2 件。
 * C++ と同じ順に計算し、手順を記録する。
 *   GTPartizan.run(id, input) → {steps, result, raw}
 * arena の ID は C++ と同じ順に振る（make の intern、add・negate の再帰の順、memo）。Q(ω) の係数は BigInt の分数
 * （../computational_geometry/kernel.js の Q）で、多項式の除算・gcd は basic_utility/detail/rational_polynomial.hpp と同じ順。
 */
(function (root) {
  "use strict";
  const K = (typeof module !== "undefined" && module.exports) ? require("../computational_geometry/kernel.js") : root.CGKernel;
  const {fail, thrown, recorder, table, vars, q} = K;
  const range = n => Array.from({length: n}, (_, i) => i);
  const INT = /^[-+]?\d+$/;
  const INT_MAX = 2147483647;
  const list = xs => (xs.length ? xs.join(", ") : "なし");
  function small(s, lo, hi, name) {
    s = String(s === undefined ? "" : s).trim();
    if (/[A-Za-z0-9_]$/.test(name)) name += " ";
    if (!INT.test(s)) fail(`${name}は整数にしてください（「${s}」）。`);
    const x = Number(s);
    if (!Number.isSafeInteger(x) || x < lo || x > hi) fail(`${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }

  // ================================ partizan game（PartizanGameArena）================================
  const PAGE_NODES = 500;
  const ORDER = ["less", "equal", "greater", "fuzzy"];
  const OUTCOME = {less: "right_wins", greater: "left_wins", equal: "previous_wins", fuzzy: "next_wins"};
  const OUTCOME_JA = {left_wins: "Left の勝ち", right_wins: "Right の勝ち", previous_wins: "後手の勝ち", next_wins: "先手の勝ち"};
  class Arena {
    constructor(maxNodes, maxBirthday) {
      if (!maxNodes || maxNodes > INT_MAX || maxBirthday < 0 || maxBirthday > 256)
        thrown("invalid_argument", "予算が不正です（max_nodes は 1〜INT_MAX、max_birthday は 0〜256。invalid partizan arena budget）");
      this.nodes = [{left: [], right: [], birthday: 0}];
      this.intern = new Map([["|", 0]]);
      this.sums = new Map(); this.negatives = new Map(); this.comparisons = new Map();
      this.maxNodes = maxNodes; this.maxBirthday = maxBirthday; this.trace = null;
    }
    check(id) { if (id < 0 || id >= this.nodes.length) thrown("out_of_range", `ID ${id} はまだありません（0〜${this.nodes.length - 1}。partizan game ID）`); }
    make(left, right) {
      let birthday = 0;
      for (const options of [left, right]) for (const id of options) { this.check(id); birthday = Math.max(birthday, this.nodes[id].birthday + 1); }
      if (birthday > this.maxBirthday) thrown("length_error", `誕生日 ${birthday} が max_birthday = ${this.maxBirthday} を超えます（partizan birthday budget exceeded）`);
      const norm = xs => [...new Set(xs)].sort((a, b) => a - b);
      left = norm(left); right = norm(right);
      const key = `${left.join(",")}|${right.join(",")}`;
      if (this.intern.has(key)) return this.intern.get(key);
      if (this.nodes.length === this.maxNodes) thrown("length_error", `ノード数が max_nodes = ${this.maxNodes} に達しました（partizan node budget exceeded）`);
      if (this.nodes.length >= PAGE_NODES) fail(`図では arena のノードを ${PAGE_NODES} 個までにしています。`);
      const id = this.nodes.length;
      this.nodes.push({left, right, birthday});
      this.intern.set(key, id);
      return id;
    }
    integer(value) {
      if (value > this.maxBirthday || value < -this.maxBirthday) thrown("length_error", `|${value}| が max_birthday = ${this.maxBirthday} を超えます（partizan integer exceeds birthday budget）`);
      let id = 0;
      if (value >= 0) for (let i = 0; i < value; ++i) id = this.make([id], []);
      else for (let i = 0; i > value; --i) id = this.make([], [id]);
      return id;
    }
    negate(id) {
      this.check(id);
      if (!id) return 0;
      if (this.negatives.has(id)) return this.negatives.get(id);
      const original = this.nodes[id];
      const left = original.right.map(o => this.negate(o)), right = original.left.map(o => this.negate(o));
      const result = this.make(left, right);
      this.negatives.set(id, result); this.negatives.set(result, id);
      return result;
    }
    add(a, b) {
      this.check(a); this.check(b);
      if (!a) return b;
      if (!b) return a;
      if (a > b) [a, b] = [b, a];
      const key = `${a},${b}`;
      if (this.sums.has(key)) return this.sums.get(key);
      const x = this.nodes[a], y = this.nodes[b], left = [], right = [];
      for (const o of x.left) left.push(this.add(o, b));
      for (const o of y.left) left.push(this.add(a, o));
      for (const o of x.right) right.push(this.add(o, b));
      for (const o of y.right) right.push(this.add(a, o));
      const result = this.make(left, right);
      this.sums.set(key, result);
      return result;
    }
    subtract(a, b) { return this.add(a, this.negate(b)); }
    lessEqual(a, b) {
      this.check(a); this.check(b);
      if (a === b) return true;
      const key = `${a},${b}`;
      if (this.comparisons.has(key)) return this.comparisons.get(key);
      let value = true, why = "反例がない";
      for (const o of this.nodes[a].left) if (this.lessEqual(b, o)) { value = false; why = `${a} の Left の選択肢 ${o} について ${b} ≤ ${o}`; break; }
      if (value) for (const o of this.nodes[b].right) if (this.lessEqual(o, a)) { value = false; why = `${b} の Right の選択肢 ${o} について ${o} ≤ ${a}`; break; }
      this.comparisons.set(key, value);
      if (this.trace) this.trace.push([`${a} ≤ ${b}`, value ? "true" : "false", why]);
      return value;
    }
    compare(a, b) {
      const le = this.lessEqual(a, b), ge = this.lessEqual(b, a);
      return le ? (ge ? "equal" : "less") : (ge ? "greater" : "fuzzy");
    }
    outcome(id) { return OUTCOME[this.compare(id, 0)]; }
  }
  // 表示用：各ノードの勝敗（別の arena の比較の memo を使わない。比較はノードを作らないので ID は変わらない）
  function outcomeOf(nodes) {
    const memo = new Map();
    const le = (a, b) => {
      if (a === b) return true;
      const key = `${a},${b}`;
      if (memo.has(key)) return memo.get(key);
      const v = !nodes[a].left.some(o => le(b, o)) && !nodes[b].right.some(o => le(o, a));
      memo.set(key, v);
      return v;
    };
    return nodes.map((_, id) => { const x = le(id, 0), y = le(0, id); return OUTCOME[x ? (y ? "equal" : "less") : (y ? "greater" : "fuzzy")]; });
  }
  const SHORT = {left_wins: "L", right_wins: "R", previous_wins: "P", next_wins: "N"};
  // 1 行に 1 回の呼び出し。{L… | R…}（make）・integer k・negate a・add a b・subtract a b・compare a b・less_equal a b・outcome a
  function parseCalls(input) {
    const rows = Array.isArray(input.calls) ? input.calls.map(r => (Array.isArray(r) ? r.join(" ") : String(r)).trim()).filter(Boolean) : [];
    if (rows.length > 12) fail("呼び出しは 12 個までにしてください。");
    const id = (s, k) => {
      if (!INT.test(s)) fail(`${k + 1} 行目の ID は整数にしてください（「${s}」）。`);
      const x = Number(s);
      if (!Number.isSafeInteger(x) || Math.abs(x) > INT_MAX) fail(`${k + 1} 行目の ID は int の範囲にしてください。`);
      return x;
    };
    return rows.map((row, k) => {
      if (row.includes("|")) {
        const body = row.replace(/^make\s*/, "").replace(/^\{/, "").replace(/\}$/, "");
        const parts = body.split("|");
        if (parts.length !== 2) fail(`${k + 1} 行目：make は「Left の ID… | Right の ID…」の形にしてください。`);
        const ids = s => s.trim().split(/[\s,]+/).filter(Boolean).map(t => id(t, k));
        if (ids(parts[0]).length + ids(parts[1]).length > 8) fail(`${k + 1} 行目：選択肢は合わせて 8 個までにしてください。`);
        return {op: "make", left: ids(parts[0]), right: ids(parts[1])};
      }
      const t = row.split(/[\s,]+/), op = t[0], args = t.slice(1);
      const arity = {integer: 1, negate: 1, add: 2, subtract: 2, compare: 2, less_equal: 2, outcome: 1}[op];
      if (!arity) fail(`${k + 1} 行目「${row}」：make（L… | R…）・integer・negate・add・subtract・compare・less_equal・outcome のどれかにしてください。`);
      if (args.length !== arity) fail(`${k + 1} 行目：${op} の引数は ${arity} 個です。`);
      if (op === "integer") {
        if (!INT.test(args[0]) || Math.abs(Number(args[0])) > INT_MAX) fail(`${k + 1} 行目：integer の値は int の範囲の整数にしてください。`);
        return {op, args: [Number(args[0])]};
      }
      return {op, args: args.map(s => id(s, k))};
    });
  }
  const gameText = n => `{${n.left.join(",")} | ${n.right.join(",")}}`;
  function partizan(input) {
    const {steps, emit} = recorder();
    const maxNodes = small(input.max_nodes, 0, 4294967295, "max_nodes"), maxBirthday = small(input.max_birthday, -1000, 1000, "max_birthday");
    const calls = parseCalls(input);
    const arena = new Arena(maxNodes, maxBirthday);
    const arenaPanels = (hotIds, highlight = []) => {
      const outs = outcomeOf(arena.nodes), n = arena.nodes.length, panels = [];
      if (n <= 24) {
        const edges = arena.nodes.flatMap((g, i) => [...g.left.map(v => [i, v, "L"]), ...g.right.map(v => [i, v, "R", "dashed"])]);
        panels.push({title: "arena（実線は Left、点線は Right の選択肢。下は勝敗）", graph: {n, edges, directed: true,
          sub: outs.map(o => SHORT[o]), active: highlight, classes: range(n).map(i => (hotIds.includes(i) ? "changed" : ""))}});
      }
      panels.push(table("arena のノード", ["ID", "{Left | Right}", "誕生日", "勝敗"], arena.nodes.map((g, i) => [i, gameText(g), g.birthday, OUTCOME_JA[outs[i]]]),
        {hot: hotIds, place: n <= 24 ? "details" : undefined}));
      return panels;
    };
    emit("PartizanGameArena を作る", `ID 0 は零ゲーム {|} です。max_nodes = ${maxNodes}、max_birthday = ${maxBirthday}。同じ {Left | Right}（選択肢は ID の集合）は同じ ID にまとめますが、値が等しい別の形は別の ID です（正規形への簡約はしません）。`,
      {nodes: 1}, arenaPanels([0]));
    const results = [];
    calls.forEach((c, k) => {
      const before = arena.nodes.length;
      arena.trace = [];
      let value, text, detail;
      if (c.op === "make") {
        value = arena.make(c.left, c.right);
        text = `make({${c.left.join(",")}}, {${c.right.join(",")}}) = ${value}`;
        detail = value < before ? "同じ選択肢の組がすでにあるので、その ID を返します。" : "選択肢の誕生日の最大 + 1 が誕生日です。新しい ID を振ります。";
      } else if (c.op === "integer") {
        value = arena.integer(c.args[0]);
        text = `integer(${c.args[0]}) = ${value}`;
        detail = c.args[0] >= 0 ? "n = {n − 1 |} を 0 から順に作ります。" : "−n = {| −(n − 1)} を 0 から順に作ります。";
      } else if (c.op === "negate") {
        value = arena.negate(c.args[0]);
        text = `negate(${c.args[0]}) = ${value}`;
        detail = "−G = {−G^R | −G^L}（Left と Right を入れ替えて、選択肢を再帰的に負にする）。結果は memo します。";
      } else if (c.op === "add" || c.op === "subtract") {
        value = c.op === "add" ? arena.add(...c.args) : arena.subtract(...c.args);
        text = `${c.op}(${c.args.join(", ")}) = ${value}`;
        detail = (c.op === "subtract" ? "G − H = G + (−H)。" : "") + "G + H = {G^L + H, G + H^L | G^R + H, G + H^R}（どちらか一方の成分を動かす）。0 との和はそのまま、和は ID の対で memo します。";
      } else if (c.op === "less_equal") {
        value = arena.lessEqual(...c.args);
        text = `less_equal(${c.args.join(", ")}) = ${value}`;
        detail = "G ≤ H ⇔ G の Left の選択肢 G^L に H ≤ G^L がなく、H の Right の選択肢 H^R に H^R ≤ G がない。";
      } else if (c.op === "compare") {
        value = arena.compare(...c.args);
        text = `compare(${c.args.join(", ")}) = ${value}`;
        detail = "G ≤ H と H ≤ G を両方調べます。どちらでもないなら fuzzy（比べられない）です。";
      } else {
        value = arena.outcome(c.args[0]);
        text = `outcome(${c.args[0]}) = ${value}`;
        detail = "G と 0 を比べます：G > 0 は Left の勝ち、G < 0 は Right の勝ち、G = 0 は後手の勝ち、比べられないなら先手の勝ち。";
      }
      results.push(typeof value === "boolean" ? (value ? 1 : 0) : value);
      const created = range(arena.nodes.length - before).map(i => before + i);
      const panels = arenaPanels(created, typeof value === "number" ? [value] : c.args || []);
      if (arena.trace.length) panels.unshift(table("新しく調べた ≤（memo にないもの）", ["比較", "結果", "理由"], arena.trace.slice(0, 16)));
      emit(`${k + 1} 行目：${text}`, `${detail}${created.length ? `新しいノード ${list(created)}。` : ""}`, {call: k + 1, value: String(value), nodes: arena.nodes.length}, panels);
    });
    const shown = calls.map((c, k) => `${k + 1}: ${c.op} → ${results[k]}`);
    return {steps, result: {results: shown.length ? shown.join(" ／ ") : "なし", nodes: arena.nodes.length}, raw: `${results.join(";")}|${arena.nodes.length}`};
  }

  // ================================ Q(ω)（OmegaRational）================================
  const ZERO = q(0n), ONE = q(1n);
  const isZero = x => x.n === 0n;
  function rat(s, name) {
    s = String(s).trim();
    let m;
    if ((m = /^([-+]?\d+)\/(\d+)$/.exec(s))) { if (BigInt(m[2]) === 0n) fail(`${name}の分母が 0 です。`); return q(BigInt(m[1].replace("+", "")), BigInt(m[2])); }
    if ((m = /^([-+]?)(\d*)\.(\d+)$/.exec(s)) && (m[2] || m[3])) return q(BigInt(`${m[1]}${m[2] || "0"}${m[3]}`), 10n ** BigInt(m[3].length));
    if (INT.test(s)) return q(BigInt(s.replace("+", "")));
    return fail(`${name}は整数・分数（a/b）・小数にしてください（「${s}」）。`);
  }
  function poly(input, key, name) {
    const ws = String(input[key] === undefined ? "" : input[key]).trim().split(/[\s,]+/).filter(Boolean);
    if (ws.length > 6) fail(`${name}の係数は 6 個までにしてください。`);
    return ws.map((s, i) => {
      const x = rat(s, `${name}の ω^${i} の係数`);
      if (x.n < -(10n ** 6n) * x.d || x.n > 10n ** 6n * x.d) fail(`${name}の係数は絶対値 10^6 以下にしてください。`);
      return x;
    });
  }
  // rational_polynomial_detail
  const trim = p => { while (p.length && isZero(p[p.length - 1])) p.pop(); return p; };
  function divide(a, b) {
    a = a.slice();
    const out = Array(a.length >= b.length ? a.length - b.length + 1 : 0).fill(ZERO);
    while (a.length >= b.length) {
      const k = a.length - b.length, c = a[a.length - 1].div(b[b.length - 1]);
      out[k] = c;
      for (let j = 0; j < b.length; ++j) a[j + k] = a[j + k].sub(c.mul(b[j]));
      trim(a);
    }
    return [trim(out), a];
  }
  const monic = p => (p.length ? p.map(x => x.div(p[p.length - 1])) : p);
  function gcd(a, b, rows) {
    while (b.length) {
      const r = divide(a, b)[1];
      rows.push([ptext(a), ptext(b), ptext(r)]);
      a = b; b = monic(r);
    }
    return monic(a);
  }
  const padd = (a, b) => { const c = range(Math.max(a.length, b.length)).map(i => (a[i] || ZERO).add(b[i] || ZERO)); return trim(c); };
  function pmul(a, b) {
    if (!a.length || !b.length) return [];
    const c = Array(a.length + b.length - 1).fill(ZERO);
    a.forEach((x, i) => b.forEach((y, j) => { c[i + j] = c[i + j].add(x.mul(y)); }));
    return c;
  }
  // 表示：最高次から「c·ω^k」
  function ptext(p) {
    const terms = [];
    for (let i = p.length - 1; i >= 0; --i) if (!isZero(p[i])) terms.push(i === 0 ? String(p[i]) : `${p[i].eq(ONE) ? "" : p[i].eq(ONE.neg()) ? "−" : `${p[i]}·`}ω${i > 1 ? `^${i}` : ""}`);
    return terms.length ? terms.join(" + ").replace(/\+ -/g, "− ").replace(/\+ −/g, "− ") : "0";
  }
  // OmegaRational::to_string と同じ形
  function cppText(num, den) {
    const text = p => {
      let s = "";
      for (let i = p.length; i > 0; --i) if (!isZero(p[i - 1])) { if (s) s += " + "; s += `(${p[i - 1].n}/${p[i - 1].d})`; if (i > 1) s += `*w^${i - 1}`; }
      return s || "0";
    };
    return `(${text(num)})/(${text(den)})`;
  }
  // OmegaRational(numerator, denominator) の normalize
  function make(emit, num, den, title) {
    num = trim(num.slice()); den = trim(den.slice());
    if (!den.length) thrown("domain_error", `${title}${/[A-Za-z0-9_]$/.test(title) ? " " : ""}の分母が 0 の多項式です（omega rational zero denominator）`);
    if (!num.length) {
      emit(`${title}：分子が 0`, "分子が 0 なので、分母を 1 にそろえます。", {value: "0"}, [vars(title, [["分子", "0"], ["分母", "1"]])]);
      return {num: [], den: [ONE]};
    }
    const rows = [], common = gcd(num, den, rows);
    const n1 = divide(num, common)[0], d1 = divide(den, common)[0], scale = d1[d1.length - 1];
    const n2 = n1.map(x => x.div(scale)), d2 = d1.map(x => x.div(scale));
    emit(`${title}：(${ptext(num)}) / (${ptext(den)}) を約分`, `分子と分母の gcd を Euclid の互除法で求め（剰余は毎回最高次の係数で割ってモニックにする）、両方を gcd で割ってから、分母の最高次の係数 ${scale} で割って分母をモニックにします。gcd = ${ptext(common)}。`,
      {numerator: ptext(n2), denominator: ptext(d2)}, [table("互除法", ["a", "b", "a mod b"], rows), vars(title, [["分子", ptext(n2)], ["分母", ptext(d2)], ["to_string()", cppText(n2, d2)]])]);
    return {num: n2, den: d2};
  }
  const sign = x => (x.num.length ? x.num[x.num.length - 1].sign() : 0);
  const OMEGA_OPS = {normalize: "x", add: "x + y", subtract: "x − y", multiply: "x · y", divide: "x / y", negate: "−x", compare: "x と y の比較"};
  function omega(input) {
    const {steps, emit} = recorder();
    const op = String(input.operation || "normalize");
    if (!OMEGA_OPS[op]) fail("演算が分かりません。");
    const xn = poly(input, "x_numerator", "x の分子"), xd = poly(input, "x_denominator", "x の分母");
    const binary = !["normalize", "negate"].includes(op);
    const yn = binary ? poly(input, "y_numerator", "y の分子") : [], yd = binary ? poly(input, "y_denominator", "y の分母") : [];
    const x = make(emit, xn, xd, "x");
    const y = binary ? make(emit, yn, yd, "y") : null;
    let r, cmp = null;
    const neg = v => make(emit, v.num.map(c => c.neg()), v.den, "−y");
    const sum = (a, b, title) => make(emit, padd(pmul(a.num, b.den), pmul(b.num, a.den)), pmul(a.den, b.den), title);
    if (op === "normalize") r = x;
    else if (op === "negate") r = make(emit, x.num.map(c => c.neg()), x.den, "−x");
    else if (op === "add") r = sum(x, y, "x + y");
    else if (op === "subtract") r = sum(x, neg(y), "x − y");
    else if (op === "multiply") r = make(emit, pmul(x.num, y.num), pmul(x.den, y.den), "x · y");
    else if (op === "divide") r = make(emit, pmul(x.num, y.den), pmul(x.den, y.num), "x / y");
    else {
      r = sum(x, neg(y), "x − y");
      cmp = sign(r) < 0 ? "less" : sign(r) > 0 ? "greater" : "equal";
    }
    const s = sign(r), finite = r.num.length <= r.den.length, infinitesimal = r.num.length < r.den.length;
    const standard = !finite ? null : infinitesimal ? ZERO : r.num[r.num.length - 1];
    const outcome = s > 0 ? "left_wins" : s < 0 ? "right_wins" : "previous_wins";
    const props = [["to_string()", cppText(r.num, r.den)], ["sign()", s], ["is_finite()", String(finite)], ["is_infinitesimal()", String(infinitesimal)],
      ["standard_part()", standard === null ? "nullopt" : String(standard)], ["outcome()", outcome]];
    emit(cmp ? `x ${cmp === "less" ? "<" : cmp === "greater" ? ">" : "="} y` : `${OMEGA_OPS[op]} = (${ptext(r.num)}) / (${ptext(r.den)})`,
      `ω は全ての有理数より大きい正の数なので、符号は分子の最高次の係数の符号です（分母はモニック）。分子の次数 ≤ 分母の次数なら有限、< なら無限小（ω⁻¹ = 1/ω は正の無限小）。${cmp ? "x < y は (x − y).sign() < 0 で判定します。" : ""}`,
      {sign: s, finite}, [vars(cmp ? "x − y" : OMEGA_OPS[op], props)]);
    const result = {value: `(${ptext(r.num)}) / (${ptext(r.den)})`, to_string: cppText(r.num, r.den), sign: s, is_finite: String(finite), is_infinitesimal: String(infinitesimal),
      standard_part: standard === null ? "nullopt" : String(standard), outcome};
    if (cmp) result.compare = cmp;
    return {steps, result, raw: `${cppText(r.num, r.den)}|${s}|${finite ? 1 : 0}${infinitesimal ? 1 : 0}|${standard === null ? "-" : `${standard.n}/${standard.d}`}${cmp ? `|${cmp}` : ""}`};
  }

  const RUN = {partizan_game: partizan, omega_rational: omega};
  const api = {run: (id, input) => (RUN[id] ? RUN[id](input) : fail(`未知のモード ${id}`)), modes: Object.keys(RUN), ORDER};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.GTPartizan = api;
})(typeof window !== "undefined" ? window : globalThis);
