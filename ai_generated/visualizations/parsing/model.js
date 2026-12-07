// 構文解析（parsing）の 3 件の教材用モデル（式の再帰下降構文解析と整数の評価・DFA/NFA の操作・正規表現から NFA への Thompson 構成）。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ parsing/*.hpp の C++ と同じ手順・同じ節点の番号・同じ例外の条件で動かす。
// ParseError（std::invalid_argument の派生）は種類とバイト位置を持つので、例外の説明に「ParseError::種類、byte 位置」を書く。
// 値は BigInt（C++ の BigInt と同じく、除算は 0 方向への切り捨て、剰余は被除数の符号）。
//
//   ParsingModel.run(id, input) → {steps, answers, result, raw}（raw は C++ ドライバの出力と同じ書式）
(function (root) {
  "use strict";
  const NTM = typeof module !== "undefined" && module.exports ? require("../number_theory_basic/modular_model.js") : root.NTModular;
  const {fail, thrown, range, recorder, strip, table, vars} = NTM.helpers;
  const S = String, MAX_STEPS = 300, INT_MAX = 2147483647;
  const encoder = new TextEncoder();
  function limited(emit) {
    let n = 0;
    return (...args) => {
      if (++n <= MAX_STEPS) emit(...args);
      else if (n === MAX_STEPS + 1) emit("（以降の手順は省略）", `手順が ${MAX_STEPS} を超えたので、途中の表示を省きます。計算は最後まで行い、結果を表示します。`, {}, [vars("省略", [["表示した手順", S(MAX_STEPS)]])]);
    };
  }
  const parseError = (kind, position, message) => thrown("invalid_argument", `${message}（ParseError::${kind}、byte ${position}）`);
  function integer(input, key, name, lo, hi, def) {
    const v = input[key] === undefined || input[key] === "" ? String(def) : String(input[key]).trim();
    if (!/^-?\d+$/.test(v)) fail(`${name}は整数にしてください。`);
    const x = BigInt(v);
    if (x < BigInt(lo) || x > BigInt(hi)) fail(`${name}は ${lo}〜${hi} にしてください。`);
    return x;
  }
  const small = (input, key, name, lo, hi, def) => Number(integer(input, key, name, lo, hi, def));
  const showByte = b => (b === 0x20 ? "␣" : b > 0x20 && b < 0x7f ? String.fromCharCode(b) : `\\x${b.toString(16).padStart(2, "0")}`);
  const join = xs => (xs.length ? xs.join(" ") : "-");

  // ---- 式の構文解析と評価（expression_parser.hpp）---------------------------------------------------
  const KINDS = ["integer", "identifier", "unary", "binary", "group"];
  function expression(input) {
    const source = String(input.expression === undefined ? "" : input.expression);
    const s = [...encoder.encode(source)];
    if (s.length > 40) fail("図では式を 40 バイトまでにしています。");
    const maxNodes = small(input, "max_nodes", "max_nodes", 0, 1000000, 1000000), maxDepth = small(input, "max_depth", "max_depth", 0, 1000, 256);
    const maxExponent = integer(input, "max_exponent", "max_exponent", 0, (1n << 64n) - 1n, 1000000);
    const rawVars = input.variables === undefined ? [] : input.variables, variables = new Map();
    if (!Array.isArray(rawVars) || rawVars.length > 8) fail("変数は 1 行に「名前 値」で、8 個までにしてください。");
    for (const line of rawVars) {
      const parts = (Array.isArray(line) ? line : String(line).trim().split(/[\s=]+/)).map(String).filter(Boolean);
      if (parts.length !== 2 || !/^-?\d+$/.test(parts[1])) fail(`変数「${parts.join(" ")}」は「名前 整数」の形にしてください。`);
      variables.set(parts[0], BigInt(parts[1]));
    }
    const {steps, emit: raw} = recorder(), emit = limited(raw), nodes = [];
    let p = 0;
    const text = n => new TextDecoder().decode(new Uint8Array(s.slice(n.begin, n.end)));
    const nodeRows = () => nodes.map((n, i) => [S(i), KINDS[n.kind], text(n), n.left < 0 ? "" : S(n.left), n.right < 0 ? "" : S(n.right), n.op ? String.fromCharCode(n.op) : ""]);
    const space = () => { while (p < s.length && [32, 9, 10, 13, 12, 11].includes(s[p])) ++p; };
    const digit = c => c >= 48 && c <= 57, letter = c => (c >= 97 && c <= 122) || (c >= 65 && c <= 90) || c === 95;
    const add = n => {
      if (nodes.length >= maxNodes || nodes.length >= INT_MAX) parseError("node_limit", p, "節点の数が上限です（expression node limit）");
      nodes.push(n);
      emit(`節点 ${nodes.length - 1}（${KINDS[n.kind]}）`, `「${text(n)}」を作りました。節点は子より後に作るので、番号は帰りがけ順です。`, {position: S(p)},
        [strip("式（byte）", s.map(showByte), {labels: s.map((_, i) => S(i)), hot: range(n.begin, n.end)}), table("節点（帰りがけ順）", ["節点", "種類", "部分", "左", "右", "演算"], nodeRows(), {hot: [nodes.length - 1]})]);
      return nodes.length - 1;
    };
    const precedence = c => (c === 43 || c === 45 ? 1 : c === 42 || c === 47 || c === 37 ? 2 : c === 94 ? 4 : 0);
    emit("式を読む", "優先順位の山登り（precedence climbing）の再帰下降です。+ − は 1、* / % は 2、単項の符号は 3、^ は 4 で、^ だけ右結合です（−2^2 は −(2^2)）。", {},
      [strip("式（byte）", s.map(showByte), {labels: s.map((_, i) => S(i)), empty: "式は空です。"})]);
    const parse = (minimum, depth) => {
      space();
      if (depth > maxDepth) parseError("depth_limit", p, "再帰が深すぎます（expression recursion limit）");
      const begin = p;
      if (p === s.length) parseError("expected_operand", p, "被演算子がありません（expected operand）");
      let left;
      if (s[p] === 43 || s[p] === 45) {
        const op = s[p++], child = parse(3, depth + 1);
        left = add({kind: 2, begin, end: nodes[child].end, token: begin, left: child, right: -1, op});
      } else if (s[p] === 40) {
        ++p;
        left = parse(1, depth + 1);
        space();
        if (p === s.length || s[p] !== 41) parseError("expected_closing", p, "閉じかっこ ) がありません（expected )）");
        ++p;
        left = add({kind: 4, begin, end: p, token: begin, left, right: -1, op: 0});
      } else if (digit(s[p])) {
        do ++p; while (p < s.length && digit(s[p]));
        left = add({kind: 0, begin, end: p, token: begin, left: -1, right: -1, op: 0});
      } else if (letter(s[p])) {
        do ++p; while (p < s.length && (letter(s[p]) || digit(s[p])));
        left = add({kind: 1, begin, end: p, token: begin, left: -1, right: -1, op: 0});
      } else parseError("expected_operand", p, "被演算子がありません（expected operand）");
      for (;;) {
        space();
        if (p === s.length) break;
        const op = s[p], priority = precedence(op);
        if (priority < minimum) break;
        const token = p++, right = parse(priority + (op !== 94 ? 1 : 0), depth + 1);
        left = add({kind: 3, begin: nodes[left].begin, end: nodes[right].end, token, left, right, op});
      }
      return left;
    };
    const rootNode = parse(1, 0);
    space();
    if (p !== s.length) parseError("unexpected_token", p, "式の後ろに余分な入力があります（unexpected trailing input）");
    // 評価（evaluate_integer_expression）：帰りがけ順なので前から 1 回で畳める
    const values = [], rows = [];
    for (let i = 0; i < nodes.length; ++i) {
      const n = nodes[i];
      let value;
      if (n.kind === 0) value = BigInt(text(n));
      else if (n.kind === 1) { if (!variables.has(text(n))) parseError("unknown_identifier", n.token, `変数 ${text(n)} がありません（unknown identifier）`); value = variables.get(text(n)); }
      else if (n.kind === 4) value = values[n.left];
      else if (n.kind === 2) value = n.op === 45 ? -values[n.left] : values[n.left];
      else {
        const a = values[n.left], b = values[n.right];
        if (n.op === 43) value = a + b;
        else if (n.op === 45) value = a - b;
        else if (n.op === 42) value = a * b;
        else if (n.op === 47 || n.op === 37) { if (!b) parseError("division_by_zero", n.token, "0 で割りました（division by zero）"); value = n.op === 47 ? a / b : a % b; }
        else {
          if (b < 0n) parseError("negative_exponent", n.token, "整数の指数が負です（negative integer exponent）");
          if (b > maxExponent) parseError("exponent_limit", n.token, `指数が max_exponent = ${maxExponent} を超えます（integer exponent limit）`);
          if (b > 256n) fail("図では指数を 256 までにしています（C++ は max_exponent まで計算します）。");
          value = a ** b;
        }
      }
      values.push(value);
      rows.push([S(i), KINDS[n.kind], text(n), S(value).length > 40 ? `${S(value).slice(0, 37)}…` : S(value)]);
    }
    emit("値を畳む", "節点は帰りがけ順なので、前から順に子の値を使って計算できます（evaluate_integer_expression）。/ は 0 方向への切り捨て、% は被除数の符号です。", {root: S(rootNode)},
      [table("節点の値", ["節点", "種類", "部分", "値"], rows, {hot: [rootNode]}), vars("答え", [["root", S(rootNode)], ["値", S(values[rootNode])]])]);
    return {steps, answers: {}, result: {nodes: S(nodes.length), root: S(rootNode), value: S(values[rootNode])},
      raw: `${nodes.length} | ${nodes.map(n => `${n.kind}:${n.begin}:${n.end}:${n.token}:${n.left}:${n.right}:${n.op}`).join(" ")} | ${rootNode} | ${values[rootNode]}`};
  }

  // ---- DFA / NFA（automata.hpp）-------------------------------------------------------------------
  class DFA {
    constructor(states, alphabet, start = 0) {
      if (states <= 0 || alphabet < 0 || start < 0 || start >= states) thrown("invalid_argument", "状態の数・アルファベット・開始状態が不正です（invalid DFA dimensions/start）");
      this.alphabet = alphabet; this.start = start;
      this.t = Array.from({length: states}, () => Array(alphabet).fill(-1));
      this.acc = Array(states).fill(false);
    }
    size() { return this.t.length; }
    state(q) { if (q < 0 || q >= this.size()) thrown("out_of_range", `状態 ${q} がありません（DFA state）`); }
    symbol(a) { if (a < 0 || a >= this.alphabet) thrown("out_of_range", `記号 ${a} がアルファベットの外です（DFA symbol）`); }
    addState(accepting = false) { this.acc.push(accepting); this.t.push(Array(this.alphabet).fill(-1)); return this.size() - 1; }
    setTransition(q, a, to) { this.state(q); this.symbol(a); if (to !== -1) this.state(to); this.t[q][a] = to; }
    transition(q, a) { this.symbol(a); if (q === -1) return -1; this.state(q); return this.t[q][a]; }
    setAccepting(q, v = true) { this.state(q); this.acc[q] = v; }
    accepting(q) { if (q === -1) return false; this.state(q); return this.acc[q]; }
    accepts(word) { let q = this.start; for (const a of word) q = this.transition(q, a); return this.accepting(q); }
    clone() { const d = Object.create(DFA.prototype); d.alphabet = this.alphabet; d.start = this.start; d.t = this.t.map(r => r.slice()); d.acc = this.acc.slice(); return d; }
  }
  class NFA {
    constructor(states, alphabet, start = 0) {
      if (states <= 0 || alphabet < 0 || start < 0 || start >= states) thrown("invalid_argument", "状態の数・アルファベット・開始状態が不正です（invalid NFA dimensions/start）");
      this.alphabet = alphabet; this.start = start;
      this.edges = Array.from({length: states}, () => []);
      this.acc = Array(states).fill(false);
    }
    size() { return this.edges.length; }
    state(q) { if (q < 0 || q >= this.size()) thrown("out_of_range", `状態 ${q} がありません（NFA state）`); }
    addState(accepting = false) { this.acc.push(accepting); this.edges.push([]); return this.size() - 1; }
    setStart(q) { this.state(q); this.start = q; }
    setAccepting(q, v = true) { this.state(q); this.acc[q] = v; }
    accepting(q) { this.state(q); return this.acc[q]; }
    addTransition(q, symbol, to) {
      this.state(q); this.state(to);
      if (symbol < -1 || symbol >= this.alphabet) thrown("out_of_range", `記号 ${symbol} がアルファベットの外です（NFA symbol）`);
      this.edges[q].push([symbol, to]);
    }
    closure(initial) {
      const seen = Array(this.size()).fill(false), queue = [];
      for (const q of initial) { this.state(q); if (!seen[q]) { seen[q] = true; queue.push(q); } }
      for (let i = 0; i < queue.length; ++i) for (const [sym, to] of this.edges[queue[i]]) if (sym === -1 && !seen[to]) { seen[to] = true; queue.push(to); }
      return queue.sort((a, b) => a - b);
    }
    advance(active, symbol) {
      if (symbol < 0 || symbol >= this.alphabet) thrown("out_of_range", `記号 ${symbol} がアルファベットの外です（NFA symbol）`);
      const next = [];
      for (const q of this.closure(active)) for (const [sym, to] of this.edges[q]) if (sym === symbol) next.push(to);
      return this.closure(next);
    }
    accepts(word) { let active = this.closure([this.start]); for (const a of word) active = this.advance(active, a); return active.some(q => this.acc[q]); }
  }
  function complete(a) {
    a = a.clone();
    let sink = -1;
    const n = a.size();
    for (let q = 0; q < n; ++q) for (let c = 0; c < a.alphabet; ++c) if (a.transition(q, c) < 0) {
      if (sink < 0) { sink = a.addState(); for (let b = 0; b < a.alphabet; ++b) a.setTransition(sink, b, sink); }
      a.setTransition(q, c, sink);
    }
    return a;
  }
  function complement(a) { a = complete(a); for (let q = 0; q < a.size(); ++q) a.setAccepting(q, !a.accepting(q)); return a; }
  function determinize(nfa, maxStates) {
    if (!maxStates) thrown("length_error", "状態の予算が 0 です（DFA state budget）");
    const first = nfa.closure([nfa.start]), out = new DFA(1, nfa.alphabet), subsets = [first], ids = new Map([[first.join(","), 0]]);
    for (let i = 0; i < subsets.length; ++i) {
      if (subsets[i].some(q => nfa.accepting(q))) out.setAccepting(i);
      for (let c = 0; c < nfa.alphabet; ++c) {
        const next = nfa.advance(subsets[i], c), key = next.join(",");
        let to = ids.get(key);
        if (to === undefined) {
          if (subsets.length >= maxStates) thrown("length_error", "状態の数が予算を超えます（DFA state budget）");
          to = out.addState(); ids.set(key, to); subsets.push(next);
        }
        out.setTransition(i, c, to);
      }
    }
    return {automaton: out, subsets};
  }
  const BOOLEAN = {intersection: (x, y) => x && y, unite: (x, y) => x || y, difference: (x, y) => x && !y, symmetric_difference: (x, y) => x !== y};
  function product(a, b, operation, maxStates) {
    if (a.alphabet !== b.alphabet) thrown("invalid_argument", "2 つの DFA のアルファベットが違います（DFA alphabets differ）");
    if (!maxStates) thrown("length_error", "状態の予算が 0 です（DFA product budget）");
    const first = [a.start, b.start], out = new DFA(1, a.alphabet), states = [first], ids = new Map([[first.join(","), 0]]);
    for (let i = 0; i < states.length; ++i) {
      const [p, q] = states[i];
      out.setAccepting(i, BOOLEAN[operation](a.accepting(p), b.accepting(q)));
      for (let c = 0; c < a.alphabet; ++c) {
        const next = [a.transition(p, c), b.transition(q, c)], key = next.join(",");
        let to = ids.get(key);
        if (to === undefined) {
          if (states.length >= maxStates) thrown("length_error", "状態の数が予算を超えます（DFA product budget）");
          to = out.addState(); ids.set(key, to); states.push(next);
        }
        out.setTransition(i, c, to);
      }
    }
    return {automaton: out, states};
  }
  function minimize(original, trace) {
    const a = complete(original), n = a.size(), sigma = a.alphabet, reachable = [a.start], index = Array(n).fill(-1);
    index[a.start] = 0;
    for (let i = 0; i < reachable.length; ++i) for (let c = 0; c < sigma; ++c) { const q = a.transition(reachable[i], c); if (index[q] < 0) { index[q] = reachable.length; reachable.push(q); } }
    let groups = reachable.map(q => (a.accepting(q) ? 1 : 0));
    for (let round = 0; ; ++round) {
      const ids = new Map(), next = [];
      for (let i = 0; i < reachable.length; ++i) {
        const key = [groups[i]];
        for (let c = 0; c < sigma; ++c) key.push(groups[index[a.transition(reachable[i], c)]]);
        const k = key.join(",");
        if (!ids.has(k)) ids.set(k, ids.size);
        next.push(ids.get(k));
      }
      if (trace) trace(round, reachable, groups, next);
      if (groups.length === next.length && groups.every((g, i) => g === next[i])) break;
      groups = next;
    }
    const count = Math.max(...groups) + 1, out = new DFA(count, sigma, groups[0]), map = Array(original.size()).fill(-1), blocks = Array.from({length: count}, () => []);
    reachable.forEach((q, i) => {
      const g = groups[i];
      blocks[g].push(q);
      if (q < original.size()) map[q] = g;
      out.setAccepting(g, a.accepting(q));
      for (let c = 0; c < sigma; ++c) out.setTransition(g, c, groups[index[a.transition(q, c)]]);
    });
    return {automaton: out, map, blocks, completed: a};
  }
  function digitCount(upper, a, canonical) {
    if (a.alphabet !== 10) thrown("invalid_argument", "10 進の DFA には記号が 10 個要ります（decimal DFA needs ten symbols）");
    if (!upper || /[^0-9]/.test(upper)) thrown("invalid_argument", "上限は空でない 10 進の数字列にしてください（digit_dp requires a nonempty decimal bound）");
    const n = a.size(), LIMIT = (1n << 63n) - 1n;
    let dp = Array.from({length: n}, () => [[0n, 0n], [0n, 0n]]);
    dp[a.start][1][0] = 1n;
    for (const ch of upper) {
      const limit = Number(ch), next = Array.from({length: n}, () => [[0n, 0n], [0n, 0n]]);
      for (let state = 0; state < n; ++state) for (let tight = 0; tight < 2; ++tight) for (let started = 0; started < 2; ++started) {
        const cur = dp[state][tight][started];
        if (!cur) continue;
        for (let d = 0; d <= (tight ? limit : 9); ++d) {
          const ns = started || d !== 0 ? 1 : 0, to = canonical && !ns ? a.start : a.transition(state, d);
          if (to === -1) continue;
          const cell = next[to][tight && d === limit ? 1 : 0];
          cell[ns] += cur;
          if (cell[ns] > LIMIT) thrown("overflow_error", "数え上げが long long を超えます（digit DP count overflow）");
        }
      }
      dp = next;
    }
    let answer = 0n;
    for (let state = 0; state < n; ++state) for (let started = 0; started < 2; ++started)
      if (a.accepting(canonical && !started ? a.transition(a.start, 0) : state)) for (let tight = 0; tight < 2; ++tight) { answer += dp[state][tight][started]; if (answer > LIMIT) thrown("overflow_error", "数え上げが long long を超えます（digit DP count overflow）"); }
    return answer;
  }
  const dfaRows = d => d.t.map((row, q) => [S(q) + (q === d.start ? "（開始）" : ""), d.acc[q] ? "受理" : "", ...row.map(x => (x < 0 ? "—" : S(x)))]);
  const dfaTable = (title, d, opts = {}) => table(title, ["状態", "", ...range(0, d.alphabet).map(c => `記号 ${c}`)], dfaRows(d), opts);
  const dfaRaw = d => `${d.size()} ${d.start} ${d.acc.map(x => (x ? 1 : 0)).join("")} ${d.t.map(r => r.join(",")).join(" ")}`;
  function readEdges(input, key, name) {
    const raw = input[key] === undefined ? [] : input[key];
    if (!Array.isArray(raw) || raw.length > 40) fail(`${name}は 1 行に「状態 記号 行き先」で、40 本までにしてください。`);
    return raw.map((line, i) => {
      const parts = (Array.isArray(line) ? line : String(line).trim().split(/\s+/)).map(String);
      if (parts.length !== 3 || parts.some(x => !/^-?\d+$/.test(x))) fail(`${name}の ${i + 1} 行目は「状態 記号 行き先」の 3 つの整数にしてください。`);
      return parts.map(Number);
    });
  }
  function readWords(input, alphabet) {
    const raw = input.words === undefined ? [] : input.words;
    if (!Array.isArray(raw) || raw.length > 8) fail("語は 1 行に 1 つ（記号を空白区切り、空の語は -）で、8 個までにしてください。");
    return raw.map(line => {
      const parts = (Array.isArray(line) ? line : String(line).trim().split(/\s+/)).map(String).filter(x => x && x !== "-");
      if (parts.length > 12 || parts.some(x => !/^-?\d+$/.test(x))) fail("語は 12 記号までの整数の列にしてください。");
      return parts.map(Number);
    });
  }
  const accepting = (input, key) => (input[key] === undefined ? [] : (Array.isArray(input[key]) ? input[key] : String(input[key]).trim().split(/\s+/).filter(Boolean)).map(x => {
    if (!/^-?\d+$/.test(String(x))) fail("受理状態は整数の列にしてください。"); return Number(x); }));
  function buildDFA(input, suffix) {
    const states = small(input, `states${suffix}`, "状態の数", -1, 12, 1), alphabet = small(input, "alphabet", "アルファベットの大きさ", -1, 10, 2), start = small(input, `start${suffix}`, "開始状態", -1, 12, 0);
    const d = new DFA(states, alphabet, start);
    for (const [q, a, to] of readEdges(input, `edges${suffix}`, "遷移")) d.setTransition(q, a, to);
    for (const q of accepting(input, `accepting${suffix}`)) d.setAccepting(q);
    return d;
  }
  function automata(input) {
    const op = String(input.op || "dfa"), budget = small(input, "max_states", "max_states", 0, 1000000, 1000000);
    if (!["dfa", "product", "nfa", "digits"].includes(op)) fail("操作は dfa・product・nfa・digits から選んでください。");
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    if (op === "nfa") {
      const states = small(input, "states", "状態の数", -1, 12, 1), alphabet = small(input, "alphabet", "アルファベットの大きさ", -1, 10, 2), start = small(input, "start", "開始状態", -1, 12, 0);
      const nfa = new NFA(states, alphabet, start);
      for (const [q, a, to] of readEdges(input, "edges", "遷移")) nfa.addTransition(q, a, to);
      for (const q of accepting(input, "accepting")) nfa.setAccepting(q);
      const words = readWords(input, alphabet);
      emit("NFA", "記号 −1 は ε 遷移です。ε 閉包（ε でたどれる状態の集合）を取りながら、記号ごとに状態の集合を進めます。", {},
        [table("遷移", ["状態", "受理", "辺（記号→行き先）"], nfa.edges.map((e, q) => [S(q) + (q === start ? "（開始）" : ""), nfa.acc[q] ? "受理" : "", e.map(([sym, to]) => `${sym < 0 ? "ε" : sym}→${to}`).join(" ") || "—"]))]);
      const answers = words.map(w => nfa.accepts(w));
      emit("語を受理するか", "開始状態の ε 閉包から、語の記号ごとに advance（進めてから ε 閉包）します。最後に受理状態を含めば受理です。", {},
        [table("語", ["語", "受理"], words.map((w, i) => [w.length ? w.join(" ") : "（空）", answers[i] ? "はい" : "いいえ"]), {empty: "語がありません。"})]);
      const det = determinize(nfa, budget);
      emit("部分集合構成（determinize）", "到達できる状態の集合を 1 つの DFA の状態にします。新しい集合は見つけた順に番号を付けます。", {states: S(det.automaton.size())},
        [table("DFA の状態 = NFA の状態の集合", ["状態", "集合"], det.subsets.map((x, i) => [S(i), `{${x.join(", ")}}`])), dfaTable("DFA", det.automaton)]);
      const min = minimize(det.automaton);
      emit("最小化（minimize_dfa）", "部分集合構成で作った DFA を Moore の細分で最小化します。同じ言語を受理する、状態の最も少ない DFA です。", {states: S(min.automaton.size())},
        [dfaTable("最小 DFA", min.automaton), strip("部分集合構成の状態 → 最小 DFA の状態", min.map.map(S), {labels: min.map.map((_, q) => S(q))})]);
      return {steps, answers: {}, result: {accepts: answers.length ? answers.map(x => (x ? "受理" : "拒否")).join(" ") : "（なし）", dfa_states: S(det.automaton.size()), minimized_states: S(min.automaton.size())},
        raw: `${join(answers.map(x => (x ? 1 : 0)))} | ${dfaRaw(det.automaton)} | ${det.subsets.map(x => x.join(",") || "∅").join(" ")} | ${dfaRaw(min.automaton)}`};
    }
    const a = buildDFA(input, "");
    emit("DFA", "遷移が無い所は −1（行き止まり）で、そこへ進んだ語は受理しません。", {}, [dfaTable("DFA A", a)]);
    if (op === "digits") {
      const upper = String(input.upper === undefined ? "" : input.upper).trim(), canonical = String(input.canonical || "yes") !== "no";
      if (upper.length > 18) fail("図では上限を 18 桁までにしています。");
      const count = digitCount(upper, a, canonical);
      emit("桁 DP で数える", canonical ? "0〜上限の各整数を、先頭の 0 を除いた 10 進表記（0 は「0」1 文字）で DFA に読ませ、受理するものを数えます。" : "0〜上限の各整数を、上限と同じ桁数に 0 で埋めた表記で DFA に読ませます。",
        {count: S(count)}, [vars("答え", [["上限", upper], ["canonical", canonical ? "yes" : "no"], ["dfa_digit_count", S(count)]])]);
      return {steps, answers: {}, result: {count: S(count)}, raw: S(count)};
    }
    if (op === "product") {
      const b = buildDFA(input, "_b"), operation = String(input.boolean || "intersection");
      if (!BOOLEAN[operation]) fail("演算は intersection・unite・difference・symmetric_difference から選んでください。");
      const pr = product(a, b, operation, budget);
      emit(`積の DFA（${operation}）`, "状態の組 (p, q) を開始の組から BFS で作ります。行き止まり（−1）も組の要素にします。受理は 2 つの受理の真偽を演算で組み合わせます。", {states: S(pr.automaton.size())},
        [dfaTable("DFA B", b), table("組", ["状態", "(A, B)"], pr.states.map((x, i) => [S(i), `(${x[0]}, ${x[1]})`])), dfaTable("積", pr.automaton)]);
      const words = readWords(input, a.alphabet), answers = words.map(w => pr.automaton.accepts(w));
      return {steps, answers: {}, result: {states: S(pr.automaton.size()), accepts: answers.length ? answers.map(x => (x ? "受理" : "拒否")).join(" ") : "（なし）"},
        raw: `${dfaRaw(pr.automaton)} | ${pr.states.map(x => x.join(",")).join(" ")} | ${join(answers.map(x => (x ? 1 : 0)))}`};
    }
    const words = readWords(input, a.alphabet), answers = words.map(w => a.accepts(w));
    emit("語を受理するか", "開始状態から記号ごとに遷移します。−1 に落ちたら受理しません。", {},
      [table("語", ["語", "受理"], words.map((w, i) => [w.length ? w.join(" ") : "（空）", answers[i] ? "はい" : "いいえ"]), {empty: "語がありません。"})]);
    const comp = complement(a);
    emit("完全化と補集合", "行き止まりがあれば、すべての記号で自分へ戻る吸い込み状態を 1 つ足して遷移を埋め（complete_dfa）、受理を反転します（complement_dfa）。", {states: S(comp.size())},
      [dfaTable("補集合の DFA", comp)]);
    const min = minimize(a, (round, reachable, groups, next) => emit(`Moore の細分 ${round + 1} 回目`, "到達できる状態だけを、（今の組, 各記号の行き先の組）が同じものどうしにまとめ直します。組が変わらなくなったら終わりです。",
      {round: S(round + 1)}, [table("状態の組", ["状態", "今の組", "次の組"], reachable.map((q, i) => [S(q), S(groups[i]), S(next[i])]))]));
    emit("最小化した DFA", "組を状態にした DFA です。到達できない元の状態の対応は −1 です。", {states: S(min.automaton.size())},
      [dfaTable("最小 DFA", min.automaton), strip("元の状態 → 最小 DFA の状態", min.map.map(S), {labels: min.map.map((_, q) => S(q))})]);
    return {steps, answers: {}, result: {accepts: answers.length ? answers.map(x => (x ? "受理" : "拒否")).join(" ") : "（なし）", complement_states: S(comp.size()), minimized_states: S(min.automaton.size()), original_to_state: min.map.join(" ")},
      raw: `${join(answers.map(x => (x ? 1 : 0)))} | ${dfaRaw(comp)} | ${dfaRaw(min.automaton)} | ${min.map.join(" ")} | ${min.blocks.map(b => b.join(",")).join(" ")}`};
  }

  // ---- 正規表現から NFA（regex_nfa.hpp）-------------------------------------------------------------
  function regex(input) {
    const pattern = [...encoder.encode(String(input.pattern === undefined ? "" : input.pattern))];
    if (pattern.length > 24) fail("図では正規表現を 24 バイトまでにしています。");
    const maxNodes = small(input, "max_nodes", "max_nodes", 0, 1000000, 1000000), maxDepth = small(input, "max_depth", "max_depth", 0, 1000, 256);
    const rawWords = input.words === undefined ? [] : input.words;
    if (!Array.isArray(rawWords) || rawWords.length > 8) fail("照合する文字列は 1 行に 1 つ、8 個までにしてください（空の文字列は \"\"）。");
    const words = rawWords.map(w => { const t = Array.isArray(w) ? w.join(" ") : String(w); const b = [...encoder.encode(t === '""' ? "" : t)]; if (b.length > 16) fail("図では照合する文字列を 16 バイトまでにしています。"); return b; });
    if (!maxNodes) parseError("node_limit", 0, "NFA の状態の予算が 0 です（NFA state budget）");
    const {steps, emit: raw} = recorder(), emit = limited(raw), nfa = new NFA(1, 256);
    let p = 0;
    const node = () => { if (nfa.size() >= maxNodes) parseError("node_limit", p, "NFA の状態の数が予算を超えます（NFA state budget）"); return nfa.addState(); };
    const edgeText = q => {
      const out = [], bySym = new Map();
      for (const [sym, to] of nfa.edges[q]) { if (sym < 0) out.push(`ε→${to}`); else { if (!bySym.has(to)) bySym.set(to, []); bySym.get(to).push(sym); } }
      for (const [to, syms] of bySym) out.push(`${syms.length === 256 ? "任意" : syms.length > 4 ? `${syms.length} 種類` : syms.map(showByte).join("")}→${to}`);
      return out.join(" ") || "—";
    };
    const nfaTable = hot => table("NFA の状態", ["状態", "辺"], nfa.edges.map((_, q) => [S(q), edgeText(q)]), {hot});
    const fragment = (what, f) => emit(what, `断片の入口 ${f[0]}・出口 ${f[1]}。`, {position: S(p)}, [strip("正規表現（byte）", pattern.map(showByte), {labels: pattern.map((_, i) => S(i)), hot: p < pattern.length ? [p] : []}), nfaTable([f[0], f[1]])]);
    const empty = () => { const a = node(), b = node(); nfa.addTransition(a, -1, b); return [a, b]; };
    const escaped = () => {
      const begin = p;
      if (p === pattern.length) parseError("invalid_escape", p, "\\ の後ろに文字がありません（dangling escape）");
      const c = pattern[p++];
      if (c === 110) return 10; if (c === 114) return 13; if (c === 116) return 9; if (c === 48) return 0;
      if (c !== 120) return c;
      let value = 0;
      for (let k = 0; k < 2; ++k) {
        if (p === pattern.length) parseError("invalid_escape", begin, "\\x の後ろに 16 進の 2 桁がありません（expected two hex digits）");
        const h = pattern[p++], d = h >= 48 && h <= 57 ? h - 48 : h >= 97 && h <= 102 ? h - 87 : h >= 65 && h <= 70 ? h - 55 : -1;
        if (d < 0) parseError("invalid_escape", p - 1, "16 進の数字ではありません（invalid hex escape）");
        value = value * 16 + d;
      }
      return value;
    };
    let expression;
    const atom = depth => {
      if (depth > maxDepth) parseError("depth_limit", p, "再帰が深すぎます（regex recursion limit）");
      if (p === pattern.length) parseError("expected_operand", p, "文字や ( が要ります（expected regex atom）");
      const at = p, c = pattern[p++];
      if (c === 40) {
        const result = expression(depth + 1);
        if (p === pattern.length || pattern[p] !== 41) parseError("expected_closing", p, "閉じかっこ ) がありません（expected )）");
        ++p;
        return result;
      }
      const chars = Array(256).fill(false);
      if (c === 46) chars.fill(true);
      else if (c === 91) {
        const negate = p < pattern.length && pattern[p] === 94;
        if (negate) ++p;
        let any = false;
        const character = () => { if (p === pattern.length) parseError("expected_closing", p, "] がありません（expected ]）"); const x = pattern[p++]; return x === 92 ? escaped() : x; };
        while (p < pattern.length && pattern[p] !== 93) {
          const low = character();
          let high = low;
          any = true;
          if (p + 1 < pattern.length && pattern[p] === 45 && pattern[p + 1] !== 93) { ++p; high = character(); if (high < low) parseError("invalid_range", p, "範囲が逆向きです（reversed character range）"); }
          for (let x = low; x <= high; ++x) chars[x] = true;
        }
        if (p === pattern.length || !any) parseError("expected_closing", p, "文字クラスが空か閉じていません（empty or unclosed class）");
        ++p;
        if (negate) for (let x = 0; x < 256; ++x) chars[x] = !chars[x];
      } else if (c === 92) chars[escaped()] = true;
      else {
        if ([42, 43, 63, 41, 124, 123, 125, 94, 36].includes(c)) parseError("unexpected_token", at, "ここに置けない（または対応していない）演算子です（unexpected or unsupported regex operator）");
        chars[c] = true;
      }
      const a = node(), b = node();
      for (let x = 0; x < 256; ++x) if (chars[x]) nfa.addTransition(a, x, b);
      fragment(`文字の断片（${new TextDecoder().decode(new Uint8Array(pattern.slice(at, p)))}）`, [a, b]);
      return [a, b];
    };
    const repeat = depth => {
      let f = atom(depth);
      if (p < pattern.length && [42, 43, 63].includes(pattern[p])) {
        const op = pattern[p++], a = node(), b = node();
        nfa.addTransition(a, -1, f[0]);
        nfa.addTransition(f[1], -1, b);
        if (op !== 43) nfa.addTransition(a, -1, b);
        if (op !== 63) nfa.addTransition(f[1], -1, f[0]);
        f = [a, b];
        fragment(`繰り返し ${String.fromCharCode(op)}`, f);
        if (p < pattern.length && [42, 43, 63].includes(pattern[p])) parseError("unexpected_token", p, "繰り返しを重ねています（stacked repetition）");
      }
      return f;
    };
    const concatenation = depth => {
      if (p === pattern.length || pattern[p] === 124 || pattern[p] === 41) { const f = empty(); fragment("空の断片（ε）", f); return f; }
      const f = repeat(depth);
      while (p < pattern.length && pattern[p] !== 124 && pattern[p] !== 41) {
        const g = repeat(depth);
        nfa.addTransition(f[1], -1, g[0]);
        f[1] = g[1];
      }
      return f;
    };
    expression = depth => {
      if (depth > maxDepth) parseError("depth_limit", p, "再帰が深すぎます（regex recursion limit）");
      let f = concatenation(depth);
      while (p < pattern.length && pattern[p] === 124) {
        ++p;
        const g = concatenation(depth), a = node(), b = node();
        nfa.addTransition(a, -1, f[0]); nfa.addTransition(a, -1, g[0]); nfa.addTransition(f[1], -1, b); nfa.addTransition(g[1], -1, b);
        f = [a, b];
        fragment("選択 |", f);
      }
      return f;
    };
    emit("Thompson 構成", "文字・選択・連結・繰り返しごとに、入口と出口が 1 つずつの断片を作り、ε 遷移でつなぎます。全体一致（先頭から最後まで）で照合します。状態 0 は使わない最初の状態です。", {},
      [strip("正規表現（byte）", pattern.map(showByte), {labels: pattern.map((_, i) => S(i)), empty: "正規表現は空（空文字列だけに一致）です。"})]);
    const result = expression(0);
    if (p !== pattern.length) parseError("unexpected_token", p, "正規表現の後ろに余分な入力があります（trailing regex input）");
    nfa.setStart(result[0]);
    nfa.setAccepting(result[1]);
    const answers = words.map(w => nfa.accepts(w));
    emit("文字列を照合する", "開始状態の ε 閉包から、文字ごとに状態の集合を進めます。最後に受理状態を含めば一致です。", {states: S(nfa.size())},
      [nfaTable([result[0], result[1]]), table("照合", ["文字列", "一致"], words.map((w, i) => [w.length ? w.map(showByte).join("") : "（空）", answers[i] ? "はい" : "いいえ"]), {empty: "文字列がありません。"})]);
    // 辺の並び（状態の昇順、追加した順）をまとめた値。C++ ドライバも同じ式で求める
    let checksum = 0, edgeCount = 0;
    nfa.edges.forEach((e, q) => e.forEach(([sym, to]) => { checksum = (checksum * 1000003 + q * 1009 + (sym + 1) * 17 + to) % 998244353; ++edgeCount; }));
    return {steps, answers: {}, result: {states: S(nfa.size()), start: S(result[0]), accept: S(result[1]), matches: answers.length ? answers.map(x => (x ? "一致" : "不一致")).join(" ") : "（なし）"},
      raw: `${nfa.size()} | ${result[0]} | ${result[1]} | ${edgeCount} ${checksum} | ${join(answers.map(x => (x ? 1 : 0)))}`};
  }

  const MODES = {expression_parser: expression, automata, regex_nfa: regex};
  const api = {
    MODES: Object.keys(MODES),
    run(id, input) {
      if (!MODES[id]) throw new Error(`unknown mode ${id}`);
      return MODES[id](input || {});
    },
  };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.ParsingModel = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
