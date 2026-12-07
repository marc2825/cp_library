// 文字列（string_algorithm）のうち、オートマトン・木を作る 9 件の教材用モデル
// （Suffix Automaton・SAM の補助索引・一般化 SAM・最長共通部分文字列・Aho–Corasick・部分列オートマトン・回文木・
// 両端回文木・回文分割）。描画から独立し、ブラウザと Node.js の両方で検証する。
// それぞれ string_algorithm/*.hpp の C++ と同じ手順・同じ順序・同じ例外の条件で動かす。
// 文字は UTF-8 のバイト（0〜255、C++ の unsigned char）として扱う。std::map の辺は数のキーのオブジェクトで持つ
// （JavaScript は整数のキーを昇順にたどるので、std::map と同じ順になる）。
// index_model.js・matching_model.js はここの helpers（バイト列の読み取り・表示・手順の記録）を使う。
//
//   StringAutomata.run(id, input) → {steps, answers, result, raw}（raw は C++ ドライバの出力と同じ書式）
(function (root) {
  "use strict";
  const NTM = typeof module !== "undefined" && module.exports ? require("../number_theory_basic/modular_model.js") : root.NTModular;
  const {clone, fail, thrown, range, recorder, strip, table, grid, vars} = NTM.helpers;
  const S = String, MAX_STEPS = 300, U64_MAX = (1n << 64n) - 1n;

  // ---- 入力と表示 -----------------------------------------------------------------------------
  const encoder = new TextEncoder();
  // 文字列欄の値を UTF-8 のバイト列にする。「""」だけの欄は空文字列
  function bytesOf(value, name, max) {
    const t = value === undefined || value === null ? "" : String(value);
    const bytes = [...encoder.encode(t === '""' ? "" : t)];
    if (bytes.length > max) fail(`図では${name}を ${max} バイトまでにしています。`);
    return bytes;
  }
  const text = (input, key, name, max) => bytesOf(input[key], name, max);
  // 1 行に 1 つの文字列（空白を含む行は単語の配列で来るので空白でつなぐ）
  function lines(input, key, name, maxLines, maxBytes) {
    const raw = input[key] === undefined ? [] : input[key];
    if (!Array.isArray(raw)) fail(`${name}は 1 行に 1 つずつ書いてください。`);
    if (raw.length > maxLines) fail(`図では${name}を ${maxLines} 個までにしています。`);
    return raw.map(x => bytesOf(Array.isArray(x) ? x.join(" ") : x, name, maxBytes));
  }
  function integer(input, key, name, lo, hi, def) {
    const v = input[key] === undefined || input[key] === "" ? String(def) : String(input[key]).trim();
    if (!/^-?\d+$/.test(v)) fail(`${name}は整数にしてください。`);
    const x = BigInt(v);
    if (x < BigInt(lo) || x > BigInt(hi)) fail(`${name}は ${lo}〜${hi} にしてください。`);
    return x;
  }
  const small = (input, key, name, lo, hi, def) => Number(integer(input, key, name, lo, hi, def));
  const showByte = b => (b === 0x20 ? "␣" : b > 0x20 && b < 0x7f ? String.fromCharCode(b) : b === 256 ? "#" : `\\x${b.toString(16).padStart(2, "0")}`);
  const show = bytes => (bytes.length ? bytes.map(showByte).join("") : "（空）");
  const hex = bytes => bytes.map(b => b.toString(16).padStart(2, "0")).join("");
  const join = xs => (xs.length ? xs.join(" ") : "-");
  const textStrip = (title, bytes, opts = {}) => strip(title, bytes.map(showByte), {labels: bytes.map((_, i) => S(i)), empty: "（空文字列）", ...opts});
  // 手順が多くなる入力でも描画を重くしない（計算は最後まで行う）
  function limited(emit) {
    let n = 0;
    return (...args) => {
      if (++n <= MAX_STEPS) emit(...args);
      else if (n === MAX_STEPS + 1) emit("（以降の手順は省略）", `手順が ${MAX_STEPS} を超えたので、途中の表示を省きます。計算は最後まで行い、結果を表示します。`, {}, [vars("省略", [["表示した手順", S(MAX_STEPS)]])]);
    };
  }
  const keys = next => Object.keys(next).map(Number); // 昇順（std::map と同じ）
  const edgeText = next => keys(next).map(c => `${showByte(c)}→${next[c]}`).join(" ") || "—";

  // ---- Suffix Automaton（suffix_automaton.hpp）-----------------------------------------------------
  class SAM {
    constructor() { this.states = [{next: {}, link: -1, length: 0, firstEnd: -1, clone: false}]; this.prefixes = []; this.last = 0; }
    size() { return this.prefixes.length; }
    append(c) {
      const st = this.states, current = st.length;
      st.push({next: {}, link: -1, length: this.size() + 1, firstEnd: this.size(), clone: false});
      let p = this.last, kind;
      while (p >= 0 && !(c in st[p].next)) { st[p].next[c] = current; p = st[p].link; }
      if (p < 0) { st[current].link = 0; kind = "root"; }
      else {
        const q = st[p].next[c];
        if (st[p].length + 1 === st[q].length) { st[current].link = q; kind = "solid"; }
        else {
          const copy = st.length;
          st.push({next: {...st[q].next}, link: st[q].link, length: st[p].length + 1, firstEnd: st[q].firstEnd, clone: true});
          while (p >= 0 && st[p].next[c] === q) { st[p].next[c] = copy; p = st[p].link; }
          st[q].link = st[current].link = copy;
          kind = "clone";
        }
      }
      this.last = current;
      this.prefixes.push(current);
      return kind;
    }
    walk(pattern) {
      let v = 0;
      for (const c of pattern) { if (!(c in this.states[v].next)) return -1; v = this.states[v].next[c]; }
      return v;
    }
    // 状態ごとの出現回数（接頭辞の状態を 1 として、len の大きい順に link へ足す）
    counts() {
      const st = this.states, counts = Array(st.length).fill(0);
      for (const v of this.prefixes) ++counts[v];
      const order = range(0, st.length).sort((a, b) => st[b].length - st[a].length);
      for (const v of order) if (st[v].link >= 0) counts[st[v].link] += counts[v];
      return counts;
    }
    distinct() { let c = 0; for (let v = 1; v < this.states.length; ++v) c += this.states[v].length - this.states[this.states[v].link].length; return c; }
  }
  const stateRows = (states, extra = () => []) => states.map((s, v) => [S(v), S(s.length), S(s.link), ...(s.firstEnd === undefined ? [] : [S(s.firstEnd)]),
    ...(s.clone === undefined ? [] : [s.clone ? "clone" : ""]), edgeText(s.next), ...extra(v)]);
  const SAM_COLUMNS = ["状態", "len", "link", "first_end", "", "辺"];

  function suffixAutomaton(input) {
    const t = text(input, "text", "text", 12), pattern = text(input, "pattern", "pattern", 8), other = text(input, "other", "other", 12);
    const {steps, emit: raw} = recorder(), emit = limited(raw), sam = new SAM();
    emit("空の SAM", "状態 0 は空文字列。len はその状態が表す最長の部分文字列の長さ、link は suffix link です。", {}, [textStrip("text", t), table("状態", SAM_COLUMNS, stateRows(sam.states))]);
    t.forEach((c, i) => {
      const before = sam.states.length, kind = sam.append(c);
      const why = {root: "根まで辺が無かったので、link は根（0）です。", solid: "たどり着いた状態 q の len が p の len + 1 なので、link は q です。",
        clone: "len が合わない状態 q を複製（clone）し、q と新しい状態の link を複製に付け替えます。"}[kind];
      emit(`${showByte(c)} を追加（接頭辞 ${i + 1}）`, `新しい状態 ${before} を作り、link をたどりながら ${showByte(c)} の辺を張ります。${why}`, {states: sam.states.length},
        [textStrip("text", t, {hot: [i]}), table("状態", SAM_COLUMNS, stateRows(sam.states), {hot: range(before, sam.states.length)})]);
    });
    const v = pattern.length ? sam.walk(pattern) : 0, counts = sam.counts();
    const first = !pattern.length ? 0 : v < 0 ? null : sam.states[v].firstEnd + 1 - pattern.length;
    const count = !pattern.length ? sam.size() + 1 : v < 0 ? 0 : counts[v];
    emit(`pattern ${show(pattern)} をたどる`, v < 0 ? "途中で辺が無いので、pattern は部分文字列ではありません。" : `状態 ${v} に着きました。出現回数はこの状態の endpos の大きさ（接頭辞の状態を len の大きい順に link へ足したもの）です。`,
      {contains: S(v >= 0), first_occurrence: first === null ? "nullopt" : S(first), count_occurrences: S(count)},
      [table("状態と出現回数", ["状態", "len", "link", "出現回数"], sam.states.map((s, i) => [S(i), S(s.length), S(s.link), S(counts[i])]), {hot: v >= 0 ? [v] : []}),
        vars("問い合わせ", [["contains", S(v >= 0)], ["first_occurrence", first === null ? "nullopt" : S(first)], ["count_occurrences", S(count)]])]);
    const distinct = sam.distinct();
    emit("異なる部分文字列の数", "各状態 v（根以外）が len[v] − len[link[v]] 個の部分文字列を表すので、その和です（空文字列は数えません）。", {distinct_substrings: S(distinct)},
      [table("状態ごとの個数", ["状態", "len[v] − len[link]"], sam.states.slice(1).map((s, i) => [S(i + 1), S(s.length - sam.states[s.link].length)])), vars("合計", [["distinct_substrings", S(distinct)]])]);
    const lcs = lcsScan(sam, other, emit);
    return {steps, answers: {}, result: {states: S(sam.states.length), contains: S(v >= 0), first_occurrence: first === null ? "nullopt" : S(first), count_occurrences: S(count),
      distinct_substrings: S(distinct), longest_common_substring: lcs.length ? `text[${lcs.first}, ${lcs.first + lcs.length}) = other[${lcs.second}, ${lcs.second + lcs.length})（長さ ${lcs.length}）` : "長さ 0"},
    raw: `${sam.states.length} | ${v >= 0 ? 1 : 0} | ${first === null ? "nullopt" : first} | ${count} | ${distinct} | ${lcs.first} ${lcs.second} ${lcs.length}`};
  }
  // other を SAM の上で 1 バイトずつ進め、各位置で終わる共通部分文字列の最長を保つ（longest_common_substring）
  function lcsScan(sam, other, emit) {
    const st = sam.states, rows = [];
    let v = 0, length = 0, best = {first: 0, second: 0, length: 0};
    for (let i = 0; i < other.length; ++i) {
      const c = other[i];
      while (v && !(c in st[v].next)) { v = st[v].link; length = st[v].length; }
      if (!(c in st[v].next)) { v = 0; length = 0; rows.push([S(i), showByte(c), "0", "0", "—"]); continue; }
      v = st[v].next[c]; ++length;
      const first = st[v].firstEnd + 1 - length, second = i + 1 - length;
      if (length > best.length || (length === best.length && (second < best.second || (second === best.second && first < best.first)))) best = {first, second, length};
      rows.push([S(i), showByte(c), S(v), S(length), `text[${first}, ${first + length})`]);
    }
    emit(`other ${show(other)} との最長共通部分文字列`, "other を 1 バイトずつ読み、辺が無ければ link をたどって短くします。同じ長さなら other 側、次に text 側の開始位置が小さいものを選びます。",
      {length: S(best.length)}, [textStrip("other", other), table("走査", ["i", "byte", "状態", "長さ", "text 側"], rows, {empty: "other は空です。"}),
        vars("答え", [["first_left", S(best.first)], ["second_left", S(best.second)], ["length", S(best.length)]])]);
    return best;
  }

  // ---- SAM の補助索引（detail/sam_index.hpp）--------------------------------------------------------
  function samIndex(states, terminals) {
    const n = states.length, children = Array.from({length: n}, () => []);
    for (let v = 1; v < n; ++v) children[states[v].link].push(v);
    const enter = Array(n).fill(0), leave = Array(n).fill(0), stack = [[0, false]];
    let timer = 0;
    while (stack.length) {
      const [v, exit] = stack.pop();
      if (exit) { leave[v] = timer; continue; }
      enter[v] = timer++;
      stack.push([v, true]);
      for (const u of children[v]) stack.push([u, false]);
    }
    const term = terminals.map((s, i) => [enter[s], i]).sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    const order = range(0, n).sort((a, b) => states[b].length - states[a].length), paths = Array(n).fill(0n);
    for (const v of order) for (const c of keys(states[v].next)) if (c < 256) paths[v] += 1n + paths[states[v].next[c]];
    const inside = s => term.filter(([e]) => e >= enter[s] && e < leave[s]);
    return {enter, leave, paths, distinct: paths[0],
      occurrences: (s, length) => (s < 0 ? [] : inside(s).map(([, i]) => i - length + 1).sort((a, b) => a - b)),
      count: s => (s < 0 ? 0 : inside(s).length),
      kth(k, trace) {
        if (k >= paths[0]) return null;
        let v = 0;
        const out = [];
        for (;;) {
          for (const c of keys(states[v].next)) {
            if (c >= 256) continue;
            const u = states[v].next[c], block = 1n + paths[u];
            if (k >= block) { if (trace) trace(v, c, k, block, "skip"); k -= block; continue; }
            if (trace) trace(v, c, k, block, "take");
            out.push(c);
            if (!k) return out;
            --k;
            v = u;
            break;
          }
        }
      }};
  }
  const walkStates = (states, pattern) => { let v = 0; for (const c of pattern) { if (!(c in states[v].next)) return -1; v = states[v].next[c]; } return v; };
  function kthTrace(index, states, k, emit, label) {
    const rows = [], out = index.kth(k, (v, c, rest, block, what) => rows.push([S(v), showByte(c), S(rest), S(block), what === "take" ? "この辺へ進む" : "飛ばす（k −= 個数）"]));
    emit(`${label}k = ${k} 番目の部分文字列`, "各状態から出る辺を byte の昇順に見て、その先の部分文字列の個数（1 + paths[先]）が k 以下なら飛ばし、そうでなければ進みます（0 始まり、空文字列は数えない）。",
      {kth: out ? show(out) : "nullopt"}, [table("たどった辺", ["状態", "byte", "k", "1 + paths", ""], rows, {empty: k >= index.distinct ? `k が個数 ${index.distinct} 以上なので nullopt です。` : "—"}),
        vars("答え", [["kth_substring", out ? show(out) : "nullopt"]])]);
    return out;
  }

  function samUtilities(input) {
    const t = text(input, "text", "text", 10), pattern = text(input, "pattern", "pattern", 6), k = integer(input, "k", "k", 0, U64_MAX, 0);
    const {steps, emit: raw} = recorder(), emit = limited(raw), sam = new SAM();
    for (const c of t) sam.append(c);
    const terminals = Array(sam.size()).fill(0);
    sam.states.forEach((s, v) => { if (v >= 1 && !s.clone) terminals[s.firstEnd] = v; });
    const index = samIndex(sam.states, terminals);
    emit("SAM と補助索引", "suffix link の木を DFS して各状態の区間 [enter, leave) を付けます。位置 i で終わる接頭辞の状態（clone でない状態）の enter を並べておくと、ある状態の endpos は区間に入る終端の集まりです。paths[v] は v から byte の辺で読める空でない文字列の個数です。",
      {states: S(sam.states.length)}, [textStrip("text", t), table("状態", ["状態", "len", "link", "辺", "enter", "leave", "paths"],
        sam.states.map((s, v) => [S(v), S(s.length), S(s.link), edgeText(s.next), S(index.enter[v]), S(index.leave[v]), S(index.paths[v])])),
      strip("位置 i で終わる接頭辞の状態", terminals.map(S), {labels: terminals.map((_, i) => S(i)), empty: "text は空です。"})]);
    emit("異なる部分文字列の数", "paths[0] は根から読める空でない部分文字列の個数です。", {distinct_substrings: S(index.distinct)}, [vars("答え", [["distinct_substrings", S(index.distinct)]])]);
    const kth = kthTrace(index, sam.states, k, emit, "");
    let occ;
    if (!pattern.length) occ = range(0, sam.size() + 1);
    else if (pattern.length > sam.size()) occ = [];
    else occ = index.occurrences(walkStates(sam.states, pattern), pattern.length);
    const v = pattern.length ? walkStates(sam.states, pattern) : 0;
    emit(`pattern ${show(pattern)} の全出現位置`, !pattern.length ? "空の pattern は 0〜n のすべての位置に現れます。" : v < 0 ? "pattern をたどれないので、出現はありません。" : `状態 ${v} の区間 [${index.enter[v]}, ${index.leave[v]}) に入る終端 i から、開始位置 i − |pattern| + 1 を昇順に返します。`,
      {occurrences: join(occ)}, [strip("occurrences", occ.map(S), {empty: "出現はありません。"})]);
    return {steps, answers: {}, result: {distinct_substrings: S(index.distinct), kth_substring: kth ? show(kth) : "nullopt", occurrences: occ.length ? occ.join(" ") : "（なし）"},
      raw: `${index.distinct} | ${kth ? hex(kth) : "nullopt"} | ${join(occ)}`};
  }

  // ---- 一般化 Suffix Automaton（generalized_suffix_automaton.hpp）--------------------------------------
  function generalizedSAM(input) {
    const docs = lines(input, "documents", "文書", 4, 8), pattern = text(input, "pattern", "pattern", 6), k = integer(input, "k", "k", 0, U64_MAX, 0);
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    const st = [{next: {}, length: 0, link: -1}], terminals = [], coordinates = [], lengths = [];
    let last = 0;
    const extend = (c, coordinate) => {
      const current = st.length;
      st.push({next: {}, length: st[last].length + 1, link: 0});
      let p = last;
      while (p >= 0 && !(c in st[p].next)) { st[p].next[c] = current; p = st[p].link; }
      if (p >= 0) {
        const q = st[p].next[c];
        if (st[q].length === st[p].length + 1) st[current].link = q;
        else {
          const copy = st.length;
          st.push({next: {...st[q].next}, length: st[p].length + 1, link: st[q].link});
          while (p >= 0 && st[p].next[c] === q) { st[p].next[c] = copy; p = st[p].link; }
          st[q].link = st[current].link = copy;
        }
      }
      last = current;
      terminals.push(current);
      coordinates.push(coordinate);
    };
    emit("文書を区切り記号でつなぐ", "各文書の後に、どの byte とも違う記号 #（256）を足して 1 本の SAM にします。問い合わせは byte の辺だけをたどります。", {}, [table("文書", ["文書", "内容"], docs.map((d, i) => [S(i), show(d)]), {empty: "文書がありません。"})]);
    docs.forEach((d, id) => {
      const before = st.length;
      lengths.push(d.length);
      d.forEach((c, position) => extend(c, [id, position]));
      extend(256, [-1, -1]);
      emit(`文書 ${id}（${show(d)}）を追加`, "文書の各 byte と区切り記号を順に追加します。", {states: S(st.length)},
        [table("状態", ["状態", "len", "link", "辺"], st.map((s, v) => [S(v), S(s.length), S(s.link), edgeText(s.next)]), {hot: range(before, st.length)})]);
    });
    const index = samIndex(st, terminals), v = walkStates(st, pattern);
    const contains = docs.length > 0 && v >= 0;
    let count, occ = [];
    if (!pattern.length) { count = terminals.length; docs.forEach((d, i) => { for (let p = 0; p <= d.length; ++p) occ.push([i, p]); }); }
    else { count = index.count(v); if (pattern.length <= terminals.length) occ = index.occurrences(v, pattern.length).map(p => coordinates[p]); }
    const containing = [];
    for (const [d] of occ) if (!containing.length || containing[containing.length - 1] !== d) containing.push(d);
    emit(`pattern ${show(pattern)} の出現`, !pattern.length ? "空の pattern は、各文書の 0〜長さのすべての位置に現れます（文書ごとに長さ + 1 個）。" : v < 0 ? "pattern をたどれないので、出現はありません。" : "状態の endpos（suffix link の木の部分木に入る終端）から、つないだ文字列での位置を（文書, 位置）に直します。",
      {contains: S(contains), count_occurrences: S(count)}, [table("出現（文書, 位置）", ["文書", "位置"], occ.map(([d, p]) => [S(d), S(p)]), {empty: "出現はありません。"}),
        vars("問い合わせ", [["contains", S(contains)], ["count_occurrences", S(count)], ["containing_documents", join(containing)]])]);
    emit("異なる部分文字列の数", "根から byte の辺だけで読める空でない文字列の個数 paths[0] です（区切り記号をまたぐものは数えません）。", {distinct_substrings: S(index.distinct)}, [vars("答え", [["distinct_substrings", S(index.distinct)]])]);
    const kth = kthTrace(index, st, k, emit, "");
    return {steps, answers: {}, result: {states: S(st.length), contains: S(contains), count_occurrences: S(count), occurrences: occ.length ? occ.map(([d, p]) => `(${d}, ${p})`).join(" ") : "（なし）",
      containing_documents: containing.length ? containing.join(" ") : "（なし）", distinct_substrings: S(index.distinct), kth_substring: kth ? show(kth) : "nullopt"},
    raw: `${st.length} | ${contains ? 1 : 0} | ${count} | ${join(occ.map(([d, p]) => `${d}:${p}`))} | ${join(containing)} | ${index.distinct} | ${kth ? hex(kth) : "nullopt"}`};
  }

  // ---- 最長共通部分文字列（longest_common_substring.hpp）----------------------------------------------
  function longestCommonSubstring(input) {
    const first = text(input, "first", "first", 12), second = text(input, "second", "second", 12);
    const {steps, emit: raw} = recorder(), emit = limited(raw), sam = new SAM();
    for (const c of first) sam.append(c);
    emit("first の SAM", "SuffixAutomaton(first) を作ります。first_end は、その状態の部分文字列が初めて終わる位置です。", {states: S(sam.states.length)},
      [textStrip("first", first), table("状態", SAM_COLUMNS, stateRows(sam.states))]);
    const best = lcsScan(sam, second, emit);
    return {steps, answers: {}, result: {first_left: S(best.first), second_left: S(best.second), length: S(best.length), substring: show(first.slice(best.first, best.first + best.length))},
      raw: `${best.first} ${best.second} ${best.length}`};
  }

  // ---- Aho–Corasick（aho_corasick.hpp）------------------------------------------------------------
  function ahoCorasick(input) {
    const patterns = lines(input, "patterns", "pattern", 6, 8), t = text(input, "text", "text", 16);
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    const nodes = [{next: {}, fail: 0, output: -1, ids: []}], terminal = [];
    patterns.forEach((pat, id) => {
      let v = 0;
      for (const c of pat) { if (!(c in nodes[v].next)) { nodes[v].next[c] = nodes.length; nodes.push({next: {}, fail: 0, output: -1, ids: []}); } v = nodes[v].next[c]; }
      terminal.push(v);
      nodes[v].ids.push(id);
    });
    const nodeRows = (extra = () => []) => nodes.map((x, v) => [S(v), edgeText(x.next), x.ids.length ? x.ids.join(" ") : "", ...extra(v)]);
    emit("pattern を Trie に入れる", "pattern を 1 byte ずつたどり、無い辺は新しく作ります。同じ pattern も別の ID で同じ節点に入ります（空の pattern は根）。", {nodes: S(nodes.length)},
      [table("pattern", ["ID", "pattern"], patterns.map((p, i) => [S(i), show(p)]), {empty: "pattern がありません。"}), table("Trie", ["節点", "辺", "終わる pattern"], nodeRows())]);
    const step = (v, c) => { for (;;) { if (c in nodes[v].next) return nodes[v].next[c]; if (!v) return 0; v = nodes[v].fail; } };
    const order = [0], queue = [];
    for (const c of keys(nodes[0].next)) { const v = nodes[0].next[c]; nodes[v].fail = 0; nodes[v].output = nodes[0].ids.length ? 0 : -1; queue.push(v); }
    while (queue.length) {
      const v = queue.shift();
      order.push(v);
      for (const c of keys(nodes[v].next)) {
        const to = nodes[v].next[c], f = step(nodes[v].fail, c);
        nodes[to].fail = f;
        nodes[to].output = nodes[f].ids.length ? f : nodes[f].output;
        queue.push(to);
      }
    }
    emit("failure link と output link（BFS）", "節点 to の failure link は、親の failure link から同じ byte で進んだ先です。output link は、failure link をたどって最初に pattern が終わる節点です。", {},
      [table("Trie", ["節点", "辺", "終わる pattern", "fail", "output"], nodeRows(v => [v ? S(nodes[v].fail) : "—", S(nodes[v].output)])), strip("BFS の順", order.map(S))]);
    const matches = [], count = Array(nodes.length).fill(0);
    count[0] = 1;
    let v = 0;
    const report = end => { const got = []; for (let w = v; w !== -1; w = nodes[w].output) for (const id of nodes[w].ids) { matches.push([id, end]); got.push(id); } return got; };
    const first = report(0);
    const scanRows = [["0", "（開始）", "0", first.length ? first.join(" ") : ""]];
    t.forEach((c, i) => {
      v = step(v, c);
      ++count[v];
      const got = report(i + 1);
      scanRows.push([S(i + 1), showByte(c), S(v), got.length ? got.join(" ") : ""]);
    });
    emit("text を走査する", "各 byte で辺をたどり、無ければ failure link へ戻ります。今の節点から output link をたどり、そこで終わる pattern を（ID, 終わりの位置）として報告します。", {matches: S(matches.length)},
      [textStrip("text", t), table("走査", ["位置", "byte", "節点", "報告する ID"], scanRows)]);
    for (let i = order.length - 1; i >= 0; --i) if (order[i]) count[nodes[order[i]].fail] += count[order[i]];
    const counts = terminal.map(x => count[x]);
    emit("pattern ごとの出現回数", "走査で止まった回数を節点ごとに数え、BFS の逆順に failure link の先へ足すと、その節点の文字列の出現回数になります（count_occurrences）。", {},
      [table("出現回数", ["ID", "pattern", "回数"], patterns.map((p, i) => [S(i), show(p), S(counts[i])]), {empty: "pattern がありません。"})]);
    return {steps, answers: {}, result: {node_count: S(nodes.length), counts: join(counts), matches: matches.length ? matches.map(([id, end]) => `(${id}, ${end})`).join(" ") : "（なし）"},
      raw: `${nodes.length} | ${join(counts)} | ${join(matches.map(([id, end]) => `${id}:${end}`))}`};
  }

  // ---- 部分列オートマトン・異なる部分列の数（subsequence_automaton.hpp）-----------------------------------
  function subsequence(input) {
    const t = text(input, "text", "text", 12), pattern = text(input, "pattern", "pattern", 8);
    const start = small(input, "start", "start", -1, 99, 0), modulus = integer(input, "modulus", "modulus", 0, U64_MAX, "1000000007");
    const includeEmpty = String(input.include_empty === undefined ? "yes" : input.include_empty) !== "no";
    const {steps, emit: raw} = recorder(), emit = limited(raw), n = t.length;
    const alphabet = [...new Set([...t, ...pattern])].sort((a, b) => a - b), next = Array.from({length: n + 1}, () => ({}));
    for (let i = n; i-- > 0;) { next[i] = {...next[i + 1]}; next[i][t[i]] = i + 1; }
    const nx = (i, c) => (c in next[i] ? next[i][c] : -1);
    emit("次の出現の表", "状態 i は「text の先頭 i バイトを使い終えた」ことを表します。next[i][c] は位置 i 以降で最初の c の直後（無ければ −1）です。", {},
      [textStrip("text", t), grid("next[i][c]", range(0, n + 1).map(i => alphabet.map(c => S(nx(i, c)))), {rowLabels: range(0, n + 1).map(S), colLabels: alphabet.map(showByte), empty: "byte がありません。"})]);
    if (start < 0 || start > n) thrown("out_of_range", `start = ${start} が [0, ${n}] の外です（string interval is outside [0,size]）`);
    if (!modulus) thrown("invalid_argument", "法が 0 です（subsequence modulus must be positive）");
    let state = start, positions = [];
    const rows = [];
    for (const c of pattern) {
      state = nx(state, c);
      rows.push([showByte(c), S(state), state < 0 ? "無い → nullopt" : `位置 ${state - 1}`]);
      if (state < 0) { positions = null; break; }
      positions.push(state - 1);
    }
    emit(`pattern ${show(pattern)} を部分列として探す`, "状態 start から、pattern の各 byte の次の出現へ貪欲に進みます。途中で −1 になれば部分列ではありません（nullopt）。",
      {match: positions === null ? "nullopt" : join(positions)}, [table("貪欲な照合", ["byte", "次の状態", ""], rows, {empty: "pattern は空なので、空の位置列です。"})]);
    const previous = {};
    let total = 1n % modulus;
    const dp = [["", S(total), ""]];
    for (const c of t) {
      const doubled = total >= modulus - total ? total - (modulus - total) : total + total, prev = previous[c] || 0n;
      const nextTotal = doubled >= prev ? doubled - prev : modulus - (prev - doubled);
      previous[c] = total;
      total = nextTotal;
      dp.push([showByte(c), S(total), `2·前 − 前回の ${showByte(c)} の直前（${prev}）`]);
    }
    const answer = includeEmpty ? total : total ? total - 1n : modulus - 1n;
    emit("異なる部分列の数", "空の部分列だけの 1 から始め、各 byte で「今までの部分列に付ける・付けない」の 2 倍から、前回同じ byte を付けた分（重複）を引きます（mod modulus）。",
      {distinct: S(answer)}, [table("数え上げ", ["byte", "空を含む個数", "式"], dp), vars("答え", [["distinct_subsequences", S(answer)], ["空を含む", includeEmpty ? "はい" : "いいえ（1 を引く）"]])]);
    return {steps, answers: {}, result: {match: positions === null ? "nullopt" : positions.length ? positions.join(" ") : "（空）", distinct_subsequences: S(answer)},
      raw: `${positions === null ? "nullopt" : join(positions)} | ${answer}`};
  }

  // ---- 回文木（eertree.hpp）--------------------------------------------------------------------
  class Eertree {
    constructor() { this.nodes = [{length: -1, link: 0, firstEnd: -1, next: {}, suffixCount: 0}, {length: 0, link: 0, firstEnd: -1, next: {}, suffixCount: 0}]; this.text = []; this.last = 1; }
    extendable(v, p, c) { while (p - 1 - this.nodes[v].length < 0 || this.text[p - 1 - this.nodes[v].length] !== c) v = this.nodes[v].link; return v; }
    append(c) {
      const p = this.text.length;
      this.text.push(c);
      const v = this.extendable(this.last, p, c);
      let created = false;
      if (c in this.nodes[v].next) this.last = this.nodes[v].next[c];
      else {
        const k = this.nodes.length, node = {length: this.nodes[v].length + 2, link: 0, firstEnd: p, next: {}, suffixCount: 0};
        if (node.length === 1) node.link = 1;
        else node.link = this.nodes[this.extendable(this.nodes[v].link, p, c)].next[c];
        this.nodes[v].next[c] = k;
        this.nodes.push(node);
        this.last = k;
        created = true;
      }
      ++this.nodes[this.last].suffixCount;
      return {node: this.last, created, from: v};
    }
    occurrenceCounts() {
      const r = this.nodes.map((x, i) => (i >= 2 ? x.suffixCount : 0));
      for (let i = this.nodes.length - 1; i >= 2; --i) r[this.nodes[i].link] += r[i];
      r[0] = r[1] = 0;
      return r;
    }
  }
  const palindromeOf = (tree, v) => (tree.nodes[v].length <= 0 ? (tree.nodes[v].length ? "（長さ −1 の根）" : "（空の根）") : show(tree.text.slice(tree.nodes[v].firstEnd - tree.nodes[v].length + 1, tree.nodes[v].firstEnd + 1)));
  function eertree(input) {
    const t = text(input, "text", "text", 14);
    const {steps, emit: raw} = recorder(), emit = limited(raw), tree = new Eertree();
    const nodeTable = hot => table("節点", ["節点", "回文", "len", "link", "first_end", "辺"], tree.nodes.map((x, v) => [S(v), palindromeOf(tree, v), S(x.length), S(x.link), S(x.firstEnd), edgeText(x.next)]), {hot});
    emit("2 つの根", "節点 0 は長さ −1、節点 1 は長さ 0（空）の根です。実際の回文は節点 2 から。link は最長の真の回文 suffix です。", {}, [textStrip("text", t), nodeTable([0, 1])]);
    t.forEach((c, i) => {
      const r = tree.append(c);
      emit(`${showByte(c)} を追加（位置 ${i}）`, r.created ? `今の最長回文 suffix から link をたどり、前後を ${showByte(c)} で挟める節点 ${r.from} を見つけて、新しい回文 ${palindromeOf(tree, r.node)} を作りました。` : `前後を挟める節点 ${r.from} から辺 ${showByte(c)} がすでにあるので、回文 ${palindromeOf(tree, r.node)} を再利用します。`,
        {longest_suffix: S(r.node), distinct: S(tree.nodes.length - 2)}, [textStrip("text", t, {hot: [i]}), nodeTable([r.node])]);
    });
    const counts = tree.occurrenceCounts();
    emit("出現回数", "各節点で「最長回文 suffix になった回数」を数え、ID の大きい順に link の先へ足すと、その回文の出現回数になります（occurrence_counts）。", {distinct_count: S(tree.nodes.length - 2)},
      [table("回文と出現回数", ["節点", "回文", "回数"], tree.nodes.slice(2).map((x, i) => [S(i + 2), palindromeOf(tree, i + 2), S(counts[i + 2])]), {empty: "回文はありません。"})]);
    const real = tree.nodes.slice(2);
    return {steps, answers: {}, result: {distinct_count: S(real.length), palindromes: real.length ? real.map((_, i) => palindromeOf(tree, i + 2)).join(" ") : "（なし）", counts: join(counts.slice(2))},
      raw: `${real.length} | ${join(real.map(x => `${x.length}:${x.link}:${x.firstEnd}`))} | ${join(counts.slice(2))}`};
  }

  // ---- 両端回文木（double_ended_eertree.hpp）----------------------------------------------------------
  class DequeEertree {
    constructor() {
      this.dictionary = [{child: [0, 0], value: 0}];
      this.nodes = [{length: -1, link: 0, direct: 0, suffixDepth: 0, activeChildren: 0, count: 0, active: true, next: {}},
        {length: 0, link: 0, direct: 0, suffixDepth: 0, activeChildren: 0, count: 0, active: true, next: {}}];
      this.text = []; this.prefix = []; this.suffix = []; this.distinct = 0; this.total = 0;
    }
    size() { return this.text.length; }
    lookup(r, c) { for (let bit = 7; bit >= 0; --bit) r = this.dictionary[r].child[(c >> bit) & 1]; return this.dictionary[r].value; }
    update(r, c, value, bit = 7) {
      const copy = {child: [...this.dictionary[r].child], value: this.dictionary[r].value}, id = this.dictionary.length;
      this.dictionary.push(copy);
      if (bit < 0) this.dictionary[id].value = value;
      else { const side = (c >> bit) & 1, child = this.update(copy.child[side], c, value, bit - 1); this.dictionary[id].child[side] = child; }
      return id;
    }
    extendable(v, c, front) {
      const p = front ? this.nodes[v].length + 1 : this.size() - this.nodes[v].length - 2;
      if (p >= 0 && p < this.size() && this.text[p] === c) return v;
      return this.lookup(this.nodes[v].direct, c);
    }
    extend(old, c, front) {
      const inner = this.extendable(old, c, front);
      let v;
      if (c in this.nodes[inner].next) v = this.nodes[inner].next[c];
      else {
        const node = {length: this.nodes[inner].length + 2, link: 0, direct: 0, suffixDepth: 0, activeChildren: 0, count: 0, active: false, next: {}};
        if (node.length === 1) node.link = 1;
        else node.link = this.nodes[this.extendable(this.nodes[inner].link, c, front)].next[c];
        node.suffixDepth = this.nodes[node.link].suffixDepth + 1;
        const p = front ? this.nodes[node.link].length : this.size() - 1 - this.nodes[node.link].length;
        node.direct = this.update(this.nodes[node.link].direct, this.text[p], node.link);
        v = this.nodes.length;
        this.nodes.push(node);
        this.nodes[inner].next[c] = v;
      }
      if (!this.nodes[v].active) { this.nodes[v].active = true; ++this.distinct; ++this.nodes[this.nodes[v].link].activeChildren; }
      ++this.nodes[v].count;
      this.total += this.nodes[v].suffixDepth;
      return v;
    }
    remove(v) {
      if (this.nodes[v].count === 1 && !this.nodes[v].activeChildren) { this.nodes[v].active = false; --this.distinct; --this.nodes[this.nodes[v].link].activeChildren; }
      --this.nodes[v].count;
      this.total -= this.nodes[v].suffixDepth;
    }
    pushBack(c) {
      const old = this.size() ? this.suffix[this.size() - 1] : 1;
      this.text.push(c); this.prefix.push(1); this.suffix.push(1);
      const v = this.extend(old, c, false), f = this.nodes[v].link, start = this.size() - this.nodes[v].length;
      this.prefix[start] = this.suffix[this.size() - 1] = v;
      if (this.nodes[f].length > 0) { const p = start + this.nodes[f].length - 1; if (this.suffix[p] === f) this.suffix[p] = 1; }
    }
    pushFront(c) {
      const old = this.size() ? this.prefix[0] : 1;
      this.text.unshift(c); this.prefix.unshift(1); this.suffix.unshift(1);
      const v = this.extend(old, c, true), f = this.nodes[v].link;
      this.prefix[0] = this.suffix[this.nodes[v].length - 1] = v;
      if (this.nodes[f].length > 0) { const p = this.nodes[v].length - this.nodes[f].length; if (this.prefix[p] === f) this.prefix[p] = 1; }
    }
    popBack() {
      if (!this.size()) thrown("out_of_range", "空の両端回文木から取り出しました（pop from empty eertree）");
      const v = this.suffix[this.size() - 1], f = this.nodes[v].link, start = this.size() - this.nodes[v].length, p = start + this.nodes[f].length - 1;
      if (this.nodes[f].length > 0 && this.nodes[this.suffix[p]].length < this.nodes[f].length) this.suffix[p] = this.prefix[start] = f;
      else this.prefix[start] = 1;
      this.remove(v);
      const c = this.text.pop();
      this.prefix.pop(); this.suffix.pop();
      return c;
    }
    popFront() {
      if (!this.size()) thrown("out_of_range", "空の両端回文木から取り出しました（pop from empty eertree）");
      const v = this.prefix[0], f = this.nodes[v].link, end = this.nodes[v].length - 1, p = this.nodes[v].length - this.nodes[f].length;
      if (this.nodes[f].length > 0 && this.nodes[this.prefix[p]].length < this.nodes[f].length) this.prefix[p] = this.suffix[end] = f;
      else this.suffix[end] = 1;
      this.remove(v);
      const c = this.text.shift();
      this.prefix.shift(); this.suffix.shift();
      return c;
    }
    longestPrefix() { return this.size() ? this.nodes[this.prefix[0]].length : 0; }
    longestSuffix() { return this.size() ? this.nodes[this.suffix[this.size() - 1]].length : 0; }
  }
  function dequeEertree(input) {
    const raw0 = input.operations === undefined ? [] : input.operations;
    if (!Array.isArray(raw0)) fail("操作は 1 行に 1 つずつ書いてください。");
    if (raw0.length > 12) fail("図では操作を 12 個までにしています。");
    const ops = raw0.map((line, i) => {
      const parts = Array.isArray(line) ? line.map(String) : String(line).trim().split(/\s+/);
      const op = parts[0];
      if (op === "pop_back" || op === "pop_front") { if (parts.length !== 1) fail(`${i + 1} 行目：${op} は引数を取りません。`); return {op}; }
      if (op !== "push_back" && op !== "push_front") fail(`${i + 1} 行目：操作は push_back c・push_front c・pop_back・pop_front です。`);
      if (parts.length !== 2) fail(`${i + 1} 行目：${op} には 1 文字を付けてください。`);
      const b = bytesOf(parts[1], "文字", 1);
      if (b.length !== 1) fail(`${i + 1} 行目：${op} の文字は 1 バイト（ASCII の 1 文字）にしてください。`);
      return {op, c: b[0]};
    });
    const {steps, emit: raw} = recorder(), emit = limited(raw), tree = new DequeEertree(), outs = [], rows = [];
    const surfaceTable = () => table("両端の表面", ["位置", "byte", "そこから始まる最長回文接頭辞", "そこで終わる最長回文接尾辞"],
      tree.text.map((c, i) => [S(i), showByte(c), tree.prefix[i] > 1 ? S(tree.nodes[tree.prefix[i]].length) : "", tree.suffix[i] > 1 ? S(tree.nodes[tree.suffix[i]].length) : ""]), {empty: "文字列は空です。"});
    emit("空の両端回文木", "先頭・末尾の両方に文字を足し引きできる回文木です。各位置で「そこから始まる最長の回文」と「そこで終わる最長の回文」を表面として記録し、取り出すときに戻します。", {}, [surfaceTable()]);
    ops.forEach((o, i) => {
      let popped = null;
      if (o.op === "push_back") tree.pushBack(o.c);
      else if (o.op === "push_front") tree.pushFront(o.c);
      else popped = o.op === "pop_back" ? tree.popBack() : tree.popFront();
      const state = [tree.size(), tree.distinct, tree.total, tree.longestPrefix(), tree.longestSuffix()];
      outs.push(state.join(" ") + (popped === null ? "" : ` ${popped}`));
      rows.push([S(i + 1), o.op + (o.c === undefined ? "" : ` ${showByte(o.c)}`), show(tree.text), S(tree.distinct), S(tree.total), S(state[3]), S(state[4])]);
      emit(`${o.op}${o.c === undefined ? "" : ` ${showByte(o.c)}`}`, popped === null ? "最長の回文接尾辞（接頭辞）から link をたどって、前後を挟める回文を見つけます。見つからない byte の分は direct link（byte ごとの持続的な表）で飛びます。" : `${showByte(popped)} を取り出しました。その端で終わる最長回文の出現を 1 つ減らし、表面を link の回文へ戻します。`,
        {size: S(state[0]), distinct_count: S(state[1]), total_occurrences: S(state[2])},
        [surfaceTable(), table("操作の履歴", ["#", "操作", "文字列", "異なる回文", "回文の出現の合計", "最長回文接頭辞", "最長回文接尾辞"], rows, {hot: [rows.length - 1]})]);
    });
    return {steps, answers: {}, result: {text: show(tree.text), distinct_count: S(tree.distinct), total_occurrences: S(tree.total), longest_prefix: S(tree.longestPrefix()), longest_suffix: S(tree.longestSuffix())},
      raw: outs.length ? outs.join(" | ") : "-"};
  }

  // ---- 最小回文分割（palindrome_partition.hpp）--------------------------------------------------------
  function palindromePartition(input) {
    const t = text(input, "text", "text", 14), n = t.length;
    const {steps, emit: raw} = recorder(), emit = limited(raw), tree = new Eertree();
    const difference = [0, 0], series = [0, 0], best = [0, 0], origin = [0, 0], parent = Array(n + 1).fill(0), minimum = Array(n + 1).fill(n + 1);
    minimum[0] = 0;
    emit("dp[0] = 0", "dp[i] は先頭 i バイトを回文に分ける最小の個数です。回文木の series link（差 len − len[link] が変わる所への link）で、同じ差の回文をまとめて調べます。", {},
      [textStrip("text", t), strip("dp", minimum.map(x => (x > n ? "∞" : S(x))), {labels: minimum.map((_, i) => S(i))})]);
    for (let i = 1; i <= n; ++i) {
      const last = tree.append(t[i - 1]).node, nodes = tree.nodes;
      if (difference.length < nodes.length) {
        const v = nodes.length - 1, link = nodes[v].link, d = nodes[v].length - nodes[link].length;
        difference.push(d); series.push(d === difference[link] ? series[link] : link); best.push(n); origin.push(0);
      }
      const rows = [];
      for (let v = last; nodes[v].length > 0; v = series[v]) {
        const start = i - (nodes[series[v]].length + difference[v]);
        best[v] = minimum[start]; origin[v] = start;
        const link = nodes[v].link;
        if (difference[v] === difference[link] && best[link] < best[v]) { best[v] = best[link]; origin[v] = origin[link]; }
        if (best[v] + 1 < minimum[i]) { minimum[i] = best[v] + 1; parent[i] = origin[v]; }
        rows.push([S(v), palindromeOf(tree, v), S(difference[v]), S(series[v]), S(start), S(best[v]), S(origin[v])]);
      }
      emit(`dp[${i}]`, "位置 i で終わる回文を、series link ごとのまとまりで調べます。まとまりの最小値は、link 先の同じまとまりで前に求めた値を再利用します。",
        {i: S(i), dp: S(minimum[i])}, [textStrip("text", t, {hot: [i - 1]}), table("series link のまとまり", ["節点", "回文", "差", "series", "start", "best", "origin"], rows),
          strip("dp", minimum.map(x => (x > n ? "∞" : S(x))), {labels: minimum.map((_, k) => S(k)), hot: [i]})]);
    }
    const intervals = [];
    for (let end = n; end; end = parent[end]) intervals.push([parent[end], end]);
    intervals.reverse();
    emit("分割を復元する", "parent をたどって、最後の回文から順に区間を取り出します。", {count: S(minimum[n])},
      [table("回文の区間", ["区間", "回文"], intervals.map(([l, r]) => [`[${l}, ${r})`, show(t.slice(l, r))]), {empty: "空文字列なので区間はありません。"})]);
    return {steps, answers: {}, result: {minimum: S(minimum[n]), intervals: intervals.length ? intervals.map(([l, r]) => show(t.slice(l, r))).join(" | ") : "（なし）"},
      raw: `${minimum.join(" ")} | ${join(intervals.map(([l, r]) => `${l}:${r}`))}`};
  }

  const MODES = {suffix_automaton: suffixAutomaton, suffix_automaton_utilities: samUtilities, generalized_suffix_automaton: generalizedSAM,
    longest_common_substring: longestCommonSubstring, aho_corasick: ahoCorasick, subsequence_automaton: subsequence, eertree,
    double_ended_eertree: dequeEertree, palindrome_partition: palindromePartition};
  const api = {
    MODES: Object.keys(MODES),
    run(id, input) {
      if (!MODES[id]) throw new Error(`unknown mode ${id}`);
      return MODES[id](input || {});
    },
    helpers: {clone, fail, thrown, range, recorder, strip, table, grid, vars, bytesOf, text, lines, integer, small, showByte, show, hex, join, textStrip, limited, keys, edgeText, U64_MAX, SAM, Eertree},
  };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.StringAutomata = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
