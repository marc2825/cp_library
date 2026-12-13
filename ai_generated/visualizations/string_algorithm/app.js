/* 文字列アルゴリズム（string_algorithm）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 8 件（Z・Prefix Function・KMP・ローリングハッシュ・Trie・接尾辞配列・LCP 配列・Manacher）は model.js（StringAlgorithmModel）の
 * 場面を共通の枠に載せ、string_extensions・b_21_25・final_a・advanced から移した 24 件は automaton_model.js（StringAutomata）・
 * index_model.js（StringIndexes）・matching_model.js（StringMatching）を使う。
 * どのモデルも C++ ドライバとの乱択の突き合わせで、値と例外の種類が一致することを確かめている。
 * 文字は UTF-8 のバイト（0〜255）として扱う。各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, StringAlgorithmModel, StringAutomata, StringIndexes, StringMatching */
(function () {
  "use strict";
  const F = Figures, M = StringAlgorithmModel;
  const SA = typeof StringAutomata === "object" ? StringAutomata : null, SI = typeof StringIndexes === "object" ? StringIndexes : null,
    SM = typeof StringMatching === "object" ? StringMatching : null;
  const docs = name => `../../docs/string_algorithm/${name}.md`, code = name => `../../string_algorithm/${name}.hpp`;

  // ---- 図の部品 -------------------------------------------------------------------------
  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [], empty = text => target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, text)));
      if (panel.strip) {
        if (!panel.strip.length) empty(panel.empty || "要素がありません。");
        else {
          F.strip(target, {values: panel.strip, prev: old && old.strip, active: i => hot.includes(i), title: panel.title, cols: panel.cols,
            label: i => (panel.labels ? panel.labels[i] : i), state: i => (panel.states ? panel.states[i] || "" : "")});
          // 長いハッシュ値なども途中で折り返さないよう、列の幅を一番長い値に合わせる
          const longest = Math.max(...panel.strip.map(v => String(v).length * 10), ...(panel.labels || []).map(v => String(v).length * 7.5));
          const strips = target.querySelectorAll(".strip"), row = strips[strips.length - 1];
          if (row && longest + 18 > 44) row.style.gridTemplateColumns = `repeat(var(--cols), minmax(${Math.min(260, Math.ceil(longest + 18))}px, 1fr))`;
        }
      } else if (panel.grid) {
        if (!panel.grid.length) empty(panel.empty || "空です。");
        else F.grid(target, {rows: panel.grid, prev: old && old.grid, active: (r, c) => hot.some(([a, b]) => a === r && b === c), title: panel.title,
          rowLabel: r => (panel.rowLabels ? panel.rowLabels[r] : r), colLabel: c => (panel.colLabels ? panel.colLabels[c] : c)});
      } else if (panel.columns) {
        if (!panel.rows.length) empty(panel.empty || "まだありません。");
        else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
      }
    }
  }
  const LEGEND = [["now", "この手順で決めた値・注目する所"], ["changed", "前の手順から変わった値"]];
  const fail = (kind, why) => { throw new Error(`${why}（C++ は ${kind} を投げます）。`); };
  const encoder = new TextEncoder();
  const bytes = s => [...encoder.encode(String(s === undefined ? "" : s))];
  const byte = b => (b === 32 ? "␣" : b > 32 && b < 127 ? String.fromCharCode(b) : `\\x${b.toString(16).padStart(2, "0")}`);
  const word = a => (a.length ? a.map(byte).join("") : "（空）");
  const cell = x => (x === undefined || x === null || x < 0 ? "·" : String(x));
  const list = a => (a.length ? a.map(String).join(" ") : "（空）");
  const S = String;

  // ---- 基本の 8 件（model.js の場面を手順にする）-------------------------------------------
  function coreInput(mode, input) {
    const join = v => (Array.isArray(v) ? v.map(x => (Array.isArray(x) ? x.join(" ") : String(x))).join("\n") : String(v || ""));
    const raw = {mode, format: "text", s: String(input.s === undefined ? "" : input.s), pattern: String(input.pattern === undefined ? "" : input.pattern),
      other: String(input.other === undefined ? "" : input.other), left: String(input.left === undefined ? "0" : input.left), right: String(input.right === undefined ? "0" : input.right),
      otherLeft: String(input.other_left === undefined ? "0" : input.other_left), otherRight: String(input.other_right === undefined ? "0" : input.other_right),
      base: String(input.base === undefined ? "911382323" : input.base), operations: join(input.operations)};
    const n = bytes(raw.s).length, range = (l, r, size, what) => {
      if (!/^-?\d+$/.test(l) || !/^-?\d+$/.test(r)) throw new Error(`${what}の l・r は整数にしてください。`);
      if (Number(l) < 0 || Number(r) < Number(l) || Number(r) > size) fail("out_of_range", `${what}の区間 [${l}, ${r}) が [0, ${size}] の外です（string interval is outside [0,size]）`);
    };
    if (mode === "manacher") range(raw.left, raw.right, n, "S");
    if (mode === "hash") {
      if (!/^\d+$/.test(raw.base)) throw new Error("base は整数にしてください。");
      if (BigInt(raw.base) < 257n || BigInt(raw.base) >= 1000000007n) fail("invalid_argument", "base が [257, 1000000007) の外です（rolling hash base must be in [257,1000000007)）");
      range(raw.left, raw.right, n, "S");
      range(raw.otherLeft, raw.otherRight, bytes(raw.other).length, "T");
    }
    return raw;
  }
  function corePanels(mode, f, c) {
    if (mode === "z") return [
      {title: "S", strip: c.s.map(byte), labels: c.s.map((_, i) => S(i)), hot: f.a === undefined ? [] : [f.a], empty: "S は空です。"},
      ...(f.i === undefined ? [] : [{title: `suffix ${f.i}`, strip: c.s.slice(f.i).map(byte), labels: c.s.slice(f.i).map((_, k) => S(f.i + k)), hot: f.b === undefined ? [] : [f.b - f.i]}]),
      {title: "z", strip: f.z.map(cell), labels: c.s.map(byte), hot: f.i === undefined ? [] : [f.i], empty: "S は空です。"},
      {title: "一致区間", columns: ["", "値"], rows: [["[left, right)", `[${f.left}, ${f.right})`], ["i", f.i === undefined ? "—" : S(f.i)], ["長さ", f.length === undefined ? "—" : S(f.length)]], place: "details"}];
    if (mode === "prefix" || (mode === "kmp" && f.phase !== "search")) {
      const a = f.sequence || c.s;
      return [{title: mode === "kmp" ? "pattern" : "S", strip: a.map(byte), labels: a.map((_, i) => S(i)), hot: [f.i, f.length].filter(x => x !== undefined && x < a.length), empty: "空です。"},
        {title: "prefix（最長の真の border）", strip: f.p.map(cell), labels: a.map(byte), hot: f.i === undefined ? [] : [f.i], empty: "空です。"}];
    }
    if (mode === "kmp") return [
      {title: "本文", strip: c.s.map(byte), labels: c.s.map((_, i) => S(i)), hot: f.a === undefined ? [] : [f.a], empty: "本文は空です。"},
      {title: "pattern", strip: c.pattern.map(byte), labels: c.pattern.map((_, i) => S(i)), hot: f.b === undefined ? [] : [f.b], empty: "pattern は空です。"},
      {title: "prefix（pattern）", strip: f.p.map(cell), labels: c.pattern.map(byte), place: "details", empty: "pattern は空です。"},
      {title: "出現位置", strip: f.positions.map(S), empty: "まだありません。"}];
    if (mode === "hash") {
      const length = f.mid !== undefined ? f.mid : f.stage === "done" ? f.low : null;
      const inS = i => i >= c.left && i < (length === null ? c.right : c.left + length), inT = i => i >= c.otherLeft && i < (length === null ? c.otherRight : c.otherLeft + length);
      return [{title: "S", strip: c.s.map(byte), labels: c.s.map((_, i) => S(i)), hot: c.s.map((_, i) => i).filter(inS), empty: "S は空です。"},
        {title: "T", strip: c.other.map(byte), labels: c.other.map((_, i) => S(i)), hot: c.other.map((_, i) => i).filter(inT), empty: "T は空です。"},
        {title: "区間のハッシュ（法 10^9+7・10^9+9）", columns: ["", "値"], rows: [["S の区間", f.hash ? f.hash.join(" ") : "—"], ["T の区間", f.otherHash ? f.otherHash.join(" ") : "—"],
          ["LCP の候補", f.low === undefined ? "—" : `[${f.low}, ${f.high}]`], ["試す長さ", f.mid === undefined ? "—" : S(f.mid)]]},
        {title: "接頭辞のハッシュ H と base の冪", columns: ["列", "i", "H[i]", "base^i"], rows: f.hashes.flatMap((a, which) => a.map((h, i) => [which ? "T" : "S", S(i), h.join(" "), f.powers[which][i].join(" ")])), place: "details"}];
    }
    if (mode === "trie") return [
      {title: "Trie の節点", columns: ["節点", "親", "辺の byte", "深さ", "passed", "terminal"], rows: f.nodes.map((v, id) => [S(id), v.parent < 0 ? "—" : S(v.parent), v.byte === null ? "（根）" : byte(v.byte), S(v.depth), S(v.passed), S(v.terminal)]),
        hot: [f.current === undefined ? 0 : f.current]},
      {title: "操作の結果", columns: ["操作", "単語", "値"], rows: f.answers.map(x => [x.op, word(x.word), S(x.value)]), empty: "まだありません。"}];
    if (mode === "suffix") return [
      {title: "接尾辞と順位", columns: ["順", "開始", "接尾辞", "組（前半, 後半）", "順位"], rows: f.sa.map((p, r) => [S(r), S(p), word(c.s.slice(p)), f.keys ? `(${f.keys[p][0]}, ${f.keys[p][1]})` : "—", S(f.rank[p])]), empty: "S は空です。"}];
    if (mode === "lcp") return [
      {title: "S", strip: c.s.map(byte), labels: c.s.map((_, i) => S(i)), hot: [f.a, f.b].filter(x => x !== undefined), empty: "S は空です。"},
      {title: "辞書順と隣との LCP", columns: ["順位", "SA", "接尾辞", "次との LCP"], rows: f.sa.map((p, r) => [S(r), S(p), word(c.s.slice(p)), r < f.lcp.length ? cell(f.lcp[r]) : "—"]),
        hot: f.i === undefined ? [] : [f.rank[f.i]], empty: "S は空です。"}];
    return [
      {title: "S", strip: c.s.map(byte), labels: c.s.map((_, i) => S(i)), hot: [f.a, f.b].filter(x => x !== undefined), empty: "S は空です。"},
      {title: "odd（中心のバイトを含む半径）", strip: f.odd.map(cell), labels: c.s.map(byte), hot: f.i !== undefined && f.parity !== "even" ? [f.i] : [], empty: "S は空です。"},
      {title: "even（直前のすき間を中心とする半径）", strip: f.even.map(cell), labels: c.s.map(byte), hot: f.i !== undefined && f.parity === "even" ? [f.i] : [], empty: "S は空です。"}];
  }
  function coreRun(mode) {
    return input => {
      const out = M.run(coreInput(mode, input)), c = out.config;
      const steps = out.frames.map((f, i) => ({title: f.title, detail: f.description, op: i ? 0 : -1,
        state: mode === "trie" ? {words: S(f.nodes[0].passed)} : mode === "hash" ? {low: f.low === undefined ? "—" : S(f.low), high: f.high === undefined ? "—" : S(f.high)} : {i: f.i === undefined ? "—" : S(f.i)},
        panels: corePanels(mode, f, c), line: f.line, calls: f.calls}));
      const r = out.result;
      if (mode === "manacher") return {steps, answers: {}, result: {odd: list(r.odd), even: list(r.even), palindrome: S(r.palindrome)}};
      if (mode === "hash") return {steps, answers: {}, result: {hash: r.hash.join(" "), other_hash: r.otherHash.join(" "), equal: S(r.equal), lcp: S(r.lcp)}};
      if (mode === "trie") return {steps, answers: {}, result: {size: S(r.size), answers: r.answers.length ? r.answers.map(x => `${x.op} ${word(x.word)} → ${x.value}`).join(" / ") : "（なし）"}};
      return {steps, answers: {}, result: {values: list(r)}};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: LEGEND, ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), run: coreRun(id), draw: drawPanels, code: M.code[id]};
  }
  function variant(id, menuGroup, def) {
    const model = SA && SA.MODES.includes(id) ? SA : SI && SI.MODES.includes(id) ? SI : SM;
    return {legend: LEGEND, ...def, id, menuGroup, doc: docs(id), source: code(id), run: input => model.run(id, input), draw: drawPanels};
  }
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const strField = (key, label, hint) => ({key, label, type: "string", hint});
  const linesField = (key, label, hint) => ({key, label, type: "lines", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const TEXT = (key = "text", label = "text", max = 16) => strField(key, label, `UTF-8 のバイト列として扱います（日本語の 1 文字は 3 バイト）。図では ${max} バイトまで。前後の空白は入力欄で消えます。`);
  const OMIT = n => `図では文字列を ${n} バイト程度までにし、手順が 300 を超えると途中の表示を省きます。C++ に長さの上限はありません（int の範囲まで）。`;
  const BYTES = "C++ と同じく、文字は unsigned char（0〜255）として比べます。日本語などは UTF-8 の複数のバイトになります。";
  const G_MATCH = "照合・border", G_HASH = "ハッシュ", G_INDEX = "接尾辞配列・索引", G_AUTO = "Trie・オートマトン", G_PAL = "回文", G_WORD = "語の性質・比較";

  const CORE_MODES = [
    core("z", G_MATCH, {
      name: "z_algorithm", title: "Z Algorithm z_algorithm", keywords: "z algorithm z 配列 最長共通接頭辞 lcp prefix z-function",
      fields: [TEXT("s", "S", 32)], stageNote: "一致区間 [left, right) の中なら、先頭側の z を初期値に再利用する",
      resultLabels: {values: "z"},
      examples: [{name: "C++ の使用例（aabcaabxaaaz）", input: {s: "aabcaabxaaaz"}}, {name: "同じ文字の繰り返し", input: {s: "aaaaaa"}}, {name: "1 文字", input: {s: "a"}}, {name: "空文字列", input: {s: ""}}],
      points: ["z[i] は S と S[i..] の最長共通接頭辞の長さで、z[0] = n です（空文字列は空の配列）。", "一致区間の中では min(right − i, z[i − left]) から比べ始めるので、比較は全体で O(n) 回です。", BYTES],
      omissions: [OMIT(32)],
    }),
    core("prefix", G_MATCH, {
      name: "prefix_function", title: "Prefix Function prefix_function", keywords: "prefix function 失敗関数 border pi kmp 接頭辞 接尾辞",
      fields: [TEXT("s", "S", 32)], stageNote: "不一致なら j ← prefix[j − 1] と border の border へ戻る",
      resultLabels: {values: "prefix"},
      examples: [{name: "C++ の使用例（ababaca）", input: {s: "ababaca"}}, {name: "aabaaab", input: {s: "aabaaab"}}, {name: "繰り返し", input: {s: "abababab"}}, {name: "空文字列", input: {s: ""}}],
      points: ["prefix[i] は S[0..i] の最長の真の border（接頭辞かつ接尾辞）の長さです。", "直前の border を延ばせなければ、その border の border へ戻ります。全体で O(n)。", "vector<T> 版もあります（要素を == で比べる）。"],
      omissions: [OMIT(32)],
    }),
    core("kmp", G_MATCH, {
      name: "kmp", title: "KMP 法 kmp_search", keywords: "kmp knuth morris pratt 文字列検索 出現位置 pattern matching",
      fields: [TEXT("s", "本文", 32), TEXT("pattern", "pattern", 16)], stageNote: "本文の位置は戻さず、pattern 側の一致の長さだけを border で縮める",
      resultLabels: {values: "出現位置"},
      examples: [{name: "C++ の使用例（abababa から aba）", input: {s: "abababa", pattern: "aba"}}, {name: "空の pattern（全ての境界）", input: {s: "ab", pattern: ""}},
        {name: "fallback が多い", input: {s: "abababacaba", pattern: "abaca"}}, {name: "見つからない", input: {s: "aaaa", pattern: "b"}}],
      points: ["pattern の prefix function を作り、本文を 1 回だけ左から読みます。重なる出現も昇順にすべて返します。O(n + m)。", "空の pattern は本文の 0〜n のすべての位置に一致します。"],
      omissions: [OMIT(32)],
    }),
    core("hash", G_HASH, {
      name: "rolling_hash", title: "ローリングハッシュ RollingHash", keywords: "rolling hash ローリングハッシュ 衝突 lcp equal base 1000000007 1000000009",
      fields: [TEXT("s", "S", 32), TEXT("other", "T", 32), numField("left", "S の l", "0 ≤ l ≤ r ≤ |S|"), numField("right", "S の r", ""), numField("other_left", "T の l", ""), numField("other_right", "T の r", ""),
        strField("base", "base", "257 ≤ base < 1000000007（既定 911382323）。")],
      stageNote: "H[i+1] = H[i]·base + (byte + 1) を 2 つの素数法で持ち、区間は H[r] − H[l]·base^(r−l)",
      resultLabels: {hash: "S[l, r) のハッシュ", other_hash: "T の区間のハッシュ", equal: "equal", lcp: "lcp"},
      examples: [{name: "C++ の使用例（abracadabra と abrax）", input: {s: "abracadabra", other: "abrax", left: 0, right: 11, other_left: 0, other_right: 5, base: "911382323"}},
        {name: "同じ文字列の別の区間", input: {s: "abracadabra", other: "abracadabra", left: 0, right: 4, other_left: 7, other_right: 11, base: "911382323"}},
        {name: "base 257", input: {s: "banana", other: "ananas", left: 1, right: 6, other_left: 0, other_right: 5, base: "257"}},
        {name: "base が小さい（invalid_argument）", input: {s: "ab", other: "ab", left: 0, right: 2, other_left: 0, other_right: 2, base: "100"}}],
      points: ["byte + 1 を値にするので、0 バイトも空と区別されます。法は 10^9+7 と 10^9+9 の 2 つです（衝突はあり得ます）。", "equal は長さと区間のハッシュが一致するか、lcp はハッシュの一致で長さを二分探索します。",
        "区間が範囲外なら out_of_range、base が [257, 1000000007) の外なら invalid_argument、base の違う 2 つを比べると invalid_argument です。"],
      omissions: [OMIT(32), "concat・hash_string は図にしていません。"],
    }),
    core("trie", G_AUTO, {
      name: "trie", title: "Trie（多重集合）", keywords: "trie トライ 接頭辞木 多重集合 count_prefix insert erase prefix tree",
      fields: [linesField("operations", "操作（1 行に 1 つ）", "+ 単語（追加）・- 単語（1 個削除）・? 単語（個数）・^ 接頭辞（その接頭辞の単語の個数）・!（全消去）。空の単語は \"\"。16 個まで、単語は 8 バイトまで。")],
      stageNote: "passed はその接頭辞を持つ単語の個数、terminal はそこで終わる単語の個数",
      resultLabels: {size: "単語の個数", answers: "各操作の値"},
      examples: [{name: "C++ の使用例（app・apple・app・空）", input: {operations: ["+ app", "+ apple", "+ app", '+ ""', "? app", "^ app", "- app", "? app", "? ap", '? ""']}},
        {name: "削除と全消去", input: {operations: ["+ ab", "+ ac", "- ab", "^ a", "!", "^ a"]}},
        {name: "無い単語の削除", input: {operations: ["+ a", "- b", "? a"]}}],
      points: ["単語の多重集合を持ちます。削除は 1 個だけで、個数が 0 になっても節点は残します（clear で消える）。", "count_prefix(s) は s で始まる単語の個数です。空の単語は根で終わります。"],
      omissions: ["図では操作を 16 個、単語を 8 バイトまでにしています。C++ に上限はありません。", "C++ の erase は bool、insert は void を返します。図の「+」の値は追加後のその単語の個数です。"],
    }),
    core("suffix", G_INDEX, {
      name: "suffix_array", title: "接尾辞配列 suffix_array", keywords: "suffix array 接尾辞配列 doubling 倍増 辞書順 sa",
      fields: [TEXT("s", "S", 32)], stageNote: "長さ 2k の順位を（長さ k の順位, その k 先の順位）の組で決める",
      resultLabels: {values: "SA"},
      examples: [{name: "C++ の使用例（banana）", input: {s: "banana"}}, {name: "mississippi", input: {s: "mississippi"}}, {name: "同じ文字", input: {s: "aaaa"}}, {name: "空文字列", input: {s: ""}}],
      points: ["空でない接尾辞を辞書順（unsigned byte の順、短い方が先）に並べた開始位置です。", "C++ は順位の組を基数ソートで並べる倍増法で O(n log n) です。vector<T> 版もあります。"],
      omissions: [OMIT(32)],
    }),
    core("lcp", G_INDEX, {
      name: "lcp_array", title: "LCP 配列 lcp_array（Kasai）", keywords: "lcp array kasai 最長共通接頭辞 接尾辞配列 隣接",
      fields: [TEXT("s", "S", 32)], stageNote: "次の開始位置では、前の LCP から 1 引いた長さを再利用する",
      resultLabels: {values: "LCP"},
      examples: [{name: "C++ の使用例（banana）", input: {s: "banana"}}, {name: "abracadabra", input: {s: "abracadabra"}}, {name: "1 文字", input: {s: "a"}}, {name: "空文字列", input: {s: ""}}],
      points: ["LCP[r] は SA[r] と SA[r+1] の接尾辞の最長共通接頭辞の長さで、長さは max(0, n − 1) です。", "Kasai の方法：位置 i の LCP が k なら位置 i + 1 は k − 1 以上なので、全体で O(n)。"],
      omissions: [OMIT(32)],
    }),
    core("manacher", G_PAL, {
      name: "manacher", title: "Manacher manacher", keywords: "manacher 回文 半径 palindrome is_palindrome 奇数 偶数",
      fields: [TEXT("s", "S", 32), numField("left", "l（is_palindrome）", "0 ≤ l ≤ r ≤ |S|"), numField("right", "r", "")],
      stageNote: "既知の回文の中では、鏡像の位置の半径を初期値にする",
      resultLabels: {odd: "odd", even: "even", palindrome: "is_palindrome(l, r)"},
      examples: [{name: "C++ の使用例（abbaaba、[0, 4)）", input: {s: "abbaaba", left: 0, right: 4}}, {name: "全体（[0, 7)）", input: {s: "abbaaba", left: 0, right: 7}},
        {name: "奇数長の回文", input: {s: "abacaba", left: 0, right: 7}}, {name: "範囲外（out_of_range）", input: {s: "ab", left: 1, right: 3}}],
      points: ["odd[i] は中心のバイト i を含む最長の奇数長回文の半径、even[i] は i の直前のすき間を中心とする偶数長回文の半径です。", "is_palindrome(l, r) は O(1)。区間が範囲外なら out_of_range です。"],
      omissions: [OMIT(32)],
    }),
  ];

  const VARIANT_MODES = [
    variant("border_tree", G_MATCH, {
      title: "Border Tree・周期 BorderTree", keywords: "border tree 周期 period border 接頭辞 is_border prefix_occurrences string_periods",
      fields: [TEXT("text", "text", 14), numField("prefix", "prefix（接頭辞の長さ）", "0〜|text|"), numField("border", "border（is_border の長さ）", "0〜prefix"),
        choiceField("include_self", "borders に prefix 自身を含める", [["no", "含めない"], ["yes", "含める"]]), choiceField("include_empty", "borders に 0 を含める", [["no", "含めない"], ["yes", "含める"]])],
      stageNote: "頂点 k（長さ k の接頭辞）の親は最長の真の border。周期は prefix − border",
      resultLabels: {parents: "親", borders: "borders", periods: "periods", is_border: "is_border", prefix_occurrences: "prefix_occurrences"},
      examples: [{name: "C++ の使用例（ababab）", input: {text: "ababab", prefix: 6, border: 2, include_self: "no", include_empty: "no"}},
        {name: "自身と空も含める", input: {text: "aabaabaa", prefix: 8, border: 5, include_self: "yes", include_empty: "yes"}},
        {name: "border でない長さ", input: {text: "abcab", prefix: 5, border: 1, include_self: "no", include_empty: "no"}},
        {name: "prefix が長すぎる（out_of_range）", input: {text: "ab", prefix: 3, border: 0, include_self: "no", include_empty: "no"}}],
      points: ["append のたびに prefix function と同じ遷移で親を決め、2^j 個上の祖先を持ちます（is_border は O(log n)）。", "periods(p) は p − border を小さい順に、最後に p 自身を返します。prefix_occurrences は各接頭辞の出現回数です。",
        "長さや区間が範囲外なら out_of_range です。"],
      omissions: [OMIT(14), "図の is_border は親を順にたどります（C++ はダブリング）。"],
    }),
    variant("online_z", G_MATCH, {
      title: "Online Z OnlineZ", keywords: "online z 追加 append z function border tree query",
      fields: [TEXT("text", "text", 12), TEXT("append", "append（後から足す文字列）", 6), numField("position", "position（query）", "0〜追加後の長さ")],
      stageNote: "Z[p] ≥ m ⇔ 長さ m の接頭辞が長さ p + m の接頭辞の border。m を二分探索する",
      resultLabels: {query: "query(position)", values: "追加後の Z"},
      examples: [{name: "C++ の使用例（ababa に b を追加、Z[2]）", input: {text: "ababa", append: "b", position: 2}}, {name: "前の Z が伸びる", input: {text: "aab", append: "aab", position: 3}},
        {name: "位置が末尾（0）", input: {text: "abc", append: "", position: 3}}, {name: "範囲外（out_of_range）", input: {text: "ab", append: "", position: 3}}],
      points: ["文字を後から足しながら、任意の位置の Z を正確に答えます（足すと前の値が伸びることがあります）。", "query は Border Tree の is_border を使った二分探索で O(log² n)、values() は Z Algorithm で全体を作り直します。", "position が範囲外なら out_of_range です。"],
      omissions: [OMIT(12)],
    }),
    variant("wildcard_pattern_matching", G_MATCH, {
      title: "ワイルドカード照合 wildcard_pattern_matching", keywords: "wildcard ワイルドカード パターン照合 畳み込み fft convolution don't care",
      fields: [TEXT("text", "text", 16), TEXT("pattern", "pattern", 8), strField("wildcard", "wildcard", "1 バイト（既定 ?）。text・pattern のどちらに現れても任意の 1 byte に一致します。")],
      stageNote: "値 a, b（wildcard は 0）で Σ a·b·(a − b)² = 0 となる位置が一致",
      resultLabels: {positions: "一致する位置"},
      examples: [{name: "C++ の使用例（abacaba と a?a）", input: {text: "abacaba", pattern: "a?a", wildcard: "?"}}, {name: "text 側にも wildcard", input: {text: "a?c?b", pattern: "abc", wildcard: "?"}},
        {name: "空の pattern", input: {text: "abc", pattern: "", wildcard: "?"}}, {name: "pattern が長い", input: {text: "ab", pattern: "abc", wildcard: "?"}}],
      points: ["3 本の整数の畳み込み Σa³b − 2Σa²b² + Σab³ で全位置を O((n + m) log) で判定します（wildcard は 0、ほかは byte + 1）。", "空の pattern は 0〜n のすべての位置、text より長い pattern は一致なしです。'*' のような可変長は扱いません。"],
      omissions: [OMIT(16), "図は位置ごとの和を直接求めます（C++ と同じ値）。"],
    }),
    variant("rolling_hash_2d", G_HASH, {
      title: "二次元ローリングハッシュ RollingHash2D", keywords: "2d rolling hash 二次元 ハッシュ 長方形 grid 部分行列 照合",
      fields: [linesField("grid", "grid（1 行に 1 行）", "行の長さはそろえます。図では 4 行・6 バイトまで。"), linesField("other", "other（比べる grid）", ""),
        numField("top", "grid の top", ""), numField("bottom", "bottom", ""), numField("left", "left", ""), numField("right", "right", ""),
        numField("other_top", "other の top", ""), numField("other_bottom", "bottom", ""), numField("other_left", "left", ""), numField("other_right", "right", ""),
        strField("row_base", "row_base", "既定 911382323"), strField("column_base", "column_base", "既定 972663749")],
      stageNote: "左上からの長方形のハッシュ H を持ち、包除で任意の長方形のハッシュを O(1) で求める",
      resultLabels: {hash: "grid の長方形", other_hash: "other の長方形", equal: "equal"},
      examples: [{name: "C++ の使用例（abcd/efgh/ijkl の中央と fg/jk）", input: {grid: ["abcd", "efgh", "ijkl"], other: ["fg", "jk"], top: 1, bottom: 3, left: 1, right: 3, other_top: 0, other_bottom: 2, other_left: 0, other_right: 2, row_base: "911382323", column_base: "972663749"}},
        {name: "空の長方形（ハッシュ 0）", input: {grid: ["abcd", "efgh", "ijkl"], other: ["fg", "jk"], top: 1, bottom: 1, left: 0, right: 4, other_top: 0, other_bottom: 0, other_left: 0, other_right: 2, row_base: "911382323", column_base: "972663749"}},
        {name: "形が違う", input: {grid: ["ab", "ab"], other: ["ab"], top: 0, bottom: 2, left: 0, right: 1, other_top: 0, other_bottom: 1, other_left: 0, other_right: 2, row_base: "911382323", column_base: "972663749"}},
        {name: "行の長さが違う（invalid_argument）", input: {grid: ["ab", "c"], other: ["ab"], top: 0, bottom: 1, left: 0, right: 1, other_top: 0, other_bottom: 1, other_left: 0, other_right: 1, row_base: "911382323", column_base: "972663749"}}],
      points: ["byte + 1 を値にした二変数の多項式ハッシュを、10^9+7 と 10^9+9 の 2 つの法で持ちます（衝突はあり得ます）。", "高さか幅が 0 の長方形のハッシュは 0 です。equal は形とハッシュの一致です。",
        "基数が [257, 1000000007) の外、行の長さがそろわないと invalid_argument、長方形が範囲外なら out_of_range です。"],
      omissions: ["図では grid を 4 行・6 バイトまでにしています。C++ に上限はありません。"],
    }),
    variant("dynamic_rolling_hash", G_HASH, {
      title: "動的ローリングハッシュ DynamicRollingHash", keywords: "dynamic rolling hash 動的 ハッシュ 挿入 削除 反転 implicit treap reverse lcp",
      fields: [TEXT("text", "text", 10), strField("base", "base", "既定 911382323"),
        linesField("operations", "操作（1 行に 1 つ）", "insert p c・erase p・set p c・reverse l r・get l r・equal l r a b・lcp l r a b（equal・lcp は同じ列の 2 区間）。10 個まで。")],
      stageNote: "木の各節点に（区間のハッシュ, base^長さ）を持ち、挿入・削除・反転のあとも区間のハッシュを O(log n) で求める",
      resultLabels: {text: "最後の列", answers: "各操作の結果"},
      examples: [{name: "C++ の使用例（abc に insert・reverse・set）", input: {text: "abc", base: "911382323", operations: ["insert 1 x", "reverse 0 4", "set 0 z", "get 0 4"]}},
        {name: "反転して回文を確かめる", input: {text: "abcba", base: "257", operations: ["get 0 5", "reverse 0 5", "get 0 5", "lcp 0 2 3 5"]}},
        {name: "削除と比較", input: {text: "abab", base: "911382323", operations: ["equal 0 2 2 4", "erase 1", "equal 0 1 1 2"]}},
        {name: "範囲外の削除（out_of_range）", input: {text: "ab", base: "911382323", operations: ["erase 2"]}}],
      points: ["ImplicitTreap の順・逆の集約を共有し、insert・erase・set・reverse・get が O(log n) です（削除した節点は clear まで残す）。", "equal・lcp は同じ base の 2 本（ここでは同じ列）で比べます。lcp は長さの二分探索です。",
        "位置や区間が範囲外なら out_of_range、base が [257, 1000000007) の外なら invalid_argument、base の違う 2 本を比べると invalid_argument です。"],
      omissions: ["図では列から直接ハッシュを求めます（C++ の木の形は乱数で決まりますが、値は同じです）。図では操作を 10 個までにしています。"],
    }),
    variant("suffix_tree", G_INDEX, {
      title: "接尾辞木 SuffixTree（静的）", keywords: "suffix tree 接尾辞木 圧縮 trie 接尾辞配列 lcp 出現位置",
      fields: [TEXT("text", "text", 10), TEXT("pattern", "pattern", 6)], stageNote: "接尾辞配列の順に、前との LCP の深さで辺を分けてから葉を付ける",
      resultLabels: {nodes: "節点の数", contains: "contains", occurrences: "occurrences"},
      examples: [{name: "C++ の使用例（banana から ana）", input: {text: "banana", pattern: "ana"}}, {name: "mississippi", input: {text: "mississi", pattern: "ssi"}},
        {name: "接尾辞が節点で終わる", input: {text: "aaa", pattern: "a"}}, {name: "見つからない", input: {text: "abc", pattern: "ca"}}],
      points: ["SA と LCP から、番兵を使わずに圧縮した接尾辞の木を O(n log n) で作ります（全 byte を使えます）。", "ほかの接尾辞の接頭辞になる接尾辞は、葉ではなく内部の節点で終わります（suffix_start を持つ）。", "pattern の照合は O(|pattern|)、出現位置は部分木の接尾辞の開始位置です。"],
      omissions: [OMIT(10)],
    }),
    variant("burrows_wheeler", G_INDEX, {
      title: "BWT と逆 BWT burrows_wheeler_transform", keywords: "bwt burrows wheeler 逆変換 lf mapping 圧縮 primary",
      fields: [TEXT("text", "text", 12)], stageNote: "終端 $（0）を足した接尾辞配列の各行の直前の記号を並べる。逆は LF 写像で後ろから戻す",
      resultLabels: {last: "BWT（last）", primary: "primary", inverse: "逆 BWT"},
      examples: [{name: "C++ の使用例（banana）", input: {text: "banana"}}, {name: "abracadabra", input: {text: "abracadabra"}}, {name: "同じ文字", input: {text: "aaaa"}}, {name: "空文字列", input: {text: ""}}],
      points: ["byte c を c + 1 にして終端 0 を足すので、結果は n + 1 個の記号（0〜256）です（空文字列でも 1 個）。", "逆 BWT は記号ごとの開始位置と順位で LF 写像をたどります。記号・終端・巡回が正しくない入力は invalid_argument です。"],
      omissions: [OMIT(12), "図は変換した結果をそのまま逆変換します（自分で作った BWT を入れる欄はありません）。"],
    }),
    variant("fm_index", G_INDEX, {
      title: "FM-index FMIndex", keywords: "fm index 後方探索 backward search bwt locate count 標本 sample",
      fields: [TEXT("text", "text", 12), TEXT("pattern", "pattern", 6), numField("sample_rate", "sample_rate", "位置を記録する間隔（正の整数、既定 32）")],
      stageNote: "pattern を後ろから読み、[l, r) を C[c] + rank(c, ·) で縮める",
      resultLabels: {interval: "区間", count: "count", locate: "locate"},
      examples: [{name: "C++ の使用例（banana、sample_rate 3）", input: {text: "banana", pattern: "ana", sample_rate: 3}}, {name: "sample_rate 1（全部記録）", input: {text: "abracadabra", pattern: "abra", sample_rate: 1}},
        {name: "空の pattern", input: {text: "aba", pattern: "", sample_rate: 2}}, {name: "sample_rate 0（invalid_argument）", input: {text: "ab", pattern: "a", sample_rate: 0}}],
      points: ["BWT の各記号の順位（9 段の簡潔ビットベクトル）と、text の位置が sample_rate の倍数の行の位置だけを持ちます。", "count は O(|pattern|)、locate は標本の行まで LF で進むので 1 件あたり O(sample_rate)。", "sample_rate が正でなければ invalid_argument です。"],
      omissions: [OMIT(12), "図の rank は数えて求めます（C++ は簡潔ビットベクトルで O(1)）。"],
    }),
    variant("lempel_ziv", G_INDEX, {
      title: "LZ77 分解 lempel_ziv_factorization", keywords: "lz77 lempel ziv 分解 圧縮 factor 自己参照 restore",
      fields: [TEXT("text", "text", 16)], stageNote: "前に始まる最長の一致（自分との重なりも可）を、接尾辞配列で順位が隣の候補から選ぶ",
      resultLabels: {factors: "因子", count: "因子の数"},
      examples: [{name: "C++ の使用例（aaaaabaaaaab）", input: {text: "aaaaabaaaaab"}}, {name: "abababab", input: {text: "abababab"}}, {name: "重なる参照", input: {text: "aaaaaaaa"}}, {name: "空文字列", input: {text: ""}}],
      points: ["貪欲に最長の前方の一致を取ります。一致が無ければ 1 文字のリテラル。O(n log n)。同じ長さの参照元が複数あるときは、接尾辞配列で順位が隣の 2 候補のうち開始位置の小さい方です（全体で最小の位置とは限りません）。", "restore_lz77 で元に戻せます（参照元は出力済みの範囲、長さは正。違反は invalid_argument、長さの予算超過は length_error）。"],
      omissions: [OMIT(16)],
    }),
    variant("multi_string_compare", G_INDEX, {
      title: "複数文字列の比較 MultiStringCompare", keywords: "multi string compare 複数文字列 部分文字列 比較 lcp 接尾辞配列 lce",
      fields: [linesField("strings", "文字列（1 行に 1 つ）", "4 個・8 バイトまで。空の文字列は \"\"。"), linesField("queries", "問い合わせ（1 行に a l r b x y）", "文字列 a の [l, r) と文字列 b の [x, y) を比べます。6 個まで。")],
      stageNote: "区切り記号 #i でつないだ 1 本の接尾辞配列と LCE で、任意の 2 区間を衝突なしに比べる",
      resultLabels: {answers: "lcp と compare"},
      examples: [{name: "C++ の使用例（banana と band）", input: {strings: ["banana", "band"], queries: ["0 0 6 1 0 4"]}},
        {name: "接頭辞・同じ区間", input: {strings: ["banana", "ananas"], queries: ["0 1 4 1 0 3", "0 1 3 1 0 3", "1 0 6 0 0 6"]}},
        {name: "空の区間", input: {strings: ["abc", ""], queries: ["0 0 0 1 0 0", "0 0 1 1 0 0"]}},
        {name: "文字列 ID が無い（out_of_range）", input: {strings: ["ab"], queries: ["0 0 1 1 0 1"]}}],
      points: ["lcp は O(1)（LCP 配列の疎テーブル）、compare は −1・0・1 です（片方が他方の接頭辞なら長さで決める）。", "区切りが文字列ごとに違うので、LCE が文字列の境界を越えません。構築 O(N log N)。", "文字列 ID や区間が範囲外なら out_of_range です。"],
      omissions: ["図では文字列を 4 個・8 バイト、問い合わせを 6 個までにしています。"],
    }),
    variant("substring_period", G_INDEX, {
      title: "区間の周期 SubstringPeriodIndex", keywords: "substring period 周期 反復 repetition 区間 lce minimum period",
      fields: [TEXT("text", "text", 16), numField("left", "l", ""), numField("right", "r", ""), numField("period", "period（is_period）", "1〜r − l")],
      stageNote: "周期 p ⇔ LCE(l, l + p) ≥ 長さ − p。反復周期は長さの素因数で割っていく",
      resultLabels: {is_period: "is_period", minimum_repetition_period: "最小の反復周期", repetition_count: "反復回数"},
      examples: [{name: "C++ の使用例（zzabababx の [2, 8)）", input: {text: "zzabababx", left: 2, right: 8, period: 4}}, {name: "周期だが反復周期でない", input: {text: "abaab", left: 0, right: 5, period: 3}},
        {name: "1 文字の繰り返し", input: {text: "aaaaaa", left: 0, right: 6, period: 1}}, {name: "周期が長すぎる（invalid_argument）", input: {text: "abc", left: 0, right: 2, period: 3}}],
      points: ["is_period は O(1)。反復周期（長さを割り切る周期）は長さの素因数ごとに割れるだけ割って O(log n) 回の判定です。", "区間が範囲外なら out_of_range、period が [1, 長さ] の外なら invalid_argument です。空の区間の反復周期と回数は 0 です。"],
      omissions: [OMIT(16)],
    }),
    variant("runs_enumeration", G_INDEX, {
      title: "Runs の列挙 runs_enumeration", keywords: "runs 列挙 極大反復 lyndon 周期 repetition maximal",
      fields: [TEXT("text", "text", 16)], stageNote: "2 通りの順の Lyndon 根 [i, j) を単調スタックで求め、周期 j − i を左右に LCE で延ばす",
      resultLabels: {runs: "runs"},
      examples: [{name: "C++ の使用例（ababab）", input: {text: "ababab"}}, {name: "ababaabababa", input: {text: "ababaabababa"}}, {name: "aabaabaa", input: {text: "aabaabaa"}}, {name: "run なし", input: {text: "abc"}}],
      points: ["run は、最小周期 p で長さが 2p 以上の極大な区間です。(周期, 左, 右) の昇順で返します。O(n log n)。", "どの run も、2 通りの順（byte の順と逆の順）のどちらかで Lyndon 根として見つかります（Bannai らの定理）。"],
      omissions: [OMIT(16), "図の LCE は直接の比較です（C++ は LCP 配列の疎テーブル）。"],
    }),
    variant("aho_corasick", G_AUTO, {
      title: "Aho–Corasick AhoCorasick", keywords: "aho corasick 多パターン 照合 failure link output link trie 辞書",
      fields: [linesField("patterns", "pattern（1 行に 1 つ）", "6 個・8 バイトまで。空の pattern は \"\"、同じ pattern も別の ID になります。"), TEXT("text", "text", 16)],
      stageNote: "Trie に failure link（一致が切れたら戻る先）と output link（途中で終わる pattern）を張る",
      resultLabels: {node_count: "節点の数", counts: "pattern ごとの出現回数", matches: "（ID, 終わりの位置）"},
      examples: [{name: "C++ の使用例（he・she と shehe）", input: {patterns: ["he", "she"], text: "shehe"}}, {name: "his・hers を足す", input: {patterns: ["he", "she", "his", "hers"], text: "ushers"}},
        {name: "空と重複の pattern", input: {patterns: ['""', "a", "a"], text: "aa"}}, {name: "重なる pattern", input: {patterns: ["a", "aa", "aaa"], text: "aaaa"}}],
      points: ["insert のあと build で failure link を BFS で張ります。build せずに照合すると logic_error です。", "scan は（pattern ID, 終わりの位置）を報告し、空の pattern は全ての境界で報告します。count_occurrences は failure link の木で回数を足します。",
        "辺は疎（std::map）なので、build と照合は O(総長·log σ + 出現数) です。"],
      omissions: ["図では pattern を 6 個・8 バイト、text を 16 バイトまでにしています。"],
    }),
    variant("suffix_automaton", G_AUTO, {
      title: "Suffix Automaton SuffixAutomaton", keywords: "suffix automaton sam 接尾辞オートマトン suffix link clone endpos 異なる部分文字列 最長共通部分文字列",
      fields: [TEXT("text", "text", 12), TEXT("pattern", "pattern", 8), TEXT("other", "other（最長共通部分文字列）", 12)],
      stageNote: "末尾に 1 文字足すたびに、suffix link をたどって辺を張り、len が合わなければ状態を複製する",
      resultLabels: {states: "状態の数", contains: "contains", first_occurrence: "first_occurrence", count_occurrences: "count_occurrences", distinct_substrings: "distinct_substrings", longest_common_substring: "longest_common_substring"},
      examples: [{name: "C++ の使用例（abcbc と bc）", input: {text: "abcbc", pattern: "bc", other: "bcbca"}}, {name: "banana", input: {text: "banana", pattern: "ana", other: "cabana"}},
        {name: "空の pattern", input: {text: "aab", pattern: "", other: ""}}, {name: "見つからない", input: {text: "abc", pattern: "cb", other: "xyz"}}],
      points: ["状態の数は 2n − 1 以下で、オンラインに O(n log σ) で作ります（辺は std::map）。", "count_occurrences は endpos の大きさ（初回だけ O(状態数) で数える）、空の pattern は n + 1 です。distinct_substrings は Σ len[v] − len[link[v]]。",
        "longest_common_substring は同じ長さなら other 側、次に text 側の開始位置が小さいものを返します。"],
      omissions: [OMIT(12)],
    }),
    variant("suffix_automaton_utilities", G_AUTO, {
      title: "SAM の k 番目・全出現位置 SuffixAutomatonUtilities", keywords: "suffix automaton k番目 kth substring 出現位置 occurrences euler tour paths",
      fields: [TEXT("text", "text", 10), TEXT("pattern", "pattern", 6), strField("k", "k（0 始まり）", "0 ≤ k < 2^64")],
      stageNote: "suffix link の木の Euler 区間で endpos を、byte の辺の DAG の経路数で k 番目を求める",
      resultLabels: {distinct_substrings: "distinct_substrings", kth_substring: "kth_substring(k)", occurrences: "occurrences"},
      examples: [{name: "C++ の使用例（banana、k = 2、ana）", input: {text: "banana", pattern: "ana", k: "2"}}, {name: "最後の部分文字列", input: {text: "abc", pattern: "c", k: "5"}},
        {name: "k が個数以上（nullopt）", input: {text: "ab", pattern: "", k: "3"}}, {name: "abab", input: {text: "abab", pattern: "ab", k: "4"}}],
      points: ["k 番目は unsigned byte の辞書順、0 始まりで、空文字列は数えません（k が個数以上なら nullopt）。O(|答え|·σ)。", "occurrences は endpos の位置を昇順に返します（空の pattern は 0〜n）。"],
      omissions: [OMIT(10)],
    }),
    variant("generalized_suffix_automaton", G_AUTO, {
      title: "一般化 Suffix Automaton GeneralizedSuffixAutomaton", keywords: "generalized suffix automaton 一般化 複数文書 document 出現 含む文書 kth",
      fields: [linesField("documents", "文書（1 行に 1 つ）", "4 個・8 バイトまで。空の文書は \"\"。"), TEXT("pattern", "pattern", 6), strField("k", "k（kth_substring）", "0 ≤ k < 2^64")],
      stageNote: "文書の間に専用の区切り記号 #（256）を入れた 1 本の SAM。問い合わせは byte の辺だけをたどる",
      resultLabels: {states: "状態の数", contains: "contains", count_occurrences: "count_occurrences", occurrences: "occurrences", containing_documents: "containing_documents", distinct_substrings: "distinct_substrings", kth_substring: "kth_substring(k)"},
      examples: [{name: "C++ の使用例（banana・band・ana から ana）", input: {documents: ["banana", "band", "ana"], pattern: "ana", k: "0"}}, {name: "k 番目", input: {documents: ["ab", "ba"], pattern: "a", k: "3"}},
        {name: "空の pattern", input: {documents: ["ab", '""'], pattern: "", k: "0"}}, {name: "文書が無い", input: {documents: [], pattern: "a", k: "0"}}],
      points: ["出現は（文書, 位置）で返します。空の pattern は各文書の 0〜長さの位置に現れます。", "distinct_substrings・kth_substring は区切りをまたがない部分文字列だけを数えます。", "文書が無いとき contains は false です。"],
      omissions: ["図では文書を 4 個・8 バイトまでにしています。"],
    }),
    variant("longest_common_substring", G_AUTO, {
      title: "最長共通部分文字列 longest_common_substring", keywords: "longest common substring 最長共通部分文字列 sam suffix automaton 連続",
      fields: [TEXT("first", "first", 12), TEXT("second", "second", 12)], stageNote: "first の SAM の上で second を 1 バイトずつ進め、各位置で終わる共通部分の最長を保つ",
      resultLabels: {first_left: "first_left", second_left: "second_left", length: "length", substring: "部分文字列"},
      examples: [{name: "C++ の使用例（banana と ananas）", input: {first: "banana", second: "ananas"}}, {name: "同じ長さが複数", input: {first: "abcxyz", second: "xyzabc"}},
        {name: "共通部分なし", input: {first: "abc", second: "xyz"}}, {name: "片方が空", input: {first: "abc", second: ""}}],
      points: ["SuffixAutomaton(first) を作り、その longest_common_substring(second) を呼ぶのと同じです。O((|first| + |second|) log σ)。", "同じ長さなら second 側、次に first 側の開始位置が小さいものを返します。空なら (0, 0, 0)。"],
      omissions: [OMIT(12)],
    }),
    variant("subsequence_automaton", G_AUTO, {
      title: "部分列オートマトン・異なる部分列の数 SubsequenceAutomaton", keywords: "subsequence automaton 部分列 次の出現 distinct subsequences 異なる部分列 数え上げ",
      fields: [TEXT("text", "text", 12), TEXT("pattern", "pattern", 8), numField("start", "start（照合の開始状態）", "0〜|text|"),
        strField("modulus", "modulus（distinct_subsequences）", "1 ≤ modulus < 2^64"), choiceField("include_empty", "空の部分列を数える", [["yes", "数える"], ["no", "数えない"]])],
      stageNote: "next[i][c] は位置 i 以降で最初の c の直後。pattern を貪欲に照合する",
      resultLabels: {match: "match", distinct_subsequences: "distinct_subsequences"},
      examples: [{name: "C++ の使用例（ababa と baa）", input: {text: "ababa", pattern: "baa", start: 0, modulus: "1000000007", include_empty: "yes"}},
        {name: "部分列でない", input: {text: "abc", pattern: "ca", start: 0, modulus: "1000000007", include_empty: "no"}},
        {name: "法 2^64 − 1", input: {text: "aaaa", pattern: "", start: 2, modulus: "18446744073709551615", include_empty: "no"}},
        {name: "法 0（invalid_argument）", input: {text: "ab", pattern: "a", start: 0, modulus: "0", include_empty: "yes"}}],
      points: ["256 列の表で、照合は O(|pattern|)、構築は O(256·n) です。match は使った位置を返し、部分列でなければ nullopt。", "distinct_subsequences は 2 倍から前回同じ文字の分を引く DP です（任意の正の 64 ビットの法）。法 0 は invalid_argument。", "start が範囲外なら out_of_range です。"],
      omissions: [OMIT(12), "図の表は text と pattern に出る byte の列だけを表示します。"],
    }),
    variant("eertree", G_PAL, {
      title: "回文木 Eertree", keywords: "eertree 回文木 palindromic tree 回文 suffix link 出現回数 distinct palindromes",
      fields: [TEXT("text", "text", 14)], stageNote: "最長の回文 suffix から link をたどり、前後を新しい文字で挟める回文を探す",
      resultLabels: {distinct_count: "異なる回文の数", palindromes: "回文", counts: "出現回数"},
      examples: [{name: "C++ の使用例（ababa）", input: {text: "ababa"}}, {name: "abacaba", input: {text: "abacaba"}}, {name: "同じ文字", input: {text: "aaaa"}}, {name: "空文字列", input: {text: ""}}],
      points: ["節点 0・1 は長さ −1・0 の根で、回文は節点 2 から（異なる回文の数は n 以下）。追加は償却 O(log σ)。", "occurrence_counts は「最長回文 suffix になった回数」を link の先へ足して求めます（非破壊で、追記後も再計算できる）。"],
      omissions: [OMIT(14)],
    }),
    variant("double_ended_eertree", G_PAL, {
      title: "両端回文木 DoubleEndedEertree", keywords: "double ended eertree 両端 回文木 deque push_front pop_back 回文 出現",
      fields: [linesField("operations", "操作（1 行に 1 つ）", "push_back c・push_front c・pop_back・pop_front（c は 1 バイトの文字）。12 個まで。")],
      stageNote: "各位置の「そこから始まる・そこで終わる最長の回文」を表面として記録し、取り出すときに戻す",
      resultLabels: {text: "文字列", distinct_count: "異なる回文の数", total_occurrences: "回文の出現の合計", longest_prefix: "最長回文接頭辞", longest_suffix: "最長回文接尾辞"},
      examples: [{name: "C++ の使用例（a・b・前に a・a・前を取る・前に b）", input: {operations: ["push_back a", "push_back b", "push_front a", "push_back a", "pop_front", "push_front b"]}},
        {name: "両端から回文を作る", input: {operations: ["push_back a", "push_front b", "push_back b", "push_front a", "push_back a"]}},
        {name: "全部取り出す", input: {operations: ["push_back a", "push_back a", "pop_back", "pop_front"]}},
        {name: "空から取り出す（out_of_range）", input: {operations: ["pop_back"]}}],
      points: ["両端への追加・削除がどれも償却 O(log σ)（direct link は byte ごとの持続的な表）。", "distinct_count は今の文字列の異なる回文の数、total_occurrences は回文の出現の合計です。", "空のときの pop は out_of_range です。過去の節点は clear まで残ります。"],
      omissions: ["図では操作を 12 個までにしています。"],
    }),
    variant("palindrome_partition", G_PAL, {
      title: "最小回文分割 palindrome_partition", keywords: "palindrome partition 回文分割 最小 dp series link 回文木",
      fields: [TEXT("text", "text", 14)], stageNote: "回文木の series link で、差が同じ回文をまとめて dp を更新する",
      resultLabels: {minimum: "最小の個数", intervals: "分割"},
      examples: [{name: "C++ の使用例（abacdc）", input: {text: "abacdc"}}, {name: "全体が回文", input: {text: "abacaba"}}, {name: "同じ文字", input: {text: "aaaaa"}}, {name: "空文字列", input: {text: ""}}],
      points: ["prefix_minimum[i] は先頭 i バイトの最小の回文の個数（prefix_minimum[0] = 0）で、intervals は 1 つの最小分割です。", "差 len − len[link] が同じ回文はまとめて扱えるので O(n log n) です。"],
      omissions: [OMIT(14)],
    }),
    variant("lyndon_factorization", G_WORD, {
      title: "Lyndon 分解 lyndon_factorization", keywords: "lyndon 分解 duval factorization 非増加 lyndon word",
      fields: [TEXT("text", "text", 16)], stageNote: "Duval：s[k] と s[j] を比べて Lyndon 語の繰り返しを延ばす",
      resultLabels: {factors: "分解"},
      examples: [{name: "C++ の使用例（banana）", input: {text: "banana"}}, {name: "繰り返し", input: {text: "abababa"}}, {name: "非増加", input: {text: "cba"}}, {name: "空文字列", input: {text: ""}}],
      points: ["文字列を非増加な Lyndon 語の列 w₁ ≥ w₂ ≥ … に分けます（一意）。O(n)、半開区間で返します。", "unsigned byte の順で比べます。空文字列は空の列です。"],
      omissions: [OMIT(16)],
    }),
    variant("minimum_rotation", G_WORD, {
      title: "最小巡回シフト minimum_rotation", keywords: "minimum rotation 最小巡回シフト lexicographically minimal rotation booth",
      fields: [TEXT("text", "text", 16)], stageNote: "2 つの候補 i・j を比べ、負けた方を k + 1 先へ飛ばす",
      resultLabels: {index: "開始位置", rotation: "最小のシフト"},
      examples: [{name: "C++ の使用例（baca）", input: {text: "baca"}}, {name: "同じ最小が複数", input: {text: "abab"}}, {name: "同じ文字", input: {text: "aaa"}}, {name: "空文字列", input: {text: ""}}],
      points: ["辞書順最小の巡回シフトの、最初の開始位置を O(n)・O(1) 領域で返します（空は 0）。", "unsigned byte の順で比べます。"],
      omissions: [OMIT(16)],
    }),
    variant("semi_local_lcs", G_WORD, {
      title: "Semi-local LCS SemiLocalLCS・PrefixSubstringLCS", keywords: "semi local lcs seaweed 海草 部分文字列 lcs prefix substring 最長共通部分列",
      fields: [TEXT("a", "a", 8), TEXT("b", "b", 8), numField("left", "b の l", ""), numField("right", "b の r", ""), numField("first_left", "a の l", ""), numField("first_right", "a の r", ""),
        numField("i", "i（a の位置）", "0〜|a|"), numField("j", "j（b の位置）", "0〜|b|")],
      stageNote: "格子の各セルで海草を交差させるか決め、出口の置換から 4 種類の LCS を数える",
      resultLabels: {string_substring: "LCS(a, b[l, r))", substring_string: "LCS(a[l, r), b)", prefix_suffix: "LCS(a[0, i), b[j, n))", suffix_prefix: "LCS(a[i, m), b[0, j))", prefix_substring: "LCS(a[0, i), b[l, r))"},
      examples: [{name: "C++ の使用例（abac と baca）", input: {a: "abac", b: "baca", left: 1, right: 4, first_left: 1, first_right: 4, i: 3, j: 1}},
        {name: "全体", input: {a: "abcab", b: "bacba", left: 0, right: 5, first_left: 0, first_right: 5, i: 5, j: 0}},
        {name: "空の区間", input: {a: "ab", b: "ba", left: 1, right: 1, first_left: 0, first_right: 0, i: 0, j: 2}},
        {name: "範囲外（out_of_range）", input: {a: "ab", b: "ba", left: 0, right: 3, first_left: 0, first_right: 2, i: 0, j: 0}}],
      points: ["構築は O(mn) 回のセル更新、各問い合わせは O(log)（C++ は Wavelet Matrix の数え上げ）。", "PrefixSubstringLCS は a の接頭辞ごとの下端を残す版で、(m + 1)·n のセルの予算（既定 4·10^6、超えると length_error）があります。", "区間や位置が範囲外なら out_of_range です。"],
      omissions: ["図では a・b を 8 バイトまでにし、数え上げは直接数えます（C++ と同じ値）。"],
    }),
  ];

  const byId = Object.fromEntries([...CORE_MODES, ...(SA && SI && SM ? VARIANT_MODES : [])].map(m => [m.id, m]));
  const order = ["z", "prefix", "kmp", "border_tree", "online_z", "wildcard_pattern_matching",
    "hash", "rolling_hash_2d", "dynamic_rolling_hash",
    "suffix", "lcp", "suffix_tree", "burrows_wheeler", "fm_index", "lempel_ziv", "multi_string_compare", "substring_period", "runs_enumeration",
    "trie", "aho_corasick", "suffix_automaton", "suffix_automaton_utilities", "generalized_suffix_automaton", "longest_common_substring", "subsequence_automaton",
    "manacher", "eertree", "double_ended_eertree", "palindrome_partition",
    "lyndon_factorization", "minimum_rotation", "semi_local_lcs"];
  const modes = order.map(id => byId[id]).filter(Boolean);
  Viewer.start({folder: "string_algorithm", category: "string_algorithm", categoryName: "文字列アルゴリズム", groupId: "strings", groupName: "文字列・構文解析", defaultMode: "z", modes});
})();
