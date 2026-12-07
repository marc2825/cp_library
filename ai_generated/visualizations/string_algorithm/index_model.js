// 文字列（string_algorithm）のうち、接尾辞配列・LCE を土台にする 9 件の教材用モデル
// （Suffix Tree・BWT と逆 BWT・FM-index・LZ77 分解・Runs の列挙・複数文字列の比較・区間の周期・Lyndon 分解・最小巡回シフト）。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ string_algorithm/*.hpp の C++ と同じ手順・同じ順序・同じ例外の
// 条件で動かす。接尾辞配列は（重複のない接尾辞の辞書順なので）一意に決まり、素朴な整列で C++ と同じものになる。
// LCE も同じ値を直接の比較で求める（C++ は LCP 配列の区間最小で O(1)）。
// automaton_model.js（StringAutomata）の helpers を使う。
//
//   StringIndexes.run(id, input) → {steps, answers, result, raw}（raw は C++ ドライバの出力と同じ書式）
(function (root) {
  "use strict";
  const A = typeof module !== "undefined" && module.exports ? require("./automaton_model.js") : root.StringAutomata;
  const {fail, thrown, range, recorder, strip, table, vars, text, lines, small, showByte, show, hex, join, textStrip, limited} = A.helpers;
  const S = String;

  // 整数列の接尾辞配列（空の接尾辞は含めない）と LCP 配列・LCE
  function suffixArray(values) {
    const n = values.length, sa = range(0, n);
    sa.sort((i, j) => {
      for (let k = 0; i + k < n && j + k < n; ++k) if (values[i + k] !== values[j + k]) return values[i + k] - values[j + k];
      return (n - i) - (n - j);
    });
    return sa;
  }
  function lcpArray(values, sa) {
    const n = values.length, out = Array(Math.max(0, n - 1)).fill(0);
    for (let r = 0; r + 1 < n; ++r) { let k = 0; while (sa[r] + k < n && sa[r + 1] + k < n && values[sa[r] + k] === values[sa[r + 1] + k]) ++k; out[r] = k; }
    return out;
  }
  function lceIndex(values) {
    const n = values.length, sa = suffixArray(values), rank = Array(n);
    sa.forEach((p, r) => { rank[p] = r; });
    const lce = (i, j) => {
      if (i === j) return n - i;
      if (i === n || j === n) return 0;
      let k = 0;
      while (i + k < n && j + k < n && values[i + k] === values[j + k]) ++k;
      return k;
    };
    return {n, sa, rank, lce};
  }
  const saTable = (title, values, sa, opts = {}) => table(title, ["順位", "開始", "接尾辞"], sa.map((p, r) => [S(r), S(p), show(values.slice(p))]), opts);

  // ---- Suffix Tree（suffix_tree.hpp）---------------------------------------------------------
  function suffixTree(input) {
    const t = text(input, "text", "text", 10), pattern = text(input, "pattern", "pattern", 6), n = t.length;
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    const nodes = [{parent: -1, depth: 0, begin: 0, end: 0, start: n, children: {}}];
    const sa = suffixArray(t), lcp = lcpArray(t, sa), stack = [0];
    emit("接尾辞配列と LCP", "辞書順に並べた接尾辞と、隣どうしの共通接頭辞の長さ（LCP）から、圧縮した接尾辞の木を作ります。番兵の文字は使いません。", {},
      [table("接尾辞配列", ["順位", "開始", "接尾辞", "前との LCP"], sa.map((p, r) => [S(r), S(p), show(t.slice(p)), r ? S(lcp[r - 1]) : "—"]), {empty: "text は空です。"})]);
    const nodeRows = () => nodes.map((x, v) => [S(v), S(x.parent), S(x.depth), x.parent < 0 ? "（根）" : show(t.slice(x.begin, x.end)), x.start >= 0 ? S(x.start) : ""]);
    for (let i = 0; i < n; ++i) {
      const common = i ? lcp[i - 1] : 0, before = nodes.length;
      while (nodes[stack[stack.length - 1]].depth > common) stack.pop();
      let parent = stack[stack.length - 1];
      if (nodes[parent].depth < common) {
        const previous = sa[i - 1], key = t[previous + nodes[parent].depth], old = nodes[parent].children[key], middle = nodes.length;
        nodes.push({parent, depth: common, begin: previous + nodes[parent].depth, end: previous + common, start: -1, children: {}});
        nodes[parent].children[key] = middle;
        nodes[middle].children[t[nodes[old].begin + common - nodes[parent].depth]] = old;
        nodes[old].begin += common - nodes[parent].depth;
        nodes[old].parent = middle;
        parent = middle;
        stack.push(middle);
      }
      if (n - sa[i] === common) nodes[parent].start = sa[i];
      else {
        const leaf = nodes.length, start = sa[i] + nodes[parent].depth;
        nodes.push({parent, depth: n - sa[i], begin: start, end: n, start: sa[i], children: {}});
        nodes[parent].children[t[start]] = leaf;
        stack.push(leaf);
      }
      emit(`接尾辞 ${sa[i]}（${show(t.slice(sa[i]))}）を入れる`, `前の接尾辞との LCP ${common} より深い節点をスタックから外し、その深さで辺を分けてから葉を付けます。`, {nodes: S(nodes.length)},
        [table("節点", ["節点", "親", "深さ", "辺のラベル", "接尾辞の開始"], nodeRows(), {hot: range(before, nodes.length)})]);
    }
    let node = 0, at = 0, ok = true;
    while (at < pattern.length && ok) {
      const next = nodes[node].children[pattern[at]];
      if (next === undefined) { ok = false; break; }
      node = next;
      for (let i = nodes[node].begin; i < nodes[node].end && at < pattern.length; ++i, ++at) if (t[i] !== pattern[at]) { ok = false; break; }
    }
    const occ = [];
    if (ok) { const st = [node]; while (st.length) { const v = st.pop(); if (nodes[v].start >= 0) occ.push(nodes[v].start); for (const c of Object.keys(nodes[v].children).map(Number)) st.push(nodes[v].children[c]); } occ.sort((a, b) => a - b); }
    emit(`pattern ${show(pattern)} を探す`, ok ? `根から辺のラベルをたどり、節点 ${node} の部分木に入る接尾辞の開始位置が出現位置です。` : "途中でラベルが合わないので、出現はありません。",
      {contains: S(ok)}, [strip("occurrences", occ.map(S), {empty: "出現はありません。"})]);
    return {steps, answers: {}, result: {nodes: S(nodes.length), contains: S(ok), occurrences: occ.length ? occ.join(" ") : "（なし）"},
      raw: `${nodes.length} | ${nodes.map(x => `${x.parent}:${x.depth}:${x.begin}:${x.end}:${x.start}`).join(" ")} | ${ok ? 1 : 0} | ${join(occ)}`};
  }

  // ---- BWT と逆 BWT（burrows_wheeler.hpp）--------------------------------------------------------
  const symbol = c => (c ? showByte(c - 1) : "$");
  function bwt(t) {
    const s = [...t.map(c => c + 1), 0], sa = suffixArray(s), last = Array(s.length);
    let primary = 0;
    sa.forEach((p, i) => { last[i] = s[p ? p - 1 : s.length - 1]; if (!p) primary = i; });
    return {s, sa, last, primary};
  }
  function burrowsWheeler(input) {
    const t = text(input, "text", "text", 12);
    const {steps, emit: raw} = recorder(), emit = limited(raw), b = bwt(t), n = b.last.length;
    emit("終端を足して接尾辞を並べる", "byte c を c + 1 にし、最後にどの byte より小さい終端 0（$）を足します。接尾辞配列の各行の直前の記号を並べたものが BWT、終端を含む行が primary です。",
      {primary: S(b.primary)}, [table("接尾辞（巡回）", ["行", "開始", "接尾辞", "直前の記号 last"], b.sa.map((p, i) => [S(i), S(p), b.s.slice(p).map(symbol).join(""), symbol(b.last[i])]), {hot: [b.primary]})]);
    const count = Array(257).fill(0), start = Array(257).fill(0), rank = Array(n);
    b.last.forEach((c, i) => { rank[i] = count[c]++; });
    for (let c = 1; c <= 256; ++c) start[c] = start[c - 1] + count[c - 1];
    const out = Array(n - 1), rows = [];
    let row = b.primary;
    for (let i = n - 1; i-- > 0;) {
      row = start[b.last[row]] + rank[row];
      if (!b.last[row]) thrown("invalid_argument", "LF の巡回が短すぎます（BWT LF mapping has a short cycle）");
      out[i] = b.last[row] - 1;
      rows.push([S(i), S(row), symbol(b.last[row])]);
    }
    row = start[b.last[row]] + rank[row];
    if (row !== b.primary) thrown("invalid_argument", "LF の巡回が primary に戻りません（invalid BWT LF cycle）");
    emit("逆 BWT（LF 写像）", "row = start[last[row]] + rank[row]（同じ記号の中での順位）で 1 つ前の記号の行へ移り、後ろから文字を復元します。最後に primary へ戻れば正しい BWT です。",
      {restored: show(out)}, [table("LF でたどる", ["復元する位置", "行", "記号"], rows, {empty: "text は空です。"}), vars("復元", [["text", show(out)]])]);
    return {steps, answers: {}, result: {last: b.last.map(symbol).join(""), primary: S(b.primary), inverse: show(out)},
      raw: `${b.last.join(" ")} | ${b.primary} | ${out.length ? hex(out) : "-"}`};
  }

  // ---- FM-index（fm_index.hpp）-------------------------------------------------------------
  function fmIndex(input) {
    const t = text(input, "text", "text", 12), pattern = text(input, "pattern", "pattern", 6), rate = small(input, "sample_rate", "sample_rate", -9, 64, 32);
    if (rate <= 0) thrown("invalid_argument", `sample_rate = ${rate} が正ではありません（FM sample rate must be positive）`);
    const {steps, emit: raw} = recorder(), emit = limited(raw), b = bwt(t), last = b.last, size = t.length;
    const cumulative = Array(257).fill(0), count = Array(257).fill(0);
    for (const c of last) ++count[c];
    for (let c = 1; c <= 256; ++c) cumulative[c] = cumulative[c - 1] + count[c - 1];
    const rank = (c, row) => { let k = 0; for (let i = 0; i < row; ++i) if (last[i] === c) ++k; return k; };
    const lf = row => cumulative[last[row]] + rank(last[row], row);
    const marked = Array(size + 1).fill(false), selected = [];
    let row = b.primary, position = 0;
    for (let i = 0; i <= size; ++i) {
      if (position % rate === 0) { marked[row] = true; selected.push([row, position]); }
      row = lf(row);
      position = position ? position - 1 : size;
    }
    selected.sort((a, b2) => a[0] - b2[0]);
    const sampleOf = new Map(selected);
    emit("BWT と位置の標本", `BWT の各記号の順位（rank）と、記号ごとの開始 C を持ちます。text の位置が sample_rate = ${rate} の倍数の行だけ位置を記録します（終端の行は位置 0）。`, {},
      [table("行", ["行", "last", "標本の位置"], last.map((c, i) => [S(i), symbol(c), marked[i] ? S(sampleOf.get(i)) : ""]))]);
    let l = 0, r = size + 1;
    const rows = [["（開始）", "", S(l), S(r)]];
    for (let i = pattern.length; i-- > 0 && l < r;) {
      const c = pattern[i] + 1;
      l = cumulative[c] + rank(c, l);
      r = cumulative[c] + rank(c, r);
      rows.push([S(i), showByte(pattern[i]), S(l), S(r)]);
    }
    emit(`pattern ${show(pattern)} の区間（後ろから）`, "pattern を後ろから 1 文字ずつ読み、[l, r) を C[c] + rank(c, l)・C[c] + rank(c, r) に縮めます。r − l が出現回数です。",
      {count: S(r - l)}, [table("後ろからの探索", ["位置", "byte", "l", "r"], rows)]);
    const locate = [], lrows = [];
    for (let w = l; w < r; ++w) {
      let x = w, steps2 = 0;
      while (!marked[x]) { x = lf(x); ++steps2; }
      const p = (sampleOf.get(x) + steps2) % (size + 1);
      locate.push(p);
      lrows.push([S(w), S(steps2), S(sampleOf.get(x)), S(p)]);
    }
    locate.sort((a, b2) => a - b2);
    emit("位置を求める（locate）", "標本のある行に着くまで LF で前へ進み、進んだ回数を標本の位置に足します（mod n + 1）。", {locate: join(locate)},
      [table("locate", ["行", "LF の回数", "標本", "位置"], lrows, {empty: "出現はありません。"})]);
    return {steps, answers: {}, result: {interval: `[${l}, ${r})`, count: S(r - l), locate: locate.length ? locate.join(" ") : "（なし）"}, raw: `${l} ${r} | ${r - l} | ${join(locate)}`};
  }

  // ---- LZ77 分解（lempel_ziv.hpp）--------------------------------------------------------------
  function lempelZiv(input) {
    const t = text(input, "text", "text", 16);
    const {steps, emit: raw} = recorder(), emit = limited(raw), index = lceIndex(t), previous = [], out = [];
    emit("接尾辞配列", "位置 i から始まる最長の「前に始まる一致」（自分自身との重なりも可）は、接尾辞配列の順位で i の前後にある、すでに通った位置のどちらかです。", {},
      [saTable("接尾辞配列", t, index.sa, {empty: "text は空です。"})]);
    for (let i = 0; i < index.n;) {
      let lo = 0, hi = previous.length;
      while (lo < hi) { const mid = (lo + hi) >> 1; if (previous[mid] < index.rank[i]) lo = mid + 1; else hi = mid; }
      let source = -1, length = 0;
      const consider = rank => { const p = index.sa[rank], k = index.lce(p, i); if (k > length || (k === length && k && p < source)) { source = p; length = k; } };
      const cands = [];
      if (lo < previous.length) { consider(previous[lo]); cands.push(index.sa[previous[lo]]); }
      if (lo > 0) { consider(previous[lo - 1]); cands.push(index.sa[previous[lo - 1]]); }
      out.push(length ? {source, length} : {source: -1, length: 1, literal: t[i]});
      const end = i + Math.max(1, length), begin = i;
      while (i < end) { const r = index.rank[i++]; let a = 0, b = previous.length; while (a < b) { const m = (a + b) >> 1; if (previous[m] < r) a = m + 1; else b = m; } previous.splice(a, 0, r); }
      emit(`位置 ${begin} の因子`, length ? `順位で隣の候補（開始 ${cands.join("・")}）のうち、一致の長い方（同じなら開始の小さい方）を使い、(${source}, ${length}) とします。` : `前に始まる一致が無いので、リテラル ${showByte(t[begin])} です。`,
        {factors: S(out.length)}, [textStrip("text", t, {hot: range(begin, end)}), table("因子", ["#", "開始", "参照元", "長さ", "内容"], out.map((f, k) => [S(k), "", f.source < 0 ? "リテラル" : S(f.source), S(f.length), f.source < 0 ? showByte(f.literal) : ""]),
          {hot: [out.length - 1]})]);
    }
    // 復元（restore_lz77）で元に戻ることを示す
    const back = [];
    for (const f of out) { if (f.source < 0) back.push(f.literal); else for (let k = 0; k < f.length; ++k) back.push(back[f.source + k]); }
    emit("因子から復元する", "リテラルはそのまま、参照は参照元から 1 文字ずつ写します（重なっていても前から写せば正しく戻ります）。", {restored: show(back)}, [vars("復元", [["text", show(back)], ["因子の数", S(out.length)]])]);
    return {steps, answers: {}, result: {factors: out.length ? out.map(f => (f.source < 0 ? showByte(f.literal) : `(${f.source}, ${f.length})`)).join(" ") : "（なし）", count: S(out.length)},
      raw: join(out.map(f => (f.source < 0 ? `-1:1:${f.literal}` : `${f.source}:${f.length}`)))};
  }

  // ---- Runs の列挙（runs_enumeration.hpp）-------------------------------------------------------
  function runsEnumeration(input) {
    const t = text(input, "text", "text", 16), n = t.length;
    const {steps, emit: raw} = recorder(), emit = limited(raw), forward = lceIndex(t), backward = lceIndex([...t].reverse()), found = [];
    for (let order = 0; order < 2; ++order) {
      const ordered = order ? t.map(x => 255 - x) : [...t], sa = suffixArray(ordered), rank = Array(n), stack = [], rows = [];
      sa.forEach((p, r) => { rank[p] = r; });
      for (let i = n; i-- > 0;) {
        while (stack.length && rank[stack[stack.length - 1]] > rank[i]) stack.pop();
        const j = stack.length ? stack[stack.length - 1] : n;
        stack.push(i);
        if (j === n) continue;
        const period = j - i, left = backward.lce(n - i, n - j), right = forward.lce(i, j);
        const ok = left + right >= period;
        if (ok) found.push([period, i - left, j + right]);
        rows.push([S(i), S(j), S(period), S(left), S(right), ok ? `run [${i - left}, ${j + right})` : ""]);
      }
      emit(order ? "逆の順（255 − byte）の Lyndon 根" : "byte の順の Lyndon 根", "位置 i から見て、順位が i より小さい次の位置 j を単調スタックで求めます（[i, j) は Lyndon 語）。周期 j − i を左右に LCE で延ばし、長さが周期の 2 倍以上なら run です。",
        {runs: S(found.length)}, [table("候補", ["i", "j", "周期", "左へ", "右へ", ""], rows, {empty: "候補はありません。"})]);
    }
    found.sort((a, b) => a[0] - b[0] || a[1] - b[1] || a[2] - b[2]);
    const runs = found.filter((x, k) => !k || x.some((v, m) => v !== found[k - 1][m]));
    emit("重複を除いて並べる", "2 通りの順で同じ run が見つかることがあるので、(周期, 左, 右) で並べて重複を除きます。", {runs: S(runs.length)},
      [table("runs", ["周期", "区間", "内容"], runs.map(([p, l, r]) => [S(p), `[${l}, ${r})`, show(t.slice(l, r))]), {empty: "run はありません。"})]);
    return {steps, answers: {}, result: {runs: runs.length ? runs.map(([p, l, r]) => `[${l}, ${r}) 周期 ${p}`).join(" | ") : "（なし）"}, raw: join(runs.map(([p, l, r]) => `${p}:${l}:${r}`))};
  }

  // ---- 複数文字列の比較（multi_string_compare.hpp）--------------------------------------------------
  function multiStringCompare(input) {
    const strings = lines(input, "strings", "文字列", 4, 8);
    const rawQueries = input.queries === undefined ? [] : input.queries;
    if (!Array.isArray(rawQueries) || rawQueries.length > 6) fail("問い合わせは 1 行に 1 つ、6 個までにしてください。");
    const queries = rawQueries.map((q, i) => {
      const parts = (Array.isArray(q) ? q : String(q).trim().split(/\s+/)).map(String);
      if (parts.length !== 6 || parts.some(x => !/^-?\d+$/.test(x))) fail(`${i + 1} 行目：問い合わせは「a l r b x y」の 6 つの整数です。`);
      return parts.map(Number);
    });
    const {steps, emit: raw} = recorder(), emit = limited(raw), values = [], offsets = [];
    strings.forEach((s, i) => { offsets.push(values.length); values.push(...s, 256 + i); });
    const index = lceIndex(values);
    const sym = v => (v >= 256 ? `#${v - 256}` : showByte(v));
    emit("区切り記号でつないで接尾辞配列を作る", "文字列 i の後に、どの byte とも違い互いにも違う記号 #i（256 + i）を置き、1 本の列の接尾辞配列と LCE を作ります。区切りが違うので、LCE が文字列の境界を越えることはありません。", {},
      [table("文字列", ["ID", "内容", "開始"], strings.map((s, i) => [S(i), show(s), S(offsets[i])]), {empty: "文字列がありません。"}),
        table("接尾辞配列", ["順位", "開始", "接尾辞"], index.sa.map((p, r) => [S(r), S(p), values.slice(p).map(sym).join("")]))]);
    const check = (id, l, r) => {
      if (id < 0 || id >= strings.length) thrown("out_of_range", `文字列 ID ${id} がありません（string ID）`);
      if (l < 0 || r < l || r > strings[id].length) thrown("out_of_range", `区間 [${l}, ${r}) が文字列 ${id} の外です（string interval is outside [0,size]）`);
    };
    const outs = [], rows = [];
    for (const [a, l, r, b, x, y] of queries) {
      check(a, l, r); check(b, x, y);
      const lcp = Math.min(r - l, y - x, index.lce(offsets[a] + l, offsets[b] + x));
      const cmp = lcp === Math.min(r - l, y - x) ? (r - l > y - x) - (r - l < y - x) : index.rank[offsets[a] + l] < index.rank[offsets[b] + x] ? -1 : 1;
      outs.push(`${lcp} ${cmp}`);
      rows.push([`${a}[${l}, ${r})`, show(strings[a].slice(l, r)), `${b}[${x}, ${y})`, show(strings[b].slice(x, y)), S(lcp), S(cmp)]);
    }
    emit("問い合わせ", "lcp は 2 つの区間の長さと、開始位置どうしの LCE の最小値です。比較は、片方が他方の接頭辞なら長さで、そうでなければ開始位置の接尾辞の順位で決めます（−1・0・1）。", {},
      [table("比較", ["区間 1", "内容", "区間 2", "内容", "lcp", "compare"], rows, {empty: "問い合わせがありません。"})]);
    return {steps, answers: {}, result: {answers: outs.length ? outs.join(" | ") : "（なし）"}, raw: outs.length ? outs.join(" | ") : "-"};
  }

  // ---- 区間の周期（substring_period.hpp）---------------------------------------------------------
  function substringPeriod(input) {
    const t = text(input, "text", "text", 16), n = t.length;
    const l = small(input, "left", "l", -1, 99, 0), r = small(input, "right", "r", -1, 99, n), period = small(input, "period", "period", -9, 99, 1);
    const {steps, emit: raw} = recorder(), emit = limited(raw), index = lceIndex(t);
    const inRange = () => { if (l < 0 || r < l || r > n) thrown("out_of_range", `区間 [${l}, ${r}) が [0, ${n}] の外です（string interval is outside [0,size]）`); };
    const isPeriod = p => { inRange(); if (p <= 0 || p > r - l) thrown("invalid_argument", `周期 ${p} が [1, ${r - l}] の外です（period must be in [1,length]）`); return index.lce(l, l + p) >= r - l - p; };
    emit("区間", "周期 p の判定は LCE(l, l + p) ≥ 長さ − p です（区間をずらして重ねたとき一致する）。", {}, [textStrip("text", t, {hot: l >= 0 && r <= n ? range(l, r) : []})]);
    const ok = isPeriod(period);
    emit(`p = ${period} は周期か`, `LCE(${l}, ${l + period}) = ${index.lce(l, l + period)} と、長さ − p = ${r - l - period} を比べます。`, {is_period: S(ok)}, [vars("判定", [["is_period", S(ok)]])]);
    const spf = Array(n + 1).fill(0);
    for (let p = 2; p <= n; ++p) if (!spf[p]) { spf[p] = p; for (let q = p * p; q <= n; q += p) if (!spf[q]) spf[q] = p; }
    let answer = r - l, remaining = answer;
    const rows = [];
    while (remaining > 1) {
      const p = spf[remaining];
      while (remaining % p === 0) remaining /= p;
      while (answer % p === 0 && isPeriod(answer / p)) { rows.push([S(p), S(answer / p), "周期 → 割る"]); answer /= p; }
      rows.push([S(p), S(answer), "これ以上は割れない"]);
    }
    const count = answer ? (r - l) / answer : 0;
    emit("最小の反復周期", "長さの素因数 p ごとに、answer / p が周期である限り割ります。反復周期は長さを割り切る周期です（区間 = 周期の部分の繰り返し）。",
      {minimum_repetition_period: S(answer), repetition_count: S(count)}, [table("素因数で割る", ["p", "answer", ""], rows, {empty: "長さが 1 以下です。"}),
        vars("答え", [["minimum_repetition_period", S(answer)], ["repetition_count", S(count)]])]);
    return {steps, answers: {}, result: {is_period: S(ok), minimum_repetition_period: S(answer), repetition_count: S(count)}, raw: `${ok ? 1 : 0} | ${answer} | ${count}`};
  }

  // ---- Lyndon 分解（lyndon_factorization.hpp）----------------------------------------------------
  function lyndon(input) {
    const t = text(input, "text", "text", 16), n = t.length;
    const {steps, emit: raw} = recorder(), emit = limited(raw), out = [];
    emit("Duval のアルゴリズム", "i から始まる、Lyndon 語の繰り返し（とその接頭辞）を j で延ばします。s[k] < s[j] なら k を i に戻し、s[k] = s[j] なら k を進め、s[k] > s[j] で止まります。", {}, [textStrip("text", t)]);
    for (let i = 0; i < n;) {
      let j = i + 1, k = i;
      while (j < n && t[k] <= t[j]) { if (t[k] < t[j]) k = i; else ++k; ++j; }
      const length = j - k, before = out.length;
      while (i <= k) { out.push([i, i + length]); i += length; }
      emit(`長さ ${length} の Lyndon 語を取り出す`, `j = ${j}、k = ${k} で止まったので、長さ j − k = ${length} の語を i ≤ k の間取り出します。`, {factors: S(out.length)},
        [textStrip("text", t, {hot: range(out[before][0], out[out.length - 1][1])}), table("分解", ["区間", "語"], out.map(([a, b]) => [`[${a}, ${b})`, show(t.slice(a, b))]), {hot: range(before, out.length)})]);
    }
    return {steps, answers: {}, result: {factors: out.length ? out.map(([a, b]) => show(t.slice(a, b))).join(" | ") : "（なし）"}, raw: join(out.map(([a, b]) => `${a}:${b}`))};
  }

  // ---- 最小巡回シフト（minimum_rotation.hpp）------------------------------------------------------
  function minimumRotation(input) {
    const t = text(input, "text", "text", 16), n = t.length;
    const {steps, emit: raw} = recorder(), emit = limited(raw), rows = [];
    emit("2 つの候補 i・j を比べる", "候補 i と j から k 文字目どうしを比べ、大きい方の候補を k + 1 だけ先へ飛ばします（その間の開始位置はどれも負けるので）。", {}, [textStrip("text", t)]);
    let answer = 0;
    if (n) {
      let i = 0, j = 1, k = 0;
      while (i < n && j < n && k < n) {
        const a = t[(i + k) % n], b = t[(j + k) % n];
        if (a === b) { ++k; continue; }
        const was = [i, j, k];
        if (a > b) { i += k + 1; if (i <= j) i = j + 1; } else { j += k + 1; if (j <= i) j = i + 1; }
        k = 0;
        rows.push([S(was[0]), S(was[1]), S(was[2]), `${showByte(a)} ${a > b ? ">" : "<"} ${showByte(b)}`, S(i), S(j)]);
      }
      answer = Math.min(i, j);
    }
    const rotated = n ? [...t.slice(answer), ...t.slice(0, answer)] : [];
    emit(`答え：位置 ${answer}`, "最後に残った小さい方の候補が、最小の巡回シフトの最初の開始位置です（空文字列は 0）。", {answer: S(answer)},
      [table("比較", ["i", "j", "k", "比較", "次の i", "次の j"], rows, {empty: "比べる必要がありませんでした。"}), vars("答え", [["minimum_rotation", S(answer)], ["シフト", show(rotated)]])]);
    return {steps, answers: {}, result: {index: S(answer), rotation: show(rotated)}, raw: S(answer)};
  }

  const MODES = {suffix_tree: suffixTree, burrows_wheeler: burrowsWheeler, fm_index: fmIndex, lempel_ziv: lempelZiv, runs_enumeration: runsEnumeration,
    multi_string_compare: multiStringCompare, substring_period: substringPeriod, lyndon_factorization: lyndon, minimum_rotation: minimumRotation};
  const api = {
    MODES: Object.keys(MODES),
    run(id, input) {
      if (!MODES[id]) throw new Error(`unknown mode ${id}`);
      return MODES[id](input || {});
    },
    helpers: {suffixArray, lcpArray, lceIndex},
  };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.StringIndexes = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
