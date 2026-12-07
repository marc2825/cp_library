// 文字列（string_algorithm）のうち、照合・ハッシュ・border を扱う 6 件の教材用モデル
// （ワイルドカード照合・二次元ローリングハッシュ・動的ローリングハッシュ・Border Tree・Online Z・Semi-local LCS）。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ string_algorithm/*.hpp の C++ と同じ値・同じ例外の条件で動かす。
// ワイルドカード照合は C++ の 3 本の畳み込み Σ a·b·(a − b)² と同じ値を、位置ごとの和で直接求める。
// 動的ローリングハッシュは ImplicitTreap の集約と同じ多項式ハッシュを、列から直接求める（乱数の木の形は値に影響しない）。
// automaton_model.js（StringAutomata）の helpers を使う。
//
//   StringMatching.run(id, input) → {steps, answers, result, raw}（raw は C++ ドライバの出力と同じ書式）
(function (root) {
  "use strict";
  const A = typeof module !== "undefined" && module.exports ? require("./automaton_model.js") : root.StringAutomata;
  const {fail, thrown, range, recorder, strip, table, grid, vars, bytesOf, text, lines, small, integer, showByte, show, hex, join, textStrip, limited} = A.helpers;
  const S = String, MOD = [1000000007n, 1000000009n], DEFAULT_BASE = 911382323n, DEFAULT_COLUMN_BASE = 972663749n;
  const interval = (size, l, r, what = "string interval is outside [0,size]") => {
    if (l < 0 || r < l || r > size) thrown("out_of_range", `区間 [${l}, ${r}) が [0, ${size}] の外です（${what}）`);
  };
  const point = (size, p) => {
    if (p < 0 || p > size) thrown("out_of_range", `位置 ${p} が [0, ${size}] の外です（string interval is outside [0,size]）`);
  };

  // ---- ワイルドカード照合（wildcard_pattern_matching.hpp）--------------------------------------------
  function wildcard(input) {
    const t = text(input, "text", "text", 16), pattern = text(input, "pattern", "pattern", 8), w = bytesOf(input.wildcard === undefined ? "?" : input.wildcard, "wildcard", 1);
    if (w.length !== 1) fail("wildcard は 1 バイト（ASCII の 1 文字）にしてください。");
    const {steps, emit: raw} = recorder(), emit = limited(raw), n = t.length, m = pattern.length, wc = w[0];
    const value = c => (c === wc ? 0 : c + 1);
    emit("値に直す", `wildcard（${showByte(wc)}）は 0、ほかの byte c は c + 1 にします。位置 i で Σ a·b·(a − b)² = 0 となるのは、各桁で a = 0・b = 0・a = b のどれかが成り立つときです（どちらの入力の wildcard も任意の 1 byte に一致）。`, {},
      [strip("text の値", t.map(c => S(value(c))), {labels: t.map(showByte), empty: "text は空です。"}), strip("pattern の値", pattern.map(c => S(value(c))), {labels: pattern.map(showByte), empty: "pattern は空です。"})]);
    let positions;
    if (!m) positions = range(0, n + 1);
    else if (n < m) positions = [];
    else {
      positions = [];
      const rows = [];
      for (let i = 0; i + m <= n; ++i) {
        let sum = 0;
        for (let j = 0; j < m; ++j) { const a = value(t[i + j]), b = value(pattern[j]); sum += a * b * (a - b) * (a - b); }
        if (!sum) positions.push(i);
        rows.push([S(i), show(t.slice(i, i + m)), S(sum), sum ? "" : "一致"]);
      }
      emit("位置ごとの和", "C++ は Σ a³b − 2Σ a²b² + Σ ab³ を 3 本の整数の畳み込みで一度に求めます（同じ値）。", {matches: S(positions.length)}, [table("位置", ["i", "text の部分", "Σ a·b·(a − b)²", ""], rows)]);
    }
    emit("一致する位置", !m ? "空の pattern は 0〜n のすべての位置に一致します。" : n < m ? "pattern が text より長いので、一致はありません。" : "和が 0 の位置です。", {}, [strip("positions", positions.map(S), {empty: "一致はありません。"})]);
    return {steps, answers: {}, result: {positions: positions.length ? positions.join(" ") : "（なし）"}, raw: join(positions)};
  }

  // ---- 二次元ローリングハッシュ（rolling_hash_2d.hpp）------------------------------------------------
  function base(input, key, name, def) { return integer(input, key, name, 0, 4294967295n, def); }
  function rollingHash2D(input) {
    const rowsA = lines(input, "grid", "grid", 4, 6), rowsB = lines(input, "other", "other", 4, 6);
    const rb = base(input, "row_base", "row_base", DEFAULT_BASE), cb = base(input, "column_base", "column_base", DEFAULT_COLUMN_BASE);
    const q = ["top", "bottom", "left", "right"].map(k => small(input, k, k, -1, 9, 0)), p = ["other_top", "other_bottom", "other_left", "other_right"].map(k => small(input, k, k, -1, 9, 0));
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    const build = (rows, label) => {
      if (rb < 257n || rb >= MOD[0] || cb < 257n || cb >= MOD[0]) thrown("invalid_argument", "基数が [257, 1000000007) の外です（2D hash bases must be in [257,1000000007)）");
      const h = rows.length, w = h ? rows[0].length : 0;
      if (rows.some(r => r.length !== w)) thrown("invalid_argument", `${label} の行の長さがそろっていません（2D hash rows must have equal length）`);
      const prefix = Array.from({length: h + 1}, () => Array.from({length: w + 1}, () => [0n, 0n]));
      const rowPower = [[1n, 1n]], colPower = [[1n, 1n]];
      for (let i = 0; i < h; ++i) rowPower.push(MOD.map((m, k) => rowPower[i][k] * rb % m));
      for (let j = 0; j < w; ++j) colPower.push(MOD.map((m, k) => colPower[j][k] * cb % m));
      for (let i = 0; i < h; ++i) for (let j = 0; j < w; ++j) prefix[i + 1][j + 1] = MOD.map((m, k) =>
        (prefix[i][j + 1][k] * rb % m + prefix[i + 1][j][k] * cb % m + m - prefix[i][j][k] * rb % m * cb % m + BigInt(rows[i][j]) + 1n) % m);
      return {h, w, prefix, rowPower, colPower, rows};
    };
    const get = (g, [top, bottom, left, right]) => {
      interval(g.h, top, bottom); interval(g.w, left, right);
      if (top === bottom || left === right) return [0n, 0n];
      return MOD.map((m, k) => {
        const row = g.rowPower[bottom - top][k], col = g.colPower[right - left][k];
        const up = g.prefix[top][right][k] * row % m, before = g.prefix[bottom][left][k] * col % m, both = g.prefix[top][left][k] * row % m * col % m;
        return (g.prefix[bottom][right][k] + 2n * m - up - before + both) % m;
      });
    };
    const a = build(rowsA, "grid"), b = build(rowsB, "other");
    const showGrid = g => g.rows.map(r => r.map(showByte));
    emit("二次元の接頭辞ハッシュ", "H[i+1][j+1] = H[i][j+1]·row_base + H[i+1][j]·column_base − H[i][j]·row_base·column_base + (byte + 1)（法 10^9+7 と 10^9+9 の 2 つ）。左上からの長方形のハッシュです。", {},
      [grid("grid", showGrid(a), {empty: "grid は空です。"}), grid("H（法 10^9+7）", a.prefix.map(r => r.map(x => S(x[0]))))]);
    const ha = get(a, q), hb = get(b, p);
    const equal = q[1] - q[0] === p[1] - p[0] && q[3] - q[2] === p[3] - p[2] && ha[0] === hb[0] && ha[1] === hb[1];
    emit("長方形のハッシュを比べる", "H[bottom][right] − H[top][right]·row^(高さ) − H[bottom][left]·col^(幅) + H[top][left]·row^(高さ)·col^(幅) で、位置によらない長方形のハッシュになります。形が同じでハッシュが一致すれば等しいとみなします（衝突はあり得ます）。",
      {equal: S(equal)}, [grid("other", showGrid(b), {empty: "other は空です。"}),
        vars("比較", [["grid の長方形", `[${q[0]}, ${q[1]}) × [${q[2]}, ${q[3]})`], ["ハッシュ", `${ha[0]} ${ha[1]}`], ["other の長方形", `[${p[0]}, ${p[1]}) × [${p[2]}, ${p[3]})`], ["ハッシュ", `${hb[0]} ${hb[1]}`], ["equal", S(equal)]])]);
    return {steps, answers: {}, result: {hash: `${ha[0]} ${ha[1]}`, other_hash: `${hb[0]} ${hb[1]}`, equal: S(equal)}, raw: `${ha[0]} ${ha[1]} | ${hb[0]} ${hb[1]} | ${equal ? 1 : 0}`};
  }

  // ---- 動的ローリングハッシュ（dynamic_rolling_hash.hpp）-------------------------------------------------
  function dynamicRollingHash(input) {
    const s = text(input, "text", "text", 10), b = base(input, "base", "base", DEFAULT_BASE);
    const rawOps = input.operations === undefined ? [] : input.operations;
    if (!Array.isArray(rawOps) || rawOps.length > 10) fail("操作は 1 行に 1 つ、10 個までにしてください。");
    const ARGS = {insert: 2, erase: 1, set: 2, reverse: 2, get: 2, equal: 4, lcp: 4};
    const ops = rawOps.map((line, i) => {
      const parts = (Array.isArray(line) ? line : String(line).trim().split(/\s+/)).map(String), op = parts[0];
      if (!(op in ARGS)) fail(`${i + 1} 行目：操作は insert p c・erase p・set p c・reverse l r・get l r・equal l r a b・lcp l r a b です。`);
      if (parts.length !== ARGS[op] + 1) fail(`${i + 1} 行目：${op} の引数の数が違います。`);
      const args = parts.slice(1).map((x, k) => {
        if ((op === "insert" || op === "set") && k === 1) { const c = bytesOf(x, "文字", 1); if (c.length !== 1) fail(`${i + 1} 行目：文字は 1 バイトにしてください。`); return c[0]; }
        if (!/^-?\d+$/.test(x)) fail(`${i + 1} 行目：位置は整数にしてください。`);
        return Number(x);
      });
      return {op, args};
    });
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    if (b < 257n || b >= MOD[0]) thrown("invalid_argument", "基数が [257, 1000000007) の外です（rolling hash base must be in [257,1000000007)）");
    const seq = [...s];
    const hash = (l, r) => { const h = [0n, 0n]; for (let i = l; i < r; ++i) for (let k = 0; k < 2; ++k) h[k] = (h[k] * b + BigInt(seq[i]) + 1n) % MOD[k]; return h; };
    const get = (l, r) => { interval(seq.length, l, r); return hash(l, r); };
    const same = (x, y) => x[0] === y[0] && x[1] === y[1];
    emit("列のハッシュ", "各要素は (byte + 1, base) の組で、木の集約は (h₁·base^(長さ₂) + h₂, base^(長さ₁+長さ₂)) です。区間の集約が区間のハッシュになり、挿入・削除・反転のあとも O(log n) で求まります（C++ は ImplicitTreap）。", {},
      [textStrip("列", seq)]);
    const outs = [], rows = [];
    for (const {op, args} of ops) {
      let out = "";
      if (op === "insert") { point(seq.length, args[0]); seq.splice(args[0], 0, args[1]); out = "ok"; }
      else if (op === "erase") { point(seq.length, args[0]); if (args[0] === seq.length) thrown("out_of_range", `位置 ${args[0]} に要素がありません（dynamic hash point index）`); seq.splice(args[0], 1); out = "ok"; }
      else if (op === "set") { point(seq.length, args[0]); if (args[0] === seq.length) thrown("out_of_range", `位置 ${args[0]} に要素がありません（dynamic hash point index）`); seq[args[0]] = args[1]; out = "ok"; }
      else if (op === "reverse") { interval(seq.length, args[0], args[1]); const part = seq.slice(args[0], args[1]).reverse(); seq.splice(args[0], part.length, ...part); out = "ok"; }
      else if (op === "get") { const h = get(args[0], args[1]); out = `${h[0]} ${h[1]}`; }
      else {
        const [l, r, x, y] = args;
        interval(seq.length, l, r); interval(seq.length, x, y);
        if (op === "equal") out = S(r - l === y - x && same(get(l, r), get(x, y)) ? 1 : 0);
        else {
          let low = 0, high = Math.min(r - l, y - x);
          while (low < high) { const mid = low + Math.floor((high - low) / 2) + 1; if (same(get(l, l + mid), get(x, x + mid))) low = mid; else high = mid - 1; }
          out = S(low);
        }
      }
      outs.push(out);
      rows.push([`${op} ${args.map((v, k) => ((op === "insert" || op === "set") && k === 1 ? showByte(v) : v)).join(" ")}`, show(seq), out]);
      emit(`${op} ${args.map((v, k) => ((op === "insert" || op === "set") && k === 1 ? showByte(v) : v)).join(" ")}`,
        {insert: "位置に 1 要素を挿入します。", erase: "位置の要素を削除します。", set: "位置の要素を置き換えます。", reverse: "区間を反転します（木は順・逆の両方の集約を持つ）。", get: "区間のハッシュ（2 つの法）を返します。",
          equal: "長さが同じで区間のハッシュが一致すれば等しいとみなします（衝突はあり得ます）。", lcp: "長さで二分探索し、接頭辞のハッシュが一致する最長の長さを返します。"}[op],
        {length: S(seq.length)}, [textStrip("列", seq), table("操作", ["操作", "列", "結果"], rows, {hot: [rows.length - 1]})]);
    }
    return {steps, answers: {}, result: {text: show(seq), answers: outs.length ? outs.join(" | ") : "（なし）"}, raw: `${outs.length ? outs.join(" | ") : "-"} || ${seq.length ? hex(seq) : "-"}`};
  }

  // ---- Border Tree・周期（border_tree.hpp）--------------------------------------------------------
  function borderTree(input) {
    const t = text(input, "text", "text", 14), n = t.length;
    const prefix = small(input, "prefix", "prefix", -1, 99, n), border = small(input, "border", "border", -1, 99, 0);
    const includeSelf = String(input.include_self || "no") === "yes", includeEmpty = String(input.include_empty || "no") === "yes";
    const {steps, emit: raw} = recorder(), emit = limited(raw), parent = [0];
    for (let i = 0; i < n; ++i) {
      let k = parent[i];
      if (i) { while (k && t[k] !== t[i]) k = parent[k]; if (t[k] === t[i]) ++k; }
      parent.push(k);
      emit(`接頭辞 ${i + 1} の親`, "頂点 k は長さ k の接頭辞、親は最長の真の border です（prefix function と同じ遷移）。", {parent: S(k)},
        [textStrip("text", t, {hot: [i]}), strip("親（最長の真の border）", parent.map(S), {labels: parent.map((_, v) => S(v)), hot: [i + 1]})]);
    }
    point(n, prefix);
    const borders = [];
    for (let v = includeSelf ? prefix : parent[prefix]; v; v = parent[v]) borders.push(v);
    if (includeEmpty) borders.push(0);
    borders.reverse();
    const periods = [];
    if (prefix) { for (let v = parent[prefix]; v; v = parent[v]) periods.push(prefix - v); periods.push(prefix); }
    interval(n, border, prefix);
    let v = prefix;
    while (v > border) v = parent[v];
    const isBorder = v === border;
    const occ = Array(n + 1).fill(1);
    for (let i = n; i > 0; --i) occ[parent[i]] += occ[i];
    emit(`接頭辞 ${prefix} の border と周期`, "border は親をたどった頂点の長さ、周期は prefix − border（最後に prefix 自身）です。is_border は border が祖先にあるか（C++ はダブリングで O(log n)）。prefix_occurrences は各接頭辞の出現回数（部分木の大きさ）です。",
      {is_border: S(isBorder)}, [strip("prefix_occurrences", occ.map(S), {labels: occ.map((_, k) => S(k))}),
        vars("問い合わせ", [["borders", join(borders)], ["periods", join(periods)], [`is_border(${border}, ${prefix})`, S(isBorder)]])]);
    return {steps, answers: {}, result: {parents: parent.join(" "), borders: borders.length ? borders.join(" ") : "（なし）", periods: periods.length ? periods.join(" ") : "（なし）", is_border: S(isBorder), prefix_occurrences: occ.join(" ")},
      raw: `${parent.join(" ")} | ${join(borders)} | ${join(periods)} | ${isBorder ? 1 : 0} | ${occ.join(" ")}`};
  }

  // ---- Online Z（online_z.hpp）-------------------------------------------------------------
  function zValues(s) { const n = s.length, z = Array(n).fill(0); if (n) z[0] = n; for (let i = 1; i < n; ++i) while (i + z[i] < n && s[z[i]] === s[i + z[i]]) ++z[i]; return z; }
  function onlineZ(input) {
    const t = text(input, "text", "text", 12), more = text(input, "append", "append", 6), position = small(input, "position", "position", -1, 99, 0);
    const {steps, emit: raw} = recorder(), emit = limited(raw), before = zValues(t), all = [...t, ...more], after = zValues(all);
    emit("追加する前の Z", "Z[i] は text と text[i..] の最長共通接頭辞の長さです。", {}, [strip("Z（追加前）", before.map(S), {labels: t.map(showByte), empty: "text は空です。"})]);
    point(all.length, position);
    const rows = [];
    let l = 0, r = all.length - position;
    while (l < r) {
      const m = l + Math.floor((r - l + 1) / 2), ok = all.slice(0, m).every((c, k) => c === all[position + k]);
      rows.push([S(m), ok ? "border → 長くする" : "border でない → 短くする"]);
      if (ok) l = m; else r = m - 1;
    }
    emit(`append ${show(more)} のあと Z[${position}] を問い合わせる`, "Z[p] ≥ m ⇔ 長さ m の接頭辞が長さ p + m の接頭辞の border。Border Tree の is_border で m を二分探索します。追加で、前の Z の値が大きくなることがあります。",
      {query: S(l)}, [table("二分探索", ["m", "判定"], rows, {empty: "調べる長さがありません。"}),
        strip("Z（追加後）", after.map(S), {labels: all.map(showByte), hot: position < all.length ? [position] : [], empty: "文字列は空です。"})]);
    return {steps, answers: {}, result: {query: S(l), values: after.length ? after.join(" ") : "（空）"}, raw: `${l} | ${join(after)}`};
  }

  // ---- Semi-local LCS（semi_local_lcs.hpp）-------------------------------------------------------
  function semiLocal(input) {
    const a = text(input, "a", "a", 8), b = text(input, "b", "b", 8), m = a.length, n = b.length;
    const get = k => small(input, k, k, -1, 99, 0);
    const [l, r, al, ar, i0, j0] = ["left", "right", "first_left", "first_right", "i", "j"].map(get);
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    let bottom = range(0, n);
    const prefixes = [bottom.slice()];
    emit("seaweed（海草）の初期状態", "LCS の格子の各セルで、上と左から来た 2 本の海草が、文字が一致すれば交わらず、一致しなければ（すでに交わっていなければ）交わります。下端の海草の出発点を記録します（左端から入る海草は −1, −2, …）。", {},
      [strip("下端", bottom.map(S), {labels: b.map(showByte), empty: "b は空です。"})]);
    const seaweed = Array(m + n).fill(0);
    for (let i = 0; i < m; ++i) {
      let left = -i - 1;
      for (let j = 0; j < n; ++j) if (a[i] === b[j] || left > bottom[j]) { const x = left; left = bottom[j]; bottom[j] = x; }
      seaweed[n + m - i - 1] = left;
      prefixes.push(bottom.slice());
      emit(`a の ${i} 文字目（${showByte(a[i])}）の行`, "左から来た海草と各列の海草を、一致するか（左の方が大きい＝まだ交わっていない）とき入れ替えます。右端から出る海草を記録します。",
        {right: S(left)}, [strip("下端", bottom.map(S), {labels: b.map(showByte)})]);
    }
    for (let j = 0; j < n; ++j) seaweed[j] = bottom[j];
    const count = (arr, end, minimum) => { if (end < 0 || end > arr.length) thrown("out_of_range", "seaweed boundary outside index"); let c = 0; for (let k = 0; k < end; ++k) if (arr[k] >= minimum) ++c; return c; };
    const score = (arr, x, y) => y - x - count(arr, y, x);
    interval(n, l, r);
    const ss = score(seaweed, l, r);
    interval(m, al, ar);
    const sS = n - count(seaweed, n + m - ar, -al);
    point(m, i0); point(n, j0);
    const ps = n - j0 - count(seaweed, n + m - i0, j0);
    point(m, i0); point(n, j0);
    const sp = j0 - count(seaweed, j0, -i0);
    point(m, i0); interval(n, l, r);
    const pq = score(prefixes[i0], l, r);
    emit("4 種類の semi-local LCS", "海草の置換から、区間 [x, y) に入って出る海草の数を数えると、各種の LCS が O(log) で求まります（C++ は Wavelet Matrix）。PrefixSubstringLCS は a の接頭辞ごとの下端を残しておきます。", {},
      [strip("seaweed", seaweed.map(S)), vars("答え", [[`LCS(a, b[${l}, ${r}))`, S(ss)], [`LCS(a[${al}, ${ar}), b)`, S(sS)], [`LCS(a[0, ${i0}), b[${j0}, n))`, S(ps)], [`LCS(a[${i0}, m), b[0, ${j0}))`, S(sp)], [`LCS(a[0, ${i0}), b[${l}, ${r}))`, S(pq)]])]);
    return {steps, answers: {}, result: {string_substring: S(ss), substring_string: S(sS), prefix_suffix: S(ps), suffix_prefix: S(sp), prefix_substring: S(pq)}, raw: `${ss} ${sS} ${ps} ${sp} ${pq}`};
  }

  const MODES = {wildcard_pattern_matching: wildcard, rolling_hash_2d: rollingHash2D, dynamic_rolling_hash: dynamicRollingHash, border_tree: borderTree, online_z: onlineZ, semi_local_lcs: semiLocal};
  const api = {
    MODES: Object.keys(MODES),
    run(id, input) {
      if (!MODES[id]) throw new Error(`unknown mode ${id}`);
      return MODES[id](input || {});
    },
  };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.StringMatching = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
