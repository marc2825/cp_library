// DP・最適化（dp_optimization）のうち、旧ページから移した図解の教材用モデル（列・ナップサック・行列・Monge・畳み込み）。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ dp_optimization/*.hpp の C++ と同じ手順・返り値で動かす
// （ビット演算は 64 ビットの語として BigInt で計算し、再帰・スタック・同点の選び方まで C++ に合わせる）。
// 直線・凸関数の 5 件は convex_model.js（DPConvex）、状態空間の探索の 6 件は search_model.js（DPSearch）にあり、ここの部品（helpers）を使う。
//
//   DPVariants.run(id, input) → {steps, answers, result, raw}
//   step = {title, detail, op（操作の番号。初期状態は −1、操作の無い図解は 0）, state（C++ の変数名 → 値。変化の欄に出す）, panels（図の部品）}
//   panel = {title, place?: "figure" | "details", hot?} と、次のどれか 1 つ
//     grid: [[...]]（rowLabels?, colLabels?, hot = [[r, c]]）  strip: [...]（labels?, states?, hot = [i]）
//     columns + rows（表。hot は行の番号）  graph: {...}  levels: {cols, rows}（区間を段に並べる）
// 入力は app.js の欄と同じ形。誤った入力・C++ が例外を投げる入力は例外にする。
(function (root) {
  "use strict";
  const clone = value => JSON.parse(JSON.stringify(value, (key, x) => (typeof x === "bigint" ? x.toString() : x)));
  const fail = message => { throw new Error(message); };
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  function integer(x, lo, hi, name) {
    if (!Number.isInteger(x) || x < lo || x > hi) fail(lo > hi ? `${name}を指定できません（範囲が空です）。` : `${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  const list = xs => (xs.length ? xs.join(", ") : "なし");
  const vec = xs => `[${xs.join(", ")}]`;
  const opt = x => (x === null || x === undefined ? "—" : x);

  // ---- 入力 -----------------------------------------------------------------------------
  function numbers(input, key, maxLen, lo, hi, name, minLen = 0) {
    const xs = input[key] === undefined ? [] : input[key];
    if (!Array.isArray(xs) || xs.length < minLen || xs.length > maxLen) fail(`${name}は ${minLen}〜${maxLen} 個の整数にしてください。`);
    return xs.map((x, i) => integer(x, lo, hi, `${name}の ${i + 1} 番目 `));
  }
  function rowsOf(input, key, maxRows, names, what, {lo = -99, hi = 99} = {}) {
    const rows = input[key] || [];
    if (!Array.isArray(rows) || rows.length > maxRows) fail(`${what}は 0〜${maxRows} 行にしてください。`);
    return rows.map((row, i) => {
      if (!Array.isArray(row) || row.length !== names.length || row.some(x => !Number.isInteger(x))) fail(`${what}の ${i + 1} 行目は「${names.join(" ")}」の ${names.length} 個の整数にしてください。`);
      row.forEach((x, j) => integer(x, Array.isArray(lo) ? lo[j] : lo, Array.isArray(hi) ? hi[j] : hi, `${what}の ${i + 1} 行目の ${names[j]} `));
      return row.slice();
    });
  }
  // 行列：各行は同じ長さの整数（"-" は値なし。allowNone のときだけ）
  function matrixOf(input, key, {maxRows, maxCols, minRows = 0, minCols = 0, lo = -99, hi = 99, name, allowNone = false, rows: wantRows, cols: wantCols}) {
    const rows = input[key] || [];
    if (!Array.isArray(rows) || rows.length < minRows || rows.length > maxRows) fail(`${name}は ${minRows}〜${maxRows} 行にしてください。`);
    if (wantRows !== undefined && rows.length !== wantRows) fail(`${name}は ${wantRows} 行にしてください。`);
    const width = rows.length ? rows[0].length : 0;
    rows.forEach((row, i) => {
      if (!Array.isArray(row) || row.length !== width) fail(`${name}の各行の個数をそろえてください（${i + 1} 行目）。`);
      row.forEach((x, j) => { if (!(allowNone && x === null)) integer(x, lo, hi, `${name}の ${i + 1} 行 ${j + 1} 列 `); });
    });
    if (rows.length && (width < minCols || width > maxCols)) fail(`${name}の列は ${minCols}〜${maxCols} 個にしてください。`);
    if (wantCols !== undefined && rows.length && width !== wantCols) fail(`${name}の列は ${wantCols} 個にしてください。`);
    return rows.map(row => row.slice());
  }
  function text(input, key, max, name) {
    const s = input[key] === undefined ? "" : input[key];
    if (typeof s !== "string" || s.length > max || /[^\x20-\x7e]/.test(s)) fail(`${name}は ASCII の ${max} 文字以内にしてください。`);
    return s;
  }
  function choice(input, key, options, name) {
    const x = input[key] === undefined ? options[0] : input[key];
    if (!options.includes(x)) fail(`${name}は ${options.join(" / ")} のどれかにしてください。`);
    return x;
  }
  // 操作の列。defs[名前] = 引数の型の列（"int" は整数、"str" は文字列）
  function readOps(input, defs, max) {
    const ops = input.ops || [];
    if (!Array.isArray(ops) || ops.length > max) fail(`操作は 0〜${max} 個にしてください。`);
    return ops.map((op, k) => {
      if (!Array.isArray(op) || !Object.prototype.hasOwnProperty.call(defs, op[0])) fail(`${k + 1} 番目の操作の名前が分かりません。`);
      const types = defs[op[0]], args = op.slice(1);
      if (args.length !== types.length || args.some((x, i) => (types[i] === "str" ? typeof x !== "string" : !Number.isInteger(x))))
        fail(`${k + 1} 番目の操作 ${op[0]} の引数は ${types.length} 個です（${types.map(t => (t === "str" ? "文字列" : "整数")).join("・") || "なし"}）。`);
      return op;
    });
  }

  // ---- 図の部品 -------------------------------------------------------------------------
  function recorder(snapshot) {
    const steps = [];
    return {steps, emit(title, detail, op = 0, extra = {}) {
      const {state, panels} = snapshot(extra);
      steps.push({title, detail, op, state: clone(state), panels: clone(panels)});
    }};
  }
  const strip = (title, values, {labels, states, hot, place} = {}) => ({title, place, strip: values, labels, states, hot});
  const table = (title, columns, rows, {hot, place} = {}) => ({title, place, columns, rows, hot});
  const grid = (title, rows, {rowLabels, colLabels, hot, place} = {}) => ({title, place, grid: rows, rowLabels, colLabels, hot});

  // 64 ビットの語（BigInt）
  const MASK64 = (1n << 64n) - 1n;
  const bitsOf = (word, m) => range(0, m).map(j => Number((word >> BigInt(j)) & 1n));
  const popcount = word => { let c = 0; for (let x = word; x; x &= x - 1n) ++c; return c; };

  // ---- ビット並列 LCS（bit_parallel_lcs.hpp）-----------------------------------------------
  function bitParallelLcs(input) {
    let a = text(input, "a", 16, "文字列 a"), b = text(input, "b", 16, "文字列 b");
    const swapped = a.length < b.length;
    if (swapped) [a, b] = [b, a];
    const m = b.length, masks = new Map();
    for (let i = 0; i < m; ++i) masks.set(b[i], (masks.get(b[i]) || 0n) | (1n << BigInt(i)));
    let rowWord = 0n, rows = null, index = -1;
    const cols = range(0, m).map(j => `${j}:${b[j]}`);
    const {steps, emit} = recorder(() => ({
      state: {i: index, row: bitsOf(rowWord, m).join(""), length: popcount(rowWord)},
      panels: [
        rows ? grid(`a[${index}] = '${a[index]}' の処理（列は b の位置。1 の個数がいまの LCS の長さ）`, rows.map(r => r[1]), {rowLabels: rows.map(r => r[0]), colLabels: cols, hot: range(0, m).map(j => [rows.length - 1, j])})
          : grid("masks[c]（b で文字 c が現れる位置に 1）", [...masks.keys()].map(c => bitsOf(masks.get(c), m)), {rowLabels: [...masks.keys()].map(c => `'${c}'`), colLabels: cols}),
        strip("row（a の先頭 i + 1 文字と b の LCS の、長さが 1 増える位置）", bitsOf(rowWord, m), {labels: cols}),
      ]}));
    if (!m) {
      emit("短い方が空", `${swapped ? "a と b を入れ替えると " : ""}b が空なので、LCS の長さは 0 です。`);
      return {steps, answers: {}, result: {length: 0}, raw: {length: 0}};
    }
    emit("短い方 b をビット列にする", `${swapped ? "a の方が短いので a と b を入れ替えました。" : ""}b の各文字の位置を 64 ビットの語 masks[c] に立てます（${m} 文字なので 1 語）。row は 0 から始めます。`, -1);
    a.split("").forEach((ch, i) => {
      index = i;
      const old = rowWord, M = masks.get(ch) || 0n, x = old | M, y = ((old << 1n) | 1n) & MASK64, diff = (x - y) & MASK64;
      rowWord = x & ~diff & MASK64;
      rows = [[`masks['${ch}']`, bitsOf(M, m)], ["old", bitsOf(old, m)], ["x = old | masks", bitsOf(x, m)], ["y = (old << 1) | 1", bitsOf(y, m)], ["x − y", bitsOf(diff, m)], ["row = x & ~(x − y)", bitsOf(rowWord, m)]];
      emit(`'${ch}' を読む：長さ ${popcount(rowWord)}`, `x − y の繰り下がりが、x の 1 の連なりごとに一番下の 1 だけを残します。row の 1 の個数が、a の先頭 ${i + 1} 文字と b の LCS の長さです。`);
    });
    const length = popcount(rowWord);
    rows = null; index = a.length;
    emit(`bit_parallel_lcs_length = ${length}`, "row の 1 の個数（popcount）を返します。");
    return {steps, answers: {}, result: {length}, raw: {length}};
  }

  // ---- Myers の編集距離（myers_edit_distance.hpp）-----------------------------------------
  function myersEditDistance(input) {
    let a = text(input, "a", 16, "文字列 a"), b = text(input, "b", 16, "文字列 b");
    const swapped = a.length < b.length;
    if (swapped) [a, b] = [b, a];
    const m = b.length, masks = new Map();
    for (let i = 0; i < m; ++i) masks.set(b[i], (masks.get(b[i]) || 0n) | (1n << BigInt(i)));
    let positive = MASK64, negative = 0n, distance = m, index = -1, rows = null;
    const cols = range(0, m).map(j => `${j}:${b[j]}`);
    const column = () => { const d = [index + 1]; for (let j = 0; j < m; ++j) d.push(d[j] + Number((positive >> BigInt(j)) & 1n) - Number((negative >> BigInt(j)) & 1n)); return d; };
    const {steps, emit} = recorder(() => ({
      state: {i: index, distance, Pv: bitsOf(positive, m).join(""), Mv: bitsOf(negative, m).join("")},
      panels: [
        rows ? grid(`a[${index}] = '${a[index]}' の処理（列は b の位置）`, rows.map(r => r[1]), {rowLabels: rows.map(r => r[0]), colLabels: cols, hot: [[rows.length - 2, m - 1], [rows.length - 1, m - 1]]})
          : grid("masks[c]（b で文字 c が現れる位置に 1）", [...masks.keys()].map(c => bitsOf(masks.get(c), m)), {rowLabels: [...masks.keys()].map(c => `'${c}'`), colLabels: cols}),
        strip(`D(${index + 1}, j)：a の先頭 ${index + 1} 文字と b の先頭 j 文字の編集距離（Pv・Mv の和から復元）`, column(), {labels: range(0, m + 1).map(j => `j=${j}`), hot: [m]}),
      ]}));
    if (!m) {
      emit("短い方が空", `${swapped ? "a と b を入れ替えると " : ""}b が空なので、距離は a の長さ ${a.length} です。`);
      return {steps, answers: {}, result: {distance: a.length}, raw: {distance: a.length}};
    }
    emit("縦の差分 Pv = 全部 1、Mv = 0", `${swapped ? "a の方が短いので a と b を入れ替えました。" : ""}D(0, j) = j なので、縦の差分 D(0, j) − D(0, j − 1) はすべて +1 です。distance = D(0, m) = ${m}。`, -1);
    a.split("").forEach((ch, i) => {
      index = i;
      const incoming = 1;
      let eq = masks.get(ch) || 0n;
      const pv = positive, mv = negative, vertical = eq | mv;
      if (incoming < 0) eq |= 1n;
      const horizontal = ((((eq & pv) + pv) & MASK64) ^ pv) | eq;
      let ph = (mv | ~(horizontal | pv)) & MASK64, mh = pv & horizontal;
      const last = BigInt((m - 1) % 64), outgoing = Number((ph >> last) & 1n) - Number((mh >> last) & 1n);
      const phRaw = ph, mhRaw = mh;
      ph = ((ph << 1n) | (incoming > 0 ? 1n : 0n)) & MASK64;
      mh = ((mh << 1n) | (incoming < 0 ? 1n : 0n)) & MASK64;
      positive = (mh | ~(vertical | ph)) & MASK64;
      negative = ph & vertical;
      distance += outgoing > 0 ? 1 : outgoing < 0 ? -1 : 0;
      rows = [["Eq = masks", bitsOf(masks.get(ch) || 0n, m)], ["Pv（前）", bitsOf(pv, m)], ["Mv（前）", bitsOf(mv, m)], ["Xv = Eq | Mv", bitsOf(vertical, m)],
        ["Xh = (((Eq & Pv) + Pv) ^ Pv) | Eq", bitsOf(horizontal, m)], ["Ph = Mv | ~(Xh | Pv)", bitsOf(phRaw, m)], ["Mh = Pv & Xh", bitsOf(mhRaw, m)],
        ["Pv = Mh' | ~(Xv | Ph')", bitsOf(positive, m)], ["Mv = Ph' & Xv", bitsOf(negative, m)]];
      emit(`'${ch}' を読む：distance ${distance}`, `横の差分 Ph・Mh の最後の位置 ${m - 1} が ${outgoing > 0 ? "+1" : outgoing < 0 ? "−1" : "0"} なので、distance = D(${i + 1}, ${m}) は ${distance}。Ph・Mh は 1 つ上へずらし（先頭には D(i, 0) − D(i − 1, 0) = +1 を入れる）、次の縦の差分を作ります。`);
    });
    rows = null;
    emit(`myers_edit_distance = ${distance}`, "最後の位置の横の差分を足し続けた値が、a 全体と b 全体の編集距離です。");
    return {steps, answers: {}, result: {distance}, raw: {distance}};
  }

  // ---- 最適解の数（optimal_solution_count.hpp）--------------------------------------------
  function optimalSolutionCount(input) {
    const kind = choice(input, "kind", ["lis", "lcs", "knapsack"], "種類");
    if (kind === "lis") return lisCount(input);
    if (kind === "lcs") return lcsCount(input);
    return knapsackCount(input);
  }
  const lowbit = j => j & -j;
  function lisCount(input) {
    const values = numbers(input, "values", 10, -99, 99, "値の列"), strict = choice(input, "strict", ["strict", "non_strict"], "増加の種類") === "strict";
    const sorted = [...new Set(values)].sort((x, y) => x - y);
    const tree = range(0, sorted.length + 1).map(() => ({length: 0, count: 0}));
    const merge = (a, b) => { if (a.length < b.length) { a.length = b.length; a.count = b.count; } else if (a.length === b.length) a.count += b.count; };
    let at = -1, touched = [];
    const {steps, emit} = recorder(() => ({
      state: {index: at},
      panels: [strip("values（いま見ている値）", values, {hot: at >= 0 && at < values.length ? [at] : []}),
        table("Fenwick 木 tree[j]（値の順位 (j − lowbit(j), j] の中で終わる最長の長さと、その数）", ["j", "値の範囲", "length", "count"],
          range(1, sorted.length + 1).map(j => [j, `${sorted[j - lowbit(j)]}〜${sorted[j - 1]}`, tree[j].length, tree[j].count]), {hot: touched.map(j => j - 1)})]}));
    emit("値を圧縮して Fenwick 木を作る", `値の種類は ${sorted.length} 個（${list(sorted)}）。tree[j] は {length = 0, count = 0} から始めます。${strict ? "狭義増加なので、自分より小さい値（順位 < rank）だけを見ます。" : "広義増加なので、自分以下の値（順位 ≤ rank）を見ます。"}`, -1);
    values.forEach((value, i) => {
      at = i;
      const rank = sorted.indexOf(value), best = {length: 0, count: 0}, read = [];
      for (let j = rank + (strict ? 0 : 1); j; j -= lowbit(j)) { merge(best, tree[j]); read.push(j); }
      if (best.length === 0) best.count = 1;
      ++best.length;
      touched = read;
      emit(`値 ${value}（順位 ${rank}）：前を読む`, `tree[${read.join("], tree[") || "なし"}] から、長さ ${best.length - 1} で終わる列が ${best.length === 1 ? "無いので 1 通り（自分だけ）" : `${best.count} 通り`}。自分を足して長さ ${best.length}・${best.count} 通り。`);
      const wrote = [];
      for (let j = rank + 1; j < tree.length; j += lowbit(j)) { merge(tree[j], best); wrote.push(j); }
      touched = wrote;
      emit(`値 ${value}：tree に書く`, `tree[${wrote.join("], tree[")}] に {length ${best.length}, count ${best.count}} を合わせます（長い方を残し、同じ長さなら数を足す）。`);
    });
    const result = {length: 0, count: 0}, read = [];
    for (let j = sorted.length; j; j -= lowbit(j)) { merge(result, tree[j]); read.push(j); }
    if (result.length === 0) result.count = 1;
    at = values.length; touched = read;
    emit(`lis_count = {${result.length}, ${result.count}}`, "全体の前置きを読みます。添字の列が違えば別の解として数えます（空列なら 1 通り）。");
    return {steps, answers: {}, result: {length: result.length, count: result.count}, raw: result};
  }
  function lcsCount(input) {
    const a = text(input, "a", 8, "文字列 a"), b = text(input, "b", 8, "文字列 b");
    let dp = range(0, b.length + 1).map(() => ({length: 0, count: 1}));
    const history = [dp.map(x => `${x.length}/${x.count}`)];
    let hot = [];
    const {steps, emit} = recorder(() => ({
      state: {row: history.length - 1},
      panels: [grid("dp（長さ/数。C++ は最後の 1 行だけを持つ。行は a の先頭 i 文字、列は b の先頭 j 文字）", history.concat(range(history.length, a.length + 1).map(() => range(0, b.length + 1).map(() => ""))),
        {rowLabels: range(0, a.length + 1).map(i => (i ? `${i}:${a[i - 1]}` : "0")), colLabels: range(0, b.length + 1).map(j => (j ? `${j}:${b[j - 1]}` : "0")), hot})]}));
    emit("空の接頭辞は長さ 0・1 通り", "dp[j] = {0, 1} から始め、a を 1 文字ずつ読んで行を上書きします。", -1);
    a.split("").forEach((x, i) => {
      let diagonal = dp[0];
      const row = dp.map(v => ({...v}));
      for (let j = 0; j < b.length; ++j) {
        const top = row[j + 1], left = row[j], match = x === b[j];
        const length = Math.max(top.length, left.length, match ? diagonal.length + 1 : 0);
        let ways = 0;
        if (top.length === length) ways = top.count;
        if (left.length === length) { let extra = left.count; if (diagonal.length === length) extra -= diagonal.count; ways += extra; }
        if (match && diagonal.length + 1 === length) ways += diagonal.count;
        row[j + 1] = {length, count: ways}; diagonal = top;
      }
      dp = row;
      history.push(dp.map(v => `${v.length}/${v.count}`));
      hot = range(0, b.length + 1).map(j => [i + 1, j]);
      emit(`'${x}' の行`, "上（a の文字を使わない）と左（b の文字を使わない）の長さが同じなら、両方から来る数を足し、左上（両方使わない）の分を 1 回引きます（重複して数えるため）。一致する文字なら左上 + 1 の長さも候補です。");
    });
    const last = dp[b.length];
    hot = [[a.length, b.length]];
    emit(`lcs_alignment_count = {${last.length}, ${last.count}}`, "一致させる添字の組の列が違えば別の解として数えます（文字列として同じでも区別します）。");
    return {steps, answers: {}, result: {length: last.length, count: last.count}, raw: last};
  }
  function knapsackCount(input) {
    const capacity = integer(input.capacity, 0, 12, "容量 "), items = rowsOf(input, "items", 6, ["重さ", "価値"], "品物", {lo: [-1, -99], hi: [12, 99]});
    items.forEach(([w], i) => { if (w < 0) fail(`品物の ${i + 1} 行目の重さが負です（zero_one_knapsack_count は invalid_argument を投げます）。`); });
    const dp = range(0, capacity + 1).map(w => (w ? null : 0)), counts = range(0, capacity + 1).map(w => (w ? 0 : 1));
    let hot = [], at = -1;
    const {steps, emit} = recorder(() => ({
      state: {item: at},
      panels: [table("重さちょうど w の最大価値と、その価値になる品物の選び方の数", ["w", "dp[w]", "counts[w]"], range(0, capacity + 1).map(w => [w, opt(dp[w]), counts[w]]), {hot}),
        table("品物", ["番号", "重さ", "価値"], items.map(([w, v], i) => [i, w, v]), {hot: at >= 0 && at < items.length ? [at] : []})]}));
    emit("重さ 0 だけ 1 通り", "dp[0] = 0・counts[0] = 1、ほかは未到達です。各品物で w を大きい方から更新します（0-1）。", -1);
    items.forEach(([weight, value], i) => {
      at = i;
      const changed = [];
      for (let w = capacity; w >= weight; --w) if (dp[w - weight] !== null) {
        const candidate = dp[w - weight] + value, ways = counts[w - weight];
        if (dp[w] === null || dp[w] < candidate) { dp[w] = candidate; counts[w] = ways; changed.push(w); }
        else if (dp[w] === candidate) { counts[w] += ways; changed.push(w); }
      }
      hot = changed;
      emit(`品物 ${i}（重さ ${weight}・価値 ${value}）`, changed.length ? `w = ${changed.join(", ")} が変わりました。より大きい価値なら数を置き換え、同じ価値なら数を足します。` : "どの重さも変わりません。");
    });
    let best = 0;
    for (const v of dp) if (v !== null) best = Math.max(best, v);
    let ways = 0;
    counts.forEach((c, w) => { if (dp[w] !== null && dp[w] === best) ways += c; });
    at = items.length; hot = range(0, capacity + 1).filter(w => dp[w] === best);
    emit(`best() = {${best}, ${ways}}`, `容量以下の最大価値 ${best}（空集合も選べるので 0 以上）になる重さの数を足します。`);
    return {steps, answers: {}, result: {value: best, count: ways}, raw: {value: best, count: ways, dp, counts}};
  }

  // ---- ナップサックの復元（knapsack_reconstruction.hpp）------------------------------------
  function knapsackReconstruction(input) {
    const kind = choice(input, "kind", ["zero_one", "unbounded", "bounded", "subset"], "種類");
    if (kind === "subset") return subsetSumReconstruction(input);
    const capacity = integer(input.capacity, 0, 12, "容量 ");
    const raw = rowsOf(input, "items", 5, kind === "bounded" ? ["重さ", "価値", "個数"] : ["重さ", "価値"], "品物", {lo: [-1, -99, -1], hi: [12, 99, 9]});
    let items;
    if (kind === "bounded") items = raw.map(([w, v, c]) => ({weight: w, value: v, count: c}));
    else if (kind === "zero_one") items = raw.map(([w, v]) => ({weight: w, value: v, count: 1}));
    else {
      raw.forEach(([w], i) => { if (w <= 0) fail(`品物の ${i + 1} 行目：unbounded の重さは正にしてください（C++ は invalid_argument を投げます）。`); });
      items = raw.map(([w, v]) => ({weight: w, value: v, count: Math.floor(capacity / w)}));
    }
    items.forEach((x, i) => { if (x.weight < 0 || x.count < 0) fail(`品物の ${i + 1} 行目の重さか個数が負です（C++ は invalid_argument を投げます）。`); });
    const dp = range(0, capacity + 1).map(w => (w ? null : 0)), take = [], weights = [];
    let at = -1, hot = [], queue = [], restoreRows = [];
    const {steps, emit} = recorder(() => ({
      state: {item: at},
      panels: [strip("dp[w]（重さちょうど w の最大価値。— は未到達）", dp.map(opt), {hot}),
        table("take[i][w]（品物 i までで重さ w にしたとき、品物 i を使った個数。後から上書きしない）", ["品物", ...range(0, capacity + 1).map(String)], take.map((row, i) => [`${i}（重さ ${weights[i]}）`, ...row]), {hot: at >= 0 && at < take.length ? [at] : []}),
        ...(queue.length ? [strip("単調キュー（剰余 r の列の候補 t：価値の大きい順）", queue.map(([t, v]) => `t=${t}:${v}`))] : []),
        ...(restoreRows.length ? [table("復元（後ろの品物から take を読む）", ["品物", "重さ w", "個数"], restoreRows)] : [])]}));
    emit("重さ 0 だけ価値 0", `${kind === "zero_one" ? "0-1 は各品物の個数 1、" : kind === "unbounded" ? "unbounded は個数 ⌊容量 / 重さ⌋ の、" : ""}個数制限つきの単調キューで、品物ごとに take の行を残します。`, -1);
    items.forEach((item, i) => {
      at = i; weights.push(item.weight); take.push(range(0, capacity + 1).map(() => 0)); const row = take[i];
      if (!item.count || item.weight > capacity) { hot = []; emit(`品物 ${i}：何もしない`, item.count ? "重さが容量を超えます。" : "個数が 0 です。"); return; }
      if (!item.weight) {
        if (item.value > 0) { const gain = item.value * item.count; for (let w = 0; w <= capacity; ++w) if (dp[w] !== null) { dp[w] += gain; row[w] = item.count; } }
        hot = range(0, capacity + 1).filter(w => dp[w] !== null);
        emit(`品物 ${i}：重さ 0`, item.value > 0 ? `価値が正なので上限 ${item.count} 個を全部使い、到達できる重さすべてに ${item.value * item.count} を足します。` : "価値が 0 以下なので使いません。");
        return;
      }
      const previous = dp.slice();
      for (let residue = 0; residue < item.weight && residue <= capacity; ++residue) {
        queue = [];
        const score = (c, t) => c[1] + (t - c[0]) * item.value;
        for (let t = 0; t <= Math.floor((capacity - residue) / item.weight); ++t) {
          while (queue.length && t - queue[0][0] > item.count) queue.shift();
          const w = residue + t * item.weight;
          if (previous[w] !== null) { while (queue.length && score(queue[queue.length - 1], t) <= previous[w]) queue.pop(); queue.push([t, previous[w]]); }
          if (!queue.length) dp[w] = null; else { dp[w] = score(queue[0], t); row[w] = t - queue[0][0]; }
          hot = [w];
          const shown = queue.map(c => [c[0], score(c, t)]); const keep = queue; queue = shown;
          emit(`品物 ${i}：w = ${w}（剰余 ${residue}）`, queue.length ? `先頭の候補 t = ${keep[0][0]} から ${t - keep[0][0]} 個足して ${dp[w]}。take[${i}][${w}] = ${row[w]}。` : "候補が無いので未到達です。");
          queue = keep;
        }
      }
      queue = [];
    });
    let best = 0;
    for (let w = 1; w < dp.length; ++w) if (dp[w] !== null && dp[w] > dp[best]) best = w;
    at = items.length; hot = [best];
    emit(`best_weight() = ${best}`, `価値が最大（同じなら軽い方）の重さです。value = ${dp[best]}。`);
    let weight = best;
    const counts = range(0, items.length).map(() => 0);
    for (let i = items.length - 1; i >= 0; --i) {
      counts[i] = take[i][weight];
      restoreRows.push([i, weight, counts[i]]);
      at = i; hot = [weight];
      weight -= counts[i] * weights[i];
      emit(`restore：品物 ${i} を ${counts[i]} 個`, `take[${i}][${restoreRows[restoreRows.length - 1][1]}] = ${counts[i]}。重さを ${counts[i] * weights[i]} 減らして ${weight} へ。`);
    }
    return {steps, answers: {}, result: {best_value: dp[best], best_weight: best, counts: vec(counts)}, raw: {dp, counts, best}};
  }
  function subsetSumReconstruction(input) {
    const maximum = integer(input.capacity, 0, 24, "上限 maximum "), ws = numbers(input, "weights", 6, -1, 30, "重さの列"), target = integer(input.target, -1, 30, "復元する和 ");
    let bits = 1n, at = -1, hot = [], path = null;
    const parentItem = range(0, maximum + 1).map(() => -1), parentSum = range(0, maximum + 1).map(() => -1);
    const {steps, emit} = recorder(() => ({
      state: {added: at + 1, bits: bitsOf(bits, maximum + 1).join("")},
      panels: [strip("到達できる和（ビット）", bitsOf(bits, maximum + 1), {hot}),
        table("和ごとに最初に作った品物（parent_item）と、その前の和（parent_sum）", ["和", "parent_item", "parent_sum"], range(0, maximum + 1).filter(s => (bits >> BigInt(s)) & 1n).map(s => [s, parentItem[s], parentSum[s]]),
          {hot: range(0, maximum + 1).filter(s => (bits >> BigInt(s)) & 1n).map((s, k) => (hot.includes(s) ? k : -1)).filter(k => k >= 0)}),
        ...(path ? [strip("restore で集めた品物の番号", path)] : [])]}));
    emit("和 0 だけ到達できる", `maximum = ${maximum} 以下の和をビットで持ちます。`, -1);
    ws.forEach((weight, id) => {
      at = id;
      if (weight < 0) fail(`重さの ${id + 1} 番目が負です（add は invalid_argument を投げます）。`);
      if (!weight || weight > maximum) { hot = []; emit(`add(${weight}) → 番号 ${id}`, weight ? "maximum を超えるので何も変わりません。" : "重さ 0 では和が変わりません。"); return; }
      const mask = (1n << BigInt(maximum + 1)) - 1n, shifted = (bits << BigInt(weight)) & mask, fresh = shifted & ~bits;
      bits |= shifted;
      hot = [];
      for (let x = fresh; x; x &= x - 1n) { const s = popcount((x & -x) - 1n); parentItem[s] = id; parentSum[s] = s - weight; hot.push(s); }
      emit(`add(${weight}) → 番号 ${id}`, hot.length ? `ずらして新しく立った和 ${hot.join(", ")} に、品物 ${id} と元の和を記録します。すでに作れた和は書き換えません。` : "新しく作れる和はありません。");
    });
    let ids = null;
    if (target >= 0 && target <= maximum && ((bits >> BigInt(target)) & 1n)) {
      ids = [];
      for (let s = target; s; s = parentSum[s]) ids.push(parentItem[s]);
      ids.reverse();
    }
    path = ids; hot = target >= 0 && target <= maximum ? [target] : [];
    emit(`restore(${target}) = ${ids ? vec(ids) : "nullopt"}`, ids ? "parent_sum をたどって 0 まで戻り、品物の番号を足した順に並べます。" : "その和は作れないので nullopt です。");
    return {steps, answers: {}, result: {restore: ids ? vec(ids) : "nullopt"}, raw: {ids}};
  }

  // ---- 重さの種類が少ないナップサック（small_weight_knapsack.hpp）---------------------------
  function smallWeightKnapsack(input) {
    const capacity = integer(input.capacity, 0, 12, "容量 "), items = rowsOf(input, "items", 8, ["重さ", "価値"], "品物", {lo: [-1, -99], hi: [12, 99]});
    items.forEach(([w], i) => { if (w < 0) fail(`品物の ${i + 1} 行目の重さが負です（C++ は invalid_argument を投げます）。`); });
    const dp = range(0, capacity + 1).map(() => null);
    const groups = new Map();
    let freeGain = 0;
    for (const [w, v] of items) { if (!w) { if (v > 0) freeGain += v; } else if (w <= capacity) { if (!groups.has(w)) groups.set(w, []); groups.get(w).push(v); } }
    let previous = null, hot = [], info = null, calls = [];
    const {steps, emit} = recorder(() => ({
      state: {},
      panels: [strip("dp[w]（重さちょうど w の最大価値。— は未到達）", dp.map(opt), {hot}),
        ...(previous ? [strip("この重さの品物を入れる前の dp", previous.map(opt))] : []),
        ...(info ? [table(`重さ ${info.weight} の品物（価値の大きい順）の prefix：k 個使うと prefix[k]`, ["k", "prefix[k]"], info.prefix.map((p, k) => [k, p]))] : []),
        ...(calls.length ? [table("分割統治で求めた行（行 t の最良の列 = 先に使っていた個数の位置）", ["w", "t", "候補の列", "最良", "dp"], calls, {hot: [calls.length - 1]})] : [])]}));
    dp[0] = freeGain;
    emit("重さ 0 の品物をまとめる", `価値が正の重さ 0 の品物を全部使い dp[0] = ${freeGain}。重さの同じ品物をまとめ、重さの小さい順に処理します。`, -1);
    for (const [weight, values] of [...groups.entries()].sort((x, y) => x[0] - y[0])) {
      values.sort((x, y) => y - x);
      const limit = Math.min(values.length, Math.floor(capacity / weight)), prefix = [0];
      for (let i = 0; i < limit; ++i) prefix.push(prefix[i] + values[i]);
      previous = dp.slice(); info = {weight, prefix}; calls = []; hot = [];
      emit(`重さ ${weight} の品物 ${values.length} 個`, `価値を大きい順に並べ、上位 k 個の和 prefix[k]（凹）を作ります（k ≤ ${limit}）。剰余 r ごとに、列 previous[r + j·${weight}] と prefix の max-plus 積を取ります。`);
      for (let residue = 0; residue < weight && residue <= capacity; ++residue) {
        const length = Math.floor((capacity - residue) / weight) + 1, columns = [], rows = [];
        for (let t = 0; t < length; ++t) if (previous[residue + t * weight] !== null) columns.push(t);
        if (!columns.length) continue;
        let first = 0;
        for (let t = 0; t < length; ++t) { while (first < columns.length && columns[first] < t - limit) ++first; if (first < columns.length && columns[first] <= t) rows.push(t); }
        const solve = (top, bottom, left, right) => {
          if (top >= bottom) return;
          const mid = top + Math.floor((bottom - top) / 2), t = rows[mid];
          let lo = left; while (lo < right && columns[lo] < t - limit) ++lo;
          let hi = lo; while (hi < right && columns[hi] <= t) ++hi;
          let best = lo;
          const score = c => previous[residue + columns[c] * weight] + prefix[t - columns[c]];
          let value = score(best);
          for (let c = lo + 1; c < hi; ++c) { const x = score(c); if (value < x) { value = x; best = c; } }
          dp[residue + t * weight] = value;
          calls.push([residue + t * weight, t, `j = ${columns.slice(lo, hi).join(", ")}`, `j = ${columns[best]}（${t - columns[best]} 個）`, value]);
          hot = [residue + t * weight];
          emit(`剰余 ${residue}・t = ${t}：dp[${residue + t * weight}] = ${value}`, `previous[${residue} + j·${weight}] + prefix[t − j] を最大にする j は ${columns[best]}（最左）。上の行は j ≤ ${columns[best]}、下の行は j ≥ ${columns[best]} だけを探します（凹なので最良の位置が単調）。`);
          solve(top, mid, left, best + 1); solve(mid + 1, bottom, best, right);
        };
        solve(0, rows.length, 0, columns.length);
      }
    }
    let best = 0;
    for (const v of dp) if (v !== null) best = Math.max(best, v);
    previous = null; info = null; calls = []; hot = range(0, capacity + 1).filter(w => dp[w] === best);
    emit(`best_value() = ${best}`, "容量以下で最大の価値です（空集合も選べるので 0 以上）。");
    return {steps, answers: {}, result: {best_value: best}, raw: {dp, best}};
  }

  // ---- 分枝限定法のナップサック（branch_bound_knapsack.hpp）--------------------------------
  function branchBoundKnapsack(input) {
    const capacity = integer(input.capacity, -1, 30, "容量 "), items = rowsOf(input, "items", 7, ["重さ", "価値"], "品物", {lo: [-1, -99], hi: [30, 99]});
    if (capacity < 0) fail("容量が負です（branch_bound_knapsack は invalid_argument を投げます）。");
    const sorted = [], choices = [];
    let initialPath = -1, initial = 0;
    items.forEach(([weight, value], i) => {
      if (weight < 0) fail(`品物の ${i + 1} 行目の重さが負です（C++ は invalid_argument を投げます）。`);
      if (value <= 0) return;
      if (weight === 0) { initial += value; choices.push({id: i, parent: initialPath}); initialPath = choices.length - 1; }
      else if (weight <= capacity) sorted.push({weight, id: i, value});
    });
    sorted.sort((a, b) => { const l = a.value * b.weight, r = b.value * a.weight; return l !== r ? (l > r ? -1 : 1) : a.id - b.id; });
    const weights = [0], values = [0];
    sorted.forEach((x, i) => { weights.push(weights[i] + x.weight); values.push(values[i] + x.value); });
    const bound = (i, weight, value) => {
      const remaining = capacity - weight;
      let end = i; while (end + 1 < weights.length && weights[end + 1] <= weights[i] + remaining) ++end;
      let result = value + values[end] - values[i];
      if (end < sorted.length) result += Math.floor((remaining - (weights[end] - weights[i])) * sorted[end].value / sorted[end].weight);
      return {result, end};
    };
    const pathItems = p => { const ids = []; for (; p !== -1; p = choices[p].parent) ids.push(choices[p].id); return ids.sort((a, b) => a - b); };
    const stack = [{index: 0, path: initialPath, weight: 0, value: initial}];
    let best = initial, bestPath = initialPath, bestWeight = 0, visited = 0, current = null;
    const {steps, emit} = recorder(() => ({
      state: {best, visited},
      panels: [table("価値 / 重さ の大きい順に並べた品物（同じなら番号順）", ["順", "品物", "重さ", "価値"], sorted.map((x, k) => [k, x.id, x.weight, x.value]), {hot: current && current.index < sorted.length ? [current.index] : []}),
        table("スタック（下が先に積んだもの。上から取り出す）", ["次に決める順", "重さ", "価値", "選んだ品物"], stack.map(s => [s.index, s.weight, s.value, list(pathItems(s.path))])),
        table("いまの最良", ["価値", "重さ", "品物"], [[best, bestWeight, list(pathItems(bestPath))]])]}));
    emit("密度の順に並べる", `価値が 0 以下の品物・容量を超える品物は使いません。${initial ? `重さ 0 の品物は最初から使います（価値 ${initial}）。` : ""}上界は、残りの容量に密度の高い順から詰め、入りきらない品物は割合で足した値（分数ナップサック）です。`, -1);
    while (stack.length) {
      const s = stack.pop(); current = s; ++visited;
      let note = "";
      if (s.value > best) { best = s.value; bestPath = s.path; bestWeight = s.weight; note = `最良を ${best} に更新。`; }
      if (s.index === sorted.length) { emit(`訪問 ${visited}：全部決めた`, `${note}重さ ${s.weight}・価値 ${s.value}。`); continue; }
      const b = bound(s.index, s.weight, s.value);
      if (b.result <= best) { emit(`訪問 ${visited}：枝刈り`, `${note}順 ${s.index} 以降を詰めた上界 ${b.result} が最良 ${best} 以下なので、この先は調べません。`); continue; }
      const item = sorted[s.index];
      stack.push({index: s.index + 1, path: s.path, weight: s.weight, value: s.value});
      let pushed = "使わない枝";
      if (item.weight <= capacity - s.weight) {
        choices.push({id: item.id, parent: s.path});
        stack.push({index: s.index + 1, path: choices.length - 1, weight: s.weight + item.weight, value: s.value + item.value});
        pushed = "使わない枝と使う枝（使う枝を先に取り出す）";
      }
      emit(`訪問 ${visited}：品物 ${item.id} で分ける`, `${note}上界 ${b.result} > 最良 ${best}。${pushed}を積みます。`);
    }
    current = null;
    const chosen = pathItems(bestPath);
    emit(`value = ${best}`, `訪問した節は ${visited} 個。選んだ品物を番号順に返します。`);
    return {steps, answers: {}, result: {value: best, weight: bestWeight, items: vec(chosen), visited_nodes: visited}, raw: {value: best, weight: bestWeight, items: chosen, visited}};
  }

  // ---- Knuth Optimization（knuth_optimization.hpp）-----------------------------------------
  function mergeOrder(split, n) {
    const result = [], stack = [[0, n, 0]];
    while (stack.length) {
      const [l, r, done] = stack.pop(), k = split[l][r];
      if (k === -1) continue;
      if (done) result.push([l, k, r]);
      else { stack.push([l, r, 1]); stack.push([k, r, 0]); stack.push([l, k, 0]); }
    }
    return result;
  }
  function knuthOptimization(input) {
    const a = numbers(input, "a", 8, 0, 99, "重さ a");
    const n = a.length, prefix = [0];
    a.forEach((x, i) => prefix.push(prefix[i] + x));
    const cost = (l, r) => prefix[r] - prefix[l];
    const dp = range(0, n + 1).map(() => range(0, n + 1).map(() => 0)), split = range(0, n + 1).map(() => range(0, n + 1).map(() => -1));
    let hot = [], done = range(0, n + 1).map(() => range(0, n + 1).map((r, l) => false));
    const show = (m, f) => m.map((row, l) => row.map((x, r) => (r < l ? "" : r - l < 2 ? f(x, l, r, true) : done[l][r] ? f(x, l, r, false) : "")));
    const {steps, emit} = recorder(() => ({
      state: {},
      panels: [grid("dp[l][r]（区間 [l, r) をまとめる最小費用。行 l・列 r）", show(dp, x => x), {rowLabels: range(0, n + 1).map(l => `l=${l}`), colLabels: range(0, n + 1).map(r => `r=${r}`), hot}),
        grid("split[l][r]（最良の分け目 k）", show(split, (x, l, r, small) => (small ? "" : x)), {rowLabels: range(0, n + 1).map(l => `l=${l}`), colLabels: range(0, n + 1).map(r => `r=${r}`), hot})]}));
    emit("長さ 0・1 は 0", `cost(l, r) = a[l] + … + a[r − 1]（区間の重さの和）。長さの短い順に dp[l][r] = min_k dp[l][k] + dp[k][r] + cost(l, r) を求めます。`, -1);
    for (let length = 2; length <= n; ++length) for (let l = 0; l <= n - length; ++l) {
      const r = l + length;
      const lo = length === 2 ? l + 1 : Math.max(l + 1, split[l][r - 1]), hi = length === 2 ? r - 1 : Math.min(r - 1, split[l + 1][r]);
      const c = cost(l, r), tried = [];
      for (let k = lo; k <= hi; ++k) {
        const value = dp[l][k] + dp[k][r] + c;
        tried.push(`k=${k}: ${value}`);
        if (split[l][r] < 0 || value < dp[l][r]) { dp[l][r] = value; split[l][r] = k; }
      }
      done[l][r] = true;
      hot = [[l, r]];
      emit(`dp[${l}][${r}] = ${dp[l][r]}（k = ${split[l][r]}）`, `${length === 2 ? "長さ 2 は k = l + 1 だけ。" : `k は split[${l}][${r - 1}] = ${split[l][r - 1]} 〜 split[${l + 1}][${r}] = ${split[l + 1][r]} の範囲だけ調べます。`}候補 ${tried.join(" / ")}（同じ値なら小さい k）。cost = ${c}。`);
    }
    const order = mergeOrder(split, n);
    hot = n ? [[0, n]] : [];
    emit(`value() = ${dp[0][n]}`, `merge_order()（子 → 親の順）：${order.map(([l, k, r]) => `[${l}, ${k}) + [${k}, ${r})`).join(" → ") || "なし"}。`);
    return {steps, answers: {}, result: {value: dp[0][n], merge_order: order.map(([l, k, r]) => `(${l}, ${k}, ${r})`).join(" ") || "なし"}, raw: {value: dp[0][n], order}};
  }

  const MODELS = {bit_parallel_lcs: bitParallelLcs, myers_edit_distance: myersEditDistance, optimal_solution_count: optimalSolutionCount,
    knapsack_reconstruction: knapsackReconstruction, small_weight_knapsack: smallWeightKnapsack, branch_bound_knapsack: branchBoundKnapsack,
    knuth_optimization: knuthOptimization};
  // ---- 行列の最小値の位置を探す部品（monotone_minima.hpp・smawk.hpp・larsch.hpp）---------------
  // 値は数。C++ の nullopt・「j > i は全部より大きい」は Infinity で表す（Infinity < Infinity は偽で、C++ の比較と同じ）
  const INF = Infinity;
  const show = x => (x === INF ? "∞" : x);
  // 最左の最小の位置
  const leftmostArgmin = (rows, cols, get) => range(0, rows).map(r => { let best = 0; for (let c = 1; c < cols; ++c) if (get(r, c) < get(r, best)) best = c; return cols ? best : -1; });
  // monotone_minima：log(row, left, right, best) を呼び出しの順に記録する
  function monotoneMinimaEngine(rows, cols, get, log) {
    const answer = range(0, rows).map(() => -1);
    if (!rows || !cols) return answer;
    const solve = (top, bottom, left, right) => {
      if (top >= bottom) return;
      const row = top + Math.floor((bottom - top) / 2);
      let best = left;
      for (let col = left + 1; col < right; ++col) if (get(row, col) < get(row, best)) best = col;
      answer[row] = best;
      log(row, left, right, best, answer.slice());
      solve(top, row, left, best + 1); solve(row + 1, bottom, best, right);
    };
    solve(0, rows, 0, cols);
    return answer;
  }
  // SMAWK：log({kind: "reduce" | "row", rows, columns, reduced?, row?, from?, to?, best?}, answer)
  function smawkEngine(rows, cols, get, log) {
    const answer = range(0, rows).map(() => -1);
    if (!rows || !cols) return answer;
    const solve = (r, c) => {
      if (!r.length) return;
      const reduced = [];
      for (const col of c) {
        while (reduced.length && get(r[reduced.length - 1], col) < get(r[reduced.length - 1], reduced[reduced.length - 1])) reduced.pop();
        if (reduced.length < r.length) reduced.push(col);
      }
      log({kind: "reduce", rows: r.slice(), columns: c.slice(), reduced: reduced.slice()}, answer.slice());
      const odd = [];
      for (let i = 1; i < r.length; i += 2) odd.push(r[i]);
      solve(odd, reduced);
      let start = 0;
      for (let i = 0; i < r.length; i += 2) {
        let end = reduced.length - 1;
        if (i + 1 < r.length) { end = start; while (reduced[end] !== answer[r[i + 1]]) ++end; }
        let best = reduced[start];
        for (let j = start + 1; j <= end; ++j) if (get(r[i], reduced[j]) < get(r[i], best)) best = reduced[j];
        answer[r[i]] = best;
        log({kind: "row", rows: r.slice(), row: r[i], candidates: reduced.slice(start, end + 1), best}, answer.slice());
        start = end;
      }
    };
    solve(range(0, rows), range(0, cols));
    return answer;
  }
  // LARSCH（noshi91 の行・列の縮約）。f の呼び出しは base の f（evaluated に記録）を通る
  function larschEngine(n, f) {
    const evaluated = [];
    const base = (i, j) => { evaluated.push([i, j]); return f(i, j); };
    function Row(count) { this.n = count; this.current = 0; this.state = 0; this.child = Math.floor(count / 2) ? new Column(Math.floor(count / 2)) : null; }
    Row.prototype.bind = function (fn) { this.f = fn; if (this.child) this.child.bind((i, j) => fn(2 * i + 1, j)); };
    Row.prototype.next = function () {
      const i = this.current++;
      if (i % 2) return this.f(i, i) < this.f(i, this.state) ? i : this.state;
      const previous = this.state;
      this.state = i + 1 === this.n ? this.n - 1 : this.child.next();
      let answer = previous;
      for (let j = previous + 1; j <= this.state; ++j) if (this.f(i, j) < this.f(i, answer)) answer = j;
      return answer;
    };
    function Column(count) { this.n = count; this.current = 0; this.columns = []; this.child = new Row(count); }
    Column.prototype.bind = function (fn) { this.f = fn; this.child.bind((i, j) => fn(i, this.columns[j])); };
    Column.prototype.next = function () {
      const i = this.current++;
      const insert = column => {
        while (this.columns.length !== i && this.f(this.columns.length - 1, column) < this.f(this.columns.length - 1, this.columns[this.columns.length - 1])) this.columns.pop();
        if (this.columns.length !== this.n) this.columns.push(column);
      };
      if (i === 0) insert(0); else { insert(2 * i - 1); insert(2 * i); }
      return this.columns[this.child.next()];
    };
    if (n < 0) fail("n が負です（Larsch は invalid_argument を投げます）。");
    const root = new Row(n);
    root.bind(base);
    let current = 0;
    return {
      evaluated,
      next() { if (current === n) fail("すべての行を出し終えています（next_argmin は out_of_range を投げます）。"); ++current; return root.next(); },
      // 入れ子の Row・Column の様子（上から順に）
      levels() {
        const out = [];
        for (let x = root, depth = 0; x; ++depth) {
          if (x instanceof Row) { out.push([depth, "Row", x.n, x.current, `state = ${x.state}`]); x = x.child; }
          else { out.push([depth, "Column", x.n, x.current, `columns = ${vec(x.columns)}`]); x = x.child; }
        }
        return out;
      },
    };
  }
  // 行列の入力（monotone_minima・SMAWK 用）と、単調性の注意
  function matrixInput(input, name = "行列") {
    const a = matrixOf(input, "matrix", {maxRows: 6, maxCols: 8, minRows: 0, name});
    return {a, rows: a.length, cols: a.length ? a[0].length : 0};
  }
  const matrixGrid = (title, a, {hot = [], marks = null, rowLabels} = {}) =>
    grid(title, a.map((row, r) => row.map((x, c) => (marks && marks[r] === c ? `[${show(x)}]` : show(x)))), {rowLabels: rowLabels || a.map((_, r) => `行 ${r}`), colLabels: (a[0] || []).map((_, c) => `列 ${c}`), hot});

  // ---- Monotone Minima（monotone_minima.hpp）----------------------------------------------
  function monotoneMinima(input) {
    const {a, rows, cols} = matrixInput(input);
    const get = (r, c) => a[r][c];
    const truth = leftmostArgmin(rows, cols, get), monotone = truth.every((x, i) => !i || truth[i - 1] <= x);
    let hot = [], answer = range(0, rows).map(() => -1);
    const {steps, emit} = recorder(() => ({
      state: {answer: vec(answer)},
      panels: [matrixGrid("行列（[ ] は決まった最小の位置、色は今回比べたマス）", a, {hot, marks: answer}), strip("answer（各行の最左の最小の位置）", answer.map(x => (x < 0 ? "—" : x)))]}));
    emit("真ん中の行から探す", `${rows} 行 × ${cols} 列。行の最左の最小の位置が下の行ほど右（単調非減少）なら、真ん中の行の位置 best で上下を分けられます。${monotone ? "" : "この行列は単調ではありません（C++ は確かめず、各行の最小とは限らない位置を返します）。"}`, -1);
    monotoneMinimaEngine(rows, cols, get, (row, left, right, best, now) => {
      answer = now; hot = range(left, right).map(c => [row, c]);
      emit(`行 ${row}：列 [${left}, ${right}) を見て ${best}`, `最小 ${a[row][best]}（同じなら左）。上の行は列 [${left}, ${best + 1})、下の行は列 [${best}, ${right}) だけを探します。`);
    });
    hot = [];
    emit(`monotone_minima = ${vec(answer)}`, `${monotone ? "各行の最左の最小の位置です。" : `単調でないので、本当の最左の最小 ${vec(truth)} と違う行があります。`}比べた回数は O(rows + cols log rows)。`);
    return {steps, answers: {}, result: {answer: vec(answer)}, raw: {answer}};
  }

  // ---- SMAWK（smawk.hpp）---------------------------------------------------------------
  function smawk(input) {
    const {a, rows, cols} = matrixInput(input);
    const get = (r, c) => a[r][c];
    const truth = leftmostArgmin(rows, cols, get);
    let hot = [], answer = range(0, rows).map(() => -1), note = null;
    const {steps, emit} = recorder(() => ({
      state: {answer: vec(answer)},
      panels: [matrixGrid("行列（[ ] は決まった最小の位置、色はいま見ている行・列）", a, {hot, marks: answer}), strip("answer", answer.map(x => (x < 0 ? "—" : x))),
        ...(note ? [table("いまの部分問題", ["行", "列", "REDUCE で残った列"], [note])] : [])]}));
    emit("SMAWK を始める", `${rows} 行 × ${cols} 列。全単調（どの 2×2 でも最小の位置が逆向きにならない）なら、REDUCE で列を行の数まで減らし、奇数番目の行を再帰で解いてから、偶数番目の行を間の範囲だけで決めます。`, -1);
    smawkEngine(rows, cols, get, (e, now) => {
      answer = now;
      if (e.kind === "reduce") {
        note = [list(e.rows), list(e.columns), list(e.reduced)];
        hot = e.rows.flatMap(r => e.reduced.map(c => [r, c]));
        emit(`REDUCE：行 ${list(e.rows)}`, `列 ${list(e.columns)} を左から見て、スタックの末尾の列が「スタックの長さ番目の行」で負ける間は取り除きます。残った列 ${list(e.reduced)}（行の数以下）の中に、どの行の最左の最小もあります。次は奇数番目の行だけで再帰します。`);
      } else {
        hot = e.candidates.map(c => [e.row, c]);
        emit(`行 ${e.row}：列 ${list(e.candidates)} から ${e.best}`, "偶数番目の行は、上下の奇数番目の行の答えの間だけを調べます（同じなら左）。");
      }
    });
    hot = []; note = null;
    const ok = answer.every((x, i) => x === truth[i]);
    emit(`smawk = ${vec(answer)}`, ok ? "各行の最左の最小の位置です。比べた回数は O(rows + cols)。" : `全単調でないので、本当の最左の最小 ${vec(truth)} と違う行があります（C++ は確かめません）。`);
    return {steps, answers: {}, result: {answer: vec(answer)}, raw: {answer}};
  }

  // ---- LARSCH（larsch.hpp）--------------------------------------------------------------
  function larsch(input) {
    const a = matrixOf(input, "matrix", {maxRows: 7, maxCols: 7, name: "下三角の行列 f", allowNone: true});
    const n = a.length;
    a.forEach((row, i) => {
      if (row.length !== n) fail(`下三角の行列 f は ${n} 行 ${n} 列にしてください。`);
      row.forEach((x, j) => { if (j <= i && x === null) fail(`f(${i}, ${j}) は j ≤ i なので値が要ります。`); if (j > i && x !== null) fail(`f(${i}, ${j}) は j > i なので「-」（どの値より大きい）にしてください。`); });
    });
    const f = (i, j) => (j > i ? INF : a[i][j]);
    const engine = larschEngine(n, f), answers = [];
    let hot = [], from = 0;
    const {steps, emit} = recorder(() => ({
      state: {processed_rows: answers.length},
      panels: [grid("f(i, j)（j > i は ∞。[ ] は返した位置、色は今回の呼び出しで評価したマス）", range(0, n).map(i => range(0, n).map(j => (answers[i] === j ? `[${show(f(i, j))}]` : show(f(i, j))))),
        {rowLabels: range(0, n).map(i => `行 ${i}`), colLabels: range(0, n).map(j => `列 ${j}`), hot}),
        table("入れ子の Row・Column（Row は偶数行を子の答えから、Column は列を行の数まで減らす）", ["深さ", "種類", "n", "current", "中身"], engine.levels())]}));
    emit("Larsch を作る", `${n} 行。行 i は列 0〜i だけが候補です。next_argmin() を呼ぶたびに、次の行の最左の最小の位置を 1 つ返します（後の行の f は前の答えを使ってよい：オンライン）。`, -1);
    for (let i = 0; i < n; ++i) {
      from = engine.evaluated.length;
      const p = engine.next();
      answers.push(p);
      hot = engine.evaluated.slice(from).filter(([r, c]) => c <= r);
      emit(`next_argmin() = ${p}（行 ${i}）`, `この呼び出しで f を ${engine.evaluated.length - from} 回評価しました（∞ の評価も含む）。`);
    }
    hot = [];
    emit(`答え ${vec(answers)}`, `全体で f を ${engine.evaluated.length} 回評価しました（O(n)）。`);
    return {steps, answers: {}, result: {argmin: vec(answers), evaluations: engine.evaluated.length}, raw: {answers}};
  }

  // ---- Monge 最短路（monge_shortest_path.hpp・monge_shortest_path_k_edges.hpp）----------------
  // cost(i, j) = (x[j] − x[i])² + w[j]（x が小さい順なら Monge）
  function mongeCost(input) {
    const x = numbers(input, "x", 8, -20, 20, "座標 x", 1), w = numbers(input, "w", 8, 0, 99, "入る費用 w");
    if (w.length !== x.length) fail(`入る費用 w は x と同じ ${x.length} 個にしてください。`);
    x.forEach((v, i) => { if (i && x[i - 1] > v) fail("座標 x は小さい順（広義）にしてください（このコストが Monge になる条件です。C++ は確かめません）。"); });
    return {n: x.length - 1, x, w, cost: (i, j) => (x[j] - x[i]) ** 2 + w[j]};
  }
  function mongeShortestPath(input) {
    const {n, cost} = mongeCost(input);
    const distance = range(0, n + 1).map(() => 0), parent = range(0, n + 1).map(() => 0), known = range(0, n + 1).map(v => !v);
    const f = (row, column) => (column > row ? INF : distance[column] + cost(column, row + 1));
    const engine = larschEngine(n, f);
    let hot = [];
    const {steps, emit} = recorder(() => ({
      state: {distance: vec(distance.map((d, v) => (known[v] ? d : "?"))), parent: vec(parent)},
      panels: [strip("distance[v]（頂点 0 から v への最短）", distance.map((d, v) => (known[v] ? d : "?")), {hot: hot.length ? [hot[0][0] + 1] : []}),
        strip("parent[v]（最短路で v の前の頂点）", parent.map((p, v) => (v && known[v] ? p : "—"))),
        grid("候補 distance[j] + cost(j, v)（行 v・列 j。色は今回 LARSCH が評価したマス）", range(1, n + 1).map(v => range(0, n).map(j => (j < v && known[j] ? distance[j] + cost(j, v) : ""))),
          {rowLabels: range(1, n + 1).map(v => `v=${v}`), colLabels: range(0, n).map(j => `j=${j}`), hot: hot.map(([r, c]) => [r, c])})]}));
    emit("頂点 0 から", `頂点 0〜${n}、i < j のすべてに辺 cost(i, j) = (x[j] − x[i])² + w[j]。LARSCH に「行 v − 1・列 j = distance[j] + cost(j, v)」を渡し、v = 1, 2, … の順に最良の前の頂点を求めます。`, -1);
    for (let v = 1; v <= n; ++v) {
      const from = engine.evaluated.length, p = engine.next();
      parent[v] = p; distance[v] = distance[p] + cost(p, v); known[v] = true;
      hot = engine.evaluated.slice(from).filter(([r, c]) => c <= r);
      emit(`distance[${v}] = ${distance[v]}（前は ${p}）`, `next_argmin() が ${p} を返しました。distance[${p}] + cost(${p}, ${v}) = ${distance[p]} + ${cost(p, v)}。`);
    }
    const path = [];
    for (let v = n; ; v = parent[v]) { path.push(v); if (v === 0) break; }
    path.reverse();
    hot = [];
    emit(`distance[${n}] = ${distance[n]}`, `path_to(${n}) = ${vec(path)}（parent を 0 までたどる）。`);
    return {steps, answers: {}, result: {distance: distance[n], path: vec(path)}, raw: {distance, parent, path}};
  }
  function mongeShortestPathKEdges(input) {
    const {n, cost} = mongeCost(input), k = integer(input.k, -1, 8, "辺の数 k ");
    if (k < 0) fail("k が負です（C++ は invalid_argument を投げます）。");
    const table2 = [], parentRows = [];
    let hot = [], stageNow = 0;
    const {steps, emit} = recorder(() => ({
      state: {stage: stageNow},
      panels: [grid("dp[s][v]（ちょうど s 本の辺で 0 から v へ行く最小。空欄は使わない）", table2.map(r => r.map(x => (x === null ? "" : x))),
        {rowLabels: table2.map((_, s) => `s=${s + 1}`), colLabels: range(0, n + 1).map(v => `v=${v}`), hot}),
        grid("parent[s][v]", parentRows.map(r => r.map(x => (x < 0 ? "" : x))), {rowLabels: parentRows.map((_, s) => `s=${s + 1}`), colLabels: range(0, n + 1).map(v => `v=${v}`)})]}));
    if (k > n || (k === 0 && n)) {
      emit("nullopt", `${k > n ? `k = ${k} が頂点の数の差 n = ${n} より大きい` : "k = 0 で n > 0"}ので、ちょうど k 本では行けません。`, -1);
      return {steps, answers: {}, result: {cost: "nullopt"}, raw: null};
    }
    if (k === 0) {
      emit("k = 0・n = 0", "辺を使わず頂点 0 にいるので、費用 0・頂点列 {0} です。", -1);
      return {steps, answers: {}, result: {cost: 0, vertices: vec([0])}, raw: {cost: 0, vertices: [0]}};
    }
    let previous = range(0, n + 1).map(() => 0);
    const parent = range(0, k + 1).map(() => range(0, n + 1).map(() => -1));
    for (let v = 1; v <= n; ++v) { previous[v] = cost(0, v); parent[1][v] = 0; }
    stageNow = 1; table2.push(range(0, n + 1).map(v => (v >= 1 ? previous[v] : null))); parentRows.push(parent[1].slice());
    hot = range(1, n + 1).map(v => [0, v]);
    emit("1 本目：dp[1][v] = cost(0, v)", "1 本なら 0 から直接行くだけです。", -1);
    for (let stage = 2; stage <= k; ++stage) {
      const size = n - stage + 1;
      const get = (row, column) => { const v = stage + row, p = stage - 1 + column; return p >= v ? INF : previous[p] + cost(p, v); };
      const minima = smawkEngine(size, size, get, () => {});
      const next = range(0, n + 1).map(() => 0);
      for (let row = 0; row < size; ++row) { const v = stage + row, p = stage - 1 + minima[row]; parent[stage][v] = p; next[v] = previous[p] + cost(p, v); }
      previous = next; stageNow = stage;
      table2.push(range(0, n + 1).map(v => (v >= stage ? previous[v] : null))); parentRows.push(parent[stage].slice());
      hot = range(stage, n + 1).map(v => [stage - 1, v]);
      emit(`${stage} 本目：SMAWK で ${size} 行`, `行 v = ${stage}〜${n}、列 p = ${stage - 1}〜${n - 1} の行列 dp[${stage - 1}][p] + cost(p, v)（p ≥ v は ∞）の各行の最小を SMAWK で求めます（Monge なので全単調）。`);
    }
    const vertices = [n];
    let v = n;
    for (let stage = k; stage > 0; --stage) { v = parent[stage][v]; vertices.push(v); }
    vertices.reverse();
    hot = [[k - 1, n]];
    emit(`cost = ${previous[n]}`, `parent を k 段さかのぼって頂点列 ${vec(vertices)}（${k} 本の辺）。`);
    return {steps, answers: {}, result: {cost: previous[n], vertices: vec(vertices)}, raw: {cost: previous[n], vertices}};
  }

  // ---- Monge 行列の min-plus 積（monge_matrix_product.hpp）--------------------------------
  function mongeMatrixProduct(input) {
    const A = matrixOf(input, "a", {maxRows: 4, maxCols: 5, name: "行列 A"}), B = matrixOf(input, "b", {maxRows: 5, maxCols: 5, name: "行列 B"});
    const rows = A.length, inner = A.length ? A[0].length : B.length, cols = B.length ? B[0].length : 0;
    if (A.length && B.length !== inner) fail(`B の行の数を A の列の数 ${inner} にそろえてください。`);
    const monge = range(0, Math.max(0, B.length - 1)).every(k => range(0, Math.max(0, cols - 1)).every(j => B[k][j] + B[k + 1][j + 1] <= B[k][j + 1] + B[k + 1][j]));
    const value = range(0, rows).map(() => range(0, cols).map(() => null)), argmin = range(0, rows).map(() => range(0, cols).map(() => -1));
    let hot = [], at = -1;
    const {steps, emit} = recorder(() => ({
      state: {row: at},
      panels: [matrixGrid("A", A, {hot: at >= 0 ? range(0, inner).map(k => [at, k]) : [], rowLabels: A.map((_, i) => `i=${i}`)}),
        matrixGrid("B（Monge）", B, {rowLabels: B.map((_, k) => `k=${k}`)}),
        grid("C[i][j] = min_k A[i][k] + B[k][j]（下は最左の k）", value.map((row, i) => row.map((x, j) => (x === null ? "" : `${x}（k=${argmin[i][j]}）`))), {rowLabels: value.map((_, i) => `i=${i}`), colLabels: range(0, cols).map(j => `j=${j}`), hot})]}));
    emit("A の行ごとに SMAWK", `C は ${rows} × ${cols}。A の行 i を固定すると、行 j・列 k の行列 A[i][k] + B[k][j] は B が Monge なので全単調です。${monge ? "" : "この B は Monge ではありません（C++ は確かめず、最小とは限らない k を返します）。"}`, -1);
    if (inner) for (let i = 0; i < rows; ++i) {
      const get = (j, k) => A[i][k] + B[k][j];
      argmin[i] = smawkEngine(cols, inner, get, () => {});
      for (let j = 0; j < cols; ++j) value[i][j] = get(j, argmin[i][j]);
      at = i; hot = range(0, cols).map(j => [i, j]);
      emit(`行 i = ${i}`, `SMAWK で各 j の最左の k を求め、C[${i}][j] = ${list(value[i])}。`);
    }
    at = -1; hot = [];
    emit("min-plus 積", inner ? "A の行ごとに O(inner + cols) 回の評価です。" : "内側の次元が 0 なので、C はすべて nullopt です。");
    return {steps, answers: {}, result: {value: value.map(r => r.map(opt).join(" ")).join(" / ") || "（空）", argmin: argmin.map(r => r.join(" ")).join(" / ") || "（空）"}, raw: {value, argmin}};
  }

  // ---- Min-Plus 畳み込み（min_plus_convolution.hpp）----------------------------------------
  const convex = xs => xs.every((x, i) => i < 1 || i + 1 >= xs.length || xs[i - 1] + xs[i + 1] >= 2 * x);
  const concave = xs => xs.every((x, i) => i < 1 || i + 1 >= xs.length || xs[i - 1] + xs[i + 1] <= 2 * x);
  function minPlusConvolution(input) {
    const kind = choice(input, "kind", ["arbitrary_convex", "convex_arbitrary", "convex_convex", "arbitrary_concave", "concave_arbitrary", "concave_concave", "max_plus_concave_concave"], "組み合わせ");
    let a = numbers(input, "a", 7, -99, 99, "列 a"), b = numbers(input, "b", 7, -99, 99, "列 b");
    const need = {arbitrary_convex: [null, convex], convex_arbitrary: [convex, null], convex_convex: [convex, convex], arbitrary_concave: [null, concave],
      concave_arbitrary: [concave, null], concave_concave: [concave, concave], max_plus_concave_concave: [concave, concave]}[kind];
    const broken = [["a", a, need[0]], ["b", b, need[1]]].filter(([, xs, test]) => test && !test(xs)).map(([name, , test]) => `${name} は${test === convex ? "凸" : "凹"}ではありません`);
    const swapped = kind === "convex_arbitrary" || kind === "concave_arbitrary";
    const oa = a, ob = b;
    if (swapped) [a, b] = [b, a];
    const n = a.length, m = b.length, max = kind === "max_plus_concave_concave";
    const c = range(0, n && m ? n + m - 1 : 0).map(() => null);
    let hot = [], extra = null;
    const {steps, emit} = recorder(() => ({
      state: {c: vec(c.map(opt))},
      panels: [grid(`a[i] + b[j]（行 i・列 j。反対角線 i + j = k の${max ? "最大" : "最小"}が c[k]）`, range(0, n).map(i => range(0, m).map(j => a[i] + b[j])), {rowLabels: range(0, n).map(i => `a[${i}]=${a[i]}`), colLabels: range(0, m).map(j => `b[${j}]=${b[j]}`), hot}),
        strip("c", c.map(opt)), ...(extra ? [extra] : [])]}));
    emit(`${kind.replace(/_/g, " ")}`, `${swapped ? "C++ は a と b を入れ替えて呼びます（以下の a・b は入れ替えた後）。" : ""}${broken.length ? `${broken.join("・")}（C++ は確かめず、${max ? "最大" : "最小"}とは限らない値を返します）。` : ""}`, -1);
    if (!n || !m) { emit("空", "どちらかが空なので、空の列を返します。"); return {steps, answers: {}, result: {c: "[]"}, raw: []}; }
    if (kind === "convex_convex" || max) {
      let i = 0, j = 0, k = 0;
      c[0] = a[0] + b[0]; hot = [[0, 0]];
      emit("c[0] = a[0] + b[0]", max ? "凹 + 凹 の max-plus は、傾きの大きい方へ進む merge です。" : "凸 + 凸 は、傾きの小さい方へ進む merge です（差分の列を小さい順に混ぜる）。");
      while (i + 1 < n || j + 1 < m) {
        const goI = max ? (j + 1 === m || (i + 1 < n && a[i] + b[j + 1] < a[i + 1] + b[j])) : (j + 1 === m || (i + 1 < n && a[i + 1] + b[j] < a[i] + b[j + 1]));
        if (goI) ++i; else ++j;
        c[++k] = a[i] + b[j]; hot = [[i, j]];
        emit(`c[${k}] = a[${i}] + b[${j}] = ${c[k]}`, `${goI ? "a" : "b"} の方を 1 つ進めました。`);
      }
    } else if (kind === "arbitrary_convex" || kind === "convex_arbitrary") {
      const solve = (top, bottom, left, right) => {
        if (top >= bottom) return;
        const k = top + Math.floor((bottom - top) / 2), lo = Math.max(left, k - m + 1), hi = Math.min(right, k + 1);
        let best = lo, value = a[lo] + b[k - lo];
        for (let i = lo + 1; i < hi; ++i) { const v = a[i] + b[k - i]; if (v < value) { value = v; best = i; } }
        c[k] = value; hot = range(lo, hi).map(i => [i, k - i]);
        emit(`c[${k}] = ${value}（i = ${best}）`, `反対角線 k = ${k} の i ∈ [${lo}, ${hi}) を見ます。b が凸だと最良の i は k について単調なので、左の k は i ≤ ${best}、右の k は i ≥ ${best} だけを探します。`);
        solve(top, k, left, best + 1); solve(k + 1, bottom, best, right);
      };
      solve(0, n + m - 1, 0, n);
    } else if (kind === "concave_concave") {
      for (let k = 0; k < n + m - 1; ++k) {
        const left = k < m ? 0 : k - m + 1, right = Math.min(k, n - 1);
        c[k] = Math.min(a[left] + b[k - left], a[right] + b[k - right]); hot = [[left, k - left], [right, k - right]];
        emit(`c[${k}] = ${c[k]}`, `凹 + 凹 では反対角線の最小は両端のどちらか：i = ${left} と i = ${right} だけを比べます。`);
      }
    } else {
      // arbitrary_concave：a を b の長さ以下のブロックに分け、前後の部分包絡を使う
      const filled = c.map(() => false), reversedB = b.slice().reverse();
      const half = (part, kernel, label, offset) => {
        const envelope = [], values = [];
        const value = (row, col) => part[col] + kernel[row - col];
        for (let row = 0; row < m; ++row) {
          while (envelope.length && envelope[0][1] < row) envelope.shift();
          if (row < part.length) {
            while (envelope.length && !(value(envelope[0][1], envelope[0][0]) < value(envelope[0][1], row))) envelope.shift();
            if (!envelope.length) envelope.unshift([row, m - 1]);
            else { let lo = row, hi = envelope[0][1]; while (lo < hi) { const mid = lo + Math.floor((hi - lo) / 2); if (value(mid, envelope[0][0]) < value(mid, row)) hi = mid; else lo = mid + 1; } if (lo > row) envelope.unshift([row, lo - 1]); }
          }
          values.push(value(row, envelope[0][0]));
          extra = table(`${label}の部分包絡（列 = ブロック内の位置、受け持つ行の終わり）`, ["列", "行の終わり"], envelope.map(([col, end]) => [col, end]));
          hot = [offset(row, envelope[0][0])];
          emit(`${label}：行 ${row} → ${values[row]}`, `包絡の先頭の列 ${envelope[0][0]} が行 ${row} の最小です。新しい列は、先頭の列に勝ち始める行を二分探索して前に積みます（b が凹なので勝ち負けが 1 回だけ入れ替わる）。`);
        }
        return values;
      };
      for (let start = 0; start < n; start += m) {
        const length = Math.min(m, n - start), part = a.slice(start, start + length);
        const left = half(part, b, `ブロック [${start}, ${start + length}) の前半`, (row, col) => [start + col, row - col]);
        const rev = part.slice().reverse();
        const right = half(rev, reversedB, `ブロック [${start}, ${start + length}) の後半`, (row, col) => [start + length - 1 - col, m - 1 - (row - col)]);
        const save = (index, v) => { if (!filled[index] || v < c[index]) { filled[index] = true; c[index] = v; } };
        for (let k = 0; k < m; ++k) { save(start + k, left[k]); save(start + length + m - 2 - k, right[k]); }
        extra = null; hot = [];
        emit(`ブロック [${start}, ${start + length}) を c に書く`, "前半は c[start + k]、後半は c[start + length + m − 2 − k] の候補です。小さい方を残します。");
      }
    }
    extra = null; hot = [];
    emit(`${max ? "max" : "min"}_plus_convolution = ${vec(c)}`, `c[k] = ${max ? "max" : "min"}_{i + j = k} (a[i] + b[j])。`);
    return {steps, answers: {}, result: {c: vec(c)}, raw: c, inputs: {a: oa, b: ob}};
  }

  // ---- Aliens Trick / WQS 二分探索（aliens_trick.hpp）---------------------------------------
  function aliensTrick(input) {
    const F = numbers(input, "f", 9, -99, 99, "F(0), F(1), …", 1), k = integer(input.k, -1, 9, "個数 k "), low = integer(input.low, -99, 99, "罰則の下限 low "), high = integer(input.high, -99, 99, "罰則の上限 high ");
    if (k < 0 || low > high) fail("k が負か low > high です（aliens_trick は invalid_argument を投げます）。");
    const calls = [];
    let current = null;
    const oracle = p => {
      let best = {value: 1000000, count: 0};
      F.forEach((v, j) => { const value = v + p * j; if (value <= best.value) best = {value, count: j}; });
      calls.push([p, best.value, best.count]); current = p;
      return best;
    };
    const {steps, emit} = recorder(() => ({
      state: {},
      panels: [table("oracle(p) = min_k F(k) + p·k（同じ値なら個数の多い方）", ["p", "value", "count"], calls, {hot: calls.length ? [calls.length - 1] : []}),
        ...(current !== null ? [grid(`p = ${current} のときの F(k) + p·k`, [F.map((v, j) => v + current * j)], {rowLabels: ["値"], colLabels: F.map((_, j) => `k=${j}`), hot: [[0, calls[calls.length - 1][2]]]})] : [])]}));
    emit("罰則 p を足した最適化", `F が離散凸なら、罰則 p を大きくするほど選ぶ個数が減ります。count ≥ ${k} になる最大の p を二分探索し、value − p·${k} を返します。`, -1);
    const first = oracle(low), last = oracle(high);
    emit(`oracle(low = ${low})・oracle(high = ${high})`, `count はそれぞれ ${first.count} と ${last.count}。`);
    if (first.count < k || last.count > k) {
      emit("nullopt", `${first.count < k ? `low でも ${k} 個に届かない` : `high でも ${k} 個より多い`}ので、範囲の中に答えがありません。`);
      return {steps, answers: {}, result: {value: "nullopt"}, raw: null};
    }
    if (last.count === k) {
      const value = last.value - high * k;
      emit(`value = ${value}`, `high で count = ${k} なので、${last.value} − ${high}·${k} = ${value}。`);
      return {steps, answers: {}, result: {value, penalty: high, relaxed: `${last.value}（count ${last.count}）`}, raw: {value, penalty: high}};
    }
    let lo = low, hi = high;
    while (lo < hi) {
      const distance = hi - lo, middle = lo + Math.floor(distance / 2) + (distance % 2);
      const r = oracle(middle);
      if (r.count >= k) lo = middle; else hi = middle - 1;
      emit(`oracle(${middle})：count ${r.count}`, `${r.count >= k ? `${k} 個以上なので low = ${middle}` : `${k} 個未満なので high = ${middle - 1}`}。範囲は [${lo}, ${hi}]。`);
    }
    const r = oracle(lo), value = r.value - lo * k;
    emit(`value = ${value}`, `p = ${lo} で oracle をもう一度呼び、${r.value} − ${lo}·${k} = ${value}。`);
    return {steps, answers: {}, result: {value, penalty: lo, relaxed: `${r.value}（count ${r.count}）`}, raw: {value, penalty: lo}};
  }

  // ---- 分割統治 DP（divide_conquer_dp.hpp）--------------------------------------------------
  function divideConquerDp(input) {
    const a = numbers(input, "a", 8, 0, 20, "値 a"), groups = integer(input.groups, 0, 4, "区間の数 ");
    const n = a.length, prefix = [0];
    a.forEach((x, i) => prefix.push(prefix[i] + x));
    const cost = (l, r) => (prefix[r] - prefix[l]) ** 2;
    const dp = [range(0, n + 1).map(r => (r ? null : 0))], parent = [range(0, n + 1).map(() => -1)];
    let hot = [], candidates = null, stage = 0;
    const {steps, emit} = recorder(() => ({
      state: {stage},
      panels: [grid("dp[k][r]（[0, r) をちょうど k 個の区間に分ける最小。— は不可能）", dp.map(row => row.map(opt)), {rowLabels: dp.map((_, k) => `k=${k}`), colLabels: range(0, n + 1).map(r => `r=${r}`), hot: hot.length ? hot.map(([r]) => [dp.length - 1, r + 1]).slice(0, 1) : []}),
        ...(candidates ? [grid(`候補 dp[${stage - 1}][l] + cost(l, r)（行 r・列 l。∞ は l ≥ r か不可能。色は今回比べたマス）`, candidates, {rowLabels: range(1, n + 1).map(r => `r=${r}`), colLabels: range(0, n).map(l => `l=${l}`), hot})] : [])]}));
    emit("dp[0][0] = 0", `cost(l, r) = (a[l] + … + a[r − 1])²。段ごとに next[r] = min_l previous[l] + cost(l, r) を monotone minima で求めます（最左の l が r について単調）。`, -1);
    for (let k = 0; k < groups; ++k) {
      const previous = dp[dp.length - 1];
      const get = (row, l) => { const r = row + 1; return l >= r || previous[l] === null ? INF : previous[l] + cost(l, r); };
      stage = k + 1;
      candidates = range(0, n).map(row => range(0, n).map(l => show(get(row, l))));
      const values = range(0, n + 1).map(() => null), par = range(0, n + 1).map(() => -1);
      dp.push(values); parent.push(par);
      const best = monotoneMinimaEngine(n, n, get, (row, left, right, b) => {
        hot = range(left, right).map(l => [row, l]);
        const v = get(row, b);
        values[row + 1] = v === INF ? null : v; if (v !== INF) par[row + 1] = b;
        emit(`k = ${k + 1}・r = ${row + 1}：l = ${b}`, `l ∈ [${left}, ${right}) を比べ、${v === INF ? "どれも不可能（nullopt）" : `dp = ${v}`}。上の r は l ≤ ${b}、下の r は l ≥ ${b} だけを探します。`);
      });
      for (let r = 1; r <= n; ++r) { const v = get(r - 1, best[r - 1]); values[r] = v === INF ? null : v; par[r] = v === INF ? -1 : best[r - 1]; }
    }
    candidates = null; hot = [];
    const final = dp[groups][n];
    let parts = null;
    if (final !== null) { parts = []; let end = n; for (let k = groups; k > 0; --k) { const l = parent[k][end]; parts.push([l, end]); end = l; } parts.reverse(); }
    emit(`dp[${groups}][${n}] = ${opt(final)}`, parts ? `partitions(${groups}, ${n}) = ${parts.map(([l, r]) => `[${l}, ${r})`).join(" ")}。` : "ちょうどその個数には分けられません（partitions は nullopt）。");
    return {steps, answers: {}, result: {value: opt(final), partitions: parts ? parts.map(([l, r]) => `${l}:${r}`).join(" ") : "nullopt"}, raw: {value: final, parts}};
  }

  // ---- 動的な有限状態 DP（dynamic_finite_state_dp.hpp）---------------------------------------
  const matrixText = m => m.map(row => row.map(x => (x === null ? "-" : x)).join(" ")).join(" / ");
  function parseMatrix(s, states, what) {
    const rows = String(s).trim().split("/").map(r => r.trim().split(/[\s,]+/).filter(Boolean));
    if (rows.length !== states || rows.some(r => r.length !== states)) fail(`${what}は ${states} × ${states}（行を「/」で区切る）にしてください（C++ は invalid_argument を投げます）。`);
    return rows.map(r => r.map(x => { if (x === "-") return null; const v = Number(x); if (!Number.isInteger(v) || v < -99 || v > 99) fail(`${what}の値は −99〜99 の整数か「-」にしてください。`); return v; }));
  }
  function dynamicFiniteStateDp(input) {
    const states = integer(input.states, 1, 3, "状態数 ");
    const raw = input.transitions || [];
    if (!Array.isArray(raw) || raw.length > 6) fail("遷移の行列は 0〜6 個にしてください。");
    const transitions = raw.map((s, i) => parseMatrix(s, states, `${i + 1} 番目の行列`));
    const ops = readOps(input, {set: ["int", "str"], product: ["int", "int"], all_product: [], restore: ["int", "int", "int", "int"]}, 8);
    const size = transitions.length;
    let base = 1; while (base < size) base *= 2;
    const identity = () => range(0, states).map(i => range(0, states).map(j => (i === j ? 0 : null)));
    const multiply = (a, b) => {
      const c = range(0, states).map(() => range(0, states).map(() => null));
      for (let i = 0; i < states; ++i) for (let k = 0; k < states; ++k) if (a[i][k] !== null) for (let j = 0; j < states; ++j) if (b[k][j] !== null) {
        const v = a[i][k] + b[k][j]; if (c[i][j] === null || v < c[i][j]) c[i][j] = v;
      }
      return c;
    };
    const tree = range(0, 2 * base).map(() => identity());
    for (let i = 0; i < size; ++i) tree[base + i] = transitions[i];
    for (let i = base - 1; i; --i) tree[i] = multiply(tree[2 * i], tree[2 * i + 1]);
    const answers = {};
    let hot = new Set(), restoreRows = null;
    const nodeRange = v => { let l = v, r = v + 1; while (l < base) { l *= 2; r *= 2; } return [l - base, r - base]; };
    const {steps, emit} = recorder(() => ({
      state: {all_product: matrixText(tree[1])},
      panels: [{title: "セグメント木の節（区間の行列の min-plus 積。行列は「行 / 行」、- は遷移なし）", levels: {cols: Math.max(1, base), rows: (() => {
        const out = [];
        for (let level = 1; level <= base; level *= 2) out.push(range(level, 2 * level).map(v => { const [l, r] = nodeRange(v); return {start: l, span: r - l, range: `節 ${v}：[${l}, ${Math.min(r, size)})`, value: matrixText(tree[v]), state: hot.has(v) ? "now" : l >= size ? "outside" : ""}; }));
        return out;
      })()}},
        ...(restoreRows ? [table("restore の DP（位置ごとの dp と親）", ["位置", "dp", "parent"], restoreRows)] : [])]}));
    hot = new Set(range(1, base));
    emit("木を作る", `位置 ${size} 個、状態 ${states} 個。葉に遷移の行列を置き、子の積 tree[2v] ⊗ tree[2v + 1] を親にします（⊗ は (min, +) の積。空の位置は単位行列）。`, -1);
    ops.forEach((op, k) => {
      const [name, ...args] = op;
      hot = new Set(); restoreRows = null;
      if (name === "set") {
        const [p, s] = args;
        if (p < 0 || p >= size) fail(`${k + 1} 番目の操作：位置 ${p} が範囲外です（set は out_of_range を投げます）。`);
        const m = parseMatrix(s, states, `${k + 1} 番目の操作の行列`);
        let node = base + p; tree[node] = m; hot.add(node);
        while (node > 1) { node = Math.floor(node / 2); tree[node] = multiply(tree[2 * node], tree[2 * node + 1]); hot.add(node); }
        emit(`set(${p}, ${matrixText(m)})`, "葉を置き換え、根までの節を積で作り直します。", k);
      } else if (name === "all_product") {
        answers[k] = matrixText(tree[1]); hot.add(1);
        emit(`all_product() = ${answers[k]}`, "根の行列です。[i][j] が状態 i から j への最小費用です。", k);
      } else if (name === "product") {
        let [l, r] = args;
        if (l < 0 || l > r || r > size) fail(`${k + 1} 番目の操作：範囲 [${l}, ${r}) が不正です（product は out_of_range を投げます）。`);
        let left = identity(), right = identity();
        for (l += base, r += base; l < r; l = Math.floor(l / 2), r = Math.floor(r / 2)) {
          if (l & 1) { hot.add(l); left = multiply(left, tree[l++]); }
          if (r & 1) { hot.add(--r); right = multiply(tree[r], right); }
        }
        answers[k] = matrixText(multiply(left, right));
        emit(`product(${args[0]}, ${args[1]}) = ${answers[k]}`, "区間を覆う節を左右から順に掛けます（積の順は変えない）。", k);
      } else {
        const [l, r, source, target] = args;
        if (l < 0 || l > r || r > size) fail(`${k + 1} 番目の操作：範囲 [${l}, ${r}) が不正です（restore は out_of_range を投げます）。`);
        if (source < 0 || source >= states || target < 0 || target >= states) fail(`${k + 1} 番目の操作：状態が範囲外です（restore は out_of_range を投げます）。`);
        let dp = range(0, states).map(s => (s === source ? 0 : null));
        const parentRows = [];
        restoreRows = [[l, vec(dp.map(opt)), ""]];
        for (let p = l; p < r; ++p) {
          const next = range(0, states).map(() => null), par = range(0, states).map(() => -1), m = tree[base + p];
          for (let i = 0; i < states; ++i) if (dp[i] !== null) for (let j = 0; j < states; ++j) if (m[i][j] !== null) { const v = dp[i] + m[i][j]; if (next[j] === null || v < next[j]) { next[j] = v; par[j] = i; } }
          dp = next; parentRows.push(par); restoreRows.push([p + 1, vec(dp.map(opt)), vec(par)]);
          hot.add(base + p);
        }
        if (dp[target] === null) answers[k] = "nullopt";
        else {
          const path = [target]; let t = target;
          for (let p = r - l - 1; p >= 0; --p) { t = parentRows[p][t]; path.push(t); }
          path.reverse();
          answers[k] = `${dp[target]}: ${path.join(" ")}`;
        }
        emit(`restore(${l}, ${r}, ${source}, ${target}) = ${answers[k]}`, "復元だけは葉を左から順に DP し、親をたどります（O((r − l)·状態数²)）。", k);
      }
    });
    return {steps, answers, result: {all_product: matrixText(tree[1])}, raw: {tree}};
  }

  // ---- オンライン DP の分割統治（online_offline_dp.hpp）---------------------------------------
  const MOD = 998244353;
  function onlineOfflineDp(input) {
    const initial = numbers(input, "initial", 8, 0, 99, "initial"), kernel = numbers(input, "kernel", 8, 0, 99, "kernel");
    const dp = initial.map(x => x % MOD), n = dp.length;
    let hot = [], conv = null, done = [];
    const {steps, emit} = recorder(() => ({
      state: {dp: vec(dp)},
      panels: [strip("dp（確定した位置は太字、色は今回足した位置）", dp, {hot, states: range(0, n).map(i => (done.includes(i) ? "mark" : ""))}),
        ...(conv ? [conv] : [])]}));
    emit("dp[i] = initial[i] + Σ_{j<i} dp[j]·kernel[i − j]", `998244353 を法とします。[l, r) を半分に分け、左を確定させてから、左の dp と kernel の畳み込みを右へ足し、右を解きます（CDQ）。`, -1);
    const solve = (l, r) => {
      if (r - l === 1) { done.push(l); hot = [l]; conv = null; emit(`finish(${l})：dp[${l}] = ${dp[l]} が確定`, "これより前の位置からの寄与はすべて足し終わっています。"); return; }
      if (l === r) return;
      const m = l + Math.floor((r - l) / 2);
      solve(l, m);
      const a = dp.slice(l, m), b = range(0, r - l).map(i => (i >= 1 && i < kernel.length ? kernel[i] : 0));
      const c = range(0, a.length + b.length - 1).map(() => 0);
      a.forEach((x, i) => b.forEach((y, j) => { c[i + j] = (c[i + j] + x * y) % MOD; }));
      for (let i = m; i < r; ++i) dp[i] = (dp[i] + c[i - l]) % MOD;
      hot = range(m, r);
      conv = table(`transfer(${l}, ${m}, ${r})：dp[${l}..${m}) と kernel[0..${r - l})（kernel[0] は 0）の畳み込み`, ["i", "足す値 c[i − l]"], range(m, r).map(i => [i, c[i - l]]));
      emit(`transfer(${l}, ${m}, ${r})`, `確定した dp[${l}..${m}) から dp[${m}..${r}) への寄与を、1 回の畳み込み（C++ は NTT）でまとめて足します。`);
      solve(m, r);
    };
    if (n) solve(0, n);
    hot = []; conv = null;
    emit(`dp = ${vec(dp)}`, "どの位置も、前の位置が確定してから順に確定しました（オンラインの依存を守る）。");
    return {steps, answers: {}, result: {dp: vec(dp), last: n ? dp[n - 1] : "—"}, raw: dp};
  }

  // ---- Four Russians の Boolean 行列積（four_russians.hpp）----------------------------------
  function bitsMatrix(input, key, name) {
    const rows = input[key] || [];
    if (!Array.isArray(rows) || rows.length > 6) fail(`${name}は 0〜6 行にしてください。`);
    return rows.map((row, i) => { if (typeof row !== "string" || /[^01]/.test(row) || row.length > 8) fail(`${name}の ${i + 1} 行目は 0 と 1 を 8 個までにしてください。`); return row.split("").map(Number); });
  }
  function fourRussians(input) {
    const a = bitsMatrix(input, "a", "行列 A"), b = bitsMatrix(input, "b", "行列 B");
    let blockBits = integer(input.block_bits, 0, 13, "block_bits ");
    const m = a.length, k = b.length, n = b.length ? b[0].length : 0;
    a.forEach((row, i) => { if (row.length !== k) fail(`A の ${i + 1} 行目の長さを B の行の数 ${k} にそろえてください（C++ は invalid_argument を投げます）。`); });
    b.forEach((row, i) => { if (row.length !== n) fail(`B の ${i + 1} 行目の長さがそろっていません（C++ は invalid_argument を投げます）。`); });
    if (blockBits > 12) fail("block_bits は 12 以下にしてください（C++ は invalid_argument を投げます）。");
    const auto = !blockBits;
    if (!blockBits) { blockBits = 1; while (blockBits < 12 && (1 << (blockBits + 1)) <= Math.max(m, 2)) ++blockBits; }
    const output = range(0, m).map(() => range(0, n).map(() => 0));
    let tableRows = null, hotA = [], hotOut = [], start = -1;
    const {steps, emit} = recorder(() => ({
      state: {block_bits: blockBits},
      panels: [grid("A（色は今回の塊の列）", a, {rowLabels: a.map((_, i) => `i=${i}`), colLabels: range(0, k).map(j => `k=${j}`), hot: hotA}),
        grid("B", b, {rowLabels: b.map((_, i) => `k=${i}`), colLabels: range(0, n).map(j => `j=${j}`)}),
        ...(tableRows ? [grid(`table[mask]：B の行 ${start}〜${start + tableRows.width - 1} のうち mask で選んだ行の OR`, tableRows.rows, {rowLabels: tableRows.labels, colLabels: range(0, n).map(j => `j=${j}`), hot: tableRows.hot})] : []),
        grid("出力 C = A·B（OR・AND）", output, {rowLabels: output.map((_, i) => `i=${i}`), colLabels: range(0, n).map(j => `j=${j}`), hot: hotOut})]}));
    emit("内側の次元を塊に分ける", `block_bits = ${blockBits}${auto ? "（0 を渡したので、A の行の数から自動で決めた値）" : ""}。塊ごとに、B の行の OR を全 mask について表にし、A の各行はその塊の mask で表を引いて OR します。`, -1);
    for (start = 0; start < k; start += blockBits) {
      const width = Math.min(blockBits, k - start), states = 1 << width;
      const tab = range(0, states).map(() => range(0, n).map(() => 0));
      for (let mask = 1; mask < states; ++mask) { const bit = Math.log2(mask & -mask), rest = mask & (mask - 1); tab[mask] = tab[rest].map((x, j) => x | b[start + bit][j]); }
      tableRows = {width, rows: tab, labels: range(0, states).map(s => s.toString(2).padStart(width, "0").split("").reverse().join("")), hot: []};
      hotA = range(0, m).flatMap(i => range(start, start + width).map(j => [i, j])); hotOut = [];
      emit(`塊 k = ${start}〜${start + width - 1}：表を作る`, `mask の一番下の 1 を外した表に B の行を 1 本 OR して、2^${width} = ${states} 行を作ります（mask は左から k = ${start}, ${start + 1}, … の順のビット）。`);
      for (let i = 0; i < m; ++i) {
        let mask = 0;
        for (let bit = 0; bit < width; ++bit) if (a[i][start + bit]) mask |= 1 << bit;
        output[i] = output[i].map((x, j) => x | tab[mask][j]);
        tableRows.hot = range(0, n).map(j => [mask, j]); hotA = range(start, start + width).map(j => [i, j]); hotOut = range(0, n).map(j => [i, j]);
        emit(`行 i = ${i}：mask ${tableRows.labels[mask]}`, `A[${i}] のこの塊のビットを mask にし、table[mask] を出力の行に OR します。`);
      }
    }
    tableRows = null; hotA = []; hotOut = [];
    emit("Boolean 積", `C = ${output.map(r => r.join("")).join(" / ") || "（空）"}。`);
    return {steps, answers: {}, result: {c: output.map(r => r.join("")).join(" / ") || "（空）"}, raw: output};
  }

  Object.assign(MODELS, {monotone_minima: monotoneMinima, smawk, larsch, monge_shortest_path: mongeShortestPath, monge_shortest_path_k_edges: mongeShortestPathKEdges,
    monge_matrix_product: mongeMatrixProduct, min_plus_convolution: minPlusConvolution, aliens_trick: aliensTrick, divide_conquer_dp: divideConquerDp,
    dynamic_finite_state_dp: dynamicFiniteStateDp, online_offline_dp: onlineOfflineDp, four_russians: fourRussians});
  const helpers = {clone, fail, range, integer, list, vec, opt, numbers, rowsOf, matrixOf, text, choice, readOps, recorder, strip, table, grid, INF, show, popcount, bitsOf};
  const api = {MODES: Object.keys(MODELS), helpers, run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    return MODELS[id](input || {});
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.DPVariants = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
