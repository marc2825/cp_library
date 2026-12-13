/* 動的計画法・DP最適化（dp_optimization）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 12 件（LIS・LCS・編集距離・ナップサック 4 種・区間・桁・部分集合・最大長方形 2 種）は model.js（DPModel）の場面を共通の枠に載せ、
 * 移してきた 30 件は variants_model.js（DPVariants）・convex_model.js（DPConvex）・search_model.js（DPSearch）の計算モデルを使う。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, DPModel, DPVariants, DPConvex, DPSearch */
(function () {
  "use strict";
  const F = Figures, M = DPModel, LEGEND = F.LEGEND;
  const VM = typeof DPVariants === "object" ? DPVariants : null, CM = typeof DPConvex === "object" ? DPConvex : null, SM = typeof DPSearch === "object" ? DPSearch : null;
  const docs = name => `../../docs/dp_optimization/${name}.md`, code = name => `../../dp_optimization/${name}.hpp`;
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const opt = x => (x === null || x === undefined ? "—" : x);

  // ---- 図の部品 -------------------------------------------------------------------------
  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [], empty = text => target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, text)));
      if (panel.empty && panel.graph === undefined && panel.strip === undefined && panel.grid === undefined && panel.rows === undefined && panel.levels === undefined) { empty(panel.empty); continue; }
      if (panel.graph) {
        const g = panel.graph;
        if (!g.n) { empty(panel.empty || "頂点がありません。"); continue; }
        // 頂点の上下の値が前の手順と変わった頂点に印を付ける
        const og = old && old.graph && old.graph.n === g.n ? old.graph : null;
        const moved = v => og && ((g.sub && og.sub && String(og.sub[v]) !== String(g.sub[v])) || (g.top && og.top && String(og.top[v]) !== String(g.top[v])));
        const classes = range(0, g.n).map(v => [g.classes && g.classes[v], moved(v) ? "changed" : ""].filter(Boolean).join(" "));
        F.graph(target, {n: g.n, edges: g.edges, undirected: !g.directed, circle: !g.columns, columns: g.columns, labels: g.labels || range(0, g.n).map(String),
          sublabels: g.sub, topLabels: g.top, activeVertices: g.active || [], activeEdges: g.activeEdges || [], nodeClasses: classes}, null, {title: panel.title});
      } else if (panel.levels) {
        if (!panel.levels.rows.length) empty(panel.empty || "空です。");
        else F.levels(target, {cols: panel.levels.cols, rows: panel.levels.rows, title: panel.title});
      } else if (panel.strip) {
        if (!panel.strip.length) empty(panel.empty || "要素がありません。");
        else F.strip(target, {values: panel.strip, prev: panel.fresh ? null : old && old.strip, active: i => hot.includes(i), title: panel.title,
          label: i => (panel.labels ? panel.labels[i] : i), state: i => (panel.states ? panel.states[i] || "" : "")});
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
  const DP_LEGEND = [LEGEND.now, LEGEND.changed, ["mark", "選んだ要素・復元した答え"]];
  const GRAPH_LEGEND = [LEGEND.now, ["edge-now", "いま調べている辺"], ["edge-mark", "選んだ辺（探索木・道・処理済みの辺）"], ["changed", "この手順で値が変わった頂点"]];
  const strip = (title, values, {labels, states, hot, place, empty} = {}) => ({title, place, empty, strip: values, labels, states, hot});
  const table = (title, columns, rows, {hot, place, empty} = {}) => ({title, place, empty, columns, rows, hot});
  const grid = (title, rows, {rowLabels, colLabels, hot, place, empty} = {}) => ({title, place, empty, grid: rows, rowLabels, colLabels, hot});

  // ---- 基本の 12 件（model.js の場面を手順にする）------------------------------------------
  const bin = (x, n) => x.toString(2).padStart(Math.max(1, n), "0");
  function corePanels(mode, f, c) {
    const focus = f.focus || [];
    if (mode === "lis") {
      const sel = new Set(f.selected || []);
      return [strip("入力 a（強調は今の要素。印は復元した部分列）", c.a, {hot: focus, states: c.a.map((_, i) => (sel.has(i) ? "mark" : "")), empty: "空の列です。"}),
        strip("tails[k]（長さ k + 1 の増加部分列の末尾の最小。強調は二分探索の mid）", f.tails || [], {labels: (f.tails || []).map((_, k) => `長さ ${k + 1}`), hot: f.mid !== undefined && f.mid < (f.tails || []).length ? [f.mid] : [], empty: "まだありません。"}),
        table("各位置で終わる最長の長さと、ひとつ前の添字（復元用）", ["i", "a[i]", "長さ", "前の添字"], c.a.map((x, i) => [i, x, opt((f.ending || [])[i]), (f.previous || [])[i] >= 0 ? f.previous[i] : "—"]), {hot: focus, place: "details", empty: "空の列です。"})];
    }
    if (mode === "lcs" || mode === "edit") {
      const t = f.table || [], path = f.path || [], hot = path.length ? path : f.active ? [f.active] : [];
      const panels = [grid(`dp[i][j]（a の先頭 i 文字と b の先頭 j 文字の${mode === "lcs" ? " LCS の長さ" : "編集距離"}。強調は今のマス、最後は復元した経路）`, t.map(row => row.map(opt)),
        {rowLabels: t.map((_, i) => (i ? `${i}:${c.a[i - 1]}` : "0:ε")), colLabels: (t[0] || []).map((_, j) => (j ? `${j}:${c.b[j - 1]}` : "0:ε")), hot})];
      if (mode === "lcs") panels.push(table("一致する添字の組（a の位置, b の位置）", ["#", "a", "b", "文字"], (f.matches || []).map(([i, j], k) => [k, i, j, c.a[i]]), {place: "details", empty: "まだ復元していません。"}));
      else panels.push(table("編集の手順（source_index・target_index は元の 2 列を読む位置）", ["#", "kind", "a の位置", "b の位置"], (f.operations || []).map((o, k) => [k, o.kind, o.i, o.j]), {place: "details", empty: "まだ復元していません。"}));
      return panels;
    }
    if (mode === "zero-one" || mode === "unbounded" || mode === "bounded") {
      const panels = [strip("old[w]（今の品物を使う前。重さちょうど w の最大価値。— は作れない）", (f.old || f.dp).map(opt), {labels: f.dp.map((_, w) => `w=${w}`)}),
        strip("dp[w]（今の値。強調は更新したマス）", f.dp.map(opt), {labels: f.dp.map((_, w) => `w=${w}`), hot: focus}),
        table("品物（強調は今の品物）", mode === "bounded" ? ["#", "重さ", "価値", "個数"] : ["#", "重さ", "価値"], c.items.map((it, i) => (mode === "bounded" ? [i, it.weight, it.value, it.count] : [i, it.weight, it.value])), {hot: f.item >= 0 && f.item < c.items.length ? [f.item] : [], empty: "品物がありません。"})];
      if (mode === "bounded") {
        const item = c.items[f.item];
        panels.push(table(`剰余類 ${opt(f.residue)} の候補キュー（j 個目の位置 r + j·w。score = old + (t − j)·価値）`, ["j", "old", "score"], (f.queue || []).map(q => [q.t, q.value, item && f.t !== undefined ? q.value + (f.t - q.t) * item.value : "—"]), {hot: (f.queue || []).length ? [0] : [], empty: "候補キューは空です。"}));
      }
      return panels;
    }
    if (mode === "bitset") {
      const width = 16, rows = Math.ceil((c.capacity + 1) / width), bits = f.bits || [], before = f.before || bits;
      const fresh = [];
      const cells = range(0, rows).map(r => range(0, Math.min(width, c.capacity + 1 - r * width)).map(k => { const s = r * width + k; if (bits[s] && !before[s]) fresh.push([r, k]); return bits[s] ? "1" : "·"; }));
      return [grid(`到達できる和（1 = 作れる。強調は今の品物で新しく作れた和）`, cells, {rowLabels: range(0, rows).map(r => `${r * width}〜`), colLabels: range(0, width).map(k => `+${k}`), hot: fresh}),
        table("品物の重さ（強調は今の品物）", ["#", "重さ"], c.a.map((w, i) => [i, w]), {hot: f.item >= 0 && f.item < c.a.length ? [f.item] : [], empty: "品物がありません。"})];
    }
    if (mode === "interval") {
      const t = f.table || [], s = f.split || [], hot = f.active ? [f.active] : [];
      return [grid("dp[l][r]（区間 [l, r) をまとめる最小費用。行 l・列 r）", t.map(row => row.map(opt)), {rowLabels: t.map((_, l) => `l=${l}`), colLabels: (t[0] || []).map((_, r) => `r=${r}`), hot}),
        grid("split[l][r]（最良の分け目 k。−1 は未計算・長さ 0, 1）", s.map(row => row.map(x => (x < 0 ? "" : x))), {rowLabels: s.map((_, l) => `l=${l}`), colLabels: (s[0] || []).map((_, r) => `r=${r}`), hot}),
        table("merge_order（子 → 親の順。[l, k) と [k, r) をまとめる）", ["#", "l", "k", "r"], (f.merges || []).map(([l, k, r], i) => [i, l, k, r]), {place: "details", empty: "まだ復元していません。"})];
    }
    if (mode === "digit") {
      const row = (cell, s) => [s, ...[0, 1].flatMap(t => [0, 1].map(st => cell[t][st]))];
      const heads = ["余り", "tight・未開始", "tight・開始済み", "上限一致・未開始", "上限一致・開始済み"];
      return [table(`いまの桁までの個数（状態 = 桁和の余り × 上限と一致しているか × 非 0 の桁を置いたか）`, heads.map(x => x.replace("tight・", "上限未満・")), (f.dp || []).map(row)),
        table("次の桁へ集めている個数", heads.map(x => x.replace("tight・", "上限未満・")), (f.next || []).map(row)),
        table("この手順の遷移（digit を置いた行き先）", ["digit", "行き先の余り", "上限一致", "開始済み", "個数"], (f.transitions || []).map(t => [t.digit, t.to, t.tight, t.started, t.ways]), {place: "details", empty: "まだありません。"})];
    }
    if (mode === "subset") {
      if (c.kind === "tsp") {
        const n = c.matrix.length, edges = [], route = f.route || [], inRoute = new Set(range(1, route.length).map(i => `${route[i - 1]},${route[i]}`));
        c.matrix.forEach((row, u) => row.forEach((w, v) => { if (u !== v && w !== null) edges.push([u, v, String(w), inRoute.has(`${u},${v}`) ? "mark" : ""]); }));
        const active = f.from !== undefined ? edges.findIndex(([u, v]) => u === f.from && v === f.to) : -1;
        const rows = [], hotRows = [];
        (f.table || []).forEach((r, mask) => { if (r.some(x => x !== null)) { if (f.active && f.active[0] === mask) hotRows.push(rows.length); rows.push([bin(mask, n), ...r.map(opt)]); } });
        return [{title: "有向グラフ（辺の文字は費用。太枠は訪問済み mask。太い辺は最後の巡回路）", graph: {n, directed: true, edges, classes: range(0, n).map(v => (f.mask !== undefined && f.mask >> v & 1 ? "root" : "")), active: f.to !== undefined ? [f.to] : [], activeEdges: active >= 0 ? [active] : []}, empty: "頂点がありません（空の巡回路、費用 0）。"},
          table("dp[mask][v]（mask を訪れて v で終わる最小費用。mask は右端が頂点 0）", ["mask", ...range(0, n).map(v => `v=${v}`)], rows, {hot: hotRows, empty: "まだありません。"})];
      }
      if (c.kind === "submasks") return [strip("mask のビット（右端が bit 0）", bin(c.mask, 5).split(""), {labels: range(0, 5).map(i => `bit ${4 - i}`)}),
        strip("列挙した sub（降順。最後に 0）", (f.submasks || []).map(x => `${x}（${bin(x, 5)}）`), {hot: (f.submasks || []).length ? [f.submasks.length - 1] : [], empty: "まだありません。"})];
      const n = Math.log2(c.a.length);
      return [strip(`f[mask]（${c.kind === "zeta" ? "ゼータ変換：部分集合の和" : "メビウス変換：ゼータの逆"}。強調は今の mask と mask ^ bit）`, f.values || c.a, {labels: c.a.map((_, m) => bin(m, n)), hot: focus})];
    }
    // rectangle・grid
    const best = f.best || {area: 0}, heights = f.heights || [];
    const inBest = i => best.area > 0 && i >= best.left && i < best.right && (mode === "rectangle" || f.row === best.bottom - 1);
    const panels = [];
    if (mode === "grid") {
      const cells = c.grid.map((row, r) => row.map((x, j) => (x ? "■" : r === f.row ? String(heights[j]) : "")));
      const hot = [];
      if (best.area > 0) for (let r = best.top; r < best.bottom; r++) for (let j = best.left; j < best.right; j++) hot.push([r, j]);
      panels.push(grid("グリッド（■ は障害物。今の行には上向きに続く空きマスの数＝高さ。強調は最良の長方形）", cells, {rowLabels: c.grid.map((_, r) => `行 ${r}`), colLabels: (c.grid[0] || []).map((_, j) => j), hot, empty: "空のグリッドです。"}));
    }
    panels.push(strip(mode === "grid" ? `行 ${f.row >= 0 ? f.row : "—"} の高さ（強調は今の棒）` : "高さ（強調は今の棒、印は最良の長方形）", heights, {hot: focus.filter(i => i < heights.length), states: heights.map((_, i) => (inBest(i) ? "mark" : "")), empty: "棒がありません。"}),
      table("スタック（下から。高さが狭義に増える候補。左端は引き継いだ位置）", ["棒", "高さ", "左端"], (f.stack || []).map(s => [s.index, s.height, s.left]), {empty: "空です。"}));
    return panels;
  }
  function coreState(mode, f) {
    const s = {phase: f.phase};
    if (mode === "lis") Object.assign(s, f.lo !== undefined ? {lo: f.lo, hi: f.hi, mid: f.mid} : {}, {length: (f.tails || []).length});
    else if (mode === "lcs" || mode === "edit") { if (f.active) s["(i, j)"] = f.active.join(", "); }
    else if (["zero-one", "unbounded", "bounded"].includes(mode)) Object.assign(s, f.item !== undefined ? {item: f.item} : {}, f.target !== undefined ? {w: f.target} : {}, f.candidate !== undefined ? {candidate: f.candidate} : {});
    else if (mode === "interval") Object.assign(s, f.interval ? {"[l, k, r)": f.interval.join(", ")} : {}, f.candidate !== undefined ? {candidate: f.candidate} : {});
    else if (mode === "digit") Object.assign(s, f.position !== undefined ? {桁: f.position + 1} : {});
    else if (mode === "subset") Object.assign(s, f.mask !== undefined ? {mask: f.mask} : {}, f.bit !== undefined ? {bit: f.bit} : {}, f.sub !== undefined ? {sub: f.sub} : {}, f.candidate !== undefined ? {candidate: f.candidate} : {});
    else if (f.best) Object.assign(s, {best: f.best.area}, f.candidate ? {candidate: f.candidate.area} : {});
    if (f.result !== undefined && f.result !== null) s.result = f.result;
    return s;
  }
  function coreInput(mode, input) {
    const bool = (x, d) => (x === undefined ? d : x === true || x === "true");
    const data = {...input, mode};
    if (mode === "lis") { data.strict = bool(input.strict, true); data.decreasing = bool(input.decreasing, false); }
    if (mode === "digit") { data.includeZero = bool(input.include_zero, false); delete data.include_zero; data.upper = String(input.upper === undefined ? "" : input.upper); }
    if (mode === "lcs" || mode === "edit") { data.a = String(input.a === undefined ? "" : input.a); data.b = String(input.b === undefined ? "" : input.b); }
    return data;
  }
  function coreRun(mode) {
    return input => {
      const {config, frames} = M.run(coreInput(mode, input));
      const last = frames[frames.length - 1];
      const steps = frames.map((f, i) => ({title: f.title, detail: f.rule ? `${f.description}（${f.rule}）` : f.description, line: f.line, op: i ? 0 : -1, state: coreState(mode, f), panels: corePanels(mode, f, config)}));
      const result = {result: last.result};
      if (last.extra) result.detail = last.extra;
      return {steps, answers: {}, result};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: DP_LEGEND, ...def, id, menuGroup, doc: docs(def.name), source: code(def.source || def.name), code: M.code[id], run: coreRun(id), draw: drawPanels};
  }
  function variant(model, id, menuGroup, def) {
    return {legend: def.graph ? GRAPH_LEGEND : DP_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name || id), source: def.source || code(def.name || id),
      run: input => model.run(id, def.prepare ? def.prepare(input) : input), draw: drawPanels};
  }
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const numsField = (key, label, hint) => ({key, label, type: "numbers", hint});
  const strField = (key, label, hint) => ({key, label, type: "string", hint});
  const rowsField = (key, label, hint) => ({key, label, type: "rows", hint});
  const linesField = (key, label, hint) => ({key, label, type: "lines", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const OPS = (args, label, query = true) => ({label, args, query});
  const G_SEQ = "列の DP", G_KNAP = "ナップサック", G_SHAPE = "区間・桁・部分集合・長方形", G_MONGE = "Monge・単調性による高速化", G_LINE = "直線・凸関数（CHT・Li Chao・Slope Trick）",
    G_MAT = "行列・畳み込みの DP", G_SEARCH = "状態空間の探索";
  // 「-」は値なし（null）にする
  const dashToNull = m => (m || []).map(row => row.map(x => (x === "-" ? null : x)));

  const ITEMS = rowsField("items", "品物：重さ 価値（1 行に 1 個）", "0〜6 個。重さは 0〜24、価値は −20〜30。");
  const CAP = numField("capacity", "容量 W", "0〜24。dp[w] は重さちょうど w の最大価値です。");
  const CORE_MODES = [
    core("lis", G_SEQ, {
      name: "lis", title: "最長増加部分列（LIS）", keywords: "lis longest increasing subsequence 最長増加部分列 二分探索 tails 復元 strict 減少",
      fields: [numsField("a", "列 a（空白区切り）", "0〜12 個の −30〜30 の整数。"), choiceField("strict", "増加の種類 strict", [["true", "true（狭義：同じ値は続けない）"], ["false", "false（広義：同じ値も続けてよい）"]]),
        choiceField("decreasing", "向き", [["false", "増加（less）"], ["true", "減少（greater を渡す）"]])],
      stageNote: "長さ k + 1 の増加部分列の末尾の最小を tails[k] に持ち、各要素を二分探索で入れる位置に置く",
      resultLabels: {result: "length", detail: "indices（復元した添字）と値"},
      examples: [
        {name: "C++ の使用例（3 1 2 2 4）", input: {a: [3, 1, 2, 2, 4], strict: "true", decreasing: "false"}},
        {name: "広義（同じ値も続ける）", input: {a: [3, 1, 2, 2, 4], strict: "false", decreasing: "false"}},
        {name: "減少列（greater）", input: {a: [5, 2, 8, 6, 3, 6, 1], strict: "true", decreasing: "true"}},
        {name: "空の列", input: {a: [], strict: "true", decreasing: "false"}},
      ],
      points: ["tails[k] は「長さ k + 1 の増加部分列の末尾として、いまの時点で最も小さい値」です。小さい末尾ほど後ろにつなぎやすいので、これだけ残せば足ります。",
        "a[i] を置く位置は、strict なら lower_bound（a[i] 以上の最初）、広義なら upper_bound（a[i] より大きい最初）。置いた位置 + 1 が a[i] で終わる最長の長さです。O(N log N)。",
        "tails 自体は部分列とは限りません。各位置の「ひとつ前の添字」を覚えておき、最後に長さが最大の位置から逆にたどって復元します。減少列は値を反転せず、比較関数に greater を渡します。"],
      omissions: ["列は 12 個、値は −30〜30 までにしています。",
        "擬似コードの lower_bound は strict のときで、strict=false では upper_bound です。C++ の tails は添字を持ち、比べるときは a[tails[k]] を見ます。"],
    }),
    core("lcs", G_SEQ, {
      name: "lcs", title: "最長共通部分列（LCS）", keywords: "lcs longest common subsequence 最長共通部分列 dp 復元 matches",
      fields: [strField("a", "列 a（文字列）", "ASCII の 10 文字まで。"), strField("b", "列 b（文字列）", "ASCII の 10 文字まで。")],
      stageNote: "a の先頭 i 文字と b の先頭 j 文字の LCS の長さを表 dp[i][j] に埋め、右下から一致したマスをたどって復元する",
      resultLabels: {result: "length", detail: "復元した共通部分列"},
      examples: [
        {name: "C++ の使用例（abcde・ace）", input: {a: "abcde", b: "ace"}},
        {name: "ABCBDAB・BDCABA", input: {a: "ABCBDAB", b: "BDCABA"}},
        {name: "同じ文字が続く（同点の復元）", input: {a: "aaaa", b: "aa"}},
      ],
      points: ["dp[i][j] = a[i − 1] と b[j − 1] が同じなら dp[i − 1][j − 1] + 1、違えば max(dp[i − 1][j], dp[i][j − 1])。部分列なので文字が連続している必要はありません。",
        "復元は右下から、一致していれば斜めに、そうでなければ値が同じ方へ戻ります。同点のとき、どの共通部分列を返すかは一意ではありません。",
        "C++ は文字列に限らず整数列など random access な列に使え、equal も渡せます。復元は O(NM) の表、長さだけなら lcs_length が O(M) の領域で求めます。"],
      omissions: ["文字列は 10 文字までにしています。",
        "C++ の復元は i か j が 0 になると終わります。図は (0, 0) まで道をたどりますが、その残りの手順は擬似コードの行を塗りません。"],
    }),
    core("edit", G_SEQ, {
      name: "edit_distance", title: "編集距離（Levenshtein）と編集の復元", keywords: "edit distance levenshtein 編集距離 挿入 削除 置換 edit_alignment",
      fields: [strField("a", "変換元 a（文字列）", "ASCII の 10 文字まで。"), strField("b", "変換先 b（文字列）", "ASCII の 10 文字まで。")],
      stageNote: "挿入・削除・置換を費用 1、そのまま残すのを 0 として、接頭辞どうしの最小費用を表に埋め、右下から復元する",
      resultLabels: {result: "distance", detail: "steps（Keep も含めて先頭から）"},
      examples: [
        {name: "C++ の使用例（kitten → sitting）", input: {a: "kitten", b: "sitting"}},
        {name: "空から（挿入だけ）", input: {a: "", b: "abc"}},
        {name: "入れ替わった文字", input: {a: "abcd", b: "acbd"}},
      ],
      points: ["dp[i][j] = min(dp[i − 1][j] + 1（削除）, dp[i][j − 1] + 1（挿入）, dp[i − 1][j − 1] + (a[i − 1] ≠ b[j − 1])（置換・保持））。O(NM)。",
        "edit_alignment は右下から最小を与えた遷移を逆にたどり、Keep も含めた手順を先頭から並べて返します。",
        "手順の添字は、変形前の a と b を読むカーソルです。変形中の文字列に erase・insert する位置ではありません。"],
      omissions: ["文字列は 10 文字までにしています。",
        "擬似コードの「対角から来た」「上から来た」は、dp[i][j] がその式の値と等しいことです。"],
    }),
    core("zero-one", G_KNAP, {
      name: "zero_one_knapsack", title: "0-1 ナップサック", keywords: "0-1 knapsack ナップサック zero one 重さちょうど 大きい重さから",
      fields: [ITEMS, CAP],
      stageNote: "品物ごとに dp[w] = max(dp[w], dp[w − 重さ] + 価値) を大きい w から更新し、同じ品物を 2 回使わない",
      resultLabels: {result: "best_value()"},
      examples: [
        {name: "C++ の使用例（容量 7）", input: {items: [[3, 4], [4, 5], [2, 3]], capacity: 7}},
        {name: "重さ 0 の品物", input: {items: [[0, 3], [2, 4]], capacity: 4}},
        {name: "負の価値", input: {items: [[2, -3], [3, 5]], capacity: 5}},
      ],
      points: ["dp[w] は「重さがちょうど w」の最大価値で、作れない重さは —（nullopt）です。0 で初期化すると作れない重さを作れたことにしてしまいます。",
        "w を大きい方から更新すると、参照する dp[w − 重さ] はまだ今の品物を使っていない値なので、各品物は 0 個か 1 個になります。重さ 0 の品物も 1 回だけです。",
        "best_value() は全部の w の最大（空の 0 を含む）。O(NW) 時間、O(W) 領域です。"],
      omissions: ["品物は 6 個、容量は 24 までにしています。",
        "擬似コードの max は、dp[w] が未到達なら c をそのまま入れます（C++ の knapsack_relax）。"],
    }),
    core("unbounded", G_KNAP, {
      name: "unbounded_knapsack", title: "個数制限なしナップサック", keywords: "unbounded knapsack 個数制限なし 完全ナップサック 小さい重さから",
      fields: [{...ITEMS, hint: "0〜6 個。重さは 1〜24（0 は不可）、価値は −20〜30。"}, CAP],
      stageNote: "dp[w] = max(dp[w], dp[w − 重さ] + 価値) を小さい w から更新し、今の品物を使った状態をさらに伸ばす",
      resultLabels: {result: "best_value()"},
      examples: [
        {name: "C++ の使用例（容量 7）", input: {items: [[3, 4], [4, 5], [2, 3]], capacity: 7}},
        {name: "同じ品物を何度も", input: {items: [[2, 3], [5, 8]], capacity: 9}},
      ],
      points: ["w を小さい方から更新すると、dp[w − 重さ] に今の品物を使った値がすでに入っているので、同じ品物を何個でも重ねられます。",
        "重さは正が条件です。重さ 0 で正の価値の品物があると答えが有限になりません（C++ は invalid_argument を投げます）。",
        "O(NW) 時間、O(W) 領域です。"],
      omissions: ["品物は 6 個、容量は 24 までにしています。",
        "擬似コードの max は、dp[w] が未到達なら c をそのまま入れます（C++ の knapsack_relax）。"],
    }),
    core("bounded", G_KNAP, {
      name: "bounded_knapsack", title: "個数制限ナップサック（剰余類の単調キュー）", keywords: "bounded knapsack 個数制限 スライド最小値 単調キュー 剰余類 monotone queue",
      fields: [rowsField("items", "品物：重さ 価値 個数（1 行に 1 個）", "0〜6 個。重さ 0〜24、価値 −20〜30、個数 0〜8。"), CAP],
      stageNote: "重さ w で割った余りごとに位置を並べ、使える個数の範囲だけの候補を単調キューに残して最大を取る",
      resultLabels: {result: "best_value()"},
      examples: [
        {name: "C++ の使用例（容量 7）", input: {items: [[3, 4, 1], [2, 3, 2]], capacity: 7}},
        {name: "個数の多い品物", input: {items: [[2, 3, 4], [3, 5, 1]], capacity: 10}},
        {name: "重さ 0 の品物", input: {items: [[0, 3, 2], [2, 4, 2]], capacity: 4}},
      ],
      points: ["重さ w の品物を t 個目の位置 r + t·w に入れるとき、候補は old[r + j·w] + (t − j)·価値（t − 個数 ≤ j ≤ t）です。(t − j)·価値 を外に出すと、窓の最大になります。",
        "剰余類ごとに単調キューを使い、価値が高く期限も遅い候補が来たら劣る末尾を捨てます。期限（j < t − 個数）を過ぎた先頭も捨てます。O(NW)。",
        "前の品物までの old 行から計算します。重さ 0 の品物は個数ぶんの価値をまとめて足します（正の価値だけ）。"],
      omissions: ["品物は 6 個、容量は 24、個数は 8 までにしています。",
        "擬似コードの score(j, t) は old[r + j·wt] + (t − j)·v で、q が空なら dp[w] は未到達です。dp += v·cnt は到達済みの全ての重さに足します。"],
    }),
    core("bitset", G_KNAP, {
      name: "bitset_knapsack", title: "Bitset による部分和", keywords: "bitset knapsack 部分和 subset sum シフト or 到達可能",
      fields: [numsField("a", "品物の重さ（空白区切り）", "0〜12 個の 0〜200 の整数。"), {...CAP, hint: "0〜192（max_sum）。"}],
      stageNote: "ビット s が「和 s を作れるか」。品物を足すと、追加前のビット列を重さぶん左へずらして OR する",
      resultLabels: {result: "作れる和の個数", detail: "reachable_sums()"},
      examples: [
        {name: "C++ の使用例（3 5 6、上限 12）", input: {a: [3, 5, 6], capacity: 12}},
        {name: "64 ビットの語をまたぐ", input: {a: [63, 64, 1], capacity: 130}},
        {name: "重さ 0 を含む", input: {a: [0, 0, 3], capacity: 6}},
      ],
      points: ["reachable |= reachable << 重さ。価値の最大化ではなく、0-1 の部分和で作れるかだけを 64 ビットの語ごとにまとめて計算します。",
        "C++ は 64 ビットの語を大きい側から更新し、語の境界をまたぐ持ち越しを足します。上限 max_sum を超えるビットは切り落とします。",
        "1 個あたり O(max_sum / 64)。contains(s) で 1 つの和、reachable_sums() で作れる和の一覧を取り出します。"],
      omissions: ["品物は 12 個、上限は 192 までにしています。図では 16 個ずつの行に並べます。"],
    }),
    core("interval", G_SHAPE, {
      name: "interval_dp", title: "区間 DP（隣り合う塊をまとめる）", keywords: "interval dp 区間 dp 分割点 merge order 石の結合 matrix chain",
      fields: [numsField("a", "塊の重さ a（空白区切り）", "0〜8 個の −30〜50 の整数。cost(l, k, r) は a[l] + … + a[r − 1]。")],
      stageNote: "短い区間から dp[l][r] = min_k dp[l][k] + dp[k][r] + cost(l, k, r) を求め、最良の分け目を split に覚える",
      resultLabels: {result: "value()", detail: "merge_order()"},
      examples: [
        {name: "C++ の使用例（10 20 30）", input: {a: [10, 20, 30]}},
        {name: "4 つの塊", input: {a: [10, 20, 30, 40]}},
        {name: "負の重さ", input: {a: [3, -2, 5, 1]}},
      ],
      points: ["区間は半開区間 [l, r)。長さ 0・1 の費用は 0 で、長さ 2 以上は分け目 k（l < k < r）をすべて試します。O(N³) 時間、O(N²) 領域。",
        "図の cost は区間の和（隣り合う塊をまとめる費用）ですが、C++ には分け目 k にも依存する cost(l, k, r) を渡せます。",
        "merge_order() は split をたどって、まとめる順（子 → 親）に {l, k, r} を返します。"],
      omissions: ["塊は 8 個までにしています。"],
    }),
    core("digit", G_SHAPE, {
      name: "digit_dp", title: "桁 DP（上限以下の整数を数える）", keywords: "digit dp 桁 dp tight started 上限 桁和 数える",
      fields: [strField("upper", "上限 upper（十進の数字列）", "1〜6 桁。先頭の 0 も可。"), numField("divisor", "桁和の法", "1〜9。桁和がこの数の倍数の整数を数えます。"),
        choiceField("include_zero", "整数 0 を数えるか", [["false", "false（1 以上）"], ["true", "true"]])],
      stageNote: "大きい桁から 1 桁ずつ置き、（桁和の余り, 上限と一致しているか, 非 0 の桁を置いたか）ごとに個数をまとめる",
      resultLabels: {result: "digit_dp(...) の戻り値"},
      examples: [
        {name: "C++ の使用例（1〜1000 で桁和が 3 の倍数）", input: {upper: "1000", divisor: 3, include_zero: "false"}},
        {name: "上限 314、法 3", input: {upper: "314", divisor: 3, include_zero: "false"}},
        {name: "0 も数える", input: {upper: "99", divisor: 9, include_zero: "true"}},
      ],
      points: ["tight（ここまで上限と同じ桁）のときだけ、次の桁は上限の桁以下に制限されます。上限より小さい桁を置いたら以降は 0〜9 を自由に置けます。",
        "started は非 0 の桁をもう置いたか。先頭の 0 も transition に渡すので、桁に関する状態を変えたくなければ利用者がフラグで分けます。整数 0 は最後まで未開始で、受理するかを accept で選びます。",
        "各整数を上限と同じ桁数に 0 埋めした経路として 1 回ずつ数えます。O(桁数 × 状態数 × 10)。"],
      omissions: ["上限は 6 桁、状態は「桁和の余り」だけにしています（C++ は transition・accept・個数の型を渡せます）。"],
    }),
    core("subset", G_SHAPE, {
      name: "subset_dp", title: "部分集合 DP（巡回セールスマン・ゼータ変換・部分集合の列挙）", keywords: "subset dp bit dp tsp 巡回セールスマン hamiltonian cycle zeta mobius submask 部分集合",
      fields: [choiceField("kind", "操作", [["tsp", "最小ハミルトン閉路（TSP）"], ["zeta", "ゼータ変換（部分集合の和）"], ["mobius", "メビウス変換（逆）"], ["submasks", "mask の部分集合の列挙"]]),
        rowsField("matrix", "TSP の費用行列（行 = 出発。- は辺なし）", "0〜6 頂点の正方行列。費用は −20〜30。"), numField("start", "TSP の始点", "0 以上 頂点数 未満。"),
        numsField("a", "変換する列 f（長さは 2 の冪）", "1〜32 個の −30〜30。添字の 2 進数を集合とみます。"), numField("mask", "列挙する mask", "0〜31。")],
      stageNote: "集合をビットで表し、TSP は（訪問済み集合, 最後の頂点）を状態にする。ゼータ・メビウスはビットごとに足し引きする",
      resultLabels: {result: "結果（費用・変換後の列・列挙した個数）", detail: "巡回路"},
      examples: [
        {name: "C++ の使用例（TSP 3 頂点）", input: {kind: "tsp", matrix: [["-", 2, 8], [4, "-", 3], [1, 6, "-"]], start: 0, a: [1, 2, 3, 4], mask: 13}},
        {name: "C++ の使用例（ゼータ変換）", input: {kind: "zeta", matrix: [], start: 0, a: [1, 2, 3, 4], mask: 13}},
        {name: "メビウス変換で戻す", input: {kind: "mobius", matrix: [], start: 0, a: [1, 3, 4, 10], mask: 13}},
        {name: "mask 13 の部分集合", input: {kind: "submasks", matrix: [], start: 0, a: [1], mask: 13}},
        {name: "巡回路がない", input: {kind: "tsp", matrix: [["-", 1, "-"], ["-", "-", 2], ["-", "-", "-"]], start: 0, a: [1], mask: 0}},
      ],
      points: ["TSP：dp[mask][v] は mask の頂点を 1 回ずつ訪れて v にいる最小費用。未訪問の to へ dp[mask | 1 << to][to] を更新し、最後に始点へ戻る辺を足します。O(2^N·N²)。",
        "ゼータ変換は各ビットについて f[mask] += f[mask ^ bit]（bit を持つ mask だけ）。メビウス変換は引き算でその逆です。O(N·2^N)。",
        "部分集合の列挙は sub = (sub − 1) & mask で降順にたどり、0 を処理したら止めます（mask に戻らないように）。"],
      omissions: ["TSP は 6 頂点、変換は長さ 32 までにしています（C++ の TSP は 20 頂点まで）。"],
    }),
    core("rectangle", G_SHAPE, {
      name: "largest_rectangle", title: "ヒストグラムの最大長方形", keywords: "largest rectangle histogram ヒストグラム 最大長方形 単調スタック",
      fields: [numsField("a", "棒の高さ（空白区切り）", "0〜12 個の 0〜30 の整数。")],
      stageNote: "高さが増える棒だけをスタックに残し、低い棒が来たら、それより高い棒の右端が決まるので面積を計算する",
      resultLabels: {result: "area", detail: "[left, right) と height"},
      examples: [
        {name: "C++ の使用例（2 1 4 5 1 3 3）", input: {a: [2, 1, 4, 5, 1, 3, 3]}},
        {name: "同じ面積が 2 つ", input: {a: [2, 0, 4, 1, 5, 4, 1, 4, 4, 2, 0]}},
        {name: "全部 0", input: {a: [0, 0, 0]}},
      ],
      points: ["棒 i を高さとする最大の長方形は、左右の「より低い棒」の間です。単調スタックで、各棒は高々 1 回 push・pop され O(N)。",
        "C++ は previous_better_indices・next_better_indices（厳密に低い棒）で左右の境界を求め、棒を左から見て面積が真に大きくなったときだけ更新します。同じ面積なら、その高さを持つ最初の棒の長方形を返します。",
        "座標は半開区間 [left, right)。面積 0 なら空の長方形を返します。"],
      omissions: ["棒は 12 本、高さは 30 までにしています。図はスタックで精算する順に候補を見せ、同じ面積は C++ と同じ長方形を残します。"],
    }),
    core("grid", G_SHAPE, {
      name: "largest_rectangle", title: "二値グリッドの最大長方形", keywords: "largest rectangle grid 最大長方形 障害物 ヒストグラム",
      fields: [rowsField("grid", "グリッド（0 = 空き、1 = 障害物。1 行に 1 行）", "6 行 8 列まで。各行の長さはそろえます。")],
      stageNote: "各列で上向きに続く空きマスの数を高さにして、行ごとにヒストグラムの最大長方形を解く",
      resultLabels: {result: "area", detail: "[top, bottom) × [left, right)"},
      examples: [
        {name: "C++ の使用例", input: {grid: [[0, 0, 1], [0, 0, 0]]}},
        {name: "同じ面積が 2 つ（上の行を残す）", input: {grid: [[1, 0, 0, 0, 1, 1], [0, 1, 0, 0, 0, 1], [0, 0, 0, 0, 0, 0]]}},
        {name: "全部障害物", input: {grid: [[1, 1, 1], [1, 1, 1]]}},
      ],
      points: ["height[j] = その行が障害物なら 0、そうでなければ上の行の height[j] + 1。各行でヒストグラムの最大長方形を解き、行をまたいで最大を取ります。O(HW)。",
        "行・列の座標はどちらも半開区間です。同じ面積なら、先に見つけた（上の）行の長方形を残します。",
        "空のグリッド・0 列・全部障害物のときは面積 0 の空の長方形です。"],
      omissions: ["グリッドは 6 行 8 列までにしています。"],
    }),
  ];

  // ---- 移してきた 30 件 --------------------------------------------------------------------
  const KNAP_ITEMS = (max, wmax) => rowsField("items", "品物：重さ 価値（1 行に 1 個）", `0〜${max} 個。重さは 0〜${wmax}（−1 は C++ が例外を投げる入力）、価値は −99〜99。`);
  const MATRIX = (key, label, hint) => rowsField(key, label, hint);
  const VARIANT_MODES = !VM ? [] : [
    variant(VM, "bit_parallel_lcs", G_SEQ, {
      title: "ビット並列 LCS（長さだけ）", keywords: "bit parallel lcs ビット並列 最長共通部分列 長さ 64 ビット allison dix hyyro",
      fields: [strField("a", "列 a（文字列）", "ASCII の 16 文字まで。"), strField("b", "列 b（文字列）", "ASCII の 16 文字まで。短い方をビット列にします。")],
      stageNote: "短い方 b の各文字の位置をビットで持ち、a の 1 文字ごとに row を「足し算と OR」でまとめて更新する",
      resultLabels: {length: "bit_parallel_lcs_length(a, b)"},
      examples: [
        {name: "C++ の使用例（abcbdab・bdcaba）", input: {a: "abcbdab", b: "bdcaba"}},
        {name: "同じ文字の繰り返し", input: {a: "aaaa", b: "aa"}},
        {name: "共通の文字がない", input: {a: "abc", b: "xyz"}},
      ],
      points: ["LCS の表の 1 行を「左隣との差（0 か 1）」のビット列 row で持ちます。row の 1 の個数が、その行までの LCS の長さです。",
        "a の文字 c ごとに、x = row | masks[c]、row = x & ~(x − ((row << 1) | 1)) で 1 行ぶんを更新します。引き算の繰り上がりが、表の最大を左から右へ伝える役をします。",
        "語の数を w = ⌈|b| / 64⌉ として O(|a|·w)。長さだけを返し、復元はしません（復元は lcs を使います）。"],
      omissions: ["文字列は 16 文字までにしています（図では 1 語だけ）。"],
    }),
    variant(VM, "myers_edit_distance", G_SEQ, {
      title: "Myers のビット並列編集距離", keywords: "myers edit distance ビット並列 編集距離 levenshtein pv mv",
      fields: [strField("a", "列 a（文字列）", "ASCII の 16 文字まで。"), strField("b", "列 b（文字列）", "ASCII の 16 文字まで。短い方をビット列にします。")],
      stageNote: "表の 1 列の縦の差分（+1・−1・0）を 2 つのビット列 Pv・Mv で持ち、a の 1 文字ごとにまとめて更新する",
      resultLabels: {distance: "myers_edit_distance(a, b)"},
      examples: [
        {name: "C++ の使用例（kitten・sitting）", input: {a: "kitten", b: "sitting"}},
        {name: "空との距離", input: {a: "", b: "abc"}},
        {name: "1 文字ずれ", input: {a: "abcdef", b: "bcdefg"}},
      ],
      points: ["編集距離の表で、隣り合うマスの差は −1・0・+1 のどれかです。縦の差を Pv（+1 の位置）と Mv（−1 の位置）の 2 つのビット列で持ちます。",
        "a の文字ごとに、一致位置 Eq から Xv・Xh・Ph・Mh を作り、Pv・Mv を更新します。最下段の横の差で distance を ±1 します。",
        "O(|a|·⌈|b| / 64⌉)。距離だけを返し、編集の手順は復元しません（edit_alignment を使います）。"],
      omissions: ["文字列は 16 文字までにしています（図では 1 語だけ）。"],
    }),
    variant(VM, "optimal_solution_count", G_SEQ, {
      title: "最適解の個数（LIS・LCS・0-1 ナップサック）", keywords: "optimal solution count 最適解 個数 lis_count lcs_alignment_count zero_one_knapsack_count 数え上げ",
      fields: [choiceField("kind", "数えるもの", [["lis", "lis_count（最長増加部分列）"], ["lcs", "lcs_alignment_count（LCS の添字の組）"], ["knapsack", "zero_one_knapsack_count（0-1 ナップサック）"]]),
        numsField("values", "LIS：値の列", "0〜10 個の −99〜99。"), choiceField("strict", "LIS：増加の種類", [["strict", "strict（狭義）"], ["non_strict", "non_strict（広義）"]]),
        strField("a", "LCS：列 a", "ASCII の 8 文字まで。"), strField("b", "LCS：列 b", "ASCII の 8 文字まで。"),
        numField("capacity", "ナップサック：容量", "0〜12。"), KNAP_ITEMS(6, 12)],
      stageNote: "最適値の DP に「その値を達成する選び方の数」を添え、同じ値なら数を足し、良くなれば数を置き換える",
      resultLabels: {length: "length", value: "best().first", count: "count"},
      examples: [
        {name: "C++ の使用例（LIS：1 2 2 3）", input: {kind: "lis", values: [1, 2, 2, 3], strict: "strict", a: "aa", b: "a", capacity: 2, items: [[1, 1], [1, 1], [2, 2]]}},
        {name: "C++ の使用例（LCS：aa・a）", input: {kind: "lcs", values: [1, 2, 2, 3], strict: "strict", a: "aa", b: "a", capacity: 2, items: [[1, 1], [1, 1], [2, 2]]}},
        {name: "C++ の使用例（ナップサック：容量 2）", input: {kind: "knapsack", values: [1, 2, 2, 3], strict: "strict", a: "aa", b: "a", capacity: 2, items: [[1, 1], [1, 1], [2, 2]]}},
        {name: "LCS：abcb・bcab", input: {kind: "lcs", values: [], strict: "strict", a: "abcb", b: "bcab", capacity: 0, items: []}},
      ],
      points: ["LIS：値を座標圧縮した Fenwick 木に（長さ, 個数）を持ち、自分より小さい値（広義なら以下）の最良を引いて 1 を足します。同じ長さの個数は足し合わせます。O(N log N)。",
        "LCS：dp[i][j] に（長さ, 一致する添字の組の数）を持ちます。違う添字の組は別に数えるので、同じ文字列になる組も重ねて数えます。O(NM)。",
        "ナップサック：重さちょうど w の最大価値と、それを達成する品物 ID の部分集合の数。best() は最大価値と、その価値になる重さすべての数の和です。"],
      omissions: ["C++ の既定の個数の型は BigInt です。図は小さい入力なので通常の整数で数えます。"],
    }),
    variant(VM, "knapsack_reconstruction", G_KNAP, {
      title: "ナップサックの復元（0-1・個数制限なし・個数制限・部分和）", keywords: "knapsack reconstruction 復元 restore take best_weight bitset subset sum 部分和 復元",
      fields: [choiceField("kind", "関数", [["zero_one", "zero_one_knapsack_reconstruct"], ["unbounded", "unbounded_knapsack_reconstruct"], ["bounded", "bounded_knapsack_reconstruct"], ["subset", "BitsetSubsetSumReconstruction"]]),
        numField("capacity", "容量（部分和は上限 maximum）", "ナップサックは 0〜12、部分和は 0〜24。"),
        rowsField("items", "品物：重さ 価値（個数制限は 重さ 価値 個数）", "0〜5 個。重さ 0〜12、価値 −99〜99、個数 0〜9（−1 は C++ が例外を投げる入力）。"),
        numsField("weights", "部分和：重さの列", "0〜6 個の 0〜30。"), numField("target", "部分和：復元する和", "−1〜30。")],
      stageNote: "品物の段ごとに「その重さで何個取ったか」を take に残し、最後に best_weight から逆にたどって個数を復元する",
      resultLabels: {best_value: "values.best_value()", best_weight: "best_weight()", counts: "restore(best_weight())", restore: "restore(target)"},
      examples: [
        {name: "C++ の使用例（0-1、容量 5）", input: {kind: "zero_one", capacity: 5, items: [[0, 3], [2, 4], [3, 5], [2, 4]], weights: [2, 3, 2], target: 5}},
        {name: "C++ の使用例（部分和 5 = 2 + 3）", input: {kind: "subset", capacity: 5, items: [], weights: [2, 3, 2], target: 5}},
        {name: "個数制限（容量 7）", input: {kind: "bounded", capacity: 7, items: [[3, 4, 1], [2, 3, 2]], weights: [], target: 0}},
        {name: "個数制限なし", input: {kind: "unbounded", capacity: 7, items: [[3, 4], [2, 3]], weights: [], target: 0}},
      ],
      points: ["take[i][w] は「品物 i の段で、重さちょうど w を作るのに品物 i を何個使ったか」。段ごとに別の表なので、後の品物に上書きされません。O(NW) 領域。",
        "restore(w) は最後の品物から、counts[i] = take[i][w]、w −= counts[i]·重さ と戻ります。best_weight() は最大価値を与える最小の重さです。",
        "部分和は 64 ビットの語でシフトと OR をしながら、新しく作れた和ごとに「どの品物で、どの和から来たか」を 1 回だけ記録します。restore(sum) はそれを逆にたどります。"],
      omissions: ["品物は 5 個、容量は 12（部分和は 24）までにしています。"],
    }),
    variant(VM, "small_weight_knapsack", G_KNAP, {
      title: "重さの種類が少ないナップサック", keywords: "small weight knapsack 重さ 種類 少ない 高速 ソート 貪欲 concave max plus",
      fields: [numField("capacity", "容量", "0〜12。"), KNAP_ITEMS(8, 12)],
      stageNote: "同じ重さの品物を価値の高い順に並べ、k 個取る価値の累積和（凹）を、重さ w の剰余類ごとに max-plus の積で合成する",
      resultLabels: {best_value: "best_value()"},
      examples: [
        {name: "C++ の使用例（容量 7）", input: {capacity: 7, items: [[2, 5], [2, 4], [2, 1], [3, 7], [3, 6], [0, 2]]}},
        {name: "重さが 1 種類", input: {capacity: 6, items: [[2, 5], [2, 1], [2, 4]]}},
      ],
      points: ["同じ重さ w の品物は、価値の高い順に取るのが最良です。k 個取る価値 g(k) は累積和で、増え方が減っていく（凹）列になります。",
        "dp を w で割った余りごとに分けると、更新は dp'[r + t·w] = max_k dp[r + (t − k)·w] + g(k) という max-plus の積です。g が凹なので最良の k の位置が t について単調になり、分割統治で求めます。",
        "重さの種類を D として O(n log n + D·W log W)。重さ 0 の品物は正の価値をまとめて dp[0] に足します。"],
      omissions: ["品物は 8 個、容量は 12 までにしています。"],
    }),
    variant(VM, "branch_bound_knapsack", G_KNAP, {
      title: "分枝限定法のナップサック", keywords: "branch and bound knapsack 分枝限定 分数ナップサック 上界 枝刈り 価値密度",
      fields: [numField("capacity", "容量", "−1〜30（−1 は C++ が例外を投げる入力）。"), KNAP_ITEMS(7, 30)],
      stageNote: "価値密度の高い順に「取る・取らない」を深さ優先で決め、分数ナップサックの上界が最良以下の枝を刈る",
      resultLabels: {value: "value", weight: "weight", items: "items（品物の番号）", visited_nodes: "visited_nodes"},
      examples: [
        {name: "C++ の使用例（容量 7）", input: {capacity: 7, items: [[3, 4], [4, 5], [5, 9]]}},
        {name: "刈る枝が多い", input: {capacity: 10, items: [[5, 10], [4, 7], [6, 8], [3, 4], [2, 2]]}},
      ],
      points: ["品物を価値 / 重さの高い順（交差積で比べ、浮動小数点を使わない）に並べ、先頭から取る・取らないを決めます。",
        "残りを分数で詰めた価値（分数ナップサック）が上界です。上界が今の最良以下なら、その枝はこれ以上良くならないので刈ります。",
        "最悪は指数時間ですが、上界が効くと訪れる節は少なくなります。visited_nodes は訪れた節の数です。"],
      omissions: ["品物は 7 個、容量は 30 までにしています。"],
    }),
    variant(VM, "knuth_optimization", G_SHAPE, {
      title: "Knuth 最適化（区間 DP を O(N²) に）", keywords: "knuth optimization knuth yao 区間 dp 分割点 単調 o(n^2) 四角不等式",
      fields: [numsField("a", "塊の重さ a（空白区切り）", "0〜8 個の 0〜99。cost(l, r) = a[l] + … + a[r − 1]。")],
      stageNote: "最良の分け目が opt[l][r − 1] ≤ opt[l][r] ≤ opt[l + 1][r] を満たすので、分け目を調べる範囲をその間だけにする",
      resultLabels: {value: "value()", merge_order: "merge_order()"},
      examples: [
        {name: "C++ の使用例（10 20 30）", input: {a: [10, 20, 30]}},
        {name: "5 つの塊", input: {a: [4, 1, 3, 2, 5]}},
      ],
      points: ["dp[l][r] = min_k dp[l][k] + dp[k][r] + cost(l, r)。cost が分け目に依存せず、四角不等式と単調性を満たすと、最良の分け目が単調になります。",
        "長さ 2 は k = l + 1 だけ、それ以上は split[l][r − 1]〜split[l + 1][r] の間だけを調べます。同じ値なら最初（小さい k）を残します。",
        "対角線ごとの調べる数の合計が O(N) になり、全体で O(N²) 時間・領域です。結果の形は interval_dp と同じです。"],
      omissions: ["塊は 8 個までにしています。"],
    }),
    variant(VM, "divide_conquer_dp", G_MONGE, {
      title: "分割統治 DP（連続区間への分割）", keywords: "divide and conquer dp 分割統治 monotone 最適化 区間 分割 k 個",
      fields: [numsField("a", "値 a（空白区切り）", "0〜8 個の 0〜20。cost(l, r) = (a[l] + … + a[r − 1])²。"), numField("groups", "区間の数", "0〜4。")],
      stageNote: "段ごとに next[r] = min_l prev[l] + cost(l, r) を、真ん中の r の最良 l を求めて左右の探索範囲を狭める再帰で計算する",
      resultLabels: {value: "dp[groups][n]", partitions: "partitions(groups, n)"},
      examples: [
        {name: "C++ の使用例（1 2 3 を 2 区間）", input: {a: [1, 2, 3], groups: 2}},
        {name: "6 個を 3 区間", input: {a: [4, 1, 5, 2, 6, 3], groups: 3}},
        {name: "区間が多すぎる", input: {a: [1, 2], groups: 3}},
      ],
      points: ["[0, n) をちょうど groups 個の空でない連続区間に分けます。最良の l（最左）が r について単調なら、真ん中の r の最良 l で左右の範囲を分けられます。",
        "1 段は O(n log n) 回の cost 評価で、全体は O(groups·n log n)。到達できない状態は nullopt のまま進めます。",
        "partitions(groups, end) は parent をたどって [l, r) の組を左から並べて返します。"],
      omissions: ["値は 8 個、区間は 4 個までにしています。"],
    }),
    variant(VM, "monotone_minima", G_MONGE, {
      title: "Monotone Minima（行最小の位置が単調な行列）", keywords: "monotone minima 行最小 単調 分割統治 argmin totally monotone",
      fields: [MATRIX("matrix", "行列（1 行に 1 行）", "0〜6 行、1〜8 列の −99〜99。")],
      stageNote: "真ん中の行の最左の最小位置を求め、上の行はそれより左、下の行はそれより右だけを調べる",
      resultLabels: {answer: "monotone_minima(rows, cols, get)"},
      examples: [
        {name: "C++ の使用例（(r − c)²、4 × 6）", input: {matrix: range(0, 4).map(r => range(0, 6).map(c => (r - c) ** 2))}},
        {name: "Monge 行列", input: {matrix: [[3, 5, 9, 14, 20], [2, 2, 4, 7, 11], [4, 3, 3, 4, 6], [8, 6, 4, 3, 3]]}},
        {name: "単調でない行列（前提を破る）", input: {matrix: [[1, 5, 0], [0, 5, 5], [5, 0, 5]]}},
      ],
      points: ["各行の最左の最小位置 argmin(i) が i について広義単調増加である行列で使えます。",
        "真ん中の行 m の argmin を探し、上半分は [左端, argmin(m)]、下半分は [argmin(m), 右端] だけを再帰で調べます。O(rows + cols·log rows) 回の評価。",
        "前提を満たさない行列でも動きますが、返す位置が本当の最小とは限りません（C++ は確かめません）。"],
      omissions: ["行列は 6 行 8 列までにしています。"],
    }),
    variant(VM, "smawk", G_MONGE, {
      title: "SMAWK（totally monotone 行列の行最小）", keywords: "smawk totally monotone 行最小 reduce interpolate 線形時間",
      fields: [MATRIX("matrix", "行列（1 行に 1 行）", "0〜6 行、1〜8 列の −99〜99。")],
      stageNote: "列を候補の行数まで減らし（REDUCE）、奇数行だけ再帰で解いて、偶数行は隣の答えの間だけ調べる（INTERPOLATE）",
      resultLabels: {answer: "smawk(rows, cols, get)"},
      examples: [
        {name: "C++ の使用例（(r − c)²、4 × 6）", input: {matrix: range(0, 4).map(r => range(0, 6).map(c => (r - c) ** 2))}},
        {name: "Monge 行列", input: {matrix: [[3, 5, 9, 14, 20], [2, 2, 4, 7, 11], [4, 3, 3, 4, 6], [8, 6, 4, 3, 3]]}},
      ],
      points: ["totally monotone（どの 2 × 2 部分行列でも行最小の位置が逆転しない）行列の、各行の最左の最小位置を O(rows + cols) 回の評価で求めます。",
        "REDUCE：スタックに列を積み、上の行で負ける列を捨てて、列の数を行の数以下にします。",
        "奇数番目の行だけで再帰し、偶数番目の行は上下の行の答えの間だけを調べます。Monge 行列は totally monotone です。"],
      omissions: ["行列は 6 行 8 列までにしています。"],
    }),
    variant(VM, "larsch", G_MONGE, {
      title: "LARSCH（下三角 totally monotone 行列のオンライン行最小）", keywords: "larsch online 行最小 下三角 totally monotone noshi91 オンライン",
      fields: [MATRIX("matrix", "下三角の行列 f（j > i は -）", "0〜7 行の正方行列。j ≤ i は −99〜99、j > i は -（どの値より大きい）。")],
      prepare: input => ({...input, matrix: dashToNull(input.matrix)}),
      stageNote: "行を上から 1 行ずつ渡し、行と列を交互に半分にする縮約を再帰で重ねて、その行の最左の最小位置をすぐ返す",
      resultLabels: {argmin: "next_argmin() を n 回", evaluations: "f の評価回数"},
      examples: [
        {name: "C++ の使用例（(i − j)²、n = 3）", input: {matrix: [[0, "-", "-"], [1, 0, "-"], [4, 1, 0]]}},
        {name: "Monge 下三角（n = 5）", input: {matrix: [[2, "-", "-", "-", "-"], [3, 4, "-", "-", "-"], [6, 5, 7, "-", "-"], [11, 8, 8, 11, "-"], [18, 13, 11, 12, 16]]}},
      ],
      points: ["行 i の値 f(i, j) が、それより前の行の答えに依存してよい（オンライン）ときに使えます。Monge な最短路 DP の高速化に使います。",
        "Row（奇数行を子の Column に任せる）と Column（不要な列を捨てる）の縮約を交互に再帰させ、全体で O(n) 回の評価にします（noshi91 の実装の移植）。",
        "f(i, j) は j > i で「どの有限値より大きい」値を返す必要があります。"],
      omissions: ["行列は 7 × 7 までにしています。"],
    }),
    variant(VM, "monge_shortest_path", G_MONGE, {
      title: "Monge な重みの最短路（LARSCH）", keywords: "monge shortest path 最短路 larsch dag 完全 前向き",
      fields: [numsField("x", "座標 x（小さい順）", "1〜8 個の −20〜20。頂点 0〜n。"), numsField("w", "頂点に入る費用 w", "x と同じ個数の 0〜99。")],
      stageNote: "頂点 0〜n の前向き完全 DAG。cost(i, j) = (x[j] − x[i])² + w[j]。dist[v] を LARSCH で 1 頂点ずつ確定する",
      resultLabels: {distance: "distance[n]", path: "path_to(n)"},
      examples: [
        {name: "C++ の使用例（(j − i)²、n = 4）", input: {x: [0, 1, 2, 3, 4], w: [0, 0, 0, 0, 0]}},
        {name: "入る費用が重い頂点を避ける", input: {x: [0, 1, 3, 4, 6, 7], w: [0, 9, 2, 9, 1, 0]}},
      ],
      points: ["dist[v] = min_{u < v} dist[u] + cost(u, v)。cost が Monge なら、行 v − 1・列 u の行列は下三角 totally monotone です。",
        "dist[v] を決めるのに使う値 dist[u] は u < v の確定済みの値だけなので、LARSCH に 1 行ずつ渡して O(n) 回の cost 評価で解けます。",
        "parent をたどる path_to(v) で道を復元します。cost が Monge かどうかは C++ は確かめません（図は x を小さい順にして Monge にしています）。"],
      omissions: ["頂点は 8 個までにしています。"],
    }),
    variant(VM, "monge_shortest_path_k_edges", G_MONGE, {
      title: "Monge な重みのちょうど k 辺の最短路", keywords: "monge shortest path k edges 辺数 ちょうど k smawk",
      fields: [numsField("x", "座標 x（小さい順）", "1〜8 個の −20〜20。"), numsField("w", "頂点に入る費用 w", "x と同じ個数の 0〜99。"), numField("k", "辺の数 k", "0〜8（−1 は C++ が例外を投げる入力）。")],
      stageNote: "段 s で next[v] = min_{u < v} prev[u] + cost(u, v) を、各段を SMAWK で O(n) にして k 段くり返す",
      resultLabels: {cost: "cost", vertices: "vertices"},
      examples: [
        {name: "C++ の使用例（(j − i)²、n = 5、k = 2）", input: {x: [0, 1, 2, 3, 4, 5], w: [0, 0, 0, 0, 0, 0], k: 2}},
        {name: "k = 3", input: {x: [0, 1, 3, 4, 6, 7], w: [0, 9, 2, 9, 1, 0], k: 3}},
        {name: "k が大きすぎる（nullopt）", input: {x: [0, 1, 2], w: [0, 0, 0], k: 4}},
      ],
      points: ["0 から n へ、ちょうど k 本の辺を使う最短路です。段ごとの行列（行 v、列 u）は Monge なので SMAWK で行最小を求めます。O(k·n)。",
        "段 s で到達できるのは v ≥ s だけなので、行列の大きさは n − s + 1 です。u ≥ v の位置は「どの値より大きい」として扱います。",
        "k > n、または k = 0 で n > 0 のときは nullopt。k = 0、n = 0 なら費用 0 の道 [0] です。"],
      omissions: ["頂点は 8 個、k は 8 までにしています。"],
    }),
    variant(VM, "monge_matrix_product", G_MONGE, {
      title: "Monge 行列の min-plus 積", keywords: "monge matrix product min plus 積 smawk tropical",
      fields: [MATRIX("a", "行列 A（任意。1 行に 1 行）", "0〜4 行、0〜5 列の −99〜99。"), MATRIX("b", "行列 B（Monge。行の数は A の列の数）", "0〜5 行 0〜5 列の −99〜99。")],
      stageNote: "C[i][j] = min_k A[i][k] + B[k][j]。A の行ごとに、B を転置した行列へ SMAWK をかけて最左の k を求める",
      resultLabels: {value: "value", argmin: "argmin"},
      examples: [
        {name: "C++ の使用例（B = (k − j)²）", input: {a: [[0, 4, 2], [3, 0, 5]], b: [[0, 1, 4], [1, 0, 1], [4, 1, 0]]}},
        {name: "B が Monge でない（前提を破る）", input: {a: [[0, 0]], b: [[0, 5], [5, 0]]}},
      ],
      points: ["B が Monge（B[k][j] + B[k + 1][j + 1] ≤ B[k][j + 1] + B[k + 1][j]）なら、A の各行 i について「列 j の最良の k」が j について単調になります。",
        "行 i ごとに get(j, k) = A[i][k] + B[k][j] の行列へ SMAWK をかけ、O(rows·(inner + cols)) 回の評価で積を求めます。",
        "A は任意で構いません。B が Monge かは C++ は確かめず、図では前提を破ると注意を出します。"],
      omissions: ["行列は 4 × 5 と 5 × 5 までにしています。"],
    }),
    variant(VM, "min_plus_convolution", G_MONGE, {
      title: "Min-Plus 畳み込み（凸・凹の組み合わせ）", keywords: "min plus convolution 凸 凹 convex concave max plus 畳み込み smawk monotone",
      fields: [choiceField("kind", "関数", [["arbitrary_convex", "min_plus_convolution_arbitrary_convex"], ["convex_arbitrary", "min_plus_convolution_convex_arbitrary"], ["convex_convex", "min_plus_convolution_convex_convex"],
        ["arbitrary_concave", "min_plus_convolution_arbitrary_concave"], ["concave_arbitrary", "min_plus_convolution_concave_arbitrary"], ["concave_concave", "min_plus_convolution_concave_concave"], ["max_plus_concave_concave", "max_plus_convolution_concave_concave"]]),
        numsField("a", "列 a", "1〜7 個の −99〜99。"), numsField("b", "列 b", "1〜7 個の −99〜99。")],
      stageNote: "c[k] = min_{i + j = k} a[i] + b[j]。片方が凸なら行列 a[i] + b[k − i] が単調で、凸どうしなら差分を併合するだけになる",
      resultLabels: {c: "戻り値 c"},
      examples: [
        {name: "C++ の使用例（任意 × 凸）", input: {kind: "arbitrary_convex", a: [3, 0, 4], b: [0, 1, 4]}},
        {name: "C++ の使用例（任意 × 凹）", input: {kind: "arbitrary_concave", a: [3, 1, 4], b: [0, 3, 4]}},
        {name: "凸 × 凸（差分の併合）", input: {kind: "convex_convex", a: [4, 1, 0, 2], b: [3, 1, 1]}},
        {name: "凹 × 凹の max-plus", input: {kind: "max_plus_concave_concave", a: [0, 4, 6, 7], b: [1, 3, 4]}},
      ],
      points: ["凸 × 凸：c[0] = a[0] + b[0] から、2 つの差分列を小さい順に併合して足していきます。O(n + m)。",
        "任意 × 凸：k ごとの最良の i が単調なので、真ん中の k の最良で左右の範囲を分ける分割統治で O((n + m) log(n + m))。convex_arbitrary は引数を入れ替えて呼びます。",
        "任意 × 凹：a を長さ m 以下のブロックに分け、ブロックの前半・後半それぞれで候補の包絡（deque と二分探索）を作って小さい方を取ります。O(n log(m + 1) + m)。凹 × 凹は有効な範囲の両端の 2 通りだけを比べます。"],
      omissions: ["列は 7 個までにしています。凸・凹かは C++ は確かめず、図では前提を破ると注意を出します。"],
    }),
    variant(VM, "aliens_trick", G_MONGE, {
      title: "Aliens Trick（WQS 二分探索）", keywords: "aliens trick wqs binary search lagrange 罰則 ちょうど k 個 凸",
      fields: [numsField("f", "F(0), F(1), …（k 個使う最小値）", "1〜9 個の −99〜99。凸のとき正しく動きます。"), numField("k", "使う個数 k", "0〜9（−1 は C++ が例外を投げる入力）。"),
        numField("low", "罰則の下限 low", "−99〜99。"), numField("high", "罰則の上限 high", "−99〜99。low 以上。")],
      stageNote: "1 個ごとに罰則 p を足した問題 min_j F(j) + p·j を解き（oracle）、選ぶ個数が k になる p を二分探索する",
      resultLabels: {value: "value（= F(k)）", penalty: "penalty", relaxed: "relaxed（oracle の値と個数）"},
      examples: [
        {name: "C++ の使用例（F(k) = (k − 3)²、k = 2）", input: {f: [9, 4, 1, 0, 1, 4, 9], k: 2, low: -20, high: 20}},
        {name: "凸でない F（前提を破る）", input: {f: [0, 5, 1, 6], k: 1, low: -20, high: 20}},
        {name: "範囲が狭すぎる（nullopt）", input: {f: [9, 4, 1, 0], k: 1, low: 5, high: 9}},
      ],
      points: ["F が凸なら、罰則 p を大きくすると oracle が選ぶ個数は減ります。oracle(low) の個数が k 以上、oracle(high) が k 以下なら、k 個を選ぶ p があります。",
        "個数 ≥ k の最大の p を二分探索し、value = oracle(p).value − p·k を返します。同じ値なら個数の多い方を選ぶ oracle が前提です。",
        "oracle を O(log(high − low)) 回呼ぶだけです。範囲の外なら nullopt を返します。"],
      omissions: ["F は 9 個までの表で与えます（C++ では oracle を関数で渡します）。"],
    }),
    variant(VM, "dynamic_finite_state_dp", G_MAT, {
      title: "動的な有限状態 DP（min-plus 行列のセグメント木）", keywords: "dynamic finite state dp 有限状態 遷移行列 min plus トロピカル セグメント木 set product restore",
      fields: [numField("states", "状態数 k", "1〜3。"),
        linesField("transitions", "遷移の行列（1 行に 1 位置。行列の行を「/」で区切り、- は遷移なし）", "0〜6 個。各行列は k × k、値は −99〜99 か -。")],
      ops: {set: OPS([["p", "位置 p"], ["matrix", "行列（空白なしで 2,5/2,1 の形）", "string"]], "位置 p の行列を変える set(p, 行列)", false),
        product: OPS([["l", "l"], ["r", "r"]], "区間の積 product(l, r)"), all_product: OPS([], "全体の積 all_product()"),
        restore: OPS([["l", "l"], ["r", "r"], ["s", "source"], ["t", "target"]], "最小費用の状態列 restore(l, r, source, target)")},
      addHint: "操作は 8 個までです。set の行列は空白を入れず「2,5/2,1」のように書きます（- は遷移なし）。範囲外は C++ が例外を投げる入力です。",
      prepare: input => ({...input, transitions: (input.transitions || []).map(x => (Array.isArray(x) ? x.join(" ") : String(x)))}),
      stageNote: "位置ごとの遷移行列を葉に置き、(min, +) の行列積をセグメント木の節に保つ",
      resultLabels: {all_product: "all_product()"},
      examples: [
        {name: "C++ の使用例（2 状態・2 位置）", input: {states: 2, transitions: ["0 3 / 2 1", "1 0 / 4 2"], ops: [["all_product"], ["set", 0, "2,5/2,1"], ["all_product"], ["restore", 0, 2, 0, 1]]}},
        {name: "3 状態（- は遷移なし）", input: {states: 3, transitions: ["0 1 - / - 0 2 / 1 - 0", "0 - - / 3 0 - / - 1 0", "- 0 - / - - 0 / 0 - -"], ops: [["product", 0, 2], ["product", 1, 3], ["restore", 0, 3, 0, 2], ["restore", 2, 3, 0, 0]]}},
        {name: "届かない restore（nullopt）と空の区間", input: {states: 2, transitions: ["0 - / - 0", "- 1 / - -"], ops: [["restore", 0, 2, 1, 1], ["restore", 0, 2, 0, 1], ["product", 0, 0]]}},
      ],
      points: ["位置 i の遷移を k × k の行列 M_i（[a][b] は状態 a から b への費用。遷移なしは nullopt）で表すと、位置 l〜r − 1 を通る最小費用は (min, +) の積 M_l ⊗ … ⊗ M_{r−1} です。",
        "積は結合的なので、セグメント木の節に区間の積を持てます。set は葉から根までを作り直して O(k³ log n)、product(l, r) も O(k³ log n)、all_product は根を返すだけです。積の順は入れ替えません。",
        "restore(l, r, source, target) は葉を左から順に DP して親を覚え、{cost, states}（状態は r − l + 1 個）を返します。同点なら小さい直前状態を採ります。届かなければ nullopt。"],
      omissions: ["状態は 3 個、位置は 6 個、操作は 8 個までにしています。"],
    }),
    variant(VM, "online_offline_dp", G_MAT, {
      title: "オンライン畳み込み DP（CDQ 分割統治）", keywords: "online offline dp cdq 分割統治 relaxed convolution オンライン 畳み込み ntt 998244353 online_offline_convolution_dp",
      fields: [numsField("initial", "initial[i]", "0〜8 個の 0〜99。"), numsField("kernel", "kernel[d]（kernel[0] は使わない）", "0〜8 個の 0〜99。")],
      stageNote: "dp[i] = initial[i] + Σ_{j<i} dp[j]·kernel[i − j] を、左半分を確定 → 右半分へ畳み込みで寄与 → 右半分、の順で解く",
      resultLabels: {dp: "dp", last: "dp.back()"},
      examples: [
        {name: "C++ の使用例（1 0 0 0 0・0 1 1 1 1）", input: {initial: [1, 0, 0, 0, 0], kernel: [0, 1, 1, 1, 1]}},
        {name: "フィボナッチ（kernel = 0 1 1）", input: {initial: [1, 1, 0, 0, 0, 0, 0, 0], kernel: [0, 1, 1]}},
        {name: "空の列", input: {initial: [], kernel: [0, 1]}},
      ],
      points: ["dp[i] が前の dp[j] すべてに依存するので、kernel との畳み込み 1 回では求まりません（オンラインの依存）。",
        "[l, r) を半分に分け、左 [l, m) を解いて確定させてから、dp[l..m) と kernel の畳み込みで右 [m, r) への寄与をまとめて足し、右を解きます。",
        "畳み込みは NTT（法 998244353）で、全体 O(N log² N)。C++ には finish・transfer を自分で渡す汎用の版もあり、N 回の finish と N − 1 回の transfer を呼びます。"],
      omissions: ["列は 8 個までにしています。畳み込みは図では素朴に計算します（値は NTT と同じ）。"],
    }),
    variant(VM, "four_russians", G_MAT, {
      title: "Four Russians の Boolean 行列積", keywords: "four russians boolean matrix product ブール 行列積 bitset 表引き boolean_matrix_product_four_russians",
      fields: [linesField("a", "行列 A（1 行に 0/1 の文字列）", "0〜6 行、各 8 文字まで。行の長さは B の行の数にそろえます。"),
        linesField("b", "行列 B（1 行に 0/1 の文字列）", "0〜6 行、各 8 文字まで。"),
        numField("block_bits", "block_bits（塊の幅。0 は自動）", "0〜12（13 以上は C++ が例外を投げる入力）。")],
      prepare: input => ({...input, a: (input.a || []).map(x => (Array.isArray(x) ? x.join("") : String(x))), b: (input.b || []).map(x => (Array.isArray(x) ? x.join("") : String(x)))}),
      stageNote: "内側の次元を b 個ずつの塊に分け、塊ごとに B の行の OR を全 2^b 通り表にして、A の各行は表を 1 回引く",
      resultLabels: {c: "boolean_matrix_product_four_russians(a, b, block_bits)"},
      examples: [
        {name: "C++ の使用例（2 × 3 と 3 × 2、b = 2）", input: {a: ["101", "010"], b: ["01", "10", "11"], block_bits: 2}},
        {name: "自動の block_bits（0）", input: {a: ["1100", "0011", "1010", "0000"], b: ["10010", "01000", "00101", "10000"], block_bits: 0}},
        {name: "b = 1（表は 2 行）", input: {a: ["11", "01"], b: ["10", "01"], block_bits: 1}},
      ],
      points: ["C[i][j] = OR_k (A[i][k] AND B[k][j])。B の行をビット列（64 ビットの語）で持てば、A[i][k] = 1 の行を OR するだけです。",
        "k を b 個ずつの塊に分け、塊の中の 2^b 通りの選び方それぞれについて B の行の OR を前もって作ります（一番下の 1 を外した表に 1 行 OR するので 1 通り O(W)）。A の各行は塊ごとに 1 回表を引きます。",
        "W = ⌈N / 64⌉ として O(MK + KN + ⌈K / b⌉(2^b + M)W)。block_bits = 0 なら、2^b ≤ max(M, 2) となる最大の b（1〜12）を使います。"],
      omissions: ["行列は 6 行 × 8 列までにしています。図ではビット列を語にまとめず、0/1 の表で見せます。"],
    }),
  ];

  // ---- 直線・凸関数（convex_model.js）-----------------------------------------------------
  const HEIGHTS = [numsField("h", "高さ h（足場）", "0〜8 個の 0〜50。"), numField("c", "定数 C", "0〜99。")];
  const FROG = [
    {name: "C++ の使用例（h = 10 30 20、C = 10）", input: {h: [10, 30, 20], c: 10}},
    {name: "6 個の足場", input: {h: [1, 5, 2, 8, 3, 9], c: 3}},
    {name: "同じ高さ（同じ傾きの直線）", input: {h: [4, 4, 7, 4], c: 0}},
  ];
  const SLOPE_COMMON = {
    add_constant: OPS([["c", "c"]], "定数を足す add_constant(c)", false), prefix_min: OPS([], "f(x) ← min_{y ≤ x} f(y)　prefix_min()", false),
    suffix_min: OPS([], "f(x) ← min_{y ≥ x} f(y)　suffix_min()", false), shift: OPS([["a", "a"], ["b", "b"]], "f(x) ← min_{x − b ≤ y ≤ x − a} f(y)　shift(a, b)", false),
    evaluate: OPS([["x", "x"]], "f(x) を求める evaluate(x)"), argmin: OPS([], "最小になる x の範囲 argmin()"), minimum: OPS([], "最小値 minimum()"),
  };
  const CONVEX_MODES = !CM ? [] : [
    variant(CM, "convex_hull_trick_dp", G_LINE, {
      title: "Convex Hull Trick で DP を速く（CHT_min）", keywords: "convex hull trick cht 直線 最小 dp 高速化 frog カエル kactl line container CHT_min",
      source: "../../data_structure/ConvexHullTrick.hpp", fields: HEIGHTS,
      stageNote: "dp[i] = min_j dp[j] + (h[i] − h[j])² + C を、j ごとの直線 y = −2h[j]·x + dp[j] + h[j]² の x = h[i] での最小に直す",
      resultLabels: {dp: "dp", last: "dp.back()"},
      examples: FROG,
      points: ["(h[i] − h[j])² を展開すると h[i]² − 2h[i]h[j] + h[j]²。j に関係する部分は傾き −2h[j]・切片 dp[j] + h[j]² の直線の値なので、直線の集合への「x での最小値」の問い合わせに直せます。",
        "CHT_min は符号を反転して最大化の LineContainer（KACTL）に入れます。直線を傾きの順の multiset に置き、隣の直線との交点の床 p を持ち、包絡に出ない直線を消します。",
        "query(x) は p ≥ x となる最初の直線を二分探索します。追加・問い合わせとも O(log N) で全体 O(N log N)。傾きや x の単調性は要りません。"],
      omissions: ["高さは 8 個、0〜50 までにしています。"],
    }),
    variant(CM, "li_chao_tree", G_LINE, {
      title: "Li Chao 木（直線・線分の追加と最小値）", keywords: "li chao tree 李超 直線 線分 最小値 セグメント木 add_line add_segment query",
      fields: [numsField("xs", "問い合わせる座標 xs（先に登録）", "0〜8 個の −20〜20。重複はまとめます。")],
      ops: {add_line: OPS([["a", "傾き a"], ["b", "切片 b"]], "直線 y = ax + b を足す add_line(a, b)", false),
        add_segment: OPS([["l", "l"], ["r", "r"], ["a", "a"], ["b", "b"]], "x ∈ [l, r) だけに直線を足す add_segment(l, r, a, b)", false),
        query: OPS([["x", "x"]], "最小値 query(x)")},
      addHint: "操作は 10 個までです。query の x は登録した座標に限ります（それ以外は C++ が out_of_range を投げます）。",
      stageNote: "登録した座標の上のセグメント木で、各節に「区間の真ん中の座標で勝つ直線」を 1 本置き、負けた直線は勝てる側の子へ降ろす",
      resultLabels: {coordinates: "登録した座標（ソート・重複除去）"},
      examples: [
        {name: "C++ の使用例（直線 2 本と線分 1 本）", input: {xs: [0, 1, 2, 3], ops: [["add_line", 2, 1], ["add_line", -1, 5], ["add_segment", 1, 3, 0, -7], ["query", 0], ["query", 2], ["query", 3]]}},
        {name: "線分だけ（区間の外は nullopt）", input: {xs: [-2, 0, 2, 4], ops: [["add_segment", 0, 3, 1, 0], ["query", -2], ["query", 2], ["add_line", -1, 3], ["query", 4], ["query", -2]]}},
        {name: "4 本の直線の下側の包絡", input: {xs: [-3, -1, 1, 3], ops: [["add_line", 1, 0], ["add_line", -1, 0], ["add_line", 0, -1], ["add_line", 2, 3], ["query", -3], ["query", -1], ["query", 1], ["query", 3]]}},
      ],
      points: ["節に直線が無ければ置きます。あれば真ん中の座標で比べ、小さい方を節に残します。負けた方は、左端と真ん中で勝ち負けが変われば左、そうでなければ右の子へ降ろします（2 直線の交点は高々 1 つ）。",
        "query(x) は根から x の葉まで、通った節の直線の値の最小です。直線がどれも無ければ nullopt。",
        "add_line は O(log N)。add_segment(l, r, a, b) は [l, r) を覆う O(log N) 個の節にそれぞれ挿入するので O(log² N)。"],
      omissions: ["座標は 8 個、操作は 10 個までにしています。"],
    }),
    variant(CM, "li_chao_dp", G_LINE, {
      title: "Li Chao 木で DP を速く", keywords: "li chao tree dp 直線 最小 高速化 frog (h_i - h_j)^2",
      source: code("li_chao_tree"), fields: HEIGHTS,
      stageNote: "問い合わせる座標 h を先に Li Chao 木に登録し、直線 y = −2h[j]·x + dp[j] + h[j]² を足しながら x = h[i] の最小を引く",
      resultLabels: {dp: "dp", last: "dp.back()"},
      examples: FROG,
      points: ["convex_hull_trick_dp と同じ式変形で、dp[i] は直線の集合の x = h[i] での最小 + h[i]² + C です。",
        "Li Chao 木は問い合わせる座標を先に知る必要がある代わりに、包絡を保たず、直線を節に 1 本ずつ置くだけです。線分（add_segment）も扱えます。",
        "直線 N 本の追加と N 回の問い合わせで O(N log N)。"],
      omissions: ["高さは 8 個、0〜50 までにしています。"],
    }),
    variant(CM, "slope_trick", G_LINE, {
      title: "Slope Trick（区分線形の凸関数）", keywords: "slope trick 区分線形 凸関数 折れ点 ヒープ prefix_min suffix_min shift add_abs",
      fields: [],
      ops: {...SLOPE_COMMON, add_a_minus_x: OPS([["a", "a"]], "max(0, a − x) を足す add_a_minus_x(a)", false), add_x_minus_a: OPS([["a", "a"]], "max(0, x − a) を足す add_x_minus_a(a)", false),
        add_abs: OPS([["a", "a"]], "|x − a| を足す add_abs(a)", false)},
      addHint: "操作は 12 個まで、引数は −50〜50 です。shift(a, b) は a ≤ b（逆は C++ が例外を投げる入力）。",
      stageNote: "最小値 min_f と、傾きが 1 ずつ変わる折れ点を左右 2 つのヒープ（L は最大、R は最小を取り出す）に持ち、平行移動はずらす量だけ足す",
      resultLabels: {minimum: "minimum()", argmin: "argmin()"},
      examples: [
        {name: "C++ の使用例（|x − 1| + |x − 5| をずらす）", input: {ops: [["add_abs", 1], ["add_abs", 5], ["shift", -1, 2], ["minimum"], ["argmin"]]}},
        {name: "広義単調増加にする（prefix_min）", input: {ops: [["add_abs", 3], ["prefix_min"], ["add_abs", 1], ["prefix_min"], ["add_abs", 4], ["minimum"], ["argmin"]]}},
        {name: "片側の関数と evaluate", input: {ops: [["add_a_minus_x", 2], ["add_x_minus_a", 5], ["add_constant", 3], ["evaluate", 0], ["evaluate", 4], ["argmin"], ["suffix_min"], ["evaluate", 0]]}},
      ],
      points: ["f は区分線形の凸関数です。L の折れ点を越えて左へ行くと傾きが 1 ずつ減り、R の折れ点を越えて右へ行くと 1 ずつ増えます。L の最大〜R の最小が、最小値 min_f の平らな部分です。",
        "add_x_minus_a(a)：a が L の最大より小さければ、min_f に（L の最大 − a）を足し、L の最大を R へ移して a を L に入れます。そうでなければ a を R に入れるだけ。add_a_minus_x はその逆、add_abs は両方です。各 O(log N)。",
        "prefix_min は R を、suffix_min は L を空にします。shift(a, b) は L 全体を a、R 全体を b ずらすだけで O(1)（ずらす量を別に持つ）。"],
      omissions: ["操作は 12 個、値は −50〜50 までにしています。merge（2 つの関数の和）は図にしていません。"],
    }),
    variant(CM, "weighted_slope_trick", G_LINE, {
      title: "重み付き Slope Trick（折れ点を重みで束ねる）", keywords: "weighted slope trick 重み 折れ点 map reflect breakpoint_count bigint",
      fields: [],
      ops: {...SLOPE_COMMON, add_a_minus_x: OPS([["a", "a"], ["w", "重み w"]], "w·max(0, a − x) を足す add_a_minus_x(a, w)", false),
        add_x_minus_a: OPS([["a", "a"], ["w", "重み w"]], "w·max(0, x − a) を足す add_x_minus_a(a, w)", false), add_abs: OPS([["a", "a"], ["w", "重み w"]], "w·|x − a| を足す add_abs(a, w)", false),
        reflect: OPS([], "f(x) ← f(−x)　reflect()", false), breakpoint_count: OPS([], "折れ点の座標の数 breakpoint_count()")},
      addHint: "操作は 12 個まで、引数は −50〜50 です。重みは 0 以上（負は C++ が例外を投げる入力）、shift(a, b) は a ≤ b。",
      stageNote: "同じ座標の折れ点を「座標 → 重み」の map にまとめ、w·max(0, x − a) を一度に足す",
      resultLabels: {minimum: "minimum()", argmin: "argmin()"},
      examples: [
        {name: "C++ の使用例（2|x − 1| + 3|x − 5|、ずらして反転）", input: {ops: [["add_abs", 1, 2], ["add_abs", 5, 3], ["shift", -1, 2], ["reflect"], ["minimum"], ["argmin"], ["evaluate", 0]]}},
        {name: "同じ座標をまとめる", input: {ops: [["add_abs", 2, 3], ["add_abs", 2, 1], ["add_x_minus_a", 0, 5], ["breakpoint_count"], ["evaluate", 5], ["argmin"]]}},
      ],
      points: ["SlopeTrick で同じ折れ点を w 回積む代わりに、座標ごとに重み（傾きの変化量）を持ちます。重みが大きくても手間は増えません。",
        "add_x_minus_a(a, w)：L の大きい座標から、a より右にある折れ点 x を重みの分だけ R へ移し（L には同じ重みで a を入れる）、min_f に（x − a）× 移した重み を足します。余った重みは R の a に置きます。add_a_minus_x はその逆です。",
        "reflect は f(x) ← f(−x)：L と R を入れ替えて座標の符号を反転します。breakpoint_count は束ねた後の座標の数です。C++ は値を BigInt で持ちます。"],
      omissions: ["操作は 12 個、値は −50〜50 までにしています（図は通常の整数）。merge は図にしていません。"],
    }),
  ];

  // ---- 状態空間の探索（search_model.js）---------------------------------------------------
  const SEARCH_RESULT = {cost: "result->cost", states: "result->states", actions: "result->actions", expanded: "result->expanded"};
  const WEIGHTED_FIELDS = [numField("n", "状態の数 n", "1〜8。"), rowsField("edges", "遷移：u v 費用（入力の順が action の番号）", "0〜14 本。費用は 0〜99。"),
    numsField("h", "ヒューリスティック h(v)", "n 個の 0〜99。goal は 0。"), numField("start", "start", "0〜n − 1。"), numField("goal", "goal", "0〜n − 1。")];
  const DOC_GRAPH = {n: 4, edges: [[0, 1, 5], [0, 2, 1], [1, 3, 10], [2, 1, 1]], h: [0, 0, 11, 0], start: 0, goal: 3};
  const SEARCH_MODES = !SM ? [] : [
    variant(SM, "frontier_dp", G_SEARCH, {
      title: "フロンティア法（Hamiltonian path・cycle・次数指定の数え上げ）", keywords: "frontier dp フロンティア法 simpath hamiltonian path cycle 数え上げ 境界 連結成分 frontier_connected_degree_count",
      graph: true,
      fields: [numField("n", "頂点数 n", "0〜7。"), rowsField("edges", "辺：u v（入力の順に処理）", "0〜12 本。u ≠ v（自己ループは C++ が例外を投げる入力）。"),
        choiceField("kind", "数えるもの", [["path", "frontier_hamiltonian_path_count（source–target の Hamiltonian path）"], ["cycle", "frontier_hamiltonian_cycle_count（Hamiltonian cycle）"], ["degree", "frontier_connected_degree_count（次数を指定した連結な辺部分集合）"]]),
        numField("source", "path：source", "0〜n − 1。"), numField("target", "path：target", "0〜n − 1。"), numsField("degrees", "degree：各頂点の次数", "n 個の 0〜2。")],
      stageNote: "辺を 1 本ずつ使う・使わないで分け、まだ辺が残る頂点（境界）の次数と連結成分の番号だけを状態に持つ",
      resultLabels: {count: "count"},
      examples: [
        {name: "C++ の使用例（4 頂点の閉路で path 0 → 3）", input: {n: 4, edges: [[0, 1], [1, 2], [2, 3], [3, 0]], kind: "path", source: 0, target: 3, degrees: [0, 0, 0, 0]}},
        {name: "C++ の使用例（同じグラフの cycle）", input: {n: 4, edges: [[0, 1], [1, 2], [2, 3], [3, 0]], kind: "cycle", source: 0, target: 3, degrees: [0, 0, 0, 0]}},
        {name: "2 × 3 のグリッドの cycle", input: {n: 6, edges: [[0, 1], [1, 2], [0, 3], [1, 4], [2, 5], [3, 4], [4, 5]], kind: "cycle", source: 0, target: 5, degrees: [0, 0, 0, 0, 0, 0]}},
        {name: "次数指定（三角形だけ）", input: {n: 4, edges: [[0, 1], [1, 2], [2, 3], [3, 0], [0, 2]], kind: "degree", source: 0, target: 3, degrees: [2, 2, 2, 0]}},
      ],
      points: ["Hamiltonian path は「端の 2 頂点が次数 1、他が次数 2 で、使う辺が 1 つにつながる」辺部分集合、cycle は全頂点が次数 2 のものとして数えます。",
        "辺を入力の順に処理し、まだ辺の残る頂点（境界）の次数と、使った辺でつながる成分の番号だけを状態にします。頂点は最後の辺を処理したら忘れ、そのとき次数が指定どおりかを確かめます。",
        "成分が閉じて境界から消えたら、それ以降に辺を使うと連結でなくなるので finished として扱います。状態数 S は境界の幅に指数的で、時間はおよそ O(m·S·w log S)。辺の順（細長いグリッドは列ごと）で S が変わります。"],
      omissions: ["頂点は 7 個、辺は 12 本までにしています。C++ の既定の個数の型は BigInt です。"],
    }),
    variant(SM, "exact_cover", G_SEARCH, {
      title: "Exact Cover（Dancing Links）", keywords: "exact cover dancing links dlx algorithm x 完全被覆 knuth primary secondary enumerate solve",
      fields: [numField("primary", "primary 列の数（ちょうど 1 回覆う）", "0〜8。"), numField("secondary", "secondary 列の数（高々 1 回）", "0〜4。列の番号は primary の後に続きます。"),
        rowsField("rows", "行：覆う列の番号（1 行に 1 個）", "0〜10 行。primary 列を 1 個以上含め、同じ列は 1 回まで。"),
        choiceField("task", "呼ぶ関数", [["enumerate", "enumerate（解をすべて数える）"], ["solve", "solve（最初の解）"]])],
      stageNote: "覆っていない primary 列のうち候補の行が最も少ない列を選び、その列を覆う行を順に試す（Algorithm X）",
      resultLabels: {count: "enumerate の戻り値（解の数）", solution: "*solve()（行の番号）"},
      examples: [
        {name: "C++ の使用例（enumerate）", input: {primary: 3, secondary: 0, rows: [[0, 1], [2], [0], [1, 2]], task: "enumerate"}},
        {name: "C++ の使用例（solve）", input: {primary: 3, secondary: 0, rows: [[0, 1], [2], [0], [1, 2]], task: "solve"}},
        {name: "secondary 列（高々 1 回）", input: {primary: 3, secondary: 1, rows: [[0, 3], [1, 3], [0, 1], [2], [1, 2, 3]], task: "enumerate"}},
      ],
      points: ["Knuth の Algorithm X：まだ覆っていない primary 列を 1 つ選び、その列を覆う行を順に試します。行を選んだら、その行が覆う列と、それらと重なる行を取り外して再帰します。",
        "列は候補の行が最も少ないものを選びます（同数なら番号の小さい列）。候補が 0 なら行き止まりです。secondary 列は選ぶ対象にならず、高々 1 回だけ覆われます。",
        "Dancing Links は行列の 1 を上下左右の双方向リストでつなぎます。外した節は自分の隣を覚えているので、逆の順に戻すだけで元に戻せます。最悪は指数時間です。"],
      omissions: ["列は primary 8 個・secondary 4 個、行は 10 個までにしています。"],
    }),
    variant(SM, "sat_solver", G_SEARCH, {
      title: "SAT ソルバー（DPLL・2 つの見張りリテラル）", keywords: "sat solver dpll cnf 充足可能性 watched literals 単位伝播 unit propagation backtrack",
      fields: [numField("variables", "変数の数", "0〜6。"), rowsField("clauses", "節：リテラルを並べる（i は x_i、−i は ¬x_i）", "0〜10 節、各 6 個まで。"),
        numsField("assumptions", "solve に渡す仮定（リテラル）", "0〜6 個。")],
      stageNote: "単位伝播で決まる値をすべて割り当て、矛盾がなければ未定の変数を 1 つ真にして進み、矛盾したら直近の決定を反転する",
      resultLabels: {satisfiable: "bool(solve(assumptions))", assignment: "*solve(assumptions)（x1, x2, … を 1 / 0 で）"},
      examples: [
        {name: "C++ の使用例（充足する）", input: {variables: 3, clauses: [[1, 2], [-1, 3], [-2, 3], [-3, 2]], assumptions: []}},
        {name: "C++ の使用例（仮定 ¬x3 では充足しない）", input: {variables: 3, clauses: [[1, 2], [-1, 3], [-2, 3], [-3, 2]], assumptions: [-3]}},
        {name: "2 変数のすべての組を禁止", input: {variables: 2, clauses: [[1, 2], [-1, 2], [1, -2], [-1, -2]], assumptions: []}},
      ],
      points: ["各節の 2 つのリテラルを見張ります。見張りが偽になったら、偽でない別のリテラルへ見張りを移します。移せず、もう一方の見張りも真でなければ、それを真にする（単位伝播）か、すでに偽なら矛盾です。",
        "伝播で決まらなければ、未定の変数のうち節に現れる回数が最も多いものを真にして（decision）進みます。矛盾したら、まだ反転していない直近の decision まで割り当てを戻して反対の値を試し、無ければ充足不能です。",
        "x と ¬x を両方含む節は最初に除きます。単位節と仮定は最初に割り当てます。節の学習はしないので、最悪は変数の数に指数的な時間です。"],
      omissions: ["変数は 6 個、節は 10 個までにしています。"],
    }),
    variant(SM, "a_star", G_SEARCH, {
      title: "A* 探索", keywords: "a star a* 探索 ヒューリスティック 最短経路 heuristic 優先度付きキュー StateSearchResult",
      graph: true, fields: WEIGHTED_FIELDS,
      stageNote: "f = g + h が最小の節を取り出し、状態ごとの最良の g を良くする遷移だけを新しい節としてキューに入れる",
      resultLabels: SEARCH_RESULT,
      examples: [
        {name: "C++ の使用例", input: DOC_GRAPH},
        {name: "h が過大（最短でない答え）", input: {n: 5, edges: [[0, 1, 1], [0, 2, 4], [1, 2, 1], [2, 3, 1], [1, 3, 5], [3, 4, 1]], h: [3, 6, 2, 1, 0], start: 0, goal: 4}},
        {name: "goal に届かない（nullopt）", input: {n: 3, edges: [[0, 1, 2], [2, 1, 1]], h: [0, 0, 0], start: 0, goal: 2}},
      ],
      points: ["g は start からの費用、h は goal までの見積もりです。キューは (f, 節の番号) の小さい順。同じ状態にもっと良い g の節があれば、取り出した古い候補は捨てます。",
        "取り出した状態が goal なら終わり、親をたどって状態列と action 列を返します。h が真の距離以下（許容的）なら最短、さらに整合的なら各状態を高々 1 回展開します。",
        "h が過大だと最短でない費用を返すことがあります。goal に着いたとき h(goal) ≠ 0 なら C++ は invalid_argument を投げます。"],
      omissions: ["状態は 8 個、遷移は 14 本までにしています。C++ は状態を遷移関数で与えます（図では表で与えます）。"],
    }),
    variant(SM, "ida_star", G_SEARCH, {
      title: "IDA*（反復深化 A*）", keywords: "ida star ida* 反復深化 iterative deepening a* 深さ優先 bound ヒューリスティック",
      graph: true, fields: WEIGHTED_FIELDS,
      stageNote: "f = g + h が bound 以下の範囲を深さ優先でたどり、見つからなければ超えた f の最小を次の bound にしてやり直す",
      resultLabels: SEARCH_RESULT,
      examples: [
        {name: "C++ の使用例", input: DOC_GRAPH},
        {name: "bound を何度も上げる", input: {n: 5, edges: [[0, 1, 1], [0, 2, 4], [1, 2, 1], [2, 3, 1], [1, 3, 5], [3, 4, 1]], h: [3, 2, 2, 1, 0], start: 0, goal: 4}},
      ],
      points: ["最初の bound は h(start)。明示スタックで深さ優先にたどり、f が bound を超える遷移は進まずに、その f の最小を次の bound として覚えます。",
        "道の上にある状態には戻りません（閉路を避ける）。goal に着いたらその道を返します。h が許容的なら最短です。",
        "領域はスタックの深さ × 分岐数で済みますが、bound ごとに同じ節を何度も展開します（expanded はその合計）。"],
      omissions: ["状態は 8 個、遷移は 14 本までにしています。"],
    }),
    variant(SM, "bidirectional_search", G_SEARCH, {
      title: "双方向 BFS", keywords: "bidirectional search bfs 双方向 幅優先 meet in the middle 最短経路 逆辺 bidirectional_bfs",
      graph: true,
      fields: [numField("n", "状態の数 n", "1〜8。"), rowsField("edges", "遷移：u v（費用 1。入力の順が action の番号）", "0〜14 本。"), numField("start", "start", "0〜n − 1。"), numField("target", "target", "0〜n − 1。")],
      stageNote: "start から順向きに、target から逆向きに 1 層ずつ広げ、相手側で見た状態に着いたら出会い",
      resultLabels: SEARCH_RESULT,
      examples: [
        {name: "C++ の使用例", input: {n: 5, edges: [[0, 1], [0, 2], [1, 3], [2, 3], [3, 4]], start: 0, target: 4}},
        {name: "届かない（nullopt）", input: {n: 6, edges: [[0, 1], [1, 2], [3, 4], [4, 5]], start: 0, target: 5}},
        {name: "近道の辺", input: {n: 7, edges: [[0, 1], [0, 2], [1, 3], [2, 3], [3, 4], [4, 5], [5, 6], [0, 6]], start: 0, target: 6}},
      ],
      points: ["毎回 frontier（次に展開する層）の小さい側を 1 層まるごと展開します（同じなら start 側）。target 側は、入ってくる辺をたどる逆遷移関数で広げます。",
        "相手側で見た状態に着いたら、その層のうち合計の長さが最小の出会いを採り、両側の親をたどって状態列をつなぎます。",
        "片側が空になれば nullopt。start = target なら費用 0・状態 1 個。費用 1 以外の遷移は invalid_argument です。分岐数 b・距離 d なら、片側の BFS の O(b^d) に対しておよそ O(b^{d/2}) 個の状態で済みます。"],
      omissions: ["状態は 8 個、遷移は 14 本までにしています。"],
    }),
  ];

  const modes = [...CORE_MODES, ...VARIANT_MODES, ...CONVEX_MODES, ...SEARCH_MODES];
  // メニューは分類ごとにまとめる
  const ORDER = [G_SEQ, G_KNAP, G_SHAPE, G_MONGE, G_LINE, G_MAT, G_SEARCH];
  modes.sort((a, b) => ORDER.indexOf(a.menuGroup) - ORDER.indexOf(b.menuGroup));
  Viewer.start({folder: "dp_optimization", category: "dp_optimization", categoryName: "動的計画法・DP最適化", groupId: "optimization", groupName: "DP・最適化・探索", defaultMode: "lis", modes});
})();
