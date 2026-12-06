/* グラフの組合せ構造・数え上げ（graph_combinatorics）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 三角形・クリーク・最大クリーク・最大独立集合・彩色数・行列木定理の 6 件（と極大クリーク）は model.js（GraphCombinatoricsModel）の手順を共通の枠に載せ、
 * ほかの図解は variants_model.js（GraphCombinatoricsVariants）の計算モデルを使う。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, GraphCombinatoricsModel, GraphCombinatoricsVariants */
(function () {
  "use strict";
  const F = Figures, M = GraphCombinatoricsModel, LEGEND = F.LEGEND;
  const VM = typeof GraphCombinatoricsVariants === "object" ? GraphCombinatoricsVariants : null;
  const docs = name => `../../docs/graph_combinatorics/${name}.md`, code = name => `../../graph_combinatorics/${name}.hpp`;
  const fail = message => { throw new Error(message); };
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const set = xs => `{${xs.join(", ")}}`;
  function integer(x, lo, hi, name) {
    if (!Number.isInteger(x) || x < lo || x > hi) fail(lo > hi ? `${name}を指定できません（範囲が空です）。` : `${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  const nField = (max, min = 0, label = "頂点数 n") => ({key: "n", label, type: "number", hint: `${min}〜${max}。頂点は 0 から n − 1。`});
  const rowsField = (key, label, hint) => ({key, label, type: "rows", hint});
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const DIRECTED = choiceField("directed", "向き", [["directed", "有向"], ["undirected", "無向"]]);
  const UNDIRECTED_FIRST = choiceField("directed", "向き", [["undirected", "無向"], ["directed", "有向"]]);
  const SIMPLE_EDGES = rowsField("edges", "辺：u v（無向。1 行に 1 本。辺番号は上から 0, 1, …）", "0〜12 本。自己ループと、同じ 2 頂点を結ぶ 2 本目の辺は置けません（C++ は assert で止まります）。");
  const ANY_EDGES = rowsField("edges", "辺：u v（無向。1 行に 1 本。辺番号は上から 0, 1, …）", "0〜12 本。自己ループ・多重辺も置けます。");
  const SIMPLE_EDGES_THROW = rowsField("edges", "辺：u v（無向。1 行に 1 本。辺番号は上から 0, 1, …）", "0〜12 本。自己ループと、同じ 2 頂点を結ぶ 2 本目の辺は置けません（C++ は invalid_argument を投げます）。");
  const ARCS = rowsField("edges", "辺：u v（有向 u → v。1 行に 1 本。辺番号は上から 0, 1, …）", "0〜12 本。");

  // ---- 図の部品 -------------------------------------------------------------------------
  function graphPanel(title, g, {label = (e, id) => `#${id}`, mark = [], dashed = [], sub, top, classes, labels, active = [], activeEdges = [], columns, place} = {}) {
    const m = new Set(mark), d = new Set(dashed);
    return {title, place, graph: {n: g.n, directed: g.directed, labels, columns,
      edges: g.edges.map((e, id) => [e[0], e[1], label(e, id), [m.has(id) ? "mark" : "", d.has(id) ? "dashed" : ""].filter(Boolean).join(" ")]),
      sub, top, classes, active: active.filter(v => v >= 0), activeEdges: activeEdges.filter(e => e >= 0)}};
  }
  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [], empty = text => target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, text)));
      if (panel.graph) {
        const g = panel.graph;
        if (!g.n) { empty(panel.empty || "頂点がありません。"); continue; }
        // 頂点の下の値が前の手順と変わった頂点に印を付ける
        const oldSub = old && old.graph && old.graph.n === g.n && old.graph.sub ? old.graph.sub : null;
        const classes = range(0, g.n).map(v => [g.classes && g.classes[v], oldSub && g.sub && String(oldSub[v]) !== String(g.sub[v]) ? "changed" : ""].filter(Boolean).join(" "));
        F.graph(target, {n: g.n, edges: g.edges, undirected: !g.directed, circle: !g.columns, columns: g.columns, labels: g.labels || range(0, g.n).map(String),
          sublabels: g.sub, topLabels: g.top, activeVertices: g.active || [], activeEdges: g.activeEdges || [], nodeClasses: classes}, null, {title: panel.title});
      } else if (panel.tree) {
        const t = panel.tree, active = new Set(panel.active || []);
        if (!t.n) { empty(panel.empty || "節点がありません。"); continue; }
        F.graph(target, {n: t.n, tree: true, edges: t.edges, labels: t.labels || range(0, t.n).map(String), sublabels: t.sub, activeVertices: [...active],
          activeEdges: t.edges.map(([a, b], i) => (active.has(a) && active.has(b) ? i : -1)).filter(i => i >= 0), nodeClasses: t.classes}, null, {title: panel.title});
      } else if (panel.strip) {
        if (!panel.strip.length) empty(panel.empty || "要素がありません。");
        else F.strip(target, {values: panel.strip, prev: panel.fresh ? null : old && old.strip, active: i => hot.includes(i), title: panel.title,
          label: i => (panel.labels ? panel.labels[i] : i), state: i => (panel.states ? panel.states[i] || "" : "")});
      } else if (panel.columns) {
        if (!panel.rows.length) empty(panel.empty || "まだありません。");
        else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
      }
    }
  }
  const GRAPH_LEGEND = [LEGEND.now, ["edge-now", "いま調べている辺・道"], ["edge-mark", "選んだ辺・使った辺"], ["edge-dashed", "点線の辺（パネルの題で意味を説明）"],
    ["root", "太枠：選んだ頂点・terminal など（パネルの題で意味を説明）"], ["changed", "この手順で値が変わった頂点"]];

  // ---- 三角形・クリーク・最大クリーク・最大独立集合・彩色数・行列木定理（model.js）--------------------
  function readCore(mode, input) {
    const maxN = {cliques: 7, maximal_clique_enumeration: 7, coloring: 6, trees: 6}[mode] || 8;
    const n = integer(input.n, 0, maxN, "頂点数 n ");
    const rows = input.edges || [], weighted = mode === "trees";
    if (!Array.isArray(rows) || rows.length > 12) fail("辺は 0〜12 本にしてください。");
    if (rows.length && !n) fail("頂点がないので辺は置けません。");
    const seen = new Set();
    const edges = rows.map((row, i) => {
      const width = weighted ? 3 : 2;
      if (!Array.isArray(row) || row.length !== width || row.some(x => !Number.isInteger(x))) fail(`辺の ${i + 1} 行目は「${weighted ? "u v 重み" : "u v"}」の ${width} 個の整数にしてください。`);
      if (row[0] < 0 || row[0] >= n || row[1] < 0 || row[1] >= n) fail(`辺の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      if (weighted) integer(row[2], -99, 99, `辺の ${i + 1} 行目の重み `);
      else {
        const key = `${Math.min(row[0], row[1])},${Math.max(row[0], row[1])}`;
        if (row[0] === row[1]) fail(`辺の ${i + 1} 行目は自己ループです。このヘッダは単純な無向グラフ用です（C++ は assert で止まります）。`);
        if (seen.has(key)) fail(`辺の ${i + 1} 行目は前の辺と同じ 2 頂点を結びます。このヘッダは単純な無向グラフ用です（C++ は assert で止まります）。`);
        seen.add(key);
      }
      return row.slice();
    });
    const data = {n, edges};
    if (mode === "triangles" || mode === "cliques" || mode === "maximal_clique_enumeration") {
      const stop = input.stopAfter === undefined ? -1 : integer(input.stopAfter, -1, 50, "何個で止めるか ");
      if (stop === 0) fail("何個で止めるかは −1（止めない）か 1〜50 にしてください。");
      data.stopAfter = stop < 0 ? null : stop;
    }
    if (mode === "cliques" || mode === "maximal_clique_enumeration") { data.includeEmpty = pick(input, "include_empty", ["false", "true"], "include_empty") === "true"; data.maximal = mode === "maximal_clique_enumeration"; }
    if (mode === "trees") {
      data.weighted = pick(input, "weighted", ["count", "weighted"], "数え方") === "weighted";
      const removed = input.removed === undefined ? -1 : integer(input.removed, -1, Math.max(-1, n - 1), "除く頂点 removed_vertex ");
      if (!n && removed !== -1) fail("頂点がないときの除く頂点は −1 にしてください（C++ は assert で止まります）。");
      data.root = removed < 0 ? null : removed;
      data.mod = integer(input.mod === undefined ? 998244353 : input.mod, 2, 998244353, "素数 Mod ");
      for (let d = 2; d * d <= data.mod; d++) if (data.mod % d === 0) fail("Mod は素数にしてください（C++ は static_assert でコンパイルできません）。");
    }
    return data;
  }
  function pick(input, key, options, name) {
    const x = input[key] === undefined ? options[0] : input[key];
    if (!options.includes(x)) fail(`${name}は ${options.join(" / ")} のどれかにしてください。`);
    return x;
  }
  const verts = (mask, n) => range(0, n).filter(v => (mask >> v) & 1);
  const complementOf = data => { const has = new Set(data.edges.map(([u, v]) => `${Math.min(u, v)},${Math.max(u, v)}`)), edges = []; for (let u = 0; u < data.n; u++) for (let v = u + 1; v < data.n; v++) if (!has.has(`${u},${v}`)) edges.push([u, v]); return {n: data.n, directed: false, edges}; };
  function corePanels(mode, s, data) {
    const G = {n: data.n, directed: false, edges: data.edges}, cur = new Set(s.current || []);
    const solutionsTable = (head, title) => ({title, columns: ["番号", head, "頂点数"], rows: s.solutions.map((g, i) => [String(i), set(g), String(g.length)]), hot: s.phase === "found" ? [s.solutions.length - 1] : [], empty: "まだありません。"});
    if (mode === "triangles") {
      const oriented = s.oriented ? {n: data.n, directed: true, edges: s.oriented} : G;
      const [u, v, w] = s.current || [];
      const hotEdges = s.phase === "check" ? oriented.edges.map(([a, b], id) => ((a === u && b === v) || (a === v && b === w) ? id : -1)).filter(id => id >= 0) : [];
      return [graphPanel(s.oriented ? "(次数, 番号) の小さい方 → 大きい方へ向けた辺（頂点の上は次数。下の「印」は forward[u] に入っている頂点）" : "単純な無向グラフ", oriented, {label: () => "",
        top: s.degree ? s.degree.map(d => `次数 ${d}`) : undefined, sub: s.marks && s.phase !== "done" && s.phase !== "orient" ? s.marks.map(m => (m ? "印" : "")) : undefined,
        classes: range(0, data.n).map(x => (s.phase !== "done" && s.current && s.current[0] === x ? "root" : "")), active: [...cur], activeEdges: hotEdges}),
      solutionsTable("三角形（昇順）", "見つけた三角形")];
    }
    if (mode === "cliques" || mode === "maximal_clique_enumeration") {
      const P = new Set(s.candidates || []), X = new Set(s.excluded || []);
      return [graphPanel(data.maximal ? "グラフ（太枠はいまのクリーク R。下は P：まだ足せる候補、X：別の枝で調べ済み）" : "グラフ（太枠はいまのクリーク。下の「候補」は、まだ足せる大きい番号の頂点）", G, {label: () => "",
        classes: range(0, data.n).map(x => (cur.has(x) ? "root" : "")), active: s.phase === "pivot" && s.pivot >= 0 ? [s.pivot] : [...cur],
        sub: range(0, data.n).map(x => (P.has(x) ? (data.maximal ? "P" : "候補") : X.has(x) ? "X" : "")), activeEdges: data.edges.map(([a, b], id) => (cur.has(a) && cur.has(b) ? id : -1))}),
      solutionsTable(data.maximal ? "極大クリーク" : "クリーク", data.maximal ? "見つけた極大クリーク" : "見つけたクリーク（見つけた順）")];
    }
    if (mode === "maximum" || mode === "independent") {
      const P = new Set(s.candidates || []), best = new Set(s.best || []);
      const panels = [graphPanel(mode === "independent" ? "元のグラフ（太枠は最良の独立集合。下は候補の貪欲彩色の色）" : "グラフ（太枠は最良のクリーク。下は候補の貪欲彩色の色）", G, {label: () => "",
        classes: range(0, data.n).map(x => (best.has(x) ? "root" : "")), active: [...cur],
        sub: range(0, data.n).map(x => (P.has(x) && s.greedyColor[x] >= 0 && (s.phase === "bound" || s.phase === "prune" || s.phase === "search") ? `色 ${s.greedyColor[x]}` : P.has(x) ? "候補" : ""))})];
      if (mode === "independent") panels.push(graphPanel("補グラフ（元で辺のない 2 頂点を結ぶ。ここでのクリーク = 元の独立集合）", complementOf(data), {label: () => "", classes: range(0, data.n).map(x => (best.has(x) ? "root" : "")), active: [...cur]}));
      panels.push({title: "候補の並びと上界（色の番号順に並べ、後ろから分岐する。上界は「その頂点までで使った色の数」）", columns: ["位置", "頂点", "上界"],
        rows: (s.order || []).map((v, i) => [String(i), String(v), String(s.bounds[i])]), empty: "まだ彩色していません。"});
      return panels;
    }
    if (mode === "coloring") {
      const done = s.phase === "restore" || s.phase === "done";
      const rows = [];
      (s.dp || []).forEach((value, mask) => { if (mask && value !== null && value !== undefined) rows.push([String(mask), set(verts(mask, data.n)), s.independent[mask] ? "○" : "", String(value), set(verts(s.choice[mask], data.n))]); });
      return [graphPanel(done ? "最小の彩色（頂点の下は色の番号）" : `いまの集合 S（太枠）${(s.candidates || []).length ? "と、一色にする独立集合 I（強調）" : ""}`, G, {label: () => "",
        classes: range(0, data.n).map(x => (!done && cur.has(x) ? "root" : "")), active: done ? [...cur] : s.candidates || [],
        sub: done ? s.colors.map(c => (c >= 0 ? `色 ${c}` : "")) : undefined}),
      {title: "dp[S]（S を塗る最小の色数）と、そのとき一色にした独立集合（S は頂点の集合を 2 進数にした番号）", columns: ["S", "頂点", "独立", "dp[S]", "選んだ I"], rows,
        hot: rows.findIndex(r => r[0] === String(s.mask)) >= 0 ? [rows.findIndex(r => r[0] === String(s.mask))] : [], place: done ? "details" : undefined, empty: "まだありません。"},
      ...(done ? [{title: "色ごとの頂点（groups）", columns: ["色", "頂点"], rows: s.groups.map((g, i) => [String(i), set(g)])}] : [])];
    }
    const names = s.minorVertices && s.minorVertices.length ? s.minorVertices.map(String) : range(0, data.n).map(String);
    const matrix = s.matrix && s.matrix.length ? s.matrix : s.laplacian;
    return [graphPanel(`無向グラフ（辺の文字は 番号:重み${data.weighted ? "" : "。個数を数えるときは重みを使わない"}）`, {n: data.n, directed: false, edges: data.edges}, {label: (e, id) => `#${id}:${e[2]}`,
      activeEdges: s.activeEdge >= 0 ? [s.activeEdge] : [], classes: range(0, data.n).map(v => (s.root === v && s.minorVertices && s.minorVertices.length < data.n ? "root" : ""))}),
    {title: s.matrix && s.matrix.length ? `頂点 ${s.root} の行・列を除いた行列（mod ${s.mod}。行・列の名前は元の頂点番号）` : `ラプラシアン L（mod ${s.mod}）`, columns: ["", ...names],
      rows: (matrix || []).map((row, i) => [names[i], ...row.map(String)]), hot: s.row >= 0 ? [s.row] : s.pivot >= 0 ? [s.pivot] : [], empty: "頂点がありません。"}];
  }
  function coreState(mode, s) {
    if (mode === "triangles") return {found: s.solutions.length, ...(s.current && s.current.length ? {"u, v, w": s.current.join(", ")} : {})};
    if (mode === "cliques" || mode === "maximal_clique_enumeration") return {found: s.solutions.length, clique: set(s.current || []), ...(mode === "maximal_clique_enumeration" ? {P: set(s.candidates || []), X: set(s.excluded || [])} : {})};
    if (mode === "maximum" || mode === "independent") return {current: set(s.current || []), best: set(s.best || []), "刈った枝": s.pruned};
    if (mode === "coloring") return {S: s.mask, ...(s.dp && s.dp[s.mask] != null ? {"dp[S]": s.dp[s.mask]} : {}), ...(s.result ? {chromatic_number: s.result} : {})};
    return {determinant: s.determinant, ...(s.phase === "done" ? {result: s.result} : {})};
  }
  function coreResult(mode, s, data) {
    if (mode === "triangles") return {completed: s.stopped ? "false（止めた）" : "true", count: s.solutions.length, triangles: s.solutions.map(t => `(${t.join(", ")})`).join(" ") || "なし"};
    if (mode === "cliques" || mode === "maximal_clique_enumeration") return {completed: s.stopped ? "false（止めた）" : "true", count: s.solutions.length, cliques: s.solutions.map(set).join(" ") || "なし"};
    if (mode === "maximum" || mode === "independent") return {vertices: set(s.best), size: s.best.length};
    if (mode === "coloring") return {chromatic_number: s.result, color: `[${s.colors.join(", ")}]`, groups: s.groups.map(set).join(" ") || "なし"};
    return {result: s.result, call: `${data.weighted ? "count_weighted_spanning_trees" : "count_spanning_trees"}<${data.mod}>(g${data.root === null ? "" : `, ${data.root}`})`};
  }
  function coreRun(mode) {
    return input => {
      const data = readCore(mode, input), {frames, state} = M.trace(mode === "maximal_clique_enumeration" ? "cliques" : mode, data);
      return {steps: frames.map(s => ({title: s.title, detail: s.detail, op: 0, state: coreState(mode, s), panels: corePanels(mode, s, data)})), answers: {}, result: coreResult(mode, state, data)};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: GRAPH_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name), source: code(def.source || def.name), run: coreRun(id), draw: drawPanels};
  }
  const STOP = numField("stopAfter", "何個で止めるか（−1 で止めない）", "−1 か 1〜50。コールバックがその個数目で false を返したときの動きを見ます。");
  const EMPTY = choiceField("include_empty", "空集合も列挙するか include_empty", [["false", "false"], ["true", "true"]]);
  const G_SUB = "部分構造の列挙", G_OPT = "クリーク・独立集合・彩色", G_COUNT = "数え上げ（行列式・漸化式）", G_PATH = "パス・被覆・木", G_STRUCT = "同型・構造・次数列";
  const K4 = [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]], C5 = [[0, 1], [1, 2], [2, 3], [3, 4], [4, 0]];
  const K33 = [[0, 3], [0, 4], [0, 5], [1, 3], [1, 4], [1, 5], [2, 3], [2, 4], [2, 5]];
  const CORE_MODES = [
    core("triangles", G_SUB, {
      name: "triangle_enumeration", title: "三角形の列挙", keywords: "triangle 三角形 列挙 enumerate_triangles 次数 向き付け 3 閉路",
      fields: [nField(8), SIMPLE_EDGES, STOP],
      stageNote: "辺を (次数, 番号) の小さい方から大きい方へ向け、u の先に印を付けて u → v → w の w に印があれば三角形",
      resultLabels: {completed: "戻り値（最後まで列挙したか）", count: "見つけた数", triangles: "emit(u, v, w) の順"},
      examples: [
        {name: "C++ の使用例（三角形 1 つ）", input: {n: 3, edges: [[0, 1], [1, 2], [2, 0]], stopAfter: -1}},
        {name: "三角形が 2 つと尾", input: {n: 6, edges: [[0, 1], [0, 2], [1, 2], [2, 3], [2, 4], [3, 4], [4, 5]], stopAfter: -1}},
        {name: "K4（三角形 4 つ）を 2 個で止める", input: {n: 4, edges: K4, stopAfter: 2}},
      ],
      points: ["各辺を、(次数, 頂点番号) の組が小さい端から大きい端へ向けます。三角形の 3 辺はどれもこの順に向くので、組が最小の頂点 u から u → v → w と 1 通りにたどれます。",
        "u ごとに forward[u]（u から出る辺の先）に印を付け、v ∈ forward[u]、w ∈ forward[v] で w に印があれば三角形 {u, v, w} です。頂点を昇順に並べて emit(u, v, w) を呼びます。",
        "次数の大きい頂点から出る辺は少なくなるので、時間は O(E√E)。emit が false を返すとそこで止め、戻り値は false です。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。", "C++ は印を「何番目の u で付けたか」の数で持ち、u ごとに消しません。図では u ごとに印を付け直して見せます。"],
    }),
    core("cliques", G_SUB, {
      name: "clique_enumeration", title: "クリークの列挙", keywords: "clique クリーク 列挙 enumerate_cliques 完全部分グラフ",
      fields: [nField(7), SIMPLE_EDGES, EMPTY, STOP],
      stageNote: "頂点を番号の昇順にだけ足し、候補を「いまのクリークのどの頂点とも隣接する、より大きい番号の頂点」に絞る",
      resultLabels: {completed: "戻り値（最後まで列挙したか）", count: "見つけた数", cliques: "emit の順"},
      examples: [
        {name: "C++ の使用例（全部で 9 個）", input: {n: 4, edges: [[0, 1], [0, 2], [1, 2], [2, 3]], include_empty: "false", stopAfter: -1}},
        {name: "C++ の使用例（空集合の 1 件目で止める）", input: {n: 4, edges: [[0, 1], [0, 2], [1, 2], [2, 3]], include_empty: "true", stopAfter: 1}},
        {name: "完全グラフ K4（15 個）", input: {n: 4, edges: K4, include_empty: "false", stopAfter: -1}},
      ],
      points: ["空でないクリーク（どの 2 頂点も隣接する頂点集合）をすべて、ちょうど 1 回ずつ列挙します。include_empty が true なら最初に空集合も渡します。",
        "頂点は番号の昇順にしか足さないので、同じ集合を 2 回作りません。いまのクリークに v を足したら、残りの候補を「v より後ろで、v と隣接する頂点」に絞って再帰します。",
        "見つけるたびに emit を呼び、false が返ればそこで止めて戻り値 false。クリークの数を K とすると、時間は O(K·V) 程度で、K は最大 2^V です。"],
      omissions: ["頂点は 7 個、辺は 12 本までにしています。"],
    }),
    core("maximal_clique_enumeration", G_SUB, {
      name: "maximal_clique_enumeration", source: "clique_enumeration", title: "極大クリークの列挙（Bron–Kerbosch）", keywords: "maximal clique 極大クリーク bron kerbosch pivot enumerate_maximal_cliques",
      fields: [nField(7), SIMPLE_EDGES, EMPTY, STOP],
      stageNote: "いまのクリーク R、足せる候補 P、調べ済み X を持ち、pivot と隣接しない候補だけで枝分かれする",
      resultLabels: {completed: "戻り値（最後まで列挙したか）", count: "見つけた数", cliques: "emit の順（各クリークは昇順）"},
      examples: [
        {name: "C++ の使用例（パス 0–1–2）", input: {n: 3, edges: [[0, 1], [1, 2]], include_empty: "false", stopAfter: -1}},
        {name: "三角形と辺（{0,1,2} と {2,3}）", input: {n: 4, edges: [[0, 1], [0, 2], [1, 2], [2, 3]], include_empty: "false", stopAfter: -1}},
        {name: "閉路 C5（極大は 5 本の辺）", input: {n: 5, edges: C5, include_empty: "false", stopAfter: -1}},
      ],
      points: ["これ以上頂点を足せないクリーク（極大クリーク）だけを列挙します。P と X がどちらも空になったとき、R が極大です。",
        "P ∪ X から、P の中の隣の数が最も多い頂点を pivot に選びます（同じなら番号の小さい方）。pivot と隣接する候補は pivot と一緒に別の枝で見つかるので、P のうち pivot と隣接しない頂点だけで枝分かれします。",
        "v で枝分かれしたあとは v を P から X へ移し、同じ極大クリークを 2 回出しません。空グラフで include_empty が true のときだけ、空集合を 1 回出します。最悪 O(3^(V/3)) 個。"],
      omissions: ["頂点は 7 個、辺は 12 本までにしています。", "C++ は頂点集合を 64 ビットのマスクで持ちます（64 頂点まで）。"],
    }),
    core("maximum", G_OPT, {
      name: "maximum_clique", title: "最大クリーク（貪欲彩色の上界で枝刈り）", keywords: "maximum clique 最大クリーク 分枝限定 枝刈り 貪欲彩色 上界",
      fields: [nField(8), SIMPLE_EDGES],
      stageNote: "候補を貪欲に彩色し、色の数を「この枝で足せる頂点の数」の上界にして、最良を超えない枝を刈る",
      resultLabels: {vertices: "maximum_clique(g)（昇順）", size: "大きさ"},
      examples: [
        {name: "C++ の使用例（{0, 1, 2}）", input: {n: 4, edges: [[0, 1], [0, 2], [1, 2], [2, 3]]}},
        {name: "閉路 C4 と K4 を辺でつなぐ（枝刈りが効く）", input: {n: 8, edges: [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [4, 6], [4, 7], [5, 6], [5, 7], [6, 7], [3, 4]]}},
        {name: "辺がない（1 頂点）", input: {n: 4, edges: []}},
      ],
      points: ["候補を番号の小さい順に貪欲に塗ります（同じ色の頂点は互いに隣接しない）。c 色で塗れた候補の中のクリークは高々 c 頂点です。",
        "色の番号順に並べた後ろから頂点を選び、「いまのクリークの大きさ + その頂点までの色の数 ≤ 最良」なら、その位置から前は全部刈ります。",
        "選んだ頂点と隣接する候補だけを残して再帰します。候補がなくなったら最良と比べます。最良の集合は最後に昇順にします。最悪は指数時間。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。", "C++ は頂点集合を 64 ビットのマスクで持ちます（64 頂点まで）。"],
    }),
    core("independent", G_OPT, {
      name: "maximum_independent_set", title: "最大独立集合（補グラフの最大クリーク）", keywords: "maximum independent set 最大独立集合 補グラフ クリーク 安定集合",
      fields: [nField(8), SIMPLE_EDGES],
      stageNote: "辺のない 2 頂点を結んだ補グラフで、最大クリークと同じ枝刈りの探索をする",
      resultLabels: {vertices: "maximum_independent_set(g)（昇順）", size: "大きさ"},
      examples: [
        {name: "C++ の使用例（パス 0–1–2–3）", input: {n: 4, edges: [[0, 1], [1, 2], [2, 3]]}},
        {name: "閉路 C5（大きさ 2）", input: {n: 5, edges: C5}},
        {name: "完全二部 K3,3（片側の 3 頂点）", input: {n: 6, edges: K33}},
      ],
      points: ["互いに隣接しない頂点の集合（独立集合）のうち最大のものを求めます。元のグラフの独立集合は、補グラフのクリークです。",
        "隣接のマスクを「全頂点 − 隣 − 自分」に置き換えて、最大クリークと同じ探索（貪欲彩色の上界で枝刈り）をします。",
        "最大独立集合の補集合は最小頂点被覆です。最悪は指数時間。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("coloring", G_OPT, {
      name: "chromatic_number", title: "彩色数・最小彩色（部分集合 DP）", keywords: "chromatic number 彩色数 最小彩色 minimum_coloring 部分集合 dp 独立集合",
      fields: [nField(6), SIMPLE_EDGES],
      stageNote: "dp[S] = S を塗る最小の色数。S の最小の頂点を含む独立集合 I を一色にして、dp[S∖I] + 1 の最小を取る",
      resultLabels: {chromatic_number: "chromatic_number", color: "color（頂点ごとの色）", groups: "groups（色ごとの頂点）"},
      examples: [
        {name: "C++ の使用例（閉路 C5 は 3 色）", input: {n: 5, edges: C5}},
        {name: "完全二部 K3,3（2 色）", input: {n: 6, edges: K33}},
        {name: "K4（4 色）", input: {n: 4, edges: K4}},
      ],
      points: ["dp[S] は頂点集合 S を隣どうし違う色で塗るのに要る最小の色数です。S が独立集合なら 1 色です。",
        "そうでなければ、S の最小の頂点 v と同じ色にする頂点の集合 I（v を含む独立集合）を全部試し、dp[S∖I] + 1 の最小を取ります。2 色が見つかった時点でその S を打ち切ります。",
        "選んだ I を choice に残し、全体から順にたどって色を復元します（groups の色 0 が最初に取り除いた集合）。時間 O(3^V)。"],
      omissions: ["頂点は 6 個までにしています（C++ は 22 頂点まで）。"],
    }),
    core("trees", G_COUNT, {
      name: "matrix_tree", title: "全域木の数（行列木定理）", keywords: "matrix tree theorem 行列木定理 全域木 個数 ラプラシアン 行列式 kirchhoff count_spanning_trees",
      fields: [nField(6), rowsField("edges", "辺：u v 重み（無向。1 行に 1 本。辺番号は上から 0, 1, …）", "0〜12 本。重みは −99〜99。自己ループ・多重辺も置けます。"),
        choiceField("weighted", "数え方", [["count", "全域木の個数 count_spanning_trees"], ["weighted", "辺の重みの積の和 count_weighted_spanning_trees"]]),
        numField("removed", "除く頂点 removed_vertex（−1 で最後の頂点）", "−1 か 0〜n − 1。どの頂点を除いても答えは同じです。"),
        numField("mod", "素数 Mod（テンプレート引数）", "2〜998244353 の素数。既定は 998244353。")],
      stageNote: "ラプラシアン（対角に次数、非対角に −辺の数）から 1 頂点の行・列を除き、その行列式を素数 Mod で求める",
      resultLabels: {result: "戻り値", call: "呼び出し"},
      examples: [
        {name: "C++ の使用例（三角形：3 個）", input: {n: 3, edges: [[0, 1, 2], [1, 2, 3], [0, 2, 5]], weighted: "count", removed: -1, mod: 998244353}},
        {name: "C++ の使用例（重みの積の和、Mod 101）", input: {n: 3, edges: [[0, 1, 2], [1, 2, 3], [0, 2, 5]], weighted: "weighted", removed: 0, mod: 101}},
        {name: "多重辺・自己ループ", input: {n: 3, edges: [[0, 1, 1], [0, 1, 1], [1, 2, 1], [0, 2, 1], [2, 2, 1]], weighted: "count", removed: -1, mod: 998244353}},
        {name: "行の入れ替えが要る・0 mod p", input: {n: 4, edges: [[0, 1, 1], [1, 2, 1], [2, 3, 1], [3, 0, 1]], weighted: "count", removed: -1, mod: 2}},
      ],
      points: ["ラプラシアン L は、辺 u – v ごとに L[u][u]・L[v][v] に +w、L[u][v]・L[v][u] に −w を足した行列です（個数を数えるときは w = 1、自己ループは足しません）。",
        "どの 1 頂点の行・列を除いた行列の行列式も、全域木の数（重み付きなら各全域木の辺の重みの積の和）に等しくなります（行列木定理）。",
        "行列式は素数 Mod の体で、0 でない pivot を探して行を入れ替えながら消去します。時間 O(V³ + E)。1 頂点なら 1、空グラフは 0 です。",
        "答えは Mod で割った余りです。0 でも全域木がないとは限りません（個数が Mod の倍数のとき）。"],
      omissions: ["頂点は 6 個、辺は 12 本、重みは ±99 までにしています。"],
    }),
  ];

  // ---- 旧ページから移した図解（variants_model.js）----------------------------------------
  function variant(id, menuGroup, def) {
    return {legend: GRAPH_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name || id), source: code(def.source || def.name || id),
      run: input => VM.run(id, input), draw: drawPanels};
  }
  const PAIR_FIELDS = (max, maxM) => [UNDIRECTED_FIRST, numField("n_a", "a の頂点数", `0〜${max}。`), rowsField("edges_a", "a の辺：u v（1 行に 1 本）", `0〜${maxM} 本。自己ループ・多重辺も置けます。`),
    numField("n_b", "b の頂点数", `0〜${max}。`), rowsField("edges_b", "b の辺：u v（1 行に 1 本）", `0〜${maxM} 本。`)];
  const C6 = [[0, 1], [1, 2], [2, 3], [3, 4], [4, 5], [5, 0]], TWO_C3 = [[0, 1], [1, 2], [2, 0], [3, 4], [4, 5], [5, 3]];
  const VARIANT_MODES = !VM ? [] : [
    variant("count_four_cycles", G_SUB, {
      title: "長さ 4 の閉路 C4 を数える", keywords: "c4 four cycle 4 閉路 四角形 count_four_cycles 数える 次数 順位",
      fields: [nField(7), SIMPLE_EDGES_THROW],
      stageNote: "C4 の中で (次数, 番号) が最大の頂点 v を固定し、v より下の頂点だけを通る道 v–u–w を w ごとに数える",
      resultLabels: {count: "count_four_cycles(g)"},
      examples: [
        {name: "C++ の使用例（K4 は 3 個）", input: {n: 4, edges: K4}},
        {name: "完全二部 K2,3（3 個）", input: {n: 5, edges: [[0, 2], [0, 3], [0, 4], [1, 2], [1, 3], [1, 4]]}},
        {name: "C4 を含まない（三角形と木）", input: {n: 5, edges: [[0, 1], [1, 2], [2, 0], [2, 3], [3, 4]]}},
      ],
      points: ["頂点に (次数, 番号) の順位を付け、各 C4 をその中で順位が最大の頂点 v から数えます。v の対角の頂点 w と、v・w の両方に隣接する 2 頂点 u, u' で C4 が 1 つ決まります。",
        "v を固定し、v より下の隣 u と、u のさらに v より下の隣 w を結ぶ道 v–u–w を数えます。同じ w に k 本の道が届くと、組から C(k, 2) 個の C4 ができるので、道が届くたびに「それまでの本数」を足します。",
        "次数の大きい頂点ほど「下の隣」が少ないので、時間は O(E√E)。答えは 64 ビットに収まらなければ例外です。"],
      omissions: ["頂点は 7 個、辺は 12 本までにしています。"],
    }),
    variant("chromatic_polynomial", G_OPT, {
      title: "彩色多項式（独立集合への分割 DP）", keywords: "chromatic polynomial 彩色多項式 独立集合 分割 下降階乗 部分集合 dp",
      fields: [nField(6), ANY_EDGES],
      stageNote: "dp[S][k] = S を空でない k 個の独立集合に分ける数。最後に x(x−1)…(x−k+1) の係数を掛けて足す",
      resultLabels: {coefficients: "戻り値（x⁰, x¹, … の係数）", polynomial: "P(x)"},
      examples: [
        {name: "C++ の使用例（三角形：x³ − 3x² + 2x）", input: {n: 3, edges: [[0, 1], [1, 2], [0, 2]]}},
        {name: "閉路 C4", input: {n: 4, edges: [[0, 1], [1, 2], [2, 3], [3, 0]]}},
        {name: "辺のない 3 頂点（x³）", input: {n: 3, edges: []}},
        {name: "自己ループがあると 0", input: {n: 3, edges: [[0, 1], [2, 2]]}},
      ],
      points: ["P(x) は x 色以下で隣どうしを違う色に塗る塗り方の数で、x の多項式です。同じ色の頂点は独立集合なので、「頂点を空でない k 個の独立集合に分ける数」 dp[V][k] がわかれば、P(x) = Σ dp[V][k]·x(x−1)…(x−k+1)。",
        "dp[S][k] は S の最小の頂点を含む独立集合 B を 1 つ決め、残り S∖B を k − 1 個に分ける数を足して求めます（B の選び方で重複しません）。",
        "下降階乗 (x)_k を順に (x − k) を掛けて展開し、係数を足し合わせます。多重辺は 1 本と同じ、自己ループがあれば 0 です。時間 O(3^V·V)。"],
      omissions: ["頂点は 6 個までにしています（C++ は 20 頂点まで）。", "C++ は係数の型 Ring を選べます。図は整数で計算します。"],
    }),
    variant("vizing_edge_coloring", G_OPT, {
      title: "辺彩色（Vizing の Δ + 1 色）", keywords: "vizing edge coloring 辺彩色 delta+1 fan 交互路 kempe misra gries",
      fields: [nField(7), SIMPLE_EDGES_THROW],
      stageNote: "辺を順に塗る。fan を作り、2 色の交互路を入れ替えて色 d を空け、fan を回して空いた色で塗る",
      resultLabels: {max_degree: "max_degree", color_count: "color_count", color: "color（辺番号の順）"},
      examples: [
        {name: "C++ の使用例（三角形は 3 色）", input: {n: 3, edges: [[0, 1], [1, 2], [2, 0]]}},
        {name: "fan を回す・交互路を入れ替える", input: {n: 5, edges: [[0, 1], [0, 3], [1, 3], [1, 4], [2, 3], [2, 4], [3, 4]]}},
        {name: "閉路 C4（Δ = 2 色で足りる）", input: {n: 4, edges: [[0, 1], [1, 2], [2, 3], [3, 0]]}},
      ],
      points: ["単純グラフの辺は、最大次数 Δ に対して Δ + 1 色で隣り合う辺（端点を共有する辺）が違う色になるように塗れます（Vizing の定理）。free[v] は v で使っていない最小の色です。",
        "辺 u – v を塗るとき、v から始めて「free[v] の色で u とつながる頂点」へ進み、fan（u の隣の列）を作ります。止まったときの色を d、c = free[u] とします。",
        "u から色 d・c を交互にたどる道の色を入れ替えると、u で d が空きます。fan の辺の色を 1 つずつ前へ送り（回し）、最後の辺を d で塗ります。各辺 O(V) で、全体 O(VE)。"],
      omissions: ["頂点は 7 個、辺は 12 本までにしています。", "Δ 色で塗れるか（クラス 1 か）は判定しません。color_count は実際に使った色の数です。"],
    }),
    variant("euler_circuit_count", G_COUNT, {
      title: "有向 Euler 閉路の数（BEST 定理）", keywords: "euler circuit count オイラー閉路 数える best 定理 有向全域木 行列式 arborescence",
      fields: [nField(6, 1), ARCS, numField("root", "root（閉路の始点）", "0〜n − 1。"), numField("first_edge", "first_edge（最初の辺。−1 で選ばない）", "−1 か、root から出る辺の番号。")],
      stageNote: "root への全域有向木の数（行列式）に、各頂点の (出次数 − 1)! を掛ける",
      resultLabels: {count: "count_euler_circuits(g, root, first_edge)（mod 998244353）"},
      examples: [
        {name: "C++ の使用例（0 ⇄ 1 が 2 組：4 通り）", input: {n: 2, edges: [[0, 1], [1, 0], [0, 1], [1, 0]], root: 0, first_edge: -1}},
        {name: "最初の辺を固定する", input: {n: 3, edges: [[0, 1], [1, 2], [2, 0], [0, 2], [2, 1], [1, 0]], root: 0, first_edge: 0}},
        {name: "入次数と出次数が違う（0）", input: {n: 3, edges: [[0, 1], [1, 2], [2, 0], [0, 2]], root: 0, first_edge: -1}},
      ],
      points: ["有向グラフで root から出て、すべての辺をちょうど 1 回通って root に戻る閉路を、辺の列として数えます（同じ向きの多重辺は区別します）。",
        "BEST 定理：Euler 閉路の数 = （root へ向かう全域有向木の数）× Π (出次数 − 1)!。最初の辺を固定しない（first_edge = −1）ときは root の出次数を掛けます。",
        "全域有向木の数は、root 以外の頂点について「対角に出る辺の数、非対角に −辺の数」を並べた行列の行列式です（自己ループは入れません）。入次数と出次数が違う頂点があれば 0。時間 O(V³ + E)。"],
      omissions: ["頂点は 6 個、辺は 12 本までにしています。", "C++ は Mod をテンプレート引数で選べます。図は既定の 998244353 です。"],
    }),
    variant("connected_graph_count", G_COUNT, {
      title: "ラベル付き連結グラフの数", keywords: "connected graph count 連結グラフ 数える ラベル付き 漸化式 bigint",
      fields: [numField("n", "n（最大の頂点数）", "0〜10。答えは 0〜n 頂点それぞれの数の列です。")],
      stageNote: "i 頂点のグラフ全体 2^(i(i−1)/2) から、頂点 1 を含む成分が i 頂点未満のものを引く",
      resultLabels: {counts: "connected_graph_counts(n)"},
      examples: [{name: "C++ の使用例（n = 4）", input: {n: 4}}, {name: "n = 7", input: {n: 7}}],
      points: ["ラベル 1〜i の頂点を持つ単純無向グラフは 2^(i(i−1)/2) 個です。そのうち連結なものの数 answer[i] を i = 1, 2, … の順に求めます。",
        "頂点 1 を含む連結成分の大きさを k とすると、成分の残りの頂点の選び方が C(i−1, k−1)、成分の中が answer[k] 通り、外が 2^((i−k)(i−k−1)/2) 通りです。k < i の分を全体から引きます。",
        "値は多倍長整数（BigInt）で計算します。時間 O(n²) 回の多倍長演算。"],
      omissions: ["n は 10 までにしています。"],
    }),
    variant("strongly_connected_graph_count", G_COUNT, {
      title: "強連結な有向グラフの数", keywords: "strongly connected digraph count 強連結 有向グラフ 数える ラベル付き 漸化式",
      fields: [numField("n", "n（最大の頂点数）", "0〜8。答えは 0〜n 頂点それぞれの数の列です。")],
      stageNote: "補助の値 eta（入次数 0 の強連結成分の組を符号付きで数えたもの）を求め、そこから強連結なものを取り出す",
      resultLabels: {counts: "strongly_connected_graph_counts(n)"},
      examples: [{name: "C++ の使用例（n = 4）", input: {n: 4}}, {name: "n = 6", input: {n: 6}}],
      points: ["ラベル付きの有向グラフ（自己ループ・多重辺なし）は i 頂点で 2^(i(i−1)) 個です。強連結成分を縮約すると DAG になり、入次数 0 の成分の集合で場合分けできます。",
        "eta[i] = 2^(i(i−1)) − Σ_{k<i} C(i, k)·2^(k(i−k))·eta[k] は、包除原理で「入次数 0 の成分の選び方」を符号付きで数えた値です。",
        "強連結の数は answer[i] = eta[i] + Σ_{k<i} C(i−1, k−1)·answer[k]·eta[i−k]（頂点 1 を含む成分が k 頂点）。多倍長整数で計算し、時間は O(n²) 回の多倍長演算です。"],
      omissions: ["n は 8 までにしています。"],
    }),
    variant("disjoint_paths", G_PATH, {
      title: "辺素・頂点素なパス（単位容量の最大流）", keywords: "edge disjoint vertex disjoint paths 辺素 頂点素 パス menger 最大流 頂点分割",
      fields: [DIRECTED, nField(6, 2), numField("source", "始点 s", "0 以上 n 未満。"), numField("sink", "終点 t", "0 以上 n 未満。s とは別の頂点。"),
        choiceField("vertex_disjoint", "共有しないもの", [["edge", "辺（edge_disjoint_paths）"], ["vertex", "頂点（vertex_disjoint_paths）"]]),
        rowsField("edges", "辺：u v（1 行に 1 本。辺番号は上から 0, 1, …）", "0〜10 本。自己ループ・多重辺も置けます。")],
      stageNote: "頂点を入口・出口に分けた容量 1 の網に Dinic で流し、流れを s から t への道に分ける",
      resultLabels: {size: "size()", paths: "paths"},
      examples: [
        {name: "C++ の使用例（頂点素 2 本）", input: {directed: "undirected", n: 4, source: 0, sink: 3, vertex_disjoint: "vertex", edges: [[0, 1], [1, 3], [0, 2], [2, 3]]}},
        {name: "辺素なら 2 本（頂点 2 を共有）", input: {directed: "directed", n: 6, source: 0, sink: 5, vertex_disjoint: "edge", edges: [[0, 1], [0, 2], [1, 2], [2, 3], [2, 4], [3, 5], [4, 5]]}},
        {name: "頂点素なら 1 本", input: {directed: "directed", n: 6, source: 0, sink: 5, vertex_disjoint: "vertex", edges: [[0, 1], [0, 2], [1, 2], [2, 3], [2, 4], [3, 5], [4, 5]]}},
      ],
      points: ["s から t への道を、辺（または s・t 以外の頂点）を共有しないように最大何本取れるかを求め、その道を返します。本数は s と t を分ける最小カットに等しくなります（Menger の定理）。",
        "頂点 v を v入 → v出 に分け、元の辺 u → v を u出 → v入（容量 1）にします。頂点素なら v入 → v出 の容量を 1 にします。無向辺は両向きの辺にします。",
        "Dinic で最大流を流し、無向辺の両向きに流れた分を打ち消してから、流れの残る辺を BFS でたどって道を 1 本ずつ取り出します。時間は単位容量の Dinic で O(E√E) 程度。"],
      omissions: ["頂点は 6 個、辺は 10 本までにしています。"],
    }),
    variant("min_cost_disjoint_paths", G_PATH, {
      title: "費用最小の辺素・頂点素なパス（最小費用流）", keywords: "min cost disjoint paths 最小費用 辺素 頂点素 パス suurballe 最小費用流 k 本",
      fields: [DIRECTED, nField(6, 2), numField("source", "始点 s", "0 以上 n 未満。"), numField("sink", "終点 t", "0 以上 n 未満。s とは別の頂点。"), numField("k", "本数 k", "0〜4。"),
        choiceField("vertex_disjoint", "共有しないもの", [["edge", "辺（min_cost_edge_disjoint_paths）"], ["vertex", "頂点（min_cost_vertex_disjoint_paths）"]]),
        rowsField("edges", "辺：u v 費用（1 行に 1 本。辺番号は上から 0, 1, …）", "0〜10 本。費用は 0〜20。")],
      stageNote: "頂点を分けた網で s から t へ k だけ最小費用流を流し、流れを k 本の道に分ける",
      resultLabels: {cost: "cost", paths: "paths", result: "戻り値"},
      examples: [
        {name: "C++ の使用例（辺素 2 本：費用 8）", input: {directed: "directed", n: 4, source: 0, sink: 3, k: 2, vertex_disjoint: "edge", edges: [[0, 1, 1], [1, 3, 2], [0, 2, 2], [2, 3, 3], [1, 2, 0]]}},
        {name: "無向辺の打ち消し", input: {directed: "undirected", n: 5, source: 0, sink: 4, k: 2, vertex_disjoint: "edge", edges: [[0, 1, 5], [0, 3, 3], [0, 4, 9], [1, 2, 0], [1, 4, 1], [2, 3, 0], [3, 4, 2]]}},
        {name: "k 本はない（nullopt）", input: {directed: "directed", n: 4, source: 0, sink: 3, k: 3, vertex_disjoint: "edge", edges: [[0, 1, 1], [1, 3, 2], [0, 2, 2], [2, 3, 3]]}},
      ],
      points: ["s から t への道をちょうど k 本、辺（または s・t 以外の頂点）を共有しないように選び、費用の和を最小にします。費用は 0 以上です。",
        "頂点 v を v入 → v出（容量 1 か k、費用 0）に分け、元の辺を容量 1・その辺の費用の辺にして、最小費用流で k だけ流します（ポテンシャル付き Dijkstra の逐次最短路）。",
        "k 流せなければ nullopt。無向辺の両向きに流れた分は打ち消してから、流れを BFS で k 本の道に分けます。時間 O(k·E log V)。"],
      omissions: ["頂点は 6 個、辺は 10 本、費用は 20、k は 4 までにしています。"],
    }),
    variant("steiner_tree", G_PATH, {
      title: "最小 Steiner 木（Dreyfus–Wagner）", keywords: "steiner tree シュタイナー木 dreyfus wagner terminal 部分集合 dp dijkstra",
      fields: [nField(6), rowsField("edges", "辺：u v 重み（無向。1 行に 1 本。辺番号は上から 0, 1, …）", "0〜10 本。重みは 0〜99。自己ループ・多重辺も置けます。"),
        {key: "terminals", label: "terminal（空白区切り）", type: "numbers", hint: "0〜n − 1 の頂点。重なりは 1 つにまとめ、4 個まで。"}],
      stageNote: "dp[A][v] = terminal の集合 A と頂点 v をつなぐ木の最小の重み。A を 2 つに分けて併合し、Dijkstra で v を動かす",
      resultLabels: {cost: "cost", vertices: "vertices", edge_ids: "edge_ids", result: "戻り値"},
      examples: [
        {name: "C++ の使用例（terminal 0, 2：中継点 1 を使う）", input: {n: 3, edges: [[0, 1, 1], [1, 2, 2], [0, 2, 4]], terminals: [0, 2]}},
        {name: "terminal 3 個を中継点でつなぐ", input: {n: 5, edges: [[0, 3, 6], [0, 4, 4], [1, 3, 1], [2, 3, 7], [2, 4, 2], [3, 4, 8]], terminals: [0, 1, 2]}},
        {name: "terminal がつながらない（nullopt）", input: {n: 4, edges: [[0, 1, 1], [2, 3, 1]], terminals: [0, 3]}},
      ],
      points: ["指定した頂点（terminal）をすべて含む木のうち、辺の重みの和が最小のものを求めます。terminal 以外の頂点（中継点）も使えます。",
        "dp[A][v] を terminal の集合 A ごとに求めます。A を「最小の terminal を含む部分」と残りに分けて同じ頂点 v で合わせ（併合）、それから dp[A][·] を始点にした Dijkstra で根 v を動かします。",
        "全体の dp が最小の頂点から親をたどって辺を集め、重み 0 の重複した道を Union-Find で除き、terminal でない葉を削ります。時間 O(3^k·V + 2^k·E log V)。"],
      omissions: ["頂点は 6 個、辺は 10 本、terminal は 4 個までにしています（C++ は 20 個まで）。"],
    }),
    variant("dag_minimum_path_cover", G_PATH, {
      title: "DAG の最小パス被覆", keywords: "dag minimum path cover 最小パス被覆 二部マッチング 頂点素 パス",
      fields: [nField(7), ARCS],
      stageNote: "辺 u → v を二部グラフの左 u・右 v の辺にして最大マッチングを取り、組を「次の頂点」としてパスをつなぐ",
      resultLabels: {size: "size()", paths: "paths"},
      examples: [
        {name: "C++ の使用例（パス 1 本）", input: {n: 3, edges: [[0, 1], [1, 2]]}},
        {name: "合流と分岐", input: {n: 5, edges: [[0, 2], [1, 2], [2, 3], [2, 4]]}},
        {name: "2 本の道が交差する", input: {n: 6, edges: [[0, 1], [1, 2], [3, 1], [1, 4], [4, 5]]}},
      ],
      points: ["DAG の頂点を、どの頂点もちょうど 1 本に入るように、頂点素なパス（辺をたどる道）で覆います。本数の最小を求めます。",
        "辺 u → v を二部グラフの左 u と右 v を結ぶ辺にします。マッチングの組 (u, v) を「パスで u の次が v」と読むと、パスの本数 = 頂点数 − 組の数なので、最大マッチングが最小の被覆です。",
        "右側で相手のない頂点がパスの始点です。そこから left_match をたどります。閉路があれば invalid_argument。時間は Hopcroft–Karp の O(E√V)。"],
      omissions: ["頂点は 7 個、辺は 12 本までにしています。"],
    }),
    variant("dag_maximum_antichain", G_PATH, {
      title: "DAG の最大反鎖と最小の鎖による被覆（Dilworth）", keywords: "dag maximum antichain 最大反鎖 dilworth 鎖 chain 推移閉包 頂点被覆 konig",
      fields: [nField(7), ARCS],
      stageNote: "到達できる組を二部グラフの辺にして最大マッチングと最小頂点被覆を求め、どちら側も被覆に入らない頂点を反鎖にする",
      resultLabels: {antichain: "antichain", chains: "chains"},
      examples: [
        {name: "C++ の使用例（合流と分岐）", input: {n: 5, edges: [[0, 2], [1, 2], [2, 3], [2, 4]]}},
        {name: "2 本の鎖", input: {n: 6, edges: [[0, 1], [1, 2], [3, 4], [4, 5], [0, 4]]}},
        {name: "辺がない（全部が反鎖）", input: {n: 4, edges: []}},
      ],
      points: ["DAG の頂点で、互いにどちらからも届かない集合を反鎖、届く順に並ぶ列を鎖と呼びます。最大の反鎖の大きさは、頂点を覆う鎖の最少の本数に等しくなります（Dilworth の定理）。",
        "推移閉包（u から v へ届くか）を求め、届く組 (u, v) を二部グラフの辺にします。最大マッチングで鎖をつなぎ、König の定理の最小頂点被覆から反鎖を取り出します。",
        "鎖の隣り合う頂点は届く関係で、辺で直接つながるとは限りません。時間は推移閉包 O(V·E) と、O(V²) 本の辺のマッチング。"],
      omissions: ["頂点は 7 個、辺は 12 本までにしています。", "C++ は届く集合を 64 ビットの列で持ちます。図は表で見せます。"],
    }),
    variant("minimum_edge_cover", G_PATH, {
      title: "最小辺被覆（最大マッチング + 1 本ずつ）", keywords: "minimum edge cover 最小辺被覆 gallai マッチング blossom 一般グラフ 二部グラフ",
      fields: [choiceField("kind", "グラフの種類", [["general", "一般グラフ（minimum_edge_cover）"], ["bipartite", "二部グラフ（bipartite_minimum_edge_cover）"]]),
        nField(8), numField("left", "左の頂点数 left（二部グラフのとき）", "0〜n。0〜left − 1 が左、残りが右です。"),
        rowsField("edges", "辺：u v（無向。1 行に 1 本。辺番号は上から 0, 1, …）", "0〜12 本。二部グラフでは u を左、v を右に書きます。")],
      stageNote: "最大マッチングを取り、マッチングの辺と、残った頂点ごとに 1 本の辺を選ぶ",
      resultLabels: {edge_ids: "戻り値（辺番号）", size: "本数", result: "戻り値"},
      examples: [
        {name: "C++ の使用例（三角形とひげ：2 本）", input: {kind: "general", n: 4, left: 0, edges: [[0, 1], [1, 2], [2, 0], [2, 3]]}},
        {name: "花（奇閉路）を縮める", input: {kind: "general", n: 6, left: 0, edges: [[0, 3], [0, 4], [0, 5], [1, 2], [3, 4]]}},
        {name: "二部グラフ版", input: {kind: "bipartite", n: 5, left: 2, edges: [[0, 2], [0, 3], [1, 3], [1, 4]]}},
        {name: "孤立点がある（nullopt）", input: {kind: "general", n: 3, left: 0, edges: [[0, 1]]}},
      ],
      points: ["すべての頂点をどれかの辺の端点にする辺の集合（辺被覆）のうち、本数が最小のものを求めます。孤立点があれば nullopt です。",
        "最大マッチング M を取り、M の辺を入れてから、覆われていない頂点ごとに隣接リストの最初の辺を 1 本ずつ足します。本数は V − |M| で最小です（Gallai の定理）。",
        "一般グラフでは Edmonds の花の縮約で最大マッチングを求め（O(V·E) 程度）、二部グラフ版は Hopcroft–Karp を使います。自己ループがあれば invalid_argument。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    variant("graph_isomorphism_filter", G_STRUCT, {
      title: "グラフ同型の簡易判定（1-WL の色の精緻化）", keywords: "graph isomorphism filter 同型 簡易 1-wl weisfeiler lehman 色の精緻化 color refinement",
      fields: PAIR_FIELDS(6, 10),
      stageNote: "2 つのグラフに同時に色の精緻化をかけ、色ごとの頂点数が違えば非同型、どの色も 1 頂点ずつなら同型",
      resultLabels: {status: "status", mapping: "mapping"},
      examples: [
        {name: "C++ の使用例（パス：未確定）", input: {directed: "undirected", n_a: 3, edges_a: [[0, 1], [1, 2]], n_b: 3, edges_b: [[2, 0], [0, 1]]}},
        {name: "有向のパス（同型と決まる）", input: {directed: "directed", n_a: 3, edges_a: [[0, 1], [1, 2]], n_b: 3, edges_b: [[2, 0], [0, 1]]}},
        {name: "パスと星（非同型）", input: {directed: "undirected", n_a: 4, edges_a: [[0, 1], [1, 2], [2, 3]], n_b: 4, edges_b: [[0, 1], [0, 2], [0, 3]]}},
        {name: "C6 と三角形 2 つ（見分けられない）", input: {directed: "undirected", n_a: 6, edges_a: C6, n_b: 6, edges_b: TWO_C3}},
      ],
      points: ["頂点の色を「いまの色と、出る先・入る元の色の多重集合」で付け直す精緻化を、2 つのグラフに同じ辞書で同時にかけます。色が増えなくなるまで繰り返します。",
        "ある色の頂点の数が 2 つのグラフで違えば非同型（different）です。最後にどの色も 1 頂点ずつなら、同じ色どうしの対応が同型写像です（isomorphic）。",
        "同じ色の頂点が 2 つ以上残ると決められません（inconclusive）。正則グラフどうしなどは見分けられないので、厳密には graph_isomorphism を使います。1 回の精緻化は O((V + E) log V)。"],
      omissions: ["頂点は 6 個、辺は 10 本までにしています。"],
    }),
    variant("graph_isomorphism", G_STRUCT, {
      title: "グラフの厳密な同型判定（精緻化と個別化）", keywords: "graph isomorphism 同型 判定 厳密 個別化 individualization refinement バックトラック",
      fields: [...PAIR_FIELDS(6, 10), {key: "colors_a", label: "a の頂点の色（空なら全部 0）", type: "numbers", hint: "空か、頂点の数だけの 0〜9。"},
        {key: "colors_b", label: "b の頂点の色（空なら全部 0）", type: "numbers", hint: "空か、頂点の数だけの 0〜9。"}],
      stageNote: "色の精緻化で決まらなければ、小さい色の組の頂点を 1 つずつ仮に対応させ（個別化）、精緻化をやり直して探す",
      resultLabels: {mapping: "戻り値（a の頂点 → b の頂点）", result: "戻り値"},
      examples: [
        {name: "C++ の使用例（パス）", input: {directed: "undirected", n_a: 3, edges_a: [[0, 1], [1, 2]], n_b: 3, edges_b: [[2, 0], [0, 1]], colors_a: [], colors_b: []}},
        {name: "C6 と三角形 2 つ（同型でない）", input: {directed: "undirected", n_a: 6, edges_a: C6, n_b: 6, edges_b: TWO_C3, colors_a: [], colors_b: []}},
        {name: "C6 どうし（番号を入れ替えた）", input: {directed: "undirected", n_a: 6, edges_a: C6, n_b: 6, edges_b: [[0, 2], [2, 4], [4, 1], [1, 3], [3, 5], [5, 0]], colors_a: [], colors_b: []}},
        {name: "頂点の色で対応を縛る", input: {directed: "undirected", n_a: 3, edges_a: [[0, 1], [1, 2]], n_b: 3, edges_b: [[0, 1], [1, 2]], colors_a: [1, 0, 0], colors_b: [0, 0, 1]}},
      ],
      points: ["2 つのグラフ（有向・無向、多重辺・自己ループあり）に、辺の本数と頂点の色を保つ全単射があるかを調べ、あれば対応を返します。",
        "まず両方に色の精緻化をかけます（色、自己ループの数、色ごとに出る辺・入る辺の本数で付け直す）。色ごとの頂点数が合わなければ、この枝には同型写像がありません。",
        "どの色も 1 頂点ずつになれば対応を作り、全頂点の組で辺の本数を確かめます。2 頂点以上の色が残れば、最も小さい組の a の頂点を、b の同じ色の頂点に順に仮に対応させ（新しい色を付けて）再帰します。最悪は指数時間です。"],
      omissions: ["頂点は 6 個、辺は 10 本、色は 0〜9 までにしています。"],
    }),
    variant("series_parallel_decomposition", G_STRUCT, {
      title: "二端子直並列グラフの分解", keywords: "series parallel decomposition 直並列 分解 二端子 sp 木 直列 並列 縮約",
      fields: [nField(6, 2), ARCS, numField("source", "始点 s", "0 以上 n 未満。"), numField("sink", "終点 t", "0 以上 n 未満。s とは別の頂点。")],
      stageNote: "同じ向きの辺を並列（P）に、入る辺も出る辺も 1 本の頂点を直列（S）にまとめ、s → t の 1 本になるまで繰り返す",
      resultLabels: {root: "root", nodes: "nodes.size()", result: "戻り値"},
      examples: [
        {name: "C++ の使用例（2 本の道を並列に）", input: {n: 4, edges: [[0, 1], [1, 3], [0, 2], [2, 3]], source: 0, sink: 3}},
        {name: "並列と直列が入れ子になる", input: {n: 5, edges: [[0, 1], [1, 3], [0, 1], [3, 4], [1, 2], [2, 4], [1, 3], [1, 3]], source: 0, sink: 4}},
        {name: "直並列でない（ブリッジ）", input: {n: 4, edges: [[0, 1], [0, 2], [1, 2], [1, 3], [2, 3]], source: 0, sink: 3}},
      ],
      points: ["s から t への有向グラフが、辺 1 本から直列（S：つなぐ）と並列（P：束ねる）の合成だけで作れるかを調べ、作れるなら合成の木（分解木）を返します。",
        "同じ向きの辺が 2 本あれば並列の節にまとめます。s・t 以外で入る辺も出る辺も 1 本の頂点は、直列の節にして 1 本の辺に置き換えます。置き換えた辺の端をキューに入れ、まとめられる限り続けます。",
        "最後に s → t の 1 本だけが残れば、その辺の節が根です。残らなければ、自己ループや使われない頂点があれば nullopt。各頂点・辺を O(1) 回扱い、ほぼ O(V + E log V)。"],
      omissions: ["頂点は 6 個、辺は 10 本までにしています。"],
    }),
    variant("degree_sequence", G_STRUCT, {
      title: "次数列の判定と構成（Erdős–Gallai・Havel–Hakimi）", keywords: "degree sequence 次数列 graphical erdos gallai havel hakimi 構成",
      fields: [{key: "degree", label: "次数列 d（空白区切り）", type: "numbers", hint: "0〜8 個の −9〜9 の整数。i 番目が頂点 i の次数です。"}],
      stageNote: "降順の次数で Erdős–Gallai の不等式を確かめ、成り立てば残りの次数が大きい頂点から順につないで作る",
      resultLabels: {is_graphical: "is_graphical_degree_sequence(d)", edges: "realize_degree_sequence(d) の辺", realize: "realize_degree_sequence(d)"},
      examples: [
        {name: "C++ の使用例（[2, 2, 2, 2]：閉路）", input: {degree: [2, 2, 2, 2]}},
        {name: "graphical でない（[3, 3, 1, 1]）", input: {degree: [3, 3, 1, 1]}},
        {name: "次数 0 の頂点を含む", input: {degree: [3, 2, 2, 1, 0, 2]}},
        {name: "和が奇数", input: {degree: [1, 1, 1]}},
      ],
      points: ["与えた次数を持つ単純無向グラフ（自己ループ・多重辺なし）があるかを判定し、あれば 1 つ作ります。",
        "判定：次数を降順に d₁ ≥ … ≥ d_n と並べ、和が偶数で、どの k でも d₁ + … + d_k ≤ k(k−1) + Σ_{i>k} min(d_i, k) なら作れます（Erdős–Gallai）。O(n log n)。",
        "構成：残りの次数が最大の頂点 v を取り出し、次に大きい d 個の頂点と結んで、それらの残りを 1 減らします（Havel–Hakimi）。優先度付きキューで O(E log V)。"],
      omissions: ["頂点は 8 個までにしています。"],
    }),
  ];

  // メニューの並び（分野の中で、基本から応用へ）
  const ORDER = ["triangles", "count_four_cycles", "cliques", "maximal_clique_enumeration",
    "maximum", "independent", "coloring", "chromatic_polynomial", "vizing_edge_coloring",
    "trees", "euler_circuit_count", "connected_graph_count", "strongly_connected_graph_count",
    "disjoint_paths", "min_cost_disjoint_paths", "steiner_tree", "dag_minimum_path_cover", "dag_maximum_antichain", "minimum_edge_cover",
    "graph_isomorphism_filter", "graph_isomorphism", "series_parallel_decomposition", "degree_sequence"];
  const all = [...CORE_MODES, ...VARIANT_MODES], byId = new Map(all.map(m => [m.id, m]));
  const modes = [...ORDER.filter(id => byId.has(id)).map(id => byId.get(id)), ...all.filter(m => !ORDER.includes(m.id))];

  Viewer.start({folder: "graph_combinatorics", category: "graph_combinatorics", categoryName: "グラフの組合せ構造・数え上げ", groupId: "graphs", groupName: "グラフ・木",
    defaultMode: "triangles", modes});
})();
