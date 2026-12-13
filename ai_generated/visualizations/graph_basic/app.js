/* グラフの基本（graph_basic）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * BFS・DFS・0-1 BFS・Dijkstra・Bellman–Ford・Warshall–Floyd・トポロジカルソート・閉路・Kruskal・Prim・経路復元の 11 件は
 * model.js（GraphBasicModel）の手順を共通の枠に載せ、ほかの図解は variants_model.js（GraphBasicVariants）の計算モデルを使う。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, GraphBasicModel, GraphBasicVariants */
(function () {
  "use strict";
  const F = Figures, M = GraphBasicModel, LEGEND = F.LEGEND;
  const VM = typeof GraphBasicVariants === "object" ? GraphBasicVariants : null;
  const docs = name => `../../docs/graph_basic/${name}.md`, code = name => `../../graph_basic/${name}.hpp`;
  const fail = message => { throw new Error(message); };
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  function integer(x, lo, hi, name) {
    if (!Number.isInteger(x) || x < lo || x > hi) fail(lo > hi ? `${name}を指定できません（範囲が空です）。` : `${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  const KINDS = [["directed", "有向グラフ"], ["undirected", "無向グラフ"]];
  // 頂点数・向き・辺の列（u v か u v 重み）を読む。重みを省いた辺は 1。
  function graphOf(input, {maxN = 8, minN = 0, maxM = 12, kind = null, wmin = -99, wmax = 99, weightNote = ""} = {}) {
    const n = integer(input.n, minN, maxN, "頂点数 n ");
    let directed;
    if (kind) directed = kind === "directed";
    else if (input.directed === "directed" || input.directed === "undirected") directed = input.directed === "directed";
    else fail("向きは「有向グラフ」か「無向グラフ」を選んでください。");
    const list = input.edges || [];
    if (!Array.isArray(list) || list.length > maxM) fail(`辺は 0〜${maxM} 本にしてください。`);
    if (list.length && !n) fail("頂点がないので辺は置けません。");
    const edges = list.map((row, i) => {
      if (!Array.isArray(row) || (row.length !== 2 && row.length !== 3) || row.some(x => !Number.isInteger(x))) fail(`辺の ${i + 1} 行目は「u v」か「u v 重み」の整数にしてください。`);
      const [u, v, w = 1] = row;
      if (u < 0 || u >= n || v < 0 || v >= n) fail(`辺の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      if (w < wmin || w > wmax) fail(`辺の ${i + 1} 行目：重みは ${wmin}〜${wmax} にしてください${weightNote}。`);
      return [u, v, w];
    });
    return {n, directed, edges};
  }
  const vertexField = (key, label, hint) => ({key, label, type: "number", hint});
  const nField = max => ({key: "n", label: "頂点数 n", type: "number", hint: `0〜${max}。頂点は 0 から n − 1。`});
  const kindField = {key: "directed", label: "向き", type: "choice", options: KINDS};
  const edgesField = (hint, label = "辺：u v 重み（1 行に 1 本。辺番号は上から 0, 1, …）") => ({key: "edges", label, type: "rows", hint});
  const fmtDist = (d, negative) => (negative ? "−∞" : d === null || d === undefined ? "∞" : d);
  const arcText = (directed, u, v) => `${u}${directed ? "→" : "−"}${v}`;

  // ---- 図の部品 -------------------------------------------------------------------------
  // graph = {n, directed, edges: [[u, v, 文字, class]], sub?, top?, classes?, active?, activeEdges?}
  function graphPanel(title, g, {label = (e, id) => `#${id}: ${e[2]}`, mark = new Set(), dashed = new Set(), sub, top, classes, active = [], activeEdges = []} = {}) {
    return {title, graph: {n: g.n, directed: g.directed,
      edges: g.edges.map((e, id) => [e[0], e[1], label(e, id), [mark.has(id) ? "mark" : "", dashed.has(id) ? "dashed" : ""].filter(Boolean).join(" ")]),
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
        F.graph(target, {n: g.n, edges: g.edges, undirected: !g.directed, circle: !!g.directed, labels: g.labels || range(0, g.n).map(String),
          sublabels: g.sub, topLabels: g.top, activeVertices: g.active || [], activeEdges: g.activeEdges || [], nodeClasses: classes}, null, {title: panel.title});
      } else if (panel.tree) {
        const t = panel.tree, active = new Set(panel.active || []);
        if (!t.n) { empty(panel.empty || "節点がありません。"); continue; }
        F.graph(target, {n: t.n, tree: true, edges: t.edges, labels: t.labels, sublabels: t.sub, topLabels: t.top, activeVertices: [...active],
          activeEdges: t.edges.map(([u, v], i) => (active.has(u) && active.has(v) ? i : -1)).filter(i => i >= 0), nodeClasses: t.classes}, null, {title: panel.title});
      } else if (panel.plane) F.plane(target, {...panel.plane, title: panel.title, empty: panel.empty});
      else if (panel.bars) {
        if (!panel.bars.length && !panel.probe) empty(panel.empty || "区間がありません。");
        else F.bars(target, {intervals: panel.bars, title: panel.title, hot, probe: panel.probe, plain: panel.plain});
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
  const GRAPH_LEGEND = [LEGEND.now, ["edge-now", "いま調べている辺"], ["edge-mark", "選んだ辺（最短路木・全域木・経路など）"], ["changed", "この手順で値が変わった頂点・マス"]];

  // ---- 基本の 11 件（model.js）----------------------------------------------------------
  const COLOR = ["未訪問", "探索中", "終了"];
  const SP = ["bfs", "zero-one", "dijkstra", "bellman", "path"];
  const queueTitle = {bfs: "キュー（左が先頭。FIFO）", "zero-one": "deque（左が先頭。重み 0 は先頭へ、1 は末尾へ）",
    dijkstra: "優先度付きキュー（(仮距離, 頂点) を小さい順に）", path: "優先度付きキュー（(仮距離, 頂点) を小さい順に）", bellman: "負閉路の影響を広げるキュー"};
  const unweighted = mode => ["bfs", "dfs", "cycle", "topological"].includes(mode);
  // model.js の最初の手順（初期状態）は、モードごとの配列を作る前に記録される。まだない配列は既定の値で埋める
  function withDefaults(s, n) {
    return {indegree: Array(n).fill("—"), par: Array(n).fill(-1), siz: Array(n).fill(1), tin: Array(n).fill(-1), tout: Array(n).fill(-1),
      component: Array(n).fill(-1), roots: [], ...s};
  }
  function corePanels(mode, s, g) {
    const label = unweighted(mode) ? (e, id) => `#${id}` : (e, id) => `#${id}: ${e[2]}`;
    const restoring = s.phase === "restore", pathEdges = new Set(s.pathEdges || []);
    const treeEdges = new Set((s.parentEdge || []).filter(x => x >= 0));
    const panels = [];
    if (SP.includes(mode) || mode === "floyd") {
      const sub = range(0, g.n).map(v => `d=${fmtDist(s.dist[v], s.negative[v])}`);
      panels.push(graphPanel(restoring ? "親を逆にたどった経路（太線）" : "グラフと仮距離 d（太線は parent_edge が指す辺）", g, {label,
        mark: restoring ? pathEdges : treeEdges, sub, classes: range(0, g.n).map(v => (v === s.source ? "root" : "")),
        active: [s.activeVertex], activeEdges: [s.activeEdge]}));
      if (mode === "floyd" && s.matrix) {
        panels.push({title: `dist[i][j]（行 i が始点、列 j が終点。−∞ は負閉路を経由できる組）${s.k !== undefined && !restoring ? `：中継 k = ${s.k}` : ""}`,
          grid: s.matrix.map((row, i) => row.map((x, j) => fmtDist(x, s.negativeMatrix && s.negativeMatrix[i][j]))),
          rowLabels: range(0, g.n).map(i => `i=${i}`), colLabels: range(0, g.n).map(j => `j=${j}`), hot: s.cell ? [s.cell] : []});
      }
      const columns = ["頂点", mode === "bfs" ? "dist（辺の本数）" : "dist", "parent", "parent_edge", ...(mode === "bellman" || mode === "floyd" ? ["negative_cycle"] : [])];
      panels.push({title: mode === "floyd" ? `始点 ${s.source} の行（ShortestPathResult）` : "ShortestPathResult の配列", columns,
        rows: range(0, g.n).map(v => [v, fmtDist(s.dist[v], s.negative[v]), s.parent[v], s.parentEdge[v], ...(mode === "bellman" || mode === "floyd" ? [s.negative[v] ? "true" : "false"] : [])]),
        hot: s.activeVertex >= 0 ? [s.activeVertex] : []});
      if (restoring) panels.push({title: "復元中の頂点列（終点から集めて、最後に反転）", strip: s.work.slice(), empty: "経路はありません（空の列）。"});
      else if (mode !== "floyd") panels.push({title: queueTitle[mode], strip: s.work.slice(), fresh: true, empty: mode === "bellman" ? (s.round ? "空です。" : "まだ使いません。") : "空です。"});
    } else if (mode === "dfs" || mode === "cycle") {
      const cycleEdges = s.cycle ? new Set(s.cycle.edges) : null, at = (list, v) => (list ? list[v] : -1);
      panels.push(graphPanel(s.cycle ? "見つけた閉路（太線）" : restoring ? "親を逆にたどった経路（太線）" : "DFS 木（太線は parent_edge が指す辺）", g, {label,
        mark: cycleEdges || (restoring ? pathEdges : treeEdges),
        sub: range(0, g.n).map(v => (mode === "dfs" && at(s.tin, v) >= 0 ? `${s.tin[v]}/${s.tout[v] >= 0 ? s.tout[v] : "…"}` : COLOR[s.color[v]])),
        classes: range(0, g.n).map(v => ((s.roots || []).includes(v) ? "root" : "")), active: [s.activeVertex], activeEdges: [s.activeEdge]}));
      panels.push({title: mode === "dfs" ? "頂点の状態（tin / tout は preorder の位置。部分木は preorder[tin, tout)）" : "頂点の状態（state 0 未訪問・1 探索中・2 終了）",
        columns: mode === "dfs" ? ["頂点", "状態", "parent", "parent_edge", "depth", "tin", "tout", "component"] : ["頂点", "state", "parent", "parent_edge"],
        rows: range(0, g.n).map(v => (mode === "dfs" ? [v, COLOR[s.color[v]], s.parent[v], s.parentEdge[v], s.dist[v] ?? "—", at(s.tin, v), at(s.tout, v), at(s.component, v)]
          : [v, `${s.color[v]}（${COLOR[s.color[v]]}）`, s.parent[v], s.parentEdge[v]])), hot: s.activeVertex >= 0 ? [s.activeVertex] : []});
      if (restoring) panels.push({title: "復元中の頂点列（終点から集めて、最後に反転）", strip: s.work.slice(), empty: "経路はありません（空の列）。"});
      else panels.push({title: "スタック（左が底。頂点と次に見る辺の位置を持つ）", strip: s.work.slice(), empty: "空です。"});
      if (mode === "dfs") panels.push({title: "preorder（行きがけ順）と postorder（帰りがけ順）", columns: ["順", "頂点の列"], rows: [["preorder", s.order.join(" ") || "—"], ["postorder", s.postorder.join(" ") || "—"]]});
    } else if (mode === "topological") {
      panels.push(graphPanel("グラフ（下は残っている入次数）", g, {label, sub: range(0, g.n).map(v => `入次数 ${s.indegree[v]}`),
        classes: range(0, g.n).map(v => (s.order.includes(v) ? "root" : "")), active: [s.activeVertex], activeEdges: [s.activeEdge]}));
      panels.push({title: "キュー（入次数が 0 になった頂点。左が先頭）", strip: s.work.slice(), fresh: true, empty: "空です。"});
      panels.push({title: "取り出した順（トポロジカル順序の候補）", strip: s.order.map(String), empty: "まだありません。"});
    } else if (mode === "kruskal" || mode === "prim") {
      const chosen = new Set(s.selected), used = range(0, g.n).map(v => s.color[v] === 2);
      panels.push(graphPanel("グラフ（太線は採用した辺）", g, {label, mark: chosen,
        sub: mode === "prim" ? used.map(x => (x ? "木の中" : "")) : range(0, g.n).map(v => `根 ${leader(s.par, v)}`),
        active: [s.activeVertex], activeEdges: [s.activeEdge]}));
      if (mode === "kruskal") {
        panels.push({title: "これから見る辺（重み順、同じ重みは辺番号順）", strip: s.work.slice(), fresh: true, empty: "すべて見ました。"});
        panels.push({title: "Union-Find（par は根なら −1、siz は根の行だけ意味がある）", columns: ["頂点", "par", "siz"],
          rows: range(0, g.n).map(v => [v, s.par[v], s.par[v] === -1 ? s.siz[v] : "—"])});
      } else panels.push({title: "優先度付きキュー（(重み, 辺番号) を小さい順に）", strip: s.work.slice(), fresh: true, empty: "空です。"});
    }
    return panels;
  }
  function leader(par, v) { while (par[v] !== -1) v = par[v]; return v; }
  function coreState(mode, s) {
    if (SP.includes(mode)) return {dist: s.dist.map((d, v) => fmtDist(d, s.negative[v])), parent: s.parent.slice(), parent_edge: s.parentEdge.slice(),
      ...(mode === "bellman" ? {"周": s.round ?? 0, negative_cycle: s.negative.map(x => (x ? 1 : 0))} : {})};
    if (mode === "floyd") return {k: s.k ?? "—", [`dist[${s.source}]`]: s.dist.map((d, v) => fmtDist(d, s.negative[v]))};
    if (mode === "dfs") return {preorder: s.order.slice(), postorder: s.postorder.slice(), parent: s.parent.slice()};
    if (mode === "cycle") return {state: s.color.slice(), parent: s.parent.slice()};
    if (mode === "topological") return {indegree: s.indegree.slice(), order: s.order.slice()};
    if (mode === "kruskal") return {cost: s.cost, component_count: s.componentCount, par: s.par.slice()};
    return {cost: s.cost, component_count: s.componentCount, "採用した辺": s.selected.slice()};
  }
  function coreResult(mode, s) {
    const path = {vertex_path: s.pathVertices.length ? s.pathVertices : "空", edge_path: s.pathVertices.length ? (s.pathEdges.length ? s.pathEdges : "空") : "空"};
    if (SP.includes(mode)) return {dist: s.dist.map((d, v) => fmtDist(d, s.negative[v])), ...path};
    if (mode === "floyd") return {[`dist[${s.source}]`]: s.dist.map((d, v) => fmtDist(d, s.negative[v])), ...path};
    if (mode === "dfs") return {preorder: s.order, postorder: s.postorder, ...path};
    if (mode === "cycle") return s.cycle ? {vertices: s.cycle.vertices, edges: s.cycle.edges} : {cycle: "nullopt（閉路なし）"};
    if (mode === "topological") return {order: s.acyclic ? (s.order.length ? s.order : "空の列") : "nullopt（閉路あり）"};
    return {cost: s.cost, edges: s.selected.length ? s.selected : "空", component_count: s.componentCount};
  }
  function coreRun(mode, graphOptions) {
    return input => {
      const g = graphOf(input, graphOptions);
      const usesSource = SP.includes(mode) || mode === "dfs" || mode === "floyd" || (mode === "cycle" && input.scope === "source");
      const usesTarget = SP.includes(mode) || mode === "dfs" || mode === "floyd";
      if (usesSource && !g.n && (SP.includes(mode) || mode === "cycle")) fail("始点が必要なので、頂点数は 1 以上にしてください。");
      const source = usesSource && g.n ? integer(input.source, 0, g.n - 1, "始点 ") : 0;
      const target = usesTarget && g.n ? integer(input.target, 0, g.n - 1, "終点 ") : 0;
      const scope = mode === "cycle" && input.scope === "source";
      const {frames, state} = M.trace(mode, {...g, source, target, scope});
      const steps = frames.map(raw => {
        const s = withDefaults(raw, g.n);
        return {title: s.title, detail: s.detail, op: 0, state: coreState(mode, s), panels: corePanels(mode, s, g), line: s.line};
      });
      return {steps, answers: {}, result: coreResult(mode, state)};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: GRAPH_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), draw: drawPanels};
  }
  const sourceField = vertexField("source", "始点 s", "0 以上 n 未満。");
  const targetField = vertexField("target", "経路を復元する終点 t", "0 以上 n 未満。最後に vertex_path(t)・edge_path(t) を復元します。");
  const g = (n, directed, edges, more = {}) => ({n, directed: directed ? "directed" : "undirected", edges, ...more});

  const CORE_MODES = [
    core("bfs", "探索：BFS・DFS・閉路・順序", {
      name: "bfs", title: "BFS（幅優先探索）", keywords: "bfs breadth first search 幅優先探索 キュー 最短 辺数",
      fields: [nField(8), kindField, edgesField("0〜12 本。重みは書いても使いません（辺の本数を数えます）。", "辺：u v（重みは無視。1 行に 1 本。辺番号は上から 0, 1, …）"), sourceField, targetField],
      stageNote: "キューの先頭の頂点から、まだ距離のない隣接先を見つける", resultLabels: {dist: "dist（辺の本数）", vertex_path: "vertex_path(t)", edge_path: "edge_path(t)"},
      code: M.code["bfs"],
      run: coreRun("bfs", {minN: 1, wmin: -999, wmax: 999}),
      examples: [
        {name: "C++ の使用例（重みは無視）", input: g(3, true, [[0, 1, 100], [1, 2, 1], [0, 2, 500]], {source: 0, target: 2})},
        {name: "非連結・到達できない頂点", input: g(6, true, [[0, 1], [1, 2], [0, 2], [2, 3], [4, 5]], {source: 0, target: 5})},
        {name: "無向の多重辺・自己ループ", input: g(3, false, [[0, 1], [0, 1], [1, 2], [2, 2]], {source: 0, target: 2})},
      ],
      points: ["FIFO キューで、始点から辺の本数が少ない順に頂点を取り出します。初めて見つけたときの dist = dist[v] + 1 が最短の辺数です。",
        "C++ の bfs は辺の cost を使いません（ShortestPathResult<int> を返します）。重み付きの最短路は 0-1 BFS・Dijkstra を使います。",
        "親の頂点 parent と辺番号 parent_edge を保存するので、多重辺があっても使った辺を復元できます。到達できない頂点の dist は ∞ です。",
        "時間 O(V + E)。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("dfs", "探索：BFS・DFS・閉路・順序", {
      name: "dfs", title: "DFS（深さ優先探索・DFS 森）", keywords: "dfs depth first search 深さ優先探索 スタック preorder postorder tin tout 部分木",
      fields: [nField(8), kindField, edgesField("0〜12 本。重みは使いません。", "辺：u v（1 行に 1 本。辺番号は上から 0, 1, …）"),
        vertexField("source", "最初の根 first_root", "0 以上 n 未満。この頂点の成分を先に回り、残りは番号の小さい頂点から。"), targetField],
      stageNote: "スタックの一番上の頂点の、次の辺を 1 本だけ見る", resultLabels: {preorder: "preorder", postorder: "postorder", vertex_path: "vertex_path(t)", edge_path: "edge_path(t)"},
      code: M.code["dfs"],
      run: coreRun("dfs", {wmin: -999, wmax: 999}),
      examples: [
        {name: "C++ の使用例", input: g(5, true, [[0, 1], [1, 2], [0, 2], [3, 4]], {source: 0, target: 2})},
        {name: "無向グラフ・2 つの成分", input: g(6, false, [[0, 1], [1, 2], [0, 2], [2, 3], [4, 5]], {source: 2, target: 0})},
      ],
      points: ["dfs_forest は頂点と「次に見る辺の位置」をスタックに積み、再帰を使わずに再帰 DFS と同じ順で回ります。first_root の成分を先に回り、残りは番号の小さい頂点を根にして続けます。",
        "初めて見つけた頂点を preorder に足し、すべての辺を見終えたら postorder に足します。tin[v]・tout[v] は preorder の位置で、preorder[tin[v], tout[v]) が v の DFS 木の部分木です。",
        "depth_first_search(g, s) は s から届く範囲だけを回り、dist に DFS 木の深さを入れます（最短距離ではありません）。図の depth と経路の復元はこちらに当たります。",
        "有向グラフの DFS 木の成分は、強連結成分や弱連結成分とは別物です。時間 O(V + E)。"],
      omissions: ["dfs_forest と depth_first_search を 1 つの図にまとめています。最初の根の成分では、両者の訪問順・親・深さは同じです。", "頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("cycle", "探索：BFS・DFS・閉路・順序", {
      name: "cycle", title: "閉路の検出・復元（find_cycle）", keywords: "cycle find_cycle 閉路 検出 復元 dfs 3 状態 多重辺 自己ループ",
      fields: [nField(8), kindField, edgesField("0〜12 本。重みは使いません。", "辺：u v（1 行に 1 本。辺番号は上から 0, 1, …）"),
        {key: "scope", label: "調べる範囲（start）", type: "choice", options: [["all", "グラフ全体（start = −1）"], ["source", "始点から届く範囲だけ"]]},
        vertexField("source", "始点 start（範囲を限るとき）", "0 以上 n 未満。")],
      stageNote: "探索中（state 1）の頂点へ戻る辺があれば閉路", resultLabels: {vertices: "vertices", edges: "edges（vertices[i] → vertices[i+1] の辺番号）", cycle: "戻り値"},
      code: M.code["cycle"],
      run: coreRun("cycle", {wmin: -999, wmax: 999}),
      examples: [
        {name: "C++ の使用例（無向の多重辺）", input: g(2, false, [[0, 1], [0, 1]], {scope: "all", source: 0})},
        {name: "有向グラフの閉路と、その先の頂点", input: g(6, true, [[0, 1], [1, 2], [2, 0], [2, 3], [4, 5]], {scope: "all", source: 0})},
        {name: "始点から届かない閉路（範囲を限る）", input: g(4, true, [[0, 1], [2, 3], [3, 2]], {scope: "source", source: 0})},
      ],
      points: ["未訪問（0）・探索中（1）・終了（2）の 3 状態で DFS します。探索中の頂点への辺は、いまのスタック上の祖先へ戻る辺なので閉路になります。",
        "閉路は parent を逆にたどって集め、最後に反転します。edges[i] は vertices[i] → vertices[i+1]（最後は先頭へ戻る）の辺番号です。",
        "無向グラフでは、来た辺そのもの（親の辺番号）だけを除きます。親の頂点で除くと、平行な 2 本の辺の閉路を見逃します。自己ループは長さ 1 の閉路です。",
        "start ≥ 0 ならその頂点から届く範囲だけを調べます。時間 O(V + E)。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("topological", "探索：BFS・DFS・閉路・順序", {
      name: "topological_sort", title: "トポロジカルソート（Kahn 法）", keywords: "topological sort トポロジカルソート kahn 入次数 dag 閉路 nullopt",
      fields: [nField(8), edgesField("0〜12 本。有向グラフだけです。", "有向辺：u v（u を v より前に並べる。1 行に 1 本）")],
      stageNote: "入次数 0 の頂点を取り出し、出辺の先の入次数を 1 減らす", resultLabels: {order: "戻り値"},
      code: M.code["topological"],
      run: coreRun("topological", {kind: "directed", wmin: -999, wmax: 999}),
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1], [1, 2]]}},
        {name: "閉路があると nullopt", input: {n: 4, edges: [[0, 1], [1, 2], [2, 1], [2, 3]]}},
        {name: "同時に入次数 0 になる頂点", input: {n: 6, edges: [[0, 2], [1, 2], [1, 3], [2, 4], [3, 4], [4, 5]]}},
      ],
      points: ["入次数 0 の頂点を番号順に FIFO キューへ入れ、取り出した頂点の出辺の先の入次数を 1 減らします。0 になった頂点をキューへ足します。",
        "全頂点を取り出せたら、その順がトポロジカル順序です。取り出せない頂点が残れば閉路があるので nullopt を返します。",
        "残った頂点には、閉路の先で待たされている頂点も含まれます。返す順序は辞書順最小とは限りません（キューは FIFO）。",
        "有向グラフ専用（無向グラフは assert で止まります）。時間 O(V + E)。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("zero-one", "単一始点の最短路", {
      name: "zero_one_bfs", title: "0-1 BFS", keywords: "0-1 bfs zero one bfs deque 最短路 重み 0 1",
      fields: [nField(8), kindField, edgesField("0〜12 本。重みは 0 か 1。"), sourceField, targetField],
      stageNote: "deque の先頭を取り出し、重み 0 の改善は先頭へ、1 の改善は末尾へ入れる", resultLabels: {dist: "dist", vertex_path: "vertex_path(t)", edge_path: "edge_path(t)"},
      code: M.code["zero-one"],
      run: coreRun("zero-one", {minN: 1, wmin: 0, wmax: 1, weightNote: "（0-1 BFS は重み 0 か 1 だけ）"}),
      examples: [
        {name: "C++ の使用例", input: g(3, true, [[0, 1, 1], [0, 2, 0], [2, 1, 0]], {source: 0, target: 1})},
        {name: "重み 0 の辺で先回りする", input: g(6, true, [[0, 1, 1], [0, 2, 0], [2, 1, 0], [1, 3, 1], [2, 3, 1], [4, 5, 0]], {source: 0, target: 3})},
      ],
      points: ["(距離, 頂点) を deque に入れます。距離が縮んだとき、重み 0 の辺なら先頭へ、重み 1 の辺なら末尾へ入れるので、deque の距離は常に単調です。",
        "取り出した距離が dist と違う候補は、あとで縮んだ古い候補なので捨てます（同じ頂点が何度か入ることがあります）。",
        "BFS と違い、一度距離が付いた頂点でも、より短くなれば更新します。条件は全辺の重みが 0 か 1 であること（C++ は assert で確かめます）。",
        "時間 O(V + E)。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("dijkstra", "単一始点の最短路", {
      name: "dijkstra", title: "Dijkstra", keywords: "dijkstra ダイクストラ 最短路 優先度付きキュー 非負",
      fields: [nField(8), kindField, edgesField("0〜12 本。重みは 0〜99。"), sourceField, targetField],
      stageNote: "仮距離が最小の候補を取り出し、出る辺を緩和する", resultLabels: {dist: "dist", vertex_path: "vertex_path(t)", edge_path: "edge_path(t)"},
      code: M.code["dijkstra"],
      run: coreRun("dijkstra", {minN: 1, wmin: 0, weightNote: "（Dijkstra は非負の重みだけ）"}),
      examples: [
        {name: "C++ の使用例", input: g(4, true, [[0, 1, 7], [0, 2, 2], [2, 1, 1], [1, 3, 2]], {source: 0, target: 3})},
        {name: "古い候補を捨てる", input: g(6, true, [[0, 1, 7], [0, 2, 2], [2, 1, 1], [1, 3, 2], [2, 3, 9], [3, 4, 1]], {source: 0, target: 4})},
        {name: "無向の多重辺・自己ループ", input: g(3, false, [[0, 1, 1], [0, 1, 0], [1, 2, 1], [2, 2, 0]], {source: 0, target: 2})},
      ],
      points: ["(仮距離, 頂点) を小さい順に取り出す優先度付きキュー（std::priority_queue と std::greater）を使います。距離が同じなら頂点番号の小さい方が先です。",
        "取り出した仮距離が dist と違う候補は古いので捨てます。辺の緩和は距離が厳密に短くなったときだけで、そのとき parent・parent_edge も書き換えます。",
        "全辺が非負であることが条件です（C++ は assert で確かめます）。負の辺があれば Bellman–Ford を使います。",
        "時間 O((V + E) log(V + E))。"],
      omissions: ["図のキューは中身を小さい順に並べたもので、ヒープの内部の配列ではありません。", "頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("bellman", "単一始点の最短路", {
      name: "bellman_ford", title: "Bellman–Ford", keywords: "bellman ford ベルマンフォード 負辺 負閉路 negative cycle 緩和",
      fields: [nField(8), kindField, edgesField("0〜12 本。重みは −99〜99。"), sourceField, targetField],
      stageNote: "全辺を辺番号順に緩和する周を、更新がなくなるか V − 1 周まで繰り返す", resultLabels: {dist: "dist（−∞ は negative_cycle）", vertex_path: "vertex_path(t)", edge_path: "edge_path(t)"},
      code: M.code["bellman"],
      run: coreRun("bellman", {minN: 1}),
      examples: [
        {name: "C++ の使用例（負の自己ループ）", input: g(4, true, [[0, 1, 2], [1, 1, -1], [1, 2, 3]], {source: 0, target: 2})},
        {name: "届く負閉路と届かない負閉路", input: g(6, true, [[0, 1, 2], [1, 2, -3], [2, 1, 1], [2, 3, 2], [4, 5, -1], [5, 4, 0]], {source: 0, target: 3})},
        {name: "負の辺はあるが負閉路はない", input: g(4, true, [[0, 1, 4], [0, 2, 5], [1, 2, -2], [2, 3, 3]], {source: 0, target: 3})},
      ],
      points: ["1 周で全辺を辺番号の順に緩和します（無向辺は from→to、to→from の順）。同じ周で縮んだ距離も、その周の後ろの辺で使います。更新のない周が来たら終わりです。",
        "V − 1 周すべてで更新が続いたら、辺番号順にもう一度調べ、まだ縮む辺の先の頂点に negative_cycle を立てます。そこから届く頂点へ、キューで印を広げます。",
        "negative_cycle の頂点の dist は最短距離として使えません（−∞ と表示）。経路の復元も空の列です。始点から届かない負閉路は結果に影響しません。",
        "無向グラフの負の辺は、往復するだけで負閉路になります。時間 O(V + VE)。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("path", "単一始点の最短路", {
      name: "shortest_path", title: "経路復元（vertex_path・edge_path）", keywords: "shortest path 経路復元 vertex_path edge_path parent parent_edge 多重辺",
      fields: [nField(8), kindField, edgesField("0〜12 本。重みは 0〜99（Dijkstra で距離を求めます）。"), sourceField, targetField],
      stageNote: "終点から parent・parent_edge を逆にたどる", resultLabels: {dist: "dist", vertex_path: "vertex_path(t)", edge_path: "edge_path(t)"},
      run: coreRun("path", {minN: 1, wmin: 0, weightNote: "（距離は Dijkstra で求めるので非負の重みだけ）"}),
      examples: [
        {name: "C++ の使用例（多重辺を辺番号で区別）", input: g(3, true, [[0, 1, 8], [0, 1, 2]], {source: 0, target: 1})},
        {name: "Dijkstra のあとで復元する", input: g(6, true, [[0, 1, 7], [0, 2, 2], [2, 1, 1], [1, 3, 2], [2, 3, 9], [3, 4, 1]], {source: 0, target: 4})},
        {name: "届かない終点は空の列", input: g(3, true, [[0, 1, 8], [0, 1, 2]], {source: 0, target: 2})},
      ],
      points: ["ShortestPathResult は頂点ごとに、直前の頂点 parent と、使った辺の番号 parent_edge を持ちます。",
        "vertex_path(t) は t から parent を始点までたどって集め、反転します。edge_path(t) も同じ順で parent_edge を集めます。多重辺でも辺番号で区別できます。",
        "到達できない・負閉路の影響を受ける終点では空の列を返します。始点自身への頂点列は {s}、辺の列は空です。",
        "時間は経路の長さに比例します。"],
      omissions: ["図は Dijkstra の計算を終えたところから始め、復元の手順だけを追います。", "頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("floyd", "全点対の最短路・負閉路", {
      name: "floyd_warshall", title: "Warshall–Floyd（全点対最短路）", keywords: "floyd warshall ワーシャルフロイド 全点対 最短路 負閉路 −∞",
      fields: [nField(7), kindField, edgesField("0〜12 本。重みは −99〜99。"),
        vertexField("source", "経路を見る始点 s", "0 以上 n 未満（結果の行 result[s]）。"), targetField],
      stageNote: "中継してよい頂点を k まで増やし、全組の dist[i][j] を比べる", resultLabels: {vertex_path: "result[s].vertex_path(t)", edge_path: "result[s].edge_path(t)"},
      code: M.code["floyd"],
      run: coreRun("floyd", {maxN: 7}),
      examples: [
        {name: "C++ の使用例", input: g(3, true, [[0, 1, 4], [1, 2, -2], [0, 2, 9]], {source: 0, target: 2})},
        {name: "負閉路を経由できる組は −∞", input: g(6, true, [[0, 1, 2], [1, 2, -3], [2, 1, 1], [2, 3, 2], [4, 5, -1], [5, 4, 0]], {source: 0, target: 3})},
      ],
      points: ["dist[s][s] = 0 と、直接の辺（多重辺は最小の重み）で初めます。中継 k を一番外のループにし、dist[i][k] + dist[k][j] が短ければ更新します。親は行 k の parent をそのまま引き継ぎます。",
        "dist[k][k] < 0（k を通る負閉路がある）か、すでに −∞ の組を経由するなら、i → k → j は −∞ にします。C++ はそこで値を足さずに −∞ と印を付けるので、値があふれません。",
        "result[s] は始点 s の ShortestPathResult です。−∞ の組の経路は復元できません。",
        "時間 O(V³)、メモリ O(V²)。"],
      omissions: ["擬似コードでは、dist の表を d、parent の表を par と短く書いています。", "頂点は 7 個、辺は 12 本までにしています。図は更新があったマスごとに 1 手順です。"],
    }),
    core("kruskal", "全域木", {
      name: "kruskal", title: "Kruskal（最小全域森）", keywords: "kruskal クラスカル 最小全域木 mst union find 最小全域森",
      fields: [nField(8), edgesField("0〜12 本。無向グラフだけ。重みは −99〜99。")],
      stageNote: "重みの小さい辺から、両端が別の成分なら採用する", resultLabels: {cost: "cost", edges: "edges（採用した辺番号）", component_count: "component_count"},
      code: M.code["kruskal"],
      run: coreRun("kruskal", {kind: "undirected"}),
      examples: [
        {name: "C++ の使用例（非連結）", input: {n: 4, edges: [[0, 1, 4], [0, 2, 1], [1, 2, 2]]}},
        {name: "負の辺と 2 つの成分", input: {n: 6, edges: [[0, 1, 4], [0, 2, 1], [1, 2, 2], [1, 3, 5], [2, 3, 8], [4, 5, -2]]}},
      ],
      points: ["辺番号の列を (重み, 辺番号) の順に並べ、軽い辺から見ます。両端が別の成分なら採用し、同じ成分なら閉路になるので捨てます（自己ループも捨てます）。",
        "成分は Union-Find（union_find/disjoint_set_union.hpp）で管理します。併合は大きい方を根にし（同じなら from 側）、根を探すときに経路を縮めます。",
        "非連結なら各成分の最小全域木を合わせた森を返し、component_count が成分の数です。負の辺や多重辺も扱えます。",
        "時間 O(V + E log(E + 1))。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("prim", "全域木", {
      name: "prim", title: "Prim（最小全域森）", keywords: "prim プリム 最小全域木 mst 優先度付きキュー 最小全域森",
      fields: [nField(8), edgesField("0〜12 本。無向グラフだけ。重みは −99〜99。")],
      stageNote: "木の頂点から外へ出る辺のうち、最小の候補で木を広げる", resultLabels: {cost: "cost", edges: "edges（採用した順の辺番号）", component_count: "component_count"},
      code: M.code["prim"],
      run: coreRun("prim", {kind: "undirected"}),
      examples: [
        {name: "C++ の使用例（非連結）", input: {n: 4, edges: [[0, 1, 4], [0, 2, 1], [1, 2, 2]]}},
        {name: "負の辺と 2 つの成分", input: {n: 6, edges: [[0, 1, 4], [0, 2, 1], [1, 2, 2], [1, 3, 5], [2, 3, 8], [4, 5, -2]]}},
      ],
      points: ["根を木に入れ、根から出る辺を (重み, 辺番号) の優先度付きキューに入れます。最小の候補の両端がすでに木の中なら捨て、そうでなければ採用して外側の頂点を木に入れます。",
        "Dijkstra と似ていますが、比べる値は始点からの距離ではなく辺 1 本の重みです。そのため負の辺も扱えます。",
        "キューが空になったら、番号の小さい未訪問の頂点から次の木を始めます。非連結なら最小全域森になり、component_count が成分の数です。",
        "時間 O(V + E log(E + 1))。"],
      omissions: ["図のキューは中身を小さい順に並べたもので、ヒープの内部の配列ではありません。", "頂点は 8 個、辺は 12 本までにしています。"],
    }),
  ];

  // ---- 移してきた図解（variants_model.js）------------------------------------------------
  function variant(id, menuGroup, def) {
    return {legend: GRAPH_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name || id), source: def.source || code(def.name || id),
      run: input => VM.run(id, input), draw: drawPanels};
  }
  const W = "重み";
  const VARIANT_MODES = !VM ? [] : [
    variant("radix_heap_dijkstra", "単一始点の最短路", {
      title: "Radix Heap Dijkstra", keywords: "radix heap dijkstra ラディックスヒープ 最短路 整数 バケツ xor",
      fields: [nField(8), kindField, edgesField(`0〜12 本。${W}は 0〜999 の整数。`), sourceField, targetField],
      stageNote: "last との xor の最上位 bit でバケツを決め、最小のキーを取り出す", resultLabels: {dist: "dist", vertex_path: "vertex_path(t)", edge_path: "edge_path(t)"},
      examples: [
        {name: "C++ の使用例", input: g(3, true, [[0, 1, 7], [1, 2, 3], [0, 2, 15]], {source: 0, target: 2})},
        {name: "配り直しが起こる例", input: g(5, true, [[0, 1, 2], [0, 2, 6], [1, 2, 1], [1, 3, 5], [2, 4, 2], [3, 4, 1]], {source: 0, target: 4})},
      ],
      points: ["Dijkstra のヒープを data_structure/radix_heap_iwiwi.hpp の pair_radix_heap に替えたものです。キーは非負の整数で、取り出すキーは単調に増えます（Dijkstra ならそうなる）。",
        "直前に取り出したキー last との xor の最上位 bit でバケツを決めます。bucket 0 は last と同じキー。bucket 0 が空なら、空でない最初のバケツの最小キーを新しい last にして、そのバケツの中身を配り直します。",
        "同じキーは bucket 0 の末尾から取り出します。取り出したキーが dist と違う候補は捨てます。辺の緩和・親の保存は Dijkstra と同じです。",
        "各要素はバケツを下がるだけなので、全体で O(E log C)（C はキーの最大値）です。"],
      omissions: ["バケツは C++ と同じく 65 個ありますが、図は空でないバケツだけを表にしています。", "頂点は 8 個、辺は 12 本までにしています。"],
    }),
    variant("dial_shortest_path", "単一始点の最短路", {
      title: "Dial's Algorithm（バケツの最短路）", keywords: "dial ダイアル バケツ 最短路 整数 重み 小さい",
      fields: [nField(8), kindField, {key: "max_weight", label: "重みの上限 max_weight（C）", type: "number", hint: "0〜15。バケツは C + 1 個。"},
        edgesField(`0〜12 本。${W}は 0〜C の整数。`), sourceField, targetField],
      stageNote: "距離 d の候補は bucket d mod (C + 1) に入れ、current から順に空でないバケツを探す", resultLabels: {dist: "dist", vertex_path: "vertex_path(t)", edge_path: "edge_path(t)"},
      examples: [
        {name: "C++ の使用例（C = 15）", input: g(3, true, [[0, 1, 7], [1, 2, 3], [0, 2, 15]], {source: 0, target: 2, max_weight: 15})},
        {name: "バケツを循環して使う（C = 6）", input: g(5, true, [[0, 1, 2], [0, 2, 6], [1, 2, 1], [1, 3, 5], [2, 4, 2], [3, 4, 1]], {source: 0, target: 4, max_weight: 6})},
      ],
      points: ["重みが 0〜C の整数なら、まだ確定していない仮距離はいつも current〜current + C の範囲にあります。そこで C + 1 個のバケツを循環させ、距離 d の候補を bucket d mod (C + 1) に入れます。",
        "current のバケツが空なら current を 1 進めます。空でなければ末尾から候補を取り出し、dist と違えば捨て、同じなら出る辺を緩和します。",
        "優先度付きキューが要らないので、時間は O(V (C + 1) + E) です。C が小さいときに速い方法です。",
        "C++ は max_weight が負か 10^8 を超えると length_error を投げ、重みが範囲の外なら assert で止まります。"],
      omissions: ["C は 15 まで、頂点は 8 個、辺は 12 本までにしています。空のバケツを飛ばす手順は、次に取り出す手順にまとめています。"],
    }),
    variant("few_weight_shortest_path", "単一始点の最短路", {
      title: "少種類重みの最短路（重みの種類ごとの deque）", keywords: "few weight shortest path 少種類 重み 最短路 deque キュー k 種類",
      fields: [nField(8), kindField, edgesField(`0〜12 本。${W}は 0〜999。`), sourceField, targetField],
      stageNote: "確定した頂点の出辺を、重みの種類ごとの deque に入れる。各 deque の先頭の最小を次に確定する", resultLabels: {dist: "dist", vertex_path: "vertex_path(t)", edge_path: "edge_path(t)"},
      examples: [
        {name: "C++ の使用例", input: g(3, true, [[0, 1, 2], [1, 2, 2], [0, 2, 100]], {source: 0, target: 2})},
        {name: "重み 1 と 3 の 2 種類（無向）", input: g(6, false, [[0, 1, 3], [0, 2, 1], [2, 1, 1], [1, 3, 1], [2, 4, 3], [4, 5, 1], [3, 5, 3]], {source: 0, target: 5})},
      ],
      points: ["異なる重みを k 種類に分け（std::map で小さい順に番号を付ける）、種類ごとに deque を 1 つ持ちます。",
        "確定する頂点は距離の小さい順に決まり、同じ重みの辺で入る候補の仮距離もその順に増えます。だから各 deque は先頭が最小で、比べるのは k 個の先頭だけで済みます。",
        "先頭が確定済みの頂点か、dist と違う古い候補なら捨てます。残った先頭のうち最小（同じなら重みの小さい種類）を次に確定します。",
        "時間は分類に O(E log(k + 1))、探索に O(E + kV)。負の重みがあると invalid_argument を投げます。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    variant("dag_shortest_path", "単一始点の最短路", {
      title: "DAG の最短路（トポロジカル順に緩和）", keywords: "dag shortest path 有向非巡回 トポロジカル 最短路 負辺",
      fields: [nField(8), edgesField(`0〜12 本。有向グラフだけ。${W}は −99〜99。`, "有向辺：u v 重み（1 行に 1 本。辺番号は上から 0, 1, …）"), sourceField, targetField],
      stageNote: "トポロジカル順に頂点を 1 回ずつ処理し、出辺を緩和する", resultLabels: {dist: "dist", vertex_path: "vertex_path(t)", edge_path: "edge_path(t)", result: "戻り値"},
      examples: [
        {name: "C++ の使用例（負の辺）", input: {n: 3, edges: [[0, 1, -2], [1, 2, 3], [0, 2, 5]], source: 0, target: 2}},
        {name: "負の辺が何本もある DAG", input: {n: 5, edges: [[0, 1, -2], [0, 2, 5], [1, 2, 3], [2, 4, -1], [1, 3, 4], [3, 4, 2]], source: 0, target: 4}},
        {name: "届かない閉路でも nullopt", input: {n: 4, edges: [[0, 1, 1], [2, 3, 1], [3, 2, 1]], source: 0, target: 1}},
      ],
      points: ["有向非巡回グラフなら、トポロジカル順に頂点を処理すると、ある頂点を処理するときにはそこへ入る辺がすべて処理済みです。だから各辺を 1 回緩和するだけで最短距離が決まります。",
        "負の辺があっても使えます（負閉路は DAG にはありません）。重みを −1 倍すれば最長路にもなります。",
        "C++ はまず topological_sort を呼び、有向閉路があれば（始点から届かない成分の閉路でも）nullopt を返します。",
        "時間 O(V + E)。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    variant("johnson", "全点対の最短路・負閉路", {
      title: "Johnson's Algorithm（potential と全始点 Dijkstra）", keywords: "johnson ジョンソン 全点対 最短路 potential 負辺 dijkstra 再重み付け",
      fields: [nField(6), kindField, edgesField(`0〜10 本。${W}は −99〜99。`)],
      stageNote: "Bellman–Ford で potential h を求め、w + h[from] − h[to] で非負にしてから全始点で Dijkstra", resultLabels: {h: "h（potential）", dist: "result[s].dist", result: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: g(3, true, [[0, 1, -2], [1, 2, 3], [0, 2, 5]])},
        {name: "負の辺を含む閉路（負閉路ではない）", input: g(4, true, [[0, 1, -2], [1, 2, 3], [0, 2, 5], [2, 3, -1], [3, 1, 1]])},
        {name: "負閉路があると nullopt", input: g(3, true, [[0, 1, 1], [1, 2, -2], [2, 1, 1]])},
      ],
      points: ["仮想の始点から全頂点へ重み 0 の辺を足したときの最短距離を potential h にします。C++ は仮想の頂点を作らず、h = 0 から頂点の番号順に Bellman–Ford の周を回します。V 周目でも縮めば負閉路なので nullopt です。",
        "w' = w + h[from] − h[to] は h が最短距離なので必ず 0 以上です。s → v のどの路でも重みの和が h[s] − h[v] ずれるだけなので、最短路そのものは変わりません。",
        "付け替えた重みで全始点から Dijkstra を回し、dist を d' − h[s] + h[v] に戻します。",
        "時間 O(VE + V (V + E) log(V + E))。疎なグラフでは Warshall–Floyd の O(V³) より速くなります。"],
      omissions: ["図の Dijkstra は始点ごとに 1 手順にまとめ、結果だけを示します（手順は Dijkstra の図解を見てください）。", "頂点は 6 個、辺は 10 本までにしています。"],
    }),
    variant("complement_bfs", "探索：BFS・DFS・閉路・順序", {
      title: "補グラフの BFS（未訪問リスト）", keywords: "complement bfs 補グラフ 幅優先探索 未訪問リスト 連結リスト 密グラフ",
      fields: [nField(8), edgesField("0〜16 本。無向グラフだけ。重みは使いません。", "元のグラフの無向辺：u v（1 行に 1 本）"), sourceField],
      stageNote: "取り出した頂点の元の隣接先に印を付け、未訪問リストの印のない頂点へ進む", resultLabels: {dist: "dist（補グラフの辺の本数）", parent: "parent"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, edges: [[0, 1], [1, 2], [2, 3]], source: 0}},
        {name: "道のグラフの補グラフ", input: {n: 6, edges: [[0, 1], [1, 2], [2, 3], [3, 4], [4, 5]], source: 0}},
        {name: "補グラフで届かない頂点", input: {n: 4, edges: [[0, 1], [0, 2], [0, 3]], source: 0}},
      ],
      points: ["補グラフは「元のグラフで隣接していない 2 頂点を結ぶ」グラフです。辺の数が O(V²) になりうるので、作らずに BFS します。",
        "未訪問の頂点を連結リスト（next 配列。先頭は next[n]）でつなぎます。頂点 v を取り出したら、元のグラフの隣接先に marked = v の印を付け、リストを先頭から見ます。印がなければ補グラフの辺なので進んでリストから外し、印があれば残します。",
        "残す回数は元の辺の数、外す回数は頂点の数で抑えられるので、全体で O(V + E) です。自己ループは無視し、多重辺があっても構いません。",
        "補グラフの辺には元の辺番号がないので、復元は vertex_path（頂点の列）だけです。"],
      omissions: ["補グラフは図のために描いています（C++ は作りません）。頂点は 8 個、辺は 16 本までにしています。"],
    }),
    variant("functional_graph", "探索：BFS・DFS・閉路・順序", {
      title: "Functional Graph（閉路と流入木の分解）", keywords: "functional graph 関数グラフ functional 閉路 流入木 jump ダブリング doubling min_steps",
      fields: [{key: "next", label: "next[v]（各頂点の行き先。空白区切り）", type: "numbers", hint: "1〜10 個。どの値も 0 以上、個数未満。"}],
      ops: {jump: {label: "k 回進む jump(v, steps)", args: [["v", "頂点 v"], ["steps", "回数 steps（0〜2^64 − 1）", "string"]], query: true},
        min_steps: {label: "最小の回数 min_steps(u, v)", args: [["u", "頂点 u"], ["v", "頂点 v"]], query: true}},
      addHint: "操作は 10 個までです。", answerHeads: ["操作", "答え"],
      stageNote: "入次数 0 の頂点を剥がして閉路を残し、剥がした順の逆に depth・入口を配る", resultLabels: {component_count: "component_count", cycles: "cycles", depth: "depth"},
      examples: [
        {name: "C++ の使用例", input: {next: [1, 2, 1, 2], ops: [["jump", 3, "4"], ["min_steps", 0, 2]]}},
        {name: "2 つの成分と 2^64 − 1 回の jump", input: {next: [1, 2, 1, 2, 3, 6, 6], ops: [["min_steps", 4, 1], ["min_steps", 0, 4], ["jump", 4, "18446744073709551615"]]}},
      ],
      points: ["各頂点の出次数がちょうど 1 のグラフは、成分ごとに 1 つの閉路と、そこへ流れ込む木からなります。",
        "入次数 0 の頂点を FIFO キューで剥がしていくと、閉路の上の頂点だけが残ります。番号の小さい頂点から閉路をたどって component・position を付け、剥がした順の逆に depth = depth[next] + 1 と入口 entry を受け継ぎます。",
        "min_steps(u, v)：v が閉路の上なら depth[u] + (position[v] − position[u]) mod 長さ。v が木の上なら、depth の差だけ進めて v に着くときだけ届きます。",
        "jump(v, steps) は BinaryLifting（2 冪の表）で O(log steps)。構築は O(n log n)、分解だけなら O(n) です。"],
      omissions: ["jump は図では「入口まで depth 回、残りは閉路の長さで割った余り」で求めています（C++ は 2 冪の表で同じ答えを出します）。", "頂点は 10 個、操作は 10 個までにしています。"],
    }),
    variant("k_shortest_paths", "経路・閉路を数え上げる", {
      title: "K-th Shortest Path（Yen 法。頂点を重ねない経路）", keywords: "k shortest paths yen ケイ番目 最短路 単純路 第 k 最短路",
      fields: [nField(7), kindField, edgesField(`0〜12 本。${W}は 0〜99。`),
        vertexField("source", "始点 s", "0 以上 n 未満。"), vertexField("target", "終点 t", "0 以上 n 未満。"), {key: "k", label: "求める本数 k", type: "number", hint: "0〜8。"}],
      stageNote: "直前の答えの各頂点で分岐し、接頭辞と使用済みの次の辺を禁止して最短路を探す", resultLabels: {paths: "コスト: 頂点の列（辺の番号）"},
      examples: [
        {name: "C++ の使用例（k = 3 でも 2 本だけ）", input: g(4, true, [[0, 1, 1], [1, 3, 2], [0, 2, 2], [2, 3, 2]], {source: 0, target: 3, k: 3})},
        {name: "k = 5 でも単純な経路は 3 本", input: g(5, true, [[0, 1, 2], [0, 2, 6], [1, 2, 1], [1, 3, 5], [2, 4, 2], [3, 4, 1]], {source: 0, target: 4, k: 5})},
      ],
      points: ["頂点を重ねて通らない s → t の経路を、コストの小さい順に k 本まで返します。多重辺は別の経路として数えます。",
        "直前の答えの i 番目の頂点を分岐点にし、その手前の頂点（接頭辞）と、同じ接頭辞の答えで次に使った辺（trie で管理）を禁止して、分岐点から t への最短路を Dijkstra で探します。接頭辞とつないだものが候補です。",
        "候補は std::set に (cost, 辺の番号の列) の辞書順で入れます。同じ候補は 1 つにまとまり、先頭を次の答えにします。候補が空になれば打ち切ります。",
        "Dijkstra は終点を取り出したところで止めます。1 本あたり O(V) 回の Dijkstra です。"],
      omissions: ["頂点は 7 個、辺は 12 本、k は 8 までにしています。"],
    }),
    variant("negative_cycle", "全点対の最短路・負閉路", {
      title: "負閉路の検出と復元（Bellman–Ford）", keywords: "negative cycle 負閉路 bellman ford ベルマンフォード 検出 復元 find_negative_cycle",
      fields: [nField(7), kindField, edgesField(`0〜12 本。${W}は −99〜99。`),
        vertexField("source", "始点 source", "−1 なら全頂点から（どの成分の負閉路も探す）。0 以上なら、その頂点から届く負閉路だけ。")],
      stageNote: "1 ラウンドで頂点の番号順に隣接辺を緩和する。n ラウンド目にも縮めば負閉路", resultLabels: {cycle: "vertices", edge_ids: "edge_ids", weight: "weight"},
      examples: [
        {name: "C++ の使用例（source = −1）", input: g(4, true, [[0, 1, 2], [2, 3, -3], [3, 2, 1]], {source: -1})},
        {name: "同じグラフで source = 0（届かない）", input: g(4, true, [[0, 1, 2], [2, 3, -3], [3, 2, 1]], {source: 0})},
        {name: "parent をたどって閉路に入る", input: g(5, true, [[0, 1, 1], [1, 2, -1], [2, 3, -1], [3, 1, 1], [3, 4, 2]], {source: 0})},
        {name: "無向の負の辺は往復で負閉路", input: g(3, false, [[0, 1, 2], [1, 2, -1]], {source: -1})},
      ],
      points: ["Bellman–Ford のラウンドを最大 n 回回します。各ラウンドで頂点 0, 1, … の順に、距離が決まっている頂点の隣接辺をすべて緩和し、同じラウンドで縮めた値はすぐ次に使います。",
        "負閉路がなければ n − 1 ラウンドまでに縮まなくなります（何も変わらないラウンドで打ち切り）。n ラウンド目でも縮んだら、最後に縮めた頂点から parent を n 回たどります。着いた頂点は必ず負閉路の上なので、そこから parent・edge で一周して閉路を取り出します。",
        "source = −1 では全頂点の距離 0 から始めるので、どの成分の負閉路も見つかります。source ≥ 0 なら source から届くものだけです。無向グラフでは負の辺 1 本の往復も負閉路です。",
        "戻り値 NegativeCycle の vertices は始点に戻って閉じた列（edge_ids より 1 つ長い）、weight は重みの和（__int128）。負閉路がなければ nullopt。時間 O(VE)。"],
      omissions: ["図はラウンドごとに 1 手順にまとめ、そのラウンドで緩和した辺を青で示します。", "頂点は 7 個、辺は 12 本までにしています。"],
    }),
    variant("difference_constraints", "全点対の最短路・負閉路", {
      title: "差分制約（Bellman–Ford で解く）", keywords: "difference constraints 差分制約 牛ゲー 不等式 bellman ford 負閉路 potential",
      fields: [{key: "n", label: "変数の数 n", type: "number", hint: "0〜7。変数は x[0]〜x[n − 1]。"},
        {key: "constraints", label: "制約：from to bound（x[to] − x[from] ≤ bound。1 行に 1 つ。番号は上から 0, 1, …）", type: "rows", hint: "0〜12 個。bound は −99〜99。"}],
      stageNote: "制約を from → to の重み bound の辺にして、全変数 0 から緩和する", resultLabels: {feasible: "feasible()", assignment: "assignment", contradiction: "contradiction.edge_ids", weight: "bound の和"},
      examples: [
        {name: "C++ の使用例（解ける）", input: {n: 3, constraints: [[0, 1, -2], [1, 2, 1], [0, 2, 0]]}},
        {name: "C++ の使用例に x[0] − x[2] ≤ 0 を足す（矛盾）", input: {n: 3, constraints: [[0, 1, -2], [1, 2, 1], [0, 2, 0], [2, 0, 0]]}},
        {name: "≥ の制約を −1 倍して並べる", input: {n: 4, constraints: [[1, 0, -3], [2, 1, -2], [0, 3, 7], [3, 2, -1]]}},
      ],
      points: ["制約 x[to] − x[from] ≤ bound は x[to] ≤ x[from] + bound と書けます。これは最短路の不等式 d[to] ≤ d[from] + w と同じ形なので、from → to に重み bound の辺を張ったグラフの最短距離が解になります。",
        "C++ は negative_cycle.hpp の bellman_ford_witness を source = −1（全変数 0 から）で呼びます。仮想の始点から全変数へ重み 0 の辺を張ったのと同じで、解はすべて 0 以下、その中で各変数ができるだけ大きいものです。",
        "負閉路があれば満たせません。閉路に沿って制約を足すと左辺は 0、右辺は bound の和（負）になるからです。contradiction の edge_ids は add_constraint が返した番号です。",
        "x[to] − x[from] ≥ c は −1 倍して x[from] − x[to] ≤ −c に、= c は 2 つの ≤ にします。時間 O(nm)。"],
      omissions: ["図はラウンドごとに 1 手順にまとめています。", "変数は 7 個、制約は 12 個までにしています。"],
    }),
    variant("minimum_mean_cycle", "全点対の最短路・負閉路", {
      title: "最小平均閉路（Karp）", keywords: "minimum mean cycle 最小平均閉路 karp カープ 平均 閉路 dp",
      fields: [nField(6), edgesField(`0〜10 本。有向グラフだけ。${W}は −99〜99。`, "有向辺：u v 重み（1 行に 1 本。辺番号は上から 0, 1, …）")],
      stageNote: "dp[k][v] = ちょうど k 本で v に着く最小重み。max_k の比の最小が答え", resultLabels: {numerator: "numerator", denominator: "denominator", vertices: "vertices", edge_ids: "edge_ids", cycle: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1, 2], [1, 2, -4], [2, 0, 1]]}},
        {name: "平均 2 と平均 1 の閉路", input: {n: 5, edges: [[0, 1, 4], [1, 0, 0], [1, 2, 7], [2, 3, 1], [3, 4, 2], [4, 2, 0]]}},
        {name: "閉路がない（nullopt）", input: {n: 3, edges: [[0, 1, 1], [1, 2, 2]]}},
      ],
      points: ["閉路の重みの和 ÷ 辺の本数 が最小の有向閉路を求めます。Karp の定理：dp[k][v] を「ちょうど k 本の辺で v に着く walk の最小重み（どこから始めてもよい）」とすると、最小平均は min_v max_k (dp[n][v] − dp[k][v]) / (n − k) です。",
        "平均は分数のまま a·d < c·b で比べ、最後に約分して numerator / denominator で返します（__int128 で計算）。",
        "閉路を復元するため、重みを w·denominator − numerator に付け替えます。最小平均が 0 になるので負閉路はなく、Bellman–Ford の potential で等号の成り立つ辺（tight な辺）だけを残すと、その中に平均最小の閉路があります。それを find_cycle で取り出します。",
        "閉路がなければ nullopt、無向グラフなら invalid_argument。時間 O(VE + V²)、メモリ O(V² + E)。"],
      omissions: ["頂点は 6 個、辺は 10 本までにしています。"],
    }),
    variant("k_shortest_walks", "経路・閉路を数え上げる", {
      title: "K-th Shortest Walk（Eppstein 法。頂点・辺を重ねてよい）", keywords: "k shortest walks eppstein エップスタイン ケイ番目 最短 walk 永続 leftist heap sidetrack",
      fields: [nField(6), kindField, edgesField(`0〜10 本。${W}は 0〜99。`),
        vertexField("source", "始点 s", "0 以上 n 未満。"), vertexField("target", "終点 t", "0 以上 n 未満。"), {key: "k", label: "求める本数 k", type: "number", hint: "0〜10。"}],
      stageNote: "t への最短路木から外れる辺（sidetrack）の増分を永続 heap で共有し、候補を取り替え・継ぎ足す", resultLabels: {costs: "costs", walks: "path(rank) の頂点の列"},
      examples: [
        {name: "C++ の使用例（自己ループを回る）", input: g(2, true, [[0, 1, 2], [1, 1, 1]], {source: 0, target: 1, k: 3})},
        {name: "t から s へ戻って回る walk", input: g(4, true, [[0, 1, 1], [1, 3, 2], [0, 2, 2], [2, 3, 2], [1, 2, 1], [3, 0, 3]], {source: 0, target: 3, k: 6})},
        {name: "無向グラフ（辺を戻ってもよい）", input: g(4, false, [[0, 1, 1], [1, 2, 1], [2, 3, 1], [0, 2, 3]], {source: 0, target: 3, k: 5})},
      ],
      points: ["同じ頂点・辺を何度通ってもよい s → t の walk を、コストの小さい順に k 本求めます（頂点を重ねない経路は k_shortest_paths）。",
        "辺を逆にして t から Dijkstra し、各頂点から t への最短路の木を作ります。木の辺以外の辺 v → to（sidetrack）を使うと距離が δ = w + d(to) − d(v) 増えます。どの walk も「木に沿って進み、ところどころで sidetrack する」ので、使う sidetrack の列で表せます。",
        "頂点 v から使える sidetrack（v から t への木の経路上のどこかから出るもの）を、δ が小さいほど根に近い永続 leftist heap にします。t から木を下りながら親の heap と meld し、複製するのは通った節点だけです。",
        "候補 (cost, 節点, prefix) を優先度付きキューから取り出すたびに、子の節点に取り替える候補と、その sidetrack の先の heap の根を継ぎ足す候補を入れます。全体 O(E log E + k log k)。walk は sidetrack の鎖で持ち、path(rank) で必要なときだけ展開します。"],
      omissions: ["heap の図は 1 つの根から下だけを描きます（ほかの版と共有している節点もあります）。", "頂点は 6 個、辺は 10 本、k は 10 までにしています。"],
    }),
    variant("shortest_directed_cycle", "経路・閉路を数え上げる", {
      title: "最短有向閉路（全始点 Dijkstra）", keywords: "shortest directed cycle 最短閉路 有向 girth 内周 dijkstra",
      fields: [nField(7), edgesField(`0〜12 本。有向グラフだけ。${W}は 0〜99。`, "有向辺：u v 重み（1 行に 1 本。辺番号は上から 0, 1, …）")],
      stageNote: "s からの最短距離に、s へ戻る辺を足す", resultLabels: {cost: "cost", vertices: "vertices", edge_ids: "edge_ids", cycle: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1, 2], [1, 2, 3], [2, 0, 4]]}},
        {name: "閉路が 2 つ", input: {n: 4, edges: [[0, 1, 2], [1, 2, 1], [2, 0, 3], [2, 3, 1], [3, 2, 1]]}},
        {name: "自己ループも閉路", input: {n: 3, edges: [[0, 1, 1], [1, 0, 1], [2, 2, 1]]}},
      ],
      points: ["閉路は必ずどこかの頂点 s を通ります。s からの最短距離 dist と、s へ戻る辺 u → s を組み合わせた dist[u] + w が、s を通る最短の閉路です。これを全頂点 s で試します。",
        "候補は真に小さいときだけ更新するので、同じ重みなら先に見つけた（小さい s、小さい辺番号の）閉路が残ります。自己ループも長さ 1 の閉路です。",
        "戻り値 WeightedPath の vertices は s から始まって s に戻る閉じた列、edge_ids は辺の番号です。閉路がなければ nullopt。",
        "重みは非負（負なら invalid_argument）。時間 O(V (V + E) log(V + E))。無向グラフには shortest_undirected_cycle を使います（同じ辺の往復を閉路と数えないため）。"],
      omissions: ["各始点の Dijkstra は 1 手順にまとめ、結果の距離だけを示します。", "頂点は 7 個、辺は 12 本までにしています。"],
    }),
    variant("shortest_undirected_cycle", "経路・閉路を数え上げる", {
      title: "最短無向閉路（辺を除いて Dijkstra）", keywords: "shortest undirected cycle 最短閉路 無向 girth 内周 dijkstra 多重辺",
      fields: [nField(7), edgesField(`0〜12 本。無向グラフだけ。${W}は 0〜99。`, "無向辺：u v 重み（1 行に 1 本。辺番号は上から 0, 1, …）")],
      stageNote: "辺 (u, v) を除き、u から v への最短路にその辺を足す", resultLabels: {cost: "cost", vertices: "vertices", edge_ids: "edge_ids", cycle: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1, 2], [1, 2, 3], [2, 0, 4]]}},
        {name: "閉路がいくつもある", input: {n: 4, edges: [[0, 1, 2], [1, 2, 1], [2, 0, 3], [2, 3, 1], [3, 0, 2]]}},
        {name: "多重辺の 2 本も閉路", input: {n: 3, edges: [[0, 1, 5], [0, 1, 2], [1, 2, 1], [2, 0, 9]]}},
      ],
      points: ["無向グラフでは、同じ辺を往復しても閉路ではありません。そこで辺 e = (u, v) を 1 本ずつ除き、e を使わない u から v への最短路に e を足したものを、e を通る最短の閉路にします。",
        "Dijkstra は v を取り出したところで止めます。候補は真に小さいときだけ更新するので、同じ重みなら番号の小さい辺で見つけた閉路が残ります。多重辺の 2 本や自己ループも閉路です。",
        "戻り値の vertices は u から始まって u に戻る閉じた列です。閉路がなければ（森なら）nullopt。",
        "重みは非負（負なら invalid_argument）。時間 O(E (V + E) log(V + E))。"],
      omissions: ["辺ごとの Dijkstra は 1 手順にまとめています。", "頂点は 7 個、辺は 12 本までにしています。"],
    }),
    variant("shortest_nonzero_path", "経路・閉路を数え上げる", {
      title: "Shortest Nonzero Path（群ラベル付きグラフ）", keywords: "shortest nonzero path 非零 パス 群 ラベル group labeled blossom 最短 parity 奇数",
      fields: [{key: "n", label: "頂点数 n", type: "number", hint: "1〜7。頂点は 0 から n − 1。"},
        {key: "modulus", label: "群 Z/mZ の m", type: "number", hint: "2〜6。ラベルは 0〜m − 1 で、積は足し算 mod m。m = 2 は C++ の使用例の Parity（xor）と同じです。"},
        {key: "edges", label: "無向辺：u v 重み ラベル（ラベルは u → v の向きの値。逆向きに通ると −ラベル）", type: "rows", hint: "0〜10 本。重みは 0〜99。"},
        vertexField("source", "始点 s", "0 以上 n 未満。"), vertexField("target", "経路を復元する終点 t", "0 以上 n 未満。最後に path(t) を復元します。")],
      stageNote: "最短路木でラベルが合わない辺を height の小さい順に処理し、木を上って頂点をまとめる", resultLabels: {distance: "distance", path: "path(t) の頂点", edge_ids: "path(t) の辺"},
      examples: [
        {name: "C++ の使用例（Parity）", input: {n: 3, modulus: 2, edges: [[0, 1, 1, 1], [1, 2, 1, 1], [0, 2, 5, 1]], source: 0, target: 2}},
        {name: "まとめた頂点の先へ伸ばす（Z/3）", input: {n: 5, modulus: 3, edges: [[0, 1, 1, 0], [1, 2, 1, 0], [2, 3, 1, 0], [0, 3, 2, 1], [2, 4, 1, 0]], source: 0, target: 4}},
        {name: "逆向きは逆元で打ち消す（Z/3）", input: {n: 3, modulus: 3, edges: [[0, 1, 1, 1], [2, 1, 1, 1], [0, 2, 5, 0]], source: 0, target: 2}},
      ],
      points: ["各辺に群の元（ラベル）があり、経路のラベルは通った辺のラベルの積（逆向きに通る辺は逆元）です。始点 s から各頂点へ、ラベルが単位元でない（非零の）経路のうち最短のものを求めます。C++ は非可換群でも動きます。",
        "まずふつうの Dijkstra で最短路木を作り、木の経路のラベル ℓ を記録します。ℓ[v] が非零なら、最短路そのものが答えです。",
        "ℓ[u]·ラベル ≠ ℓ[v] となる辺は、木の経路と合わせて非零の閉路を作ります。そういう辺を height = d[u] + d[v] + w の小さい順に処理し、両端から木を上って合流点までの頂点を 1 つにまとめます。まとめた頂点 w の答えは q[w] = height − d[w] で、w から出るラベルの合う辺の height も下げます。",
        "経路は witness（まとめたときの辺）と origin（その辺の height を下げた頂点）をたどって path(t) で復元します。始点自身は答えがありません（空の経路は単位元）。時間 O(E log E)。"],
      omissions: ["群は Z/mZ（m ≤ 6）だけにしています（C++ は value_type・identity・op・inverse を持つ任意の群）。", "頂点は 7 個、辺は 10 本までにしています。"],
    }),
    variant("directed_mst", "全域木", {
      title: "最小有向全域木（Chu–Liu/Edmonds）", keywords: "directed mst minimum arborescence 有向 全域木 chu liu edmonds 最小 有向木 縮約",
      fields: [nField(6), edgesField(`0〜10 本。有向グラフだけ。${W}は −99〜99。`, "有向辺：u v 重み（1 行に 1 本。辺番号は上から 0, 1, …）"), vertexField("root", "根 root", "0 以上 n 未満。")],
      stageNote: "各頂点の最小の入辺を選び、閉路があれば縮めて次の段へ。最後に段を逆にたどって戻す", resultLabels: {cost: "cost", parent: "parent", parent_edge: "parent_edge"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1, 5], [0, 2, 7], [1, 2, 1], [2, 1, 1]], root: 0}},
        {name: "閉路を 2 回縮める", input: {n: 5, edges: [[0, 1, 10], [1, 2, 1], [2, 1, 1], [2, 3, 2], [3, 4, 1], [4, 2, 1], [0, 3, 8], [0, 4, 9]], root: 0}},
        {name: "根から届かない頂点（nullopt）", input: {n: 3, edges: [[0, 1, 1], [2, 1, 1]], root: 0}},
      ],
      points: ["根 root から全頂点へ向かう有向全域木（arborescence）のうち、辺の重みの和が最小のものを求めます。負の辺があっても構いません。",
        "根以外の各頂点で最も軽い入辺を選びます（同じ重みなら番号の小さい辺）。それが閉路を作らなければ答えです。閉路があれば閉路を 1 頂点に縮め、閉路の頂点 v に入る辺の重みを「v の入辺との差」に減らして、同じことを繰り返します。",
        "縮めた段はすべて保存しておき、最後の段の答えを逆向きに展開します。縮めた頂点に入る辺を選んだら、その辺が入る閉路の頂点だけ入辺を取り替えるので、閉路は 1 か所で切れます。",
        "戻り値の parent[root] は root 自身、parent_edge[root] は −1。根から届かない頂点があれば nullopt。各段 O(E) で段は高々 V 個なので O(VE)。"],
      omissions: ["頂点は 6 個、辺は 10 本までにしています。"],
    }),
    variant("manhattan_mst", "全域木", {
      title: "Manhattan MST（L1 距離の最小全域木）", keywords: "manhattan mst マンハッタン 最小全域木 l1 距離 スイープ 平面 点 kactl",
      fields: [{key: "points", label: "点：x y（1 行に 1 つ。番号は上から P0, P1, …）", type: "rows", hint: "0〜8 個。座標は −20〜20 の整数。"}],
      stageNote: "座標を入れ替え・反転しながら 4 回スイープして候補辺を作り、Kruskal で全域木にする", resultLabels: {cost: "cost", edges: "edges", component_count: "component_count"},
      examples: [
        {name: "C++ の使用例", input: {points: [[0, 0], [2, 0], [2, 3]]}},
        {name: "4 点", input: {points: [[0, 0], [2, 0], [2, 3], [5, 1]]}},
        {name: "7 点", input: {points: [[0, 0], [3, 1], [1, 4], [5, 5], [6, 2], [2, 7], [7, 7]]}},
      ],
      points: ["平面の点どうしの距離を L1（|dx| + |dy|）とした完全グラフの最小全域木を求めます。辺は n(n − 1)/2 本ありますが、候補を 4n 本以下に絞れます。",
        "各点のまわりを 45° ずつ 8 つの区画に分けると、最小全域木では各点を各区画で最も近い点とだけ結べば足ります。座標を入れ替え・反転しながらの 4 回のスイープで 4 つの区画を調べます（残りの 4 つは相手の点から見た区画）。",
        "スイープでは x + y の小さい順に点を見ます。まだ相手の決まっていない点を −y をキーにした std::map に入れておき、今の点から見て区画に入る点を近い順に取り出して辺にし、map から消します。",
        "最後に候補辺で Kruskal を回します。時間 O(n log n)。KACTL の実装（CC0）に基づきます。"],
      omissions: ["点は 8 個、座標は −20〜20 にしています。図は元の座標で描き、スイープの中の座標の入れ替えは説明だけにしています。"],
    }),
    variant("mst_sensitivity", "全域木", {
      title: "最小全域木の感度解析（辺を強制・禁止したときの重み）", keywords: "mst sensitivity 感度解析 最小全域木 強制 禁止 交換 hld 2 番目",
      fields: [nField(7), edgesField(`0〜10 本。無向グラフだけ。${W}は −99〜99。`, "無向辺：u v 重み（1 行に 1 本。辺番号は上から 0, 1, …）")],
      stageNote: "木の外の辺ごとに木の経路の最大を求め、経路の各辺へ chmin する", resultLabels: {cost: "cost", forced_cost: "forced_cost", forbidden_cost: "forbidden_cost",
        replacement_edge: "replacement_edge", removed_edge: "removed_edge", different: "different", strictly_larger: "strictly_larger", result: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1, 1], [1, 2, 2], [0, 2, 4]]}},
        {name: "同じ重みの辺がある", input: {n: 4, edges: [[0, 1, 1], [1, 2, 2], [2, 3, 2], [0, 3, 4], [0, 2, 2]]}},
        {name: "連結でない（nullopt）", input: {n: 4, edges: [[0, 1, 1], [2, 3, 1]]}},
      ],
      points: ["連結な無向グラフで、各辺 e について「e を必ず使う最小全域木」の重み forced_cost と、「e を使わない最小全域木」の重み forbidden_cost を求めます。",
        "基準の最小全域木 T を Kruskal で作ります。木の外の辺 (u, v) を使うなら、T の u − v の経路の最大の辺と取り替えるのが最良です（removed_edge）。経路の最大は HLD とセグメント木で求めます。",
        "木の辺 e を禁止するなら、e を経路に含む木の外の辺のうち最も軽いものと取り替えます（replacement_edge）。木の外の辺ごとに経路の全位置へ (重み, 番号) を chmin し（双対セグメント木）、最後に各位置の値を読みます。代わりがなければ nullopt（e は橋）。",
        "different は辺集合が T と違う最小の木、strictly_larger は重みが T より真に大きい最小の木への交換です。同じ重みの交換しかない辺は、経路で重みが真に小さい 2 番目の辺と取り替えます。連結でなければ nullopt。O(E log² V)。"],
      omissions: ["セグメント木は位置の値を順に見て最大を、chmin は位置ごとの配列で求めています（C++ は Segtree と DualSegtree）。", "頂点は 7 個、辺は 10 本までにしています。"],
    }),
    variant("second_best_mst", "全域木", {
      title: "2 番目に軽い全域木", keywords: "second best mst 2 番目 最小全域木 次点 strict 交換",
      fields: [nField(7), edgesField(`0〜10 本。無向グラフだけ。${W}は −99〜99。`, "無向辺：u v 重み（1 行に 1 本。辺番号は上から 0, 1, …）"),
        {key: "strict", label: "strict", type: "choice", options: [["strict", "重みが真に大きい木（strict = true）"], ["any", "辺集合が違う木（strict = false）"]]}],
      stageNote: "感度解析で 1 回の交換の最小を求め、その交換を最小全域木に施す", resultLabels: {cost: "cost", edges: "edges（辺の番号）", component_count: "component_count", result: "戻り値"},
      examples: [
        {name: "C++ の使用例（strict）", input: {n: 3, edges: [[0, 1, 1], [1, 2, 2], [0, 2, 4]], strict: "strict"}},
        {name: "同じ重みの交換（strict = false）", input: {n: 4, edges: [[0, 1, 1], [1, 2, 2], [2, 3, 2], [0, 3, 4], [0, 2, 2]], strict: "any"}},
        {name: "同じグラフで strict = true", input: {n: 4, edges: [[0, 1, 1], [1, 2, 2], [2, 3, 2], [0, 3, 4], [0, 2, 2]], strict: "strict"}},
      ],
      points: ["最小全域木と辺集合が違う全域木のうち重みが最小のもの（strict = true なら重みも真に大きいもの）を返します。",
        "2 番目の木は、最小全域木から辺を 1 本外して 1 本入れたもの（1 回の交換）の中にあります。そこで mst_sensitivity の different（strict なら strictly_larger）の交換をそのまま使います。",
        "戻り値は MinimumSpanningForestResult（辺は番号の順、component_count は 1）。連結でない・別の木がないときは nullopt。",
        "時間は感度解析と同じ O(E log² V)。"],
      omissions: ["頂点は 7 個、辺は 10 本までにしています。"],
    }),
    variant("boruvka", "全域木", {
      title: "Borůvka 法", keywords: "boruvka ブルーフカ 最小全域木 成分 最小 外向き 辺 oracle",
      fields: [nField(8), edgesField(`0〜12 本。無向グラフだけ。${W}は −99〜99。`, "無向辺：u v 重み（1 行に 1 本。辺番号は上から 0, 1, …）")],
      stageNote: "全成分が外へ出る最小の辺を同時に選び、まとめて merge する", resultLabels: {cost: "cost", components: "components", edges: "edges"},
      examples: [
        {name: "4 頂点", input: {n: 4, edges: [[0, 1, 5], [1, 2, 4], [0, 2, 1], [2, 3, 2]]}},
        {name: "7 頂点（2 ラウンド）", input: {n: 7, edges: [[0, 1, 4], [1, 2, 8], [2, 3, 7], [3, 4, 9], [4, 5, 10], [5, 6, 2], [6, 0, 8], [1, 6, 11], [2, 5, 4], [3, 5, 14], [6, 2, 1]]}},
        {name: "非連結（最小全域森）", input: {n: 5, edges: [[0, 1, 3], [1, 2, 1], [0, 2, 2], [3, 4, 5]]}},
      ],
      points: ["各成分から外へ出る最小の辺を全成分で同時に選び、まとめて merge します。辺は (cost, from, to, id) の辞書順で比べるので、同じ重みの辺があっても閉路はできません。",
        "1 ラウンドで成分の数は半分以下になるので、ラウンドは O(log V) 回です。辺の一覧から探すと全体 O(E log V)。",
        "C++ の boruvka_msf(n, oracle) は「成分ごとの最小の外向きの辺」を返す oracle を受け取るので、辺を列挙できない完全グラフにも使えます（xor_minimum_spanning_tree）。",
        "戻り値の cost は __int128、components は残った成分の数です（非連結なら最小全域森）。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    variant("xor_minimum_spanning_tree", "全域木", {
      title: "XOR 最小全域木（Borůvka と 2 進 trie）", name: "boruvka", keywords: "xor minimum spanning tree xor mst 最小全域木 trie トライ boruvka 完全グラフ",
      fields: [{key: "values", label: "values（頂点の値。空白区切り）", type: "numbers", hint: "0〜8 個。0〜255 の整数。"}],
      stageNote: "成分ごとに、外の頂点との xor の最小を trie で探して merge する", resultLabels: {cost: "cost", components: "components", edges: "edges"},
      examples: [
        {name: "C++ の使用例", input: {values: [0, 1, 4, 5]}},
        {name: "7 頂点", input: {values: [3, 10, 7, 8, 15, 1, 6]}},
        {name: "同じ値がある（xor 0）", input: {values: [5, 5, 1, 9, 9]}},
      ],
      points: ["頂点 u, v を結ぶ辺の重みを values[u] xor values[v] とした完全グラフの最小全域木を、辺を作らずに Borůvka 法で求めます。",
        "各ラウンドで全頂点の値を上の bit から 2 進 trie に入れ、各節点に「そこを通る最初の頂点」と「それと別の成分の最初の頂点」を記録します。",
        "頂点 v から trie を下り、v と同じ bit の子に v の成分の外の頂点があればそちら、なければ反対側へ進むと、成分の外で xor が最小の相手が見つかります。成分ごとに (cost, from, to) が最小のものを選びます。",
        "時間 O(64 n log n)、メモリ O(64 n)。"],
      omissions: ["trie は描かず、見つけた相手だけを示します。", "値は 0〜255、頂点は 8 個までにしています。"],
    }),
    variant("incremental_msf", "全域木", {
      title: "Incremental MSF（辺を足しながら最小全域森）", keywords: "incremental msf 最小全域森 オンライン 辺の追加 link cut tree 経路 最大",
      fields: [{key: "n", label: "頂点数 n", type: "number", hint: "1〜8。"}],
      ops: {add_edge: {label: "辺を足す add_edge(u, v, cost)", args: [["u", "u"], ["v", "v"], ["cost", "cost"]]}},
      addHint: "操作は 12 個までです。", answerHeads: ["操作", "戻り値"],
      stageNote: "つながっていれば木の経路の最大と比べ、真に軽いときだけ取り替える", resultLabels: {cost: "cost()", components: "components()", selected_edges: "selected_edges()"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, ops: [["add_edge", 0, 1, 5], ["add_edge", 1, 2, 4], ["add_edge", 0, 2, 1], ["add_edge", 2, 3, 2]]}},
        {name: "同じ重み・自己ループ", input: {n: 4, ops: [["add_edge", 0, 1, 3], ["add_edge", 1, 2, 3], ["add_edge", 0, 2, 3], ["add_edge", 2, 2, 1], ["add_edge", 2, 3, 4], ["add_edge", 0, 3, 1]]}},
      ],
      points: ["辺を 1 本ずつ足しながら最小全域森を保ちます。両端が別の成分ならそのまま入れます。",
        "両端がつながっていれば、森の u − v の経路の最大の辺と比べ、新しい辺が真に軽いときだけ取り替えます（同じ重みなら前からある辺を残す）。経路に同じ重みの最大が複数あるときは番号の大きい辺を外します。",
        "C++ は辺を 1 つの頂点として Link-Cut Tree に入れ（u − 辺 − v）、経路の最大を path_prod で、取り替えを cut・link で O(log n)（ならし）で行います。",
        "add_edge は Insertion{id, selected, removed} を返します。cost()・components()・selected_edges() でいまの森を読めます。自己ループは選ばれません。"],
      omissions: ["図の経路は森を幅優先でたどって求めています（C++ は Link-Cut Tree）。", "頂点は 8 個、操作は 12 個までにしています。"],
    }),
    variant("minimum_diameter_spanning_tree", "全域木", {
      title: "最小直径全域木（絶対中心からの最短路木）", keywords: "minimum diameter spanning tree 最小直径全域木 絶対中心 absolute center 離心率 半径 直径",
      fields: [nField(6), edgesField(`0〜9 本。無向グラフだけ。${W}は 0〜99。`, "無向辺：u v 重み（1 行に 1 本。辺番号は上から 0, 1, …）")],
      stageNote: "頂点と辺の途中の点で離心率が最小の点（絶対中心）を求め、そこから最短路木を作る",
      resultLabels: {diameter: "diameter", radius_twice: "radius_twice", offset_twice: "offset_twice", center_vertex: "center_vertex", center_edge: "center_edge", edge_ids: "edge_ids", result: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1, 1], [1, 2, 1], [0, 2, 1]]}},
        {name: "中心が辺の真ん中", input: {n: 4, edges: [[0, 1, 2], [1, 2, 2], [2, 3, 2]]}},
        {name: "閉路と枝", input: {n: 5, edges: [[0, 1, 3], [1, 2, 3], [2, 3, 3], [3, 0, 3], [0, 2, 5], [1, 4, 1], [3, 4, 6]]}},
      ],
      points: ["全域木のうち直径（木の中で最も遠い 2 頂点の距離）が最小のものを求めます。答えはグラフの絶対中心（頂点か辺の途中の点で、全頂点への最短距離の最大が最小の点）からの最短路木で、直径は半径の 2 倍です。",
        "Warshall–Floyd で全点対の距離を求め、まず頂点を中心にしたときの離心率を比べます。次に各辺 (u, v) の途中の点 x について、頂点 z への距離 min(x + d[u][z], w − x + d[v][z]) の最大を最小にする x を、z を境目の順に並べた前後の最大から求めます。",
        "距離は 2 倍した整数で持ちます（中心が辺の真ん中でも割り切れる）。radius_twice・offset_twice は 2 倍の値で、中心が頂点なら center_edge が、辺の途中なら center_vertex が −1 です。",
        "中心から Dijkstra した最短路木を返し、中心が辺の途中ならその辺も入れます。非連結なら nullopt。時間 O(V³ + E V log V)。"],
      omissions: ["頂点は 6 個、辺は 9 本までにしています。"],
    }),
    variant("segment_tree_graph", "グラフの表現", {
      title: "Segment Tree Graph（区間に張る辺）", keywords: "segment tree graph 区間 辺 線分木 グラフ 区間から区間 dijkstra",
      fields: [{key: "n", label: "元の頂点数 n", type: "number", hint: "1〜8。"}, vertexField("source", "最後に Dijkstra する始点", "0 以上 n 未満。")],
      ops: {add_edge: {label: "点から点 add_edge(u, v, cost)", args: [["u", "u"], ["v", "v"], ["cost", "cost"]]},
        add_point_to_range: {label: "点から区間 add_point_to_range(u, l, r, cost)", args: [["u", "u"], ["l", "l"], ["r", "r"], ["cost", "cost"]]},
        add_range_to_point: {label: "区間から点 add_range_to_point(l, r, v, cost)", args: [["l", "l"], ["r", "r"], ["v", "v"], ["cost", "cost"]]},
        add_range_to_range: {label: "区間から区間 add_range_to_range(l, r, a, b, cost)", args: [["l", "l"], ["r", "r"], ["a", "a"], ["b", "b"], ["cost", "cost"]]}},
      addHint: "操作は 6 個までです。区間は半開区間 [l, r)、cost は 0〜99。", answerHeads: ["操作", "戻り値（問い合わせの番号）"],
      stageNote: "区間を線分木の O(log n) 個の節点で覆い、その節点の頂点へ辺を張る", resultLabels: {vertex_count: "vertex_count()", edge_count: "辺の数", dist: "dist（元の頂点）"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, source: 0, ops: [["add_point_to_range", 0, 1, 3, 2], ["add_range_to_point", 1, 3, 3, 5], ["add_range_to_range", 0, 2, 2, 4, 4]]}},
        {name: "6 頂点", input: {n: 6, source: 0, ops: [["add_point_to_range", 0, 2, 6, 1], ["add_range_to_point", 3, 6, 1, 2], ["add_edge", 1, 5, 1], ["add_range_to_range", 0, 3, 4, 6, 3]]}},
      ],
      points: ["「点 u から区間 [l, r) の全頂点へ」「区間から点へ」「区間から区間へ」の辺を、1 本ずつ張らずに O(log n) 本で表すグラフを作ります。できあがった graph() に Dijkstra などをそのまま使えます。",
        "線分木の内部の節点ごとに「区間へ入る」頂点（親 → 子に重み 0）と「区間から出る」頂点（子 → 親に重み 0）を作ります。葉は元の頂点です。区間 [l, r) は cover(l, r) の O(log n) 個の節点で覆います。",
        "点 → 区間は u から覆う節点の「入る」頂点へ、区間 → 点は覆う節点の「出る」頂点から v へ辺を張ります。区間 → 区間は中継の頂点を 1 つ作り、出る側を重み 0 で集めて、入る側へ cost の辺を張ります。",
        "元の頂点は 0〜n − 1 の番号のままです。add_* は問い合わせの番号を返し、edge_query_ids() で各辺がどの問い合わせから来たかが分かります（線分木の中の辺は −1）。頂点 O(n)、辺 O(n + Q log n)。"],
      omissions: ["線分木は節点の区間の一覧と頂点・辺の表で示し、グラフとしては描いていません。", "元の頂点は 8 個、操作は 6 個までにしています。"],
    }),
    variant("csr_graph", "グラフの表現", {
      title: "CSR（Compressed Sparse Row）の隣接表", keywords: "csr compressed sparse row 隣接表 offsets arc rev 静的グラフ 計数ソート",
      source: "../../graph_basic/csr_graph.hpp",
      fields: [nField(6), kindField, edgesField(`0〜8 本。${W}は −99〜99。`)],
      stageNote: "出る arc の本数を数え、累積和で範囲を決め、辺を入力順に置く", resultLabels: {edge_count: "edge_count()", arc_count: "arc_count()", offsets: "offsets()", arcs: "graph[v] の idx/rev"},
      examples: [
        {name: "C++ の使用例（無向・自己ループ・多重辺）", input: g(3, false, [[0, 1, 5], [1, 1, 2], [0, 1, 7]])},
        {name: "有向グラフ", input: g(4, true, [[2, 0, 1], [0, 1, 1], [2, 3, 1], [0, 3, 1], [1, 2, 1]])},
      ],
      points: ["隣接リストを vector<vector> ではなく 1 本の配列 arcs_ に詰め、頂点 v の arc を offsets[v] 以上 offsets[v + 1] 未満に置きます。メモリが連続するので走査が速く、graph[v] は範囲を返すだけです。",
        "作り方は計数ソートと同じです。各頂点から出る arc の本数を数え、累積和で範囲を決め、辺を入力順にもう一度見て next[v] の位置に置きます。だから各頂点の arc は入力の順に並びます（Graph の隣接リストと同じ順）。",
        "無向の辺は 2 本の arc になり、rev に反対向きの arc の位置を入れます（逆向きの arc を O(1) で引けます）。自己ループも別々の 2 本です。有向なら rev は −1。",
        "構築 O(V + E)。to_graph() で Graph に戻せます。"],
      omissions: ["頂点は 6 個、辺は 8 本までにしています。"],
    }),
  ];

  // メニューの並び（分野の中で、基本から応用へ）
  const ORDER = ["bfs", "dfs", "cycle", "topological", "complement_bfs", "functional_graph",
    "zero-one", "dijkstra", "radix_heap_dijkstra", "dial_shortest_path", "few_weight_shortest_path", "bellman", "dag_shortest_path", "path",
    "floyd", "johnson", "negative_cycle", "difference_constraints", "minimum_mean_cycle",
    "k_shortest_paths", "k_shortest_walks", "shortest_directed_cycle", "shortest_undirected_cycle", "shortest_nonzero_path",
    "kruskal", "prim", "boruvka", "xor_minimum_spanning_tree", "incremental_msf", "directed_mst", "manhattan_mst", "mst_sensitivity", "second_best_mst", "minimum_diameter_spanning_tree",
    "csr_graph", "segment_tree_graph"];
  const all = [...CORE_MODES, ...VARIANT_MODES], byId = new Map(all.map(m => [m.id, m]));
  const modes = [...ORDER.filter(id => byId.has(id)).map(id => byId.get(id)), ...all.filter(m => !ORDER.includes(m.id))];

  Viewer.start({folder: "graph_basic", category: "graph_basic", categoryName: "グラフの探索・最短路・全域木", groupId: "graphs", groupName: "グラフ・木",
    defaultMode: "bfs", modes});
})();
