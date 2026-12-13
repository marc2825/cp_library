/* グラフの連結性・分解（graph_connectivity）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * SCC・縮約・Lowlink・橋・関節点・二部グラフ・連結成分の 7 件は model.js（GraphConnectivityModel）の手順を共通の枠に載せ、
 * ほかの図解は variants_model.js（GraphConnectivityVariants）の計算モデルを使う。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, GraphConnectivityModel, GraphConnectivityVariants */
(function () {
  "use strict";
  const F = Figures, M = GraphConnectivityModel, LEGEND = F.LEGEND;
  const VM = typeof GraphConnectivityVariants === "object" ? GraphConnectivityVariants : null;
  const docs = name => `../../docs/graph_connectivity/${name}.md`, code = name => `../../graph_connectivity/${name}.hpp`;
  const fail = message => { throw new Error(message); };
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  function integer(x, lo, hi, name) {
    if (!Number.isInteger(x) || x < lo || x > hi) fail(lo > hi ? `${name}を指定できません（範囲が空です）。` : `${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  const KINDS = [["directed", "有向グラフ"], ["undirected", "無向グラフ"]];
  const nField = (max, min = 0) => ({key: "n", label: "頂点数 n", type: "number", hint: `${min}〜${max}。頂点は 0 から n − 1。`});
  const kindField = {key: "directed", label: "向き", type: "choice", options: KINDS};
  const edgesField = (hint, label = "辺：u v（1 行に 1 本。辺番号は上から 0, 1, …）") => ({key: "edges", label, type: "rows", hint});
  const vertexField = (key, label, hint) => ({key, label, type: "number", hint});
  const u = (n, edges, more = {}) => ({n, edges, ...more});

  // ---- 図の部品 -------------------------------------------------------------------------
  function graphPanel(title, g, {label = (e, id) => `#${id}`, mark = [], dashed = [], sub, classes, labels, active = [], activeEdges = []} = {}) {
    const m = new Set(mark), d = new Set(dashed);
    return {title, graph: {n: g.n, directed: g.directed, labels,
      edges: g.edges.map((e, id) => [e[0], e[1], label(e, id), [m.has(id) ? "mark" : "", d.has(id) ? "dashed" : ""].filter(Boolean).join(" ")]),
      sub, classes, active: active.filter(v => v >= 0), activeEdges: activeEdges.filter(e => e >= 0)}};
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
        F.graph(target, {n: t.n, tree: true, edges: t.edges, labels: t.labels || range(0, t.n).map(String), sublabels: t.sub, activeVertices: [...active],
          activeEdges: t.edges.map(([a, b], i) => (active.has(a) && active.has(b) ? i : -1)).filter(i => i >= 0), nodeClasses: t.classes}, null, {title: panel.title});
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
  const GRAPH_LEGEND = [LEGEND.now, ["edge-now", "いま調べている辺"], ["edge-mark", "選んだ辺（DFS 木・ブロック・使った辺など）"], ["edge-dashed", "点線の辺（パネルの題で意味を説明）"], ["changed", "この手順で値が変わった頂点"]];

  // ---- SCC・縮約・Lowlink・橋・関節点・二部グラフ・連結成分（model.js）--------------------------
  const DIRECTED = ["scc", "condensation"], LOW = ["lowlink", "bridges", "articulation"];
  const VISIT = ["未訪問", "探索中", "済"];
  function readCore(mode, input) {
    const n = integer(input.n, 0, 8, "頂点数 n "), rows = input.edges || [];
    if (!Array.isArray(rows) || rows.length > 12) fail("辺は 0〜12 本にしてください。");
    if (rows.length && !n) fail("頂点がないので辺は置けません。");
    const edges = rows.map((row, i) => {
      if (!Array.isArray(row) || row.length !== 2 || row.some(x => !Number.isInteger(x))) fail(`辺の ${i + 1} 行目は「u v」の整数にしてください。`);
      if (row.some(x => x < 0 || x >= n)) fail(`辺の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      return row.slice();
    });
    const data = {n, edges};
    if (mode === "condensation") data.deduplicate = input.deduplicate !== "keep";
    if (LOW.includes(mode) && input.check && input.check !== "none") {
      if (input.check !== "edge" && input.check !== "vertex") fail("確かめる削除は「なし」「辺」「頂点」から選んでください。");
      const limit = input.check === "edge" ? edges.length : n;
      if (!limit) fail(input.check === "edge" ? "辺がないので辺を除けません。" : "頂点がないので頂点を除けません。");
      data.remove = {kind: input.check, id: integer(input.check_id, 0, limit - 1, input.check === "edge" ? "除く辺の番号 " : "除く頂点 ")};
    }
    return data;
  }
  function corePanels(mode, s, data) {
    const directed = DIRECTED.includes(mode), n = data.n, G = {n, directed, edges: data.edges};
    const tree = (s.parentEdge || []).filter(e => e >= 0), panels = [];
    if (directed) {
      const sub = range(0, n).map(v => (s.component[v] >= 0 ? `C${s.component[v]}` : VISIT[s.visit[v]]));
      panels.push(graphPanel(s.reverse ? "逆グラフで探索（向きは元のまま描く。太線は逆向きにたどった辺。下は成分）" : "グラフ（下は成分か探索の状態。太線は DFS 木の辺）", G, {
        mark: s.phase === "forward" || s.reverse ? tree : [], sub, active: [s.activeVertex], activeEdges: [s.activeEdge]}));
      if (s.phase === "forward" || s.reverse) panels.push({title: s.reverse ? "逆グラフの探索スタック（左が底）" : "DFS のスタック（左が底）", strip: s.work.slice(), fresh: true, empty: "空です。"});
      panels.push({title: "finish（帰りがけ順。この逆順に逆グラフの根を選ぶ）", strip: s.finish.map(String), empty: "まだありません。"});
      if (s.groups.length) panels.push({title: "強連結成分（番号は縮約 DAG のトポロジカル順）", columns: ["成分", "頂点"], rows: s.groups.map((gr, i) => [`C${i}`, gr.join(" ")])});
      if (mode === "condensation" && (s.phase === "condense" || s.phase === "done")) panels.push({title: "縮約 DAG（辺の文字は元の辺番号 original_edge）", graph: {n: s.groups.length, directed: true,
        labels: s.groups.map((_, i) => `C${i}`), edges: s.dagArcs.map(a => [a.from, a.to, `#${a.original}`, ""]), active: [], activeEdges: []}});
    } else if (LOW.includes(mode)) {
      const deletion = s.phase === "deletion", removal = s.removal;
      const sub = range(0, n).map(v => (deletion ? (s.component[v] === -2 ? "除く" : s.component[v] >= 0 ? `成分 ${s.component[v]}` : "") : s.ord[v] < 0 ? "未訪問" : `${s.ord[v]} / ${s.low[v]}`));
      panels.push(graphPanel(deletion ? `仮に${removal.kind === "edge" ? `辺 #${removal.id}` : `頂点 ${removal.id}`}を除いたときの成分（点線は除いた辺）` : "グラフ（下は ord / low。太線は DFS 木、太枠は関節点）", G, {
        label: (e, id) => `#${id}${s.bridgeEdges.includes(id) ? " 橋" : ""}`, mark: deletion ? [] : tree,
        dashed: deletion ? range(0, data.edges.length).filter(id => (removal.kind === "edge" ? id === removal.id : data.edges[id].includes(removal.id))) : [],
        sub, classes: range(0, n).map(v => (s.articulation.includes(v) ? "root" : "")), active: [s.activeVertex], activeEdges: [s.activeEdge]}));
      panels.push({title: "LowLinkResult（ord は DFS で見つけた順、low は部分木から戻り辺を 1 本使って届く最小の ord）", columns: ["頂点", "ord", "low", "parent", "parent_edge", "DFS 木の子", "subtree_size"],
        rows: range(0, n).map(v => [v, s.ord[v], s.ord[v] < 0 ? "—" : s.low[v], s.parent[v], s.parentEdge[v], s.children[v], s.subtree[v]]), hot: s.activeVertex >= 0 ? [s.activeVertex] : []});
      if (!deletion) panels.push({title: "DFS のスタック（左が底）", strip: s.work.slice(), fresh: true, empty: "空です。"});
    } else {
      const bip = mode === "bipartite";
      panels.push(graphPanel(bip ? "グラフ（下は色。いまの辺の両端が同じ色なら失敗）" : "グラフ（下は成分の番号）", G, {
        sub: range(0, n).map(v => (bip ? (s.colors[v] >= 0 ? `色 ${s.colors[v]}` : "未訪問") : s.component[v] >= 0 ? `成分 ${s.component[v]}` : "未訪問")),
        active: [s.activeVertex], activeEdges: [s.activeEdge]}));
      panels.push({title: bip ? "キュー（左が先頭）" : "スタック（右から取り出す）", strip: s.work.slice(), fresh: true, empty: "空です。"});
      if (!bip) panels.push({title: "groups（取り出した順に足す）", columns: ["成分", "頂点"], rows: s.groups.map((gr, i) => [i, gr.join(" ")])});
    }
    return panels;
  }
  function coreState(mode, s) {
    if (DIRECTED.includes(mode)) return {component: s.component.slice(), finish: s.finish.slice(), ...(mode === "condensation" ? {"DAG の辺": s.dagArcs.length} : {})};
    if (LOW.includes(mode)) return {ord: s.ord.slice(), low: s.low.slice(), ...(mode !== "articulation" ? {bridge_edges: s.bridgeEdges.slice()} : {}), ...(mode !== "bridges" ? {articulation: s.articulation.slice()} : {})};
    if (mode === "bipartite") return {color: s.colors.slice()};
    return {component: s.component.slice(), groups: s.groups.map(g => g.join(" "))};
  }
  function coreResult(mode, s, data) {
    if (mode === "scc") return {size: s.groups.length, component: s.component, groups: s.groups.map(g => g.join(" "))};
    if (mode === "condensation") return {size: s.groups.length, component: s.component, dag: s.dagArcs.length ? s.dagArcs.map(a => `C${a.from}→C${a.to}`) : "辺なし", original_edge: s.dagArcs.length ? s.dagArcs.map(a => a.original) : "空"};
    const removed = s.removal ? {[`${s.removal.kind === "edge" ? "辺" : "頂点"} ${s.removal.id} を除いた成分数`]: `${s.before} → ${s.after}`} : {};
    if (mode === "lowlink") return {ord: s.ord, low: s.low, bridge_edges: s.bridgeEdges.length ? s.bridgeEdges : "空", articulation: s.articulation.length ? s.articulation : "空", ...removed};
    if (mode === "bridges") return {bridges: s.bridgeEdges.length ? s.bridgeEdges : "空", ...removed};
    if (mode === "articulation") return {articulation_points: s.articulation.length ? s.articulation : "空", ...removed};
    if (mode === "bipartite") return {color: s.bipartite === false ? "nullopt（二部グラフではない）" : data.n ? s.colors : "空"};
    return {size: s.groups.length, component: s.component, groups: s.groups.map(g => g.join(" "))};
  }
  function coreRun(mode) {
    return input => {
      const data = readCore(mode, input), {frames, state} = M.trace(mode, data);
      return {steps: frames.map(s => ({title: s.title, detail: s.detail, op: 0, state: coreState(mode, s), panels: corePanels(mode, s, data), line: s.line})), answers: {}, result: coreResult(mode, state, data)};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: GRAPH_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), code: M.code[id], run: coreRun(id), draw: drawPanels};
  }
  const removeFields = [{key: "check", label: "仮に除いて確かめる（C++ にはない確認）", type: "choice", options: [["none", "なし"], ["edge", "辺を 1 本除く"], ["vertex", "頂点を 1 つ除く"]]},
    {key: "check_id", label: "除く辺の番号・頂点", type: "number", hint: "最後に、これを除いたグラフの連結成分を数えます。"}];
  const UNDIRECTED_EDGES = edgesField("0〜12 本。自己ループ・多重辺も置けます。");

  const G_CC = "連結成分・二部グラフ・一筆書き", G_DIR = "強連結成分と有向グラフ", G_LOW = "橋・関節点・ブロック", G_DEC = "分解と特別なグラフ";
  const CORE_MODES = [
    core("components", G_CC, {
      name: "connected_components", title: "連結成分（connected_components）", keywords: "connected components 連結成分 component groups same 無向 スタック",
      fields: [nField(8), UNDIRECTED_EDGES], stageNote: "スタックの末尾を取り出して groups に足し、まだ番号のない隣接先に番号を付けて積む",
      resultLabels: {size: "size()", component: "component", groups: "groups"},
      examples: [
        {name: "C++ の使用例", input: u(5, [[0, 1], [1, 2], [3, 4]])},
        {name: "孤立点・自己ループ・多重辺", input: u(7, [[0, 3], [3, 5], [5, 0], [1, 1], [2, 4], [2, 4], [4, 6]])},
      ],
      points: ["番号の小さい未訪問の頂点を根にして、スタックで届く範囲に同じ成分番号を付けます。次の根は別の成分です。孤立点も 1 つの成分になります。",
        "積むときに component を付けるので、同じ頂点を 2 回積みません。groups[c] には、スタックから取り出した順に頂点が入ります（番号順とは限りません）。",
        "component[v] は groups の添字で、same(u, v) は component の比較、size() は成分の数です。無向グラフ専用（有向グラフは assert で止まります）。",
        "時間 O(V + E)。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("bipartite", G_CC, {
      name: "bipartite", title: "二部グラフ判定（bipartite_coloring）", keywords: "bipartite 二部グラフ 2 彩色 coloring 奇閉路 nullopt bfs",
      fields: [nField(8), UNDIRECTED_EDGES], stageNote: "キューの先頭の頂点から、隣接先を反対の色に塗る。同じ色の両端があれば失敗",
      resultLabels: {color: "戻り値"},
      examples: [
        {name: "C++ の使用例（0−2 を足す前）", input: u(5, [[0, 1], [1, 2], [3, 4]])},
        {name: "C++ の使用例（0−2 を足した後）", input: u(5, [[0, 1], [1, 2], [3, 4], [0, 2]])},
        {name: "偶閉路と孤立点（二部グラフ）", input: u(7, [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5]])},
        {name: "自己ループは失敗", input: u(3, [[0, 1], [1, 2], [2, 2]])},
      ],
      points: ["各連結成分の番号の小さい頂点を色 0 にし、キュー（BFS）で隣接先を反対の色 color[v] XOR 1 に塗ります。",
        "辺の両端が同じ色になったら、奇数の長さの閉路があるので二部グラフではありません。その場で nullopt を返します。自己ループも両端が同じ頂点なので失敗です。",
        "非連結でも全部の成分を調べ、孤立点を含む全頂点に 0 か 1 を返します。無向グラフ専用。",
        "時間 O(V + E)。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("scc", G_DIR, {
      name: "scc", title: "強連結成分（Kosaraju 法）", keywords: "scc strongly connected components 強連結成分 kosaraju 逆グラフ finish トポロジカル",
      fields: [nField(8), edgesField("0〜12 本。自己ループ・多重辺も置けます。", "有向辺：u v（1 行に 1 本。辺番号は上から 0, 1, …）")],
      stageNote: "1 回目の DFS で帰りがけ順を記録し、その逆順に逆グラフを探索して成分を取り出す",
      resultLabels: {size: "size()", component: "component", groups: "groups"},
      examples: [
        {name: "C++ の使用例", input: u(5, [[0, 1], [1, 0], [1, 2], [2, 3], [3, 2], [3, 4]])},
        {name: "閉路・自己ループ・孤立点", input: u(7, [[0, 1], [1, 2], [2, 0], [2, 3], [0, 3], [3, 4], [4, 3], [4, 5], [6, 6]])},
      ],
      points: ["1 回目は元のグラフで DFS し、辺を見終えた頂点を finish（帰りがけ順）に足します。再帰を使わず、頂点と次に見る辺の位置をスタックに積みます。",
        "finish の逆順に、まだ成分のない頂点を根として逆グラフ（辺を逆向きにしたグラフ）を探索します。届いた頂点が 1 つの強連結成分です。",
        "成分番号は縮約 DAG のトポロジカル順になります（番号の小さい成分から大きい成分へしか辺がない）。groups の中は頂点の番号順です。",
        "時間 O(V + E)。重みは使いません。"],
      omissions: ["逆グラフは描かず、元の向きの図で「逆向きにたどった辺」を太線にしています。", "頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("condensation", G_DIR, {
      name: "condensation", title: "SCC の縮約（condensation_graph）", keywords: "condensation 縮約 dag scc original_edge deduplicate 強連結成分",
      fields: [nField(8), edgesField("0〜12 本。自己ループ・多重辺も置けます。", "有向辺：u v（1 行に 1 本。辺番号は上から 0, 1, …）"),
        {key: "deduplicate", label: "同じ成分の組の辺（deduplicate）", type: "choice", options: [["merge", "1 本にまとめる（true、既定）"], ["keep", "まとめない（false）"]]}],
      stageNote: "成分の番号順に、その成分の頂点から出る辺を見て、成分の間の辺を DAG に足す",
      resultLabels: {size: "dag.size()", component: "scc.component", dag: "dag の辺", original_edge: "original_edge"},
      examples: [
        {name: "C++ の使用例（まとめる）", input: u(3, [[0, 1], [1, 0], [0, 2], [1, 2]], {deduplicate: "merge"})},
        {name: "C++ の使用例（まとめない）", input: u(3, [[0, 1], [1, 0], [0, 2], [1, 2]], {deduplicate: "keep"})},
        {name: "成分の間に何本も辺がある", input: u(7, [[0, 1], [1, 2], [2, 0], [2, 3], [0, 3], [3, 4], [4, 3], [4, 5], [6, 6]], {deduplicate: "merge"})},
      ],
      points: ["strongly_connected_components の成分を 1 頂点にまとめた DAG を作ります。成分の中の辺は捨てます。",
        "deduplicate = true（既定）なら、同じ成分の組の辺は最初に見つけた 1 本だけ足します。original_edge[i] はその元の辺番号で、最小の番号とは限りません。",
        "成分番号がトポロジカル順なので、DAG の辺はいつも番号の小さい成分から大きい成分へ向きます。DAG 上の DP をそのまま番号順に回せます。",
        "時間 O(V + E)。"],
      omissions: ["SCC を求める手順は SCC の図解と同じものを先に見せています。", "頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("lowlink", G_LOW, {
      name: "low_link", title: "Lowlink（ord・low）", keywords: "lowlink low link ord low 橋 関節点 dfs 戻り辺 subtree_size",
      fields: [nField(8), UNDIRECTED_EDGES, ...removeFields],
      stageNote: "DFS で ord を付け、子から戻るときに low を親へ伝える。親への辺は辺番号で除く",
      resultLabels: {ord: "ord", low: "low", bridge_edges: "bridge_edges", articulation: "articulation"},
      examples: [
        {name: "C++ の使用例", input: u(5, [[0, 1], [1, 2], [2, 0], [1, 3], [3, 4], [3, 4]], {check: "none", check_id: 0})},
        {name: "辺 #3 を除いて確かめる", input: u(6, [[0, 1], [1, 2], [2, 0], [1, 3], [3, 4], [3, 4], [3, 5]], {check: "edge", check_id: 3})},
        {name: "非連結・自己ループ", input: u(7, [[0, 1], [1, 2], [2, 2], [3, 4], [4, 5], [5, 3], [5, 6]], {check: "vertex", check_id: 5})},
      ],
      points: ["ord[v] は DFS で見つけた順、low[v] は v の部分木から木の辺を下り、戻り辺を高々 1 本使って届く最小の ord です。子から戻るときに low[親] = min(low[親], low[子]) とします。",
        "親へ戻る辺は、親の頂点ではなく辺番号（parent_edge）で除きます。だから平行な 2 本の辺は戻り辺として数え、橋になりません。",
        "木の辺 (p, v) は ord[p] < low[v] のとき橋です。根以外の p は、ある子 v で ord[p] ≤ low[v] なら関節点、DFS の根は子が 2 つ以上なら関節点です。",
        "再帰を使わず O(V + E)。非連結・自己ループ・多重辺に対応します。"],
      omissions: ["「仮に除いて確かめる」は図解だけの確認で、C++ の low_link は除いたグラフを作りません。", "頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("bridges", G_LOW, {
      name: "bridges", title: "橋（bridges）", keywords: "bridges 橋 lowlink ord low 多重辺 辺番号",
      fields: [nField(8), UNDIRECTED_EDGES, ...removeFields],
      stageNote: "子から戻るときに ord[親] < low[子] なら、その木の辺は橋",
      resultLabels: {bridges: "戻り値（辺番号の昇順）"},
      examples: [
        {name: "C++ の使用例（平行な 2 本は橋でない）", input: u(3, [[0, 1], [0, 1], [1, 2]], {check: "edge", check_id: 2})},
        {name: "閉路の辺は橋でない", input: u(6, [[0, 1], [1, 2], [2, 0], [1, 3], [3, 4], [3, 4], [3, 5]], {check: "edge", check_id: 0})},
      ],
      points: ["木の辺 (p, v) で、v の部分木から p 以上の高さへ戻れない（ord[p] < low[v]）とき、その辺を除くと v の部分木が切り離されます。これが橋です。",
        "等号を含めません。ord[p] = low[v] なら p へ戻る別の道があるので、橋ではありません。",
        "親への辺を辺番号で除くので、平行な 2 本の辺はどちらも橋になりません。自己ループも橋ではありません。",
        "戻り値は辺番号の昇順。low_link(g).bridge_edges と同じで、時間 O(V + E)。"],
      omissions: ["「仮に除いて確かめる」は図解だけの確認です。", "頂点は 8 個、辺は 12 本までにしています。"],
    }),
    core("articulation", G_LOW, {
      name: "articulation_points", title: "関節点（articulation_points）", keywords: "articulation points 関節点 cut vertex lowlink 根 子",
      fields: [nField(8), UNDIRECTED_EDGES, ...removeFields],
      stageNote: "根以外は ord[p] ≤ low[子] の子があれば関節点。根は DFS 木の子が 2 つ以上なら関節点",
      resultLabels: {articulation_points: "戻り値（頂点の昇順）"},
      examples: [
        {name: "C++ の使用例（星）", input: u(4, [[0, 1], [0, 2], [0, 3]], {check: "vertex", check_id: 0})},
        {name: "閉路に付いた枝", input: u(6, [[0, 1], [1, 2], [2, 0], [1, 3], [3, 4], [3, 4], [3, 5]], {check: "vertex", check_id: 3})},
        {name: "根の子が 1 つなら関節点でない", input: u(4, [[0, 1], [1, 2], [2, 3], [3, 1]], {check: "vertex", check_id: 0})},
      ],
      points: ["根以外の頂点 p は、ある子 v の部分木から p より上へ戻れない（ord[p] ≤ low[v]）とき関節点です。p を除くと、その部分木が切り離されます。",
        "DFS の根は上がないので、DFS 木の子が 2 つ以上のときだけ関節点です。次数が 2 以上でも、子が 1 つなら関節点ではありません。",
        "孤立点を除くと成分の数は減りますが、関節点ではありません（定義は「成分の数が増える頂点」）。",
        "戻り値は頂点の昇順。low_link(g).articulation と同じで、時間 O(V + E)。"],
      omissions: ["「仮に除いて確かめる」は図解だけの確認です。", "頂点は 8 個、辺は 12 本までにしています。"],
    }),
  ];

  // ---- 旧ページから移した図解（variants_model.js）----------------------------------------
  function variant(id, menuGroup, def) {
    return {legend: GRAPH_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name || id), source: def.source || code(def.name || id),
      run: input => VM.run(id, input), draw: drawPanels};
  }
  const SIMPLE = "単純グラフ（自己ループ・多重辺なし）";
  const VARIANT_MODES = !VM ? [] : [
    variant("eulerian_trail", G_CC, {
      title: "Euler 路（Hierholzer 法）", keywords: "eulerian trail euler 一筆書き hierholzer 閉路 次数 start",
      fields: [nField(8), kindField, edgesField("0〜12 本。自己ループ・多重辺も置けます。"),
        vertexField("start", "始点 start（−1 で自動）", "−1 か 0 以上 n 未満。")],
      stageNote: "スタックの一番上の頂点から未使用の辺を進む。進めなければ外して記録し、最後に反転する",
      resultLabels: {vertices: "vertices", edge_ids: "edge_ids", trail: "戻り値"},
      examples: [
        {name: "C++ の使用例（有向）", input: {n: 3, directed: "directed", edges: [[0, 1], [1, 0], [0, 2]], start: -1}},
        {name: "閉路を後からつなぐ（無向・自己ループ）", input: {n: 5, directed: "undirected", edges: [[0, 1], [1, 2], [2, 0], [2, 3], [3, 4], [4, 2], [1, 1]], start: -1}},
        {name: "奇数次でない始点は nullopt", input: {n: 4, directed: "undirected", edges: [[0, 1], [1, 2], [2, 3]], start: 2}},
      ],
      points: ["まず次数を調べます。有向なら出次数 − 入次数が ±1 の頂点がちょうど 1 組か 0 組、無向なら奇数次の頂点が 0 個か 2 個でなければ nullopt です。",
        "start = −1 なら、有向は出次数が 1 多い頂点、無向は奇数次の小さい方、どちらもなければ辺のある最小の頂点から始めます。指定した始点が条件に合わなければ nullopt です。",
        "Hierholzer 法：スタックの一番上の頂点から未使用の辺を 1 本進み、進めなくなった頂点をスタックから外して記録します。途中で残った閉路は、スタックの下の頂点から後で回るので、記録を反転すると全部の辺を 1 本につないだ路になります。",
        "使えた辺が全部でなければ（辺が非連結）nullopt。cursor で使用済みの辺を飛ばすので O(V + E)。頂点数 0 なら空の路です。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    variant("two_sat", G_DIR, {
      title: "2-SAT（含意グラフと SCC）", keywords: "2-sat two sat 2sat 充足可能性 含意グラフ scc 節 force imply",
      fields: [{key: "n", label: "変数の個数 n", type: "number", hint: "1〜4。"}],
      ops: {add_clause: {label: "節 (x_i = f) ∨ (x_j = g) add_clause(i, f, j, g)", args: [["i", "i"], ["f", "f（0 / 1）"], ["j", "j"], ["g", "g（0 / 1）"]]},
        force: {label: "値を決める force(i, value)", args: [["i", "i"], ["value", "value（0 / 1）"]]},
        imply: {label: "含意 (x_i = f) ⇒ (x_j = g) imply(i, f, j, g)", args: [["i", "i"], ["f", "f（0 / 1）"], ["j", "j"], ["g", "g（0 / 1）"]]},
        solve: {label: "解く solve()", args: []}},
      addHint: "操作は 8 個までです。true は 1、false は 0 で書きます。",
      stageNote: "節ごとに含意の辺を 2 本張り、solve で SCC を求めて各変数の 2 頂点の成分番号を比べる",
      resultLabels: {variables: "size()", clauses: "節の数", answer: "最後の solve()"},
      examples: [
        {name: "C++ の使用例", input: {n: 2, ops: [["force", 0, 1], ["imply", 0, 1, 1, 1], ["solve"]]}},
        {name: "充足できない（nullopt）", input: {n: 2, ops: [["add_clause", 0, 1, 1, 1], ["add_clause", 0, 0, 1, 1], ["add_clause", 0, 1, 1, 0], ["add_clause", 0, 0, 1, 0], ["solve"]]}},
        {name: "節を足して解き直す", input: {n: 3, ops: [["add_clause", 0, 1, 1, 1], ["imply", 1, 1, 2, 0], ["solve"], ["force", 2, 1], ["solve"]]}},
      ],
      points: ["変数 x_i ごとに「x_i = false」（頂点 2i）と「x_i = true」（頂点 2i + 1）の 2 頂点を置きます。節 (x_i = f) ∨ (x_j = g) は「片方が偽ならもう片方は真」なので、2 本の辺 ¬a → b と ¬b → a を張ります。",
        "force(i, v) は同じ節を 2 つ並べた (x_i = v) ∨ (x_i = v)、imply(i, f, j, g) は (x_i ≠ f) ∨ (x_j = g) です。",
        "solve は毎回 SCC を求め直します。x_i の 2 頂点が同じ成分なら矛盾なので nullopt。そうでなければ、成分番号（トポロジカル順）が大きい方、つまり下流の方を真にします：x_i = comp[2i] < comp[2i + 1]。",
        "節を足して何度でも solve できます。割り当ては 1 つの解で、一意とは限りません。構築 O(n)、節 O(1)、solve O(n + 節の数)。"],
      omissions: ["SCC の手順は 1 つにまとめています（手順は SCC の図解を見てください）。", "変数は 4 個、操作は 8 個までにしています。"],
    }),
    variant("incremental_scc", G_DIR, {
      title: "Incremental SCC（辺を足しながら SCC を保つ）", keywords: "incremental scc 強連結成分 辺追加 縮約 dag 併合 オンライン",
      fields: [nField(8, 1)],
      ops: {add_edge: {label: "辺を足す add_edge(from, to)", args: [["from", "from"], ["to", "to"]]},
        component_count: {label: "成分の数 component_count()", args: []},
        same: {label: "同じ成分か same(a, b)", args: [["a", "a"], ["b", "b"]]},
        components: {label: "成分の一覧 components()", args: []}},
      addHint: "操作は 10 個までです。",
      stageNote: "足した辺が縮約 DAG に閉路を作るなら、前向きと後ろ向きに届く代表の共通部分を 1 つにまとめる",
      resultLabels: {component: "component_（代表）", component_count: "component_count()"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, ops: [["add_edge", 0, 1], ["add_edge", 1, 2], ["add_edge", 2, 0], ["component_count"], ["same", 0, 2]]}},
        {name: "2 つの閉路が後でつながる", input: {n: 6, ops: [["add_edge", 0, 1], ["add_edge", 1, 0], ["add_edge", 2, 3], ["add_edge", 3, 4], ["add_edge", 1, 2], ["components"], ["add_edge", 4, 2], ["add_edge", 4, 0], ["component_count"], ["components"]]}},
      ],
      points: ["各成分を代表の頂点で表し、代表どうしの辺（縮約 DAG）を std::set で持ちます。",
        "辺 from → to を足すとき、両端の代表 a・b が同じなら何もしません。b から縮約 DAG を前向きにたどって a に届かなければ閉路はできないので、辺 a → b を足すだけです（false）。",
        "届くなら、b から前向きに届く代表と a から後ろ向きに届く代表の共通部分が新しい閉路に乗るので、全部を代表 a にまとめ、縮約 DAG を全部の辺から作り直します（true）。",
        "components() は縮約 DAG を Kahn 法で並べ、SCC と同じくトポロジカル順に成分の番号を付けます。辺の追加は最悪 O(V + (V + E) log V)、same・component_count は O(1)。"],
      omissions: ["頂点は 8 個、操作は 10 個までにしています。"],
    }),
    variant("dag_reachability", G_DIR, {
      title: "DAG の到達可能性（bit 並列）", keywords: "dag reachability 到達可能性 bitset bit 並列 トポロジカル 推移閉包",
      fields: [nField(8), edgesField("0〜12 本。閉路があると C++ は例外を投げます。", "有向辺：u v（1 行に 1 本）"),
        {key: "queries", label: "問い合わせ：u v（u から v へ届くか。1 行に 1 個）", type: "rows", hint: "0〜8 個。"}],
      stageNote: "逆トポロジカル順に、出る辺の先の bit 行を OR する",
      resultLabels: {matrix: "reachable の行列（行 u）", reachable: "dag_reachability の戻り値", result: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1], [1, 2]], queries: [[0, 2], [2, 0]]}},
        {name: "合流する DAG", input: {n: 6, edges: [[0, 1], [0, 2], [1, 3], [2, 3], [3, 4], [5, 4]], queries: [[0, 4], [5, 3], [2, 2], [1, 2]]}},
        {name: "閉路があると例外", input: {n: 3, edges: [[0, 1], [1, 2], [2, 1]], queries: [[0, 2]]}},
      ],
      points: ["Kahn 法でトポロジカル順を求めます（閉路があれば invalid_argument）。",
        "DAGReachability は逆トポロジカル順に、自分の bit を立てた行へ出る辺の先の行を OR します。64 bit ずつまとめて OR するので、構築は O((V + E) V / 64) 時間・V² bit の領域です。reachable(u, v) は行 u の bit v を読むだけで、u から u へは常に true です。",
        "dag_reachability(g, queries) は行列を作らず、問い合わせ 64 個ずつに bit を割り当てて、トポロジカル順に bit を辺の先へ流します。領域は O(V + E + Q) で、V が大きいときに使います。",
        "どちらも同じ答えになります。"],
      omissions: ["問い合わせは 8 個まで（C++ は 64 個ずつまとめて処理します）。頂点は 8 個、辺は 12 本までにしています。"],
    }),
    variant("dominator_tree", G_DIR, {
      title: "支配木（Lengauer–Tarjan）", keywords: "dominator tree 支配木 lengauer tarjan idom semi 半支配点 eval link",
      fields: [nField(8), edgesField("0〜12 本。", "有向辺：u v（1 行に 1 本）"), vertexField("root", "根 root", "0 以上 n 未満。")],
      stageNote: "DFS の番号の大きい順に半支配点 semi を求め、bucket で idom を仮に決めてから、小さい順に確定する",
      resultLabels: {idom: "idom", tin: "tin", tout: "tout"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1], [1, 2], [0, 2]], root: 0}},
        {name: "合流と、根から届かない頂点", input: {n: 7, edges: [[0, 1], [0, 2], [1, 3], [2, 3], [3, 4], [4, 1], [5, 6], [3, 0]], root: 0}},
        {name: "ループの中へ 2 か所から入る", input: {n: 6, edges: [[0, 1], [1, 2], [2, 3], [3, 1], [0, 4], [4, 3], [3, 5]], root: 0}},
      ],
      points: ["u が v を支配する ⇔ 根から v へのどの道も u を通る。idom[v] は v を支配する頂点のうち v に一番近いもので、idom を親にすると支配木になります。",
        "根から DFS して番号を付け、番号の大きい順に半支配点 semi[w]（w より番号の大きい頂点だけを通って w へ来られる頂点の最小の番号）を求めます。eval は link した森で経路圧縮しながら semi の最小の頂点を返します。",
        "親 p の bucket に入った頂点 v（semi[v] = p）は、u = eval(v) として semi[u] < semi[v] なら idom[v] を仮に u にして後で直し、そうでなければ idom[v] = p で確定です。最後に番号の小さい順に idom[w] = idom[idom[w]] と直します。",
        "支配木を DFS して tin・tout を付け、dominates(u, v) を O(1) で答えます。根から届かない頂点は idom = −1。時間 O((V + E) log V)。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    variant("block_cut_tree", G_LOW, {
      title: "Block-Cut Tree（2 重頂点連結成分）", keywords: "block cut tree ブロックカット木 biconnected 二重頂点連結 関節点 edge stack",
      name: "block_cut_tree", source: "../../graph_connectivity/biconnected_components.hpp",
      fields: [nField(8), UNDIRECTED_EDGES], stageNote: "Lowlink の DFS 木をたどり直して辺を積み、low[子] ≥ ord[親] で親の辺までを 1 つのブロックとして取り出す",
      resultLabels: {blocks: "blocks", forest_size: "forest.size()", forest_edge_count: "forest.edge_count()"},
      examples: [
        {name: "C++ の使用例", input: u(4, [[0, 1], [1, 2], [2, 0], [1, 3]])},
        {name: "関節点が 2 つ・自己ループ・孤立点", input: u(8, [[0, 1], [1, 2], [2, 0], [2, 3], [3, 4], [4, 5], [5, 3], [5, 5], [3, 6]])},
        {name: "平行な 2 本は 1 つのブロック", input: u(3, [[0, 1], [0, 1], [1, 2]])},
      ],
      points: ["2 重頂点連結成分（ブロック）は、どの 1 頂点を除いても連結のままの極大な部分です。橋は 2 頂点のブロック、孤立点は 1 頂点のブロックです。",
        "low_link の DFS 木をもう一度たどり、木の辺と祖先への戻り辺を edge_stack に積みます。子 v から親 p へ戻るとき low[v] ≥ ord[p] なら、辺 (p, v) までを取り出した辺の端点が 1 つのブロックです。",
        "自己ループは頂点の連結性に関係しないので無視します。block_cut_forest は元の頂点 0〜n − 1 とブロック n + i を節点にし、各ブロックとその頂点を結ぶ森です。関節点だけが 2 つ以上のブロックにつながります。",
        "時間 O(V + E)。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    variant("three_edge_connected_components", G_LOW, {
      title: "3 重辺連結成分（path absorption）", keywords: "three edge connected components 3 重辺連結 3-edge path absorption 吸収",
      fields: [nField(8), UNDIRECTED_EDGES], stageNote: "橋を除いて DFS し、各頂点の path（まだ決まらない頂点の列）を戻り辺と low で吸収する",
      resultLabels: {groups: "groups", component: "component"},
      examples: [
        {name: "C++ の使用例（平行な 3 本）", input: u(2, [[0, 1], [0, 1], [0, 1]])},
        {name: "3 本でつながる組と 2 本でつながる組", input: u(6, [[0, 1], [0, 1], [1, 2], [2, 0], [0, 2], [2, 3], [3, 4], [4, 5], [5, 3], [3, 5], [4, 3]])},
        {name: "閉路だけ（どの 2 頂点も 2 本で切れる）", input: u(4, [[0, 1], [1, 2], [2, 3], [3, 0]])},
      ],
      points: ["2 頂点 u・v が 3 重辺連結 ⇔ どの 2 本の辺を除いても u と v は連結。この同値類（成分）を求めます。",
        "橋は先に除きます。DFS しながら各頂点に path（同じ成分か決まっていない頂点の列）を持たせ、low が下がったときや子孫からの戻り辺を見たときに、path の頂点をまとめて吸収（DSU で併合）します。",
        "子 v から戻るとき、v の次数（吸収した分を含む）が 2 なら、v は 2 本の辺で切り離せるので path から外します。",
        "結果は DSU の groups()（最小の頂点の順、成分の中は頂点の順）。多重辺・自己ループ可。時間 O((V + E) α(V))。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    variant("cactus_decomposition", G_LOW, {
      title: "サボテン分解（cactus_decomposition）", keywords: "cactus サボテン 閉路 ブロック 分解 block cut forest 自己ループ",
      fields: [nField(8), UNDIRECTED_EDGES], stageNote: "Block-Cut Tree と同じくブロックを取り出し、辺の数と頂点の数が等しく次数がすべて 2 なら閉路とする",
      resultLabels: {is_cactus: "is_cactus", blocks: "blocks.size()", cycles: "閉路の cycle", forest_size: "block_cut_forest.size()"},
      examples: [
        {name: "C++ の使用例", input: u(4, [[0, 1], [1, 2], [2, 0], [2, 3]])},
        {name: "閉路・自己ループ・平行な 2 本", input: u(8, [[0, 1], [1, 2], [2, 0], [2, 3], [3, 4], [4, 5], [5, 3], [5, 6], [6, 6], [6, 7], [7, 6]])},
        {name: "閉路を 2 つ含むブロック（サボテンでない）", input: u(4, [[0, 1], [1, 2], [2, 0], [0, 3], [3, 1]])},
      ],
      points: ["サボテン：どの辺も高々 1 つの閉路に属するグラフ。言い換えると、2 辺以上のブロックがすべて閉路です。",
        "自己ループは先に長さ 1 の閉路のブロックにし、残りは Block-Cut Tree と同じ edge_stack の DFS でブロックに分けます。平行な 2 本は長さ 2 の閉路です。",
        "辺の数 = 頂点の数で、どの頂点もブロックの辺 2 本に接していれば閉路です。cycle は最小の頂点から回り、最初の頂点で閉じます。閉路でない 2 辺以上のブロックがあれば is_cactus = false（それでもブロックの一覧は返します）。",
        "どのブロックにも入らなかった頂点は単独のブロックにします。時間 O(V + E)。"],
      omissions: ["頂点は 8 個、辺は 12 本までにしています。"],
    }),
    variant("unicyclic_decomposition", G_LOW, {
      title: "単閉路グラフの分解（unicyclic_decomposition）", keywords: "unicyclic 単閉路 なもり グラフ 閉路 木 分解 functional",
      fields: [nField(8), edgesField("0〜8 本。分解できるのは辺の数が頂点の数と同じときだけです。自己ループ・多重辺も置けます。")],
      stageNote: "cactus_decomposition でただ 1 つの閉路を見つけ、閉路の各頂点から閉路の辺を使わずに BFS する",
      resultLabels: {cycle: "cycle", cycle_edge_ids: "cycle_edge_ids", root: "root", parent: "parent", depth: "depth", trees: "trees", result: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: u(5, [[0, 1], [1, 2], [2, 0], [1, 3], [3, 4]])},
        {name: "自己ループが閉路", input: u(5, [[0, 1], [1, 1], [1, 2], [2, 3], [2, 4]])},
        {name: "閉路が 2 つ（nullopt）", input: u(4, [[0, 1], [1, 0], [2, 3], [3, 2]])},
      ],
      points: ["連結で辺の数が頂点の数と同じ無向グラフは、閉路をちょうど 1 つ持ちます（なもりグラフ）。閉路の各頂点に木がぶら下がった形です。",
        "n = 0 や辺の数 ≠ 頂点の数なら nullopt。cactus_decomposition の結果がサボテンで、閉路のブロックがちょうど 1 つのときだけ続けます。自己ループは長さ 1、平行な 2 本は長さ 2 の閉路です。",
        "閉路の順に各頂点を根として、閉路の辺を使わずに BFS し、root・parent・parent_edge・depth を決めます。trees は閉路の順で、各木は根から BFS の順です。",
        "根の決まらない頂点が残れば（非連結）nullopt。時間 O(V + E)。"],
      omissions: ["cactus_decomposition の手順は 1 つにまとめています（手順はサボテン分解の図解を見てください）。", "頂点は 8 個までにしています。"],
    }),
    variant("st_numbering", G_DEC, {
      title: "st-numbering（双極向き付け）", keywords: "st numbering st 番号付け bipolar orientation 双極 向き付け lowpoint",
      fields: [nField(8, 2), edgesField("0〜12 本。自己ループは置けません（多重辺は置けます）。"), vertexField("s", "s", "0 以上 n 未満。"), vertexField("t", "t", "0 以上 n 未満で s と違う頂点。")],
      stageNote: "仮想の辺 s−t を加えて DFS し、pre の順に各頂点を DFS 木の親の左か右へ差し込む",
      resultLabels: {order: "order", rank: "rank", oriented_edges: "oriented_edges", result: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: u(4, [[0, 1], [1, 2], [2, 3], [3, 0]], {s: 0, t: 2})},
        {name: "弦のある 6 角形", input: u(6, [[0, 1], [1, 2], [2, 3], [3, 4], [4, 5], [5, 0], [1, 4]], {s: 0, t: 3})},
        {name: "s−t を足しても関節点が残る（nullopt）", input: u(5, [[0, 1], [1, 2], [2, 0], [2, 3], [3, 4], [4, 2]], {s: 0, t: 1})},
        {name: "s−t を足すと 2 重連結になる", input: u(5, [[0, 1], [1, 2], [2, 0], [2, 3], [3, 4], [4, 2]], {s: 0, t: 3})},
      ],
      points: ["st-numbering は頂点の並べ方で、s が先頭、t が末尾、ほかのどの頂点も前と後ろの両方に隣接点を持つものです。辺を前から後ろへ向けると、s から t への道で全頂点を通れる向き付け（双極向き付け）になります。",
        "仮想の辺 s−t を足したグラフが 2 重頂点連結のとき、そのときに限り存在します。仮想の辺を隣接リストの先頭に置くので、DFS は s → t で始まります。",
        "pre の順に、各頂点 v を DFS 木の親 p の左か右へ差し込みます。low[v] の頂点の before が true なら左、false なら右で、差し込んだ後は before[p] を反対にします。",
        "最後に先頭・末尾と、各頂点の前後の隣接点を確かめ、だめなら nullopt。辺は rank の小さい方から大きい方へ向けます。時間 O(V + E)。"],
      omissions: ["順序のリスト（std::list）は配列で示しています。", "頂点は 8 個、辺は 12 本までにしています。"],
    }),
    variant("spqr_tree", G_DEC, {
      title: "SPQR Tree（分離対の全探索版）", keywords: "spqr tree spqr 木 分離対 3 連結 s p r q 仮想辺 2 重連結",
      fields: [nField(6, 2), edgesField("0〜9 本。自己ループは置けません（多重辺は置けます）。")],
      stageNote: "辺の集まりを取り出し、Q・P・S でなければ分離対を探して仮想辺を足しながら分ける",
      resultLabels: {nodes: "nodes.size()", tree_edges: "tree.edge_count()", kinds: "ノードの種類", result: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: u(3, [[0, 1], [1, 2], [2, 0], [0, 1]])},
        {name: "K4 と閉路が分離対 {0, 3} でつながる", input: u(6, [[0, 1], [1, 2], [2, 3], [3, 0], [0, 2], [1, 3], [3, 4], [4, 5], [5, 0]])},
        {name: "K4（R ノード 1 つ）", input: u(4, [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]])},
      ],
      points: ["2 重頂点連結なグラフを、分離対（除くと非連結になる 2 頂点）で分けて木にしたものです。S は閉路、P は 2 頂点を結ぶ辺の束、R は 3 連結な部分、Q は辺 1 本です。",
        "辺の集まりを 1 つ取り出し、辺 1 本なら Q、頂点 2 つなら P、全頂点の次数が 2 なら S にします。そうでなければ頂点の組 u < v を順に試し、u・v を除くと 2 つ以上に分かれれば、両側に仮想辺 u−v を足して分けます（3 つ以上なら P ノードを挟む）。どの組でも分かれなければ R です。",
        "最後に、仮想辺でつながる S どうし・P どうしを 1 つにまとめ、残った仮想辺の対（twin）を木の辺にします。",
        "n < 2・辺なし・非連結・関節点ありは nullopt、自己ループは invalid_argument。線形時間の Hopcroft–Tarjan 法ではなく、最悪 O(m n² (n + m)) の小さい入力向けの実装です。"],
      omissions: ["頂点は 6 個、辺は 9 本までにしています。", "分離対を探す各組の試行は手順に出さず、見つかった組だけを示します。"],
    }),
    variant("chordal_graph", G_DEC, {
      title: "弦グラフ（MCS と完全消去順序）", keywords: "chordal graph 弦グラフ mcs 最大濃度探索 完全消去順序 peo 彩色 最大クリーク",
      fields: [nField(8), edgesField(`0〜16 本。${SIMPLE}。`)],
      stageNote: "weight が最大の頂点を並べ、反転した順で各頂点の後ろの隣接点がクリークか確かめる",
      resultLabels: {is_chordal: "is_chordal", perfect_elimination_order: "perfect_elimination_order", maximum_clique: "maximum_clique", color: "color", chromatic_number: "chromatic_number", violation: "violation"},
      examples: [
        {name: "C++ の使用例（三角形）", input: u(3, [[0, 1], [1, 2], [0, 2]])},
        {name: "三角形を貼り合わせた弦グラフ", input: u(6, [[0, 1], [1, 2], [2, 0], [2, 3], [3, 4], [4, 5], [5, 3], [1, 3]])},
        {name: "四角形（弦グラフでない）", input: u(4, [[0, 1], [1, 2], [2, 3], [3, 0]])},
      ],
      points: ["弦グラフ：長さ 4 以上のどの閉路にも弦がある（誘導閉路が三角形だけ）グラフ。完全消去順序（各頂点の後ろの隣接点がクリーク）を持つことと同値です。",
        "MCS：すでに並べた頂点との隣接数 weight が最大の頂点を次に並べます（同じなら番号の小さい方）。優先度付きキューに (weight, −v) を入れ、古い組は取り出したときに捨てます。並べた順の反転が、弦グラフなら完全消去順序です。",
        "各頂点 v の後ろの隣接点のうち一番近い p と、ほかの後ろの隣接点が隣接しているかを確かめれば十分です。違えば violation = {v, p, u} を返して終わります（color は空）。",
        "弦グラフなら、完全消去順序の逆順に貪欲に塗ると最小の色数になり、それは最大クリークの大きさです。単純グラフ専用。時間 O((V + E) log(V + E))。"],
      omissions: ["頂点は 8 個、辺は 16 本までにしています。"],
    }),
    variant("tree_decomposition_width_2", G_DEC, {
      title: "木幅 2 以下の木分解", keywords: "tree decomposition width 2 木幅 2 直並列 series parallel 消去 bag",
      fields: [nField(8), edgesField(`0〜14 本。${SIMPLE}。`)],
      stageNote: "次数 2 以下の頂点を消し、次数 2 なら隣接点の 2 つを結ぶ。全部消せれば木幅 2 以下",
      resultLabels: {elimination_order: "elimination_order", bags: "bags", forest: "forest の辺", result: "戻り値"},
      examples: [
        {name: "C++ の使用例（四角形）", input: u(4, [[0, 1], [1, 2], [2, 3], [3, 0]])},
        {name: "直並列グラフ", input: u(7, [[0, 1], [1, 2], [2, 3], [0, 4], [4, 3], [0, 5], [5, 6], [6, 3], [0, 2]])},
        {name: "K4（木幅 3。nullopt）", input: u(4, [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]])},
      ],
      points: ["木幅 2 以下のグラフ（直並列グラフの部分グラフ）は、次数 2 以下の頂点を消す操作を繰り返して全部消せます。次数 2 の頂点を消すときは、2 つの隣接点を辺で結びます（直列の縮約）。",
        "次数 2 以下の頂点を FIFO のキューで管理し、次数が下がった頂点を入れ直します。取り出したときに消し済みか次数が 3 以上なら飛ばします。",
        "bag v は {v, 消したときの隣接点}（大きさ 3 以下）。bag v の親は、bag の中で v の次に最も早く消す頂点の bag です。非連結なら森になります。",
        "残った頂点の次数がすべて 3 以上なら nullopt（木幅 3 以上）。単純グラフ専用。時間 O((V + E) log V)。"],
      omissions: ["頂点は 8 個、辺は 14 本までにしています。"],
    }),
    variant("tree_decomposition", G_DEC, {
      title: "木分解（厳密な DP・min-fill）", keywords: "tree decomposition 木分解 木幅 treewidth 消去順序 bag min fill dp 厳密",
      fields: [nField(7), edgesField("0〜14 本。自己ループは無視し、多重辺は 1 本と見ます。"),
        {key: "method", label: "方法", type: "choice", options: [["minimum", "minimum_tree_decomposition（厳密・最小）"], ["greedy", "greedy_tree_decomposition（min-fill）"]]}],
      stageNote: "消去順序を決め、その順に「頂点とまだ残る隣接点」の bag を作って bag の中を結ぶ",
      resultLabels: {width: "width", optimal: "optimal", elimination_order: "elimination_order", bags: "bags", forest: "forest の辺"},
      examples: [
        {name: "C++ の使用例（四角形・厳密）", input: u(4, [[0, 1], [1, 2], [2, 3], [3, 0]], {method: "minimum"})},
        {name: "6 頂点（厳密）", input: u(6, [[0, 1], [1, 2], [2, 3], [3, 4], [4, 5], [5, 0], [0, 3], [1, 4]], {method: "minimum"})},
        {name: "同じグラフを min-fill で", input: u(6, [[0, 1], [1, 2], [2, 3], [3, 4], [4, 5], [5, 0], [0, 3], [1, 4]], {method: "greedy"})},
      ],
      points: ["頂点を 1 つずつ消すとき、その頂点とまだ残る隣接点で bag を作り、bag の中を全部結んでから消します。bag の大きさ − 1 の最大が、その消去順序の幅です。木幅は全部の消去順序での最小です。",
        "minimum_tree_decomposition は集合 S ごとの DP：dp[S] は「S を先に消すときの幅」の最小。S に v を足す幅は、v から S の中だけを通って届く S の外の頂点の数です。O(n² 2^n) 時間なので n ≤ 22（超えると length_error）。",
        "greedy_tree_decomposition は、消すと足す辺（fill）が最小、同じなら次数が最小、それも同じなら番号の小さい頂点を消します。幅は木幅以上の値で、optimal = false です。",
        "bag v の親は、bag の中で一番先に消す頂点の bag です。頂点がなければ width = −1。"],
      omissions: ["厳密な DP は 1 つずつの更新でなく、集合の大きさごとの表で示します。", "頂点は 7 個、辺は 14 本までにしています。"],
    }),
    variant("cograph_canonical_form", G_DEC, {
      title: "Cograph の標準形（cotree）", keywords: "cograph コグラフ cotree 標準形 canonical form 同型 p4 補グラフ 結合 和",
      fields: [nField(7), edgesField(`0〜21 本。${SIMPLE}。`), {key: "colors", label: "色（頂点の順に空白で区切る。空なら全部 0）", type: "numbers", hint: "空か、頂点の数だけの −99〜99 の整数。"}],
      stageNote: "頂点の集合をグラフで分け、分かれなければ補グラフで分ける。子の code を辞書順に並べてつなぐ",
      resultLabels: {code: "code", vertex_order: "vertex_order"},
      examples: [
        {name: "C++ の使用例（道 0−1−2）", input: u(3, [[0, 1], [1, 2]], {colors: []})},
        {name: "色付きで結合と和を重ねる", input: u(6, [[0, 1], [0, 2], [0, 3], [1, 2], [4, 5], [0, 4], [0, 5]], {colors: [1, 0, 0, 2, 0, 1]})},
        {name: "P4（cograph でない）", input: u(4, [[0, 1], [1, 2], [2, 3]], {colors: []})},
      ],
      points: ["cograph は、頂点 1 つから「非連結な和」と「結合（両側の全頂点を結ぶ）」を繰り返して作れるグラフです。P4（4 頂点の道）を誘導部分グラフに含まないことと同値です。",
        "頂点の集合をグラフで連結成分に分け、2 つ以上なら U（和）のノード。1 つなら補グラフで分け、2 つ以上なら J（結合）のノード。どちらでも分かれなければ cograph ではないので nullopt です。",
        "葉の code は \"L色;\"、内部のノードは子の code を辞書順に並べて \"U(…)\"・\"J(…)\" とつなげます。頂点の番号によらないので、同型な（色付きなら色も保つ）cograph は同じ code になります。",
        "vertex_order は cotree を子の順に DFS した葉の順で、同じ code のグラフの頂点を対応させられます。頂点がなければ code = \"E\"。時間 O(n³ + n² log n)。"],
      omissions: ["頂点は 7 個までにしています。"],
    }),
  ];

  // メニューの並び（分野の中で、基本から応用へ）
  const ORDER = ["components", "bipartite", "eulerian_trail",
    "scc", "condensation", "two_sat", "incremental_scc", "dag_reachability", "dominator_tree",
    "lowlink", "bridges", "articulation", "block_cut_tree", "three_edge_connected_components", "cactus_decomposition", "unicyclic_decomposition",
    "st_numbering", "spqr_tree", "chordal_graph", "tree_decomposition_width_2", "tree_decomposition", "cograph_canonical_form"];
  const all = [...CORE_MODES, ...VARIANT_MODES], byId = new Map(all.map(m => [m.id, m]));
  const modes = [...ORDER.filter(id => byId.has(id)).map(id => byId.get(id)), ...all.filter(m => !ORDER.includes(m.id))];

  Viewer.start({folder: "graph_connectivity", category: "graph_connectivity", categoryName: "グラフの連結性・分解", groupId: "graphs", groupName: "グラフ・木",
    defaultMode: "scc", modes});
})();
