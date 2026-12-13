/* フロー・マッチング（graph_flow）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * Dinic・最小カット・二部マッチングの 3 件は model.js（GraphFlowModel）の手順を共通の枠に載せ、
 * ほかの図解は variants_model.js（GraphFlowVariants）の計算モデルを使う。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, GraphFlowModel, GraphFlowVariants */
(function () {
  "use strict";
  const F = Figures, M = GraphFlowModel, LEGEND = F.LEGEND;
  const VM = typeof GraphFlowVariants === "object" ? GraphFlowVariants : null;
  const docs = name => `../../docs/graph_flow/${name}.md`, code = name => `../../graph_flow/${name}.hpp`;
  const fail = message => { throw new Error(message); };
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  function integer(x, lo, hi, name) {
    if (!Number.isInteger(x) || x < lo || x > hi) fail(lo > hi ? `${name}を指定できません（範囲が空です）。` : `${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  const nField = (max, min = 0, label = "頂点数 n") => ({key: "n", label, type: "number", hint: `${min}〜${max}。頂点は 0 から n − 1。`});
  const vertexField = (key, label, hint) => ({key, label, type: "number", hint});
  const sideFields = max => [{key: "left", label: "左の頂点数", type: "number", hint: `0〜${max}。左は L0, L1, …`}, {key: "right", label: "右の頂点数", type: "number", hint: `0〜${max}。右は R0, R1, …（左とは別の番号）`}];
  const rowsField = (key, label, hint) => ({key, label, type: "rows", hint});
  const terminals = [vertexField("source", "始点 source", "0 以上 n 未満。"), vertexField("sink", "終点 sink", "0 以上 n 未満。始点とは別の頂点。")];

  // ---- 図の部品 -------------------------------------------------------------------------
  function graphPanel(title, g, {label = (e, id) => `#${id}`, mark = [], dashed = [], sub, classes, labels, active = [], activeEdges = [], columns} = {}) {
    const m = new Set(mark), d = new Set(dashed);
    return {title, graph: {n: g.n, directed: g.directed, labels, columns,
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
        F.graph(target, {n: g.n, edges: g.edges, undirected: !g.directed, circle: !!g.directed && !g.columns, columns: g.columns, labels: g.labels || range(0, g.n).map(String),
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
  const GRAPH_LEGEND = [LEGEND.now, ["edge-now", "いま調べている辺・増加路"], ["edge-mark", "流れている辺・選んだ辺"], ["edge-dashed", "点線の辺（パネルの題で意味を説明）"],
    ["root", "太枠：始点側・被覆など（パネルの題で意味を説明）"], ["changed", "この手順で値が変わった頂点"]];

  // ---- Dinic・最小カット・二部マッチング（model.js）-------------------------------------
  function readCore(mode, input) {
    const rows = input.edges || [];
    if (!Array.isArray(rows) || rows.length > 12) fail("辺は 0〜12 本にしてください。");
    if (mode === "matching") {
      const leftSize = integer(input.left, 0, 6, "左の頂点数 "), rightSize = integer(input.right, 0, 6, "右の頂点数 ");
      const edges = rows.map((row, i) => {
        if (!Array.isArray(row) || row.length !== 2 || row.some(x => !Number.isInteger(x))) fail(`辺の ${i + 1} 行目は「左 右」の 2 個の整数にしてください。`);
        if (row[0] < 0 || row[0] >= leftSize || row[1] < 0 || row[1] >= rightSize) fail(`辺の ${i + 1} 行目：左は 0〜${leftSize - 1}、右は 0〜${rightSize - 1} にしてください（C++ は assert で止まります）。`);
        return row.slice();
      });
      return {leftSize, rightSize, edges};
    }
    const n = integer(input.n, 2, 7, "頂点数 n ");
    const source = integer(input.source, 0, n - 1, "始点 source "), sink = integer(input.sink, 0, n - 1, "終点 sink ");
    if (source === sink) fail("始点と終点は別の頂点にしてください（C++ は assert で止まります）。");
    const edges = rows.map((row, i) => {
      if (!Array.isArray(row) || row.length !== 3 || row.some(x => !Number.isInteger(x))) fail(`辺の ${i + 1} 行目は「u v 容量」の 3 個の整数にしてください。`);
      if (row[0] < 0 || row[0] >= n || row[1] < 0 || row[1] >= n) fail(`辺の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      integer(row[2], 0, 99, `辺の ${i + 1} 行目の容量 `);
      return row.slice();
    });
    const limit = mode === "dinic" && input.limit !== undefined && input.limit !== -1 ? integer(input.limit, 0, 999, "流量の上限 limit ") : null;
    return {n, source, sink, edges, limit};
  }
  const flowLabels = data => range(0, data.n).map(v => (v === data.source ? `${v} (s)` : v === data.sink ? `${v} (t)` : String(v)));
  function corePanels(mode, s, data, columns) {
    if (mode === "matching") {
      const L = data.leftSize, R = data.rightSize, G = {n: L + R, directed: false, edges: data.edges.map(([u, v]) => [u, L + v])};
      const firstOf = (u, v) => data.edges.findIndex(([a, b]) => a === u && b === v);
      const matched = range(0, L).flatMap(u => (s.leftMatch[u] >= 0 ? [firstOf(u, s.leftMatch[u])] : []));
      const path = (s.path || []).map(e => firstOf(e.left, e.right)), removing = (s.path || []).flatMap(e => (e.matched ? [firstOf(e.left, e.right)] : []));
      const top = s.work && s.work.length ? (s.phase === "bfs" ? s.work[s.head] : s.work[s.work.length - 1]) : -1;
      return [graphPanel(s.phase === "path" ? "交互路（強調。点線の組を外し、細い辺を組に加えると 1 組増える）" : "二部グラフ（太線はいまの組。左の下は BFS の層 distance）", G, {
        label: () => "", mark: matched, dashed: s.phase === "path" ? removing : [], activeEdges: path, columns: [range(0, L), range(L, L + R)],
        labels: [...range(0, L).map(u => `L${u}`), ...range(0, R).map(v => `R${v}`)],
        sub: [...range(0, L).map(u => (s.distance[u] < 0 ? "—" : `d${s.distance[u]}`)), ...range(0, R).map(() => "")], active: top >= 0 ? [top] : []}),
      {title: "左頂点（left_match は相手の右頂点、−1 は未マッチ。next は次に調べる隣接辺の位置）", columns: ["左", "left_match", "distance", "next"],
        rows: range(0, L).map(u => [`L${u}`, s.leftMatch[u] < 0 ? -1 : `R${s.leftMatch[u]}`, s.distance[u], s.next[u]]), hot: top >= 0 ? [top] : []},
      {title: s.phase === "bfs" ? "BFS のキュー（未マッチの左頂点から。左が先頭）" : "DFS で伸ばしている交互路の左頂点（左が根）", strip: (s.work || []).map(u => `L${u}`), fresh: true, empty: "空です。"}];
    }
    const G = {n: data.n, directed: true, edges: data.edges}, partition = s.phase === "reach" || s.phase === "done";
    const path = (s.path || []).map(a => a >> 1), arc = s.activeArc >= 0 ? [s.activeArc >> 1] : [];
    const top = s.work && s.work.length ? (s.phase === "bfs" ? s.work[s.head] : s.work[s.work.length - 1]) : -1;
    const sub = range(0, data.n).map(v => (partition ? (s.sourceSide[v] ? "S" : "T") : s.level[v] < 0 ? "—" : `level ${s.level[v]}`));
    const title = partition ? "残余辺で始点から届く頂点が S（太枠）。強調は S → T の元辺" : s.phase === "bfs" ? "残余辺で BFS（辺の文字は 流量 / 容量。下は level）" : "level が 1 つ増える残余辺だけで増加路を探す（強調）";
    return [graphPanel(title, G, {label: (e, id) => `${s.flows[id]}/${e[2]}`, mark: range(0, data.edges.length).filter(id => s.flows[id] > 0), sub, labels: flowLabels(data), columns,
      classes: partition ? range(0, data.n).map(v => (s.sourceSide[v] ? "root" : "")) : undefined, active: top >= 0 ? [top] : [],
      activeEdges: partition && s.phase === "done" ? s.cutEdges : [...path, ...arc]}),
    {title: "元辺（残余容量は正向き c − f と、逆向き f）", columns: ["辺", "u → v", "容量 c", "流量 f", "c − f", "逆向き f"],
      rows: data.edges.map(([u, v, c], id) => [`#${id}`, `${u} → ${v}`, c, s.flows[id], c - s.flows[id], s.flows[id]]), hot: [...new Set([...path, ...arc])]},
    {title: "頂点（level は BFS の層、−1 は届かないか使い切った。next は current arc）", columns: ["頂点", "level", "next", ...(partition ? ["側"] : [])],
      rows: range(0, data.n).map(v => [flowLabels(data)[v], s.level[v], s.next[v], ...(partition ? [s.sourceSide[v] ? "S" : "T"] : [])]), hot: top >= 0 ? [top] : []},
    {title: s.phase === "bfs" ? "BFS のキュー（左が先頭）" : partition ? "S に入れた頂点（入れた順）" : "DFS で伸ばしている道の頂点（左が始点）", strip: (s.work || []).slice(), fresh: true, empty: "空です。"}];
  }
  function coreState(mode, s) {
    if (mode === "matching") return {left_match: s.leftMatch.slice(), right_match: s.rightMatch.slice(), distance: s.distance.slice()};
    return {flow: s.total, "flow[id]": s.flows.slice(), level: s.level.slice()};
  }
  function coreResult(mode, s) {
    if (mode === "matching") return {cardinality: s.cardinality, pairs: s.pairs.length ? s.pairs.map(([u, v]) => `L${u}−R${v}`) : "なし"};
    const side = range(0, s.n).filter(v => s.sourceSide[v]).join(", ");
    if (mode === "cut") return {value: s.total, capacity: s.cutCapacity, source_side: side, cut_edges: s.cutEdges.length ? s.cutEdges : "なし"};
    return {max_flow: s.total, flow: s.flows.length ? s.flows : "空", ...(s.exhausted ? {} : {note: "limit で止めた（終点にまだ届く）"})};
  }
  function coreRun(mode) {
    return input => {
      const data = readCore(mode, input), {frames, state} = M.trace(mode, data);
      const columns = mode === "matching" || !VM ? undefined : VM.layers(data.n, data.edges, data.source, data.sink);
      return {steps: frames.map(s => ({title: s.title, detail: s.detail, op: 0, state: coreState(mode, s), panels: corePanels(mode, s, data, columns), line: s.line})), answers: {}, result: coreResult(mode, state)};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: GRAPH_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), code: M.code[id], run: coreRun(id), draw: drawPanels};
  }
  const NETWORK_EDGES = rowsField("edges", "辺：u v 容量（有向。1 行に 1 本。辺番号は上から 0, 1, …）", "0〜12 本。容量は 0〜99。自己ループ・多重辺・逆向きの辺も置けます。");
  const net = (n, source, sink, edges, more = {}) => ({n, source, sink, edges, ...more});

  const G_FLOW = "最大流", G_CUT = "カット", G_MATCH = "マッチング・被覆", G_COST = "費用・下限つきの流れ";
  const CORE_MODES = [
    core("dinic", G_FLOW, {
      name: "dinic", title: "Dinic 最大流", keywords: "dinic max flow 最大流 増加路 level bfs dfs current arc 逆辺 残余 limit",
      fields: [nField(7, 2), ...terminals, NETWORK_EDGES, {key: "limit", label: "流量の上限 limit（−1 で上限なし）", type: "number", hint: "−1 か 0〜999。max_flow(s, t, limit) の第 3 引数です。"}],
      stageNote: "残余辺の BFS で level を付け、level が 1 つ増える辺だけで増加路を流す。届かなくなるまで段階を繰り返す",
      resultLabels: {max_flow: "max_flow(s, t, limit)", flow: "get_edge(id).flow", note: "注意"},
      examples: [
        {name: "C++ の使用例（limit = 1 で止める）", input: net(3, 0, 2, [[0, 1, 5], [1, 2, 3]], {limit: 1})},
        {name: "逆辺で流れを付け替える", input: net(6, 0, 5, [[0, 1, 1], [0, 2, 1], [1, 3, 1], [1, 4, 1], [2, 3, 1], [3, 5, 1], [4, 5, 1]], {limit: -1})},
        {name: "容量とボトルネック", input: net(4, 0, 3, [[0, 1, 3], [0, 2, 2], [1, 2, 1], [1, 3, 2], [2, 3, 3]], {limit: -1})},
        {name: "平行辺・逆向きの辺・ループ", input: net(3, 0, 2, [[0, 1, 2], [0, 1, 3], [1, 0, 4], [1, 1, 8], [1, 2, 4]], {limit: -1})},
      ],
      points: ["辺ごとに正向き（残余 c − f）と逆向き（残余 f）の 2 本の残余辺を持ちます。逆向きの辺を通ると、前に流した分を取り消します。",
        "各段階で、残余辺の BFS で始点からの層 level を付けます。終点に届かなければ終わりです。届けば level がちょうど 1 増える辺だけを DFS でたどり、流せなくなるまで増加路を流します。",
        "current arc（next[v]）は、その段階で使い切った辺を二度と調べないための位置です。先へ進めない頂点は level を −1 にして外します。",
        "limit を渡すと、累計がそこに達した時点で止めます（そのときの到達範囲は最小カットとは限りません）。時間 O(V²E)。"],
      omissions: ["頂点は 7 個、辺は 12 本、容量は 99 までにしています。", "C++ は再帰しない DFS で同じ順に辺を調べます。図はその手順を 1 辺ずつ見せます。",
        "擬似コードは max_flow だけです。最後の「残余辺で始点側 S を調べる」からの手順は min_cut(s) の中なので、行を塗りません。"],
    }),
    core("cut", G_CUT, {
      name: "min_cut", title: "最小カットの復元（minimum_cut）", keywords: "min cut 最小カット minimum_cut 残余 到達 source side S T 最大流最小カット定理",
      fields: [nField(7, 2), ...terminals, NETWORK_EDGES],
      stageNote: "流し切ったあと、残余容量が正の辺で始点から届く頂点を S にする。元辺の S → T がカット",
      resultLabels: {value: "最大流", capacity: "capacity", source_side: "source_side（S）", cut_edges: "edge_ids（S → T の元辺）"},
      examples: [
        {name: "C++ の使用例", input: net(3, 0, 2, [[0, 1, 5], [1, 2, 3]])},
        {name: "容量とボトルネック", input: net(4, 0, 3, [[0, 1, 3], [0, 2, 2], [1, 2, 1], [1, 3, 2], [2, 3, 3]])},
        {name: "終点へ届かない（非連結）", input: net(4, 0, 3, [[0, 1, 3], [2, 3, 4]])},
        {name: "容量 0 の辺もカットに入る", input: net(3, 0, 2, [[0, 1, 0], [0, 2, 0], [1, 2, 3]])},
      ],
      points: ["最大流まで流し切ると、残余ネットワークで始点から終点へは届きません。始点から届く頂点を S、残りを T にします（level ではなく、いまの残余容量で調べ直します）。",
        "元の有向辺のうち S → T のものがカットです。S → T の辺は飽和、T → S の辺は流量 0 なので、カットの容量の和 = 最大流（最大流最小カット定理）。",
        "T → S の辺はカットに数えません。容量 0 の S → T の辺もカットの辺として返します。",
        "復元は O(V + E)。最大流の計算は Dinic と同じです。"],
      omissions: ["頂点は 7 個、辺は 12 本、容量は 99 までにしています。"],
    }),
    core("matching", G_MATCH, {
      name: "bipartite_matching", title: "二部最大マッチング（Hopcroft–Karp）", keywords: "bipartite matching 二部マッチング hopcroft karp 交互路 増加路 left_match",
      fields: [...sideFields(6), rowsField("edges", "辺：左 右（1 行に 1 本）", "0〜12 本。同じ組の辺を何本置いても構いません。")],
      stageNote: "未マッチの左頂点から BFS で層を付け、最短の交互路を DFS で見つけては反転する",
      resultLabels: {cardinality: "cardinality", pairs: "pairs（左の順）"},
      examples: [
        {name: "C++ の使用例", input: {left: 2, right: 2, edges: [[0, 0], [0, 1], [1, 0]]}},
        {name: "組み替えが必要な例", input: {left: 3, right: 3, edges: [[0, 0], [0, 1], [1, 0], [2, 1], [2, 2]]}},
        {name: "左右の頂点数が違う", input: {left: 4, right: 2, edges: [[0, 0], [1, 0], [2, 1], [3, 1]]}},
        {name: "同じ組の辺・孤立点", input: {left: 4, right: 3, edges: [[0, 0], [0, 0], [1, 0], [2, 2]]}},
      ],
      points: ["左と右は別々の番号です。辺は左 → 右、組（マッチング）の辺は右 → 左にたどる道が交互路です。未マッチの左から未マッチの右へ届く交互路を反転すると、組が 1 つ増えます。",
        "各段階で、未マッチの左頂点すべてから BFS して左頂点に層 distance を付け、最短の長さの交互路だけを DFS で探します。1 段階で長さの同じ交互路を何本もまとめて反転します。",
        "交互路が見つからなくなったら最大です。段階の数は O(√V) なので、全体で O(E√V)。",
        "pairs は左頂点の順に (左, 右) を並べます。"],
      omissions: ["左右は 6 頂点、辺は 12 本までにしています。"],
    }),
  ];

  // ---- 旧ページから移した図解（variants_model.js）----------------------------------------
  function variant(id, menuGroup, def) {
    return {legend: GRAPH_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name || id), source: def.source || code(def.name || id),
      run: input => VM.run(id, input), draw: drawPanels};
  }
  const UNDIRECTED_EDGES = rowsField("edges", "辺：u v 容量（無向。1 行に 1 本）", "0〜12 本。容量は 0〜99。自己ループ・多重辺も置けます。");
  const BIPARTITE_EDGES = rowsField("edges", "辺：左 右（1 行に 1 本。辺番号は上から 0, 1, …）", "0〜12 本。同じ組の辺も置けます。");
  const COST_EDGES = rowsField("edges", "辺：u v 下限 上限 費用（有向。1 行に 1 本）", "0〜8 本。下限・上限は −9〜9（下限 ≤ 上限）、費用は −20〜20。");
  const BALANCE = {key: "balance", label: "b（頂点ごとの 出る量 − 入る量。空白区切り）", type: "numbers", hint: "頂点の数だけの −9〜9 の整数。和が 0 でなければ解なし。"};
  const VARIANT_MODES = !VM ? [] : [
    variant("push_relabel", G_FLOW, {
      title: "Push-Relabel 最大流（FIFO）", keywords: "push relabel プッシュ 再ラベル 最大流 excess 超過 高さ height fifo preflow",
      fields: [nField(7, 2), ...terminals, NETWORK_EDGES],
      stageNote: "超過のある頂点をキューから取り出し、1 段低い隣へ押し出す。押し出せなければ高さを上げる",
      resultLabels: {value: "value", flow: "flow", source_side: "source_side"},
      examples: [
        {name: "C++ の使用例", input: net(3, 0, 2, [[0, 1, 5], [1, 2, 3], [0, 2, 1]])},
        {name: "押し戻しが起きる", input: net(5, 0, 4, [[0, 1, 4], [0, 2, 3], [1, 3, 2], [2, 3, 5], [1, 2, 2], [3, 4, 4]])},
        {name: "終点に届かない", input: net(4, 0, 3, [[0, 1, 5], [1, 2, 2], [3, 2, 1]])},
      ],
      points: ["始点の高さを n、ほかを 0 にして、始点から出る辺を全部飽和させます（プリフロー）。流れ込んだ量が出る量より多い頂点に「超過」がたまります。",
        "超過のある頂点を FIFO のキューから取り出し、高さがちょうど 1 低い隣へ残余容量の範囲で押し出します（push）。押し出せる辺がなければ、残余のある隣の高さの最小 + 1 に上げます（relabel）。",
        "始点に戻った分は流量から外れ、終点に届いた分が value です。キューが空になれば、超過は始点と終点にしか残っていません。flow[i] は逆向きの残余辺の値、source_side は残余辺で始点から届く頂点です。",
        "時間は FIFO 版の O(V³)（文書では保守的に O(V²E)）。Dinic と同じ最大流の値になりますが、辺ごとの流量は違うことがあります。"],
      omissions: ["頂点は 7 個、辺は 12 本、容量は 99 までにしています。"],
    }),
    variant("dynamic_unit_flow", G_FLOW, {
      title: "辺を足し・消せる単位容量の最大流（DynamicUnitFlow）", keywords: "dynamic unit flow 動的 最大流 単位容量 add_edge set_enabled 有効 無効 min_cut",
      fields: [nField(6, 2), ...terminals],
      ops: {add_edge: {label: "辺を足す add_edge(u, v, enabled)", args: [["u", "u"], ["v", "v"], ["enabled", "enabled（0 / 1）"]]},
        set_enabled: {label: "有効・無効を切り替える set_enabled(id, enabled)", args: [["id", "辺の番号 id"], ["enabled", "enabled（0 / 1）"]]},
        value: {label: "最大流の値 value()", args: []}, min_cut: {label: "始点側 min_cut()", args: []}},
      addHint: "操作は 10 個までです。辺は容量 1 の有向辺で、番号は足した順に 0, 1, …",
      stageNote: "辺を足したら増加路を 1 本だけ探す。流れている辺を消すときは、迂回路を探して流れを付け替える",
      resultLabels: {value: "value()", edges: "edge_count()", enabled: "有効な辺（番号順）"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, source: 0, sink: 2, ops: [["add_edge", 0, 1, 1], ["add_edge", 1, 2, 1], ["value"], ["set_enabled", 0, 0], ["add_edge", 0, 2, 1], ["value"]]}},
        {name: "迂回路へ付け替える", input: {n: 4, source: 0, sink: 3, ops: [["add_edge", 0, 1, 1], ["add_edge", 1, 3, 1], ["add_edge", 0, 2, 1], ["add_edge", 2, 1, 1], ["set_enabled", 0, 0], ["value"], ["min_cut"]]}},
        {name: "無効で足してから有効にする", input: {n: 3, source: 0, sink: 2, ops: [["add_edge", 0, 1, 0], ["add_edge", 1, 2, 1], ["value"], ["set_enabled", 0, 1], ["value"]]}},
      ],
      points: ["容量 1 の有向辺だけを扱い、操作のたびに最大流を直します。辺を 1 本足しても消しても、最大流は高々 1 しか変わりません。",
        "add_edge・set_enabled(id, true) では、残余グラフで始点から終点への増加路を BFS で 1 本探し、見つかれば流して value を 1 増やします。",
        "流れている辺 u → v を無効にするときは、残余グラフで u から v への道を探して 1 単位を付け替えます。始点と終点を結ぶ補助の辺（容量 value）を通る道しかなければ、value が 1 減ります。そのあと始点から終点への増加路をもう一度探します。",
        "各更新 O(V + E)。value() は O(1)、min_cut() は残余グラフで始点から届く頂点（O(V + E)）。"],
      omissions: ["頂点は 6 個、操作は 10 個までにしています。"],
    }),
    variant("stoer_wagner", G_CUT, {
      title: "全域最小カット（Stoer–Wagner）", keywords: "stoer wagner 全域最小カット global min cut maximum adjacency 無向 縮約",
      fields: [nField(7), UNDIRECTED_EDGES],
      stageNote: "結びつきの強い順に頂点を加え、最後の頂点だけを切り離すカットを記録して、最後の 2 頂点をまとめる",
      resultLabels: {cost: "cost", side: "side", result: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1, 1], [1, 2, 2], [0, 2, 4]]}},
        {name: "2 つの塊を細い辺でつなぐ", input: {n: 6, edges: [[0, 1, 3], [1, 2, 3], [2, 0, 3], [3, 4, 3], [4, 5, 3], [5, 3, 3], [2, 3, 1], [0, 5, 1]]}},
        {name: "非連結ならカット 0", input: {n: 4, edges: [[0, 1, 5], [2, 3, 7]]}},
        {name: "頂点 1 つは nullopt", input: {n: 1, edges: []}},
      ],
      points: ["無向グラフの頂点を 2 つの空でない組に分けるとき、間の辺の容量の和（カット）の最小を求めます。始点・終点は決めません。",
        "各段階で、まだ加えていない頂点のうち、加えた集合との重みの和 w が最大のものを 1 つずつ加えます（同じなら残っている頂点の並び active で先の方）。最後の頂点 t を残り全部から切り離すカット w(t) は、最後から 2 番目の s と t の最小カットです。",
        "記録したら s と t を 1 頂点にまとめ（隣接行列の行を足す）、n − 1 段階繰り返します。段階ごとのカットの最小が答えで、side はそのとき t にまとめられていた頂点の集合です。",
        "同じ 2 頂点の辺は容量を足し、自己ループは捨てます。頂点が 2 つ未満なら nullopt。時間 O(V³ + E)。"],
      omissions: ["頂点は 7 個、辺は 12 本、容量は 99 までにしています。"],
    }),
    variant("gomory_hu_tree", G_CUT, {
      title: "Gomory–Hu 木（Gusfield 法）", keywords: "gomory hu tree 全点対 最小カット gusfield cut tree 無向 dinic",
      fields: [nField(7), UNDIRECTED_EDGES],
      stageNote: "s = 1, 2, … の順に s と parent[s] の最小カットを 1 回ずつ求め、s 側の頂点の親を付け替える",
      resultLabels: {tree: "木の辺 v − parent[v]: 値", edges: "edges()"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1, 2], [1, 2, 3], [0, 2, 4]]}},
        {name: "親を付け替える", input: {n: 5, edges: [[0, 1, 3], [1, 2, 4], [2, 3, 2], [3, 4, 5], [0, 4, 1], [1, 3, 1]]}},
        {name: "非連結な頂点は値 0", input: {n: 4, edges: [[0, 1, 3], [2, 3, 2]]}},
      ],
      points: ["n 頂点の無向グラフから n − 1 本の辺の木を作ります。木の辺 v − parent[v] の値はその 2 頂点の最小カットで、任意の 2 頂点の最小カットは木の上の道にある辺の値の最小です。",
        "最初は全頂点の parent を 0 にします。s = 1, 2, …, n − 1 の順に、t = parent[s] として Dinic で max_flow(s, t) を求め、残余辺で s から届く頂点を s 側とします。",
        "parent[v] = t で s 側にある頂点 v は、s の子に付け替えます（s より前の頂点も含めます）。t の親が s 側なら、s と t の位置を入れ替えます。",
        "Dinic を n − 1 回。木の辺は Graph として v = 1, …, n − 1 の順に返ります。"],
      omissions: ["頂点は 7 個、辺は 12 本、容量は 99 までにしています。"],
    }),
    variant("project_selection", G_CUT, {
      title: "Project Selection（燃やす埋める）", keywords: "project selection 燃やす埋める 最小カット 0/1 選択 罰金 imply force 劣モジュラ add_pairwise",
      fields: [nField(5, 1, "変数の個数 n")],
      ops: {add_cost: {label: "費用 add_cost(v, false の費用, true の費用)", args: [["v", "v"], ["c0", "false の費用"], ["c1", "true の費用"]]},
        add_profit: {label: "利益 add_profit(v, profit)", args: [["v", "v"], ["p", "profit"]]},
        add_penalty: {label: "罰金 add_penalty(from, to, cost)（from が true で to が false）", args: [["from", "from"], ["to", "to"], ["c", "cost（0 以上）"]]},
        imply: {label: "含意 imply(from, to)（from が true なら to も true）", args: [["from", "from"], ["to", "to"]]},
        force: {label: "値を決める force(v, selected)", args: [["v", "v"], ["s", "selected（0 / 1）"]]},
        add_pairwise: {label: "2 変数の費用 add_pairwise(u, v, e00, e01, e10, e11)", args: [["u", "u"], ["v", "v"], ["e00", "e00"], ["e01", "e01"], ["e10", "e10"], ["e11", "e11"]]},
        solve: {label: "解く solve()", args: []}},
      addHint: "操作は 10 個までです。費用・利益は −20〜20。add_pairwise は e00 + e11 ≤ e01 + e10 が必要です。",
      stageNote: "単項の費用を S*・T* への辺に、罰金を変数間の辺にして最小カットを求める。S* 側が true",
      resultLabels: {size: "size()", answer: "最後の solve()（費用 選び方）"},
      examples: [
        {name: "C++ の使用例", input: {n: 2, ops: [["add_profit", 0, 7], ["add_profit", 1, -2], ["imply", 0, 1], ["solve"]]}},
        {name: "罰金と 2 変数の費用", input: {n: 3, ops: [["add_cost", 0, 4, 1], ["add_cost", 1, 0, 3], ["add_penalty", 0, 1, 2], ["add_pairwise", 1, 2, 0, 3, 2, 1], ["add_profit", 2, 2], ["solve"]]}},
        {name: "条件が矛盾すると nullopt", input: {n: 2, ops: [["force", 0, 1], ["imply", 0, 1], ["force", 1, 0], ["solve"]]}},
      ],
      points: ["0/1 変数の費用の和を最小にします。true（選ぶ）を最小カットの S* 側、false を T* 側に対応させ、費用が「切った辺の容量」になるように辺を張ります。",
        "単項の費用は小さい方を定数にまとめ、差を x → T*（true にすると払う）か S* → x（false にすると払う）の容量にします。罰金 add_penalty(i, j, c) は辺 i → j（i が true で j が false のとき切れる）。",
        "imply・force は容量「ソフトな辺の総和 + 1」の辺にします。最大流がそこに届いたら、必ず守る条件を破るしかないので nullopt です。add_pairwise は劣モジュラ（e00 + e11 ≤ e01 + e10）なら定数・単項・罰金に分解でき、そうでなければ invalid_argument。",
        "solve() は入力を変えないので、条件を足して解き直せます。答えは 定数 + 最大流 と、残余辺で S* から届く変数を true にした選び方です。"],
      omissions: ["変数は 5 個、操作は 10 個、費用は ±20 までにしています。"],
    }),
    variant("bipartite_vertex_cover", G_MATCH, {
      title: "最小頂点被覆・最大独立集合（König の定理）", keywords: "bipartite vertex cover 最小頂点被覆 最大独立集合 konig 二部グラフ 交互路",
      fields: [...sideFields(6), BIPARTITE_EDGES],
      stageNote: "最大マッチングを求め、未マッチの左頂点から交互路で届く範囲を調べる。届かない左と届く右が被覆",
      resultLabels: {cardinality: "matching.cardinality", left_cover: "left_cover", right_cover: "right_cover", left_independent: "left_independent", right_independent: "right_independent"},
      examples: [
        {name: "C++ の使用例", input: {left: 3, right: 3, edges: [[0, 0], [1, 0], [2, 1]]}},
        {name: "交互路をたどって右が被覆に", input: {left: 4, right: 3, edges: [[0, 0], [1, 0], [1, 1], [2, 1], [2, 2], [3, 2]]}},
        {name: "辺がない", input: {left: 2, right: 3, edges: []}},
      ],
      points: ["二部グラフでは、最小頂点被覆（どの辺も端点のどちらかが入る頂点集合の最小）の大きさは最大マッチングの組の数に等しくなります（König の定理）。",
        "まず Hopcroft–Karp で最大マッチングを求めます。未マッチの左頂点から、左 → 右は任意の辺、右 → 左はマッチングの辺だけをたどり、届く頂点に印を付けます。",
        "届かなかった左頂点と、届いた右頂点が最小頂点被覆です。その補集合が最大独立集合です。マッチングの各辺の端点のちょうど片方が被覆に入ります。",
        "時間 O(E√V)。reachable_left・reachable_right も返します。"],
      omissions: ["左右は 6 頂点、辺は 12 本までにしています。"],
    }),
    variant("dulmage_mendelsohn", G_MATCH, {
      title: "Dulmage–Mendelsohn 分解", keywords: "dulmage mendelsohn dm 分解 二部グラフ 最大マッチング allowed edge 強連結成分 余剰",
      fields: [...sideFields(5), BIPARTITE_EDGES],
      stageNote: "最大マッチングの交互グラフで、未マッチの頂点から届く範囲（余剰）と、残りの強連結成分に分ける",
      resultLabels: {cardinality: "matching.cardinality", component: "component", blocks: "blocks", allowed_edge: "allowed_edge"},
      examples: [
        {name: "C++ の使用例", input: {left: 2, right: 2, edges: [[0, 0], [0, 1], [1, 1]]}},
        {name: "右余剰・塊・左余剰", input: {left: 4, right: 4, edges: [[0, 0], [1, 0], [2, 1], [2, 2], [3, 3]]}},
        {name: "閉路は 1 つの塊", input: {left: 3, right: 3, edges: [[0, 0], [0, 1], [1, 1], [1, 2], [2, 2], [2, 0]]}},
      ],
      points: ["最大マッチングを 1 つ求め、元の辺を左 → 右、マッチングの辺を右 → 左にした有向グラフ（交互グラフ）を作ります。",
        "未マッチの右頂点へ逆向きにたどって届く頂点を「右余剰」（番号 0）、未マッチの左頂点から届く頂点を「左余剰」（最後の番号）にします。右余剰が優先です。",
        "残りの頂点は交互グラフの強連結成分ごとに塊にし、トポロジカル順に 1, 2, … と番号を付けます。どの最大マッチングから始めても同じ分解になります。",
        "辺は両端が同じ塊のときだけ、ある最大マッチングに使えます（allowed_edge）。時間 O(E√V)。"],
      omissions: ["左右は 5 頂点、辺は 12 本までにしています。"],
    }),
    variant("bipartite_edge_coloring", G_MATCH, {
      title: "二部グラフの辺彩色（König の辺彩色定理）", keywords: "bipartite edge coloring 辺彩色 二部グラフ 最大次数 交互路 konig",
      fields: [...sideFields(5), BIPARTITE_EDGES],
      stageNote: "辺を順に塗る。両端で空いている色が違えば、交互路の 2 色を入れ替えてそろえる",
      resultLabels: {color_count: "color_count", color: "color"},
      examples: [
        {name: "C++ の使用例", input: {left: 2, right: 2, edges: [[0, 0], [0, 1], [1, 0], [1, 1]]}},
        {name: "交互路の入れ替え", input: {left: 3, right: 3, edges: [[0, 0], [0, 1], [1, 1], [1, 2], [2, 0], [2, 2], [0, 2]]}},
        {name: "多重辺", input: {left: 2, right: 2, edges: [[0, 0], [0, 0], [0, 1], [1, 0]]}},
      ],
      points: ["二部グラフの辺は、最大次数 Δ と同じ数の色で、どの頂点でも同じ色の辺が並ばないように塗れます（König の辺彩色定理）。多重辺も別々の辺として塗ります。",
        "辺 u − v を順に塗ります。u で空いている最小の色 a と v で空いている最小の色 b が同じなら、その色で塗ります。",
        "違うときは、v から a と b が交互に並ぶ道をたどり、その道の色を a ↔ b で入れ替えます。二部グラフなのでこの道は u に戻らず、v で a が空くので a で塗れます。",
        "時間 O(E(V + Δ))。"],
      omissions: ["左右は 5 頂点、辺は 12 本までにしています。"],
    }),
    variant("maximum_weight_bipartite_matching", G_MATCH, {
      title: "最大重み二部マッチング（ハンガリアン法）", keywords: "maximum weight bipartite matching 最大重み 二部マッチング hungarian ハンガリアン 割り当て ポテンシャル",
      fields: [...sideFields(4), rowsField("edges", "辺：左 右 重み（1 行に 1 本）", "0〜12 本。重みは −99〜99。")],
      stageNote: "左頂点を 1 つずつ割り当て、ポテンシャルを動かして被約費用 0 の辺だけで割り当てを組み直す",
      resultLabels: {weight: "weight", pairs: "pairs"},
      examples: [
        {name: "C++ の使用例", input: {left: 2, right: 2, edges: [[0, 0, 5], [0, 1, 8], [1, 0, 7], [1, 1, -1]]}},
        {name: "組まない頂点がある", input: {left: 3, right: 2, edges: [[0, 0, 4], [1, 0, 6], [1, 1, 3], [2, 1, 5], [2, 0, -2]]}},
        {name: "同じ組の辺は最大の重み", input: {left: 2, right: 2, edges: [[0, 0, 2], [0, 0, 9], [1, 1, -3]]}},
      ],
      points: ["組の数は問わず、重みの和が最大のマッチングを求めます。負の重みの辺は使わないほうが得です。",
        "左 L 行 × 列（右 R 頂点 + ダミー L 列）の表にして、割り当て問題（AssignmentProblem）として解きます。ダミー列は重み 0 で、そこへ割り当てた左頂点は組みません。同じ組の辺は最大の重みだけ残します。",
        "maximize なので重みの符号を変えて最小化します。行を 1 つずつ足し、木に入った行から使っていない列への被約費用の最小 δ でポテンシャルを動かして、空いた列へ届いたら来た道を逆にたどって割り当てをずらします。",
        "時間 O(L²(R + L))。辺の数によらず密な表を作ります。"],
      omissions: ["左右は 4 頂点、辺は 12 本までにしています。"],
    }),
    variant("rank_maximal_matching", G_MATCH, {
      title: "Rank-Maximal マッチング", keywords: "rank maximal matching 順位 希望順 profile 辞書式 二部マッチング bigint",
      fields: [...sideFields(4), rowsField("edges", "辺：左 右 rank（1 行に 1 本。rank が小さいほど望ましい）", "0〜12 本。rank は 1〜9。")],
      stageNote: "rank が小さい辺ほど圧倒的に大きい重みにして、最大重みの割り当てを求める",
      resultLabels: {profile: "profile", ranks: "ranks", left_match: "left_match", edge_ids: "edge_ids"},
      examples: [
        {name: "C++ の使用例", input: {left: 2, right: 2, edges: [[0, 0, 1], [0, 1, 2], [1, 0, 2]]}},
        {name: "第 1 希望を最多にする", input: {left: 3, right: 3, edges: [[0, 0, 1], [1, 0, 1], [1, 1, 2], [2, 1, 1], [2, 2, 3], [0, 2, 2]]}},
        {name: "組の数より rank を優先", input: {left: 2, right: 2, edges: [[0, 0, 1], [1, 0, 2], [0, 1, 3]]}},
      ],
      points: ["rank の小さい順に使う辺の本数を並べた列（profile）が辞書式で最大のマッチングです。まず rank 1 の辺をできるだけ多く、その中で rank 2 をできるだけ多く、…と決めます。",
        "使われる rank の種類を小さい順に並べ、k 番目に (min(L, R) + 1)^(種類数 − 1 − k) の重みを付けます。小さい rank の辺 1 本が、大きい rank の辺を何本使っても上回ります（BigInt で正確に扱います）。",
        "同じ組の辺は rank の最小（同じなら先の辺）だけ残し、最大重みの割り当て（ダミー列つきのハンガリアン法）を解きます。profile が辞書式最大なので、組の数が最大とは限りません。",
        "時間 O(L²(L + R)) 回の BigInt 演算。"],
      omissions: ["左右は 4 頂点、辺は 12 本、rank は 9 までにしています。"],
    }),
    variant("general_weighted_matching", G_MATCH, {
      title: "一般グラフの最大重みマッチング（重み付き Blossom）", keywords: "general weighted matching 一般グラフ 最大重み マッチング blossom 花 edmonds 双対 boost 奇閉路",
      fields: [nField(8), rowsField("edges", "辺：u v 重み（無向。1 行に 1 本。辺番号は上から 0, 1, …）", "0〜12 本。重みは −99〜99（0 以下の辺とループは使いません）。")],
      legend: [...GRAPH_LEGEND, ["red", "点線の枠：T ラベルの頂点"]],
      stageNote: "余裕 0 の辺で交互木を伸ばし、奇閉路は花に縮め、別の木とつながったら増加する。動けなくなったら双対変数を動かす",
      resultLabels: {weight: "weight", edges: "edge_ids の本数", mate: "mate"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1, 5], [1, 2, 7], [2, 0, 4]]}},
        {name: "花を作ってからほどく", input: {n: 6, edges: [[4, 1, 2], [4, 3, 2], [5, 3, 1], [2, 1, 1], [3, 1, 2]]}},
        {name: "負の辺・ループ・多重辺は除く", input: {n: 4, edges: [[0, 1, 4], [0, 1, 6], [1, 2, -3], [2, 2, 9], [2, 3, 5], [3, 0, 0]]}},
      ],
      points: ["組の数は問わず、重みの和が最大のマッチングを一般の（二部とは限らない）無向グラフで求めます。0 以下の辺とループは使わず、同じ端点の辺は重みが最大のもの（同じなら先の辺）だけを Boost のグラフに入れます。",
        "C++ は Boost Graph の重み付き Blossom（2025 年版）を取り込んだものです。各頂点の双対変数 y と花の z を持ち、辺 u − v の余裕 y[u] + y[v] − 2 × 重み が 0 の辺だけを使います（整数で扱うため重みを 2 倍しています）。",
        "最初は全頂点が S の交互木の根です。余裕 0 の辺でラベルのない頂点に届けば木を伸ばし、同じ木の S どうしがつながれば奇閉路を花に縮め、別の木とつながれば増加路でマッチングを入れ替えます。増加のあとはその 2 つの木のラベルだけを外し、ほかの木はそのまま続けます。",
        "動ける辺がなくなったら、δ1（S の y の最小）・δ2（S からラベルのない頂点への辺の余裕）・δ3（S どうしの辺の余裕の半分）・δ4（T の花の z の半分）の最小だけ双対を動かします。δ1 なら終わりで、δ4 なら花をほどきます。時間 O(n³ + m log m)。"],
      omissions: ["頂点は 8 個、辺は 12 本、重みは ±99 までにしています。", "図の y・z は C++ と同じ 2 倍した単位の値です。C++ の重みは 128 bit の整数ですが、図の範囲では普通の整数で足ります。"],
    }),
    variant("min_cost_b_flow", G_COST, {
      title: "最小費用 b-フロー（逐次最短路）", keywords: "min cost b flow 最小費用流 b-flow 供給 需要 下限 上限 負の費用 ポテンシャル dijkstra ssp",
      fields: [nField(5, 1), BALANCE, COST_EDGES],
      stageNote: "下限と負の費用の辺を先に流し、残った過不足を s* から t* への最短路（被約費用の Dijkstra）で 1 本ずつ埋める",
      resultLabels: {cost: "cost", flow: "flow", potential: "potential", result: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: {n: 2, balance: [2, -2], edges: [[0, 1, 0, 3, -4]]}},
        {name: "安い道から埋める", input: {n: 4, balance: [3, 0, 0, -3], edges: [[0, 1, 0, 2, 1], [0, 2, 0, 2, 3], [1, 3, 0, 2, 2], [2, 3, 0, 3, 1], [1, 2, 0, 1, 0]]}},
        {name: "下限があって解なし（nullopt）", input: {n: 3, balance: [0, 0, 0], edges: [[0, 1, 2, 4, 1], [1, 2, 0, 1, 1]]}},
      ],
      points: ["b[v] は v から出る量 − 入る量の指定です。各辺の流量を下限〜上限に収め、費用（1 単位あたり）× 流量の和を最小にします。b の和が 0 でなければ nullopt。",
        "費用が負の辺は上限まで、ほかの辺は下限まで先に流します（負の辺は減らす向きの残余辺になり、費用はすべて 0 以上になる）。残った過不足を、足した始点 s* と終点 t* の間の流れで埋めます。",
        "ポテンシャルで直した被約費用 c + p[u] − p[v] ≥ 0 で Dijkstra を行い、s* から t* への最短路に残余容量の最小だけ流します。届かなくなって不足が残れば nullopt です。",
        "potential は、残余辺の差分制約を Bellman–Ford で満たすように直した双対の証明です。時間は増加の回数 A に対して O(A(V + E) log(V + E) + VE)（容量の大きさに依存）。"],
      omissions: ["頂点は 5 個、辺は 8 本、下限・上限は ±9、費用は ±20 までにしています。"],
    }),
    variant("min_cost_circulation", G_COST, {
      title: "最小費用循環流", keywords: "min cost circulation 最小費用循環流 循環 負閉路 下限 上限 b-flow",
      fields: [nField(5, 1), COST_EDGES],
      stageNote: "b がすべて 0 の最小費用 b-フローとして解く（負の費用の辺を先に流し、過不足を最短路で埋める）",
      resultLabels: {cost: "cost", flow: "flow", potential: "potential", result: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: {n: 2, edges: [[0, 1, 0, 3, -4], [1, 0, 0, 2, 1]]}},
        {name: "負の閉路を回す", input: {n: 3, edges: [[0, 1, 0, 4, -3], [1, 2, 0, 3, 1], [2, 0, 0, 5, 1], [0, 2, 0, 2, 2]]}},
        {name: "下限を満たせない（nullopt）", input: {n: 2, edges: [[0, 1, 1, 3, 2]]}},
      ],
      points: ["どの頂点でも入る量 = 出る量（循環）で、各辺の流量を下限〜上限に収め、費用の和を最小にします。始点・終点はありません。",
        "MinCostCirculation は、b がすべて 0 の MinCostBFlow をそのまま呼びます。負の費用の閉路があれば、その上を容量いっぱいまで回すと得です。",
        "負の費用の辺を上限まで先に流すと頂点に過不足ができ、それを最短路で埋め戻す流れが「負の閉路を回す」ことに当たります。下限を満たす循環がなければ nullopt。",
        "時間・領域は最小費用 b-フローと同じです。"],
      omissions: ["頂点は 5 個、辺は 8 本、下限・上限は ±9、費用は ±20 までにしています。"],
    }),
    variant("cost_scaling_b_flow", G_COST, {
      title: "最小費用 b-フロー（コストスケーリング）", keywords: "cost scaling b flow コストスケーリング 最小費用流 ε 最適 push relabel ポテンシャル",
      fields: [nField(5, 1), BALANCE, COST_EDGES],
      stageNote: "まず実行可能な流れを作り、ε を半分ずつにしながら、被約費用が負の残余辺を飽和させて超過を押し出す",
      resultLabels: {cost: "cost", flow: "flow", potential: "potential", result: "戻り値"},
      examples: [
        {name: "C++ の使用例", input: {n: 2, balance: [2, -2], edges: [[0, 1, 0, 3, -4]]}},
        {name: "安い道から埋める", input: {n: 4, balance: [3, 0, 0, -3], edges: [[0, 1, 0, 2, 1], [0, 2, 0, 2, 3], [1, 3, 0, 2, 2], [2, 3, 0, 3, 1], [1, 2, 0, 1, 0]]}},
        {name: "b の和が 0 でない（nullopt）", input: {n: 2, balance: [1, 0], edges: [[0, 1, 0, 2, 1]]}},
      ],
      points: ["答えは逐次最短路版（min_cost_b_flow）と同じ最小費用ですが、容量の大きさに比例する回数の増加を行いません。",
        "費用を n + 1 倍した整数で扱います。まず下限を流した残りの過不足を Dinic（s* → t*）で埋めて実行可能な流れを作ります。届かなければ nullopt。",
        "ε を（n + 1 倍した）費用の絶対値の最大から ε ← ⌈ε / 2⌉ と下げ、各 ε で被約費用が負の残余辺を全部流し切ってから、超過のある頂点を push（負の辺へ押す）と relabel（ポテンシャルを下げる）で解消します。ε = 1 まで下げると元の費用で最適です。",
        "potential は最後のポテンシャルを n + 1 で割り、Bellman–Ford で直した双対の証明です。時間 O(n²m log(nC))。"],
      omissions: ["頂点は 5 個、辺は 8 本、下限・上限は ±9、費用は ±20 までにしています。"],
    }),
    variant("lower_bound_flow", G_COST, {
      title: "下限つきの流れ（LowerBoundFlow）", keywords: "lower bound flow 下限 上限 実行可能 循環 最大流 feasible circulation demand",
      fields: [{key: "method", label: "呼ぶ関数", type: "choice", options: [["maximum_flow", "maximum_flow(s, t)"], ["feasible_flow", "feasible_flow(s, t)"], ["feasible_circulation", "feasible_circulation()"]]},
        nField(6, 1), vertexField("source", "始点 s（循環では使わない）", "0 以上 n 未満。"), vertexField("sink", "終点 t（循環では使わない）", "0 以上 n 未満。s とは別の頂点。"),
        rowsField("edges", "辺：u v 下限 上限（有向。1 行に 1 本）", "0〜8 本。0 ≤ 下限 ≤ 上限 ≤ 20。")],
      stageNote: "下限を流したことにして生じた過不足を、足した始点 S* と終点 T* の最大流で埋められるか調べる",
      resultLabels: {value: "value", flow: "flow", result: "戻り値"},
      examples: [
        {name: "C++ の使用例（maximum_flow）", input: {method: "maximum_flow", n: 3, source: 0, sink: 2, edges: [[0, 1, 1, 4], [1, 2, 1, 3], [0, 2, 0, 2]]}},
        {name: "循環（feasible_circulation）", input: {method: "feasible_circulation", n: 3, source: 0, sink: 1, edges: [[0, 1, 1, 3], [1, 2, 2, 4], [2, 0, 0, 5]]}},
        {name: "下限を満たせない（nullopt）", input: {method: "feasible_flow", n: 3, source: 0, sink: 2, edges: [[0, 1, 0, 2], [1, 2, 3, 4]]}},
      ],
      points: ["各辺の流量を下限〜上限に収める流れを求めます。feasible_circulation はどの頂点でも入る量 = 出る量、feasible_flow・maximum_flow は s と t 以外で保存則を満たします。",
        "各辺に下限だけ先に流したと考え、容量 上限 − 下限 の辺を残します。頂点ごとの過不足を、入る量が多い頂点へは足した始点 S* から、出る量が多い頂点からは足した終点 T* へ辺を張って埋め、S* から出る辺を全部飽和できれば実行可能です。",
        "s − t の流れでは s と t の間に両向きの容量 ∞ の辺を足すので、value（s から出る正味量）は負にもなれます。maximum_flow は、見つけた実行可能な流れから残余辺（増やせる分と下限まで減らせる分）で s → t の増加路を流します。",
        "実行可能でなければ nullopt。Dinic を定数回使います。"],
      omissions: ["頂点は 6 個、辺は 8 本、上限は 20 までにしています。"],
    }),
  ];

  // メニューの並び（分野の中で、基本から応用へ）
  const ORDER = ["dinic", "push_relabel", "dynamic_unit_flow",
    "cut", "stoer_wagner", "gomory_hu_tree", "project_selection",
    "matching", "bipartite_vertex_cover", "dulmage_mendelsohn", "bipartite_edge_coloring", "maximum_weight_bipartite_matching", "rank_maximal_matching", "general_weighted_matching",
    "min_cost_b_flow", "min_cost_circulation", "cost_scaling_b_flow", "lower_bound_flow"];
  const all = [...CORE_MODES, ...VARIANT_MODES], byId = new Map(all.map(m => [m.id, m]));
  const modes = [...ORDER.filter(id => byId.has(id)).map(id => byId.get(id)), ...all.filter(m => !ORDER.includes(m.id))];

  Viewer.start({folder: "graph_flow", category: "graph_flow", categoryName: "フロー・マッチング", groupId: "graphs", groupName: "グラフ・木",
    defaultMode: "dinic", modes});
})();
