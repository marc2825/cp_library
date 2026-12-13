/* 木（tree）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 根付き木・オイラーツアー・LCA・ダブリング・木 DP・全方位木 DP・直径の 7 件は model.js（TreeModel）の手順を共通の枠に載せ、
 * ほかの図解は variants_model.js（TreeVariants：静的な 12 件）と dynamic_model.js（TreeDynamic：辺を足し消しする 6 件）の計算モデルを使う。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, TreeModel, TreeVariants, TreeDynamic */
(function () {
  "use strict";
  const F = Figures, M = TreeModel, LEGEND = F.LEGEND;
  const VM = typeof TreeVariants === "object" ? TreeVariants : null, DM = typeof TreeDynamic === "object" ? TreeDynamic : null;
  const docs = name => `../../docs/tree/${name}.md`, code = name => `../../tree/${name}.hpp`;
  const fail = message => { throw new Error(message); };
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const vec = xs => `[${xs.join(", ")}]`;
  const shown = x => (x === null || x === undefined ? "—" : String(x));
  const rowsField = (key, label, hint) => ({key, label, type: "rows", hint});
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const numbersField = (key, label, hint) => ({key, label, type: "numbers", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const nField = (max, min = 0, label = "頂点数 n") => numField("n", label, `${min}〜${max}。頂点は 0 から n − 1。`);
  const ROOT = numField("root", "根 root", "0〜n − 1。根の成分を先に、残りの成分は番号の小さい頂点を根にします。");
  const CYCLE_NOTE = "閉路・自己ループ・多重辺は置けません（C++ の RootedTree は invalid_argument「graph contains a cycle」を投げます）。";
  const EDGES = (max = 9) => rowsField("edges", "辺：u v（無向。1 行に 1 本。辺番号は上から 0, 1, …）", `0〜${max} 本。森（閉路のないグラフ）にしてください。${CYCLE_NOTE}`);
  const WEDGES = (max, lo, note = "") => rowsField("edges", "辺：u v 重み（無向。1 行に 1 本。辺番号は上から 0, 1, …）", `0〜${max} 本。重みは ${lo}〜99。${note}${CYCLE_NOTE}`);

  // ---- 図の部品 -------------------------------------------------------------------------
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
        F.graph(target, {n: g.n, edges: g.edges, tree: !!g.tree, undirected: !g.directed, circle: !!g.directed && !g.tree, labels: g.labels || range(0, g.n).map(String),
          sublabels: g.sub, topLabels: g.top, activeVertices: g.active || [], activeEdges: g.activeEdges || [], nodeClasses: classes}, null, {title: panel.title});
      } else if (panel.strip) {
        if (!panel.strip.length) empty(panel.empty || "まだありません。");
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
  const TREE_LEGEND = [LEGEND.now, ["edge-now", "いま通る辺"], ["edge-mark", "太線の辺（パネルの題で意味を説明）"],
    ["root", "太枠：根・指定した頂点など（パネルの題で説明）"], ["changed", "この手順で値が変わった頂点"]];
  const DYNAMIC_LEGEND = [...TREE_LEGEND, ["edge-dashed", "点線の辺（パネルの題で意味を説明）"]];

  // ---- 根付き木・オイラーツアー・LCA・ダブリング・木 DP・全方位木 DP・直径（model.js）--------------
  const CPP_NOTES = [["閉路があります", "（C++ の RootedTree は invalid_argument「graph contains a cycle」を投げます）"],
    ["直径の2回走査", "（C++ は assert で止まります）"], ["直径は連結", "（C++ の tree_diameter は invalid_argument「diameter requires a connected tree」を投げます）"]];
  const LLONG_MAX = 9223372036854775807n;
  // 子は行きがけ順に並べる（図は辺の順に子を左から置く）
  function corePanel(title, config, t, s, {sub, top, mark = [], roots = t.roots} = {}) {
    const kids = t.pre.filter(v => t.parent[v] !== -1), m = new Set(mark);
    const edges = kids.map(v => [t.parent[v], v, `#${t.pe[v]}:${config.edges[t.pe[v]][2]}`, m.has(t.pe[v]) ? "mark" : ""]);
    return {title, graph: {n: config.n, tree: true, edges, sub, top, classes: range(0, config.n).map(v => (roots.includes(v) ? "root" : "")),
      active: s.focus || [], activeEdges: (s.activeEdges || []).map(id => kids.findIndex(v => t.pe[v] === id)).filter(i => i >= 0)}};
  }
  const pathEdges = (t, path) => (path || []).slice(1).map((v, i) => (t.parent[v] === path[i] ? t.pe[v] : t.pe[path[i]]));
  const pair = a => (a ? `{${a.count}, ${a.sum}}` : "—");
  const upGrid = s => ({title: "up[b][v]（2^b 個先。−1 は無い。強調はいま作った・使ったマス）", grid: s.up || [], rowLabels: (s.up || []).map((_, b) => `2^${b}`), hot: s.highlights || []});
  function corePanels(mode, s, config, tree) {
    const n = config.n, focusRows = (s.focus || []).filter(v => v >= 0 && v < n);
    if (mode === "lifting") {
      return [{title: "遷移 next（v → next[v]。太枠はいまいる頂点）", graph: {n, directed: true, edges: config.next.map((v, u) => [u, v]).filter(([, v]) => v !== -1).map(([u, v]) => [u, v, "", ""]),
        classes: range(0, n).map(v => (v === s.at ? "root" : "")), active: s.focus || []}}, upGrid(s)];
    }
    if (mode === "rooted" || mode === "euler") {
      const known = v => s.tin[v] !== null && s.tin[v] !== undefined, done = new Set(s.post);
      const first = range(0, n).map(v => s.walk.indexOf(v)), last = range(0, n).map(v => s.walk.lastIndexOf(v));
      const sub = mode === "rooted" ? range(0, n).map(v => (s.tout[v] !== null ? `[${s.tin[v]}, ${s.tout[v]})` : known(v) ? `tin ${s.tin[v]}` : ""))
        : range(0, n).map(v => (first[v] < 0 ? "" : done.has(v) ? `${first[v]}…${last[v]}` : `first ${first[v]}`));
      const panels = [corePanel(`根 ${config.root} から DFS した木（辺は 番号:重み。上は深さ、下は ${mode === "rooted" ? "[tin, tout)" : "walk での最初 … 最後の位置"}。太枠は各成分の根）`, config, tree, s,
        {top: range(0, n).map(v => (known(v) ? `深さ ${s.depth[v]}` : "")), sub})];
      const at = (xs, v) => (xs.lastIndexOf(v) >= 0 ? [xs.lastIndexOf(v)] : []);
      const cur = focusRows[focusRows.length - 1];
      if (mode === "euler") {
        panels.push({title: "walk（頂点の列。子から戻るたびに親を足す）", strip: s.walk.slice(), hot: s.walk.length ? [s.walk.length - 1] : []},
          {title: "edge_walk（辺番号の列。下りと上りで 2 回ずつ）", strip: s.edgeWalk.slice(), hot: s.edgeWalk.length && (s.activeEdges || []).length ? [s.edgeWalk.length - 1] : []});
      }
      panels.push({title: "preorder（行きがけ順。v の部分木は tin[v] から tout[v] − 1 までの連続区間）", strip: s.pre.slice(), hot: cur === undefined ? [] : at(s.pre, cur)},
        {title: "postorder（帰りがけ順。子が親より先）", strip: s.post.slice(), hot: cur === undefined ? [] : at(s.post, cur)});
      panels.push(mode === "rooted"
        ? {title: "頂点ごとの値", place: "details", columns: ["v", "parent", "depth", "subtree_size", "tin", "tout", "distance_from_root"],
          rows: range(0, n).map(v => [v, shown(s.parent[v]), shown(s.depth[v]), shown(s.sub[v]), shown(s.tin[v]), shown(s.tout[v]), shown(s.dist[v])]), hot: focusRows}
        : {title: "頂点ごとの値（first・last は walk の位置、tin・tout は preorder の位置）", place: "details", columns: ["v", "first", "last", "tin", "tout"],
          rows: range(0, n).map(v => [v, first[v] < 0 ? "—" : first[v], done.has(v) ? last[v] : "—", shown(s.tin[v]), shown(s.tout[v])]), hot: focusRows});
      return panels;
    }
    if (mode === "lca") {
      return [corePanel(`根 ${config.root} の木（辺は 番号:重み。上は深さ。太線は s–t のパス）`, config, tree, s, {top: tree.depth.map(d => `深さ ${d}`), mark: pathEdges(tree, s.path)}), upGrid(s)];
    }
    if (mode === "diameter") {
      const start = s.scanStart === undefined ? 0 : s.scanStart, scan = M.orient({...config, root: start}).tree;
      return [corePanel(`頂点 ${start} から DFS した木（辺は 番号:重み。下は ${start} からの距離。太枠は走査の始点、太線は直径）`, config, scan, s,
        {sub: (s.dist || []).map(d => (d === null || d === undefined ? "" : `距離 ${d}`)), mark: pathEdges(scan, s.path), roots: [start]})];
    }
    if (mode === "rerooting") {
      const down = s.values || [], answers = s.answers || [], from = {};
      for (const message of s.messages || []) from[message.to] = message;
      const panels = [corePanel(`根 ${config.root} の木（辺は 番号:重み。下は下向き DP down = {個数, 距離和}、上はその頂点を根にした答えの距離和）`, config, tree, s,
        {sub: down.map(a => (a ? `↓${pair(a)}` : "")), top: answers.map(a => (a ? `答 ${a.sum}` : ""))})];
      if (s.prefix) panels.push({title: `頂点 ${s.center} の隣（隣接リストの順）からの寄与。prefix[i] は 0〜i − 1 番目、suffix[i] は i 番目以降をまとめたもの`,
        columns: ["i", "隣", "incoming[i]", "prefix[i]", "suffix[i]"], rows: range(0, s.prefix.length).map(i => [i, shown(s.neighbors[i]), pair(s.incoming[i]), pair(s.prefix[i]), pair(s.suffix[i])]),
        hot: s.excluded === null || s.excluded === undefined ? [] : [s.excluded]});
      panels.push({title: "頂点ごとの値（{個数, 距離和}）", place: "details", columns: ["v", "down（部分木から）", "親側から", "answer"],
        rows: range(0, n).map(v => [v, pair(down[v]), from[v] ? pair(from[v]) : tree.parent[v] === -1 ? "{0, 0}（根）" : "—", pair(answers[v])]), hot: focusRows});
      return panels;
    }
    // dp
    const values = s.values || [];
    return [corePanel(`根 ${config.root} の木（下は v を選ばない（白）・選ぶ（黒）ときの、部分木の独立集合の数）`, config, tree, s, {sub: values.map(a => (a ? `白${a.white} 黒${a.black}` : ""))}),
      {title: "dp[v] = {白, 黒}", place: "details", columns: ["v", "白（v を選ばない）", "黒（v を選ぶ）", "合計"],
        rows: range(0, n).map(v => (values[v] ? [v, values[v].white, values[v].black, values[v].white + values[v].black] : [v, "—", "—", "—"])), hot: focusRows}];
  }
  function coreState(mode, s) {
    const state = {"段階": s.phase};
    if (mode === "lifting") Object.assign(state, {"いまの頂点": shown(s.at), "残りの移動": shown(s.remaining)});
    else if (mode === "diameter" && s.scanStart !== undefined) state["走査の始点"] = s.scanStart;
    else if (mode === "rerooting" && s.center !== undefined) state["いまの頂点"] = s.center;
    if (s.focus && s.focus.length) state["注目"] = s.focus.join(", ");
    return state;
  }
  function coreResult(mode, s, config, tree) {
    const n = config.n;
    if (mode === "lifting") return n ? {jump: s.result, levels: s.up.length} : {note: "遷移表が空なので jump は呼べません（C++ は assert で止まります）。"};
    if (mode === "rooted") return {parent: vec(tree.parent), depth: vec(tree.depth), subtree_size: vec(tree.sub), tin: vec(tree.tin), tout: vec(tree.tout),
      preorder: vec(tree.pre), postorder: vec(tree.post), distance_from_root: vec(tree.dist), roots: vec(tree.roots)};
    if (mode === "euler") {
      const edgeIn = Array(config.edges.length).fill(-1), edgeOut = Array(config.edges.length).fill(-1);
      tree.edgeWalk.forEach((id, i) => { if (edgeIn[id] === -1) edgeIn[id] = i; else edgeOut[id] = i; });
      return {walk: vec(tree.walk), edge_walk: vec(tree.edgeWalk), first: vec(tree.first), last: vec(tree.last), edge_in: vec(edgeIn), edge_out: vec(edgeOut)};
    }
    if (mode === "lca") {
      if (!n) return {note: "頂点がありません。"};
      if (s.result === -1) return {lca: -1, jump: -1, note: "s と t は別の成分です（distance・edge_distance は assert で止まります）。"};
      const w = s.result, k = BigInt(config.k);
      return {lca: w, distance: tree.dist[config.s] + tree.dist[config.t] - 2 * tree.dist[w], edge_distance: s.path.length - 1, vertex_path: vec(s.path),
        jump: k < BigInt(s.path.length) ? s.path[Number(k)] : -1};
    }
    if (mode === "diameter") {
      if (!n) return {length: 0, endpoints: "(-1, -1)", vertices: "[]", edges: "[]"};
      const scan = M.orient({...config, root: s.path[0]}).tree;
      return {length: s.result, endpoints: `(${s.path[0]}, ${s.path[s.path.length - 1]})`, vertices: vec(s.path), edges: vec(pathEdges(scan, s.path))};
    }
    if (mode === "rerooting") return n ? {sum: vec(s.answers.map(a => a.sum)), count: vec(s.answers.map(a => a.count))} : {answer: "[]"};
    if (!n) return {dp: "[]"};
    return {dp: s.values.map(a => `{${a.white}, ${a.black}}`).join(" "), [`dp[${config.root}] の白 + 黒`]: s.values[config.root].white + s.values[config.root].black,
      "森全体（成分ごとの積）": s.result};
  }
  function coreRun(mode) {
    return input => {
      (input.edges || []).forEach((row, i) => { if (!Array.isArray(row) || row.length < 2 || row.length > 3) fail(`辺の ${i + 1} 行目は「u v」か「u v 重み」にしてください。`); });
      let trace;
      try { trace = M.run({...input, mode, k: input.k === undefined ? "0" : String(input.k)}); } catch (error) {
        const note = CPP_NOTES.find(([head]) => error.message.startsWith(head));
        fail(note ? error.message.replace(/。$/, `${note[1]}。`) : error.message);
      }
      const {config, tree, frames} = trace;
      if (mode === "lca" && BigInt(config.k) > LLONG_MAX) fail("jump の k は long long の範囲（0〜9223372036854775807）にしてください。");
      const steps = frames.map(s => ({title: s.title, detail: [s.description, s.rule ? `式：${s.rule}` : "", s.extra].filter(Boolean).join(" "), op: 0,
        state: coreState(mode, s), panels: corePanels(mode, s, config, tree), line: s.line, calls: s.calls}));
      return {steps, answers: {}, result: coreResult(mode, frames[frames.length - 1], config, tree)};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: TREE_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), run: coreRun(id), draw: drawPanels};
  }
  const CORE_EDGES = rowsField("edges", "辺：u v [重み]（無向。1 行に 1 本。辺番号は上から 0, 1, …。重みを省くと 1）", `重みは −50〜50。森（閉路のないグラフ）にしてください。${CYCLE_NOTE}`);
  const CORE_EDGES_NONNEG = rowsField("edges", "辺：u v [重み]（無向。1 行に 1 本。辺番号は上から 0, 1, …。重みを省くと 1）", "重みは 0〜50（C++ は負の重みを assert で止めます）。連結な木にしてください（森は invalid_argument）。");
  const G_BASIC = "根付き木の基本", G_DP = "木 DP", G_DECOMP = "分解と距離のクエリ", G_SHAPE = "木の形・同型", G_STT = "Static Top Tree", G_DYN = "動的な木（link・cut）";
  const T7 = [[0, 1, 2], [0, 2, 1], [1, 3, 3], [1, 4, 0], [2, 5, 4], [2, 6, 2]], DOC4 = [[0, 1], [1, 2], [1, 3]], DOC4W = [[0, 1, 2], [1, 2, 3], [1, 3, 5]];
  const FOREST7 = [[0, 1, 2], [1, 2, 3], [3, 4, 1], [4, 5, 2]];
  const CORE_MODES = [
    core("rooted", G_BASIC, {
      name: "rooted_tree", title: "根付き木（親・深さ・部分木の区間）", keywords: "rooted tree 根付き木 dfs preorder postorder tin tout 部分木 subtree_interval 深さ 親",
      fields: [nField(12), CORE_EDGES, ROOT],
      stageNote: "根から明示的なスタックで DFS し、入ったときに tin・深さ・親を、出るときに tout・部分木の大きさを決める",
      resultLabels: {parent: "parent", depth: "depth", subtree_size: "subtree_size", tin: "tin", tout: "tout", preorder: "preorder", postorder: "postorder", distance_from_root: "distance_from_root", roots: "roots"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, edges: DOC4, root: 0}},
        {name: "枝分かれした重み付きの木", input: {n: 7, edges: T7, root: 0}},
        {name: "根を葉に変える", input: {n: 7, edges: T7, root: 5}},
        {name: "森（3 成分）", input: {n: 7, edges: FOREST7, root: 3}},
      ],
      points: ["根 root の成分から始め、残りの成分は番号の小さい頂点を根にします。再帰の代わりに「頂点と、次に見る隣接の位置」をスタックに積みます。",
        "頂点に入った順が preorder で、その位置が tin[v]。v の部分木は preorder の tin[v] から tout[v] − 1 までの連続区間になります（subtree_interval(v)）。",
        "隣接リストは辺番号の順で、親への辺（parent_edge）だけを飛ばします。postorder は子が親より先に並ぶので、木 DP はこの順に計算します。",
        "depth は根からの辺の本数、distance_from_root は重みの和です。時間 O(V + E)。"],
      omissions: ["頂点は 12 個、重みは ±50 までにしています。"],
    }),
    core("euler", G_BASIC, {
      name: "euler_tour", title: "オイラーツアー（walk・edge_walk）", keywords: "euler tour オイラーツアー walk edge_walk first last edge_in edge_out 部分木 rmq",
      fields: [nField(12), CORE_EDGES, ROOT],
      stageNote: "DFS で頂点に入るたび・子から戻るたびに walk へ頂点を足し、辺は下りと上りで edge_walk に 2 回書く",
      resultLabels: {walk: "walk", edge_walk: "edge_walk", first: "first", last: "last", edge_in: "edge_in", edge_out: "edge_out"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, edges: DOC4, root: 0}},
        {name: "枝分かれした木", input: {n: 7, edges: T7, root: 0}},
        {name: "森（成分ごとに続けて書く）", input: {n: 7, edges: FOREST7, root: 0}},
      ],
      points: ["walk は頂点の列で、入ったときと子から戻ったときに頂点を書きます。成分ごとに 2 × 頂点数 − 1 項。first[v]・last[v] は v が最初・最後に現れる位置です。",
        "edge_walk は辺番号の列で、下りに edge_in[e]、上りに edge_out[e] の位置で書きます。辺ごとに 2 回なので 2E 項。",
        "部分木の集計には中の tree（RootedTree）の preorder と subtree_interval を使います。walk の区間を足すと同じ頂点を何度も数えます。",
        "walk の first[u]〜first[v] の区間で深さが最小の頂点が LCA です（RMQ と組み合わせる使い方）。時間 O(V + E)。"],
      omissions: ["頂点は 12 個までにしています。"],
    }),
    core("lca", G_BASIC, {
      name: "doubling_lca", title: "LCA（ダブリング）", keywords: "lca 最小共通祖先 lowest common ancestor doubling ダブリング jump kth_ancestor distance パス",
      fields: [nField(12), CORE_EDGES, ROOT, numField("s", "始点 s", "0〜n − 1。"), numField("t", "終点 t", "0〜n − 1。"),
        {key: "k", label: "jump(s, t, k) の k", type: "string", hint: "0 以上の整数（long long の範囲）。s から数えて k 番目（0 始まり）のパス上の頂点。"}],
      stageNote: "up[b][v]（2^b 個上の祖先）を作り、深い方を差の分だけ上げてから、祖先が違う段だけ 2 頂点を一緒に上げる", code: M.code.lca,
      resultLabels: {lca: "lca(s, t)", distance: "distance(s, t)", edge_distance: "edge_distance(s, t)", vertex_path: "vertex_path(s, t)", jump: "jump(s, t, k)", note: "注意"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, edges: DOC4W, root: 0, s: 2, t: 3, k: "1"}},
        {name: "枝分かれした木（深さが違う 2 頂点）", input: {n: 7, edges: T7, root: 0, s: 3, t: 5, k: "2"}},
        {name: "根を変える", input: {n: 7, edges: T7, root: 6, s: 3, t: 4, k: "5"}},
        {name: "別の成分（lca は −1）", input: {n: 7, edges: FOREST7, root: 0, s: 0, t: 4, k: "0"}},
      ],
      points: ["up[0] は parent、up[b][v] = up[b − 1][up[b − 1][v]]。段の数は 2^段 > n となる最小の数で、無い祖先は −1 です。",
        "lca(u, v)：深い方を深さの差だけ上げます（差を 2 進数に分けて up を使う）。同じ頂点になれば答え。違えば上の段から順に、祖先が違う段だけ 2 頂点を一緒に上げ、最後に親が LCA です。",
        "distance は distance_from_root の差、edge_distance は深さの差から求めます。jump(s, t, k) は s → t のパスの k 番目（0 始まり）で、範囲外・別の成分なら −1。",
        "前処理 O(n log n)、1 回の問い合わせ O(log n)。"],
      omissions: ["頂点は 12 個、重みは ±50 までにしています。",
        "擬似コードでは kth_ancestor を kth と短く書き、up[k − 1][−1] = −1 とみなして C++ の「−1 なら飛ばす」を省いています。図の最後の手順は lca に続けて distance・vertex_path・jump の答えも出します。"],
    }),
    core("lifting", G_BASIC, {
      name: "binary_lifting", title: "ダブリング（k 回先の遷移）", keywords: "binary lifting ダブリング doubling jump 遷移 functional graph k 回先 2 のべき",
      fields: [nField(12), numbersField("next", "遷移先 next（頂点 0 から順に。−1 は「無い」）", "n 個の −1〜n − 1 の整数。閉路があってもかまいません。"),
        numField("s", "始点 v", "0〜n − 1。"), {key: "k", label: "回数 k", type: "string", hint: "0〜18446744073709551615（uint64）。"}],
      stageNote: "up[b][v]（2^b 回先）を作り、k を 2 進数に分けて、立っているビットの段だけ進む", code: M.code.lifting,
      resultLabels: {jump: "jump(v, k)", levels: "up.size()（段の数）", note: "注意"},
      examples: [
        {name: "C++ の使用例（jump(0, 10^18)）", input: {n: 4, next: [1, 2, 0, -1], s: 0, k: "1000000000000000000"}},
        {name: "C++ の使用例（jump(3, 1) は −1）", input: {n: 4, next: [1, 2, 0, -1], s: 3, k: "1"}},
        {name: "木の親をたどる", input: {n: 7, next: [-1, 0, 0, 1, 1, 2, 2], s: 6, k: "2"}},
        {name: "閉路に入って回り続ける（k = uint64 の最大）", input: {n: 7, next: [1, 2, 0, 2, 3, 6, 5], s: 4, k: "18446744073709551615"}},
      ],
      points: ["各頂点の行き先が 1 つ（または無い）遷移を、k 回たどった先を求めます。木の親に限らず、閉路を含む遷移にも使えます。",
        "up[0] = next、up[b][v] = up[b − 1][up[b − 1][v]]（途中で −1 なら −1）。",
        "jump(v, k) は k の下のビットから見て、立っているビット b で v = up[b][v] とします。−1 になったらそこで終わり、k = 0 なら v 自身です。",
        "段の数は max_steps（既定は uint64 の最大値で 64 段）で決まり、max_steps を超える k は out_of_range。構築 O(n log max_steps)、問い合わせ O(log k)。"],
      omissions: ["頂点は 12 個までにしています。", "図は max_steps = k として、k に要る段だけを作ります（C++ の既定では 64 段を作ります）。",
        "擬似コードでは up[b − 1][−1] = −1 とみなし、C++ の「−1 なら飛ばす」を省いています。"],
    }),
    core("dp", G_DP, {
      name: "tree_dp", title: "木 DP（独立集合の数）", keywords: "tree dp 木dp 独立集合 postorder 帰りがけ merge add_vertex lift",
      fields: [nField(12), CORE_EDGES, ROOT],
      stageNote: "帰りがけ順に、子の値を lift してから merge で集め、add_vertex で頂点の値にする",
      resultLabels: {dp: "dp[v] = {白, 黒}（頂点の番号順）"},
      examples: [
        {name: "C++ の使用例（9 通り）", input: {n: 4, edges: DOC4, root: 0}},
        {name: "枝分かれした木", input: {n: 7, edges: T7, root: 0}},
        {name: "一直線（Fibonacci 数になる）", input: {n: 6, edges: [[0, 1], [1, 2], [2, 3], [3, 4], [4, 5]], root: 0}},
        {name: "森（成分ごとの積）", input: {n: 7, edges: FOREST7, root: 0}},
      ],
      points: ["tree_dp(g, identity, merge, add_vertex, lift, root) は、根 root の木を帰りがけ順に処理し、各頂点 v の値 dp[v]（根 v の部分木の値）を返します。",
        "子 c ごとに lift(dp[c], 辺) で親へ渡す形にし、identity から merge で隣接リストの順に集め、最後に add_vertex(集めた値, v) です。",
        "この図は「隣り合う 2 頂点を両方は選ばない」選び方（独立集合）を数えます：白 = v を選ばない（子は何でもよい）、黒 = v を選ぶ（子は白だけ）。",
        "C++ の使用例は S = {白, 黒}、merge = 成分ごとの積、lift = {白 + 黒, 白} です。時間 O(V) 回のコールバック。"],
      omissions: ["頂点は 12 個までにしています。数はそのまま整数で持ちます（C++ では型 S を自分で選びます）。"],
    }),
    core("rerooting", G_DP, {
      name: "rerooting", title: "全方位木 DP（距離の和）", keywords: "rerooting 全方位木dp 全方位 prefix suffix 距離の和 根の付け替え",
      fields: [nField(12), CORE_EDGES, ROOT],
      stageNote: "下向きの DP をしてから、行きがけ順に「その子以外の寄与」を prefix・suffix で作って子へ渡す",
      resultLabels: {sum: "answer[v].sum（v からの距離の和）", count: "answer[v].count（同じ成分の頂点数）"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, edges: DOC4, root: 0}},
        {name: "枝分かれした重み付きの木", input: {n: 7, edges: T7, root: 0}},
        {name: "負の重みを含む", input: {n: 7, edges: [[0, 1, 2], [0, 2, -1], [1, 3, 3], [1, 4, -2], [2, 5, 4], [2, 6, 2]], root: 0}},
        {name: "森（成分ごとに答える）", input: {n: 7, edges: FOREST7, root: 0}},
      ],
      points: ["rerooting(g, identity, merge, add_vertex, lift, root) は、すべての頂点 v について「v を根にした木 DP の値」を返します。merge は結合的で identity が単位元であれば、可換でなくてもかまいません。",
        "まず根 root で下向きの DP（tree_dp と同じ）をします。次に行きがけ順に、v の隣接リストの順で寄与 incoming を並べ（親の位置には親側からの値）、prefix と suffix を作ります。",
        "子 c（i 番目）へは prefix[i] ⊕ suffix[i + 1]（c 以外の寄与）に add_vertex と lift をかけて渡します。全部を merge したものが v の答えです。",
        "この図は {個数, 距離の和} で、lift は 距離の和 += 個数 × 重み。時間 O(V) 回のコールバック。"],
      omissions: ["頂点は 12 個、重みは ±50 までにしています。"],
    }),
    core("diameter", G_SHAPE, {
      name: "diameter", title: "木の直径（2 回の DFS）", keywords: "diameter 直径 最遠点 2 回 dfs tree_diameter endpoints",
      fields: [nField(12), CORE_EDGES_NONNEG],
      stageNote: "頂点 0 から最も遠い頂点 s を求め、s から最も遠い頂点 t までのパスが直径",
      resultLabels: {length: "length", endpoints: "endpoints", vertices: "vertices", edges: "edges"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, edges: DOC4W}},
        {name: "枝分かれした重み付きの木", input: {n: 7, edges: T7}},
        {name: "重みがすべて 0", input: {n: 5, edges: [[0, 1, 0], [1, 2, 0], [1, 3, 0], [3, 4, 0]]}},
        {name: "空の木", input: {n: 0, edges: []}},
      ],
      points: ["tree_diameter(g) は、根 0 の RootedTree の distance_from_root が最大の頂点 s（同じなら番号の小さい方）を選びます。",
        "次に s を根にした RootedTree で最大の頂点 t を選び、t から親をたどって s までのパスを作ります（vertices・edges は s 側から）。",
        "重みが負でないので、最も遠い頂点は直径の端になります。時間 O(n)。空の木は長さ 0、endpoints = (−1, −1)。"],
      omissions: ["頂点は 12 個、重みは 0〜50 にしています。"],
    }),
  ];

  // ---- 静的な木の図解（variants_model.js）・動的な木の図解（dynamic_model.js）-----------------
  function variant(id, menuGroup, def) {
    const model = VM && VM.ids.includes(id) ? VM : DM;
    return {legend: TREE_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name || id), source: code(def.source || def.name || id),
      run: input => model.run(id, input), draw: drawPanels};
  }
  const T5 = [[0, 1], [0, 2], [1, 3], [1, 4]], T8 = [[0, 1], [0, 2], [1, 3], [1, 4], [2, 5], [4, 6], [4, 7]];
  const PATH5 = [[0, 1], [1, 2], [2, 3], [3, 4]], STAR5 = [[0, 1], [0, 2], [0, 3], [0, 4]], FOREST6 = [[0, 1], [1, 2], [3, 4], [4, 5]];
  const OPS = (args, label, query = true) => ({label, args, query});
  const UV = [["u", "u"], ["v", "v"]], V = [["v", "v"]], RV = [["r", "根 r"], ["v", "v"]];
  const LINK_OPS = {link: OPS(UV, "辺を足す link(u, v)"), cut: OPS(UV, "辺を消す cut(u, v)"), connected: OPS(UV, "同じ木か connected(u, v)"), make_root: OPS(V, "根にする make_root(v)", false)};
  const LINK_NOTE = "link は別の木どうしのときだけ辺を足して true（同じ木なら何もせず false）、cut は辺があるときだけ消して true です。";
  const VARIANT_MODES = [
    variant("virtual_tree", G_BASIC, {
      title: "仮想木（指定した頂点と LCA だけの木）", keywords: "virtual tree 仮想木 auxiliary tree 圧縮 lca 指定した頂点 build",
      fields: [nField(10, 1), EDGES(), ROOT, numbersField("important", "指定する頂点 important（空白区切り）", "0〜10 個。重複してもかまいません。")],
      stageNote: "指定した頂点を tin の順に並べ、隣り合う 2 頂点の LCA を足してもう一度並べ、スタックで最も近い祖先につなぐ",
      resultLabels: {vertices: "vertices（local → 元の頂点）", parent: "parent（local）", roots: "roots（local）", edge_length: "edge_length（元の辺の数）", marked: "marked（指定した頂点か）"},
      examples: [
        {name: "C++ の使用例", input: {n: 5, edges: [[0, 1], [1, 2], [1, 3], [3, 4]], root: 0, important: [2, 4, 4]}},
        {name: "枝分かれした木で 3 頂点", input: {n: 8, edges: T8, root: 0, important: [3, 6, 5]}},
        {name: "森（成分ごとに根がある）", input: {n: 6, edges: FOREST6, root: 0, important: [2, 5, 0]}},
        {name: "指定なし", input: {n: 5, edges: T5, root: 0, important: []}},
      ],
      points: ["VirtualTree(g, root) は中で DoublingLCA を作ります。build(important) は、指定した頂点と、そのうち 2 頂点の LCA だけを残し、残した祖先どうしをつないだ木を返します。",
        "指定した頂点を tin の順に並べて重複を消し、tin で隣り合う 2 頂点の LCA を足して、もう一度 tin の順に並べます。これで必要な分かれ目がすべて入ります。",
        "tin の順に見て、スタックの上が v の祖先でない間は取り除き、残った上を v の親にします。edge_length は深さの差（縮めた元の辺の数）です。",
        "頂点が k 個なら O(k log k + k log n)。結果の番号は local ID（vertices で元の頂点に戻す）です。"],
      omissions: ["頂点は 10 個、指定する頂点は 10 個までにしています。"],
    }),
    variant("dsu_on_tree", G_DP, {
      title: "DSU on Tree（部分木ごとの色の種類数）", keywords: "dsu on tree sack 部分木 色 種類数 重い子 small to large add remove answer",
      fields: [nField(10, 1), EDGES(), ROOT, numbersField("colors", "頂点の色 colors（空白区切り。空なら頂点番号）", "空か、n 個の 0〜99 の整数。")],
      stageNote: "軽い子を先に処理して袋を空にし、重い子の袋は残したまま、軽い子の部分木と自分を足して答える",
      resultLabels: {answer: "answer[v]（v の部分木の色の種類数）", adds: "add の回数", removes: "remove の回数"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, edges: [[0, 1], [0, 2], [1, 3]], root: 0, colors: []}},
        {name: "色付きの木", input: {n: 8, edges: T8, root: 0, colors: [1, 2, 1, 3, 2, 1, 3, 2]}},
        {name: "一直線（ずっと重い子）", input: {n: 5, edges: PATH5, root: 0, colors: [1, 2, 1, 2, 1]}},
        {name: "森", input: {n: 6, edges: FOREST6, root: 3, colors: [1, 1, 2, 2, 3, 3]}},
      ],
      points: ["dsu_on_tree(tree, add, remove, answer) は、answer(v) を呼ぶ時点で「袋」に v の部分木の頂点だけが入っているようにします。",
        "重い子（部分木が最大の子。同じなら先の子）以外の子を先に処理し、そのたびに袋を空にします（remove）。最後に重い子を処理して袋を残します。",
        "そこへ軽い子の部分木の頂点と v を add してから answer(v)。v が親の軽い子なら、そのあと部分木を全部 remove します。",
        "各頂点が足されるのは O(log n) 回なので、コールバックが O(1) なら O(n log n)。再帰は使わず、イベントのスタックで処理します。"],
      omissions: ["頂点は 10 個までにしています。色の種類数を数える answer を例にしています。"],
    }),
    variant("heavy_light_decomposition", G_DECOMP, {
      title: "HL 分解（heavy path と pos の区間）", keywords: "heavy light decomposition hld hl分解 重軽分解 heavy path pos 区間 パス 部分木 lca path_segments subtree_interval",
      fields: [nField(10, 1), EDGES(), ROOT],
      ops: {path: OPS(UV, "パスの区間 path_segments(u, v)"), path_edges: OPS(UV, "辺の値のパスの区間 path_segments(u, v, true)"),
        lca: OPS(UV, "lca(u, v)"), subtree: OPS(V, "部分木の区間 subtree_interval(v)")},
      addHint: "操作は 10 個までです。path・path_edges で u と v が別の成分なら C++ は assert で止まります（lca は −1）。",
      stageNote: "重い子（部分木が最大の子）を先にたどる DFS で pos を振ると、heavy path と部分木が pos の連続区間になる",
      resultLabels: {pos: "pos", head: "head（heavy path の先頭）", heavy: "heavy（重い子。無ければ −1）"},
      examples: [
        {name: "C++ の使用例", input: {n: 5, edges: [[0, 1], [1, 2], [1, 3], [3, 4]], root: 0, ops: [["path", 0, 4], ["subtree", 1], ["path", 2, 4], ["lca", 2, 4]]}},
        {name: "枝分かれした木でパスと部分木", input: {n: 8, edges: T8, root: 0, ops: [["path", 3, 7], ["path_edges", 3, 7], ["lca", 3, 7], ["subtree", 1]]}},
        {name: "一直線（heavy path が 1 本）", input: {n: 5, edges: PATH5, root: 0, ops: [["path", 4, 0], ["subtree", 2]]}},
        {name: "森（別の成分）", input: {n: 6, edges: FOREST6, root: 0, ops: [["lca", 1, 4], ["path", 2, 0], ["subtree", 3]]}},
      ],
      points: ["各頂点の子のうち部分木が最も大きい子（同じなら隣接リストで先の子）を重い子、残りを軽い子と呼びます。重い辺だけをたどる道が heavy path です。",
        "重い子を先にたどる DFS の順に pos を振ると、heavy path は pos の連続区間に、v の部分木は [pos[v], pos[v] + size[v]) になります。配列の上のデータ構造（セグメント木・BIT）がそのまま使えます。",
        "path_segments(u, v) は、head が深い側を heavy path の先頭の親へ上げながら区間を集めます。軽い辺を通るたびに部分木の大きさが 2 倍以上になるので、区間は O(log n) 個です。",
        "区間は u から v へ進む順で、reversed = true の区間は pos が減る向きにたどります（非可換な演算のため）。edge_values = true なら辺の値を子の位置に置き、LCA の位置を除きます。",
        "構築 O(n)、path_segments・lca は O(log n)。"],
      omissions: ["頂点は 10 個、操作は 10 個までにしています。辺の重みは使いません。"],
    }),
    variant("centroid_decomposition", G_DECOMP, {
      title: "重心分解（重心を取り除いて成分を分ける）", keywords: "centroid decomposition 重心分解 重心 centroid 分割統治 level component_size parent tree_centroids",
      fields: [nField(10, 1), EDGES()],
      stageNote: "成分の重心（取り除くと残りがすべて半分以下になる頂点）を選んで取り除き、残った成分ごとに繰り返す",
      resultLabels: {parent: "parent（重心分解木の親）", level: "level（重心分解木の深さ）", component_size: "component_size（重心になったときの成分の大きさ）", roots: "roots"},
      examples: [
        {name: "C++ の使用例（パス 0–6）", input: {n: 7, edges: [[0, 1], [1, 2], [2, 3], [3, 4], [4, 5], [5, 6]]}},
        {name: "枝分かれした木", input: {n: 8, edges: T8}},
        {name: "星型（中心が重心）", input: {n: 5, edges: STAR5}},
        {name: "森（成分ごとに根の重心）", input: {n: 6, edges: FOREST6}},
      ],
      points: ["重心は、取り除いたときに残る部分がどれも成分の半分以下になる頂点です。どの木にも 1 個か 2 個あります。",
        "CentroidDecomposition は、タスク (start, 親の重心) をスタックから取り出し、取り除いていない頂点だけを BFS でたどって成分を集め、BFS の順で最初に条件を満たす頂点を重心にします。",
        "重心を取り除くと、残りの成分はどれも元の半分以下です。そのため重心分解木の深さ（level）は ⌊log₂ n⌋ 以下で、どの頂点も O(log n) 個の重心の成分に入ります。",
        "距離に関する問い合わせ（Contour Query・距離分布など）は、v から parent をたどって、重心ごとの記録を足し合わせます。構築 O(n log n)。"],
      omissions: ["頂点は 10 個までにしています。辺の重みは使いません。"],
    }),
    variant("rerooted_subtree", G_DECOMP, {
      title: "根を変えたときの部分木（HLD の区間）", keywords: "rerooted subtree 根の変更 部分木 hld heavy light decomposition 区間 pos",
      fields: [nField(10, 1), EDGES(), numField("root", "HLD を作る根 root", "0〜n − 1。")],
      ops: {intervals: OPS(RV, "rerooted_subtree_intervals(hld, r, v)")},
      addHint: "操作は 10 個までです。r と v が別の成分なら C++ は invalid_argument を投げます。",
      stageNote: "固定した HLD のまま、根 r で見た v の部分木を pos の高々 2 区間に直す",
      resultLabels: {pos: "hld.pos", head: "hld.head"},
      examples: [
        {name: "C++ の使用例", input: {n: 5, edges: T5, root: 0, ops: [["intervals", 3, 1]]}},
        {name: "r が v の部分木の外・中・同じ", input: {n: 8, edges: T8, root: 0, ops: [["intervals", 0, 4], ["intervals", 6, 1], ["intervals", 6, 0], ["intervals", 3, 3]]}},
        {name: "森（別の成分は例外）", input: {n: 6, edges: FOREST6, root: 0, ops: [["intervals", 1, 2], ["intervals", 4, 1]]}},
      ],
      points: ["HLD（重い子を先にたどる DFS）の pos では、どの頂点の部分木も連続区間 [pos[v], pos[v] + size[v]) です。",
        "r = v なら成分全体。v が（固定の根で）r の祖先でなければ、いつもの v の部分木の 1 区間です。",
        "v が r の祖先なら、v から r へ向かう最初の子 c の部分木を、成分全体から除いた 1〜2 区間です。c は head をたどって r から登って探します。",
        "HLD の構築 O(n)、問い合わせ O(log n)。区間は pos の昇順で、空の区間は返しません。"],
      omissions: ["頂点は 10 個、操作は 10 個までにしています。"],
    }),
    variant("contour_query", G_DECOMP, {
      title: "Contour Query（距離帯の和・距離帯への加算）", keywords: "contour query 距離 重心分解 centroid decomposition 距離帯 fenwick bit 範囲",
      fields: [choiceField("kind", "種類", [["sum", "点に足して距離帯の和 ContourQuery"], ["add", "距離帯に足して点の値 ContourAddPointGet"]]), nField(10, 1), EDGES()],
      ops: {add: OPS(V.concat([["x", "x"]]), "点に足す add(v, x)（ContourQuery）", false), set: OPS(V.concat([["x", "x"]]), "点の値を変える set(v, x)（ContourQuery）", false),
        get: OPS(V, "点の値 get(v)"), sum: OPS([["v", "v"], ["l", "l"], ["r", "r"]], "距離が l 以上 r 未満の和 sum(v, l, r)（ContourQuery）"),
        range_add: OPS([["v", "v"], ["l", "l"], ["r", "r"], ["x", "x"]], "距離が l 以上 r 未満に足す add(v, l, r, x)（ContourAddPointGet）", false)},
      addHint: "操作は 10 個までです。種類が sum なら add・set・get・sum、add なら range_add・get が使えます。",
      stageNote: "重心分解して各頂点に「重心・距離・枝」の記録を持ち、重心ごとの距離の BIT から、同じ枝の分を引く",
      resultLabels: {records: "記録の数（頂点ごとの重心の祖先の合計）"},
      examples: [
        {name: "C++ の使用例", input: {kind: "sum", n: 3, edges: [[0, 1], [1, 2]], ops: [["add", 0, 5], ["add", 2, 7], ["sum", 1, 1, 2]]}},
        {name: "枝分かれした木で距離帯の和", input: {kind: "sum", n: 8, edges: T8, ops: [["set", 3, 4], ["set", 6, 2], ["add", 5, 7], ["sum", 0, 2, 3], ["sum", 1, 0, 2], ["get", 6]]}},
        {name: "距離帯に足す（ContourAddPointGet）", input: {kind: "add", n: 5, edges: PATH5, ops: [["range_add", 2, 1, 3, 10], ["get", 0], ["get", 2], ["get", 4]]}},
      ],
      points: ["頂点 v から距離が l 以上 r 未満の頂点だけを相手に、点の値の和（ContourQuery）や、点への加算（ContourAddPointGet）を O(log² n) で行います。",
        "重心分解し、各頂点は「重心の祖先 c、c からの距離、c のどの枝にいるか」の記録を O(log n) 個持ちます。重心ごとに距離を添字にした BIT と、枝ごとの BIT を持ちます。",
        "v と同じ重心 c を通る頂点 u の距離は dist(v, c) + dist(c, u)。c の BIT で距離 l − dist(v, c) 以上 r − dist(v, c) 未満を足し、v と同じ枝の分は枝の BIT で引きます（同じ枝の頂点は c を通らない）。",
        "加算版は差分の BIT にして、get で前から和を取ります。"],
      omissions: ["頂点は 10 個、操作は 10 個までにしています。辺の重みは使いません（距離は辺の数）。"],
    }),
    variant("tree_distance_distribution", G_DECOMP, {
      title: "木の距離分布（重心分解と畳み込み）", keywords: "tree distance distribution 距離分布 頂点対 重心分解 畳み込み convolution",
      fields: [nField(10), EDGES()],
      stageNote: "重心ごとに深さの頻度列を自分自身と畳み込み、同じ枝どうしの分を引いて、距離ごとの頂点対の数を足す",
      resultLabels: {answer: "戻り値（answer[d] = 距離 d の頂点対の数）"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1], [1, 2]]}},
        {name: "星型", input: {n: 5, edges: STAR5}},
        {name: "枝分かれした木", input: {n: 8, edges: T8}},
      ],
      points: ["answer[d] は距離（辺の数）がちょうど d の頂点の組 {u, v}（u ≠ v）の数です。長さは n で、answer[0] = 0。",
        "重心 c について、c の成分の頂点の深さの頻度列 A を作ると、A * A（畳み込み）は「c を通るかもしれない」組の距離の分布です。同じ枝の中の組は c を通らないので、枝ごとの頻度列の畳み込みを引きます。",
        "順序付きの組を数えるので、最後に 2 で割ります。重心分解の各段で長さの和が O(n) なので、全体で O(n log² n)（畳み込みに NTT を使う場合）。"],
      omissions: ["頂点は 10 個までにしています。図では畳み込みを素朴に計算します。"],
    }),
    variant("tree_center", G_SHAPE, {
      title: "木の中心（離心度が最小の頂点）", keywords: "tree center 中心 離心度 eccentricity 半径 radius 直径 中点 weighted_tree_center",
      fields: [choiceField("kind", "種類", [["unweighted", "重みを使わない tree_center"], ["weighted", "重み付き weighted_tree_center"]]), nField(10), WEDGES(9, -99, "weighted では負の重みは invalid_argument です。")],
      stageNote: "直径の両端 s・t を求め、各頂点の離心度 max(dist(s, v), dist(t, v)) が最小の頂点を選ぶ",
      resultLabels: {radius: "radius", vertices: "vertices", vertex_radius: "vertex_radius", radius_twice: "radius_twice", vertex: "vertex", edge_id: "edge_id", from: "from", to: "to", offset_twice: "offset_twice"},
      examples: [
        {name: "C++ の使用例（重みを使わない）", input: {kind: "unweighted", n: 3, edges: [[0, 1, 2], [1, 2, 5]]}},
        {name: "C++ の使用例（重み付き：中点は辺の中）", input: {kind: "weighted", n: 3, edges: [[0, 1, 2], [1, 2, 5]]}},
        {name: "中心が 2 つ（一直線 4 頂点）", input: {kind: "unweighted", n: 4, edges: [[0, 1, 1], [1, 2, 1], [2, 3, 1]]}},
        {name: "重み 0 で全部が中心", input: {kind: "weighted", n: 4, edges: [[0, 1, 0], [0, 2, 0], [0, 3, 0]]}},
        {name: "空の木", input: {kind: "weighted", n: 0, edges: []}},
      ],
      points: ["頂点 v の離心度は、v から最も遠い頂点までの距離です。木では max(dist(s, v), dist(t, v))（s・t は直径の両端）に等しくなります。",
        "tree_center は重みを無視し、中心は直径の真ん中の 1 頂点か 2 頂点です。radius は辺の数の半径です。",
        "weighted_tree_center は、頂点に限った中心をすべて（vertices、離心度 vertex_radius）と、直径の中点の位置（頂点 vertex か、辺 edge_id の from から offset_twice / 2 の点）を返します。半径は radius_twice / 2。",
        "時間 O(n)。森・閉路は invalid_argument、空の木は空の結果です。"],
      omissions: ["頂点は 10 個、重みは ±99 までにしています（weighted は 0 以上）。浮動小数点の重みは扱いません。"],
    }),
    variant("tree_hash", G_SHAPE, {
      title: "木のハッシュ（根付き・根なし）", keywords: "tree hash 木のハッシュ 同型 rooted unrooted 重心 splitmix64 二重 mod",
      fields: [choiceField("kind", "種類", [["rooted", "根付き rooted_tree_hash"], ["unrooted", "根なし unrooted_tree_hash"]]), nField(10), EDGES(), numField("root", "根 root（根付きのみ）", "0〜n − 1。根なしでは使いません。")],
      stageNote: "帰りがけ順に、高さ h の頂点の値を ∏ (salt[h] + 子の値) で作る（子の順に依らない）。根なしは重心を根にする",
      resultLabels: {hash: "hash", height: "height", roots: "roots", centers: "重心（根にした頂点）"},
      examples: [
        {name: "C++ の使用例（根付き：葉 1 と 2 は同じ値）", input: {kind: "rooted", n: 3, edges: [[0, 1], [0, 2]], root: 0}},
        {name: "C++ の使用例（根なし）", input: {kind: "unrooted", n: 3, edges: [[0, 1], [0, 2]], root: 0}},
        {name: "同じ形の部分木", input: {kind: "rooted", n: 7, edges: [[0, 1], [0, 2], [1, 3], [1, 4], [2, 5], [2, 6]], root: 0}},
        {name: "重心が 2 つ（一直線 4 頂点）", input: {kind: "unrooted", n: 4, edges: [[0, 1], [1, 2], [2, 3]], root: 0}},
      ],
      points: ["根付き：葉は (1, 1)。高さ h（一番深い子孫までの辺の数）の頂点は value = ∏ (salt[h] + 子の value) を 2 つの素数 mod で計算し、size（部分木の頂点数）と組にします。",
        "子の値の積なので、子の順や頂点の番号に依りません。salt[h] は seed から splitmix64 で作る乱数で、同じ seed の値どうしだけを比べます。",
        "根なし：重心（取り除くと残りの成分がどれも n / 2 以下）を根にした根付きハッシュです。重心が 2 つなら、2 つの値の小さい方を選びます。",
        "時間 O(n)。違う木で値が一致する確率は小さいですが 0 ではありません。"],
      omissions: ["頂点は 10 個までにしています。seed は C++ の既定値です。"],
    }),
    variant("tree_isomorphism", G_SHAPE, {
      title: "木の同型判定（AHU）と対応の復元", keywords: "tree isomorphism 木の同型 ahu 重心 canonical 正規形 mapping",
      fields: [nField(8, 0, "木 A の頂点数 n"), rowsField("edges", "木 A の辺：u v（1 行に 1 本）", `連結な木にしてください（森は invalid_argument）。${CYCLE_NOTE}`),
        numField("m", "木 B の頂点数 m", "0〜8。"), rowsField("edges_b", "木 B の辺：u v（1 行に 1 本）", "連結な木にしてください。")],
      stageNote: "重心を根にして、子のコード列を並べ替えた組に番号を振り（AHU）、根のコードが一致すれば同型。対応は上から組み合わせる",
      resultLabels: {isomorphic: "isomorphic", mapping: "mapping（A の頂点 → B の頂点）"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1], [1, 2]], m: 3, edges_b: [[2, 0], [0, 1]]}},
        {name: "形が違う（同じ頂点数）", input: {n: 4, edges: [[0, 1], [1, 2], [2, 3]], m: 4, edges_b: [[0, 1], [0, 2], [0, 3]]}},
        {name: "重心が 2 つの木", input: {n: 6, edges: [[0, 1], [1, 2], [2, 3], [1, 4], [2, 5]], m: 6, edges_b: [[3, 0], [0, 5], [5, 1], [0, 2], [5, 4]]}},
        {name: "空どうし", input: {n: 0, edges: [], m: 0, edges_b: []}},
      ],
      points: ["2 つの木が、頂点の番号を付け替えて同じになるかを判定し、同型なら mapping[a] = b の対応を 1 つ返します。",
        "木ごとに重心（1 つか 2 つ）を根にします。帰りがけ順に、子のコードを昇順に並べた列を辞書（std::map）で番号にして、その頂点のコードにします（AHU）。",
        "A の重心と B の重心の組み合わせでコードが一致すれば同型です。対応は根から、同じコードの子どうしを順に組にして作ります。",
        "頂点数が違えばすぐ false。時間 O(n log n)。"],
      omissions: ["頂点はそれぞれ 8 個までにしています。"],
    }),
    variant("prufer_code", G_SHAPE, {
      title: "Prüfer Code（木と列の変換）", keywords: "prufer code プリューファー コード cayley 符号化 復号 encode decode 葉",
      fields: [choiceField("kind", "向き", [["encode", "木 → 列 prufer_encode"], ["decode", "列 → 木 prufer_decode"]]), nField(10, 0),
        EDGES(), numbersField("code", "符号 code（decode で使う。空白区切り）", "長さ max(0, n − 2)、値は 0〜n − 1。")],
      stageNote: "番号が最小の葉を取り除き、その隣を書き出すことを n − 2 回くり返す（復号は「出てくる回数 + 1」を次数にして同じことをする）",
      resultLabels: {code: "prufer_encode(g)", edges: "prufer_decode(n, code) の辺（足した順）"},
      examples: [
        {name: "C++ の使用例（decode）", input: {kind: "decode", n: 5, edges: [], code: [3, 3, 1]}},
        {name: "C++ の使用例を戻す（encode）", input: {kind: "encode", n: 5, edges: [[0, 3], [2, 3], [3, 1], [1, 4]], code: []}},
        {name: "n = 2（符号は空）", input: {kind: "decode", n: 2, edges: [], code: []}},
        {name: "星型（中心が n − 2 回）", input: {kind: "encode", n: 5, edges: STAR5, code: []}},
      ],
      points: ["頂点 0〜n − 1 のラベル付きの木と、長さ n − 2 の列（各値 0〜n − 1）は 1 対 1 に対応します（木は n^(n−2) 個：Cayley の公式）。",
        "符号化：番号が最小の葉を取り除き、その隣の頂点を書き出します。隣の次数が 1 になれば葉の候補に入れます。最後に 2 頂点が残ります。",
        "復号：頂点 v の次数を「列に出てくる回数 + 1」とし、列を前から読んで、最小の葉と読んだ頂点を辺で結びます。最後に残った 2 頂点を結びます。",
        "最小の葉を優先度付きキューで持ち、どちらも O(n log n)。n ≤ 0 や長さ・値の範囲の誤り、森・閉路は invalid_argument。"],
      omissions: ["頂点は 10 個までにしています。"],
    }),
    variant("static_top_tree", G_STT, {
      title: "Static Top Tree（頂点の値の更新と成分の和）", keywords: "static top tree 静的 トップツリー compress rake hld 平衡 木dp 更新",
      fields: [nField(8, 1), EDGES(7), ROOT, numbersField("values", "頂点の値 values（空白区切り）", "n 個の −99〜99 の整数。")],
      ops: {set_vertex: OPS(V.concat([["x", "x"]]), "頂点の値を変える set_vertex(v, x)", false), component_prod: OPS(V, "成分の値 component_prod(v)")},
      addHint: "操作は 10 個までです。",
      stageNote: "HLD の heavy path を compress、軽い子を edge と rake で平衡な二分木にまとめ、更新は葉から根までの節点だけ計算し直す",
      resultLabels: {nodes: "節点の数", roots: "成分ごとの根の節点"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1], [1, 2]], root: 0, values: [1, 2, 3], ops: [["set_vertex", 1, 5], ["component_prod", 0]]}},
        {name: "枝分かれした木", input: {n: 8, edges: T8, root: 0, values: [1, 2, 3, 4, 5, 6, 7, 8], ops: [["component_prod", 0], ["set_vertex", 6, 10], ["component_prod", 3]]}},
        {name: "森", input: {n: 6, edges: FOREST6, root: 3, values: [1, 2, 3, 4, 5, 6], ops: [["component_prod", 0], ["component_prod", 5]]}},
      ],
      points: ["木 DP を「パス（heavy path）を縦につなぐ compress」と「軽い子をまとめる rake」の式の木にします。節点は vertex・edge・rake・compress の 4 種類です。",
        "HLD の heavy path ごとに頂点を並べ、部分木の大きさで平衡に分けて compress でつなぎます。軽い子の path は edge で点（Point）にし、rake で平衡にまとめて頂点の左に付けます。",
        "式の木の高さは O(log n) なので、set_vertex は頂点の節点から根まで pull し直すだけで O(log n)。component_prod は成分の根の節点の値です。",
        "この図の Spec は「頂点の値の和」です。C++ は Spec（vertex・rake・compress など）を差し替えて、ほかの木 DP にも使えます。"],
      omissions: ["頂点は 8 個、操作は 10 個までにしています。Spec は和に固定しています。"],
    }),
    variant("dynamic_rerooting", G_STT, {
      title: "動的な全方位木 DP（距離の重み付き和）", keywords: "dynamic rerooting 動的 全方位木dp static top tree 距離の和 文脈 context 更新",
      fields: [nField(8, 1), WEDGES(7, -99), numbersField("values", "頂点の重さ values（空白区切り）", "n 個の 0〜99 の整数。")],
      ops: {query: OPS(V, "v を根にした答え query(v)"), set_vertex: OPS(V.concat([["x", "重さ x"]]), "重さを変える set_vertex(v, x)", false),
        set_edge_cost: OPS([["id", "辺の番号 id"], ["w", "重み w"]], "辺の重みを変える set_edge_cost(id, w)", false)},
      addHint: "操作は 10 個までです。",
      stageNote: "Static Top Tree（根 0）の節点に Path を持ち、query(v) は根から v の節点まで、v の外側の寄与（文脈）を積み上げる",
      resultLabels: {nodes: "節点の数"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1, 2], [1, 2, 3]], values: [1, 1, 1], ops: [["query", 0], ["set_vertex", 2, 2], ["query", 1]]}},
        {name: "辺の重みを変える", input: {n: 6, edges: [[0, 1, 1], [0, 2, 2], [1, 3, 1], [1, 4, 3], [2, 5, 1]], values: [1, 1, 1, 1, 1, 1], ops: [["query", 3], ["set_edge_cost", 1, 5], ["query", 3], ["query", 5]]}},
      ],
      points: ["DynamicTreeDistanceSum は、query(v) = Σ 重さ[u] × dist(v, u)（同じ成分の u）を、頂点の重さ・辺の重みの更新のあとでも O(log n) で答えます。",
        "Path は {頂点数, 重さの和 mass, 上端からの距離和, 下端からの距離和} です。compress では上下をつなぎ、片方の距離和に「長さ × もう片方の mass」を足します。",
        "query(v) は根の節点から v の節点まで下りながら、v を含まない側の Path を「上の文脈」「下の文脈」に足していきます。最後に v の節点の Path と文脈を合わせます。",
        "更新は Static Top Tree と同じく、葉から根まで pull し直すだけです。"],
      omissions: ["頂点は 8 個、操作は 10 個までにしています。Spec は距離の和に固定しています。"],
    }),
    variant("dynamic_tree_diameter", G_STT, {
      title: "動的な木の直径（辺の重みの更新）", keywords: "dynamic tree diameter 動的 直径 static top tree 辺の重み 更新 最遠点",
      fields: [nField(8, 1), WEDGES(7, 0, "負の重みは invalid_argument です。")],
      ops: {set_edge: OPS([["id", "辺の番号 id"], ["w", "重み w"]], "辺の重みを変える set_edge(id, w)"), diameter: OPS([], "直径 diameter()"), component_diameter: OPS(V, "v の成分の直径 component_diameter(v)")},
      addHint: "操作は 10 個までです。答えは「長さ (first, second)」と書きます。",
      stageNote: "各節点に、上端・下端から一番遠い頂点と、中の直径を持ち、compress・rake で組み合わせる",
      resultLabels: {nodes: "節点の数"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, edges: [[0, 1, 2], [1, 2, 3]], ops: [["set_edge", 0, 7], ["diameter"]]}},
        {name: "森で成分ごとの直径", input: {n: 7, edges: [[0, 1, 2], [1, 2, 1], [1, 3, 4], [4, 5, 3], [5, 6, 3]], ops: [["diameter"], ["component_diameter", 2], ["set_edge", 4, 0], ["diameter"]]}},
        {name: "負の重みは例外", input: {n: 3, edges: [[0, 1, 1], [1, 2, 1]], ops: [["set_edge", 1, -1], ["diameter"]]}},
      ],
      points: ["DynamicTreeDiameter は、辺の重み（0 以上）を変えながら、森全体の直径 diameter() と成分ごとの直径 component_diameter(v) を O(log n) で答えます。",
        "Path は {長さ, 上端から一番遠い頂点, 下端から一番遠い頂点, 中の直径}、Point は {高さ, 中の直径} です。つなぐときは、両側の最遠点を結ぶ候補と中の直径の大きい方を取ります。",
        "距離が同じなら番号の小さい頂点、直径の長さが同じなら端点の組 (first, second) の小さい方を選ぶので、答えは一通りに決まります。",
        "set_edge の負の重みは invalid_argument で、値は変わりません。"],
      omissions: ["頂点は 8 個、操作は 10 個までにしています。"],
    }),
    variant("link_cut_tree", G_DYN, {
      title: "Link-Cut Tree（パスの積）", keywords: "link cut tree リンクカット 動的木 splay access evert make_root path_prod kth_on_path 非可換",
      fields: [choiceField("monoid", "モノイド", [["concat", "文字列の連結（非可換）"], ["sum", "整数の和"]]),
        {key: "values", label: "頂点の値 values（空白区切り。個数が頂点数）", type: "strings", hint: "1〜8 個。連結は 3 文字以内の文字列、和は −99〜99 の整数。"}],
      ops: {...LINK_OPS, set: OPS([["v", "v"], ["x", "x", "string"]], "値を変える set(v, x)", false), get: OPS(V, "値 get(v)"),
        path_prod: OPS(UV, "パスの積 path_prod(u, v)"), kth_on_path: OPS([["u", "u"], ["v", "v"], ["k", "k"]], "パスの k 番目 kth_on_path(u, v, k)")},
      addHint: `操作は 10 個までです。${LINK_NOTE}`,
      stageNote: "access(v) で根から v までのパスを 1 本の splay 木にし、make_root は反転の印でパスの向きを逆にする",
      resultLabels: {n: "頂点数"},
      examples: [
        {name: "C++ の使用例（文字列の連結）", input: {monoid: "concat", values: ["a", "b", "c"], ops: [["link", 0, 1], ["link", 1, 2], ["path_prod", 2, 0], ["cut", 1, 2], ["connected", 0, 2]]}},
        {name: "C++ の使用例（和）", input: {monoid: "sum", values: ["1", "2", "3"], ops: [["link", 0, 1], ["link", 1, 2], ["path_prod", 0, 2], ["cut", 1, 2], ["connected", 0, 2]]}},
        {name: "根を変えて k 番目を求める", input: {monoid: "concat", values: ["a", "b", "c", "d", "e"], ops: [["link", 0, 1], ["link", 1, 2], ["link", 1, 3], ["link", 3, 4], ["link", 0, 4], ["path_prod", 2, 4], ["make_root", 4], ["kth_on_path", 2, 4, 3], ["cut", 1, 3], ["kth_on_path", 2, 4, 1]]}},
      ],
      points: ["森を、パスごとの splay 木（補助木）の集まりで表します。補助木の中は「根に近い順」が左から右で、補助木の根は path-parent（点線）で上のパスの頂点を指します。",
        "access(v)：v から上へ、splay しては右の子を付け替え、根から v までを 1 本の補助木にします。make_root(v)（evert）は access(v) のあと反転の印 reverse を付け、パスの向きを逆にします。",
        "path_prod(u, v) は make_root(u)・access(v) のあとの v の補助木の積です。順向き forward と逆向き backward の両方を持つので、文字列の連結のような非可換なモノイドでも正しい向きで掛けます。",
        `どの操作も償却 O(log n)。${LINK_NOTE}別の木の path_prod は nullopt、kth_on_path は −1 です。`],
      omissions: ["頂点は 8 個、操作は 10 個までにしています。連結の値は 3 文字以内にしています（空文字列は入力できません）。"],
    }),
    variant("euler_tour_tree", G_DYN, {
      title: "Euler Tour Tree（成分の和）", keywords: "euler tour tree オイラーツアー木 ett treap 動的木 link cut 成分 component_prod component_size",
      fields: [nField(6, 1), numbersField("values", "頂点の値 values（空白区切り）", "n 個の −99〜99 の整数。")],
      ops: {...LINK_OPS, set: OPS(V.concat([["x", "x"]]), "値を変える set(v, x)", false), get: OPS(V, "値 get(v)"),
        component_prod: OPS(V, "成分の和 component_prod(v)"), component_size: OPS(V, "成分の頂点数 component_size(v)")},
      addHint: `操作は 10 個までです。${LINK_NOTE}`,
      stageNote: "木を「頂点と、辺の 2 つの向き」を並べたオイラーツアーの列として treap に持ち、link・cut を列の切り貼りにする",
      resultLabels: {n: "頂点数", allocated_nodes: "使った節点の数（頂点 + 辺の向き）"},
      examples: [
        {name: "C++ の使用例", input: {n: 3, values: [1, 2, 3], ops: [["link", 0, 1], ["link", 1, 2], ["component_prod", 2], ["cut", 0, 1], ["component_prod", 2]]}},
        {name: "根の付け替えと値の更新", input: {n: 5, values: [1, 2, 3, 4, 5], ops: [["link", 0, 1], ["link", 1, 2], ["link", 3, 4], ["make_root", 2], ["set", 0, 10], ["component_size", 0], ["component_prod", 1], ["link", 2, 3], ["connected", 0, 4]]}},
      ],
      points: ["成分ごとに、オイラーツアーの列（頂点 v と、辺 u→v・v→u の節点）を 1 つの treap（優先度付きの平衡二分木）で持ちます。",
        "make_root(v)（reroot）は、列を v の直前で切って前後を入れ替えます。link(u, v) は両方を根にしてから「u の列 + u→v + v の列 + v→u」とつなぎます。",
        "cut(u, v) は u→v と v→u の位置で列を 3 つに切り、間（v 側の部分木）を外して残りの前後をつなぎます。",
        "成分の和・頂点数は treap の根の集計で、どの操作も期待 O(log n)。優先度は C++ と同じ splitmix64 の乱数です。"],
      omissions: ["頂点は 6 個、操作は 10 個までにしています。"],
    }),
    variant("dynamic_top_tree", G_DYN, {
      title: "Dynamic Top Tree（距離の重み付き和）", keywords: "dynamic top tree 動的 トップツリー link cut expose rake compress 距離の和 木dp",
      fields: [nField(8, 1), numbersField("values", "頂点の重さ values（空白区切り）", "n 個の 0〜99 の整数。")],
      ops: {...LINK_OPS, set_vertex: OPS(V.concat([["x", "重さ x"]]), "重さを変える set_vertex(v, x)", false), get_vertex: OPS(V, "重さ get_vertex(v)"),
        path_cluster: OPS(UV, "パスの値 path_cluster(u, v)"), component_cluster: OPS(V, "成分の値 component_cluster(v)"), subtree_cluster: OPS(RV, "根 r で見た v の部分木 subtree_cluster(r, v)")},
      addHint: `操作は 10 個までです。${LINK_NOTE}`,
      stageNote: "heavy path を splay（compress）、軽い子を rake の splay にまとめ、expose で調べたいパスを heavy path にする",
      resultLabels: {n: "頂点数"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, values: [1, 2, 3, 4], ops: [["link", 0, 1], ["link", 1, 2], ["link", 1, 3], ["component_cluster", 0], ["cut", 1, 3], ["link", 2, 3], ["component_cluster", 0], ["subtree_cluster", 0, 2]]}},
        {name: "パスと部分木の値", input: {n: 5, values: [1, 1, 1, 1, 1], ops: [["link", 0, 1], ["link", 1, 2], ["link", 2, 3], ["link", 2, 4], ["path_cluster", 0, 3], ["set_vertex", 4, 5], ["component_cluster", 0], ["subtree_cluster", 0, 2]]}},
      ],
      points: ["Link-Cut Tree の補助木（heavy path の splay）に、軽い子の部分木をまとめる rake の splay を加えたものです。どの節点も「そこから下の部分木全体」の値を持ちます。",
        "expose(v) で根から v までを heavy path にします（途中の軽い子は rake 側へ移す）。evert（make_root）は反転の印で向きを逆にします。",
        "この図の DistanceSumTreeDP では Path = {頂点数, 重さの和, 上端からの距離和, 下端からの距離和} で、component_cluster(r) の「上」が Σ 重さ × r からの距離です。",
        `どの操作も償却 O(log n)。${LINK_NOTE}`],
      omissions: ["頂点は 8 個、操作は 10 個までにしています。Spec は距離の和に固定しています。"],
    }),
    variant("lazy_top_tree", G_DYN, {
      title: "Lazy Top Tree（パス・部分木への作用）", keywords: "lazy top tree 遅延 トップツリー 作用 affine パス 部分木 hlazy llazy",
      fields: [nField(8, 1), numbersField("values", "頂点の値 values（空白区切り）", "n 個の −99〜99 の整数。")],
      ops: {...LINK_OPS, set_vertex: OPS(V.concat([["x", "x"]]), "値を変える set_vertex(v, x)", false), get_vertex: OPS(V, "値 get_vertex(v)"),
        path_apply: OPS([["u", "u"], ["v", "v"], ["a", "a"], ["b", "b"]], "パスに x ↦ a·x + b path_apply(u, v, {a, b})"),
        subtree_apply: OPS([["r", "根 r"], ["v", "v"], ["a", "a"], ["b", "b"]], "部分木に x ↦ a·x + b subtree_apply(r, v, {a, b})"),
        component_apply: OPS([["v", "v"], ["a", "a"], ["b", "b"]], "成分に x ↦ a·x + b component_apply(v, {a, b})", false),
        path_cluster: OPS(UV, "パスの値 path_cluster(u, v)"), component_cluster: OPS(V, "成分の値 component_cluster(v)"), subtree_cluster: OPS(RV, "部分木の値 subtree_cluster(r, v)")},
      addHint: `操作は 10 個までです。a は −9〜9、b は −99〜99。${LINK_NOTE}`,
      stageNote: "パス（spine）への作用は hlazy、ぶら下がる部分木（off）への作用は llazy として節点に溜め、下りるときに伝える",
      resultLabels: {n: "頂点数"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, values: [1, 2, 3, 4], ops: [["link", 0, 1], ["link", 1, 2], ["link", 1, 3], ["path_apply", 0, 2, 2, 1], ["subtree_apply", 0, 1, 0, 5], ["path_cluster", 0, 2], ["cut", 1, 3], ["link", 0, 3], ["component_cluster", 0]]}},
        {name: "成分に作用してから部分木に作用", input: {n: 5, values: [1, 2, 3, 4, 5], ops: [["link", 0, 1], ["link", 0, 2], ["link", 2, 3], ["link", 2, 4], ["component_apply", 0, 2, 0], ["path_cluster", 1, 3], ["subtree_apply", 1, 2, 1, 10], ["component_cluster", 4]]}},
      ],
      points: ["Dynamic Top Tree の各節点に、パスの値 spine と、そこにぶら下がる部分木の値 off を持たせ、作用（ここでは x ↦ a·x + b を区間の和に）を遅延して伝えます。",
        "path_apply(u, v, f)：evert(u)・expose(v) で u–v を heavy path にし、その spine にだけ f を溜めます（hlazy）。",
        "subtree_apply(r, v, f)：evert(r)・expose(v) のあと親側を一時的に外し、v の部分木の spine と off の両方に f を溜めます（off 側は llazy）。",
        `path_cluster の spine.sum がパスの頂点の和、component_cluster の spine + off が成分の和です。どの操作も償却 O(log n)。${LINK_NOTE}`],
      omissions: ["頂点は 8 個、操作は 10 個までにしています。作用は x ↦ a·x + b に固定しています。"],
    }),
    variant("dynamic_subtree_aggregate", G_DYN, {
      title: "動的な部分木の集約（加算と和）", keywords: "dynamic subtree aggregate 部分木 加算 和 lazy top tree 動的 根付き",
      fields: [nField(8, 1), numbersField("values", "頂点の値 values（空白区切り）", "n 個の −99〜99 の整数。")],
      ops: {...LINK_OPS, set: OPS(V.concat([["x", "x"]]), "値を変える set(v, x)", false), get: OPS(V, "値 get(v)"),
        subtree_prod: OPS(RV, "部分木の和 subtree_prod(r, v)"), subtree_apply: OPS(RV.concat([["x", "x"]]), "部分木に足す subtree_apply(r, v, x)"),
        component_prod: OPS(V, "成分の和 component_prod(v)"), component_apply: OPS(V.concat([["x", "x"]]), "成分に足す component_apply(v, x)", false),
        path_prod: OPS(UV, "パスの和 path_prod(u, v)"), path_apply: OPS(UV.concat([["x", "x"]]), "パスに足す path_apply(u, v, x)")},
      addHint: `操作は 10 個までです。足す値は −99〜99。${LINK_NOTE}`,
      stageNote: "Lazy Top Tree を「区間に足す・区間の和」の作用で包み、根 r で見た v の部分木を evert(r)・expose(v) で取り出す",
      resultLabels: {n: "頂点数"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, values: [1, 2, 3, 4], ops: [["link", 0, 1], ["link", 1, 2], ["link", 1, 3], ["subtree_apply", 0, 1, 10], ["subtree_prod", 0, 1], ["cut", 1, 3], ["link", 0, 3], ["subtree_prod", 3, 0], ["path_prod", 2, 3]]}},
        {name: "根を変えると部分木も変わる", input: {n: 5, values: [1, 1, 1, 1, 1], ops: [["link", 0, 1], ["link", 1, 2], ["link", 1, 3], ["link", 3, 4], ["subtree_prod", 0, 1], ["subtree_prod", 4, 1], ["path_apply", 2, 4, 5], ["component_prod", 0]]}},
      ],
      points: ["DynamicSubtreeAggregate は Lazy Top Tree を AddSumAction（区間に足す・区間の和）で包んだもので、根を毎回指定して部分木・パス・成分に足したり和を求めたりします。",
        "subtree_prod(r, v) は「r を根にしたときの v の部分木」の和です。同じ v でも r によって部分木が変わります（r が v の下にあれば、v の上側が部分木になる）。",
        "subtree_apply・path_apply は別の木なら false、成功で true。component_apply は戻り値がありません。",
        `どの操作も償却 O(log n)。${LINK_NOTE}`],
      omissions: ["頂点は 8 個、操作は 10 個までにしています。"],
    }),
    variant("fully_dynamic_tree_dp", G_DYN, {
      title: "完全動的木 DP（重み付き独立集合）", keywords: "fully dynamic tree dp 完全動的 木dp 独立集合 top tree 行列 mod 998244353",
      fields: [nField(8, 1), numbersField("values", "頂点の重み values（空白区切り）", "n 個の 0〜99 の整数。")],
      ops: {...LINK_OPS, set_vertex: OPS(V.concat([["x", "重み x"]]), "重みを変える set_vertex(v, x)", false), get_vertex: OPS(V, "重み get_vertex(v)"),
        query: OPS(V, "v の成分の値 query(v)"), subtree_query: OPS(RV, "根 r で見た v の部分木の値 subtree_query(r, v)")},
      addHint: `操作は 10 個までです。${LINK_NOTE}`,
      stageNote: "Path を「上端・下端を選ぶか」の 2 × 2 行列にして、compress を行列の積にする",
      resultLabels: {n: "頂点数"},
      examples: [
        {name: "C++ の使用例", input: {n: 4, values: [1, 1, 1, 1], ops: [["link", 0, 1], ["link", 1, 2], ["link", 1, 3], ["query", 0], ["cut", 1, 3], ["link", 2, 3], ["query", 3], ["set_vertex", 1, 0], ["query", 0]]}},
        {name: "重みを付けて根を変える", input: {n: 5, values: [1, 2, 1, 1, 3], ops: [["link", 0, 1], ["link", 1, 2], ["link", 1, 3], ["link", 3, 4], ["query", 0], ["subtree_query", 0, 3], ["make_root", 4], ["query", 2]]}},
      ],
      points: ["独立集合（隣り合う 2 頂点を両方は選ばない頂点の集合）の、選んだ頂点の重みの積の和を mod 998244353 で求めます。重み 1 なら個数、重み 0 の頂点は選べません。",
        "Point = {any（根を選んでも選ばなくてもよい）, white（根を選ばない）}、Path = 上端・下端の状態ごとの 2 × 2 行列です。compress は行列の積、rake は Point の成分ごとの積です。",
        "query(r) は evert(r) した根の Path から読みます。subtree_query(r, v) は根 r で見た v の部分木だけの値です（別の木なら nullopt）。",
        `どの操作も償却 O(log n)。${LINK_NOTE}`],
      omissions: ["頂点は 8 個、操作は 10 個までにしています。"],
    }),
  ].filter(m => (VM && VM.ids.includes(m.id)) || (DM && DM.ids.includes(m.id)));
  for (const m of VARIANT_MODES) if (DM && DM.ids.includes(m.id)) m.legend = DYNAMIC_LEGEND;

  // メニューの並び（分野の中で、基本から応用へ）
  const ORDER = ["rooted", "euler", "lca", "lifting", "virtual_tree",
    "dp", "rerooting", "dsu_on_tree",
    "heavy_light_decomposition", "rerooted_subtree", "centroid_decomposition", "contour_query", "tree_distance_distribution",
    "diameter", "tree_center", "tree_hash", "tree_isomorphism", "prufer_code",
    "static_top_tree", "dynamic_rerooting", "dynamic_tree_diameter",
    "link_cut_tree", "euler_tour_tree", "dynamic_top_tree", "lazy_top_tree", "dynamic_subtree_aggregate", "fully_dynamic_tree_dp"];
  const all = [...CORE_MODES, ...VARIANT_MODES], byId = new Map(all.map(m => [m.id, m]));
  const modes = [...ORDER.filter(id => byId.has(id)).map(id => byId.get(id)), ...all.filter(m => !ORDER.includes(m.id))];

  Viewer.start({folder: "tree", category: "tree", categoryName: "木", groupId: "graphs", groupName: "グラフ・木", defaultMode: "rooted", modes});
})();
