/* 組合せ最適化（combinatorial_optimization）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 割当・マッチング・最小費用流の 4 件は assignment_model.js（COAssign）、マトロイドの 7 件は matroid_model.js（COMatroid）、
 * 線形計画・整数計画・分数計画・劣モジュラの 6 件は lp_model.js（COLinear。有理数と平面の図は ../computational_geometry/kernel.js）。
 * どのモデルも C++ ドライバとの乱択の突き合わせで、値・オラクルの呼び出し回数・例外の種類が一致することを確かめている。
 * 二部マッチング（bipartite_matching.hpp）は graph_flow の Hopcroft–Karp を読み込むだけなので、graph_flow の図解へ転送する。
 */
/* global Viewer, Figures, COAssign, COMatroid, COLinear */
(function () {
  "use strict";
  // 旧ページの #モード（assignment・matching・bipartite・flow）を新しい名前へ
  const OLD = {assignment: "assignment_problem", matching: "general_matching", flow: "min_cost_flow"};
  const oldId = location.hash.slice(1).split("&")[0];
  if (oldId === "bipartite") { location.replace("../graph_flow/index.html#matching"); return; }
  if (OLD[oldId]) history.replaceState(null, "", `#${OLD[oldId]}`);

  const F = Figures;
  const range = n => Array.from({length: n}, (_, i) => i);
  const code = name => `../../combinatorial_optimization/${name}.hpp`;
  const coreDoc = name => `../../docs/combinatorial_optimization/${name}.md`, extDoc = name => `../../docs/optimization_extensions/${name}.md`;

  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [], empty = text => target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, text)));
      if (panel.graph) {
        const g = panel.graph;
        if (!g.n) { empty(panel.empty || "頂点がありません。"); continue; }
        const oldSub = old && old.graph && old.graph.n === g.n && old.graph.sub ? old.graph.sub : null;
        const classes = range(g.n).map(v => [g.classes && g.classes[v], oldSub && g.sub && String(oldSub[v]) !== String(g.sub[v]) ? "changed" : ""].filter(Boolean).join(" "));
        F.graph(target, {n: g.n, edges: g.edges, undirected: !g.directed, circle: !!g.directed && !g.columns, columns: g.columns, labels: g.labels || range(g.n).map(String),
          sublabels: g.sub, topLabels: g.top, activeVertices: g.active || [], activeEdges: g.activeEdges || [], nodeClasses: classes}, null, {title: panel.title});
      } else if (panel.geo) F.geo(target, {...panel.geo, title: panel.title, empty: panel.empty || "図形がありません。"});
      else if (panel.strip) {
        if (!panel.strip.length) empty(panel.empty || "要素がありません。");
        else F.strip(target, {values: panel.strip, prev: old && old.strip, active: i => hot.includes(i), title: panel.title,
          label: i => (panel.labels ? panel.labels[i] : i), state: i => (panel.states ? panel.states[i] || "" : "")});
      } else if (panel.grid) {
        if (!panel.grid.length || !panel.grid[0].length) empty(panel.empty || "行列が空です。");
        else F.grid(target, {rows: panel.grid, prev: old && old.grid, active: (r, c) => hot.some(([a, b]) => a === r && b === c), title: panel.title,
          rowLabel: r => (panel.rowLabels ? panel.rowLabels[r] : r), colLabel: c => (panel.colLabels ? panel.colLabels[c] : c)});
      } else if (panel.columns) {
        if (!panel.rows.length) empty(panel.empty || "まだありません。");
        else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
      }
    }
  }
  const LEGEND = [["now", "この手順で注目する頂点・辺・行"], ["changed", "選んだ辺・割り当て・変わった値"]];
  const MODELS = {assign: () => COAssign, matroid: () => COMatroid, linear: () => COLinear};
  const mode = (id, model, menuGroup, doc, source, def) => ({legend: LEGEND, ...def, id, menuGroup, doc, source: code(source),
    run: input => MODELS[model]().run(id, input), draw: drawPanels});
  const str = (key, label, hint) => ({key, label, type: "string", hint});
  const matrix = (key, label, hint) => ({key, label, type: "matrix", hint});
  const lines = (key, label, hint) => ({key, label, type: "lines", hint});
  const choice = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  // 例の値を、欄から読み直したときと同じ形にする（matrix は行ごとの文字列の配列、lines は 1 語の行だけなら文字列の配列）
  const MX = text => (text ? text.split(";").map(r => r.trim().split(/\s+/)) : []);
  const LN = text => { const rows = text ? text.split(";").map(r => r.trim().split(/[\s,]+/)) : []; return rows.every(r => r.length === 1) ? rows.map(r => r[0]) : rows; };

  const G1 = "割当・マッチング・フロー", G2 = "マトロイド", G3 = "線形計画・整数計画", G4 = "劣モジュラ関数";
  const MATROID_HINT = "uniform k ／ partition グループ… / 容量… ／ graphic 頂点数 / u-v u-v …（要素 i は i 番目のグループ・辺）";
  const ORACLE = "C++ のオラクルは任意の関数（独立性を返す bool 関数）です。図では一様・分割・グラフ的マトロイドを文で書いて渡します。";
  const RAT = "BigRational（多倍長の有理数）は BigInt の分数で同じ値を計算します。図では係数の絶対値を 10^6 以下にしています。";

  const modes = [
    // ================================ 割当・マッチング・フロー ================================
    mode("hungarian", "assign", G1, coreDoc("hungarian"), "hungarian", {
      title: "ハンガリアン法 hungarian（割当問題）", keywords: "hungarian ハンガリアン 割当問題 assignment potential 双対 reduced cost slack 最小費用 二部マッチング",
      fields: [matrix("matrix", "費用行列（1 行に 1 行ぶん、x は使えない組）", "5 行 × 6 列まで。long long の整数。行 ≤ 列 でないと割り当てられません（nullopt）。")],
      stageNote: "reduced cost = 費用 − u[行] − v[列] ≥ 0 を保ち、行を 1 つずつ交互路で割り当てる",
      resultLabels: {result: "結果", cost: "費用の和", row_to_column: "row_to_column", column_to_row: "column_to_row", row_potential: "u（行）", column_potential: "v（列）"},
      examples: [{name: "C++ の使用例（3 × 3）", input: {matrix: MX("4 1 3;2 0 5;3 2 2")}},
        {name: "長方形（2 行 × 3 列）と負の費用", input: {matrix: MX("-5 -1 0;-2 -9 -3")}},
        {name: "使えない組 x がある", input: {matrix: MX("1 x 3;x 2 x;4 x 6")}},
        {name: "全部の行を割り当てられない（nullopt）", input: {matrix: MX("1 x;2 x")}},
        {name: "答えが long long を超える（overflow_error）", input: {matrix: MX("9223372036854775807 x;x 9223372036854775807")}}],
      points: ["行ごとに、まだ割り当てていない列への最短の交互路を、slack（訪れた行からの最小の reduced cost）を使って Dijkstra のように探します。O(n²m)。",
        "最小の slack Δ だけ、訪れた行の u に足し訪れた列の v から引くと、選んだ組の reduced cost が 0 になり、割り当て済みの組は 0 のままです。",
        "答えの u・v は双対の解（割り当てた組で 費用 = u + v、ほかは 費用 ≥ u + v）です。x の組は使えず、行の全部が x なら nullopt を返します。"],
      omissions: ["C++ の途中の計算は __int128 で、図は BigInt で計算します。答えの費用が long long に入らないときだけ overflow_error になります。"],
    }),
    mode("assignment_problem", "assign", G1, coreDoc("assignment_problem"), "assignment_problem", {
      title: "割当問題 AssignmentProblem（最小化・最大化）", keywords: "assignment problem 割当問題 maximize minimize 最大化 set_cost forbid 禁止 hungarian",
      fields: [matrix("matrix", "費用（x はまだ set_cost していない・forbid した組）", "5 行 × 6 列まで。long long の整数。"),
        choice("objective", "目的", [["minimize", "minimize（費用の和を最小）"], ["maximize", "maximize（重みの和を最大）"]])],
      stageNote: "最大化は費用の符号を反転して、ハンガリアン法で最小化する",
      resultLabels: {result: "結果", cost: "費用の和", row_to_column: "row_to_column", column_to_row: "column_to_row", row_potential: "u（行）", column_potential: "v（列）"},
      examples: [{name: "C++ の使用例（最小化）", input: {matrix: MX("5 8 x;7 x 4"), objective: "minimize"}},
        {name: "C++ の使用例（最大化）", input: {matrix: MX("5 8 x;7 x 4"), objective: "maximize"}},
        {name: "C++ の使用例（行 0 を forbid すると nullopt）", input: {matrix: MX("x x x;7 x 4"), objective: "minimize"}},
        {name: "負の重みで最大化", input: {matrix: MX("-3 -1 -4;-1 -5 -9;-2 -6 -5"), objective: "maximize"}}],
      points: ["AssignmentProblem(rows, columns) の組はすべて禁止から始まり、set_cost(row, column, cost) で使えるようにし、forbid で禁止に戻します。",
        "solve(objective) は毎回、全部の行の割り当てを最初から計算します。maximize は費用の符号を反転して最小化し、potential の符号を戻して返します。",
        "全部の行を別々の列へ割り当てられないときは nullopt です。"],
      omissions: ["図では set_cost・forbid の呼び出しの代わりに、最後の費用の表（x は禁止）を入れます。"],
    }),
    mode("general_matching", "assign", G1, coreDoc("general_matching"), "general_matching", {
      title: "一般グラフの最大マッチング GeneralMatching（Edmonds）", keywords: "general matching 一般グラフ 最大マッチング edmonds blossom 花 奇閉路 縮約 交互木 増加路",
      fields: [str("n", "頂点数", "0〜12"), matrix("edges", "辺（1 行に「u v」）", "24 本まで。自己ループは無視し、同じ組の辺は 1 本にまとめます。")],
      stageNote: "自由な頂点から交互木を幅優先で作り、奇閉路（blossom）は base にまとめて探索を続ける",
      resultLabels: {cardinality: "組の数", pairs: "pairs", mate: "mate（−1 は相手なし）"},
      examples: [{name: "C++ の使用例（三角形とひげ）", input: {n: "4", edges: MX("0 1;1 2;2 0;2 3")}},
        {name: "blossom を縮約して増加路を見つける", input: {n: "6", edges: MX("0 1;1 2;2 3;3 4;4 0;4 5")}},
        {name: "入れ子の blossom", input: {n: "10", edges: MX("0 1;1 2;2 0;2 3;3 4;4 5;5 6;6 2;0 7;4 8;6 9")}},
        {name: "つながっていないグラフ", input: {n: "6", edges: MX("0 1;2 3;3 4;4 2")}},
        {name: "頂点の範囲外（out_of_range）", input: {n: "3", edges: MX("0 1;1 3")}}],
      points: ["根から外側・内側を交互に付けた交互木を作ります。外側どうしを結ぶ辺は奇閉路（blossom）なので、共通の祖先を base にして閉路全体を外側として扱います。",
        "自由な頂点に着いたら、parent をたどって路上のマッチする辺としない辺を入れ替え、組の数を 1 増やします。O(V³)。",
        "pairs は小さい端点を先に、端点の昇順に並べます。"],
      omissions: ["C++ の add_edge は 1 本ずつですが、図では辺の一覧をまとめて入れます。"],
    }),
    mode("min_cost_flow", "assign", G1, coreDoc("min_cost_flow"), "min_cost_flow", {
      title: "最小費用流 MinCostFlow（flow・slope）", keywords: "min cost flow 最小費用流 potential dijkstra bellman ford 負の費用 負閉路 slope 折れ線 逐次最短路",
      fields: [str("n", "頂点数", "0〜10"), matrix("edges", "辺（1 行に「from to 容量 費用」）", "16 本まで。容量は 0 以上、費用は負でもよい（long long）。"),
        str("source", "始点 s", ""), str("sink", "終点 t", ""), str("limit", "流量の上限", "空なら上限なし（Cap の最大値）。負は invalid_argument。"),
        choice("method", "呼び出し", [["flow", "flow(s, t, limit)：流量と費用"], ["slope", "slope(s, t, limit)：流量と費用の折れ線"]])],
      stageNote: "potential h で reduced cost = 費用 + h[from] − h[to] ≥ 0 にして、Dijkstra で最短路を流す",
      resultLabels: {flow: "流量", cost: "費用", slope: "折れ線（流量:費用）", edge_flows: "辺の流量"},
      examples: [{name: "C++ の使用例（slope）", input: {n: "4", edges: MX("0 1 2 -1;1 3 2 3;0 2 1 1;2 3 1 4"), source: "0", sink: "3", limit: "", method: "slope"}},
        {name: "C++ の使用例（上限 1 で flow）", input: {n: "4", edges: MX("0 1 2 -1;1 3 2 3;0 2 1 1;2 3 1 4"), source: "0", sink: "3", limit: "1", method: "flow"}},
        {name: "逆辺で流し直す", input: {n: "6", edges: MX("0 1 1 0;0 2 1 0;1 3 1 0;1 4 1 1;2 3 1 1;2 4 1 100;3 5 1 0;4 5 1 0"), source: "0", sink: "5", limit: "", method: "flow"}},
        {name: "負の閉路（domain_error）", input: {n: "3", edges: MX("0 2 1 0;1 2 1 -2;2 1 1 1"), source: "0", sink: "2", limit: "", method: "flow"}},
        {name: "始点 = 終点（invalid_argument）", input: {n: "2", edges: MX("0 1 1 1"), source: "1", sink: "1", limit: "", method: "flow"}}],
      points: ["負の費用の辺があるときだけ、最初に Bellman–Ford で potential を作ります。仮想の始点から全頂点へ費用 0 の辺があるとみなすので、つながっていない部分の負の閉路も domain_error で拒否します。",
        "以降は reduced cost が負にならないので、Dijkstra（二分ヒープ）で最短路を探し、ボトルネックの量を流して potential に距離を足します。",
        "flow は追加で流した量と費用を返し、終点・始点は reset_flow まで固定です。slope は (0, 0) から始まる折れ線で、1 単位あたりの費用が同じ増加はまとめます。"],
      omissions: ["C++ では flow を何回も呼んで続きを流せます（reset_flow まで）。図は 1 回の呼び出しを最初から計算します。",
        "途中の計算は C++ が __int128、図は BigInt です。費用の和が long long を超えると、どちらも overflow_error です。"],
    }),

    // ================================ マトロイド ================================
    mode("matroid_intersection", "matroid", G2, coreDoc("matroid_intersection"), "matroid_intersection", {
      title: "マトロイド交差 matroid_intersection", keywords: "matroid intersection マトロイド交差 交換グラフ 増加路 bfs 独立性オラクル 共通独立集合 partition graphic uniform",
      fields: [str("n", "要素数 n", "0〜12。要素は 0〜n−1。"), str("first", "M₁", MATROID_HINT), str("second", "M₂", MATROID_HINT)],
      stageNote: "交換グラフで、I+e ∈ M₁ の要素から I+e ∈ M₂ の要素への最短路を探して入れ替える",
      resultLabels: {selected: "選んだ要素", size: "個数", oracle_calls: "オラクルの呼び出し"},
      examples: [{name: "C++ の使用例（2 個まで × 偶数は 1 個まで）", input: {n: "4", first: "uniform 2", second: "partition 0 1 0 1 / 1 4"}},
        {name: "全域森 × 色ごとに 1 本（交換が要る）", input: {n: "5", first: "graphic 4 / 0-1 1-2 2-3 3-0 0-2", second: "partition 0 0 1 1 2 / 1 1 1"}},
        {name: "二部マッチング（左・右の分割マトロイド）", input: {n: "5", first: "partition 0 0 1 1 2 / 1 1 1", second: "partition 0 1 0 2 1 / 1 1 1"}},
        {name: "空集合が独立でない（invalid_argument）", input: {n: "3", first: "uniform -1", second: "uniform 2"}}],
      points: ["I の外の要素 e について I+e ∈ M₁ なら始点、I+e ∈ M₂ なら終点です。I の中の x とは、I−x+e ∈ M₂ なら e → x、I−x+e ∈ M₁ なら x → e の辺を張ります。",
        "始点から終点への最短の路（幅優先）に沿って要素を入れ替えると、両方で独立なまま 1 個増えます。路がなければ最大です。",
        "オラクルの呼び出しは O(r n²) 回です（r は答えの大きさ）。"],
      omissions: [ORACLE],
    }),
    mode("graphic_matroid", "matroid", G2, coreDoc("graphic_matroid"), "graphic_matroid", {
      title: "グラフ的マトロイド GraphicMatroid", keywords: "graphic matroid グラフ的マトロイド 森 閉路 forest union find independent",
      fields: [str("vertices", "頂点数", "0〜12"), str("edges", "辺（u-v を空白区切り、要素 i は i 本目）", "12 本まで"),
        lines("queries", "調べる集合（1 行に要素の番号、空集合は -）", "6 個まで")],
      stageNote: "辺を 1 本ずつ union-find で併合し、同じ木の 2 点を結ぶ辺が来たら閉路（従属）",
      resultLabels: {answers: "independent の答え"},
      examples: [{name: "C++ の使用例（三角形）", input: {vertices: "3", edges: "0-1 1-2 2-0", queries: LN("0 1;0 1 2")}},
        {name: "多重辺と自己ループ", input: {vertices: "3", edges: "0-1 0-1 2-2 1-2", queries: LN("0 1;0 3;2;-")}},
        {name: "存在しない辺（out_of_range）", input: {vertices: "3", edges: "0-1 1-2", queries: LN("0 5")}}],
      points: ["辺の集合が独立 ⇔ 閉路を含まない（森）です。rank は頂点数 − 連結成分の数です。",
        "union-find で辺を順に足し、両端がすでに同じ木なら閉路なので false を返します（残りの辺は調べません）。",
        "自己ループはそれだけで閉路なので、どの独立集合にも入りません。"],
      omissions: ["C++ の独立性の判定は毎回 union-find を作り直します（集合の大きさ k に対して O(V + k α)）。"],
    }),
    mode("partition_matroid", "matroid", G2, coreDoc("partition_matroid"), "partition_matroid", {
      title: "分割マトロイド PartitionMatroid", keywords: "partition matroid 分割マトロイド グループ 容量 capacity independent",
      fields: [str("groups", "要素のグループ（空白区切り）", "12 個まで"), str("capacities", "グループの容量（空白区切り）", "0 以上（負は invalid_argument）"),
        lines("queries", "調べる集合（1 行に要素の番号、空集合は -）", "6 個まで")],
      stageNote: "グループごとに選んだ数を数え、容量を超えたら従属",
      resultLabels: {answers: "independent の答え"},
      examples: [{name: "C++ の使用例", input: {groups: "0 0 1", capacities: "1 2", queries: LN("0 2;0 1")}},
        {name: "同じ要素が 2 回（false）", input: {groups: "0 1 1", capacities: "1 2", queries: LN("1 1;1 2;-")}},
        {name: "容量が負（invalid_argument）", input: {groups: "0 0", capacities: "-1", queries: LN("0")}}],
      points: ["要素はどれか 1 つのグループに属し、集合が独立 ⇔ どのグループでも選んだ数が容量以下、です。",
        "同じ要素が 2 回ある列は集合ではないので false を返します。範囲外の要素は out_of_range です。",
        "二部マッチングは、左の頂点ごと・右の頂点ごとに容量 1 の 2 つの分割マトロイドの交差です。"],
      omissions: ["C++ に要素の数の上限はありません（INT_MAX 個を超えると length_error）。図では要素を 12 個、調べる集合を 6 個までにしています。"],
    }),
    mode("maximum_weight_independent_set", "matroid", G2, coreDoc("maximum_weight_independent_set"), "maximum_weight_independent_set", {
      title: "最大重み独立集合（マトロイドの貪欲・グラフの分枝限定）", keywords: "maximum weight independent set 最大重み独立集合 貪欲 greedy マトロイド 分枝限定 branch and bound グラフ",
      fields: [choice("kind", "種類", [["matroid", "マトロイド（maximum_weight_matroid_independent_set）"], ["graph", "無向グラフ（maximum_weight_independent_set）"]]),
        str("weights", "重み（空白区切り）", "マトロイドは 12 個、グラフは頂点数ぶん。long long。"), str("matroid", "マトロイド（種類が matroid のとき）", MATROID_HINT),
        str("n", "頂点数（種類が graph のとき）", "0〜12"), matrix("edges", "辺（種類が graph のとき、1 行に「u v」）", "24 本まで。自己ループのある頂点は選べません。")],
      stageNote: "マトロイドは重みの大きい順の貪欲法、一般のグラフは分枝限定法（最悪は指数時間）",
      resultLabels: {weight: "重みの和", selected: "選んだ要素"},
      examples: [{name: "C++ の使用例（分割マトロイド）", input: {kind: "matroid", weights: "2 5 3", matroid: "partition 0 0 1 / 1 1", n: "0", edges: []}},
        {name: "グラフ的マトロイド（最大重み全域森）", input: {kind: "matroid", weights: "4 1 3 2 5", matroid: "graphic 4 / 0-1 1-2 2-0 2-3 3-0", n: "0", edges: []}},
        {name: "五角形の頂点", input: {kind: "graph", weights: "3 2 4 1 5", matroid: "uniform 0", n: "5", edges: MX("0 1;1 2;2 3;3 4;4 0")}},
        {name: "負の重みと自己ループ", input: {kind: "graph", weights: "4 -1 6 3", matroid: "uniform 0", n: "4", edges: MX("0 1;1 2;2 2;2 3")}},
        {name: "空集合が独立でない（invalid_argument）", input: {kind: "matroid", weights: "1 2", matroid: "uniform -1", n: "0", edges: []}}],
      points: ["マトロイドでは、重みの大きい順（同じなら番号の小さい順）に、足しても独立なら選ぶ貪欲法が最適です。重みが 0 以下の要素は選びません。",
        "一般の無向グラフ（隣り合わない頂点の集合）は NP 困難なので、64 頂点までを分枝限定法で厳密に解きます。残りの候補の重みの和を上界にして枝を刈ります。",
        "分ける頂点は、残りの候補で次数が最大の頂点です。候補がどれも隣り合わなければ全部選びます。"],
      omissions: [ORACLE, "グラフの図は探索した節点のうち最初の 80 個だけを手順にします。"],
    }),
    mode("linear_matroid_parity", "matroid", G2, coreDoc("linear_matroid_parity"), "linear_matroid_parity", {
      title: "線形マトロイドパリティ linear_matroid_parity", keywords: "linear matroid parity マトロイドパリティ lovasz 交代行列 rank monte carlo 乱択 一次独立 ベクトルの組",
      fields: [lines("pairs", "ベクトルの組（1 行に「u の成分 | v の成分」）", "8 組・6 次元まで。整数（法で割った余りを使う）。"),
        choice("method", "方法", [["randomized", "linear_matroid_parity（Lovász の乱択）"], ["exact", "linear_matroid_parity_exact（全探索）"]]),
        choice("modulus", "法（テンプレート引数 Mod）", [["998244353", "998244353（既定）"], ["7", "7"], ["5", "5"], ["3", "3"], ["2", "2"]]),
        str("trials", "試行回数（randomized）", "0〜8。0 は invalid_argument。"), str("seed", "seed（randomized）", "既定 20261018")],
      stageNote: "交代行列 Σ xₖ(uₖvₖᵀ − vₖuₖᵀ) の rank / 2 が、選べる組の最大個数（確率 1 に近く）",
      resultLabels: {selected: "選んだ組", size: "組の数"},
      examples: [{name: "C++ の使用例（独立な 2 組）", input: {pairs: LN("1 0 0 0 | 0 1 0 0;0 0 1 0 | 0 0 0 1"), method: "randomized", modulus: "998244353", trials: "4", seed: "20261018"}},
        {name: "3 組から 2 組（乱択）", input: {pairs: LN("1 0 0 0 | 0 1 0 0;1 1 0 0 | 0 0 1 0;0 0 1 0 | 0 0 0 1"), method: "randomized", modulus: "998244353", trials: "4", seed: "20261018"}},
        {name: "同じ入力を全探索で", input: {pairs: LN("1 0 0 0 | 0 1 0 0;1 1 0 0 | 0 0 1 0;0 0 1 0 | 0 0 0 1"), method: "exact", modulus: "998244353", trials: "4", seed: "20261018"}},
        {name: "法 2 では従属になる", input: {pairs: LN("1 1 0 | 1 0 1;1 0 1 | 0 1 1"), method: "exact", modulus: "2", trials: "4", seed: "20261018"}},
        {name: "次元が違う（invalid_argument）", input: {pairs: LN("1 0 | 0 1;1 0 0 | 0 1 0"), method: "randomized", modulus: "998244353", trials: "4", seed: "20261018"}}],
      points: ["組 (uₖ, vₖ) を選ぶと 2 本のベクトルが入ります。選んだ全部のベクトルが一次独立になる、組の最大個数を求めます（マッチングとマトロイド交差の共通の一般化）。",
        "乱択版は、乱数 xₖ を掛けた交代行列の rank が 2 ×（最大個数）になる（確率 1 に近い）ことを使い、組を 1 つずつ外して rank が下がる組を残します。返す集合が一次独立なことは必ず確かめます。",
        "全部の試行が外れても、最初に作った貪欲な集合を返します。seed は固定なので結果は毎回同じです。全探索版は O(2^m poly(d, m)) です。"],
      omissions: ["乱数は C++ と同じ SplitMix64（heuristic_search/random.hpp）を BigInt で再現しています。"],
    }),
    mode("matroid_union", "matroid", G2, extDoc("matroid_union"), "matroid_union", {
      title: "マトロイド和・分割 matroid_union / matroid_partition", keywords: "matroid union matroid partition マトロイド和 分割 割り当て 交換 bfs 増加路 アーボリシティ",
      fields: [str("n", "要素数 n", "0〜12"), lines("matroids", "マトロイド（1 行に 1 つ）", `4 個まで。${MATROID_HINT}`)],
      stageNote: "未割り当ての要素から、空きのあるマトロイドまでの最短の交換の路を探して割り当て直す",
      resultLabels: {cardinality: "割り当てた数", complete: "complete", sets: "各マトロイドの集合", oracle_calls: "オラクルの呼び出し"},
      examples: [{name: "C++ の使用例（2 つの分割マトロイド）", input: {n: "5", matroids: LN("partition 0 0 1 1 1 / 1 2;partition 0 0 1 1 1 / 1 1")}},
        {name: "辺を 2 つの全域森に分ける", input: {n: "6", matroids: LN("graphic 4 / 0-1 1-2 2-3 3-0 0-2 1-3;graphic 4 / 0-1 1-2 2-3 3-0 0-2 1-3")}},
        {name: "割り当てきれない（complete = false）", input: {n: "4", matroids: LN("uniform 1;uniform 2")}}],
      points: ["要素を各マトロイドの独立集合へ分けて割り当て、割り当てる個数を最大にします（matroid_partition は同じ関数）。",
        "未割り当ての要素から幅優先で探し、マトロイド j に入れられればそこへ入れます。入れられなければ、j の要素と入れ替えられる（その要素を押し出す）辺をたどります。",
        "見つかった路に沿って、押し出された要素を次のマトロイドへ順に移します。"],
      omissions: [ORACLE],
    }),
    mode("weighted_matroid_intersection", "matroid", G2, extDoc("weighted_matroid_intersection"), "weighted_matroid_intersection", {
      title: "重み付きマトロイド交差 weighted_matroid_intersection", keywords: "weighted matroid intersection 重み付きマトロイド交差 最大重み 交換グラフ bellman ford 最短路 by_size",
      fields: [str("weights", "重み（空白区切り、要素 i の重み）", "10 個まで。long long、負でもよい。"), str("first", "M₁", MATROID_HINT), str("second", "M₂", MATROID_HINT)],
      stageNote: "入れる要素に −w、出す要素に +w の長さ。長さ（同じなら辺の数）が最小の増加路で 1 個ずつ増やす",
      resultLabels: {weight: "重みの和の最大", selected: "選んだ要素", by_size: "要素数ごとの最大（0 個から）", oracle_calls: "オラクルの呼び出し"},
      examples: [{name: "C++ の使用例（2 × 2 の分割マトロイド）", input: {weights: "8 7 6 1", first: "partition 0 0 1 1 / 1 1", second: "partition 0 1 0 1 / 1 1"}},
        {name: "負の重み（1 個のときが最大）", input: {weights: "5 -3 -4 2", first: "partition 0 0 1 1 / 1 1", second: "partition 0 1 0 1 / 1 1"}},
        {name: "最大重みの全域森 × 色の制約", input: {weights: "4 3 5 1 2", first: "graphic 4 / 0-1 1-2 2-3 3-0 0-2", second: "partition 0 0 1 1 2 / 1 1 1"}}],
      points: ["要素数 k の共通の独立集合で重みが最大のものを、k = 0, 1, 2, … の順に求めます（by_size）。答えはその中で重みが最大のもの（同じなら要素の多い方）です。",
        "交換グラフに長さ（入れる要素 −w、出す要素 +w）を付け、Bellman–Ford で長さ（同じなら辺の数）が最小の路を選びます。",
        "負の閉路ができるのはオラクルがマトロイドでないときだけで、C++ は logic_error を投げます。"],
      omissions: [ORACLE],
    }),

    // ================================ 線形計画・整数計画 ================================
    mode("linear_program", "linear", G3, extDoc("linear_program"), "linear_program", {
      title: "線形計画 linear_program（二段階単体法）", keywords: "linear program 線形計画 simplex 単体法 二段階 bland 人工変数 双対 farkas 非有界 ray free_linear_program",
      fields: [matrix("A", "A（1 行に制約 1 本の係数）", "5 本・4 変数まで。整数・分数（a/b）・小数。"), str("b", "b（空白区切り）", "制約の数だけ"), str("c", "c（最大化する目的の係数）", "変数の数だけ"),
        choice("variables", "変数", [["nonnegative", "x ≥ 0（linear_program）"], ["free", "符号自由（free_linear_program）"]]), str("max_pivots", "max_pivots", "既定 100000。0〜100000。")],
      stageNote: "第 1 段で人工変数を 0 にして実行可能な基底を作り、第 2 段で c·x を最大化する",
      resultLabels: {status: "status", value: "最適値", primal: "x", dual: "dual（双対・Farkas）", ray: "ray（非有界の方向）", pivots: "ピボットの回数"},
      examples: [{name: "C++ の使用例", input: {A: MX("1 1;1 0;0 1"), b: "4 2 3", c: "3 2", variables: "nonnegative", max_pivots: "100000"}},
        {name: "右辺が負（第 1 段が要る）", input: {A: MX("-1 -1;1 0;0 1"), b: "-2 3 3", c: "-1 -2", variables: "nonnegative", max_pivots: "100000"}},
        {name: "実行不能（Farkas の証拠）", input: {A: MX("1 1;-1 -1"), b: "1 -3", c: "1 1", variables: "nonnegative", max_pivots: "100000"}},
        {name: "非有界（ray）", input: {A: MX("1 -1"), b: "1", c: "1 0", variables: "nonnegative", max_pivots: "100000"}},
        {name: "符号自由な変数", input: {A: MX("1 0;-1 0;1 1"), b: "2 3 1", c: "-1 1", variables: "free", max_pivots: "100000"}}],
      points: ["Ax ≤ b、x ≥ 0 のもとで c·x を最大化します。スラックを足し、右辺が負の行だけ −1 倍して人工変数を置きます（大きな M は使いません）。",
        "入れる列は被約費用が正の列で番号が最小、出る行は比が最小（同じなら基底の番号が小さい）を選ぶ Bland の規則なので、巡回しません。",
        "BigRational では答えも証拠（最適なら双対、実行不能なら Farkas のベクトル、非有界なら ray）も厳密です。符号自由な変数は x = x⁺ − x⁻ に分けます。"],
      omissions: [RAT, "C++ は long double でも解けます（絶対 epsilon で比べる）。図は BigRational の場合だけです。"],
    }),
    mode("low_dimensional_lp", "linear", G3, extDoc("low_dimensional_lp"), "low_dimensional_lp", {
      title: "低次元の線形計画 low_dimensional_lp（D = 1〜3）", keywords: "low dimensional lp 低次元 線形計画 頂点 基底 列挙 記号 M 無限大 非有界 厳密",
      fields: [choice("dimension", "次元 D", [["2", "2（平面に描く）"], ["1", "1"], ["3", "3"]]), matrix("A", "A（1 行に D 個の係数）", "6 本まで"),
        str("b", "b（空白区切り）", ""), str("c", "c（最大化する目的の D 個の係数）", ""), str("max_bases", "max_bases", "既定 100000")],
      stageNote: "−M ≤ xⱼ ≤ M の箱を足して（M は記号）、D 本の等号でできる頂点 u + Mv を全部調べる",
      resultLabels: {status: "status", value: "最適値", primal: "x", ray: "ray（非有界の方向）", bases: "調べた基底"},
      examples: [{name: "C++ の使用例", input: {dimension: "2", A: MX("1 1;-1 0;0 -1"), b: "4 0 0", c: "2 1", max_bases: "100000"}},
        {name: "非有界（ray）", input: {dimension: "2", A: MX("-1 1;0 -1"), b: "1 0", c: "1 1", max_bases: "100000"}},
        {name: "最適な面が無限に続く（箱の上の点を返す）", input: {dimension: "2", A: MX("1 0"), b: "3", c: "1 0", max_bases: "100000"}},
        {name: "実行不能", input: {dimension: "2", A: MX("1 1;-1 -1"), b: "1 -2", c: "1 0", max_bases: "100000"}},
        {name: "1 次元", input: {dimension: "1", A: MX("2;-1"), b: "5 1", c: "-1", max_bases: "100000"}}],
      points: ["変数は符号自由です。各変数に箱 −M ≤ xⱼ ≤ M を足し、M を「どんな数より大きい」記号として扱うので、非有界や退化の判定が数値の箱の大きさに左右されません。",
        "制約 D 本を等号にした連立方程式の解は u + Mv の形で、実行可能性も目的も M の係数を先に比べます。M の係数が正の頂点があれば非有界です。",
        "制約 m 本に対して C(m + 2D, D) 個の基底を調べます（D は固定なので多項式時間）。"],
      omissions: [RAT, "平面の図には、M を含まない（有限の）頂点だけを描きます。"],
    }),
    mode("integer_program", "linear", G3, extDoc("integer_program"), "integer_program", {
      title: "整数計画 bounded_integer_program（分枝限定）", keywords: "integer program 整数計画 分枝限定 branch and bound lp 緩和 上界 暫定解 floor",
      fields: [matrix("A", "A（1 行に制約 1 本の係数）", "4 本・3 変数まで"), str("b", "b（空白区切り）", ""), str("c", "c（最大化する目的の係数）", ""),
        str("lower", "下限（整数、空白区切り）", "−1000〜1000"), str("upper", "上限（整数、空白区切り）", "−1000〜1000"),
        str("max_nodes", "max_nodes", "既定 10000"), str("max_pivots", "LP の max_pivots", "既定 100000")],
      stageNote: "LP 緩和の値を上界にして、分数の変数で ≤ ⌊v⌋ と ≥ ⌊v⌋ + 1 に分ける（深さ優先）",
      resultLabels: {status: "status", value: "最適値", solution: "x", upper_bound: "upper_bound", nodes: "調べた節点"},
      examples: [{name: "C++ の使用例", input: {A: MX("1 1"), b: "7/2", c: "3 2", lower: "0 0", upper: "4 4", max_nodes: "10000", max_pivots: "100000"}},
        {name: "分岐が深くなる", input: {A: MX("2 3;4 1"), b: "12 10", c: "3 4", lower: "0 0", upper: "6 6", max_nodes: "10000", max_pivots: "100000"}},
        {name: "整数解がない", input: {A: MX("2 0;-2 0"), b: "3 -3", c: "1 1", lower: "0 0", upper: "5 5", max_nodes: "10000", max_pivots: "100000"}},
        {name: "節点の上限で止める（node_limit）", input: {A: MX("2 3;4 1"), b: "12 10", c: "3 4", lower: "0 0", upper: "6 6", max_nodes: "2", max_pivots: "100000"}}],
      points: ["Ax ≤ b、下限 ≤ x ≤ 上限、x は整数のもとで c·x を最大化します。各節点では x − 下限 を変数にした LP 緩和を有理数の単体法で解きます。",
        "LP 緩和の値が暫定解以下なら枝を刈ります。最初に分数になった変数 x_j = v で、x_j ≤ ⌊v⌋ と x_j ≥ ⌊v⌋ + 1 に分け、≤ の側を先に調べます。",
        "上限で止めたときは、残りの節点の上界と暫定解の最大を upper_bound に返します（根の上界が分からなければ返しません）。"],
      omissions: [RAT],
    }),
    mode("fractional_programming", "linear", G3, extDoc("fractional_programming"), "fractional_programming", {
      title: "分数計画 fractional_dinkelbach / fractional_bisection", keywords: "fractional programming 分数計画 dinkelbach 比 二分探索 bisection 比の最大化 パラメトリック",
      fields: [matrix("points", "点（1 行に「分子 分母」）", "8 個まで。オラクルはこの中から 分子 − λ·分母 が最大の点を返します。"),
        choice("method", "方法", [["dinkelbach", "fractional_dinkelbach（λ を比へ更新）"], ["bisection", "fractional_bisection（比を二分探索）"]]),
        str("start", "開始の λ（dinkelbach）", ""), str("lower", "比の下限（bisection）", ""), str("upper", "比の上限（bisection）", ""),
        str("denominator_lower_bound", "分母の下限", "正の数。点の分母はこれ以上でないと invalid_argument。"), str("max_iterations", "反復の上限", "既定 128")],
      stageNote: "比 N/D の最大を、残差 max(N − λD) の符号で判定する",
      resultLabels: {status: "status", ratio: "比", point: "点", lower: "下界", upper: "上界", evaluations: "オラクルの呼び出し"},
      examples: [{name: "C++ の使用例（Dinkelbach）", input: {points: MX("5 2;7 3;9 4"), method: "dinkelbach", start: "0", lower: "0", upper: "5", denominator_lower_bound: "2", max_iterations: "128"}},
        {name: "C++ の使用例（二分探索）", input: {points: MX("5 2;7 3;9 4"), method: "bisection", start: "0", lower: "0", upper: "5", denominator_lower_bound: "2", max_iterations: "128"}},
        {name: "区間が答えを含まない（invalid_bracket）", input: {points: MX("5 2;9 4"), method: "bisection", start: "0", lower: "3", upper: "5", denominator_lower_bound: "2", max_iterations: "128"}},
        {name: "点がない（infeasible）", input: {points: [], method: "dinkelbach", start: "0", lower: "0", upper: "5", denominator_lower_bound: "1", max_iterations: "128"}},
        {name: "分母が下限より小さい（invalid_argument）", input: {points: MX("3 1"), method: "dinkelbach", start: "0", lower: "0", upper: "5", denominator_lower_bound: "2", max_iterations: "128"}}],
      points: ["max N(x)/D(x) を、パラメータ λ の問題 max N(x) − λD(x) に変えます。残差が 0 以上なら比 ≥ λ の点があり、0 以下ならどの点の比も λ 以下です。",
        "Dinkelbach は、オラクルの返した点の比を次の λ にします（超一次収束）。上界は λ + 残差 / 分母の下限 です。",
        "二分探索は、区間の両端で残差の符号を確かめてから中点で区間を半分にします。どちらも下界・上界が 1e−12（絶対・相対）で一致すれば converged です。"],
      omissions: ["C++ は long double、図は double で計算します。分母が 2 の冪の入力なら同じ値ですが、そうでないと最後の桁や反復の回数が変わることがあります。",
        "C++ のオラクルは任意の関数です。図では有限個の点から選ぶオラクルを使います（同じ値なら番号の小さい点）。"],
    }),

    // ================================ 劣モジュラ関数 ================================
    mode("base_polyhedron", "linear", G4, extDoc("base_polyhedron"), "base_polyhedron", {
      title: "基多面体の貪欲法 base_polyhedron_greedy / Lovász 拡張", keywords: "base polyhedron 基多面体 劣モジュラ lovasz extension lovász 拡張 edmonds 貪欲 submodular",
      fields: [str("weights", "重み w（空白区切り、要素の数を決める）", "8 個まで。整数・分数・小数。"),
        choice("objective", "目的", [["maximize", "w·b を最大化（maximize = true）"], ["minimize", "w·b を最小化（maximize = false）"]]),
        lines("cover", "F の被覆の項（1 行に要素が覆う点、- は何も覆わない）", "空なら被覆の項なし。行の数は要素の数。"),
        str("modular", "F のモジュラ項 w'（空白区切り）", "空ならなし"), matrix("edges", "F のカットの項（1 行に「u v 重み」）", "空ならなし。重みが 0 以上なら劣モジュラ。")],
      stageNote: "重みの順の接頭辞で F の増分を座標にすると、基多面体上の線形の目的が最適（Edmonds）",
      resultLabels: {value: "w·b", base: "基 b", order: "順", offset: "F(∅)", lovasz: "F(∅) + w·b（Lovász 拡張）", oracle_calls: "オラクルの呼び出し"},
      examples: [{name: "C++ の使用例（被覆関数）", input: {weights: "3 2 1", objective: "maximize", cover: LN("0 1;1 2;2 3"), modular: "", edges: []}},
        {name: "最小化（逆の順）", input: {weights: "3 2 1", objective: "minimize", cover: LN("0 1;1 2;2 3"), modular: "", edges: []}},
        {name: "カット + モジュラ（負の重みもある）", input: {weights: "1/2 -1 2", objective: "maximize", cover: [], modular: "2 -3 1", edges: MX("0 1 1;1 2 1")}}],
      points: ["F は劣モジュラ関数 F(S) = Σ w' + カット + 被覆（の空でない項の和）です。基多面体 B(F − F(∅)) = {b : b(S) ≤ F(S) − F(∅)、b(全体) = F(全体) − F(∅)}。",
        "重みの大きい順（最小化なら小さい順、同じなら番号順）に要素を足し、F の増分を座標にすると w·b が最大の頂点になります（オラクル n + 1 回）。",
        "w を点 x と見ると F(∅) + w·b が Lovász 拡張 f̂(x) です（lovasz_extension）。f̂ は凸で、0/1 の点では F と一致します。"],
      omissions: [RAT, "C++ の F は任意の劣モジュラ関数のオラクルです。図では被覆・モジュラ・カットの和だけを使います。"],
    }),
    mode("submodular_optimization", "linear", G4, extDoc("submodular_optimization"), "submodular_optimization", {
      title: "劣モジュラ最適化 submodular_minimize / submodular_greedy_cardinality", keywords: "submodular minimization 劣モジュラ 最小化 切除平面 lovasz 拡張 lp 貪欲 最大化 被覆 単調",
      fields: [choice("method", "方法", [["minimize", "submodular_minimize（厳密な最小化）"], ["greedy", "submodular_greedy_cardinality（k 個までの貪欲な最大化）"]]),
        str("n", "要素数 n", "最小化は 0〜6、最大化は 0〜8"), str("k", "個数 k（greedy）", ""),
        str("modular", "F のモジュラ項（空白区切り）", "空ならなし"), matrix("edges", "F のカットの項（1 行に「u v 重み」）", "空ならなし"),
        lines("cover", "F の被覆の項（1 行に要素が覆う点、- は何も覆わない）", "空なら被覆の項なし"),
        str("max_iterations", "反復の上限（minimize）", "既定 256"), str("max_pivots", "LP の max_pivots（minimize）", "既定 100000")],
      stageNote: "最小化は Lovász 拡張の切除平面法、最大化は増分が最大の要素を選ぶ貪欲法",
      resultLabels: {status: "status", value: "F の値", lower_bound: "下界", selected: "選んだ集合", iterations: "反復", cuts: "切除平面", oracle_calls: "オラクルの呼び出し"},
      examples: [{name: "C++ の使用例（カット + モジュラの最小化）", input: {method: "minimize", n: "3", k: "0", modular: "2 -3 1", edges: MX("0 1 1;1 2 1"), cover: [], max_iterations: "256", max_pivots: "100000"}},
        {name: "切除平面を何回も足す（カット + モジュラ）", input: {method: "minimize", n: "3", k: "0", modular: "1 -1 0", edges: MX("2 1 2;1 0 1"), cover: [], max_iterations: "256", max_pivots: "100000"}},
        {name: "被覆 + モジュラ（反復の上限 1 で止める）", input: {method: "minimize", n: "3", k: "0", modular: "1 -2 -3", edges: MX("0 1 2;2 1 2"), cover: LN("0 2;0 2;0 2"), max_iterations: "1", max_pivots: "100000"}},
        {name: "被覆関数の貪欲な最大化", input: {method: "greedy", n: "4", k: "2", modular: "", edges: [], cover: LN("0 1 2;2 3;3 4 5;0 5"), max_iterations: "256", max_pivots: "100000"}},
        {name: "単調でない（invalid_argument）", input: {method: "greedy", n: "2", k: "2", modular: "1 1", edges: MX("0 1 5"), cover: [], max_iterations: "256", max_pivots: "100000"}}],
      points: ["min F は Lovász 拡張 f̂ の [0, 1]^n での最小と同じです。f̂ − F(∅) を、集めた基 b の b·x の最大で下から近似し、LP で θ を最小化して下界を得ます。",
        "LP の解 x で貪欲法を走らせると、接頭辞の F の値（暫定解の候補）と新しい基が得られます。暫定解と下界が一致すれば最適です（最悪は指数時間）。",
        "貪欲な最大化は単調・F(∅) = 0 の関数で、k 個までに最適の 1 − (1 − 1/k)^k 倍以上を保証します。F(∅) ≠ 0 や単調でない入力は invalid_argument です。"],
      omissions: [RAT, "C++ の F は任意の劣モジュラ関数のオラクルです。図では被覆・モジュラ・カットの和だけを使います。"],
    }),
  ];
  Viewer.start({folder: "combinatorial_optimization", category: "combinatorial_optimization", categoryName: "組合せ最適化", groupId: "optimization", groupName: "DP・最適化・探索", defaultMode: "hungarian", modes});
})();
