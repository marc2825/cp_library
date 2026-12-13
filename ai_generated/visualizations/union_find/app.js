/* Union-Find（union_find）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 2 件（通常・重み付き）は union_find_model.js、派生の 15 件は variants_model.js の計算モデルを使い、
 * 親ポインタの森・表・格子をこのファイルで描く。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, UnionFindModel, UnionFindVariants */
(function () {
  "use strict";
  const F = Figures, M = UnionFindModel;
  const docs = name => `../../docs/union_find/${name}.md`, code = name => `../../union_find/${name}.hpp`;
  const U = ["u", "頂点 u"], V = ["v", "頂点 v"];
  const LEGEND = F.LEGEND;

  // ---- 基本の 2 件（union_find_model.js） -----------------------------------------
  const groupsOf = s => {
    const index = new Map(), groups = [];
    s.parent.forEach((_, v) => {
      const root = M.inspect(s, v).root;
      if (!index.has(root)) { index.set(root, groups.length); groups.push([]); }
      groups[index.get(root)].push(v);
    });
    return groups;
  };
  // 変化の欄は C++ のメンバー名で出す（通常は par・siz、重み付きは parent_or_size_・weight_）。
  function forestState(s) {
    const state = {};
    s.parent.forEach((p, v) => {
      if (s.weighted) { state[`parent_or_size_[${v}]`] = p === -1 ? -s.size[v] : p; state[`weight_[${v}]`] = s.weight[v]; }
      else { state[`par[${v}]`] = p; state[`siz[${v}]`] = s.size[v]; }
    });
    state.component_count_ = s.count;
    return state;
  }
  const SINGLE = new Set(["leader", "size", "potential"]);
  function coreRun(weighted, input) {
    const n = input.n;
    if (!Number.isInteger(n) || n < 2 || n > 12) throw new Error("頂点数 n は 2〜12 の整数にしてください。");
    let s = M.initial(n, weighted);
    const steps = [{title: "各頂点が 1 つずつの成分です", op: -1, state: forestState(s), s, nodes: [], edges: [],
      detail: weighted ? "どの頂点も根で、親への差分は 0 です。左の操作列を上から順に実行します。" : "どの頂点も根（親なし）で、成分のサイズは 1 です。左の操作列を上から順に実行します。"}];
    const answers = {};
    (input.ops || []).forEach((op, k) => {
      const [name, ...args] = op, where = `${k + 1} 番目の操作（${op.join(" ")}）：`;
      const vertices = weighted && name === "merge" ? args.slice(0, 2) : args;
      if (vertices.some(x => !Number.isInteger(x) || x < 0 || x >= n)) throw new Error(`${where}頂点は 0〜${n - 1} の整数にしてください。`);
      const w = weighted && name === "merge" ? args[2] : 0;
      if (!Number.isSafeInteger(w) || Math.abs(w) > 10000) throw new Error(`${where}差分 w は −10000〜10000 の整数にしてください。`);
      const [u, v] = SINGLE.has(name) ? [args[0], args[0]] : args;
      const out = M.trace(s, {kind: name, u, v, w});
      for (const frame of out.frames) steps.push({title: frame.title, detail: frame.description, op: k, state: forestState(frame.state), s: frame.state, nodes: frame.nodes, edges: frame.edges, line: frame.line, calls: frame.calls});
      answers[k] = name === "merge" && !weighted ? out.result === "Merged" : name === "diff" && out.result === null ? "nullopt（別の成分）" : out.result;
      s = out.state;
    });
    return {steps, answers, result: {component_count: s.count, groups: groupsOf(s)}};
  }
  function drawForest(el, step, prev) {
    const s = step.s, before = prev && prev.s, n = s.parent.length;
    const children = s.parent.map((p, v) => [p, v]).filter(([p]) => p !== -1);
    const edges = children.map(([p, v]) => [p, v, s.weighted ? s.weight[v] : undefined]);
    const nodeClasses = s.parent.map((p, v) => {
      const moved = before && (before.parent[v] !== p || (s.weighted && before.weight[v] !== s.weight[v]));
      return `${p === -1 ? "root" : ""}${moved ? " changed" : ""}`;
    });
    F.graph(el, {n, tree: true, edges, labels: s.parent.map((_, v) => String(v)),
      topLabels: s.parent.map((p, v) => (p === -1 ? `サイズ ${s.size[v]}` : undefined)),
      activeVertices: step.nodes, activeEdges: children.map(([, v], i) => (step.edges.includes(v) ? i : -1)).filter(i => i >= 0), nodeClasses},
      null, {title: s.weighted ? "親ポインタの森（辺の数は p[子] − p[親]）" : "親ポインタの森（下の頂点の親が上の頂点）"});
  }
  function forestAux(el, step, prev, context) {
    const s = step.s, h = context.h, heads = s.weighted ? ["頂点", "親", "代表元", "差分", "相対値"] : ["頂点", "親", "代表元", "サイズ"];
    el.append(h("table", {class: "kv", id: "vertex-values"},
      h("thead", {}, h("tr", {}, heads.map(text => h("th", {scope: "col"}, text)))),
      h("tbody", {}, s.parent.map((p, v) => {
        const info = M.inspect(s, v);
        const cells = s.weighted ? [p === -1 ? "根" : p, info.root, s.weight[v], info.potential] : [p === -1 ? "根" : p, info.root, info.size];
        return h("tr", {class: step.nodes.includes(v) ? "now-row" : ""}, h("th", {scope: "row"}, v), cells.map(value => h("td", {}, value)));
      }))));
    return s.weighted ? "各頂点の値（差分 = p[v] − p[親]、相対値 = p[v] − p[代表元]。経路圧縮せずに調べた値）" : "各頂点の親と代表元（経路圧縮せずに調べた値）";
  }
  function core(id, weighted, def) {
    return {
      ...def, id, menuGroup: "基本",
      fields: [{key: "n", label: "頂点数 n", hint: "2〜12 の整数。頂点は 0〜n − 1 です。", type: "number"}],
      answerHeads: ["操作", "戻り値"],
      run: input => coreRun(weighted, input),
      draw: drawForest, aux: forestAux, code: weighted ? M.code.weighted : M.code.plain,
      legend: [["root", "太枠：代表元（根）"], LEGEND.now, ["edge-now", "いまたどっている親ポインタ"], LEGEND.changed],
      resultLabels: {component_count: "成分数 component_count()", groups: "groups()"},
    };
  }
  const coreModes = [
    core("ordinary", false, {
      title: "Union-Find と連結成分", keywords: "DSU disjoint set union 素集合 経路圧縮 union by size 連結成分", doc: docs("disjoint_set_union"), source: code("disjoint_set_union"),
      stageNote: "根が代表元。線は親ポインタ",
      ops: {merge: {label: "併合 merge", args: [U, V], query: true, hint: "異なる成分を併合したときだけ true を返します。"},
        leader: {label: "代表元 leader（経路圧縮）", args: [V], query: true}, same: {label: "同じ成分か same", args: [U, V], query: true},
        size: {label: "成分のサイズ size", args: [V], query: true}},
      examples: [
        {name: "併合を重ねて経路圧縮", input: {n: 8, ops: [["merge", 0, 1], ["merge", 2, 3], ["merge", 4, 5], ["merge", 6, 7], ["merge", 0, 2], ["merge", 4, 6], ["merge", 0, 4], ["leader", 7]]}},
        {name: "小さい成分を下につなぐ", input: {n: 5, ops: [["merge", 0, 1], ["merge", 2, 0], ["size", 2], ["same", 1, 2]]}},
        {name: "同じ成分の merge は false", input: {n: 4, ops: [["merge", 0, 1], ["merge", 1, 0], ["same", 0, 3], ["size", 3]]}},
        {name: "same も経路を圧縮する", input: {n: 8, ops: [["merge", 0, 1], ["merge", 2, 3], ["merge", 0, 2], ["merge", 4, 5], ["merge", 6, 7], ["merge", 4, 6], ["merge", 0, 4], ["same", 7, 3], ["leader", 7]]}},
      ],
      points: ["小さい成分の根を、大きい成分の根の下につなぎます（サイズが同じなら u 側の根が残ります）。", "経路圧縮は代表元を変えず、たどった頂点を根へ直接つなぎ直します。", "成分数が減るのは、異なる成分を併合したときだけです。", "親ポインタは入力の辺そのものではありません。"],
      omissions: ["図は頂点を 12 個までに限ります。C++ は int の範囲の頂点数を扱います。", "merge(u, v, callback)・groups()・reset(n)・旧名（root・issame・unite）は図の操作にありません。結果の欄に最後の groups() を出します。", "C++ の leader は v から根へ向かって親をつなぎ直します。図は根に近い頂点から順に表示します（つなぎ直した結果は同じです）。", "右の表は経路圧縮をせずに親をたどって求めた値です。C++ の leader・same・size は呼ぶたびに経路を圧縮します。"],
    }),
    core("potential", true, {
      title: "重み付き Union-Find", keywords: "ポテンシャル 重み 差分制約 potentialized weighted DSU diff 矛盾", doc: docs("potentialized_disjoint_set_union"), source: code("potentialized_disjoint_set_union"),
      stageNote: "辺の数は p[子] − p[親]",
      addHint: "merge(u, v, w) は p[v] − p[u] = w という制約を足します。w は −10000〜10000 の整数です。",
      ops: {merge: {label: "制約を足す merge", args: [U, V, ["w", "差分 w = p[v] − p[u]"]], query: true, hint: "Merged・AlreadyConsistent・Contradiction のどれかを返します。"},
        diff: {label: "差分 diff", args: [U, V], query: true, hint: "p[v] − p[u] を返します。別の成分なら nullopt です。"},
        potential: {label: "根からの相対値 potential", args: [V], query: true}, leader: {label: "代表元 leader（経路圧縮）", args: [V], query: true},
        same: {label: "同じ成分か same", args: [U, V], query: true}, size: {label: "成分のサイズ size", args: [V], query: true}},
      examples: [
        {name: "整合と矛盾", input: {n: 6, ops: [["merge", 0, 1, 5], ["merge", 2, 3, -2], ["merge", 2, 4, 3], ["merge", 0, 2, 7], ["diff", 1, 4], ["merge", 1, 4, 5], ["merge", 1, 4, 99], ["diff", 0, 5]]}},
        {name: "向きを反転すると差分の符号も反転", input: {n: 5, ops: [["merge", 0, 1, 4], ["merge", 2, 0, -3], ["diff", 2, 1]]}},
        {name: "potential は代表元からの相対値", input: {n: 4, ops: [["merge", 0, 1, 3], ["merge", 2, 3, 1], ["potential", 1], ["merge", 2, 0, 10], ["potential", 1], ["diff", 0, 1]]}},
      ],
      points: ["辺の数は p[子] − p[親]。根からの相対値 U = p[u] − p[根]、V = p[v] − p[根] を経路圧縮で求めます。", "根 b を根 a の下につなぐとき、p[b] − p[a] = U + w − V です。", "向きを逆にしてつなぐときは差分の符号も反転します。", "同じ成分なら既知の差分と w を比べ、矛盾する制約は拒否して以前の関係を保ちます。"],
      omissions: ["図は整数の差分だけを扱い、w を −10000〜10000 に限ります。C++ は加法について群をなす型 T（mod を表す型など）を受け取ります。", "groups()・reset(n) は図の操作にありません。結果の欄に最後の groups() を出します。"],
    }),
  ];

  // ---- 派生の 15 件（variants_model.js） ------------------------------------------
  const VM = UnionFindVariants;
  const N = (max, extra = "") => ({key: "n", label: "頂点数 n", hint: `1〜${max} の整数。頂点は 0〜n − 1 です。${extra}`, type: "number"});
  const VALUES = (label, extra = "") => ({key: "values", label, hint: `−1000000〜1000000 の整数を 1〜12 個。左から頂点 0, 1, … の値です。${extra}`, type: "numbers"});
  const X = ["x", "足す値 x"];
  const FOREST_LEGEND = [["root", "太枠：代表元（根）"], LEGEND.now, ["edge-now", "いまたどっている親ポインタ"], LEGEND.changed];

  // 頂点 i の見た目に関わる値。前の手順と違えば「変わった」の印を付ける（class は見方の違いなので比べない）。
  function signatures(fig) {
    const key = i => (fig.ids ? fig.ids[i] : i), map = new Map();
    for (let i = 0; i < fig.n; i++) map.set(key(i), [fig.labels[i], fig.top ? fig.top[i] : "", fig.sub ? fig.sub[i] : ""]);
    fig.edges.forEach(([a, b, label, cls], id) => {
      if (fig.undirected) { if (cls !== "hidden") for (const x of [a, b]) map.get(key(x)).push(`${id}:${cls || ""}`); }
      else map.get(key(b)).push(`親 ${key(a)}`, label ?? "");
    });
    return new Map([...map].map(([k, list]) => [k, JSON.stringify(list)]));
  }
  function drawVariantFigure(el, step, prev, def, context) {
    const fig = step.fig, title = typeof def.figTitle === "function" ? def.figTitle(step) : def.figTitle;
    if (!fig.n) { el.append(F.block(title, context.h("p", {class: "figure-empty"}, def.emptyFigure || "頂点はまだありません。"))); return; }
    const node = v => (fig.ids ? fig.ids.indexOf(v) : v);
    const now = signatures(fig), before = prev && prev.fig && def.changeMarks !== false ? signatures(prev.fig) : null;
    const nodeClasses = Array.from({length: fig.n}, (_, i) => {
      const k = fig.ids ? fig.ids[i] : i, changed = before && before.get(k) !== now.get(k);
      return `${fig.roots && fig.roots[i] ? "root" : ""}${changed ? " changed" : ""}`;
    });
    const activeEdges = fig.undirected ? step.hot : step.hot.map(c => fig.edges.findIndex(e => e[1] === node(c))).filter(i => i >= 0);
    F.graph(el, {n: fig.n, edges: fig.edges, tree: !fig.undirected, undirected: !!fig.undirected, labels: fig.labels, sublabels: fig.sub, topLabels: fig.top,
      activeVertices: step.active.map(node).filter(i => i >= 0), activeEdges, nodeClasses}, null, {title});
  }
  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(p => p.title === panel.title);
      const hot = panel.hot || [];
      if (panel.strip) F.strip(target, {values: panel.strip, prev: old && old.strip, active: i => hot.includes(i), title: panel.title, label: i => (panel.labels ? panel.labels[i] : i)});
      else if (panel.grid) F.grid(target, {rows: panel.grid, prev: old && old.grid, active: (r, c) => hot.some(([a, b]) => a === r && b === c),
        rowLabel: r => (panel.rowLabels ? panel.rowLabels[r] : r), title: panel.title});
      else if (panel.levels) F.levels(target, {cols: panel.levels.cols, rows: panel.levels.rows, title: panel.title});
      else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
    }
  }
  function variant(id, menuGroup, def) {
    return {
      legend: FOREST_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup,
      doc: docs(def.name || id), source: code(def.name || id),
      run: input => VM.run(id, input),
      draw(el, step, prev, context) {
        if (step.fig) drawVariantFigure(el, step, prev, def, context);
        drawPanels(el, step, prev, context);
      },
    };
  }
  const rollbackOps = {
    merge: {label: "併合 merge", args: [U, V], query: true, hint: "異なる成分を併合したときだけ true。失敗しても履歴に 1 件積みます。"},
    snapshot: {label: "保存点 snapshot", args: [], query: true, hint: "いまの履歴の長さを返します。"},
    undo: {label: "1 つ戻す undo", args: []},
    rollback: {label: "保存点へ戻す rollback", args: [["t", "保存点 t（履歴の長さ）"]], hint: "履歴が t 件になるまで undo します。"},
    same: {label: "同じ成分か same", args: [U, V], query: true},
    size: {label: "成分のサイズ component_size", args: [V], query: true},
  };

  const variantModes = [
    // ---- 値・制約を持つ ----
    variant("aggregate_disjoint_set_union", "値・制約を持つ", {
      title: "連結成分のモノイド集約", keywords: "aggregate monoid 集約 成分の和 prod add 連結成分",
      fields: [VALUES("初期値 values")], stageNote: "根の上は成分の集約（ここでは和）",
      figTitle: "親ポインタの森（根の上が values_[根] = 成分の和）",
      ops: {merge: {label: "併合 merge", args: [U, V], query: true}, add: {label: "成分へ寄与を足す add", args: [V, X], hint: "代表元の values_ に op で x を掛け合わせます（ここでは足し算）。"},
        prod: {label: "成分の集約 prod", args: [V], query: true}, same: {label: "同じ成分か same", args: [U, V], query: true}, size: {label: "成分のサイズ size", args: [V], query: true}},
      examples: [
        {name: "併合しながら和をまとめる", input: {values: [3, 1, 4, 1, 5], ops: [["merge", 0, 1], ["add", 1, 2], ["merge", 2, 0], ["prod", 0], ["merge", 3, 4], ["same", 1, 3], ["size", 2]]}},
        {name: "吸収された根の値は使わない", input: {values: [5, 7, 2], ops: [["merge", 0, 1], ["merge", 2, 1], ["prod", 2], ["prod", 1]]}},
      ],
      points: ["values_[代表元] が成分全体の集約です。代表元でない頂点の values_ は使いません。", "merge は先に x = op(values_[leader(u)], values_[leader(v)]) を求めてから併合し、残った根に x を書きます。", "add(v, x) は代表元の値に x を掛け合わせます。頂点ごとの値を上書きする操作ではありません。", "併合の向き（サイズの大きい根を残す）と経路圧縮は、通常の Union-Find と同じです。"],
      omissions: ["図はモノイドを整数の和に固定し、値を −1000000〜1000000、頂点を 12 個までに限ります。C++ は型 S と op・e をテンプレート引数で受け取ります。", "op は u 側を左に掛けます。可換でないモノイドでは merge の引数の順序が答えに影響します。", "component_count()・leader(v) は図の操作にありません。"],
      resultLabels: {parent: "par（−1 は根）", values: "values_"},
    }),
    variant("additive_disjoint_set_union", "値・制約を持つ", {
      title: "加算操作付き DSU", keywords: "additive 加算 成分に足す tag offset 遅延 add_component add_vertex component_sum",
      fields: [VALUES("初期値 values")], stageNote: "辺の数は子の offset_、根の上は tag",
      figTitle: "親ポインタの森（辺の数は offset_[子]、頂点の下は値）",
      ops: {merge: {label: "併合 merge", args: [U, V], query: true}, add_component: {label: "成分全体に足す add_component", args: [V, X]},
        add_vertex: {label: "1 頂点だけに足す add_vertex", args: [V, X]}, get: {label: "頂点の値 get", args: [V], query: true},
        component_sum: {label: "成分の和 component_sum", args: [V], query: true}},
      examples: [
        {name: "成分への加算と併合", input: {values: [2, 1, 4, 3], ops: [["add_component", 0, 5], ["merge", 0, 1], ["add_component", 1, 2], ["add_vertex", 0, -3], ["merge", 2, 3], ["merge", 1, 2], ["get", 0], ["component_sum", 3]]}},
        {name: "併合の前に足した値は相手へ広がらない", input: {values: [0, 0, 0], ops: [["add_component", 0, 5], ["merge", 0, 1], ["get", 1], ["add_component", 2, 3], ["merge", 2, 0], ["add_component", 1, 1], ["get", 0], ["get", 1], ["get", 2]]}},
        {name: "代表元への add_vertex は広がらない", input: {values: [0, 0], ops: [["merge", 0, 1], ["add_vertex", 0, 5], ["add_component", 1, 1], ["get", 0], ["get", 1]]}},
      ],
      points: ["頂点の値 = base_[v] + （v から根までの offset_ の和）です。根の offset_ は成分全体に足した量（tag）です。", "併合では吸収される根の offset_ から残る根の offset_ を引きます。併合より前の tag が相手の成分へ広がらず、どの頂点の値も変わりません。", "経路圧縮で親を根に付け替えるとき、元の親の offset_ を自分の offset_ に足し込みます。", "add_vertex は base_ に足すので、代表元に足してもほかの頂点へは広がりません。成分の和 sum_ は根で持ちます。"],
      omissions: ["図は値を整数に限ります。C++ は加法を持つ型 T（既定は long long）を受け取ります。", "same・size・leader・root・component_count は図の操作にありません。"],
      resultLabels: {values: "各頂点の値 get(v)", sums: "各頂点の成分の和 component_sum(v)"},
    }),
    variant("bipartite_disjoint_set_union", "値・制約を持つ", {
      title: "二部グラフ判定付き Union-Find", keywords: "bipartite 二部グラフ 奇閉路 parity XOR 色 2 彩色",
      fields: [N(12)], stageNote: "辺の数は親との色の差、頂点の下は色",
      figTitle: "親ポインタの森（辺の数は parity_[子] = 親との色の差）",
      ops: {add_edge: {label: "辺を足す add_edge", args: [U, V], query: true, hint: "足したあと、その成分が二部グラフかを返します。"},
        is_bipartite: {label: "全体が二部グラフか is_bipartite", args: [], query: true}, component_is_bipartite: {label: "成分が二部グラフか component_is_bipartite", args: [V], query: true},
        same: {label: "同じ成分か same", args: [U, V], query: true}, size: {label: "成分のサイズ size", args: [V], query: true}},
      examples: [
        {name: "三角形で奇閉路ができる", input: {n: 5, ops: [["add_edge", 0, 1], ["add_edge", 1, 2], ["add_edge", 2, 0], ["add_edge", 3, 4], ["is_bipartite"], ["component_is_bipartite", 3]]}},
        {name: "偶閉路は二部グラフのまま", input: {n: 4, ops: [["add_edge", 0, 1], ["add_edge", 1, 2], ["add_edge", 2, 3], ["add_edge", 3, 0], ["is_bipartite"]]}},
        {name: "同じ色の頂点を結ぶ", input: {n: 6, ops: [["add_edge", 0, 1], ["add_edge", 2, 3], ["add_edge", 1, 3], ["add_edge", 0, 3], ["component_is_bipartite", 2], ["add_edge", 4, 5], ["is_bipartite"]]}},
      ],
      points: ["parity_[v] は親との色の差（0 か 1）です。頂点の色は根までの parity_ の XOR です。", "別の成分を結ぶ辺では、両端の色が違うように根どうしの差 parity_ = x ⊕ y ⊕ 1 を決めます。", "同じ成分で両端の色が同じなら奇閉路です。成分に bad_ の印を付け、奇閉路を持つ成分の数 bad_count_ を数えます。", "add_edge は足したあとの成分の二部性を返します。グラフ全体は is_bipartite で調べます。"],
      omissions: ["図は頂点を 12 個までに限ります。", "find(v)（代表元と色の組）・leader(v) は図の操作にありません。頂点の下に色を出します。"],
      resultLabels: {is_bipartite: "is_bipartite()", components: "各頂点の代表元"},
    }),
    variant("group_potentialized_disjoint_set_union", "値・制約を持つ", {
      title: "非可換群上の Potentialized DSU", keywords: "group potential 非可換群 置換 ポテンシャル 差分制約 diff 矛盾 D-20",
      fields: [N(10)], stageNote: "群は 3 文字の置換。辺の文字は weight_[子]",
      figTitle: "親ポインタの森（辺の文字は weight_[子] = inverse(P[親])·P[子]、頂点の下は代表元から見た P）",
      addHint: "置換は 0・1・2 を並べ替えた 3 文字（012・021・102・120・201・210）で書きます。積 a·b は b を先に適用します（(a·b)[i] = a[b[i]]）。",
      ops: {merge: {label: "制約を足す merge", args: [U, V, ["w", "置換 w", "string"]], query: true, hint: "Merged・AlreadyConsistent・Contradiction のどれかを返します。"},
        diff: {label: "差 diff", args: [U, V], query: true, hint: "inverse(P[u])·P[v] を返します。別の成分なら nullopt です。"},
        potential: {label: "代表元から見た P potential", args: [V], query: true}, same: {label: "同じ成分か same", args: [U, V], query: true}},
      examples: [
        {name: "置換の制約をつなぐ", input: {n: 3, ops: [["merge", 0, 1, "102"], ["merge", 1, 2, "021"], ["diff", 0, 2]]}},
        {name: "積の順序を入れ替えると答えが変わる", input: {n: 3, ops: [["merge", 0, 1, "021"], ["merge", 1, 2, "102"], ["diff", 0, 2]]}},
        {name: "整合と矛盾", input: {n: 4, ops: [["merge", 0, 1, "120"], ["merge", 1, 2, "120"], ["merge", 0, 2, "201"], ["merge", 0, 2, "120"], ["diff", 2, 0], ["diff", 0, 3], ["potential", 2]]}},
      ],
      points: ["weight_[v] = inverse(P[親])·P[v] を持ちます。経路圧縮では weight_[v] = weight_[親]·weight_[v] と、根に近い側を左に掛けます。", "根 b を根 a の下につなぐときの差は weight_[u]·w·inverse(weight_[v]) です。積の順序を入れ替えないので、非可換でも正しく求まります。", "向きが逆になる（小さい成分を下につなぐ）ときは逆元を使います。", "同じ成分なら既知の差と w を比べ、AlreadyConsistent か Contradiction を返します。矛盾する制約は採用しません。"],
      omissions: ["図は群を 3 文字の置換（対称群 S3）に固定し、頂点を 10 個までに限ります。C++ は e・op・inverse を持つ群 G を型で受け取ります。", "leader・size・component_count・vertex_count は図の操作にありません。"],
      resultLabels: {result: "標準出力（使用例と同じ形）"},
    }),
    // ---- 巻き戻し・永続 ----
    variant("rollback", "巻き戻し・永続", {
      name: "rollback_disjoint_set_union", title: "Rollback DSU", keywords: "rollback undo 巻き戻し 履歴 snapshot offline 経路圧縮なし",
      fields: [N(12)], stageNote: "経路圧縮をしない。履歴の末尾から戻す", figTitle: "親ポインタの森（parent_[v] = v の頂点が根）",
      ops: rollbackOps,
      examples: [
        {name: "保存点まで戻す", input: {n: 6, ops: [["merge", 0, 1], ["snapshot"], ["merge", 1, 2], ["merge", 3, 4], ["undo"], ["rollback", 1]]}},
        {name: "失敗した merge も履歴に 1 件積む", input: {n: 3, ops: [["merge", 0, 1], ["merge", 1, 0], ["undo"], ["same", 0, 1], ["undo"], ["same", 0, 1]]}},
        {name: "サイズで根が決まる", input: {n: 4, ops: [["merge", 0, 1], ["merge", 2, 0], ["snapshot"], ["merge", 3, 2], ["size", 3], ["rollback", 2], ["size", 3]]}},
      ],
      points: ["経路圧縮をしないので、merge が変える値は吸収される根の parent_ と、残る根の size_ の 2 か所だけです。", "merge は (残った根, 吸収された根) を履歴に積みます。同じ成分で失敗した merge も (−1, −1) を積むので、undo 1 回が merge 1 回に対応します。", "undo は履歴の末尾を取り出して parent_ と size_ を戻します。rollback(t) は履歴が t 件になるまで undo します。", "経路圧縮がない代わりに、サイズの大きい根を残すので木の高さは O(log n) です。"],
      omissions: ["図は頂点を 12 個までに限ります。", "leader・component_count・size（頂点数）は図の操作にありません。"],
      resultLabels: {parent: "parent_", component_count: "component_count()"},
    }),
    variant("rollback_disjoint_set_union_with_data", "巻き戻し・永続", {
      title: "DSU callback と付随データの Rollback", keywords: "rollback data callback RollbackArray snapshot 付随データ 巻き戻し D-10",
      fields: [VALUES("data の初期値（成分の和）", "上限は 10 個です。")], stageNote: "根の上は data（成分の和）",
      figTitle: "親ポインタの森（根の上が data[根] = 成分の和）", answerHeads: ["操作", "戻り値・結果"],
      ops: {snapshot: {label: "保存点 snapshot", args: [], query: true, hint: "保存点（Snapshot）を返します。図では作った順の番号で表します。"},
        merge: {label: "併合 merge（callback で data を更新）", args: [U, V], query: true}, undo: {label: "1 つ戻す undo", args: []},
        rollback: {label: "保存点へ戻す rollback", args: [["i", "保存点の番号 i"]], query: true, hint: "いまの履歴の途中を指す保存点だけを使えます。使えなければ invalid_argument です。"},
        same: {label: "同じ成分か same", args: [U, V], query: true}, sum: {label: "成分の和 data[leader(v)]", args: [V], query: true}},
      examples: [
        {name: "併合して保存点へ戻す", input: {values: [2, 3, 7], ops: [["snapshot"], ["merge", 0, 1], ["rollback", 0]]}},
        {name: "保存点を 2 つ使って段階的に戻す", input: {values: [1, 2, 3, 4], ops: [["snapshot"], ["merge", 0, 1], ["snapshot"], ["merge", 2, 3], ["merge", 0, 2], ["sum", 3], ["rollback", 1], ["sum", 3], ["rollback", 0], ["sum", 0]]}},
        {name: "戻したあとの保存点は使えない", input: {values: [1, 2, 3], ops: [["snapshot"], ["merge", 0, 1], ["snapshot"], ["rollback", 0], ["rollback", 1]]}},
      ],
      points: ["merge(u, v, callback) は併合したときだけ callback(data, 残った根, 吸収された根) を呼びます。ここでは data[残った根] に和を書きます。", "data は RollbackArray です。merge ごとに data の履歴長と通し番号を記録し、undo で DSU と data を同じ位置へ戻します。", "snapshot は DSU と data の履歴長と、最後の merge の通し番号を持ちます。rollback はそれがいまの履歴の途中を指すか確かめます。", "戻したあとで作り直した履歴や、すでに捨てた履歴を指す保存点には戻れません（invalid_argument）。"],
      omissions: ["図は data を成分の和に固定し、値を 10 個までに限ります。C++ は snapshot()・rollback(depth) を持つ任意の Data を受け取ります。", "callback を渡さない merge・leader・component_count・component_size は図の操作にありません。"],
      resultLabels: {components: "成分数 component_count()", sums: "data の中身", history: "各操作のあとの成分数"},
    }),
    variant("partially_persistent_disjoint_set_union", "巻き戻し・永続", {
      title: "部分永続 Union-Find", keywords: "partially persistent 部分永続 時刻 過去 linked_at 経路圧縮なし",
      fields: [N(12)], stageNote: "辺の数は親を付けた時刻。点線は問い合わせの時刻ではまだない辺",
      figTitle: "親ポインタの森（辺の数は linked_at_[子]）",
      legend: [...FOREST_LEGEND, ["edge-dashed", "点線：問い合わせの時刻より後に付いた親"]],
      addHint: "時刻 t は 0〜いまの time()（merge を呼んだ回数）です。",
      ops: {merge: {label: "併合 merge（時刻が 1 進む）", args: [U, V], query: true},
        same: {label: "時刻 t で同じ成分か same", args: [["t", "時刻 t"], U, V], query: true}, size: {label: "時刻 t の成分のサイズ size", args: [["t", "時刻 t"], V], query: true},
        leader: {label: "時刻 t の代表元 leader", args: [["t", "時刻 t"], V], query: true}},
      examples: [
        {name: "過去の時刻の連結性", input: {n: 5, ops: [["merge", 0, 1], ["merge", 2, 3], ["merge", 1, 3], ["same", 1, 0, 3], ["same", 3, 0, 3], ["size", 2, 2], ["leader", 1, 3]]}},
        {name: "失敗した merge も時刻を進める", input: {n: 3, ops: [["merge", 0, 1], ["merge", 1, 0], ["merge", 1, 2], ["size", 1, 0], ["size", 2, 0], ["size", 3, 0], ["same", 2, 0, 2]]}},
      ],
      points: ["経路圧縮をしないので、一度付けた親は書きかえません。親を付けた時刻 linked_at_ を一緒に持ちます。", "時刻 t の代表元は、linked_at_ ≤ t の親だけをたどって着く頂点です。", "根のサイズは (時刻, サイズ) の履歴で持ち、時刻 t 以下の最後の値を二分探索で読みます。", "merge は成否にかかわらず時刻を 1 進めます。最新の時刻でしか併合できません（部分永続）。"],
      omissions: ["図は頂点を 12 個までに限ります。", "time()・vertex_count() は図の操作にありません（変化の欄に time_ を出します）。"],
      resultLabels: {time: "time()", parent: "parent_（−1 は根）", linked_at: "linked_at_（null は ∞）"},
    }),
    variant("persistent_disjoint_set_union", "巻き戻し・永続", {
      title: "完全永続 Union-Find", keywords: "persistent 完全永続 版 version 永続配列 共有",
      fields: [N(12)], stageNote: "図は直前の操作で見た版", figTitle: step => `版 ${step.state["見ている版"]} の親ポインタの森`, changeMarks: false,
      addHint: "版 r は 0（empty_root）〜いまある最後の版の番号です。",
      ops: {merge: {label: "版 r から併合 merge", args: [["r", "版 r"], U, V], query: true, hint: "新しい版の番号を返します。同じ成分なら r をそのまま返します。"},
        same: {label: "版 r で同じ成分か same", args: [["r", "版 r"], U, V], query: true}, size: {label: "版 r の成分のサイズ size", args: [["r", "版 r"], V], query: true},
        leader: {label: "版 r の代表元 leader", args: [["r", "版 r"], V], query: true}},
      examples: [
        {name: "古い版から枝分かれする", input: {n: 4, ops: [["merge", 0, 0, 1], ["merge", 1, 2, 3], ["same", 2, 0, 1], ["same", 0, 0, 1], ["merge", 0, 1, 2], ["same", 3, 0, 1], ["size", 2, 3]]}},
        {name: "同じ成分なら版を作らない", input: {n: 3, ops: [["merge", 0, 0, 1], ["merge", 1, 1, 0], ["merge", 1, 0, 2], ["leader", 2, 2]]}},
      ],
      points: ["data[v] は、根なら −(サイズ)、そうでなければ親です。経路圧縮はしません。", "merge は受け取った版を書きかえず、2 か所（残る根のサイズと吸収される根の親）だけを変えた新しい版を返します。", "どの版からでも併合でき、版は木の形に枝分かれします（完全永続）。", "同じ成分なら新しい版は作らず、受け取った版の番号を返します。"],
      omissions: ["C++ は data を永続セグメント木で持ち、新しい版は O(log n) 個のノードだけを作って残りを共有します。図は版ごとの配列を表で示します。", "図は頂点を 12 個までに限ります。vertex_count()・empty_root() は図の操作にありません（版 0 が empty_root() です）。"],
      resultLabels: {versions: "各版の data", from: "各版の元の版"},
    }),
    // ---- 併合のしかた ----
    variant("interval_disjoint_set_union", "併合のしかた", {
      title: "区間 Union-Find", keywords: "interval 区間 隣接 next 範囲併合 連続",
      fields: [N(12)], stageNote: "下の列の next_ で結んだ境界を飛ばす", figTitle: "親ポインタの森",
      ops: {merge: {label: "区間をつなぐ merge", args: [["l", "左端 l"], ["r", "右端 r（含まない）"]], query: true, hint: "[l, r) の隣り合う頂点をすべてつなぎ、新しく併合した回数を返します。"},
        same: {label: "同じ成分か same", args: [U, V], query: true}, size: {label: "成分のサイズ size", args: [V], query: true}},
      examples: [
        {name: "重なる区間をつなぐ", input: {n: 8, ops: [["merge", 0, 4], ["merge", 2, 7], ["merge", 1, 5], ["same", 0, 6], ["size", 7]]}},
        {name: "空の区間と長さ 1 の区間", input: {n: 5, ops: [["merge", 2, 2], ["merge", 3, 4], ["merge", 0, 5], ["merge", 0, 5]]}},
      ],
      points: ["境界 i | i + 1 を結んだら next_[i] を i + 1 側へつなぎ、次からは飛ばします。各境界を結ぶのは全体で 1 回だけです。", "next_ も経路圧縮します。各境界を結ぶのは 1 回だけなので、M 回の区間併合の全体は O((N + M) log(N + 1)) に収まります。", "merge は新しく併合した回数を返します。別の経路でつながっていた境界は数えません。"],
      omissions: ["図は頂点を 12 個までに限ります。", "leader・component_count・next(i) は図の操作にありません（next_ を列で示します）。"],
      resultLabels: {components: "成分数 component_count()", next: "next_"},
    }),
    variant("parallel_disjoint_set_union", "併合のしかた", {
      title: "Parallel Union-Find（区間同士の併合）", keywords: "parallel 区間同士 merge_ranges 2 冪 ダブリング 回文",
      fields: [N(16, "上の層は長さ 2, 4, 8, … の区間です。")], stageNote: "格子の段 k は長さ 2^k の区間の Union-Find", figTitle: "層 0（本当の頂点）の親ポインタの森",
      ops: {merge_ranges: {label: "区間同士を併合 merge_ranges", args: [["a", "開始 a"], ["b", "開始 b"], ["length", "長さ length"]], hint: "a + i と b + i（0 ≤ i < length）をそれぞれ併合します。"},
        merge: {label: "併合 merge", args: [["a", "頂点 a"], ["b", "頂点 b"]], query: true}, same: {label: "同じ成分か same", args: [["a", "頂点 a"], ["b", "頂点 b"]], query: true},
        size: {label: "成分のサイズ size", args: [V], query: true}},
      examples: [
        {name: "2 つの区間を位置ごとに併合", input: {n: 8, ops: [["merge_ranges", 0, 4, 3], ["merge_ranges", 1, 5, 2], ["merge", 2, 3], ["same", 3, 6]]}},
        {name: "重なる区間で周期 2 を作る", input: {n: 8, ops: [["merge_ranges", 0, 2, 6], ["same", 0, 6], ["same", 0, 1], ["same", 1, 7]]}},
        {name: "長さ 0 と同じ開始位置", input: {n: 4, ops: [["merge_ranges", 1, 1, 3], ["merge_ranges", 0, 2, 0], ["same", 0, 2]]}},
      ],
      points: ["層 k の Union-Find のマス i は区間 [i, i + 2^k) を表します。同じ成分の 2 マスは、区間どうしが位置ごとに併合済みという意味です。", "merge_ranges は長さ length を、先頭と末尾からの長さ 2^k の 2 組で覆います（重なってもよい）。", "層 k で初めて併合した組だけを、前半どうし・後半どうしとして層 k − 1 へ伝えます。併合済みの組はそこで止めます。", "各層で併合が起こるのは高々 n 回なので、全体は O((n log n + q) α(n)) です。"],
      omissions: ["図は頂点を 16 個までに限ります。", "leader・component_count・unite は図の操作にありません。"],
      resultLabels: {groups: "各頂点の代表元", components: "成分数"},
    }),
    variant("dynamic_disjoint_set_union", "併合のしかた", {
      title: "動的 Union-Find（ラベルを後から追加）", keywords: "dynamic 動的 ラベル 座標圧縮なし map 文字列 add contains",
      fields: [], stageNote: "頂点の上はラベル、下は ID", figTitle: "親ポインタの森（ラベルと ID）",
      addHint: "ラベルは英数字と _ の 1〜12 文字です。",
      ops: {merge: {label: "併合 merge", args: [["a", "ラベル a", "string"], ["b", "ラベル b", "string"]], query: true},
        same: {label: "同じ成分か same", args: [["a", "ラベル a", "string"], ["b", "ラベル b", "string"]], query: true},
        size: {label: "成分のサイズ size", args: [["a", "ラベル a", "string"]], query: true}, contains: {label: "登録済みか contains", args: [["a", "ラベル a", "string"]], query: true}},
      examples: [
        {name: "名前で併合する", input: {ops: [["merge", "alice", "bob"], ["merge", "carol", "dave"], ["same", "alice", "carol"], ["merge", "bob", "dave"], ["same", "alice", "carol"], ["size", "dave"], ["contains", "eve"]]}},
        {name: "same も未登録のラベルを足す", input: {ops: [["same", "x", "y"], ["merge", "y", "z"], ["same", "x", "z"], ["same", "y", "z"], ["contains", "x"]]}},
      ],
      points: ["ラベルを初めて使ったとき（merge・same・size）に、足した順の ID を振って 1 頂点の成分を作ります。", "ラベルから ID への辞書（std::map）と、ID の配列で持つ Union-Find を組み合わせます。", "parent_ は根なら −(サイズ)、そうでなければ親の ID です。ラベルの検索は O(log K)、Union-Find の部分は償却 O(α(K)) です（K は登録したラベルの数）。", "contains は頂点を足しません。"],
      omissions: ["図はラベルを英数字と _ の 12 文字まで、頂点を 12 個までに限ります。C++ は比較できる任意の型 Key を受け取ります。", "add・root・component_count・vertex_count は図の操作にありません。"],
      resultLabels: {labels: "ID の順のラベル", groups: "各 ID の代表元"},
    }),
    variant("merge_tree", "併合のしかた", {
      title: "マージ履歴木", keywords: "merge tree 併合履歴 kruskal reconstruction tree クラスカル再構築木 部分木",
      fields: [N(10, "併合で頂点 n, n + 1, … が増えます。")], stageNote: "新しい頂点が 2 つの旧根を子に持つ", figTitle: "マージ履歴木（下の頂点の親が上の頂点）",
      ops: {merge: {label: "併合 merge", args: [U, V], query: true, hint: "新しい頂点の番号を返します。同じ成分ならいまの根を返します。"},
        same: {label: "同じ成分か same", args: [U, V], query: true}, component_root: {label: "成分の木の根 component_root", args: [V], query: true}},
      examples: [
        {name: "併合ごとに頂点が増える", input: {n: 4, ops: [["merge", 0, 1], ["merge", 2, 3], ["merge", 1, 3], ["component_root", 2]]}},
        {name: "同じ成分ならいまの根を返す", input: {n: 3, ops: [["merge", 0, 1], ["merge", 1, 0], ["merge", 2, 0], ["same", 1, 2], ["component_root", 1]]}},
      ],
      points: ["成功した merge ごとに頂点 k を作り、2 つの成分のいまの根を子にします。merge は k を返します。", "内部の Union-Find は元の頂点の成分と、その成分のいまの根 top_ を持ちます。", "元の頂点 u, v が初めて同じ成分になった併合は、マージ履歴木での u と v の LCA です（クラスカル再構築木）。", "同じ成分の merge は頂点を作らず、いまの根を返します。"],
      omissions: ["図は元の頂点を 10 個までに限ります。", "leader・roots() は図の操作にありません。結果の欄に parent と children を出します。"],
      resultLabels: {parent: "parent（−1 は根）", children: "children（作った頂点ごと）"},
    }),
    // ---- 動的な連結性 ----
    variant("incremental_bridge_connectivity", "動的な連結性", {
      title: "Incremental Bridge Connectivity", keywords: "bridge 橋 二重辺連結 2-edge-connected 縮約 閉路 オンライン",
      fields: [N(12)], stageNote: "図の頂点は二重辺連結成分（ブロック）、辺は橋", figTitle: "橋でつないだブロックの森（ブロックの中の頂点を · で並べる）",
      legend: [["root", "太枠：各連結成分の根のブロック"], LEGEND.now, LEGEND.changed],
      ops: {add_edge: {label: "辺を足す add_edge", args: [U, V]}, bridge_count: {label: "橋の数 bridge_count", args: [], query: true},
        same: {label: "連結か same", args: [U, V], query: true}, two_edge_connected: {label: "二重辺連結か two_edge_connected", args: [U, V], query: true}},
      examples: [
        {name: "閉路で橋が消える", input: {n: 5, ops: [["add_edge", 0, 1], ["add_edge", 1, 2], ["bridge_count"], ["add_edge", 2, 0], ["bridge_count"], ["add_edge", 2, 3], ["add_edge", 3, 4], ["add_edge", 2, 3], ["bridge_count"], ["two_edge_connected", 0, 3], ["two_edge_connected", 2, 3]]}},
        {name: "自己ループと多重辺", input: {n: 2, ops: [["add_edge", 0, 0], ["add_edge", 0, 1], ["bridge_count"], ["add_edge", 1, 0], ["bridge_count"]]}},
        {name: "大きな閉路で 5 本の橋が消える", input: {n: 6, ops: [["add_edge", 0, 1], ["add_edge", 1, 2], ["add_edge", 3, 4], ["add_edge", 4, 5], ["add_edge", 2, 3], ["bridge_count"], ["add_edge", 0, 5], ["bridge_count"]]}},
      ],
      points: ["二重辺連結成分をブロックとして縮約し、ブロックを橋でつないだ森を持ちます。連結成分の Union-Find も別に持ちます。", "別の連結成分を結ぶ辺は新しい橋です。小さい側の木を根付け直し（reroot）、大きい側の下につなぎます。", "同じ連結成分の 2 つのブロックを結ぶ辺は閉路を作ります。両側から共通の祖先までのぼり、経路上のブロックを 1 つに縮約して、その間の橋を消します（close_cycle）。", "同じブロックの中の辺（自己ループを含む）は何も変えません。"],
      omissions: ["図は頂点を 12 個までに限ります。", "block(v)・component(v) は図の操作にありません（変化の欄に block を出します）。"],
      resultLabels: {bridges: "bridge_count()", blocks: "各頂点のブロック"},
    }),
    variant("offline_dynamic_connectivity", "動的な連結性", {
      title: "Offline Dynamic Connectivity", keywords: "offline dynamic connectivity 辺の削除 時間軸 セグメント木 rollback DSU オフライン",
      fields: [N(10)], stageNote: "操作は記録だけ。手順は solve() の DFS（時刻 = 記録した順）", figTitle: "Rollback DSU の親ポインタの森（いま DFS で見ているノードの状態）",
      answerHeads: ["操作", "solve() の答え・戻り値"],
      addHint: "記録する出来事（追加・成功した削除・問い合わせ）は 16 個までです。",
      ops: {add_edge: {label: "辺を足す add_edge", args: [U, V]}, remove_edge: {label: "辺を消す remove_edge", args: [U, V], query: true, hint: "その辺が今あれば消して true、なければ false（何も記録しない）です。"},
        add_query: {label: "連結かを問う add_query", args: [U, V], query: true, hint: "答えは solve() のあとに分かります。"}},
      examples: [
        {name: "辺を足して消す", input: {n: 5, ops: [["add_edge", 0, 1], ["add_query", 0, 3], ["add_edge", 1, 3], ["add_query", 0, 3], ["remove_edge", 0, 1], ["add_query", 0, 3]]}},
        {name: "別の道が残れば連結のまま", input: {n: 4, ops: [["add_edge", 0, 1], ["add_edge", 1, 2], ["add_edge", 2, 3], ["add_edge", 3, 0], ["remove_edge", 1, 2], ["add_query", 1, 2], ["remove_edge", 3, 0], ["add_query", 1, 2]]}},
        {name: "同じ辺を 2 回足す", input: {n: 3, ops: [["add_edge", 0, 1], ["add_edge", 1, 0], ["remove_edge", 0, 1], ["add_query", 0, 1], ["remove_edge", 0, 1], ["add_query", 0, 1]]}},
      ],
      points: ["操作を時刻 0, 1, … の出来事として記録し、各辺が有効な時刻の区間 [l, r) を求めます。", "区間 [l, r) を時間軸のセグメント木の O(log q) 個のノードに置きます。", "セグメント木を DFS し、ノードに入るときにその辺を Rollback DSU で merge、出るときに rollback します。葉（時刻）で問い合わせに答えます。", "経路圧縮をしない Rollback DSU なので、全体は O(q log q log n) です。同じ辺の多重追加は個数で数えます。"],
      omissions: ["図は頂点を 10 個まで、出来事を 16 個までに限ります。", "C++ の solve() は答えの配列を返します。図では各 add_query の行に答えを出します。solve() の中の手順は、DFS が向かっている時刻の出来事を記録した操作の下に並べます。"],
      resultLabels: {result: "solve() の答え"},
    }),
    variant("fully_dynamic_connectivity", "動的な連結性", {
      title: "Fully Dynamic Connectivity", keywords: "fully dynamic connectivity 辺の削除 オンライン 全域森 euler tour HDT 代わりの辺 D-21",
      fields: [N(10)], stageNote: "実線は全域森の木の辺、点線は木に入らない辺", figTitle: "グラフと全域森（辺の文字は辺 ID）",
      legend: [LEGEND.now, ["edge", "実線：全域森の木の辺"], ["edge-dashed", "点線：木に入らない辺"], ["edge-now", "いま調べている辺"], LEGEND.changed],
      ops: {add_edge: {label: "辺を足す add_edge", args: [U, V], query: true, hint: "辺 ID（0, 1, 2, … の順）を返します。"},
        remove_edge: {label: "辺を消す remove_edge", args: [["id", "辺 ID"]], query: true, hint: "生きている辺なら消して true、そうでなければ false です。"},
        connected: {label: "連結か connected", args: [U, V], query: true}, component_size: {label: "成分の頂点数 component_size", args: [V], query: true},
        component_count: {label: "成分数 component_count", args: [], query: true}},
      examples: [
        {name: "木の辺を消して代わりの辺でつなぐ", input: {n: 4, ops: [["add_edge", 0, 1], ["add_edge", 1, 2], ["add_edge", 0, 2], ["remove_edge", 0], ["connected", 0, 2], ["component_size", 0], ["remove_edge", 2], ["connected", 0, 2], ["component_count"]]}},
        {name: "代わりの辺がなければ分かれる", input: {n: 5, ops: [["add_edge", 0, 1], ["add_edge", 1, 2], ["add_edge", 3, 4], ["add_edge", 2, 3], ["remove_edge", 3], ["component_count"], ["connected", 0, 4]]}},
        {name: "多重辺が代わりになる", input: {n: 3, ops: [["add_edge", 0, 1], ["add_edge", 0, 1], ["remove_edge", 0], ["connected", 0, 1], ["add_edge", 1, 2], ["remove_edge", 1], ["component_count"]]}},
      ],
      points: ["全域森（各成分をつなぐ木の辺）を持ちます。木に入らない辺は、木の辺が消えたときの代わりの候補です。", "木に入らない辺を消しても全域森は変わりません。", "木の辺を消すと木が 2 つに分かれます。小さい側の頂点から出る木でない辺を調べ、反対側へ渡る辺があれば木の辺にします。", "木の辺の削除は、小さい側の頂点数と、そこから調べた辺の数に比例する時間です。HDT のような多項対数時間の保証は持ちません。"],
      omissions: ["C++ は全域森をオイラーツアー木（平衡二分木）で持ち、成分の大きさと連結判定を O(log n) で求めます。図は森を直接たどります。", "図は頂点を 10 個まで、辺を 20 本までに限ります。active(id)・size() は図の操作にありません。"],
      resultLabels: {result: "標準出力（使用例と同じ形）"},
    }),
  ];
  const GROUP_ORDER = ["基本", "値・制約を持つ", "巻き戻し・永続", "併合のしかた", "動的な連結性"];
  const modes = [...coreModes, ...variantModes].sort((a, b) => GROUP_ORDER.indexOf(a.menuGroup) - GROUP_ORDER.indexOf(b.menuGroup));
  Viewer.start({folder: "union_find", category: "union_find", categoryName: "素集合データ構造（Union-Find）", groupId: "data-structures", groupName: "データ構造",
    defaultMode: "ordinary", modes});
})();
