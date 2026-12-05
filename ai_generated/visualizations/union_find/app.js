/* Union-Find（union_find）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 2 件（通常・重み付き）は union_find_model.js を使い、親ポインタの森をこのファイルで描く。
 * 残りは旧ページの計算モデル（b_1_6・a_priority・advanced・data_structure_extensions・
 * data_structure_advanced の model.js）を ../assets/adapters.js でつなぐ。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, Adapters, UnionFindModel, BModels, APriorityModels, AdvancedModels,
          DataStructureExtensionsModel, DataStructureAdvancedModel */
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
      for (const frame of out.frames) steps.push({title: frame.title, detail: frame.description, op: k, state: forestState(frame.state), s: frame.state, nodes: frame.nodes, edges: frame.edges});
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
      draw: drawForest, aux: forestAux,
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

  const modes = [...coreModes];
  Viewer.start({folder: "union_find", category: "union_find", categoryName: "素集合データ構造（Union-Find）", groupId: "data-structures", groupName: "データ構造",
    defaultMode: "ordinary", modes});
})();
