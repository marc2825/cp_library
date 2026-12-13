// 木（tree）のうち、旧ページから移した静的な木の図解 12 件の教材用モデル。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ tree/*.hpp の C++ と同じ手順・返り値で動かす
// （cp::Graph の隣接リストの順、RootedTree の DFS の順、HLD の重い子の選び方、std::map の番号の振り方まで C++ に合わせる）。
// 動的な木（Link-Cut Tree・Euler Tour Tree・Top Tree）は dynamic_model.js（TreeDynamic）にあり、ここの部品（helpers）を使う。
//
//   TreeVariants.run(id, input) → {steps, answers, result, raw}
//   step = {title, detail, op（操作の番号。操作の無い図解は 0）, state（C++ のメンバー名 → 値。変化の欄に出す）, panels（図の部品）}
//   panel = {title, place?: "figure" | "details", hot?} と、次のどれか 1 つ
//     graph: {n, tree?, edges: [[u, v, 文字, class]], labels?, sub?, top?, classes?, active?, activeEdges?}
//       （tree なら親 → 子の向きで段に並べる。そうでなければ無向グラフとして円周に並べる）
//     table: {columns, rows}  strip: {strip: [...], labels?, states?}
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
  const set = xs => `{${xs.join(", ")}}`;
  const vec = xs => `[${xs.join(", ")}]`;
  const interval = ([l, r]) => `[${l}, ${r})`;

  // ---- 入力 -----------------------------------------------------------------------------
  function rowsOf(input, key, maxM, names, what) {
    const rows = input[key] || [];
    if (!Array.isArray(rows) || rows.length > maxM) fail(`${what}は 0〜${maxM} 本にしてください。`);
    return rows.map((row, i) => {
      if (!Array.isArray(row) || row.length !== names.length || row.some(x => !Number.isInteger(x))) fail(`${what}の ${i + 1} 行目は「${names.join(" ")}」の ${names.length} 個の整数にしてください。`);
      return row.slice();
    });
  }
  function numbers(input, key, maxLen, lo, hi, name) {
    const xs = input[key] === undefined ? [] : input[key];
    if (!Array.isArray(xs) || xs.length > maxLen) fail(`${name}は 0〜${maxLen} 個の整数にしてください。`);
    return xs.map((x, i) => integer(x, lo, hi, `${name}の ${i + 1} 番目 `));
  }
  // 頂点ごとの値：ちょうど n 個（空なら fallback）
  function perVertex(input, key, n, lo, hi, name, fallback) {
    const xs = input[key] === undefined ? [] : input[key];
    if (Array.isArray(xs) && !xs.length && fallback) return fallback;
    if (!Array.isArray(xs) || xs.length !== n) fail(`${name}は頂点の数と同じ ${n} 個にしてください。`);
    return xs.map((x, i) => integer(x, lo, hi, `${name}の ${i + 1} 番目 `));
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
  // cp::Graph の隣接リスト：辺番号の順に、両端へ同じ番号で積む（自己ループは 2 回）
  function adjacency(g) {
    const adj = range(0, g.n).map(() => []);
    g.edges.forEach(([u, v, w], id) => { adj[u].push({to: v, id, cost: w}); adj[v].push({to: u, id, cost: w}); });
    return adj;
  }
  // 木（森）の入力。weight = {name, lo, hi}（無ければ重み 1）。connected = 連結でないときの説明（null なら森でよい）
  function readTree(input, {nKey = "n", key = "edges", minN = 0, maxN = 10, weight = null, connected = null, what = "辺", label = "頂点数 n "} = {}) {
    const n = integer(input[nKey], minN, maxN, label);
    const edges = rowsOf(input, key, Math.max(1, maxN), weight ? ["u", "v", weight.name] : ["u", "v"], what);
    if (edges.length && !n) fail("頂点がないので辺は置けません。");
    edges.forEach((e, i) => {
      if (e[0] < 0 || e[0] >= n || e[1] < 0 || e[1] >= n) fail(`${what}の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      if (weight) integer(e[2], weight.lo, weight.hi, `${what}の ${i + 1} 行目の${weight.name} `);
    });
    const g = {n, weighted: !!weight, edges: edges.map(e => (weight ? e : [e[0], e[1], 1]))};
    g.adj = adjacency(g);
    const t = rootedTree(g, 0, what);
    if (connected && t.roots.length > 1) fail(connected);
    return g;
  }
  const argmaxFirst = xs => xs.reduce((best, x, i) => (x > xs[best] ? i : best), 0);

  // ---- 共通の計算（C++ の部品と同じ手順）-------------------------------------------------
  // tree/rooted_tree.hpp：根 root の成分から、残りは頂点番号順に、明示的なスタックで DFS する
  function rootedTree(g, rootVertex = 0, what = "辺") {
    const n = g.n, adj = g.adj;
    const t = {roots: [], parent: Array(n).fill(-1), parentEdge: Array(n).fill(-1), depth: Array(n).fill(0), size: Array(n).fill(1),
      component: Array(n).fill(-1), dist: Array(n).fill(0), tin: Array(n).fill(0), tout: Array(n).fill(0), preorder: [], postorder: []};
    if (!n) return t;
    for (let i = -1; i < n; i++) {
      const start = i === -1 ? rootVertex : i;
      if (t.component[start] !== -1) continue;
      const id = t.roots.length;
      t.roots.push(start); t.component[start] = id;
      t.tin[start] = t.preorder.length; t.preorder.push(start);
      const stack = [[start, 0]];
      while (stack.length) {
        const top = stack[stack.length - 1], v = top[0];
        if (top[1] < adj[v].length) {
          const e = adj[v][top[1]++];
          if (e.id === t.parentEdge[v]) continue;
          if (t.component[e.to] !== -1) fail(`${what} #${e.id}（${g.edges[e.id][0]}–${g.edges[e.id][1]}）で閉路ができます。木（森）にしてください（C++ の RootedTree は invalid_argument「graph contains a cycle」を投げます）。`);
          t.component[e.to] = id; t.parent[e.to] = v; t.parentEdge[e.to] = e.id;
          t.depth[e.to] = t.depth[v] + 1; t.dist[e.to] = t.dist[v] + e.cost;
          t.tin[e.to] = t.preorder.length; t.preorder.push(e.to);
          stack.push([e.to, 0]);
        } else {
          t.postorder.push(v); t.tout[v] = t.preorder.length; stack.pop();
          if (t.parent[v] !== -1) t.size[t.parent[v]] += t.size[v];
        }
      }
    }
    return t;
  }
  const isAncestor = (t, u, v) => t.component[u] === t.component[v] && t.tin[u] <= t.tin[v] && t.tin[v] < t.tout[u];
  // LCA（DoublingLCA と同じ値。図では祖先を 1 つずつたどる）
  function lcaOf(t, u, v) {
    if (t.component[u] !== t.component[v]) return -1;
    while (t.depth[u] > t.depth[v]) u = t.parent[u];
    while (t.depth[v] > t.depth[u]) v = t.parent[v];
    while (u !== v) { u = t.parent[u]; v = t.parent[v]; }
    return u;
  }
  // tree/diameter.hpp：頂点 0 からの最遠点 s（同じ距離なら番号の小さい頂点）、s からの最遠点 t
  function treeDiameter(g) {
    if (!g.n) return {length: 0, endpoints: [-1, -1], vertices: [], edges: [], first: null, second: null};
    const first = rootedTree(g, 0);
    if (first.roots.length !== 1) fail("木が連結ではありません（C++ の tree_diameter は invalid_argument「diameter requires a connected tree」を投げます）。");
    const s = argmaxFirst(first.dist), second = rootedTree(g, s), t = argmaxFirst(second.dist), vertices = [], edges = [];
    for (let v = t; v !== -1; v = second.parent[v]) { vertices.push(v); if (second.parentEdge[v] !== -1) edges.push(second.parentEdge[v]); }
    vertices.reverse(); edges.reverse();
    return {length: second.dist[t], endpoints: [s, t], vertices, edges, first, second};
  }
  // tree/heavy_light_decomposition.hpp：重い子は部分木が真に大きい最初の子。軽い子を隣接リストの逆順に積み、重い子を最後に積む
  function heavyLight(g, rootVertex, onVisit = () => {}) {
    const t = rootedTree(g, rootVertex), n = g.n, heavy = Array(n).fill(-1), head = Array(n).fill(0), pos = Array(n).fill(0), at = [];
    for (const v of t.preorder) {
      const p = t.parent[v];
      if (p !== -1 && (heavy[p] === -1 || t.size[v] > t.size[heavy[p]])) heavy[p] = v;
    }
    for (const start of t.roots) {
      const stack = [[start, start]];
      while (stack.length) {
        const [v, chain] = stack.pop();
        head[v] = chain; pos[v] = at.length; at.push(v);
        for (let i = g.adj[v].length - 1; i >= 0; i--) {
          const to = g.adj[v][i].to;
          if (t.parent[to] === v && to !== heavy[v]) stack.push([to, to]);
        }
        if (heavy[v] !== -1) stack.push([heavy[v], chain]);
        onVisit(v, stack.map(([x]) => x));
      }
    }
    return {tree: t, heavy, head, pos, at};
  }
  // tree/centroid_decomposition.hpp の tree_centroids（成分ごと。重心は番号順）
  function treeCentroids(g) {
    const t = rootedTree(g, 0), result = [], largestOf = [];
    for (let v = 0; v < g.n; v++) {
      const total = t.size[t.roots[t.component[v]]];
      let largest = total - t.size[v];
      for (const e of g.adj[v]) if (t.parent[e.to] === v) largest = Math.max(largest, t.size[e.to]);
      largestOf.push(largest);
      if (largest <= Math.floor(total / 2)) result.push(v);
    }
    return {centroids: result, largest: largestOf, tree: t};
  }
  // CentroidDecomposition：タスクのスタック（後に積んだ成分から）。成分は BFS 順に集め、その順で最初に条件を満たす頂点が重心
  function centroidDecomposition(g, onCenter = () => {}) {
    const n = g.n, t = rootedTree(g, 0), parent = Array(n).fill(-1), level = Array(n).fill(0), componentSize = Array(n).fill(0), roots = [];
    const removed = Array(n).fill(false), localParent = Array(n).fill(-1), size = Array(n).fill(0), tasks = t.roots.map(r => [r, -1]);
    while (tasks.length) {
      const [start, previous] = tasks.pop(), order = [start];
      localParent[start] = -1;
      for (let i = 0; i < order.length; i++) {
        const v = order[i]; size[v] = 1;
        for (const e of g.adj[v]) { if (removed[e.to] || e.to === localParent[v]) continue; localParent[e.to] = v; order.push(e.to); }
      }
      for (let i = order.length - 1; i >= 0; i--) if (localParent[order[i]] !== -1) size[localParent[order[i]]] += size[order[i]];
      const total = order.length, largestOf = [];
      let center = -1;
      // C++ は最初に条件を満たした頂点で打ち切る。図のために残りの頂点の値も求めるが、選ぶ重心は同じ
      for (const v of order) {
        let largest = total - size[v];
        for (const e of g.adj[v]) if (!removed[e.to] && localParent[e.to] === v) largest = Math.max(largest, size[e.to]);
        largestOf.push(largest);
        if (center === -1 && largest <= Math.floor(total / 2)) center = v;
      }
      if (center === -1) center = start;
      parent[center] = previous; level[center] = previous === -1 ? 0 : level[previous] + 1; componentSize[center] = total;
      if (previous === -1) roots.push(center);
      removed[center] = true;
      onCenter(center, order.slice(), previous, {size: order.map(v => size[v]), largest: largestOf});
      for (const e of g.adj[center]) if (!removed[e.to]) tasks.push([e.to, center]);
    }
    return {parent, level, componentSize, roots};
  }
  // tree/contour_query.hpp の ContourIndex。重心を level の順に（std::sort は 16 個以下なら挿入ソートなので同じ level は番号順）
  function contourIndex(g) {
    const n = g.n, cd = centroidDecomposition(g), order = range(0, n), records = range(0, n).map(() => []), allSize = Array(n).fill(1), branchSize = [], branchOf = [];
    order.sort((a, b) => cd.level[a] - cd.level[b] || a - b);
    const removed = Array(n).fill(false);
    for (const center of order) {
      removed[center] = true;
      records[center].push({centroid: center, distance: 0, branch: -1});
      for (const edge of g.adj[center]) if (!removed[edge.to]) {
        const branch = branchSize.length;
        branchSize.push(1); branchOf.push({centroid: center, first: edge.to});
        const stack = [[edge.to, center, 1]];
        while (stack.length) {
          const [v, p, d] = stack.pop();
          records[v].push({centroid: center, distance: d, branch});
          allSize[center] = Math.max(allSize[center], d + 1); branchSize[branch] = Math.max(branchSize[branch], d + 1);
          for (const e of g.adj[v]) if (e.to !== p && !removed[e.to]) stack.push([e.to, v, d + 1]);
        }
      }
    }
    return {records, allSize, branchSize, branchOf, order, cd};
  }
  const shiftedBound = (bound, distance, size) => (bound <= distance ? 0 : Math.min(bound - distance, size));

  // ---- 図の部品 -------------------------------------------------------------------------
  // 根付き木の図：親 → 子の向きに、子は DFS の順に並べる
  function treePanel(title, g, t, {labels, sub, top, classes, active = [], activeEdges = [], mark = [], dashed = [], edgeLabel, place} = {}) {
    const m = new Set(mark), d = new Set(dashed), label = edgeLabel || ((e, id) => (g.weighted ? `#${id}:${e[2]}` : `#${id}`));
    const kids = t.preorder.filter(v => t.parent[v] !== -1);
    const edges = kids.map(v => {
      const id = t.parentEdge[v];
      return [t.parent[v], v, label(g.edges[id], id), [m.has(id) ? "mark" : "", d.has(id) ? "dashed" : ""].filter(Boolean).join(" ")];
    });
    return {title, place, graph: {n: g.n, tree: true, edges, labels, sub, top, classes, active: active.filter(v => v >= 0),
      activeEdges: activeEdges.map(id => kids.findIndex(v => t.parentEdge[v] === id)).filter(i => i >= 0)}};
  }
  function recorder(snapshot) {
    const steps = [];
    return {steps, emit(title, detail, op = 0, extra = {}) {
      const {state, panels} = snapshot(extra);
      steps.push({title, detail, op, state: clone(state), panels: clone(panels)});
    }};
  }
  const strip = (title, values, {labels, states, hot, place} = {}) => ({title, place, strip: values, labels, states, hot});
  const table = (title, columns, rows, {hot, place} = {}) => ({title, place, columns, rows, hot});

  // ---- 仮想木（virtual_tree.hpp）---------------------------------------------------------
  function virtualTree(input) {
    const g = readTree(input, {minN: 1}), r = integer(input.root, 0, g.n - 1, "根 root ");
    const important = numbers(input, "important", 10, 0, g.n - 1, "指定する頂点");
    const t = rootedTree(g, r), byTin = (a, b) => t.tin[a] - t.tin[b];
    let sorted = null, vertices = null, stack = [], parent = [], roots = [], edgeLength = [], marked = [], done = 0;
    const {steps, emit} = recorder(({active = []}) => {
      const chosen = new Set(important), panels = [treePanel(`元の木（根 ${r}。頂点の下は tin、太枠は指定した頂点）`, g, t, {sub: t.tin.map(x => `tin ${x}`),
        classes: range(0, g.n).map(v => (chosen.has(v) ? "root" : "")), active})];
      if (sorted) panels.push(strip("important（tin 順・重複なし）", sorted));
      if (vertices) panels.push(strip("vertices（LCA を足して tin 順・重複なし。番号は local index）", vertices, {states: vertices.map((_, i) => (i < done ? "" : "later"))}));
      if (done) {
        panels.push(strip("stack（local index）", stack.slice(), {labels: stack.map((_, i) => i)}));
        const m = done, local = range(0, m), edges = local.filter(i => parent[i] !== -1).map(i => [parent[i], i, `長さ ${edgeLength[i]}`, ""]);
        panels.push({title: "仮想木（頂点は元の番号、下は local index。太枠は指定した頂点）", graph: {n: m, tree: true, edges, labels: local.map(i => String(vertices[i])),
          sub: local.map(i => `#${i}`), classes: local.map(i => (marked[i] ? "root" : "")), active: done && active.length ? [done - 1] : []}});
      }
      return {state: {important: sorted || important, vertices: vertices || [], parent, roots, edge_length: edgeLength, marked: marked.map(Number), stack}, panels};
    });
    emit(`VirtualTree(g, ${r})：根 ${r} から DFS`, `DoublingLCA の中の RootedTree が、根 ${r} の成分から順に行きがけ順の番号 tin を振ります。build は tin で並べて使います。`);
    sorted = important.slice().sort(byTin).filter((v, i, xs) => !i || xs[i - 1] !== v);
    emit("指定した頂点を tin の順に並べ、重複を除く", `build(${vec(important)})：tin 順に ${vec(sorted)}。`);
    const found = sorted.slice();
    vertices = found;
    for (let i = 1; i < sorted.length; i++) {
      const v = lcaOf(t, sorted[i - 1], sorted[i]);
      if (v !== -1) found.push(v);
      emit(`lca(${sorted[i - 1]}, ${sorted[i]}) = ${v}`, v === -1 ? "別の成分なので共通の祖先はなく、何も足しません。" : `tin で隣り合う 2 頂点の LCA を足します。仮想木に要る分岐点は、すべてこの形で現れます。`, 0, {active: [sorted[i - 1], sorted[i], v]});
    }
    vertices = found.slice().sort(byTin).filter((v, i, xs) => !i || xs[i - 1] !== v);
    const m = vertices.length;
    parent = Array(m).fill(-1); edgeLength = Array(m).fill(0); marked = Array(m).fill(false);
    emit("vertices を tin の順に並べ直し、重複を除く", `仮想木の頂点は ${m} 個：${vec(vertices)}。この順（DFS の順）で local index 0〜${m - 1} を振ります。`);
    let p = 0;
    for (let i = 0; i < m; i++) {
      const v = vertices[i], popped = [];
      if (p < sorted.length && sorted[p] === v) { marked[i] = true; ++p; }
      while (stack.length && !isAncestor(t, vertices[stack[stack.length - 1]], v)) popped.push(stack.pop());
      if (!stack.length) roots.push(i);
      else { parent[i] = stack[stack.length - 1]; edgeLength[i] = t.depth[v] - t.depth[vertices[parent[i]]]; }
      stack.push(i); done = i + 1;
      emit(`#${i}（頂点 ${v}）を置く`, `${popped.length ? `祖先でない ${popped.map(j => `#${j}`).join(", ")} をスタックから降ろし、` : ""}${parent[i] === -1 ? "スタックが空なので根にします。" : `スタックの一番上 #${parent[i]}（頂点 ${vertices[parent[i]]}）を親にします。辺の長さは深さの差 ${edgeLength[i]}。`}${marked[i] ? "指定した頂点なので marked。" : "LCA として足した頂点です。"}`, 0, {active: [v]});
    }
    if (!m) emit("指定した頂点がないので仮想木は空", "vertices・parent・roots・edge_length・marked はどれも空です。");
    const raw = {vertices, parent, roots, edge_length: edgeLength, marked: marked.map(Number)};
    return {steps, answers: {}, result: {vertices: vec(vertices), parent: vec(parent), roots: vec(roots), edge_length: vec(edgeLength), marked: vec(raw.marked)}, raw};
  }

  // ---- DSU on Tree（dsu_on_tree.hpp）----------------------------------------------------
  function dsuOnTree(input) {
    const g = readTree(input, {minN: 1}), r = integer(input.root, 0, g.n - 1, "根 root "), n = g.n;
    const colors = perVertex(input, "colors", n, 0, 99, "色", range(0, n));
    const t = rootedTree(g, r), children = range(0, n).map(() => []), heavy = Array(n).fill(-1);
    for (const v of t.preorder) if (t.parent[v] !== -1) {
      const p = t.parent[v];
      children[p].push(v);
      if (heavy[p] === -1 || t.size[v] > t.size[heavy[p]]) heavy[p] = v;
    }
    const heavyEdges = range(0, n).filter(v => t.parent[v] !== -1 && heavy[t.parent[v]] === v).map(v => t.parentEdge[v]);
    const count = new Map(), answer = Array(n).fill(null), stack = [], inBag = Array(n).fill(false);
    let adds = 0, removes = 0;
    const eventText = e => `${e.v}:${e.stage}${e.stage === 0 ? (e.keep ? "残す" : "消す") : ""}`;
    const {steps, emit} = recorder(({active = []}) => ({
      state: {answer: answer.map(x => (x === null ? "—" : x)), bag: [...count.entries()].sort((a, b) => a[0] - b[0]).map(([c, k]) => `${c}×${k}`), stack: stack.map(eventText)},
      panels: [treePanel(`根 ${r} の木（太線は重い子への辺、太枠は袋に入っている頂点。下は色、上は answer）`, g, t, {mark: heavyEdges,
        sub: colors.map(c => `色 ${c}`), top: answer.map(x => (x === null ? "" : `答え ${x}`)), classes: inBag.map(x => (x ? "root" : "")), active}),
      strip("イベントのスタック（右が一番上。v:段階、0 は「入る」）", stack.map(eventText)),
      table("袋（色 → 個数。answer は色の種類数）", ["色", "個数"], [...count.entries()].sort((a, b) => a[0] - b[0]).map(([c, k]) => [c, k]))]
    }));
    const add = v => { count.set(colors[v], (count.get(colors[v]) || 0) + 1); inBag[v] = true; ++adds; };
    const remove = v => { const k = count.get(colors[v]) - 1; if (k) count.set(colors[v], k); else count.delete(colors[v]); inBag[v] = false; ++removes; };
    for (let i = t.roots.length - 1; i >= 0; i--) stack.push({v: t.roots[i], stage: 0, keep: false});
    emit("重い子を決め、根をスタックに積む", `各頂点の子のうち部分木が一番大きい子（同じなら先の子）が重い子です。根 ${vec(t.roots)} を keep = false で積みます。`);
    while (stack.length) {
      const event = stack.pop(), v = event.v;
      if (event.stage === 0) {
        if (!event.keep) stack.push({v, stage: 3, keep: false});
        stack.push({v, stage: 2, keep: true}, {v, stage: 1, keep: true});
        if (heavy[v] !== -1) stack.push({v: heavy[v], stage: 0, keep: true});
        for (let i = children[v].length - 1; i >= 0; i--) if (children[v][i] !== heavy[v]) stack.push({v: children[v][i], stage: 0, keep: false});
        const light = children[v].filter(c => c !== heavy[v]);
        emit(`${v} に入る（keep = ${event.keep}）`, `${light.length ? `軽い子 ${list(light)} を先に（消す前提で）処理し、` : ""}${heavy[v] !== -1 ? `重い子 ${heavy[v]} は袋を残したまま処理します。` : "葉です。"}そのあと段階 1（足す）・2（答える）${event.keep ? "" : "・3（消す）"}を行います。`, 0, {active: [v]});
      } else if (event.stage === 1) {
        const added = [];
        for (const c of children[v]) if (c !== heavy[v]) for (let i = t.tin[c]; i < t.tout[c]; i++) { add(t.preorder[i]); added.push(t.preorder[i]); }
        add(v); added.push(v);
        emit(`${v}：軽い部分木と ${v} を袋に足す`, `add を ${added.length} 回：${list(added)}。重い子の部分木は袋に残っているので足し直しません。`, 0, {active: added});
      } else if (event.stage === 2) {
        answer[v] = count.size;
        emit(`answer(${v}) = ${answer[v]}`, `袋には ${v} の部分木の頂点がちょうど入っています。色の種類数は ${answer[v]}。`, 0, {active: [v]});
      } else {
        const removed = [];
        for (let i = t.tin[v]; i < t.tout[v]; i++) { remove(t.preorder[i]); removed.push(t.preorder[i]); }
        emit(`${v} の部分木を袋から消す`, `keep = false（軽い子か根）なので remove を ${removed.length} 回：${list(removed)}。`, 0, {active: removed});
      }
    }
    const raw = {answer, adds, removes};
    return {steps, answers: {}, result: {answer: vec(answer), adds, removes}, raw};
  }

  // ---- 木のハッシュ（tree_hash.hpp）-----------------------------------------------------
  const U64 = (1n << 64n) - 1n, HASH_MOD = [1000000007n, 1000000009n], HASH_SEED = 0x243f6a8885a308d3n;
  function splitmix(state) {
    state.s = (state.s + 0x9e3779b97f4a7c15n) & U64;
    let x = state.s;
    x = ((x ^ (x >> 30n)) * 0xbf58476d1ce4e5b9n) & U64;
    x = ((x ^ (x >> 27n)) * 0x94d049bb133111ebn) & U64;
    return x ^ (x >> 31n);
  }
  const hashLess = (a, b) => (a.size !== b.size ? a.size < b.size : a.value[0] !== b.value[0] ? a.value[0] < b.value[0] : a.value[1] < b.value[1]);
  const hashText = h => `${h.size}:(${h.value[0]}, ${h.value[1]})`;
  // rooted_tree_hash：salt[高さ] を使い、子のハッシュに salt を足して掛け合わせる
  function rootedHash(g, rootVertex, onVertex = () => {}) {
    const t = rootedTree(g, rootVertex), n = g.n, state = {s: HASH_SEED};
    const salt = range(0, n).map(() => [0, 1].map(j => 1n + splitmix(state) % (HASH_MOD[j] - 1n)));
    const hash = Array(n).fill(null), height = Array(n).fill(0);
    for (const v of t.postorder) {
      const kids = g.adj[v].filter(e => t.parent[e.to] === v).map(e => e.to);
      for (const c of kids) height[v] = Math.max(height[v], height[c] + 1);
      const value = [1n, 1n];
      for (const c of kids) for (let j = 0; j < 2; j++) value[j] = value[j] * ((salt[height[v]][j] + BigInt(hash[c].value[j])) % HASH_MOD[j]) % HASH_MOD[j];
      hash[v] = {size: t.size[v], value: value.map(Number)};
      onVertex(v, kids, hash, height);
    }
    return {tree: t, hash, height, salt};
  }
  function treeHash(input) {
    const kind = choice(input, "kind", ["rooted", "unrooted"], "種類");
    const g = readTree(input, {minN: 0}), n = g.n;
    const r = kind === "rooted" && n ? integer(input.root, 0, n - 1, "根 root ") : 0;
    let shown = null, hashes = Array(n).fill(null), heights = Array(n).fill(null), saltRows = [], centers = [], largest = [];
    const groupNames = () => {
      const names = new Map(), letters = "ABCDEFGHIJKLMNOP";
      return hashes.map(h => { if (!h) return ""; const key = hashText(h); if (!names.has(key)) names.set(key, letters[names.size]); return names.get(key); });
    };
    const {steps, emit} = recorder(({active = []}) => {
      const panels = [], groups = groupNames();
      if (shown) panels.push(treePanel(`根 ${shown.roots.length ? shown.roots[0] : "—"} の木（下は高さ、上は同じハッシュの組を同じ文字で）`, g, shown, {sub: heights.map(h => (h === null ? "" : `高さ ${h}`)), top: groups, active,
        classes: range(0, n).map(v => (centers.includes(v) ? "root" : ""))}));
      if (saltRows.length) panels.push(table("salt[高さ]（seed から splitmix64 で作る 2 つの法の値）", ["高さ", "mod 1e9+7", "mod 1e9+9"], saltRows, {place: "details"}));
      panels.push(table("hash[v] = {size, value}", ["v", "size", "value[0]", "value[1]", "高さ", "組"], range(0, n).filter(v => hashes[v]).map(v => [v, hashes[v].size, hashes[v].value[0], hashes[v].value[1], heights[v], groups[v]]), {hot: active.map(v => range(0, n).filter(u => hashes[u]).indexOf(v)).filter(i => i >= 0)}));
      if (largest.length) panels.push(table("重心の判定（最大の残り成分 ≤ n / 2）", ["v", "最大の残り成分", "重心"], largest.map((x, v) => [v, x, centers.includes(v) ? "○" : ""])));
      return {state: {hash: hashes.map(h => (h ? hashText(h) : "—")), height: heights.map(h => (h === null ? "—" : h)), centers}, panels};
    });
    const hashAt = (rootVertex, verbose) => {
      shown = rootedTree(g, rootVertex); hashes = Array(n).fill(null); heights = Array(n).fill(null);
      const res = rootedHash(g, rootVertex, (v, kids, hash, height) => {
        hashes[v] = hash[v]; heights[v] = height[v];
        if (verbose) emit(`hash[${v}] を求める`, kids.length ? `子 ${list(kids)} の高さから高さ ${height[v]}。value = ∏ (salt[${height[v]}] + hash[子]) を 2 つの法で計算します（子の順に依らない）。` : "葉なので高さ 0、value = (1, 1)（空の積）。", 0, {active: [v, ...kids]});
      });
      saltRows = res.salt.map((s, k) => [k, String(s[0]), String(s[1])]);
      return res;
    };
    if (kind === "rooted") {
      if (!n) {
        emit("頂点がない", "rooted_tree_hash は空の hash・parent・height・roots を返します。");
        return {steps, answers: {}, result: {hash: "[]"}, raw: {hash: []}};
      }
      shown = rootedTree(g, r);
      const state = {s: HASH_SEED};
      saltRows = range(0, n).map(k => { const s = [0, 1].map(j => 1n + splitmix(state) % (HASH_MOD[j] - 1n)); return [k, String(s[0]), String(s[1])]; });
      emit(`rooted_tree_hash(g, ${r})：salt を用意して根 ${r} から DFS`, "重みは捨てて形だけを見ます。高さごとの salt を seed から作り、帰りがけ順に下からハッシュを決めます。");
      const res = hashAt(r, true);
      const groups = groupNames();
      emit("同じ形の部分木は同じハッシュ", `部分木の形（根付き・子の順は問わない）が同じなら hash が一致します：${range(0, n).map(v => `${v}→${groups[v]}`).join(" ")}。異なる形が同じ値になる確率は小さいだけで 0 ではありません。`);
      const raw = {hash: res.hash.map(h => [h.size, h.value[0], h.value[1]]), height: res.height, parent: res.tree.parent, roots: res.tree.roots};
      return {steps, answers: {}, result: {hash: res.hash.map(hashText).join(" "), height: vec(res.height), roots: vec(res.tree.roots)}, raw};
    }
    if (!n) {
      emit("頂点がない", "unrooted_tree_hash は {size = 0, value = (0, 0)} を返します。");
      return {steps, answers: {}, result: {hash: "0:(0, 0)"}, raw: {hash: [0, 0, 0]}};
    }
    const cs = treeCentroids(g);
    if (cs.tree.roots.length !== 1) fail("木が連結ではありません（C++ の unrooted_tree_hash は invalid_argument「unrooted tree hash requires a connected tree」を投げます）。");
    shown = cs.tree; centers = cs.centroids; largest = cs.largest;
    emit(`重心を探す：${list(centers)}`, `頂点 0 から DFS し、v を除いたときの最大の成分が n / 2 = ${Math.floor(n / 2)} 以下の頂点を重心とします。重心は 1 個か、隣り合う 2 個です。`, 0, {active: centers});
    let best = null;
    for (const c of centers) {
      const res = hashAt(c, false);
      const candidate = res.hash[c];
      emit(`重心 ${c} を根にしたハッシュ ${hashText(candidate)}`, `rooted_tree_hash(g, ${c}).hash[${c}]。${best ? (hashLess(candidate, best) ? "前の候補より小さいので、こちらを採ります。" : "前の候補の方が小さい（同じ）ので、前のままです。") : ""}`, 0, {active: [c]});
      if (!best || hashLess(candidate, best)) best = candidate;
    }
    emit(`unrooted_tree_hash = ${hashText(best)}`, "重心を根にしたハッシュの小さい方（size → value の辞書順）です。根の選び方に依らないので、根なし木の同型判定に使えます。");
    return {steps, answers: {}, result: {hash: hashText(best), centers: vec(centers)}, raw: {hash: [best.size, best.value[0], best.value[1]]}};
  }

  // ---- 木の中心（tree_center.hpp）--------------------------------------------------------
  function treeCenter(input) {
    const kind = choice(input, "kind", ["unweighted", "weighted"], "種類");
    const g = readTree(input, {minN: 0, weight: {name: "重み", lo: -99, hi: 99}}), n = g.n;
    if (kind === "weighted") g.edges.forEach((e, i) => { if (e[2] < 0) fail(`辺の ${i + 1} 行目の重みが負です（weighted_tree_center は invalid_argument「negative/NaN tree weight」を投げます）。`); });
    const unit = {n, weighted: false, edges: g.edges.map(([u, v]) => [u, v, 1])};
    unit.adj = adjacency(unit);
    const work = kind === "weighted" ? g : unit;
    let shown = null, dist = Array(n).fill(null), path = [], extra = {}, ecc = null;
    const {steps, emit} = recorder(({active = []}) => {
      const pathEdges = new Set(path.length ? path.slice(1).map((v, i) => work.adj[v].find(e => e.to === path[i]).id) : []);
      const panels = [];
      if (!n) panels.push({title: "木", graph: {n: 0, edges: []}, empty: "頂点がありません（n = 0）。"});
      if (shown) panels.push(treePanel(`${kind === "weighted" ? "重み付き" : "重みを 1 にした"}木（下は根からの距離、太線は直径、太枠は中心）`, work, shown, {sub: dist.map(d => (d === null ? "" : `距離 ${d}`)), mark: [...pathEdges],
        classes: range(0, n).map(v => ((extra.centers || []).includes(v) ? "root" : "")), active}));
      if (ecc) panels.push(table("離心度 = max(端点 s からの距離, 端点 t からの距離)", ["v", "s から", "t から", "離心度"], ecc.map((row, v) => [v, ...row])));
      return {state: {distance: dist.map(d => (d === null ? "—" : d)), path, ...extra}, panels};
    });
    if (!n) {
      emit("頂点がない", kind === "weighted" ? "weighted_tree_center は既定値（vertices は空、vertex・edge_id は −1）を返します。" : "tree_center は radius = 0、vertices は空を返します。");
      const raw = kind === "weighted" ? {vertices: [], vertex_radius: 0, radius_twice: 0, vertex: -1, edge_id: -1, from: -1, to: -1, offset_twice: 0} : {radius: 0, vertices: []};
      return {steps, answers: {}, result: Object.fromEntries(Object.entries(raw).map(([k, x]) => [k, Array.isArray(x) ? vec(x) : x])), raw};
    }
    const d = treeDiameter(work);
    shown = d.first; dist = d.first.dist.slice();
    emit(`頂点 0 から DFS：最遠は ${d.endpoints[0]}`, `${kind === "weighted" ? "" : "重みを捨てて辺の数で測ります。"}tree_diameter は根 0 からの距離が最大の頂点（同じなら番号の小さい方）を直径の端点 s にします。`, 0, {active: [d.endpoints[0]]});
    shown = d.second; dist = d.second.dist.slice();
    emit(`s = ${d.endpoints[0]} から DFS：最遠は t = ${d.endpoints[1]}`, `s からの最遠点 t までが直径で、長さ ${d.length}。`, 0, {active: d.endpoints});
    path = d.vertices;
    emit(`直径 ${vec(path)}（長さ ${d.length}）`, "t から親をたどって s まで戻り、逆順にします。", 0, {active: path});
    if (kind === "unweighted") {
      const radius = Math.floor((d.length + 1) / 2), vertices = [path[Math.floor(d.length / 2)]];
      if (d.length % 2) vertices.push(path[Math.floor(d.length / 2) + 1]);
      vertices.sort((a, b) => a - b);
      extra = {centers: vertices, radius};
      emit(`中心 ${set(vertices)}、半径 ${radius}`, `直径の真ん中です。長さ ${d.length} が${d.length % 2 ? "奇数なので真ん中の辺の両端 2 頂点" : "偶数なので真ん中の 1 頂点"}。radius = ⌈${d.length} / 2⌉ = ${radius}。`, 0, {active: vertices});
      return {steps, answers: {}, result: {radius, vertices: vec(vertices)}, raw: {radius, vertices}};
    }
    const a = d.second, b = rootedTree(g, d.endpoints[1]);
    let vertexRadius = d.length;
    const centers = [];
    ecc = range(0, n).map(v => [a.dist[v], b.dist[v], Math.max(a.dist[v], b.dist[v])]);
    for (let v = 0; v < n; v++) {
      const e = ecc[v][2];
      if (e < vertexRadius) { vertexRadius = e; centers.length = 0; }
      if (e === vertexRadius) centers.push(v);
    }
    extra = {centers: centers.slice(), vertex_radius: vertexRadius};
    emit(`離心度が最小の頂点 ${set(centers)}（vertex_radius = ${vertexRadius}）`, "どの頂点からの最遠点も直径の端点 s か t なので、離心度は 2 回の DFS の距離の大きい方です。", 0, {active: centers});
    const res = {vertices: centers, vertex_radius: vertexRadius, radius_twice: d.length, vertex: -1, edge_id: -1, from: -1, to: -1, offset_twice: 0};
    for (let i = 0; i < path.length; i++) {
      const v = path[i], prefix = a.dist[v], suffix = d.length - prefix;
      if (prefix === suffix) {
        res.vertex = v;
        emit(`直径のちょうど真ん中は頂点 ${v}`, `s からの距離 ${prefix} と t までの距離 ${suffix} が等しいので、連続な中心は頂点 ${v}（vertex = ${v}）。`, 0, {active: [v]});
        break;
      }
      if (prefix > suffix) {
        res.edge_id = d.edges[i - 1]; res.from = path[i - 1]; res.to = v;
        const before = a.dist[res.from];
        res.offset_twice = (d.length - before) - before;
        emit(`真ん中は辺 #${res.edge_id}（${res.from}–${v}）の途中`, `${res.from} から距離 ${res.offset_twice} / 2 の点が連続な中心です。半整数でも正確に表すため 2 倍の offset_twice = ${res.offset_twice}、半径の 2 倍 radius_twice = ${d.length}。`, 0, {active: [res.from, v]});
        break;
      }
    }
    extra = {...extra, vertex: res.vertex, edge_id: res.edge_id, offset_twice: res.offset_twice};
    return {steps, answers: {}, result: {vertices: vec(res.vertices), vertex_radius: res.vertex_radius, radius_twice: res.radius_twice, vertex: res.vertex, edge_id: res.edge_id, from: res.from, to: res.to, offset_twice: res.offset_twice}, raw: res};
  }

  // ---- Prüfer code（prufer_code.hpp）----------------------------------------------------
  // std::priority_queue<int, vector<int>, greater<int>>：いつも最小の葉が出る
  const minPop = xs => { const i = xs.indexOf(Math.min(...xs)); return xs.splice(i, 1)[0]; };
  function pruferCode(input) {
    const kind = choice(input, "kind", ["encode", "decode"], "向き");
    if (kind === "encode") {
      const g = readTree(input, {minN: 0});
      if (!g.n) fail("頂点がありません（prufer_encode は invalid_argument「Pruefer tree must be nonempty」を投げます）。");
      const t = rootedTree(g, 0);
      if (t.roots.length !== 1) fail("木が連結ではありません（prufer_encode は invalid_argument「Pruefer tree must be connected」を投げます）。");
      const n = g.n, degree = range(0, n).map(v => g.adj[v].length), leaves = range(0, n).filter(v => degree[v] === 1), code = [];
      const {steps, emit} = recorder(({active = []}) => ({
        state: {degree, leaves: leaves.slice().sort((a, b) => a - b), code},
        panels: [treePanel("木（根 0 で描く。下は残りの次数、点線の枠は取り除いた葉）", g, t, {sub: degree.map(x => `次数 ${x}`), classes: degree.map(x => (x ? "" : "red")), active}),
          strip("code", code.slice()), strip("葉の優先度付きキュー（小さい順）", leaves.slice().sort((a, b) => a - b))]
      }));
      emit("次数 1 の頂点を葉のキューに入れる", `葉は ${list(leaves.slice().sort((a, b) => a - b))}。n − 2 = ${Math.max(0, n - 2)} 回、最小の葉を取り除いて隣の頂点を書き出します。`);
      for (let i = 0; i < n - 2; i++) {
        const v = minPop(leaves);
        degree[v] = 0;
        for (const e of g.adj[v]) if (degree[e.to]) {
          code.push(e.to);
          if (--degree[e.to] === 1) leaves.push(e.to);
          emit(`最小の葉 ${v} を取り除き、隣の ${e.to} を書く`, `code に ${e.to} を足します。${degree[e.to] === 1 ? `${e.to} の次数が 1 になったので葉のキューへ。` : `${e.to} の残りの次数は ${degree[e.to]}。`}`, 0, {active: [v, e.to]});
          break;
        }
      }
      emit(`prufer_encode = ${vec(code)}`, n >= 2 ? "最後に残る 2 頂点の辺は書きません。長さ n − 2 の列と、ラベル付きの木が 1 対 1 に対応します。" : "頂点が 1 個なので空の列です。");
      return {steps, answers: {}, result: {code: vec(code)}, raw: {code}};
    }
    const n = integer(input.n, 0, 10, "頂点数 n "), code = numbers(input, "code", 10, -1, 10, "code");
    if (n <= 0 || code.length !== (n >= 2 ? n - 2 : 0)) fail(`code の長さは n − 2 = ${Math.max(0, n - 2)} にしてください（n は 1 以上。prufer_decode は invalid_argument「invalid Pruefer length」を投げます）。`);
    code.forEach((v, i) => { if (v < 0 || v >= n) fail(`code の ${i + 1} 番目 ${v} が頂点の範囲 0〜${n - 1} の外です（prufer_decode は invalid_argument「invalid Pruefer label」を投げます）。`); });
    const degree = Array(n).fill(1), edges = [];
    for (const v of code) ++degree[v];
    const leaves = range(0, n).filter(v => degree[v] === 1);
    const graph = () => ({title: "できた辺（番号は add_edge の順）", graph: {n, edges: edges.map(([u, v], id) => [u, v, `#${id}`, ""]), sub: degree.map(x => `次数 ${x}`)}});
    const {steps, emit} = recorder(({active = []}) => {
      const panel = graph();
      panel.graph.active = active;
      return {state: {degree, leaves: leaves.slice().sort((a, b) => a - b), edges: edges.map(([u, v]) => `${u}-${v}`)}, panels: [panel,
        strip("code（印は使った位置）", code, {states: code.map((_, i) => (i < edges.length ? "" : "later"))}), strip("葉の優先度付きキュー（小さい順）", leaves.slice().sort((a, b) => a - b))]};
    });
    emit("次数 = 1 + code に現れる回数", `次数 1 の頂点が葉です：${list(leaves)}。`);
    if (n === 1) {
      emit("頂点 1 個の木", "辺はありません。");
      return {steps, answers: {}, result: {edges: "[]"}, raw: {edges: []}};
    }
    for (const v of code) {
      const u = minPop(leaves);
      edges.push([u, v]); --degree[u];
      if (--degree[v] === 1) leaves.push(v);
      emit(`add_edge(${u}, ${v})`, `最小の葉 ${u} を code の次の値 ${v} につなぎます。${degree[v] === 1 ? `${v} は葉になりました。` : ""}`, 0, {active: [u, v]});
    }
    const u = minPop(leaves), w = leaves[0];
    edges.push([u, w]);
    emit(`残る 2 つの葉をつなぐ：add_edge(${u}, ${w})`, `n − 1 = ${n - 1} 本の辺で木ができました。`, 0, {active: [u, w]});
    return {steps, answers: {}, result: {edges: edges.map(([a, b]) => `${a}-${b}`).join(" ")}, raw: {edges}};
  }

  // ---- 根を変えたときの部分木（rerooted_subtree.hpp）-------------------------------------
  function rerootedSubtree(input) {
    const g = readTree(input, {minN: 1}), n = g.n, r = integer(input.root, 0, n - 1, "HLD の根 root ");
    const ops = readOps(input, {intervals: ["int", "int"]}, 10), answers = {};
    let built = 0, pending = [], intervals = null, excluded = null;
    const h = heavyLight(g, r, () => {});
    const t = h.tree, heavyEdges = range(0, n).filter(v => t.parent[v] !== -1 && h.heavy[t.parent[v]] === v).map(v => t.parentEdge[v]);
    const {steps, emit} = recorder(({active = [], top}) => {
      const states = h.at.map((v, i) => (i >= built ? "later" : intervals ? (intervals.some(([l, rr]) => l <= i && i < rr) ? "mark" : "outside") : ""));
      return {state: {pos: h.pos.map((p, v) => (h.at.indexOf(v) < built ? p : "—")), head: h.head.map((x, v) => (h.at.indexOf(v) < built ? x : "—")), stack: pending, intervals: intervals ? intervals.map(interval) : []},
        panels: [treePanel(`HLD（根 ${r}。太線は重い辺、下は pos）`, g, t, {mark: heavyEdges, sub: h.pos.map((p, v) => (h.at.indexOf(v) < built ? `pos ${p}` : "")), top, active,
          classes: range(0, n).map(v => (h.head[v] === v ? "root" : ""))}),
          strip("vertex_at（pos の順。印は答えの区間）", h.at.slice(), {states, labels: h.at.map((_, i) => i)})]};
    });
    // HLD を作る手順をもう一度たどって見せる（結果は heavyLight と同じ）
    const order = [];
    heavyLight(g, r, (v, stack) => order.push({v, stack}));
    emit(`HeavyLightDecomposition(g, ${r})`, "重い子（部分木が真に大きい最初の子）を決めます。太枠は heavy path の先頭（head[v] = v）。", -1);
    for (const {v, stack} of order) {
      built++; pending = stack;
      emit(`pos[${v}] = ${h.pos[v]}`, `スタックから ${v} を取り出して次の位置に置きます（head = ${h.head[v]}）。重い子を最後に積むので、heavy path が pos の連続区間になります。`, -1, {active: [v]});
    }
    pending = [];
    ops.forEach(([, rr, v], k) => {
      integer(rr, 0, n - 1, `${k + 1} 番目の操作の root `); integer(v, 0, n - 1, `${k + 1} 番目の操作の v `);
      intervals = null;
      if (t.component[rr] !== t.component[v]) {
        answers[k] = "例外 invalid_argument";
        emit(`intervals(${rr}, ${v})：別の成分`, "root と v が別の成分なので、C++ は invalid_argument「rerooted subtree vertices are disconnected」を投げます。", k, {active: [rr, v]});
        return;
      }
      const fixed = t.roots[t.component[v]], whole = [h.pos[fixed], h.pos[fixed] + t.size[fixed]];
      let why;
      if (rr === v) { intervals = [whole]; why = `根が v 自身なので、成分全体 ${interval(whole)}。`; }
      else if (!isAncestor(t, v, rr)) { intervals = [[h.pos[v], h.pos[v] + t.size[v]]]; why = `新しい根 ${rr} は v の部分木の外なので、元の部分木 ${interval(intervals[0])} のまま。`; }
      else {
        let child = rr;
        while (h.head[child] !== h.head[v]) {
          const hd = h.head[child];
          if (t.parent[hd] === v) { child = hd; break; }
          child = t.parent[hd];
        }
        if (h.head[child] === h.head[v]) child = h.at[h.pos[v] + 1];
        const ex = [h.pos[child], h.pos[child] + t.size[child]];
        intervals = [];
        if (whole[0] < ex[0]) intervals.push([whole[0], ex[0]]);
        if (ex[1] < whole[1]) intervals.push([ex[1], whole[1]]);
        why = `新しい根 ${rr} は v の子 ${child} の部分木にあります（heavy path を head から親へ跳んで探す）。成分全体 ${interval(whole)} から ${child} の部分木 ${interval(ex)} を除いた残りです。`;
      }
      const covered = intervals.flatMap(([l, x]) => h.at.slice(l, x)).sort((a, b) => a - b);
      answers[k] = intervals.map(interval).join(" ");
      emit(`intervals(${rr}, ${v}) = ${answers[k] || "なし"}`, `${why}頂点 ${set(covered)}。`, k, {active: [rr, v]});
    });
    return {steps, answers, result: {pos: vec(h.pos), head: vec(h.head)}, raw: {pos: h.pos, head: h.head, answers}};
  }

  // ---- 木の同型（tree_isomorphism.hpp）---------------------------------------------------
  function treeIsomorphism(input) {
    // C++ は A の閉路・連結性を調べてから B を調べる
    const a = readTree(input, {minN: 0, maxN: 8, what: "木 A の辺", label: "木 A の頂点数 n ", connected: "木 A が連結ではありません（tree_isomorphism は invalid_argument「tree isomorphism requires connected trees」を投げます）。"});
    const b = readTree(input, {nKey: "m", key: "edges_b", minN: 0, maxN: 8, what: "木 B の辺", label: "木 B の頂点数 m ", connected: "木 B が連結ではありません（tree_isomorphism は invalid_argument「tree isomorphism requires connected trees」を投げます）。"});
    const n = a.n;
    let ta = null, tb = null, codeA = Array(n).fill(null), codeB = Array(b.n).fill(null), dictionary = [], mapping = Array(n).fill(-1), ca = [], cb = [];
    const {steps, emit} = recorder(({activeA = [], activeB = []}) => {
      const panels = [];
      const draw = (title, g, t, code, centers, active) => (t ? treePanel(title, g, t, {sub: code.map(c => (c === null ? "" : `code ${c}`)), active, classes: range(0, g.n).map(v => (centers.includes(v) ? "root" : "")),
        top: g === a ? mapping.map(x => (x === -1 ? "" : `→ ${x}`)) : undefined}) : null);
      panels.push(draw(`木 A（根 ${ta ? ta.roots[0] : "—"}。太枠は重心、下は AHU の番号、上は対応先）`, a, ta, codeA, ca, activeA));
      panels.push(draw(`木 B（根 ${tb ? tb.roots[0] : "—"}。太枠は重心）`, b, tb, codeB, cb, activeB));
      panels.push(table("辞書（子の番号の昇順の列 → 番号。std::map で初めて出た順に番号を振る）", ["子の番号の列", "番号"], dictionary.map(([key, id]) => [vec(key), id])));
      return {state: {mapping, dictionary_size: dictionary.length}, panels: panels.filter(Boolean)};
    });
    if (n !== b.n) {
      emit(`頂点数が違う（${n} と ${b.n}）`, "同型ではありません。isomorphic = false、mapping は空です。");
      return {steps, answers: {}, result: {isomorphic: "false", mapping: "[]"}, raw: {isomorphic: 0, mapping: []}};
    }
    if (!n) {
      emit("どちらも空の木", "isomorphic = true、mapping は空です。");
      return {steps, answers: {}, result: {isomorphic: "true", mapping: "[]"}, raw: {isomorphic: 1, mapping: []}};
    }
    ca = treeCentroids(a).centroids; cb = treeCentroids(b).centroids;
    ta = rootedTree(a, 0); tb = rootedTree(b, 0);
    emit(`重心：A は ${set(ca)}、B は ${set(cb)}`, "同型なら重心どうしが対応します。重心の組を順に根にして試します。", 0, {activeA: ca, activeB: cb});
    for (const ra of ca) for (const rb of cb) {
      ta = rootedTree(a, ra); tb = rootedTree(b, rb);
      const dict = new Map();
      dictionary = [];
      codeA = Array(n).fill(null); codeB = Array(n).fill(null); mapping = Array(n).fill(-1);
      const encode = (g, t, code) => {
        for (const v of t.postorder) {
          const key = g.adj[v].filter(e => t.parent[e.to] === v).map(e => code[e.to]).sort((x, y) => x - y), k = key.join(",");
          if (!dict.has(k)) { dict.set(k, dict.size); dictionary.push([key, dict.get(k)]); }
          code[v] = dict.get(k);
        }
      };
      encode(a, ta, codeA);
      emit(`A を根 ${ra} で番号付け`, "帰りがけ順に、子の番号を昇順に並べた列を辞書で番号に変えます（AHU 法）。同じ形の部分木は同じ番号になります。", 0, {activeA: [ra]});
      encode(b, tb, codeB);
      const same = codeA[ra] === codeB[rb];
      emit(`B を根 ${rb} で番号付け：根の番号 ${codeA[ra]} と ${codeB[rb]}`, `同じ辞書で B も番号付けします。${same ? "根の番号が一致したので同型です。対応を作ります。" : "根の番号が違うので、この重心の組では同型になりません。"}`, 0, {activeA: [ra], activeB: [rb]});
      if (!same) continue;
      const stack = [[ra, rb]];
      while (stack.length) {
        const [u, v] = stack.pop();
        mapping[u] = v;
        const left = a.adj[u].filter(e => ta.parent[e.to] === u).map(e => [codeA[e.to], e.to]).sort((x, y) => x[0] - y[0] || x[1] - y[1]);
        const right = b.adj[v].filter(e => tb.parent[e.to] === v).map(e => [codeB[e.to], e.to]).sort((x, y) => x[0] - y[0] || x[1] - y[1]);
        for (let i = 0; i < left.length; i++) stack.push([left[i][1], right[i][1]]);
        emit(`mapping[${u}] = ${v}`, left.length ? `子を (番号, 頂点) の昇順に並べ、同じ位置どうしを対応させてスタックに積みます：${left.map(([, x], i) => `${x}→${right[i][1]}`).join(", ")}。` : "葉です。", 0, {activeA: [u], activeB: [v]});
      }
      emit("同型", `isomorphic = true、mapping = ${vec(mapping)}（A の頂点 → B の頂点）。辺がちょうど対応します。`);
      return {steps, answers: {}, result: {isomorphic: "true", mapping: vec(mapping)}, raw: {isomorphic: 1, mapping}};
    }
    mapping = Array(n).fill(-1);
    emit("同型ではない", "どの重心の組でも根の番号が一致しませんでした。isomorphic = false、mapping は空です。");
    return {steps, answers: {}, result: {isomorphic: "false", mapping: "[]"}, raw: {isomorphic: 0, mapping: []}};
  }

  // ---- 距離ごとの頂点対の数（tree_distance_distribution.hpp）----------------------------
  const selfConvolution = a => { const c = Array(Math.max(0, 2 * a.length - 1)).fill(0); a.forEach((x, i) => a.forEach((y, j) => { c[i + j] += x * y; })); return c; };
  function treeDistanceDistribution(input) {
    const g = readTree(input, {minN: 0}), n = g.n;
    const index = contourIndex(g);
    let doneCenters = [], arrays = [], answer = Array(n).fill(0), current = null;
    const {steps, emit} = recorder(({active = []}) => {
      const t = rootedTree(g, 0);
      return {state: {answer, level: index.cd.level},
        panels: [treePanel("木（下は重心分解の level、太枠は処理済みの重心）", g, t, {sub: index.cd.level.map(x => `level ${x}`), classes: range(0, n).map(v => (doneCenters.includes(v) ? "root" : "")), active}),
          table("距離ごとの個数の列と自己畳み込み（all は重心から、sub は枝ごと）", ["列", "距離ごとの個数", "畳み込み", "符号"], arrays, {hot: current === null ? [] : [current]}),
          strip("answer（距離 → 頂点対の数。最後に 2 で割る）", answer.slice(), {labels: range(0, n)})]};
    });
    if (!n) {
      emit("頂点がない", "空の列を返します。");
      return {steps, answers: {}, result: {answer: "[]"}, raw: {answer: []}};
    }
    emit("重心分解（ContourIndex）", `重心を level の順に ${vec(index.order)} と処理し、各頂点に「重心・距離・枝」の記録を付けます。重さは使いません。`);
    const all = index.allSize.map(s => Array(s).fill(0)), sub = index.branchSize.map(s => Array(s).fill(0));
    index.records.forEach(row => row.forEach(rec => { ++all[rec.centroid][rec.distance]; if (rec.branch !== -1) ++sub[rec.branch][rec.distance]; }));
    const accumulate = (a, sign) => { const c = selfConvolution(a); for (let i = 1; i < n && i < c.length; i++) answer[i] += sign * c[i]; return c; };
    for (let c = 0; c < n; c++) {
      const conv = accumulate(all[c], 1);
      arrays.push([`all[${c}]`, vec(all[c]), vec(conv), "+"]); current = arrays.length - 1; doneCenters.push(c);
      emit(`重心 ${c}：all[${c}] を自己畳み込みして足す`, `重心 ${c} の成分の頂点を距離ごとに数えた列 ${vec(all[c])}。2 頂点の距離の和の分布は自己畳み込みで、重心を通る対（同じ枝の対も含む）を数えます。`, 0, {active: [c]});
    }
    index.branchSize.forEach((_, k) => {
      const conv = accumulate(sub[k], -1), info = index.branchOf[k];
      arrays.push([`sub[${k}]`, vec(sub[k]), vec(conv), "−"]); current = arrays.length - 1;
      emit(`枝 ${k}（重心 ${info.centroid} から ${info.first} の側）を引く`, "同じ枝の 2 頂点は実際には重心を通らないので、その枝だけの列の自己畳み込みを引きます。", 0, {active: [info.centroid, info.first]});
    });
    answer = answer.map(x => x / 2); current = null;
    emit(`answer = ${vec(answer)}`, "順序付きの対を数えたので 2 で割ります。answer[d] は距離（辺の数）d の頂点対の数（answer[0] = 0）。", 0);
    return {steps, answers: {}, result: {answer: vec(answer)}, raw: {answer}};
  }

  // ---- 距離の範囲への問い合わせ（contour_query.hpp）--------------------------------------
  function contourQuery(input) {
    const kind = choice(input, "kind", ["sum", "add"], "種類");
    const g = readTree(input, {minN: 1}), n = g.n;
    const defs = kind === "sum" ? {add: ["int", "int"], set: ["int", "int"], get: ["int"], sum: ["int", "int", "int"]} : {range_add: ["int", "int", "int", "int"], get: ["int"]};
    const ops = readOps(input, {add: ["int", "int"], set: ["int", "int"], get: ["int"], sum: ["int", "int", "int"], range_add: ["int", "int", "int", "int"]}, 10);
    ops.forEach((op, k) => { if (!defs[op[0]]) fail(`${k + 1} 番目の操作 ${op[0]} は${kind === "sum" ? " ContourQuery" : " ContourAddPointGet"} にはありません（${Object.keys(defs).join(" / ")} を使ってください）。`); });
    const index = contourIndex(g), all = index.allSize.map(s => Array(s).fill(0)), sub = index.branchSize.map(s => Array(s).fill(0)), values = Array(n).fill(0), answers = {};
    let hotRows = [];
    const prefix = (a, r) => a.slice(0, r).reduce((x, y) => x + y, 0), rangeSum = (a, l, r) => prefix(a, r) - prefix(a, l);
    const {steps, emit} = recorder(({active = []}) => {
      const t = rootedTree(g, 0), rows = [...all.map((a, c) => [`all[${c}]`, vec(a)]), ...sub.map((a, k) => [`sub[${k}]（重心 ${index.branchOf[k].centroid}・${index.branchOf[k].first} の側）`, vec(a)])];
      return {state: kind === "sum" ? {values} : {},
        panels: [treePanel(`木（重さは使わない。下は${kind === "sum" ? "値" : "記録の数"}）`, g, t, {sub: kind === "sum" ? values.map(x => `値 ${x}`) : index.records.map(r => `記録 ${r.length}`), active}),
          table(`Fenwick 木が表す列（距離 → ${kind === "sum" ? "値の和" : "差分"}）`, ["列", "中身"], rows, {hot: hotRows}),
          table("各頂点の記録（重心, 距離, 枝）", ["v", "記録"], index.records.map((r, v) => [v, r.map(x => `(${x.centroid}, ${x.distance}, ${x.branch})`).join(" ")]), {hot: active.length === 1 ? active : [], place: "details"})]};
    });
    const rowOfAll = c => c, rowOfSub = k => all.length + k;
    emit(`${kind === "sum" ? "ContourQuery" : "ContourAddPointGet"}(g)：重心分解で記録を作る`, `重心 ${vec(index.order)} の順に、成分の各頂点へ（重心, 距離, 枝）を記録します。重心ごとの列 all と、枝ごとの列 sub を Fenwick 木で持ちます。`, -1);
    ops.forEach((op, k) => {
      const [name, v] = op;
      integer(v, 0, n - 1, `${k + 1} 番目の操作の v `);
      if (name === "add" || name === "set") {
        const x = integer(op[2], -99, 99, `${k + 1} 番目の操作の x `), delta = name === "add" ? x : x - values[v];
        values[v] += delta; hotRows = [];
        for (const a of index.records[v]) { all[a.centroid][a.distance] += delta; hotRows.push(rowOfAll(a.centroid)); if (a.branch !== -1) { sub[a.branch][a.distance] += delta; hotRows.push(rowOfSub(a.branch)); } }
        emit(`${name}(${v}, ${x})`, `${name === "set" ? `差分 ${delta} を add します。` : ""}${v} の記録ごとに、重心の列の位置「距離」へ ${delta} を足します（枝の列にも同じく）。`, k, {active: [v]});
      } else if (name === "get" && kind === "sum") {
        hotRows = []; answers[k] = values[v];
        emit(`get(${v}) = ${values[v]}`, "値は別に持っているので、そのまま返します。", k, {active: [v]});
      } else if (name === "sum") {
        const l = integer(op[2], -20, 20, `${k + 1} 番目の操作の l `), r = integer(op[3], -20, 20, `${k + 1} 番目の操作の r `);
        hotRows = [];
        let result = 0;
        const parts = [];
        if (l < r) for (const a of index.records[v]) {
          const A = all[a.centroid], lo = shiftedBound(l, a.distance, A.length), hi = shiftedBound(r, a.distance, A.length), plus = rangeSum(A, lo, hi);
          result += plus; hotRows.push(rowOfAll(a.centroid));
          let minus = 0;
          if (a.branch !== -1) { const B = sub[a.branch], lo2 = shiftedBound(l, a.distance, B.length), hi2 = shiftedBound(r, a.distance, B.length); minus = rangeSum(B, lo2, hi2); result -= minus; hotRows.push(rowOfSub(a.branch)); }
          parts.push(`重心 ${a.centroid}（距離 ${a.distance}）: +${plus}${a.branch !== -1 ? ` −${minus}` : ""}`);
        }
        answers[k] = result;
        emit(`sum(${v}, ${l}, ${r}) = ${result}`, l >= r ? "l ≥ r なので 0。" : `距離が [${l}, ${r}) の頂点の値の和。v の記録ごとに、重心からの距離 [l − d, r − d) を数え、同じ枝の分を引きます：${parts.join(" / ")}。`, k, {active: [v]});
      } else if (name === "range_add") {
        const l = integer(op[2], -20, 20, `${k + 1} 番目の操作の l `), r = integer(op[3], -20, 20, `${k + 1} 番目の操作の r `), x = integer(op[4], -99, 99, `${k + 1} 番目の操作の x `);
        hotRows = [];
        if (l < r) for (const a of index.records[v]) {
          const apply = (A, row) => { const left = shiftedBound(l, a.distance, A.length), right = shiftedBound(r, a.distance, A.length); if (left < right) { A[left] += x; if (right < A.length) A[right] -= x; hotRows.push(row); } };
          apply(all[a.centroid], rowOfAll(a.centroid));
          if (a.branch !== -1) apply(sub[a.branch], rowOfSub(a.branch));
        }
        emit(`add(${v}, ${l}, ${r}, ${x})`, l >= r ? "l ≥ r なので何もしません。" : `距離が [${l}, ${r}) の頂点すべてに ${x} を足します。重心ごとの列に差分（区間の始めに +x、終わりに −x）を書き、枝の列にも同じく書きます（あとで引く分）。`, k, {active: [v]});
      } else {
        hotRows = [];
        let result = 0;
        for (const a of index.records[v]) { result += prefix(all[a.centroid], a.distance + 1); hotRows.push(rowOfAll(a.centroid)); if (a.branch !== -1) { result -= prefix(sub[a.branch], a.distance + 1); hotRows.push(rowOfSub(a.branch)); } }
        answers[k] = result;
        emit(`get(${v}) = ${result}`, "v の記録ごとに、重心の差分列の距離までの和を足し、同じ枝の分を引きます。", k, {active: [v]});
      }
    });
    return {steps, answers, result: {records: index.records.reduce((s, r) => s + r.length, 0)}, raw: {answers, allSize: index.allSize, branchSize: index.branchSize}};
  }

  // ---- Static Top Tree（static_top_tree.hpp）と、その上の DP --------------------------------
  function staticTopTree(g, rootVertex) {
    const h = heavyLight(g, rootVertex), n = g.n, t = h.tree;
    const nodes = range(0, n).map(v => ({kind: "vertex", left: -1, right: -1, parent: -1, top: v, bottom: v, edge: -1}));
    const order = [], edgeNode = Array(g.edges.length).fill(-1), pathRoot = Array(n).fill(-1), built = [];
    const make = (kind, a, b, id, boundary) => {
      const index = nodes.length;
      nodes.push({kind, left: a, right: b, parent: -1, top: boundary, bottom: boundary, edge: id});
      nodes[a].parent = index;
      if (b !== -1) nodes[b].parent = index;
      if (kind === "compress") { nodes[index].top = nodes[a].top; nodes[index].bottom = nodes[b].bottom; }
      if (id !== -1) edgeNode[id] = index;
      order.push(index);
      return index;
    };
    const balanced = (items, l, r, path, boundary) => {
      if (r - l === 1) return items[l];
      const m = l + Math.floor((r - l) / 2), a = balanced(items, l, m, path, boundary), b = balanced(items, m, r, path, boundary);
      return make(path ? "compress" : "rake", a, b, path ? t.parentEdge[nodes[b].top] : -1, boundary);
    };
    for (const v of t.postorder) {
      const start = order.length, light = [];
      for (const e of g.adj[v]) if (t.parent[e.to] === v && e.to !== h.heavy[v]) light.push(make("edge", pathRoot[e.to], -1, e.id, v));
      if (light.length) { const p = balanced(light, 0, light.length, false, v); nodes[v].left = p; nodes[p].parent = v; }
      order.push(v);
      if (h.head[v] === v) { const chain = []; for (let u = v; u !== -1; u = h.heavy[u]) chain.push(u); pathRoot[v] = balanced(chain, 0, chain.length, true, v); }
      built.push({v, created: order.slice(start)});
    }
    const roots = t.roots.map(r => pathRoot[r]), componentRoot = range(0, n).map(v => roots[t.component[v]]);
    return {nodes, order, roots, componentRoot, edgeNode, hld: h, built};
  }
  const nodeName = (node, i) => (node.kind === "vertex" ? `v${i}` : node.kind === "rake" ? "R" : node.kind === "edge" ? `E#${node.edge}` : `C#${node.edge}`);
  // Top Tree の節点の図：子は left → right の順。shown[i] が偽の節点（作る途中）は描かない
  function topTreePanel(title, tt, {sub = [], active = [], shown = null, place} = {}) {
    const N = tt.nodes.length, visible = shown || Array(N).fill(true), ids = range(0, N).filter(i => visible[i]), local = new Map(ids.map((i, k) => [i, k])), edges = [];
    const visit = i => { for (const c of [tt.nodes[i].left, tt.nodes[i].right]) if (c !== -1 && visible[c]) { edges.push([local.get(i), local.get(c), "", ""]); visit(c); } };
    for (const i of ids) if (tt.nodes[i].parent === -1 || !visible[tt.nodes[i].parent]) visit(i);
    return {title, place, graph: {n: ids.length, tree: true, edges, labels: ids.map(i => nodeName(tt.nodes[i], i)), sub: ids.map(i => sub[i]),
      active: active.filter(i => local.has(i)).map(i => local.get(i)), classes: ids.map(i => (tt.nodes[i].kind === "vertex" ? "root" : ""))}};
  }
  // StaticTopTreeDP：evaluation_order の順に pull。値を変えたら、その節点から根まで pull し直す
  function topTreeDP(tt, g, spec, values) {
    const N = tt.nodes.length, paths = Array(N).fill(null), points = Array(N).fill(null), costs = g.edges.map(e => e[2]);
    const connector = i => {
      const node = tt.nodes[i], from = node.kind === "edge" ? node.top : tt.nodes[node.left].bottom, to = tt.nodes[node.kind === "edge" ? node.left : node.right].top;
      return {from, to, cost: costs[node.edge], id: node.edge};
    };
    const pull = i => {
      const node = tt.nodes[i];
      if (node.kind === "vertex") paths[i] = spec.addVertex(node.left === -1 ? spec.pointIdentity() : points[node.left], values[i], i);
      else if (node.kind === "rake") points[i] = spec.rake(points[node.left], points[node.right]);
      else if (node.kind === "edge") points[i] = spec.toPoint(paths[node.left], connector(i));
      else paths[i] = spec.compress(paths[node.left], paths[node.right], connector(i));
    };
    const refresh = i => { const path = []; for (; i !== -1; i = tt.nodes[i].parent) { pull(i); path.push(i); } return path; };
    const valueOf = i => (paths[i] !== null && (tt.nodes[i].kind === "vertex" || tt.nodes[i].kind === "compress") ? paths[i] : points[i]);
    return {paths, points, values, costs, connector, pull, refresh, valueOf};
  }
  const SUM_SPEC = {pointIdentity: () => 0, rake: (a, b) => a + b, addVertex: (a, x) => a + x, compress: (a, b) => a + b, toPoint: a => a};
  function topTreeInput(input, {weight = null, minW = -99} = {}) {
    const g = readTree(input, {minN: 1, maxN: 8, weight: weight ? {name: "重み", lo: minW, hi: 99} : null});
    return g;
  }

  function staticTopTreeMode(input) {
    const g = topTreeInput(input), n = g.n, r = integer(input.root, 0, n - 1, "根 root ");
    const values = perVertex(input, "values", n, -99, 99, "頂点の値");
    const ops = readOps(input, {set_vertex: ["int", "int"], component_prod: ["int"]}, 10), answers = {};
    const tt = staticTopTree(g, r), t = tt.hld.tree, dp = topTreeDP(tt, g, SUM_SPEC, values);
    const heavyEdges = range(0, n).filter(v => t.parent[v] !== -1 && tt.hld.heavy[t.parent[v]] === v).map(v => t.parentEdge[v]);
    let shown = Array(tt.nodes.length).fill(false), evaluated = Array(tt.nodes.length).fill(false);
    const {steps, emit} = recorder(({active = [], activeV = []}) => ({
      state: {values, component_prod: tt.roots.map(i => (evaluated[i] ? dp.valueOf(i) : "—"))},
      panels: [treePanel(`元の木（根 ${r}。太線は HLD の重い辺、下は頂点の値）`, g, t, {mark: heavyEdges, sub: values.map(x => `値 ${x}`), active: activeV}),
        topTreePanel("Top Tree（v = 頂点、E = 軽い辺で部分木を点に、R = rake で点を束ねる、C = compress で heavy path をつなぐ。下は SumSpec の値）", tt,
          {shown, active, sub: tt.nodes.map((_, i) => (evaluated[i] ? String(dp.valueOf(i)) : ""))})]
    }));
    emit(`StaticTopTreeDP(g, ${vec(values)})：根 ${r} で HLD`, "帰りがけ順に頂点を処理し、軽い子の heavy path を E（辺）→ R（rake）で頂点にまとめ、heavy path を C（compress）で平衡につなぎます。", -1);
    for (const {v, created} of tt.built) {
      for (const i of created) { shown[i] = true; dp.pull(i); evaluated[i] = true; }
      const made = created.filter(i => i !== v).map(i => nodeName(tt.nodes[i], i));
      emit(`頂点 ${v} を処理`, `${tt.nodes[v].left !== -1 ? "軽い子の部分木を E と R でまとめて v の左に付け、" : ""}${tt.hld.head[v] === v ? `${v} は heavy path の先頭なので path を C でつなぎます。` : `${v} は heavy path の途中なので、つなぐのは先頭に着いたときです。`}${made.length ? `作った節点：${made.join(", ")}。` : ""}pull は作った順（evaluation_order）。`, -1, {active: created, activeV: [v]});
    }
    ops.forEach((op, k) => {
      const v = integer(op[1], 0, n - 1, `${k + 1} 番目の操作の v `);
      if (op[0] === "set_vertex") {
        values[v] = integer(op[2], -99, 99, `${k + 1} 番目の操作の x `);
        const path = dp.refresh(v);
        emit(`set_vertex(${v}, ${values[v]})`, `頂点の節点 v${v} から根まで親をたどって pull し直します（${path.length} 個：${path.map(i => nodeName(tt.nodes[i], i)).join(" → ")}）。木の高さは O(log n)。`, k, {active: path, activeV: [v]});
      } else {
        const rootNode = tt.componentRoot[v];
        answers[k] = dp.valueOf(rootNode);
        emit(`component_prod(${v}) = ${answers[k]}`, `${v} の成分の根の節点 ${nodeName(tt.nodes[rootNode], rootNode)} の値（成分の頂点の値の和）を返します。`, k, {active: [rootNode], activeV: [v]});
      }
    });
    const raw = {nodes: tt.nodes.map(x => [x.kind, x.left, x.right, x.parent, x.top, x.bottom, x.edge]), order: tt.order, roots: tt.roots, answers};
    return {steps, answers, result: {nodes: tt.nodes.length, roots: vec(tt.roots)}, raw};
  }

  // dynamic_rerooting.hpp の TreeDistanceSumSpec（重み = mass の距離和）
  const DIST_SPEC = {
    pointIdentity: () => ({mass: 0, distance: 0}),
    rake: (a, b) => ({mass: a.mass + b.mass, distance: a.distance + b.distance}),
    addVertex: (a, x) => ({length: 0, mass: a.mass + x, top: a.distance, bottom: a.distance}),
    compress: (a, b, e) => ({length: a.length + e.cost + b.length, mass: a.mass + b.mass, top: a.top + b.top + b.mass * (a.length + e.cost), bottom: b.bottom + a.bottom + a.mass * (b.length + e.cost)}),
    toPoint: (p, e) => ({mass: p.mass, distance: p.top + p.mass * e.cost}),
    rootContext: () => ({top: {mass: 0, distance: 0}, bottom: {mass: 0, distance: 0}}),
    compressLeft: (c, right, e) => ({top: c.top, bottom: {mass: right.mass + c.bottom.mass, distance: right.top + right.mass * e.cost + c.bottom.distance + c.bottom.mass * (right.length + e.cost)}}),
    compressRight: (c, left, e) => ({top: {mass: left.mass + c.top.mass, distance: left.bottom + left.mass * e.cost + c.top.distance + c.top.mass * (left.length + e.cost)}, bottom: c.bottom}),
    rakeContext: (c, sibling) => ({top: DIST_SPEC.rake(DIST_SPEC.rake(c.top, c.bottom), sibling), bottom: {mass: 0, distance: 0}}),
    vertexContext: (c, value) => ({top: {mass: c.top.mass + c.bottom.mass + value, distance: c.top.distance + c.bottom.distance}, bottom: {mass: 0, distance: 0}}),
    edgeContext: (c, e) => { const p = DIST_SPEC.rake(c.top, c.bottom); return {top: {mass: p.mass, distance: p.distance + p.mass * e.cost}, bottom: {mass: 0, distance: 0}}; },
    finish: (v, c) => v.top + c.top.distance + c.bottom.distance
  };
  const pathText = p => (p === null ? "" : "length" in p ? `m${p.mass} 上${p.top} 下${p.bottom}` : `m${p.mass} d${p.distance}`);
  const contextText = c => `上(m${c.top.mass}, d${c.top.distance}) 下(m${c.bottom.mass}, d${c.bottom.distance})`;
  function dynamicRerooting(input) {
    const g = topTreeInput(input, {weight: true}), n = g.n;
    const values = perVertex(input, "values", n, 0, 99, "頂点の重さ");
    const ops = readOps(input, {query: ["int"], set_vertex: ["int", "int"], set_edge_cost: ["int", "int"]}, 10), answers = {};
    const tt = staticTopTree(g, 0), t = tt.hld.tree, dp = topTreeDP(tt, g, DIST_SPEC, values);
    for (const i of tt.order) dp.pull(i);
    const heavyEdges = range(0, n).filter(v => t.parent[v] !== -1 && tt.hld.heavy[t.parent[v]] === v).map(v => t.parentEdge[v]);
    let contexts = [];
    const {steps, emit} = recorder(({active = [], activeV = []}) => {
      const shownG = {...g, edges: g.edges.map((e, id) => [e[0], e[1], dp.costs[id]])};
      return {state: {values, costs: dp.costs},
        panels: [treePanel("木（根 0。太線は HLD の重い辺、下は重さ）", shownG, t, {mark: heavyEdges, sub: values.map(x => `重さ ${x}`), active: activeV}),
          topTreePanel("Top Tree（下は Path なら m=重さ・上端/下端からの距離和、Point なら m=重さ・d=距離和）", tt, {active, sub: tt.nodes.map((_, i) => pathText(dp.valueOf(i)))}),
          table("文脈（根の節点から v へ下りながら、v の外側をまとめる）", ["節点", "種類", "文脈"], contexts, {hot: contexts.length ? [contexts.length - 1] : []})]};
    });
    emit(`DynamicTreeDistanceSum(g, ${vec(values)})`, "StaticTopTreeDP と同じ形を根 0 で作ります。query(v) は v から上の節点を根から順に見て、v の外側の寄与（文脈）を積み上げます。", -1);
    ops.forEach((op, k) => {
      contexts = [];
      if (op[0] === "query") {
        const v = integer(op[1], 0, n - 1, `${k + 1} 番目の操作の v `), chain = [];
        for (let p = v; p !== -1; p = tt.nodes[p].parent) chain.push(p);
        let c = DIST_SPEC.rootContext();
        for (let j = chain.length - 1; j > 0; j--) {
          const p = chain[j], child = chain[j - 1], node = tt.nodes[p];
          if (node.kind === "compress") c = child === node.left ? DIST_SPEC.compressLeft(c, dp.paths[node.right], dp.connector(p)) : DIST_SPEC.compressRight(c, dp.paths[node.left], dp.connector(p));
          else if (node.kind === "rake") c = DIST_SPEC.rakeContext(c, dp.points[child === node.left ? node.right : node.left]);
          else if (node.kind === "vertex") c = DIST_SPEC.vertexContext(c, values[p]);
          else c = DIST_SPEC.edgeContext(c, dp.connector(p));
          contexts.push([nodeName(node, p), node.kind, contextText(c)]);
          emit(`query(${v})：${nodeName(node, p)} を通る`, node.kind === "compress" ? `heavy path の${child === node.left ? "下側（右）" : "上側（左）"}の Path を、${child === node.left ? "下" : "上"}の文脈に足します。` : node.kind === "rake" ? "兄弟の Point（同じ頂点にぶら下がる別の部分木）を文脈に足します。" : node.kind === "vertex" ? `頂点 ${p} 自身の重さと、上下の文脈をひとまとめにします。` : `辺 #${node.edge}（重み ${dp.connector(p).cost}）を越えるので、文脈の重さ × 重みを距離に足します。`, k, {active: [p, child], activeV: [v]});
        }
        answers[k] = DIST_SPEC.finish(dp.paths[v], c);
        emit(`query(${v}) = ${answers[k]}`, `v の節点の Path の上端からの距離和 ${dp.paths[v].top} と、文脈の距離和を足します。Σ 重さ[u] × dist(${v}, u) です。`, k, {active: [v], activeV: [v]});
      } else if (op[0] === "set_vertex") {
        const v = integer(op[1], 0, n - 1, `${k + 1} 番目の操作の v `);
        values[v] = integer(op[2], 0, 99, `${k + 1} 番目の操作の重さ `);
        const path = dp.refresh(v);
        emit(`set_vertex(${v}, ${values[v]})`, `v${v} から根まで pull し直します（${path.map(i => nodeName(tt.nodes[i], i)).join(" → ")}）。`, k, {active: path, activeV: [v]});
      } else {
        const id = integer(op[1], 0, g.edges.length - 1, `${k + 1} 番目の操作の辺番号 `);
        dp.costs[id] = integer(op[2], -99, 99, `${k + 1} 番目の操作の重み `);
        const path = dp.refresh(tt.edgeNode[id]);
        emit(`set_edge_cost(${id}, ${dp.costs[id]})`, `辺 #${id} を受け持つ節点 ${nodeName(tt.nodes[tt.edgeNode[id]], tt.edgeNode[id])} から根まで pull し直します。`, k, {active: path});
      }
    });
    return {steps, answers, result: {nodes: tt.nodes.length}, raw: {answers}};
  }

  // dynamic_tree_diameter.hpp の TreeDiameterSpec
  const far = (a, b) => (a.distance !== b.distance ? (a.distance > b.distance ? a : b) : a.vertex < b.vertex ? a : b);
  const pairOf = (d, a, b) => (a > b ? {length: d, first: b, second: a} : {length: d, first: a, second: b});
  const best = (a, b) => (a.length !== b.length ? (a.length > b.length ? a : b) : a.first < b.first || (a.first === b.first && a.second < b.second) ? a : b);
  const DIAMETER_SPEC = {
    pointIdentity: () => ({height: null, diameter: null}),
    rake: (a, b) => (!a.height ? b : !b.height ? a : {height: far(a.height, b.height), diameter: best(best(a.diameter, b.diameter), pairOf(a.height.distance + b.height.distance, a.height.vertex, b.height.vertex))}),
    addVertex: (p, x, v) => {
      let f = {distance: 0, vertex: v}, d = {length: 0, first: v, second: v};
      if (p.height) { f = far(f, p.height); d = best(best(d, p.diameter), pairOf(p.height.distance, v, p.height.vertex)); }
      return {length: 0, top: f, bottom: f, diameter: d};
    },
    toPoint: (p, e) => ({height: {distance: p.top.distance + e.cost, vertex: p.top.vertex}, diameter: p.diameter}),
    compress: (a, b, e) => ({length: a.length + e.cost + b.length, top: far(a.top, {distance: a.length + e.cost + b.top.distance, vertex: b.top.vertex}),
      bottom: far(b.bottom, {distance: b.length + e.cost + a.bottom.distance, vertex: a.bottom.vertex}),
      diameter: best(best(a.diameter, b.diameter), pairOf(a.bottom.distance + e.cost + b.top.distance, a.bottom.vertex, b.top.vertex))})
  };
  const diameterText = d => `${d.length} (${d.first}, ${d.second})`;
  function dynamicTreeDiameter(input) {
    const g = readTree(input, {minN: 1, maxN: 8, weight: {name: "重み", lo: -99, hi: 99}}), n = g.n;
    g.edges.forEach((e, i) => { if (e[2] < 0) fail(`辺の ${i + 1} 行目の重みが負です（DynamicTreeDiameter は invalid_argument「negative dynamic diameter edge」を投げます）。`); });
    const ops = readOps(input, {set_edge: ["int", "int"], diameter: [], component_diameter: ["int"]}, 10), answers = {};
    const tt = staticTopTree(g, 0), t = tt.hld.tree, dp = topTreeDP(tt, g, DIAMETER_SPEC, Array(n).fill(0));
    for (const i of tt.order) dp.pull(i);
    let mark = [];
    const label = i => {
      const x = dp.valueOf(i);
      if (!x) return "";
      if ("top" in x) return `直径 ${diameterText(x.diameter)}`;
      return x.height ? `高さ ${x.height.distance}@${x.height.vertex}` : "";
    };
    const {steps, emit} = recorder(({active = [], activeV = []}) => {
      const shownG = {...g, edges: g.edges.map((e, id) => [e[0], e[1], dp.costs[id]])};
      return {state: {costs: dp.costs},
        panels: [treePanel("木（根 0。太枠は直径の両端）", shownG, t, {active: activeV, classes: range(0, n).map(v => (mark.includes(v) ? "root" : ""))}),
          topTreePanel("Top Tree（Path は節点の中の直径、Point は上端から一番遠い頂点までの距離@頂点）", tt, {active, sub: tt.nodes.map((_, i) => label(i))})]};
    });
    emit("DynamicTreeDiameter(g)", "StaticTopTreeDP（根 0）で各節点に直径と、上端・下端から一番遠い頂点を持ちます。距離が同じなら番号の小さい頂点、直径の長さが同じなら (first, second) の小さい組を選びます。", -1);
    ops.forEach((op, k) => {
      if (op[0] === "set_edge") {
        const id = integer(op[1], 0, g.edges.length - 1, `${k + 1} 番目の操作の辺番号 `), cost = integer(op[2], -99, 99, `${k + 1} 番目の操作の重み `);
        if (cost < 0) { answers[k] = "例外 invalid_argument"; emit(`set_edge(${id}, ${cost})：負の重み`, "C++ は invalid_argument「negative dynamic diameter edge」を投げます。値は変わりません。", k); return; }
        dp.costs[id] = cost;
        const path = dp.refresh(tt.edgeNode[id]);
        mark = [];
        emit(`set_edge(${id}, ${cost})`, `辺 #${id} の節点 ${nodeName(tt.nodes[tt.edgeNode[id]], tt.edgeNode[id])} から根まで pull し直します。`, k, {active: path});
      } else if (op[0] === "diameter") {
        let answer = null;
        for (const r of tt.roots) { const d = dp.paths[tt.componentRoot[tt.nodes[r].top]].diameter; answer = answer ? best(answer, d) : d; }
        answers[k] = diameterText(answer); mark = [answer.first, answer.second];
        emit(`diameter() = ${answers[k]}`, "成分ごとの根の直径のうち最良のもの（長さ、そのあと端点の組の小さい方）です。", k, {active: tt.roots, activeV: mark});
      } else {
        const v = integer(op[1], 0, n - 1, `${k + 1} 番目の操作の v `), d = dp.paths[tt.componentRoot[v]].diameter;
        answers[k] = diameterText(d); mark = [d.first, d.second];
        emit(`component_diameter(${v}) = ${answers[k]}`, `${v} の成分の根の節点の直径です。`, k, {active: [tt.componentRoot[v]], activeV: [v, ...mark]});
      }
    });
    return {steps, answers, result: {nodes: tt.nodes.length}, raw: {answers}};
  }

  // ---- HL 分解（heavy_light_decomposition.hpp）-------------------------------------------
  // pos は重い子を先にたどる順。部分木は pos の 1 区間、パスは O(log n) 個の区間（PathSegment）になる
  function heavyLightDecompositionMode(input) {
    const g = readTree(input, {minN: 1}), n = g.n, r = integer(input.root, 0, n - 1, "根 root ");
    const ops = readOps(input, {path: ["int", "int"], path_edges: ["int", "int"], lca: ["int", "int"], subtree: ["int"]}, 10);
    const answers = {}, cpp = {}, h = heavyLight(g, r), t = h.tree;
    const heavyEdges = range(0, n).filter(v => t.parent[v] !== -1 && h.heavy[t.parent[v]] === v).map(v => t.parentEdge[v]);
    let stage = 0, built = 0, pending = [], marked = null;
    const segText = s => `${interval([s.l, s.r])}${s.reversed ? "（逆順）" : ""}`;
    const covered = segs => new Set(segs.flatMap(s => range(s.l, s.r)));
    const {steps, emit} = recorder(({active = []}) => {
      const placed = new Set(h.at.slice(0, built));
      const sub = range(0, n).map(v => (stage < 2 ? `size ${t.size[v]}` : placed.has(v) ? `pos ${h.pos[v]}` : ""));
      const states = h.at.map((_, i) => (i >= built ? "later" : marked ? (marked.has(i) ? "mark" : "outside") : ""));
      return {state: {subtree_size: t.size, heavy: stage >= 1 ? h.heavy : "—", head: range(0, n).map(v => (placed.has(v) ? h.head[v] : "—")),
        pos: range(0, n).map(v => (placed.has(v) ? h.pos[v] : "—")), stack: stage === 2 && built < n ? pending : "—"},
        panels: [treePanel(`根 ${r} の木（太線は重い辺、太枠は heavy path の先頭。頂点の下は${stage < 2 ? "部分木の大きさ" : " pos"}）`, g, t, {mark: stage >= 1 ? heavyEdges : [], sub, active,
          classes: range(0, n).map(v => (placed.has(v) && h.head[v] === v ? "root" : ""))}),
          strip("vertex_at（pos の順。heavy path は連続した区間。印は答えの区間）", h.at.slice(), {states, labels: h.at.map((_, i) => i)})]};
    });
    emit(`RootedTree(g, ${r})`, `根 ${r} から DFS して、各頂点の部分木の大きさを求めます${t.roots.length > 1 ? `（森なので、残りの成分は頂点 ${t.roots.slice(1).join(", ")} を根にします）` : ""}。`, -1);
    stage = 1;
    emit("heavy[v]：部分木が最も大きい子", "各頂点の子のうち、部分木が真に大きい最初の子（隣接リストの順）を重い子にします。太線が重い辺で、重い辺だけをたどる道が heavy path です。根から葉までのパスが通る軽い辺は O(log n) 本です。", -1);
    stage = 2;
    const order = [];
    heavyLight(g, r, (v, stack) => order.push({v, stack}));
    for (const {v, stack} of order) {
      built++; pending = stack;
      emit(`pos[${v}] = ${h.pos[v]}`, `スタックから ${v} を取り出して次の位置に置きます（head[${v}] = ${h.head[v]}${h.head[v] === v ? "：新しい heavy path の先頭" : ""}）。軽い子を先に積み、重い子を最後に積むので、次は重い子が続きます。`, -1, {active: [v]});
    }
    ops.forEach(([name, a, b], k) => {
      integer(a, 0, n - 1, `${k + 1} 番目の操作の頂点 `);
      if (b !== undefined) integer(b, 0, n - 1, `${k + 1} 番目の操作の頂点 `);
      marked = null;
      if (name === "subtree") {
        const l = h.pos[a], rr = l + t.size[a];
        marked = new Set(range(l, rr)); answers[k] = interval([l, rr]); cpp[k] = `${l},${rr}`;
        emit(`subtree_interval(${a}) = ${answers[k]}`, `${a} の部分木は pos の連続区間 [pos[${a}], pos[${a}] + size[${a}]) = ${answers[k]} です（頂点 ${set(h.at.slice(l, rr).sort((x, y) => x - y))}）。`, k, {active: [a]});
        return;
      }
      const call = name === "lca" ? `lca(${a}, ${b})` : `path_segments(${a}, ${b}${name === "path_edges" ? ", true" : ""})`;
      if (t.component[a] !== t.component[b]) {
        if (name === "lca") { answers[k] = -1; cpp[k] = "-1"; emit(`${call} = −1`, `${a} と ${b} は別の成分なので −1 を返します。`, k, {active: [a, b]}); }
        else { answers[k] = "例外 assert（別の成分）"; cpp[k] = "ERR"; emit(`${call}：別の成分`, "u と v が別の成分です。C++ は assert(tree.same_component(u, v)) で止まります（NDEBUG では未定義の動作）。", k, {active: [a, b]}); }
        return;
      }
      let u = a, v = b;
      const left = [], right = [];
      while (h.head[u] !== h.head[v]) {
        if (name === "lca") {
          if (t.depth[h.head[u]] < t.depth[h.head[v]]) [u, v] = [v, u];
          const from = u; u = t.parent[h.head[u]];
          emit(`${from} → ${u}`, `head が違います。head が深い側の ${from} を、heavy path の先頭 ${h.head[from]} の親 ${u} へ上げます。`, k, {active: [u, v]});
        } else if (t.depth[h.head[u]] >= t.depth[h.head[v]]) {
          const seg = {l: h.pos[h.head[u]], r: h.pos[u] + 1, reversed: true}, from = u;
          left.push(seg); u = t.parent[h.head[u]]; marked = covered([...left, ...right]);
          emit(`u 側の区間 ${segText(seg)}`, `head が深い u 側（${from}）の heavy path の区間 [pos[${h.head[from]}], pos[${from}] + 1) を取り、u を ${u === -1 ? "−1" : u} へ上げます。u から v へ進む向きでは pos が減る向きなので逆順です。`, k, {active: [u, v].filter(x => x >= 0)});
        } else {
          const seg = {l: h.pos[h.head[v]], r: h.pos[v] + 1, reversed: false}, from = v;
          right.push(seg); v = t.parent[h.head[v]]; marked = covered([...left, ...right]);
          emit(`v 側の区間 ${segText(seg)}`, `head が深い v 側（${from}）の heavy path の区間 [pos[${h.head[from]}], pos[${from}] + 1) を取り、v を ${v} へ上げます。v 側の区間は最後に逆の順で並べます。`, k, {active: [u, v]});
        }
      }
      if (name === "lca") {
        const w = t.depth[u] < t.depth[v] ? u : v;
        answers[k] = w; cpp[k] = String(w);
        emit(`${call} = ${w}`, `同じ heavy path に入ったので、浅い方の ${w} が LCA です。`, k, {active: [w]});
        return;
      }
      const l = Math.min(h.pos[u], h.pos[v]) + (name === "path_edges" ? 1 : 0), rr = Math.max(h.pos[u], h.pos[v]) + 1;
      if (l < rr) left.push({l, r: rr, reversed: h.pos[u] > h.pos[v]});
      const segs = [...left, ...right.slice().reverse()];
      marked = covered(segs);
      const walk = segs.flatMap(s => (s.reversed ? range(s.l, s.r).reverse() : range(s.l, s.r)).map(i => h.at[i]));
      answers[k] = segs.map(segText).join(" ") || "なし";
      cpp[k] = segs.map(s => `${s.l},${s.r},${s.reversed ? 1 : 0}`).join(" ");
      const lcaNote = name === "path_edges" ? `辺の値は子の位置に置くので、LCA ${h.pos[u] < h.pos[v] ? u : v} の位置は除きます。` : "";
      emit(`${call} = ${answers[k]}`, `同じ heavy path に入ったので、${u} と ${v} の間の区間を足し、v 側の区間を逆の順で後ろにつなげます。${lcaNote}区間を順にたどると ${walk.length ? walk.join(" → ") : "（空）"} です${name === "path_edges" ? "（頂点は、その頂点と親を結ぶ辺を表します）" : ""}。`, k, {active: [a, b]});
    });
    return {steps, answers, result: {pos: vec(h.pos), head: vec(h.head), heavy: vec(h.heavy)}, raw: {pos: h.pos, head: h.head, heavy: h.heavy, answers: cpp}};
  }

  // ---- 重心分解（centroid_decomposition.hpp）---------------------------------------------
  // タスク (start, 親の重心) をスタックから取り出し、成分を BFS で集めて重心を選び、取り除いて分ける
  function centroidDecompositionMode(input) {
    const g = readTree(input, {minN: 1}), n = g.n, t = rootedTree(g, 0), events = [];
    const cd = centroidDecomposition(g, (center, order, previous, info) => events.push({center, order, previous, ...info}));
    const decided = new Set(), removed = new Set(), tasks = t.roots.map(x => [x, -1]);
    let current = null, phase = "";
    const {steps, emit} = recorder(() => {
      const inComponent = new Map((current ? current.order : []).map((v, i) => [v, i]));
      const sub = range(0, n).map(v => (decided.has(v) ? `level ${cd.level[v]}` : inComponent.has(v)
        ? (phase === "collect" ? `size ${current.size[inComponent.get(v)]}` : `残り ${current.largest[inComponent.get(v)]}`) : ""));
      const cut = range(0, g.edges.length).filter(id => removed.has(g.edges[id][0]) || removed.has(g.edges[id][1]));
      const g2 = {n, weighted: false, edges: range(0, n).filter(v => decided.has(v) && cd.parent[v] !== -1).map(v => [cd.parent[v], v, 1])};
      g2.adj = adjacency(g2);
      const firstRoot = cd.roots.find(x => decided.has(x));
      const t2 = rootedTree(g2, firstRoot === undefined ? 0 : firstRoot);
      return {state: {parent: range(0, n).map(v => (decided.has(v) ? cd.parent[v] : "—")), level: range(0, n).map(v => (decided.has(v) ? cd.level[v] : "—")),
        component_size: range(0, n).map(v => (decided.has(v) ? cd.componentSize[v] : "—")), roots: cd.roots.filter(x => decided.has(x)), tasks: tasks.map(([s, p]) => `(${s}, ${p})`)},
        panels: [treePanel("元の木（点線は取り除いた重心につながる辺、太枠は重心。頂点の下は成分内の値と、重心の level）", g, t, {dashed: cut, sub, edgeLabel: () => "",
          active: current ? (phase === "collect" ? current.order : [current.center]) : [], classes: range(0, n).map(v => (decided.has(v) ? "root" : ""))}),
          treePanel("重心分解木（parent が親。まだ重心になっていない頂点は「未定」）", g2, t2, {edgeLabel: () => "", sub: range(0, n).map(v => (decided.has(v) ? `level ${cd.level[v]}` : "未定")),
            active: current && phase === "center" ? [current.center] : []}),
          strip("tasks（(start, 親の重心) のスタック。右端から取り出す）", tasks.map(([s, p]) => `(${s}, ${p})`))]};
    });
    emit("CentroidDecomposition(g)", `成分ごとの根 ${list(t.roots)} について、タスク (根, −1) を積みます。`);
    for (const ev of events) {
      const [start, previous] = tasks.pop(), total = ev.order.length;
      if (start !== ev.order[0] || previous !== ev.previous) fail("重心分解のタスクの順が C++ と合いません。");
      current = ev; phase = "collect";
      emit(`成分を集める（start ${start}${previous === -1 ? "" : `、親の重心 ${previous}`}）`, `タスク (${start}, ${previous}) を取り出し、取り除いていない頂点だけを BFS でたどって成分 ${set(ev.order.slice().sort((x, y) => x - y))}（${total} 頂点）を集めます。start を根にした部分木の大きさ size を、BFS の逆順に足して求めます。`);
      decided.add(ev.center); removed.add(ev.center); phase = "center";
      const pushed = g.adj[ev.center].filter(e => !removed.has(e.to)).map(e => [e.to, ev.center]);
      tasks.push(...pushed);
      emit(`重心 ${ev.center}（level ${cd.level[ev.center]}）`, `各頂点 v を取り除いたときに残る最大の部分 max(total − size[v], 子の size) を求め、BFS の順で最初に ⌊${total} / 2⌋ = ${Math.floor(total / 2)} 以下になった ${ev.center} を重心にします。parent = ${ev.previous}、level = ${cd.level[ev.center]}、component_size = ${total}。${pushed.length ? `${ev.center} を取り除いてできる成分ごとに、タスク ${pushed.map(([s, p]) => `(${s}, ${p})`).join("・")} を積みます。` : "隣はすべて取り除き済みなので、新しいタスクはありません。"}`);
    }
    current = null;
    const depth = Math.max(...cd.level) + 1;
    emit(`完成（重心分解木の段数 ${depth}）`, `どの頂点もちょうど 1 回重心になります。成分の大きさが毎回半分以下になるので、段数は ⌊log₂ n⌋ + 1 以下です（n = ${n} なら ${Math.floor(Math.log2(n)) + 1} 以下）。v の祖先の重心を parent でたどると O(log n) 個です。`);
    return {steps, answers: {}, result: {parent: vec(cd.parent), level: vec(cd.level), component_size: vec(cd.componentSize), roots: vec(cd.roots)},
      raw: {parent: cd.parent, level: cd.level, component_size: cd.componentSize, roots: cd.roots}};
  }

  const MODELS = {heavy_light_decomposition: heavyLightDecompositionMode, centroid_decomposition: centroidDecompositionMode, virtual_tree: virtualTree, dsu_on_tree: dsuOnTree, tree_hash: treeHash, tree_center: treeCenter, prufer_code: pruferCode,
    rerooted_subtree: rerootedSubtree, tree_isomorphism: treeIsomorphism, tree_distance_distribution: treeDistanceDistribution, contour_query: contourQuery,
    static_top_tree: staticTopTreeMode, dynamic_rerooting: dynamicRerooting, dynamic_tree_diameter: dynamicTreeDiameter};
  function run(id, input) {
    if (!Object.prototype.hasOwnProperty.call(MODELS, id)) fail(`図解 ${id} はありません。`);
    return MODELS[id](input || {});
  }
  const helpers = {clone, fail, range, integer, list, set, vec, rowsOf, numbers, perVertex, choice, readOps, adjacency, readTree, rootedTree, recorder, strip, table, treePanel};
  const api = {run, ids: Object.keys(MODELS), helpers, rootedTree, heavyLight, staticTopTree, treeDiameter, contourIndex, centroidDecomposition};
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.TreeVariants = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
