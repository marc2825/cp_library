// グラフの連結性・分解（graph_connectivity）のうち、旧ページから移した図解の教材用モデル。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ graph_connectivity/*.hpp の C++ と同じ手順・返り値で動かす
// （隣接リストの順、スタック・キュー・std::set の取り出し順、同じ値のときの選び方、多重辺・自己ループの扱いまで C++ に合わせる）。
//
//   GraphConnectivityVariants.run(id, input) → {steps, answers, result}
//   step = {title, detail, op（-1 は構築・初期状態）, state（C++ のメンバー名 → 値。変化の欄に出す）, panels（図の部品）}
//   panel = {title, place?: "figure" | "details", hot?, fresh?} と、次のどれか 1 つ
//     graph: {n, directed, edges: [[u, v, 文字, class]], labels?, sub?, top?, classes?, active?, activeEdges?}
//     tree: {n, edges: [[親, 子]], labels?, sub?, classes?}（active は panel.active）  table: {columns, rows}  strip: {strip: [...], labels?, states?}
// 入力は app.js の欄と同じ形（n、directed: "directed" | "undirected"、edges: [[u, v, 重み?]]、ops: [[名前, 引数...]] など）。誤った入力は例外にする。
(function (root) {
  "use strict";
  const clone = value => JSON.parse(JSON.stringify(value));
  const fail = message => { throw new Error(message); };
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  function integer(x, lo, hi, name) {
    if (!Number.isInteger(x) || x < lo || x > hi) fail(lo > hi ? `${name}を指定できません（範囲が空です）。` : `${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  const list = xs => (xs.length ? xs.join(", ") : "なし");
  const set = xs => `{${xs.join(", ")}}`;

  // ---- 入力とグラフ ----------------------------------------------------------------------
  // graph_connectivity/graph.hpp（graph_basic と共通）と同じ隣接リスト：辺は追加順、無向辺は両端に同じ id で入る（自己ループは 2 回入る）
  function readGraph(input, {maxN = 8, minN = 0, maxM = 12, kind = null, noLoops = false, simple = false} = {}) {
    const n = integer(input.n, minN, maxN, "頂点数 n ");
    let directed;
    if (kind) directed = kind === "directed";
    else if (input.directed === "directed" || input.directed === "undirected") directed = input.directed === "directed";
    else fail("向きは「有向グラフ」か「無向グラフ」を選んでください。");
    const rows = input.edges || [];
    if (!Array.isArray(rows) || rows.length > maxM) fail(`辺は 0〜${maxM} 本にしてください。`);
    if (rows.length && !n) fail("頂点がないので辺は置けません。");
    const seen = new Set();
    const edges = rows.map((row, i) => {
      if (!Array.isArray(row) || (row.length !== 2 && row.length !== 3) || row.some(x => !Number.isInteger(x))) fail(`辺の ${i + 1} 行目は「u v」の整数にしてください。`);
      const [u, v, w = 1] = row;
      if (u < 0 || u >= n || v < 0 || v >= n) fail(`辺の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      if ((noLoops || simple) && u === v) fail(`辺の ${i + 1} 行目：自己ループ ${u}−${v} は置けません（C++ は invalid_argument を投げます）。`);
      const key = directed ? `${u},${v}` : `${Math.min(u, v)},${Math.max(u, v)}`;
      if (simple && seen.has(key)) fail(`辺の ${i + 1} 行目：${u}−${v} は多重辺です。単純グラフにしてください（C++ は invalid_argument を投げます）。`);
      seen.add(key);
      return [u, v, w];
    });
    return {n, directed, edges};
  }
  function adjacency({n, directed, edges}) {
    const adj = range(0, n).map(() => []);
    edges.forEach(([u, v, w], id) => { adj[u].push({from: u, to: v, w, id}); if (!directed) adj[v].push({from: v, to: u, w, id}); });
    return adj;
  }
  function readOps(input, defs, max) {
    const ops = input.ops || [];
    if (!Array.isArray(ops) || ops.length > max) fail(`操作は 0〜${max} 個にしてください。`);
    return ops.map((op, k) => {
      if (!Array.isArray(op) || !Object.prototype.hasOwnProperty.call(defs, op[0])) fail(`${k + 1} 番目の操作の名前が分かりません。`);
      const args = op.slice(1);
      if (args.length !== defs[op[0]] || args.some(x => !Number.isInteger(x))) fail(`${k + 1} 番目の操作 ${op[0]} の引数は ${defs[op[0]]} 個の整数です。`);
      return op;
    });
  }

  // ---- 図の部品 -------------------------------------------------------------------------
  function graphPanel(title, g, {label = (e, id) => `#${id}`, mark = [], dashed = [], hidden = [], sub, top, classes, labels, active = [], activeEdges = [], extra = []} = {}) {
    const m = new Set(mark), d = new Set(dashed), x = new Set(hidden);
    return {title, graph: {n: g.n, directed: g.directed, labels,
      edges: [...g.edges.map((e, id) => [e[0], e[1], label(e, id), x.has(id) ? "hidden" : [m.has(id) ? "mark" : "", d.has(id) ? "dashed" : ""].filter(Boolean).join(" ")]), ...extra],
      sub, top, classes, active: active.filter(v => v >= 0), activeEdges: activeEdges.filter(e => e >= 0)}};
  }
  // 無向の森を、各成分の番号の小さい節点を根にした BFS で親 → 子の向きにそろえる（木の図は入次数 0 の節点を根に描く）
  function rooted(count, pairs) {
    const adj = range(0, count).map(() => []), seen = Array(count).fill(false), out = [];
    for (const [u, v] of pairs) { adj[u].push(v); adj[v].push(u); }
    for (let r = 0; r < count; r++) {
      if (seen[r]) continue;
      seen[r] = true;
      for (const queue = [r]; queue.length;) { const v = queue.shift(); for (const u of adj[v]) if (!seen[u]) { seen[u] = true; out.push([v, u]); queue.push(u); } }
    }
    return out;
  }
  // 手順の記録。snapshot(extra) → {state, panels} を毎回複製して残す
  function recorder(snapshot) {
    const steps = [];
    return {steps, emit(title, detail, op = 0, extra = {}) {
      const {state, panels} = snapshot(extra);
      steps.push({title, detail, op, state: clone(state), panels: clone(panels)});
    }};
  }

  // ---- 共通の計算（C++ の部品と同じ手順）-------------------------------------------------
  // graph_connectivity/low_link.hpp（非再帰 DFS。親の辺は辺番号で除く）
  function lowLink(n, adj, m) {
    const ord = Array(n).fill(-1), low = Array(n).fill(0), parent = Array(n).fill(-1), parentEdge = Array(n).fill(-1), children = Array(n).fill(0);
    const cut = Array(n).fill(false), bridge = Array(m).fill(false);
    let timer = 0;
    for (let r = 0; r < n; r++) {
      if (ord[r] !== -1) continue;
      ord[r] = low[r] = timer++;
      const stack = [[r, 0]];
      while (stack.length) {
        const top = stack[stack.length - 1], v = top[0];
        if (top[1] < adj[v].length) {
          const e = adj[v][top[1]++];
          if (e.id === parentEdge[v]) continue;
          if (ord[e.to] === -1) { ++children[v]; parent[e.to] = v; parentEdge[e.to] = e.id; ord[e.to] = low[e.to] = timer++; stack.push([e.to, 0]); }
          else low[v] = Math.min(low[v], ord[e.to]);
        } else {
          stack.pop();
          const p = parent[v];
          if (p === -1) { cut[v] = children[v] > 1; continue; }
          low[p] = Math.min(low[p], low[v]);
          if (parent[p] !== -1 && ord[p] <= low[v]) cut[p] = true;
          if (ord[p] < low[v]) bridge[parentEdge[v]] = true;
        }
      }
    }
    return {ord, low, parent, parentEdge, articulation: range(0, n).filter(v => cut[v]), bridges: range(0, m).filter(e => bridge[e])};
  }
  // graph_connectivity/scc.hpp（非再帰の Kosaraju。成分番号は縮約 DAG のトポロジカル順）
  function kosaraju(n, arcs) {
    const adj = range(0, n).map(() => []), reverse = range(0, n).map(() => []);
    for (const [u, v] of arcs) { adj[u].push(v); reverse[v].push(u); }
    const visited = Array(n).fill(false), finish = [];
    for (let r = 0; r < n; r++) {
      if (visited[r]) continue;
      const stack = [[r, 0]]; visited[r] = true;
      while (stack.length) {
        const top = stack[stack.length - 1], v = top[0];
        if (top[1] === adj[v].length) { finish.push(v); stack.pop(); continue; }
        const to = adj[v][top[1]++];
        if (visited[to]) continue;
        visited[to] = true; stack.push([to, 0]);
      }
    }
    const component = Array(n).fill(-1);
    let count = 0;
    for (const s of finish.slice().reverse()) {
      if (component[s] !== -1) continue;
      const stack = [s]; component[s] = count;
      while (stack.length) { const v = stack.pop(); for (const to of reverse[v]) if (component[to] === -1) { component[to] = count; stack.push(to); } }
      ++count;
    }
    const groups = range(0, count).map(() => []);
    for (let v = 0; v < n; v++) groups[component[v]].push(v);
    return {component, groups, finish};
  }
  // union_find/disjoint_set_union.hpp（大きさで併合・経路圧縮。groups は最小の頂点の順、成分の中は頂点の順）
  function dsu(n) {
    const par = Array(n).fill(-1), siz = Array(n).fill(1);
    const leader = v => { let r = v; while (par[r] !== -1) r = par[r]; while (par[v] !== -1) { const p = par[v]; par[v] = r; v = p; } return r; };
    return {par, leader, merge(u, v) { u = leader(u); v = leader(v); if (u === v) return false; if (siz[u] < siz[v]) [u, v] = [v, u]; par[v] = u; siz[u] += siz[v]; return true; },
      groups() { const index = Array(n).fill(-1), out = []; for (let v = 0; v < n; v++) { const r = leader(v); if (index[r] === -1) { index[r] = out.length; out.push([]); } out[index[r]].push(v); } return out; }};
  }
  const lowTable = (n, low) => ({title: "low_link の結果（ord は DFS で見つけた順、low は戻り辺を 1 本使って届く最小の ord）", columns: ["頂点", "ord", "low", "parent", "parent_edge"],
    rows: range(0, n).map(v => [v, low.ord[v], low.low[v], low.parent[v], low.parentEdge[v]])});

  // ---- Block-Cut Tree（block_cut_forest）----------------------------------------------------
  function blockCutTree(input) {
    const g = readGraph(input, {kind: "undirected"}), n = g.n, m = g.edges.length, adj = adjacency(g);
    const low = lowLink(n, adj, m), blocks = [], owner = Array(m).fill(-1), edgeStack = [], seen = Array(n).fill(-1);
    let active = -1, activeEdge = -1, dfs = [], forest = null;
    const {steps, emit} = recorder(() => {
      const panels = [graphPanel("グラフ（下は ord / low。太線はブロックに入った辺、点線は edge_stack に積んだ辺）", g, {
        label: (e, id) => (owner[id] >= 0 ? `#${id} B${owner[id]}` : `#${id}`), mark: range(0, m).filter(id => owner[id] >= 0), dashed: edgeStack,
        sub: range(0, n).map(v => `${low.ord[v]} / ${low.low[v]}`), classes: range(0, n).map(v => (low.articulation.includes(v) ? "root" : "")), active: [active], activeEdges: [activeEdge]})];
      if (forest) panels.push({title: "Block-Cut 森（丸は元の頂点、B はブロック。各ブロックと、それに属する頂点を結ぶ）", tree: forest});
      else {
        panels.push({title: "DFS のスタック（左が底）", strip: dfs.map(String), empty: "空です。"});
        panels.push({title: "edge_stack（右が上。辺番号）", strip: edgeStack.map(id => `#${id}`), fresh: true, empty: "空です。"});
      }
      panels.push({title: "ブロック（biconnected_components の戻り値。頂点は見つけた順）", columns: ["ブロック", "頂点", "辺"],
        rows: blocks.map((b, i) => [`B${i}`, b.join(" "), range(0, m).filter(id => owner[id] === i).map(id => `#${id}`).join(" ") || "—"])});
      return {state: {blocks: blocks.map(b => b.slice()), edge_stack: edgeStack.slice()}, panels};
    });
    emit("low_link で ord・low・parent_edge を求める", `関節点は ${list(low.articulation)}（太枠）。この結果を使い、もう一度 DFS して辺を edge_stack に積み、ブロックごとに取り出します。`);
    for (let r = 0; r < n; r++) {
      if (low.parent[r] !== -1) continue;
      let hasEdge = false;
      const stack = [[r, 0]];
      dfs = [r]; active = r; activeEdge = -1;
      emit(`根 ${r} から 2 回目の DFS`, "low_link の DFS 木（parent・parent_edge）をそのままたどります。", 0);
      while (stack.length) {
        const top = stack[stack.length - 1], v = top[0];
        if (top[1] < adj[v].length) {
          const e = adj[v][top[1]++];
          active = v; activeEdge = e.id;
          if (e.to === v) { emit(`辺 #${e.id} は自己ループ：無視`, "自己ループは頂点の連結性に関係しないので、どのブロックにも入れません。"); continue; }
          if (e.id === low.parentEdge[v]) { emit(`辺 #${e.id} は親への辺：飛ばす`, "来た辺そのもの（辺番号で判定）は積みません。平行な別の辺は戻り辺として扱います。"); continue; }
          hasEdge = true;
          if (low.parent[e.to] === v && low.parentEdge[e.to] === e.id) {
            edgeStack.push(e.id); stack.push([e.to, 0]); dfs = stack.map(x => x[0]); active = e.to;
            emit(`木辺 #${e.id}：積んで ${e.to} へ`, `DFS 木の辺 ${v}−${e.to} を edge_stack に積み、子 ${e.to} へ進みます。`);
          } else if (low.ord[e.to] < low.ord[v]) {
            edgeStack.push(e.id);
            emit(`戻り辺 #${e.id}：積む`, `ord[${e.to}] = ${low.ord[e.to]} < ord[${v}] = ${low.ord[v]} なので祖先への戻り辺です。edge_stack に積みます。`);
          } else emit(`辺 #${e.id}：子孫からの戻り辺（積み済み）`, `ord[${e.to}] = ${low.ord[e.to]} > ord[${v}] なので、子孫の側で積んだ辺です。もう一度は積みません。`);
        } else {
          stack.pop(); dfs = stack.map(x => x[0]);
          const p = low.parent[v];
          active = v; activeEdge = -1;
          if (p === -1) { emit(`根 ${v} の DFS を終える`, "根では何も取り出しません（ブロックは子の側で取り出し済みです）。"); continue; }
          activeEdge = low.parentEdge[v];
          if (low.low[v] < low.ord[p]) { emit(`${v} から ${p} へ戻る（low[${v}] = ${low.low[v]} < ord[${p}] = ${low.ord[p]}）`, `${v} の部分木から ${p} より上へ戻れるので、${p} はここでブロックを区切りません。`); continue; }
          const id = blocks.length, popped = [];
          blocks.push([]);
          for (;;) {
            const idx = edgeStack.pop(); popped.push(idx); owner[idx] = id;
            for (const u of [g.edges[idx][0], g.edges[idx][1]]) if (seen[u] !== id) { seen[u] = id; blocks[id].push(u); }
            if (idx === low.parentEdge[v]) break;
          }
          emit(`ブロック B${id} を取り出す`, `low[${v}] = ${low.low[v]} ≥ ord[${p}] = ${low.ord[p]} なので、${p}−${v} の辺 #${low.parentEdge[v]} までを edge_stack から取り出します（${popped.map(x => `#${x}`).join(" ")}）。頂点 ${set(blocks[id])} が 1 つのブロックです。`);
        }
      }
      if (!hasEdge) { blocks.push([r]); active = r; activeEdge = -1; emit(`孤立点 ${r} は単独のブロック B${blocks.length - 1}`, "辺のない頂点（自己ループだけの頂点も）は、その頂点だけのブロックにします。"); }
    }
    const pairs = [];
    blocks.forEach((b, i) => { for (const v of b) pairs.push([v, n + i]); });
    const count = n + blocks.length;
    forest = {n: count, edges: rooted(count, pairs), labels: range(0, count).map(x => (x < n ? String(x) : `B${x - n}`)), classes: range(0, count).map(x => (x < n && low.articulation.includes(x) ? "root" : ""))};
    active = -1; activeEdge = -1; dfs = [];
    emit("block_cut_forest を作る", `頂点 0〜${n - 1} とブロック B0〜B${blocks.length - 1}（番号 n + i）を節点にし、ブロック i とその頂点 v を辺 (v, n + i) で結びます。${count} 節点・${pairs.length} 辺の森です。関節点だけが 2 つ以上のブロックにつながります。`);
    return {steps, answers: {}, result: {blocks, forest_size: count, forest_edge_count: pairs.length}};
  }

  // ---- 2-SAT --------------------------------------------------------------------------------
  function twoSat(input) {
    const n = integer(input.n, 1, 4, "変数の個数 n ");
    const ops = readOps(input, {add_clause: 4, force: 2, imply: 4, solve: 0}, 8);
    const lit = v => `${v & 1 ? "" : "¬"}x${v >> 1}`, val = (i, f) => `x${i} = ${f ? "true" : "false"}`;
    const arcs = [], clauses = [], answers = {};
    let component = null, hotArcs = [], active = [];
    const {steps, emit} = recorder(() => ({
      state: {clauses: clauses.length, edges: arcs.length, ...(component ? {component: component.slice()} : {})},
      panels: [{title: "含意グラフ（頂点 2i は x_i = false、2i + 1 は x_i = true。辺の c は節の番号。下は SCC の番号）", graph: {n: 2 * n, directed: true,
        labels: range(0, 2 * n).map(lit), edges: arcs.map(([a, b, c]) => [a, b, `c${c}`, ""]), sub: component ? component.map(c => `C${c}`) : undefined,
        active, activeEdges: hotArcs}},
      {title: "足した節（(x_i = f) ∨ (x_j = g)）", columns: ["節", "式", "足した辺"], rows: clauses.map((c, i) => [`c${i}`, c.text, c.arcs])}]}));
    emit("TwoSAT(n) を作る", `変数 x0〜x${n - 1} のそれぞれに「false」「true」の 2 頂点を置いた有向グラフ（2n = ${2 * n} 頂点）を作ります。`, -1);
    ops.forEach((op, k) => {
      const [name, ...a] = op;
      component = null;
      if (name === "solve") {
        const r = kosaraju(2 * n, arcs);
        component = r.component; hotArcs = []; active = [];
        emit("solve()：強連結成分を求める", "含意グラフの SCC を Kosaraju 法で求めます。成分番号は縮約 DAG のトポロジカル順（番号が小さいほど上流）です。", k);
        let answer = [];
        for (let v = 0; v < n; v++) {
          active = [2 * v, 2 * v + 1];
          const f = component[2 * v], t = component[2 * v + 1];
          if (f === t) { answer = null; emit(`x${v}：¬x${v} と x${v} が同じ成分 C${f}`, `x${v} = true から false へ、false から true へ含意が戻ってくるので矛盾です。nullopt を返します。`, k); break; }
          answer.push(f < t);
          emit(`x${v} = ${f < t}`, `comp[¬x${v}] = C${f}、comp[x${v}] = C${t}。トポロジカル順で後ろ（下流）にある方を真にします：${f < t ? `C${f} < C${t} なので x${v} = true` : `C${f} > C${t} なので x${v} = false`}。`, k);
        }
        answers[k] = answer ? answer.map((x, i) => `x${i}=${x ? 1 : 0}`).join(" ") : "nullopt";
        active = [];
        return;
      }
      let i, f, j, gv;
      const check = (x, what) => integer(x, 0, n - 1, `${k + 1} 番目の操作 ${name} の ${what} `), bit = (x, what) => integer(x, 0, 1, `${k + 1} 番目の操作 ${name} の ${what} `);
      if (name === "add_clause") { i = check(a[0], "i"); f = bit(a[1], "f"); j = check(a[2], "j"); gv = bit(a[3], "g"); }
      else if (name === "force") { i = j = check(a[0], "i"); f = gv = bit(a[1], "value"); }
      else { i = check(a[0], "i"); f = 1 - bit(a[1], "f"); j = check(a[2], "j"); gv = bit(a[3], "g"); }
      const x = 2 * i + f, y = 2 * j + gv, c = clauses.length;
      arcs.push([x ^ 1, y, c], [y ^ 1, x, c]);
      hotArcs = [arcs.length - 2, arcs.length - 1]; active = [x, y];
      const text = `(${val(i, f)}) ∨ (${val(j, gv)})`;
      clauses.push({text, arcs: `${lit(x ^ 1)}→${lit(y)}、${lit(y ^ 1)}→${lit(x)}`});
      const why = name === "force" ? `force(${i}, ${a[1] ? "true" : "false"}) は同じ節を 2 つ並べた ${text} です。` : name === "imply" ? `imply(${a[0]}, ${a[1] ? "true" : "false"}, ${a[2]}, ${a[3] ? "true" : "false"}) は「x${a[0]} = ${a[1] ? "true" : "false"} ならば x${a[2]} = ${a[3] ? "true" : "false"}」なので、節 ${text} と同じです。` : `節 ${text} を足します。`;
      emit(`${name}(${a.join(", ")})`, `${why}「片方が偽ならもう片方は真」の 2 本の辺 ${lit(x ^ 1)}→${lit(y)}、${lit(y ^ 1)}→${lit(x)} を張ります。`, k);
    });
    return {steps, answers, result: {variables: n, clauses: clauses.length, answer: answers[ops.map(op => op[0]).lastIndexOf("solve")] ?? "solve をまだ呼んでいません"}};
  }

  // ---- Euler 路（eulerian_trail）---------------------------------------------------------------
  function eulerianTrail(input) {
    const g = readGraph(input), n = g.n, m = g.edges.length, adj = adjacency(g), D = g.directed;
    let start = integer(input.start ?? -1, -1, n - 1, "start ");
    const outd = Array(n).fill(0), ind = Array(n).fill(0), degree = Array(n).fill(0), used = Array(m).fill(false), cursor = Array(n).fill(0);
    for (const [u, v] of g.edges) { ++outd[u]; ++ind[v]; ++degree[u]; ++degree[v]; }
    let active = -1, activeEdge = -1, stack = [], popped = [], poppedEdges = [];
    const {steps, emit} = recorder(() => ({
      state: {stack: stack.map(([v, e]) => (e < 0 ? `${v}` : `${v}(#${e})`)), vertices: popped.slice(), edge_ids: poppedEdges.slice()},
      panels: [graphPanel(`グラフ（太線は使った辺。下は${D ? "出次数 / 入次数" : "次数"}）`, g, {mark: range(0, m).filter(id => used[id]),
        sub: range(0, n).map(v => (D ? `${outd[v]} / ${ind[v]}` : `次数 ${degree[v]}`)), classes: range(0, n).map(v => (v === start ? "root" : "")), active: [active], activeEdges: [activeEdge]}),
      {title: "スタック（左が底。頂点と、そこへ来た辺）", strip: stack.map(([v, e]) => (e < 0 ? `${v}` : `${v} (#${e})`)), empty: "空です。"},
      {title: "スタックから外した順（最後に反転すると Euler 路）", strip: popped.map(String), empty: "まだありません。"}]}));
    const done = (title, detail) => { active = -1; activeEdge = -1; emit(title, detail); return {steps, answers: {}, result: {trail: "nullopt"}}; };
    if (!n) { emit("頂点がない", "頂点数 0 のグラフでは空の路（vertices も edge_ids も空）を返します。"); return {steps, answers: {}, result: {vertices: [], edge_ids: []}}; }
    let first = -1, required = -1, ends = 0;
    const odd = [];
    for (let v = 0; v < n; v++) {
      if ((D ? outd[v] : degree[v]) && first === -1) first = v;
      if (D) {
        const delta = outd[v] - ind[v];
        if (delta === 1) { required = v; ++ends; } else if (delta === -1) ++ends;
        else if (delta !== 0) return done(`頂点 ${v} の出次数 − 入次数 = ${delta}`, "有向の Euler 路では、どの頂点も出次数と入次数の差が −1・0・1 のどれかです。nullopt を返します。");
      } else if (degree[v] & 1) odd.push(v);
    }
    if (D && ends !== 0 && (ends !== 2 || required === -1)) return done("差が ±1 の頂点の組が合わない", `出次数と入次数が違う頂点が ${ends} 個あります。始点（出が 1 多い）と終点（入が 1 多い）がちょうど 1 個ずつでなければ nullopt です。`);
    if (!D && odd.length !== 0 && odd.length !== 2) return done(`次数が奇数の頂点が ${odd.length} 個`, `奇数次の頂点（${list(odd)}）は 0 個か 2 個でなければ、一筆書きできません。nullopt を返します。`);
    if (!D && odd.length) required = odd[0];
    const given = start;
    if (start === -1) start = required !== -1 ? required : first !== -1 ? first : 0;
    if (D && required !== -1 && start !== required) return done(`始点 ${start} は使えない`, `出次数が入次数より 1 多い頂点 ${required} から始めなければ、全部の辺を使えません。nullopt を返します。`);
    if (!D && odd.length && start !== odd[0] && start !== odd[1]) return done(`始点 ${start} は使えない`, `奇数次の頂点 ${odd[0]}・${odd[1]} のどちらかから始めなければなりません。nullopt を返します。`);
    stack = [[start, -1]]; active = start;
    emit(`次数を調べ、始点 ${start} を決める`, `${D ? `出次数 − 入次数が ±1 の頂点は ${ends} 個` : `奇数次の頂点は ${list(odd)}`}。${given === -1 ? `start = −1 なので、${required !== -1 ? (D ? "出次数が 1 多い頂点" : "奇数次の頂点の小さい方") : first !== -1 ? "辺のある最小の頂点" : "辺がないので頂点 0"}を始点にします。` : `指定された start = ${given} から始めます。`}Hierholzer 法でスタックを使って回ります。`);
    while (stack.length) {
      const v = stack[stack.length - 1][0];
      while (cursor[v] < adj[v].length && used[adj[v][cursor[v]].id]) ++cursor[v];
      active = v;
      if (cursor[v] < adj[v].length) {
        const e = adj[v][cursor[v]++];
        used[e.id] = true; stack.push([e.to, e.id]); activeEdge = e.id; active = e.to;
        emit(`辺 #${e.id} で ${v} から ${e.to} へ`, `${v} のまだ使っていない最初の辺を使い、スタックに積みます（cursor[${v}] より前の辺は使用済み）。`);
      } else {
        const [, e] = stack.pop();
        popped.push(v); if (e !== -1) poppedEdges.push(e);
        activeEdge = e;
        emit(`${v} から出る辺がない：外して記録`, `${v} から先に使える辺がないので、スタックから外して記録します${e !== -1 ? `（来た辺 #${e} も記録）` : ""}。残った辺の閉路は、スタックの下の頂点から後で回ります。`);
      }
    }
    active = -1; activeEdge = -1;
    if (poppedEdges.length !== m) return done(`使えた辺は ${poppedEdges.length} / ${m} 本`, "始点から届かない辺が残ったので、グラフの辺は 1 本の路にはなりません。nullopt を返します。");
    const vertices = popped.slice().reverse(), edgeIds = poppedEdges.slice().reverse();
    emit("記録を反転して Euler 路", `vertices = ${vertices.join(" → ")}、edge_ids = ${edgeIds.join(" ") || "空"}。全部の辺をちょうど 1 回ずつ使っています。`);
    return {steps, answers: {}, result: {vertices, edge_ids: edgeIds}};
  }

  // ---- st-numbering --------------------------------------------------------------------------
  function stNumbering(input) {
    const g = readGraph(input, {kind: "undirected", minN: 2, noLoops: true}), n = g.n, m = g.edges.length, adj = adjacency(g);
    const s = integer(input.s, 0, n - 1, "s "), t = integer(input.t, 0, n - 1, "t ");
    if (s === t) fail("s と t は違う頂点にしてください（C++ は invalid_argument を投げます）。");
    // 仮想の辺 s−t を先頭に置いた隣接リスト（相手の頂点だけ）。番号 m を仮想の辺にする
    const near = range(0, n).map(() => []);
    near[s].push([t, m]); near[t].push([s, m]);
    g.edges.forEach(([u, v], id) => { near[u].push([v, id]); near[v].push([u, id]); });
    const pre = Array(n).fill(-1), low = Array(n).fill(0), parent = Array(n).fill(-1), next = Array(n).fill(0), dfs = [s], stack = [s];
    pre[s] = low[s] = 0;
    let active = s, activeEdge = -1, order = null, before = null, rank = null, oriented = null, phase = "dfs";
    const treeEdges = () => { const out = []; for (let v = 0; v < n; v++) if (parent[v] >= 0) { const e = near[v].find(([u]) => u === parent[v]); out.push(e[1]); } return out; };
    const {steps, emit} = recorder(() => {
      const panels = [graphPanel(phase === "dfs" ? "グラフ（点線は仮想の辺 s−t。太線は DFS 木。下は pre / low）" : "グラフ（下は order での位置 rank）", g, {
        mark: phase === "dfs" ? treeEdges() : [], extra: [[s, t, "仮想", ["dashed", phase === "dfs" && treeEdges().includes(m) ? "mark" : ""].filter(Boolean).join(" ")]],
        sub: range(0, n).map(v => (phase === "dfs" ? (pre[v] < 0 ? "未訪問" : `${pre[v]} / ${low[v]}`) : rank && rank[v] !== undefined ? `rank ${rank[v]}` : `pre ${pre[v]}`)),
        classes: range(0, n).map(v => (v === s || v === t ? "root" : "")), active: [active], activeEdges: [activeEdge]})];
      if (phase === "dfs") panels.push({title: "DFS のスタック（左が底）", strip: stack.map(String), empty: "空です。"});
      else panels.push({title: "順序のリスト（左から右へ。この順が st-numbering）", strip: order.map(String), hot: [order.indexOf(active)].filter(i => i >= 0), fresh: true});
      panels.push({title: "頂点ごとの値（dfs は pre の順に並べた頂点）", columns: ["頂点", "pre", "low", "parent", "before"],
        rows: range(0, n).map(v => [v, pre[v], pre[v] < 0 ? "—" : low[v], parent[v], before ? (before[v] ? "true（左）" : "false（右）") : "—"]), hot: active >= 0 ? [active] : []});
      if (oriented) panels.push({title: "向きを付けた辺（rank の小さい方から大きい方へ。どの頂点も s・t 以外は入る辺と出る辺を持つ）", graph: {n, directed: true,
        edges: oriented.map(([a, b], id) => [a, b, `#${id}`, ""]), classes: range(0, n).map(v => (v === s || v === t ? "root" : "")), active: [], activeEdges: []}});
      return {state: {pre: pre.slice(), low: low.slice(), ...(order ? {order: order.slice()} : {})}, panels};
    });
    emit(`s = ${s} から DFS（隣接リストの先頭は仮想の辺 s−t）`, `s と t が隣接していなくても扱えるよう、仮想の辺 s−t を s と t の隣接リストの先頭に置きます。だから DFS は s → t の順に始まります。`);
    while (stack.length) {
      const v = stack[stack.length - 1];
      if (next[v] < near[v].length) {
        const [w, id] = near[v][next[v]++];
        active = v; activeEdge = id;
        if (pre[w] < 0) {
          parent[w] = v; pre[w] = low[w] = dfs.length; dfs.push(w); stack.push(w); active = w;
          emit(`${v} から ${w} を見つける（pre = ${pre[w]}）`, `木辺 ${v}−${w}${id === m ? "（仮想の辺）" : ` #${id}`}。low[${w}] = pre[${w}] から始めます。`);
        } else {
          const old = low[v]; low[v] = Math.min(low[v], pre[w]);
          emit(`${v} から訪問済みの ${w}`, `low[${v}] = min(${old}, pre[${w}] = ${pre[w]}) = ${low[v]}。親へ戻る辺も区別せずに比べます（low は親の pre 以下になります）。`);
        }
      } else {
        stack.pop(); activeEdge = -1; active = v;
        if (parent[v] >= 0) { const p = parent[v], old = low[p]; low[p] = Math.min(low[p], low[v]); emit(`${v} を終えて ${p} へ戻る`, `low[${p}] = min(${old}, low[${v}] = ${low[v]}) = ${low[p]}。`); }
        else emit(`s = ${v} の DFS を終える`, `${dfs.length} 頂点を訪れました。`);
      }
    }
    active = -1; activeEdge = -1;
    if (dfs.length !== n) { emit("届かない頂点がある", `s から届いたのは ${dfs.length} / ${n} 頂点です。連結でないので st-numbering はありません。nullopt を返します。`); return {steps, answers: {}, result: {result: "nullopt"}}; }
    phase = "list"; order = [s, t]; before = Array(n).fill(false); before[s] = true;
    emit("リストを s, t で始める", "before[s] = true にしておきます。以降は pre の順に、各頂点を DFS 木の親の左か右へ差し込みます。");
    for (let i = 2; i < n; i++) {
      const v = dfs[i], p = parent[v], anchor = dfs[low[v]], left = before[anchor];
      order.splice(order.indexOf(p) + (left ? 0 : 1), 0, v); before[p] = !left; active = v;
      emit(`${v} を親 ${p} の${left ? "左" : "右"}へ`, `low[${v}] = ${low[v]} は頂点 ${anchor} の pre で、before[${anchor}] = ${left}。${left ? "左" : "右"}に差し込み、before[${p}] = ${!left} にします（${p} の次の子は反対側へ寄せる）。`);
    }
    rank = Array(n).fill(0); order.forEach((v, i) => { rank[v] = i; }); active = -1;
    if (order[0] !== s || order[n - 1] !== t) { emit("両端が s・t にならない", `リストは ${order.join(" ")} で、先頭が s・末尾が t ではありません。nullopt を返します。`); return {steps, answers: {}, result: {result: "nullopt"}}; }
    for (let v = 0; v < n; v++) {
      let lower = v === s, higher = v === t;
      for (const e of adj[v]) { lower = lower || rank[e.to] < rank[v]; higher = higher || rank[e.to] > rank[v]; }
      if (!lower || !higher) { active = v; emit(`頂点 ${v} に${lower ? "大きい" : "小さい"}側の隣接点がない`, `s・t 以外のどの頂点も、rank の小さい隣接点と大きい隣接点を両方持たなければなりません。nullopt を返します。`); return {steps, answers: {}, result: {result: "nullopt"}}; }
    }
    oriented = g.edges.map(([u, v]) => (rank[u] > rank[v] ? [v, u] : [u, v]));
    emit("確かめて、辺に向きを付ける", `order = ${order.join(" ")}。s・t 以外のどの頂点も前後に隣接点を持つことを確かめ、各辺を rank の小さい方から大きい方へ向けます（oriented_edges は辺番号の順）。`);
    return {steps, answers: {}, result: {order, rank, oriented_edges: oriented.map(([a, b]) => `${a}→${b}`)}};
  }

  // ---- サボテン分解（cactus_decomposition）の計算。unicyclic_decomposition も使う ----------------
  // hook(種類, 値, state) で途中の状態（edge_stack・blocks・is_cactus）を図へ渡す
  function cactusCore(g, adj, low, hook = () => {}) {
    const n = g.n, seen = Array(n).fill(-1), incidence = range(0, n).map(() => [-1, 0]);
    const state = {isCactus: true, edgeStack: [], blocks: []}, {blocks, edgeStack} = state;
    const addBlock = (ids, kind) => {
      const block = {vertices: [], edge_ids: ids, cycle: [], cycle_edge_ids: []}, stamp = blocks.length, adjacent = [];
      for (const id of ids) {
        const [a, b] = g.edges[id];
        for (const v of [a, b]) if (seen[v] !== stamp) { seen[v] = stamp; incidence[v] = [stamp, block.vertices.length]; block.vertices.push(v); adjacent.push([]); }
        adjacent[incidence[a][1]].push([b, id]); adjacent[incidence[b][1]].push([a, id]);
      }
      let cycle = ids.length === block.vertices.length;
      for (const row of adjacent) cycle = cycle && row.length === 2;
      if (cycle) {
        const start = Math.min(...block.vertices);
        let v = start, previous = -1;
        block.cycle.push(start);
        for (let i = 0; i < ids.length; i++) {
          const row = adjacent[incidence[v][1]], e = row[0][1] !== previous ? row[0] : row[1];
          block.cycle_edge_ids.push(e[1]); v = e[0]; block.cycle.push(v); previous = e[1];
        }
      } else if (ids.length !== 1) state.isCactus = false;
      blocks.push(block);
      hook(kind, block, state);
    };
    g.edges.forEach(([u, v], id) => { if (u === v) addBlock([id], "loop"); });
    for (let r = 0; r < n; r++) {
      if (low.parent[r] >= 0) continue;
      const stack = [[r, 0]];
      hook("root", r, state);
      while (stack.length) {
        const top = stack[stack.length - 1], v = top[0];
        if (top[1] < adj[v].length) {
          const e = adj[v][top[1]++];
          if (e.from === e.to || e.id === low.parentEdge[v]) continue;
          if (low.parent[e.to] === v && low.parentEdge[e.to] === e.id) { edgeStack.push(e.id); stack.push([e.to, 0]); hook("tree", e, state); }
          else if (low.ord[e.to] < low.ord[v]) { edgeStack.push(e.id); hook("back", e, state); }
        } else {
          stack.pop();
          const p = low.parent[v];
          if (p < 0 || low.low[v] < low.ord[p]) continue;
          const ids = [];
          do ids.push(edgeStack.pop()); while (ids[ids.length - 1] !== low.parentEdge[v]);
          addBlock(ids, "block");
        }
      }
    }
    const used = Array(n).fill(false);
    for (const b of blocks) for (const v of b.vertices) used[v] = true;
    for (let v = 0; v < n; v++) if (!used[v]) { blocks.push({vertices: [v], edge_ids: [], cycle: [], cycle_edge_ids: []}); hook("isolated", blocks[blocks.length - 1], state); }
    return {is_cactus: state.isCactus, blocks};
  }
  const blockKind = b => (b.cycle.length ? `閉路（長さ ${b.cycle_edge_ids.length}）` : b.edge_ids.length === 1 ? "橋" : b.edge_ids.length ? "閉路でない" : "孤立点");
  const blockRows = blocks => blocks.map((b, i) => [`B${i}`, blockKind(b), b.vertices.join(" "), b.edge_ids.join(" ") || "—", b.cycle.join(" ") || "—", b.cycle_edge_ids.join(" ") || "—"]);
  const BLOCK_COLUMNS = ["ブロック", "種類", "vertices", "edge_ids", "cycle", "cycle_edge_ids"];
  function cactusDecomposition(input) {
    const g = readGraph(input, {kind: "undirected"}), n = g.n, m = g.edges.length, adj = adjacency(g), low = lowLink(n, adj, m), owner = Array(m).fill(-1);
    let active = -1, activeEdge = -1, live = {isCactus: true, edgeStack: [], blocks: []}, forest = null;
    const {steps, emit} = recorder(() => {
      const panels = [graphPanel("グラフ（太線はブロックに入った辺、点線は edge_stack に積んだ辺。下は ord / low）", g, {
        label: (e, id) => (owner[id] >= 0 ? `#${id} B${owner[id]}` : `#${id}`), mark: range(0, m).filter(id => owner[id] >= 0), dashed: live.edgeStack,
        sub: range(0, n).map(v => `${low.ord[v]} / ${low.low[v]}`), active: [active], activeEdges: [activeEdge]})];
      if (forest) panels.push({title: "block_cut_forest（丸は元の頂点、B はブロック）", tree: forest});
      else panels.push({title: "edge_stack（右が上。辺番号）", strip: live.edgeStack.map(id => `#${id}`), fresh: true, empty: "空です。"});
      panels.push({title: "ブロック（vertices は見つけた順。cycle は最小の頂点から回り、最初の頂点で閉じる）", columns: BLOCK_COLUMNS, rows: blockRows(live.blocks)});
      return {state: {is_cactus: live.isCactus, blocks: live.blocks.length, edge_stack: live.edgeStack.slice()}, panels};
    });
    emit("low_link を求める", "ord・low・parent_edge を使い、Block-Cut Tree と同じく辺を edge_stack に積んでブロック（2 重頂点連結成分）に分けます。自己ループは先に、長さ 1 の閉路のブロックにします。");
    const result = cactusCore(g, adj, low, (kind, x, state) => {
      live = state;
      if (kind === "root") { active = x; activeEdge = -1; emit(`根 ${x} から DFS`, "low_link の DFS 木をたどり直します（自己ループと親への辺は飛ばします）。"); return; }
      if (kind === "tree" || kind === "back") {
        active = x.from; activeEdge = x.id;
        emit(kind === "tree" ? `木辺 #${x.id}：積んで ${x.to} へ` : `戻り辺 #${x.id}：積む`, kind === "tree" ? `DFS 木の辺 ${x.from}−${x.to} を積みます。` : `祖先 ${x.to} への戻り辺を積みます（子孫の側から見たときだけ積むので、2 回は積みません）。`);
        return;
      }
      const b = x, i = state.blocks.length - 1;
      for (const id of b.edge_ids) owner[id] = i;
      activeEdge = -1; active = b.vertices[0];
      const why = kind === "isolated" ? `頂点 ${b.vertices[0]} はどのブロックにも入っていないので、辺のない単独のブロックにします。`
        : kind === "loop" ? `自己ループ #${b.edge_ids[0]} は長さ 1 の閉路です（cycle = ${b.cycle.join(" → ")}）。`
        : (b.cycle.length ? `low[子] ≥ ord[親] になったので、親の辺までを取り出しました（${b.edge_ids.map(id => `#${id}`).join(" ")}）。辺 ${b.edge_ids.length} 本・頂点 ${b.vertices.length} 個で、どの頂点もこのブロックの辺 2 本に接するので閉路です。最小の頂点から回ると ${b.cycle.join(" → ")}。`
          : b.edge_ids.length === 1 ? `low[子] > ord[親] なので、辺 #${b.edge_ids[0]} 1 本だけのブロック（橋）です。`
          : `取り出した辺 ${b.edge_ids.length} 本・頂点 ${b.vertices.length} 個のブロックは閉路になっていません。閉路でない 2 辺以上のブロックがあるので、サボテンではありません（is_cactus = false）。`);
      emit(`ブロック B${i}：${blockKind(b)}`, why);
    });
    const pairs = [], count = n + result.blocks.length;
    result.blocks.forEach((b, i) => { for (const v of b.vertices) pairs.push([v, n + i]); });
    forest = {n: count, edges: rooted(count, pairs), labels: range(0, count).map(x => (x < n ? String(x) : `B${x - n}`))};
    live = {isCactus: result.is_cactus, edgeStack: [], blocks: result.blocks}; active = -1; activeEdge = -1;
    emit(`is_cactus = ${result.is_cactus}`, result.is_cactus ? "2 辺以上のブロックはすべて閉路なので、サボテン（どの辺も高々 1 つの閉路に属する）です。ブロックとその頂点を結んだ森（block_cut_forest）も返します。"
      : "閉路でない 2 辺以上のブロックがあります。ブロックの一覧と森は返しますが、is_cactus は false です。");
    return {steps, answers: {}, result: {is_cactus: result.is_cactus, blocks: result.blocks.length, cycles: result.blocks.filter(b => b.cycle.length).map(b => b.cycle.join(" ")), forest_size: count}, raw: result};
  }

  // ---- 単閉路グラフの分解（unicyclic_decomposition）--------------------------------------------
  function unicyclicDecomposition(input) {
    const g = readGraph(input, {kind: "undirected", maxN: 8, maxM: 8}), n = g.n, m = g.edges.length, adj = adjacency(g);
    const root = Array(n).fill(-1), parent = Array(n).fill(-1), parentEdge = Array(n).fill(-1), depth = Array(n).fill(0), trees = [];
    let cycle = [], cycleEdges = [], blocks = [], active = -1, activeEdge = -1, queue = [];
    const {steps, emit} = recorder(() => ({
      state: {cycle: cycle.slice(), root: root.slice(), depth: depth.slice()},
      panels: [graphPanel("グラフ（点線は閉路の辺、太線は閉路の頂点から下ろした木の辺。下は root / depth）", g, {
        dashed: cycleEdges, mark: parentEdge.filter(e => e >= 0), classes: range(0, n).map(v => (cycle.includes(v) ? "root" : "")),
        sub: range(0, n).map(v => (root[v] >= 0 ? `r${root[v]} d${depth[v]}` : "")), active: [active], activeEdges: [activeEdge]}),
      ...(blocks.length ? [{title: "cactus_decomposition のブロック", columns: BLOCK_COLUMNS, rows: blockRows(blocks), place: "details"}] : []),
      {title: "trees（閉路の順。各木は根から BFS で見つけた順）", columns: ["根", "頂点"], rows: trees.map(t => [t[0], t.join(" ")])},
      {title: "BFS のキュー", strip: queue.map(String), fresh: true, empty: "空です。"}]}));
    if (!n || m !== n) { emit(!n ? "頂点がない" : `辺が ${m} 本・頂点が ${n} 個`, !n ? "頂点数 0 では nullopt です。" : "連結な単閉路グラフ（閉路をちょうど 1 つ持つ）なら辺の数は頂点の数と同じです。違うので nullopt を返します。"); return {steps, answers: {}, result: {result: "nullopt"}}; }
    const c = cactusCore(g, adj, lowLink(n, adj, m));
    blocks = c.blocks;
    const cycles = blocks.filter(b => b.cycle.length);
    if (!c.is_cactus || cycles.length !== 1) { emit("閉路が 1 つではない", `cactus_decomposition の結果：is_cactus = ${c.is_cactus}、閉路のブロックは ${cycles.length} 個。閉路がちょうど 1 つのサボテンでなければ nullopt です。`); return {steps, answers: {}, result: {result: "nullopt"}}; }
    cycle = cycles[0].cycle; cycleEdges = cycles[0].cycle_edge_ids;
    emit("cactus_decomposition で閉路を見つける", `閉路のブロックはちょうど 1 つ：${cycle.join(" → ")}（辺 ${cycleEdges.map(id => `#${id}`).join(" ")}）。自己ループは長さ 1、平行な 2 辺は長さ 2 の閉路です。cycle は最初の頂点で閉じます。`);
    const forbidden = new Set(cycleEdges);
    for (let k = 0; k < cycleEdges.length; k++) {
      const r = cycle[k];
      root[r] = r; queue = [r]; active = r; activeEdge = -1;
      emit(`閉路の頂点 ${r} を根に BFS`, "閉路の辺は使わずに、まだ根の決まっていない頂点へ広げます。");
      for (let i = 0; i < queue.length; i++) for (const e of adj[queue[i]]) {
        if (forbidden.has(e.id) || root[e.to] >= 0) continue;
        root[e.to] = r; parent[e.to] = e.from; parentEdge[e.to] = e.id; depth[e.to] = depth[e.from] + 1; queue.push(e.to);
        active = e.to; activeEdge = e.id;
        emit(`${e.to} を見つける（root ${r}、depth ${depth[e.to]}）`, `辺 #${e.id} で ${e.from} から下ります。parent[${e.to}] = ${e.from}。`);
      }
      trees.push(queue.slice());
    }
    active = -1; activeEdge = -1; queue = [];
    if (root.some(x => x < 0)) { emit("閉路から届かない頂点がある", "連結でないので nullopt を返します。"); return {steps, answers: {}, result: {result: "nullopt"}}; }
    emit("分解が完成", `閉路 ${cycle.join(" → ")} の各頂点に木がぶら下がった形です。root・parent・parent_edge・depth と、閉路の順の trees を返します。`);
    return {steps, answers: {}, result: {cycle, cycle_edge_ids: cycleEdges, root, parent, depth, trees: trees.map(t => t.join(" "))}, raw: {parent_edge: parentEdge, trees}};
  }

  // ---- 3 重辺連結成分（three_edge_connected_components）----------------------------------------
  function threeEdgeConnectedComponents(input) {
    const g = readGraph(input, {kind: "undirected"}), n = g.n, m = g.edges.length, adj = adjacency(g), bridges = lowLink(n, adj, m).bridges, excluded = new Set(bridges);
    const d = dsu(n), tin = Array(n).fill(-1), out = Array(n).fill(0), low = Array(n).fill(0), parent = Array(n).fill(-1), parentEdge = Array(n).fill(-1), degree = Array(n).fill(0);
    let paths = range(0, n).map(() => []), timer = 0, active = -1, activeEdge = -1, absorbed = [];
    const {steps, emit} = recorder(() => ({
      state: {low: low.slice(), degree: degree.slice(), groups: d.groups().map(x => x.join(" "))},
      panels: [graphPanel("グラフ（点線は橋＝除く辺、太線は DFS 木。下は in / low）", g, {dashed: bridges, mark: parentEdge.filter(e => e >= 0),
        sub: range(0, n).map(v => (tin[v] < 0 ? "" : `${tin[v]} / ${low[v]}`)), classes: range(0, n).map(v => (absorbed.includes(v) ? "changed" : "")), active: [active], activeEdges: [activeEdge]}),
      {title: "頂点ごとの値（path は吸収を待つ頂点の列。右が末尾）", columns: ["頂点", "in", "out", "low", "degree", "path", "併合先の成分"],
        rows: range(0, n).map(v => [v, tin[v], tin[v] >= 0 && out[v] ? out[v] : "—", tin[v] < 0 ? "—" : low[v], degree[v], paths[v].join(" ") || "—", d.groups().findIndex(x => x.includes(v))]), hot: active >= 0 ? [active] : []},
      {title: "DSU の成分（最小の頂点の順）", columns: ["成分", "頂点"], rows: d.groups().map((x, i) => [i, x.join(" ")])}]}));
    const absorb = (path, v, descendant = -1) => {
      while (path.length) {
        const x = path[path.length - 1];
        if (descendant >= 0 && !(tin[x] <= tin[descendant] && tin[descendant] < out[x])) break;
        path.pop(); d.merge(v, x); degree[v] += degree[x] - 2; absorbed.push(x);
      }
    };
    emit("low_link で橋を除く", `橋 ${list(bridges.map(id => `#${id}`))} は 3 重辺連結成分をまたげないので、DFS では使いません。自己ループも無視します。`);
    for (let r = 0; r < n; r++) {
      if (tin[r] >= 0) continue;
      tin[r] = low[r] = timer++;
      const stack = [[r, 0]];
      active = r; activeEdge = -1; absorbed = [];
      emit(`根 ${r} から DFS`, "path absorption 法：各頂点に「まだ 3 重辺連結か決まらない頂点の列（path）」を持たせ、戻り辺で列をまとめて吸収（併合）します。");
      while (stack.length) {
        const top = stack[stack.length - 1], v = top[0];
        if (top[1] < adj[v].length) {
          const e = adj[v][top[1]++], u = e.to;
          if (u === v || excluded.has(e.id)) continue;
          ++degree[v];
          active = v; activeEdge = e.id; absorbed = [];
          if (e.id === parentEdge[v]) { emit(`辺 #${e.id}（親への辺）：次数だけ数える`, `degree[${v}] = ${degree[v]}。親へ戻る辺そのものはたどりません。`); continue; }
          if (tin[u] < 0) {
            parent[u] = v; parentEdge[u] = e.id; tin[u] = low[u] = timer++; stack.push([u, 0]); active = u;
            emit(`木辺 #${e.id}：${u} へ`, `degree[${v}] = ${degree[v]}。in[${u}] = low[${u}] = ${tin[u]}。`);
          } else if (tin[u] < tin[v]) {
            if (tin[u] < low[v]) { const old = low[v]; low[v] = tin[u]; absorb(paths[v], v); emit(`戻り辺 #${e.id}：low[${v}] = ${old} → ${low[v]}`, `祖先 ${u} へ戻れるので low を下げ、${v} の path に残っていた頂点を ${v} にすべて吸収します${absorbed.length ? `（${absorbed.join(", ")}）` : "（列は空）"}。`); }
            else emit(`戻り辺 #${e.id}：low は下がらない`, `in[${u}] = ${tin[u]} ≥ low[${v}] = ${low[v]}。degree[${v}] = ${degree[v]}。`);
          } else {
            degree[v] -= 2; absorb(paths[v], v, u);
            emit(`辺 #${e.id}：子孫 ${u} からの戻り辺`, `子孫の側で数えた分と合わせて degree[${v}] から 2 引きます。${v} の path のうち ${u} を部分木に含む頂点を ${v} に吸収します${absorbed.length ? `（${absorbed.join(", ")}）` : "（なし）"}。`);
          }
        } else {
          out[v] = timer; paths[v].push(v); stack.pop();
          const p = parent[v];
          active = v; activeEdge = -1; absorbed = [];
          if (p < 0) { emit(`根 ${v} の DFS を終える`, "残った path はそのまま別の成分です。"); continue; }
          activeEdge = parentEdge[v];
          const two = degree[v] === 2;
          if (two) paths[v].pop();
          let text;
          if (low[v] < low[p]) { const old = low[p]; low[p] = low[v]; absorb(paths[p], p); paths[p] = paths[v]; paths[v] = []; text = `low[${v}] < low[${p}] なので low[${p}] = ${old} → ${low[p]}。${p} の古い path を ${p} に吸収し${absorbed.length ? `（${absorbed.join(", ")}）` : ""}、${v} の path を ${p} の path にします。`; }
          else { absorb(paths[v], p); text = `low[${v}] ≥ low[${p}] なので、${v} の path をすべて ${p} に吸収します${absorbed.length ? `（${absorbed.join(", ")}）` : "（空）"}。`; }
          emit(`${v} を終えて ${p} へ戻る`, `${two ? `degree[${v}] = 2 なので ${v} は 2 本の辺で切り離せます。path から外します。` : `${v} を path の末尾に足します。`}${text}`);
        }
      }
    }
    active = -1; activeEdge = -1; absorbed = [];
    const groups = d.groups();
    emit(`${groups.length} 個の 3 重辺連結成分`, "DSU の groups()（最小の頂点の順、成分の中は頂点の順）を返します。同じ成分の 2 頂点は、どの 2 本の辺を除いても連結のままです。");
    return {steps, answers: {}, result: {groups: groups.map(x => x.join(" ")), component: range(0, n).map(v => groups.findIndex(x => x.includes(v)))}};
  }

  // ---- 支配木（dominator_tree。Lengauer–Tarjan）-------------------------------------------------
  function dominatorTree(input) {
    const g = readGraph(input, {kind: "directed"}), n = g.n, adj = adjacency(g);
    const idomV = Array(n).fill(-1), tinV = Array(n).fill(-1), toutV = Array(n).fill(-1);
    if (!n) return {steps: [{title: "頂点がない", detail: "頂点数 0 なら idom・tin・tout は空です。", op: 0, state: {}, panels: []}], answers: {}, result: {idom: [], tin: [], tout: []}};
    const r = integer(input.root ?? 0, 0, n - 1, "根 root ");
    const number = Array(n).fill(-1), vertex = [r], par = [-1];
    number[r] = 0;
    let semi = [], label = [], ancestor = [], idom = [], bucket = [], active = -1, activeEdge = -1, hot = -1, tree = null, phase = "dfs";
    const nm = x => (x < 0 ? "—" : `${x}（${vertex[x]}）`);
    const {steps, emit} = recorder(() => {
      const treeEdges = range(1, vertex.length).map(w => g.edges.findIndex(([u, v]) => u === vertex[par[w]] && v === vertex[w]));
      const panels = [graphPanel("グラフ（太線は DFS 木。下は DFS の番号）", g, {mark: phase === "dfs" ? treeEdges : [], sub: range(0, n).map(v => (number[v] < 0 ? "届かない" : `番号 ${number[v]}`)),
        classes: range(0, n).map(v => (v === r ? "root" : "")), active: [active], activeEdges: [activeEdge]})];
      if (tree) panels.push({title: "支配木（親が idom。下は tin / tout）", tree});
      if (phase !== "dfs") panels.push({title: "DFS の番号ごとの値（値はすべて DFS の番号。括弧は元の頂点）", columns: ["番号 w", "parent", "semi", "label", "ancestor", "idom", "bucket"],
        rows: range(0, vertex.length).map(w => [nm(w), nm(par[w]), nm(semi[w]), nm(label[w]), nm(ancestor[w]), w === 0 ? "根" : nm(idom[w]), bucket[w].map(x => vertex[x]).join(" ") || "—"]), hot: hot >= 0 ? [hot] : []});
      return {state: phase === "dfs" ? {vertex: vertex.slice()} : tree ? {idom: idomV.slice(), tin: tinV.slice(), tout: toutV.slice()} : {semi: semi.slice(), idom: idom.slice()}, panels};
    });
    const stack = [[r, 0]];
    active = r;
    emit(`根 ${r} から DFS で番号を付ける`, "見つけた順に 0, 1, 2, … と番号を付けます。以降の計算は番号で行います（根から届かない頂点は idom = −1）。");
    while (stack.length) {
      const top = stack[stack.length - 1], v = top[0];
      if (top[1] === adj[v].length) { stack.pop(); continue; }
      const e = adj[v][top[1]++];
      if (number[e.to] >= 0) continue;
      number[e.to] = vertex.length; vertex.push(e.to); par.push(number[v]); stack.push([e.to, 0]);
      active = e.to; activeEdge = e.id;
      emit(`${e.to} に番号 ${number[e.to]}`, `辺 #${e.id} で ${v}（番号 ${number[v]}）から見つけました。DFS 木の親は番号 ${number[v]} です。`);
    }
    const count = vertex.length, preds = range(0, count).map(() => []);
    for (const [u, v] of g.edges) if (number[u] >= 0 && number[v] >= 0) preds[number[v]].push(number[u]);
    semi = range(0, count); label = range(0, count); ancestor = Array(count).fill(-1); idom = Array(count).fill(-1); bucket = range(0, count).map(() => []);
    phase = "semi"; active = -1; activeEdge = -1;
    emit("半支配点 semi を番号の大きい順に求める", "semi[w] は「w より番号の大きい頂点だけを通って w へ来られる頂点」のうち番号が最小のものです。初めは semi[w] = w、label[w] = w。link・eval（経路圧縮）を使います。");
    const evaluate = v => {
      const path = [];
      for (let x = v; ancestor[x] >= 0 && ancestor[ancestor[x]] >= 0; x = ancestor[x]) path.push(x);
      for (let i = path.length - 1; i >= 0; i--) { const x = path[i], p = ancestor[x]; if (semi[label[p]] < semi[label[x]]) label[x] = label[p]; ancestor[x] = ancestor[p]; }
      return label[v];
    };
    for (let w = count - 1; w > 0; w--) {
      const from = semi[w];
      for (const v of preds[w]) semi[w] = Math.min(semi[w], semi[evaluate(v)]);
      bucket[semi[w]].push(w); ancestor[w] = par[w];
      const decided = bucket[par[w]].map(v => { const u = evaluate(v); idom[v] = semi[u] < semi[v] ? u : par[w]; return `${vertex[v]} → ${semi[u] < semi[v] ? `仮に ${vertex[u]}` : vertex[par[w]]}`; });
      bucket[par[w]] = [];
      hot = w; active = vertex[w];
      emit(`番号 ${w}（頂点 ${vertex[w]}）：semi = ${semi[w]}`, `入ってくる辺の始点 ${preds[w].map(v => vertex[v]).join(", ") || "なし"} について semi[eval(v)] の最小をとり、semi[${w}] = ${from} → ${semi[w]}。${w} を bucket[semi] に入れ、親 ${par[w]} と link します。` +
        (decided.length ? `bucket[${par[w]}] の頂点の idom を決めます（${decided.join("、")}）。` : `bucket[${par[w]}] は空です。`));
    }
    const fixed = [];
    for (let w = 1; w < count; w++) if (idom[w] !== semi[w]) { idom[w] = idom[idom[w]]; fixed.push(vertex[w]); }
    hot = -1; active = -1;
    emit("idom を番号の小さい順に確定する", `idom[w] ≠ semi[w] の頂点（${list(fixed)}）は idom[w] = idom[idom[w]] にします。小さい番号から決めるので、右辺はもう確定しています。`);
    idomV[r] = r;
    const children = range(0, n).map(() => []);
    for (let w = 1; w < count; w++) { const v = vertex[w], p = vertex[idom[w]]; idomV[v] = p; children[p].push(v); }
    let timer = 0;
    tinV[r] = timer++;
    for (const st = [[r, 0]]; st.length;) {
      const top = st[st.length - 1], v = top[0];
      if (top[1] === children[v].length) { toutV[v] = timer; st.pop(); }
      else { const u = children[v][top[1]++]; tinV[u] = timer++; st.push([u, 0]); }
    }
    phase = "tree";
    tree = {n, edges: range(0, n).filter(v => v !== r && idomV[v] >= 0).map(v => [idomV[v], v]), sub: range(0, n).map(v => (tinV[v] < 0 ? "届かない" : `${tinV[v]} / ${toutV[v]}`)), classes: range(0, n).map(v => (v === r ? "root" : ""))};
    emit("支配木と tin・tout", `idom = [${idomV.join(", ")}]（根は自分、届かない頂点は −1）。支配木を DFS して tin・tout を付けるので、dominates(u, v) は tin[u] ≤ tin[v] < tout[u] で O(1) に答えます。`);
    return {steps, answers: {}, result: {idom: idomV, tin: tinV, tout: toutV}};
  }

  // ---- 弦グラフ（chordal_graph。MCS と完全消去順序）----------------------------------------------
  function chordalGraph(input) {
    const g = readGraph(input, {kind: "undirected", maxM: 16, simple: true}), n = g.n;
    const near = range(0, n).map(v => []);
    for (const [u, v] of g.edges) { near[u].push(v); near[v].push(u); }
    near.forEach(row => row.sort((a, b) => a - b));
    const weight = Array(n).fill(0), position = Array(n).fill(-1), order = [], queue = range(0, n).map(v => [0, -v]);
    let active = -1, phase = "mcs", peo = null, color = Array(n).fill(-1), clique = [], violation = [-1, -1, -1], chromatic = 0, isChordal = true, hot = [];
    const {steps, emit} = recorder(() => {
      const sorted = queue.slice().sort((a, b) => b[0] - a[0] || b[1] - a[1]);
      const panels = [graphPanel(phase === "color" ? "グラフ（下は色）" : phase === "check" ? "グラフ（下は完全消去順序での位置）" : "グラフ（下は weight＝順に並べた隣接点の数）", g, {
        sub: range(0, n).map(v => (phase === "color" ? (color[v] >= 0 ? `色 ${color[v]}` : "") : phase === "check" ? `位置 ${position[v]}` : position[v] >= 0 ? `済 w${weight[v]}` : `w ${weight[v]}`)),
        classes: range(0, n).map(v => (clique.includes(v) && phase !== "mcs" ? "root" : "")), active: [active, ...hot]})];
      if (phase === "mcs") panels.push({title: "優先度付きキュー（(weight, −v) の大きい順。古い候補も残る）", strip: sorted.map(([w, x]) => `(${w}, ${-x})`), fresh: true, empty: "空です。"});
      panels.push({title: phase === "mcs" ? "取り出した順（最後に反転すると完全消去順序）" : "完全消去順序（左から消す）", strip: (peo || order).map(String), hot: [(peo || order).indexOf(active)].filter(i => i >= 0), empty: "まだありません。"});
      return {state: {perfect_elimination_order: (peo || []).slice(), maximum_clique: clique.slice(), color: color.slice(), chromatic_number: chromatic}, panels};
    });
    emit("全頂点を weight 0 で入れる", "MCS（最大濃度探索）：すでに並べた頂点との隣接数 weight が最大の頂点を次に選びます。同じなら番号の小さい頂点です。");
    while (queue.length) {
      let best = 0;
      for (let i = 1; i < queue.length; i++) if (queue[i][0] > queue[best][0] || (queue[i][0] === queue[best][0] && queue[i][1] > queue[best][1])) best = i;
      const [w, x] = queue.splice(best, 1)[0], v = -x;
      active = v;
      if (position[v] >= 0 || w !== weight[v]) { emit(`(${w}, ${v}) は古い候補：捨てる`, position[v] >= 0 ? `${v} はもう並べました。` : `weight[${v}] は ${weight[v]} に増えています。`); continue; }
      position[v] = order.length; order.push(v);
      const raised = near[v].filter(u => position[u] < 0);
      for (const u of raised) queue.push([++weight[u], -u]);
      hot = raised;
      emit(`${v} を ${order.length - 1} 番目に並べる`, `まだ並べていない隣接点 ${list(raised)} の weight を 1 増やし、新しい (weight, −v) をキューに入れます（古い組は取り出したときに捨てる）。`);
      hot = [];
    }
    peo = order.slice().reverse(); peo.forEach((v, i) => { position[v] = i; }); phase = "check"; active = -1;
    emit("取り出した順を反転する", `完全消去順序の候補は ${peo.join(" ")}。弦グラフなら、各頂点の「後ろの隣接点」は必ずクリークになります。`);
    for (const v of peo) {
      let parent = -1;
      const later = [];
      for (const u of near[v]) if (position[u] > position[v]) { later.push(u); if (parent < 0 || position[u] < position[parent]) parent = u; }
      active = v; hot = later;
      const bad = later.find(u => u !== parent && !near[parent].includes(u));
      if (bad !== undefined) {
        isChordal = false; violation = [v, parent, bad]; color = [];
        emit(`${v}：${parent} と ${bad} が隣接していない`, `後ろの隣接点 ${list(later)} がクリークではありません。弦のない閉路があるので弦グラフではありません。violation = {${violation.join(", ")}} を返して終わります（color は空、chromatic_number は 0）。`);
        hot = [];
        return {steps, answers: {}, result: {is_chordal: false, perfect_elimination_order: peo, violation, maximum_clique: clique}};
      }
      later.push(v);
      const grew = later.length > clique.length;
      if (grew) clique = later.slice();
      emit(`${v}：後ろの隣接点 ${list(later.slice(0, -1))} はクリーク`, `一番近い後ろの隣接点 ${parent < 0 ? "（なし）" : parent} と、ほかの後ろの隣接点が隣接していれば十分です（帰納的に残りも確かめ済み）。${grew ? `{${later.join(", ")}} が今までで最大のクリークです。` : ""}`);
      hot = [];
    }
    phase = "color"; color = Array(n).fill(-1);
    const used = Array(n).fill(-1);
    for (let i = n - 1; i >= 0; i--) {
      const v = peo[i];
      for (const u of near[v]) if (color[u] >= 0) used[color[u]] = v;
      let c = 0;
      while (c < n && used[c] === v) ++c;
      color[v] = c; chromatic = Math.max(chromatic, c + 1); active = v;
      emit(`${v} に色 ${c}`, `完全消去順序の逆順に、隣接点が使っていない最小の色を塗ります。弦グラフではこの貪欲法で最小の色数（= 最大クリークの大きさ ${clique.length}）になります。`);
    }
    active = -1;
    return {steps, answers: {}, result: {is_chordal: true, perfect_elimination_order: peo, maximum_clique: clique, color, chromatic_number: chromatic}};
  }

  // ---- 木幅 2 以下の木分解（tree_decomposition_width_2）---------------------------------------
  function treeDecompositionWidth2(input) {
    const g = readGraph(input, {kind: "undirected", maxM: 14, simple: true}), n = g.n;
    const neighbors = range(0, n).map(() => new Set()), fill = [];
    for (const [u, v] of g.edges) { neighbors[u].add(v); neighbors[v].add(u); }
    const sorted = s => [...s].sort((a, b) => a - b), queue = range(0, n).filter(v => neighbors[v].size <= 2);
    const bags = range(0, n).map(() => []), position = Array(n).fill(-1), order = [];
    let active = -1, forest = null;
    const {steps, emit} = recorder(() => {
      const left = range(0, n).filter(v => position[v] < 0), pairs = [];
      for (const u of left) for (const w of neighbors[u]) if (u < w) pairs.push([u, w]);
      const panels = [{title: "残っているグラフ（点線は消去で足した辺。下は残りの次数）", graph: {n, directed: false,
        edges: pairs.map(([u, w]) => [u, w, "", g.edges.some(([a, b]) => (a === u && b === w) || (a === w && b === u)) ? "" : "dashed"]),
        sub: range(0, n).map(v => (position[v] >= 0 ? `消去 ${position[v]}` : `次数 ${neighbors[v].size}`)), classes: range(0, n).map(v => (position[v] >= 0 ? "changed" : "")), active: [active], activeEdges: []}},
      {title: "キュー（次数 2 以下になった頂点。左が先頭）", strip: queue.map(String), fresh: true, empty: "空です。"}];
      if (forest) panels.push({title: "木分解の森（節点 v は bag v。親は bag の中で一番先に消した頂点）", tree: forest});
      panels.push({title: "bag（bag の番号 = 消去した頂点）", columns: ["bag", "中身"], rows: order.map(v => [v, bags[v].join(" ")])});
      return {state: {elimination_order: order.slice()}, panels};
    });
    emit("次数 2 以下の頂点をキューに入れる", "次数 2 以下の頂点を消していき、全部消せれば木幅 2 以下です。次数 2 の頂点を消すときは、隣接点の 2 つを辺で結びます（直列の縮約）。");
    while (queue.length) {
      const v = queue.shift();
      active = v;
      if (position[v] >= 0 || neighbors[v].size > 2) { emit(`${v} を飛ばす`, position[v] >= 0 ? `${v} はもう消しました。` : `${v} の次数は今 ${neighbors[v].size} です。`); continue; }
      position[v] = order.length; order.push(v);
      const near = sorted(neighbors[v]);
      bags[v] = [v, ...near];
      if (near.length === 2) { neighbors[near[0]].add(near[1]); neighbors[near[1]].add(near[0]); fill.push(near); }
      const pushed = [];
      for (const u of near) { neighbors[u].delete(v); if (neighbors[u].size <= 2) { queue.push(u); pushed.push(u); } }
      neighbors[v].clear();
      emit(`${v} を消す：bag {${bags[v].join(", ")}}`, `${near.length === 2 ? `隣接点 ${near[0]} と ${near[1]} を結んでから` : ""}${v} を除きます。次数 2 以下になった ${list(pushed)} をキューへ入れます（重複してもよく、取り出したときに確かめます）。`);
    }
    active = -1;
    if (order.length !== n) { emit(`消せない頂点が ${n - order.length} 個残った`, "残った頂点はどれも次数 3 以上なので、木幅は 3 以上です。nullopt を返します。"); return {steps, answers: {}, result: {result: "nullopt"}}; }
    const edges = [];
    for (let v = 0; v < n; v++) {
      let p = -1;
      for (const u of bags[v]) if (u !== v && (p < 0 || position[u] < position[p])) p = u;
      if (p >= 0) edges.push([p, v]);
    }
    forest = {n, edges, labels: range(0, n).map(v => `{${bags[v].join(",")}}`)};
    emit("bag を森でつなぐ", "bag v の中で、v 以外で一番先に消した頂点 p の bag を親にします（v を消したとき、残りの頂点はすべて p の bag に入るため）。bag の大きさは 3 以下なので、幅 2 以下の木分解です。");
    return {steps, answers: {}, result: {elimination_order: order, bags: bags.map(b => b.join(" ")), forest: edges.map(([p, v]) => `${v}−${p}`)}};
  }

  // ---- Incremental SCC --------------------------------------------------------------------------
  function incrementalScc(input) {
    const n = integer(input.n, 1, 8, "頂点数 n ");
    const ops = readOps(input, {add_edge: 2, component_count: 0, same: 2, components: 0}, 10);
    const component = range(0, n), forward = range(0, n).map(() => new Set()), reverse = range(0, n).map(() => new Set()), edges = [], answers = {};
    const sorted = s => [...s].sort((a, b) => a - b);
    let count = n, active = [], hotEdge = -1, groups = null;
    const reachable = (start, adjacencyRows) => {
      const seen = Array(n).fill(false), stack = [start];
      seen[start] = true;
      while (stack.length) { const v = stack.pop(); for (const u of sorted(adjacencyRows[v])) if (!seen[u]) { seen[u] = true; stack.push(u); } }
      return seen;
    };
    const {steps, emit} = recorder(() => ({
      state: {component: component.slice(), component_count: count},
      panels: [{title: "足した辺（下は代表 component_[v]）", graph: {n, directed: true, edges: edges.map(([u, v], id) => [u, v, `#${id}`, ""]),
        sub: range(0, n).map(v => `代表 ${component[v]}`), classes: range(0, n).map(v => (component[v] === v ? "root" : "")), active, activeEdges: hotEdge >= 0 ? [hotEdge] : []}},
      {title: "縮約 DAG（代表どうしの辺。forward_・reverse_ は std::set）", columns: ["代表", "forward_", "reverse_"],
        rows: range(0, n).filter(v => component[v] === v).map(v => [v, sorted(forward[v]).join(" ") || "—", sorted(reverse[v]).join(" ") || "—"])},
      ...(groups ? [{title: "components() の戻り値（成分の番号は縮約 DAG のトポロジカル順）", columns: ["成分", "頂点"], rows: groups.map((x, i) => [i, x.join(" ")])}] : [])]}));
    emit("IncrementalSCC(n) を作る", `頂点 ${n} 個がそれぞれ別の成分（代表は自分）です。縮約 DAG を代表どうしの辺で持ちます。`, -1);
    const vertex = (k, x, what) => integer(x, 0, n - 1, `${k + 1} 番目の操作の ${what} `);
    ops.forEach((op, k) => {
      const [name, ...a] = op;
      groups = null; hotEdge = -1; active = [];
      if (name === "component_count") { answers[k] = count; emit(`component_count() = ${count}`, "成分の数を返します。", k); return; }
      if (name === "same") { const x = vertex(k, a[0], "a"), y = vertex(k, a[1], "b"); answers[k] = component[x] === component[y]; active = [x, y]; emit(`same(${x}, ${y}) = ${answers[k]}`, `代表は ${component[x]} と ${component[y]} です。`, k); return; }
      if (name === "components") {
        const indegree = Array(n).fill(0), number = Array(n).fill(-1), queue = [];
        for (let v = 0; v < n; v++) if (component[v] === v) { indegree[v] = reverse[v].size; if (!indegree[v]) queue.push(v); }
        let id = 0;
        while (queue.length) { const v = queue.shift(); number[v] = id++; for (const u of sorted(forward[v])) if (--indegree[u] === 0) queue.push(u); }
        groups = range(0, count).map(() => []);
        for (let v = 0; v < n; v++) groups[number[component[v]]].push(v);
        answers[k] = groups.map(x => `{${x.join(" ")}}`).join(" ");
        emit("components()", "縮約 DAG を Kahn 法（代表の番号順にキューへ入れる）で並べ、その順に成分の番号を付けます。strongly_connected_components と同じく、番号はトポロジカル順です。", k);
        return;
      }
      const from = vertex(k, a[0], "from"), to = vertex(k, a[1], "to");
      edges.push([from, to]); hotEdge = edges.length - 1; active = [from, to];
      const x = component[from], y = component[to];
      if (x === y) { answers[k] = false; emit(`add_edge(${from}, ${to}) = false`, `両端は同じ成分（代表 ${x}）なので、成分は変わりません。辺は記録だけします。`, k); return; }
      const reach = reachable(y, forward);
      if (!reach[x]) {
        forward[x].add(y); reverse[y].add(x); answers[k] = false;
        emit(`add_edge(${from}, ${to}) = false`, `縮約 DAG で代表 ${y} から ${x} へ戻れないので閉路はできません。縮約 DAG に辺 ${x}→${y} を足すだけです。`, k);
        return;
      }
      const back = reachable(x, reverse), merged = range(0, n).filter(v => reach[v] && back[v]);
      for (const v of merged) if (v !== x) --count;
      for (let v = 0; v < n; v++) if (merged.includes(component[v])) component[v] = x;
      for (let v = 0; v < n; v++) { forward[v].clear(); reverse[v].clear(); }
      for (const [u0, v0] of edges) { const u = component[u0], v = component[v0]; if (u !== v) { forward[u].add(v); reverse[v].add(u); } }
      answers[k] = true; active = range(0, n).filter(v => component[v] === x);
      emit(`add_edge(${from}, ${to}) = true`, `代表 ${y} から前向きに届く代表 {${range(0, n).filter(v => reach[v]).join(", ")}} と、${x} へ後ろ向きに届く代表 {${range(0, n).filter(v => back[v]).join(", ")}} の共通部分 {${merged.join(", ")}} が新しい閉路に乗るので、代表 ${x} に併合します。縮約 DAG は全部の辺から作り直します。`, k);
    });
    return {steps, answers, result: {component, component_count: count}};
  }

  // ---- DAG の到達可能性（DAGReachability・dag_reachability）--------------------------------------
  function dagReachability(input) {
    const g = readGraph(input, {kind: "directed"}), n = g.n, adj = adjacency(g);
    const queries = input.queries || [];
    if (!Array.isArray(queries) || queries.length > 8) fail("問い合わせは 0〜8 個にしてください。");
    queries.forEach((q, i) => { if (!Array.isArray(q) || q.length !== 2) fail(`問い合わせの ${i + 1} 行目は「u v」にしてください。`); integer(q[0], 0, n - 1, `問い合わせの ${i + 1} 行目の u `); integer(q[1], 0, n - 1, `問い合わせの ${i + 1} 行目の v `); });
    const indegree = Array(n).fill(0), order = [], queue = [];
    for (const [, v] of g.edges) ++indegree[v];
    for (let v = 0; v < n; v++) if (!indegree[v]) queue.push(v);
    let active = -1, rows = null, batch = null, phase = "kahn";
    const {steps, emit} = recorder(() => {
      const panels = [graphPanel(phase === "kahn" ? "DAG（下は残りの入次数）" : "DAG（下はトポロジカル順での位置）", g, {sub: range(0, n).map(v => (phase === "kahn" ? `入 ${indegree[v]}` : `位置 ${order.indexOf(v)}`)), active: [active]})];
      if (phase === "kahn") panels.push({title: "キュー（左が先頭）", strip: queue.map(String), fresh: true, empty: "空です。"}, {title: "トポロジカル順", strip: order.map(String), empty: "まだありません。"});
      if (rows) panels.push({title: "DAGReachability の bit 行列（行 u が届く頂点 v に 1。自分自身にも 1）", grid: rows.map(r => r.map(x => (x === null ? "" : x ? 1 : 0))),
        rowLabels: range(0, n).map(u => `u=${u}`), colLabels: range(0, n).map(v => `v=${v}`), hot: active >= 0 && phase === "rows" ? range(0, n).map(v => [active, v]) : []});
      if (batch) panels.push({title: "dag_reachability：reach[v] の bit i は「問い合わせ i の始点から v へ届く」", grid: batch.map(r => r.map(x => (x ? 1 : 0))),
        rowLabels: range(0, n).map(v => `v=${v}`), colLabels: queries.map(([u, v], i) => `${i}: ${u}→${v}`), hot: active >= 0 && phase === "batch" ? queries.map((_, i) => [active, i]) : []});
      return {state: {order: order.slice()}, panels};
    });
    emit("入次数 0 の頂点をキューに入れる", "まずトポロジカル順を Kahn 法で求めます（どちらの関数も同じ順を使います）。");
    while (queue.length) {
      const v = queue.shift();
      order.push(v); active = v;
      const freed = [];
      for (const e of adj[v]) if (--indegree[e.to] === 0) { queue.push(e.to); freed.push(e.to); }
      emit(`${v} を取り出す`, `出る辺の先の入次数を 1 減らし、0 になった ${list(freed)} をキューへ入れます。`);
    }
    active = -1;
    if (order.length !== n) { emit("閉路があって並べられない", `並べられたのは ${order.length} / ${n} 頂点です。C++ は invalid_argument（graph is not a DAG）を投げます。`); return {steps, answers: {}, result: {result: "invalid_argument（DAG ではない）"}}; }
    phase = "rows"; rows = range(0, n).map(() => Array(n).fill(null));
    emit("DAGReachability：逆トポロジカル順に bit 行を作る", `順は ${order.slice().reverse().join(" ")}。後ろの頂点から作るので、辺の先の行はもう完成しています。`);
    for (let i = n - 1; i >= 0; i--) {
      const v = order[i];
      rows[v] = Array(n).fill(false); rows[v][v] = true;
      for (const e of adj[v]) for (let x = 0; x < n; x++) rows[v][x] = rows[v][x] || rows[e.to][x];
      active = v;
      emit(`行 ${v} = {${v}} ∪ ${adj[v].length ? adj[v].map(e => `行 ${e.to}`).join(" ∪ ") : "（出る辺なし）"}`, `reach_[${v}] に自分の bit を立て、出る辺の先の行を 64 bit ずつ OR します。全体で O(V (V + E) / 64) 時間・V² bit の領域です。`);
    }
    const matrix = rows.map(r => r.map(x => (x ? 1 : 0)).join(""));
    if (!queries.length) { active = -1; emit("問い合わせはない", "reachable(u, v) は行 u の bit v を読むだけです。"); return {steps, answers: {}, result: {matrix}}; }
    phase = "batch"; batch = range(0, n).map(() => Array(queries.length).fill(false));
    queries.forEach(([u], i) => { batch[u][i] = true; });
    active = -1;
    emit("dag_reachability：問い合わせ i の始点に bit i を立てる", "行列を作らず、問い合わせを 64 個ずつまとめて、トポロジカル順に bit を辺の先へ流します。領域は O(V) です。");
    for (const v of order) {
      for (const e of adj[v]) for (let i = 0; i < queries.length; i++) batch[e.to][i] = batch[e.to][i] || batch[v][i];
      active = v;
      emit(`${v} の bit を辺の先へ流す`, adj[v].length ? `reach[${adj[v].map(e => e.to).join("], reach[")}] |= reach[${v}]。` : `${v} から出る辺はありません。`);
    }
    const answers = queries.map(([u, v], i) => batch[v][i]);
    active = -1;
    emit("答えを読む", `問い合わせ i の答えは reach[v_i] の bit i です：${queries.map(([u, v], i) => `${u}→${v} は ${answers[i]}`).join("、")}。行列の行 u の bit v と同じ値です。`);
    return {steps, answers: {}, result: {matrix, reachable: answers}};
  }

  // ---- SPQR Tree（分離対の全探索版）----------------------------------------------------------------
  function spqrTree(input) {
    const g = readGraph(input, {kind: "undirected", maxN: 6, maxM: 9, noLoops: true}), n = g.n, m = g.edges.length, adj = adjacency(g);
    const edgeName = e => (e.original >= 0 ? `#${e.original}` : `v${e.virtual}`) + `(${e.from}−${e.to})`;
    let nodes = [], work = [], current = [], pair = [], tree = null, merged = null;
    const {steps, emit} = recorder(() => {
      const inCurrent = new Set(current.filter(e => e.original >= 0).map(e => e.original)), virtuals = current.filter(e => e.original < 0);
      const panels = [graphPanel("グラフ（太線はいま分ける辺の集まり、点線は仮想辺。図の外の仮想辺は分けた先の集まりにある）", g, {mark: [...inCurrent],
        extra: virtuals.map(e => [e.from, e.to, `v${e.virtual}`, "dashed mark"]), active: pair})];
      if (tree) panels.push({title: "SPQR 木（仮想辺の対でつながるノード。S は閉路、P は並列、R は 3 連結、Q は辺 1 本）", tree});
      panels.push({title: tree ? "ノード（併合後。twin は同じ仮想辺を持つ相手のノード）" : "できたノード", columns: ["ノード", "種類", "辺"],
        rows: (merged || nodes).map((x, i) => [i, x.kind, x.edges.map(e => edgeName(e) + (e.twinNode >= 0 ? `→N${e.twinNode}` : "")).join(" ")])});
      if (!tree) panels.push({title: "これから分ける辺の集まり（work。右が上）", columns: ["位置", "辺"], rows: work.map((w, i) => [i, w.map(edgeName).join(" ")])});
      return {state: {nodes: (merged || nodes).map(x => x.kind).join(" "), work: work.length}, panels};
    });
    const none = (title, detail) => { emit(title, detail); return {steps, answers: {}, result: {result: "nullopt"}}; };
    if (n < 2 || m === 0) return none("頂点が 2 個未満か、辺がない", "SPQR 木は 2 重頂点連結なグラフ（頂点 2 個以上、辺 1 本以上）に作ります。nullopt を返します。");
    for (let removed = -1; removed < n; removed++) {
      const start = removed === 0 ? 1 : 0, seen = Array(n).fill(false), queue = [start];
      seen[start] = true;
      for (let i = 0; i < queue.length; i++) for (const e of adj[queue[i]]) if (e.to !== removed && !seen[e.to]) { seen[e.to] = true; queue.push(e.to); }
      if (queue.length !== n - (removed >= 0 ? 1 : 0)) return none(removed < 0 ? "連結でない" : `頂点 ${removed} は関節点`, removed < 0 ? "グラフが連結ではありません。nullopt を返します。" : `頂点 ${removed} を除くと連結でなくなります。2 重頂点連結ではないので nullopt を返します。`);
    }
    let virtualCount = 0;
    work = [g.edges.map(([u, v], id) => ({from: u, to: v, original: id, virtual: -1, twinNode: -1, twinEdge: -1}))];
    emit("全部の辺を 1 つの集まりにする", "2 重頂点連結であることを、頂点を 1 つずつ除いた BFS で確かめました。辺の集まりを work に積み、取り出しては分離対で 2 つ以上に分けていきます。");
    while (work.length) {
      const edges = work.pop(), degree = Array(n).fill(0);
      for (const e of edges) { ++degree[e.from]; ++degree[e.to]; }
      const vertices = range(0, n).filter(v => degree[v]);
      current = edges; pair = [];
      const leaf = (kind, why) => { nodes.push({kind, edges}); emit(`${kind} ノード N${nodes.length - 1}`, why); };
      if (edges.length === 1) { leaf("Q", "辺 1 本だけの集まりは Q ノードです（入力が辺 1 本のときだけ現れます）。"); continue; }
      if (vertices.length === 2) { leaf("P", `頂点が ${vertices.join(" と ")} の 2 個だけなので、平行な辺の束（P ノード）です。`); continue; }
      if (vertices.every(v => degree[v] === 2)) { leaf("S", "どの頂点も次数 2 なので閉路（S ノード）です。"); continue; }
      let split = false;
      for (const u of vertices) {
        if (split) break;
        for (const v of vertices) {
          if (u >= v) continue;
          const near = range(0, n).map(() => []);
          for (const e of edges) if (e.from !== u && e.from !== v && e.to !== u && e.to !== v) { near[e.from].push(e.to); near[e.to].push(e.from); }
          const component = Array(n).fill(-1);
          let count = 0;
          for (const s of vertices) {
            if (s === u || s === v || component[s] >= 0) continue;
            const queue = [s]; component[s] = count;
            for (let j = 0; j < queue.length; j++) for (const w of near[queue[j]]) if (component[w] < 0) { component[w] = count; queue.push(w); }
            ++count;
          }
          const parts = range(0, count).map(() => []);
          for (const e of edges) {
            if ((e.from === u && e.to === v) || (e.from === v && e.to === u)) parts.push([e]);
            else { const w = e.from === u || e.from === v ? e.to : e.from; parts[component[w]].push(e); }
          }
          if (parts.length < 2 || (parts.length === 2 && (parts[0].length < 2 || parts[1].length < 2))) continue;
          split = true; pair = [u, v];
          if (parts.length === 2) {
            const id = virtualCount++;
            for (const p of parts) { p.push({from: u, to: v, original: -1, virtual: id, twinNode: -1, twinEdge: -1}); work.push(p); }
            emit(`分離対 {${u}, ${v}} で 2 つに分ける`, `${u} と ${v} を除くと残りが 2 つに分かれます。両方に仮想辺 v${id}（${u}−${v}）を足して work に積みます。`);
          } else {
            const parallel = [], made = [];
            for (const p of parts) {
              if (p.length === 1) parallel.push(p[0]);
              else { const id = virtualCount++, ve = {from: u, to: v, original: -1, virtual: id, twinNode: -1, twinEdge: -1}; parallel.push(ve); p.push(ve); work.push(p); made.push(`v${id}`); }
            }
            nodes.push({kind: "P", edges: parallel});
            emit(`分離対 {${u}, ${v}} で ${parts.length} つに分ける`, `3 つ以上に分かれるので、${u}−${v} の辺と仮想辺（${list(made)}）を束ねた P ノード N${nodes.length - 1} を作り、2 辺以上の集まりは仮想辺を足して work に積みます。`);
          }
          break;
        }
      }
      if (!split) { nodes.push({kind: "R", edges}); emit(`R ノード N${nodes.length - 1}`, "どの 2 頂点を除いても、残りが 2 つ以上に分かれません（3 連結）。R ノードです。"); }
    }
    current = []; pair = [];
    const count = nodes.length, parent = range(0, count), locations = range(0, virtualCount).map(() => []);
    const rootOf = v => { while (v !== parent[v]) { parent[v] = parent[parent[v]]; v = parent[v]; } return v; };
    nodes.forEach((x, v) => x.edges.forEach((e, j) => { if (e.virtual >= 0) locations[e.virtual].push([v, j]); }));
    const erased = Array(virtualCount).fill(false), joins = [];
    for (let id = 0; id < virtualCount; id++) {
      const [[a], [b]] = locations[id], kind = nodes[a].kind;
      if (kind === nodes[b].kind && (kind === "S" || kind === "P")) { parent[rootOf(a)] = rootOf(b); erased[id] = true; joins.push(`N${a} と N${b}（${kind}、v${id}）`); }
    }
    const out = [], index = Array(count).fill(-1);
    for (let v = 0; v < count; v++) {
      const p = rootOf(v);
      if (index[p] < 0) { index[p] = out.length; out.push({kind: nodes[v].kind, edges: []}); }
      for (const e of nodes[v].edges) if (e.virtual < 0 || !erased[e.virtual]) out[index[p]].edges.push({...e});
    }
    const twins = range(0, virtualCount).map(() => []), treeEdges = [];
    out.forEach((x, v) => x.edges.forEach((e, j) => { if (e.original < 0) twins[e.virtual].push([v, j]); }));
    for (const x of twins) if (x.length) {
      const [[a, i], [b, j]] = x;
      Object.assign(out[a].edges[i], {twinNode: b, twinEdge: j}); Object.assign(out[b].edges[j], {twinNode: a, twinEdge: i}); treeEdges.push([a, b]);
    }
    merged = out;
    tree = {n: out.length, edges: rooted(out.length, treeEdges), labels: out.map((x, i) => `${x.kind}${i}`)};
    emit("S−S・P−P を併合して SPQR 木にする", `${joins.length ? `仮想辺でつながる同じ種類の S どうし・P どうしを 1 つにします（${joins.join("、")}）。` : "併合する S−S・P−P の組はありません。"}残った仮想辺の対（twin）を木の辺にします。ノード ${out.length} 個・木の辺 ${treeEdges.length} 本です。`);
    const location = Array(m).fill(null);
    out.forEach((x, v) => x.edges.forEach((e, j) => { if (e.original >= 0) location[e.original] = [v, j]; }));
    return {steps, answers: {}, result: {nodes: out.length, tree_edges: treeEdges.length, kinds: out.map(x => x.kind).join(" ")},
      raw: {nodes: out.map(x => ({kind: x.kind, edges: x.edges.map(e => [e.from, e.to, e.original, e.virtual, e.twinNode, e.twinEdge])})), original_location: location, tree: treeEdges}};
  }

  // ---- 木分解（minimum_tree_decomposition・greedy_tree_decomposition）------------------------------
  function treeDecomposition(input) {
    const g = readGraph(input, {kind: "undirected", maxN: 7, maxM: 14}), n = g.n;
    const method = input.method === "greedy" ? "greedy" : input.method === "minimum" ? "minimum" : fail("方法は minimum か greedy を選んでください。");
    const a = range(0, n).map(() => Array(n).fill(false));
    for (const [u, v] of g.edges) if (u !== v) a[u][v] = a[v][u] = true;
    const setText = mask => `{${range(0, n).filter(v => mask >> v & 1).join(",")}}`;
    let order = [], fills = [], bags = [], active = -1, hot = [], table = null, forest = null, width = -1, gone = [];
    const {steps, emit} = recorder(() => {
      const panels = [graphPanel("グラフ（点線は消去で足した辺。下は消去した順）", g, {extra: fills.map(([u, v]) => [u, v, "", "dashed"]),
        sub: range(0, n).map(v => (order.indexOf(v) >= 0 && (forest || method === "greedy" || bags.length) ? `消去 ${order.indexOf(v)}` : "")), classes: range(0, n).map(v => (gone.includes(v) ? "changed" : "")), active: [active, ...hot]})];
      if (table) panels.push(table);
      if (forest) panels.push({title: "木分解の森（節点 v は bag v。親は bag の中で一番先に消す頂点）", tree: forest});
      if (bags.length) panels.push({title: "bag（bag の番号 = 元の頂点）", columns: ["bag", "中身"], rows: order.filter(v => bags[v]).map(v => [v, bags[v].join(" ")])});
      return {state: {elimination_order: order.slice(), width}, panels};
    });
    if (method === "minimum") {
      const size = 1 << n, dp = Array(size).fill(255), last = Array(size).fill(255), nb = range(0, n).map(v => range(0, n).reduce((x, u) => x | (a[v][u] ? 1 << u : 0), 0));
      dp[0] = 0;
      for (let s = 0; s < size; s++) for (let v = 0; v < n; v++) {
        if (s >> v & 1) continue;
        let reached = 1 << v, front = nb[v] & s, boundary = nb[v] & ~s;
        while (front) {
          const u = 31 - Math.clz32(front & -front);
          front &= front - 1;
          if (reached >> u & 1) continue;
          reached |= 1 << u; boundary |= nb[u] & ~s; front |= nb[u] & s & ~reached;
        }
        boundary &= (size - 1) ^ (1 << v);
        let bits = 0;
        for (let x = boundary; x; x &= x - 1) ++bits;
        const w = Math.max(dp[s], bits), next = s | 1 << v;
        if (w < dp[next]) { dp[next] = w; last[next] = v; }
      }
      emit("頂点の集合 S ごとの DP", `dp[S] は「S の頂点を先に消すときの bag の大きさ − 1 の最大」の最小です。S に v を足すとき、v から S の中だけを通って届く S の外の頂点の数（v の bag の大きさ − 1）を数えます。n = ${n} なので 2^${n} = ${size} 個の集合です。`);
      for (let k = 1; k <= n; k++) {
        const masks = range(0, size).filter(s => { let c = 0; for (let x = s; x; x &= x - 1) ++c; return c === k; });
        table = {title: `大きさ ${k} の集合 S（last は最後に足した頂点）`, columns: ["S", "dp[S]", "last[S]"], rows: masks.map(s => [setText(s), dp[s], last[s]])};
        emit(`|S| = ${k} の dp`, `集合を番号の順に、足す頂点 v も番号の順に試し、より小さい幅のときだけ書き換えます（同じ幅なら先に見つけたものを残す）。`);
      }
      for (let s = size - 1; s;) { const v = last[s]; order.push(v); s ^= 1 << v; }
      order.reverse(); table = null;
      emit(`木幅 ${dp[size - 1]}：消去順を復元`, `全体の集合から last をたどり、反転した ${order.join(" ")} が消去順です。`);
    } else {
      const b = a.map(r => r.slice()), alive = Array(n).fill(true);
      for (let step = 0; step < n; step++) {
        let best = -1, bestFill = 0, bestDegree = 0;
        const rows = [];
        for (let v = 0; v < n; v++) {
          if (!alive[v]) continue;
          let degree = 0, fill = 0;
          for (let u = 0; u < n; u++) if (alive[u] && b[v][u]) { ++degree; for (let w = 0; w < u; w++) if (alive[w] && b[v][w] && !b[u][w]) ++fill; }
          rows.push([v, fill, degree]);
          if (best < 0 || fill < bestFill || (fill === bestFill && degree < bestDegree)) { best = v; bestFill = fill; bestDegree = degree; }
        }
        const added = [];
        for (let u = 0; u < n; u++) if (alive[u] && b[best][u]) for (let w = 0; w < n; w++) if (alive[w] && b[best][w] && u !== w) { if (!b[u][w] && u < w) added.push([u, w]); b[u][w] = true; }
        alive[best] = false; order.push(best); gone.push(best); fills.push(...added); active = best;
        table = {title: "残っている頂点（fill は消すと足す辺の数）", columns: ["頂点", "fill", "次数"], rows, hot: [rows.findIndex(r => r[0] === best)]};
        emit(`${best} を消す（fill ${bestFill}、次数 ${bestDegree}）`, `fill が最小、同じなら次数が最小、それも同じなら番号の小さい頂点を選びます。残った隣接点どうしを結んでから消します${added.length ? `（${added.map(([u, w]) => `${u}−${w}`).join("、")} を足す）` : ""}。`);
      }
      table = null; fills = []; gone = []; active = -1;
    }
    const b = a.map(r => r.slice()), alive = Array(n).fill(true), position = Array(n).fill(0);
    order.forEach((v, i) => { position[v] = i; });
    bags = Array(n).fill(null);
    const edges = [];
    for (const v of order) {
      const bag = [v];
      let parent = -1;
      for (let u = 0; u < n; u++) if (alive[u] && b[v][u]) { bag.push(u); if (parent < 0 || position[u] < position[parent]) parent = u; }
      width = Math.max(width, bag.length - 1);
      if (parent >= 0) edges.push([parent, v]);
      const added = [];
      for (const u of bag) for (const w of bag) if (u !== w) { if (!b[u][w] && u < w) added.push([u, w]); b[u][w] = true; }
      alive[v] = false; bags[v] = bag; fills.push(...added); gone.push(v); active = v; hot = bag.slice(1);
      emit(`bag ${v} = {${bag.join(", ")}}`, `${v} とまだ消していない隣接点で bag を作り、bag の中を全部結びます${added.length ? `（${added.map(([u, w]) => `${u}−${w}`).join("、")} を足す）` : ""}。親は bag の中で一番先に消す頂点 ${parent < 0 ? "（なし。森の根）" : parent} です。幅は ${width}。`);
    }
    active = -1; hot = [];
    forest = {n, edges, labels: range(0, n).map(v => `{${bags[v].join(",")}}`)};
    emit(`width = ${width}（${method === "minimum" ? "最小。optimal = true" : "上界。optimal = false"}）`, method === "minimum" ? "厳密な DP の消去順で作ったので、この幅が木幅です。" : "min-fill の貪欲法なので、木幅以上の値です（最小とは限りません）。");
    return {steps, answers: {}, result: {width, optimal: method === "minimum", elimination_order: order, bags: n ? range(0, n).map(v => bags[v].join(" ")) : [], forest: edges.map(([p, v]) => `${v}−${p}`)}};
  }

  // ---- Cograph の標準形（cograph_canonical_form）-------------------------------------------------
  function cographCanonicalForm(input) {
    const g = readGraph(input, {kind: "undirected", maxN: 7, maxM: 21, simple: true}), n = g.n;
    let colors = input.colors || [];
    if (!Array.isArray(colors)) fail("色は空白で区切った整数にしてください。");
    if (!colors.length) colors = Array(n).fill(0);
    if (colors.length !== n) fail(`色は頂点の数（${n} 個）だけ並べるか、空にしてください（C++ は invalid_argument を投げます）。`);
    colors.forEach((c, i) => integer(c, -99, 99, `頂点 ${i} の色 `));
    const a = range(0, n).map(() => Array(n).fill(false));
    for (const [u, v] of g.edges) a[u][v] = a[v][u] = true;
    const cotree = [], codes = [];
    let hot = [], focus = [];
    const {steps, emit} = recorder(() => {
      const childEdges = [];
      cotree.forEach((x, id) => x.children.forEach(c => childEdges.push([id, c])));
      return {state: {cotree: cotree.length}, panels: [
        graphPanel("グラフ（いま分ける頂点の集合を強調。下は色）", g, {sub: colors.map(c => `色 ${c}`), active: focus}),
        {title: "できた cotree（U は非連結な和、J は結合。葉は頂点と色）", tree: {n: cotree.length, edges: childEdges, labels: cotree.map(x => (x.kind === "leaf" ? `${x.vertex}:L${colors[x.vertex]}` : x.kind === "union" ? "U" : "J"))}, active: hot, empty: "まだありません。"},
        {title: "ノードの code（子は code の辞書順に並べる）", columns: ["ノード", "種類", "code"], rows: cotree.map((x, i) => [i, x.kind === "leaf" ? `葉 ${x.vertex}` : x.kind === "union" ? "U（和）" : "J（結合）", codes[i]]), hot}]};
    });
    if (!n) { emit("頂点がない", "頂点数 0 なら code = \"E\" です。"); return {steps, answers: {}, result: {code: "E", vertex_order: []}}; }
    const solve = vertices => {
      focus = vertices.slice();
      if (vertices.length === 1) {
        const v = vertices[0], id = cotree.length;
        cotree.push({kind: "leaf", vertex: v, children: []}); codes.push(`L${colors[v]};`); hot = [id];
        emit(`葉 ${v}`, `頂点 1 個の集合は葉です。code = "L${colors[v]};"（色を入れるので、色付きの同型判定にも使えます）。`);
        return id;
      }
      for (let complement = 0; complement < 2; complement++) {
        const seen = Array(n).fill(false), components = [];
        for (const start of vertices) {
          if (seen[start]) continue;
          const c = [start];
          seen[start] = true;
          for (let i = 0; i < c.length; i++) for (const u of vertices) if (!seen[u] && a[c[i]][u] !== !!complement) { seen[u] = true; c.push(u); }
          components.push(c);
        }
        if (components.length > 1) {
          hot = [];
          emit(`{${vertices.join(", ")}}：${complement ? "補グラフ" : "グラフ"}で ${components.length} つに分かれる`, `${complement ? "グラフでは連結ですが、補グラフでは" : "グラフで"} ${components.map(c => `{${c.join(", ")}}`).join("・")} に分かれるので、${complement ? "J（結合：成分どうしの頂点はすべて隣接）" : "U（非連結な和）"}のノードを作ります。各成分を先に分解します。`);
          const children = [];
          for (const c of components) { const child = solve(c); if (child < 0) return -1; children.push(child); }
          children.sort((x, y) => (codes[x] < codes[y] ? -1 : codes[x] > codes[y] ? 1 : 0));
          const code = (complement ? "J(" : "U(") + children.map(id => codes[id]).join("") + ")", id = cotree.length;
          cotree.push({kind: complement ? "join" : "union", vertex: -1, children}); codes.push(code); hot = [id, ...children]; focus = vertices.slice();
          emit(`${complement ? "J" : "U"} ノード ${id}：code = ${code}`, `子の code を辞書順に並べてつなげます。頂点の番号によらない形になるので、同型な cograph は同じ code になります。`);
          return id;
        }
      }
      hot = [];
      emit(`{${vertices.join(", ")}} はグラフでも補グラフでも連結`, "cograph なら、2 頂点以上の集合はグラフか補グラフのどちらかで必ず非連結です。どちらでも連結なので cograph ではありません（P4 を含みます）。nullopt を返します。");
      return -1;
    };
    const rootId = solve(range(0, n));
    if (rootId < 0) return {steps, answers: {}, result: {code: "nullopt"}};
    const order = [];
    for (const stack = [rootId]; stack.length;) { const x = cotree[stack.pop()]; if (x.vertex >= 0) order.push(x.vertex); else for (let i = x.children.length - 1; i >= 0; i--) stack.push(x.children[i]); }
    hot = [rootId]; focus = [];
    emit(`code = ${codes[rootId]}`, `根の code が標準形です。cotree を子の順に DFS した葉の順 vertex_order = ${order.join(" ")} で、同じ code の 2 つの cograph の頂点を対応させられます。`);
    return {steps, answers: {}, result: {code: codes[rootId], vertex_order: order}, raw: {cotree: cotree.map(x => [x.kind, x.vertex, x.children]), root: rootId}};
  }

  const MODELS = {block_cut_tree: blockCutTree, two_sat: twoSat, eulerian_trail: eulerianTrail, st_numbering: stNumbering, unicyclic_decomposition: unicyclicDecomposition,
    cactus_decomposition: cactusDecomposition, three_edge_connected_components: threeEdgeConnectedComponents, dominator_tree: dominatorTree, chordal_graph: chordalGraph,
    tree_decomposition_width_2: treeDecompositionWidth2, incremental_scc: incrementalScc, dag_reachability: dagReachability, spqr_tree: spqrTree,
    tree_decomposition: treeDecomposition, cograph_canonical_form: cographCanonicalForm};
  function run(id, input) {
    if (!MODELS[id]) fail(`未知の図解 ${id}`);
    return MODELS[id](clone(input));
  }
  const api = {ids: Object.keys(MODELS), run, readGraph, adjacency, lowLink, kosaraju, cactusCore, dsu};
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.GraphConnectivityVariants = api;
})(typeof globalThis === "object" ? globalThis : this);
