// フロー・マッチング（graph_flow）のうち、旧ページから移した図解の教材用モデル。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ graph_flow/*.hpp の C++ と同じ手順・返り値で動かす
// （隣接リストの順、キュー・優先度付きキューの取り出し順、同じ値のときの選び方、多重辺・自己ループの扱いまで C++ に合わせる）。
//
//   GraphFlowVariants.run(id, input) → {steps, answers, result}
//   step = {title, detail, op（-1 は構築・初期状態）, state（C++ のメンバー名 → 値。変化の欄に出す）, panels（図の部品）}
//   panel = {title, place?: "figure" | "details", hot?, fresh?} と、次のどれか 1 つ
//     graph: {n, directed, edges: [[u, v, 文字, class]], labels?, sub?, top?, classes?, active?, activeEdges?, columns?}
//     tree: {n, edges: [[親, 子]], labels?, sub?, classes?}（active は panel.active）  table: {columns, rows}  strip: {strip: [...]}  grid: {grid, rowLabels, colLabels}
// 入力は app.js の欄と同じ形。誤った入力は例外にする。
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
  const bits = xs => xs.map(x => (x ? 1 : 0)).join("");

  // ---- 入力 -----------------------------------------------------------------------------
  function rowsOf(input, key, maxM, width, what) {
    const rows = input[key] || [];
    if (!Array.isArray(rows) || rows.length > maxM) fail(`${what}は 0〜${maxM} 本にしてください。`);
    return rows.map((row, i) => {
      if (!Array.isArray(row) || row.length !== width.length || row.some(x => !Number.isInteger(x))) fail(`${what}の ${i + 1} 行目は「${width.join(" ")}」の ${width.length} 個の整数にしてください。`);
      return row.slice();
    });
  }
  // 有向のフロー網：n、始点・終点、辺 [u, v, 容量]
  function readNetwork(input, {minN = 2, maxN = 7, maxM = 12, capHi = 99} = {}) {
    const n = integer(input.n, minN, maxN, "頂点数 n ");
    const source = integer(input.source, 0, n - 1, "始点 source "), sink = integer(input.sink, 0, n - 1, "終点 sink ");
    if (source === sink) fail("始点と終点は別の頂点にしてください（C++ は assert で止まります）。");
    const edges = rowsOf(input, "edges", maxM, ["u", "v", "容量"], "辺");
    edges.forEach(([u, v, c], i) => {
      if (u < 0 || u >= n || v < 0 || v >= n) fail(`辺の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      if (c < 0) fail(`辺の ${i + 1} 行目：容量は 0 以上にしてください（C++ は負の容量で invalid_argument を投げます）。`);
      integer(c, 0, capHi, `辺の ${i + 1} 行目の容量 `);
    });
    return {n, source, sink, edges};
  }
  // 無向の重み付きグラフ：n、辺 [u, v, 重み]
  function readUndirected(input, {minN = 0, maxN = 7, maxM = 12, lo = 0, hi = 99, what = "容量", negative = "負の容量"} = {}) {
    const n = integer(input.n, minN, maxN, "頂点数 n ");
    const edges = rowsOf(input, "edges", maxM, ["u", "v", what], "辺");
    if (edges.length && !n) fail("頂点がないので辺は置けません。");
    edges.forEach(([u, v, c], i) => {
      if (u < 0 || u >= n || v < 0 || v >= n) fail(`辺の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      if (c < 0 && lo >= 0) fail(`辺の ${i + 1} 行目：${negative}は置けません（C++ は invalid_argument を投げます）。`);
      integer(c, lo, hi, `辺の ${i + 1} 行目の${what} `);
    });
    return {n, edges};
  }
  // 二部グラフ：左 left 個・右 right 個（別々の番号）、辺 [左, 右(, 値)]
  function readBipartite(input, {maxSide = 6, maxM = 12, extra = null} = {}) {
    const left = integer(input.left, 0, maxSide, "左の頂点数 "), right = integer(input.right, 0, maxSide, "右の頂点数 ");
    const width = extra ? ["左", "右", extra.name] : ["左", "右"];
    const edges = rowsOf(input, "edges", maxM, width, "辺");
    edges.forEach((e, i) => {
      if (e[0] < 0 || e[0] >= left || e[1] < 0 || e[1] >= right) fail(`辺の ${i + 1} 行目：左は 0〜${left - 1}、右は 0〜${right - 1} にしてください（C++ は例外か assert で止まります）。`);
      if (extra) extra.check(e[2], i);
    });
    return {left, right, edges};
  }
  // 頂点の値の列（balance など）
  function readValues(input, key, n, lo, hi, name) {
    const xs = input[key] || [];
    if (!Array.isArray(xs) || xs.length !== n) fail(`${name}は頂点の数（${n} 個）だけ並べてください。`);
    return xs.map((x, i) => integer(x, lo, hi, `${name}の ${i} 番目 `));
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
  function graphPanel(title, g, {label = (e, id) => `#${id}`, mark = [], dashed = [], hidden = [], sub, top, classes, labels, active = [], activeEdges = [], extra = [], columns} = {}) {
    const m = new Set(mark), d = new Set(dashed), x = new Set(hidden);
    return {title, graph: {n: g.n, directed: g.directed, labels, columns,
      edges: [...g.edges.map((e, id) => [e[0], e[1], label(e, id), x.has(id) ? "hidden" : [m.has(id) ? "mark" : "", d.has(id) ? "dashed" : ""].filter(Boolean).join(" ")]), ...extra],
      sub, top, classes, active: active.filter(v => v >= 0), activeEdges: activeEdges.filter(e => e >= 0)}};
  }
  // フロー網の列：始点から（向きを無視して）辺をたどった距離ごとに並べ、終点は最後の列に置く
  function layers(n, edges, source, sink) {
    const adj = range(0, n).map(() => []), dist = Array(n).fill(-1);
    for (const [u, v] of edges) { adj[u].push(v); adj[v].push(u); }
    dist[source] = 0;
    for (const queue = [source]; queue.length;) { const v = queue.shift(); for (const u of adj[v]) if (dist[u] < 0) { dist[u] = dist[v] + 1; queue.push(u); } }
    const cols = [];
    for (let v = 0; v < n; v++) if (v !== sink && dist[v] >= 0) (cols[dist[v]] = cols[dist[v]] || []).push(v);
    const out = cols.filter(Boolean), lost = range(0, n).filter(v => v !== sink && dist[v] < 0);
    if (lost.length) out.push(lost);
    out.push([sink]);
    return out;
  }
  const bipartiteLabels = (left, right) => [...range(0, left).map(u => `L${u}`), ...range(0, right).map(v => `R${v}`)];
  const bipartiteColumns = (left, right) => [range(0, left), range(left, left + right)];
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
  // graph_flow/dinic.hpp。onPath(path, pushed) は増加路を 1 本流すたびに呼ぶ（図のため）
  class Dinic {
    constructor(n) { this.adj = range(0, n).map(() => []); this.arcs = []; }
    size() { return this.adj.length; }
    edgeCount() { return this.arcs.length >> 1; }
    addEdge(from, to, capacity) {
      const id = this.edgeCount(), arc = this.arcs.length;
      this.arcs.push({to, residual: capacity}, {to: from, residual: 0});
      this.adj[from].push(arc); this.adj[to].push(arc ^ 1);
      return id;
    }
    getEdge(id) {
      const f = this.arcs[2 * id], r = this.arcs[2 * id + 1];
      return {from: r.to, to: f.to, capacity: f.residual + r.residual, flow: r.residual};
    }
    maxFlow(s, t, limit = Infinity, onPath = null) {
      const n = this.size(), level = Array(n), next = Array(n);
      let total = 0;
      while (total < limit) {
        level.fill(-1); level[s] = 0;
        for (const queue = [s], h = {i: 0}; h.i < queue.length; h.i++) {
          const v = queue[h.i];
          for (const id of this.adj[v]) { const e = this.arcs[id]; if (e.residual > 0 && level[e.to] === -1) { level[e.to] = level[v] + 1; queue.push(e.to); } }
        }
        if (level[t] === -1) break;
        next.fill(0);
        while (total < limit) {
          const vertices = [s], path = [], bottleneck = [limit - total];
          let pushed = 0;
          while (vertices.length) {
            const v = vertices[vertices.length - 1];
            if (v === t) {
              pushed = bottleneck[bottleneck.length - 1];
              for (const id of path) { this.arcs[id].residual -= pushed; this.arcs[id ^ 1].residual += pushed; }
              if (onPath) onPath(path.slice(), pushed, level.slice());
              break;
            }
            while (next[v] < this.adj[v].length) { const e = this.arcs[this.adj[v][next[v]]]; if (e.residual > 0 && level[e.to] === level[v] + 1) break; ++next[v]; }
            if (next[v] === this.adj[v].length) {
              level[v] = -1; vertices.pop(); bottleneck.pop();
              if (path.length) { path.pop(); ++next[vertices[vertices.length - 1]]; }
            } else {
              const id = this.adj[v][next[v]];
              path.push(id); vertices.push(this.arcs[id].to);
              bottleneck.push(Math.min(bottleneck[bottleneck.length - 1], this.arcs[id].residual));
            }
          }
          if (pushed === 0) break;
          total += pushed;
        }
      }
      return total;
    }
    minCut(s) {
      const side = Array(this.size()).fill(false);
      side[s] = true;
      for (const queue = [s]; queue.length;) {
        const v = queue.shift();
        for (const id of this.adj[v]) { const e = this.arcs[id]; if (e.residual > 0 && !side[e.to]) { side[e.to] = true; queue.push(e.to); } }
      }
      return side;
    }
    resetFlow() {
      for (let id = 0; id < this.arcs.length; id += 2) { this.arcs[id].residual += this.arcs[id ^ 1].residual; this.arcs[id ^ 1].residual = 0; }
    }
  }
  // graph_flow/bipartite_matching.hpp（Hopcroft–Karp。空のマッチングから）
  function hopcroftKarp(left, right, edges) {
    const adj = range(0, left).map(() => []);
    for (const [u, v] of edges) adj[u].push(v);
    const L = Array(left).fill(-1), R = Array(right).fill(-1), distance = Array(left), next = Array(left);
    let cardinality = 0;
    for (;;) {
      distance.fill(-1);
      const queue = [];
      for (let u = 0; u < left; u++) if (L[u] === -1) { distance[u] = 0; queue.push(u); }
      let shortest = Infinity;
      for (let h = 0; h < queue.length; h++) {
        const u = queue[h];
        if (distance[u] >= shortest) continue;
        for (const v of adj[u]) { const mate = R[v]; if (mate === -1) shortest = distance[u] + 1; else if (distance[mate] === -1) { distance[mate] = distance[u] + 1; queue.push(mate); } }
      }
      if (shortest === Infinity) break;
      next.fill(0);
      for (let root = 0; root < left; root++) {
        if (L[root] !== -1 || distance[root] !== 0) continue;
        const vertices = [root], via = [];
        while (vertices.length) {
          const u = vertices[vertices.length - 1];
          let descended = false, augmented = false;
          while (next[u] < adj[u].length) {
            const v = adj[u][next[u]++], mate = R[v];
            if (mate === -1 && distance[u] + 1 === shortest) {
              L[u] = v; R[v] = u;
              for (let i = via.length - 1; i >= 0; i--) { L[vertices[i]] = via[i]; R[via[i]] = vertices[i]; }
              ++cardinality; augmented = true; break;
            }
            if (mate !== -1 && distance[mate] === distance[u] + 1) { via.push(v); vertices.push(mate); descended = true; break; }
          }
          if (augmented) break;
          if (descended) continue;
          distance[u] = -1; vertices.pop();
          if (via.length) via.pop();
        }
      }
    }
    const pairs = [];
    for (let u = 0; u < left; u++) if (L[u] !== -1) pairs.push([u, L[u]]);
    return {cardinality, left_match: L, right_match: R, pairs};
  }
  // graph_connectivity/scc.hpp（Kosaraju。成分番号は縮約 DAG のトポロジカル順）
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
    return {component, groups};
  }
  // 最小値を取り出す二分ヒープ（std::priority_queue<pair, ..., greater> と同じく (距離, 頂点) の辞書順で小さい方から）
  class MinHeap {
    constructor() { this.a = []; }
    get size() { return this.a.length; }
    less(x, y) { return x[0] < y[0] || (x[0] === y[0] && x[1] < y[1]); }
    push(x) {
      const a = this.a; a.push(x);
      for (let i = a.length - 1; i > 0;) { const p = (i - 1) >> 1; if (!this.less(a[i], a[p])) break; [a[i], a[p]] = [a[p], a[i]]; i = p; }
    }
    pop() {
      const a = this.a, top = a[0], last = a.pop();
      if (a.length) {
        a[0] = last;
        for (let i = 0; ;) {
          const l = 2 * i + 1, r = l + 1;
          let m = i;
          if (l < a.length && this.less(a[l], a[m])) m = l;
          if (r < a.length && this.less(a[r], a[m])) m = r;
          if (m === i) break;
          [a[i], a[m]] = [a[m], a[i]]; i = m;
        }
      }
      return top;
    }
  }
  // ---- Push-Relabel（graph_flow/push_relabel.hpp）---------------------------------------
  const terminalLabels = (n, source, sink) => range(0, n).map(v => (v === source ? `${v} (s)` : v === sink ? `${v} (t)` : String(v)));
  function pushRelabel(input) {
    const {n, source, sink, edges} = readNetwork(input, {maxN: 7, maxM: 12});
    const arcs = [], adj = range(0, n).map(() => []);
    edges.forEach(([u, v, c]) => { const id = arcs.length; arcs.push({to: v, residual: c}, {to: u, residual: 0}); adj[u].push(id); adj[v].push(id + 1); });
    const excess = Array(n).fill(0), height = Array(n).fill(0), cursor = Array(n).fill(0), queued = Array(n).fill(false), active = [];
    const columns = layers(n, edges, source, sink), flowOf = i => arcs[2 * i + 1].residual;
    let head = 0, now = -1, hotArc = -1, side = null;
    const enqueue = v => { if (v !== source && v !== sink && excess[v] > 0 && !queued[v]) { queued[v] = true; active.push(v); } };
    const {steps, emit} = recorder(() => ({
      state: {height: height.slice(), excess: excess.slice(), flow: edges.map((_, i) => flowOf(i))},
      panels: [graphPanel(side ? "残余辺で始点から届く頂点（太枠）が最小カットの始点側" : "フロー網（辺の文字は 流量/容量、太線は流れている辺。頂点の下は 高さ h・超過 e）", {n, directed: true, edges}, {
        label: ([, , c], i) => `${flowOf(i)}/${c}`, columns, mark: range(0, edges.length).filter(i => flowOf(i) > 0), labels: terminalLabels(n, source, sink),
        sub: range(0, n).map(v => `h${height[v]} e${excess[v]}`), classes: side ? range(0, n).map(v => (side[v] ? "root" : "")) : undefined,
        active: [now], activeEdges: hotArc >= 0 ? [hotArc >> 1] : []}),
      {title: "超過のある頂点のキュー（FIFO。左が先頭）", strip: active.slice(head), fresh: true, empty: "空です。"},
      {title: "頂点ごとの値（cursor は次に調べる隣接辺の位置）", columns: ["頂点", "高さ height", "超過 excess", "cursor"],
        rows: range(0, n).map(v => [v, height[v], excess[v], `${cursor[v]} / ${adj[v].length}`]), hot: now >= 0 ? [now] : []}]}));
    height[source] = n;
    emit("前処理：始点の高さを n にする", `始点 ${source} の高さを n = ${n}、ほかの頂点を 0 にします。終点 ${sink} は高さ 0 のままです。各辺の正方向（残余 = 容量）と逆方向（残余 0）の 2 本の残余辺を持ちます。`);
    for (const id of adj[source]) {
      if (arcs[id].to === source) continue;
      const amount = arcs[id].residual;
      arcs[id].residual = 0; arcs[id ^ 1].residual += amount;
      excess[source] -= amount; excess[arcs[id].to] += amount; enqueue(arcs[id].to);
      if (!amount) continue;
      now = source; hotArc = id;
      emit(`始点から辺 #${id >> 1} を飽和させる`, `始点から出る残余辺は、容量 ${amount} を全部流してしまいます（プリフロー）。頂点 ${arcs[id].to} に超過 ${excess[arcs[id].to]} がたまり、キューに入ります。始点の超過は負になります。`);
    }
    while (head < active.length) {
      const v = active[head++];
      queued[v] = false; now = v; hotArc = -1;
      emit(`頂点 ${v} を取り出す（超過 ${excess[v]}）`, `キューの先頭です。超過がなくなるまで、低い隣へ押し出す push と、押し出せないとき高さを上げる relabel を繰り返します。`);
      while (excess[v] > 0) {
        if (cursor[v] === adj[v].length) {
          let next = 2 * n + 1;
          for (const id of adj[v]) if (arcs[id].residual > 0) next = Math.min(next, height[arcs[id].to] + 1);
          if (next > 2 * n) fail("stranded preflow（C++ は logic_error を投げます）");
          const old = height[v];
          height[v] = next; cursor[v] = 0; hotArc = -1;
          emit(`relabel：頂点 ${v} の高さ ${old} → ${next}`, `隣接辺を最後まで見ても押し出せませんでした。残余のある辺の先の高さの最小 + 1 = ${next} に上げて、ちょうど 1 段下る辺を作ります。cursor は 0 に戻します。`);
        } else {
          const id = adj[v][cursor[v]], u = arcs[id].to;
          if (arcs[id].residual > 0 && height[v] === height[u] + 1) {
            const before = arcs[id].residual, amount = Math.min(excess[v], before);
            arcs[id].residual -= amount; arcs[id ^ 1].residual += amount; excess[v] -= amount; excess[u] += amount; enqueue(u);
            hotArc = id;
            emit(`push：${v} → ${u} へ ${amount}`, `辺 #${id >> 1}${id & 1 ? " を逆向きに（流れを押し戻す）" : ""}。高さが 1 段下の頂点にだけ押し出します：min(超過 ${amount + excess[v]}, 残余 ${before}) = ${amount}。${u === sink ? "終点に届いた分が流量です。" : u === source ? "始点に戻した分は流量から外れます。" : excess[u] > 0 ? `頂点 ${u} はキューにいなければ末尾に入ります。` : ""}`);
          } else ++cursor[v];
        }
      }
    }
    const value = excess[sink], flow = edges.map((_, i) => flowOf(i));
    side = Array(n).fill(false); side[source] = true;
    for (const queue = [source]; queue.length;) {
      const v = queue.shift();
      for (const id of adj[v]) if (arcs[id].residual > 0 && !side[arcs[id].to]) { side[arcs[id].to] = true; queue.push(arcs[id].to); }
    }
    now = -1; hotArc = -1;
    emit(`完了：最大流 ${value}`, `キューが空になり、超過は始点と終点にしか残っていません。value = 終点の超過 = ${value}。flow[i] は逆向きの残余辺の値です。残余辺で始点から届く頂点 ${set(range(0, n).filter(v => side[v]))} が source_side（最小カットの始点側）です。`);
    return {steps, answers: {}, result: {value, flow, source_side: bits(side)}};
  }

  // ---- Stoer–Wagner（graph_flow/stoer_wagner.hpp）---------------------------------------
  function stoerWagner(input) {
    const {n, edges} = readUndirected(input, {minN: 0, maxN: 7, maxM: 12});
    const G = {n, directed: false, edges};
    const adjacency = range(0, n).map(() => Array(n).fill(0)), active = range(0, n), groups = range(0, n).map(v => [v]);
    const leader = v => active.find(a => groups[a].includes(v));
    let best = null, weight = Array(n).fill(0), used = Array(n).fill(false), order = [], now = -1, phase = 0, finished = false;
    const side = Array(n).fill(false);
    const {steps, emit} = recorder(() => ({
      state: {active: active.slice(), weight: active.map(v => (used[v] ? "済" : weight[v])), best: best === null ? "なし" : best},
      panels: [graphPanel(finished ? "最小カット（太枠が side = true の頂点。辺の文字は容量）" : "グラフ（辺の文字は容量。頂点の下は、まとめた先の代表か、この段階の重み w）", G, {
        label: e => String(e[2]), sub: range(0, n).map(v => { const a = active.includes(v) ? v : leader(v); return a !== v ? `→ ${a}` : used[v] ? "済" : `w ${weight[v]}`; }),
        classes: finished ? range(0, n).map(v => (side[v] ? "root" : "")) : range(0, n).map(v => (used[v] ? "root" : "")), active: [now],
        mark: finished ? range(0, edges.length).filter(i => side[edges[i][0]] !== side[edges[i][1]]) : []}),
      ...(active.length > 1 && !finished ? [{title: "まとめた頂点どうしの重み（adjacency。行と列は代表）", grid: active.map(a => active.map(b => (a === b ? "—" : adjacency[a][b]))),
        rowLabels: active.map(a => `${a} ${set(groups[a])}`), colLabels: active.map(String), hot: now >= 0 && active.includes(now) ? active.map((_, j) => [active.indexOf(now), j]) : []}] : []),
      {title: "この段階で加えた順", strip: order.map(String), fresh: true, empty: "まだありません。"}]}));
    if (n < 2) {
      emit("n < 2 なので nullopt", "頂点が 2 つ未満では、頂点を 2 つに分けられません。stoer_wagner は nullopt を返します。");
      return {steps, answers: {}, result: {result: "nullopt"}};
    }
    for (const [u, v, c] of edges) if (u !== v) { adjacency[u][v] += c; adjacency[v][u] = adjacency[u][v]; }
    emit("隣接行列を作る", `同じ 2 頂点を結ぶ辺の容量は足し合わせ、自己ループは捨てます。まとめた頂点の集合 groups は、最初は各頂点 1 つずつです。`);
    while (active.length > 1) {
      ++phase; weight = Array(n).fill(0); used = Array(n).fill(false); order = []; now = -1;
      let previous = -1;
      emit(`第 ${phase} 段階（残り ${active.length} 頂点）`, "w を 0 にして、加えた集合との重みの和 w が最大の頂点を 1 つずつ加えていきます（maximum adjacency ordering）。同じ w なら active の並びで先の頂点です。");
      for (let step = 0; step < active.length; step++) {
        let v = -1;
        for (const u of active) if (!used[u] && (v < 0 || weight[v] < weight[u])) v = u;
        now = v;
        if (step + 1 === active.length) {
          const w = weight[v], improved = best === null || w < best;
          if (improved) { best = w; side.fill(false); for (const u of groups[v]) side[u] = true; }
          order.push(v);
          emit(`最後の頂点 ${v}：この段階のカット ${w}`, `最後に残った ${v}（まとめた頂点 ${set(groups[v])}）と、残り全部とを分けるカットの重みは w = ${w} です。${improved ? `これまでの最小なので best = ${w}、side = ${set(groups[v])} にします。` : `これまでの最小 ${best} より小さくないので記録しません。`}`);
          for (const u of active) if (u !== previous && u !== v) { adjacency[previous][u] += adjacency[v][u]; adjacency[u][previous] = adjacency[previous][u]; }
          groups[previous].push(...groups[v]); active.splice(active.indexOf(v), 1);
          now = previous;
          emit(`${v} を ${previous} にまとめる`, `最後の 2 頂点 ${previous} と ${v} は、どちらかを含むカットはもう調べたので 1 頂点にまとめます。${v} への重みを ${previous} へ足し、groups[${previous}] = ${set(groups[previous])} にします。`);
          break;
        }
        const wv = weight[v];
        used[v] = true; previous = v; order.push(v);
        for (const u of active) if (!used[u]) weight[u] += adjacency[v][u];
        emit(`${v} を加える（w = ${wv}）`, `${step === 0 ? "最初は w がすべて 0 なので、active の先頭の頂点です。" : `まだ加えていない頂点の中で w が最大です。`}${v} とつながる頂点の w に、その重みを足します。`);
      }
    }
    finished = true; now = -1;
    emit(`完了：最小カット ${best}`, `段階ごとのカットの最小が、グラフ全体の最小カットです。side = ${set(range(0, n).filter(v => side[v]))} とその残りに分けると、間の辺の容量の和が ${best} になります。`);
    return {steps, answers: {}, result: {cost: best, side: bits(side)}};
  }

  // ---- Gomory–Hu Tree（graph_flow/gomory_hu_tree.hpp。Gusfield の方法）--------------------
  function gomoryHu(input) {
    const {n, edges} = readUndirected(input, {minN: 0, maxN: 7, maxM: 12});
    const G = {n, directed: false, edges}, flow = new Dinic(n);
    for (const [u, v, c] of edges) { if (u === v) continue; flow.addEdge(u, v, c); flow.addEdge(v, u, c); }
    const parent = Array(n).fill(0), value = Array(n).fill(0);
    let s = -1, t = -1, side = null, f = 0, known = 0;
    const tree = () => range(1, n).map(v => [v, parent[v], v <= known ? String(value[v]) : "?"]);
    const {steps, emit} = recorder(() => ({
      state: {parent: parent.slice(), value: value.slice(), s, t, "max_flow": side ? f : "—"},
      panels: [graphPanel(side ? `元のグラフ（太枠が s = ${s} 側。辺の文字は容量）` : "元のグラフ（辺の文字は容量）", G, {label: e => String(e[2]),
        classes: side ? range(0, n).map(v => (side[v] ? "root" : "")) : undefined, sub: side ? range(0, n).map(v => (side[v] ? "s 側" : "t 側")) : undefined, active: [s, t],
        mark: side ? range(0, edges.length).filter(i => side[edges[i][0]] !== side[edges[i][1]]) : []}),
      {title: "いまの木（辺 v − parent[v]。文字は value[v]、? はまだ決まっていない）", graph: {n, directed: false, edges: tree().map(([a, b, x]) => [a, b, x, ""]), active: [s, t], activeEdges: s >= 1 ? [s - 1] : []}}]}));
    emit("Dinic を作る", `無向辺は両向きの有向辺 2 本にします（自己ループは捨てます）。最初は全頂点の parent を 0 にした星形の木です。s = 1, 2, …, n − 1 の順に、s と parent[s] の最小カットを 1 回ずつ求めます（Gusfield の方法）。`);
    for (s = 1; s < n; s++) {
      t = parent[s];
      flow.resetFlow(); f = flow.maxFlow(s, t); side = flow.minCut(s);
      emit(`s = ${s}、t = parent[s] = ${t}：最小カット ${f}`, `reset_flow してから max_flow(${s}, ${t}) = ${f}。残余辺で s から届く頂点 ${set(range(0, n).filter(v => side[v]))} が s 側です。`);
      const moved = [];
      for (let v = 0; v < n; v++) if (v !== s && parent[v] === t && side[v]) { parent[v] = s; moved.push(v); }
      if (moved.length) emit(`s 側にある t の子を s の子へ`, `parent[v] = ${t} で s 側にある頂点 ${set(moved)} を s = ${s} の子に付け替えます（s より前の頂点も含めます。そうしないと木の辺が最小カットを表しません）。`);
      if (side[parent[t]]) {
        const p = parent[t];
        parent[s] = p; parent[t] = s; value[s] = value[t]; value[t] = f; known = s;
        emit(`t の親 ${p} も s 側：s と t を入れ替える`, `parent[${s}] = ${p}、parent[${t}] = ${s} とし、value[${s}] = 前の value[${t}]、value[${t}] = ${f} にします。`);
      } else {
        value[s] = f; known = s;
        emit(`value[${s}] = ${f}`, `t の親 ${parent[t]} は t 側なので、辺 ${s} − ${t} の値を ${f} にします。`);
      }
    }
    s = n; t = -1; side = null;
    emit("完了：Gomory–Hu 木", `木の辺 v − parent[v]（v = 1, …, n − 1）の値が、その 2 頂点の最小カットです。任意の 2 頂点の最小カットは、木の上の道にある辺の値の最小です。`);
    return {steps, answers: {}, result: {tree: n > 1 ? range(1, n).map(v => `${v}−${parent[v]}: ${value[v]}`) : "辺なし", edges: range(1, n).map(v => [v, parent[v], value[v]])}};
  }

  // ---- 二部グラフ：最小頂点被覆（graph_flow/bipartite_vertex_cover.hpp。König の定理）-------
  // 二部グラフの図：左 L0.. と右 R0.. を 2 列に並べる。辺 [左, 右] は頂点 [u, left + v] を結ぶ
  const bipartiteGraph = (left, right, edges) => ({n: left + right, directed: false, edges: edges.map(([u, v, ...rest]) => [u, left + v, ...rest])});
  // マッチングの辺：同じ組の辺が何本あっても、最初の 1 本を太線にする
  const matchedEdges = (edges, leftMatch) => { const seen = new Set(); return edges.flatMap(([u, v], id) => (leftMatch[u] === v && !seen.has(u) ? (seen.add(u), [id]) : [])); };
  function bipartiteVertexCover(input) {
    const {left, right, edges} = readBipartite(input, {maxSide: 6, maxM: 12});
    const G = bipartiteGraph(left, right, edges), columns = bipartiteColumns(left, right), labels = bipartiteLabels(left, right);
    const adj = range(0, left).map(() => []);
    for (const [u, v] of edges) adj[u].push(v);
    const reachL = Array(left).fill(false), reachR = Array(right).fill(false), queue = [];
    let matching = {left_match: Array(left).fill(-1), right_match: Array(right).fill(-1), cardinality: 0}, now = [], hot = -1, done = false;
    const cover = v => (v < left ? !reachL[v] : reachR[v - left]);
    const {steps, emit} = recorder(() => ({
      state: {cardinality: matching.cardinality, reachable_left: bits(reachL), reachable_right: bits(reachR)},
      panels: [graphPanel(done ? "最小頂点被覆（太枠）。太線はマッチング" : "二部グラフ（太線はマッチング。頂点の下は、未マッチの左から交互路で届いたか）", G, {
        label: () => "", columns, labels, mark: matchedEdges(edges, matching.left_match), active: now, activeEdges: [hot],
        sub: range(0, left + right).map(v => (done ? (cover(v) ? "被覆" : "独立") : (v < left ? reachL[v] : reachR[v - left]) ? "届く" : "")),
        classes: done ? range(0, left + right).map(v => (cover(v) ? "root" : "")) : undefined}),
      {title: "キュー（届いた左頂点。左から順に調べる）", strip: queue.map(u => `L${u}`), fresh: true, empty: "空です。"}]}));
    emit("二部グラフ", `左 ${left} 頂点、右 ${right} 頂点、辺 ${edges.length} 本です。左と右は別々の番号です。`);
    matching = hopcroftKarp(left, right, edges);
    emit(`maximum_matching()：${matching.cardinality} 組`, `まず Hopcroft–Karp で最大マッチングを求めます（太線）。König の定理により、最小頂点被覆の大きさはこの組の数 ${matching.cardinality} に等しくなります。`);
    for (let u = 0; u < left; u++) if (matching.left_match[u] < 0) { reachL[u] = true; queue.push(u); }
    now = queue.slice();
    emit("未マッチの左頂点から始める", `未マッチの左頂点 ${queue.length ? queue.map(u => `L${u}`).join(", ") : "（なし）"} を「届く」にしてキューに入れます。ここから、左→右は任意の辺、右→左はマッチングの辺だけをたどります（交互路）。`);
    for (let i = 0; i < queue.length; i++) for (const v of adj[queue[i]]) {
      if (reachR[v]) continue;
      reachR[v] = true;
      const u = matching.right_match[v], fresh = u >= 0 && !reachL[u];
      if (fresh) { reachL[u] = true; queue.push(u); }
      now = [queue[i], left + v, ...(u >= 0 ? [u] : [])]; hot = edges.findIndex(([a, b]) => a === queue[i] && b === v);
      emit(`L${queue[i]} → R${v}`, `R${v} に届きました。${u >= 0 ? `R${v} の相手 L${u} へマッチングの辺で戻ります。${fresh ? `L${u} をキューに入れます。` : `L${u} はもう届いています。`}` : `R${v} は未マッチです（最大マッチングなので、ここまでの交互路は未マッチの左から始まっていません）。`}`);
    }
    done = true; now = []; hot = -1;
    const pick = (n, f) => range(0, n).filter(f);
    const r = {left_cover: pick(left, u => !reachL[u]), right_cover: pick(right, v => reachR[v]), left_independent: pick(left, u => reachL[u]), right_independent: pick(right, v => !reachR[v])};
    emit(`完了：被覆 ${r.left_cover.length + r.right_cover.length} 頂点`, `届かなかった左頂点 ${set(r.left_cover.map(u => `L${u}`))} と、届いた右頂点 ${set(r.right_cover.map(v => `R${v}`))} が最小頂点被覆です。残りは最大独立集合です。マッチングの各辺の端点のちょうど片方が被覆に入ります。`);
    return {steps, answers: {}, result: {cardinality: matching.cardinality, left_cover: list(r.left_cover), right_cover: list(r.right_cover), left_independent: list(r.left_independent), right_independent: list(r.right_independent)},
      raw: {matching, ...r, reachable_left: reachL.slice(), reachable_right: reachR.slice()}};
  }

  // ---- Dulmage–Mendelsohn 分解（graph_flow/dulmage_mendelsohn.hpp）------------------------
  function dulmageMendelsohn(input) {
    const {left, right, edges} = readBipartite(input, {maxSide: 5, maxM: 12});
    const n = left + right, labels = bipartiteLabels(left, right), columns = bipartiteColumns(left, right);
    const matching = hopcroftKarp(left, right, edges);
    const arcs = [...edges.map(([u, v]) => [u, left + v]), ...matching.pairs.map(([u, v]) => [left + v, u])];
    const out = range(0, n).map(() => []), reverse = range(0, n).map(() => []);
    for (const [a, b] of arcs) { out[a].push(b); reverse[b].push(a); }
    let leftFree = null, rightFree = null, comps = null, component = null, allowed = null, phase = "matching";
    const tag = v => (component ? `C${component[v]}` : rightFree && rightFree[v] ? "右余剰" : leftFree && leftFree[v] ? "左余剰" : comps ? `SCC ${comps.component[v]}` : "");
    const {steps, emit} = recorder(() => ({
      state: {cardinality: matching.cardinality, ...(component ? {component: component.slice()} : {}), ...(allowed ? {allowed_edge: bits(allowed)} : {})},
      panels: [phase === "matching" ? graphPanel("二部グラフ（太線は最大マッチング）", bipartiteGraph(left, right, edges), {label: () => "", columns, labels, mark: matchedEdges(edges, matching.left_match)})
        : {title: allowed ? "交互グラフ（頂点の下は成分番号。点線の辺はどの最大マッチングにも使えない元の辺）" : "交互グラフ（元の辺は 左→右、マッチングの辺は 右→左 も足す。頂点の下は分類）",
          graph: {n, directed: true, labels, columns, edges: arcs.map(([a, b], i) => [a, b, i < edges.length ? "" : "組", i >= edges.length ? "mark" : allowed && !allowed[i] ? "dashed" : ""]),
            sub: range(0, n).map(tag), active: [], activeEdges: []}},
      ...(component ? [{title: "blocks（0 は右余剰、最後は左余剰、間は SCC の番号順）", columns: ["成分", "頂点"], rows: range(0, component.length ? Math.max(...component) + 1 : 1).map(c => [c, range(0, n).filter(v => component[v] === c).map(v => labels[v]).join(" ") || "（空）"])}] : [])]}));
    emit(`maximum_matching()：${matching.cardinality} 組`, "まず Hopcroft–Karp で最大マッチングを 1 つ求めます。DM 分解の結果は、どの最大マッチングを使っても同じになります。");
    phase = "graph";
    emit("交互グラフを作る", `元の辺を左→右（${edges.length} 本）、マッチングの辺を右→左（${matching.pairs.length} 本）の有向辺にします。この向きにたどる道が交互路です。`);
    const reach = rev => {
      const seen = Array(n).fill(false), queue = [];
      if (rev) { for (let v = 0; v < right; v++) if (matching.right_match[v] < 0) { seen[left + v] = true; queue.push(left + v); } }
      else for (let u = 0; u < left; u++) if (matching.left_match[u] < 0) { seen[u] = true; queue.push(u); }
      for (let h = 0; h < queue.length; h++) for (const to of (rev ? reverse : out)[queue[h]]) if (!seen[to]) { seen[to] = true; queue.push(to); }
      return seen;
    };
    leftFree = reach(false);
    emit("左余剰：未マッチの左頂点から届く頂点", `未マッチの左頂点から交互グラフの向きにたどって届く頂点 ${set(range(0, n).filter(v => leftFree[v]).map(v => labels[v]))} です。最大マッチングの取り方を変えると未マッチになりうる左頂点を含みます。`);
    rightFree = reach(true);
    emit("右余剰：未マッチの右頂点へ届く頂点", `未マッチの右頂点から、辺を逆向きにたどって届く頂点 ${set(range(0, n).filter(v => rightFree[v]).map(v => labels[v]))} です（「右余剰」が優先です）。`);
    comps = kosaraju(n, arcs);
    emit("交互グラフの強連結成分", `scc で強連結成分を求めます（番号は縮約 DAG のトポロジカル順）。余剰でない頂点は、同じ SCC ごとに 1 つの塊になります。`);
    const number = Array(comps.groups.length).fill(-1);
    let next = 1;
    for (let c = 0; c < comps.groups.length; c++) for (const v of comps.groups[c]) if (!leftFree[v] && !rightFree[v]) { number[c] = next++; break; }
    component = range(0, n).map(v => (rightFree[v] ? 0 : leftFree[v] ? next : number[comps.component[v]]));
    allowed = edges.map(([u, v]) => component[u] === component[left + v]);
    emit("完了：DM 分解", `右余剰を 0、余剰でない SCC を番号順に 1〜${next - 1}、左余剰を ${next} とします。辺は両端が同じ成分のときだけ、ある最大マッチングに使えます（allowed_edge = ${bits(allowed)}）。`);
    const blocks = range(0, next + 1).map(c => range(0, n).filter(v => component[v] === c));
    return {steps, answers: {}, result: {cardinality: matching.cardinality, component, blocks: blocks.map((b, c) => `${c}: ${b.map(v => labels[v]).join(" ") || "空"}`), allowed_edge: bits(allowed)},
      raw: {matching, component, blocks, allowed_edge: allowed}};
  }

  // ---- 二部グラフの辺彩色（graph_flow/bipartite_edge_coloring.hpp）-------------------------
  function bipartiteEdgeColoring(input) {
    const {left, right, edges} = readBipartite(input, {maxSide: 5, maxM: 12});
    const N = left + right, degree = Array(N).fill(0);
    for (const [u, v] of edges) { ++degree[u]; ++degree[left + v]; }
    const delta = degree.length ? Math.max(0, ...degree) : 0, table = range(0, N).map(() => Array(delta).fill(-1)), color = Array(edges.length).fill(-1);
    const labels = bipartiteLabels(left, right);
    let now = [], hot = -1, path = [];
    const assign = (id, c) => { const [u, v] = edges[id]; table[u][c] = id; table[left + v][c] = id; color[id] = c; };
    const {steps, emit} = recorder(() => ({
      state: {color: color.slice()},
      panels: [graphPanel("二部グラフ（辺の文字は色。点線はまだ塗っていない辺）", bipartiteGraph(left, right, edges), {
        label: (e, id) => (color[id] >= 0 ? `色 ${color[id]}` : ""), columns: bipartiteColumns(left, right), labels,
        dashed: range(0, edges.length).filter(id => color[id] < 0), mark: path, active: now, activeEdges: [hot]}),
      ...(delta ? [{title: "頂点ごとの色の表（table[頂点][色] = その色の辺の番号）", grid: table.map(row => row.map(e => (e < 0 ? "·" : `#${e}`))), rowLabels: labels, colLabels: range(0, delta).map(c => `色 ${c}`),
        hot: now.flatMap(x => range(0, delta).map(c => [x, c]))}] : [])]}));
    emit(`最大次数 Δ = ${delta}`, `色は 0〜${delta - 1} の ${delta} 色を使います。二部グラフなら最大次数と同じ色数で、どの頂点でも同じ色の辺が並ばないように塗れます（König の辺彩色定理）。`);
    edges.forEach(([u, v0], id) => {
      const v = left + v0;
      let a = 0, b = 0;
      while (table[u][a] >= 0) ++a;
      while (table[v][b] >= 0) ++b;
      now = [u, v]; hot = id; path = [];
      if (a !== b) {
        let vertex = v, c = a;
        while (table[vertex][c] >= 0) {
          const e = table[vertex][c];
          path.push(e);
          const [x, y0] = edges[e], y = left + y0;
          vertex = vertex === x ? y : x; c = c === a ? b : a;
        }
        emit(`辺 #${id}（L${u}−R${v0}）：L${u} は色 ${a}、R${v0} は色 ${b} が空き`, `両端で空いている最小の色が違います。R${v0} から色 ${a} と ${b} が交互に並ぶ道（太線。${path.length ? path.map(e => `#${e}`).join(", ") : "なし"}）をたどります。この道の色を ${a} ↔ ${b} で入れ替えると R${v0} でも色 ${a} が空きます。二部グラフなのでこの道は L${u} に戻りません。`);
        for (const e of path) { const [x, y] = edges[e]; table[x][color[e]] = -1; table[left + y][color[e]] = -1; }
        for (const e of path) assign(e, color[e] === a ? b : a);
      }
      assign(id, a);
      emit(`辺 #${id} を色 ${a} で塗る`, a !== b ? `交互路の色を入れ替えたので、両端とも色 ${a} が空きました。` : `両端とも色 ${a} が空いているので、そのまま塗ります。`);
    });
    now = []; hot = -1; path = [];
    emit(`完了：${delta} 色`, `すべての辺を ${delta} 色で塗りました。各頂点で同じ色の辺はありません。時間は O(E · V)。`);
    return {steps, answers: {}, result: {color_count: delta, color: color.length ? color : "空"}, raw: {color_count: delta, color}};
  }

  // ---- ハンガリアン法（combinatorial_optimization/hungarian.hpp の solve_assignment）------------
  // at(i, j) は禁止なら null。maximize なら −at を最小化する。onStep(状態) で途中を見せる
  function solveAssignment(n, m, at, maximize, onStep) {
    if (n > m) return null;
    const weight = (i, j) => { const c = at(i, j); return c === null ? null : maximize ? -c : c; };
    const u = Array(n + 1).fill(0), v = Array(m + 1).fill(0);
    for (let i = 1; i <= n; i++) {
      let minimum = null;
      for (let j = 0; j < m; j++) { const x = weight(i - 1, j); if (x !== null && (minimum === null || x < minimum)) minimum = x; }
      if (minimum === null) return null;
      u[i] = minimum;
    }
    const matched = Array(m + 1).fill(0), previous = Array(m + 1).fill(0);
    onStep({kind: "init", u, v, matched});
    for (let row = 1; row <= n; row++) {
      matched[0] = row;
      let column = 0;
      const slack = Array(m + 1).fill(null), used = Array(m + 1).fill(false);
      do {
        used[column] = true;
        const i = matched[column];
        let next = -1, delta = null;
        for (let j = 1; j <= m; j++) if (!used[j]) {
          const x = weight(i - 1, j - 1);
          if (x !== null) { const reduced = x - u[i] - v[j]; if (slack[j] === null || reduced < slack[j]) { slack[j] = reduced; previous[j] = column; } }
          if (slack[j] !== null && (delta === null || slack[j] < delta)) { delta = slack[j]; next = j; }
        }
        if (delta === null) return null;
        for (let j = 0; j <= m; j++) {
          if (used[j]) { u[matched[j]] += delta; v[j] -= delta; }
          else if (slack[j] !== null) slack[j] -= delta;
        }
        column = next;
        onStep({kind: "scan", row, i, column, delta, u, v, matched, used, slack});
      } while (matched[column]);
      const end = column, chain = [];
      do { const parent = previous[column]; matched[column] = matched[parent]; chain.push(column); column = parent; } while (column);
      onStep({kind: "augment", row, end, chain, u, v, matched});
    }
    const rowToColumn = Array(n).fill(-1);
    for (let j = 1; j <= m; j++) if (matched[j]) rowToColumn[matched[j] - 1] = j - 1;
    let total = 0;
    for (let i = 0; i < n; i++) total += at(i, rowToColumn[i]);
    return {cost: total, row_to_column: rowToColumn};
  }

  // ---- 最大重み二部マッチング（graph_flow/maximum_weight_bipartite_matching.hpp）------------------
  function maximumWeightBipartiteMatching(input) {
    const {left, right, edges} = readBipartite(input, {maxSide: 4, maxM: 12, extra: {name: "重み", check: (w, i) => integer(w, -99, 99, `辺の ${i + 1} 行目の重み `)}});
    const m = right + left, cost = range(0, left).map(() => Array(m).fill(null));
    for (const [u, v, w] of edges) if (cost[u][v] === null || cost[u][v] < w) cost[u][v] = w;
    for (let u = 0; u < left; u++) for (let d = 0; d < left; d++) cost[u][right + d] = 0;
    const colLabels = [...range(0, right).map(v => `R${v}`), ...range(0, left).map(d => `D${d}`)];
    let pot = {u: Array(left + 1).fill(0), v: Array(m + 1).fill(0), matched: Array(m + 1).fill(0)}, hotRow = -1, hotCol = -1, chosen = null;
    const pairOf = () => { const r = Array(left).fill(-1); pot.matched.forEach((row, j) => { if (j && row) r[row - 1] = j - 1; }); return r; };
    const {steps, emit} = recorder(() => {
      const rc = pairOf();
      return {state: {row_to_column: rc.map(c => (c < 0 ? -1 : c)), u: pot.u.slice(1), v: pot.v.slice(1)},
        panels: [{title: "重みの表（列 D は「組まない」ための重み 0 のダミー。— は辺がない。太字はいまの割り当て）", grid: cost.map(row => row.map(x => (x === null ? "—" : x))),
          rowLabels: range(0, left).map(u => `L${u}`), colLabels, hot: [...rc.flatMap((c, r) => (c >= 0 ? [[r, c]] : [])), ...(hotRow >= 0 && hotCol >= 0 ? [[hotRow, hotCol]] : [])]},
        graphPanel(chosen ? "選んだ組（太線）" : "二部グラフ（辺の文字は重み。太線はいまの割り当て）", bipartiteGraph(left, right, edges), {label: e => String(e[2]), columns: bipartiteColumns(left, right),
          labels: bipartiteLabels(left, right), mark: edges.flatMap(([u, v, w], id) => (rc[u] === v && cost[u][v] === w && edges.findIndex(([a, b, x]) => a === u && b === v && x === w) === id ? [id] : []))}),
        {title: "ポテンシャル（内部では −重み を最小化。u は行、v は列）", columns: ["", ...range(0, left).map(u => `L${u}`), ...colLabels], rows: [["u", ...pot.u.slice(1), ...Array(m).fill("")], ["v", ...Array(left).fill(""), ...pot.v.slice(1)]]}]};
    });
    emit("AssignmentProblem を作る", `行 = 左 ${left} 頂点、列 = 右 ${right} 頂点 + ダミー ${left} 列です。同じ組の辺が何本あっても最大の重みだけを残し、ダミー列はすべて重み 0 にします（組まない頂点はダミーに割り当てる）。`);
    const answer = solveAssignment(left, m, (i, j) => cost[i][j], true, s => {
      pot = {u: s.u.slice(), v: s.v.slice(), matched: s.matched.slice()};
      if (s.kind === "init") { emit("行ポテンシャルの初期値", "maximize なので重みの符号を変えて最小化します。各行の u を、その行の −重み の最小にします。"); return; }
      if (s.kind === "scan") {
        hotRow = s.i - 1; hotCol = s.column - 1;
        emit(`行 L${s.row - 1}：列 ${colLabels[s.column - 1]} まで延ばす（δ = ${s.delta}）`, `いま木に入っている行から、まだ使っていない列への被約費用（−重み − u − v）の最小 δ = ${s.delta} の列 ${colLabels[s.column - 1]} を選びます。木の行の u に δ を足し、列の v から引きます。${s.matched[s.column] ? `${colLabels[s.column - 1]} はもう L${s.matched[s.column] - 1} に割り当てられているので、その行も木に入れて続けます。` : `${colLabels[s.column - 1]} は空いているので、ここで止めます。`}`);
        return;
      }
      hotRow = -1; hotCol = -1;
      emit(`行 L${s.row - 1} を割り当てる`, `空いている列 ${colLabels[s.end - 1]} から、来た道（${s.chain.map(j => colLabels[j - 1]).join(" ← ")}）を逆にたどって割り当てを 1 つずつずらします。`);
    });
    chosen = answer;
    const pairs = range(0, left).flatMap(u => (answer.row_to_column[u] < right ? [[u, answer.row_to_column[u]]] : []));
    emit(`完了：重み ${answer.cost}`, `ダミー列に割り当てた左頂点は組みません。組 ${pairs.length ? pairs.map(([u, v]) => `L${u}−R${v}`).join(", ") : "なし"} の重みの和 ${answer.cost} が最大です。負の重みの辺は使わないほうが得なので選ばれません。`);
    return {steps, answers: {}, result: {weight: answer.cost, pairs: pairs.length ? pairs.map(([u, v]) => `L${u}−R${v}`) : "なし"}, raw: {weight: answer.cost, pairs}};
  }

  // ---- Rank-Maximal Matching（graph_flow/rank_maximal_matching.hpp）-----------------------------
  function rankMaximalMatching(input) {
    const {left, right, edges} = readBipartite(input, {maxSide: 4, maxM: 12, extra: {name: "rank", check: (r, i) => { if (r <= 0) fail(`辺の ${i + 1} 行目：rank は 1 以上にしてください（C++ は invalid_argument を投げます）。`); integer(r, 1, 9, `辺の ${i + 1} 行目の rank `); }}});
    const ranks = [...new Set(edges.map(e => e[2]))].sort((a, b) => a - b), profile = Array(ranks.length).fill(0);
    const weights = ranks.map(() => 1n), base = BigInt(Math.min(left, right) + 1);
    for (let i = weights.length - 2; i >= 0; i--) weights[i] = weights[i + 1] * base;
    const ids = range(0, left).map(() => Array(right).fill(-1));
    edges.forEach(([u, v, r], i) => { if (ids[u][v] < 0 || r < edges[ids[u][v]][2]) ids[u][v] = i; });
    const columns = right + left, rankIndex = r => ranks.indexOf(r);
    const cost = (a, b) => (b >= right ? 0n : ids[a][b] < 0 ? null : -weights[rankIndex(edges[ids[a][b]][2])]);
    const u = Array(left + 1).fill(0n), v = Array(columns + 1).fill(0n), p = Array(columns + 1).fill(0), way = Array(columns + 1).fill(0);
    const colLabels = [...range(0, right).map(x => `R${x}`), ...range(0, left).map(d => `D${d}`)];
    let hot = [], done = false;
    const assigned = () => { const r = Array(left).fill(-1); for (let j = 1; j <= columns; j++) if (p[j]) r[p[j] - 1] = j - 1; return r; };
    const {steps, emit} = recorder(() => {
      const rc = assigned();
      return {state: {p: p.slice(1), u: u.slice(1).map(String), v: v.slice(1).map(String)},
        panels: [{title: "費用の表（rank の重みを負にしたもの。D はダミー列で 0。— は辺がない。太字はいまの割り当て）",
          grid: range(0, left).map(a => range(0, columns).map(b => { const c = cost(a, b); return c === null ? "—" : String(c); })), rowLabels: range(0, left).map(a => `L${a}`), colLabels,
          hot: [...rc.flatMap((c, r) => (c >= 0 ? [[r, c]] : [])), ...hot]},
        graphPanel(done ? "rank-maximal なマッチング（太線）" : "二部グラフ（辺の文字は rank。太線はいまの割り当て）", bipartiteGraph(left, right, edges), {label: e => `rank ${e[2]}`, columns: bipartiteColumns(left, right),
          labels: bipartiteLabels(left, right), mark: range(0, edges.length).filter(i => { const [a, b] = edges[i]; return rc[a] === b && ids[a][b] === i; })}),
        {title: "rank ごとの重み（小さい rank ほど桁が上。(min(L, R) + 1) 進法）", columns: ["rank", "重み", "使った数 profile"], rows: ranks.map((r, k) => [r, String(weights[k]), done ? profile[k] : "—"])}]};
    });
    emit("rank を重みに直す", `rank の種類 ${ranks.length ? ranks.join(", ") : "なし"} を小さい順に並べ、rank ${ranks[0] ?? "—"} の辺 1 本が、それより大きい rank の辺を何本使っても勝つように (min(L, R) + 1)^k の重みを付けます（BigInt で正確に計算）。同じ組の辺は rank の小さい 1 本だけ残します。`);
    for (let row = 1; row <= left; row++) {
      p[0] = row;
      let j0 = 0;
      const dist = Array(columns + 1).fill(null), used = Array(columns + 1).fill(false);
      do {
        used[j0] = true;
        const i0 = p[j0];
        let j1 = -1, delta = null;
        for (let j = 1; j <= columns; j++) if (!used[j]) {
          const c = cost(i0 - 1, j - 1);
          if (c !== null) { const d = c - u[i0] - v[j]; if (dist[j] === null || d < dist[j]) { dist[j] = d; way[j] = j0; } }
          if (dist[j] !== null && (delta === null || dist[j] < delta)) { delta = dist[j]; j1 = j; }
        }
        if (delta === null) fail("missing dummy assignment（C++ は logic_error を投げます）");
        for (let j = 0; j <= columns; j++) {
          if (used[j]) { u[p[j]] += delta; v[j] -= delta; }
          else if (dist[j] !== null) dist[j] -= delta;
        }
        j0 = j1;
        hot = [[i0 - 1, j0 - 1]];
        emit(`行 L${row - 1}：列 ${colLabels[j0 - 1]} まで延ばす（δ = ${delta}）`, `ハンガリアン法（重み最小化）です。木の行から使っていない列への被約費用の最小 δ の列を選び、ポテンシャルを δ だけ動かします。${p[j0] ? `${colLabels[j0 - 1]} は L${p[j0] - 1} に割り当て済みなので続けます。` : `${colLabels[j0 - 1]} は空いています。`}`);
      } while (p[j0]);
      do { const j1 = way[j0]; p[j0] = p[j1]; j0 = j1; } while (j0);
      hot = [];
      emit(`行 L${row - 1} を割り当てる`, "空いた列から来た道を逆にたどって、割り当てを 1 つずつずらします。");
    }
    const L = Array(left).fill(-1), R = Array(right).fill(-1), edgeIds = [];
    for (let j = 1; j <= right; j++) if (p[j]) {
      const a = p[j] - 1, b = j - 1, id = ids[a][b];
      L[a] = b; R[b] = a; edgeIds.push(id); ++profile[rankIndex(edges[id][2])];
    }
    done = true;
    emit("完了：rank-maximal matching", `rank の小さい順に、使う辺の本数（profile = ${profile.length ? profile.join(", ") : "空"}）が辞書式で最大のマッチングです。まず rank ${ranks[0] ?? "—"} の辺をできるだけ多く使い、その中で次の rank を多く使います。`);
    return {steps, answers: {}, result: {profile: profile.length ? profile : "空", ranks: ranks.length ? ranks : "空", left_match: L, edge_ids: edgeIds.length ? edgeIds : "空"},
      raw: {left_match: L, right_match: R, edge_ids: edgeIds, ranks, profile}};
  }

  // ---- 下限・上限・費用つきの辺（b-flow・循環流）-------------------------------------------
  function readCostEdges(input, {maxN = 5, maxM = 8, balance = true} = {}) {
    const n = integer(input.n, 1, maxN, "頂点数 n ");
    const b = balance ? readValues(input, "balance", n, -9, 9, "balance ") : Array(n).fill(0);
    const edges = rowsOf(input, "edges", maxM, ["u", "v", "下限", "上限", "費用"], "辺");
    edges.forEach(([u, v, lo, hi, c], i) => {
      if (u < 0 || u >= n || v < 0 || v >= n) fail(`辺の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      integer(lo, -9, 9, `辺の ${i + 1} 行目の下限 `); integer(hi, -9, 9, `辺の ${i + 1} 行目の上限 `); integer(c, -20, 20, `辺の ${i + 1} 行目の費用 `);
      if (hi < lo) fail(`辺の ${i + 1} 行目：下限 ${lo} が上限 ${hi} より大きいです（C++ は invalid_argument を投げます）。`);
    });
    return {n, balance: b, edges};
  }
  const costEdgeTable = (edges, flow, extra = null) => ({title: "辺（流量は 下限〜上限 の範囲。費用は 1 単位あたり）", columns: ["辺", "u → v", "下限", "上限", "費用", "流量", ...(extra ? [extra.head] : [])],
    rows: edges.map(([u, v, lo, hi, c], i) => [`#${i}`, `${u} → ${v}`, lo, hi, c, flow[i], ...(extra ? [extra.value(i)] : [])])});

  // ---- 最小費用 b-flow・最小費用循環流（graph_flow/min_cost_b_flow.hpp。負費用辺を先に飽和して SSP）-----
  function minCostBFlowModel(input, circulation) {
    const {n, balance, edges} = readCostEdges(input, {balance: !circulation});
    const G = {n, directed: true, edges};
    const source = n, sink = n + 1, V = n + 2, arcs = [], adj = range(0, V).map(() => []);
    const addArc = (a, b, capacity, cost) => { const id = arcs.length; arcs.push({from: a, to: b, residual: capacity, cost}, {from: b, to: a, residual: 0, cost: -cost}); adj[a].push(id); adj[b].push(id + 1); return id; };
    const needed = balance.slice(), initial = [], ids = [], arcEdge = new Map();
    let potential = Array(V).fill(0), distance = null, path = [], phase = "init", answer = null, sent = 0, demand = 0, now = [];
    const flowNow = i => (answer ? answer.flow[i] : ids.length > i ? initial[i] + (edges[i][4] < 0 ? -1 : 1) * arcs[ids[i] ^ 1].residual : edges[i][edges[i][4] < 0 ? 3 : 2]);
    const {steps, emit} = recorder(() => ({
      state: {flow: edges.map((_, i) => flowNow(i)), potential: (answer ? answer.potential : potential.slice(0, n)).slice(), sent: `${sent} / ${demand}`},
      panels: [graphPanel(answer ? "最適な流れ（辺の文字は 流量・費用。太線は流れている辺）" : "グラフ（辺の文字は 流量・費用。太線は流れている辺。頂点の下は balance と、残りの過不足）", G, {
        label: (e, i) => `${flowNow(i)}・${e[4]}`, mark: range(0, edges.length).filter(i => flowNow(i) !== 0), active: now,
        activeEdges: path.flatMap(id => (arcEdge.has(id) ? [arcEdge.get(id)] : [])),
        sub: range(0, n).map(v => (distance ? `d ${distance[v] === null ? "∞" : distance[v]}` : `b ${balance[v]}${phase === "init" ? "" : ` 残 ${needed[v]}`}`))}),
      costEdgeTable(edges, edges.map((_, i) => flowNow(i))),
      {title: "ポテンシャル（Dijkstra の距離を足していく。s*・t* は足した始点・終点）", columns: ["頂点", ...range(0, n).map(String), "s*", "t*"], rows: [["potential", ...(answer ? [...answer.potential, "", ""] : potential)], ...(distance ? [["距離", ...distance.map(d => (d === null ? "∞" : d))]] : [])]}]}));
    const total = balance.reduce((a, b) => a + b, 0);
    if (total !== 0) {
      emit("balance の和が 0 でないので nullopt", `net outflow（出る量 − 入る量）の指定 b の和が ${total} です。流れは全体で釣り合うので、和が 0 でなければ実行可能な流れはありません。`);
      return {steps, answers: {}, result: {result: "nullopt"}};
    }
    emit(circulation ? "MinCostCirculation：balance がすべて 0 の b-flow" : "MinCostBFlow：b[v] は v から出る量 − 入る量", `${circulation ? "循環流は各頂点の出る量と入る量が等しい b-flow です。" : ""}辺ごとに下限〜上限の流量と、1 単位あたりの費用を持ちます。費用の和を最小にします。`);
    edges.forEach(([u, v, lo, hi, c], i) => {
      const negative = c < 0, f = negative ? hi : lo;
      initial.push(f);
      if (u !== v) { needed[u] -= f; needed[v] += f; }
      const id = negative ? addArc(v, u, hi - lo, -c) : addArc(u, v, hi - lo, c);
      ids.push(id); arcEdge.set(id, i); arcEdge.set(id ^ 1, i);
    });
    phase = "ssp";
    emit("負の費用の辺は上限まで、ほかは下限まで先に流す", `費用が負の辺は上限まで流しておき、減らす向き（費用 −c ≥ 0）の残余辺にします。ほかの辺は下限から増やす向きです。これで残余辺の費用がすべて 0 以上になり、Dijkstra が使えます。残った過不足 needed = [${needed.join(", ")}] を、足した始点 s* と終点 t* の辺で埋めます。`);
    for (let v = 0; v < n; v++) if (needed[v] > 0) { addArc(source, v, needed[v], 0); demand += needed[v]; } else if (needed[v] < 0) addArc(v, sink, -needed[v], 0);
    while (sent < demand) {
      distance = Array(V).fill(null);
      const parent = Array(V).fill(-1), heap = new MinHeap();
      distance[source] = 0; heap.push([0, source]);
      while (heap.size) {
        const [d, v] = heap.pop();
        if (d !== distance[v]) continue;
        for (const id of adj[v]) if (arcs[id].residual > 0) {
          const e = arcs[id], reduced = e.cost + potential[v] - potential[e.to];
          if (reduced < 0) fail("negative reduced cost in b-flow（C++ は logic_error を投げます）");
          const next = d + reduced;
          if (distance[e.to] === null || next < distance[e.to]) { distance[e.to] = next; parent[e.to] = id; heap.push([next, e.to]); }
        }
      }
      if (distance[sink] === null) {
        path = []; now = [];
        emit("t* へ届かないので nullopt", `まだ ${demand - sent} 単位を流す必要がありますが、残余辺で s* から t* へ届きません。下限・上限と b を同時に満たす流れはありません。`);
        return {steps, answers: {}, result: {result: "nullopt"}};
      }
      for (let v = 0; v < V; v++) if (distance[v] !== null) potential[v] += distance[v];
      let amount = demand - sent;
      path = [];
      for (let v = sink; v !== source; v = arcs[parent[v]].from) { amount = Math.min(amount, arcs[parent[v]].residual); path.push(parent[v]); }
      path.reverse();
      now = path.map(id => arcs[id].to).filter(v => v < n);
      emit(`Dijkstra：s* から t* への最短路（被約費用 ${distance[sink]}）`, `ポテンシャルで直した費用（c + p[u] − p[v] ≥ 0）で最短路を求め、届いた頂点のポテンシャルに距離を足します。この道（太い強調）に ${amount} 単位流します。`);
      for (const id of path) { arcs[id].residual -= amount; arcs[id ^ 1].residual += amount; }
      sent += amount; distance = null;
      emit(`${amount} 単位流す（累計 ${sent} / ${demand}）`, "道の残余容量の最小だけ流します。逆向きの残余辺を通った分は、前に流した分を取り消しています。");
    }
    path = []; now = [];
    const flow = edges.map((_, i) => initial[i] + (edges[i][4] < 0 ? -1 : 1) * arcs[ids[i] ^ 1].residual);
    const result = {cost: flow.reduce((acc, f, i) => acc + f * edges[i][4], 0), flow, potential: potential.slice(0, n)};
    for (let pass = 0; pass < n; pass++) {
      let changed = false;
      edges.forEach(([u, v, lo, hi, c], i) => {
        const relax = (a, b, w) => { const value = result.potential[a] + w; if (value < result.potential[b]) { result.potential[b] = value; changed = true; } };
        if (result.flow[i] < hi) relax(u, v, c);
        if (lo < result.flow[i]) relax(v, u, -c);
      });
      if (!changed) break;
      if (pass === n - 1) fail("negative cycle after b-flow optimization（C++ は logic_error を投げます）");
    }
    answer = result;
    emit(`完了：費用 ${result.cost}`, `流量を元の辺に戻し、費用の和を求めます。potential は、残余辺の差分制約（p[v] ≤ p[u] + c）を Bellman–Ford で全成分について満たすように直した双対の証明です。`);
    return {steps, answers: {}, result: {cost: result.cost, flow: result.flow.length ? result.flow : "空", potential: result.potential}, raw: result};
  }
  const minCostBFlow = input => minCostBFlowModel(input, false), minCostCirculation = input => minCostBFlowModel(input, true);

  // ---- Cost Scaling b-Flow（graph_flow/cost_scaling_b_flow.hpp。整数 ε スケーリング）------------
  function costScalingBFlow(input) {
    const {n, balance, edges} = readCostEdges(input);
    const G = {n, directed: true, edges}, N = n + 2, source = n, sink = n + 1, arcs = [], adj = range(0, N).map(() => []);
    const insert = (u, v, cap, cost) => { const id = arcs.length; arcs.push({from: u, to: v, cap, cost}, {from: v, to: u, cap: 0, cost: -cost}); adj[u].push(id); adj[v].push(id + 1); };
    const need = balance.slice();
    let epsilon = 1, potential = Array(n).fill(0), excess = Array(n).fill(0), answer = null, now = [], hot = [], stage = "init";
    const flowNow = i => (answer ? answer.flow[i] : arcs.length > 2 * i ? edges[i][2] + arcs[2 * i + 1].cap : edges[i][2]);
    const reduced = id => { const e = arcs[id]; return e.cost + potential[e.from] - potential[e.to]; };
    const {steps, emit} = recorder(() => ({
      state: {epsilon, flow: edges.map((_, i) => flowNow(i)), potential: (answer ? answer.potential : potential).slice(), excess: excess.slice()},
      panels: [graphPanel(answer ? "最適な流れ（辺の文字は 流量・費用）" : `グラフ（辺の文字は 流量・費用。頂点の下は ${stage === "scale" ? "ポテンシャル p と超過 e" : "balance"}）`, G, {
        label: (e, i) => `${flowNow(i)}・${e[4]}`, mark: range(0, edges.length).filter(i => flowNow(i) !== 0), active: now, activeEdges: hot,
        sub: range(0, n).map(v => (stage === "scale" ? `p ${potential[v]} e ${excess[v]}` : `b ${balance[v]}`))}),
      costEdgeTable(edges, edges.map((_, i) => flowNow(i)), stage === "scale" ? {head: "被約費用（費用×(n+1) + p[u] − p[v]）", value: i => (arcs[2 * i] ? reduced(2 * i) : "")} : null)]}));
    const sum = balance.reduce((a, b) => a + b, 0);
    if (sum !== 0) {
      emit("balance の和が 0 でないので nullopt", `b の和が ${sum} です。和が 0 でなければ実行可能な流れはありません。`);
      return {steps, answers: {}, result: {result: "nullopt"}};
    }
    emit("CostScalingBFlow：費用を n + 1 倍する", `費用を n + 1 = ${n + 1} 倍した整数で扱います。最後に ε = 1 まで下げると、元の費用で最適になります（n + 1 倍しておくと、ε < 1 相当の精度が整数で得られる）。`);
    for (const [u, v, lo, hi, c] of edges) {
      const cc = c * (n + 1);
      insert(u, v, hi - lo, cc); need[u] -= lo; need[v] += lo;
      epsilon = Math.max(epsilon, Math.abs(cc));
    }
    const real = arcs.length;
    let demand = 0;
    for (let v = 0; v < n; v++) { if (need[v] > 0) { insert(source, v, need[v], 0); demand += need[v]; } if (need[v] < 0) insert(v, sink, -need[v], 0); }
    const push = (id, f) => { arcs[id].cap -= f; arcs[id ^ 1].cap += f; };
    const level = Array(N).fill(-1), cur = Array(N).fill(0);
    const augment = limit => {
      const path = [];
      let v = source;
      while (v !== sink) {
        while (cur[v] < adj[v].length && !(arcs[adj[v][cur[v]]].cap > 0 && level[arcs[adj[v][cur[v]]].to] === level[v] + 1)) ++cur[v];
        if (cur[v] < adj[v].length) { const id = adj[v][cur[v]]; path.push(id); v = arcs[id].to; continue; }
        if (!path.length) return 0;
        const id = path.pop(); v = arcs[id].from; ++cur[v];
      }
      let sent = limit;
      for (const id of path) sent = Math.min(sent, arcs[id].cap);
      for (const id of path) push(id, sent);
      hot = path.filter(id => id < real).map(id => id >> 1); now = path.map(id => arcs[id].to).filter(x => x < n);
      return sent;
    };
    emit("まず実行可能な流れを作る", `下限まで流した残りの過不足 [${need.join(", ")}] を、足した始点 s* と終点 t* の間の流れ（Dinic と同じ層ごとの増加路）で埋めます。費用はまだ考えません。`);
    while (demand > 0) {
      level.fill(-1); level[source] = 0;
      for (const queue = [source]; queue.length;) { const v = queue.shift(); for (const id of adj[v]) if (arcs[id].cap > 0 && level[arcs[id].to] < 0) { level[arcs[id].to] = level[v] + 1; queue.push(arcs[id].to); } }
      if (level[sink] < 0) {
        hot = []; now = [];
        emit("t* へ届かないので nullopt", `まだ ${demand} 単位足りませんが、残余辺で s* から t* へ届きません。実行可能な流れはありません。`);
        return {steps, answers: {}, result: {result: "nullopt"}};
      }
      cur.fill(0);
      for (let sent; (sent = augment(demand));) { demand -= sent; emit(`増加路に ${sent} 流す`, `s* から t* への層の上の道（強調）に流しました。残り ${demand}。`); }
    }
    arcs.length = real; adj.length = n;
    for (let v = 0; v < n; v++) adj[v] = adj[v].filter(id => id < real);
    hot = []; now = []; stage = "scale";
    emit("実行可能な流れができた", "s*・t* の辺を外し、ここから費用を下げます。ポテンシャル p を 0 から始め、被約費用 c + p[u] − p[v] がすべての残余辺で −ε 以上（ε 最適）になるようにしながら ε を半分ずつにします。");
    const active = Array(n).fill(false);
    do {
      epsilon = Math.max(1, Math.floor((epsilon + 1) / 2));
      excess.fill(0);
      const saturated = [];
      for (let id = 0; id < real; id++) if (arcs[id].cap > 0 && reduced(id) < 0) { const f = arcs[id].cap; excess[arcs[id].from] -= f; excess[arcs[id].to] += f; push(id, f); saturated.push(id >> 1); }
      const queue = [];
      for (let v = 0; v < n; v++) if (excess[v] > 0) { queue.push(v); active[v] = true; }
      cur.fill(0); hot = saturated; now = queue.slice();
      emit(`ε = ${epsilon}：被約費用が負の残余辺を飽和させる`, `被約費用が負の残余辺（${saturated.length ? [...new Set(saturated)].map(i => `#${i}`).join(", ") : "なし"}）を全部流し切ると 0-最適になりますが、頂点に超過・不足ができます。超過のある頂点 ${set(queue)} から押し出していきます。`);
      while (queue.length) {
        const v = queue.shift(), acts = [];
        active[v] = false; hot = []; now = [v];
        while (excess[v] > 0) {
          if (cur[v] === adj[v].length) {
            let delta = null;
            for (const id of adj[v]) if (arcs[id].cap > 0) { const d = reduced(id); if (delta === null || d < delta) delta = d; }
            if (delta === null) fail("infeasible residual excess（C++ は logic_error を投げます）");
            potential[v] -= delta + epsilon; cur[v] = 0;
            acts.push(`relabel で p[${v}] = ${potential[v]}`);
          } else {
            const id = adj[v][cur[v]], u = arcs[id].to;
            if (arcs[id].cap > 0 && reduced(id) < 0) {
              const f = Math.min(excess[v], arcs[id].cap);
              push(id, f); excess[v] -= f; excess[u] += f;
              if (u !== v && excess[u] > 0 && !active[u]) { active[u] = true; queue.push(u); }
              acts.push(`${u} へ ${f}`); hot.push(id >> 1);
            } else ++cur[v];
          }
        }
        emit(`頂点 ${v} の超過を押し出す`, `被約費用が負の残余辺へだけ押し出し（push）、押し出せなくなったら p[${v}] を下げて（relabel）負の辺を作ります：${acts.join("、")}。`);
      }
    } while (epsilon > 1);
    const result = {cost: 0, flow: [], potential: potential.map(p => { let q = Math.trunc(p / (n + 1)); if (p % (n + 1) < 0) --q; return q; })};
    for (let i = 0; i < edges.length; i++) { const f = edges[i][2] + arcs[2 * i + 1].cap; result.flow.push(f); result.cost += f * edges[i][4]; }
    for (let pass = 0; pass < n; pass++) {
      let changed = false;
      for (let id = 0; id < real; id++) if (arcs[id].cap > 0) {
        const e = arcs[id], d = result.potential[e.from] + Math.trunc(e.cost / (n + 1));
        if (d < result.potential[e.to]) { result.potential[e.to] = d; changed = true; }
      }
      if (!changed) break;
      if (pass === n - 1) fail("cost scaling negative cycle（C++ は logic_error を投げます）");
    }
    answer = result; hot = []; now = [];
    emit(`完了：費用 ${result.cost}`, "ε = 1 まで下げたので、元の費用で最適です。potential は最後のポテンシャルを n + 1 で割って切り下げ、Bellman–Ford で残余辺の差分制約を満たすように直した双対の証明です。");
    return {steps, answers: {}, result: {cost: result.cost, flow: result.flow.length ? result.flow : "空", potential: result.potential}, raw: result};
  }

  // ---- 下限つきフロー（graph_flow/lower_bound_flow.hpp）----------------------------------------
  const LB_METHODS = ["maximum_flow", "feasible_flow", "feasible_circulation"];
  function lowerBoundFlow(input) {
    const n = integer(input.n, 1, 6, "頂点数 n "), method = input.method;
    if (!LB_METHODS.includes(method)) fail("呼ぶ関数は maximum_flow・feasible_flow・feasible_circulation から選んでください。");
    const circulation = method === "feasible_circulation";
    let s = -1, t = -1;
    if (!circulation) {
      s = integer(input.source, 0, n - 1, "始点 s "); t = integer(input.sink, 0, n - 1, "終点 t ");
      if (s === t) fail("始点と終点は別の頂点にしてください（C++ は assert で止まります）。");
    }
    const edges = rowsOf(input, "edges", 8, ["u", "v", "下限", "上限"], "辺");
    edges.forEach(([u, v, lo, hi], i) => {
      if (u < 0 || u >= n || v < 0 || v >= n) fail(`辺の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      integer(lo, 0, 20, `辺の ${i + 1} 行目の下限 `); integer(hi, 0, 20, `辺の ${i + 1} 行目の上限 `);
      if (hi < lo) fail(`辺の ${i + 1} 行目：下限 ${lo} が上限 ${hi} より大きいです（C++ は assert で止まります）。`);
    });
    const G = {n, directed: true, edges}, balance = Array(n).fill(0);
    let flow = edges.map(e => e[2]), hot = [], now = [], phase = "build", answer = null;
    const {steps, emit} = recorder(() => ({
      state: {flow: flow.slice(), balance: balance.slice()},
      panels: [graphPanel(answer === null ? "グラフ（辺の文字は 流量 [下限, 上限]。頂点の下は下限を移した過不足）" : "結果の流れ（辺の文字は 流量 [下限, 上限]）", G, {
        label: ([, , lo, hi], i) => `${flow[i]} [${lo},${hi}]`, mark: range(0, edges.length).filter(i => flow[i] > 0), activeEdges: hot, active: now,
        labels: circulation ? undefined : terminalLabels(n, s, t), sub: phase === "build" || phase === "feasible" ? range(0, n).map(v => `過不足 ${balance[v]}`) : undefined})]}));
    const net = new Dinic(n + 2);
    const sync = () => { flow = edges.map((e, i) => e[2] + net.getEdge(i).flow); };
    edges.forEach(([u, v, lo, hi]) => { net.addEdge(u, v, hi - lo); if (u !== v) { balance[u] -= lo; balance[v] += lo; } });
    emit("下限まで流したことにする", `各辺に下限だけ先に流したと考え、残りの容量 上限 − 下限 の辺を作ります。下限の分だけ、頂点に入る量と出る量がずれます（過不足 = 入る − 出る）。`);
    if (!circulation) { net.addEdge(t, s, Infinity); net.addEdge(s, t, Infinity); }
    let demand = 0;
    for (let v = 0; v < n; v++) { if (balance[v] > 0) { net.addEdge(n, v, balance[v]); demand += balance[v]; } else if (balance[v] < 0) net.addEdge(v, n + 1, -balance[v]); }
    phase = "feasible";
    emit("過不足を足した始点・終点で埋める", `入る量が多い頂点へ足した始点 S* から、出る量が多い頂点から足した終点 T* へ辺を張り、Dinic で ${demand} 流せるか調べます。${circulation ? "" : `s と t の間には容量 ∞ の辺を両向きに足します（s から t へいくら流してもよい）。`}`);
    const got = net.maxFlow(n, n + 1, demand, path => { sync(); hot = path.filter(id => (id >> 1) < edges.length).map(id => id >> 1); emit("増加路を 1 本流す", `S* から T* への増加路です。元の辺を通った分が、下限に上乗せした流量になります。`); });
    hot = [];
    if (got !== demand) {
      emit("nullopt：下限を満たせない", `S* から T* へ ${got} しか流せず、必要な ${demand} に届きません。下限をすべて満たす${circulation ? "循環流" : "流れ"}はありません。`);
      return {steps, answers: {}, result: {result: "nullopt"}};
    }
    sync();
    const valueOf = f => edges.reduce((acc, [u, v], i) => (u === v ? acc : acc + (u === s ? f[i] : 0) - (v === s ? f[i] : 0)), 0);
    phase = "result";
    if (method !== "maximum_flow") {
      answer = circulation ? {flow} : {value: valueOf(flow), flow};
      emit(circulation ? "完了：実行可能な循環流" : `完了：実行可能な流れ（value ${answer.value}）`, `必要な分を流せたので、下限〜上限を満たす${circulation ? "循環流" : "流れ"}が見つかりました。${circulation ? "" : `value は s から出る量 − 入る量 = ${answer.value} です（負のこともあります）。`}最大とは限りません。`);
      return {steps, answers: {}, result: circulation ? {flow: flow.length ? flow : "空"} : {value: answer.value, flow: flow.length ? flow : "空"}, raw: answer};
    }
    let total = valueOf(flow);
    emit(`実行可能な流れ（value ${total}）から始める`, "見つけた流れから、残余ネットワーク（増やせる分 上限 − f と、減らせる分 f − 下限）で s から t へ増加路を探して流量を増やします。");
    const residual = new Dinic(n), base = flow.slice();
    edges.forEach(([u, v, lo, hi], i) => { residual.addEdge(u, v, hi - base[i]); residual.addEdge(v, u, base[i] - lo); });
    const syncResidual = () => { flow = edges.map((e, i) => { const a = residual.getEdge(2 * i).flow, b = residual.getEdge(2 * i + 1).flow; return base[i] + a - b; }); };
    for (;;) {
      const added = residual.maxFlow(s, t, Infinity, path => { syncResidual(); hot = path.map(id => id >> 2); emit("s から t への増加路を流す", "前向きの辺は流量を増やし、逆向きの辺は流量を下限まで減らします。"); });
      total += added;
      if (added < Infinity) break;
    }
    syncResidual(); hot = [];
    answer = {value: total, flow};
    emit(`完了：最大流 ${total}`, `s から t への増加路がなくなったので、下限〜上限を満たす流れの中で value = ${total} が最大です。`);
    return {steps, answers: {}, result: {value: total, flow: flow.length ? flow : "空"}, raw: answer};
  }

  // ---- Project Selection（graph_flow/project_selection.hpp。最小カットで 0/1 を選ぶ）------------
  function projectSelection(input) {
    const n = integer(input.n, 1, 5, "変数の個数 n ");
    const ops = readOps(input, {add_cost: 3, add_profit: 2, add_penalty: 3, imply: 2, force: 2, add_pairwise: 6, solve: 0}, 10);
    const zero = Array(n).fill(0), one = Array(n).fill(0), penalties = [], hard = [], answers = {};
    let constant = 0, net = null, solved = null, hot = [];
    const S = n, T = n + 1;
    const networkPanel = () => {
      if (!net) return graphPanel("いまの罰金（u を選び v を選ばないと払う）と含意（太線、u を選ぶなら v も選ぶ）", {n, directed: true, edges: [...penalties.map(p => [p.from, p.to, p.cost]), ...hard.filter(p => p.from < n && p.to < n).map(p => [p.from, p.to, 0])]}, {
        label: (e, i) => (i < penalties.length ? String(e[2]) : "∞"), mark: range(penalties.length, penalties.length + hard.filter(p => p.from < n && p.to < n).length), activeEdges: hot});
      const m = net.edgeCount();
      return {title: "カットの網（S* 側に残る頂点 = true を選ぶ。辺の文字は 流量/容量）", graph: {n: n + 2, directed: true, labels: [...range(0, n).map(String), "S*", "T*"], columns: [[S], range(0, n), [T]],
        edges: range(0, m).map(i => { const e = net.getEdge(i); return [e.from, e.to, `${e.flow}/${e.capacity === Infinity ? "∞" : e.capacity}`, e.flow > 0 ? "mark" : ""]; }),
        classes: solved ? range(0, n + 2).map(v => (v < n ? solved.side[v] : v === S) ? "root" : "") : undefined, active: [], activeEdges: hot}};
    };
    const {steps, emit} = recorder(() => ({
      state: {constant, "when_false": zero.slice(), "when_true": one.slice()},
      panels: [networkPanel(), {title: "変数ごとの費用（x = false のとき・true のとき）", columns: ["変数", "false の費用", "true の費用", ...(solved ? ["選んだ値"] : [])],
        rows: range(0, n).map(v => [`x${v}`, zero[v], one[v], ...(solved ? [solved.side[v] ? "true" : "false"] : [])])}]}));
    emit("ProjectSelection(n) を作る", `0/1 変数 x0〜x${n - 1} の費用の和を最小にします。true（選ぶ）は最小カットの始点 S* 側、false は終点 T* 側に対応します。`, -1);
    ops.forEach((op, k) => {
      const [name, ...a] = op;
      const v = x => integer(x, 0, n - 1, `${k + 1} 番目の操作 ${name} の変数 `), c = (x, what) => integer(x, -20, 20, `${k + 1} 番目の操作 ${name} の ${what} `);
      net = null; solved = null; hot = [];
      if (name === "add_cost") { const x = v(a[0]), f = c(a[1], "false の費用"), t = c(a[2], "true の費用"); zero[x] += f; one[x] += t; emit(`add_cost(${a.join(", ")})`, `x${x} が false なら ${f}、true なら ${t} を足します。`, k); }
      else if (name === "add_profit") { const x = v(a[0]), p = c(a[1], "利益"); one[x] -= p; emit(`add_profit(${a.join(", ")})`, `x${x} を選ぶと利益 ${p}、つまり true の費用に ${0 - p} を足します（add_cost(${x}, 0, ${0 - p})）。`, k); }
      else if (name === "add_penalty") {
        const x = v(a[0]), y = v(a[1]), w = c(a[2], "罰金");
        if (w < 0) fail(`${k + 1} 番目の操作 add_penalty：罰金は 0 以上にしてください（C++ は assert で止まります）。`);
        if (x !== y && w) penalties.push({from: x, to: y, cost: w});
        hot = x !== y && w ? [penalties.length - 1] : [];
        emit(`add_penalty(${a.join(", ")})`, x !== y && w ? `x${x} = true かつ x${y} = false のとき ${w} 払います。カットでは辺 ${x} → ${y}（容量 ${w}）です。` : "同じ変数か罰金 0 なので何もしません。", k);
      } else if (name === "imply") {
        const x = v(a[0]), y = v(a[1]);
        if (x !== y) hard.push({from: x, to: y});
        emit(`imply(${a.join(", ")})`, x !== y ? `x${x} を選ぶなら x${y} も選ぶ、という必ず守る条件です。カットでは容量「ソフトな辺の総和 + 1」の辺 ${x} → ${y} にします（切ると必ず損）。` : "同じ変数なので何もしません。", k);
      } else if (name === "force") {
        const x = v(a[0]), b = integer(a[1], 0, 1, `${k + 1} 番目の操作 force の値 `);
        hard.push(b ? {from: S, to: x} : {from: x, to: T});
        emit(`force(${a.join(", ")})`, `x${x} を ${b ? "true" : "false"} に固定します。カットでは ${b ? `S* → ${x}` : `${x} → T*`} の切れない辺です。`, k);
      } else if (name === "add_pairwise") {
        const x = v(a[0]), y = v(a[1]), [e00, e01, e10, e11] = a.slice(2).map((z, i) => c(z, ["e00", "e01", "e10", "e11"][i]));
        if (x === y) { zero[x] += e00; one[x] += e11; emit(`add_pairwise(${a.join(", ")})`, `同じ変数なので add_cost(${x}, ${e00}, ${e11}) と同じです。`, k); return; }
        const A = e11 - e01, B = e01 - e00, C = e10 - e00 - A;
        if (C < 0) fail(`${k + 1} 番目の操作 add_pairwise：e00 + e11 ≤ e01 + e10 でない（劣モジュラでない）ので最小カットにできません（C++ は invalid_argument を投げます）。`);
        constant += e00; one[x] += A; one[y] += B;
        if (C) penalties.push({from: x, to: y, cost: C});
        hot = C ? [penalties.length - 1] : [];
        emit(`add_pairwise(${a.join(", ")})`, `費用の表 (x${x}, x${y}) → e00 = ${e00}, e01 = ${e01}, e10 = ${e10}, e11 = ${e11} を、定数 ${e00}、x${x} の true に ${A}、x${y} の true に ${B}、罰金 ${x} → ${y} に ${C} と分けます（C = e10 − e00 − (e11 − e01) ≥ 0 が条件）。`, k);
      } else {
        net = new Dinic(n + 2);
        let base = constant, soft = 0;
        const edge = (u, w, cap) => { net.addEdge(u, w, cap); soft += cap; };
        for (let x = 0; x < n; x++) {
          if (zero[x] <= one[x]) { base += zero[x]; edge(x, T, one[x] - zero[x]); }
          else { base += one[x]; edge(S, x, zero[x] - one[x]); }
        }
        for (const p of penalties) edge(p.from, p.to, p.cost);
        let limit = soft;
        if (hard.length) { limit = soft + 1; for (const p of hard) net.addEdge(p.from, p.to, limit); }
        emit("solve()：カットの網を作る", `各変数の小さい方の費用を定数（${base}）にまとめ、差を ${"x → T*（true にすると払う）か S* → x（false にすると払う）"} の容量にします。罰金はそのままの辺、必ず守る条件は容量 ${limit}（ソフトな辺の総和 ${soft} + 1）の辺です。`, k);
        const flow = net.maxFlow(S, T, limit, path => { hot = path.map(id => id >> 1); emit("増加路を流す", "S* から T* への増加路です。最大流 = 最小カットの容量が、定数に足す費用になります。", k); });
        hot = [];
        if (hard.length && flow === limit) {
          answers[k] = "nullopt";
          emit("solve() = nullopt", `流量が ${limit} に達しました。必ず守る条件の辺を切らないと分けられないので、条件を全部満たす選び方はありません。`, k);
          return;
        }
        const side = net.minCut(S).slice(0, n);
        solved = {side, cost: base + flow};
        answers[k] = `${base + flow} ${bits(side)}`;
        emit(`solve() = 費用 ${base + flow}`, `最大流 ${flow} を流し切り、残余辺で S* から届く変数を true にします：${bits(side)}。費用は 定数 ${base} + カット ${flow} = ${base + flow} です。`, k);
      }
    });
    const last = ops.map(op => op[0]).lastIndexOf("solve");
    return {steps, answers, result: {size: n, answer: last >= 0 ? answers[last] : "solve をまだ呼んでいません"}};
  }

  // ---- 動的な単位容量フロー（graph_flow/dynamic_unit_flow.hpp）-------------------------------
  function dynamicUnitFlow(input) {
    const n = integer(input.n, 2, 6, "頂点数 n ");
    const s = integer(input.source, 0, n - 1, "始点 source "), t = integer(input.sink, 0, n - 1, "終点 sink ");
    if (s === t) fail("始点と終点は別の頂点にしてください（C++ は invalid_argument を投げます）。");
    const ops = readOps(input, {add_edge: 3, set_enabled: 2, value: 0, min_cut: 0}, 10);
    const arcs = [{from: t, to: s, cap: 0}, {from: s, to: t, cap: 0}], adj = range(0, n).map(() => []), enabled = [], answers = {};
    adj[t].push(0); adj[s].push(1);
    let value = 0, hot = [], cut = null, now = [];
    const edgeList = () => enabled.map((_, i) => [arcs[2 + 2 * i].from, arcs[2 + 2 * i].to]);
    const flowOf = i => arcs[3 + 2 * i].cap;
    const {steps, emit} = recorder(() => ({
      state: {value, flow: enabled.map((_, i) => flowOf(i)), enabled: bits(enabled)},
      panels: [graphPanel(cut ? "最小カット（太枠が始点側）" : "単位容量の辺（文字は 流量/容量。点線は無効な辺、太線は流れている辺）", {n, directed: true, edges: edgeList()}, {
        label: (e, i) => `#${i} ${flowOf(i)}/${enabled[i] ? 1 : 0}`, dashed: range(0, enabled.length).filter(i => !enabled[i]), mark: range(0, enabled.length).filter(i => flowOf(i) > 0),
        activeEdges: hot, active: now, labels: terminalLabels(n, s, t), classes: cut ? range(0, n).map(v => (cut[v] ? "root" : "")) : undefined})]}));
    const augment = (from, to, repair) => {
      if (from === to) return [];
      const parent = Array(n).fill(-1), queue = [from];
      parent[from] = -2;
      for (let h = 0; h < queue.length && parent[to] === -1; h++) {
        const v = queue[h];
        for (const id of adj[v]) if ((repair || id >= 2) && arcs[id].cap && parent[arcs[id].to] === -1) { parent[arcs[id].to] = id; queue.push(arcs[id].to); }
      }
      if (parent[to] === -1) return null;
      const path = [];
      for (let v = to; v !== from; v = arcs[parent[v]].from) { --arcs[parent[v]].cap; ++arcs[parent[v] ^ 1].cap; path.push(parent[v]); }
      return path.reverse();
    };
    const shown = path => path.filter(id => id >= 2).map(id => (id - 2) >> 1);
    emit("DynamicUnitFlow(n, s, t) を作る", `容量 1 の有向辺を足したり、有効・無効を切り替えたりしながら、${s} から ${t} への最大流 value を保ちます。辺の番号は変わりません。`, -1);
    ops.forEach((op, k) => {
      const [name, ...a] = op;
      cut = null; hot = []; now = [];
      if (name === "add_edge") {
        const u = integer(a[0], 0, n - 1, `${k + 1} 番目の操作 add_edge の u `), v = integer(a[1], 0, n - 1, `${k + 1} 番目の操作 add_edge の v `), en = integer(a[2], 0, 1, `${k + 1} 番目の操作 add_edge の enabled `);
        const id = arcs.length;
        arcs.push({from: u, to: v, cap: en}, {from: v, to: u, cap: 0}); adj[u].push(id); adj[v].push(id + 1); enabled.push(!!en);
        const path = en ? augment(s, t, false) : null;
        if (path) ++value;
        hot = path ? shown(path) : [enabled.length - 1];
        answers[k] = enabled.length - 1;
        emit(`add_edge(${u}, ${v}${en ? "" : ", false"}) = ${enabled.length - 1}`, `${en ? `辺を足し、残余グラフで ${s} から ${t} への増加路を BFS で 1 本探します。${path ? `見つかったので value = ${value}。` : "見つからないので value は変わりません。"}` : "無効な辺として足します（容量 0）。"}単位容量なので、1 本足しても流量は高々 1 しか増えません。`, k);
      } else if (name === "set_enabled") {
        if (!Number.isInteger(a[0]) || a[0] < 0 || a[0] >= enabled.length) fail(`${k + 1} 番目の操作 set_enabled：辺の番号は 0〜${enabled.length - 1} にしてください（C++ は out_of_range を投げます）。`);
        const id = a[0], en = !!integer(a[1], 0, 1, `${k + 1} 番目の操作 set_enabled の値 `), from = arcs[2 + 2 * id].from, to = arcs[2 + 2 * id].to, had = flowOf(id);
        if (enabled[id] === en) { answers[k] = value; emit(`set_enabled(${id}, ${en}) = ${value}`, "すでにその状態なので何もしません。", k); return; }
        enabled[id] = en;
        const at = 2 + 2 * id;
        if (en) {
          arcs[at].cap = 1;
          const path = augment(s, t, false);
          if (path) ++value;
          hot = path ? shown(path) : [id];
          answers[k] = value;
          emit(`set_enabled(${id}, true) = ${value}`, `辺 #${id} の容量を 1 に戻し、増加路を 1 本探します。${path ? "見つかったので value が 1 増えました。" : "見つかりません。"}`, k);
        } else {
          arcs[at].cap = 0;
          if (had) {
            arcs[at ^ 1].cap = 0; arcs[1].cap = value;
            const repair = augment(from, to, true);
            if (!repair) fail("unit flow repair failed（C++ は logic_error を投げます）");
            value = arcs[1].cap; arcs[0].cap = arcs[1].cap = 0;
            hot = [id, ...shown(repair)]; now = [from, to];
            emit(`辺 #${id} を無効にする：流れを付け替える`, `流れていた辺 #${id}（${from} → ${to}）を消すので、${from} から ${to} への別の道を残余グラフで探して 1 単位を付け替えます。見つからなければ t → s の補助の辺（容量 value）を通って流れを 1 つ取り消します。value = ${value}。`, k);
            const path = augment(s, t, false);
            if (path) ++value;
            hot = path ? shown(path) : []; now = [];
            answers[k] = value;
            emit(`set_enabled(${id}, false) = ${value}`, path ? "取り消した分を、別の増加路で取り戻しました。" : "ほかに増加路はありません。", k);
          } else {
            hot = [id]; answers[k] = value;
            emit(`set_enabled(${id}, false) = ${value}`, "流れていない辺なので、容量を 0 にするだけです。", k);
          }
        }
      } else if (name === "value") {
        answers[k] = value;
        emit(`value() = ${value}`, "いまの最大流の値です。", k);
      } else {
        cut = Array(n).fill(false); cut[s] = true;
        for (const queue = [s]; queue.length;) { const v = queue.shift(); for (const id of adj[v]) if (id >= 2 && arcs[id].cap && !cut[arcs[id].to]) { cut[arcs[id].to] = true; queue.push(arcs[id].to); } }
        answers[k] = set(range(0, n).filter(v => cut[v]));
        emit(`min_cut() = ${answers[k]}`, "残余グラフで始点から届く頂点です（補助の辺は使いません）。", k);
      }
    });
    return {steps, answers, result: {value, edges: enabled.length, enabled: enabled.length ? bits(enabled) : "辺なし"}};
  }

  // ---- 一般グラフの最大重みマッチング（graph_flow/general_weighted_matching.hpp と detail/weighted_blossom.hpp）----
  // detail/weighted_blossom.hpp（Boost Graph の重み付き Blossom を取り込んだもの）を、同じ順・同じ判定のまま移した。
  // Boost の辺記述子は {k: 辺番号, s: 出発, t: 行き先}。無向辺の両向きは k が同じなら同じ辺として扱う（Boost の == と同じ）。
  const S_LABEL = 1, T_LABEL = 2, LABEL_NAME = ["—", "S", "T"];
  class WeightedBlossom {
    constructor(n, bedges, hooks) {
      this.n = n; this.bedges = bedges; this.hooks = hooks || {};
      this.out = range(0, n).map(() => []);
      bedges.forEach(({u, v}, k) => { this.out[u].push({k, s: u, t: v}); this.out[v].push({k, s: v, t: u}); });
      this.mate = Array(n).fill(-1);
      this.trivial = range(0, n).map(x => ({parent: null, base: x, label: 0, nontrivial: false, treeEdge: [0, 0], treeRoot: -1, bestEdge: null}));
      this.blossoms = []; this.nextName = 1;
      this.top = this.trivial.slice();
      let maxWeight = 0;
      for (const e of bedges) maxWeight = Math.max(maxWeight, e.w);
      this.dual = Array(n).fill(maxWeight);   // weight_factor = 2 なので、初期値は最大重み × (2 / 2)
      this.bestEdge = Array(n).fill(null);
      this.queue = [];
    }
    weight(e) { return this.bedges[e.k].w; }
    static forVertices(b, f) {
      if (!b.nontrivial) { f(b.base); return; }
      const stack = [b];
      while (stack.length) { const cur = stack.pop(); for (const sub of cur.subs) { if (sub.b.nontrivial) stack.push(sub.b); else f(sub.b.base); } }
    }
    updateTop(b) { WeightedBlossom.forVertices(b, x => { this.top[x] = b; }); }
    slack(e) { return this.dual[e.s] + this.dual[e.t] - 2 * this.weight(e); }
    clearBestEdge() {
      for (let x = 0; x < this.n; x++) { this.bestEdge[x] = null; this.trivial[x].bestEdge = null; }
      for (const b of this.blossoms) { b.bestEdge = null; b.bestEdgeSet = []; }
    }
    addDelta2(y, e, slack) { if (this.bestEdge[y] === null || slack < this.slack(this.bestEdge[y])) this.bestEdge[y] = e; }
    leastDelta2() {
      const best = {edge: null, slack: 0};
      for (let x = 0; x < this.n; x++) if (this.top[x].label === 0 && this.bestEdge[x] !== null) update(best, this.bestEdge[x], this.slack(this.bestEdge[x]));
      return best;
    }
    addDelta3(b, e, slack) {
      if (b.bestEdge === null || slack < this.slack(b.bestEdge)) b.bestEdge = e;
      if (b.nontrivial) b.bestEdgeSet.push(e);
    }
    mergeDelta3(blossom) {
      const tmp = range(0, this.n).map(() => ({edge: null, slack: 0}));
      for (const sub of blossom.subs) {
        const b = sub.b;
        if (b.label !== S_LABEL) continue;
        b.bestEdge = null;
        if (b.nontrivial) {
          for (const e of b.bestEdgeSet) { const by = this.top[e.t]; if (this.top[e.s] !== by) update(tmp[by.base], e, this.slack(e)); }
          b.bestEdgeSet = [];
        } else {
          for (const e of this.out[b.base]) { const by = this.top[e.t]; if (by !== blossom && by.label === S_LABEL && this.weight(e) >= 0) update(tmp[by.base], e, this.slack(e)); }
        }
      }
      const best = {edge: null, slack: 0};
      for (const item of tmp) if (item.edge !== null) { blossom.bestEdgeSet.push(item.edge); update(best, item.edge, item.slack); }
      blossom.bestEdge = best.edge;
    }
    leastDelta3() {
      const best = {edge: null, slack: 0};
      for (let x = 0; x < this.n; x++) { const b = this.top[x]; if (b.label === S_LABEL && b.bestEdge !== null) update(best, b.bestEdge, this.slack(b.bestEdge)); }
      return best;
    }
    enqueue(b) { WeightedBlossom.forVertices(b, x => this.queue.push(x)); }
    tracePaths(x, y) {
      const path = [[x, y]];
      while (x !== -1) { const bx = this.top[x]; x = bx.treeEdge[0]; if (x !== -1) path.unshift(bx.treeEdge.slice()); }
      while (y !== -1) { const by = this.top[y]; y = by.treeEdge[0]; if (y !== -1) path.push([by.treeEdge[1], y]); }
      while (path[0][1] === path[path.length - 1][0]) { path.shift(); path.pop(); }
      return path;
    }
    makeBlossom(path) {
      const subs = path.map(edge => this.top[edge[0]]);
      const blossom = {parent: null, base: subs[0].base, label: 0, nontrivial: true, treeEdge: [0, 0], treeRoot: -1, bestEdge: null,
        subs: subs.map((b, i) => ({b, edge: path[i].slice()})), dualVar: 0, bestEdgeSet: [], name: `B${this.nextName++}`};
      this.blossoms.push(blossom);
      for (const b of subs) { b.parent = blossom; if (b.label === T_LABEL) this.enqueue(b); }
      this.updateTop(blossom);
      blossom.label = S_LABEL; blossom.treeEdge = subs[0].treeEdge.slice(); blossom.treeRoot = subs[0].treeRoot;
      this.mergeDelta3(blossom);
      return blossom;
    }
    expandT(blossom) {
      for (const sub of blossom.subs) { sub.b.parent = null; sub.b.label = 0; this.updateTop(sub.b); }
      const entry = this.top[blossom.treeEdge[1]], subs = blossom.subs;
      const entryPos = subs.findIndex(sub => sub.b === entry);
      let [x, y] = blossom.treeEdge, i = entryPos;
      this.quiet = true;   // 木のつなぎ直しは「ほどく」の 1 手順にまとめて見せる
      if (entryPos % 2 === 0) {
        while (i !== 0) { this.extend(x, y); i -= 2; [y, x] = subs[i].edge; }
      } else {
        while (i !== subs.length) { this.extend(x, y); i++; [x, y] = subs[i].edge; i++; }
      }
      this.quiet = false;
      const base = subs[0].b;
      base.label = T_LABEL; base.treeEdge = [x, y]; base.treeRoot = blossom.treeRoot;
      this.blossoms.splice(this.blossoms.indexOf(blossom), 1);
    }
    augmentBlossomRec(blossom, entry, stack) {
      const subs = blossom.subs, entryPos = subs.findIndex(sub => sub.b === entry), len = subs.length;
      let i = entryPos;
      while (i !== 0 && i !== len) {
        let x, y, bx, by;
        if (entryPos % 2 === 0) { i--; by = subs[i].b; i--; bx = subs[i].b; [x, y] = subs[i].edge; }
        else { i++; [x, y] = subs[i].edge; bx = subs[i].b; i++; by = i === len ? subs[0].b : subs[i].b; }
        this.mate[x] = y; this.mate[y] = x;
        if (bx.nontrivial) stack.push([bx, this.trivial[x]]);
        if (by.nontrivial) stack.push([by, this.trivial[y]]);
      }
      if (entryPos !== 0) blossom.subs = [...subs.slice(entryPos), ...subs.slice(0, entryPos)];
      blossom.base = entry.base;
    }
    augmentBlossom(blossom, entry) {
      const stack = [[blossom, entry]];
      while (stack.length) {
        const [outer, innerEntry] = stack[stack.length - 1], inner = innerEntry.parent;
        if (inner !== outer) stack[stack.length - 1] = [outer, inner];
        else stack.pop();
        this.augmentBlossomRec(inner, innerEntry, stack);
      }
    }
    augmentMatching(path) {
      for (let i = 0; i < path.length; i += 2) {
        const [x, y] = path[i];
        if (this.top[x].nontrivial) this.augmentBlossom(this.top[x], this.trivial[x]);
        if (this.top[y].nontrivial) this.augmentBlossom(this.top[y], this.trivial[y]);
        this.mate[x] = y; this.mate[y] = x;
      }
    }
    refreshQueue() { this.queue = this.queue.filter(x => this.top[x].label === S_LABEL); }
    refreshDelta3(b) {
      if (b.bestEdge === null) return;
      if (b.nontrivial) {
        const best = {edge: null, slack: 0};
        b.bestEdgeSet = b.bestEdgeSet.filter(e => { if (this.top[e.t].label === S_LABEL) { update(best, e, this.slack(e)); return true; } return false; });
        b.bestEdge = best.edge;
      } else if (this.top[b.bestEdge.t].label !== S_LABEL) {
        const best = {edge: null, slack: 0};
        for (const e of this.out[b.base]) { const by = this.top[e.t]; if (by !== b && by.label === S_LABEL) update(best, e, this.slack(e)); }
        b.bestEdge = best.edge;
      }
    }
    recomputeVertexBest(x) {
      const best = {edge: null, slack: 0};
      for (const e of this.out[x]) if (this.top[e.t].label === S_LABEL) update(best, e, this.slack(e));
      this.bestEdge[x] = best.edge;
    }
    removeTrees(r1, r2) {
      const formerS = [];
      for (let x = 0; x < this.n; x++) {
        const b = this.top[x];
        if (!b.parent && b.label !== 0 && (b.treeRoot === r1 || b.treeRoot === r2)) { if (b.label === S_LABEL) formerS.push(b); b.label = 0; }
      }
      const blossomRecompute = Array(this.n).fill(false), vertexRecompute = Array(this.n).fill(false);
      for (const b of formerS) {
        b.bestEdge = null;
        if (b.nontrivial) b.bestEdgeSet = [];
        WeightedBlossom.forVertices(b, x => {
          vertexRecompute[x] = true;
          for (const e of this.out[x]) {
            const by = this.top[e.t];
            if (by.label === S_LABEL) blossomRecompute[by.base] = true;
            if (by.label !== S_LABEL) { const best = this.bestEdge[e.t]; if (best !== null && best.k === e.k) vertexRecompute[e.t] = true; }
          }
        });
      }
      for (let x = 0; x < this.n; x++) if (blossomRecompute[x]) this.refreshDelta3(this.top[x]);
      for (let x = 0; x < this.n; x++) if (vertexRecompute[x]) this.recomputeVertexBest(x);
      this.refreshQueue();
    }
    extend(x, y) {
      const bx = this.top[x], by = this.top[y];
      by.label = T_LABEL; by.treeEdge = [x, y]; by.treeRoot = bx.treeRoot;
      const y2 = by.base, z = this.mate[y2], bz = this.top[z];
      bz.label = S_LABEL; bz.treeEdge = [y2, z]; bz.treeRoot = by.treeRoot;
      this.enqueue(bz);
      if (this.hooks.extend && !this.quiet) this.hooks.extend(x, y, y2, z);
    }
    addStoS(x, y) {
      const bx = this.top[x], by = this.top[y], path = this.tracePaths(x, y);
      if (this.top[path[0][0]] === this.top[path[path.length - 1][1]]) {
        const b = this.makeBlossom(path);
        if (this.hooks.blossom) this.hooks.blossom(b, path, x, y);
        return false;
      }
      const roots = [bx.treeRoot, by.treeRoot];
      this.removeTrees(roots[0], roots[1]);
      this.augmentMatching(path);
      if (this.hooks.augment) this.hooks.augment(path, roots, x, y);
      return true;
    }
    scan() {
      while (this.queue.length) {
        const x = this.queue.shift();
        if (this.hooks.scan) this.hooks.scan(x);
        for (const e of this.out[x]) {
          const y = e.t, bx = this.top[x], by = this.top[y];
          if (bx === by) continue;
          if (this.weight(e) < 0) continue;
          const slack = this.slack(e);
          if (slack <= 0) {
            if (by.label === 0) this.extend(x, y);
            else if (by.label === S_LABEL && this.addStoS(x, y)) return true;
          } else if (by.label === S_LABEL) this.addDelta3(bx, e, slack);
          if (by.label !== S_LABEL) this.addDelta2(y, e, slack);
        }
      }
      return false;
    }
    deltaStep() {
      const delta = {kind: 1, value: Infinity, edge: null, blossom: null};
      for (let x = 0; x < this.n; x++) if (this.top[x].label === S_LABEL) delta.value = Math.min(delta.value, this.dual[x]);
      let best = this.leastDelta2();
      if (best.edge !== null && best.slack <= delta.value) Object.assign(delta, {kind: 2, edge: best.edge, value: best.slack});
      best = this.leastDelta3();
      if (best.edge !== null && Math.trunc(best.slack / 2) <= delta.value) Object.assign(delta, {kind: 3, edge: best.edge, value: Math.trunc(best.slack / 2)});
      for (const b of this.blossoms) if (!b.parent && b.label === T_LABEL && Math.trunc(b.dualVar / 2) <= delta.value) Object.assign(delta, {kind: 4, blossom: b, value: Math.trunc(b.dualVar / 2)});
      return delta;
    }
    applyDelta(delta) {
      if (delta === Infinity) return;   // S 頂点がない（C++ は numeric_limits::max を引くが、変わる頂点がない）
      for (let x = 0; x < this.n; x++) { const b = this.top[x]; if (b.label === S_LABEL) this.dual[x] -= delta; else if (b.label === T_LABEL) this.dual[x] += delta; }
      for (const b of this.blossoms) if (!b.parent) { if (b.label === S_LABEL) b.dualVar += 2 * delta; else if (b.label === T_LABEL) b.dualVar -= 2 * delta; }
    }
    stage() {
      for (;;) {
        if (this.scan()) return true;
        const delta = this.deltaStep();
        this.applyDelta(delta.value);
        if (this.hooks.delta) this.hooks.delta(delta);
        if (delta.kind === 2) {
          let x = delta.edge.s, y = delta.edge.t;
          if (this.top[x].label !== S_LABEL) [x, y] = [y, x];
          this.extend(x, y);
        } else if (delta.kind === 3) {
          if (this.addStoS(delta.edge.s, delta.edge.t)) return true;
        } else if (delta.kind === 4) {
          this.expandT(delta.blossom);
          if (this.hooks.expand) this.hooks.expand(delta.blossom);
        } else return false;
      }
    }
    run() {
      for (let x = 0; x < this.n; x++) { const b = this.top[x]; b.label = S_LABEL; b.treeEdge = [-1, x]; b.treeRoot = x; this.queue.push(x); }
      if (this.hooks.start) this.hooks.start();
      while (this.stage()) ;
      this.queue = [];
      this.clearBestEdge();
      return this.mate.slice();
    }
  }
  function update(best, e, s) { if (best.edge === null || s < best.slack) { best.edge = e; best.slack = s; } }

  function generalWeightedMatching(input) {
    const {n, edges} = readUndirected(input, {minN: 0, maxN: 8, maxM: 12, lo: -99, hi: 99, what: "重み"});
    // 端点の組ごとに、重みが正で最大の辺（同じ重みなら先の辺）を 1 本だけ残す。Boost へは std::map のキーの順（小さい端点、大きい端点）に入れる
    const best = new Map();
    edges.forEach(([u, v, c], id) => {
      if (u === v || c <= 0) return;
      const key = Math.min(u, v) * 64 + Math.max(u, v);
      if (!best.has(key) || edges[best.get(key)][2] < c) best.set(key, id);
    });
    const kept = [...best.entries()].sort((a, b) => a[0] - b[0]).map(([, id]) => id);
    const bedges = kept.map(id => ({u: edges[id][0], v: edges[id][1], w: edges[id][2], id}));
    const why = edges.map(([u, v, c], id) => (u === v ? "ループ" : c <= 0 ? "重み 0 以下" : kept.includes(id) ? "" : "同じ組でより重い辺がある"));
    const dropped = edges.flatMap((e, id) => (why[id] ? [id] : []));
    let wb = null, activeV = [], activeE = [], done = null;
    const keptByOrig = new Map(kept.map((id, k) => [id, k]));
    const blossomOf = v => { if (!wb) return null; let b = wb.top[v]; return b.nontrivial ? b : null; };
    const {steps, emit} = recorder(() => {
      const mate = wb ? wb.mate : Array(n).fill(-1);
      const matched = edges.flatMap(([u, v], id) => (keptByOrig.has(id) && mate[u] === v && u !== v ? [id] : []));
      const top = range(0, n).map(v => { const b = blossomOf(v); return b ? b.name : null; });
      const sub = range(0, n).map(v => (wb ? `${LABEL_NAME[wb.top[v].label]} · ${wb.dual[v]}` : ""));
      const panels = [graphPanel(done ? "求めたマッチング（太線）" : "グラフ（辺の文字は重み。太線はいまのマッチング、点線は使わない辺。下の文字はラベル · 双対変数 y（2 倍した値））",
        {n, directed: false, edges}, {label: e => String(e[2]), mark: matched, dashed: dropped, sub, top, labels: range(0, n).map(String),
          classes: range(0, n).map(v => (wb && wb.top[v].label === S_LABEL ? "root" : wb && wb.top[v].label === T_LABEL ? "red" : "")), active: activeV, activeEdges: activeE})];
      if (wb) {
        panels.push({title: "頂点（S は太枠、T は点線の枠。y は重みを 2 倍した単位）", columns: ["頂点", "相手 mate", "ラベル", "y", "属する花", "木の根"],
          rows: range(0, n).map(v => { const b = wb.top[v]; return [v, mate[v] < 0 ? "—" : mate[v], LABEL_NAME[b.label], wb.dual[v], b.nontrivial ? b.name : "—", b.label ? b.treeRoot : "—"]; }), hot: activeV});
        if (wb.blossoms.length) panels.push({title: "花（奇数長の交互閉路を 1 つの頂点のように縮めたもの。z は花の双対変数）", columns: ["花", "部分（閉路の順）", "底 base", "ラベル", "z"],
          rows: wb.blossoms.map(b => [b.name + (b.parent ? `（${b.parent.name} の中）` : ""), b.subs.map(s => (s.b.nontrivial ? s.b.name : s.b.base)).join(" → "), b.base, b.parent ? "—" : LABEL_NAME[b.label], b.dualVar])});
        panels.push({title: "走査待ちの S 頂点（scan_queue）", strip: wb.queue.length ? wb.queue.slice() : ["空"]});
      }
      return {state: {vertex_mate: mate.slice(), vertex_dual: wb ? wb.dual.slice() : [], scan_queue: wb ? wb.queue.slice() : [],
        blossoms: wb ? wb.blossoms.map(b => `${b.name}: ${b.subs.map(s => (s.b.nontrivial ? s.b.name : s.b.base)).join(" ")}`) : []}, panels};
    });
    const edgeIdOf = (x, y) => { const k = best.get(Math.min(x, y) * 64 + Math.max(x, y)); return k === undefined ? -1 : k; };
    emit("Boost のグラフを作る", `${dropped.length ? `点線の辺（${dropped.map(id => `#${id}：${why[id]}`).join("、")}）は使いません。` : ""}残る ${kept.length} 本を、端点の組の小さい順に Boost の無向グラフへ入れます。${kept.length ? "" : "辺がないので空のマッチングを返します。"}`, 0);
    if (!kept.length) {
      done = true;
      emit("完了：重み 0", "使える辺がないので、どの頂点も組みません。", 0);
      return {steps, answers: {}, result: {weight: 0, edges: 0, mate: Array(n).fill(-1)}, raw: {weight: 0, mate: Array(n).fill(-1), mate_edge: Array(n).fill(-1), edge_ids: []}};
    }
    const pathText = path => path.map(([x, y]) => `${x}−${y}`).join(", ");
    wb = new WeightedBlossom(n, bedges, {
      start() { activeV = []; activeE = []; emit("全頂点に S をつける", `双対変数 y は「最大の重み × 2 ÷ 2」= ${Math.max(...bedges.map(e => e.w))} から始めます（C++ は整数の重みを 2 倍して扱い、辺 u−v の余裕を y[u] + y[v] − 2 × 重み とします）。どの頂点も 1 頂点だけの交互木の根です。`, 0); },
      scan(x) { activeV = [x]; activeE = []; },
      extend(x, y, y2, z) {
        activeV = [y, z]; activeE = [edgeIdOf(x, y), edgeIdOf(y2, z)];
        emit(`木を伸ばす：${x} → ${y}（T）→ ${z}（S）`, `S 頂点 ${x} から余裕 0 の辺で、ラベルのない ${y} に届きました。${y} の側に T、その相手 ${z} の側に S をつけ、${z} 側の頂点を走査待ちに入れます。`, 0);
      },
      blossom(b, path, x, y) {
        activeV = []; WeightedBlossom.forVertices(b, v => activeV.push(v)); activeE = [edgeIdOf(x, y)];
        emit(`花 ${b.name} を作る`, `S 頂点 ${x} と ${y} が余裕 0 の辺でつながり、同じ交互木の中で奇数長の閉路（${pathText(path)}）ができました。閉路を花 ${b.name} として縮め、全体に S をつけます（底は ${b.base}）。もと T だった頂点も走査待ちに入れます。`, 0);
      },
      augment(path, roots, x, y) {
        activeV = path.flatMap(e => e); activeE = path.map(([a, c]) => edgeIdOf(a, c));
        emit(`増加：${x}−${y} で 2 つの木がつながる`, `根 ${roots[0]} と根 ${roots[1]} の木が余裕 0 の辺でつながりました。増加路（${pathText(path)}）に沿って、マッチングの辺とそうでない辺を入れ替えます（花の中も底をずらして組み直します）。2 つの木のラベルを外し、ほかの木はそのまま続けます。`, 0);
      },
      delta(d) {
        activeV = []; activeE = d.edge ? [edgeIdOf(d.edge.s, d.edge.t)] : [];
        const text = {1: `S 頂点の y の最小 ${d.value} だけ下げます。これで S 頂点の y が 0 になり、もう良くならないので終わります。`,
          2: `S 頂点からラベルのない頂点への辺 ${d.edge ? `${d.edge.s}−${d.edge.t}` : ""} の余裕 ${d.value} がいちばん小さいので、S の y を ${d.value} 下げ、T の y を ${d.value} 上げます。この辺の余裕が 0 になります。`,
          3: `S どうしの辺 ${d.edge ? `${d.edge.s}−${d.edge.t}` : ""} の余裕の半分 ${d.value} がいちばん小さいので、S の y を ${d.value} 下げます（両端が S なので余裕は 2 × ${d.value} 減って 0 になる）。`,
          4: `T の花 ${d.blossom ? d.blossom.name : ""} の z の半分 ${d.value} がいちばん小さいので、そこまで動かします。z が 0 になった花はほどきます。`}[d.kind];
        if (d.value === Infinity) { emit("S の頂点が残っていない", "どの頂点も組になり、S のラベルの頂点がありません。もう増やせないので終わります（C++ は δ1 を型の最大値にして止まります）。", 0); return; }
        emit(`双対を動かす（δ${d.kind} = ${d.value}）`, text, 0);
      },
      expand(b) {
        activeV = []; activeE = [];
        emit(`花 ${b.name} をほどく`, `z が 0 になった T の花をもとの部分に戻し、入口から底まで偶数本の辺をたどって交互木をつなぎ直します。`, 0);
      },
    });
    const mate = wb.run();
    const mateEdge = mate.map((u, v) => (u < 0 ? -1 : best.get(Math.min(u, v) * 64 + Math.max(u, v))));
    const edgeIds = [];
    let weight = 0;
    for (let v = 0; v < n; v++) if (mate[v] >= 0 && v < mate[v]) { edgeIds.push(mateEdge[v]); weight += edges[mateEdge[v]][2]; }
    activeV = []; activeE = []; done = true;
    emit(`完了：重み ${weight}`, `S 頂点の y が 0 になったので止まります。選んだ辺 ${edgeIds.length ? edgeIds.map(id => `#${id}`).join(", ") : "なし"} の重みの和 ${weight} が最大です（本数の多さは問いません）。`, 0);
    return {steps, answers: {}, result: {weight, edges: edgeIds.length, mate: mate.map(u => u)}, raw: {weight, mate, mate_edge: mateEdge, edge_ids: edgeIds}};
  }

  const MODELS = {push_relabel: pushRelabel, stoer_wagner: stoerWagner, gomory_hu_tree: gomoryHu, bipartite_vertex_cover: bipartiteVertexCover,
    dulmage_mendelsohn: dulmageMendelsohn, bipartite_edge_coloring: bipartiteEdgeColoring, maximum_weight_bipartite_matching: maximumWeightBipartiteMatching,
    rank_maximal_matching: rankMaximalMatching, min_cost_b_flow: minCostBFlow, min_cost_circulation: minCostCirculation, cost_scaling_b_flow: costScalingBFlow,
    lower_bound_flow: lowerBoundFlow, project_selection: projectSelection, dynamic_unit_flow: dynamicUnitFlow,
    general_weighted_matching: generalWeightedMatching};
  function run(id, input) {
    if (!MODELS[id]) fail(`未知の図解 ${id}`);
    return MODELS[id](clone(input));
  }
  const api = {ids: Object.keys(MODELS), run, Dinic, hopcroftKarp, kosaraju, solveAssignment, layers, WeightedBlossom};
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.GraphFlowVariants = api;
})(typeof globalThis === "object" ? globalThis : this);
