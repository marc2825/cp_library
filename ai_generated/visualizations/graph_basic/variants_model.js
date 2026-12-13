// グラフの基本（graph_basic）のうち、旧ページから移した図解の教材用モデル。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ graph_basic/*.hpp の C++ と同じ手順・返り値で動かす
// （優先度付きキュー・Radix Heap・バケツ・deque の取り出し順、多重辺・自己ループの扱い、同じ値のときの選び方まで C++ に合わせる）。
//
//   GraphBasicVariants.run(id, input) → {steps, answers, result}
//   step = {title, detail, op（-1 は構築・初期状態）, state（C++ のメンバー名 → 値。変化の欄に出す）, panels（図の部品）}
//   panel = {title, place?: "figure" | "details", hot?, fresh?} と、次のどれか 1 つ
//     graph: {n, directed, edges: [[u, v, 文字, class]], sub?, top?, classes?, active?, activeEdges?}
//     table: {columns, rows}  strip: {strip: [...], labels?, states?}  grid: {grid, rowLabels?, colLabels?}  tree  plane  bars  levels
// 入力は app.js の欄と同じ形（n、directed: "directed" | "undirected"、edges: [[u, v, 重み?]] など）。誤った入力は例外にする。
(function (root) {
  "use strict";
  const clone = value => JSON.parse(JSON.stringify(value));
  const fail = message => { throw new Error(message); };
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  function integer(x, lo, hi, name) {
    if (!Number.isInteger(x) || x < lo || x > hi) fail(lo > hi ? `${name}を指定できません（範囲が空です）。` : `${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  const fmt = d => (d === null || d === undefined ? "∞" : d);
  const arc = (directed, u, v) => `${u}${directed ? "→" : "−"}${v}`;

  // ---- 入力とグラフ ----------------------------------------------------------------------
  // graph_basic/graph.hpp と同じ隣接リスト：辺は追加順、無向辺は両端に同じ id で入る（自己ループは 2 回入る）
  function readGraph(input, {maxN = 8, minN = 0, maxM = 12, kind = null, wmin = -99, wmax = 99, weightNote = "", noun = "辺", weightName = "重み", vertexName = "頂点"} = {}) {
    const n = integer(input.n, minN, maxN, "頂点数 n ");
    let directed;
    if (kind) directed = kind === "directed";
    else if (input.directed === "directed" || input.directed === "undirected") directed = input.directed === "directed";
    else fail("向きは「有向グラフ」か「無向グラフ」を選んでください。");
    const list = input.edges || [];
    if (!Array.isArray(list) || list.length > maxM) fail(`${noun}は 0〜${maxM} 本にしてください。`);
    if (list.length && !n) fail(`${vertexName}がないので${noun}は置けません。`);
    const edges = list.map((row, i) => {
      if (!Array.isArray(row) || (row.length !== 2 && row.length !== 3) || row.some(x => !Number.isInteger(x))) fail(`${noun}の ${i + 1} 行目は「u v」か「u v ${weightName}」の整数にしてください。`);
      const [u, v, w = 1] = row;
      if (u < 0 || u >= n || v < 0 || v >= n) fail(`${noun}の ${i + 1} 行目：${vertexName}は 0〜${n - 1} にしてください。`);
      if (w < wmin || w > wmax) fail(`${noun}の ${i + 1} 行目：${weightName}は ${wmin}〜${wmax} にしてください${weightNote}。`);
      return [u, v, w];
    });
    return {n, directed, edges};
  }
  function adjacency({n, directed, edges}) {
    const adj = range(0, n).map(() => []);
    edges.forEach(([u, v, w], id) => { adj[u].push({from: u, to: v, w, id}); if (!directed) adj[v].push({from: v, to: u, w, id}); });
    return adj;
  }
  const vertexOf = (input, key, n, name) => integer(input[key], 0, n - 1, name);
  // ShortestPathResult::vertex_path・edge_path（到達できなければ空）
  function restore(source, target, dist, parent, parentEdge) {
    if (dist[target] === null) return {vertices: [], edges: []};
    const vertices = [], edges = [];
    for (let v = target; v !== -1; v = parent[v]) { vertices.push(v); if (v === source) break; edges.push(parentEdge[v]); }
    return {vertices: vertices.reverse(), edges: edges.reverse()};
  }
  const pathText = p => (p.vertices.length ? p.vertices.join(" → ") : "空");

  // ---- 図の部品 -------------------------------------------------------------------------
  function graphPanel(title, g, {label = (e, id) => `#${id}: ${e[2]}`, mark = [], dashed = [], hidden = [], sub, top, classes, labels, active = [], activeEdges = []} = {}) {
    const m = new Set(mark), d = new Set(dashed), x = new Set(hidden);
    return {title, graph: {n: g.n, directed: g.directed, labels,
      edges: g.edges.map((e, id) => [e[0], e[1], label(e, id), x.has(id) ? "hidden" : [m.has(id) ? "mark" : "", d.has(id) ? "dashed" : ""].filter(Boolean).join(" ")]),
      sub, top, classes, active: active.filter(v => v >= 0), activeEdges: activeEdges.filter(e => e >= 0)}};
  }
  function spTable(n, dist, parent, parentEdge, hot = -1, title = "ShortestPathResult の配列") {
    return {title, columns: ["頂点", "dist", "parent", "parent_edge"], rows: range(0, n).map(v => [v, fmt(dist[v]), parent[v], parentEdge[v]]), hot: hot >= 0 ? [hot] : []};
  }
  // 手順の記録。snapshot(extra) → {state, panels} を毎回複製して残す
  function recorder(snapshot) {
    const steps = [];
    return {steps, emit(title, detail, op = 0, extra = {}) {
      const {state, panels} = snapshot(extra);
      steps.push({title, detail, op, state: clone(state), panels: clone(panels)});
    }};
  }
  // (距離, 頂点) を小さい順に取り出す std::priority_queue<pair, vector, greater>。同じ組は同じものなので取り出す順は一意
  function minQueue(less = (a, b) => a[0] - b[0] || a[1] - b[1]) {
    const items = [];
    return {items, push(x) { items.push(x); }, pop() { let best = 0; for (let i = 1; i < items.length; i++) if (less(items[i], items[best]) < 0) best = i; return items.splice(best, 1)[0]; },
      get size() { return items.length; }, sorted() { return items.slice().sort(less); }};
  }
  // graph_basic/dijkstra.hpp（banned などの条件は呼び出し側で足す）
  function dijkstra(n, adj, s, {skip = () => false, stop = -1} = {}) {
    const dist = Array(n).fill(null), parent = Array(n).fill(-1), parentEdge = Array(n).fill(-1), q = minQueue();
    dist[s] = 0; q.push([0, s]);
    while (q.size) {
      const [d, v] = q.pop();
      if (d !== dist[v]) continue;
      if (v === stop) break;
      for (const e of adj[v]) {
        if (skip(e)) continue;
        const next = d + e.w;
        if (dist[e.to] !== null && next >= dist[e.to]) continue;
        dist[e.to] = next; parent[e.to] = v; parentEdge[e.to] = e.id; q.push([next, e.to]);
      }
    }
    return {dist, parent, parentEdge};
  }

  // ---- 単一始点の最短路（Radix Heap・Dial・少種類の重み・DAG）------------------------------
  // data_structure/radix_heap_iwiwi.hpp の pair_radix_heap：bucket k は last と最上位で違う bit が k − 1 のキー。0 は last と等しいキー
  function radixHeap() {
    const buckets = range(0, 65).map(() => []), mins = Array(65).fill(Infinity);
    let last = 0, size = 0;
    const find = x => (x === last ? 0 : 32 - Math.clz32(x ^ last));
    const api = {buckets, get last() { return last; }, get size() { return size; },
      push(x, v) { ++size; const k = find(x); buckets[k].push([x, v]); mins[k] = Math.min(mins[k], x); },
      pull() {
        if (buckets[0].length) return null;
        let i = 1; while (!buckets[i].length) ++i;
        last = mins[i];
        const moved = buckets[i]; buckets[i] = []; mins[i] = Infinity;
        for (const [x, v] of moved) { const k = find(x); buckets[k].push([x, v]); mins[k] = Math.min(mins[k], x); }
        return {from: i, count: moved.length};
      },
      top() { return buckets[0][buckets[0].length - 1]; },
      pop() { buckets[0].pop(); --size; }};
    return api;
  }
  function radixHeapDijkstra(input) {
    const g = readGraph(input, {minN: 1, wmin: 0, wmax: 999, weightNote: "（非負の整数の重みだけ）"}), adj = adjacency(g);
    const s = vertexOf(input, "source", g.n, "始点 "), t = vertexOf(input, "target", g.n, "終点 ");
    const dist = Array(g.n).fill(null), parent = Array(g.n).fill(-1), parentEdge = Array(g.n).fill(-1), heap = radixHeap();
    let active = -1, edge = -1;
    const {steps, emit} = recorder(() => ({
      state: {last: heap.last, size: heap.size, dist: dist.map(fmt), parent: parent.slice(), parent_edge: parentEdge.slice()},
      panels: [graphPanel("グラフと仮距離 d（太線は parent_edge が指す辺）", g, {mark: parentEdge.filter(x => x >= 0), sub: dist.map(d => `d=${fmt(d)}`),
          classes: range(0, g.n).map(v => (v === s ? "root" : "")), active: [active], activeEdges: [edge]}),
        {title: `Radix Heap のバケツ（last = ${heap.last}。bucket k は last と最上位で違う bit が k − 1 のキー、0 は last と同じキー。右が末尾）`,
          columns: ["バケツ", "キーの範囲", "中身 (キー, 頂点)"], rows: heap.buckets.map((b, k) => [k, b]).filter(([, b]) => b.length)
            .map(([k, b]) => [`bucket ${k}`, k ? `last との xor が [${2 ** (k - 1)}, ${2 ** k})` : `= ${heap.last}`, b.map(([x, v]) => `(${x}, ${v})`).join(" ")]),
          empty: "空です。"},
        spTable(g.n, dist, parent, parentEdge, active)]}));
    dist[s] = 0; heap.push(0, s);
    emit("始点を入れる", `dist[${s}] = 0。push(0, ${s}) はキーが last（0）と等しいので bucket 0 に入ります。`, 0);
    while (heap.size) {
      const pulled = heap.pull(), [d, v] = heap.top();
      heap.pop(); active = v; edge = -1;
      const how = pulled ? `bucket 0 が空なので、空でない最初の bucket ${pulled.from} の最小キー ${d} を新しい last にし、その ${pulled.count} 個を配り直しました。` : "bucket 0 の末尾を取り出しました。";
      if (d !== dist[v]) { emit(`古い候補 (${d}, ${v}) を捨てる`, `${how} dist[${v}] = ${dist[v]} と違うので、この候補では辺を見ません。`, 0); continue; }
      emit(`頂点 ${v} を取り出す（キー ${d}）`, how, 0);
      for (const e of adj[v]) {
        const cand = d + e.w;
        if (dist[e.to] !== null && cand >= dist[e.to]) continue;
        const old = dist[e.to]; dist[e.to] = cand; parent[e.to] = v; parentEdge[e.to] = e.id; heap.push(cand, e.to); edge = e.id;
        emit(`辺 #${e.id}：dist[${e.to}] を ${fmt(old)} → ${cand}`, `push(${cand}, ${e.to})。キーは last = ${heap.last} 以上なので、last との xor の最上位 bit で入るバケツが決まります。`, 0);
      }
    }
    active = -1; edge = -1;
    const path = restore(s, t, dist, parent, parentEdge);
    emit("ヒープが空になった", `dist[${t}] = ${fmt(dist[t])}。vertex_path(${t}) = ${pathText(path)}。`, 0);
    return {steps, answers: {}, result: {dist: dist.map(fmt), vertex_path: path.vertices.length ? path.vertices : "空", edge_path: path.vertices.length ? (path.edges.length ? path.edges : "空") : "空"}};
  }
  function dialShortestPath(input) {
    const C = integer(input.max_weight, 0, 15, "max_weight ");
    const g = readGraph(input, {minN: 1, wmin: 0, wmax: C, weightNote: "（Dial は 0〜max_weight の整数の重みだけ）"}), adj = adjacency(g);
    const s = vertexOf(input, "source", g.n, "始点 "), t = vertexOf(input, "target", g.n, "終点 ");
    const width = C + 1, buckets = range(0, width).map(() => []);
    const dist = Array(g.n).fill(null), parent = Array(g.n).fill(-1), parentEdge = Array(g.n).fill(-1);
    let current = 0, pending = 0, active = -1, edge = -1;
    const {steps, emit} = recorder(() => ({
      state: {current, pending, dist: dist.map(fmt), parent: parent.slice(), parent_edge: parentEdge.slice()},
      panels: [graphPanel("グラフと仮距離 d（太線は parent_edge が指す辺）", g, {mark: parentEdge.filter(x => x >= 0), sub: dist.map(d => `d=${fmt(d)}`),
          classes: range(0, g.n).map(v => (v === s ? "root" : "")), active: [active], activeEdges: [edge]}),
        {title: `C + 1 = ${width} 個のバケツ（距離 d は bucket d mod ${width}。右が末尾＝次に取り出す。いまは current = ${current} → bucket ${current % width}）`,
          strip: buckets.map(b => b.map(([d, v]) => `(${d},${v})`).join(" ") || "·"), labels: range(0, width).map(i => `b${i}`), hot: [current % width], fresh: true},
        spTable(g.n, dist, parent, parentEdge, active)]}));
    dist[s] = 0; buckets[0].push([0, s]); pending = 1;
    emit("始点を bucket 0 に入れる", `max_weight = ${C} なので、仮距離は常に current 〜 current + ${C} の範囲にあり、${width} 個のバケツを循環して使えます。`, 0);
    let skipped = 0;
    while (pending) {
      const bucket = buckets[current % width];
      if (!bucket.length) { ++current; ++skipped; continue; }
      const [d, v] = bucket.pop(); --pending; active = v; edge = -1;
      const moved = skipped ? `空のバケツを ${skipped} 個飛ばして current = ${current}。` : "";
      skipped = 0;
      if (d !== dist[v]) { emit(`古い候補 (${d}, ${v}) を捨てる`, `${moved}dist[${v}] = ${dist[v]} と違うので捨てます。`, 0); continue; }
      emit(`bucket ${current % width} から頂点 ${v} を取り出す`, `${moved}距離 ${d} の候補です。バケツは末尾から取り出します（vector::back）。`, 0);
      for (const e of adj[v]) {
        const cand = d + e.w;
        if (dist[e.to] !== null && cand >= dist[e.to]) continue;
        const old = dist[e.to]; dist[e.to] = cand; parent[e.to] = v; parentEdge[e.to] = e.id; buckets[cand % width].push([cand, e.to]); ++pending; edge = e.id;
        emit(`辺 #${e.id}：dist[${e.to}] を ${fmt(old)} → ${cand}`, `(${cand}, ${e.to}) を bucket ${cand} mod ${width} = ${cand % width} の末尾へ入れます。`, 0);
      }
    }
    active = -1; edge = -1;
    const path = restore(s, t, dist, parent, parentEdge);
    emit("バケツが空になった", `dist[${t}] = ${fmt(dist[t])}。vertex_path(${t}) = ${pathText(path)}。`, 0);
    return {steps, answers: {}, result: {dist: dist.map(fmt), vertex_path: path.vertices.length ? path.vertices : "空", edge_path: path.vertices.length ? (path.edges.length ? path.edges : "空") : "空"}};
  }
  function fewWeightShortestPath(input) {
    const g = readGraph(input, {minN: 1, wmin: 0, wmax: 999, weightNote: "（非負の重みだけ）"}), adj = adjacency(g);
    const s = vertexOf(input, "source", g.n, "始点 "), t = vertexOf(input, "target", g.n, "終点 ");
    const weights = [...new Set(g.edges.map(e => e[2]))].sort((a, b) => a - b), type = g.edges.map(e => weights.indexOf(e[2]));
    const queues = weights.map(() => []), done = Array(g.n).fill(false);
    const dist = Array(g.n).fill(null), parent = Array(g.n).fill(-1), parentEdge = Array(g.n).fill(-1);
    let active = -1, edge = -1;
    const {steps, emit} = recorder(() => ({
      state: {dist: dist.map(fmt), parent: parent.slice(), parent_edge: parentEdge.slice(), done: done.map(Number)},
      panels: [graphPanel("グラフと仮距離 d（太線は parent_edge が指す辺。下の「確定」は done）", g, {mark: parentEdge.filter(x => x >= 0),
          sub: dist.map((d, v) => `d=${fmt(d)}${done[v] ? " 確定" : ""}`), classes: range(0, g.n).map(v => (v === s ? "root" : "")), active: [active], activeEdges: [edge]}),
        {title: "重みの種類ごとの deque（左が先頭。同じ種類の辺で入る仮距離は、入れた順に単調に増える）", columns: ["種類", "重み", "中身 (仮距離, 頂点)"],
          rows: weights.map((w, i) => [i, w, queues[i].map(([d, v]) => `(${d}, ${v})`).join(" ") || "空"]), empty: "辺がありません。"},
        spTable(g.n, dist, parent, parentEdge, active)]}));
    emit("重みを種類に分ける", `異なる重みは ${weights.length} 種類（${weights.join(", ") || "なし"}）。辺ごとに、自分の重みの種類の deque を使います。`, 0);
    dist[s] = 0;
    let v = s;
    while (v !== -1) {
      done[v] = true; active = v; edge = -1;
      emit(`頂点 ${v} を確定（d = ${dist[v]}）`, "確定した頂点から出る辺を緩和します。", 0);
      for (const e of adj[v]) {
        const d = dist[v] + e.w;
        if (dist[e.to] === null || d < dist[e.to]) {
          const old = dist[e.to]; dist[e.to] = d; parent[e.to] = v; parentEdge[e.to] = e.id; queues[type[e.id]].push([d, e.to]); edge = e.id;
          emit(`辺 #${e.id}：dist[${e.to}] を ${fmt(old)} → ${d}`, `重み ${e.w} の deque の末尾へ (${d}, ${e.to}) を入れます。`, 0);
        }
      }
      v = -1; let best = Infinity; const dropped = [];
      for (const q of queues) {
        while (q.length && (done[q[0][1]] || q[0][0] !== dist[q[0][1]])) dropped.push(q.shift());
        if (q.length && q[0][0] < best) { best = q[0][0]; v = q[0][1]; }
      }
      edge = -1; active = v;
      emit(v >= 0 ? `各 deque の先頭を比べ、最小の (${best}, ${v}) を選ぶ` : "どの deque も空になった",
        `${dropped.length ? `確定済み・古い候補 ${dropped.map(([d, x]) => `(${d}, ${x})`).join(" ")} を先頭から捨てました。` : ""}${v >= 0 ? "種類ごとに先頭だけ見ればよいので、1 回の選択は O(k) です。" : "探索を終えます。"}`, 0);
    }
    active = -1;
    const path = restore(s, t, dist, parent, parentEdge);
    emit("最短距離が決まった", `dist[${t}] = ${fmt(dist[t])}。vertex_path(${t}) = ${pathText(path)}。`, 0);
    return {steps, answers: {}, result: {dist: dist.map(fmt), vertex_path: path.vertices.length ? path.vertices : "空", edge_path: path.vertices.length ? (path.edges.length ? path.edges : "空") : "空"}};
  }
  // graph_basic/topological_sort.hpp（Kahn 法）。閉路なら null
  function topologicalOrder(n, edges, adj) {
    const indegree = Array(n).fill(0), order = [], queue = [];
    for (const [, v] of edges) ++indegree[v];
    for (let v = 0; v < n; v++) if (!indegree[v]) queue.push(v);
    while (queue.length) { const v = queue.shift(); order.push(v); for (const e of adj[v]) if (--indegree[e.to] === 0) queue.push(e.to); }
    return order.length === n ? order : null;
  }
  function dagShortestPath(input) {
    const g = readGraph(input, {minN: 1, kind: "directed"}), adj = adjacency(g);
    const s = vertexOf(input, "source", g.n, "始点 "), t = vertexOf(input, "target", g.n, "終点 ");
    const order = topologicalOrder(g.n, g.edges, adj);
    const dist = Array(g.n).fill(null), parent = Array(g.n).fill(-1), parentEdge = Array(g.n).fill(-1);
    let active = -1, edge = -1, at = -1;
    const {steps, emit} = recorder(() => ({
      state: {dist: dist.map(fmt), parent: parent.slice(), parent_edge: parentEdge.slice()},
      panels: [graphPanel("グラフと仮距離 d（太線は parent_edge が指す辺）", g, {mark: parentEdge.filter(x => x >= 0), sub: dist.map(d => `d=${fmt(d)}`),
          classes: range(0, g.n).map(v => (v === s ? "root" : "")), active: [active], activeEdges: [edge]}),
        {title: "トポロジカル順序（この順に頂点を 1 回ずつ処理する）", strip: order ? order.map(String) : [], states: order ? order.map((_, i) => (i < at ? "" : i === at ? "" : "outside")) : [],
          hot: at >= 0 ? [at] : [], empty: "閉路があるので順序がありません。"},
        spTable(g.n, dist, parent, parentEdge, active)]}));
    if (!order) {
      emit("topological_sort が nullopt", "有向閉路があります。始点から届かない成分の閉路でも、C++ は nullopt を返します。", 0);
      return {steps, answers: {}, result: {result: "nullopt（有向閉路あり）"}};
    }
    emit("トポロジカル順序を求める", `順序 ${order.join(" → ")}。どの辺も順序で前の頂点から後ろの頂点へ向かうので、この順に緩和すれば十分です。`, 0);
    dist[s] = 0;
    order.forEach((v, i) => {
      at = i; active = v; edge = -1;
      if (dist[v] === null) { emit(`頂点 ${v}：まだ届いていない`, "dist が ∞ の頂点からは緩和しません（reachable でない）。", 0); return; }
      emit(`頂点 ${v} の出辺を緩和する（d = ${dist[v]}）`, "この頂点へ入る辺はすべて処理済みなので、d はもう変わりません。", 0);
      for (const e of adj[v]) {
        const d = dist[v] + e.w;
        if (dist[e.to] !== null && d >= dist[e.to]) continue;
        const old = dist[e.to]; dist[e.to] = d; parent[e.to] = v; parentEdge[e.to] = e.id; edge = e.id;
        emit(`辺 #${e.id}：dist[${e.to}] を ${fmt(old)} → ${d}`, e.w < 0 ? "負の辺でも、順序どおりに 1 回ずつ緩和すれば正しい距離になります。" : "距離が縮んだので親も書き換えます。", 0);
      }
    });
    at = order.length; active = -1; edge = -1;
    const path = restore(s, t, dist, parent, parentEdge);
    emit("全頂点を処理した", `dist[${t}] = ${fmt(dist[t])}。vertex_path(${t}) = ${pathText(path)}。`, 0);
    return {steps, answers: {}, result: {dist: dist.map(fmt), vertex_path: path.vertices.length ? path.vertices : "空", edge_path: path.vertices.length ? (path.edges.length ? path.edges : "空") : "空"}};
  }

  // ---- Johnson：potential で非負にしてから全始点 Dijkstra ----------------------------------
  function johnson(input) {
    const g = readGraph(input, {maxN: 6, minN: 0, maxM: 10}), adj = adjacency(g), n = g.n;
    const h = Array(n).fill(0), rows = range(0, n).map(() => Array(n).fill(null));
    let phase = "h", reduced = null, active = -1, edge = -1, round = -1;
    const {steps, emit} = recorder(() => ({
      state: {h: h.slice(), ...(round >= 0 ? {round} : {})},
      panels: [graphPanel(reduced ? "辺の重み w → 付け替えた重み w' = w + h[from] − h[to]（太線は始点 s の最短路木）" : "グラフ（下は potential h）", g, {
          label: (e, id) => (reduced ? `#${id}: ${e[2]}→${reduced[id]}` : `#${id}: ${e[2]}`), mark: phase.tree || [], sub: h.map(x => `h=${x}`),
          active: [active], activeEdges: [edge]}),
        {title: "result[s].dist[v]（行 s が始点。∞ は到達不能）", grid: rows.map(r => r.map(fmt)), rowLabels: range(0, n).map(i => `s=${i}`), colLabels: range(0, n).map(j => `v=${j}`),
          hot: active >= 0 && phase.tree ? range(0, n).map(j => [active, j]) : [], empty: "頂点がありません。"}]}));
    emit("h をすべて 0 で始める", "仮想の始点から全頂点へ重み 0 の辺がある、と考えたときの Bellman–Ford です（C++ は仮想の頂点を作らず h = 0 から始めます）。", 0);
    for (round = 0; round < n; ++round) {
      const changes = [];
      for (let u = 0; u < n; u++) for (const e of adj[u]) {
        const cand = h[u] + e.w;
        if (cand < h[e.to]) { h[e.to] = cand; changes.push(`h[${e.to}] = ${cand}（辺 #${e.id}）`); }
      }
      if (!changes.length) { emit(`${round + 1} 周目：h は変わらない`, "potential が決まりました。", 0); break; }
      if (round === n - 1) {
        emit(`${round + 1} 周目でもまだ変わる`, `${changes.join("、")}。V 周目でも縮むのは負閉路があるときなので、nullopt を返します。`, 0);
        return {steps, answers: {}, result: {result: "nullopt（負閉路あり）"}};
      }
      emit(`${round + 1} 周目：h を緩和`, `頂点の番号順に出辺を見ます：${changes.join("、")}。`, 0);
    }
    round = -1;
    reduced = g.edges.map(([u, v, w]) => w + h[u] - h[v]);
    emit("辺の重みを付け替える", "w' = w + h[from] − h[to] はすべて 0 以上になります（h が最短距離なので h[to] ≤ h[from] + w）。どの s → v の路も重みの和が h[s] − h[v] だけずれるだけなので、最短路は変わりません。", 0);
    const radj = adjacency({n, directed: g.directed, edges: g.edges.map((e, id) => [e[0], e[1], reduced[id]])});
    for (let s = 0; s < n; s++) {
      const r = dijkstra(n, radj, s);
      for (let v = 0; v < n; v++) rows[s][v] = r.dist[v] === null ? null : r.dist[v] - h[s] + h[v];
      active = s; phase = {tree: r.parentEdge.filter(x => x >= 0)};
      emit(`始点 ${s}：付け替えた重みで Dijkstra`, `付け替えた重みの距離 ${r.dist.map(fmt).join(", ")} に、−h[${s}] + h[v] を足して元の距離に戻します。`, 0);
    }
    active = -1; phase = "done";
    emit("全点対の最短距離が決まった", "result[s] は始点 s の ShortestPathResult（parent・parent_edge は付け替えた重みの Dijkstra のもの）です。", 0);
    return {steps, answers: {}, result: {h, dist: rows.map(r => r.map(fmt))}};
  }

  // ---- 補グラフの BFS ----------------------------------------------------------------------
  function complementBfs(input) {
    const g = readGraph(input, {minN: 1, kind: "undirected", maxN: 8, maxM: 16, wmin: -999, wmax: 999}), adj = adjacency(g), n = g.n;
    const s = vertexOf(input, "source", n, "始点 ");
    const dist = Array(n).fill(null), parent = Array(n).fill(-1), marked = Array(n).fill(-1), next = range(1, n + 2), queue = [s];
    next[n] = 0;
    let prev = n;
    for (let v = 0; v < n; v = next[prev]) { if (v === s) { next[prev] = next[v]; break; } prev = v; }
    dist[s] = 0;
    let active = -1, probe = -1, head = 0;
    const list = () => { const out = []; for (let u = next[n]; u < n; u = next[u]) out.push(u); return out; };
    const adjacentPairs = new Set(g.edges.map(([u, v]) => `${Math.min(u, v)},${Math.max(u, v)}`));
    const comp = []; for (let u = 0; u < n; u++) for (let v = u + 1; v < n; v++) if (!adjacentPairs.has(`${u},${v}`)) comp.push([u, v]);
    const {steps, emit} = recorder(() => ({
      state: {dist: dist.map(fmt), parent: parent.slice(), "未訪問リスト": list()},
      panels: [graphPanel("元のグラフ（この辺では進まない。下は補グラフでの距離）", g, {label: (e, id) => `#${id}`, sub: dist.map(d => `d=${fmt(d)}`),
          classes: range(0, n).map(v => (v === s ? "root" : "")), active: [active, probe]}),
        {title: "補グラフ（元のグラフで隣接していない組。太線は BFS 木）", graph: {n, directed: false,
          edges: comp.map(([u, v]) => [u, v, "", parent[v] === u || parent[u] === v ? "mark" : ""]), sub: range(0, n).map(v => (marked[v] === active && active >= 0 ? "印" : "")),
          active: [active, probe].filter(v => v >= 0), activeEdges: []}},
        {title: "未訪問リスト（next による連結リスト。先頭は next[n]）", strip: list().map(String), hot: list().indexOf(probe) >= 0 ? [list().indexOf(probe)] : [], fresh: true, empty: "空です（全頂点を訪問した）。"},
        {title: "キュー（左から順に処理。処理済みは灰色）", strip: queue.map(String), states: queue.map((_, i) => (i < head ? "outside" : "")), hot: [head]}]}));
    emit("始点を未訪問リストから外す", "未訪問の頂点を連結リストでつないでおき、訪れた頂点はリストから外します。", 0);
    for (head = 0; head < queue.length; head++) {
      const v = queue[head]; active = v; probe = -1;
      for (const e of adj[v]) marked[e.to] = v;
      emit(`頂点 ${v} を取り出し、元の隣接先に印を付ける`, `marked[u] = ${v} の頂点は元のグラフで ${v} と隣接しているので、補グラフでは進めません。`, 0);
      prev = n;
      for (let u = next[prev]; u < n; u = next[prev]) {
        probe = u;
        if (marked[u] === v) { prev = u; emit(`頂点 ${u} は印あり：残す`, `元のグラフの辺 ${v}−${u} があるので、補グラフの辺はありません。リストに残します。`, 0); continue; }
        dist[u] = dist[v] + 1; parent[u] = v; queue.push(u); next[prev] = next[u];
        emit(`頂点 ${u} へ進む（d = ${dist[u]}）`, `補グラフの辺 ${v}−${u} です。キューへ入れ、リストから外します。印のある頂点を見る回数は元の辺の数で抑えられるので、全体で O(V + E) です。`, 0);
      }
    }
    active = -1; probe = -1;
    emit("キューが空になった", "補グラフの辺には元の辺番号がないので、復元は vertex_path（頂点の列）で行います。", 0);
    return {steps, answers: {}, result: {dist: dist.map(fmt), parent}};
  }

  // ---- Functional Graph --------------------------------------------------------------------
  function functionalGraph(input) {
    const next = input.next;
    if (!Array.isArray(next) || next.length < 1 || next.length > 10) fail("next は 1〜10 個にしてください。");
    const n = next.length;
    next.forEach((x, i) => integer(x, 0, n - 1, `next[${i}] `));
    const ops = input.ops || [];
    if (!Array.isArray(ops) || ops.length > 10) fail("操作は 10 個までにしてください。");
    const degree = Array(n).fill(0), order = [], queue = [];
    for (const v of next) ++degree[v];
    const component = Array(n).fill(-1), depth = Array(n).fill(0), entry = Array(n).fill(-1), position = Array(n).fill(-1), cycles = [];
    let active = [], phase = "peel";
    const g = {n, directed: true, edges: next.map((v, u) => [u, v, 1])};
    const {steps, emit} = recorder(() => ({
      state: {component: component.slice(), depth: depth.slice(), entry: entry.slice(), position: position.slice()},
      panels: [graphPanel("v → next[v]（太線は閉路。下は depth / 閉路の入口）", g, {label: () => "", mark: range(0, n).filter(v => component[v] >= 0 && depth[v] === 0 && phase !== "peel"),
          sub: range(0, n).map(v => (phase === "peel" ? `入次数 ${degree[v]}` : component[v] < 0 ? "" : `d=${depth[v]} 入口${entry[v]}`)),
          classes: range(0, n).map(v => (phase !== "peel" && component[v] >= 0 && depth[v] === 0 ? "root" : "")), active}),
        {title: "頂点ごとの値（閉路上は depth 0、入口は自分。position は閉路の中の位置）", columns: ["頂点", "next", "component", "depth", "entry", "position"],
          rows: range(0, n).map(v => [v, next[v], component[v], depth[v], entry[v], position[v]]), hot: active},
        {title: "閉路（cycles[id] は閉路を next の向きにたどった列）", columns: ["id", "頂点の列"], rows: cycles.map((c, i) => [i, c.join(" → ")]), empty: "まだ見つけていません。"}]}));
    for (let v = 0; v < n; v++) if (!degree[v]) queue.push(v);
    emit("入次数を数える", `入次数 0 の頂点 ${queue.join(", ") || "なし"} は、閉路に入る木の葉です。`, -1);
    while (queue.length) {
      const v = queue.shift(); order.push(v); active = [v];
      if (--degree[next[v]] === 0) queue.push(next[v]);
      emit(`頂点 ${v} を剥がす`, `next[${v}] = ${next[v]} の入次数を 1 減らします。${degree[next[v]] === 0 ? `0 になったので ${next[v]} も剥がします。` : ""}`, -1);
    }
    phase = "cycle"; active = [];
    for (let v = 0; v < n; v++) if (degree[v] && component[v] === -1) {
      const id = cycles.length; cycles.push([]); let u = v;
      do { component[u] = id; entry[u] = u; position[u] = cycles[id].length; cycles[id].push(u); u = next[u]; } while (u !== v);
      active = cycles[id].slice();
      emit(`閉路 ${id}：${cycles[id].join(" → ")}`, "剥がれずに残った頂点はちょうど閉路の上にあります。番号の小さい頂点から閉路をたどり、depth 0・入口は自分・position を付けます。", -1);
    }
    for (let i = order.length - 1; i >= 0; i--) {
      const v = order[i], u = next[v];
      component[v] = component[u]; depth[v] = depth[u] + 1; entry[v] = entry[u]; position[v] = position[u]; active = [v];
      emit(`頂点 ${v}：next の値を受け継ぐ`, `剥がした順の逆（閉路に近い方から）に、depth = depth[${u}] + 1 = ${depth[v]}、入口 ${entry[v]} を付けます。`, -1);
    }
    phase = "done"; active = [];
    const answers = {};
    const cycleLength = v => cycles[component[v]].length;
    ops.forEach((op, k) => {
      if (!Array.isArray(op)) fail(`${k + 1} 番目の操作が読めません。`);
      const [name, a, b] = op;
      if (name === "jump") {
        integer(a, 0, n - 1, `${k + 1} 番目の操作（jump）の頂点 `);
        let steps64;
        try { steps64 = BigInt(b); } catch { fail(`${k + 1} 番目の操作（jump）の回数は 0〜2^64 − 1 の整数にしてください。`); }
        if (steps64 < 0n || steps64 >= 1n << 64n) fail(`${k + 1} 番目の操作（jump）の回数は 0〜2^64 − 1 の整数にしてください。`);
        let v = a, rest = steps64;
        if (rest > BigInt(depth[v])) { rest -= BigInt(depth[v]); v = entry[v]; rest %= BigInt(cycleLength(v)); }
        for (; rest > 0n; rest--) v = next[v];
        answers[k] = v; active = [a, v];
        emit(`jump(${a}, ${steps64})`, steps64 > BigInt(depth[a]) ? `depth ${depth[a]} 回で入口 ${entry[a]} に着き、残りは閉路の長さ ${cycleLength(a)} で割った余りだけ進めば同じです。答えは ${v}。（C++ は 2 冪の表（BinaryLifting）でたどります。）` : `閉路に入る前に ${steps64} 回で着きます。答えは ${v}。`, k);
      } else if (name === "min_steps") {
        integer(a, 0, n - 1, `${k + 1} 番目の操作（min_steps）の u `); integer(b, 0, n - 1, `${k + 1} 番目の操作（min_steps）の v `);
        let answer = null, why;
        if (component[a] !== component[b]) why = "別の成分なので届きません（nullopt）。";
        else if (depth[b]) {
          if (depth[a] < depth[b]) why = `v は木の上（depth ${depth[b]}）にあり、u の方が閉路に近いので届きません。`;
          else {
            let x = a; for (let i = 0; i < depth[a] - depth[b]; i++) x = next[x];
            if (x === b) { answer = depth[a] - depth[b]; why = `depth の差 ${answer} 回進むと v に着きます。`; } else why = `depth の差 ${depth[a] - depth[b]} 回進んでも v と違う頂点 ${x} なので、別の枝です（nullopt）。`;
          }
        } else {
          const len = cycleLength(a); answer = depth[a] + (position[b] - position[a] + len) % len;
          why = `v は閉路の上。入口まで ${depth[a]} 回、閉路を (position[v] − position[入口]) mod ${len} = ${(position[b] - position[a] + len) % len} 回で ${answer} 回です。`;
        }
        answers[k] = answer === null ? "nullopt" : answer; active = [a, b];
        emit(`min_steps(${a}, ${b})`, why, k);
      } else fail(`${k + 1} 番目の操作「${name}」は使えません。使える操作：jump、min_steps`);
    });
    return {steps, answers, result: {component_count: cycles.length, cycles: cycles.map(c => c.join(" → ")), depth}};
  }

  // ---- Yen 法（k_shortest_paths）------------------------------------------------------------
  // 候補は std::set（(cost, edge_ids) の辞書順。同じ組は 1 つにまとまる）
  const pathLess = (a, b) => {
    if (a.cost !== b.cost) return a.cost - b.cost;
    for (let i = 0; i < Math.min(a.edges.length, b.edges.length); i++) if (a.edges[i] !== b.edges[i]) return a.edges[i] - b.edges[i];
    return a.edges.length - b.edges.length;
  };
  function kShortestPaths(input) {
    const g = readGraph(input, {minN: 1, maxN: 7, maxM: 12, wmin: 0, weightNote: "（非負の整数の重みだけ）"}), adj = adjacency(g);
    const s = vertexOf(input, "source", g.n, "始点 s "), t = vertexOf(input, "target", g.n, "終点 t "), k = integer(input.k, 0, 8, "k ");
    const answer = [], candidates = [], trie = [new Map()], bannedVertex = Array(g.n).fill(false), bannedEdge = Array(g.edges.length).fill(0);
    let stamp = 1, show = {prefix: [], spur: -1, suffix: null};
    const {steps, emit} = recorder(() => ({
      state: {"見つけた経路の数": answer.length, "候補の数": candidates.length},
      panels: [graphPanel("いまの分岐（太線：固定した接頭辞、点線：禁止した辺、下の「禁止」：通れない頂点）", g, {mark: show.prefix, dashed: range(0, g.edges.length).filter(id => bannedEdge[id] === stamp && show.spur >= 0),
          sub: range(0, g.n).map(v => (bannedVertex[v] && show.spur >= 0 ? "禁止" : v === s ? "s" : v === t ? "t" : "")), classes: range(0, g.n).map(v => (v === s || v === t ? "root" : "")),
          active: [show.spur], activeEdges: show.suffix ? show.suffix.edges : []}),
        {title: "答え（コストの小さい順。頂点を重ねて通らない経路）", columns: ["順位", "cost", "頂点の列", "辺の番号"], rows: answer.map((p, i) => [i + 1, p.cost, p.vertices.join(" → "), p.edges.join(", ") || "—"]),
          hot: answer.length ? [answer.length - 1] : [], empty: "まだありません。"},
        {title: "候補の集合（(cost, 辺の番号の列) の辞書順。先頭が次の答え）", columns: ["cost", "頂点の列", "辺の番号"], rows: candidates.map(p => [p.cost, p.vertices.join(" → "), p.edges.join(", ")]),
          hot: candidates.length ? [0] : [], empty: "空です。"}]}));
    const register = path => { let node = 0; for (const e of path.edges) { if (!trie[node].has(e)) { trie[node].set(e, trie.length); trie.push(new Map()); } node = trie[node].get(e); } };
    const shortest = start => {
      const r = dijkstra(g.n, adj, start, {skip: e => bannedVertex[e.to] || bannedEdge[e.id] === stamp, stop: t});
      if (r.dist[t] === null) return null;
      const p = restore(start, t, r.dist, r.parent, r.parentEdge);
      return {cost: r.dist[t], vertices: p.vertices, edges: p.edges};
    };
    if (!k) { emit("k = 0", "空の列を返します。", 0); return {steps, answers: {}, result: {paths: "空"}}; }
    const first = shortest(s);
    if (!first) { emit(`${s} から ${t} へ届かない`, "空の列を返します。", 0); return {steps, answers: {}, result: {paths: "空"}}; }
    answer.push(first); register(first); show = {prefix: first.edges, spur: -1, suffix: null};
    emit(`1 番目：Dijkstra の最短路（cost ${first.cost}）`, `${first.vertices.join(" → ")}。これまでの答えの辺の列は trie に登録し、同じ接頭辞からの分岐で「すでに使った次の辺」を禁止します。`, 0);
    while (answer.length < k) {
      const last = answer[answer.length - 1];
      let prefixCost = 0, node = 0;
      bannedVertex.fill(false);
      for (let i = 0; i < last.edges.length; i++) {
        ++stamp;
        for (const child of [...trie[node].keys()].sort((a, b) => a - b)) bannedEdge[child] = stamp;
        const suffix = shortest(last.vertices[i]);
        show = {prefix: last.edges.slice(0, i), spur: last.vertices[i], suffix};
        let note = "届く経路がないので候補は増えません。";
        if (suffix) {
          const path = {cost: prefixCost + suffix.cost, vertices: [...last.vertices.slice(0, i), ...suffix.vertices], edges: [...last.edges.slice(0, i), ...suffix.edges]};
          const at = candidates.findIndex(c => pathLess(c, path) >= 0);
          if (at >= 0 && pathLess(candidates[at], path) === 0) note = `候補 ${path.vertices.join(" → ")}（cost ${path.cost}）はすでに集合にあります（std::set なので 1 つにまとまる）。`;
          else { candidates.splice(at < 0 ? candidates.length : at, 0, path); note = `候補 ${path.vertices.join(" → ")}（cost ${path.cost}）を集合に入れます。`; }
        }
        emit(`分岐点 ${last.vertices[i]}（接頭辞 ${last.vertices.slice(0, i + 1).join(" → ")}）`,
          `接頭辞の頂点 ${last.vertices.slice(0, i).join(", ") || "なし"} と、trie でこの接頭辞の次に使った辺 ${[...trie[node].keys()].sort((a, b) => a - b).map(x => `#${x}`).join(", ")} を禁止して、${last.vertices[i]} から ${t} への最短路を探します。${note}`, 0);
        bannedVertex[last.vertices[i]] = true;
        prefixCost += g.edges[last.edges[i]][2];
        node = trie[node].get(last.edges[i]);
      }
      if (!candidates.length) { show = {prefix: [], spur: -1, suffix: null}; emit("候補が空になった", `頂点を重ねない ${s} → ${t} の経路は ${answer.length} 本しかありません。`, 0); break; }
      const best = candidates.shift(); answer.push(best); register(best); show = {prefix: best.edges, spur: -1, suffix: null};
      emit(`${answer.length} 番目：候補の先頭（cost ${best.cost}）`, `${best.vertices.join(" → ")} を答えに加え、trie に登録します。`, 0);
    }
    return {steps, answers: {}, result: {paths: answer.map(p => `${p.cost}: ${p.vertices.join("→")}（辺 ${p.edges.join(",") || "なし"}）`)}};
  }

  // ---- 負閉路・差分制約（negative_cycle.hpp の detail::bellman_ford_witness）------------------------
  // 各ラウンドで頂点 0, 1, … の順に隣接辺を緩和し、同じラウンドで更新した値をすぐ使う。n ラウンド目にも更新があれば、
  // 最後に更新した頂点から parent を n 回たどった頂点は負閉路の上にある。view に途中の状態を書き、emit(種類) で記録する
  function bellmanWitness(g, source, view, emit) {
    const n = g.n, adj = adjacency(g);
    Object.assign(view, {distance: Array(n).fill(source < 0 ? 0 : null), parent: Array(n).fill(-1), edge: Array(n).fill(-1), round: 0, updated: [], changed: -1, walk: [], cycle: null});
    if (source >= 0) view.distance[source] = 0;
    const {distance, parent, edge} = view;
    emit("init");
    let changed = -1;
    for (let round = 0; round < n; ++round) {
      changed = -1; view.updated = [];
      for (let u = 0; u < n; ++u) if (distance[u] !== null) for (const e of adj[u]) {
        const value = distance[u] + e.w;
        if (distance[e.to] === null || value < distance[e.to]) {
          distance[e.to] = value; parent[e.to] = u; edge[e.to] = e.id; changed = e.to;
          view.updated.push({from: u, to: e.to, id: e.id, value});
        }
      }
      view.round = round + 1; view.changed = changed;
      emit("round");
      if (changed < 0) return null;
    }
    if (changed < 0) return null;
    view.walk = [changed]; view.updated = [];
    for (let i = 0; i < n; ++i) { changed = parent[changed]; view.walk.push(changed); }
    emit("walk");
    const cycle = {vertices: [], edges: [], weight: 0};
    let v = changed;
    do { cycle.vertices.push(v); cycle.edges.push(edge[v]); cycle.weight += g.edges[edge[v]][2]; v = parent[v]; } while (v !== changed);
    cycle.vertices.push(changed); cycle.vertices.reverse(); cycle.edges.reverse();
    view.cycle = cycle;
    emit("cycle");
    return cycle;
  }
  const updatesText = (list, f) => (list.length > 8 ? `${list.slice(0, 8).map(f).join("、")}、ほか ${list.length - 8} 回` : list.map(f).join("、"));
  const walkText = (view, n) => `最後に更新した頂点 ${view.walk[0]} から parent を n = ${n} 回たどると ${view.walk.join(" → ")}。parent の辺の列は長さ n 以上さかのぼると必ず閉路に入るので、着いた ${view.walk[n]} は負閉路の上にあります。`;

  function negativeCycle(input) {
    const g = readGraph(input, {maxN: 7, maxM: 12}), source = integer(input.source, -1, g.n - 1, "始点 source ");
    const view = {};
    const {steps, emit} = recorder(() => ({
      state: {round: view.round, distance: view.distance.map(fmt), parent: view.parent, edge: view.edge},
      panels: [graphPanel(view.cycle ? "見つけた負閉路（太線）" : "仮の距離 distance（太線は各頂点を最後に更新した辺 edge[v]）", g, {
          mark: view.cycle ? view.cycle.edges : view.edge.filter(id => id >= 0), sub: view.distance.map(d => `d=${fmt(d)}`),
          active: view.cycle ? view.cycle.vertices : view.walk.length ? [view.walk[view.walk.length - 1]] : [...new Set(view.updated.map(x => x.to))],
          activeEdges: view.updated.map(x => x.id)}),
        {title: "distance・parent・edge（edge[v] は v を最後に更新した辺の番号）", columns: ["頂点", "distance", "parent", "edge"],
          rows: range(0, g.n).map(v => [v, fmt(view.distance[v]), view.parent[v], view.edge[v]]),
          hot: view.cycle ? view.cycle.vertices.slice(1) : view.walk.length ? [view.walk[view.walk.length - 1]] : [...new Set(view.updated.map(x => x.to))]}]}));
    const cycle = bellmanWitness(g, source, view, kind => {
      if (kind === "init") emit(source < 0 ? "始点なし（source = −1）：全頂点を 0 から" : `始点 ${source}`,
        source < 0 ? "すべての頂点の distance を 0 にして始めます（仮想の始点から重み 0 の辺を全頂点へ張ったのと同じ）。どの成分の負閉路も見つかります。"
          : `distance[${source}] = 0、ほかは ∞ で始めます。${source} から届く負閉路だけを探します。`);
      else if (kind === "round") emit(`ラウンド ${view.round}${view.changed < 0 ? "：更新なし" : `：${view.updated.length} 回更新`}`,
        view.changed < 0 ? "どの distance も変わらないので確定です。負閉路はありません（nullopt）。"
          : `${updatesText(view.updated, x => `${arc(g.directed, x.from, x.to)}（#${x.id}）で d[${x.to}] = ${x.value}`)}。${view.round === g.n ? `n = ${g.n} ラウンド目でも更新があったので、負閉路があります。` : "更新があったので次のラウンドへ。"}`);
      else if (kind === "walk") emit(`parent を ${g.n} 回たどる`, walkText(view, g.n));
      else emit(`負閉路 ${view.cycle.vertices.join(" → ")}（重み ${view.cycle.weight}）`,
        `${view.cycle.vertices[0]} から parent と edge を一周するまでたどって逆順にします。edge_ids = [${view.cycle.edges.join(", ")}]、重みの和 ${view.cycle.weight} < 0。${g.directed ? "" : "無向グラフでは負の辺 1 本を往復するだけでも負閉路です。"}`);
    });
    return {steps, answers: {}, result: cycle ? {cycle: cycle.vertices.join(" → "), edge_ids: cycle.edges, weight: cycle.weight} : {cycle: "nullopt（負閉路なし）"}};
  }

  function differenceConstraints(input) {
    const rows = input.constraints || [];
    if (!Array.isArray(rows)) fail("制約が読めません。");
    rows.forEach((r, i) => { if (!Array.isArray(r) || r.length !== 3) fail(`制約の ${i + 1} 行目は「from to bound」の 3 つの整数にしてください。`); });
    const g = readGraph({n: input.n, edges: rows}, {kind: "directed", maxN: 7, maxM: 12, noun: "制約", weightName: "bound", vertexName: "変数"});
    const view = {};
    const satisfied = id => { const [f, t, b] = g.edges[id]; return view.distance[t] - view.distance[f] <= b; };
    const {steps, emit} = recorder(() => ({
      state: {round: view.round, "x（distance）": view.distance.map(fmt)},
      panels: [graphPanel(view.cycle ? "矛盾する制約の閉路（太線）" : "制約グラフ（制約 x[to] − x[from] ≤ bound を from → to の重み bound の辺に。頂点の下は仮の値）", g, {
          label: (e, id) => `#${id}: ${e[2]}`, mark: view.cycle ? view.cycle.edges : [], sub: view.distance.map(d => `x=${fmt(d)}`),
          active: view.cycle ? view.cycle.vertices : view.walk.length ? [view.walk[view.walk.length - 1]] : [...new Set(view.updated.map(x => x.to))],
          activeEdges: view.updated.map(x => x.id)}),
        {title: "制約といまの値（× は破っている制約）", columns: ["#", "制約", "x[to] − x[from]", "判定"],
          rows: g.edges.map(([f, t, b], id) => [id, `x[${t}] − x[${f}] ≤ ${b}`, view.distance[t] - view.distance[f], satisfied(id) ? "○" : "×"]),
          hot: view.cycle ? view.cycle.edges : view.updated.map(x => x.id)}]}));
    const cycle = bellmanWitness(g, -1, view, kind => {
      if (kind === "init") emit("全変数を 0 から", "変数 x[v] を頂点、制約 x[to] − x[from] ≤ bound を from → to の重み bound の辺にして、全頂点の値 0 から Bellman–Ford で緩和します（source = −1）。");
      else if (kind === "round") emit(`ラウンド ${view.round}${view.changed < 0 ? "：更新なし" : `：${view.updated.length} 回更新`}`,
        view.changed < 0 ? `どの値も変わらないので、すべての制約 x[to] ≤ x[from] + bound を満たします。assignment = [${view.distance.join(", ")}]。`
          : `${updatesText(view.updated, x => `制約 #${x.id} から x[${x.to}] = x[${x.from}] + ${g.edges[x.id][2]} = ${x.value}`)}。${view.round === g.n ? `n = ${g.n} ラウンド目でも更新があったので、満たせない制約の組があります。` : "更新があったので次のラウンドへ。"}`);
      else if (kind === "walk") emit(`parent を ${g.n} 回たどる`, walkText(view, g.n));
      else emit(`矛盾：制約 ${view.cycle.edges.map(id => `#${id}`).join(", ")}`,
        `閉路 ${view.cycle.vertices.join(" → ")} に沿って制約を足すと、左辺は打ち消し合って 0、右辺は bound の和 ${view.cycle.weight} になり、0 ≤ ${view.cycle.weight} が成り立ちません。contradiction の edge_ids は add_constraint の番号です。`);
    });
    return {steps, answers: {}, result: cycle ? {feasible: false, contradiction: cycle.edges, weight: cycle.weight} : {feasible: true, assignment: view.distance}};
  }

  // ---- 閉路（cycle.hpp の find_cycle・最小平均閉路・最短閉路）---------------------------------------
  // find_cycle：根 0, 1, … から反復 DFS。灰色（探索中）の頂点へ戻る辺で閉路を返す。無向では来た辺（同じ id）だけ戻らない
  function findCycle(n, adj, directed) {
    const state = Array(n).fill(0), parent = Array(n).fill(-1), parentEdge = Array(n).fill(-1);
    for (let root = 0; root < n; ++root) {
      if (state[root]) continue;
      const stack = [[root, 0]]; state[root] = 1;
      while (stack.length) {
        const top = stack[stack.length - 1], v = top[0];
        if (top[1] === adj[v].length) { state[v] = 2; stack.pop(); continue; }
        const e = adj[v][top[1]++];
        if (!directed && e.id === parentEdge[v]) continue;
        if (state[e.to] === 0) { parent[e.to] = v; parentEdge[e.to] = e.id; state[e.to] = 1; stack.push([e.to, 0]); }
        else if (state[e.to] === 1) {
          const vertices = [], edges = [];
          for (let cur = v; cur !== e.to; cur = parent[cur]) { vertices.push(cur); edges.push(parentEdge[cur]); }
          vertices.push(e.to); vertices.reverse(); edges.reverse(); edges.push(e.id);
          return {vertices, edges};
        }
      }
    }
    return null;
  }
  const gcd = (a, b) => { a = Math.abs(a); b = Math.abs(b); while (b) [a, b] = [b, a % b]; return a; };
  const ratio = (a, b) => (b === 1 ? `${a}` : `${a}/${b}`);

  // minimum_mean_cycle.hpp：Karp の DP。平均の比較は a/b < c/d ⇔ a·d < c·b（分母は正）で厳密に行う
  function minimumMeanCycle(input) {
    const g = readGraph(input, {kind: "directed", maxN: 6, maxM: 10}), n = g.n;
    const dp = [Array(n).fill(0)], karp = [];
    let phase = "dp", hotCells = [], hotEdges = [], focus = -1, best = null, weight = [], potential = [], tight = [], cycle = null;
    const {steps, emit} = recorder(() => {
      const panels = [];
      if (phase === "dp") panels.push(graphPanel("グラフ（辺の数字は重み）", g, {activeEdges: hotEdges, active: focus >= 0 ? [focus] : []}));
      else panels.push(graphPanel(cycle ? "最小平均閉路（太線）" : `重み w·${best.den} − ${best.num} とポテンシャル（太線は等号で張る tight な辺）`, g, {
        label: (e, id) => `#${id}: ${weight[id]}`, mark: cycle ? cycle.edges : tight, sub: potential.map(p => `p=${p}`), active: cycle ? cycle.vertices : []}));
      panels.push({title: "dp[k][v]：ちょうど k 本の辺で v に着く walk の最小重み（どこから始めてもよい）", grid: dp.map(row => row.map(fmt)),
        rowLabels: dp.map((_, k) => `k=${k}`), colLabels: range(0, n).map(v => `v=${v}`), hot: hotCells});
      if (karp.length) panels.push({title: "Karp の式：各 v で max_k (dp[n][v] − dp[k][v]) / (n − k)。その最小が答え", columns: ["v", "k = 0, 1, … の値", "max", "これまでの最小"],
        rows: karp.map(r => [r.v, r.values.join(", "), ratio(r.num, r.den), ratio(r.bestNum, r.bestDen)]), hot: focus >= 0 && phase === "dp" ? [karp.length - 1] : []});
      return {state: {phase, best: best ? ratio(best.num, best.den) : "—"}, panels};
    });
    emit("dp[0][v] = 0", "長さ 0 の walk はどの頂点からでも始められるので、dp[0][v] = 0。");
    if (!n) return {steps, answers: {}, result: {cycle: "nullopt（頂点がない）"}};
    for (let k = 1; k <= n; ++k) {
      const row = Array(n).fill(null), from = Array(n).fill(-1);
      for (let id = 0; id < g.edges.length; ++id) {
        const [u, v, w] = g.edges[id];
        if (dp[k - 1][u] === null) continue;
        const x = dp[k - 1][u] + w;
        if (row[v] === null || x < row[v]) { row[v] = x; from[v] = id; }
      }
      dp.push(row); hotCells = range(0, n).filter(v => row[v] !== null).map(v => [k, v]); hotEdges = [...new Set(from.filter(id => id >= 0))];
      emit(`dp[${k}]`, `辺を番号順に見て dp[${k}][to] = min(dp[${k - 1}][from] + w)。${range(0, n).filter(v => row[v] !== null).map(v => `dp[${k}][${v}] = ${row[v]}（#${from[v]}）`).join("、") || "どの頂点にも着けません"}。`);
    }
    hotCells = []; hotEdges = [];
    for (let v = 0; v < n; ++v) {
      if (dp[n][v] === null) continue;
      let num = null, den = 1;
      const values = [];
      for (let k = 0; k < n; ++k) {
        if (dp[k][v] === null) { values.push("—"); continue; }
        const a = dp[n][v] - dp[k][v], b = n - k;
        values.push(ratio(a, b));
        if (num === null || num * b < a * den) { num = a; den = b; }
      }
      const improve = !best || num * best.den < best.num * den;
      if (improve) best = {num, den};
      focus = v; hotCells = range(0, n).filter(k => dp[k][v] !== null).map(k => [k, v]).concat([[n, v]]);
      karp.push({v, values, num, den, bestNum: best.num, bestDen: best.den});
      emit(`v = ${v}：max は ${ratio(num, den)}`, `(dp[${n}][${v}] − dp[k][${v}]) / (${n} − k) の最大は ${ratio(num, den)}（同じ値なら小さい k のまま）。${improve ? "これまでの最小より小さいので更新します。" : "これまでの最小より小さくないので据え置きます。"}`);
    }
    focus = -1; hotCells = [];
    if (!best) { emit("閉路なし", `dp[${n}][v] がすべて ∞（長さ n の walk がない）ので閉路はありません。nullopt を返します。`); return {steps, answers: {}, result: {cycle: "nullopt（閉路なし）"}}; }
    const divisor = gcd(best.num % best.den, best.den);
    const raw = ratio(best.num, best.den);
    best.num /= divisor; best.den /= divisor;
    weight = g.edges.map(([, , w]) => w * best.den - best.num); potential = Array(n).fill(0);
    let rounds = 0;
    for (let k = 1; k < n; ++k) {
      let changed = false;
      for (let id = 0; id < g.edges.length; ++id) {
        const [u, v] = g.edges[id], x = potential[u] + weight[id];
        if (x < potential[v]) { potential[v] = x; changed = true; }
      }
      rounds = k;
      if (!changed) break;
    }
    tight = range(0, g.edges.length).filter(id => potential[g.edges[id][1]] === potential[g.edges[id][0]] + weight[id]);
    phase = "cycle";
    emit(`最小平均 ${ratio(best.num, best.den)}：重みを付け替える`, `${raw !== ratio(best.num, best.den) ? `${raw} を約分して ${ratio(best.num, best.den)}。` : ""}辺の重みを w·${best.den} − ${best.num} にすると負閉路がなく、最小平均閉路は重み 0 の閉路になります。全頂点 0 から Bellman–Ford（${rounds} ラウンド）で potential を作り、potential[to] = potential[from] + 重み の辺（tight）だけを残します。`);
    const tadj = range(0, n).map(() => []);
    tight.forEach((id, j) => tadj[g.edges[id][0]].push({to: g.edges[id][1], id: j}));
    const found = findCycle(n, tadj, true);
    cycle = {vertices: [...found.vertices, found.vertices[0]], edges: found.edges.map(j => tight[j])};
    emit(`閉路 ${cycle.vertices.join(" → ")}`, `tight な辺だけのグラフで find_cycle（頂点 0 から DFS）が見つけた閉路です。元の重みの和 ${cycle.edges.reduce((a, id) => a + g.edges[id][2], 0)}、辺 ${cycle.edges.length} 本で平均 ${ratio(best.num, best.den)}。`);
    return {steps, answers: {}, result: {numerator: best.num, denominator: best.den, vertices: cycle.vertices.join(" → "), edge_ids: cycle.edges}};
  }

  // shortest_directed_cycle.hpp：各頂点 s から Dijkstra し、s へ戻る辺 (u, s) で dist[u] + w を候補にする（真に小さいときだけ更新）
  function shortestDirectedCycle(input) {
    const g = readGraph(input, {kind: "directed", maxN: 7, maxM: 12, wmin: 0, weightNote: "（非負の整数だけ）"}), adj = adjacency(g);
    let best = null, s = -1, dist = Array(g.n).fill(null), back = [];
    const {steps, emit} = recorder(() => ({
      state: {s, best: best ? best.cost : "なし"},
      panels: [graphPanel(s < 0 ? "グラフ（辺の数字は重み）" : `s = ${s} からの最短距離（太線：これまでの最短閉路、青：s へ戻る辺）`, g, {
          mark: best ? best.edges : [], sub: s < 0 ? undefined : dist.map(d => `d=${fmt(d)}`), active: s >= 0 ? [s] : [], activeEdges: back.map(b => b.id)}),
        {title: `s へ戻る辺（候補は dist[u] + w）`, columns: ["辺", "u → s", "dist[u] + w", "判定"], rows: back.map(b => [`#${b.id}`, `${b.from} → ${s}`, fmt(b.cost), b.note]), empty: "s へ戻る辺はありません。"},
        {title: "これまでの最短閉路", columns: ["cost", "頂点の列", "辺の番号"], rows: best ? [[best.cost, best.vertices.join(" → "), best.edges.join(", ")]] : [], empty: "まだありません。"}]}));
    emit("各頂点 s を始点に Dijkstra", "s から u への最短路に辺 u → s を足すと s を通る最短の閉路になります。全頂点で試し、いちばん軽いものを残します。");
    for (s = 0; s < g.n; ++s) {
      const r = dijkstra(g.n, adj, s);
      dist = r.dist; back = [];
      g.edges.forEach(([u, v, w], id) => {
        if (v !== s) return;
        if (dist[u] === null) { back.push({id, from: u, cost: null, note: "u に届かない"}); return; }
        const cost = dist[u] + w;
        if (best && !(cost < best.cost)) { back.push({id, from: u, cost, note: `${best.cost} 以上なので捨てる`}); return; }
        const p = restore(s, u, r.dist, r.parent, r.parentEdge);
        best = {cost, vertices: [...p.vertices, s], edges: [...p.edges, id]};
        back.push({id, from: u, cost, note: "最短を更新"});
      });
      emit(`s = ${s}`, back.length ? back.map(b => `#${b.id}（${b.from} → ${s}）：${b.cost === null ? `${b.from} に届かない` : `${fmt(dist[b.from])} + ${g.edges[b.id][2]} = ${b.cost}、${b.note}`}`).join("。") + "。" : `${s} へ入る辺がないので、${s} を通る閉路はありません。`);
    }
    s = -1; back = []; dist = Array(g.n).fill(null);
    emit(best ? `最短閉路 cost ${best.cost}` : "閉路なし", best ? `${best.vertices.join(" → ")}（辺 ${best.edges.join(", ")}）。vertices は始点に戻って閉じた列です。` : "どの s にも戻る経路がないので nullopt を返します。");
    return {steps, answers: {}, result: best ? {cost: best.cost, vertices: best.vertices.join(" → "), edge_ids: best.edges} : {cycle: "nullopt（閉路なし）"}};
  }

  // shortest_undirected_cycle.hpp：辺 e = (u, v) を 1 本ずつ除き、u から Dijkstra（v を取り出したら止める）。dist[v] + w(e) が候補
  function shortestUndirectedCycle(input) {
    const g = readGraph(input, {kind: "undirected", maxN: 7, maxM: 12, wmin: 0, weightNote: "（非負の整数だけ）"}), adj = adjacency(g);
    let best = null, excluded = -1, dist = Array(g.n).fill(null), found = null;
    const rows = [];
    const {steps, emit} = recorder(() => ({
      state: {excluded: excluded < 0 ? "—" : `#${excluded}`, best: best ? best.cost : "なし"},
      panels: [graphPanel(excluded < 0 ? (best ? "最短閉路（太線）" : "グラフ（辺の数字は重み）") : `辺 #${excluded} を除いた Dijkstra（点線：除いた辺、青：見つけた経路、太線：これまでの最短閉路）`, g, {
          mark: best ? best.edges : [], dashed: excluded >= 0 ? [excluded] : [], sub: excluded < 0 ? undefined : dist.map(d => `d=${fmt(d)}`),
          active: excluded >= 0 ? [g.edges[excluded][0], g.edges[excluded][1]] : [], activeEdges: found ? found.edges : []}),
        {title: "除いた辺ごとの候補（両端を結ぶ別の最短路 + その辺）", columns: ["除いた辺", "u − v の最短路", "閉路の重み", "判定"], rows: rows.slice(), hot: excluded >= 0 ? [rows.length - 1] : [], empty: "まだありません。"}]}));
    emit("辺を 1 本ずつ除いて両端を結ぶ", "辺 (u, v) を通る最短の閉路は、その辺を使わない u から v への最短路にその辺を足したものです。全部の辺で試し、真に軽いときだけ更新します。");
    for (excluded = 0; excluded < g.edges.length; ++excluded) {
      const [u, v, w] = g.edges[excluded], r = dijkstra(g.n, adj, u, {skip: e => e.id === excluded, stop: v});
      dist = r.dist; found = null;
      let note;
      if (dist[v] === null) { note = "届かない"; rows.push([`#${excluded}（${u} − ${v}）`, "なし", "—", note]); }
      else {
        const cost = dist[v] + w, p = restore(u, v, r.dist, r.parent, r.parentEdge);
        found = p;
        if (best && !(cost < best.cost)) note = `${best.cost} 以上なので捨てる`;
        else { best = {cost, vertices: [...p.vertices, u], edges: [...p.edges, excluded]}; note = "最短を更新"; }
        rows.push([`#${excluded}（${u} − ${v}）`, p.vertices.join(" − "), cost, note]);
      }
      emit(`辺 #${excluded}（${u} − ${v}）を除く`, dist[v] === null ? `${u} から ${v} へ、#${excluded} を使わずには届きません。この辺は閉路に乗りません。`
        : u === v ? `自己ループなので、それだけで重み ${w} の閉路です。${note}。`
        : `${u} から ${v} への最短路は ${found.vertices.join(" − ")}（距離 ${dist[v]}）。#${excluded} の重み ${w} を足して ${dist[v] + w}。${note}。（${v} を取り出したところで Dijkstra を止めるので、ほかの頂点の距離は途中の値です。）`);
    }
    excluded = -1; found = null; dist = Array(g.n).fill(null);
    emit(best ? `最短閉路 cost ${best.cost}` : "閉路なし", best ? `${best.vertices.join(" − ")}（辺 ${best.edges.join(", ")}）。` : "どの辺も閉路に乗らない（森）ので nullopt を返します。");
    return {steps, answers: {}, result: best ? {cost: best.cost, vertices: best.vertices.join(" − "), edge_ids: best.edges} : {cycle: "nullopt（閉路なし）"}};
  }

  // ---- k 本の最短 walk（Eppstein 法）--------------------------------------------------------------
  // ordered_structure/persistent_leftist_heap.hpp。k_shortest_walks の Compare は a.delta > b.delta なので根が delta 最小（同じなら左の引数が根）。
  // meld は通った節点を複製する（永続）。build は新しい節点どうしを複製せずに 2 つずつ併合する
  function persistentLeftistHeap() {
    const nodes = [{value: null, left: 0, right: 0, rank: 0, size: 0}];
    const make = node => { nodes.push({...node}); return nodes.length - 1; };
    function join(a, b, copy) {
      if (!a || !b) return a || b;
      if (nodes[a].value.delta > nodes[b].value.delta) [a, b] = [b, a];
      if (copy) a = make(nodes[a]);
      const child = join(nodes[a].right, b, copy), node = nodes[a];
      node.right = child;
      if (nodes[node.left].rank < nodes[node.right].rank) [node.left, node.right] = [node.right, node.left];
      node.rank = nodes[node.right].rank + 1; node.size = 1 + nodes[node.left].size + nodes[node.right].size;
      return a;
    }
    return {nodes, meld: (a, b) => join(a, b, true), top: r => nodes[r].value, children: r => [nodes[r].left, nodes[r].right],
      build(values) {
        let roots = values.map(value => make({value, left: 0, right: 0, rank: 1, size: 1}));
        while (roots.length > 1) {
          const next = [];
          for (let i = 0; i < roots.length; i += 2) next.push(i + 1 < roots.length ? join(roots[i], roots[i + 1], false) : roots[i]);
          roots = next;
        }
        return roots.length ? roots[0] : 0;
      }};
  }
  // 永続 heap の 1 つの根から下を木の図に（子が片方だけのときは空いた側に見えない節点を置いて左右を保つ）
  function heapTree(title, heap, root, {hot = [], empty = "空です。"} = {}) {
    const labels = [], sub = [], classes = [], edges = [], active = [];
    const visit = r => {
      const me = labels.length, x = heap.top(r);
      labels.push(`δ${x.delta}`); sub.push(`#${x.edge} ${x.from}→${x.to}`); classes.push("");
      if (hot.includes(r)) active.push(me);
      const kids = heap.children(r);
      if (kids[0] || kids[1]) for (const c of kids) {
        if (c) edges.push([me, visit(c)]);
        else { edges.push([me, labels.length, "", "hidden"]); labels.push(""); sub.push(""); classes.push("ghost"); }
      }
      return me;
    };
    if (root) visit(root);
    return {title, tree: {n: labels.length, labels, sub, edges, classes}, active, empty};
  }

  function kShortestWalks(input) {
    const g = readGraph(input, {minN: 1, maxN: 6, maxM: 10, wmin: 0, weightNote: "（非負の整数だけ）"}), adj = adjacency(g), n = g.n;
    const s = vertexOf(input, "source", n, "始点 s "), t = vertexOf(input, "target", n, "終点 t "), k = integer(input.k, 0, 10, "k ");
    const heap = persistentLeftistHeap(), heaps = Array(n).fill(0), sidetracks = [];
    let dist = Array(n).fill(null), successor = Array(n).fill(-1), treeEdge = Array(n).fill(-1);
    const costs = [], tails = [], choices = [], queue = minQueue((a, b) => a[0] - b[0] || a[1] - b[1] || a[2] - b[2]);
    let phase = "tree", focus = -1, shown = 0, shownTitle = "", hotNodes = [], walkEdges = [];
    // KShortestWalksResult::path(rank)：選んだ sidetrack の鎖を前から順に、最短路木の辺でつなぐ
    const path = rank => {
      const chain = [];
      for (let c = tails[rank]; c !== -1; c = choices[c].previous) chain.push(c);
      chain.reverse();
      const vertices = [s], edges = [];
      let v = s;
      const follow = stop => { while (v !== stop) { edges.push(treeEdge[v]); v = successor[v]; vertices.push(v); } };
      for (const c of chain) { const a = choices[c]; follow(a.from); edges.push(a.edge); v = a.to; vertices.push(v); }
      follow(t);
      return {vertices, edges, sidetracks: chain.map(c => choices[c].edge)};
    };
    const nodeText = r => { const x = heap.top(r); return `節点 ${r}（δ${x.delta}：#${x.edge} ${x.from}→${x.to}）`; };
    const {steps, emit} = recorder(() => {
      const panels = [graphPanel(phase === "tree" ? "逆向きの Dijkstra（太線：各頂点から t への最短路の次の辺 tree_edge。頂点の下は t までの距離）"
        : "最短路木（太線）と walk（青）。頂点の下は t までの距離", g, {mark: treeEdge.filter(e => e >= 0), sub: dist.map(d => `→t ${fmt(d)}`),
        classes: range(0, n).map(v => (v === s || v === t ? "root" : "")), active: focus >= 0 ? [focus] : [], activeEdges: walkEdges})];
      if (phase !== "tree") panels.push({title: "sidetrack（木の辺以外の辺 v → to。δ = w + d(to) − d(v) は遠回りの増分）", columns: ["v", "辺", "δ"],
        rows: sidetracks.map(x => [x.from, `#${x.edge} ${arc(true, x.from, x.to)}`, x.delta]), hot: sidetracks.map((x, i) => (x.from === focus ? i : -1)).filter(i => i >= 0), empty: "sidetrack はありません。"});
      if (shownTitle) panels.push(heapTree(shownTitle, heap, shown, {hot: hotNodes, empty: "空です（使える sidetrack がない）。"}));
      if (phase === "walks") panels.push({title: "候補のキュー（(cost, 節点, prefix) の小さい順）", columns: ["cost", "heap の節点", "prefix"],
        rows: queue.sorted().map(([c, r, p]) => [c, nodeText(r), p]), hot: queue.size ? [0] : [], empty: "空です。"});
      if (costs.length) panels.push({title: "見つけた walk（cost の小さい順。同じ頂点・辺を何度通ってもよい）", columns: ["rank", "cost", "頂点の列", "使った sidetrack"],
        rows: costs.map((c, i) => { const p = path(i); return [i, c, p.vertices.join(" → "), p.sidetracks.map(e => `#${e}`).join(", ") || "なし（最短路）"]; }), hot: [costs.length - 1]});
      return {state: {"heap の節点数": heap.nodes.length - 1, "見つけた数": costs.length}, panels};
    });
    if (!k) { emit("k = 0", "空の結果を返します。"); return {steps, answers: {}, result: {costs: []}}; }
    const rev = {n, directed: g.directed, edges: g.edges.map(([u, v, w]) => [v, u, w])};
    const r = dijkstra(n, adjacency(rev), t);
    dist = r.dist; successor = r.parent; treeEdge = r.parentEdge;
    emit(`t = ${t} から逆向きに Dijkstra`, `辺の向きを逆にしたグラフで t から Dijkstra し、各頂点から t への最短距離 d と、最短路で次に進む頂点 successor・辺 tree_edge を求めます。${dist[s] === null ? `s = ${s} から t に届かないので、空の結果を返します。` : ""}`);
    if (dist[s] === null) return {steps, answers: {}, result: {costs: []}};
    const children = range(0, n).map(() => []);
    for (let v = 0; v < n; ++v) if (dist[v] !== null) {
      if (successor[v] !== -1) children[successor[v]].push(v);
      let previousLoop = -1;
      const local = [];
      for (const e of adj[v]) {
        if (!g.directed && e.to === v) { if (e.id === previousLoop) continue; previousLoop = e.id; }
        if (dist[e.to] === null || (e.id === treeEdge[v] && e.to === successor[v])) continue;
        local.push({delta: e.w + dist[e.to] - dist[v], from: v, to: e.to, edge: e.id});
      }
      sidetracks.push(...local);
      heaps[v] = heap.build(local);
    }
    phase = "heaps";
    emit("sidetrack を集めて頂点ごとの heap を作る", `t に届く頂点 v ごとに、最短路木の辺以外の辺（sidetrack）を δ（その辺を使うと増える距離）付きで集め、delta が小さいほど根に近い leftist heap にします（${sidetracks.length} 個）。${g.directed ? "" : "無向の自己ループは隣接リストに 2 回入るので 1 回だけ数えます。"}`);
    const order = [t];
    for (let i = 0; i < order.length; ++i) {
      const v = order[i];
      if (successor[v] !== -1) {
        const before = heap.nodes.length;
        heaps[v] = heap.meld(heaps[v], heaps[successor[v]]);
        focus = v; shown = heaps[v]; shownTitle = `heaps[${v}]（永続 leftist heap。根が δ 最小。青は meld で複製した節点）`;
        hotNodes = range(before, heap.nodes.length);
        emit(`heaps[${v}] = meld(heaps[${v}], heaps[${successor[v]}])`, `t への最短路で ${v} の次は ${successor[v]}。${v} から t へ向かう途中のどこで sidetrack しても walk になるので、${successor[v]} の heap を併合します。永続なので、通った ${heap.nodes.length - before} 個の節点だけを複製し、${successor[v]} 側の heap は壊しません。`);
      }
      for (const c of children[v]) order.push(c);
    }
    phase = "walks"; focus = -1;
    costs.push(dist[s]); tails.push(-1);
    if (k > 1 && heaps[s]) queue.push([dist[s] + heap.top(heaps[s]).delta, heaps[s], -1]);
    shown = heaps[s]; shownTitle = `heaps[${s}]（s から使える sidetrack 全体）`; hotNodes = heaps[s] ? [heaps[s]] : []; walkEdges = path(0).edges;
    emit(`rank 0：最短路（cost ${dist[s]}）`, `sidetrack を使わない最短路 ${path(0).vertices.join(" → ")}。${costs.length < k ? (heaps[s] ? `次の候補として heaps[${s}] の根（δ 最小の sidetrack を 1 本使う）を入れます。` : "使える sidetrack がないので、walk はこれだけです。") : ""}`);
    while (queue.size && costs.length < k) {
      const [cost, node, prefix] = queue.pop(), current = heap.top(node);
      const choice = choices.length;
      choices.push({previous: prefix, from: current.from, to: current.to, edge: current.edge});
      costs.push(cost); tails.push(choice);
      const p = path(costs.length - 1);
      shown = node; shownTitle = `取り出した節点 ${node} から下の heap`; hotNodes = [node]; walkEdges = p.edges;
      const head = `候補 (${cost}, ${node}, ${prefix}) を取り出し、${prefix < 0 ? "" : `rank ${tails.indexOf(prefix)} の walk の後に `}sidetrack #${current.edge}（${current.from}→${current.to}、δ${current.delta}）を使います：${p.vertices.join(" → ")}。`;
      if (costs.length === k) { emit(`rank ${costs.length - 1}：cost ${cost}`, `${head}k = ${k} 本そろったので終わります。`); break; }
      const added = [];
      for (const child of heap.children(node)) if (child) { queue.push([cost + heap.top(child).delta - current.delta, child, prefix]); added.push(`子 ${nodeText(child)} に取り替える (${cost + heap.top(child).delta - current.delta})`); }
      const continuation = heaps[current.to];
      if (continuation) { queue.push([cost + heap.top(continuation).delta, continuation, choice]); added.push(`この後 heaps[${current.to}] の根 ${nodeText(continuation)} をもう 1 本使う (${cost + heap.top(continuation).delta})`); }
      emit(`rank ${costs.length - 1}：cost ${cost}`, `${head}${added.length ? `候補に ${added.join("、")} を入れます。` : "新しい候補はありません。"}`);
    }
    if (costs.length < k) { shownTitle = ""; walkEdges = []; emit("候補が空", `walk は ${costs.length} 本しかありません（閉路を回れないため）。`); }
    return {steps, answers: {}, result: {costs, walks: costs.map((c, i) => `${c}: ${path(i).vertices.join("→")}`)},
      allPaths: costs.map((c, i) => path(i))}; // allPaths はテストが C++ の path(rank) と比べるためのもの
  }

  // ---- 非零パス（shortest_nonzero_path.hpp）。群は Z/mZ（足し算）。辺のラベルは元の向き u → v の値で、逆向きは逆元 ------------------
  function shortestNonzeroPath(input) {
    const m = integer(input.modulus, 2, 6, "群の位数 m "), n = integer(input.n, 1, 7, "頂点数 n ");
    const list = input.edges || [];
    if (!Array.isArray(list) || list.length > 10) fail("辺は 0〜10 本にしてください。");
    const raw = list.map((row, i) => {
      if (!Array.isArray(row) || row.length !== 4 || row.some(x => !Number.isInteger(x))) fail(`辺の ${i + 1} 行目は「u v 重み ラベル」の 4 つの整数にしてください。`);
      const [u, v, w, l] = row;
      if (u < 0 || u >= n || v < 0 || v >= n) fail(`辺の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      if (w < 0 || w > 99) fail(`辺の ${i + 1} 行目：重みは 0〜99 にしてください（非負の整数だけ）。`);
      if (l < 0 || l >= m) fail(`辺の ${i + 1} 行目：ラベルは 0〜${m - 1}（Z/${m}Z の元）にしてください。`);
      return row;
    });
    const g = {n, directed: false, edges: raw.map(([u, v, w]) => [u, v, w])}, labels = raw.map(e => e[3]), adj = adjacency(g), M = g.edges.length;
    const source = vertexOf(input, "source", n, "始点 s "), target = vertexOf(input, "target", n, "経路を復元する終点 t ");
    const op = (a, b) => (a + b) % m, inverse = a => (m - a) % m;
    const d = Array(n).fill(null), q = Array(n).fill(null), label = Array(n).fill(0), parent = Array(n).fill(-1), parentEdge = Array(n).fill(-1), depth = Array(n).fill(0);
    const witness = Array(n).fill(-1), origin = Array(n).fill(-1), consistent = Array(M).fill(false), height = Array(M).fill(null), owner = Array(M).fill(-1), dsu = range(0, n);
    const heap = minQueue();
    let phase = "dijkstra", active = [], activeEdges = [], finalPath = null;
    const {steps, emit} = recorder(() => ({
      state: {phase},
      panels: [graphPanel(finalPath ? `経路 path(${target})（太線）` : phase === "dijkstra" ? "Dijkstra の最短路木（太線）。頂点の下は距離 d と木の経路のラベル ℓ"
          : "点線：ラベルが合わない辺（木の経路と比べて非零の閉路を作る）。頂点の下は q（非零の経路の長さ）", g, {
          label: (e, id) => `#${id}: ${e[2]}・ℓ${labels[id]}`, mark: finalPath ? finalPath.edges : parentEdge.filter(e => e >= 0),
          dashed: phase === "dijkstra" ? [] : range(0, M).filter(id => d[g.edges[id][0]] !== null && d[g.edges[id][1]] !== null && !consistent[id]),
          sub: range(0, n).map(v => (phase === "dijkstra" ? `d=${fmt(d[v])} ℓ=${d[v] === null ? "—" : label[v]}` : `q=${fmt(q[v])}`)),
          classes: range(0, n).map(v => (v === source ? "root" : "")), active, activeEdges}),
        {title: "頂点ごとの値（ℓ は s からの最短路木の経路のラベル。q はラベルが非零になる経路の長さ）", columns: ["頂点", "d", "ℓ", "depth", "q", "witness", "origin"],
          rows: range(0, n).map(v => [v, fmt(d[v]), d[v] === null ? "—" : label[v], depth[v], fmt(q[v]), witness[v], origin[v]]), hot: active},
        ...(phase === "dijkstra" ? [] : [{title: "高さのキュー（(height, 辺) の小さい順。height は辺を通る閉路の長さの目安）", columns: ["height", "辺"],
          rows: heap.sorted().map(([h, id]) => [h, `#${id}（${g.edges[id][0]} − ${g.edges[id][1]}）`]), hot: heap.size ? [0] : [], empty: "空です。"}])]}));
    d[source] = 0; heap.push([0, source]);
    emit(`始点 ${source} から Dijkstra`, `ふつうの最短路を求めながら、木の経路に沿ったラベルの積 ℓ を記録します（Z/${m}Z なので和 mod ${m}）。逆向きに通る辺のラベルは逆元です。`);
    while (heap.size) {
      const [length, v] = heap.pop();
      if (length !== d[v]) continue;
      const updated = [];
      for (const e of adj[v]) {
        const nd = length + e.w;
        if (d[e.to] === null || nd < d[e.to]) {
          d[e.to] = nd; parent[e.to] = v; parentEdge[e.to] = e.id; depth[e.to] = depth[v] + 1;
          const edgeLabel = g.edges[e.id][0] === v ? labels[e.id] : inverse(labels[e.id]);
          label[e.to] = op(label[v], edgeLabel); heap.push([nd, e.to]); updated.push(`d[${e.to}] = ${nd}・ℓ = ${label[e.to]}`);
        }
      }
      active = [v]; activeEdges = [];
      emit(`頂点 ${v} を取り出す（d = ${length}）`, updated.length ? `${updated.join("、")}。` : "更新する隣接先はありません。");
    }
    const pushed = [];
    for (let id = 0; id < M; ++id) {
      const [u, v, w] = g.edges[id];
      if (d[u] === null || d[v] === null) continue;
      consistent[id] = op(label[u], labels[id]) === label[v];
      if (!consistent[id] && u !== v) { height[id] = d[u] + d[v] + w; heap.push([height[id], id]); pushed.push(`#${id}（${height[id]}）`); }
    }
    phase = "blossom"; active = []; activeEdges = range(0, M).filter(id => height[id] !== null);
    emit("ラベルが合わない辺を探す", `ℓ[u] + ラベル = ℓ[v] とならない辺は、木の経路と合わせると非零の閉路を作ります。そういう辺（自己ループを除く）を height = d[u] + d[v] + w でキューに入れます：${pushed.join("、") || "ありません"}。`);
    const root = v => { let a = v; while (dsu[a] !== a) a = dsu[a]; while (dsu[v] !== v) { const p = dsu[v]; dsu[v] = a; v = p; } return a; };
    while (heap.size) {
      const [h, id] = heap.pop();
      if (h !== height[id]) continue;
      const [eu, ev] = g.edges[id];
      let a = root(eu), b = root(ev);
      const blossom = [];
      while (a !== b) { if (depth[a] < depth[b]) [a, b] = [b, a]; blossom.push(a); a = root(parent[a]); }
      const from = owner[id];
      for (const w of blossom) { dsu[w] = a; q[w] = h - d[w]; witness[w] = id; origin[w] = from; }
      const raised = [];
      for (const w of blossom) for (const f of adj[w]) if (consistent[f.id]) {
        const candidate = q[w] + d[f.to] + f.w;
        if (height[f.id] === null || candidate < height[f.id]) { height[f.id] = candidate; owner[f.id] = w; heap.push([candidate, f.id]); raised.push(`#${f.id}（${candidate}）`); }
      }
      active = blossom; activeEdges = [id];
      emit(`辺 #${id} を取り出す（height ${h}）`, blossom.length
        ? `両端から木を上って合流点 ${a} までの頂点 ${blossom.join(", ")} を ${a} にまとめ、q[w] = ${h} − d[w] とします（witness = #${id}、origin = ${from}）。${raised.length ? `まとめた頂点から出るラベルの合う辺の height を下げます：${raised.join("、")}。` : ""}`
        : `両端はすでに同じまとまりにあるので、何もしません。`);
    }
    const ordinary = Array(n).fill(false), distance = Array(n).fill(null);
    for (let v = 0; v < n; ++v) if (d[v] !== null) { ordinary[v] = label[v] !== 0; distance[v] = ordinary[v] ? d[v] : q[v]; }
    const endpoints = g.edges.map(([u, v]) => [u, v]);
    // ShortestNonzeroPathResult::path(target)
    const tree = v => { const p = {vertices: [v], edges: []}; while (v !== source) { p.edges.push(parentEdge[v]); v = parent[v]; p.vertices.push(v); } p.vertices.reverse(); p.edges.reverse(); return p; };
    const ancestor = (x, y) => { while (depth[y] > depth[x]) y = parent[y]; return x === y; };
    const restorePath = tgt => {
      if (distance[tgt] === null) return {vertices: [], edges: []};
      if (ordinary[tgt]) return tree(tgt);
      const chain = [];
      for (let v = tgt; ; v = origin[v]) { chain.push(v); if (origin[v] < 0) break; }
      let p = {vertices: [], edges: []};
      for (const w of chain.reverse()) {
        const e = witness[w];
        let [u, v] = endpoints[e];
        if (origin[w] >= 0) { u = origin[w]; v = endpoints[e][0] ^ endpoints[e][1] ^ u; }
        if (origin[w] < 0) {
          if (!ancestor(w, v)) [u, v] = [v, u];
          p = tree(u); p.edges.push(e); p.vertices.push(v);
          while (v !== w) { p.edges.push(parentEdge[v]); v = parent[v]; p.vertices.push(v); }
        } else if (ancestor(w, v) && !ancestor(w, u)) {
          p.edges.push(e); p.vertices.push(v);
          while (v !== w) { p.edges.push(parentEdge[v]); v = parent[v]; p.vertices.push(v); }
        } else {
          const next = tree(v); next.edges.push(e); next.vertices.push(u);
          let j = p.vertices.length - 1;
          while (p.vertices[j] !== w) { next.edges.push(p.edges[j - 1]); next.vertices.push(p.vertices[--j]); }
          p = next;
        }
      }
      return p;
    };
    finalPath = restorePath(target); phase = "done"; active = finalPath.vertices; activeEdges = [];
    const total = finalPath.edges.reduce((x, e, i) => op(x, endpoints[e][0] === finalPath.vertices[i] ? labels[e] : inverse(labels[e])), 0);
    emit(`distance[${target}] = ${fmt(distance[target])}`, distance[target] === null ? `${target} へのラベルが非零の経路はありません（nullopt）。`
      : ordinary[target] ? `最短路のラベル ℓ[${target}] = ${label[target]} が非零なので、ふつうの最短路がそのまま答えです：${finalPath.vertices.join(" − ")}。`
      : `最短路のラベルは 0 なので q[${target}] = ${q[target]} が答えです。witness と origin をたどって復元：${finalPath.vertices.join(" − ")}（ラベル ${total}）。`);
    return {steps, answers: {}, result: {distance, path: finalPath.vertices.join(" − ") || "空", edge_ids: finalPath.edges},
      allPaths: range(0, n).map(restorePath)}; // allPaths はテストが C++ の path(v) と比べるためのもの
  }

  // ---- CSR（graph_basic/csr_graph.hpp）。辺は入力順、各頂点の arc は offsets[v] 以上 offsets[v + 1] 未満に詰める ------------------------
  function csrGraph(input) {
    const g = readGraph(input, {maxN: 6, maxM: 8}), n = g.n, factor = g.directed ? 1 : 2;
    const offsets = Array(n + 1).fill(0), arcs = Array(g.edges.length * factor).fill(null);
    let next = null, hotOff = [], hotNext = [], hotArcs = [], focusEdge = -1, done = false;
    const {steps, emit} = recorder(() => ({
      state: {offsets, next: next || "—", arc_count: arcs.length},
      panels: [graphPanel("グラフ（辺の番号は入力順）", g, {activeEdges: focusEdge >= 0 ? [focusEdge] : [], active: focusEdge >= 0 ? g.edges[focusEdge].slice(0, 2) : []}),
        {title: "offsets（頂点 v の arc は offsets[v] 以上 offsets[v + 1] 未満）", strip: offsets.slice(), labels: range(0, n + 1).map(String), hot: hotOff},
        ...(next ? [{title: "next（次に arc を置く位置。コンストラクタの中だけで使う）", strip: next.slice(0, n), hot: hotNext, fresh: true}] : []),
        {title: "arcs_（rev は無向の辺の反対向きの arc の位置。有向では −1）", columns: ["位置", "from", "to", "cost", "idx", "rev"],
          rows: arcs.map((a, i) => (a ? [i, a.from, a.to, a.cost, a.idx, a.rev] : [i, "", "", "", "", ""])), hot: hotArcs, empty: "arc はありません。"},
        ...(done ? [{title: "graph[v]：v から出る arc（idx / rev）", columns: ["v", "範囲", "arc"],
          rows: range(0, n).map(v => [v, `[${offsets[v]}, ${offsets[v + 1]})`, arcs.slice(offsets[v], offsets[v + 1]).map(a => `${a.idx} / ${a.rev}`).join("、") || "空"])}] : [])]}));
    g.edges.forEach(([u, v]) => { ++offsets[u + 1]; if (!g.directed) ++offsets[v + 1]; });
    hotOff = range(1, n + 1).filter(i => offsets[i]);
    emit("辺を数える", `辺を入力順に見て offsets[from + 1] を 1 増やします${g.directed ? "" : "（無向なので offsets[to + 1] も。自己ループは同じ頂点に 2 本）"}。いま offsets[v + 1] は頂点 v から出る arc の本数です。`);
    for (let v = 0; v < n; ++v) offsets[v + 1] += offsets[v];
    hotOff = range(0, n + 1);
    emit("累積和をとる", `offsets[v + 1] += offsets[v] で、頂点 v の arc の範囲 [offsets[v], offsets[v + 1]) が決まります。arc は全部で ${arcs.length} 本（${g.directed ? "有向なので辺と同じ数" : "無向なので辺の 2 倍"}）。`);
    next = offsets.slice(); hotOff = [];
    g.edges.forEach(([u, v, w], idx) => {
      const a = next[u]++;
      if (g.directed) { arcs[a] = {from: u, to: v, cost: w, idx, rev: -1}; hotArcs = [a]; hotNext = [u]; }
      else {
        const b = next[v]++;
        arcs[a] = {from: u, to: v, cost: w, idx, rev: b}; arcs[b] = {from: v, to: u, cost: w, idx, rev: a}; hotArcs = [a, b]; hotNext = [...new Set([u, v])];
      }
      focusEdge = idx;
      emit(`辺 #${idx}（${arc(g.directed, u, v)}）を置く`, g.directed ? `next[${u}] の位置 ${a} に arc を置き、next[${u}] を進めます。`
        : `${u} 側の位置 ${a} と ${v} 側の位置 ${hotArcs[1]} に向きの違う 2 本の arc を置き、互いの位置を rev に入れます。${u === v ? "自己ループも別々の 2 本の arc です。" : ""}`);
    });
    next = null; hotArcs = []; hotNext = []; focusEdge = -1; done = true;
    emit("できあがり", `graph[v] は arcs_ の [offsets[v], offsets[v + 1]) の範囲を返すだけです（O(1)）。辺 ${g.edges.length} 本、arc ${arcs.length} 本。`);
    return {steps, answers: {}, result: {edge_count: g.edges.length, arc_count: arcs.length, offsets, arcs: range(0, n).map(v => arcs.slice(offsets[v], offsets[v + 1]).map(a => `${a.idx}/${a.rev}`).join(" ") || "空")}};
  }

  // ---- 全域木の応用 --------------------------------------------------------------------------
  // union_find/disjoint_set_union.hpp と同じ結果を返す最小限の DSU（merge の成否と groups() の順だけを使う。groups は最小の頂点の順）
  function dsuOf(n) {
    const parent = range(0, n), size = Array(n).fill(1);
    let count = n;
    const leader = v => { while (parent[v] !== v) { parent[v] = parent[parent[v]]; v = parent[v]; } return v; };
    return {leader, get count() { return count; },
      merge(a, b) { a = leader(a); b = leader(b); if (a === b) return false; if (size[a] < size[b]) [a, b] = [b, a]; parent[b] = a; size[a] += size[b]; --count; return true; },
      groups() { const index = new Map(), out = []; for (let v = 0; v < n; ++v) { const r = leader(v); if (!index.has(r)) { index.set(r, out.length); out.push([]); } out[index.get(r)].push(v); } return out; }};
  }
  // graph_basic/kruskal.hpp：(cost, 辺番号) の順に見て、別の成分を結ぶ辺を採る
  function kruskalOf(n, edges) {
    const order = range(0, edges.length).sort((a, b) => edges[a][2] - edges[b][2] || a - b), dsu = dsuOf(n), chosen = [];
    let cost = 0;
    for (const id of order) if (dsu.merge(edges[id][0], edges[id][1])) { chosen.push(id); cost += edges[id][2]; }
    return {cost, edges: chosen, componentCount: dsu.count, order};
  }

  // directed_mst.hpp（Chu–Liu/Edmonds）。段ごとに各頂点の最小入辺を選び、閉路を 1 頂点に縮めた次の段を作る。最後に段を逆にたどって元の辺へ戻す
  function directedMst(input) {
    const g = readGraph(input, {kind: "directed", maxN: 6, maxM: 10}), n = g.n;
    const root = n ? vertexOf(input, "root", n, "根 root ") : 0;
    let current = {n, root, edges: g.edges.map(([u, v, w], id) => ({from: u, to: v, previous: id, cost: w})), incoming: [], members: range(0, n).map(v => [v]), depth: 0};
    const layers = [];
    let shown = current, mark = [], active = [], cycles = [], phase = "build", final = null;
    const vertexName = (layer, x) => (layer.depth ? `${x}` : `${x}`);
    const {steps, emit} = recorder(() => {
      if (final) return {state: {cost: final.cost}, panels: [graphPanel("有向全域木（太線：各頂点の parent_edge）", g, {mark: final.edges, classes: range(0, n).map(v => (v === root ? "root" : "")), sub: range(0, n).map(v => (v === root ? "根" : ""))})]};
      const lg = {n: shown.n, directed: true, edges: shown.edges.map(e => [e.from, e.to, e.cost])};
      return {state: {"段": shown.depth, "頂点数": shown.n, "辺の数": shown.edges.length},
        panels: [graphPanel(shown.depth ? `段 ${shown.depth}（閉路を縮めた頂点。下は元の頂点。辺の数字は減らした重み）` : "段 0（元のグラフ）", lg, {
            labels: range(0, shown.n).map(x => vertexName(shown, x)), mark, sub: range(0, shown.n).map(x => (shown.depth ? `{${shown.members[x].join(",")}}` : x === shown.root ? "根" : "")),
            classes: range(0, shown.n).map(x => (x === shown.root ? "root" : "")), active}),
          {title: `段 ${shown.depth} の辺（前の段の辺：この辺を作った 1 つ前の段の辺の番号）`, columns: ["#", "from → to", "cost", "前の段の辺"],
            rows: shown.edges.map((e, i) => [i, `${e.from} → ${e.to}`, e.cost, shown.depth ? e.previous : `元の #${e.previous}`]), hot: mark, empty: "辺はありません。"},
          ...(cycles.length ? [{title: "見つけた閉路（1 頂点に縮める）", columns: ["閉路", "頂点"], rows: cycles.map((c, i) => [`C${i}`, c.join(" → ")])}] : [])]};
    });
    if (!n) { final = {cost: 0, edges: []}; emit("頂点なし", "空のグラフは cost 0 の空の木を返します。"); return {steps, answers: {}, result: {cost: 0, parent: [], parent_edge: []}}; }
    for (;;) {
      current.incoming = Array(current.n).fill(-1);
      current.edges.forEach((e, i) => {
        if (e.from === e.to || e.to === current.root) return;
        const best = current.incoming[e.to];
        if (best < 0 || e.cost < current.edges[best].cost) current.incoming[e.to] = i;
      });
      shown = current; mark = current.incoming.filter(i => i >= 0); active = []; cycles = [];
      const missing = range(0, current.n).filter(v => v !== current.root && current.incoming[v] < 0);
      emit(`段 ${current.depth}：各頂点の最小の入辺`, `根以外の頂点ごとに、入ってくる辺のうち最も軽いもの（同じなら番号の小さい辺）を選びます（自己ループと根に入る辺は使いません）。${missing.length ? `頂点 ${missing.join(", ")} に入る辺がないので、根から全頂点へは届きません（nullopt）。` : ""}`);
      if (missing.length) return {steps, answers: {}, result: {cost: "nullopt（根から届かない頂点がある）"}};
      const component = Array(current.n).fill(-1), seen = Array(current.n).fill(-1);
      let count = 0;
      const found = [];
      for (let s = 0; s < current.n; ++s) {
        let v = s;
        while (v !== current.root && component[v] < 0 && seen[v] !== s) { seen[v] = s; v = current.edges[current.incoming[v]].from; }
        if (v !== current.root && component[v] < 0) {
          const cycle = [];
          let u = v;
          do { component[u] = count; cycle.push(u); u = current.edges[current.incoming[u]].from; } while (u !== v);
          found.push(cycle); ++count;
        }
      }
      if (!count) {
        emit(`段 ${current.depth}：閉路なし`, "選んだ入辺をたどると、どの頂点からも根に着きます。これがこの段の最小の有向全域木です。");
        break;
      }
      for (let v = 0; v < current.n; ++v) if (component[v] < 0) component[v] = count++;
      const next = {n: count, root: component[current.root], edges: [], incoming: [], members: range(0, count).map(() => []), depth: current.depth + 1};
      for (let v = 0; v < current.n; ++v) next.members[component[v]].push(...current.members[v]);
      next.members.forEach(m => m.sort((a, b) => a - b));
      current.edges.forEach((e, i) => {
        const a = component[e.from], b = component[e.to];
        if (a === b || e.to === current.root) return;
        next.edges.push({from: a, to: b, previous: i, cost: e.cost - current.edges[current.incoming[e.to]].cost});
      });
      cycles = found.map(c => c.slice().reverse()); active = found.flat();
      emit(`段 ${current.depth}：閉路を縮める`, `選んだ入辺が閉路 ${cycles.map(c => c.join(" → ")).join("、")} を作ります。閉路を 1 頂点にまとめ、閉路の中の頂点 v に入る辺の重みから v の入辺の重みを引きます（その辺に取り替えたときに増える重み）。まとめた頂点どうしの辺と根に入る辺は捨てます。`);
      layers.push(current); current = next;
    }
    let chosen = current.incoming;
    while (layers.length) {
      const previous = layers.pop(), expanded = previous.incoming.slice();
      for (const edge of chosen) if (edge >= 0) { const id = current.edges[edge].previous; expanded[previous.edges[id].to] = id; }
      chosen = expanded; current = previous;
      shown = current; mark = chosen.filter(i => i >= 0); active = []; cycles = [];
      emit(`段 ${current.depth} に戻す`, "上の段で選んだ辺を、それを作ったこの段の辺に戻します。その辺が入る頂点だけ入辺を取り替え、閉路のほかの頂点は元の入辺のままです（閉路が 1 か所で切れる）。");
    }
    const parent = Array(n).fill(-1), parentEdge = Array(n).fill(-1);
    parent[root] = root;
    let cost = 0;
    for (let v = 0; v < n; ++v) if (v !== root) { const id = current.edges[chosen[v]].previous; parent[v] = g.edges[id][0]; parentEdge[v] = id; cost += g.edges[id][2]; }
    final = {cost, edges: parentEdge.filter(id => id >= 0)};
    emit(`最小の有向全域木 cost ${cost}`, `parent = [${parent.join(", ")}]（根は自分自身）、parent_edge = [${parentEdge.join(", ")}]。`);
    return {steps, answers: {}, result: {cost, parent, parent_edge: parentEdge}};
  }

  // manhattan_mst.hpp：4 回のスイープで各点の候補辺を O(1) 本に絞り、Kruskal で全域木にする（KACTL の方法）
  function manhattanMst(input) {
    const points = input.points || [];
    if (!Array.isArray(points) || points.length > 8) fail("点は 0〜8 個にしてください。");
    points.forEach((p, i) => { if (!Array.isArray(p) || p.length !== 2 || p.some(x => !Number.isInteger(x) || x < -20 || x > 20)) fail(`点の ${i + 1} 行目は「x y」の −20〜20 の整数にしてください。`); });
    const n = points.length, t = points.map(([x, y]) => [x, y]), order = range(0, n), candidates = [];
    const names = ["(x, y)", "(y, x)", "(−y, x)", "(x, −y)"]; // 各スイープで見る座標（前のスイープの後に入れ替え・反転する）
    let found = [], kruskal = null, hot = -1;
    const {steps, emit} = recorder(() => ({
      state: {"候補辺": candidates.length},
      panels: [{title: kruskal ? "Manhattan MST（太線）と候補辺（点線）" : "点と候補辺（点線。青はこのスイープで足した辺）", plane: {
          points: points.map(([x, y], i) => ({x, y, label: `P${i}`, state: i === hot ? "now" : ""})),
          segments: candidates.map(([i, j], k) => ({x1: points[i][0], y1: points[i][1], x2: points[j][0], y2: points[j][1],
            state: kruskal ? (kruskal.edges.includes(k) ? "mark" : "dashed") : found.includes(k) ? "now" : "dashed"}))}},
        {title: "候補辺（Kruskal はこれだけを見る）", columns: ["#", "点", "L1 距離", kruskal ? "全域木" : "見つけたスイープ"],
          rows: candidates.map(([i, j, w, d], k) => [k, `P${i} − P${j}`, w, kruskal ? (kruskal.edges.includes(k) ? "採る" : "") : d + 1]), hot: kruskal ? kruskal.edges : found, empty: "まだありません。"}]}));
    emit("点を置く", "完全グラフの辺は O(n²) 本ありますが、各点から 8 つの方向（45° ずつの区画）それぞれで最も近い点だけを候補にすれば、最小全域木の辺はその中に入ります。");
    for (let direction = 0; direction < 4; ++direction) {
      order.sort((a, b) => { const x = t[a][0] + t[a][1], y = t[b][0] + t[b][1]; return x !== y ? x - y : a - b; });
      const frontier = []; // [-y, i] を -y の昇順に（std::map）
      found = [];
      for (const i of order) {
        const [x, y] = t[i];
        let at = frontier.findIndex(([key]) => key >= -y);
        while (at >= 0 && at < frontier.length) {
          const j = frontier[at][1], dx = x - t[j][0], dy = y - t[j][1];
          if (dx < dy) break;
          candidates.push([i, j, dx + dy, direction]); found.push(candidates.length - 1);
          frontier.splice(at, 1);
        }
        const same = frontier.findIndex(([key]) => key === -y);
        if (same >= 0) frontier[same][1] = i;
        else { const pos = frontier.findIndex(([key]) => key > -y); frontier.splice(pos < 0 ? frontier.length : pos, 0, [-y, i]); }
      }
      emit(`スイープ ${direction + 1}：座標 ${names[direction]} で`,
        `x + y の小さい順（同じなら番号順）に点を見て、まだ相手の決まっていない点の集合（−y をキーにした std::map）から、この点から見て決まった 45° の区画にある点を近い順に取り出して辺にします。${found.length ? `足した辺：${found.map(k => `P${candidates[k][0]} − P${candidates[k][1]}（${candidates[k][2]}）`).join("、")}。` : "足した辺はありません。"}`);
      for (const p of t) { if (direction & 1) p[0] = -p[0]; else [p[0], p[1]] = [p[1], p[0]]; }
    }
    found = [];
    kruskal = kruskalOf(n, candidates);
    emit(`Kruskal：cost ${kruskal.cost}`, `候補辺 ${candidates.length} 本（4n 本以下）を (距離, 番号) の順に見て、別の成分を結ぶ辺を採ります。全域木の辺：${kruskal.edges.map(k => `P${candidates[k][0]} − P${candidates[k][1]}`).join("、") || "なし"}。`);
    return {steps, answers: {}, result: {cost: kruskal.cost, edges: kruskal.edges.map(k => `P${candidates[k][0]}−P${candidates[k][1]}（${candidates[k][2]}）`), component_count: kruskal.componentCount},
      allEdges: kruskal.edges.map(k => candidates[k].slice(0, 3))}; // allEdges はテストが C++ の辺と比べるためのもの
  }

  // mst_sensitivity.hpp：Kruskal の木を HLD で分け、木の外の辺 (u, v) ごとに u − v の木の経路の最大・2 番目（重みが真に小さいもの）を
  // セグメント木で、経路の各辺の「代わりに使える最小の外の辺」を双対セグメント木の chmin で求める
  const pathOp = (s, t) => {
    const r = [null, null];
    for (const item of [s[0], s[1], t[0], t[1]]) if (item) {
      if (!r[0] || r[0][0] < item[0]) { r[1] = r[0]; r[0] = item; }
      else if (item[0] < r[0][0] && (!r[1] || r[1][0] < item[0])) r[1] = item;
    }
    return r;
  };
  function hldOf(n, treeEdges) {
    // tree/rooted_tree.hpp（根 0 から反復 DFS）と tree/heavy_light_decomposition.hpp
    const adj = range(0, n).map(() => []);
    treeEdges.forEach(([u, v], id) => { adj[u].push({to: v, id}); adj[v].push({to: u, id}); });
    const parent = Array(n).fill(-1), parentEdge = Array(n).fill(-1), depth = Array(n).fill(0), size = Array(n).fill(1), seen = Array(n).fill(false), preorder = [], roots = [];
    for (let i = -1; i < n; ++i) {
      const start = i < 0 ? 0 : i;
      if (seen[start]) continue;
      roots.push(start); seen[start] = true; preorder.push(start);
      const stack = [[start, 0]];
      while (stack.length) {
        const top = stack[stack.length - 1], v = top[0];
        if (top[1] < adj[v].length) {
          const e = adj[v][top[1]++];
          if (e.id === parentEdge[v]) continue;
          seen[e.to] = true; parent[e.to] = v; parentEdge[e.to] = e.id; depth[e.to] = depth[v] + 1; preorder.push(e.to); stack.push([e.to, 0]);
        } else { stack.pop(); if (parent[v] !== -1) size[parent[v]] += size[v]; }
      }
    }
    const heavy = Array(n).fill(-1), head = Array(n).fill(0), pos = Array(n).fill(0), at = [];
    for (const v of preorder) { const p = parent[v]; if (p !== -1 && (heavy[p] === -1 || size[v] > size[heavy[p]])) heavy[p] = v; }
    for (const start of roots) {
      const stack = [[start, start]];
      while (stack.length) {
        const [v, chain] = stack.pop();
        head[v] = chain; pos[v] = at.length; at.push(v);
        for (let k = adj[v].length - 1; k >= 0; --k) { const to = adj[v][k].to; if (parent[to] === v && to !== heavy[v]) stack.push([to, to]); }
        if (heavy[v] !== -1) stack.push([heavy[v], chain]);
      }
    }
    const segments = (u, v) => {
      const left = [], right = [];
      while (head[u] !== head[v]) {
        if (depth[head[u]] >= depth[head[v]]) { left.push([pos[head[u]], pos[u] + 1]); u = parent[head[u]]; }
        else { right.push([pos[head[v]], pos[v] + 1]); v = parent[head[v]]; }
      }
      const l = Math.min(pos[u], pos[v]) + 1, r = Math.max(pos[u], pos[v]) + 1;
      if (l < r) left.push([l, r]);
      return [...left, ...right.reverse()];
    };
    return {parent, parentEdge, depth, head, pos, at, heavy, segments};
  }
  function sensitivityCore(g, emit, view) {
    const n = g.n, m = g.edges.length, mst = kruskalOf(n, g.edges);
    Object.assign(view, {mst, phase: "kruskal", inTree: Array(m).fill(false), forced: Array(m).fill(null), forbidden: Array(m).fill(mst.cost), replacement: Array(m).fill(-1), removed: Array(m).fill(-1),
      different: null, strictly: null, hld: null, values: [], minimum: [], focus: -1, path: [], rows: []});
    mst.edges.forEach(id => { view.inTree[id] = true; view.forced[id] = mst.cost; view.forbidden[id] = null; });
    emit(`Kruskal：cost ${mst.cost}`, mst.componentCount > 1 ? `全域木が作れない（成分が ${mst.componentCount} 個）ので nullopt を返します。` : `基準の最小全域木 T を 1 つ決めます（辺 ${mst.edges.join(", ") || "なし"}）。木の辺の forced_cost は T の重み、木の外の辺の forbidden_cost も T の重みです。`);
    if (mst.componentCount > 1) return null;
    if (!n) return view;
    const treeEdges = mst.edges.map(id => g.edges[id]), hld = hldOf(n, treeEdges);
    view.hld = hld; view.phase = "hld";
    view.values = hld.at.map(v => (hld.parentEdge[v] >= 0 ? [g.edges[mst.edges[hld.parentEdge[v]]][2], mst.edges[hld.parentEdge[v]]] : null));
    view.minimum = Array(n).fill(null);
    emit("HLD で木を列に並べる", "根 0 から heavy な子（部分木の大きい子）を先に並べ、頂点 v の位置 pos[v] に「v から親への辺」の (重み, 辺番号) を置きます。木の経路は O(log n) 個の連続区間になります。");
    const exchange = (added, removedCost) => mst.cost + added - removedCost;
    const improve = (key, cost, added, removed) => { if (!view[key] || cost < view[key].cost) view[key] = {cost, added, removed}; };
    g.edges.forEach(([u, v, w], idx) => {
      if (view.inTree[idx] || u === v) return;
      let best = [null, null];
      const segs = hld.segments(u, v);
      for (const [l, r] of segs) {
        for (let i = l; i < r; ++i) best = pathOp(best, [view.values[i], null]);
        for (let i = l; i < r; ++i) if (!view.minimum[i] || w < view.minimum[i][0] || (w === view.minimum[i][0] && idx < view.minimum[i][1])) view.minimum[i] = [w, idx];
      }
      const top = best[0], cost = exchange(w, top[0]);
      view.forced[idx] = cost; view.removed[idx] = top[1];
      improve("different", cost, idx, top[1]);
      let strictNote;
      if (mst.cost < cost) { improve("strictly", cost, idx, top[1]); strictNote = "重みが増えるので、真に重い木の候補にもなります。"; }
      else if (best[1]) { improve("strictly", exchange(w, best[1][0]), idx, best[1][1]); strictNote = `同じ重みなので、真に重い木の候補には経路の 2 番目 #${best[1][1]}（${best[1][0]}）と取り替えた ${exchange(w, best[1][0])} を使います。`; }
      else strictNote = "経路の辺がすべて同じ重みなので、真に重い木の候補にはなりません。";
      view.phase = "edges"; view.focus = idx;
      view.path = segs.flatMap(([l, r]) => range(l, r).map(i => view.values[i][1]));
      view.segs = segs;
      emit(`木の外の辺 #${idx}（${u} − ${v}、${w}）`, `木の経路 ${u} − ${v} は位置の区間 ${segs.map(([l, r]) => `[${l}, ${r})`).join("、")}。経路の最大は #${top[1]}（${top[0]}）なので、#${idx} を必ず使う木の最小は ${mst.cost} + ${w} − ${top[0]} = ${cost}（forced_cost、removed_edge = ${top[1]}）。${strictNote}経路の各位置に (${w}, ${idx}) で chmin します。`);
    });
    view.phase = "forbidden"; view.focus = -1; view.path = [];
    for (let v = 0; v < n; ++v) if (hld.parentEdge[v] >= 0) {
      const id = mst.edges[hld.parentEdge[v]], alt = view.minimum[hld.pos[v]];
      if (alt) { view.forbidden[id] = exchange(alt[0], g.edges[id][2]); view.replacement[id] = alt[1]; }
    }
    emit("木の辺を禁止したとき", "木の辺 e を使えないときは、e を経路に含む木の外の辺のうち最も軽いもの（chmin した値）と取り替えます。forbidden_cost = T の重み + その辺の重み − e の重み。代わりがなければ nullopt（e は橋）。");
    return view;
  }
  function sensitivityPanels(g, view) {
    const panels = [graphPanel(view.phase === "kruskal" ? "基準の最小全域木 T（太線）" : "T（太線）と、いま見ている木の外の辺・その木の経路（青）", g, {
      mark: view.mst.edges, activeEdges: view.focus >= 0 ? [view.focus, ...view.path] : []})];
    if (view.hld) panels.push({title: "HLD の位置（pos の順。値は親への辺の (重み, 番号)、minimum は chmin した木の外の辺）", columns: ["pos", "頂点", "head", "値", "minimum"],
      rows: view.hld.at.map((v, i) => [i, v, view.hld.head[v], view.values[i] ? `${view.values[i][0]} (#${view.values[i][1]})` : "—", view.minimum[i] ? `${view.minimum[i][0]} (#${view.minimum[i][1]})` : "—"]),
      hot: view.segs && view.focus >= 0 ? view.segs.flatMap(([l, r]) => range(l, r)) : []});
    panels.push({title: "辺ごとの結果", columns: ["辺", "木", "forced_cost", "removed_edge", "forbidden_cost", "replacement_edge"],
      rows: g.edges.map(([u, v, w], id) => [`#${id} ${u}−${v} (${w})`, view.inTree[id] ? "○" : "", fmt(view.forced[id]), view.removed[id], view.forbidden[id] === null ? "nullopt" : view.forbidden[id], view.replacement[id]]),
      hot: view.focus >= 0 ? [view.focus] : []});
    return panels;
  }
  const exchangeText = x => (x ? `cost ${x.cost}（#${x.added} を入れて #${x.removed} を外す）` : "なし");
  function mstSensitivity(input) {
    const g = readGraph(input, {kind: "undirected", maxN: 7, maxM: 10}), view = {};
    const {steps, emit} = recorder(() => ({state: {different: exchangeText(view.different), strictly_larger: exchangeText(view.strictly)}, panels: sensitivityPanels(g, view)}));
    const r = sensitivityCore(g, emit, view);
    if (!r) return {steps, answers: {}, result: {result: "nullopt（連結でない）"}};
    return {steps, answers: {}, result: {cost: r.mst.cost, forced_cost: r.forced.map(fmt), forbidden_cost: r.forbidden.map(x => (x === null ? "nullopt" : x)), replacement_edge: r.replacement,
      removed_edge: r.removed, different: exchangeText(r.different), strictly_larger: exchangeText(r.strictly)}, raw: r}; // raw はテストが C++ と比べるためのもの
  }
  // second_best_mst.hpp：感度解析の different（strict なら strictly_larger）の交換を 1 回して木を作る
  function secondBestMst(input) {
    const g = readGraph(input, {kind: "undirected", maxN: 7, maxM: 10}), strict = input.strict === true || input.strict === "strict";
    if (![true, false, "strict", "any"].includes(input.strict)) fail("strict は「厳密に重い木」か「辺集合が違う木」を選んでください。");
    const view = {};
    let final = null;
    const {steps, emit} = recorder(() => (final ? {state: {cost: final.cost}, panels: [graphPanel("2 番目の全域木（太線）。点線は外した辺", g, {mark: final.edges, dashed: final.removed >= 0 ? [final.removed] : [], activeEdges: final.added >= 0 ? [final.added] : []})]}
      : {state: {different: exchangeText(view.different), strictly_larger: exchangeText(view.strictly)}, panels: sensitivityPanels(g, view)}));
    const r = sensitivityCore(g, emit, view);
    if (!r) return {steps, answers: {}, result: {result: "nullopt（連結でない）"}};
    const alt = strict ? r.strictly : r.different;
    if (!alt) { final = {cost: "—", edges: r.mst.edges, removed: -1, added: -1}; emit("別の木がない", strict ? "どの交換でも重みが増えない（または木の外の辺がない）ので nullopt を返します。" : "木の外の辺（自己ループ以外）がないので、別の全域木はありません（nullopt）。"); return {steps, answers: {}, result: {result: "nullopt"}}; }
    const edges = range(0, g.edges.length).filter(id => (r.inTree[id] && id !== alt.removed) || id === alt.added);
    final = {cost: alt.cost, edges, removed: alt.removed, added: alt.added};
    emit(`${strict ? "厳密に重い" : "辺集合が違う"} 2 番目の木：cost ${alt.cost}`, `${strict ? "strictly_larger" : "different"} の交換（#${alt.added} を入れて #${alt.removed} を外す）を T にします。辺は番号順に ${edges.join(", ")}。`);
    return {steps, answers: {}, result: {cost: alt.cost, edges, component_count: g.n ? 1 : 0}};
  }

  // boruvka.hpp：成分（DSU の groups の順）ごとに外へ出る最小の辺を oracle が返し、それをまとめて merge する。比べる順は (cost, from, to, id)
  const boruvkaLess = (a, b) => a.cost - b.cost || a.from - b.from || a.to - b.to || a.id - b.id;
  function boruvkaRounds(n, oracle, emit, view) {
    const dsu = dsuOf(n);
    Object.assign(view, {round: 0, groups: dsu.groups(), candidates: [], chosen: [], merged: [], cost: 0});
    emit("init");
    while (dsu.count > 1) {
      const groups = dsu.groups(), id = Array(n).fill(0);
      groups.forEach((group, i) => group.forEach(v => { id[v] = i; }));
      const candidates = oracle(groups, id), merged = [];
      let changed = false;
      for (const c of candidates) if (c && dsu.merge(c.from, c.to)) { view.chosen.push(c); view.cost += c.cost; merged.push(c); changed = true; }
      view.round += 1; view.groups = groups; view.candidates = candidates; view.merged = merged; view.after = dsu.groups();
      emit("round");
      if (!changed) break;
    }
    view.components = dsu.count;
    return view;
  }
  const boruvkaEdgeText = e => `${e.from}−${e.to}（${e.cost}${e.id >= 0 ? `、#${e.id}` : ""}）`;
  function boruvkaTable(view) {
    return {title: `ラウンド ${view.round} の成分と、外へ出る最小の辺（(cost, from, to, id) の辞書順）`, columns: ["成分", "頂点", "最小の辺", "merge"],
      rows: view.groups.map((group, i) => [i, group.join(", "), view.candidates[i] ? boruvkaEdgeText(view.candidates[i]) : "なし",
        view.candidates[i] ? (view.merged.includes(view.candidates[i]) ? "採る" : "もう同じ成分") : ""]), empty: "成分がありません。"};
  }
  function boruvka(input) {
    const g = readGraph(input, {kind: "undirected", maxN: 8, maxM: 12}), view = {};
    const {steps, emit} = recorder(() => ({
      state: {round: view.round, cost: view.cost, "成分の数": (view.after || view.groups).length},
      panels: [graphPanel("採った辺（太線）とこのラウンドの各成分の最小の辺（青）。頂点の下は成分の番号", g, {
          mark: view.chosen.map(e => e.id), activeEdges: view.candidates.filter(Boolean).map(e => e.id),
          sub: range(0, g.n).map(v => `C${view.groups.findIndex(group => group.includes(v))}`)}),
        ...(view.round ? [boruvkaTable(view)] : [])]}));
    boruvkaRounds(g.n, (groups, id) => {
      const candidates = Array(groups.length).fill(null);
      g.edges.forEach(([u, v, w], idx) => {
        if (id[u] === id[v]) return;
        const edge = {from: u, to: v, cost: w, id: idx};
        for (const i of [id[u], id[v]]) if (!candidates[i] || boruvkaLess(edge, candidates[i]) < 0) candidates[i] = edge;
      });
      return candidates;
    }, kind => {
      if (kind === "init") emit("各頂点が 1 つの成分", "Borůvka 法は、どの成分も「外へ出る最小の辺」を同時に選んで merge します。1 ラウンドで成分の数が半分以下になるので、O(log n) ラウンドで終わります。");
      else emit(`ラウンド ${view.round}：${view.merged.length} 本を採る`, `${view.groups.length} 個の成分それぞれで外へ出る最小の辺を選び、成分の番号順に merge します（両側の成分が同じ辺を選んだときは 2 回目が失敗）。${view.merged.length ? "" : "どの成分からも外へ出る辺がないので終わります（非連結）。"}`);
    }, view);
    return {steps, answers: {}, result: {cost: view.cost, components: view.components, edges: view.chosen.map(boruvkaEdgeText)}, raw: view.chosen};
  }
  // xor_minimum_spanning_tree：辺の重みが values[u] xor values[v] の完全グラフ。C++ は 2 進 trie で各頂点の最小の相手を探す
  function xorMinimumSpanningTree(input) {
    const values = input.values || [];
    if (!Array.isArray(values) || values.length > 8 || values.some(x => !Number.isInteger(x) || x < 0 || x > 255)) fail("values は 0〜8 個の、0〜255 の整数にしてください。");
    const n = values.length, bits = Math.max(1, ...values.map(x => x.toString(2).length)), bin = x => x.toString(2).padStart(bits, "0"), view = {};
    let shown = [];
    const {steps, emit} = recorder(() => {
      const g = {n, directed: false, edges: shown.map(e => [e.from, e.to, e.cost])};
      return {state: {round: view.round, cost: view.cost, "成分の数": (view.after || view.groups).length},
        panels: [graphPanel("採った辺（太線）とこのラウンドの各成分の最小の辺（青）。辺の数字は xor", g, {label: e => `${e[2]}`, labels: range(0, n).map(v => `${v}`),
            mark: shown.map((e, i) => (view.chosen.includes(e) ? i : -1)).filter(i => i >= 0), activeEdges: shown.map((e, i) => (view.candidates.includes(e) ? i : -1)).filter(i => i >= 0),
            sub: range(0, n).map(v => `${bin(values[v])}`)}),
          ...(view.round ? [boruvkaTable(view)] : [])]};
    });
    boruvkaRounds(n, (groups, id) => {
      const candidates = Array(groups.length).fill(null);
      for (let v = 0; v < n; ++v) {
        let u = -1;
        for (let w = 0; w < n; ++w) if (id[w] !== id[v] && (u < 0 || (values[w] ^ values[v]) < (values[u] ^ values[v]))) u = w;
        if (u < 0) continue;
        const e = {from: Math.min(u, v), to: Math.max(u, v), cost: values[u] ^ values[v], id: -1}, best = candidates[id[v]];
        if (!best || boruvkaLess(e, best) < 0) candidates[id[v]] = e;
      }
      return candidates;
    }, kind => {
      shown = [...view.chosen, ...view.candidates.filter(e => e && !view.chosen.includes(e))];
      if (kind === "init") emit("各頂点が 1 つの成分", `頂点 v の値は values[v]（下は 2 進数）。辺の重みは values[u] xor values[v] で、完全グラフの辺は作りません。各ラウンドで、成分ごとに外の頂点との xor の最小を探します。`);
      else emit(`ラウンド ${view.round}：${view.merged.length} 本を採る`, `C++ は全頂点の値を上の bit から 2 進 trie に入れ、各頂点 v から「v と同じ bit の子に別の成分の頂点があればそちら」を選んで下ります。こうして v の成分の外で xor が最小の相手を見つけ、成分ごとに最小のものを選んで merge します。`);
    }, view);
    shown = view.chosen; view.candidates = [];
    emit(`最小全域木 cost ${view.cost}`, `辺 ${view.chosen.map(boruvkaEdgeText).join("、") || "なし"}。`);
    return {steps, answers: {}, result: {cost: view.cost, components: view.components, edges: view.chosen.map(boruvkaEdgeText)}, raw: view.chosen};
  }

  // incremental_msf.hpp：辺を 1 本ずつ足す。両端がつながっていれば木の経路の最大の辺（同じ重みなら番号の大きい辺）より軽いときだけ取り替える
  function incrementalMsf(input) {
    const n = integer(input.n, 1, 8, "頂点数 n "), ops = input.ops || [];
    if (!Array.isArray(ops) || ops.length > 12) fail("操作は 12 個までにしてください。");
    const edges = [], answers = {};
    let cost = 0, components = n, focus = -1, path = [];
    const g = () => ({n, directed: false, edges: edges.map(e => [e.from, e.to, e.cost])});
    const {steps, emit} = recorder(() => ({
      state: {cost, components},
      panels: [graphPanel("森（太線：選ばれた辺、点線：選ばれていない辺、青：足した辺と木の経路）", g(), {mark: range(0, edges.length).filter(i => edges[i].selected),
          dashed: range(0, edges.length).filter(i => !edges[i].selected), activeEdges: focus >= 0 ? [focus, ...path] : []}),
        {title: "足した辺", columns: ["id", "辺", "cost", "selected"], rows: edges.map((e, i) => [i, `${e.from} − ${e.to}`, e.cost, e.selected ? "○" : ""]), hot: focus >= 0 ? [focus] : [], empty: "まだありません。"}]}));
    emit("辺のない森", `頂点 ${n} 個、成分 ${n} 個。C++ は選んだ辺を Link-Cut Tree に（辺を 1 つの頂点として）入れ、経路の最大を O(log n) で求めます。`, -1);
    const treePath = (s, t) => {
      const adj = range(0, n).map(() => []);
      edges.forEach((e, i) => { if (e.selected) { adj[e.from].push([e.to, i]); adj[e.to].push([e.from, i]); } });
      const prev = Array(n).fill(null), seen = Array(n).fill(false), queue = [s];
      seen[s] = true;
      while (queue.length) { const v = queue.shift(); for (const [to, i] of adj[v]) if (!seen[to]) { seen[to] = true; prev[to] = [v, i]; queue.push(to); } }
      if (!seen[t]) return null;
      const out = [];
      for (let v = t; v !== s; v = prev[v][0]) out.push(prev[v][1]);
      return out;
    };
    ops.forEach((op, k) => {
      if (!Array.isArray(op) || op[0] !== "add_edge" || op.length !== 4) fail(`${k + 1} 番目の操作は add_edge u v cost にしてください。`);
      const u = integer(op[1], 0, n - 1, `${k + 1} 番目の操作の u `), v = integer(op[2], 0, n - 1, `${k + 1} 番目の操作の v `), w = integer(op[3], -99, 99, `${k + 1} 番目の操作の cost `);
      const id = edges.length;
      edges.push({from: u, to: v, cost: w, selected: false});
      focus = id; path = [];
      let note, removed = -1, selected = false;
      if (u === v) note = "自己ループは森に入りません。";
      else {
        const p = treePath(u, v);
        if (p) {
          path = p;
          const largest = p.reduce((a, i) => (a < 0 || edges[i].cost > edges[a].cost || (edges[i].cost === edges[a].cost && i > a) ? i : a), -1);
          if (w >= edges[largest].cost) note = `${u} と ${v} はすでにつながっています。木の経路の最大は #${largest}（${edges[largest].cost}）で、${w} はそれ以上なので入れません（同じ重みなら前からある辺を残す）。`;
          else {
            removed = largest; edges[largest].selected = false; cost -= edges[largest].cost;
            edges[id].selected = true; cost += w; selected = true;
            note = `${u} と ${v} はすでにつながっています。木の経路の最大 #${largest}（${edges[largest].cost}）より軽いので、#${largest} を外して #${id} を入れます。`;
          }
        } else { edges[id].selected = true; cost += w; --components; selected = true; note = `${u} と ${v} は別の成分なので、そのまま入れます。成分は ${components} 個。`; }
      }
      answers[k] = selected ? (removed >= 0 ? `selected（removed = ${removed}）` : "selected") : "not selected";
      emit(`add_edge(${u}, ${v}, ${w}) → id ${id}`, `${note}cost() = ${cost}。`, k);
    });
    focus = -1; path = [];
    return {steps, answers, result: {cost, components, selected_edges: range(0, edges.length).filter(i => edges[i].selected)}};
  }

  // minimum_diameter_spanning_tree.hpp：絶対中心（頂点か辺の途中の点）を求め、そこからの最短路木を返す。距離は 2 倍して整数で扱う
  function minimumDiameterSpanningTree(input) {
    const g = readGraph(input, {kind: "undirected", maxN: 6, maxM: 9, wmin: 0, weightNote: "（非負の整数だけ）"}), n = g.n, adj = adjacency(g);
    const half = x => (x % 2 ? `${(x - (x > 0 ? 1 : -1)) / 2}.5` : `${x / 2}`);
    const d = range(0, n).map(i => range(0, n).map(j => (i === j ? 0 : null)));
    let phase = "floyd", eccRows = [], edgeRows = [], best = null, distance = Array(n).fill(null), parentEdge = Array(n).fill(-1), tree = [], focusEdge = -1;
    const {steps, emit} = recorder(() => {
      const panels = [graphPanel(tree.length || phase === "done" ? "最小直径全域木（太線）。頂点の下は中心からの距離" : "グラフ（辺の数字は重み）", g, {mark: tree,
        sub: phase === "tree" || phase === "done" ? distance.map(x => (x === null ? "∞" : half(x))) : undefined,
        active: best && best.vertex >= 0 ? [best.vertex] : [], activeEdges: focusEdge >= 0 ? [focusEdge] : best && best.edge >= 0 ? [best.edge] : []})];
      panels.push({title: "全点対の最短距離 d（Warshall–Floyd）", grid: d.map(row => row.map(fmt)), rowLabels: range(0, n).map(String), colLabels: range(0, n).map(String)});
      if (eccRows.length) panels.push({title: "頂点を中心にしたときの最遠の距離（離心率）", columns: ["頂点", "離心率"], rows: eccRows, hot: best && best.vertex >= 0 ? [best.vertex] : []});
      if (edgeRows.length) panels.push({title: "辺の途中を中心にしたときの最良の位置（u からの距離）と離心率", columns: ["辺", "位置", "離心率", "判定"], rows: edgeRows, hot: focusEdge >= 0 ? [edgeRows.length - 1] : []});
      return {state: {"radius（2 倍）": best ? best.radius : "—", center: best ? (best.vertex >= 0 ? `頂点 ${best.vertex}` : `辺 #${best.edge} の途中`) : "—"}, panels};
    });
    if (!n) { phase = "done"; emit("頂点なし", "空のグラフは直径 0 です。"); return {steps, answers: {}, result: {diameter: 0, edge_ids: []}}; }
    g.edges.forEach(([u, v, w]) => { if (d[u][v] === null || w < d[u][v]) d[u][v] = d[v][u] = w; });
    for (let k = 0; k < n; ++k) for (let i = 0; i < n; ++i) if (d[i][k] !== null) for (let j = 0; j < n; ++j) if (d[k][j] !== null) { const x = d[i][k] + d[k][j]; if (d[i][j] === null || x < d[i][j]) d[i][j] = x; }
    const disconnected = d[0].some(x => x === null);
    emit("全点対の最短距離", disconnected ? "頂点 0 から届かない頂点があるので、全域木はありません（nullopt）。" : "直径が最小の全域木は、グラフの絶対中心（頂点か辺の途中の点で、最も遠い頂点までの距離が最小の点）からの最短路木です。まず全点対の距離を求めます。");
    if (disconnected) return {steps, answers: {}, result: {result: "nullopt（連結でない）"}};
    phase = "center";
    best = {vertex: 0, edge: -1, offset: 0, radius: Math.max(...d[0].map(x => 2 * x))};
    eccRows.push([0, half(best.radius)]);
    for (let v = 1; v < n; ++v) { const ecc = Math.max(...d[v].map(x => 2 * x)); eccRows.push([v, half(ecc)]); if (ecc < best.radius) best = {vertex: v, edge: -1, offset: 0, radius: ecc}; }
    emit(`頂点の中心：${best.vertex}（離心率 ${half(best.radius)}）`, "各頂点から最も遠い頂点までの距離を比べ、最小のものを候補にします（同じなら番号の小さい頂点）。ここから辺の途中の点も調べます。");
    g.edges.forEach(([u, v, length], id) => {
      if (u === v) return;
      const order = range(0, n).map(z => [d[v][z] + length - d[u][z], z]).sort((a, b) => a[0] - b[0] || a[1] - b[1]);
      const pref = Array(n + 1).fill(-1), suff = Array(n + 1).fill(-1);
      for (let i = 0; i < n; ++i) pref[i + 1] = Math.max(pref[i], d[v][order[i][1]]);
      for (let i = n - 1; i >= 0; --i) suff[i] = Math.max(suff[i + 1], d[u][order[i][1]]);
      let local = null;
      for (let i = 0; i <= n; ++i) {
        const lo = i ? Math.max(0, order[i - 1][0]) : 0, hi = i < n ? Math.min(2 * length, order[i][0]) : 2 * length;
        if (lo > hi) continue;
        const x = i === 0 ? lo : i === n ? hi : Math.max(lo, Math.min(hi, length + pref[i] - suff[i]));
        let ecc = 0;
        if (i) ecc = Math.max(ecc, 2 * length - x + 2 * pref[i]);
        if (i < n) ecc = Math.max(ecc, x + 2 * suff[i]);
        if (!local || ecc < local.ecc) local = {x, ecc};
        if (ecc < best.radius) best = {vertex: -1, edge: id, offset: x, radius: ecc};
      }
      focusEdge = id;
      const improved = best.edge === id;
      edgeRows.push([`#${id}（${u}−${v}、${length}）`, local ? `${u} から ${half(local.x)}` : "—", local ? half(local.ecc) : "—", improved ? "最良を更新" : ""]);
      emit(`辺 #${id}（${u} − ${v}）の途中`, `辺の上の点（u から x の位置）から頂点 z への距離は min(x + d[u][z], ${length} − x + d[v][z])。z を「v 側を通る方が近くなる x の境目」の順に並べ、前後の最大を前計算して、x を動かしたときの最遠の距離が最小の位置を求めます。${local ? `最良は u から ${half(local.x)} で離心率 ${half(local.ecc)}。` : ""}${improved ? "これまでより小さいので中心を更新します。" : "これまでより小さくないので据え置きます（真に小さいときだけ更新）。"}`);
    });
    focusEdge = -1; phase = "tree";
    const heap = minQueue();
    const seed = (v, x) => { distance[v] = x; heap.push([x, v]); };
    if (best.vertex >= 0) seed(best.vertex, 0);
    else { const [u, v, w] = g.edges[best.edge]; seed(u, best.offset); seed(v, 2 * w - best.offset); }
    while (heap.size) {
      const [x, v] = heap.pop();
      if (x !== distance[v]) continue;
      for (const e of adj[v]) { const nd = x + 2 * e.w; if (distance[e.to] === null || nd < distance[e.to]) { distance[e.to] = nd; parentEdge[e.to] = e.id; heap.push([nd, e.to]); } }
    }
    let roots = 0;
    tree = [];
    for (const id of parentEdge) { if (id >= 0) tree.push(id); else ++roots; }
    if (roots === 2) tree.push(best.edge);
    // 返す木の直径（最遠点を 2 回求める）
    const tadj = range(0, n).map(() => []);
    for (const id of tree) { const [u, v, w] = g.edges[id]; tadj[u].push([v, w]); tadj[v].push([u, w]); }
    const farthest = s => {
      const stack = [[s, -1]], dist = Array(n).fill(0);
      let far = s;
      while (stack.length) { const [v, p] = stack.pop(); if (dist[v] > dist[far]) far = v; for (const [u, w] of tadj[v]) if (u !== p) { dist[u] = dist[v] + w; stack.push([u, v]); } }
      return [far, dist[far]];
    };
    const diameter = farthest(farthest(0)[0])[1];
    phase = "done";
    emit(`中心から最短路木：直径 ${diameter}`, `${best.vertex >= 0 ? `頂点 ${best.vertex}` : `辺 #${best.edge} の ${g.edges[best.edge][0]} から ${half(best.offset)} の点`}から Dijkstra（距離は 2 倍の整数）で最短路木を作ります。${best.vertex < 0 ? "中心が辺の途中なら、その辺の両端が根になるので辺 #" + best.edge + " も木に入れます。" : ""}直径 = 2 × 半径 = ${diameter}。`);
    return {steps, answers: {}, result: {diameter, radius_twice: best.radius, offset_twice: best.offset, center_vertex: best.vertex, center_edge: best.edge, edge_ids: tree}};
  }

  // segment_tree_graph.hpp：元の頂点 [0, n) と、線分木の各節点に「区間へ入る」頂点（親 → 子に 0 の辺）と「区間から出る」頂点（子 → 親に 0 の辺）を作る。
  // 区間を相手にする辺は SegmentTreeCover の cover(l, r)（左の節点を昇順、右の節点を降順）の節点へ張る
  function segmentTreeGraph(input) {
    const n = integer(input.n, 1, 8, "頂点数 n "), ops = input.ops || [];
    if (!Array.isArray(ops) || ops.length > 6) fail("操作は 6 個までにしてください。");
    let base = 1;
    while (base < n) base *= 2;
    const interval = k => { let width = base, level = 1; while (2 * level <= k) { level *= 2; width /= 2; } const l = (k - level) * width; return [Math.min(l, n), Math.min(l + width, n)]; };
    const cover = (l, r) => { const left = [], right = []; for (let a = base + l, b = base + r; a < b; a >>= 1, b >>= 1) { if (a & 1) left.push(a++); if (b & 1) right.push(--b); } return [...left, ...right.reverse()]; };
    const vertices = [], arcs = [], down = Array(2 * base).fill(-1), up = Array(2 * base).fill(-1), nodes = [];
    const vertex = (kind, b, e, q = -1) => { vertices.push({kind, begin: b, end: e, query: q}); return vertices.length - 1; };
    const arc = (u, v, c, q) => arcs.push({from: u, to: v, cost: c, query: q});
    for (let v = 0; v < n; ++v) { vertex("元", v, v + 1); down[base + v] = up[base + v] = v; }
    for (let k = base - 1; k >= 1; --k) {
      const [l, r] = interval(k);
      if (l === r) continue;
      down[k] = vertex("区間へ入る", l, r); up[k] = vertex("区間から出る", l, r); nodes.push(k);
      for (const c of [2 * k, 2 * k + 1]) if (down[c] >= 0) { arc(down[k], down[c], 0, -1); arc(up[c], up[k], 0, -1); }
    }
    const shownNodes = nodes.slice().sort((x, y) => x - y);
    const nodeName = k => (k >= base ? `${k}（葉 = 頂点 ${k - base}）` : `${k}（[${interval(k).join(", ")})）`), names = list => list.map(nodeName).join("、") || "なし";
    let hotNodes = [], hotArcs = [], queries = 0, dist = null;
    const answers = {};
    const kindText = {元: "元の頂点", 区間へ入る: "区間へ入る", 区間から出る: "区間から出る", 中継: "中継"};
    const {steps, emit} = recorder(() => ({
      state: {vertex_count: vertices.length, "辺の数": arcs.length, query_count: queries},
      panels: [{title: "線分木の内部の節点の区間（上から節点 1, 2, … の順。青：いまの区間を覆う節点 cover(l, r)）", bars: shownNodes.map(k => interval(k)), plain: true,
          hot: hotNodes.map(k => shownNodes.indexOf(k)).filter(i => i >= 0), empty: "内部の節点はありません（n = 1）。"},
        {title: "頂点（0〜n − 1 は元の頂点）", columns: ["id", "種類", "区間", dist ? "dist" : "節点"], rows: vertices.map((v, i) => [i, kindText[v.kind], v.kind === "中継" ? `query ${v.query}` : `[${v.begin}, ${v.end})`,
          dist ? fmt(dist[i]) : v.kind === "元" ? `葉 ${base + v.begin}` : v.kind === "中継" ? "—" : `${nodes[Math.floor((i - n) / 2)]}`]), hot: dist ? range(0, n) : []},
        {title: "辺（query は add_* が返した番号。−1 は線分木の中の 0 の辺）", columns: ["#", "from → to", "cost", "query"], rows: arcs.map((a, i) => [i, `${a.from} → ${a.to}`, a.cost, a.query]), hot: hotArcs}]}));
    emit("線分木の頂点を作る", `元の頂点 ${n} 個のほか、線分木の内部の節点ごとに「区間へ入る」頂点（親から子へ重み 0 の辺）と「区間から出る」頂点（子から親へ重み 0 の辺）を作ります。葉は元の頂点そのものです。`, -1);
    const range2 = (l, r, name) => { integer(l, 0, n, `${name}の l `); integer(r, l, n, `${name}の r `); };
    ops.forEach((op, k) => {
      if (!Array.isArray(op)) fail(`${k + 1} 番目の操作が読めません。`);
      const [name, ...a] = op, before = arcs.length, label = `${k + 1} 番目の操作（${name}）`, arity = {add_edge: 3, add_point_to_range: 4, add_range_to_point: 4, add_range_to_range: 5}[name];
      if (!arity) fail(`${k + 1} 番目の操作「${name}」は使えません。使える操作：add_edge、add_point_to_range、add_range_to_point、add_range_to_range`);
      if (a.length !== arity) fail(`${label}の引数は ${arity} 個にしてください。`);
      const cost = integer(a[a.length - 1], 0, 99, `${label}の cost `);
      let text;
      if (name === "add_edge") {
        integer(a[0], 0, n - 1, `${label}の u `); integer(a[1], 0, n - 1, `${label}の v `);
        hotNodes = []; arc(a[0], a[1], cost, queries); text = `元の頂点どうしの辺 ${a[0]} → ${a[1]} をそのまま張ります。`;
      } else if (name === "add_point_to_range") {
        integer(a[0], 0, n - 1, `${label}の u `); range2(a[1], a[2], label);
        hotNodes = cover(a[1], a[2]); for (const c of hotNodes) arc(a[0], down[c], cost, queries);
        text = !hotNodes.length ? "区間が空なので辺は張りません（番号だけ進みます）。" : `[${a[1]}, ${a[2]}) を覆う節点 ${names(hotNodes)}の「区間へ入る」頂点へ ${a[0]} から辺を張ります。そこから 0 の辺で葉まで下りられます。`;
      } else if (name === "add_range_to_point") {
        range2(a[0], a[1], label); integer(a[2], 0, n - 1, `${label}の v `);
        hotNodes = cover(a[0], a[1]); for (const c of hotNodes) arc(up[c], a[2], cost, queries);
        text = !hotNodes.length ? "区間が空なので辺は張りません（番号だけ進みます）。" : `[${a[0]}, ${a[1]}) を覆う節点 ${names(hotNodes)}の「区間から出る」頂点から ${a[2]} へ辺を張ります。葉から 0 の辺で上ってこられます。`;
      } else if (name === "add_range_to_range") {
        range2(a[0], a[1], label); range2(a[2], a[3], label);
        if (a[0] === a[1] || a[2] === a[3]) { hotNodes = []; text = "どちらかの区間が空なので何もしません（番号だけ進みます）。"; }
        else {
          const c = vertex("中継", -1, -1, queries), from = cover(a[0], a[1]), to = cover(a[2], a[3]);
          hotNodes = [...from, ...to];
          for (const x of from) arc(up[x], c, 0, -1);
          for (const x of to) arc(c, down[x], cost, queries);
          text = `中継の頂点 ${c} を作り、[${a[0]}, ${a[1]}) を覆う節点 ${names(from)}の「出る」頂点から 0 の辺で集め、[${a[2]}, ${a[3]}) を覆う節点 ${names(to)}の「入る」頂点へ重み ${cost} の辺を張ります。`;
        }
      }
      answers[k] = queries; hotArcs = range(before, arcs.length);
      emit(`${name} → query ${queries}`, text, k);
      ++queries;
    });
    const source = vertexOf(input, "source", n, "始点 source ");
    const gg = {n: vertices.length, directed: true, edges: arcs.map(a => [a.from, a.to, a.cost])};
    dist = dijkstra(vertices.length, adjacency(gg), source).dist;
    hotNodes = []; hotArcs = [];
    emit(`graph() で Dijkstra（始点 ${source}）`, `作ったグラフ（頂点 ${vertices.length} 個、辺 ${arcs.length} 本）で始点 ${source} から Dijkstra します。元の頂点への距離：${range(0, n).map(v => `${v}: ${fmt(dist[v])}`).join("、")}。辺は区間の長さによらず O(log n) 本ずつです。`, ops.length ? ops.length - 1 : -1);
    return {steps, answers, result: {vertex_count: vertices.length, edge_count: arcs.length, dist: dist.slice(0, n).map(fmt)}, raw: {arcs, vertices}};
  }

  const MODELS = {radix_heap_dijkstra: radixHeapDijkstra, dial_shortest_path: dialShortestPath, few_weight_shortest_path: fewWeightShortestPath,
    dag_shortest_path: dagShortestPath, johnson, complement_bfs: complementBfs, functional_graph: functionalGraph, k_shortest_paths: kShortestPaths,
    k_shortest_walks: kShortestWalks, negative_cycle: negativeCycle, difference_constraints: differenceConstraints, minimum_mean_cycle: minimumMeanCycle,
    shortest_directed_cycle: shortestDirectedCycle, shortest_undirected_cycle: shortestUndirectedCycle, shortest_nonzero_path: shortestNonzeroPath, csr_graph: csrGraph,
    directed_mst: directedMst, manhattan_mst: manhattanMst, mst_sensitivity: mstSensitivity, second_best_mst: secondBestMst, boruvka, xor_minimum_spanning_tree: xorMinimumSpanningTree,
    incremental_msf: incrementalMsf, minimum_diameter_spanning_tree: minimumDiameterSpanningTree, segment_tree_graph: segmentTreeGraph};
  function run(id, input) {
    if (!MODELS[id]) fail(`未知の図解 ${id}`);
    return MODELS[id](clone(input));
  }
  const api = {ids: Object.keys(MODELS), run, radixHeap, dijkstra, restore, readGraph, adjacency, findCycle, persistentLeftistHeap};
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.GraphBasicVariants = api;
})(typeof globalThis === "object" ? globalThis : this);
