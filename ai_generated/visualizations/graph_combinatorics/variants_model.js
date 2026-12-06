// グラフの組合せ構造・数え上げ（graph_combinatorics）のうち、旧ページから移した図解の教材用モデル。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ graph_combinatorics/*.hpp の C++ と同じ手順・返り値で動かす
// （隣接リストの順、キュー・優先度付きキューの取り出し順、std::map の番号の振り方、同じ値のときの選び方まで C++ に合わせる）。
// Dinic と Hopcroft–Karp は ../graph_flow/variants_model.js（GraphFlowVariants）の移植をそのまま使う。
//
//   GraphCombinatoricsVariants.run(id, input) → {steps, answers, result, raw}
//   step = {title, detail, op（すべて 0）, state（C++ のメンバー名 → 値。変化の欄に出す）, panels（図の部品）}
//   panel = {title, place?: "figure" | "details", hot?, fresh?} と、次のどれか 1 つ
//     graph: {n, directed, edges: [[u, v, 文字, class]], labels?, sub?, top?, classes?, active?, activeEdges?, columns?}
//     tree: {n, edges: [[親, 子]], labels?, sub?, classes?}（active は panel.active）  table: {columns, rows}  strip: {strip: [...]}
// 入力は app.js の欄と同じ形。誤った入力は例外にする。
(function (root) {
  "use strict";
  const Flow = typeof module === "object" && module.exports ? require("../graph_flow/variants_model.js") : root.GraphFlowVariants;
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
  const bitsOf = (mask, n) => range(0, n).filter(v => (mask >> v) & 1);
  const popcount = x => { let c = 0; for (; x; x &= x - 1) c++; return c; };
  const lowest = x => 31 - Math.clz32(x & -x);
  const MOD = 998244353n;

  // ---- 入力 -----------------------------------------------------------------------------
  function rowsOf(input, key, maxM, width, what) {
    const rows = input[key] || [];
    if (!Array.isArray(rows) || rows.length > maxM) fail(`${what}は 0〜${maxM} 本にしてください。`);
    return rows.map((row, i) => {
      if (!Array.isArray(row) || row.length !== width.length || row.some(x => !Number.isInteger(x))) fail(`${what}の ${i + 1} 行目は「${width.join(" ")}」の ${width.length} 個の整数にしてください。`);
      return row.slice();
    });
  }
  // グラフ：n と辺 [u, v(, 重み)]。weight = {name, lo, hi, why}。simple = C++ が自己ループ・多重辺をどう扱うかの説明（null なら置ける）
  function readGraph(input, {key = "edges", nKey = "n", directed = false, minN = 0, maxN = 7, maxM = 12, weight = null, simple = null, what = "辺"} = {}) {
    const n = integer(input[nKey], minN, maxN, nKey === "n" ? "頂点数 n " : `${nKey} `);
    const edges = rowsOf(input, key, maxM, weight ? ["u", "v", weight.name] : ["u", "v"], what);
    if (edges.length && !n) fail("頂点がないので辺は置けません。");
    const seen = new Set();
    edges.forEach((e, i) => {
      if (e[0] < 0 || e[0] >= n || e[1] < 0 || e[1] >= n) fail(`${what}の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      if (weight) {
        if (e[2] < weight.lo && weight.why) fail(`${what}の ${i + 1} 行目：${weight.why}`);
        integer(e[2], weight.lo, weight.hi, `${what}の ${i + 1} 行目の${weight.name} `);
      }
      if (simple) {
        const k = directed ? `${e[0]},${e[1]}` : `${Math.min(e[0], e[1])},${Math.max(e[0], e[1])}`;
        if (e[0] === e[1]) fail(`${what}の ${i + 1} 行目は自己ループです。${simple}`);
        if (seen.has(k)) fail(`${what}の ${i + 1} 行目は前の辺と同じ 2 頂点を結びます。${simple}`);
        seen.add(k);
      }
    });
    return {n, directed, edges};
  }
  // cp::Graph の隣接リスト：辺番号の順。無向なら両端に同じ番号で積む（自己ループは 2 回）
  function adjacency({n, directed, edges}) {
    const adj = range(0, n).map(() => []);
    edges.forEach(([u, v, w = 1], id) => { adj[u].push({to: v, id, cost: w}); if (!directed) adj[v].push({to: u, id, cost: w}); });
    return adj;
  }
  function choice(input, key, options, name) {
    const x = input[key] === undefined ? options[0] : input[key];
    if (!options.includes(x)) fail(`${name}は ${options.join(" / ")} のどれかにしてください。`);
    return x;
  }
  function numbers(input, key, maxLen, lo, hi, name) {
    const xs = input[key] === undefined ? [] : input[key];
    if (!Array.isArray(xs) || xs.length > maxLen) fail(`${name}は 0〜${maxLen} 個の整数にしてください。`);
    return xs.map((x, i) => integer(x, lo, hi, `${name}の ${i + 1} 番目 `));
  }
  // DAG かどうか（graph_connectivity/dag_reachability.hpp の reachability_topological_order。入次数 0 の頂点を FIFO で取り出す）
  function topologicalOrder(g) {
    const degree = Array(g.n).fill(0), adj = adjacency(g), order = [];
    for (const [, v] of g.edges) ++degree[v];
    const queue = range(0, g.n).filter(v => !degree[v]);
    for (let h = 0; h < queue.length; h++) { const v = queue[h]; order.push(v); for (const e of adj[v]) if (--degree[e.to] === 0) queue.push(e.to); }
    if (order.length !== g.n) fail("閉路があるので DAG ではありません（C++ は invalid_argument を投げます）。");
    return order;
  }

  // ---- 図の部品 -------------------------------------------------------------------------
  function graphPanel(title, g, {label = (e, id) => `#${id}`, mark = [], dashed = [], hidden = [], sub, top, classes, labels, active = [], activeEdges = [], extra = [], columns, place} = {}) {
    const m = new Set(mark), d = new Set(dashed), x = new Set(hidden);
    return {title, place, graph: {n: g.n, directed: g.directed, labels, columns,
      edges: [...g.edges.map((e, id) => [e[0], e[1], label(e, id), x.has(id) ? "hidden" : [m.has(id) ? "mark" : "", d.has(id) ? "dashed" : ""].filter(Boolean).join(" ")]), ...extra],
      sub, top, classes, active: active.filter(v => v >= 0), activeEdges: activeEdges.filter(e => e >= 0)}};
  }
  const weightLabel = (e, id) => `#${id}:${e[2]}`;
  const bipartiteLabels = (left, right) => [...range(0, left).map(u => `L${u}`), ...range(0, right).map(v => `R${v}`)];
  const bipartiteColumns = (left, right) => [range(0, left), range(left, left + right)];
  function recorder(snapshot) {
    const steps = [];
    return {steps, emit(title, detail, extra = {}) {
      const {state, panels} = snapshot(extra);
      steps.push({title, detail, op: 0, state: clone(state), panels: clone(panels)});
    }};
  }
  // 優先度付きキュー：less(a, b) が真のものほど先に出る。C++ の std::priority_queue は (値, 頂点) の組を辞書順で比べるので、
  // 同じ組は区別できず、取り出す順は組の大小だけで決まる
  class Heap {
    constructor(less) { this.a = []; this.less = less; }
    get size() { return this.a.length; }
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
  const pairLess = (x, y) => x[0] < y[0] || (x[0] === y[0] && x[1] < y[1]);
  const pairGreater = (x, y) => pairLess(y, x);
  // 素数 mod の行列式（graph_combinatorics/determinant_mod.hpp）。onStep(kind, info) で消去の途中を見せる
  function determinantMod(matrix, onStep = () => {}) {
    const n = matrix.length, a = matrix.map(row => row.map(x => ((BigInt(x) % MOD) + MOD) % MOD));
    const power = (b, e) => { let r = 1n; for (b %= MOD; e > 0n; e >>= 1n, b = b * b % MOD) if (e & 1n) r = r * b % MOD; return r; };
    let result = 1n;
    for (let col = 0; col < n; col++) {
      let pivot = col;
      while (pivot < n && a[pivot][col] === 0n) ++pivot;
      if (pivot === n) { onStep("singular", {col, a}); return 0n; }
      if (pivot !== col) { [a[pivot], a[col]] = [a[col], a[pivot]]; result = (MOD - result) % MOD; onStep("swap", {col, pivot, a, result}); }
      result = result * a[col][col] % MOD;
      const inverse = power(a[col][col], MOD - 2n);
      for (let row = col + 1; row < n; row++) {
        const factor = a[row][col] * inverse % MOD;
        for (let j = col; j < n; j++) a[row][j] = ((a[row][j] - factor * a[col][j]) % MOD + MOD) % MOD;
      }
      onStep("pivot", {col, a, result});
    }
    return result;
  }
  const matrixRows = (a, names) => a.map((row, i) => [names[i], ...row.map(String)]);

  // ---- 彩色多項式（chromatic_polynomial.hpp）-------------------------------------------------
  function chromaticPolynomial(input) {
    const g = readGraph(input, {maxN: 6, maxM: 12});
    const {n, edges} = g, states = 1 << n, full = states - 1;
    const dp = range(0, states).map(() => Array(n + 1).fill(0)), independent = Array(states).fill(true);
    dp[0][0] = 1;
    let mask = -1, blocks = [], result = null, falling = null, conversion = [];
    const row = s => dp[s].map(String);
    const {steps, emit} = recorder(() => ({
      state: {S: mask >= 0 ? set(bitsOf(mask, n)) : "—", "dp[S]": mask >= 0 ? vec(dp[mask]) : "—", ...(result ? {result: vec(result)} : {})},
      panels: [graphPanel(mask >= 0 && !result ? `S = ${set(bitsOf(mask, n))}（太枠）を独立集合に分ける` : "無向グラフ", g, {label: () => "", active: mask >= 0 && !result ? bitsOf(mask, n) : [],
        classes: range(0, n).map(v => (mask >= 0 && !result && (mask >> v) & 1 ? "root" : ""))}),
        ...(result ? [{title: "下降階乗 (x)_k = x(x − 1)…(x − k + 1) で足し合わせる（係数は x⁰, x¹, … の順）", columns: ["k", "dp[V][k]", "(x)_k の係数", "ここまでの和"], rows: conversion, hot: [conversion.length - 1]}]
          : mask > 0 ? [{title: `一色の組 B（S の最小の頂点 ${lowest(mask)} を含む独立集合）と残り`, columns: ["B", "残り S∖B", "dp[S∖B][0..n]"], rows: blocks, empty: "ありません。"},
            {title: "dp[S][k]（S を空でない k 個の独立集合に分ける数。k = 0, 1, …）", strip: row(mask)}] : [])],
    }));
    emit("無向グラフ", `頂点 ${n} 個、辺 ${edges.length} 本です。P(x) は x 色以下で隣どうしを違う色に塗る塗り方の数で、x の多項式です。`);
    const loop = edges.findIndex(([u, v]) => u === v);
    if (loop >= 0) {
      result = Array(n + 1).fill(0); conversion = [];
      emit(`自己ループ #${loop}：P(x) = 0`, "自己ループの両端（同じ頂点）を違う色にはできないので、どの x でも塗り方は 0 通りです。C++ はここで 0 だけの列を返します。");
      return {steps, answers: {}, result: {coefficients: vec(result), polynomial: "0"}, raw: result};
    }
    const adj = Array(n).fill(0);
    for (const [u, v] of edges) { adj[u] |= 1 << v; adj[v] |= 1 << u; }
    for (let s = 1; s < states; s++) { const v = lowest(s), rest = s & (s - 1); independent[s] = independent[rest] && !(adj[v] & rest); }
    for (let s = 1; s < states; s++) {
      const first = s & -s, rest = s ^ first;
      mask = s; blocks = [];
      for (let sub = rest; ; sub = (sub - 1) & rest) {
        const block = sub | first;
        if (independent[block]) {
          const limit = popcount(s ^ block) + 1;
          for (let k = 1; k <= limit; k++) dp[s][k] += dp[s ^ block][k - 1];
          blocks.push([set(bitsOf(block, n)), set(bitsOf(s ^ block, n)), vec(dp[s ^ block])]);
        }
        if (sub === 0) break;
      }
      emit(`S = ${set(bitsOf(s, n))}`, `S の最小の頂点 ${lowest(s)} と同じ色になる組 B を、${lowest(s)} を含む独立集合から ${blocks.length} 通り選びます。dp[S][k] += dp[S∖B][k − 1] で、dp[S] = ${vec(dp[s])}。`);
    }
    result = Array(n + 1).fill(0); falling = [1];
    const poly = c => (c.some(x => x) ? c.map((x, i) => [x, i]).filter(([x]) => x).reverse().map(([x, i], j) => `${x < 0 ? (j ? " − " : "−") : j ? " + " : ""}${Math.abs(x) === 1 && i ? "" : Math.abs(x)}${i ? (i === 1 ? "x" : `x^${i}`) : ""}`).join("") : "0");
    for (let k = 0; k <= n; k++) {
      for (let j = 0; j <= k; j++) result[j] += dp[full][k] * falling[j];
      conversion.push([String(k), String(dp[full][k]), vec(falling), vec(result)]);
      mask = full;
      emit(`k = ${k}：dp[V][${k}] × (x)_${k}`, `ちょうど k 色で（色の名前を区別せずに）塗り分ける数 dp[V][k] = ${dp[full][k]} に、k 色へ名前を付ける数 (x)_k を掛けて足します。いまの和は ${poly(result)}。`);
      if (k === n) break;
      const next = Array(k + 2).fill(0);
      for (let j = 0; j <= k; j++) { next[j] -= falling[j] * k; next[j + 1] += falling[j]; }
      falling = next;
    }
    return {steps, answers: {}, result: {coefficients: vec(result), polynomial: poly(result)}, raw: result};
  }

  // ---- C4 の個数（count_four_cycles.hpp）---------------------------------------------------
  function countFourCycles(input) {
    const g = readGraph(input, {maxN: 7, maxM: 12});
    const {n, edges} = g, adj = range(0, n).map(() => []);
    for (const [u, v] of edges) {
      if (u === v) fail("自己ループがあります。C4 は単純グラフで数えます（C++ は invalid_argument を投げます）。");
      adj[u].push(v); adj[v].push(u);
    }
    for (const row of adj) { row.sort((a, b) => a - b); if (row.some((x, i) => i && row[i - 1] === x)) fail("同じ 2 頂点を結ぶ辺が 2 本以上あります。C4 は単純グラフで数えます（C++ は invalid_argument を投げます）。"); }
    const below = (u, v) => adj[u].length < adj[v].length || (adj[u].length === adj[v].length && u < v);
    const edgeOf = (a, b) => edges.findIndex(([x, y]) => (x === a && y === b) || (x === b && y === a));
    const rank = range(0, n).sort((a, b) => (below(a, b) ? -1 : 1));
    const count = Array(n).fill(0);
    let answer = 0, now = [], hot = [], top = -1;
    const {steps, emit} = recorder(() => ({
      state: {answer, count: vec(count)},
      panels: [graphPanel(top >= 0 ? `頂点 ${top}（太枠）を C4 の中で (次数, 番号) が最大の頂点に固定` : "無向グラフ（頂点の上は (次数, 番号) の順位。0 が最小）", g, {label: () => "",
        top: range(0, n).map(v => `順位 ${rank.indexOf(v)}`), sub: range(0, n).map(v => (top >= 0 && count[v] ? `count ${count[v]}` : "")),
        classes: range(0, n).map(v => (v === top ? "root" : "")), active: now, activeEdges: hot})],
    }));
    emit("無向グラフ", `頂点 ${n} 個、辺 ${edges.length} 本です。頂点を (次数, 番号) の組で順位付けし、各 C4 をその中で順位が最大の頂点から 1 回だけ数えます。`);
    for (let v = 0; v < n; v++) {
      top = v; now = [v]; hot = [];
      const touched = [];
      emit(`頂点 ${v} を最大にする`, `${v} より順位が下の隣 u と、u のさらに下の隣 w を結ぶ道 ${v}–u–w を数えます。同じ w に届く道が 2 本あれば、それで C4 が 1 つできます。`);
      for (const u of adj[v]) if (below(u, v)) for (const w of adj[u]) if (below(w, v)) {
        const add = count[w];
        answer += add;
        if (count[w]++ === 0) touched.push(w);
        now = [v, u, w]; hot = [edgeOf(v, u), edgeOf(u, w)];
        emit(`${v}–${u}–${w}：+${add}`, add ? `${w} にはこれまでに ${add} 本の道が届いていたので、それぞれと組んで C4 が ${add} 個できます（answer = ${answer}）。count[${w}] = ${count[w]}。` : `${w} に届いた最初の道です。count[${w}] = 1。`);
      }
      for (const w of touched) count[w] = 0;
    }
    top = -1; now = []; hot = [];
    emit(`完了：C4 は ${answer} 個`, "各 C4 はその中で順位が最大の頂点 v と、対角の頂点 w の組から 1 回だけ数えられます。時間 O(E√E)。");
    return {steps, answers: {}, result: {count: answer}, raw: answer};
  }

  // ---- Steiner 木（steiner_tree.hpp。Dreyfus–Wagner）---------------------------------------
  function steinerTree(input) {
    const g = readGraph(input, {maxN: 6, maxM: 10, weight: {name: "重み", lo: 0, hi: 99, why: "負の重みは置けません（C++ は invalid_argument を投げます）。"}});
    const {n, edges} = g, adj = adjacency(g);
    const raw = numbers(input, "terminals", 6, -99, 99, "terminal");
    raw.forEach((v, i) => { if (v < 0 || v >= n) fail(`terminal の ${i + 1} 番目 ${v} は頂点の範囲 0〜${n - 1} の外です（C++ は out_of_range を投げます）。`); });
    const terminals = [...new Set(raw)].sort((a, b) => a - b), k = terminals.length;
    if (k > 4) fail("この図では、重ならない terminal は 4 個までにしています。");
    const masks = 1 << k, INF = Infinity, dp = range(0, masks).map(() => Array(n).fill(INF)), parent = range(0, masks).map(() => range(0, n).map(() => ({split: 0, vertex: -1, edge: -1})));
    const name = m => set(bitsOf(m, k).map(i => terminals[i]));
    let mask = 0, used = [], alive = [], now = [], hot = [], phase = "dp";
    const isTerminal = v => terminals.includes(v);
    const {steps, emit} = recorder(() => ({
      state: {mask: mask ? name(mask) : "—", ...(phase === "dp" && mask ? {[`dp[${name(mask)}]`]: vec(dp[mask].map(x => (x === INF ? "∞" : x)))} : {})},
      panels: [graphPanel(phase === "dp" ? (mask ? `dp[${name(mask)}][v]（頂点の下）：${name(mask)} と v をつなぐ木の最小の重み` : "無向グラフ（太枠は terminal）") : phase === "restore" ? "復元した辺（太線）" : "Steiner 木（太線）。点線は葉を削った辺",
        g, {label: weightLabel, mark: phase === "dp" ? [] : phase === "restore" ? used : alive, dashed: phase === "prune" ? used.filter(id => !alive.includes(id)) : [],
          classes: range(0, n).map(v => (isTerminal(v) ? "root" : "")), active: now, activeEdges: hot,
          sub: phase === "dp" && mask ? dp[mask].map(x => (x === INF ? "∞" : String(x))) : undefined}),
        {title: "dp[集合][v]（行は terminal の集合、列は頂点 v。∞ はまだつなげない）", place: "details", columns: ["集合", ...range(0, n).map(String)],
          rows: range(1, masks).map(m => [name(m), ...dp[m].map(x => (x === INF ? "∞" : String(x)))]), hot: mask ? [mask - 1] : []}],
    }));
    emit("無向グラフと terminal", `terminal ${set(terminals)} をすべて含む、重みの和が最小の木を求めます。terminal は昇順に並べて重複を除き、i 番目を集合の i ビット目にします。`);
    if (!k) {
      emit("terminal がない", "空の木（重み 0、頂点も辺もなし）を返します。");
      return {steps, answers: {}, result: {cost: 0, vertices: "{}", edge_ids: "{}"}, raw: {cost: 0, vertices: [], edge_ids: []}};
    }
    terminals.forEach((t, i) => { dp[1 << i][t] = 0; });
    for (mask = 1; mask < masks; mask++) {
      const bit = mask & -mask;
      let merged = 0;
      for (let sub = (mask - 1) & mask; sub; sub = (sub - 1) & mask) if (sub & bit) {
        const other = mask ^ sub;
        if (!other) continue;
        for (let v = 0; v < n; v++) if (dp[sub][v] !== INF && dp[other][v] !== INF) {
          const candidate = dp[sub][v] + dp[other][v];
          if (candidate < dp[mask][v]) { dp[mask][v] = candidate; parent[mask][v] = {split: sub, vertex: -1, edge: -1}; ++merged; }
        }
      }
      now = range(0, n).filter(v => dp[mask][v] !== INF); hot = [];
      if (popcount(mask) >= 2) emit(`${name(mask)}：2 つに分けて併合`, `${name(mask)} を、最小の terminal を含む部分 A と残り B に分け、同じ頂点 v で dp[A][v] + dp[B][v] を比べます（${merged} 回更新）。`);
      const queue = new Heap(pairLess), pops = [];
      for (let v = 0; v < n; v++) if (dp[mask][v] !== INF) queue.push([dp[mask][v], v]);
      while (queue.size) {
        const [d, v] = queue.pop();
        if (d !== dp[mask][v]) continue;
        pops.push(v);
        for (const e of adj[v]) {
          const nd = d + e.cost;
          if (nd < dp[mask][e.to]) { dp[mask][e.to] = nd; parent[mask][e.to] = {split: 0, vertex: v, edge: e.id}; queue.push([nd, e.to]); }
        }
      }
      now = []; hot = range(0, n).map(v => parent[mask][v].edge).filter(id => id >= 0);
      emit(`${name(mask)}：Dijkstra で広げる`, `dp[${name(mask)}][v] が有限の頂点をすべて始点にした Dijkstra で、辺をたどって木の根の位置 v を動かします（取り出した順 ${list(pops)}）。太線は最後に更新に使った辺です。`);
    }
    mask = masks - 1; hot = [];
    let best = 0;
    for (let v = 1; v < n; v++) if (dp[mask][v] < dp[mask][best]) best = v;
    if (dp[mask][best] === INF) {
      now = [];
      emit("nullopt：terminal がつながらない", "全 terminal の集合の dp がすべて ∞ です。terminal が別々の連結成分にあるので nullopt を返します。");
      return {steps, answers: {}, result: {result: "nullopt"}, raw: null};
    }
    const seen = new Set(), usedFlag = Array(edges.length).fill(false);
    for (const stack = [[mask, best]]; stack.length;) {
      const [m, v] = stack.pop(), id = `${m},${v}`;
      if (seen.has(id)) continue;
      seen.add(id);
      const p = parent[m][v];
      if (p.split) { stack.push([p.split, v], [m ^ p.split, v]); } else if (p.edge !== -1) { usedFlag[p.edge] = true; stack.push([m, p.vertex]); }
    }
    used = range(0, edges.length).filter(id => usedFlag[id]); phase = "restore"; now = [best];
    emit(`根 ${best} から復元：${dp[mask][best]}`, `dp[全体][v] が最小の頂点 ${best}（同じなら番号の小さい方）から、記録した親（分割か、たどった辺）を逆にたどって辺を集めます。`);
    const dsuParent = range(0, n), findRoot = x => { while (dsuParent[x] !== x) x = dsuParent[x] = dsuParent[dsuParent[x]]; return x; };
    const aliveFlag = Array(edges.length).fill(false), tree = range(0, n).map(() => []);
    edges.forEach(([u, v], id) => { if (usedFlag[id] && findRoot(u) !== findRoot(v)) { dsuParent[findRoot(u)] = findRoot(v); aliveFlag[id] = true; tree[u].push([v, id]); tree[v].push([u, id]); } });
    const degree = tree.map(r => r.length), leaves = range(0, n).filter(v => !isTerminal(v) && degree[v] === 1), pruned = [];
    for (let h = 0; h < leaves.length; h++) {
      const v = leaves[h];
      for (const [u, id] of tree[v]) if (aliveFlag[id]) { aliveFlag[id] = false; pruned.push(id); --degree[v]; if (--degree[u] === 1 && !isTerminal(u)) leaves.push(u); }
    }
    alive = range(0, edges.length).filter(id => aliveFlag[id]); phase = "prune"; now = [];
    const present = range(0, n).filter(v => isTerminal(v) || alive.some(id => edges[id].slice(0, 2).includes(v)));
    const cost = alive.reduce((s, id) => s + edges[id][2], 0);
    emit(`完了：重み ${cost}`, `集めた辺を番号順に Union-Find で森にし（重み 0 の重複した道を除く）、terminal でない葉を削ります${pruned.length ? `（${pruned.map(id => `#${id}`).join(", ")}）` : ""}。頂点 ${set(present)}、辺 ${alive.map(id => `#${id}`).join(", ") || "なし"}。`);
    return {steps, answers: {}, result: {cost, vertices: set(present), edge_ids: set(alive)}, raw: {cost, vertices: present, edge_ids: alive}};
  }

  // ---- DAG の最小パス被覆（dag_minimum_path_cover.hpp）---------------------------------------
  function dagMinimumPathCover(input) {
    const g = readGraph(input, {directed: true, maxN: 7, maxM: 12});
    const {n, edges} = g, adj = adjacency(g);
    let matching = null, paths = [], ids = [], now = [], phase = "graph";
    const split = {n: 2 * n, directed: true, edges: edges.map(([u, v]) => [u, n + v])};
    const pathOf = range(0, n).map(() => -1);
    const {steps, emit} = recorder(() => ({
      state: {...(matching ? {cardinality: matching.cardinality, left_match: vec(matching.left_match)} : {}), "size()": paths.length},
      panels: [graphPanel(phase === "graph" ? "DAG" : "DAG（太線はパスに使った辺。頂点の下はパスの番号）", g, {label: (e, id) => `#${id}`, mark: ids.flat(), active: now,
        sub: phase === "graph" ? undefined : pathOf.map(p => (p >= 0 ? `パス ${p}` : ""))}),
        ...(phase === "graph" ? [] : [graphPanel("二部グラフ（左は出る側 u、右は入る側 v。太線は最大マッチング）", split, {label: () => "", columns: bipartiteColumns(n, n), labels: [...range(0, n).map(v => `${v}出`), ...range(0, n).map(v => `${v}入`)],
          mark: matching ? edges.map(([u, v], id) => (matching.left_match[u] === v ? id : -1)).filter(id => id >= 0) : []})]),
        {title: "パス（頂点の列と辺番号）", columns: ["番号", "paths", "edge_ids"], rows: paths.map((p, i) => [String(i), p.join(" → "), ids[i].map(id => `#${id}`).join(", ") || "—"]), hot: paths.length ? [paths.length - 1] : [], empty: "まだありません。"}],
    }));
    emit("DAG", `頂点 ${n} 個、辺 ${edges.length} 本です。どの頂点もちょうど 1 本のパスに入るように、最少の本数の頂点素なパスで覆います。`);
    const order = topologicalOrder(g);
    phase = "split";
    emit("DAG かどうか確かめる", `入次数 0 の頂点から順に取り出し（${order.join(", ")}）、全頂点を取り出せたので閉路はありません。辺 u → v を、二部グラフの左 u と右 v を結ぶ辺に写します。`);
    matching = Flow.hopcroftKarp(n, n, edges.map(([u, v]) => [u, v]));
    emit(`最大マッチング：${matching.cardinality} 組`, `Hopcroft–Karp で最大マッチングを求めます。組 (u, v) は「パスで u の次が v」を表すので、パスの本数は n − ${matching.cardinality} = ${n - matching.cardinality} 本です。`);
    for (let start = 0; start < n; start++) if (matching.right_match[start] === -1) {
      const path = [], pathIds = [];
      for (let v = start; v !== -1; v = matching.left_match[v]) {
        path.push(v); pathOf[v] = paths.length;
        const to = matching.left_match[v];
        if (to !== -1) for (const e of adj[v]) if (e.to === to) { pathIds.push(e.id); break; }
      }
      paths.push(path); ids.push(pathIds); now = path;
      emit(`パス ${paths.length - 1}：${path.join(" → ")}`, `右側で相手のない頂点 ${start}（どの頂点の次でもない）から、left_match を次々にたどります。辺番号は ${path[0]} の隣接リストで最初に見つかった辺です。`);
    }
    now = [];
    emit(`完了：${paths.length} 本`, "最小パス被覆の本数は、頂点数 − 最大マッチングの組数です。時間は Hopcroft–Karp の O(E√V)。");
    return {steps, answers: {}, result: {size: paths.length, paths: paths.map(p => p.join("→")).join(" / ") || "なし"}, raw: {paths, edge_ids: ids}};
  }

  // ---- 辺素・頂点素パス（disjoint_paths.hpp）--------------------------------------------------
  function disjointPaths(input) {
    const directed = choice(input, "directed", ["directed", "undirected"], "向き") === "directed", vertex = choice(input, "vertex_disjoint", ["edge", "vertex"], "共有しないもの") === "vertex";
    const g = readGraph(input, {directed, minN: 2, maxN: 6, maxM: 10});
    const {n, edges} = g;
    const source = integer(input.source, 0, n - 1, "始点 s "), sink = integer(input.sink, 0, n - 1, "終点 t ");
    if (source === sink) fail("始点と終点は別の頂点にしてください（C++ は invalid_argument を投げます）。");
    const flow = new Flow.Dinic(2 * n), limit = edges.length, arcs = [];
    for (let v = 0; v < n; v++) flow.addEdge(2 * v, 2 * v + 1, vertex && v !== source && v !== sink ? 1 : limit);
    edges.forEach(([u, v], id) => {
      if (u === v) return;
      arcs.push({from: u, to: v, id, network: flow.addEdge(2 * u + 1, 2 * v, 1)});
      if (!directed) arcs.push({from: v, to: u, id, network: flow.addEdge(2 * v + 1, 2 * u, 1)});
    });
    const net = {n: 2 * n, directed: true, edges: [...range(0, n).map(v => [2 * v, 2 * v + 1]), ...arcs.map(a => [2 * a.from + 1, 2 * a.to])]};
    const netLabels = range(0, 2 * n).map(x => `${x >> 1}${x & 1 ? "出" : "入"}`);
    let remaining = null, count = 0, paths = [], ids = [], now = [], hot = [], netHot = [], phase = "graph";
    const columns = Flow.layers(n, edges, source, sink);
    const flowOf = i => flow.getEdge(i).flow;
    const {steps, emit} = recorder(() => ({
      state: {"max_flow": count, ...(remaining ? {remaining: vec(remaining)} : {}), "size()": paths.length},
      panels: [graphPanel(phase === "paths" ? "元のグラフ（太線は取り出したパスの辺）" : "元のグラフ（s からの BFS の層ごとに列に並べる）", g, {mark: ids.flat(), active: now, activeEdges: hot, columns,
        labels: range(0, n).map(v => (v === source ? `${v} (s)` : v === sink ? `${v} (t)` : String(v)))}),
        graphPanel(`頂点を入口・出口に分けた網（縦の辺は頂点の容量 ${vertex ? "1（s・t 以外）" : limit}、横の辺は容量 1。文字は流量/容量）`, net, {labels: netLabels, columns: range(0, n).map(v => [2 * v, 2 * v + 1]),
          label: (e, i) => `${flowOf(i)}/${flow.getEdge(i).capacity}`, mark: range(0, net.edges.length).filter(i => flowOf(i) > 0), activeEdges: netHot, place: phase === "paths" ? "details" : undefined}),
        {title: "パス（頂点の列と元の辺番号）", columns: ["番号", "paths", "edge_ids"], rows: paths.map((p, i) => [String(i), p.join(" → "), ids[i].map(id => `#${id}`).join(", ") || "—"]), hot: paths.length ? [paths.length - 1] : [], empty: "まだありません。"}],
    }));
    emit(directed ? "有向グラフ" : "無向グラフ", `s = ${source} から t = ${sink} への${vertex ? "頂点素（s・t 以外の頂点を共有しない）" : "辺素（辺を共有しない）"}パスをできるだけ多く求めます。`);
    phase = "network";
    emit("容量 1 の網を作る", `頂点 v を入口 v入 と出口 v出 に分け、v入 → v出 の容量を ${vertex ? "1（s・t は辺の本数）" : `辺の本数 ${limit}`} にします。元の辺 u → v は u出 → v入（容量 1）${directed ? "" : "と、逆向き v出 → u入"}にします。自己ループは使いません。`);
    count = flow.maxFlow(2 * source + 1, 2 * sink, limit, path => {
      netHot = path.map(a => a >> 1);
      emit("Dinic：増加路を 1 本流す", `${source}出 から ${sink}入 への増加路に 1 流します（逆向きの残余辺を通ると、前の流れを取り消します）。`);
    });
    netHot = [];
    remaining = arcs.map(a => flowOf(a.network));
    let cancelled = 0;
    if (!directed) for (let i = 0; i < arcs.length; i += 2) { const c = Math.min(remaining[i], remaining[i + 1]); remaining[i] -= c; remaining[i + 1] -= c; cancelled += c; }
    emit(`最大流 ${count}`, `流れた量 ${count} がパスの本数です。${directed ? "" : cancelled ? `無向辺を両向きに 1 ずつ流した ${cancelled} 本は打ち消します。` : "無向辺を両向きに流したところはありません。"}remaining は使える元の向きごとの流量です。`);
    phase = "paths";
    const out = range(0, n).map(() => []);
    arcs.forEach((a, i) => out[a.from].push(i));
    for (let it = 0; it < count; it++) {
      const parent = Array(n).fill(-1);
      parent[source] = -2;
      for (const queue = [source]; queue.length && parent[sink] === -1;) { const v = queue.shift(); for (const i of out[v]) if (remaining[i] && parent[arcs[i].to] === -1) { parent[arcs[i].to] = i; queue.push(arcs[i].to); } }
      if (parent[sink] === -1) fail("流れをパスに分けられませんでした（C++ は logic_error を投げます）。");
      const path = [sink], pathIds = [];
      for (let v = sink; v !== source;) { const i = parent[v]; --remaining[i]; pathIds.push(arcs[i].id); v = arcs[i].from; path.push(v); }
      path.reverse(); pathIds.reverse();
      paths.push(path); ids.push(pathIds); now = path; hot = pathIds;
      emit(`パス ${it}：${path.join(" → ")}`, "流れの残っている向きだけを BFS でたどって s から t への道を 1 本取り、その流れを 1 減らします。");
    }
    now = []; hot = [];
    emit(`完了：${paths.length} 本`, `Menger の定理により、本数は s と t を分ける最小の${vertex ? "頂点" : "辺"}カットに等しくなります。`);
    return {steps, answers: {}, result: {size: paths.length, paths: paths.map(p => p.join("→")).join(" / ") || "なし"}, raw: {paths, edge_ids: ids}};
  }

  // ---- グラフ同型の簡易判定（graph_isomorphism_filter.hpp。2 つのグラフを同時に 1-WL）---------
  function readPair(input, maxN, maxM) {
    const directed = choice(input, "directed", ["undirected", "directed"], "向き") === "directed";
    const a = readGraph(input, {directed, maxN, maxM, key: "edges_a", nKey: "n_a", what: "a の辺"});
    const b = readGraph(input, {directed, maxN, maxM, key: "edges_b", nKey: "n_b", what: "b の辺"});
    return {directed, a, b};
  }
  function graphIsomorphismFilter(input) {
    const {a, b} = readPair(input, 6, 10), n = a.n;
    let colors = null, rounds = [], status = null, mapping = [];
    const {steps, emit} = recorder(() => ({
      state: {...(colors ? {"色 a": vec(colors.slice(0, n)), "色 b": vec(colors.slice(n))} : {}), ...(status ? {status} : {})},
      panels: [graphPanel("グラフ a（頂点の下は色）", a, {label: () => "", sub: colors ? range(0, n).map(v => `色 ${colors[v]}`) : undefined}),
        graphPanel("グラフ b（頂点の下は色）", b, {label: () => "", sub: colors ? range(0, n).map(v => `色 ${colors[n + v]}`) : undefined}),
        {title: "色の数の推移", columns: ["回", "色の数", "a と b の色ごとの頂点数"], rows: rounds, hot: rounds.length ? [rounds.length - 1] : [], empty: "まだ精緻化していません。"},
        ...(mapping.length ? [{title: "対応 mapping（a の頂点 → b の頂点）", columns: ["a", "b"], rows: mapping.map((x, v) => [String(v), String(x)])}] : [])],
    }));
    emit("2 つのグラフ", "頂点の色を、隣の色の多重集合で細かくしていく 1-WL（色の精緻化）を、2 つのグラフに同時にかけます。");
    if (a.n !== b.n || a.edges.length !== b.edges.length) {
      status = "different";
      emit("different：頂点数か辺数が違う", `a は ${a.n} 頂点・${a.edges.length} 辺、b は ${b.n} 頂点・${b.edges.length} 辺です。`);
      return {steps, answers: {}, result: {status, mapping: "[]"}, raw: {status, mapping: []}};
    }
    const out = range(0, 2 * n).map(() => []), inn = range(0, 2 * n).map(() => []);
    const fill = (g, offset) => adjacency(g).forEach((row, v) => row.forEach(e => { out[offset + v].push(offset + e.to); inn[offset + e.to].push(offset + v); }));
    fill(a, 0); fill(b, n);
    colors = Array(2 * n).fill(0);
    let previous = 0;
    for (;;) {
      const dictionary = new Map(), next = Array(2 * n);
      for (let v = 0; v < 2 * n; v++) {
        const x = out[v].map(u => colors[u]).sort((p, q) => p - q), y = inn[v].map(u => colors[u]).sort((p, q) => p - q);
        const key = [colors[v], x.length, ...x, -1, ...y].join(",");
        if (!dictionary.has(key)) dictionary.set(key, dictionary.size);
        next[v] = dictionary.get(key);
      }
      colors = next;
      const count = dictionary.size, balance = Array(count).fill(0);
      for (let v = 0; v < n; v++) { ++balance[colors[v]]; --balance[colors[n + v]]; }
      const per = range(0, count).map(c => `色 ${c}：${colors.slice(0, n).filter(x => x === c).length} / ${colors.slice(n).filter(x => x === c).length}`).join("、");
      rounds.push([String(rounds.length + 1), String(count), per]);
      if (balance.some(x => x)) {
        status = "different";
        emit("different：色の頂点数が合わない", "ある色の頂点の数が a と b で違います。同型なら色ごとの頂点数は等しいので、同型ではありません。");
        return {steps, answers: {}, result: {status, mapping: "[]"}, raw: {status, mapping: []}};
      }
      if (count === previous) { emit(`精緻化 ${rounds.length} 回目：色は増えない`, `色の数が ${count} のまま変わらないので、精緻化を止めます。`); break; }
      emit(`精緻化 ${rounds.length} 回目：${count} 色`, "（いまの色, 出る先の色の並び, 入る元の色の並び）が同じ頂点に同じ新しい色を付けます。番号は頂点 a0, a1, …, b0, b1, … の順に初めて現れた順です。");
      previous = count;
    }
    const representative = Array(previous).fill(-1);
    let unique = true;
    for (let v = 0; v < n; v++) { if (representative[colors[n + v]] !== -1) unique = false; representative[colors[n + v]] = v; }
    if (!unique) {
      status = "inconclusive";
      emit("inconclusive：色が 1 頂点ずつに分かれない", "同じ色の頂点が 2 つ以上残りました。1-WL では同型かどうか決められないので、未確定を返します（厳密な判定は graph_isomorphism）。");
      return {steps, answers: {}, result: {status, mapping: "[]"}, raw: {status, mapping: []}};
    }
    mapping = range(0, n).map(v => representative[colors[v]]);
    status = "isomorphic";
    emit("isomorphic：色で対応が決まる", "どの色も a と b に 1 頂点ずつなので、同じ色どうしを対応させます。安定した色が 1 頂点ずつに分かれたとき、この対応は同型写像になります。");
    return {steps, answers: {}, result: {status, mapping: vec(mapping)}, raw: {status, mapping}};
  }

  // ---- ラベル付き連結グラフ・強連結有向グラフの数（connected_graph_count.hpp・strongly_connected_graph_count.hpp）
  function binomials(n) {
    const c = [];
    for (let i = 0; i <= n; i++) { c[i] = Array(i + 1).fill(1n); for (let j = 1; j < i; j++) c[i][j] = c[i - 1][j - 1] + c[i - 1][j]; }
    return c;
  }
  function connectedGraphCount(input) {
    const n = integer(input.n, 0, 10, "n ");
    const choose = binomials(n), total = Array(n + 1).fill(1n), answer = Array(n + 1).fill(0n);
    let power = 1n, i = 0, terms = [];
    const {steps, emit} = recorder(() => ({
      state: {i, "answer[i]": i ? answer[i].toString() : "—"},
      panels: [{title: "i 頂点のラベル付きグラフ（total は全体 2^(i(i−1)/2)、answer は連結なもの）", columns: ["i", "total[i]", "answer[i]"],
        rows: range(0, n + 1).map(j => [String(j), j <= i ? total[j].toString() : "", j <= i ? answer[j].toString() : ""]), hot: [i]},
        {title: i ? `answer[${i}] から引く項：頂点 ${i} を含む連結成分の大きさ k ごと` : "引く項", columns: ["k", "C(i−1, k−1)", "answer[k]", "total[i−k]", "積"], rows: terms, empty: "ありません。"}],
    }));
    emit("漸化式", `ラベル 1〜${n} の頂点を持つ単純無向グラフのうち、連結なものの数を i = 1, 2, … の順に求めます。answer[0] = 0 です。`);
    for (i = 1; i <= n; i++) {
      total[i] = total[i - 1] * power; power += power; answer[i] = total[i];
      terms = [];
      for (let k = 1; k < i; k++) { const t = choose[i - 1][k - 1] * answer[k] * total[i - k]; answer[i] -= t; terms.push([String(k), choose[i - 1][k - 1].toString(), answer[k].toString(), total[i - k].toString(), t.toString()]); }
      emit(`i = ${i}：answer = ${answer[i]}`, `i 頂点のグラフ ${total[i]} 個から、ある頂点を含む連結成分が k 頂点（k < i）のものを引きます。その数は C(i−1, k−1)・answer[k]・total[i−k]。`);
    }
    i = n; terms = [];
    return {steps, answers: {}, result: {counts: vec(answer.map(String))}, raw: answer.map(String)};
  }
  function stronglyConnectedGraphCount(input) {
    const n = integer(input.n, 0, 8, "n ");
    const choose = binomials(n), eta = Array(n + 1).fill(0n), answer = Array(n + 1).fill(0n);
    let total = 1n, power = 1n, i = 0, terms = [];
    const {steps, emit} = recorder(() => ({
      state: {i, ...(i ? {"eta[i]": eta[i].toString(), "answer[i]": answer[i].toString()} : {})},
      panels: [{title: "i 頂点のラベル付き有向グラフ（自己ループ・多重辺なし）", columns: ["i", "全体 2^(i(i−1))", "eta[i]", "answer[i]（強連結）"],
        rows: range(0, n + 1).map(j => [String(j), j <= i ? (2n ** BigInt(j * (j - 1))).toString() : "", j <= i ? eta[j].toString() : "", j <= i ? answer[j].toString() : ""]), hot: [i]},
        {title: i ? `i = ${i} で使った項` : "使った項", columns: ["式", "k", "値"], rows: terms, empty: "ありません。"}],
    }));
    emit("漸化式", `ラベル 1〜${n} の頂点を持つ強連結な有向グラフの数を求めます。eta[i] は「強連結成分の縮約 DAG のうち、入次数 0 の成分の組を符号付きで数えた」補助の値です。`);
    for (i = 1; i <= n; i++) {
      total = total * power * power; eta[i] = total;
      let factor = power;
      terms = [];
      for (let k = i - 1; k >= 1; k--) { const t = choose[i][k] * factor * eta[k]; eta[i] -= t; terms.push(["eta から引く C(i,k)·2^(k(i−k))·eta[k]", String(k), t.toString()]); factor *= power; }
      answer[i] = eta[i];
      for (let k = 1; k < i; k++) { const t = choose[i - 1][k - 1] * answer[k] * eta[i - k]; answer[i] += t; terms.push(["answer へ足す C(i−1,k−1)·answer[k]·eta[i−k]", String(k), t.toString()]); }
      power += power;
      emit(`i = ${i}：answer = ${answer[i]}`, `全体 2^(i(i−1)) = ${total} から始めて eta[${i}] = ${eta[i]} を求め、answer[${i}] = eta[${i}] + Σ C(i−1, k−1)·answer[k]·eta[i−k] とします。`);
    }
    i = n; terms = [];
    return {steps, answers: {}, result: {counts: vec(answer.map(String))}, raw: answer.map(String)};
  }

  // ---- 有向 Euler 閉路の数（euler_circuit_count.hpp。BEST 定理）-------------------------------
  function eulerCircuitCount(input) {
    const g = readGraph(input, {directed: true, minN: 1, maxN: 6, maxM: 10});
    const {n, edges} = g;
    const rootV = integer(input.root, -99, 99, "root ");
    if (rootV < 0 || rootV >= n) fail(`root は 0〜${n - 1} にしてください（C++ は out_of_range を投げます）。`);
    const first = integer(input.first_edge === undefined ? -1 : input.first_edge, -99, 99, "first_edge ");
    if (first < -1 || first >= edges.length || (first >= 0 && edges[first][0] !== rootV)) fail(`first_edge は −1 か、root = ${rootV} から出る辺の番号にしてください（C++ は invalid_argument を投げます）。`);
    const indeg = Array(n).fill(0), outdeg = Array(n).fill(0), index = Array(n).fill(-1);
    let answer = null, matrix = [], names = [], pivotRow = -1, factors = [], phase = "graph";
    const {steps, emit} = recorder(() => ({
      state: {...(answer !== null ? {answer: answer.toString()} : {})},
      panels: [graphPanel(`有向グラフ（太枠は root ${rootV}${first >= 0 ? `、太線は最初の辺 #${first}` : ""}。頂点の下は 入次数/出次数）`, g, {mark: first >= 0 ? [first] : [],
        classes: range(0, n).map(v => (v === rootV ? "root" : "")), sub: phase === "graph" ? undefined : range(0, n).map(v => `${indeg[v]}/${outdeg[v]}`)}),
        ...(matrix.length ? [{title: "root 以外の頂点の行列 L（対角は出る辺の数、非対角は −辺の数。mod 998244353）", columns: ["", ...names], rows: matrixRows(matrix, names), hot: pivotRow >= 0 ? [pivotRow] : []}] : []),
        ...(factors.length ? [{title: "掛ける数", columns: ["理由", "値"], rows: factors}] : [])],
    }));
    emit("有向グラフ", `root = ${rootV} から出て、すべての辺をちょうど 1 回ずつ通って戻る閉路（Euler 閉路）の数を mod 998244353 で数えます。${first >= 0 ? `最初の辺は #${first} に固定します。` : "最初の辺は選びません（辺の列として数えます）。"}`);
    if (!edges.length) { answer = 1n; emit("辺がない：1", "空の閉路 1 つだけです。"); return done(); }
    for (const [u, v] of edges) { ++outdeg[u]; ++indeg[v]; }
    phase = "degree";
    if (!outdeg[rootV]) { answer = 0n; emit("root から出る辺がない：0", "root を通る Euler 閉路はありません。"); return done(); }
    let active = 0;
    for (let v = 0; v < n; v++) {
      if (indeg[v] !== outdeg[v]) { answer = 0n; emit(`頂点 ${v} の入次数と出次数が違う：0`, "Euler 閉路では、どの頂点も入る回数と出る回数が等しくなります。"); return done(); }
      if (outdeg[v] && v !== rootV) index[v] = active++;
    }
    emit("次数を確かめる", "どの頂点も入次数 = 出次数です（辺のある頂点が 1 つの強連結成分にあるかは、次の行列式が 0 かどうかで決まります）。");
    const verts = range(0, n).filter(v => index[v] >= 0);
    names = verts.map(String);
    matrix = verts.map(() => Array(active).fill(0n));
    for (const [u, v] of edges) if (u !== v && u !== rootV) {
      const a = index[u];
      matrix[a][a] = (matrix[a][a] + 1n) % MOD;
      if (v !== rootV) { const b = index[v]; matrix[a][b] = (matrix[a][b] + MOD - 1n) % MOD; }
    }
    emit("行列を作る", "辺 u → v（自己ループと root から出る辺を除く）ごとに、L[u][u] に +1、v が root でなければ L[u][v] に −1 します。行列式は root へ向かう全域有向木（有向全域木）の数です。");
    let det = determinantMod(matrix, (kind, info) => {
      matrix = info.a.map(r => r.slice()); pivotRow = info.col;
      if (kind === "singular") emit(`列 ${info.col}：0 でない pivot がない`, "行列式は 0 です（辺のある頂点が root から全部届くとは限りません）。");
      else if (kind === "swap") emit(`行 ${info.pivot} と ${info.col} を入れ替える`, "行を入れ替えると行列式の符号が変わります。");
      else emit(`列 ${info.col} を消す`, `pivot ${info.a[info.col][info.col]} の逆元で、下の行のこの列を 0 にします。ここまでの積 ${info.result}。`);
    });
    pivotRow = -1;
    factors.push(["root への全域有向木の数（行列式）", det.toString()]);
    for (let v = 0; v < n; v++) { let f = 1n; for (let k = 2; k < outdeg[v]; k++) { f *= BigInt(k); det = det * BigInt(k) % MOD; } if (outdeg[v] > 2) factors.push([`頂点 ${v} の (出次数 − 1)! = ${outdeg[v] - 1}!`, f.toString()]); }
    if (first < 0) { det = det * BigInt(outdeg[rootV]) % MOD; factors.push([`最初の辺を選ぶ：root の出次数`, String(outdeg[rootV])]); }
    answer = det;
    emit(`完了：${answer}`, "BEST 定理：Euler 閉路の数 = 全域有向木の数 × Π (出次数 − 1)!。最初の辺を固定しないときは root の出次数を掛けます。");
    return done();
    function done() { return {steps, answers: {}, result: {count: answer.toString()}, raw: Number(answer)}; }
  }

  // ---- グラフの厳密な同型判定（graph_isomorphism.hpp。色の精緻化と個別化）----------------------
  function graphIsomorphism(input) {
    const {directed, a, b} = readPair(input, 6, 10), n = a.n;
    const ca0 = numbers(input, "colors_a", 6, 0, 9, "a の色"), cb0 = numbers(input, "colors_b", 6, 0, 9, "b の色");
    const colorsA = ca0.length ? ca0 : Array(n).fill(0), colorsB = cb0.length ? cb0 : Array(b.n).fill(0);
    if (colorsA.length !== n || colorsB.length !== b.n) fail("色は空にするか、頂点の数だけ並べてください（C++ は invalid_argument を投げます）。");
    let shownA = colorsA.slice(), shownB = colorsB.slice(), fixed = [], mapping = null, depth = 0, nodes = 0;
    const {steps, emit} = recorder(() => ({
      state: {"色 a": vec(shownA), "色 b": vec(shownB), depth},
      panels: [graphPanel("グラフ a（頂点の下は色。太枠は個別化した頂点）", a, {label: () => "", sub: shownA.map(c => `色 ${c}`), classes: range(0, n).map(v => (fixed.some(([x]) => x === v) ? "root" : ""))}),
        graphPanel("グラフ b（頂点の下は色。太枠は対応を仮定した頂点）", b, {label: () => "", sub: shownB.map(c => `色 ${c}`), classes: range(0, b.n).map(v => (fixed.some(([, y]) => y === v) ? "root" : ""))}),
        {title: "個別化した対応（深さの順）", columns: ["深さ", "a の頂点", "b の頂点"], rows: fixed.map(([x, y], i) => [String(i + 1), String(x), String(y)]), empty: "まだありません。"},
        ...(mapping ? [{title: "mapping（a の頂点 → b の頂点）", columns: ["a", "b"], rows: mapping.map((y, x) => [String(x), String(y)])}] : [])],
    }));
    emit("2 つのグラフ", `${directed ? "有向" : "無向"}グラフ a・b が同型か（辺の向き・多重度・自己ループ${ca0.length || cb0.length ? "・頂点の色" : ""}を保つ全単射があるか）を、色の精緻化と個別化の探索で厳密に調べます。`);
    if (n !== b.n || directed !== b.directed || a.edges.length !== b.edges.length) {
      emit("nullopt：頂点数か辺数が違う", `a は ${n} 頂点・${a.edges.length} 辺、b は ${b.n} 頂点・${b.edges.length} 辺です。`);
      return {steps, answers: {}, result: {result: "nullopt"}, raw: null};
    }
    const matrixOf = g => { const M = range(0, n).map(() => Array(n).fill(0)); for (const [u, v] of g.edges) { ++M[u][v]; if (!g.directed && u !== v) ++M[v][u]; } return M; };
    const A = matrixOf(a), B = matrixOf(b), map = Array(n).fill(-1);
    function search(ca, cb) {
      if (++nodes > 400) fail("探索が長すぎます。頂点や辺を減らしてください。");
      for (let round = 1; ; round++) {
        const dictionary = new Map(), na = Array(n), nb = Array(n);
        const refine = (M, c, next) => {
          for (let v = 0; v < n; v++) {
            const counts = new Map();
            for (let u = 0; u < n; u++) { const e = counts.get(c[u]) || [0, 0]; e[0] += M[v][u]; e[1] += M[u][v]; counts.set(c[u], e); }
            const key = [c[v], M[v][v]];
            for (const color of [...counts.keys()].sort((x, y) => x - y)) key.push(color, ...counts.get(color));
            const k = key.join(",");
            if (!dictionary.has(k)) dictionary.set(k, dictionary.size);
            next[v] = dictionary.get(k);
          }
        };
        refine(A, ca, na); refine(B, cb, nb);
        const sa = na.slice().sort((x, y) => x - y), sb = nb.slice().sort((x, y) => x - y);
        shownA = na.slice(); shownB = nb.slice();
        if (sa.join() !== sb.join()) { emit(`精緻化 ${round} 回目：色の数え方が合わない`, "色ごとの頂点の数が a と b で違うので、この枝には同型写像がありません。"); return false; }
        const oldCount = new Set(ca).size;
        ca = na; cb = nb;
        if (dictionary.size === oldCount) { emit(`精緻化 ${round} 回目：色は増えない（${oldCount} 色）`, "（色, 自己ループの数, 色ごとの出る辺・入る辺の数）で色を付け直しても色の数が変わらないので、ここで止めます。"); break; }
        emit(`精緻化 ${round} 回目：${dictionary.size} 色`, "（いまの色, 自己ループの数, 色ごとに出る辺・入る辺の本数）が同じ頂点に同じ色を付けます。新しい色の番号は a の頂点、b の頂点の順に初めて現れた順です。");
      }
      const classesA = new Map(), classesB = new Map();
      for (let v = 0; v < n; v++) { if (!classesA.has(ca[v])) classesA.set(ca[v], []); classesA.get(ca[v]).push(v); if (!classesB.has(cb[v])) classesB.set(cb[v], []); classesB.get(cb[v]).push(v); }
      const keys = [...classesA.keys()].sort((x, y) => x - y);
      let chosen = -1, size = n + 1;
      for (const key of keys) if (classesA.get(key).length > 1 && classesA.get(key).length < size) { chosen = key; size = classesA.get(key).length; }
      if (chosen < 0) {
        for (const key of keys) map[classesA.get(key)[0]] = classesB.get(key)[0];
        for (let u = 0; u < n; u++) for (let v = 0; v < n; v++) if (A[u][v] !== B[map[u]][map[v]]) {
          emit("色で決まった対応が辺を保たない", `a の ${u} → ${v} と b の ${map[u]} → ${map[v]} で辺の本数が違うので、この枝は失敗です。`);
          return false;
        }
        mapping = map.slice();
        emit("どの色も 1 頂点ずつ：同型", "同じ色どうしを対応させると、すべての頂点の組で辺の本数が一致しました。");
        return true;
      }
      const v = classesA.get(chosen)[0], fresh = classesA.size;
      ca = ca.slice(); ca[v] = fresh;
      for (const u of classesB.get(chosen)) {
        const next = cb.slice(); next[u] = fresh;
        fixed.push([v, u]); depth = fixed.length; shownA = ca.slice(); shownB = next.slice();
        emit(`個別化：a の ${v} ↔ b の ${u}`, `いちばん小さい色の組（色 ${chosen}、${size} 頂点）から a の頂点 ${v} を選び、b の同じ色の頂点 ${u} に対応すると仮定して、両方に新しい色 ${fresh} を付けます。`);
        if (search(ca, next)) return true;
        fixed.pop(); depth = fixed.length;
      }
      return false;
    }
    const found = search(colorsA.slice(), colorsB.slice());
    if (!found) {
      emit("nullopt：同型ではない", "どの個別化の選び方でも辺を保つ対応が見つかりませんでした。");
      return {steps, answers: {}, result: {result: "nullopt"}, raw: null};
    }
    return {steps, answers: {}, result: {mapping: vec(mapping)}, raw: mapping};
  }

  // ---- 二端子直並列グラフの分解（series_parallel_decomposition.hpp）--------------------------
  function seriesParallelDecomposition(input) {
    const g = readGraph(input, {directed: true, minN: 2, maxN: 6, maxM: 10});
    const {n, edges} = g;
    const source = integer(input.source, -99, 99, "始点 s "), sink = integer(input.sink, -99, 99, "終点 t ");
    if (source < 0 || source >= n || sink < 0 || sink >= n || source === sink) fail(`s と t は 0〜${n - 1} の別々の頂点にしてください（C++ は invalid_argument を投げます）。`);
    const nodes = [], out = range(0, n).map(() => new Map()), inn = range(0, n).map(() => new Map()), used = Array(n).fill(false), removed = Array(n).fill(false), queue = [];
    let hot = -1, now = [], rootNode = -1;
    const kindName = k => ({edge: "辺", series: "直列 S", parallel: "並列 P"})[k];
    const columns = Flow.layers(n, edges, source, sink);
    const current = () => {
      const es = [];
      for (let u = 0; u < n; u++) for (const [v, id] of [...out[u].entries()].sort((x, y) => x[0] - y[0])) es.push([u, v, `節 ${id}`, id === hot ? "mark" : ""]);
      return es;
    };
    const {steps, emit} = recorder(() => {
      const es = current();
      return {state: {"nodes.size()": nodes.length, queue: vec(queue), ...(rootNode >= 0 ? {root: rootNode} : {})},
        panels: [{title: "いまのグラフ（辺の文字は、その辺が表す分解木の節。消えた頂点は残る辺がない。列は s からの BFS の層）", graph: {n, directed: true, edges: es, columns, labels: range(0, n).map(v => (v === source ? `${v} (s)` : v === sink ? `${v} (t)` : String(v))),
          classes: range(0, n).map(v => (removed[v] ? "ghost" : "")), active: now.filter(v => v >= 0), activeEdges: es.map((e, i) => (e[3] ? i : -1)).filter(i => i >= 0)}},
          {title: "分解木の節（番号順。子は left・right）", tree: {n: nodes.length, edges: nodes.flatMap((x, id) => (x.kind === "edge" ? [] : [[id, x.left], [id, x.right]])),
            labels: nodes.map((x, id) => (x.kind === "edge" ? `${id}: #${x.original_edge}` : `${id}: ${x.kind === "series" ? "S" : "P"}`)), sub: nodes.map(x => `${x.from}→${x.to}`)}, active: hot >= 0 ? [hot] : [], empty: "まだ節がありません。"}]};
    });
    const finish = (title, detail) => { now = []; emit(title, detail); return {steps, answers: {}, result: {result: "nullopt"}, raw: null}; };
    emit("有向グラフ", `s = ${source} から t = ${sink} への二端子直並列グラフなら、直列（S）と並列（P）の合成で表す分解木を返します。`);
    if (!edges.length) return finish("nullopt：辺がない", "辺のないグラフは分解しません。");
    const insert = (u, v, id) => {
      if (out[u].has(v)) { const p = nodes.length; nodes.push({kind: "parallel", from: u, to: v, left: out[u].get(v), right: id, original_edge: -1}); id = p; }
      out[u].set(v, id); inn[v].set(u, id); queue.push(u, v);
      return id;
    };
    for (let i = 0; i < edges.length; i++) {
      const [u, v] = edges[i];
      if (u === v) return finish(`nullopt：辺 #${i} は自己ループ`, "自己ループは直列・並列の合成では作れません。");
      used[u] = used[v] = true;
      const id = nodes.length;
      nodes.push({kind: "edge", from: u, to: v, left: -1, right: -1, original_edge: i});
      const before = nodes.length;
      hot = insert(u, v, id); now = [u, v];
      emit(`辺 #${i}：${u} → ${v}`, nodes.length > before ? `同じ向きの辺 ${u} → ${v} がすでにあるので、並列の節 ${hot} にまとめます（left は前の節、right は今の辺）。` : `辺の節 ${id} を作ります。両端をキューに入れます。`);
    }
    for (let v = 0; v < n; v++) if (!used[v]) return finish(`nullopt：頂点 ${v} に辺がない`, "どの辺にも使われない頂点があると、二端子直並列グラフではありません。");
    for (let h = 0; h < queue.length; h++) {
      const v = queue[h];
      if (v === source || v === sink || removed[v] || inn[v].size !== 1 || out[v].size !== 1) continue;
      const [u, left] = [...inn[v].entries()][0], [w, right] = [...out[v].entries()][0];
      if (u === w) return finish(`nullopt：${u} → ${v} → ${u}`, "入る辺と出る辺の相手が同じ頂点なので、直列にまとめると自己ループになります。");
      const id = nodes.length;
      nodes.push({kind: "series", from: u, to: w, left, right, original_edge: -1});
      out[u].delete(v); inn[w].delete(v); inn[v].clear(); out[v].clear(); removed[v] = true;
      const before = nodes.length;
      hot = insert(u, w, id); now = [u, v, w];
      emit(`頂点 ${v} を直列にまとめる`, `${v} は入る辺も出る辺も 1 本（${u} → ${v} → ${w}）なので、直列の節 ${id} にして ${u} → ${w} の 1 本にします${nodes.length > before ? `。${u} → ${w} がすでにあったので、さらに並列の節 ${hot} にまとめます` : ""}。`);
    }
    hot = -1;
    for (let v = 0; v < n; v++) if (v !== source && v !== sink && !removed[v]) return finish(`nullopt：頂点 ${v} が残る`, "キューが空になっても、s・t 以外にまとめられない頂点が残りました。");
    if (inn[source].size || out[sink].size || out[source].size !== 1 || [...out[source].keys()][0] !== sink) return finish("nullopt：s → t の 1 本にならない", "s に入る辺か t から出る辺が残るか、s から t への 1 本にまとまりませんでした。");
    rootNode = out[source].get(sink); hot = rootNode; now = [source, sink];
    emit(`完了：根は節 ${rootNode}`, `s → t の 1 本にまとまりました。節 ${rootNode} が分解木の根です（節は ${nodes.length} 個）。各頂点は O(1) 回だけ処理します。`);
    return {steps, answers: {}, result: {root: rootNode, nodes: nodes.length}, raw: {root: rootNode, nodes}};
  }

  // ---- 最小辺被覆（minimum_edge_cover.hpp）------------------------------------------------------
  // combinatorial_optimization/general_matching.hpp（Edmonds の花。根ごとに BFS）。hook(kind, info) で途中を見せる
  function generalMatching(n, pairs, hook = () => {}) {
    const adjacency = range(0, n).map(() => []);
    for (const [u, v] of pairs) if (u !== v) { adjacency[u].push(v); adjacency[v].push(u); }
    const graph = range(0, n).map(() => []), stamp = Array(n).fill(-1);
    for (let v = 0; v < n; v++) for (const u of adjacency[v]) if (stamp[u] !== v) { stamp[u] = v; graph[v].push(u); }
    const mate = Array(n).fill(-1), parent = Array(n), base = Array(n), outer = Array(n), blossom = Array(n), ancestor = Array(n);
    let cardinality = 0, queue = [];
    const lca = (a, b) => {
      ancestor.fill(false);
      for (;;) { a = base[a]; ancestor[a] = true; if (mate[a] === -1) break; a = parent[mate[a]]; }
      for (;;) { b = base[b]; if (ancestor[b]) return b; b = parent[mate[b]]; }
    };
    const markPath = (v, common, child) => {
      while (base[v] !== common) { blossom[base[v]] = blossom[base[mate[v]]] = true; parent[v] = child; child = mate[v]; v = parent[mate[v]]; }
    };
    const search = rootV => {
      parent.fill(-1); for (let i = 0; i < n; i++) base[i] = i; outer.fill(false);
      queue = [rootV]; outer[rootV] = true;
      for (let head = 0; head < queue.length; head++) {
        const v = queue[head];
        for (let u of graph[v]) {
          if (base[v] === base[u] || mate[v] === u) continue;
          if (u === rootV || (mate[u] !== -1 && parent[mate[u]] !== -1)) {
            const common = lca(v, u);
            blossom.fill(false);
            markPath(v, common, u); markPath(u, common, v);
            const added = [];
            for (let i = 0; i < n; i++) if (blossom[base[i]]) { base[i] = common; if (!outer[i]) { outer[i] = true; queue.push(i); added.push(i); } }
            hook("blossom", {v, u, common, base: base.slice(), mate: mate.slice(), outer: outer.slice(), queue: queue.slice(), added});
          } else if (parent[u] === -1) {
            parent[u] = v;
            if (mate[u] === -1) return u;
            const w = mate[u];
            outer[w] = true; queue.push(w);
            hook("grow", {v, u, w, base: base.slice(), mate: mate.slice(), outer: outer.slice(), queue: queue.slice()});
          }
        }
      }
      return -1;
    };
    for (let r = 0; r < n; r++) if (mate[r] === -1) {
      let v = search(r);
      if (v === -1) { hook("fail", {root: r, mate: mate.slice(), outer: outer.slice()}); continue; }
      ++cardinality;
      const path = [];
      while (v !== -1) { const p = parent[v], next = p === -1 ? -1 : mate[p]; path.push(v); mate[v] = p; if (p !== -1) mate[p] = v; v = next; }
      hook("augment", {root: r, path, mate: mate.slice()});
    }
    return {cardinality, mate};
  }
  function minimumEdgeCover(input) {
    const kind = choice(input, "kind", ["general", "bipartite"], "グラフの種類");
    const g = readGraph(input, {maxN: 8, maxM: 12});
    const {n, edges} = g, adj = adjacency(g);
    let left = 0;
    if (kind === "general") edges.forEach(([u, v], i) => { if (u === v) fail(`辺の ${i + 1} 行目は自己ループです。辺被覆は自己ループのないグラフで求めます（C++ は invalid_argument を投げます）。`); });
    else {
      left = integer(input.left, 0, n, "左の頂点数 left ");
      edges.forEach(([u, v], i) => { if (!(u < left && v >= left)) fail(`辺の ${i + 1} 行目：二部グラフでは「左 u（0〜${left - 1}）右 v（${left}〜${n - 1}）」の順に書いてください。`); });
    }
    let mate = Array(n).fill(-1), selected = Array(n).fill(-1), answer = [], now = [], outer = Array(n).fill(false), phase = "graph";
    const {steps, emit} = recorder(() => ({
      state: {mate: vec(mate), "answer.size()": answer.length},
      panels: [graphPanel(phase === "cover" ? "辺被覆（太線）。点線はマッチングの辺" : "グラフ（太線はマッチング。太枠は探索中の外側の頂点）", g, {
        mark: phase === "cover" ? answer : edges.map(([u, v], id) => (mate[u] === v && edges.findIndex(([x, y]) => (x === u && y === v) || (x === v && y === u)) === id ? id : -1)).filter(id => id >= 0),
        dashed: phase === "cover" ? edges.map(([u, v], id) => (mate[u] === v && !answer.includes(id) ? id : -1)).filter(id => id >= 0) : [],
        classes: range(0, n).map(v => (phase !== "cover" && outer[v] ? "root" : "")), active: now, columns: kind === "bipartite" ? bipartiteColumns(left, n - left) : undefined,
        sub: phase === "cover" ? selected.map(id => (id >= 0 ? `#${id}` : "")) : undefined}),
        {title: "選んだ辺（answer の順）", strip: answer.map(id => `#${id}`), fresh: true, empty: "まだありません。"}],
    }));
    emit(kind === "general" ? "無向グラフ" : "二部グラフ", `すべての頂点をどれかの辺の端点にする、最少の本数の辺の集合を求めます。最大マッチング M を取り、残った頂点に 1 本ずつ辺を足すと、本数 n − |M| の最小辺被覆になります（Gallai の定理）。`);
    if (kind === "general") {
      const r = generalMatching(n, edges, (k, info) => {
        mate = info.mate; outer = info.outer || Array(n).fill(false);
        if (k === "grow") { now = [info.v, info.u, info.w]; emit(`木を伸ばす：${info.v} – ${info.u} = ${info.w}`, `外側の頂点 ${info.v} の隣 ${info.u} はマッチ済みなので、その相手 ${info.w} を外側にしてキューに入れます。`); }
        else if (k === "blossom") { now = [info.v, info.u, info.common]; emit(`花を縮める（底 ${info.common}）`, `外側どうしの ${info.v} – ${info.u} で奇閉路ができたので、閉路の頂点の base を ${info.common} にして 1 つの外側の頂点として扱います${info.added.length ? `（${list(info.added)} を新たに外側に）` : ""}。`); }
        else if (k === "augment") { now = info.path; outer = Array(n).fill(false); emit(`増加路：${info.path.join(" – ")}`, `根 ${info.root} から未マッチの頂点に届いたので、道の上のマッチングを入れ替えて 1 組増やします。`); }
        else { now = [info.root]; emit(`根 ${info.root}：増加路なし`, `根 ${info.root} からは未マッチの頂点に届きませんでした。`); }
      });
      mate = r.mate; outer = Array(n).fill(false); now = [];
      emit(`最大マッチング：${r.cardinality} 組`, "根 0, 1, … のうち未マッチのものから順に、花を縮めながら BFS で増加路を探しました。");
    } else {
      const m = Flow.hopcroftKarp(left, n - left, edges.map(([u, v]) => [u, v - left]));
      for (const [u, v] of m.pairs) { mate[u] = left + v; mate[left + v] = u; }
      emit(`最大マッチング：${m.cardinality} 組`, "二部グラフ版は bipartite_vertex_cover が求める Hopcroft–Karp の最大マッチングを使います。");
    }
    phase = "cover";
    edges.forEach(([u, v], id) => { if (mate[u] === v && selected[u] < 0) { selected[u] = selected[v] = id; answer.push(id); } });
    now = [];
    emit("マッチングの辺を入れる", `辺を番号順に見て、両端が組になっている辺（同じ 2 頂点の辺が複数あれば最初の 1 本）を入れます（${answer.length} 本）。頂点の下は、その頂点を覆う辺です。`);
    for (let v = 0; v < n; v++) if (selected[v] < 0) {
      if (!adj[v].length) {
        now = [v];
        emit(`nullopt：頂点 ${v} に辺がない`, "孤立点はどの辺でも覆えないので、辺被覆はありません。");
        return {steps, answers: {}, result: {result: "nullopt"}, raw: null};
      }
      const e = adj[v][0];
      selected[v] = selected[e.to] = e.id; answer.push(e.id); now = [v];
      emit(`頂点 ${v} を #${e.id} で覆う`, `まだ覆われていない頂点 ${v} に、隣接リストの最初の辺 #${e.id}（${v} – ${e.to}）を足します。`);
    }
    now = [];
    emit(`完了：${answer.length} 本`, `最小辺被覆の本数は 頂点数 − 最大マッチングの組数 = ${n} − ${n - answer.length} = ${answer.length} です。時間は最大マッチングの時間（一般グラフ O(V E)、二部グラフ O(E√V)）。`);
    return {steps, answers: {}, result: {edge_ids: vec(answer), size: answer.length}, raw: answer};
  }

  // ---- 次数列の判定と構成（degree_sequence.hpp。Erdős–Gallai と Havel–Hakimi）---------------
  function degreeSequence(input) {
    const degree = numbers(input, "degree", 8, -9, 9, "次数");
    const n = degree.length;
    let sorted = [], check = [], verdict = null, built = [], heap = [], now = [];
    const g = () => ({n, directed: false, edges: built.map(([u, v]) => [u, v])});
    const {steps, emit} = recorder(() => ({
      state: {...(verdict === null ? {} : {is_graphical: verdict ? "true" : "false"}), "edge_count()": built.length},
      panels: [graphPanel("作ったグラフ（頂点の下は残りの次数）", g(), {active: now,
        sub: range(0, n).map(v => { const h = heap.find(([, x]) => x === v); return verdict ? `残り ${h ? h[0] : 0}` : `次数 ${degree[v]}`; })}),
        ...(sorted.length ? [{title: "Erdős–Gallai の不等式（降順の d で、k = 1, 2, …）", columns: ["k", "左辺 d₁ + … + d_k", "右辺 k(k−1) + Σ min(d_i, k)", "成り立つ"], rows: check, hot: check.length ? [check.length - 1] : [], empty: "まだ調べていません。"}] : []),
        ...(heap.length ? [{title: "優先度付きキュー（残りの次数, 頂点。大きい順）", strip: heap.slice().sort(pairGreater).map(([d, v]) => `(${d}, ${v})`), fresh: true}] : [])],
    }));
    emit("次数列", `d = ${vec(degree)}。これを次数に持つ単純グラフがあるか（graphical か）を判定し、あれば 1 つ作ります。`);
    const fails = (why) => { verdict = false; emit("graphical でない", why); return {steps, answers: {}, result: {is_graphical: "false", realize: "nullopt"}, raw: {graphical: false, edges: null}}; };
    for (const d of degree) if (d < 0 || d >= n) return fails(`次数 ${d} は 0〜${n - 1} の外です。単純グラフの頂点の次数は 0 以上 n − 1 以下です。`);
    sorted = degree.slice().sort((x, y) => y - x);
    const sum = [0];
    for (let i = 0; i < n; i++) sum.push(sum[i] + sorted[i]);
    if (sum[n] % 2) return fails(`次数の和 ${sum[n]} が奇数です。辺 1 本で次数の和は 2 増えるので、和は偶数のはずです。`);
    emit("降順に並べる", `d を大きい順に並べ（${vec(sorted)}）、和 ${sum[n]} が偶数なのを確かめます。`);
    let j = n;
    for (let k = 1; k <= n; k++) {
      while (j > k && sorted[j - 1] < k) --j;
      j = Math.max(j, k);
      const rhs = k * (k - 1) + k * (j - k) + sum[n] - sum[j], ok = sum[k] <= rhs;
      check.push([String(k), String(sum[k]), String(rhs), ok ? "○" : "×"]);
      if (!ok) return fails(`k = ${k} で ${sum[k]} > ${rhs}。大きい方から k 頂点の次数は、その中の辺（高々 k(k−1)）と外への辺（各頂点 min(d, k) 本まで）でまかなえません。`);
    }
    verdict = true;
    emit("graphical：Havel–Hakimi で作る", `すべての k で不等式が成り立ちました（j は d_i ≥ k の境目で、O(n log n) で判定します）。続けて、残りの次数が最大の頂点を、次に大きい頂点たちとつないでいきます。`);
    const queue = new Heap(pairGreater);
    for (let v = 0; v < n; v++) if (degree[v]) queue.push([degree[v], v]);
    heap = queue.a.slice();
    while (queue.size) {
      const [d, v] = queue.pop(), changed = [], targets = [];
      for (let i = 0; i < d; i++) { const [x, u] = queue.pop(); built.push([v, u]); targets.push(u); if (x > 1) changed.push([x - 1, u]); }
      for (const e of changed) queue.push(e);
      heap = queue.a.slice(); now = [v, ...targets];
      emit(`(${d}, ${v}) を取り出す`, `残りの次数が最大の頂点 ${v}（同じなら番号の大きい方）を、キューの上から ${d} 個の頂点 ${list(targets)} と結びます。相手の残りの次数を 1 減らして戻します。`);
    }
    now = [];
    emit(`完了：辺 ${built.length} 本`, "キューが空になり、すべての頂点の次数が d と一致しました。");
    return {steps, answers: {}, result: {is_graphical: "true", edges: built.map(([u, v]) => `${u}-${v}`).join(" ") || "なし"}, raw: {graphical: true, edges: built}};
  }

  // ---- DAG の最大反鎖（dag_maximum_antichain.hpp。Dilworth と König）-----------------------
  function dagMaximumAntichain(input) {
    const g = readGraph(input, {directed: true, maxN: 7, maxM: 12});
    const {n, edges} = g, adj = adjacency(g);
    let reach = null, pairs = [], cover = null, antichain = [], chains = [], now = [], phase = "graph";
    const {steps, emit} = recorder(() => ({
      state: {...(cover ? {cardinality: cover.matching.cardinality, reachable_left: cover.reachable_left.map(x => (x ? 1 : 0)).join(""), reachable_right: cover.reachable_right.map(x => (x ? 1 : 0)).join("")} : {}),
        "antichain.size()": antichain.length, "chains.size()": chains.length},
      panels: [graphPanel(phase === "done" ? "DAG（太枠は反鎖。頂点の下は鎖の番号）" : "DAG", g, {active: now, classes: range(0, n).map(v => (antichain.includes(v) ? "root" : "")),
        sub: phase === "done" ? range(0, n).map(v => { const c = chains.findIndex(ch => ch.includes(v)); return c >= 0 ? `鎖 ${c}` : ""; }) : undefined}),
        ...(reach ? [{title: "到達できる組 u → v（u ≠ v）：比較できる組。この組を二部グラフの辺にする", columns: ["u", "届く v"], rows: range(0, n).map(u => [String(u), list(range(0, n).filter(v => v !== u && reach[u][v]))]), place: phase === "done" ? "details" : undefined}] : []),
        ...(cover ? [graphPanel("二部グラフ（左 u・右 v。太線は最大マッチング、太枠は最小頂点被覆）", {n: 2 * n, directed: true, edges: pairs.map(([u, v]) => [u, n + v])}, {label: () => "",
          columns: bipartiteColumns(n, n), labels: [...range(0, n).map(v => `L${v}`), ...range(0, n).map(v => `R${v}`)],
          mark: pairs.map(([u, v], i) => (cover.matching.left_match[u] === v ? i : -1)).filter(i => i >= 0),
          classes: [...range(0, n).map(u => (!cover.reachable_left[u] ? "root" : "")), ...range(0, n).map(v => (cover.reachable_right[v] ? "root" : ""))]})] : []),
        {title: "鎖（chains。続く頂点は届くが、隣り合うとは限らない）", columns: ["番号", "鎖"], rows: chains.map((c, i) => [String(i), c.join(" → ")]), empty: "まだありません。"}],
    }));
    emit("DAG", `頂点 ${n} 個、辺 ${edges.length} 本です。互いに届かない頂点の集合（反鎖）のうち最大のものと、頂点を覆う最少の鎖を同時に求めます（Dilworth の定理で大きさが等しい）。`);
    const order = topologicalOrder(g);
    reach = range(0, n).map(() => Array(n).fill(false));
    for (const v of order.slice().reverse()) { reach[v][v] = true; for (const e of adj[v]) for (let x = 0; x < n; x++) if (reach[e.to][x]) reach[v][x] = true; }
    for (let u = 0; u < n; u++) for (let v = 0; v < n; v++) if (u !== v && reach[u][v]) pairs.push([u, v]);
    emit(`到達できる組：${pairs.length} 組`, `トポロジカル順（${order.join(", ")}）の逆から、届く頂点の集合を後ろの頂点から集めます（推移閉包）。`);
    const matching = Flow.hopcroftKarp(n, n, pairs);
    const reachL = Array(n).fill(false), reachR = Array(n).fill(false), queue = [], left = range(0, n).map(() => []);
    for (const [u, v] of pairs) left[u].push(v);
    for (let u = 0; u < n; u++) if (matching.left_match[u] < 0) { reachL[u] = true; queue.push(u); }
    for (let i = 0; i < queue.length; i++) for (const v of left[queue[i]]) {
      if (reachR[v]) continue;
      reachR[v] = true;
      const u = matching.right_match[v];
      if (u >= 0 && !reachL[u]) { reachL[u] = true; queue.push(u); }
    }
    cover = {matching, reachable_left: reachL, reachable_right: reachR};
    emit(`最大マッチング ${matching.cardinality} 組と最小頂点被覆`, "比較できる組の二部グラフで最大マッチングを求め、未マッチの左から交互路で届く頂点を調べます（bipartite_vertex_cover）。届かない左と届く右が最小頂点被覆です。");
    phase = "done";
    for (let v = 0; v < n; v++) {
      if (reachL[v] && !reachR[v]) antichain.push(v);
      if (matching.right_match[v] >= 0) continue;
      const chain = [];
      for (let u = v; u >= 0; u = matching.left_match[u]) chain.push(u);
      chains.push(chain);
    }
    emit(`完了：反鎖 ${antichain.length} 個・鎖 ${chains.length} 本`, "左でも右でも被覆に入らない頂点 v（左は届き、右は届かない）が反鎖です。鎖は、右に相手のない頂点から left_match を次々にたどります。");
    return {steps, answers: {}, result: {antichain: set(antichain), chains: chains.map(c => c.join("→")).join(" / ") || "なし"}, raw: {antichain, chains}};
  }

  // ---- 一般の単純グラフの Δ+1 辺彩色（vizing_edge_coloring.hpp。KACTL の fan と交互路）-----------
  function vizingEdgeColoring(input) {
    const g = readGraph(input, {maxN: 7, maxM: 12, simple: "Vizing の辺彩色は単純グラフで行います（C++ は invalid_argument を投げます）。"});
    const {n, edges} = g, degree = Array(n).fill(0);
    for (const [u, v] of edges) { ++degree[u]; ++degree[v]; }
    const maxDegree = Math.max(0, ...degree), colors = maxDegree + 1;
    const adj = range(0, n).map(() => Array(colors).fill(-1)), free = Array(n).fill(0), fan = Array(n).fill(0), fanColor = Array(n + 1).fill(0);
    let hot = -1, now = [], done = 0;
    const colorOf = ([u, v]) => { const c = adj[u].indexOf(v); return c; };
    const {steps, emit} = recorder(() => ({
      state: {free: vec(free), colored: done},
      panels: [graphPanel(`辺の色（色は 0〜${colors - 1}。太線はいま塗る辺）`, g, {label: e => { const c = colorOf(e); return c >= 0 ? `色 ${c}` : ""; }, mark: hot >= 0 ? [hot] : [],
        dashed: edges.map((e, id) => (colorOf(e) < 0 ? id : -1)).filter(id => id >= 0), active: now, sub: free.map(c => `free ${c}`)}),
        {title: "adj[v][c]（頂点 v から色 c の辺でつながる頂点。−1 は空き）", columns: ["v", ...range(0, colors).map(c => `色 ${c}`)], rows: adj.map((row, v) => [String(v), ...row.map(String)]), place: "details"}],
    }));
    emit("単純グラフ", `最大次数 Δ = ${maxDegree} なので、Δ + 1 = ${colors} 色で辺を塗り分けます（Vizing の定理）。free[v] は v で使っていない最小の色です。点線はまだ塗っていない辺です。`);
    edges.forEach(([u0, v0], id) => {
      let u = u0, v = v0;
      fan[0] = v;
      const location = Array(colors).fill(0);
      let at = u, end = u, d, c = free[u], length = 0, i = 0;
      for (;;) { d = free[v]; if (location[d] || adj[u][d] < 0) break; v = adj[u][d]; location[d] = ++length; fanColor[length] = d; fan[length] = v; }
      hot = id; now = [u, ...fan.slice(0, length + 1)];
      emit(`辺 #${id}（${u0} – ${v0}）：fan を作る`, `c = free[${u}] = ${c}。${v0} から始め、d = free[v] の色の辺で ${u} につながる頂点へ進んで fan ${vec(fan.slice(0, length + 1))} を作ります。止まったときの d = ${d}。`);
      fanColor[location[d]] = c;
      let guard = 0, flipped = [];
      for (let cd = d; at >= 0; cd ^= c ^ d, at = adj[at][cd]) {
        if (++guard > 4 * n * colors + 8) fail("交互路の入れ替えが終わりませんでした。");
        end = at; flipped.push(at);
        const t = adj[at][cd]; adj[at][cd] = adj[at][cd ^ c ^ d]; adj[at][cd ^ c ^ d] = t;
      }
      now = flipped;
      emit(`色 ${c} と ${d} の交互路を入れ替える`, `${u} から色 ${d}・${c} を交互にたどる道（${flipped.join(" → ")}）の色を入れ替え、${u} で色 ${d} を空けます。`);
      const rotated = [];
      while (adj[fan[i]][d] >= 0) {
        const leftV = fan[i], rightV = fan[i + 1], color = fanColor[++i];
        adj[u][color] = leftV; adj[leftV][color] = u; adj[rightV][color] = -1; free[rightV] = color; rotated.push(leftV);
      }
      adj[u][d] = fan[i]; adj[fan[i]][d] = u;
      for (const vtx of [fan[0], u, end]) { free[vtx] = 0; while (adj[vtx][free[vtx]] >= 0) ++free[vtx]; }
      done = id + 1; hot = id; now = [u, fan[i]];
      emit(`fan を回して塗る：${u} – ${fan[i]} を色 ${d}`, `${rotated.length ? `fan の辺 ${rotated.map(x => `${u}–${x}`).join(", ")} の色を 1 つ先の辺へ送り、` : ""}${u} – ${fan[i]} を色 ${d} で塗ります。${list([fan[0], u, end].map(String))} の free を付け直します。`);
    });
    hot = -1; now = [];
    const color = edges.map(([u, v]) => { let k = 0; while (adj[u][k] !== v) ++k; return k; });
    const count = color.length ? Math.max(...color) + 1 : 0;
    emit(`完了：${count} 色`, `どの頂点でも同じ色の辺は 1 本だけです。使った色の数 color_count = ${count}（Δ か Δ + 1）。時間 O(VE)。`);
    return {steps, answers: {}, result: {max_degree: maxDegree, color_count: count, color: vec(color)}, raw: {max_degree: maxDegree, color_count: count, color}};
  }

  // ---- 最小費用の辺素・頂点素パス（min_cost_disjoint_paths.hpp）--------------------------------
  // combinatorial_optimization/min_cost_flow.hpp（ポテンシャル付き Dijkstra の逐次最短路。費用は非負なので初期ポテンシャルは 0）
  class MinCostFlow {
    constructor(n) { this.adj = range(0, n).map(() => []); this.arcs = []; this.potential = Array(n).fill(0); }
    addEdge(from, to, capacity, cost) {
      const id = this.arcs.length >> 1, arc = this.arcs.length;
      this.arcs.push({to, residual: capacity, cost}, {to: from, residual: 0, cost: -cost});
      this.adj[from].push(arc); this.adj[to].push(arc ^ 1);
      return id;
    }
    getEdge(id) { const a = this.arcs[2 * id], b = this.arcs[2 * id + 1]; return {from: b.to, to: a.to, capacity: a.residual + b.residual, flow: b.residual, cost: a.cost}; }
    flow(s, t, limit, onPath = () => {}) {
      const n = this.adj.length;
      let flow = 0, cost = 0;
      if (limit === 0) return {flow, cost};
      while (flow < limit) {
        const distance = Array(n).fill(null), previous = Array(n).fill(-1), queue = new Heap(pairLess);
        distance[s] = 0; queue.push([0, s]);
        while (queue.size) {
          const [value, v] = queue.pop();
          if (value !== distance[v]) continue;
          for (const id of this.adj[v]) {
            const e = this.arcs[id];
            if (!e.residual) continue;
            const reduced = e.cost + this.potential[v] - this.potential[e.to];
            if (reduced < 0) fail("ポテンシャルが壊れました（C++ は logic_error を投げます）。");
            const candidate = value + reduced;
            if (distance[e.to] === null || candidate < distance[e.to]) { distance[e.to] = candidate; previous[e.to] = id; queue.push([candidate, e.to]); }
          }
        }
        if (distance[t] === null) break;
        const next = this.potential.map((p, v) => (distance[v] === null ? p : p + distance[v]));
        let amount = limit - flow;
        const path = [];
        for (let v = t; v !== s; v = this.arcs[previous[v] ^ 1].to) { amount = Math.min(amount, this.arcs[previous[v]].residual); path.push(previous[v]); }
        const unit = next[t] - next[s];
        this.potential = next;
        for (const id of path) { this.arcs[id].residual -= amount; this.arcs[id ^ 1].residual += amount; }
        flow += amount; cost += amount * unit;
        onPath(path.reverse(), amount, unit, next.slice());
      }
      return {flow, cost};
    }
  }
  function minCostDisjointPaths(input) {
    const directed = choice(input, "directed", ["directed", "undirected"], "向き") === "directed", vertex = choice(input, "vertex_disjoint", ["edge", "vertex"], "共有しないもの") === "vertex";
    const g = readGraph(input, {directed, minN: 2, maxN: 6, maxM: 10, weight: {name: "費用", lo: 0, hi: 20, why: "負の費用は置けません（C++ は invalid_argument を投げます）。"}});
    const {n, edges} = g;
    const source = integer(input.source, -99, 99, "始点 s "), sink = integer(input.sink, -99, 99, "終点 t "), k = integer(input.k, -9, 4, "本数 k ");
    if (source < 0 || source >= n || sink < 0 || sink >= n || source === sink || k < 0) fail(`s と t は 0〜${n - 1} の別々の頂点、k は 0 以上にしてください（C++ は invalid_argument を投げます）。`);
    const flow = new MinCostFlow(2 * n), arcs = [];
    let remaining = null, total = null, paths = [], ids = [], now = [], hot = [], netHot = [], phase = "graph";
    const columns = Flow.layers(n, edges, source, sink);
    const {steps, emit} = recorder(() => ({
      state: {...(total ? {flow: total.flow, cost: total.cost} : {}), potential: vec(flow.potential), ...(remaining ? {remaining: vec(remaining)} : {}), "size()": paths.length},
      panels: [graphPanel(phase === "paths" ? "元のグラフ（太線は取り出したパスの辺）" : "元のグラフ（辺の文字は 番号:費用。s からの BFS の層ごとに列に並べる）", g, {label: weightLabel, mark: ids.flat(), active: now, activeEdges: hot, columns,
        labels: range(0, n).map(v => (v === source ? `${v} (s)` : v === sink ? `${v} (t)` : String(v)))}),
        ...(phase === "graph" ? [] : [graphPanel(`頂点を入口・出口に分けた網（文字は 流量/容量。縦の辺の容量は ${vertex ? "1（s・t 以外）" : `k = ${k}`}、費用 0）`, net(), {labels: range(0, 2 * n).map(x => `${x >> 1}${x & 1 ? "出" : "入"}`),
          columns: range(0, n).map(v => [2 * v, 2 * v + 1]), label: (e, i) => `${flow.getEdge(i).flow}/${flow.getEdge(i).capacity}`,
          mark: range(0, flow.arcs.length >> 1).filter(i => flow.getEdge(i).flow > 0), activeEdges: netHot, place: phase === "paths" ? "details" : undefined})]),
        {title: "パス（頂点の列と元の辺番号）", columns: ["番号", "paths", "edge_ids"], rows: paths.map((p, i) => [String(i), p.join(" → "), ids[i].map(id => `#${id}`).join(", ") || "—"]), hot: paths.length ? [paths.length - 1] : [], empty: "まだありません。"}],
    }));
    function net() { return {n: 2 * n, directed: true, edges: range(0, flow.arcs.length >> 1).map(i => { const e = flow.getEdge(i); return [e.from, e.to]; })}; }
    emit(directed ? "有向グラフ" : "無向グラフ", `s = ${source} から t = ${sink} へ、${vertex ? "頂点素（s・t 以外の頂点を共有しない）" : "辺素"}なパスをちょうど k = ${k} 本、費用の和が最小になるように選びます。`);
    if (!k) { emit("k = 0", "パスを選ばないので、費用 0 の空の答えを返します。"); return {steps, answers: {}, result: {cost: 0, paths: "なし"}, raw: {cost: 0, paths: [], edge_ids: []}}; }
    for (let v = 0; v < n; v++) flow.addEdge(2 * v, 2 * v + 1, vertex && v !== source && v !== sink ? 1 : k, 0);
    edges.forEach(([u, v, c], id) => {
      if (u === v) return;
      arcs.push({from: u, to: v, id, network: flow.addEdge(2 * u + 1, 2 * v, 1, c)});
      if (!directed) arcs.push({from: v, to: u, id, network: flow.addEdge(2 * v + 1, 2 * u, 1, c)});
    });
    phase = "network";
    emit("費用つきの網を作る", `頂点 v を v入 → v出（容量 ${vertex ? "1、s・t は k" : "k"}、費用 0）に分け、元の辺 u → v を u出 → v入（容量 1、費用はその辺の費用）${directed ? "" : "と逆向き"}にします。`);
    total = flow.flow(2 * source + 1, 2 * sink, k, (path, amount, unit) => {
      netHot = path.map(a => a >> 1);
      emit(`最短路に ${amount} 流す（1 あたり費用 ${unit}）`, "ポテンシャルで直した費用（非負）で Dijkstra を回し、最短路に流せるだけ流します。ポテンシャルに距離を足すので、次の Dijkstra でも費用は非負のままです。");
    });
    total = total || {flow: 0, cost: 0}; netHot = [];
    if (total.flow < k) {
      emit(`nullopt：${total.flow} 本しか流れない`, `k = ${k} 本の${vertex ? "頂点素" : "辺素"}パスはありません。`);
      return {steps, answers: {}, result: {result: "nullopt"}, raw: null};
    }
    remaining = arcs.map(a => flow.getEdge(a.network).flow);
    let cancelled = 0;
    if (!directed) for (let i = 0; i < arcs.length; i += 2) { const c = Math.min(remaining[i], remaining[i + 1]); remaining[i] -= c; remaining[i + 1] -= c; cancelled += c; }
    emit(`費用 ${total.cost} で ${k} 本流れた`, `${directed ? "" : cancelled ? `無向辺を両向きに流した ${cancelled} 組を打ち消します（費用が正なら最適解には現れません）。` : ""}流れを s から t への道に分けます。`);
    phase = "paths";
    const out = range(0, n).map(() => []);
    arcs.forEach((a, i) => out[a.from].push(i));
    for (let it = 0; it < k; it++) {
      const parent = Array(n).fill(-1), queue = [source];
      parent[source] = -2;
      for (let h = 0; h < queue.length && parent[sink] < 0; h++) for (const i of out[queue[h]]) if (remaining[i] && parent[arcs[i].to] === -1) { parent[arcs[i].to] = i; queue.push(arcs[i].to); }
      if (parent[sink] < 0) fail("流れをパスに分けられませんでした（C++ は logic_error を投げます）。");
      const path = [sink], pathIds = [];
      for (let v = sink; v !== source;) { const i = parent[v]; --remaining[i]; pathIds.push(arcs[i].id); v = arcs[i].from; path.push(v); }
      path.reverse(); pathIds.reverse();
      paths.push(path); ids.push(pathIds); now = path; hot = pathIds;
      emit(`パス ${it}：${path.join(" → ")}`, "流れの残る向きだけを BFS でたどって道を 1 本取り、流れを 1 減らします。");
    }
    now = []; hot = [];
    emit(`完了：費用 ${total.cost}`, `${k} 本のパスの費用の和が最小です。時間は k 回の Dijkstra で O(k E log V)。`);
    return {steps, answers: {}, result: {cost: total.cost, paths: paths.map(p => p.join("→")).join(" / ")}, raw: {cost: total.cost, paths, edge_ids: ids}};
  }

  const MODELS = {
    chromatic_polynomial: chromaticPolynomial, count_four_cycles: countFourCycles, steiner_tree: steinerTree, dag_minimum_path_cover: dagMinimumPathCover,
    disjoint_paths: disjointPaths, graph_isomorphism_filter: graphIsomorphismFilter, connected_graph_count: connectedGraphCount,
    strongly_connected_graph_count: stronglyConnectedGraphCount, euler_circuit_count: eulerCircuitCount, graph_isomorphism: graphIsomorphism,
    series_parallel_decomposition: seriesParallelDecomposition, minimum_edge_cover: minimumEdgeCover, degree_sequence: degreeSequence,
    dag_maximum_antichain: dagMaximumAntichain, vizing_edge_coloring: vizingEdgeColoring, min_cost_disjoint_paths: minCostDisjointPaths,
  };
  function run(id, input) {
    if (!Object.prototype.hasOwnProperty.call(MODELS, id)) fail(`未知の図解です：${id}`);
    return MODELS[id](input || {});
  }
  const api = {ids: Object.keys(MODELS), run, generalMatching, MinCostFlow, determinantMod};
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.GraphCombinatoricsVariants = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
