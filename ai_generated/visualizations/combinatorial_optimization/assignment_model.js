/* 組合せ最適化：割当問題（hungarian.hpp・assignment_problem.hpp）・一般グラフの最大マッチング（general_matching.hpp）・
 * 最小費用流（min_cost_flow.hpp）の 4 件。C++ と同じ順に計算し、手順を記録する。
 *   COAssign.run(id, input) → {steps, result, raw}
 * raw は C++ ドライバ（verify/combinatorial_optimization/visualization_driver.cpp）の 1 行と同じ並び。
 * 費用は BigInt。C++ の __int128 の途中計算は図の大きさではあふれないので、答えを long long に入れるとき（narrow）だけ範囲を確かめる。
 */
(function (root) {
  "use strict";
  const H = (typeof module !== "undefined" && module.exports) ? require("../number_theory_basic/modular_model.js").helpers : root.NTModular.helpers;
  const {fail, thrown, recorder, table, vars, strip, grid} = H;
  const range = n => Array.from({length: n}, (_, i) => i);
  const I64_MIN = -(1n << 63n), I64_MAX = (1n << 63n) - 1n;
  const narrow = (x, what) => (x < I64_MIN || x > I64_MAX ? thrown("overflow_error", `${what}が long long の範囲を超えます`) : x);

  // ---- 入力 ------------------------------------------------------------------------------------
  const INT = /^[-+]?\d+$/;
  function int64(s, name) {
    s = String(s).trim();
    if (!INT.test(s)) fail(`${name}は整数にしてください（「${s}」）。`);
    const x = BigInt(s.replace(/^\+/, ""));
    if (x < I64_MIN || x > I64_MAX) fail(`${name}は long long の範囲（−2^63〜2^63 − 1）の整数にしてください。`);
    return x;
  }
  function small(s, lo, hi, name) {
    s = String(s === undefined ? "" : s).trim();
    if (/[A-Za-z0-9_]$/.test(name)) name += " ";  // 「max_pivots は」のように英字の名前の後ろは空ける
    if (!INT.test(s)) fail(`${name}は整数にしてください。`);
    const x = Number(s);
    if (x < lo || x > hi) fail(`${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  const rowsOf = v => (Array.isArray(v) ? v.map(r => (Array.isArray(r) ? r : String(r).trim().split(/[\s,]+/))) : []);
  // 費用行列。x は禁止（その組は使えない）
  function matrixOf(input, maxRows, maxCols) {
    const rows = rowsOf(input.matrix);
    if (rows.length > maxRows) fail(`行は ${maxRows} 行までにしてください。`);
    const a = rows.map((r, i) => {
      if (r.length > maxCols) fail(`列は ${maxCols} 列までにしてください。`);
      return r.map((s, j) => (/^[xX]$/.test(String(s).trim()) ? null : int64(s, `${i} 行 ${j} 列の費用`)));
    });
    const m = a.length ? a[0].length : 0;
    if (a.some(r => r.length !== m)) thrown("invalid_argument", "行によって列の数が違います（ragged assignment matrix）");
    return {a, n: a.length, m};
  }
  const show = x => (x === null ? "×" : String(x));

  // ---- 割当（optimization_detail::solve_assignment）-----------------------------------------------
  function assignment(input, withObjective) {
    const {steps, emit} = recorder();
    const {a, n, m} = matrixOf(input, 5, 6);
    const objective = withObjective ? String(input.objective || "minimize") : "minimize";
    if (!["minimize", "maximize"].includes(objective)) fail("目的は minimize か maximize にしてください。");
    const maximize = objective === "maximize";
    const weight = (i, j) => (a[i][j] === null ? null : maximize ? -a[i][j] : a[i][j]);
    const u = Array(n + 1).fill(0n), v = Array(m + 1).fill(0n), matched = Array(m + 1).fill(0), previous = Array(m + 1).fill(0);
    const cell = (i, j) => (a[i][j] === null ? "×" : `${a[i][j]}（${weight(i, j) - u[i + 1] - v[j + 1]}）`);
    const pairs = () => range(m).filter(j => matched[j + 1]).map(j => [matched[j + 1] - 1, j]);
    const costGrid = (hot, title = "費用（括弧内は reduced cost = 費用 − u − v）") => grid(title, range(n).map(i => range(m).map(j => cell(i, j))),
      {rowLabels: range(n).map(i => `行 ${i}（u=${maximize ? -u[i + 1] : u[i + 1]}）`), colLabels: range(m).map(j => `列 ${j}（v=${maximize ? -v[j + 1] : v[j + 1]}）`), hot});
    const matchHot = () => pairs();
    const nullopt = why => {
      emit("割り当てられない（nullopt）", why, {result: "nullopt"}, [costGrid(matchHot())]);
      return {steps, result: {result: "nullopt"}, raw: ["nullopt"]};
    };
    emit("入力", `${n} 行 × ${m} 列。各行を別々の列へ 1 つずつ割り当て、費用の和を${maximize ? "最大" : "最小"}にします。× の組は使えません。` +
      (maximize ? "最大化は費用の符号を反転して最小化します（図の reduced cost は反転後の値）。" : ""), {rows: n, columns: m, objective},
      [grid("費用", a.map(r => r.map(show)), {rowLabels: range(n).map(i => `行 ${i}`), colLabels: range(m).map(j => `列 ${j}`)})]);
    if (n > m) return nullopt(`行（${n}）が列（${m}）より多いので、全部の行を別々の列へ割り当てられません。`);
    for (let i = 1; i <= n; ++i) {
      let minimum = null;
      for (let j = 0; j < m; ++j) { const x = weight(i - 1, j); if (x !== null && (minimum === null || x < minimum)) minimum = x; }
      if (minimum === null) return nullopt(`行 ${i - 1} の組がすべて × です。`);
      u[i] = minimum;
    }
    emit("行の最小値で u を初期化", "u[i] = 行 i の最小の費用、v = 0。どの組でも reduced cost ≥ 0 になります（負の費用でも成り立ちます）。", {u: u.slice(1).map(String)}, [costGrid([])]);
    for (let row = 1; row <= n; ++row) {
      matched[0] = row;
      let column = 0;
      const slack = Array(m + 1).fill(null), used = Array(m + 1).fill(false);
      do {
        used[column] = true;
        const i = matched[column];
        let next = -1, delta = null;
        for (let j = 1; j <= m; ++j) if (!used[j]) {
          const x = weight(i - 1, j - 1);
          if (x !== null) { const reduced = x - u[i] - v[j]; if (slack[j] === null || reduced < slack[j]) { slack[j] = reduced; previous[j] = column; } }
          if (slack[j] !== null && (delta === null || slack[j] < delta)) { delta = slack[j]; next = j; }
        }
        const slackPanel = () => table("列ごとの slack（訪れた行からの最小の reduced cost）", ["列", "訪れた", "slack", "どこから"],
          range(m).map(j => [j, used[j + 1] ? "済" : "", slack[j + 1] === null ? "∞" : String(slack[j + 1]), used[j + 1] || slack[j + 1] === null ? "" : previous[j + 1] ? `列 ${previous[j + 1] - 1} の相手` : `行 ${row - 1}`]),
          {hot: next > 0 ? [next - 1] : []});
        if (delta === null) {
          emit(`行 ${i - 1} から先へ進めない`, "訪れていない列への組がすべて × です。", {row: i - 1}, [costGrid([]), slackPanel()], row - 1);
          return nullopt(`行 ${row - 1} を割り当てる交互路がありません。`);
        }
        emit(`行 ${i - 1} を調べて slack を更新`, `訪れていない列のうち slack が最小の列 ${next - 1}（Δ = ${delta}）へ進みます。× の組では slack を更新しませんが、前の行からの slack は残ります。`,
          {row: i - 1, delta: String(delta), next: next - 1}, [costGrid([[matched[previous[next]] - 1, next - 1]]), slackPanel()], row - 1);
        for (let j = 0; j <= m; ++j) {
          if (used[j]) { u[matched[j]] += delta; v[j] -= delta; } else if (slack[j] !== null) slack[j] -= delta;
        }
        column = next;
        if (delta) emit(`potential を Δ = ${delta} だけ動かす`, "訪れた行の u に Δ を足し、訪れた列の v から Δ を引きます。選んだ列への reduced cost が 0 になり、割り当て済みの組は 0 のままです。",
          {delta: String(delta)}, [costGrid([]), slackPanel()], row - 1);
      } while (matched[column]);
      const path = [];
      do { const parent = previous[column]; matched[column] = matched[parent]; path.push([matched[column] - 1, column - 1]); column = parent; } while (column);
      emit(`行 ${row - 1} を割り当てる`, `空いている列に着いたので、たどった交互路に沿って割り当てを付け替えます（${path.map(([r, c]) => `行 ${r}→列 ${c}`).join("、")}）。`,
        {assigned: pairs().length}, [costGrid(path)], row - 1);
    }
    const rowToColumn = Array(n).fill(-1), columnToRow = Array(m).fill(-1);
    for (let j = 1; j <= m; ++j) if (matched[j]) { rowToColumn[matched[j] - 1] = j - 1; columnToRow[j - 1] = matched[j] - 1; }
    const total = narrow(range(n).reduce((s, i) => s + a[i][rowToColumn[i]], 0n), "費用の和");
    const rowPotential = u.slice(1).map(x => (maximize ? -x : x)), columnPotential = v.slice(1).map(x => (maximize ? -x : x));
    emit("答え", `費用の和 = ${total}。u・v は双対の解で、割り当てた組では費用 = u + v、ほかの組では${maximize ? "費用 ≤ u + v" : "費用 ≥ u + v"}です。`,
      {cost: String(total)}, [costGrid(pairs(), "割り当て（括弧内は reduced cost）"),
        table("答え", ["行", "列", "費用"], range(n).map(i => [i, rowToColumn[i], String(a[i][rowToColumn[i]])]))]);
    const result = {cost: String(total), row_to_column: rowToColumn.join(" "), column_to_row: columnToRow.join(" "),
      row_potential: rowPotential.join(" "), column_potential: columnPotential.join(" ")};
    return {steps, result, raw: [String(total), "|", ...rowToColumn, "|", ...columnToRow, "|", ...rowPotential.map(String), "|", ...columnPotential.map(String)]};
  }

  // ---- 一般グラフの最大マッチング（GeneralMatching::maximum_matching）-------------------------------
  function edgeList(input, n, width, max, name) {
    const rows = rowsOf(input.edges);
    if (rows.length > max) fail(`辺は ${max} 本までにしてください。`);
    return rows.map((r, k) => {
      if (r.length !== width) fail(`${k + 1} 本目の辺は${name}の ${width} 個の数で書いてください。`);
      return r;
    });
  }
  function matching(input) {
    const {steps, emit} = recorder();
    const n = small(input.n, 0, 12, "頂点数");
    const edges = edgeList(input, n, 2, 24, "「u v」").map((r, k) => r.map(s => {
      const x = small(s, -1e9, 1e9, `${k + 1} 本目の辺の端点`);
      if (x < 0 || x >= n) thrown("out_of_range", `${k + 1} 本目の辺の端点 ${x} が頂点の範囲 0〜${n - 1} の外です`);
      return x;
    }));
    const adjacency = range(n).map(() => []);
    for (const [u, v] of edges) if (u !== v) { adjacency[u].push(v); adjacency[v].push(u); }
    const graph = range(n).map(() => []), stamp = Array(n).fill(-1);
    for (let v = 0; v < n; ++v) for (const u of adjacency[v]) if (stamp[u] !== v) { stamp[u] = v; graph[v].push(u); }
    const mate = Array(n).fill(-1), parent = Array(n).fill(-1), base = range(n), outer = Array(n).fill(false);
    let cardinality = 0;
    const simple = [];
    for (let v = 0; v < n; ++v) for (const u of graph[v]) if (v < u) simple.push([v, u]);
    const picture = (title, hotEdges = [], active = []) => ({title, graph: {n, directed: false,
      edges: simple.map(([a, b]) => [a, b, "", mate[a] === b ? "changed" : ""]),
      activeEdges: simple.map(([a, b], i) => (hotEdges.some(([x, y]) => (x === a && y === b) || (x === b && y === a)) ? i : -1)).filter(i => i >= 0),
      active, sub: range(n).map(v => (base[v] !== v ? `base ${base[v]}` : outer[v] ? "外側" : parent[v] >= 0 ? "内側" : "")),
      classes: range(n).map(v => (mate[v] >= 0 ? "done" : ""))}});
    const state = () => ({cardinality, mate: mate.join(" ")});
    emit("入力", `${n} 頂点・${edges.length} 本の辺（自己ループは無視し、同じ組の辺は 1 本にまとめます）。太い辺がマッチングです。`, state(), [picture("グラフ")]);
    const lca = (a, b) => {
      const ancestor = Array(n).fill(false);
      for (;;) { a = base[a]; ancestor[a] = true; if (mate[a] === -1) break; a = parent[mate[a]]; }
      for (;;) { b = base[b]; if (ancestor[b]) return b; b = parent[mate[b]]; }
    };
    let blossom = Array(n).fill(false);
    const markPath = (v, common, child) => {
      while (base[v] !== common) { blossom[base[v]] = blossom[base[mate[v]]] = true; parent[v] = child; child = mate[v]; v = parent[mate[v]]; }
    };
    const search = (root, op) => {
      parent.fill(-1); for (let i = 0; i < n; ++i) base[i] = i; outer.fill(false);
      const queue = [root]; outer[root] = true;
      emit(`自由な頂点 ${root} から交互木を作る`, "幅優先で、外側の頂点からマッチしていない辺をたどり、相手がマッチ済みならその相手を外側に加えます。", {...state(), root}, [picture("交互木", [], [root])], op);
      for (let head = 0; head < queue.length; ++head) {
        const v = queue[head];
        for (let u of graph[v]) {
          if (base[v] === base[u] || mate[v] === u) continue;
          if (u === root || (mate[u] !== -1 && parent[mate[u]] !== -1)) {
            const common = lca(v, u);
            blossom = Array(n).fill(false);
            markPath(v, common, u); markPath(u, common, v);
            const joined = [];
            for (let i = 0; i < n; ++i) if (blossom[base[i]]) { base[i] = common; if (!outer[i]) { outer[i] = true; queue.push(i); joined.push(i); } }
            emit(`辺 ${v}–${u} で奇閉路（blossom）を縮約`, `外側どうしを結ぶ辺なので奇数長の閉路ができます。閉路の頂点を base ${common} にまとめ、内側だった頂点${joined.length ? ` ${joined.join("・")}` : ""}も外側として探索を続けます。`,
              {...state(), root, base: common}, [picture("交互木", [[v, u]], [v, u])], op);
          } else if (parent[u] === -1) {
            parent[u] = v;
            if (mate[u] === -1) {
              emit(`自由な頂点 ${u} に着いた`, `辺 ${v}–${u} でマッチしていない頂点に着いたので、増加路が見つかりました。`, {...state(), root}, [picture("交互木", [[v, u]], [u])], op);
              return u;
            }
            const w = mate[u];
            outer[w] = true; queue.push(w);
            emit(`辺 ${v}–${u} で木を伸ばす`, `${u} はマッチ済みなので内側にし、その相手 ${w} を外側に加えます。`, {...state(), root}, [picture("交互木", [[v, u], [u, w]], [u, w])], op);
          }
        }
      }
      return -1;
    };
    let op = 0;
    for (let root = 0; root < n; ++root) if (mate[root] === -1) {
      let v = search(root, op);
      if (v === -1) {
        emit(`頂点 ${root} からの増加路はない`, "外側の頂点をすべて調べても自由な頂点に着きませんでした。", {...state(), root}, [picture("交互木", [], [root])], op++);
        continue;
      }
      ++cardinality;
      const path = [];
      while (v !== -1) {
        const p = parent[v], next = p === -1 ? -1 : mate[p];
        mate[v] = p; if (p !== -1) { mate[p] = v; path.push([v, p]); }
        v = next;
      }
      emit(`増加路を反転（マッチング ${cardinality} 組）`, `parent をたどり、路上のマッチする辺としない辺を入れ替えます（${path.map(([a, b]) => `${Math.min(a, b)}–${Math.max(a, b)}`).join("、")} をマッチ）。縮約は元の頂点で戻されています。`,
        state(), [picture("グラフ", path)], op++);
    }
    const pairs = range(n).filter(v => mate[v] > v).map(v => [v, mate[v]]);
    for (let i = 0; i < n; ++i) { base[i] = i; parent[i] = -1; outer[i] = false; }
    emit("答え", `最大マッチングは ${cardinality} 組：${pairs.map(([a, b]) => `${a}–${b}`).join("、") || "なし"}。`, state(), [picture("最大マッチング")]);
    return {steps, result: {cardinality: String(cardinality), pairs: pairs.map(([a, b]) => `${a}–${b}`).join(" ") || "なし", mate: mate.join(" ")},
      raw: [cardinality, "|", ...mate]};
  }

  // ---- 最小費用流（MinCostFlow）------------------------------------------------------------------
  function flow(input) {
    const {steps, emit} = recorder();
    const n = small(input.n, 0, 10, "頂点数");
    const vertex = (s, what) => {
      const x = small(s, -1e9, 1e9, what);
      if (x < 0 || x >= n) thrown("out_of_range", `${what} ${x} が頂点の範囲の外です`);
      return x;
    };
    const edges = edgeList(input, n, 4, 16, "「from to 容量 費用」").map((r, k) => {
      const from = vertex(r[0], `${k + 1} 本目の辺の始点`), to = vertex(r[1], `${k + 1} 本目の辺の終点`);
      const capacity = int64(r[2], `${k + 1} 本目の辺の容量`), cost = int64(r[3], `${k + 1} 本目の辺の費用`);
      if (capacity < 0n) thrown("invalid_argument", `${k + 1} 本目の辺の容量が負です`);
      return {from, to, capacity, cost};
    });
    const method = String(input.method || "flow");
    if (!["flow", "slope"].includes(method)) fail("呼び出しは flow か slope にしてください。");
    const source = vertex(input.source, "始点 s"), sink = vertex(input.sink, "終点 t");
    const limitText = String(input.limit === undefined ? "" : input.limit).trim();
    const limit = limitText === "" ? I64_MAX : int64(limitText, "流量の上限");
    if (source === sink || limit < 0n) thrown("invalid_argument", source === sink ? "始点と終点が同じです" : "流量の上限が負です");
    const arcs = [], adjacency = range(n).map(() => []);
    for (const e of edges) {
      const id = arcs.length;
      arcs.push({to: e.to, residual: e.capacity, cost: e.cost}, {to: e.from, residual: 0n, cost: -e.cost});
      adjacency[e.from].push(id); adjacency[e.to].push(id ^ 1);
    }
    let potential = Array(n).fill(0n), sent = 0n, total = 0n;
    const points = [[0n, 0n]];
    let lastCost = null;
    const flowOf = i => arcs[2 * i + 1].residual;
    const columns = n <= 2 ? null : [[source], range(n).filter(v => v !== source && v !== sink), [sink]];
    const picture = (title, hot = [], dist = null) => ({title, graph: {n, directed: true, columns,
      edges: [...edges.map((e, i) => [e.from, e.to, `${flowOf(i)}/${e.capacity}・${e.cost}`, flowOf(i) > 0n ? "changed" : ""]),
        ...edges.map((e, i) => [e.to, e.from, `${flowOf(i)}・${-e.cost}`, flowOf(i) > 0n && hot.includes(2 * i + 1) ? "dashed" : "hidden"])],
      activeEdges: hot.map(id => (id & 1 ? edges.length + (id >> 1) : id >> 1)),
      sub: range(n).map(v => (dist ? `d=${dist[v] === null ? "∞" : dist[v]}` : `h=${potential[v]}`)),
      labels: range(n).map(v => (v === source ? `${v} (s)` : v === sink ? `${v} (t)` : String(v)))}});
    const state = () => ({flow: String(sent), cost: String(total)});
    emit("入力", `始点 ${source} から終点 ${sink} へ、上限 ${limitText === "" ? "なし（既定は Cap の最大値）" : limit} まで流します。辺の文字は「流量/容量・費用」です。`, state(), [picture("ネットワーク")]);
    const finish = status => {
      const lines = edges.map((e, i) => [i, `${e.from}→${e.to}`, String(flowOf(i)), String(e.capacity), String(e.cost)]);
      emit("答え", method === "slope" ? `折れ線の点（流量, 費用）：${points.map(([f, c]) => `(${f}, ${c})`).join(" ")}。傾きが同じ増加はまとめます。`
        : `流量 ${sent}、費用 ${total}。${status}`, state(), [picture("流し終えたネットワーク"), table("辺の流量（get_edge）", ["辺", "向き", "流量", "容量", "費用"], lines)]);
      const result = method === "slope" ? {slope: points.map(([f, c]) => `${f}:${c}`).join(" "), flow: String(sent), cost: String(total)} : {flow: String(sent), cost: String(total)};
      result.edge_flows = edges.map((_, i) => String(flowOf(i))).join(" ");
      return {steps, result, raw: [method === "slope" ? points.map(([f, c]) => `${f}:${c}`).join(" ") : `${sent} ${total}`, "|", ...edges.map((_, i) => String(flowOf(i)))]};
    };
    if (limit === 0n) return finish("上限が 0 なので何もしません（負の閉路も調べません）。");
    if (arcs.some(e => e.residual > 0n && e.cost < 0n)) {
      const next = Array(n).fill(0n);
      for (let pass = 0; pass < n; ++pass) {
        let changed = false;
        for (let v = 0; v < n; ++v) for (const id of adjacency[v]) {
          const e = arcs[id];
          if (e.residual === 0n) continue;
          const candidate = next[v] + e.cost;
          if (candidate < next[e.to]) { next[e.to] = candidate; changed = true; }
        }
        potential = next.slice();
        emit(`負の費用があるので Bellman–Ford（${pass + 1} 回目）`, "費用 0 の仮想の始点から全頂点への最短距離を potential h にします（つながっていない部分も含みます）。", state(), [picture("初期の potential")]);
        if (!changed) break;
        if (pass === n - 1) thrown("domain_error", "残余ネットワークに負の閉路があります（negative residual cycle）");
      }
    }
    for (let round = 0; sent < limit; ++round) {
      const distance = Array(n).fill(null), previous = Array(n).fill(-1), queue = [[0n, source]];
      distance[source] = 0n;
      while (queue.length) {
        let best = 0;
        for (let k = 1; k < queue.length; ++k) if (queue[k][0] < queue[best][0] || (queue[k][0] === queue[best][0] && queue[k][1] < queue[best][1])) best = k;
        const [value, v] = queue.splice(best, 1)[0];
        if (value !== distance[v]) continue;
        for (const id of adjacency[v]) {
          const e = arcs[id];
          if (e.residual === 0n) continue;
          const reduced = e.cost + potential[v] - potential[e.to];
          if (reduced < 0n) thrown("logic_error", "potential が不正です");
          const candidate = value + reduced;
          if (distance[e.to] === null || candidate < distance[e.to]) { distance[e.to] = candidate; previous[e.to] = id; queue.push([candidate, e.to]); }
        }
      }
      if (distance[sink] === null) {
        emit("これ以上流せない", `残余ネットワークに ${source} から ${sink} への路がありません。`, state(), [picture("残余ネットワーク", [], distance)], round);
        break;
      }
      const next = potential.map((h, v) => (distance[v] === null ? h : h + distance[v]));
      let amount = limit - sent;
      const path = [];
      for (let v = sink; v !== source; v = arcs[previous[v] ^ 1].to) { path.push(previous[v]); if (arcs[previous[v]].residual < amount) amount = arcs[previous[v]].residual; }
      const unit = next[sink] - next[source];
      const newTotal = narrow(total + amount * unit, "費用の和");
      emit(`Dijkstra で最短路（reduced cost ≥ 0）`, `reduced cost = 費用 + h[from] − h[to] は負になりません。最短路の 1 単位あたりの費用は ${unit}、流せる量は ${amount} です。` +
        (path.some(id => id & 1) ? "逆辺（点線）を通る部分は、前に流した量を戻します。" : ""), {...state(), unit: String(unit), amount: String(amount)}, [picture("残余ネットワークの最短路", path, distance)], round);
      potential = next;
      for (const id of path) { arcs[id].residual -= amount; arcs[id ^ 1].residual += amount; }
      sent += amount; total = newTotal;
      if (lastCost !== null && lastCost === unit) points.pop();
      points.push([sent, total]); lastCost = unit;
      emit(`${amount} 流す（流量 ${sent}、費用 ${total}）`, "路の辺の残りの容量を減らし、逆辺を増やします。potential は h + 距離に更新します。", state(), [picture("ネットワーク", path)], round);
    }
    return finish(sent === limit ? "上限まで流せました。" : "上限より少ない量で止まりました。");
  }

  const MODELS = {hungarian: i => assignment(i, false), assignment_problem: i => assignment(i, true), general_matching: matching, min_cost_flow: flow};
  const api = {MODES: Object.keys(MODELS), run(id, input) {
    if (!MODELS[id]) fail(`未知の図解 ${id} です。`);
    return MODELS[id](input || {});
  }, int64, small, rowsOf, narrow};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.COAssign = api;
})(typeof window !== "undefined" ? window : globalThis);
