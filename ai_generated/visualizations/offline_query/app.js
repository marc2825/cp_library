/* オフラインクエリ・二次元データ構造（offline_query）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * Mo・並列二分探索・Sweep Line・CDQ の 4 件は model.js（OfflineQueryModel）の手順を共通の枠に載せ、
 * 残りの 15 件は variants_model.js（OfflineQueryVariants）の計算モデルを使う。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, OfflineQueryModel, OfflineQueryVariants */
(function () {
  "use strict";
  const F = Figures, M = OfflineQueryModel, VM = OfflineQueryVariants, LEGEND = F.LEGEND;
  const docs = name => `../../docs/offline_query/${name}.md`, code = name => `../../offline_query/${name}.hpp`;
  const fail = message => { throw new Error(message); };
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  function integer(x, lo, hi, name) {
    if (!Number.isInteger(x) || x < lo || x > hi) fail(`${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  function numbers(list, name, max, abs) {
    if (!Array.isArray(list) || list.length > max || list.some(x => !Number.isInteger(x) || Math.abs(x) > abs)) fail(`${name}は −${abs}〜${abs} の整数を 0〜${max} 個入れてください。`);
    return list.slice();
  }
  function rows(list, name, width, max, check) {
    if (!Array.isArray(list) || list.length > max) fail(`${name}は 0〜${max} 行にしてください。`);
    return list.map((row, i) => {
      if (!Array.isArray(row) || row.length !== width || row.some(x => !Number.isInteger(x))) fail(`${name}の ${i + 1} 行目は整数を ${width} 個にしてください。`);
      check(row, `${name}の ${i + 1} 行目：`);
      return row.slice();
    });
  }
  // 操作列（Mo・CDQ はためてから最後にまとめて処理する）
  function opsOf(ops, max, handlers) {
    if (!Array.isArray(ops)) fail("操作列は配列で指定してください。");
    if (ops.length > max) fail(`操作は ${max} 個までにしてください。`);
    return ops.map((op, k) => {
      if (!Array.isArray(op) || !handlers[op[0]]) fail(`${k + 1} 番目の操作「${Array.isArray(op) ? op[0] : op}」は使えません。使える操作：${Object.keys(handlers).join("、")}`);
      try { return handlers[op[0]](...op.slice(1)); }
      catch (error) { throw new Error(`${k + 1} 番目の操作（${op.join(" ")}）：${error.message}`); }
    });
  }
  // y を圧縮した BIT（Fenwick Tree）の段。bit[i] は圧縮した y の [i − lowbit(i), i) の重みの和
  function bitLevels(title, ys, bit, active = []) {
    const n = ys.length, out = [];
    for (let k = 0; 1 << k <= n; k++) {
      const row = [];
      for (let i = 1 << k; i <= n; i += 1 << (k + 1)) row.push({start: i - (1 << k), span: 1 << k, range: `bit[${i}]`, value: bit[i], state: active.includes(i) ? "now" : ""});
      out.push(row);
    }
    return {title, levels: {cols: Math.max(1, n), rows: out}, empty: "点がないので BIT は空です。"};
  }
  const rect = q => `[${q[0]}, ${q[2]}) × [${q[1]}, ${q[3]})`;

  // ---- Mo（model.js）：区間の両端を 1 つずつ動かす ---------------------------------------
  function moRun(input) {
    const a = numbers(input.values || [], "配列 a ", 16, 999), n = a.length;
    const block = input.block === undefined || input.block === "" ? 0 : integer(input.block, 0, 16, "ブロック幅（0 は自動） ");
    const queries = opsOf(input.ops || [], 10, {add_query(l, r) {
      integer(l, 0, n, "左端 l "); integer(r, 0, n, "右端 r ");
      if (l > r) fail(`l ≤ r にしてください（l = ${l}、r = ${r}）。`);
      return [l, r];
    }});
    const {frames, answers} = M.trace("mo", {array: a, queries, width: block});
    const width = frames[0].width, order = frames[0].order;
    const panels = (s, shown) => {
      const values = [...new Set(a)].sort((x, y) => x - y);
      return {state: {"[l, r)": `[${s.l}, ${s.r})`, "異なる値の個数": s.distinct, "block_size": width},
        panels: [
          {title: "配列 a（灰色は区間 [l, r) の外）", strip: a.map(String), labels: range(0, n).map(i => `a[${i}]`), hot: s.activePoint >= 0 ? [s.activePoint] : [],
            states: range(0, n).map(i => (i < s.l || i >= s.r ? "outside" : "")), empty: "配列が空です。"},
          {title: "値ごとの個数 count（0 ↔ 1 の変化で種類数が増減）", strip: values.map(v => String(s.frequency[v] || 0)), labels: values.map(v => `値 ${v}`),
            hot: s.activePoint >= 0 ? [values.indexOf(a[s.activePoint])] : []},
          {title: `query_order()（l / ${width} のブロック順。奇数ブロックは r の降順）`, columns: ["順", "問い合わせ", "[l, r)", "ブロック", "答え"],
            rows: (shown ? order : []).map((id, i) => [i + 1, `Q${id}`, `[${queries[id][0]}, ${queries[id][1]})`, Math.floor(queries[id][0] / width), s.answers[id] ?? "—"]),
            hot: s.activeId >= 0 ? [order.indexOf(s.activeId)] : []},
        ]};
    };
    const steps = [{title: `Mo(${n})`, detail: "問い合わせを記録してから run でまとめて答えます。図は区間の異なる値の個数を数えます（C++ の使用例と同じ）。", op: -1, ...panels(frames[0], false)}];
    queries.forEach(([l, r], k) => steps.push({title: `add_query(${l}, ${r}) = ${k}`, detail: "区間を記録するだけで、まだ計算しません。", op: k, ...panels(frames[0], false)}));
    const at = queries.length - 1;
    frames.forEach((f, i) => steps.push({title: i ? f.title : `query_order(${block})：ブロック幅 ${width}`, detail: f.detail, line: f.line, op: at, ...panels(f, true)}));
    return {steps, answers: Object.fromEntries(answers.map((x, k) => [k, x]))};
  }

  // ---- 並列二分探索（model.js）：mid が同じ問い合わせを 1 回の走査で判定 --------------------
  function pbsRun(input) {
    const n = integer(input.n, 1, 10, "頂点数 n ");
    const vertex = (row, where) => row.forEach(v => integer(v, 0, n - 1, `${where}頂点 `));
    const edges = rows(input.edges || [], "辺（更新）", 2, 16, vertex), queries = rows(input.queries || [], "問い合わせ", 2, 10, vertex);
    const {frames, answers} = M.trace("pbs", {n, edges, queries});
    const steps = frames.map(s => {
      const g = Array.from({length: n}, () => []);
      for (const [u, v] of edges.slice(0, s.t)) { g[u].push(v); g[v].push(u); }
      const label = Array(n).fill(-1);
      for (let v = 0; v < n; v++) if (label[v] < 0) { const stack = [v]; label[v] = v; while (stack.length) for (const w of g[stack.pop()]) if (label[w] < 0) { label[w] = v; stack.push(w); } }
      return {title: s.title, detail: s.detail, op: 0, state: {"ラウンド": s.round, "適用した更新の数 t": s.t},
        panels: [
          {title: "各問い合わせの探索範囲 (low, high] と、このラウンドの mid", columns: ["問い合わせ", "頂点 u v", "low", "mid", "high"],
            rows: queries.map((q, i) => [`Q${i}`, q.join(" "), s.low[i], s.mid[i] ?? "—", s.high[i]]), hot: s.activeId >= 0 ? [s.activeId] : []},
          {title: "更新の列 apply(i)（灰色はまだ適用していない）", strip: edges.map(([u, v]) => `${u}−${v}`), labels: range(0, edges.length).map(i => `apply(${i})`),
            states: range(0, edges.length).map(i => (i < s.t ? "" : "outside")), hot: s.title.startsWith("apply") ? [s.t - 1] : [], empty: "更新がありません。"},
          {title: `最初の ${s.t} 本の辺を足したグラフ（下は連結成分の最小の頂点）`, graph: {n, edges: edges.slice(0, s.t).map(([u, v]) => [u, v]), undirected: true,
            sub: label.map(x => `成分 ${x}`), active: s.activeId >= 0 ? queries[s.activeId] : []}},
        ]};
    });
    return {steps, answers: {}, result: {answers}};
  }

  // ---- Sweep Line と CDQ（model.js）：平面の点と長方形 -----------------------------------
  function planePanel(title, s, {slab = null, query = null}) {
    return {title, plane: {points: s.points.map(([x, y, w], i) => ({x, y, label: `P${i}`, sub: `w=${w}`, state: i === s.activePoint ? "now" : ""})),
      rects: [...(query ? [{l: query[0], d: query[1], r: query[2], u: query[3], label: `Q${s.activeId}`, state: "dashed"}] : []), ...(slab ? [{...slab, state: "now"}] : [])],
      lines: s.cursor === null || s.cursor === undefined ? [] : [{x: s.cursor, label: `x = ${s.cursor}`}]}};
  }
  function bitPanels(s) {
    const y = s.activePoint >= 0 ? s.ys.indexOf(s.points[s.activePoint][1]) : -1, path = [];
    if (y >= 0) for (let i = y + 1; i <= s.ys.length; i += i & -i) path.push(i);
    return [
      {title: "y ごとの重み（y を圧縮。BIT の元の配列）", strip: s.frequency.map(String), labels: s.ys.map(v => `y=${v}`), hot: y >= 0 ? [y] : [], empty: "点がないので空です。"},
      bitLevels("BIT（Fenwick Tree）：bit[i] は圧縮した y の [i − lowbit(i), i) の重みの和", s.ys, s.bit, path),
    ];
  }
  function sweepRun(input) {
    const coord = (row, where) => row.forEach(v => integer(v, -99, 99, `${where}値 `));
    const points = rows(input.points || [], "点", 3, 14, coord), rects = rows(input.rects || [], "長方形", 4, 8, coord);
    const {frames, answers} = M.trace("sweep", {points, queries: rects});
    const steps = frames.map(s => {
      const query = s.activeId >= 0 ? rects[s.activeId] : null, slab = query && s.range ? {l: null, d: s.range[1], r: s.range[0], u: s.range[3]} : null;
      return {title: s.title, detail: s.detail, op: 0, state: {"走査線 x": s.cursor ?? "—", "BIT に入れた点": s.activePoints.length},
        panels: [
          planePanel("点（下は重み）と走査線。青い帯は G(x, d, u) = Σ(px < x, d ≤ py < u) w の範囲", s, {slab, query}),
          ...bitPanels(s),
          {title: "答え（途中は部分和）", columns: ["長方形", "[l, r) × [d, u)", "答え"], rows: rects.map((q, i) => [`Q${i}`, rect(q), s.answers[i]]), hot: s.activeId >= 0 ? [s.activeId] : []},
        ]};
    });
    return {steps, answers: {}, result: {answers}};
  }
  function cdqRun(input) {
    const coordinate = (v, name) => integer(v, -99, 99, name);
    const kinds = [];
    const operations = opsOf(input.ops || [], 12, {
      add_point(x, y, w) { coordinate(x, "x "); coordinate(y, "y "); coordinate(w, "重み w "); kinds.push("point"); return ["add", x, y, w]; },
      add_query(l, d, r, u) { [l, d, r, u].forEach((v, i) => coordinate(v, ["left ", "down ", "right ", "up "][i])); kinds.push("query"); return ["sum", l, d, r, u]; },
    });
    const {frames, answers} = M.trace("cdq", {points: [], operations});
    const queryOps = kinds.map((k, i) => (k === "query" ? i : -1)).filter(i => i >= 0);
    const at = operations.length - 1;
    const view = (s, title, detail, op, shown) => {
      const [l, m, r] = s.interval || [0, 0, 0], query = shown && s.activeId >= 0 ? s.queries[s.activeId] : null;
      const slab = shown && s.activeId >= 0 && s.range ? {l: null, d: null, r: s.range[2], u: s.range[3]} : null;
      return {title, detail, op, state: {"分割 [l, m, r)": shown ? `[${l}, ${m}, ${r})` : "—", "深さ": shown ? s.depth || 0 : "—", "BIT に入れた点": shown ? s.activePoints.length : 0},
        panels: [
          {title: "イベント（時刻順。点の追加と、問い合わせを 4 つの角に分けたもの）。灰色はいまの分割の外", strip: (shown ? s.events : []).map(e => (e.id < 0 ? `点 P${e.point}` : `Q${e.id}${e.sign > 0 ? "+" : "−"}`)),
            labels: (shown ? s.events : []).map((e, i) => `${i}${i >= l && i < m ? " 左" : i >= m && i < r ? " 右" : ""}`),
            states: (shown ? s.events : []).map((e, i) => (i >= l && i < r ? "" : "outside")), empty: "まだ solve() を呼んでいません。"},
          planePanel("点（下は重み）。青い範囲は F(x, y) = Σ(px < x, py < y) w", s, {slab, query}),
          ...(shown ? bitPanels(s) : []),
          {title: "答え（途中は部分和）", columns: ["問い合わせ", "[l, r) × [d, u)", "答え"], rows: s.queries.map((q, i) => [`Q${i}`, rect(q), shown ? s.answers[i] : "—"]), hot: s.activeId >= 0 ? [s.activeId] : []},
        ]};
    };
    // 記録の途中は、そこまでに足した点と問い合わせだけを見せる
    const partial = k => {
      const ops = operations.slice(0, k + 1), pts = ops.filter(o => o[0] === "add").map(o => o.slice(1)), qs = ops.filter(o => o[0] === "sum").map(o => o.slice(1));
      return {points: pts, queries: qs, answers: qs.map(() => 0), activePoint: kinds[k] === "point" ? pts.length - 1 : -1, activeId: kinds[k] === "query" ? qs.length - 1 : -1, cursor: null, ys: [], bit: [0], frequency: [], activePoints: []};
    };
    const steps = [view({points: [], queries: [], answers: [], activePoint: -1, activeId: -1, cursor: null}, "CDQRectangleSum()", "点の追加と長方形の問い合わせを時刻順に記録し、solve() でまとめて答えます。", -1, false)];
    operations.forEach((o, k) => {
      const s = partial(k), q = s.activeId >= 0 ? s.queries[s.activeId] : null;
      steps.push(view(s, o[0] === "add" ? `add_point(${o.slice(1).join(", ")})` : `add_query(${o.slice(1).join(", ")}) = ${s.queries.length - 1}`,
        o[0] === "add" ? "点を記録します。これより後の問い合わせにだけ効きます。" : q[0] < q[2] && q[1] < q[3] ? "+F(r, u) − F(l, u) − F(r, d) + F(l, d) の 4 つの角のイベントとして記録します。" : "空・逆向きの長方形はイベントを作らず、答えは 0 です。", k, false));
    });
    frames.forEach(f => steps.push(view(f, f.title, f.detail, at, true)));
    return {steps, answers: Object.fromEntries(queryOps.map((op, i) => [op, answers[i]]))};
  }

  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [], empty = text => target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, text)));
      if (panel.tree) {
        const t = panel.tree, active = new Set(panel.active || []);
        if (!t.n) { empty(panel.empty || "節点がありません。"); continue; }
        F.graph(target, {n: t.n, tree: true, edges: t.edges, labels: t.labels, sublabels: t.sub, topLabels: t.top, activeVertices: [...active],
          activeEdges: t.edges.map(([u, v], i) => (active.has(u) && active.has(v) ? i : -1)).filter(i => i >= 0), nodeClasses: t.classes}, null, {title: panel.title});
      } else if (panel.graph) {
        const g = panel.graph;
        F.graph(target, {n: g.n, edges: g.edges, undirected: true, labels: range(0, g.n).map(String), sublabels: g.sub, activeVertices: g.active || []}, null, {title: panel.title});
      } else if (panel.plane) F.plane(target, {...panel.plane, title: panel.title, empty: panel.empty});
      else if (panel.bars) {
        if (!panel.bars.length && !panel.probe) empty("区間がありません。");
        else F.bars(target, {intervals: panel.bars, title: panel.title, hot, probe: panel.probe});
      } else if (panel.levels) {
        if (!panel.levels.rows.length) empty(panel.empty || "空です。");
        else F.levels(target, {cols: panel.levels.cols, rows: panel.levels.rows, title: panel.title});
      } else if (panel.strip) {
        if (!panel.strip.length) empty(panel.empty || "要素がありません。");
        else F.strip(target, {values: panel.strip, prev: old && old.strip, active: i => hot.includes(i), title: panel.title,
          label: i => (panel.labels ? panel.labels[i] : i), state: i => (panel.states ? panel.states[i] || "" : "")});
      } else if (panel.grid) F.grid(target, {rows: panel.grid, prev: old && old.grid, active: (r, c) => hot.some(([a, b]) => a === r && b === c), title: panel.title,
        rowLabel: r => (panel.rowLabels ? panel.rowLabels[r] : r), colLabel: c => (panel.colLabels ? panel.colLabels[c] : c)});
      else if (panel.columns) {
        if (!panel.rows.length) empty(panel.empty || "まだありません。");
        else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
      }
    }
  }
  const ARRAY_LEGEND = [LEGEND.now, LEGEND.changed, ["outside", "区間の外"]];
  const PLANE_LEGEND = [LEGEND.now, ["changed", "問い合わせの点・作用した範囲"], ["edge-dashed", "点線：問い合わせの長方形・登録した長方形"]];
  const TREE_LEGEND = [LEGEND.now, ["edge-now", "いまたどっている辺"], LEGEND.changed];
  function core(id, menuGroup, def) {
    return {answerHeads: ["操作", "答え"], ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), code: M.code[id], draw: drawPanels};
  }
  function variant(id, menuGroup, def) {
    return {answerHeads: ["操作", "戻り値"], legend: ARRAY_LEGEND, ...def, id, menuGroup, doc: docs(def.name || id), source: code(def.name || id),
      run: input => VM.run(id, input), draw: drawPanels};
  }
  const L = ["l", "左端 l"], R = ["r", "右端 r（含まない）"], X = ["x", "x"], Y = ["y", "y"];
  const RECT = [["l", "left"], ["d", "down"], ["r", "right（含まない）"], ["u", "up（含まない）"]];
  const VALUES = (max = 12, abs = 99) => ({key: "values", label: "配列 a", type: "numbers", hint: `−${abs}〜${abs} の整数を 0〜${max} 個。`});
  const BLOCK = {key: "block", label: "ブロック幅（0 は C++ の既定値）", type: "number", hint: "0〜16 の整数。0 なら C++ と同じ式で決めます。"};
  const AGGREGATE = def => ({key: "aggregate", label: "区間で集計するもの（図の add・remove の中身）", type: "choice", options: [["sum", "和"], ["distinct", "異なる値の個数"], ["max", "最大"]].sort((a, b) => (a[0] === def ? -1 : b[0] === def ? 1 : 0))});
  const QUERIES = {key: "queries", label: "区間 l r（1 行に 1 つ）", type: "rows", hint: "0 ≤ l ≤ r ≤ 配列の長さ。0〜8 行。"};
  const POINTS = (max, abs = 999) => ({key: "points", label: "点 x y（1 行に 1 つ）", type: "rows", hint: `−${abs}〜${abs} の整数。0〜${max} 行。`});

  const modes = [
    // ---- Mo の並べ替え ------------------------------------------------------------
    core("mo", "Mo の並べ替え", {
      name: "mo", title: "Mo's algorithm（区間の両端を少しずつ動かす）", keywords: "mo モー 区間クエリ オフライン 平方分割 add remove 異なる値",
      fields: [VALUES(16, 999), BLOCK], stageNote: "問い合わせを記録してから、ブロック順に区間を動かす",
      ops: {add_query: {label: "区間を記録 add_query", args: [L, R], query: true, hint: "答えは run の後に、記録した行へ戻します。"}}, addHint: "問い合わせは 10 個までです。",
      legend: ARRAY_LEGEND, run: moRun,
      examples: [
        {name: "C++ の使用例（異なる値の個数）", input: {values: [4, 1, 4, 2, 1], block: 0, ops: [["add_query", 0, 3], ["add_query", 1, 5], ["add_query", 2, 2]]}},
        {name: "ブロック幅 2 で奇偶の向き", input: {values: [4, 1, 4, 2, 1, 3, 2, 4], block: 2, ops: [["add_query", 0, 3], ["add_query", 1, 7], ["add_query", 2, 2], ["add_query", 4, 8], ["add_query", 0, 8]]}},
      ],
      points: ["問い合わせ [l, r) を先に全部記録し、l / B（ブロック）の昇順、同じブロックの中では r の順に並べます。奇数番目のブロックは r の降順にして、右端の往復を減らします。",
        "区間は空 [0, 0) から始め、先に広げてから縮めます（add_left・add_right・remove_left・remove_right の順）。途中で空より小さい区間から削除することはありません。",
        "B を省略すると max(1, ⌊N / √Q⌋)。端の移動の合計は O(N √Q) で、add・remove が O(1) なら全体もこの時間です。",
        "答えは並べ替えた順に出ますが、answer(id) が受け取るのは記録した順の番号なので、元の位置に戻せます。"],
      omissions: ["擬似コードの「ブロック順」は、l / B のブロックの昇順、同じブロックでは r の昇順（奇数番目のブロックは降順）、最後に登録 ID の順です。C++ には左右の端で別の関数を渡す形もあります。add_query の手順は記録するだけなので、行を塗りません。", "図の add・remove は「区間の異なる値の個数」を数えるもの（C++ の使用例と同じ）です。Mo そのものは集計を利用側の関数に任せます。", "配列は 16 個、問い合わせは 10 個までです。"],
    }),
    variant("mo_with_updates", "Mo の並べ替え", {
      title: "Mo with Updates（点更新を挟む Mo）", keywords: "mo with updates 更新つき Mo 時間軸 3 次元 点更新 オフライン",
      fields: [VALUES(), AGGREGATE("sum"), BLOCK], stageNote: "区間 [l, r) と時刻 t の 3 つを動かす",
      ops: {update: {label: "点更新 update", args: [["p", "位置 p"], ["x", "新しい値 x"]], hint: "C++ の add_update() で時刻を 1 進めます。中身（a[p] ← x）は利用側の apply・undo が持ちます。"},
        query: {label: "区間の問い合わせ add_query", args: [L, R], query: true, hint: "その時点までの更新を反映した配列で答えます。"}},
      addHint: "更新と問い合わせは、それぞれ 8 個までです。",
      examples: [
        {name: "C++ の使用例", input: {values: [1, 2, 3], aggregate: "sum", block: 0, ops: [["query", 0, 3], ["update", 1, 7], ["query", 1, 3]]}},
        {name: "更新の前後の異なる値（旧ページの例）", input: {values: [1, 2, 1, 3, 2], aggregate: "distinct", block: 0, ops: [["query", 0, 5], ["update", 2, 4], ["query", 1, 4], ["update", 1, 4], ["query", 0, 3]]}},
      ],
      points: ["各問い合わせは (l, r, t) で、t はそれまでに記録した更新の数です。l / B、r / B のブロックと t で並べ、奇数のブロックでは次のキーを逆順にします。",
        "B を省略すると max(1, ⌊N^(2/3)⌋)。時刻を動かすときは apply(t, l, r)・undo(t, l, r) を呼び、更新する位置がいまの区間の中なら集計も直します。",
        "動かす順は、まず時刻、次に左を広げる・右を広げる・左を縮める・右を縮めるの順です。全体は O(N^(5/3)) 回ほどの移動です。"],
      omissions: ["C++ は配列も更新の中身も持たず、利用側の関数に任せます。図は update(p, x) の値を覚えて、apply で a[p] を x に、undo で元に戻します。", "図の集計は和・異なる値・最大から選びます。最大は値ごとの個数（多重集合）を持ち、最大の値がなくなったら選び直します。", "配列は 12 個、更新と問い合わせはそれぞれ 8 個までです。"],
    }),
    variant("rollback_mo", "Mo の並べ替え", {
      title: "Rollback Mo（削除の代わりに巻き戻す Mo）", keywords: "rollback mo 巻き戻し mo 削除なし snapshot 最大 add only",
      fields: [VALUES(), AGGREGATE("max"), BLOCK], stageNote: "右端は伸ばすだけ、左端は snapshot から足して巻き戻す",
      ops: {add_query: {label: "区間を記録 add_query", args: [L, R], query: true}}, addHint: "問い合わせは 8 個までです。",
      examples: [
        {name: "C++ の使用例（和）", input: {values: [2, 3, 5], aggregate: "sum", block: 0, ops: [["add_query", 0, 2], ["add_query", 1, 3]]}},
        {name: "最大を巻き戻しで（旧ページの例）", input: {values: [2, 3, 5, 7, 11, 13], aggregate: "max", block: 2, ops: [["add_query", 0, 2], ["add_query", 1, 6], ["add_query", 0, 5], ["add_query", 3, 6]]}},
      ],
      points: ["最大値のように削除できない集計のための Mo です。左端 l のブロックごとに問い合わせを分け、ブロックの右端を base とします。",
        "r ≤ base の短い問い合わせは、reset してから [l, r) を足して答えます（O(B)）。長い問い合わせは r の昇順に並べ、右端を base から伸ばしていきます。",
        "長い問い合わせでは、snapshot() を取ってから左へ [l, base) を足し、答えたら rollback(token) で左の分だけ戻します。右の分は次の問い合わせへ持ち越します。",
        "B を省略すると max(1, ⌊√N⌋)。全体は O(N √N + Q √N) 回の add です。"],
      omissions: ["C++ は集計を利用側の reset・add・snapshot・rollback に任せます。図は足した位置の履歴を積み、rollback で積んだ分だけ戻します（C++ の使用例と同じ方法）。", "配列は 12 個までです。"],
    }),
    variant("hilbert_order_mo", "Mo の並べ替え", {
      title: "Hilbert Order Mo（Hilbert 曲線の順に区間を動かす）", keywords: "hilbert order mo ヒルベルト曲線 mo 並べ替え 区間クエリ",
      fields: [VALUES(12, 99)], stageNote: "(l, r) を平面の点と見て、Hilbert 曲線の順に並べる",
      ops: {add_query: {label: "区間を記録 add_query", args: [L, R], query: true}}, addHint: "問い合わせは 8 個までです。",
      examples: [
        {name: "C++ の使用例（位置の和）", input: {values: [0, 1, 2, 3], ops: [["add_query", 1, 3]]}},
        {name: "近い区間を続けて処理（旧ページの例）", input: {values: [1, 2, 1, 3, 2, 4, 1, 5], ops: [["add_query", 0, 4], ["add_query", 2, 7], ["add_query", 1, 3], ["add_query", 4, 8], ["add_query", 0, 0]]}},
      ],
      points: ["問い合わせ [l, r) を平面の点 (l, r) と見て、Hilbert 曲線の上の位置 hilbert_order(l, r) の順に並べます（std::stable_sort なので同じ値は記録した順）。",
        "hilbert_order は 31 bit の格子を 4 つの象限に分け、象限の番号と、回転・反転した残りの再帰で 64 bit の値を作ります。",
        "曲線の上で近い点は平面でも近いので、続けて処理する区間の端の移動が小さくなります。ブロック幅を決める必要がありません。",
        "区間の動かし方は Mo と同じで、先に広げてから縮めます。"],
      omissions: ["図の集計は区間の和です（C++ の使用例の「位置の和」は、a[i] = i とした場合です）。", "格子の図は 0〜N の小さい範囲だけを示します。キーは 31 bit の格子での値です。配列は 12 個までです。"],
    }),
    variant("mo_on_tree", "Mo の並べ替え", {
      title: "Mo on Tree（木のパスを Euler 順の区間にする）", keywords: "mo on tree 木上の mo パス euler tour オイラーツアー lca toggle",
      fields: [{key: "values", label: "頂点の値", type: "numbers", hint: "−99〜99 の整数を 1〜10 個（頂点 0, 1, … の値）。"},
        {key: "edges", label: "辺 u v（1 行に 1 本）", type: "rows", hint: "閉路のない無向の辺（森でもよい）。"}, {key: "root", label: "根", type: "number", hint: "0 始まりの頂点番号。"}, BLOCK],
      stageNote: "Euler 列の区間で、出現回数が奇数の頂点だけが区間に入る", legend: [LEGEND.now, LEGEND.changed, ["outside", "区間の外"], ["edge-now", "いまの区間の頂点を結ぶ辺"]],
      ops: {add_query: {label: "パスを記録 add_query", args: [["u", "頂点 u"], ["v", "頂点 v"]], query: true, hint: "別の木の頂点どうしは invalid_argument です。"}}, addHint: "問い合わせは 8 個までです。",
      examples: [
        {name: "C++ の使用例（頂点番号の和）", input: {values: [0, 1, 2, 3], edges: [[0, 1], [1, 2], [1, 3]], root: 0, block: 0, ops: [["add_query", 2, 3]]}},
        {name: "LCA を足すパス（旧ページの例）", input: {values: [1, 2, 3, 4, 5, 6], edges: [[0, 1], [1, 2], [1, 3], [3, 4], [3, 5]], root: 0, block: 0, ops: [["add_query", 2, 4], ["add_query", 4, 5], ["add_query", 0, 2]]}},
      ],
      points: ["根から DFS し、入るときと出るときに頂点を書いた長さ 2N の Euler 列を作ります（in[v]・out[v]）。子は隣接リストの順にたどります。",
        "パス u–v（in[u] ≤ in[v]）は、u が LCA なら [in[u], in[v] + 1)、そうでなければ [out[u], in[v] + 1) の区間です。区間の中で 2 回現れる頂点はパスの外です。",
        "区間の端を動かすたびに、その位置の頂点を toggle（入っていれば remove、いなければ add）します。後者の区間には LCA が入らないので、答える間だけ LCA を toggle します。",
        "区間の並べ替えは Mo（長さ 2N の配列）と同じです。森でも、別の木の頂点どうしでなければ使えます。"],
      omissions: ["図の集計は頂点の値の和です（C++ の使用例は値 = 頂点番号）。", "LCA は C++ では DoublingLCA で求めます。図は親をたどって求めます。頂点は 10 個までです。"],
    }),
    variant("static_range_inversions", "Mo の並べ替え", {
      title: "Static Range Inversions（区間の転倒数を Mo＋BIT で）", keywords: "static range inversions 区間 転倒数 mo fenwick bit オフライン",
      fields: [VALUES(), QUERIES, BLOCK], stageNote: "Mo で区間を動かし、BIT で「いまの区間の中で x より小さい個数」を数える", resultLabels: {answer: "転倒数（問い合わせの順）"},
      examples: [
        {name: "C++ の使用例", input: {values: [3, 1, 2, 1], queries: [[0, 4], [1, 4], [2, 2]], block: 0}},
        {name: "同じ値は転倒に数えない", input: {values: [2, 2, 1, 3, 1, 2], queries: [[0, 6], [0, 3], [2, 5], [1, 6]], block: 2}},
      ],
      points: ["値を座標圧縮し、いまの区間の値の個数を Fenwick Tree に持ちます。転倒数は i < j かつ a[i] > a[j] の組の数（狭義）です。",
        "左に a[i] を足すと、区間の中で a[i] より小さい個数だけ転倒が増えます。右に足すと、a[i] より大きい個数だけ増えます。削除はその逆です。",
        "Mo の移動 O(N √Q) 回それぞれで BIT を O(log N) 使うので、全体は O(N √Q log N) です。"],
      omissions: ["C++ は Compare を受け取ります。図は std::less の整数で、配列は 12 個、区間は 8 個までです。"],
    }),
    // ---- 右端で走査する区間クエリ・区間の集合 --------------------------------------------
    variant("static_range_count_distinct", "右端で走査する区間クエリ・区間の集合", {
      title: "Static Range Count Distinct（区間の異なる値の個数）", keywords: "static range count distinct 区間 種類数 異なる値 bit 右端 オフライン",
      fields: [VALUES(), QUERIES], stageNote: "右端を伸ばしながら、各値の最後の出現位置だけを BIT に 1 として残す", resultLabels: {answer: "異なる値の個数（問い合わせの順）"},
      examples: [
        {name: "C++ の使用例", input: {values: [1, 2, 1, 3], queries: [[0, 4], [1, 3], [2, 2]]}},
        {name: "右端の同じ問い合わせ（旧ページの例）", input: {values: [1, 2, 1, 3, 2, 4, 1, 5], queries: [[0, 4], [2, 7], [1, 3], [4, 8], [0, 0]]}},
      ],
      points: ["問い合わせを右端 r の順に並べ（stable_sort）、右端を 1 つずつ伸ばします。",
        "a[r] を足すとき、同じ値の前の出現位置の 1 を消し、r に 1 を置きます。すると [l, r) の 1 の個数が、区間に現れる値の種類数になります。",
        "最後の出現位置は std::map で持ちます。全体は O((N + Q) log N) です。"],
      omissions: ["C++ は Compare を受け取ります。図は std::less の整数で、配列は 12 個、区間は 8 個までです。"],
    }),
    variant("offline_rmq", "右端で走査する区間クエリ・区間の集合", {
      title: "Offline RMQ（単調スタックと親リンク）", keywords: "offline rmq 区間最小 argmin 単調スタック union find オフライン",
      fields: [VALUES(), QUERIES, {key: "order", label: "比較 Compare", type: "choice", options: [["less", "std::less（最小の位置）"], ["greater", "std::greater（最大の位置）"]]}],
      stageNote: "右端を伸ばし、スタックから外れた位置を次の小さい位置へつなぐ", resultLabels: {answer: "最小の位置（問い合わせの順。空は −1）"}, legend: [LEGEND.now, LEGEND.changed, ["edge-now", "いまたどっている親リンク"]],
      examples: [
        {name: "C++ の使用例", input: {values: [4, 2, 2, 7], queries: [[0, 4], [2, 4], [1, 1]], order: "less"}},
        {name: "最小が同じなら左（旧ページの例）", input: {values: [4, 2, 2, 7, 1], queries: [[0, 4], [1, 3], [2, 5], [2, 2]], order: "less"}},
      ],
      points: ["問い合わせ [l, r) を右端 r ごとに分け、i = 0, 1, … と右へ進めます。",
        "a[i] より大きい（compare(a[i], a[top]) が真の）位置をスタックから外し、その親を i にします。スタックには右から見た最小の候補が残ります。",
        "右端 i + 1 の問い合わせは find(l)（親をたどり、経路を縮める）で答えます。最小が複数あるときはいちばん左の位置です（同じ値ではスタックから外さないので）。",
        "空の区間は −1 です。全体はほぼ O((N + Q) α(N)) です。"],
      omissions: ["配列は 12 個、区間は 8 個までです。"],
    }),
    variant("range_set", "右端で走査する区間クエリ・区間の集合", {
      title: "Range Set（半開区間の集合）", keywords: "range set 区間の集合 半開区間 併合 interval set map",
      fields: [], stageNote: "std::map<l, r> に、重ならず接しもしない区間だけを持つ", resultLabels: {intervals: "intervals()"},
      legend: [["now", "いま触れた区間"], ["edge-dashed", "破線：調べている区間"]],
      ops: {insert: {label: "追加 insert", args: [L, R], hint: "重なる区間・接する区間とまとめます。"}, erase: {label: "削除 erase", args: [L, R], hint: "またがる区間は 2 つに分かれます。"},
        contains: {label: "x を含むか contains", args: [X], query: true}, containing: {label: "x を含む区間 containing", args: [X], query: true, hint: "なければ nullopt。"},
        covers: {label: "[l, r) を覆うか covers", args: [L, R], query: true, hint: "空の区間はいつも true。"}, interval_count: {label: "区間の数 interval_count", args: [], query: true}, clear: {label: "全部消す clear", args: []}},
      addHint: "座標は −50〜50、図の区間は 12 個までです。",
      examples: [
        {name: "C++ の使用例", input: {ops: [["insert", 1, 8], ["erase", 3, 5]]}},
        {name: "接する区間の併合（旧ページの例）", input: {ops: [["insert", 1, 8], ["erase", 3, 5], ["insert", 7, 11], ["contains", 4], ["covers", 5, 10], ["insert", 3, 5], ["interval_count"], ["containing", 8]]}},
      ],
      points: ["半開区間 [l, r) の集合を、左端をキーにした std::map で持ちます。区間はどれも重ならず、接してもいません（[1, 3) と [3, 5) は [1, 5) にまとめる）。",
        "insert は lower_bound(l) の 1 つ前から、r 以下で始まる区間を消しながら端を広げ、最後に 1 つ入れます。erase はまたがる区間の外側の部分を入れ直します。",
        "containing(x) は upper_bound(x) の 1 つ前の区間が x を含むかを見ます。covers(l, r) は l を含む区間が r まで届くかです。",
        "座標に ±1 や番兵を使わないので、型の最小値・最大値の近くでもあふれません。各操作は消える区間の数をならして O(log N) です。"],
      omissions: ["C++ は座標の型を選べます。図は整数で −50〜50、区間は 12 個までです。", "l > r は C++ では assert です（図ではエラー）。"],
    }),
    // ---- 時間軸でまとめる ------------------------------------------------------------
    core("pbs", "時間軸でまとめる", {
      name: "parallel_binary_search", title: "並列二分探索（Parallel Binary Search）", keywords: "parallel binary search 並列二分探索 全体二分探索 オフライン 連結 union find",
      fields: [{key: "n", label: "頂点数 n", type: "number", hint: "1〜10。"}, {key: "edges", label: "更新の列：辺 u v（1 行に 1 本）", type: "rows", hint: "0〜16 本。i 番目の更新 apply(i) でこの辺を足します。"},
        {key: "queries", label: "問い合わせ：連結を調べる u v", type: "rows", hint: "0〜10 行。"}],
      stageNote: "問い合わせごとの二分探索を、同じ mid でまとめて 1 回の走査で進める", resultLabels: {answers: "最初に成立する更新の数（更新の数 + 1 は該当なし）"},
      legend: [LEGEND.now, LEGEND.changed, ["outside", "まだ適用していない更新"]], run: pbsRun,
      examples: [
        {name: "C++ の使用例", input: {n: 5, edges: [[0, 1], [2, 3], [1, 2]], queries: [[0, 0], [0, 3], [0, 4]]}},
        {name: "同じ mid の問い合わせ", input: {n: 6, edges: [[0, 1], [2, 3], [1, 2], [3, 4]], queries: [[0, 2], [0, 3], [1, 4], [4, 5], [2, 3]]}},
      ],
      points: ["各問い合わせについて「最初の t 個の更新を適用した状態で条件が成り立つ最小の t」を求めます。条件は t について単調（一度成り立てば以後も成り立つ）であることが前提です。",
        "low = −1、high = 更新の数 + 1 から始め、mid = low + (high − low) / 2 ごとにバケツへ入れます。毎ラウンド reset() してから t = 0, 1, … と更新を適用し、t のバケツの問い合わせを check します。",
        "C++ はバケツを連結リストで持つので、同じ t の問い合わせは後から入れたものから調べます。成り立てば high = t、成り立たなければ low = t です。",
        "全体は O((M + Q) log M) 回の apply と check です（M は更新の数）。答えの M + 1 は「最後まで成り立たない」です。"],
      omissions: ["図の check は「2 頂点が連結か」で、状態は Union-Find です（C++ の使用例と同じ）。図の Union-Find は親リンクだけの素朴なもので、連結成分は最小の頂点の番号で示します。", "頂点は 10 個、更新は 16 個、問い合わせは 10 個までです。"],
    }),
    variant("segment_tree_over_time", "時間軸でまとめる", {
      title: "Segment Tree over Time（時間軸のセグメント木と巻き戻し）", keywords: "segment tree over time 時間軸 セグメント木 オフライン 巻き戻し rollback dsu 削除 有効期間",
      fields: [{key: "times", label: "時刻の数", type: "number", hint: "0〜8。"}, {key: "n", label: "頂点数 n（Rollback DSU）", type: "number", hint: "1〜8。"}],
      stageNote: "有効期間 [l, r) の出来事を O(log T) 個のノードに置き、DFS で入るとき apply、出るとき rollback", resultLabels: {counts: "各時刻の component_count()"},
      legend: [LEGEND.now, LEGEND.changed, ["outside", "時刻の範囲外のノード"]],
      ops: {add: {label: "出来事を登録 add", args: [L, ["r", "右端 r（含まない）"], ["u", "頂点 u"], ["v", "頂点 v"]], hint: "時刻 [l, r) の間、辺 u−v が有効です。空の区間は何もしません。"}},
      addHint: "出来事は 8 個までです。",
      examples: [
        {name: "C++ の使用例", input: {times: 4, n: 3, ops: [["add", 0, 3, 0, 1], ["add", 1, 2, 1, 2]]}},
        {name: "辺の追加と削除の履歴", input: {times: 6, n: 4, ops: [["add", 0, 4, 0, 1], ["add", 2, 6, 1, 2], ["add", 1, 3, 2, 3], ["add", 3, 6, 0, 3]]}},
      ],
      points: ["時刻 0〜T − 1 を葉にしたセグメント木を作り、有効期間 [l, r) の出来事を、区間をちょうど覆う O(log T) 個のノードに置きます（SegmentTreeCover と同じ）。",
        "run は根から DFS し、ノードに入るときに snapshot() を取ってそのノードの出来事を apply し、葉 t で visit(t) を呼び、出るときに rollback で戻します。",
        "状態は巻き戻せるもの（Rollback DSU など）なら何でもよく、削除のある問題を「追加と巻き戻し」だけで解けます。全体は O(E log T) 回の apply です（E は出来事の数）。",
        "run が終わると状態は呼ぶ前に戻ります。"],
      omissions: ["図の状態は Rollback DSU（union by size、経路圧縮なし）で、出来事は辺の merge です（C++ の使用例と同じ）。", "時刻・頂点・出来事は、それぞれ 8 個までです。"],
    }),
    // ---- 二次元の点と長方形 ------------------------------------------------------------
    core("sweep", "二次元の点と長方形", {
      name: "sweep_line", title: "Sweep Line（静的な長方形和）", keywords: "sweep line 走査線 平面走査 長方形 和 static rectangle sum bit オフライン",
      fields: [{key: "points", label: "点 x y w（1 行に 1 つ）", type: "rows", hint: "−99〜99 の整数。0〜14 行。"}, {key: "rects", label: "長方形 left down right up", type: "rows", hint: "[left, right) × [down, up)。−99〜99。0〜8 行。"}],
      stageNote: "x の小さい点から BIT に入れ、各長方形で右の境界を足し、左の境界を引く", resultLabels: {answers: "長方形の中の重みの和"},
      legend: [LEGEND.now, ["edge-dashed", "点線：問い合わせの長方形"], ["changed", "走査線"]], run: sweepRun,
      examples: [
        {name: "C++ の使用例", input: {points: [[1, 2, 4], [3, 2, 7], [1, 2, -1]], rects: [[1, 2, 3, 3], [0, 0, 4, 3], [3, 2, 3, 3]]}},
        {name: "境界の上の点（旧ページの例）", input: {points: [[1, 2, 4], [3, 2, 7], [1, 2, -1], [2, 4, 2]], rects: [[1, 2, 3, 3], [0, 0, 4, 5], [3, 2, 3, 3]]}},
      ],
      points: ["各長方形 [l, r) × [d, u) の答えは G(r) − G(l) です。G(x) = Σ(px < x, d ≤ py < u) w は、x 未満の点だけを入れた BIT で y の区間和を取れば得られます。",
        "長方形ごとに左の境界（引く）と右の境界（足す）のイベントを作り、x の順に並べます。イベントの x より小さい点を BIT に足してから、y の区間和を取ります。",
        "境界と同じ x の点はまだ足さないので、左の辺は含み、右の辺は含まない条件になります。座標に ±1 をする必要がありません。",
        "y は点の y で座標圧縮します。全体は O((N + Q) log N) です。点か長方形が空なら、すぐに 0 の列を返します。"],
      omissions: ["C++ は std::sort でイベントを並べます。同じ x のイベントの順は答えに影響しません（図は記録した順）。", "点は 14 個、長方形は 8 個までです。"],
    }),
    core("cdq", "二次元の点と長方形", {
      name: "cdq_rectangle_sum", title: "CDQ 分割統治（点の追加と長方形和）", keywords: "cdq 分割統治 オフライン 点追加 長方形和 時間 bit",
      fields: [], stageNote: "時刻の列を半分に分け、左の点の追加が右の問い合わせに与える寄与を走査で数える",
      legend: [LEGEND.now, ["edge-dashed", "点線：問い合わせの長方形"], ["outside", "いまの分割の外のイベント"]], run: cdqRun,
      ops: {add_point: {label: "点を追加 add_point", args: [X, Y, ["w", "重み w"]]}, add_query: {label: "長方形和 add_query", args: RECT, query: true, hint: "[left, right) × [down, up)。それまでに追加した点の重みの和です。"}},
      addHint: "操作は 12 個までです。",
      examples: [
        {name: "C++ の使用例", input: {ops: [["add_query", 0, 0, 4, 4], ["add_point", 1, 2, 4], ["add_query", 0, 0, 4, 4], ["add_point", 1, 2, -1], ["add_point", 3, 2, 7], ["add_query", 1, 2, 3, 3]]}},
        {name: "後の点は前の問い合わせに効かない", input: {ops: [["add_point", 2, 1, 5], ["add_query", 0, 0, 4, 4], ["add_point", 1, 3, 2], ["add_point", 3, 0, 4], ["add_query", 1, 0, 4, 4], ["add_query", 2, 1, 2, 3]]}},
      ],
      points: ["問い合わせ [l, r) × [d, u) を 4 つの角 +F(r, u) − F(l, u) − F(r, d) + F(l, d) に分け、点の追加と合わせて時刻順のイベント列にします（F(x, y) = Σ(px < x, py < y) w）。",
        "列を半分に分けて左右をそれぞれ解いたあと、左の点の追加 → 右の角の問い合わせ、の寄与だけを数えます。左右はどちらも x の順に並んでいるので、走査線と BIT で数えられます。",
        "BIT に足した点は数え終わったら引いて戻し、2 つの半分を x の順にマージ（std::merge）して上へ返します。",
        "イベント数を E として O(E log² E) です。問い合わせか点がなければ、すぐに 0 の列を返します。"],
      omissions: ["図は solve() を最後の操作の下にまとめて示します。操作は 12 個までです。", "x が同じイベントは std::merge で左の半分が先です。x が同じ点は数えない（px < x）ので、答えには影響しません。"],
    }),
    variant("compressed_fenwick_tree_2d", "二次元の点と長方形", {
      title: "Compressed Fenwick Tree 2D（座標圧縮した 2 次元 BIT）", keywords: "compressed fenwick tree 2d 二次元 bit 座標圧縮 疎 点加算 長方形和 オフライン",
      fields: [POINTS(8)], stageNote: "外側は x の Fenwick、各節点に、受け持つ点の y だけの Fenwick", legend: PLANE_LEGEND,
      ops: {add: {label: "点に加算 add", args: [X, Y, ["v", "値 v"]], hint: "登録した点だけ。ほかは invalid_argument です。"},
        prefix_sum: {label: "x 未満・y 未満の和 sum(x, y)", args: [X, Y], query: true}, sum: {label: "長方形和 sum(l, d, r, u)", args: RECT, query: true},
        sum_inclusive: {label: "x 以下・y 以下の和 sum_inclusive", args: [X, Y], query: true}, contains: {label: "登録した点か contains", args: [X, Y], query: true}},
      addHint: "座標は −999〜999 です。",
      examples: [
        {name: "C++ の使用例", input: {points: [[1, 2], [100, 200]], ops: [["add", 1, 2, 7], ["sum", 0, 0, 50, 50]]}},
        {name: "内部の Fenwick をたどる（旧ページの例）", input: {points: [[1, 2], [3, 4], [2, 1]], ops: [["add", 1, 2, 7], ["add", 3, 4, 9], ["sum", 0, 0, 3, 4], ["prefix_sum", 4, 5], ["sum_inclusive", 2, 2], ["contains", 2, 2]]}},
      ],
      points: ["更新する点を先に全部登録します。点を (x, y) の順に並べて x を圧縮し、x の Fenwick の節点 i が受け持つ点の y だけを集めて ys_[i] とし、その長さの Fenwick bits_[i] を置きます。",
        "add(x, y) は x の Fenwick を上へたどり、通る節点ごとに ys_[i] の中の y の位置へ足します。問い合わせ sum(x, y) は x の Fenwick を下へたどり、bits_[i].sum(lower_bound(ys_[i], y)) を足します。",
        "sum(x, y) は x 未満・y 未満（半開）、sum_inclusive は x 以下・y 以下です。問い合わせの座標は登録していなくてかまいません。",
        "メモリは O(N log N)、各操作は O(log² N) です。"],
      omissions: ["C++ の 2 引数の sum(x, y) は、図では prefix_sum という名前の操作にしています。", "図の点は 8 個までです。"],
    }),
    variant("rectangle_add_point_get", "二次元の点と長方形", {
      title: "Rectangle Add Point Get（長方形加算・点取得）", keywords: "rectangle add point get 長方形加算 点取得 2 次元 imos 差分 bit オフライン",
      fields: [{key: "rectangles", label: "更新する長方形 left down right up（1 行に 1 つ）", type: "rows", hint: "加算に使う長方形を先に全部登録します。−999〜999。0〜4 行。"}],
      stageNote: "長方形の四隅に ±value を置き、点の値は「x 以下・y 以下の隅の和」", legend: PLANE_LEGEND,
      ops: {add: {label: "長方形に加算 add", args: [...RECT, ["v", "値 v"]], hint: "登録した長方形の四隅だけ。ほかは invalid_argument です。"}, get: {label: "点の値 get", args: [X, Y], query: true}},
      addHint: "座標は −999〜999 です。",
      examples: [
        {name: "C++ の使用例", input: {rectangles: [[0, 0, 3, 2]], ops: [["add", 0, 0, 3, 2, 4], ["get", 2, 1], ["get", 3, 1]]}},
        {name: "重なる 2 つの長方形（旧ページの例）", input: {rectangles: [[0, 0, 4, 3], [2, 1, 5, 4]], ops: [["add", 0, 0, 4, 3, 2], ["add", 2, 1, 5, 4, -1], ["get", 2, 2], ["get", 4, 3], ["get", 0, 0]]}},
      ],
      points: ["長方形 [l, r) × [d, u) に v を足すことを、四隅 (l, d) と (r, u) に +v、(l, u) と (r, d) に −v を置くことで表します（2 次元の差分）。",
        "点 (x, y) の値は x 以下・y 以下の隅の差分の和なので、CompressedFenwickTree2D の sum_inclusive で O(log² N) です。",
        "隅を先に登録しておく必要があります（空の長方形の隅は登録しません）。add は 4 隅とも登録済みかを先に確かめ、足りなければ何も変えずに invalid_argument です。"],
      omissions: ["図の長方形は 4 個までです。"],
    }),
    variant("rectangle_add_rectangle_sum", "二次元の点と長方形", {
      title: "Rectangle Add Rectangle Sum（長方形加算・長方形和）", keywords: "rectangle add rectangle sum 長方形加算 長方形和 2 次元 差分 係数 bit オフライン",
      fields: [{key: "rectangles", label: "更新する長方形 left down right up（1 行に 1 つ）", type: "rows", hint: "加算に使う長方形を先に全部登録します。−999〜999。0〜4 行。"}],
      stageNote: "四隅に 4 つの係数 (δ, −δx, −δy, δxy) を置き、原点からの和を多項式で求める", legend: PLANE_LEGEND,
      ops: {add: {label: "長方形に加算 add", args: [...RECT, ["v", "値 v"]], hint: "整数の格子点（セル）ごとに v を足します。登録した長方形だけです。"}, sum: {label: "長方形和 sum", args: RECT, query: true}},
      addHint: "座標は −999〜999 です。",
      examples: [
        {name: "C++ の使用例", input: {rectangles: [[0, 0, 3, 2]], ops: [["add", 0, 0, 3, 2, 4], ["sum", 1, 0, 3, 2]]}},
        {name: "重なる 2 つの長方形（旧ページの例）", input: {rectangles: [[0, 0, 4, 3], [2, 1, 5, 4]], ops: [["add", 0, 0, 4, 3, 2], ["add", 2, 1, 5, 4, -1], ["sum", 1, 0, 5, 4], ["sum", 2, 1, 4, 3]]}},
      ],
      points: ["セル (x, y) ごとの値を考え、長方形 [l, r) × [d, u) の各セルに v を足します。隅 (a, b) に δ を置くと、prefix(x, y)（x 未満・y 未満のセルの和）へ δ(x − a)(y − b) だけ寄与します。",
        "δ(x − a)(y − b) = δ·xy − δa·y − δb·x + δab なので、隅に係数 (δ, −δa, −δb, δab) を足しておけば、prefix(x, y) = c0·xy + c1·y + c2·x + c3 で求まります。",
        "長方形和は prefix(r, u) − prefix(l, u) − prefix(r, d) + prefix(l, d) です。各操作は O(log² N) です。"],
      omissions: ["図の長方形は 4 個までです。値は ±10^15 を超えるとエラーにしています（C++ はあふれに注意が要ります）。"],
    }),
    variant("orthogonal_range_query", "二次元の点と長方形", {
      title: "Orthogonal Range Query（多次元の直交範囲の和と個数）", keywords: "orthogonal range query 直交範囲 多次元 d 次元 fenwick 包除 個数 和",
      fields: [{key: "points", label: "点（1 行に座標を D 個。D = 1〜3）", type: "rows", hint: "−99〜99 の整数。0〜8 行。1 行目の個数が次元 D です。"},
        {key: "weights", label: "重み", type: "numbers", hint: "点と同じ個数（空なら全部 1）。"}],
      stageNote: "箱の 2^D 個の角で prefix を取り、包除で足し引きする", legend: [LEGEND.now, ["edge-dashed", "点線：問い合わせの箱"]],
      ops: {sum: {label: "重みの和 sum", args: [["lower", "lower（例 0,0,0）", "string"], ["upper", "upper（含まない）", "string"]], query: true, hint: "各軸で lower ≤ c < upper の点の重みの和。"},
        count: {label: "個数 count", args: [["lower", "lower（例 0,0,0）", "string"], ["upper", "upper（含まない）", "string"]], query: true}},
      addHint: "座標はカンマ区切りで D 個です（例 1,2,3）。",
      examples: [
        {name: "C++ の使用例（3 次元）", input: {points: [[0, 0, 0], [1, 2, 3], [1, 2, 3]], weights: [4, 5, 6], ops: [["count", "0,0,0", "2,3,4"], ["sum", "1,2,3", "2,3,4"]]}},
        {name: "2 次元の点と箱", input: {points: [[0, 0], [2, 1], [1, 3], [3, 3], [2, 1]], weights: [1, 2, 3, 4, 5], ops: [["sum", "1,1", "3,4"], ["count", "0,0", "4,4"], ["sum", "2,2", "2,5"]]}},
      ],
      points: ["D 次元の点を登録し、重みの和用と個数用の 2 つの疎な D 次元 Fenwick Tree（FenwickTreeND）に足します。",
        "prefix(p) は各軸で p 未満の点の和です。箱 [lower, upper) の和は、各軸で lower か upper を選んだ 2^D 個の角の prefix を、lower を選んだ軸の数が奇数なら引いて足し合わせます。",
        "どこかの軸で lower ≥ upper なら空の箱で 0 です。各問い合わせは O(2^D log^D N) です。"],
      omissions: ["図の包除の表の prefix は点を数えて求めています（C++ は疎な Fenwick で求めます）。", "次元は 1〜3、点は 8 個までです。点と重みの個数が違うと invalid_argument です。"],
    }),
    // ---- kd 木 ------------------------------------------------------------------------
    variant("kd_tree", "kd 木", {
      title: "Kd-Tree（静的な点の矩形報告と最近点）", keywords: "kd tree kd 木 最近点 nearest 矩形 報告 report 中央値 枝刈り",
      fields: [POINTS(12)], stageNote: "深さが偶数なら x、奇数なら y の中央で分け、部分木の箱で枝刈りする", legend: [...TREE_LEGEND, ["edge-dashed", "点線：いま見ている部分木の箱"]],
      ops: {report: {label: "長方形の中の点 report", args: RECT, query: true, hint: "訪ねた順に点の番号を返します。"}, nearest: {label: "最近点 nearest", args: [X, Y], query: true, hint: "同じ距離なら番号の小さい点。"}},
      addHint: "座標は −999〜999 です。",
      examples: [
        {name: "C++ の使用例", input: {points: [[0, 0], [4, 3], [2, 1]], ops: [["nearest", 2, 2]]}},
        {name: "報告と最近点（旧ページの例）", input: {points: [[0, 0], [4, 3], [2, 1], [1, 5], [6, 2]], ops: [["report", 1, 1, 5, 5], ["nearest", 3, 2]]}},
      ],
      points: ["点の番号の列を std::nth_element で中央に分けて木を作ります。深さが偶数なら x、奇数なら y で比べ、中央の点を節点にします（O(N log N)）。",
        "各節点は部分木の点を囲む箱（xmin・xmax・ymin・ymax）を持ちます。report は箱が長方形と重ならない部分木を飛ばし、訪ねた節点の点を調べます。",
        "nearest は、箱までの距離がいまの最良より遠い部分木を飛ばし、箱の近い子から先に調べます。同じ距離なら番号の小さい点を選びます。",
        "点を足したり消したりはできません（静的）。動的に点を足すなら Dynamic Rectangle Affine Sum の木のように作り直します。"],
      omissions: ["木の形は libstdc++ の nth_element と同じ手順で作るので、同じ座標の点があっても C++ と一致します。", "nearest の距離は C++ では long double です。図の点は 12 個までです。"],
    }),
    variant("dynamic_rectangle_affine_sum", "kd 木", {
      title: "Dynamic Rectangle Affine Sum（点の追加・長方形の一次関数作用・長方形和）", keywords: "dynamic rectangle affine sum kd 木 遅延 一次関数 作用 長方形 和 点追加 作り直し",
      fields: [], stageNote: "Kd 木に遅延作用 (a, b) を持たせ、偏った部分木は作り直す", legend: TREE_LEGEND,
      ops: {add_point: {label: "点を追加 add_point", args: [X, Y, ["v", "値 v"]], query: true, hint: "追加した順の番号 id を返します。"}, get: {label: "値 get", args: [["id", "点の番号 id"]], query: true},
        set: {label: "値を書きかえ set", args: [["id", "点の番号 id"], ["v", "値 v"]]}, sum: {label: "長方形和 sum", args: RECT, query: true},
        apply: {label: "一次関数を作用 apply", args: [...RECT, ["a", "a"], ["b", "b"]], hint: "長方形の中の点の値 w を a·w + b にします。"}},
      addHint: "座標・値は −99〜99、a は −9〜9 です。",
      examples: [
        {name: "C++ の使用例", input: {ops: [["add_point", 1, 1, 3], ["apply", 0, 0, 3, 3, 2, 1], ["add_point", 2, 2, 5], ["sum", 0, 0, 3, 3]]}},
        {name: "作用と書きかえ（旧ページの例）", input: {ops: [["add_point", 1, 1, 3], ["add_point", 4, 2, 5], ["apply", 0, 0, 5, 4, 2, 1], ["add_point", 2, 2, 7], ["sum", 0, 0, 5, 4], ["set", 0, 4], ["sum", 0, 0, 3, 3]]}},
      ],
      points: ["点をオンラインで足せる Kd 木です。各節点は自分の点の値、部分木の和・大きさ・箱、子へまだ配っていない一次関数 (a, b) を持ちます。",
        "apply は、箱がまるごと長方形に入る部分木には作用を貯めるだけにし（和は a·和 + b·大きさ）、一部だけ重なる節点は自分の点を直して子へ進みます。sum も同じように分けます。",
        "add_point は根から x・y を交互に比べて降り、通る節点の作用を先に配ります（新しい点は過去の作用を受けない）。子の大きさが 3/4 を超えた部分木は、点を集めて中央で分け直します。",
        "get・set は根から点までの作用を上から配ってから読み書きします。"],
      omissions: ["図の点は 12 個までです。値は ±10^15 を超えるとエラーにしています（C++ の T は利用側が選びます）。"],
    }),
  ];
  const GROUP_ORDER = ["Mo の並べ替え", "右端で走査する区間クエリ・区間の集合", "時間軸でまとめる", "二次元の点と長方形", "kd 木"];
  modes.sort((a, b) => GROUP_ORDER.indexOf(a.menuGroup) - GROUP_ORDER.indexOf(b.menuGroup));
  Viewer.start({folder: "offline_query", category: "offline_query", categoryName: "オフラインクエリ・二次元データ構造", groupId: "data-structures", groupName: "データ構造",
    defaultMode: "mo", modes});
})();
