/* 旧ページの計算モデル（model.js）を、共通の枠（viewer.js）の手順の形に変える。figures.js の後に読む。
 *
 *   Adapters.batch(model, def)  … model.build(id, input) → {frames: [{title, note, columns, rows, ...}], result}
 *   Adapters.trace(model, def)  … model.trace(id, input) → {steps: [{title, detail, columns, rows, values}], result}
 *
 * def は viewer.js の mode に次を足したもの：
 *   modelId?（モデル側の名前。既定は def.id）, figure?: "batch" | "priority" | "trace"（図の読み方。既定は batch）,
 *   toModel?(input)（画面の入力をモデルの入力に直す）, ops[name].model?（モデル側の操作名。C++ の名前と違うとき）,
 *   gridTitle?, rowLabel?(r), colLabel?(c), graphTitle?, tableTitle?, nodeLabel?(row)（edges の頂点名。frame.activeNodes の ID を強調）
 * 操作ごとの区切りは、操作列の先頭 k 個だけで動かした結果と全体の結果の共通部分から求める。
 */
(function (root) {
  "use strict";
  const F = root.Figures, V = root.Viewer;
  const text = value => (value === null || value === undefined ? "" : String(value));
  const json = value => JSON.stringify(value);

  // 説明欄に JSON のまま出ている文を読める形にする（操作の写しは見出しに出るので短くする）。
  function readable(note) {
    const raw = text(note).trim();
    if (!/^[[{]/.test(raw)) return raw;
    let value;
    try { value = JSON.parse(raw); } catch { return raw; }
    if (Array.isArray(value) && typeof value[0] === "string") return `${value.filter(x => x !== null).join(" ")} を処理しています。`;
    return V.formatValue(value);
  }

  function sameFrame(a, b) {
    return a.title === b.title && (a.note ?? a.detail) === (b.note ?? b.detail) && json(a.rows) === json(b.rows) && json(a.values) === json(b.values);
  }

  // 操作 k が始まる手順の位置。求まらなければ null（全体を 1 つの区切りとして扱う）。
  function opStarts(call, input, key, frames) {
    const ops = input[key] || [], starts = [];
    for (let k = 0; k < ops.length; k++) {
      let prefix = null;
      try { prefix = call({...input, [key]: ops.slice(0, k)}); } catch { /* 操作が 0 個では動かないモデル */ }
      let i = 0;
      if (prefix) while (i < prefix.length && i < frames.length && sameFrame(prefix[i], frames[i])) ++i;
      starts.push(i);
    }
    for (let k = 1; k < starts.length; k++) if (starts[k] < starts[k - 1]) return null;
    return starts;
  }
  function opOf(starts, i) {
    if (!starts) return 0;
    let op = -1;
    starts.forEach((start, k) => { if (start <= i) op = k; });
    return op;
  }

  function answersFor(def, input, result) {
    const key = def.opsKey || "ops", list = Array.isArray(result) ? result : result && Array.isArray(result.answers) ? result.answers : null;
    if (!list || !def.ops) return {};
    const queries = (input[key] || []).map((op, i) => [op, i]).filter(([op]) => def.ops[op[0]] && def.ops[op[0]].query);
    if (queries.length !== list.length) return {};
    return Object.fromEntries(queries.map(([, i], j) => [i, list[j]]));
  }

  function tableState(state, columns, rows) {
    if (!columns || !rows || !rows.length || new Set(rows.map(row => text(row[0]))).size !== rows.length) return false;
    for (const row of rows) for (let c = 1; c < row.length; c++) state[`${columns[0]} ${row[0]} の ${columns[c] ?? c}`] = text(row[c]);
    return true;
  }
  function frameState(def, frame) {
    const state = {};
    const keyed = tableState(state, frame.columns, frame.rows);
    if (Array.isArray(frame.values)) frame.values.forEach((item, i) => {
      if (item && typeof item === "object" && "label" in item) state[item.label] = text(item.value);
      else state[`${def.valuesName || "a"}[${i}]`] = text(item);
    });
    if (Array.isArray(frame.grid)) frame.grid.forEach((row, r) => Array.isArray(row) && row.forEach((value, c) => {
      state[frame.grid.length === 1 ? `${def.gridName || "列"}[${c}]` : `${def.gridName || "表"}[${r}][${c}]`] = text(value);
    }));
    if (!keyed && frame.graph && frame.graph.labels) frame.graph.labels.forEach((label, i) => { state[`節点 ${i}`] = text(label); });
    return state;
  }

  const FINAL = new Set(["完了", "最終結果"]);
  function wrap(def, raw, framesOf) {
    const key = def.opsKey || "ops";
    const call = input => {
      const next = {...input};
      if (def.ops && Array.isArray(next[key])) next[key] = next[key].map(([name, ...args]) => [(def.ops[name] && def.ops[name].model) || name, ...args]);
      return raw(def.toModel ? def.toModel(next) : next);
    };
    def.run = input => {
      const out = call(input), frames = framesOf(out);
      const starts = def.ops && Object.keys(def.ops).length && Array.isArray(input[key]) ? opStarts(i => framesOf(call(i)), input, key, frames) : null;
      return {
        steps: frames.map((frame, i) => ({title: frame.title, op: opOf(starts, i), state: frameState(def, frame), frame,
          detail: FINAL.has(frame.title) && i === frames.length - 1 ? "すべての操作を終えました。答えと最後の状態は右の「結果」に出ています。" : readable(frame.note ?? frame.detail)})),
        answers: answersFor(def, input, out.result),
        result: out.result,
      };
    };
    def.draw = def.draw || ((el, step, prev, context) => drawFrame(def, el, step.frame, prev && prev.frame, context));
    return def;
  }

  function drawFrame(def, el, frame, prev, context) {
    const figure = def.figure || "batch";
    if (frame.graph) F.graph(el, frame.graph, prev && prev.graph, {title: def.graphTitle, dashed: label => label === "link"});
    if (Array.isArray(frame.values) && frame.values.length && typeof frame.values[0] !== "object") {
      const [l, r] = Array.isArray(frame.active) && frame.active.length === 2 && !Array.isArray(frame.active[0]) ? frame.active : [0, 0];
      F.strip(el, {values: frame.values, prev: prev && prev.values, active: i => l <= i && i < r, title: def.valuesTitle});
    }
    if (Array.isArray(frame.values) && frame.values.length && typeof frame.values[0] === "object") F.cards(el, {items: frame.values, prev: prev && prev.values, title: def.cardsTitle});
    if (Array.isArray(frame.grid) && frame.grid.some(row => row && row.length)) {
      const cells = Array.isArray(frame.active) && Array.isArray(frame.active[0]) ? frame.active : [];
      const active = (r, c) => cells.some(([x, y]) => x === r && y === c);
      const prevGrid = prev && Array.isArray(prev.grid) ? prev.grid : null;
      if (frame.grid.length === 1 && !def.grid2d) F.strip(el, {values: frame.grid[0], prev: prevGrid && prevGrid[0], active: i => active(0, i), title: def.gridTitle, label: def.colLabel});
      else F.grid(el, {rows: frame.grid, prev: prevGrid, active, title: def.gridTitle, rowLabel: def.rowLabel, colLabel: def.colLabel});
    }
    if (Array.isArray(frame.intervals) && frame.intervals.length) F.bars(el, {intervals: frame.intervals, title: def.intervalsTitle});
    // 辺のない根だけの木も描けるよう、表の先頭列の ID も頂点に含める
    const nodeIds = Array.isArray(frame.edges) && figure === "priority"
      ? [...new Set([...frame.edges.flat(), ...(frame.rows || []).map(row => row[0]).filter(Number.isInteger)])].sort((a, b) => a - b) : [];
    if (nodeIds.length) {
      const ids = nodeIds, index = new Map(ids.map((v, i) => [v, i]));
      const rowOf = id => (frame.rows || []).find(row => row[0] === id), prevRowOf = id => (prev && prev.rows || []).find(row => row[0] === id);
      const name = row => (row && def.nodeLabel ? def.nodeLabel(row) : undefined);
      const labels = ids.map(id => name(rowOf(id)) ?? id);
      const before = prev ? {n: ids.length, labels: ids.map(id => name(prevRowOf(id)) ?? (prevRowOf(id) ? id : labels[index.get(id)]))} : null;
      F.graph(el, {n: ids.length, tree: true, edges: frame.edges.map(([u, v]) => [index.get(u), index.get(v)]), labels,
        sublabels: def.nodeLabel ? ids.map(id => `ID ${id}`) : undefined,
        activeVertices: (frame.activeNodes || []).map(id => index.get(id)).filter(i => i !== undefined)}, before, {title: def.graphTitle});
    }
    // 図があるときは表を再生バーの下へ置き、図・説明・再生バーが離れないようにする。
    const hasFigure = el.childElementCount > 0, target = hasFigure && context.details ? context.details : el;
    F.table(target, {columns: frame.columns, rows: frame.rows, prev: prev && {columns: prev.columns, rows: prev.rows},
      title: hasFigure ? (def.tableTitle || "状態の表") : def.tableTitle, tall: true});
    if (!el.childElementCount) el.append(context.h("p", {class: "figure-empty"}, "この手順で表示する図はありません。説明と右の欄で確かめてください。"));
  }

  root.Adapters = {
    batch(model, def) { return wrap(def, input => model.build(def.modelId || def.id, input), out => out.frames); },
    trace(model, def) { def.figure = def.figure || "trace"; return wrap(def, input => model.trace(def.modelId || def.id, input), out => out.steps); },
    drawFrame, frameState, readable,
  };
})(typeof window !== "undefined" ? window : globalThis);
