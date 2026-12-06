// DP・最適化（dp_optimization）のうち、状態空間の探索の図解 6 件の教材用モデル（Frontier DP・Exact Cover・SAT・A*・IDA*・
// 双方向 BFS）。C++ と同じ手順で動かす：
//   frontier_connected_degree_count（frontier_dp.hpp）は辺を入力の順に 1 本ずつ「使う・使わない」で分け、境界の頂点の次数と連結成分の番号を状態にする。
//   ExactCover（exact_cover.hpp）は Dancing Links で、残っている primary 列のうち候補の行が最も少ない列（同数なら左）を選ぶ。
//   SatSolver（sat_solver.hpp）は 2 watched literals の単位伝播と、出現回数が最も多い未定の変数を真から試す DPLL。
//   a_star・ida_star・bidirectional_bfs（a_star.hpp ほか）は頂点 = 状態の小さな有向グラフで動かす（action = 辺の番号）。
// 出力の形は variants_model.js（DPVariants）と同じで、その部品（helpers）を使う。
(function (root) {
  "use strict";
  const V = typeof module !== "undefined" && module.exports ? require("./variants_model.js") : root.DPVariants;
  const {fail, range, integer, list, vec, opt, numbers, choice, recorder, strip, table, grid} = V.helpers;
  const MAX_STEPS = 300;
  const guard = steps => { if (steps.length > MAX_STEPS) fail(`手順が ${MAX_STEPS} を超えました。頂点・辺・行を減らしてください。`); };

  // ---- 入力：小さな有向グラフ -----------------------------------------------------------
  function readGraph(input, {weighted, maxN = 8, maxM = 14}) {
    const n = integer(input.n, 1, maxN, "頂点数 n ");
    const rows = input.edges || [];
    if (!Array.isArray(rows) || rows.length > maxM) fail(`辺は 0〜${maxM} 本にしてください。`);
    const width = weighted ? 3 : 2;
    const edges = rows.map((row, i) => {
      if (!Array.isArray(row) || row.length !== width || row.some(x => !Number.isInteger(x))) fail(`辺の ${i + 1} 行目は「${weighted ? "u v 費用" : "u v"}」の ${width} 個の整数にしてください。`);
      if (row[0] < 0 || row[0] >= n || row[1] < 0 || row[1] >= n) fail(`辺の ${i + 1} 行目：頂点は 0〜${n - 1} にしてください。`);
      if (weighted) integer(row[2], 0, 99, `辺の ${i + 1} 行目の費用 `);
      return {u: row[0], v: row[1], cost: weighted ? row[2] : 1, id: i};
    });
    return {n, edges};
  }
  const out = (edges, v) => edges.filter(e => e.u === v);
  // start からの距離（辺の向きは無視）で列に分け、goal を右端に置く（円に並べると対角線のラベルが中央で重なる）
  function layers(n, edges, source, sink) {
    const adj = range(0, n).map(() => []), dist = Array(n).fill(-1), last = v => v === sink && sink !== source;
    for (const e of edges) { adj[e.u].push(e.v); adj[e.v].push(e.u); }
    dist[source] = 0;
    for (const queue = [source]; queue.length;) { const v = queue.shift(); for (const u of adj[v]) if (dist[u] < 0) { dist[u] = dist[v] + 1; queue.push(u); } }
    const cols = [];
    for (let v = 0; v < n; v++) if (!last(v) && dist[v] >= 0) (cols[dist[v]] = cols[dist[v]] || []).push(v);
    const out = cols.filter(Boolean), lost = range(0, n).filter(v => !last(v) && dist[v] < 0);
    if (lost.length) out.push(lost);
    if (sink !== source) out.push([sink]);
    return out;
  }
  const graphPanel = (title, n, edges, {sub, top, active = [], activeEdges = [], mark = new Set(), labels, columns} = {}) => ({title, graph: {n, directed: true, columns,
    edges: edges.map(e => [e.u, e.v, `#${e.id}${e.cost !== 1 || labels === "cost" ? ` (${e.cost})` : ""}`, mark.has(e.id) ? "mark" : ""]), sub, top, active, activeEdges}});

  // ---- A*（a_star.hpp）------------------------------------------------------------------
  function aStar(input) {
    const {n, edges} = readGraph(input, {weighted: true});
    const h = numbers(input, "h", n, 0, 99, "heuristic h", n);
    const start = integer(input.start, 0, n - 1, "start "), goal = integer(input.goal, 0, n - 1, "goal ");
    const nodes = [{state: start, g: 0, parent: 0, action: -1}], best = new Map([[start, 0]]);
    const queue = [{f: h[start], node: 0}];
    let expanded = 0, hotV = [], hotE = [], result = null;
    const treeEdges = () => new Set(nodes.slice(1).filter((x, id) => best.get(x.state) === id + 1).map(x => x.action));
    const {steps, emit} = recorder(() => {
      const sorted = queue.slice().sort((a, b) => a.f - b.f || a.node - b.node);
      return {state: {expanded, queue: queue.length},
        panels: [graphPanel("状態のグラフ（辺の名前は #action（費用）。上は今の最良の g、下は h。太い辺は最良の g を与えた辺）", n, edges, {labels: "cost", columns: layers(n, edges, start, goal),
          top: range(0, n).map(v => (best.has(v) ? `g=${nodes[best.get(v)].g}` : "")), sub: h.map(x => `h=${x}`), active: hotV, activeEdges: hotE, mark: treeEdges()}),
        table("優先度付きキュー（f, 節の番号 の小さい順に取り出す）", ["f = g + h", "節", "状態", "g", ""], sorted.map(q => [q.f, q.node, nodes[q.node].state, nodes[q.node].g, best.get(nodes[q.node].state) === q.node ? "" : "古い"]), {hot: sorted.length ? [0] : []})]};
    });
    emit(`start = ${start}、goal = ${goal}`, `節 0（状態 ${start}、g = 0）を f = h(${start}) = ${h[start]} でキューに入れます。g の最良を状態ごとに持ち（best）、良い g が見つかるたびに新しい節を作ります。`, -1);
    while (queue.length) {
      let at = 0;
      queue.forEach((q, i) => { if (q.f < queue[at].f || (q.f === queue[at].f && q.node < queue[at].node)) at = i; });
      const entry = queue.splice(at, 1)[0], current = nodes[entry.node];
      hotV = [current.state]; hotE = [];
      if (best.get(current.state) !== entry.node) { emit(`節 ${entry.node} を捨てる`, `状態 ${current.state} にはもっと良い g の節 ${best.get(current.state)} があるので、この古い候補は飛ばします。`); guard(steps); continue; }
      if (current.state === goal) {
        if (h[current.state] !== 0) fail(`goal ${goal} の h が ${h[goal]} です。goal では h = 0 にしてください（C++ は invalid_argument を投げます）。`);
        const states = [], actions = [];
        for (let id = entry.node; ; id = nodes[id].parent) { states.push(nodes[id].state); if (id === 0) break; actions.push(nodes[id].action); }
        states.reverse(); actions.reverse();
        result = {cost: current.g, states, actions, expanded};
        hotE = actions;
        emit(`goal に到達：費用 ${current.g}`, `取り出した節が goal なので終わります。親をたどると ${states.join(" → ")}（action ${list(actions)}）。展開した節は ${expanded} 個。`);
        break;
      }
      ++expanded;
      const notes = [];
      for (const e of out(edges, current.state)) {
        const g = current.g + e.cost;
        if (best.has(e.v) && nodes[best.get(e.v)].g <= g) { notes.push(`#${e.id} → ${e.v}：g = ${g} は今の ${nodes[best.get(e.v)].g} より良くない`); continue; }
        const id = nodes.length;
        nodes.push({state: e.v, g, parent: entry.node, action: e.id}); best.set(e.v, id);
        queue.push({f: g + h[e.v], node: id});
        notes.push(`#${e.id} → ${e.v}：g = ${g}、f = ${g + h[e.v]} で節 ${id} を作る`);
      }
      hotE = out(edges, current.state).map(e => e.id);
      emit(`状態 ${current.state} を展開（f = ${entry.f}）`, `${notes.join("。") || "出る辺がありません"}。`);
      guard(steps);
    }
    hotV = []; hotE = result ? result.actions : [];
    if (!result) emit("nullopt", "キューが空になりました。goal に届きません。");
    return {steps, answers: {}, result: result ? {cost: result.cost, states: vec(result.states), actions: vec(result.actions), expanded: result.expanded} : {cost: "nullopt"}, raw: result};
  }

  // ---- IDA*（ida_star.hpp）---------------------------------------------------------------
  function idaStar(input) {
    const {n, edges} = readGraph(input, {weighted: true});
    const h = numbers(input, "h", n, 0, 99, "heuristic h", n);
    const start = integer(input.start, 0, n - 1, "start "), goal = integer(input.goal, 0, n - 1, "goal ");
    let bound = h[start], expanded = 0, stack = [], nextBound = null, result = null, hotE = [];
    const {steps, emit} = recorder(() => ({state: {bound, next_bound: opt(nextBound), expanded},
      panels: [graphPanel("状態のグラフ（辺の名前は #action（費用）。太い辺はスタックの道。下は h）", n, edges, {labels: "cost", columns: layers(n, edges, start, goal), sub: h.map(x => `h=${x}`),
        active: stack.length ? [stack[stack.length - 1].state] : [], activeEdges: hotE, mark: new Set(stack.slice(1).map(f => f.action))}),
      table("明示スタック（下から根→今の状態。次に調べる辺の番号）", ["状態", "g", "f = g + h", "次の辺"], stack.map(f => [f.state, f.g, f.g + h[f.state], f.entered ? `${f.next} / ${f.edges.length}` : "未展開"]), {hot: stack.length ? [stack.length - 1] : []})]}));
    emit(`bound = h(${start}) = ${bound}`, "f = g + h が bound 以下の範囲だけを深さ優先でたどり、超えた f の最小を次の bound にします。道の上にある状態には戻りません（全体の訪問済み集合は持たない）。", -1);
    for (let round = 0; !result; ++round) {
      nextBound = null;
      stack = [{state: start, g: 0, action: -1, entered: false, edges: [], next: 0}];
      const path = new Set([start]);
      const pop = () => { path.delete(stack[stack.length - 1].state); stack.pop(); };
      if (round) { hotE = []; emit(`bound = ${bound} でやり直す`, "前の回で超えた f の最小を新しい bound にして、start から深さ優先をやり直します。"); guard(steps); }
      while (stack.length) {
        const frame = stack[stack.length - 1];
        if (!frame.entered) {
          const f = frame.g + h[frame.state];
          hotE = frame.action >= 0 ? [frame.action] : [];
          if (f > bound) {
            if (nextBound === null || f < nextBound) nextBound = f;
            emit(`状態 ${frame.state}：f = ${f} > ${bound}`, `bound を超えたので戻ります。次の bound の候補は ${nextBound}。`);
            guard(steps); pop(); continue;
          }
          if (frame.state === goal) {
            if (h[frame.state] !== 0) fail(`goal ${goal} の h が ${h[goal]} です。goal では h = 0 にしてください（C++ は invalid_argument を投げます）。`);
            result = {cost: frame.g, states: stack.map(x => x.state), actions: stack.slice(1).map(x => x.action), expanded};
            hotE = result.actions;
            emit(`goal に到達：費用 ${frame.g}`, `スタックの道 ${result.states.join(" → ")} が答えです（action ${list(result.actions)}）。展開した状態は ${expanded} 個。`);
            break;
          }
          ++expanded; frame.entered = true; frame.edges = out(edges, frame.state);
          const skip = frame.edges.filter(e => path.has(e.v)).map(e => `#${e.id}`);
          emit(`状態 ${frame.state} を展開（g = ${frame.g}、f = ${f}）`, `出る辺 ${frame.edges.length ? frame.edges.map(e => `#${e.id}`).join("・") : "なし"} を順に調べます。${skip.length ? `${skip.join("・")} は道の上の状態へ戻るので飛ばします。` : ""}`);
          guard(steps);
        }
        if (frame.next === frame.edges.length) { pop(); continue; }
        const e = frame.edges[frame.next++];
        if (path.has(e.v)) continue;
        path.add(e.v);
        stack.push({state: e.v, g: frame.g + e.cost, action: e.id, entered: false, edges: [], next: 0});
      }
      if (result) break;
      if (nextBound === null) { hotE = []; emit("nullopt", "bound を超えた状態が無いまま探し尽くしました。goal に届きません。"); break; }
      bound = nextBound;
    }
    return {steps, answers: {}, result: result ? {cost: result.cost, states: vec(result.states), actions: vec(result.actions), expanded: result.expanded} : {cost: "nullopt"}, raw: result};
  }

  // ---- 双方向 BFS（bidirectional_search.hpp）----------------------------------------------
  function bidirectionalSearch(input) {
    const {n, edges} = readGraph(input, {weighted: false});
    const start = integer(input.start, 0, n - 1, "start "), target = integer(input.target, 0, n - 1, "target ");
    const nodes = [[{state: start, parent: 0, action: -1, depth: 0}], [{state: target, parent: 0, action: -1, depth: 0}]];
    const seen = [new Map([[start, 0]]), new Map([[target, 0]])], frontier = [[0], [0]];
    let meet = start === target ? [0, 0] : null, best = 0, expanded = 0, hotV = [], hotE = [];
    const reverse = v => edges.filter(e => e.v === v).map(e => ({to: e.u, action: e.id}));
    const forward = v => out(edges, v).map(e => ({to: e.v, action: e.id}));
    const {steps, emit} = recorder(() => ({state: {expanded, forward_frontier: frontier[0].length, backward_frontier: frontier[1].length},
      panels: [graphPanel("状態のグラフ（上は start からの深さ、下は target からの深さ。太い辺は探索木の辺）", n, edges, {columns: layers(n, edges, start, target),
        top: range(0, n).map(v => (seen[0].has(v) ? `s${nodes[0][seen[0].get(v)].depth}` : "")), sub: range(0, n).map(v => (seen[1].has(v) ? `t${nodes[1][seen[1].get(v)].depth}` : "")),
        active: hotV, activeEdges: hotE, mark: new Set([...nodes[0].slice(1), ...nodes[1].slice(1)].map(x => x.action))}),
      table("frontier（次に展開する層）", ["向き", "状態"], [["start から", list(frontier[0].map(id => nodes[0][id].state))], ["target から", list(frontier[1].map(id => nodes[1][id].state))]])]}));
    emit(`start = ${start}、target = ${target}`, `両端から 1 層ずつ広げます。毎回 frontier の小さい側（同じなら start 側）を展開し、相手側で見た状態に着いたら出会いです。${meet ? "start = target なので長さ 0 で出会っています。" : ""}`, -1);
    while (!meet && frontier[0].length && frontier[1].length) {
      const side = frontier[0].length <= frontier[1].length ? 0 : 1, next = [];
      hotV = frontier[side].map(id => nodes[side][id].state); hotE = [];
      const found = [];
      for (const id of frontier[side]) {
        ++expanded;
        const depth = nodes[side][id].depth;
        for (const e of (side === 0 ? forward : reverse)(nodes[side][id].state)) {
          hotE.push(e.action);
          if (seen[side].has(e.to)) continue;
          const child = nodes[side].length;
          seen[side].set(e.to, child);
          nodes[side].push({state: e.to, parent: id, action: e.action, depth: depth + 1});
          next.push(child);
          if (seen[1 - side].has(e.to)) {
            const other = seen[1 - side].get(e.to), distance = depth + 1 + nodes[1 - side][other].depth;
            found.push(`${e.to}（長さ ${distance}）`);
            if (!meet || distance < best) { best = distance; meet = side === 0 ? [child, other] : [other, child]; }
          }
        }
      }
      frontier[side] = next;
      emit(`${side ? "target" : "start"} 側の層を展開`, `${hotV.join("・")} から${side ? "入る辺を逆向きに" : "出る辺を"}たどり、新しい状態 ${list(next.map(id => nodes[side][id].state))} を得ました。${found.length ? `相手側で見た状態 ${found.join("・")} に着いたので、最短の出会いで止めます。` : ""}`);
      guard(steps);
    }
    hotV = [];
    if (!meet) { hotE = []; emit("nullopt", "片側の frontier が空になりました。target に届きません。"); return {steps, answers: {}, result: {cost: "nullopt"}, raw: null}; }
    const states = [], actions = [];
    for (let id = meet[0]; ; id = nodes[0][id].parent) { states.push(nodes[0][id].state); if (id === 0) break; actions.push(nodes[0][id].action); }
    states.reverse(); actions.reverse();
    for (let id = meet[1]; id !== 0;) { actions.push(nodes[1][id].action); id = nodes[1][id].parent; states.push(nodes[1][id].state); }
    const cost = nodes[0][meet[0]].depth + nodes[1][meet[1]].depth;
    hotE = actions; hotV = [nodes[0][meet[0]].state];
    emit(`出会い：長さ ${cost}`, `start 側の親をたどって ${nodes[0][meet[0]].state} まで、target 側の親をたどって残りをつなぎます：${states.join(" → ")}（action ${list(actions)}）。展開した状態は ${expanded} 個。`);
    return {steps, answers: {}, result: {cost, states: vec(states), actions: vec(actions), expanded}, raw: {cost, states, actions, expanded}};
  }

  // ---- Frontier DP（frontier_dp.hpp）------------------------------------------------------
  function less(a, b) {
    for (let i = 0; i < Math.min(a.length, b.length); ++i) if (a[i] !== b[i]) return a[i] < b[i];
    return a.length < b.length;
  }
  const keyLess = (x, y) => (less(x.degree, y.degree) ? true : less(y.degree, x.degree) ? false : less(x.component, y.component) ? true : less(y.component, x.component) ? false : x.finished < y.finished);
  const keyOf = s => `${s.degree.join(",")}|${s.component.join(",")}|${s.finished ? 1 : 0}`;
  function frontierDp(input) {
    const n = integer(input.n, 0, 7, "頂点数 n ");
    const rows = input.edges || [];
    if (!Array.isArray(rows) || rows.length > 12) fail("辺は 0〜12 本にしてください。");
    const edges = rows.map((row, i) => {
      if (!Array.isArray(row) || row.length !== 2 || row.some(x => !Number.isInteger(x))) fail(`辺の ${i + 1} 行目は「u v」の 2 個の整数にしてください。`);
      if (row[0] < 0 || row[0] >= n || row[1] < 0 || row[1] >= n || row[0] === row[1]) fail(`辺の ${i + 1} 行目：0〜${n - 1} の異なる 2 頂点にしてください（C++ は invalid_argument を投げます）。`);
      return row.slice();
    });
    const kind = choice(input, "kind", ["path", "cycle", "degree"], "数えるもの");
    let required, special = null;
    if (kind === "degree") required = numbers(input, "degrees", n, 0, 2, "指定次数", n);
    else if (kind === "cycle") { required = range(0, n).map(() => 2); if (!n) special = 0; }
    else {
      if (!n) fail("path は頂点が 1 個以上必要です（C++ は invalid_argument を投げます）。");
      const s = integer(input.source, 0, n - 1, "source "), t = integer(input.target, 0, n - 1, "target ");
      if (s === t) { required = range(0, n).map(() => 0); special = n === 1 ? 1 : 0; }
      else { required = range(0, n).map(() => 2); required[s] = required[t] = 1; }
    }
    const last = range(0, n).map(() => edges.length);
    edges.forEach(([u, v], i) => { last[u] = last[v] = i; });
    let dp = [{state: {degree: [], component: [], finished: false}, count: 1}], frontier = [], at = -1, answer = null;
    const label = kind === "path" ? `source と target を端点にする Hamiltonian path の数` : kind === "cycle" ? "Hamiltonian cycle の数" : "指定次数で、使う頂点が連結な辺部分集合の数";
    const {steps, emit} = recorder(() => ({state: {edge: at < 0 ? "—" : at, states: dp.length},
      panels: [{title: `グラフ（下は指定次数。太い辺は処理済み、今の辺は強調）`, graph: {n, edges: edges.map(([u, v], i) => [u, v, `#${i}`, i < at ? "mark" : ""]), sub: required.map(d => `次数 ${d}`), active: frontier, activeEdges: at >= 0 && at < edges.length ? [at] : []}},
        table(`状態（境界の頂点 ${list(frontier)} の次数と成分の番号。std::map の順）`, ["次数", "成分", "finished", "数"], dp.slice(0, 40).map(x => [vec(x.state.degree), vec(x.state.component.map(c => (c < 0 ? "−" : c))), x.state.finished ? "true" : "false", x.count]), {})]}));
    emit(`${label}`, `辺を入力の順に 1 本ずつ「使う・使わない」で分け、境界（まだ辺の残る頂点）だけを状態に持ちます。頂点は最後の辺を処理したら忘れ、そのとき次数が指定どおりかを確かめます。`, -1);
    if (special !== null) {
      answer = special;
      emit(`答え ${answer}`, kind === "cycle" ? "頂点が 0 個なので cycle は 0 個です。" : "source = target なので、頂点が 1 個なら 1、それ以外は 0 です（入力の検査だけ共通の処理で行う）。");
      return {steps, answers: {}, result: {count: answer}, raw: answer};
    }
    const missing = range(0, n).filter(v => required[v] && last[v] === edges.length);
    if (missing.length) { answer = 0; emit("答え 0", `頂点 ${list(missing)} は次数が 1 以上必要なのに辺がありません。`); return {steps, answers: {}, result: {count: 0}, raw: 0}; }
    if (!required.some(d => d)) { answer = 1; emit("答え 1", "指定次数がすべて 0 なので、空の部分グラフ 1 個だけです。"); return {steps, answers: {}, result: {count: 1}, raw: 1}; }
    edges.forEach(([u, v], e) => {
      at = e;
      const active = frontier.slice();
      for (const x of [u, v]) if (!active.includes(x)) active.push(x);
      const a = active.indexOf(u), b = active.indexOf(v);
      const next = new Map();
      let dropped = 0;
      for (const entry of dp) for (let take = 0; take < 2; ++take) {
        const state = {degree: entry.state.degree.slice(), component: entry.state.component.slice(), finished: entry.state.finished};
        while (state.degree.length < active.length) { state.degree.push(0); state.component.push(-1); }
        if (take) {
          if (state.finished || state.degree[a] === required[u] || state.degree[b] === required[v]) { ++dropped; continue; }
          ++state.degree[a]; ++state.degree[b];
          let ca = state.component[a];
          const cb = state.component[b];
          if (ca < 0 && cb < 0) ca = active.length;
          if (ca < 0) ca = cb;
          if (cb >= 0 && ca !== cb) state.component = state.component.map(c => (c === cb ? ca : c));
          state.component[a] = state.component[b] = ca;
        }
        const reduced = {degree: [], component: [], finished: state.finished};
        let valid = true;
        const remaining = new Map();
        for (let j = 0; j < active.length; ++j) {
          const c = state.component[j];
          if (c >= 0 && !remaining.has(c)) remaining.set(c, false);
          if (last[active[j]] === e) { if (state.degree[j] !== required[active[j]]) { valid = false; break; } }
          else { reduced.degree.push(state.degree[j]); reduced.component.push(c); if (c >= 0) remaining.set(c, true); }
        }
        if (!valid) { ++dropped; continue; }
        const closed = [...remaining.values()].filter(x => !x).length;
        if (closed) {
          if (closed !== 1 || remaining.size !== 1 || state.finished) { ++dropped; continue; }
          reduced.finished = true;
        }
        const labels = new Map();
        reduced.component = reduced.component.map(c => { if (c < 0) return c; if (!labels.has(c)) labels.set(c, labels.size); return labels.get(c); });
        const k = keyOf(reduced);
        if (next.has(k)) next.get(k).count += entry.count; else next.set(k, {state: reduced, count: entry.count});
      }
      const forgotten = active.filter(x => last[x] === e);
      frontier = active.filter(x => last[x] !== e);
      dp = [...next.values()].sort((x, y) => (keyLess(x.state, y.state) ? -1 : keyLess(y.state, x.state) ? 1 : 0));
      emit(`辺 #${e}（${u}–${v}）`, `各状態で辺を使う・使わないの 2 通りに分け、同じ状態をまとめました（${dp.length} 状態）。${dropped ? `次数の超過・忘れる頂点の次数違い・閉じた成分が残る、などで ${dropped} 通りを捨てました。` : ""}${forgotten.length ? `頂点 ${list(forgotten)} はこれが最後の辺なので忘れます。` : ""}`);
    });
    at = edges.length;
    const final = dp.find(x => x.state.finished && !x.state.degree.length);
    answer = final ? final.count : 0;
    emit(`答え ${answer}`, `境界が空で finished（使う頂点がちょうど 1 つの成分で閉じた）状態の数が答えです。`);
    return {steps, answers: {}, result: {count: answer}, raw: answer};
  }

  // ---- Exact Cover（exact_cover.hpp）----------------------------------------------------
  function exactCover(input) {
    const primary = integer(input.primary, 0, 8, "primary 列の数 "), secondary = input.secondary === undefined ? 0 : integer(input.secondary, 0, 4, "secondary 列の数 ");
    const columns = primary + secondary;
    const rowsIn = input.rows || [];
    if (!Array.isArray(rowsIn) || rowsIn.length > 10) fail("行は 0〜10 個にしてください。");
    const rowCols = rowsIn.map((row, i) => {
      if (!Array.isArray(row) || row.some(x => !Number.isInteger(x))) fail(`${i + 1} 行目は列の番号を並べてください。`);
      const cs = row.slice().sort((a, b) => a - b);
      if (!cs.length || cs[0] < 0 || cs[cs.length - 1] >= columns || cs[0] >= primary || cs.some((c, k) => k && c === cs[k - 1]))
        fail(`${i + 1} 行目：0〜${columns - 1} の異なる列で、primary 列（0〜${primary - 1}）を 1 個以上含めてください（C++ は invalid_argument を投げます）。`);
      return cs;
    });
    const task = choice(input, "task", ["enumerate", "solve"], "呼ぶ関数");
    // Dancing Links の節：0 が根、1..columns が列の頭
    const N = [], size = range(0, columns + 1).map(() => 0);
    for (let c = 0; c <= columns; ++c) N.push({left: c, right: c, up: c, down: c, column: c, row: -1});
    for (let c = 0; c <= primary; ++c) { N[c].left = c ? c - 1 : primary; N[c].right = c === primary ? 0 : c + 1; }
    rowCols.forEach((cs, r) => {
      const first = N.length, count = cs.length;
      cs.forEach((col, k) => {
        const c = col + 1, id = N.length;
        N.push({left: first + (k + count - 1) % count, right: first + (k + 1) % count, up: N[c].up, down: c, column: c, row: r});
        N[N[c].up].down = id; N[c].up = id; ++size[c];
      });
    });
    const covered = [];
    const cover = c => {
      covered.push(c - 1);
      N[N[c].left].right = N[c].right; N[N[c].right].left = N[c].left;
      for (let r = N[c].down; r !== c; r = N[r].down) for (let j = N[r].right; j !== r; j = N[j].right) { N[N[j].up].down = N[j].down; N[N[j].down].up = N[j].up; --size[N[j].column]; }
    };
    const uncover = c => {
      for (let r = N[c].up; r !== c; r = N[r].up) for (let j = N[r].left; j !== r; j = N[j].left) { ++size[N[j].column]; N[N[j].up].down = j; N[N[j].down].up = j; }
      N[N[c].left].right = c; N[N[c].right].left = c;
      covered.splice(covered.lastIndexOf(c - 1), 1);
    };
    // 表示：列の下に残っている行
    const liveRows = () => {
      const live = new Set();
      for (let c = 1; c <= columns; ++c) if (!covered.includes(c - 1)) for (let r = N[c].down; r !== c; r = N[r].down) live.add(N[r].row);
      return live;
    };
    const selected = [], solutions = [];
    let hotCol = -1;
    const {steps, emit} = recorder(() => {
      const live = liveRows();
      return {state: {selected: vec(selected), solutions: solutions.length},
        panels: [grid("行列（1 = その行が列を覆う。選んだ行は ✓、覆った列・消えた行は −）", rowCols.map((cs, r) => range(0, columns).map(c => (cs.includes(c) ? (selected.includes(r) ? "■" : live.has(r) ? "1" : "−") : ""))), {
          rowLabels: rowCols.map((cs, r) => `行 ${r}${selected.includes(r) ? " ✓" : ""}`),
          colLabels: range(0, columns).map(c => `${c < primary ? "" : "s"}${c}${covered.includes(c) ? " 済" : ` (${size[c + 1]})`}`),
          hot: hotCol >= 0 ? rowCols.map((cs, r) => (cs.includes(hotCol) && live.has(r) ? [r, hotCol] : null)).filter(Boolean) : []}),
        table("見つけた解（行の番号）", ["#", "行"], solutions.map((s, i) => [i, vec(s)]), {hot: solutions.length ? [solutions.length - 1] : []})]};
    });
    emit(`primary ${primary} 列・secondary ${secondary} 列・${rowCols.length} 行`, "primary 列はちょうど 1 回、secondary 列（s）は高々 1 回覆います。列の頭の (数) は残っている候補の行の数です。", -1);
    const limit = task === "solve" ? 1 : Infinity;
    let count = 0;
    const search = () => {
      if (N[0].right === 0) {
        ++count; solutions.push(selected.slice()); hotCol = -1;
        emit(`解 ${count}：行 ${list(selected)}`, task === "solve" ? "solve は最初の解で止めます。" : "残る primary 列が無いので解です。callback は true を返して探索を続けます。");
        guard(steps);
        return count < limit;
      }
      let c = N[0].right;
      for (let j = N[c].right; j !== 0; j = N[j].right) if (size[j] < size[c]) c = j;
      hotCol = c - 1;
      const candidates = [];
      for (let r = N[c].down; r !== c; r = N[r].down) candidates.push(N[r].row);
      emit(`列 ${c - 1} を選ぶ（候補 ${candidates.length} 行）`, `残っている primary 列のうち候補の行が最も少ない列です。${candidates.length ? `行 ${list(candidates)} を順に試します。` : "候補が無いので行き止まりです。"}`);
      guard(steps);
      cover(c);
      for (let r = N[c].down; r !== c; r = N[r].down) {
        selected.push(N[r].row);
        for (let j = N[r].right; j !== r; j = N[j].right) cover(N[j].column);
        hotCol = -1;
        emit(`行 ${N[r].row} を選ぶ`, `行 ${N[r].row} が覆う列 ${list(rowCols[N[r].row])} を覆い、それらと重なる行を消します。`);
        guard(steps);
        if (!search()) return false;
        for (let j = N[r].left; j !== r; j = N[j].left) uncover(N[j].column);
        selected.pop();
        emit(`行 ${N[r].row} を戻す`, "覆った列を逆の順に戻します（Dancing Links は消した節が自分の隣を覚えているので、そのままつなぎ直せる）。");
        guard(steps);
      }
      uncover(c);
      return true;
    };
    search();
    hotCol = -1;
    emit(task === "solve" ? (solutions.length ? `solve = 行 ${list(solutions[0])}` : "solve = nullopt") : `enumerate = ${count}`, task === "solve" ? "最初に見つけた解を返します。" : "通知した解の数を返します。");
    return {steps, answers: {}, result: task === "solve" ? {solution: solutions.length ? vec(solutions[0]) : "nullopt"} : {count}, raw: {count, solutions}};
  }

  // ---- SAT（sat_solver.hpp）--------------------------------------------------------------
  function satSolver(input) {
    const variables = integer(input.variables, 0, 6, "変数の数 ");
    const rows = input.clauses || [];
    if (!Array.isArray(rows) || rows.length > 10) fail("節は 0〜10 個にしてください。");
    const encode = (x, where) => {
      if (!Number.isInteger(x) || x === 0 || x > variables || x < -variables) fail(`${where}のリテラル ${x} は ±1〜±${variables} にしてください（C++ は out_of_range を投げます）。`);
      return x > 0 ? 2 * (x - 1) : 2 * (-x - 1) + 1;
    };
    const clauses = [], dropped = [];
    rows.forEach((row, i) => {
      if (!Array.isArray(row) || row.length > 6) fail(`${i + 1} 番目の節は 0〜6 個のリテラルにしてください。`);
      const c = [...new Set(row.map(x => encode(x, `${i + 1} 番目の節`)))].sort((a, b) => a - b);
      if (c.some((x, k) => k && (x ^ 1) === c[k - 1])) { dropped.push(i + 1); return; }
      clauses.push(c);
    });
    const assumptions = numbers(input, "assumptions", 6, -6, 6, "仮定").map(x => encode(x, "仮定"));
    const show = x => `${x & 1 ? "¬" : ""}x${(x >> 1) + 1}`;
    const watch = range(0, 2 * variables).map(() => []), value = range(0, variables).map(() => -1), trail = [], occurrences = range(0, variables).map(() => 0);
    const decisions = [], decided = new Set();
    let head = 0, hotClause = -1, verdict = null, done = false;
    const truth = x => (value[x >> 1] < 0 ? -1 : value[x >> 1] ^ (x & 1));
    const assign = x => { if (truth(x) >= 0) return truth(x) === 1; value[x >> 1] = 1 ^ (x & 1); trail.push(x); return true; };
    const {steps, emit} = recorder(() => ({state: {head, decisions: decisions.length},
      panels: [strip("変数（T / F / 未定）", value.map(v => (v < 0 ? "−" : v ? "T" : "F")), {labels: range(0, variables).map(v => `x${v + 1}（${occurrences[v]} 回）`)}),
        strip("trail（割り当てた順。[ ] は decision、| は head）", trail.length ? trail.map((x, i) => `${i === head ? "| " : ""}${decided.has(i) ? `[${show(x)}]` : show(x)}`) : ["空"], {hot: trail.length ? [trail.length - 1] : []}),
        table("節（先頭 2 つのリテラルを見張る）", ["#", "リテラル", "状態"], clauses.map((c, i) => [i, c.map((x, k) => `${k < 2 && c.length > 1 ? "*" : ""}${show(x)}${truth(x) === 1 ? "(T)" : truth(x) === 0 ? "(F)" : ""}`).join(" ∨ ") || "（空）",
          c.some(x => truth(x) === 1) ? "充足" : c.every(x => truth(x) === 0) ? "矛盾" : ""]), {hot: hotClause >= 0 ? [hotClause] : []})]}));
    emit(`${variables} 変数・${clauses.length} 節`, `各節のリテラルを並べ替えて重複を除きました。${dropped.length ? `${dropped.join("・")} 番目の節は x と ¬x を両方含む恒真節なので捨てました。` : ""}* は見張るリテラルで、見張りが偽になったときだけその節を調べます。`, -1);
    const finish = (title, detail, v) => { verdict = v; done = true; hotClause = -1; emit(title, detail); };
    let ok = true;
    for (let c = 0; c < clauses.length && ok; ++c) {
      const clause = clauses[c];
      if (!clause.length) { hotClause = c; finish("nullopt", `節 ${c} は空なので充足できません。`, null); ok = false; break; }
      for (const x of clause) ++occurrences[x >> 1];
      if (clause.length === 1) { if (!assign(clause[0])) { hotClause = c; finish("nullopt", `単位節 ${c}（${show(clause[0])}）が前の単位節と矛盾します。`, null); ok = false; } }
      else { watch[clause[0]].push(c); watch[clause[1]].push(c); }
    }
    if (ok) {
      const units = trail.map(show);
      for (const x of assumptions) if (!assign(x)) { finish("nullopt", `仮定 ${show(x)} が単位節や前の仮定と矛盾します。`, null); ok = false; break; }
      if (ok) emit("単位節と仮定を割り当てる", `${units.length ? `単位節から ${units.join("・")}。` : "単位節はありません。"}${assumptions.length ? `仮定 ${assumptions.map(show).join("・")} を割り当てました。` : ""}2 個以上の節は先頭 2 つを見張りに登録しました。`);
    }
    const propagate = notes => {
      while (head < trail.length) {
        const falsified = trail[head++] ^ 1, watched = watch[falsified];
        for (let i = 0; i < watched.length;) {
          const c = watched[i], clause = clauses[c];
          if (clause[0] === falsified) [clause[0], clause[1]] = [clause[1], clause[0]];
          if (truth(clause[0]) === 1) { ++i; continue; }
          let replacement = 2;
          while (replacement < clause.length && truth(clause[replacement]) === 0) ++replacement;
          if (replacement < clause.length) {
            [clause[1], clause[replacement]] = [clause[replacement], clause[1]];
            watch[clause[1]].push(c);
            watched[i] = watched[watched.length - 1]; watched.pop();
            notes.push(`節 ${c} は見張りを ${show(clause[1])} へ移す`);
          } else {
            if (!assign(clause[0])) { hotClause = c; notes.push(`節 ${c} はすべて偽（矛盾）`); return false; }
            notes.push(`節 ${c} から ${show(clause[0])}`);
            ++i;
          }
        }
      }
      return true;
    };
    while (ok && !done) {
      const notes = [];
      hotClause = -1;
      if (!propagate(notes)) {
        emit("矛盾", `単位伝播：${notes.join("、")}。直近の decision まで戻ります。`);
        guard(steps);
        let resumed = false;
        while (decisions.length) {
          const d = decisions[decisions.length - 1];
          while (trail.length > d.mark) { value[trail[trail.length - 1] >> 1] = -1; trail.pop(); }
          head = trail.length; decided.delete(d.mark);
          if (!d.flipped) { d.flipped = true; assign(d.literal ^ 1); resumed = true; hotClause = -1; emit(`${show(d.literal)} を ${show(d.literal ^ 1)} に反転`, `decision ${show(d.literal)} より後の割り当てを消し、反対の値を試します（反転した値は decision ではなく決まった値として扱う）。`); guard(steps); break; }
          decisions.pop();
        }
        if (!resumed) finish("nullopt", "反転できる decision が残っていません。充足不能です。", null);
        continue;
      }
      if (notes.length) { emit("単位伝播", `${notes.join("、")}。`); guard(steps); }
      let variable = -1;
      for (let v = 0; v < variables; ++v) if (value[v] < 0 && (variable < 0 || occurrences[v] > occurrences[variable])) variable = v;
      if (variable < 0) { finish(`充足：${value.map((v, i) => `x${i + 1}=${v ? "T" : "F"}`).join(" ")}`, "すべての変数が決まり、矛盾がありません。", value.map(v => v !== 0)); break; }
      decided.add(trail.length);
      decisions.push({literal: 2 * variable, mark: trail.length, flipped: false});
      assign(2 * variable);
      emit(`decision ${show(2 * variable)}`, `未定の変数のうち節に現れる回数が最も多い x${variable + 1}（${occurrences[variable]} 回）を、まず真にします。`);
      guard(steps);
    }
    const sat = Array.isArray(verdict);
    return {steps, answers: {}, result: {satisfiable: sat ? "true" : "false", assignment: sat ? vec(verdict.map(b => (b ? 1 : 0))) : "nullopt"}, raw: verdict};
  }

  const MODELS = {frontier_dp: frontierDp, exact_cover: exactCover, sat_solver: satSolver, a_star: aStar, ida_star: idaStar, bidirectional_search: bidirectionalSearch};
  const api = {MODES: Object.keys(MODELS), run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    return MODELS[id](input || {});
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.DPSearch = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
