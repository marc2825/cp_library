"use strict";
// Union-Find の派生 15 件（visualizations/union_find/variants_model.js）を、素朴な別実装と乱択で比べる。
const assert = require("node:assert/strict");
const M = require("../../visualizations/union_find/variants_model.js");
let seed = 22061;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const pick = list => list[random(list.length)];

// 辺の集まりで連結成分を求める素朴な道具
function labels(n, edges) {
  const label = Array.from({length: n}, (_, v) => v);
  let changed = true;
  while (changed) { changed = false; for (const [u, v] of edges) { const m = Math.min(label[u], label[v]); if (label[u] !== m || label[v] !== m) { label[u] = label[v] = m; changed = true; } } }
  return label;
}
const connected = (n, edges, u, v) => labels(n, edges)[u] === labels(n, edges)[v];
const componentSize = (n, edges, v) => { const l = labels(n, edges); return l.filter(x => x === l[v]).length; };

let operations = 0, steps = 0;
function check(id, input, answers) {
  const out = M.run(id, input);
  const count = input.ops.length;
  for (const [k, value] of Object.entries(answers)) assert.deepEqual(out.answers[k], value, `${id} op ${k} ${JSON.stringify(input.ops[k])} in ${JSON.stringify(input)}`);
  for (const k of Object.keys(out.answers)) assert.ok(k in answers, `${id}: unexpected answer for op ${k}`);
  for (const step of out.steps) {
    assert.ok(step.op >= -1 && step.op < count, `${id}: step op`);
    assert.equal(typeof step.title, "string");
    assert.ok(step.state && typeof step.state === "object");
  }
  assert.equal(out.steps[0].op, -1);
  out.steps.forEach((step, i) => assert.ok(!i || out.steps[i - 1].op <= step.op, `${id}: steps must follow the order of operations`));
  operations += count; steps += out.steps.length;
  return out;
}

for (let trial = 0; trial < 60; ++trial) {
  const n = 1 + random(8), V = () => random(n);

  // Rollback DSU：merge の記録を積み、undo・rollback で取り除く
  {
    const ops = [], answers = {}, calls = [];
    for (let k = 0; k < 25; ++k) {
      const kind = pick(["merge", "merge", "snapshot", "undo", "rollback", "same", "size"]);
      const edges = calls.filter(Boolean);
      if (kind === "merge") { const u = V(), v = V(); answers[ops.length] = !connected(n, edges, u, v); calls.push(answers[ops.length] ? [u, v] : null); ops.push([kind, u, v]); }
      else if (kind === "snapshot") { answers[ops.length] = calls.length; ops.push([kind]); }
      else if (kind === "undo") { if (!calls.length) continue; calls.pop(); ops.push([kind]); }
      else if (kind === "rollback") { const t = random(calls.length + 1); calls.length = t; ops.push([kind, t]); }
      else if (kind === "same") { const u = V(), v = V(); answers[ops.length] = connected(n, edges, u, v); ops.push([kind, u, v]); }
      else { const v = V(); answers[ops.length] = componentSize(n, edges, v); ops.push([kind, v]); }
    }
    check("rollback", {n, ops}, answers);
  }

  // 付随データの Rollback：保存点はいまの履歴の接頭辞なら使える
  {
    const values = Array.from({length: n}, () => random(21) - 10), ops = [], answers = {}, calls = [], tokens = [];
    let serial = 0;
    for (let k = 0; k < 25; ++k) {
      const kind = pick(["merge", "merge", "snapshot", "undo", "rollback", "same", "sum"]);
      const edges = calls.map(c => c.edge).filter(Boolean);
      if (kind === "merge") { const u = V(), v = V(); answers[ops.length] = !connected(n, edges, u, v); calls.push({edge: answers[ops.length] ? [u, v] : null, serial: ++serial}); ops.push([kind, u, v]); }
      else if (kind === "snapshot") { answers[ops.length] = `保存点 ${tokens.length}`; tokens.push(calls.map(c => c.serial)); ops.push([kind]); }
      else if (kind === "undo") { if (!calls.length) continue; calls.pop(); ops.push([kind]); }
      else if (kind === "rollback") {
        if (!tokens.length) continue;
        const i = random(tokens.length), prefix = tokens[i];
        const valid = prefix.length <= calls.length && prefix.every((x, j) => calls[j].serial === x);
        answers[ops.length] = valid ? "戻した" : "invalid_argument";
        if (valid) calls.length = prefix.length;
        ops.push([kind, i]);
      } else if (kind === "same") { const u = V(), v = V(); answers[ops.length] = connected(n, edges, u, v); ops.push([kind, u, v]); }
      else { const v = V(), l = labels(n, edges); answers[ops.length] = values.reduce((acc, x, w) => acc + (l[w] === l[v] ? x : 0), 0); ops.push([kind, v]); }
    }
    check("rollback_disjoint_set_union_with_data", {values, ops}, answers);
  }

  // 部分永続：時刻 t までの merge だけで連結性とサイズを求める
  {
    const ops = [], answers = {}, merges = [];
    for (let k = 0; k < 20; ++k) {
      const kind = pick(["merge", "merge", "same", "size", "leader"]), t = random(merges.length + 1), upTo = merges.slice(0, t);
      if (kind === "merge") { const u = V(), v = V(); answers[ops.length] = !connected(n, merges, u, v); merges.push([u, v]); ops.push([kind, u, v]); }
      else if (kind === "same") { const u = V(), v = V(); answers[ops.length] = connected(n, upTo, u, v); ops.push([kind, t, u, v]); }
      else if (kind === "size") { const v = V(); answers[ops.length] = componentSize(n, upTo, v); ops.push([kind, t, v]); }
      else { const v = V(); ops.push([kind, t, v]); answers[ops.length - 1] = M.run("partially_persistent_disjoint_set_union", {n, ops}).answers[ops.length - 1];
        assert.ok(connected(n, upTo, v, answers[ops.length - 1]), "leader(t, v) is in v's component at time t"); }
    }
    check("partially_persistent_disjoint_set_union", {n, ops}, answers);
  }

  // 完全永続：版ごとに辺の集まりを持つ
  {
    const ops = [], answers = {}, versions = [[]];
    for (let k = 0; k < 20; ++k) {
      const kind = pick(["merge", "merge", "same", "size"]), r = random(versions.length), edges = versions[r];
      if (kind === "merge") { const u = V(), v = V(); if (connected(n, edges, u, v)) answers[ops.length] = r; else { versions.push([...edges, [u, v]]); answers[ops.length] = versions.length - 1; } ops.push([kind, r, u, v]); }
      else if (kind === "same") { const u = V(), v = V(); answers[ops.length] = connected(n, edges, u, v); ops.push([kind, r, u, v]); }
      else { const v = V(); answers[ops.length] = componentSize(n, edges, v); ops.push([kind, r, v]); }
    }
    check("persistent_disjoint_set_union", {n, ops}, answers);
  }

  // 集約・加算：頂点ごとの値を素朴に持つ
  {
    const values = Array.from({length: n}, () => random(21) - 10), ops = [], answers = {}, edges = [], extra = Array(n).fill(0);
    for (let k = 0; k < 20; ++k) {
      const kind = pick(["merge", "add", "prod", "same", "size"]), l = labels(n, edges);
      if (kind === "merge") { const u = V(), v = V(); answers[ops.length] = l[u] !== l[v]; edges.push([u, v]); ops.push([kind, u, v]); }
      else if (kind === "add") { const v = V(), x = random(11) - 5; extra[v] += x; ops.push([kind, v, x]); }
      else if (kind === "prod") { const v = V(); answers[ops.length] = values.reduce((acc, x, w) => acc + (l[w] === l[v] ? x + extra[w] : 0), 0); ops.push([kind, v]); }
      else if (kind === "same") { const u = V(), v = V(); answers[ops.length] = l[u] === l[v]; ops.push([kind, u, v]); }
      else { const v = V(); answers[ops.length] = componentSize(n, edges, v); ops.push([kind, v]); }
    }
    check("aggregate_disjoint_set_union", {values, ops}, answers);
  }
  {
    const values = Array.from({length: n}, () => random(21) - 10), now = values.slice(), ops = [], answers = {}, edges = [];
    for (let k = 0; k < 20; ++k) {
      const kind = pick(["merge", "add_component", "add_vertex", "get", "component_sum"]), l = labels(n, edges);
      if (kind === "merge") { const u = V(), v = V(); answers[ops.length] = l[u] !== l[v]; edges.push([u, v]); ops.push([kind, u, v]); }
      else if (kind === "add_component") { const v = V(), x = random(11) - 5; now.forEach((_, w) => { if (l[w] === l[v]) now[w] += x; }); ops.push([kind, v, x]); }
      else if (kind === "add_vertex") { const v = V(), x = random(11) - 5; now[v] += x; ops.push([kind, v, x]); }
      else if (kind === "get") { const v = V(); answers[ops.length] = now[v]; ops.push([kind, v]); }
      else { const v = V(); answers[ops.length] = now.reduce((acc, x, w) => acc + (l[w] === l[v] ? x : 0), 0); ops.push([kind, v]); }
    }
    check("additive_disjoint_set_union", {values, ops}, answers);
  }

  // 二部グラフ：2 色塗りで調べる
  {
    const ops = [], answers = {}, edges = [];
    const bipartiteOf = v => {
      const color = Array(n).fill(-1), l = labels(n, edges);
      let ok = true;
      for (let s = 0; s < n; ++s) {
        if (color[s] >= 0 || l[s] !== l[v]) continue;
        color[s] = 0;
        const queue = [s];
        for (let i = 0; i < queue.length; ++i) for (const [a, b] of edges) for (const [x, y] of [[a, b], [b, a]]) {
          if (x !== queue[i]) continue;
          if (color[y] < 0) { color[y] = color[x] ^ 1; queue.push(y); } else if (color[y] === color[x]) ok = false;
        }
      }
      return ok;
    };
    for (let k = 0; k < 20; ++k) {
      const kind = pick(["add_edge", "add_edge", "is_bipartite", "component_is_bipartite", "same", "size"]);
      if (kind === "add_edge") { const u = V(), v = V(); edges.push([u, v]); answers[ops.length] = bipartiteOf(u); ops.push([kind, u, v]); }
      else if (kind === "is_bipartite") { answers[ops.length] = Array.from({length: n}, (_, v) => bipartiteOf(v)).every(Boolean); ops.push([kind]); }
      else if (kind === "component_is_bipartite") { const v = V(); answers[ops.length] = bipartiteOf(v); ops.push([kind, v]); }
      else if (kind === "same") { const u = V(), v = V(); answers[ops.length] = connected(n, edges, u, v); ops.push([kind, u, v]); }
      else { const v = V(); answers[ops.length] = componentSize(n, edges, v); ops.push([kind, v]); }
    }
    check("bipartite_disjoint_set_union", {n, ops}, answers);
  }

  // 区間：[l, r) の隣り合う頂点をつなぎ、新しく併合した回数を数える
  {
    const ops = [], answers = {}, edges = [];
    for (let k = 0; k < 15; ++k) {
      const kind = pick(["merge", "merge", "same", "size"]);
      if (kind === "merge") {
        const l = random(n + 1), r = l + random(n - l + 1);
        let count = 0;
        for (let i = l; i + 1 < r; ++i) if (!connected(n, edges, i, i + 1)) { edges.push([i, i + 1]); ++count; }
        answers[ops.length] = count; ops.push([kind, l, r]);
      } else if (kind === "same") { const u = V(), v = V(); answers[ops.length] = connected(n, edges, u, v); ops.push([kind, u, v]); }
      else { const v = V(); answers[ops.length] = componentSize(n, edges, v); ops.push([kind, v]); }
    }
    check("interval_disjoint_set_union", {n, ops}, answers);
  }

  // マージ履歴木：成功した併合ごとに新しい頂点
  {
    const ops = [], answers = {}, edges = [], top = Array.from({length: n}, (_, v) => v);
    let next = n;
    for (let k = 0; k < 15; ++k) {
      const kind = pick(["merge", "merge", "same", "component_root"]), l = labels(n, edges);
      if (kind === "merge") {
        const u = V(), v = V();
        if (l[u] === l[v]) answers[ops.length] = top[l[u]];
        else { edges.push([u, v]); const m = labels(n, edges); for (let w = 0; w < n; ++w) top[m[w]] = m[w] === m[u] ? next : top[m[w]]; answers[ops.length] = next++; }
        ops.push([kind, u, v]);
      } else if (kind === "same") { const u = V(), v = V(); answers[ops.length] = l[u] === l[v]; ops.push([kind, u, v]); }
      else { const v = V(); answers[ops.length] = top[l[v]]; ops.push([kind, v]); }
    }
    const out = check("merge_tree", {n, ops}, answers);
    assert.equal(out.result.parent.length, next);
  }

  // 動的：ラベルの辞書と辺の集まり
  {
    const names = ["a", "b", "c", "d", "e", "f", "g"], ops = [], answers = {}, seen = [], edges = [];
    const id = key => { if (!seen.includes(key)) seen.push(key); return seen.indexOf(key); };
    for (let k = 0; k < 20; ++k) {
      const kind = pick(["merge", "merge", "same", "size", "contains"]), a = pick(names), b = pick(names);
      if (kind === "contains") { answers[ops.length] = seen.includes(a); ops.push([kind, a]); continue; }
      if (kind === "size") { const x = id(a); answers[ops.length] = componentSize(seen.length, edges, x); ops.push([kind, a]); continue; }
      const x = id(a), y = id(b), together = connected(seen.length, edges, x, y);
      if (kind === "merge") { answers[ops.length] = !together; edges.push([x, y]); } else answers[ops.length] = together;
      ops.push([kind, a, b]);
    }
    const out = check("dynamic_disjoint_set_union", {ops}, answers);
    assert.deepEqual(out.result.labels, seen);
  }

  // 非可換群：採用した制約で P を幅優先探索して比べる
  {
    const {op, inverse, E} = M.group, perms = ["012", "021", "102", "120", "201", "210"], ops = [], answers = {}, accepted = [];
    const potentials = () => {
      const P = Array(n).fill(null);
      for (let s = 0; s < n; ++s) {
        if (P[s] !== null) continue;
        P[s] = E;
        const queue = [s];
        for (let i = 0; i < queue.length; ++i) for (const [u, v, w] of accepted) {
          if (u === queue[i] && P[v] === null) { P[v] = op(P[u], w); queue.push(v); }
          if (v === queue[i] && P[u] === null) { P[u] = op(P[v], inverse(w)); queue.push(u); }
        }
      }
      return P;
    };
    for (let k = 0; k < 20; ++k) {
      const kind = pick(["merge", "merge", "diff", "same"]), u = V(), v = V(), together = connected(n, accepted, u, v), P = potentials();
      if (kind === "merge") {
        const w = pick(perms);
        if (!together) { accepted.push([u, v, w]); answers[ops.length] = "Merged"; }
        else answers[ops.length] = op(inverse(P[u]), P[v]) === w ? "AlreadyConsistent" : "Contradiction";
        ops.push([kind, u, v, w]);
      } else if (kind === "diff") { answers[ops.length] = together ? op(inverse(P[u]), P[v]) : "nullopt"; ops.push([kind, u, v]); }
      else { answers[ops.length] = together; ops.push([kind, u, v]); }
    }
    check("group_potentialized_disjoint_set_union", {n, ops}, answers);
  }

  // 完全動的：生きている辺で連結性を求める
  {
    const ops = [], answers = {}, edges = [];
    for (let k = 0; k < 25; ++k) {
      const kind = pick(["add_edge", "add_edge", "remove_edge", "connected", "component_size", "component_count"]), live = edges.filter(e => e.active).map(e => [e.u, e.v]);
      if (kind === "add_edge") { const u = V(), v = V(); answers[ops.length] = edges.length; edges.push({u, v, active: true}); ops.push([kind, u, v]); }
      else if (kind === "remove_edge") { const id = random(edges.length + 2); answers[ops.length] = id < edges.length && edges[id].active; if (answers[ops.length]) edges[id].active = false; ops.push([kind, id]); }
      else if (kind === "connected") { const u = V(), v = V(); answers[ops.length] = connected(n, live, u, v); ops.push([kind, u, v]); }
      else if (kind === "component_size") { const v = V(); answers[ops.length] = componentSize(n, live, v); ops.push([kind, v]); }
      else { answers[ops.length] = new Set(labels(n, live)).size; ops.push([kind]); }
    }
    if (edges.length <= 20) check("fully_dynamic_connectivity", {n, ops}, answers);
  }

  // Parallel：区間の各位置を素朴につなぐ
  {
    const ops = [], answers = {}, edges = [];
    for (let k = 0; k < 12; ++k) {
      const kind = pick(["merge_ranges", "merge_ranges", "merge", "same", "size"]);
      if (kind === "merge_ranges") { const a = random(n + 1), b = random(n + 1), length = random(Math.min(n - a, n - b) + 1); for (let i = 0; i < length; ++i) edges.push([a + i, b + i]); ops.push([kind, a, b, length]); }
      else if (kind === "merge") { const u = V(), v = V(); answers[ops.length] = !connected(n, edges, u, v); edges.push([u, v]); ops.push([kind, u, v]); }
      else if (kind === "same") { const u = V(), v = V(); answers[ops.length] = connected(n, edges, u, v); ops.push([kind, u, v]); }
      else { const v = V(); answers[ops.length] = componentSize(n, edges, v); ops.push([kind, v]); }
    }
    check("parallel_disjoint_set_union", {n, ops}, answers);
  }

  // 橋：各辺を除いて両端が離れるかで数える
  {
    const ops = [], answers = {}, edges = [];
    const bridges = () => edges.filter((e, i) => !connected(n, edges.filter((_, j) => j !== i), e[0], e[1]));
    for (let k = 0; k < 15; ++k) {
      const kind = pick(["add_edge", "add_edge", "bridge_count", "same", "two_edge_connected"]);
      if (kind === "add_edge") { const u = V(), v = V(); edges.push([u, v]); ops.push([kind, u, v]); }
      else if (kind === "bridge_count") { answers[ops.length] = bridges().length; ops.push([kind]); }
      else if (kind === "same") { const u = V(), v = V(); answers[ops.length] = connected(n, edges, u, v); ops.push([kind, u, v]); }
      else { const u = V(), v = V(), b = new Set(bridges()); answers[ops.length] = connected(n, edges.filter(e => !b.has(e)), u, v); ops.push([kind, u, v]); }
    }
    check("incremental_bridge_connectivity", {n, ops}, answers);
  }

  // オフライン：時刻ごとに有効な辺の多重集合で調べる
  {
    const ops = [], answers = {}, multiset = [];
    let recorded = 0;
    for (let k = 0; k < 14 && recorded < 16; ++k) {
      const kind = pick(["add_edge", "add_edge", "remove_edge", "add_query"]), u = V(), v = V();
      if (kind === "add_edge") { multiset.push([Math.min(u, v), Math.max(u, v)]); ++recorded; }
      else if (kind === "remove_edge") {
        const i = multiset.findIndex(([a, b]) => a === Math.min(u, v) && b === Math.max(u, v));
        answers[ops.length] = i >= 0;
        if (i >= 0) { multiset.splice(i, 1); ++recorded; }
      } else { answers[ops.length] = connected(n, multiset, u, v); ++recorded; }
      ops.push([kind, u, v]);
    }
    check("offline_dynamic_connectivity", {n, ops}, answers);
  }
}

// 誤った入力は理由を示して止める（無限ループや別の例外にしない）
for (const [id, input] of [
  ["rollback", {n: 3, ops: [["undo"]]}], ["rollback", {n: 3, ops: [["rollback", 2]]}], ["rollback", {n: 3, ops: [["merge", 0, 3]]}],
  ["rollback_disjoint_set_union_with_data", {values: [], ops: []}], ["rollback_disjoint_set_union_with_data", {values: [1], ops: [["rollback", 0]]}],
  ["partially_persistent_disjoint_set_union", {n: 3, ops: [["same", 1, 0, 1]]}], ["persistent_disjoint_set_union", {n: 3, ops: [["merge", 1, 0, 1]]}],
  ["aggregate_disjoint_set_union", {values: [1, 2.5], ops: []}], ["additive_disjoint_set_union", {values: [1], ops: [["get", 1]]}],
  ["bipartite_disjoint_set_union", {n: 0, ops: []}], ["interval_disjoint_set_union", {n: 4, ops: [["merge", 3, 2]]}],
  ["merge_tree", {n: 3, ops: [["merge", 0, -1]]}], ["dynamic_disjoint_set_union", {ops: [["merge", "a b", "c"]]}],
  ["group_potentialized_disjoint_set_union", {n: 3, ops: [["merge", 0, 1, "112"]]}], ["fully_dynamic_connectivity", {n: 3, ops: [["connected", 0, 5]]}],
  ["parallel_disjoint_set_union", {n: 4, ops: [["merge_ranges", 0, 2, 3]]}], ["incremental_bridge_connectivity", {n: 2, ops: [["add_edge", 0, 2]]}],
  ["offline_dynamic_connectivity", {n: 2, ops: [["add_query", 0, 2]]}], ["rollback", {n: 2, ops: [["bogus"]]}], ["rollback", null],
]) assert.throws(() => M.run(id, input), Error, `${id} ${JSON.stringify(input)}`);
// remove_edge の失敗は例外にせず false（C++ と同じ）
assert.deepEqual(M.run("offline_dynamic_connectivity", {n: 2, ops: [["remove_edge", 0, 1], ["add_query", 0, 1]]}).answers, {0: false, 1: false});
assert.deepEqual(M.run("fully_dynamic_connectivity", {n: 2, ops: [["remove_edge", 0]]}).answers, {0: false});

console.log(`union-find variants model: ${M.ids.length} modes, ${operations} random operations, ${steps} steps compared with brute force`);
