"use strict";
// ordered_structure の 25 件（visualizations/ordered_structure/variants_model.js）を、配列で書いた素朴な別実装と乱択で比べる。
const assert = require("node:assert/strict");
const M = require("../../visualizations/ordered_structure/variants_model.js");
let seed = 712367;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const pick = list => list[random(list.length)];
const values = (n, lo, hi) => Array.from({length: n}, () => lo + random(hi - lo + 1));
const interval = n => { const l = random(n + 1), r = l + random(n - l + 1); return [l, r]; };
const sorted = list => list.slice().sort((a, b) => a - b);
const removeOne = (list, x) => { const i = list.indexOf(x); if (i >= 0) list.splice(i, 1); return i >= 0; };
const nullable = v => (v === undefined ? null : v);

let operations = 0, steps = 0;
function check(id, input, answers) {
  const out = M.run(id, input), count = input.ops.length;
  for (const [k, value] of Object.entries(answers)) assert.deepEqual(out.answers[k], value, `${id} op ${k} ${JSON.stringify(input.ops[k])} in ${JSON.stringify(input)}`);
  for (const k of Object.keys(out.answers)) assert.ok(k in answers, `${id}: unexpected answer for op ${k} ${JSON.stringify(input.ops[k])}`);
  for (const step of out.steps) {
    assert.ok(step.op >= -1 && step.op < count, `${id}: step op`);
    assert.equal(typeof step.title, "string");
    assert.ok(step.state && typeof step.state === "object");
    assert.ok(Array.isArray(step.panels) && step.panels.length, `${id}: panels`);
  }
  assert.equal(out.steps[0].op, -1);
  out.steps.forEach((step, i) => assert.ok(!i || out.steps[i - 1].op <= step.op, `${id}: steps must follow the order of operations`));
  for (let k = 0; k < count; ++k) assert.ok(out.steps.some(step => step.op === k), `${id}: op ${k} has no step`);
  operations += count; steps += out.steps.length;
  return out;
}
// 操作を count 個作る。make(ops, answers) が 1 個足す
function build(count, make) {
  const ops = [], answers = {};
  for (let k = 0; k < count; ++k) make((op, answer) => { if (answer !== undefined) answers[ops.length] = answer; ops.push(op); });
  return {ops, answers};
}

// ---- 多重集合（Treap・RBST・Splay 木・赤黒木・重み平衡木）と集合（ordered_set） ----
function multisetCase(id, {lowerBound = false, unique = false} = {}) {
  const initial = values(random(10), 0, 9), set = [];
  for (const x of initial) if (!unique || !set.includes(x)) set.push(x);
  const {ops, answers} = build(10, add => {
    const kind = pick(["insert", "insert", "erase", "count", "order_of_key", "kth"].concat(lowerBound ? ["lower_bound"] : []));
    const x = random(11) - 1;
    if (kind === "insert") {
      if (set.length >= 20) { add(["count", x], set.filter(y => y === x).length); return; }
      const fresh = !set.includes(x);
      if (!unique || fresh) set.push(x);
      add(["insert", x], unique ? fresh : undefined);
    } else if (kind === "erase") add(["erase", x], removeOne(set, x));
    else if (kind === "count") add(["count", x], set.filter(y => y === x).length);
    else if (kind === "order_of_key") add(["order_of_key", x], set.filter(y => y < x).length);
    else if (kind === "kth") { const k = random(set.length + 2); add(["kth", k], nullable(sorted(set)[k])); }
    else add(["lower_bound", x], nullable(sorted(set).find(y => y >= x)));
  });
  check(id, {values: initial, ops}, answers);
}

// ---- 列（暗黙の Treap・遅延つき）。答えは図と同じ文字列 ----
const SHOW = {sum: String, min: String, concat: String, sum_add: String, min_add: String};
const PRODUCT = {
  sum: list => String(list.reduce((s, x) => s + x, 0)),
  sum_add: list => String(list.reduce((s, x) => s + x, 0)),
  min: list => (list.length ? String(Math.min(...list)) : "∞"),
  min_add: list => (list.length ? String(Math.min(...list)) : "∞"),
  concat: list => (list.length ? list.join("") : "ε"),
};
const letters = "abcdefghij";
const element = monoid => (monoid === "concat" ? pick(letters) + (random(3) ? "" : pick(letters)) : random(21) - 10);
const text = (monoid, x) => SHOW[monoid](x);
function sequenceOp(seq, monoid, lazy, add, {limit = 16, version} = {}) {
  const prefix = version === undefined ? [] : [version], n = seq.length;
  const kinds = ["insert", "erase", "set", "get", "prod", "all_prod", "reverse", "move"].concat(lazy ? ["apply", "apply"] : []);
  let kind = pick(kinds);
  if (n === 0 && ["erase", "set", "get"].includes(kind)) kind = "insert";
  if (kind === "insert" && n >= limit) kind = "prod";
  if (kind === "insert") { const p = random(n + 1), x = element(monoid); seq.splice(p, 0, x); return add(["insert", ...prefix, p, text(monoid, x)]); }
  if (kind === "erase") { const p = random(n); seq.splice(p, 1); return add(["erase", ...prefix, p]); }
  if (kind === "set") { const p = random(n), x = element(monoid); seq[p] = x; return add(["set", ...prefix, p, text(monoid, x)]); }
  if (kind === "get") { const p = random(n); return add(["get", ...prefix, p], text(monoid, seq[p])); }
  if (kind === "all_prod") return add(["all_prod", ...prefix], PRODUCT[monoid](seq));
  const [l, r] = interval(n);
  if (kind === "prod") return add(["prod", ...prefix, l, r], PRODUCT[monoid](seq.slice(l, r)));
  if (kind === "reverse") { seq.splice(l, r - l, ...seq.slice(l, r).reverse()); return add(["reverse", ...prefix, l, r]); }
  if (kind === "apply") { const f = random(21) - 10; for (let i = l; i < r; ++i) seq[i] += f; return add(["apply", ...prefix, l, r, f]); }
  // move：[l, r) を抜き出し、残りの列の位置 p に入れる
  const part = seq.splice(l, r - l), p = random(seq.length + 1);
  seq.splice(p, 0, ...part);
  return add(["move", ...prefix, l, r, p]);
}
function sequenceCase(id, monoid, lazy) {
  const seq = Array.from({length: random(9)}, () => element(monoid)), initial = seq.map(x => text(monoid, x));
  const {ops, answers} = build(10, add => sequenceOp(seq, monoid, lazy, add));
  check(id, {values: initial, monoid, ops}, answers);
}

// ---- 永続な列（RBST セグ木・永続遅延 RBST）。更新は新しい版を返す ----
function persistentSequenceCase(id, monoid, lazy) {
  const first = Array.from({length: random(7)}, () => element(monoid)), versions = [first];
  const {ops, answers} = build(10, add => {
    const v = random(versions.length), kind = random(6);
    if (kind === 0 && versions.length <= 27) {
      const p = random(versions[v].length + 1);
      versions.push(versions[v].slice(0, p), versions[v].slice(p));
      return add(["split", v, p], `版 ${versions.length - 2}・版 ${versions.length - 1}`);
    }
    if (kind === 1 && versions.length <= 28) {
      const w = random(versions.length);
      if (versions[v].length + versions[w].length <= 16) { versions.push(versions[v].concat(versions[w])); return add(["concat", v, w], `版 ${versions.length - 1}`); }
    }
    const seq = versions[v].slice();
    let made = false;
    sequenceOp(seq, monoid, lazy, (op, answer) => {
      if (answer !== undefined) return add(op, answer);
      if (versions.length >= 29) { add(["all_prod", v], PRODUCT[monoid](versions[v])); return; }
      versions.push(seq); made = true;
      add(op, `版 ${versions.length - 1}`);
    }, {version: v});
    return made;
  });
  check(id, {values: first.map(x => text(monoid, x)), monoid, ops}, answers);
}

// ---- Finger Tree（永続の両端キュー。split・concat） ----
function fingerCase() {
  const monoid = pick(["concat", "sum"]), versions = Array.from({length: 1 + random(3)}, () => Array.from({length: random(6)}, () => element(monoid)));
  const lines = versions.map(seq => (seq.length ? seq.map(x => text(monoid, x)).join(" ") : "-"));
  const {ops, answers} = build(10, add => {
    const v = random(versions.length), seq = versions[v], kind = pick(["push_front", "push_back", "pop_front", "pop_back", "front", "back", "get", "prod", "all_prod", "split", "concat"]);
    const room = versions.length < 28;
    if ((kind === "push_front" || kind === "push_back") && room && seq.length < 24) {
      const x = element(monoid); versions.push(kind === "push_front" ? [x, ...seq] : [...seq, x]);
      return add([kind, v, text(monoid, x)], `版 ${versions.length - 1}`);
    }
    if ((kind === "pop_front" || kind === "pop_back") && room && seq.length) {
      const x = kind === "pop_front" ? seq[0] : seq[seq.length - 1];
      versions.push(kind === "pop_front" ? seq.slice(1) : seq.slice(0, -1));
      return add([kind, v], `${text(monoid, x)}（版 ${versions.length - 1}）`);
    }
    if (kind === "front" && seq.length) return add([kind, v], text(monoid, seq[0]));
    if (kind === "back" && seq.length) return add([kind, v], text(monoid, seq[seq.length - 1]));
    if (kind === "get" && seq.length) { const p = random(seq.length); return add([kind, v, p], text(monoid, seq[p])); }
    if (kind === "split" && versions.length < 27) {
      const p = random(seq.length + 1); versions.push(seq.slice(0, p), seq.slice(p));
      return add([kind, v, p], `版 ${versions.length - 2}・版 ${versions.length - 1}`);
    }
    if (kind === "concat" && room) {
      const w = random(versions.length);
      if (seq.length + versions[w].length <= 24) { versions.push(seq.concat(versions[w])); return add([kind, v, w], `版 ${versions.length - 1}`); }
    }
    if (kind === "prod") { const [l, r] = interval(seq.length); return add([kind, v, l, r], PRODUCT[monoid](seq.slice(l, r))); }
    return add(["all_prod", v], PRODUCT[monoid](seq));
  });
  check("finger_tree", {lines, monoid, ops}, answers);
}

// ---- Dynamic Bit Vector ----
function bitVectorCase() {
  const bits = values(random(12), 0, 1), initial = bits.slice();
  const {ops, answers} = build(10, add => {
    const n = bits.length, kind = pick(["insert", "insert", "erase", "set", "access", "rank", "select"]);
    if (kind === "insert" || !n) { const p = random(n + 1), b = random(2); bits.splice(p, 0, b); return add(["insert", p, b]); }
    if (kind === "erase") { const p = random(n); return add(["erase", p], bits.splice(p, 1)[0]); }
    if (kind === "set") { const p = random(n), b = random(2); bits[p] = b; return add(["set", p, b]); }
    if (kind === "access") { const p = random(n); return add(["access", p], bits[p]); }
    const b = random(2);
    if (kind === "rank") { const end = random(n + 1); return add(["rank", b, end], bits.slice(0, end).filter(x => x === b).length); }
    const k = random(n + 1), where = bits.map((x, i) => (x === b ? i : -1)).filter(i => i >= 0);
    return add(["select", b, k], k < where.length ? where[k] : -1);
  });
  check("dynamic_bit_vector", {bits: initial, ops}, answers);
}

// ---- 永続スタック・永続キュー ----
function stackCase() {
  const initial = values(random(6), -9, 9), versions = [[]], parent = [0];
  initial.forEach((x, i) => { parent.push(i); versions.push(versions[i].concat([{id: i + 1, x}])); });
  let nodes = initial.length + 1;
  const root = v => (versions[v].length ? versions[v][versions[v].length - 1].id : 0);
  const {ops, answers} = build(10, add => {
    const v = random(versions.length), kind = pick(["push", "push", "pop", "top", "size"]);
    if (kind === "push" && nodes < 30 && versions.length < 40) {
      const x = random(19) - 9, id = nodes++;
      versions.push(versions[v].concat([{id, x}]));
      return add(["push", v, x], `版 ${versions.length - 1}（root = ${id}）`);
    }
    if (kind === "pop" && versions[v].length) { versions.push(versions[v].slice(0, -1)); return add(["pop", v], `版 ${versions.length - 1}（root = ${root(versions.length - 1)}）`); }
    if (kind === "top" && versions[v].length) return add(["top", v], versions[v][versions[v].length - 1].x);
    return add(["size", v], versions[v].length);
  });
  check("persistent_stack", {values: initial, ops}, answers);
}
function queueCase() {
  const initial = values(random(6), -9, 9), versions = [[]];
  initial.forEach((x, i) => versions.push(versions[i].concat([x])));
  let nodes = initial.length + 1;
  const {ops, answers} = build(10, add => {
    const v = random(versions.length), q = versions[v], kind = pick(["push", "push", "pop", "front", "back", "size"]);
    if (kind === "push" && nodes < 30) { const x = random(19) - 9; ++nodes; versions.push(q.concat([x])); return add(["push", v, x], `版 ${versions.length - 1}`); }
    if (kind === "pop" && q.length) { versions.push(q.slice(1)); return add(["pop", v], `版 ${versions.length - 1}`); }
    if (kind === "front" && q.length) return add(["front", v], q[0]);
    if (kind === "back" && q.length) return add(["back", v], q[q.length - 1]);
    return add(["size", v], q.length);
  });
  check("persistent_queue", {values: initial, ops}, answers);
}

// ---- 永続セグメント木（版 0 は全部 e()）。root の番号は増えていくことだけ確かめる ----
function persistentSegmentTreeCase() {
  const n = 1 + random(8), monoid = pick(["sum", "min", "max"]);
  const e = {sum: 0, min: Infinity, max: -Infinity}[monoid], op = {sum: (a, b) => a + b, min: Math.min, max: Math.max}[monoid];
  const show = x => (x === Infinity ? "∞" : x === -Infinity ? "−∞" : String(x));
  const versions = [Array(n).fill(e)], roots = [];
  const ops = [], answers = {}, patterns = {};
  for (let k = 0; k < 10; ++k) {
    const v = random(versions.length), kind = pick(["set", "set", "get", "prod"]);
    if (kind === "set") { const p = random(n), x = random(19) - 9, next = versions[v].slice(); next[p] = x; versions.push(next); patterns[ops.length] = versions.length - 1; ops.push(["set", v, p, x]); }
    else if (kind === "get") { const p = random(n); answers[ops.length] = show(versions[v][p]); ops.push(["get", v, p]); }
    else { const [l, r] = interval(n); answers[ops.length] = show(versions[v].slice(l, r).reduce((a, b) => op(a, b), e)); ops.push(["prod", v, l, r]); }
  }
  const out = M.run("persistent_segment_tree", {n, monoid, ops});
  for (const [k, version] of Object.entries(patterns)) {
    const m = /^版 (\d+)（root = (\d+)）$/.exec(out.answers[k]);
    assert.ok(m && Number(m[1]) === version, `persistent_segment_tree set answer ${out.answers[k]}`);
    roots.push(Number(m[2]));
    answers[k] = out.answers[k];
  }
  roots.forEach((r, i) => assert.ok(!i || roots[i - 1] < r, "persistent_segment_tree: new roots get new numbers"));
  check("persistent_segment_tree", {n, monoid, ops}, answers);
}

// ---- 永続セグ木による区間の k 番目 ----
function orderStatisticsCase() {
  const a = values(1 + random(10), -5, 9), n = a.length;
  const {ops, answers} = build(8, add => {
    const [l, r] = interval(n), part = sorted(a.slice(l, r)), kind = pick(["kth_smallest", "count_less", "range_freq"]);
    if (kind === "kth_smallest") { const k = random(r - l + 2); return add([kind, l, r, k], nullable(part[k])); }
    const x = random(17) - 6;
    if (kind === "count_less") return add([kind, l, r, x], part.filter(y => y < x).length);
    const y = random(17) - 6;
    return add([kind, l, r, x, y], part.filter(z => x <= z && z < y).length);
  });
  check("persistent_order_statistics", {values: a, ops}, answers);
}

// ---- 永続平衡二分探索木（多重集合の版） ----
function persistentBSTCase() {
  const initial = values(random(6), 0, 9), versions = [[]];
  initial.forEach((x, i) => versions.push(versions[i].concat([x])));
  const {ops, answers} = build(10, add => {
    const v = random(versions.length), set = versions[v], x = random(11) - 1, kind = pick(["insert", "insert", "erase", "count", "order_of_key", "kth"]);
    if (kind === "insert" && set.length < 15 && versions.length < 29) { versions.push(set.concat([x])); return add(["insert", v, x], `版 ${versions.length - 1}`); }
    if (kind === "erase" && versions.length < 29) { const next = set.slice(); removeOne(next, x); versions.push(next); return add(["erase", v, x], `版 ${versions.length - 1}`); }
    if (kind === "kth") { const k = random(set.length + 2); return add(["kth", v, k], nullable(sorted(set)[k])); }
    if (kind === "order_of_key") return add(["order_of_key", v, x], set.filter(y => y < x).length);
    return add(["count", v, x], set.filter(y => y === x).length);
  });
  check("persistent_balanced_bst", {values: initial, ops}, answers);
}

// ---- ヒープ（Leftist・Skew・永続 Leftist・Radix・削除可能・両端） ----
const best = (list, order) => (order === "greater" ? Math.min(...list) : Math.max(...list));
function meldableCase(id) {
  const order = pick(["less", "greater"]), heaps = Array.from({length: 1 + random(3)}, () => values(random(5), -9, 9));
  const lines = heaps.map(h => (h.length ? h.join(" ") : "-"));
  const {ops, answers} = build(10, add => {
    const h = random(heaps.length), kind = pick(["push", "push", "pop", "top", "size", "meld"]), total = heaps.reduce((s, x) => s + x.length, 0);
    if (kind === "push" && total < 23) { const x = random(19) - 9; heaps[h].push(x); return add(["push", h, x]); }
    if (kind === "pop" && heaps[h].length) { removeOne(heaps[h], best(heaps[h], order)); return add(["pop", h]); }
    if (kind === "top" && heaps[h].length) return add(["top", h], best(heaps[h], order));
    if (kind === "meld" && heaps.length > 1) {
      const g = (h + 1 + random(heaps.length - 1)) % heaps.length;
      heaps[h].push(...heaps[g]); heaps[g] = [];
      return add(["meld", h, g]);
    }
    return add(["size", h], heaps[h].length);
  });
  check(id, {heaps: lines, order, ops}, answers);
}
function persistentHeapCase() {
  const order = pick(["less", "greater"]), versions = [[]];
  const ops = [], answers = {}, made = {};
  for (let k = 0; k < 12; ++k) {
    const v = random(versions.length), heap = versions[v], kind = pick(["push", "push", "pop", "meld", "top", "size", "build"]);
    if (versions.length >= 29) { answers[ops.length] = heap.length; ops.push(["size", v]); continue; }
    if (kind === "push" && heap.length < 15) { const x = random(19) - 9; versions.push(heap.concat([x])); made[ops.length] = versions.length - 1; ops.push(["push", v, x]); continue; }
    if (kind === "pop" && heap.length) { const next = heap.slice(); removeOne(next, best(heap, order)); versions.push(next); made[ops.length] = versions.length - 1; ops.push(["pop", v]); continue; }
    if (kind === "meld") {
      const w = random(versions.length);
      if (heap.length + versions[w].length <= 16) { versions.push(heap.concat(versions[w])); made[ops.length] = versions.length - 1; ops.push(["meld", v, w]); continue; }
    }
    if (kind === "build") { const list = values(random(6), -9, 9); versions.push(list); made[ops.length] = versions.length - 1; ops.push(["build", list]); continue; }
    if (kind === "top" && heap.length) { answers[ops.length] = best(heap, order); ops.push(["top", v]); continue; }
    answers[ops.length] = heap.length; ops.push(["size", v]);
  }
  const out = M.run("persistent_leftist_heap", {order, ops});
  for (const [k, version] of Object.entries(made)) {
    assert.match(out.answers[k], new RegExp(`^版 ${version}（root = \\d+）$`), `persistent_leftist_heap op ${k}`);
    answers[k] = out.answers[k];
  }
  check("persistent_leftist_heap", {order, ops}, answers);
}
function radixCase() {
  const items = Array.from({length: random(6)}, (_, i) => [random(20), letters[i]]), live = items.slice(), popped = [];
  let last = 0, next = items.length;
  const ops = [], expectKeys = {}, plain = {};
  for (let k = 0; k < 10; ++k) {
    const kind = pick(["push", "pop", "pop", "top", "size"]);
    if ((kind === "push" || !live.length) && next < 10) { const key = last + random(12), value = letters[next++]; live.push([key, value]); ops.push(["push", key, value]); continue; }
    if (kind === "size" || !live.length) { plain[ops.length] = live.length; ops.push(["size"]); continue; }
    const key = Math.min(...live.map(([x]) => x));
    expectKeys[ops.length] = [key, kind === "pop"]; ops.push([kind]);
    // top() も pull するので、最後に取り出したキー last_ はここで進む
    last = key;
    if (kind === "pop") live.splice(live.findIndex(([x]) => x === key), 1);
  }
  // 同じキーの並びは C++ の配り直しで決まるので、キーと「入っている値か」だけを比べる
  const out = M.run("radix_heap", {items, ops}), answers = {...plain};
  const pool = items.slice();
  ops.forEach((op, k) => {
    if (op[0] === "push") pool.push([op[1], op[2]]);
    if (!(k in expectKeys)) return;
    const [key, remove] = expectKeys[k], [shownKey, value] = String(out.answers[k]).split(":");
    assert.equal(Number(shownKey), key, `radix_heap op ${k}`);
    const at = pool.findIndex(([x, y]) => x === key && y === value);
    assert.ok(at >= 0, `radix_heap: ${out.answers[k]} is not in the heap`);
    if (remove) pool.splice(at, 1);
    answers[k] = out.answers[k];
  });
  check("radix_heap", {items, ops}, answers);
}
function erasableCase() {
  const order = pick(["less", "greater"]), initial = values(random(7), 0, 6), live = initial.slice();
  const {ops, answers} = build(10, add => {
    const kind = pick(["push", "erase", "erase", "top", "pop", "size"]), x = random(8);
    if (kind === "push" || (!live.length && kind !== "erase" && kind !== "size")) { live.push(x); return add(["push", x]); }
    if (kind === "erase") return add(["erase", x], removeOne(live, x));
    if (kind === "size") return add(["size"], live.length);
    const y = best(live, order);
    if (kind === "pop") removeOne(live, y);
    return add([kind], y);
  });
  check("erasable_priority_queue", {values: initial, order, ops}, answers);
}
function depqCase() {
  const initial = values(random(7), -5, 5), live = initial.slice();
  const {ops, answers} = build(10, add => {
    const kind = pick(["push", "min", "max", "pop_min", "pop_max", "size"]);
    if (kind === "push" || (!live.length && kind !== "size")) { const x = random(11) - 5; live.push(x); return add(["push", x]); }
    if (kind === "size") return add(["size"], live.length);
    if (kind === "min") return add(["min"], Math.min(...live));
    if (kind === "max") return add(["max"], Math.max(...live));
    removeOne(live, kind === "pop_min" ? Math.min(...live) : Math.max(...live));
    return add([kind]);
  });
  check("double_ended_priority_queue", {values: initial, ops}, answers);
}
// 部分的に遡及可能な優先度付きキュー：時刻順に再生して、空から取り出す履歴なら false
function retroactiveCase() {
  const times = sorted([...new Set(values(1 + random(8), -20, 40))]), history = new Map();
  const replay = () => {
    const queue = [];
    for (const t of times) {
      const op = history.get(t);
      if (!op) continue;
      if (op.type === "insert") queue.push(op.key);
      else { if (!queue.length) return null; removeOne(queue, Math.min(...queue)); }
    }
    return queue;
  };
  const {ops, answers} = build(12, add => {
    const t = pick(times), kind = pick(["insert", "insert", "insert_delete_min", "erase", "min", "size", "contains_operation"]);
    if (kind === "insert") {
      const key = random(15) - 5;
      if (history.has(t)) return add(["insert", t, key], false);
      history.set(t, {type: "insert", key}); return add(["insert", t, key], true);
    }
    if (kind === "insert_delete_min") {
      if (history.has(t)) return add([kind, t], false);
      history.set(t, {type: "delete"});
      if (!replay()) { history.delete(t); return add([kind, t], false); }
      return add([kind, t], true);
    }
    if (kind === "erase") {
      const old = history.get(t);
      if (!old) return add([kind, t], false);
      history.delete(t);
      if (!replay()) { history.set(t, old); return add([kind, t], false); }
      return add([kind, t], true);
    }
    const queue = replay();
    if (kind === "min") return add(["min"], queue.length ? Math.min(...queue) : null);
    if (kind === "size") return add(["size"], queue.length);
    return add([kind, t], history.has(t));
  });
  check("partially_retroactive_priority_queue", {times, ops}, answers);
}

for (let trial = 0; trial < 60; ++trial) {
  for (const id of ["treap", "rbst"]) multisetCase(id, {lowerBound: true});
  for (const id of ["splay_tree", "red_black_tree", "weight_balanced_tree"]) multisetCase(id);
  multisetCase("ordered_set", {lowerBound: true, unique: true});
  for (const monoid of ["sum", "min", "concat"]) sequenceCase("implicit_treap", monoid, false);
  for (const id of ["lazy_reversible_treap", "lazy_balanced_bst"]) for (const monoid of ["sum_add", "min_add"]) sequenceCase(id, monoid, true);
  for (const monoid of ["concat", "sum", "min"]) persistentSequenceCase("rbst_segment_tree", monoid, false);
  for (const monoid of ["sum_add", "min_add"]) persistentSequenceCase("persistent_lazy_rbst", monoid, true);
  fingerCase(); bitVectorCase(); stackCase(); queueCase(); persistentSegmentTreeCase(); orderStatisticsCase(); persistentBSTCase();
  meldableCase("leftist_heap"); meldableCase("skew_heap"); persistentHeapCase(); radixCase(); erasableCase(); depqCase(); retroactiveCase();
}

// C++ の使用例と同じ答え。verify/*/visualization_expected.json（C++ のブリッジが CI で書く値）と比べる
const extensions = require("../data_structure_extensions/visualization_expected.json"), advanced = require("../data_structure_advanced/visualization_expected.json");
const answersOf = (id, input) => Object.values(M.run(id, input).answers);
assert.deepEqual(answersOf("rbst_segment_tree", {values: ["a", "b", "c", "d"], monoid: "concat", ops: [["insert", 0, 2, "X"], ["reverse", 1, 1, 4], ["all_prod", 2], ["prod", 2, 1, 4], ["split", 2, 3], ["concat", 4, 3], ["all_prod", 5]]}).filter(x => !String(x).startsWith("版")), advanced.rbst_segment_tree);
assert.deepEqual(answersOf("persistent_lazy_rbst", {values: ["1", "2", "3"], monoid: "sum_add", ops: [["apply", 0, 0, 2, 10], ["reverse", 1, 0, 3], ["all_prod", 0], ["all_prod", 2], ["prod", 2, 0, 2]]}).filter(x => !String(x).startsWith("版")), advanced.persistent_lazy_rbst);
assert.deepEqual(answersOf("finger_tree", {lines: ["a b c", "x y"], monoid: "concat", ops: [["concat", 0, 1], ["split", 2, 2], ["all_prod", 3], ["all_prod", 4], ["pop_front", 4], ["all_prod", 5], ["all_prod", 0]]}).filter(x => !String(x).includes("版")), advanced.finger_tree);
assert.deepEqual(answersOf("dynamic_bit_vector", {bits: [1, 0, 1, 1], ops: [["insert", 1, 1], ["erase", 3], ["rank", 1, 4], ["select", 0, 0], ["select", 1, 2]]}).slice(1).map(String), advanced.dynamic_bit_vector);
assert.deepEqual(answersOf("partially_retroactive_priority_queue", {times: [1, 3, 4, 8], ops: [["insert", 1, 5], ["insert", 4, 2], ["insert_delete_min", 8], ["min"], ["size"], ["insert", 3, 1], ["min"], ["size"], ["erase", 8], ["min"], ["size"]]}).filter(x => x !== true).map(String), advanced.partially_retroactive_priority_queue);
{
  const [min, max, size] = answersOf("double_ended_priority_queue", {values: [4, 1, 4, 9], ops: [["pop_max"], ["pop_min"], ["min"], ["max"], ["size"]]});
  assert.deepEqual({min, max, size}, extensions.double_ended_priority_queue);
  const out = answersOf("persistent_leftist_heap", {order: "greater", ops: [["push", 0, 4], ["push", 1, 1], ["push", 1, 7], ["meld", 2, 3], ["pop", 4], ["top", 1], ["top", 2], ["top", 3], ["top", 4], ["top", 5], ...[0, 1, 2, 3, 4, 5].map(v => ["size", v])]});
  assert.deepEqual([null, ...out.slice(5, 10)], extensions.persistent_leftist_heap.tops);
  assert.deepEqual(out.slice(10), extensions.persistent_leftist_heap.sizes);
}
// 旧ページのブラウザテストにあった境界の入力（自分自身との meld・遅延作用のあとの反転・挿入直後の rank と範囲外の select）
assert.deepEqual(answersOf("persistent_leftist_heap", {order: "greater", ops: [["push", 0, 3], ["meld", 1, 1], ["top", 1], ["top", 2], ["size", 0], ["size", 1], ["size", 2]]}).slice(2), [3, 3, 0, 1, 2]);
assert.deepEqual(answersOf("persistent_lazy_rbst", {values: ["4", "5"], monoid: "sum_add", ops: [["apply", 0, 0, 2, 2], ["reverse", 1, 0, 2], ["all_prod", 0], ["all_prod", 1], ["prod", 2, 0, 1]]}).slice(2), ["9", "13", "7"]);
assert.deepEqual(answersOf("dynamic_bit_vector", {bits: [0], ops: [["insert", 1, 1], ["rank", 0, 2], ["select", 1, 0], ["select", 0, 2]]}).map(String), ["1", "1", "-1"]);

// 前提を満たさない入力は理由つきで止める
const throws = (id, input, pattern) => assert.throws(() => M.run(id, input), pattern, `${id} ${JSON.stringify(input)}`);
throws("treap", {values: [1], ops: Array(41).fill(["count", 1])}, /40 個/);
throws("treap", {values: [1], ops: [["insert", 1000]]}, /値 x/);
throws("ordered_set", {values: [1], ops: [["push", 1]]}, /使えません/);
throws("implicit_treap", {values: ["1"], monoid: "sum", ops: [["erase", 1]]}, /位置|範囲/);
throws("implicit_treap", {values: ["1", "2"], monoid: "sum", ops: [["prod", 2, 1]]}, /l ≤ r/);
throws("implicit_treap", {values: ["1"], monoid: "xor", ops: []}, /演算/);
throws("lazy_reversible_treap", {values: ["1"], monoid: "sum", ops: []}, /演算/);
throws("rbst_segment_tree", {values: ["ab"], monoid: "concat", ops: [["get", 1, 0]]}, /版/);
throws("rbst_segment_tree", {values: ["abcd"], monoid: "concat", ops: []}, /1〜3 文字/);
throws("finger_tree", {lines: ["-"], monoid: "concat", ops: [["pop_front", 0]]}, /版 0 は空/);
throws("finger_tree", {lines: ["a", "b", "c", "d"], monoid: "concat", ops: []}, /1〜3 行/);
throws("dynamic_bit_vector", {bits: [2], ops: []}, /0 か 1/);
throws("persistent_stack", {values: [], ops: [["top", 0]]}, /版 0 は空/);
throws("persistent_queue", {values: [], ops: [["front", 0]]}, /版 0 は空/);
throws("leftist_heap", {heaps: ["-"], order: "less", ops: [["pop", 0]]}, /h0 は空/);
throws("skew_heap", {heaps: ["1"], order: "middle", ops: []}, /less か greater/);
throws("persistent_leftist_heap", {order: "greater", ops: [["top", 0]]}, /版 0 は空/);
throws("radix_heap", {items: [[3, "a"]], ops: [["pop"], ["push", 2, "b"]]}, /最後に取り出したキー/);
throws("partially_retroactive_priority_queue", {times: [1, 2], ops: [["insert", 3, 1]]}, /時刻 3 は登録されていません/);
assert.throws(() => M.run("nothing", {}), /ありません/);

console.log(`ordered_structure variants: ${M.ids.length} modes, ${operations} operations, ${steps} steps OK`);
