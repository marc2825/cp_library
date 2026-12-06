// 木（tree）のうち、動的な木の図解 6 件の教材用モデル：Link-Cut Tree、Euler Tour Tree、Top Tree（ei1333 版の移植）とその上の 4 件。
// 描画から独立し、ブラウザと Node.js の両方で検証する。tree/link_cut_tree.hpp・euler_tour_tree.hpp・detail/top_tree_core.hpp の
// C++ と同じ手順で動かす（splay の回転の選び方、遅延の伝え方、treap の優先度の乱数、rake 用 splay の節点の使い回しまで合わせる）。
// 入力の読み方・図の部品は variants_model.js（TreeVariants.helpers）を使う。
//
//   TreeDynamic.run(id, input) → {steps, answers, result, raw}（形は TreeVariants.run と同じ）
(function (root) {
  "use strict";
  const V = typeof module === "object" && module.exports ? require("./variants_model.js") : root.TreeVariants;
  const {fail, range, integer, vec, readOps, recorder, table, strip, numbers} = V.helpers;
  const bool = x => (x ? "true" : "false");
  // 操作の数の上限（ページでは 10。テストでは長い列を試すため変える）
  const LIMITS = {ops: 10};

  // ---- 図の部品 -------------------------------------------------------------------------
  // 二分木の森（splay・treap）。left/right は子の id（無ければ null）。片方だけの子は見えない節点で左右を保つ。
  // extra(id) = [[子の id, 辺の class]]（点線の「パスの親」など。二分木の子の後に描く）
  function structurePanel(title, ids, {left, right, extra = () => [], label, sub = () => "", cls = () => "", active = [], place} = {}) {
    const index = new Map(ids.map((id, k) => [id, k])), labels = ids.map(label), subs = ids.map(sub), classes = ids.map(cls), edges = [], hasParent = new Set();
    for (const id of ids) for (const c of [left(id), right(id), ...extra(id).map(x => x[0])]) if (c !== null && index.has(c)) hasParent.add(c);
    const ghost = () => { labels.push(""); subs.push(""); classes.push("ghost"); return labels.length - 1; };
    const visit = id => {
      const k = index.get(id), l = left(id), r = right(id);
      if (l !== null || r !== null) for (const c of [l, r]) {
        if (c !== null) { edges.push([k, index.get(c), "", ""]); visit(c); } else edges.push([k, ghost(), "", "hidden"]);
      }
      for (const [c, edgeClass] of extra(id)) { edges.push([k, index.get(c), "", edgeClass]); visit(c); }
    };
    for (const id of ids) if (!hasParent.has(id)) visit(id);
    return {title, place, graph: {n: labels.length, tree: true, edges, labels, sub: subs, classes, active: active.map(id => index.get(id)).filter(x => x !== undefined)}};
  }
  // 表している木（森）：parent[v]（根は −1）から親 → 子の図にする
  function forestPanel(title, n, parent, {sub, top, active = [], classes} = {}) {
    const edges = range(0, n).filter(v => parent[v] !== -1).map(v => [parent[v], v, "", ""]);
    return {title, graph: {n, tree: true, edges, sub, top, active, classes: classes || parent.map(p => (p === -1 ? "root" : ""))}};
  }
  function readValues(input, n, {lo = -99, hi = 99, name = "頂点の値"} = {}) {
    const xs = input.values === undefined ? [] : input.values;
    if (!Array.isArray(xs) || xs.length !== n) fail(`${name}は頂点の数と同じ ${n} 個にしてください。`);
    return xs.map((x, i) => integer(x, lo, hi, `${name}の ${i + 1} 番目 `));
  }
  const vertexOf = (n, what) => (x, k) => integer(x, 0, n - 1, `${k + 1} 番目の操作の${what} `);

  // ---- Link-Cut Tree（link_cut_tree.hpp）-------------------------------------------------
  // 節点は 1 から（0 は「無い」）。child は保存したままの子、reverse = 子の反転を子へ伝えていない印
  class LinkCutTree {
    constructor(values, op, e) {
      this.op = op; this.e = e;
      const node = value => ({child: [0, 0], parent: 0, size: 1, reverse: false, value, forward: value, backward: value});
      this.nodes = [node(e()), ...values.map(node)];
    }
    get size() { return this.nodes.length - 1; }
    auxRoot(x) { const p = this.nodes[x].parent; return !p || (this.nodes[p].child[0] !== x && this.nodes[p].child[1] !== x); }
    length(x) { return x ? this.nodes[x].size : 0; }
    product(x, reverse = false) { return x ? (reverse ? this.nodes[x].backward : this.nodes[x].forward) : this.e(); }
    pull(x) {
      const n = this.nodes[x], [a, b] = n.child;
      n.size = 1 + this.length(a) + this.length(b);
      n.forward = this.op(this.op(this.product(a), n.value), this.product(b));
      n.backward = this.op(this.op(this.product(b, true), n.value), this.product(a, true));
    }
    flip(x) { if (x) { const n = this.nodes[x]; n.child.reverse(); [n.forward, n.backward] = [n.backward, n.forward]; n.reverse = !n.reverse; } }
    push(x) { const n = this.nodes[x]; if (n.reverse) { this.flip(n.child[0]); this.flip(n.child[1]); n.reverse = false; } }
    rotate(x) {
      const N = this.nodes, p = N[x].parent, g = N[p].parent, d = N[p].child[1] === x ? 1 : 0, b = N[x].child[d ^ 1];
      if (!this.auxRoot(p)) N[g].child[N[g].child[1] === p ? 1 : 0] = x;
      N[x].parent = g; N[x].child[d ^ 1] = p; N[p].parent = x;
      N[p].child[d] = b; if (b) N[b].parent = p;
      this.pull(p); this.pull(x);
    }
    splay(x) {
      const N = this.nodes, path = [x];
      for (let v = x; !this.auxRoot(v);) { v = N[v].parent; path.push(v); }
      for (let i = path.length - 1; i >= 0; i--) this.push(path[i]);
      while (!this.auxRoot(x)) {
        const p = N[x].parent, g = N[p].parent;
        if (!this.auxRoot(p)) this.rotate((N[p].child[1] === x) === (N[g].child[1] === p) ? p : x);
        this.rotate(x);
      }
    }
    access(x) { let last = 0; for (let v = x; v; v = this.nodes[v].parent) { this.splay(v); this.nodes[v].child[1] = last; this.pull(v); last = v; } this.splay(x); }
    reroot(x) { this.access(x); this.flip(x); }
    root(x) { this.access(x); this.push(x); while (this.nodes[x].child[0]) { x = this.nodes[x].child[0]; this.push(x); } this.splay(x); return x; }
    // 保存されている子と反転の印から、表している木の親を求める（構造は変えない）
    represented() {
      const N = this.nodes, n = this.size, parent = Array(n).fill(-1);
      for (let r = 1; r <= n; r++) if (this.auxRoot(r)) {
        const order = [], walk = (x, f) => { if (!x) return; const c = f ? [N[x].child[1], N[x].child[0]] : N[x].child, g = N[x].reverse !== f; walk(c[0], g); order.push(x); walk(c[1], g); };
        walk(r, false);
        order.forEach((x, i) => { parent[x - 1] = i ? order[i - 1] - 1 : N[r].parent ? N[r].parent - 1 : -1; });
      }
      return parent;
    }
  }
  function linkCutTree(input) {
    const monoid = input.monoid === undefined ? "concat" : input.monoid;
    if (!["concat", "sum"].includes(monoid)) fail("モノイドは concat / sum のどちらかにしてください。");
    const raw = input.values === undefined ? [] : input.values;
    if (!Array.isArray(raw) || raw.length < 1 || raw.length > 8) fail("頂点の値は 1〜8 個にしてください（個数が頂点数 n です）。");
    const parse = (x, what) => {
      if (monoid === "concat") { if (typeof x !== "string" || x.length > 3) fail(`${what}は 3 文字以内の文字列にしてください。`); return x; }
      const v = typeof x === "number" ? x : /^-?\d+$/.test(String(x).trim()) ? Number(String(x).trim()) : NaN;
      return integer(v, -99, 99, what);
    };
    const values = raw.map((x, i) => parse(x, `頂点の値の ${i + 1} 番目 `)), n = values.length;
    const op = monoid === "concat" ? (a, b) => a + b : (a, b) => a + b, e = monoid === "concat" ? () => "" : () => 0;
    const show = x => (monoid === "concat" ? `"${x}"` : String(x));
    const ops = readOps(input, {link: ["int", "int"], cut: ["int", "int"], connected: ["int", "int"], make_root: ["int"], set: ["int", "str"], get: ["int"], path_prod: ["int", "int"], kth_on_path: ["int", "int", "int"]}, LIMITS.ops);
    const t = new LinkCutTree(values, op, e), answers = {}, vtx = vertexOf(n, "頂点");
    const {steps, emit} = recorder(({active = []}) => {
      const N = t.nodes, ids = range(1, n + 1), parent = t.represented();
      return {state: {child: ids.map(x => `${N[x].child[0] - 1},${N[x].child[1] - 1}`), parent: ids.map(x => N[x].parent - 1), reverse: ids.map(x => Number(N[x].reverse)), value: ids.map(x => show(N[x].value))},
        panels: [forestPanel("表している木（太枠は根）", n, parent, {sub: ids.map(x => `値 ${show(N[x].value)}`), active: active.map(x => x - 1)}),
          structurePanel("補助の splay 木（実線は splay の子、点線は path-parent。下は区間の積 forward、rev は反転の印が残っている節点）", ids, {
            left: x => N[x].child[0] || null, right: x => N[x].child[1] || null, label: x => String(x - 1),
            extra: x => ids.filter(y => N[y].parent === x && t.auxRoot(y)).map(y => [y, "dashed"]),
            sub: x => `${show(N[x].forward)}${N[x].reverse ? " rev" : ""}`, active}),
          table("節点（番号は頂点。child は保存したままの子、−1 は無し）", ["v", "value", "child", "parent", "size", "forward", "backward", "reverse"],
            ids.map(x => [x - 1, show(N[x].value), `${N[x].child[0] - 1}, ${N[x].child[1] - 1}`, N[x].parent - 1, N[x].size, show(N[x].forward), show(N[x].backward), N[x].reverse ? "true" : ""]), {place: "details"})]};
    });
    emit(`LinkCutTree(${vec(values.map(show))})`, `頂点 ${n} 個がばらばらの状態です。各頂点が 1 個だけの splay 木で、${monoid === "concat" ? "文字列の連結（向きで値が変わる）" : "和"}を積にします。`, -1);
    const connected = (a, b, k) => {
      const result = a === b || t.root(a) === t.root(b);
      emit(`connected(${a - 1}, ${b - 1}) = ${bool(result)}`, a === b ? "同じ頂点です。" : "access してから一番左（根）へ下りる root(x) を両方で求め、同じか比べます。", k, {active: [a, b]});
      return result;
    };
    ops.forEach((o, k) => {
      const [name] = o;
      if (name === "make_root") {
        const a = vtx(o[1], k) + 1;
        t.reroot(a);
        emit(`make_root(${a - 1})`, "access で根からのパスを 1 本の splay 木にまとめ、反転の印を付けます（パスの向きが逆になり、a が根になる）。", k, {active: [a]});
      } else if (name === "link") {
        const a = vtx(o[1], k) + 1, b = vtx(o[2], k) + 1;
        t.reroot(a);
        emit(`link(${a - 1}, ${b - 1})：reroot(${a - 1})`, `${a - 1} を自分の木の根にします。`, k, {active: [a]});
        const r = t.root(b);
        if (r === a) { answers[k] = "false"; emit(`link(${a - 1}, ${b - 1}) = false`, `root(${b - 1}) = ${a - 1} なので、すでに同じ木です。何もしません。`, k, {active: [a, b]}); return; }
        t.nodes[a].parent = b; answers[k] = "true";
        emit(`link(${a - 1}, ${b - 1}) = true`, `root(${b - 1}) = ${r - 1} で別の木なので、${a - 1} の path-parent を ${b - 1} にします（${a - 1} は根なので親を付けるだけ）。`, k, {active: [a, b]});
      } else if (name === "cut") {
        const a = vtx(o[1], k) + 1, b = vtx(o[2], k) + 1, N = t.nodes;
        t.reroot(a); t.access(b);
        emit(`cut(${a - 1}, ${b - 1})：reroot(${a - 1})・access(${b - 1})`, `パス ${a - 1} → ${b - 1} を 1 本の splay 木にしました。辺があるなら ${b - 1} の左の子が ${a - 1} で、${a - 1} に右の子はありません。`, k, {active: [a, b]});
        if (N[b].child[0] !== a || N[a].child[1]) { answers[k] = "false"; emit(`cut(${a - 1}, ${b - 1}) = false`, "隣り合っていないので辺はありません。", k, {active: [a, b]}); return; }
        N[b].child[0] = 0; N[a].parent = 0; t.pull(b); answers[k] = "true";
        emit(`cut(${a - 1}, ${b - 1}) = true`, `${b - 1} の左の子との間を切り離します。`, k, {active: [a, b]});
      } else if (name === "connected") {
        answers[k] = bool(connected(vtx(o[1], k) + 1, vtx(o[2], k) + 1, k));
      } else if (name === "set") {
        const a = vtx(o[1], k) + 1, x = parse(o[2], `${k + 1} 番目の操作の値 `);
        t.access(a); t.nodes[a].value = x; t.pull(a);
        emit(`set(${a - 1}, ${show(x)})`, "access して a を splay 木の根にしてから値を変え、積を計算し直します。", k, {active: [a]});
      } else if (name === "get") {
        const a = vtx(o[1], k) + 1;
        t.access(a); answers[k] = show(t.nodes[a].value);
        emit(`get(${a - 1}) = ${answers[k]}`, "access してから値を読みます。", k, {active: [a]});
      } else if (name === "path_prod") {
        const a = vtx(o[1], k) + 1, b = vtx(o[2], k) + 1;
        if (!connected(a, b, k)) { answers[k] = "nullopt"; emit(`path_prod(${a - 1}, ${b - 1}) = nullopt`, "別の木です。", k, {active: [a, b]}); return; }
        t.reroot(a); t.access(b); answers[k] = show(t.nodes[b].forward);
        emit(`path_prod(${a - 1}, ${b - 1}) = ${answers[k]}`, `reroot(${a - 1})・access(${b - 1}) でパスが ${b - 1} の splay 木全体になるので、その forward（${a - 1} から ${b - 1} への順の積）を返します。`, k, {active: [a, b]});
      } else {
        const a = vtx(o[1], k) + 1;
        let x = vtx(o[2], k) + 1, kk = integer(o[3], -1, 9, `${k + 1} 番目の操作の k `);
        if (kk < 0) { answers[k] = -1; emit(`kth_on_path(${a - 1}, ${x - 1}, ${kk}) = −1`, "k が負です。", k); return; }
        if (!connected(a, x, k)) { answers[k] = -1; emit(`kth_on_path(${a - 1}, ${x - 1}, ${kk}) = −1`, "別の木です。", k, {active: [a, x]}); return; }
        t.reroot(a); t.access(x);
        if (kk >= t.length(x)) { answers[k] = -1; emit(`kth_on_path(${a - 1}, ${x - 1}, ${kk}) = −1`, `パスの頂点は ${t.length(x)} 個なので、${kk} 番目はありません。`, k, {active: [a, x]}); return; }
        const want = kk;
        for (;;) {
          t.push(x);
          const left = t.length(t.nodes[x].child[0]);
          if (kk === left) { t.splay(x); break; }
          if (kk < left) x = t.nodes[x].child[0]; else { kk -= left + 1; x = t.nodes[x].child[1]; }
        }
        answers[k] = x - 1;
        emit(`kth_on_path(${a - 1}, ${o[2]}, ${want}) = ${x - 1}`, "パスの splay 木を、左の部分木の大きさを見ながら下ります（反転の印は下りながら伝える）。見つけた頂点を splay します。", k, {active: [a, x]});
      }
    });
    const N = t.nodes;
    return {steps, answers, result: {n}, raw: {answers, nodes: range(1, n + 1).map(x => [N[x].child[0] - 1, N[x].child[1] - 1, N[x].parent - 1, Number(N[x].reverse)])}};
  }

  // ---- Euler Tour Tree（euler_tour_tree.hpp）---------------------------------------------
  const U64 = (1n << 64n) - 1n;
  class EulerTourTree {
    constructor(values) {
      this.nodes = []; this.n = values.length; this.edges = new Map(); this.random = 0x243f6a8885a308d3n; this.names = [];
      values.forEach((x, v) => this.token(x, String(v)));
    }
    randomPriority() {
      this.random = (this.random + 0x9e3779b97f4a7c15n) & U64;
      let z = this.random;
      z = ((z ^ (z >> 30n)) * 0xbf58476d1ce4e5b9n) & U64;
      z = ((z ^ (z >> 27n)) * 0x94d049bb133111ebn) & U64;
      return z ^ (z >> 31n);
    }
    sizeOf(v) { return v === -1 ? 0 : this.nodes[v].size; }
    verticesOf(v) { return v === -1 ? 0 : this.nodes[v].vertices; }
    prodOf(v) { return v === -1 ? 0 : this.nodes[v].prod; }
    pull(v) {
      const x = this.nodes[v];
      x.size = 1 + this.sizeOf(x.left) + this.sizeOf(x.right);
      x.vertices = (v < this.n ? 1 : 0) + this.verticesOf(x.left) + this.verticesOf(x.right);
      x.prod = this.prodOf(x.left) + x.value + this.prodOf(x.right);
      if (x.left !== -1) this.nodes[x.left].parent = v;
      if (x.right !== -1) this.nodes[x.right].parent = v;
    }
    merge(a, b) {
      const N = this.nodes;
      if (a === -1) { if (b !== -1) N[b].parent = -1; return b; }
      if (b === -1) { N[a].parent = -1; return a; }
      if (N[a].priority < N[b].priority) { const child = this.merge(N[a].right, b); N[a].right = child; this.pull(a); N[a].parent = -1; return a; }
      const child = this.merge(a, N[b].left); N[b].left = child; this.pull(b); N[b].parent = -1; return b;
    }
    split(v, k) {
      const N = this.nodes;
      if (v === -1) return [-1, -1];
      const left = this.sizeOf(N[v].left);
      if (k <= left) { const [a, b] = this.split(N[v].left, k); N[v].left = b; this.pull(v); N[v].parent = -1; return [a, v]; }
      const [a, b] = this.split(N[v].right, k - left - 1); N[v].right = a; this.pull(v); N[v].parent = -1; return [v, b];
    }
    rootOf(v) { while (this.nodes[v].parent !== -1) v = this.nodes[v].parent; return v; }
    rankOf(v) {
      let answer = this.sizeOf(this.nodes[v].left);
      while (this.nodes[v].parent !== -1) { const p = this.nodes[v].parent; if (this.nodes[p].right === v) answer += this.sizeOf(this.nodes[p].left) + 1; v = p; }
      return answer;
    }
    rotate(v) { const position = this.rankOf(v), [a, b] = this.split(this.rootOf(v), position); return this.merge(b, a); }
    token(value, name) {
      const id = this.nodes.length;
      this.nodes.push({left: -1, right: -1, parent: -1, size: 1, vertices: id < this.n ? 1 : 0, priority: this.randomPriority(), value, prod: value});
      this.names.push(name);
      return id;
    }
    inorder(r) { const out = [], walk = v => { if (v === -1) return; walk(this.nodes[v].left); out.push(v); walk(this.nodes[v].right); }; walk(r); return out; }
  }
  const key = (u, v) => `${Math.min(u, v)},${Math.max(u, v)}`;
  function eulerTourTree(input) {
    const n = integer(input.n, 1, 6, "頂点数 n "), values = readValues(input, n);
    const ops = readOps(input, {link: ["int", "int"], cut: ["int", "int"], connected: ["int", "int"], make_root: ["int"], set: ["int", "int"], get: ["int"], component_prod: ["int"], component_size: ["int"]}, LIMITS.ops);
    const t = new EulerTourTree(values), answers = {}, vtx = vertexOf(n, "頂点");
    const {steps, emit} = recorder(({active = []}) => {
      const N = t.nodes, ids = range(0, N.length), roots = range(0, n).map(v => t.rootOf(v)).filter((r, i, xs) => xs.indexOf(r) === i);
      const pairs = [...t.edges.keys()].map(s => s.split(",").map(Number));
      const rank = new Map([...ids].sort((a, b) => (N[a].priority < N[b].priority ? -1 : N[a].priority > N[b].priority ? 1 : 0)).map((id, k) => [id, k]));
      const live = new Set(roots.flatMap(r => t.inorder(r)));
      return {state: {tours: roots.map(r => t.inorder(r).map(x => t.names[x]).join(" ")), edges: pairs.map(([u, v]) => `${u}-${v}`)},
        panels: [{title: "表している森（辺は edges_ に登録された組）", graph: {n, edges: pairs.map(([u, v]) => [u, v, "", ""]), sub: values.map((_, v) => `値 ${N[v].value}`), active: active.filter(x => x < n)}},
          ...roots.map((r, i) => strip(`成分 ${i + 1} のオイラーツアー（treap の通りがけ順。数字は頂点、u→v は辺の向き）`, t.inorder(r).map(x => t.names[x]), {labels: t.inorder(r).map((_, j) => j)})),
          structurePanel("treap（優先度が小さいほど上。下は優先度の小さい順の順位）", ids.filter(x => live.has(x)), {left: x => (N[x].left === -1 ? null : N[x].left), right: x => (N[x].right === -1 ? null : N[x].right),
            label: x => t.names[x], sub: x => `#${rank.get(x)}`, cls: x => (x < n ? "root" : ""), active})]};
    });
    emit(`EulerTourTree(${vec(values)})`, "頂点ごとに 1 個の節点を、splitmix64 の優先度で作ります。辺を張るたびに向きごとの節点を 2 個足し、木をオイラーツアーの列（treap）で持ちます。", -1);
    const connected = (u, v) => t.rootOf(u) === t.rootOf(v);
    ops.forEach((o, k) => {
      const [name] = o;
      if (name === "link") {
        const u = vtx(o[1], k), v = vtx(o[2], k);
        if (connected(u, v)) { answers[k] = "false"; emit(`link(${u}, ${v}) = false`, "同じ成分（treap の根が同じ）なので何もしません。", k, {active: [u, v]}); return; }
        const a = t.rotate(u), b = t.rotate(v);
        emit(`link(${u}, ${v})：両方のツアーを回す`, `ツアーを ${u} から始まるように、${v} から始まるように回します（rank で split して前後を入れ替えて merge）。`, k, {active: [u, v]});
        const x = t.token(0, `${u}→${v}`), y = t.token(0, `${v}→${u}`);
        t.merge(t.merge(t.merge(a, x), b), y);
        t.edges.set(key(u, v), [x, y]); answers[k] = "true";
        emit(`link(${u}, ${v}) = true`, `${u} のツアー、辺 ${u}→${v}、${v} のツアー、辺 ${v}→${u} の順につなぎます。`, k, {active: [u, v, x, y]});
      } else if (name === "cut") {
        const u = vtx(o[1], k), v = vtx(o[2], k), it = t.edges.get(key(u, v));
        if (!it) { answers[k] = "false"; emit(`cut(${u}, ${v}) = false`, "edges_ にこの組がない（辺がない）ので何もしません。", k, {active: [u, v]}); return; }
        const [x, y] = it, r = t.rotate(x);
        emit(`cut(${u}, ${v})：辺の節点 ${t.names[x]} が先頭になるよう回す`, `列は ${t.names[x]}、片側の部分、${t.names[y]}、残り の順になります。`, k, {active: [x, y]});
        const yPosition = t.rankOf(y), [, rest] = t.split(r, 1), [, last] = t.split(rest, yPosition - 1);
        t.split(last, 1);
        t.edges.delete(key(u, v)); answers[k] = "true";
        emit(`cut(${u}, ${v}) = true`, `${t.names[x]} の後ろと ${t.names[y]} の前後で 3 回 split し、2 つの辺の節点を外します（外した節点は使い回しません）。`, k, {active: [u, v]});
      } else if (name === "connected") {
        const u = vtx(o[1], k), v = vtx(o[2], k);
        answers[k] = bool(connected(u, v));
        emit(`connected(${u}, ${v}) = ${answers[k]}`, "親をたどって treap の根を比べます（構造は変えません）。", k, {active: [u, v]});
      } else if (name === "make_root") {
        const v = vtx(o[1], k);
        t.rotate(v);
        emit(`make_root(${v})`, `ツアーが ${v} から始まるように回します。`, k, {active: [v]});
      } else if (name === "set") {
        const v = vtx(o[1], k), x = integer(o[2], -99, 99, `${k + 1} 番目の操作の値 `);
        t.nodes[v].value = x;
        for (let p = v; p !== -1; p = t.nodes[p].parent) t.pull(p);
        emit(`set(${v}, ${x})`, "値を変えて、treap の根まで積を計算し直します。", k, {active: [v]});
      } else if (name === "get") {
        const v = vtx(o[1], k);
        answers[k] = t.nodes[v].value;
        emit(`get(${v}) = ${answers[k]}`, "頂点の節点の値です。", k, {active: [v]});
      } else if (name === "component_prod") {
        const v = vtx(o[1], k), r = t.rootOf(v);
        answers[k] = t.nodes[r].prod;
        emit(`component_prod(${v}) = ${answers[k]}`, "treap の根の積です（辺の節点の値は単位元 0）。", k, {active: [v, r]});
      } else {
        const v = vtx(o[1], k), r = t.rootOf(v);
        answers[k] = t.nodes[r].vertices;
        emit(`component_size(${v}) = ${answers[k]}`, "treap の根が数えている頂点の節点の数です。", k, {active: [v, r]});
      }
    });
    return {steps, answers, result: {n, allocated_nodes: t.nodes.length}, raw: {answers, nodes: t.nodes.map(x => [x.left, x.right, x.parent])}};
  }

  // ---- Top Tree（detail/top_tree_core.hpp）-----------------------------------------------
  // spec = {vertex, addVertex, addEdge, rake, compress} と、遅延があれば lazy = {id, compose(newer, older), info, point, path, pathLight}。
  // C++ は値をコピーするので、ここでは値を書き換えず、いつも新しい値を作る。
  class RakeSplay {
    constructor(spec) { this.spec = spec; this.storage = []; this.spare = []; }
    get lazyOn() { return !!this.spec.lazy; }
    idLazy() { return this.spec.lazy ? this.spec.lazy.id() : null; }
    compose(newer, older) { return this.spec.lazy ? this.spec.lazy.compose(newer, older) : null; }
    alloc(v) {
      const fresh = {l: null, r: null, p: null, key: v, sum: v, lazy: this.idLazy(), lbuf: this.idLazy()};
      if (!this.spare.length) { fresh.index = this.storage.length; this.storage.push(fresh); return fresh; }
      const t = this.spare.pop();
      Object.assign(t, fresh);
      return t;
    }
    update(t) { t.sum = t.key; if (t.l) t.sum = this.spec.rake(t.sum, t.l.sum); if (t.r) t.sum = this.spec.rake(t.sum, t.r.sum); }
    propagate(t, lazy) {
      if (this.lazyOn) { t.key = this.spec.lazy.point(t.key, lazy); t.sum = this.spec.lazy.point(t.sum, lazy); }
      t.lbuf = this.compose(lazy, t.lbuf); t.lazy = this.compose(lazy, t.lazy);
    }
    push(t) { if (t.l) this.propagate(t.l, t.lazy); if (t.r) this.propagate(t.r, t.lazy); t.lazy = this.idLazy(); }
    rotr(t) {
      const x = t.p, y = x.p;
      this.push(x); this.push(t);
      if ((x.l = t.r)) t.r.p = x;
      t.r = x; x.p = t;
      this.update(x); this.update(t);
      if ((t.p = y)) { if (y.l === x) y.l = t; if (y.r === x) y.r = t; }
    }
    rotl(t) {
      const x = t.p, y = x.p;
      this.push(x); this.push(t);
      if ((x.r = t.l)) t.l.p = x;
      t.l = x; x.p = t;
      this.update(x); this.update(t);
      if ((t.p = y)) { if (y.l === x) y.l = t; if (y.r === x) y.r = t; }
    }
    getRight(t) { while (t.r) t = t.r; return t; }
    splay(t) {
      const ancestors = [];
      for (let v = t; v; v = v.p) ancestors.push(v);
      for (let i = ancestors.length - 1; i >= 0; i--) this.push(ancestors[i]);
      while (t.p) {
        const q = t.p;
        if (!q.p) { if (q.l === t) this.rotr(t); else this.rotl(t); }
        else {
          const r = q.p;
          if (r.l === q) { if (q.l === t) { this.rotr(q); this.rotr(t); } else { this.rotl(t); this.rotr(t); } }
          else if (q.r === t) { this.rotl(q); this.rotl(t); } else { this.rotr(t); this.rotl(t); }
        }
      }
    }
    insert(t, v) {
      if (!t) return this.alloc(v);
      const cur = this.getRight(t), z = this.alloc(v);
      this.splay(cur);
      z.p = cur; cur.r = z;
      this.update(cur); this.splay(z);
      return z;
    }
    erase(t) {
      this.splay(t);
      const x = t.l, y = t.r;
      this.spare.push(t);
      if (!x) { t = y; if (t) t.p = null; }
      else if (!y) { t = x; t.p = null; }
      else { x.p = null; t = this.getRight(x); this.splay(t); t.r = y; y.p = t; this.update(t); }
      return t;
    }
  }
  class TopTreeCore {
    constructor(spec, infos) {
      this.spec = spec; this.rake = new RakeSplay(spec); this.storage = [];
      this.vertices = infos.map(info => this.alloc(info));
    }
    idLazy() { return this.spec.lazy ? this.spec.lazy.id() : null; }
    alloc(info) {
      const sum = this.spec.vertex(info), t = {l: null, r: null, p: null, info, sum, mus: sum, light: null, belong: null, rev: false, hlazy: this.idLazy(), llazy: this.idLazy(), index: this.storage.length};
      this.storage.push(t); this.update(t);
      return t;
    }
    isRoot(t) { return !t.p || (t.p.l !== t && t.p.r !== t); }
    toggle(t) { [t.l, t.r] = [t.r, t.l]; [t.sum, t.mus] = [t.mus, t.sum]; t.rev = !t.rev; }
    rotr(t) {
      const x = t.p, y = x.p;
      this.push(x); this.push(t);
      if ((x.l = t.r)) t.r.p = x;
      t.r = x; x.p = t;
      this.update(x); this.update(t);
      if ((t.p = y)) { if (y.l === x) y.l = t; if (y.r === x) y.r = t; }
    }
    rotl(t) {
      const x = t.p, y = x.p;
      this.push(x); this.push(t);
      if ((x.r = t.l)) t.l.p = x;
      t.l = x; x.p = t;
      this.update(x); this.update(t);
      if ((t.p = y)) { if (y.l === x) y.l = t; if (y.r === x) y.r = t; }
    }
    propagateHeavy(t, h) {
      const L = this.spec.lazy;
      if (!L) return;
      t.hlazy = L.compose(h, t.hlazy); t.info = L.info(t.info, h); t.sum = L.path(t.sum, h); t.mus = L.path(t.mus, h);
    }
    propagateLight(t, l) {
      const L = this.spec.lazy;
      if (!L) return;
      t.llazy = L.compose(l, t.llazy); t.sum = L.pathLight(t.sum, l); t.mus = L.pathLight(t.mus, l);
    }
    propagateAll(t, lazy) { this.propagateHeavy(t, lazy); this.propagateLight(t, lazy); }
    push(t) {
      if (t.rev) { if (t.l) this.toggle(t.l); if (t.r) this.toggle(t.r); t.rev = false; }
      if (t.l) { this.propagateHeavy(t.l, t.hlazy); this.propagateLight(t.l, t.llazy); }
      if (t.r) { this.propagateHeavy(t.r, t.hlazy); this.propagateLight(t.r, t.llazy); }
      if (t.light) this.rake.propagate(t.light, t.llazy);
      t.hlazy = this.idLazy(); t.llazy = this.idLazy();
    }
    pushRev(t) { if (t.rev) { if (t.l) this.toggle(t.l); if (t.r) this.toggle(t.r); t.rev = false; } }
    update(t) {
      const S = this.spec, key = t.light ? S.addVertex(t.light.sum, t.info) : S.vertex(t.info);
      t.sum = key; t.mus = key;
      if (t.l) { t.sum = S.compress(t.l.sum, t.sum); t.mus = S.compress(t.mus, t.l.mus); }
      if (t.r) { t.sum = S.compress(t.sum, t.r.sum); t.mus = S.compress(t.r.mus, t.mus); }
    }
    splay(t) {
      const ancestors = [t];
      for (let v = t; !this.isRoot(v);) { v = v.p; ancestors.push(v); }
      for (let i = ancestors.length - 1; i >= 0; i--) this.push(ancestors[i]);
      const rot = ancestors[ancestors.length - 1];
      t.belong = rot.belong;
      if (t !== rot) rot.belong = null;
      while (!this.isRoot(t)) {
        const q = t.p;
        if (this.isRoot(q)) { this.pushRev(q); this.pushRev(t); if (q.l === t) this.rotr(t); else this.rotl(t); }
        else {
          const r = q.p;
          this.pushRev(r); this.pushRev(q); this.pushRev(t);
          if (r.l === q) { if (q.l === t) { this.rotr(q); this.rotr(t); } else { this.rotl(t); this.rotr(t); } }
          else if (q.r === t) { this.rotl(q); this.rotl(t); } else { this.rotr(t); this.rotl(t); }
        }
      }
    }
    expose(t) {
      let rp = null;
      for (let cur = t; cur; cur = cur.p) {
        this.splay(cur);
        if (cur.r) { cur.light = this.rake.insert(cur.light, this.spec.addEdge(cur.r.sum)); cur.r.belong = cur.light; }
        cur.r = rp;
        if (cur.r) {
          this.rake.splay(cur.r.belong);
          this.propagateAll(cur.r, cur.r.belong.lbuf);
          this.push(cur.r);
          cur.light = this.rake.erase(cur.r.belong);
          cur.r.belong = null;
        }
        this.update(cur);
        rp = cur;
      }
      this.splay(t);
      return rp;
    }
    link(child, parent) {
      if (this.isConnected(child, parent)) fail("child and parent must be different connected components");
      if (child.l) fail("child must be root");
      child.p = parent; parent.r = child; this.update(parent);
    }
    cut(child) {
      this.expose(child);
      const parent = child.l;
      if (!parent) fail("child must not be root");
      child.l = null; parent.p = null; this.update(child);
    }
    evert(t) { this.expose(t); this.toggle(t); this.push(t); }
    isConnected(u, v) { this.expose(u); this.expose(v); return u === v || !!u.p; }
    setKey(t, v) { this.expose(t); t.info = v; this.update(t); }
    propagatePath(u, v, lazy) { this.evert(u); this.expose(v); this.propagateHeavy(v, lazy); this.push(v); this.update(v); }
    propagateSubtree(r, u, lazy) { this.evert(r); this.expose(u); const l = u.l; u.l = null; this.propagateAll(u, lazy); this.push(u); u.l = l; this.update(u); }
    query(u) { this.evert(u); return u.sum; }
    queryPath(u, v) { this.evert(u); this.expose(v); return v.sum; }
    querySubtree(r, u) { this.evert(r); this.expose(u); const l = u.l; u.l = null; this.update(u); const ret = u.sum; u.l = l; this.update(u); return ret; }
    // 保存されている構造から、表している森の親を求める（構造は変えない）
    represented() {
      const n = this.vertices.length, parent = Array(n).fill(-1), id = new Map(this.vertices.map((t, v) => [t, v]));
      for (const r of this.vertices) if (this.isRoot(r)) {
        const order = [], walk = (x, f) => { if (!x) return; const c = f ? [x.r, x.l] : [x.l, x.r], g = x.rev !== f; walk(c[0], g); order.push(x); walk(c[1], g); };
        walk(r, false);
        order.forEach((x, i) => { parent[id.get(x)] = i ? id.get(order[i - 1]) : r.p ? id.get(r.p) : -1; });
      }
      return parent;
    }
  }
  // 構造の図：頂点の節点（heavy path の splay、実線）、rake 用 splay の節点（L で始まる、実線）、
  // 頂点の light → rake の根と、rake の節点 → それが表す heavy path の splay の根（点線）
  function topTreePanels(core, {active = [], show}) {
    const n = core.vertices.length, rakeLive = new Set(), heavyOf = new Map();
    const id = x => (x.index < n && core.storage[x.index] === x ? `v${x.index}` : `L${x.index}`);
    const collect = x => { if (!x || rakeLive.has(x)) return; rakeLive.add(x); collect(x.l); collect(x.r); };
    for (const t of core.vertices) if (t.light) collect(t.light);
    for (const t of core.vertices) if (t.belong) heavyOf.set(t.belong, t);
    const nodes = [...core.vertices, ...[...rakeLive].sort((a, b) => a.index - b.index)];
    const byKey = new Map(nodes.map(x => [id(x), x])), keys = nodes.map(id), isV = x => core.vertices.includes(x);
    const parent = core.represented(), activeKeys = active.map(v => `v${v}`);
    return [
      forestPanel("表している森（太枠は根）", n, parent, {sub: core.vertices.map(t => show.info(t.info)), active}),
      structurePanel("Top Tree の中身（v = 頂点の節点で heavy path の splay、L = 軽い子をまとめる rake の splay。点線は light・belong）", keys, {
        left: k => { const x = byKey.get(k); return x.l ? id(x.l) : null; }, right: k => { const x = byKey.get(k); return x.r ? id(x.r) : null; },
        extra: k => { const x = byKey.get(k); if (isV(x)) return x.light ? [[id(x.light), "dashed"]] : []; const h = heavyOf.get(x); return h ? [[id(h), "dashed"]] : []; },
        label: k => k, sub: k => { const x = byKey.get(k); return isV(x) ? `${x.rev ? "rev " : ""}` : show.point(x.sum); }, cls: k => (isV(byKey.get(k)) ? "root" : ""), active: activeKeys}),
      table("節点の値（sum は splay の部分木全体、v の key は頂点の値と軽い子）", ["節点", "info / key", "sum", "rev"],
        nodes.map(x => [id(x), isV(x) ? show.info(x.info) : show.point(x.key), isV(x) ? show.path(x.sum) : show.point(x.sum), isV(x) && x.rev ? "true" : ""]), {place: "details"})
    ];
  }
  // 4 つの図解に共通の操作（facade の connected・make_root・link・cut・set_vertex・get_vertex）。足りない操作は extra(name, o, k) で扱う
  function topTreeMode({input, spec, show, n, infos, defs, describe, extra}) {
    const core = new TopTreeCore(spec, infos), answers = {}, vtx = vertexOf(n, "頂点");
    const ops = readOps(input, defs, LIMITS.ops);
    const {steps, emit} = recorder(({active = []}) => ({state: {parent: core.represented()}, panels: topTreePanels(core, {active, show})}));
    emit(describe.title, describe.detail, -1);
    const node = v => core.vertices[v];
    const connected = (u, v, k) => {
      const result = core.isConnected(node(u), node(v));
      emit(`connected(${u}, ${v}) = ${bool(result)}`, "expose(u)・expose(v) のあと、u に親があれば（または u = v なら）同じ木です。", k, {active: [u, v]});
      return result;
    };
    const ctx = {core, node, answers, emit, connected, vtx};
    ops.forEach((o, k) => {
      const [name] = o;
      if (name === "connected") answers[k] = bool(connected(vtx(o[1], k), vtx(o[2], k), k));
      else if (name === "make_root") { const v = vtx(o[1], k); core.evert(node(v)); emit(`make_root(${v})`, "evert：expose で根からのパスを heavy path にして、反転の印を付けます。", k, {active: [v]}); }
      else if (name === "link") {
        const u = vtx(o[1], k), v = vtx(o[2], k);
        if (connected(u, v, k)) { answers[k] = "false"; emit(`link(${u}, ${v}) = false`, "同じ木なので何もしません。", k, {active: [u, v]}); return; }
        core.evert(node(u));
        emit(`link(${u}, ${v})：evert(${u})`, `${u} を自分の木の根にします。`, k, {active: [u]});
        core.link(node(u), node(v)); answers[k] = "true";
        emit(`link(${u}, ${v}) = true`, `core の link がもう一度 expose(u)・expose(v) してから、${u} を ${v} の heavy な子（右）に付けます。`, k, {active: [u, v]});
      } else if (name === "cut") {
        const u = vtx(o[1], k), v = vtx(o[2], k), a = node(u), b = node(v);
        core.evert(a); core.expose(b);
        emit(`cut(${u}, ${v})：evert(${u})・expose(${v})`, `辺があるなら ${v} の splay の左の子が ${u} で、${u} に右の子はありません。`, k, {active: [u, v]});
        if (b.l !== a || a.r) { answers[k] = "false"; emit(`cut(${u}, ${v}) = false`, "隣り合っていないので辺はありません。", k, {active: [u, v]}); return; }
        core.cut(b); answers[k] = "true";
        emit(`cut(${u}, ${v}) = true`, `expose(${v}) してから左の子（親側）を切り離します。`, k, {active: [u, v]});
      } else if (name === "set_vertex" || name === "set") {
        const v = vtx(o[1], k), info = show.read(o[2], k);
        core.setKey(node(v), info);
        emit(`${name}(${v}, ${o[2]})`, "expose してから頂点の値を変え、update で計算し直します。", k, {active: [v]});
      } else if (name === "get_vertex" || name === "get") {
        const v = vtx(o[1], k);
        core.expose(node(v)); answers[k] = show.info(node(v).info);
        emit(`${name}(${v}) = ${answers[k]}`, "expose して、遅延していた作用を値に反映してから読みます。", k, {active: [v]});
      } else extra(name, o, k, ctx);
    });
    return {steps, answers, raw: {answers, structure: dumpCore(core)}};
  }
  // C++ と比べるための構造：頂点の節点の l・r・p・rev・light・belong と、rake の節点の l・r・p（番号は storage の位置）
  function dumpCore(core) {
    const v = x => (x ? x.index : -1);
    return {vertices: core.vertices.map(x => [v(x.l), v(x.r), v(x.p), Number(x.rev), v(x.light), v(x.belong)]),
      rake: core.rake.storage.map(x => [v(x.l), v(x.r), v(x.p)]), spare: core.rake.spare.map(v)};
  }

  // ---- Top Tree の上の 4 件 ---------------------------------------------------------------
  const baseDefs = {link: ["int", "int"], cut: ["int", "int"], connected: ["int", "int"], make_root: ["int"]};
  // DistanceSumTreeDP（fully_dynamic_tree_dp.hpp）：Path = {length, mass, top, bottom}
  const DISTANCE_SUM = {
    vertex: w => ({length: 1, mass: w, top: 0, bottom: 0}),
    addVertex: (p, w) => ({length: 1, mass: p.mass + w, top: p.distance, bottom: p.distance}),
    addEdge: p => ({mass: p.mass, distance: p.top + p.mass}),
    rake: (a, b) => ({mass: a.mass + b.mass, distance: a.distance + b.distance}),
    compress: (a, b) => ({length: a.length + b.length, mass: a.mass + b.mass, top: a.top + b.top + a.length * b.mass, bottom: b.bottom + a.bottom + b.length * a.mass})
  };
  function dynamicTopTree(input) {
    const n = integer(input.n, 1, 8, "頂点数 n "), values = readValues(input, n, {lo: 0, hi: 99, name: "頂点の重さ"});
    const show = {info: x => String(x), point: p => `m${p.mass} d${p.distance}`, path: p => `len${p.length} m${p.mass} 上${p.top} 下${p.bottom}`,
      read: (x, k) => integer(x, 0, 99, `${k + 1} 番目の操作の重さ `)};
    const res = topTreeMode({input, spec: DISTANCE_SUM, show, n, infos: values,
      defs: {...baseDefs, set_vertex: ["int", "int"], get_vertex: ["int"], path_cluster: ["int", "int"], component_cluster: ["int"], subtree_cluster: ["int", "int"]},
      describe: {title: `DynamicTopTree<DistanceSumTreeDP>(${vec(values)})`, detail: "頂点ごとに節点を作ります。Path は {頂点数 length, 重さの和 mass, 上端からの距離和 top, 下端からの距離和 bottom}。"},
      extra(name, o, k, {core, node, answers, emit, connected, vtx}) {
        if (name === "path_cluster") {
          const u = vtx(o[1], k), v = vtx(o[2], k);
          if (!connected(u, v, k)) { answers[k] = "nullopt"; emit(`path_cluster(${u}, ${v}) = nullopt`, "別の木です。", k, {active: [u, v]}); return; }
          answers[k] = show.path(core.queryPath(node(u), node(v)));
          emit(`path_cluster(${u}, ${v}) = ${answers[k]}`, `evert(${u})・expose(${v}) で ${u}–${v} のパスが heavy path になり、その sum が答え（パスと、そこにぶら下がる部分木全体）です。`, k, {active: [u, v]});
        } else if (name === "component_cluster") {
          const r = vtx(o[1], k);
          answers[k] = show.path(core.query(node(r)));
          emit(`component_cluster(${r}) = ${answers[k]}`, `evert(${r}) して根の sum を読みます。top が Σ 重さ × ${r} からの距離です。`, k, {active: [r]});
        } else {
          const r = vtx(o[1], k), v = vtx(o[2], k);
          if (!connected(r, v, k)) { answers[k] = "nullopt"; emit(`subtree_cluster(${r}, ${v}) = nullopt`, "別の木です。", k, {active: [r, v]}); return; }
          answers[k] = show.path(core.querySubtree(node(r), node(v)));
          emit(`subtree_cluster(${r}, ${v}) = ${answers[k]}`, `根 ${r} で見た ${v} の部分木：evert(${r})・expose(${v}) のあと、左（親側）を一時的に外して sum を計算します。`, k, {active: [r, v]});
        }
      }});
    return {...res, result: {n}};
  }
  // TopTreeMonoidAction（lazy_top_tree.hpp）を、AffineSumAction・AddSumAction で作る。S = {sum, length}
  const op = (a, b) => ({sum: a.sum + b.sum, length: a.length + b.length}), e = () => ({sum: 0, length: 0});
  function monoidActionSpec(action) {
    const all = p => op(p.spine, p.off);
    return {
      vertex: x => ({spine: x, off: e()}), addVertex: (p, x) => ({spine: x, off: p}), addEdge: p => all(p), rake: (a, b) => op(a, b),
      compress: (a, b) => ({spine: op(a.spine, b.spine), off: op(a.off, b.off)}), all,
      lazy: {id: action.id, compose: (newer, older) => action.composition(newer, older), info: (x, f) => action.mapping(f, x), point: (x, f) => action.mapping(f, x),
        path: (p, f) => ({spine: action.mapping(f, p.spine), off: p.off}), pathLight: (p, f) => ({spine: p.spine, off: action.mapping(f, p.off)})}
    };
  }
  const AFFINE = {id: () => ({a: 1, b: 0}), mapping: (f, x) => ({sum: f.a * x.sum + f.b * x.length, length: x.length}), composition: (f, g) => ({a: f.a * g.a, b: f.a * g.b + f.b})};
  const ADD = {id: () => 0, mapping: (f, x) => ({sum: x.sum + f * x.length, length: x.length}), composition: (f, g) => f + g};
  const sumText = s => `${s.sum}（${s.length} 個）`;
  function lazyTopTree(input) {
    const n = integer(input.n, 1, 8, "頂点数 n "), values = readValues(input, n);
    const spec = monoidActionSpec(AFFINE);
    const show = {info: x => String(x.sum), point: s => sumText(s), path: p => `spine ${p.spine.sum} off ${p.off.sum}`, read: (x, k) => ({sum: integer(x, -99, 99, `${k + 1} 番目の操作の値 `), length: 1})};
    const affine = (o, at, k) => ({a: integer(o[at], -9, 9, `${k + 1} 番目の操作の a `), b: integer(o[at + 1], -99, 99, `${k + 1} 番目の操作の b `)});
    const res = topTreeMode({input, spec, show, n, infos: values.map(x => ({sum: x, length: 1})),
      defs: {...baseDefs, set_vertex: ["int", "int"], get_vertex: ["int"], path_apply: ["int", "int", "int", "int"], subtree_apply: ["int", "int", "int", "int"], component_apply: ["int", "int", "int"],
        path_cluster: ["int", "int"], component_cluster: ["int"], subtree_cluster: ["int", "int"]},
      describe: {title: `LazyTopTree<TopTreeMonoidAction<AffineSumAction>>(${vec(values)})`, detail: "Path は {spine = heavy path 上の頂点の和, off = そこにぶら下がる部分木の和}。作用 x ↦ a·x + b を、パスには hlazy、ぶら下がる部分には llazy として遅らせて伝えます。"},
      extra(name, o, k, {core, node, answers, emit, connected, vtx}) {
        if (name === "path_apply") {
          const u = vtx(o[1], k), v = vtx(o[2], k), f = affine(o, 3, k);
          if (!connected(u, v, k)) { answers[k] = "false"; emit(`path_apply(${u}, ${v}, {${f.a}, ${f.b}}) = false`, "別の木なので何もしません。", k, {active: [u, v]}); return; }
          core.propagatePath(node(u), node(v), f); answers[k] = "true";
          emit(`path_apply(${u}, ${v}, {${f.a}, ${f.b}}) = true`, `evert(${u})・expose(${v}) で ${u}–${v} のパスを heavy path にし、その spine にだけ作用を伝えます（hlazy）。`, k, {active: [u, v]});
        } else if (name === "subtree_apply" || name === "component_apply") {
          const r = vtx(o[1], k), v = name === "subtree_apply" ? vtx(o[2], k) : r, f = affine(o, name === "subtree_apply" ? 3 : 2, k), call = name === "subtree_apply" ? `subtree_apply(${r}, ${v}, {${f.a}, ${f.b}})` : `component_apply(${r}, {${f.a}, ${f.b}})`;
          if (!connected(r, v, k)) { answers[k] = "false"; emit(`${call} = false`, "別の木なので何もしません。", k, {active: [r, v]}); return; }
          core.propagateSubtree(node(r), node(v), f);
          if (name === "subtree_apply") answers[k] = "true";
          emit(`${call}${name === "subtree_apply" ? " = true" : ""}`, `evert(${r})・expose(${v}) のあと、左（親側）を一時的に外して ${v} の部分木の spine と off の両方に作用を伝えます。`, k, {active: [r, v]});
        } else if (name === "path_cluster") {
          const u = vtx(o[1], k), v = vtx(o[2], k);
          if (!connected(u, v, k)) { answers[k] = "nullopt"; emit(`path_cluster(${u}, ${v}) = nullopt`, "別の木です。", k, {active: [u, v]}); return; }
          const p = core.queryPath(node(u), node(v));
          answers[k] = show.path(p);
          emit(`path_cluster(${u}, ${v}) = ${answers[k]}`, `spine.sum = ${p.spine.sum} がパス上の頂点の和です。`, k, {active: [u, v]});
        } else if (name === "component_cluster") {
          const r = vtx(o[1], k), p = core.query(node(r));
          answers[k] = show.path(p);
          emit(`component_cluster(${r}) = ${answers[k]}`, `all().sum = ${spec.all(p).sum} が成分全体の和です。`, k, {active: [r]});
        } else {
          const r = vtx(o[1], k), v = vtx(o[2], k);
          if (!connected(r, v, k)) { answers[k] = "nullopt"; emit(`subtree_cluster(${r}, ${v}) = nullopt`, "別の木です。", k, {active: [r, v]}); return; }
          const p = core.querySubtree(node(r), node(v));
          answers[k] = show.path(p);
          emit(`subtree_cluster(${r}, ${v}) = ${answers[k]}`, `all().sum = ${spec.all(p).sum} が根 ${r} で見た ${v} の部分木の和です。`, k, {active: [r, v]});
        }
      }});
    return {...res, result: {n}};
  }
  function dynamicSubtreeAggregate(input) {
    const n = integer(input.n, 1, 8, "頂点数 n "), values = readValues(input, n);
    const spec = monoidActionSpec(ADD);
    const show = {info: x => String(x.sum), point: s => sumText(s), path: p => `spine ${p.spine.sum} off ${p.off.sum}`, read: (x, k) => ({sum: integer(x, -99, 99, `${k + 1} 番目の操作の値 `), length: 1})};
    const res = topTreeMode({input, spec, show, n, infos: values.map(x => ({sum: x, length: 1})),
      defs: {...baseDefs, set: ["int", "int"], get: ["int"], subtree_prod: ["int", "int"], subtree_apply: ["int", "int", "int"], component_prod: ["int"], component_apply: ["int", "int"], path_prod: ["int", "int"], path_apply: ["int", "int", "int"]},
      describe: {title: `DynamicSubtreeAggregate<AddSumAction>(${vec(values)})`, detail: "LazyTopTree を、区間加算・区間和の作用で包んだものです。根を指定した部分木・パス・成分に足し、和を求めます。"},
      extra(name, o, k, {core, node, answers, emit, connected, vtx}) {
        const f = x => integer(x, -99, 99, `${k + 1} 番目の操作の足す値 `);
        if (name === "subtree_prod" || name === "subtree_apply") {
          const r = vtx(o[1], k), v = vtx(o[2], k), x = name === "subtree_apply" ? f(o[3]) : null, call = `${name}(${r}, ${v}${x === null ? "" : `, ${x}`})`;
          if (!connected(r, v, k)) { answers[k] = x === null ? "nullopt" : "false"; emit(`${call} = ${answers[k]}`, "別の木です。", k, {active: [r, v]}); return; }
          if (x === null) { answers[k] = spec.all(core.querySubtree(node(r), node(v))).sum; emit(`${call} = ${answers[k]}`, `根 ${r} で見た ${v} の部分木の和（spine と off の和）です。`, k, {active: [r, v]}); }
          else { core.propagateSubtree(node(r), node(v), x); answers[k] = "true"; emit(`${call} = true`, `根 ${r} で見た ${v} の部分木のすべての頂点に ${x} を足します（遅延して伝える）。`, k, {active: [r, v]}); }
        } else if (name === "component_prod") {
          const v = vtx(o[1], k);
          answers[k] = spec.all(core.query(node(v))).sum;
          emit(`component_prod(${v}) = ${answers[k]}`, "evert して根の all() を読みます。", k, {active: [v]});
        } else if (name === "component_apply") {
          const v = vtx(o[1], k), x = f(o[2]);
          core.isConnected(node(v), node(v));
          core.propagateSubtree(node(v), node(v), x);
          emit(`component_apply(${v}, ${x})`, `subtree_apply(${v}, ${v}, ${x}) と同じです。成分全体に足します。`, k, {active: [v]});
        } else {
          const u = vtx(o[1], k), v = vtx(o[2], k), x = name === "path_apply" ? f(o[3]) : null, call = `${name}(${u}, ${v}${x === null ? "" : `, ${x}`})`;
          if (!connected(u, v, k)) { answers[k] = x === null ? "nullopt" : "false"; emit(`${call} = ${answers[k]}`, "別の木です。", k, {active: [u, v]}); return; }
          if (x === null) { answers[k] = core.queryPath(node(u), node(v)).spine.sum; emit(`${call} = ${answers[k]}`, "パス上の頂点の和（spine）です。", k, {active: [u, v]}); }
          else { core.propagatePath(node(u), node(v), x); answers[k] = "true"; emit(`${call} = true`, `パス上の頂点すべてに ${x} を足します。`, k, {active: [u, v]}); }
        }
      }});
    return {...res, result: {n}};
  }
  // IndependentSetTreeDP<StaticModInt<998244353>>：Path は 2×2 の行列、Point = {any, white}
  const MOD = 998244353n, mm = (a, b) => a * b % MOD, ma = (a, b) => (a + b) % MOD;
  const INDEPENDENT = {
    vertex: w => INDEPENDENT.addVertex({any: 1n, white: 1n}, w),
    addVertex: (p, w) => [[p.any, p.any], [mm(w, p.white), 0n]],
    addEdge: p => ({any: ma(p[0][0], p[1][0]), white: p[0][0]}),
    rake: (a, b) => ({any: mm(a.any, b.any), white: mm(a.white, b.white)}),
    compress: (a, b) => [0, 1].map(i => [0, 1].map(j => ma(mm(a[i][0], b[0][j]), mm(a[i][1], b[1][j])))),
    finish: p => ma(p[0][0], p[1][0])
  };
  function fullyDynamicTreeDP(input) {
    const n = integer(input.n, 1, 8, "頂点数 n "), values = readValues(input, n, {lo: 0, hi: 99, name: "頂点の重み"});
    const show = {info: x => String(x), point: p => `any ${p.any} white ${p.white}`, path: p => `[[${p[0][0]}, ${p[0][1]}], [${p[1][0]}, ${p[1][1]}]]`, read: (x, k) => BigInt(integer(x, 0, 99, `${k + 1} 番目の操作の重み `))};
    const res = topTreeMode({input, spec: INDEPENDENT, show, n, infos: values.map(BigInt),
      defs: {...baseDefs, set_vertex: ["int", "int"], get_vertex: ["int"], query: ["int"], subtree_query: ["int", "int"]},
      describe: {title: `FullyDynamicIndependentSet<mint>(${vec(values)})`, detail: "重み w の頂点を選ぶと w 倍する独立集合の重み付き個数（mod 998244353）。Path は上端・下端を選ぶか（黒）選ばないか（白）の 2×2 の表、Point は {子をどれでもよい場合, 子を選ばない場合}。"},
      extra(name, o, k, {core, node, answers, emit, connected, vtx}) {
        if (name === "query") {
          const r = vtx(o[1], k);
          answers[k] = String(INDEPENDENT.finish(core.query(node(r))));
          emit(`query(${r}) = ${answers[k]}`, `evert(${r}) した根の Path の、上端が白・黒の場合の和（下端は白）です。`, k, {active: [r]});
        } else {
          const r = vtx(o[1], k), v = vtx(o[2], k);
          if (!connected(r, v, k)) { answers[k] = "nullopt"; emit(`subtree_query(${r}, ${v}) = nullopt`, "別の木です。", k, {active: [r, v]}); return; }
          answers[k] = String(INDEPENDENT.finish(core.querySubtree(node(r), node(v))));
          emit(`subtree_query(${r}, ${v}) = ${answers[k]}`, `根 ${r} で見た ${v} の部分木だけの値です。`, k, {active: [r, v]});
        }
      }});
    return {...res, result: {n}};
  }

  const MODELS = {link_cut_tree: linkCutTree, euler_tour_tree: eulerTourTree, dynamic_top_tree: dynamicTopTree, lazy_top_tree: lazyTopTree,
    dynamic_subtree_aggregate: dynamicSubtreeAggregate, fully_dynamic_tree_dp: fullyDynamicTreeDP};
  function run(id, input) {
    if (!Object.prototype.hasOwnProperty.call(MODELS, id)) fail(`図解 ${id} はありません。`);
    return MODELS[id](input || {});
  }
  const api = {run, ids: Object.keys(MODELS), LIMITS, LinkCutTree, EulerTourTree, TopTreeCore};
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.TreeDynamic = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
