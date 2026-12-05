// 順序付き構造（ordered_structure）のうち、旧ページから移した 25 件の教材用モデル。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ ordered_structure/*.hpp の C++ と同じ手順・乱数・返り値で動かす
// （Treap などの優先度も C++ と同じ splitmix64 と種で作るので、木の形も C++ と一致する）。
//
//   OrderedStructureVariants.run(id, input) → {steps, answers, result?}
//   step = {title, detail, op（-1 は構築・初期状態）, state（C++ のメンバー名 → 値。変化の欄に出す）, panels（図の部品）}
//   panel = {title, place?: "figure" | "details", hot?} と、次のどれか 1 つ
//     table: {columns, rows}  strip: {strip: [...], labels?}  grid: {grid, rowLabels?, colLabels?}
//     tree: {tree: {n, labels, sub, top, edges: [[u, v, label, class]], classes}, active}
// 図の操作の答えは answers[操作の番号]。
(function (root) {
  "use strict";
  const clone = value => JSON.parse(JSON.stringify(value));
  const last = list => list[list.length - 1];
  const fail = message => { throw new Error(message); };
  function integer(x, lo, hi, name) {
    if (!Number.isInteger(x) || x < lo || x > hi) fail(`${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  function numbers(list, name, min, max, abs = 999) {
    if (!Array.isArray(list) || list.length < min || list.length > max || list.some(x => !Number.isSafeInteger(x) || Math.abs(x) > abs))
      fail(`${name}は −${abs}〜${abs} の整数を ${min}〜${max} 個入れてください。`);
    return list.slice();
  }
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const bitLength = x => (x <= 0 ? 0 : Math.floor(Math.log2(x)) + 1);
  function bounds(l, r, n) {
    integer(l, 0, n, "左端 l ");
    integer(r, 0, n, "右端 r ");
    if (l > r) fail(`l ≤ r にしてください（l = ${l}、r = ${r}）。`);
  }
  const show = x => (x === null || x === undefined ? "nullopt" : x === Infinity ? "∞" : x === "" ? "ε" : String(x));

  // C++ の random()：state += 黄金比の定数のあと splitmix64 で混ぜる。版ごとに複製できるよう state は BigInt で持つ。
  const MASK = (1n << 64n) - 1n;
  function splitmix(state) {
    const next = (state + 0x9e3779b97f4a7c15n) & MASK;
    let x = next;
    x = ((x ^ (x >> 30n)) * 0xbf58476d1ce4e5b9n) & MASK;
    x = ((x ^ (x >> 27n)) * 0x94d049bb133111ebn) & MASK;
    return [next, x ^ (x >> 31n)];
  }
  function generator(seed) {
    const g = {state: BigInt(seed), next() { const [s, x] = splitmix(g.state); g.state = s; return x; }};
    return g;
  }
  // 図に出す優先度は上位 10 bit（0〜1023）。大小の向きは 64 bit の値と同じ
  const short = p => Number(p >> 54n);

  // 操作列を順に実行し、手順と答えを集める。snapshot(extra) は {state, panels} を返す。
  function session(snapshot) {
    const steps = [], answers = {};
    let op = -1;
    return {
      steps, answers,
      get op() { return op; },
      emit(title, detail, extra = {}) { steps.push({title, detail, op, ...clone(snapshot(extra))}); },
      answer(value) { answers[op] = value; },
      run(ops, handlers) {
        if (!Array.isArray(ops)) fail("操作列は配列で指定してください。");
        if (ops.length > 40) fail("操作は 40 個までにしてください。");
        ops.forEach((item, k) => {
          op = k;
          if (!Array.isArray(item) || !Object.prototype.hasOwnProperty.call(handlers, item[0])) fail(`${k + 1} 番目の操作「${Array.isArray(item) ? item[0] : item}」は使えません。使える操作：${Object.keys(handlers).join("、")}`);
          try { handlers[item[0]](...item.slice(1)); }
          catch (error) { throw new Error(`${k + 1} 番目の操作（${item.join(" ")}）：${error.message}`); }
        });
      },
    };
  }
  const strip = (title, values, {labels, hot = [], place} = {}) => ({title, strip: values.map(show), labels, hot, place});
  const table = (title, columns, rows, {hot = [], place} = {}) => ({title, columns, rows, hot, place});

  // 木の図。roots = [{id, top}]、child(id) = [左, 右]（0 は空）。片方の子しかない節点には見えない節点（ghost）を足し、
  // 左右どちらの子かが形でわかるようにする（binary = false なら子の数は自由）。0 は空の印だが、zero: true の根は描く。同じ節点が複数の根から届くとき（永続構造の共有）は、それぞれの木に描く。
  function treePanel(title, roots, child, {label, sub = () => "", top = () => "", cls = () => "", active = [], place, empty = "空です。", binary = true} = {}) {
    const labels = [], subs = [], tops = [], classes = [], edges = [], where = new Map();
    const add = (text, s, t, c) => { labels.push(text); subs.push(s); tops.push(t); classes.push(c); return labels.length - 1; };
    const visit = (k, rootTop) => {
      const me = add(label(k), sub(k), rootTop !== undefined ? rootTop : top(k), cls(k));
      if (!where.has(k)) where.set(k, []);
      where.get(k).push(me);
      const kids = child(k);
      if (kids.some(c => c)) {
        for (const c of kids) {
          if (c) edges.push([me, visit(c)]);
          else if (binary) edges.push([me, add("", "", "", "ghost"), "", "hidden"]);
        }
      }
      return me;
    };
    for (const r of roots) if (r.id || r.zero) visit(r.id, r.top);
    const hot = active.flatMap(k => where.get(k) || []);
    return {title, place, empty, active: hot, tree: {n: labels.length, labels, sub: subs, top: tops, edges, classes}};
  }

  // ---- 順位つき多重集合の木：Treap・RBST・Ordered Set（detail/ordered_tree.hpp） ------------------------
  // nodes_[0] は番兵。Treap は優先度の大きい方を上に、RBST は節点数に比例した確率で根を選ぶ。
  function orderedTree(id, input) {
    const isRBST = id === "rbst", isSet = id === "ordered_set";
    const initial = numbers(input.values || [], "最初に入れる値 ", 0, 12);
    const nodes = [{key: null, priority: 0n, left: 0, right: 0, count: 0, size: 0, distinct: 0}];
    const g = generator(712367);
    let root = 0, draws = [];
    const length = k => nodes[k].size;
    function pull(k) {
      const a = nodes[k];
      a.size = a.count + length(a.left) + length(a.right);
      a.distinct = 1 + nodes[a.left].distinct + nodes[a.right].distinct;
    }
    function split(k, x) {
      if (!k) return [0, 0];
      if (nodes[k].key < x) { const [a, b] = split(nodes[k].right, x); nodes[k].right = a; pull(k); return [k, b]; }
      const [a, b] = split(nodes[k].left, x); nodes[k].left = b; pull(k); return [a, k];
    }
    function merge(a, b) {
      if (!a || !b) return a || b;
      let left;
      if (isRBST) {
        const total = nodes[a].distinct + nodes[b].distinct, r = g.next() % BigInt(total);
        left = r < BigInt(nodes[a].distinct);
        draws.push(`merge：乱数 mod ${total} = ${r} → ${left ? `左（キー ${nodes[a].key}）` : `右（キー ${nodes[b].key}）`}を根に`);
      } else left = nodes[a].priority > nodes[b].priority;
      if (left) { nodes[a].right = merge(nodes[a].right, b); pull(a); return a; }
      nodes[b].left = merge(a, nodes[b].left); pull(b); return b;
    }
    function insertNew(k, p, path) {
      if (!k) return p;
      let top;
      if (isRBST) {
        const r = g.next() % BigInt(nodes[k].distinct + 1);
        top = r === 0n;
        draws.push(`キー ${nodes[k].key} の部分木（${nodes[k].distinct} 節点）：乱数 mod ${nodes[k].distinct + 1} = ${r}${top ? " → 新しい節点を根にする" : ""}`);
      } else top = nodes[p].priority > nodes[k].priority;
      path.push(k);
      if (top) { const [a, b] = split(k, nodes[p].key); nodes[p].left = a; nodes[p].right = b; pull(p); return p; }
      if (nodes[p].key < nodes[k].key) nodes[k].left = insertNew(nodes[k].left, p, path);
      else nodes[k].right = insertNew(nodes[k].right, p, path);
      pull(k); return k;
    }
    function find(x) {
      const path = [];
      let k = root;
      while (k) {
        path.push(k);
        if (x < nodes[k].key) k = nodes[k].left;
        else if (nodes[k].key < x) k = nodes[k].right;
        else return {k, path};
      }
      return {k: 0, path};
    }
    function increment(k, x) {
      if (x < nodes[k].key) increment(nodes[k].left, x);
      else if (nodes[k].key < x) increment(nodes[k].right, x);
      else ++nodes[k].count;
      pull(k);
    }
    function remove(k, x) {
      if (x < nodes[k].key) nodes[k].left = remove(nodes[k].left, x);
      else if (nodes[k].key < x) nodes[k].right = remove(nodes[k].right, x);
      else if (nodes[k].count > 1) --nodes[k].count;
      else return merge(nodes[k].left, nodes[k].right);
      pull(k); return k;
    }
    function orderOfKey(x) {
      let result = 0, k = root;
      const path = [];
      while (k) {
        path.push(k);
        if (nodes[k].key < x) { result += length(nodes[k].left) + nodes[k].count; k = nodes[k].right; }
        else k = nodes[k].left;
      }
      return {result, path};
    }
    function kth(p) {
      if (p < 0 || p >= length(root)) return {value: null, path: []};
      let k = root;
      const path = [];
      for (;;) {
        path.push(k);
        const l = length(nodes[k].left);
        if (p < l) k = nodes[k].left;
        else if (p < l + nodes[k].count) return {value: nodes[k].key, path};
        else { p -= l + nodes[k].count; k = nodes[k].right; }
      }
    }
    const keys = () => { const out = [], walk = k => { if (!k) return; walk(nodes[k].left); for (let i = 0; i < nodes[k].count; i++) out.push(nodes[k].key); walk(nodes[k].right); }; walk(root); return out; };
    const copy = () => ({nodes: nodes.map(x => ({...x})), root});
    const view = (snap, {active = [], fresh = []} = {}) => treePanel(isRBST ? "木（下の数は部分木の節点数 distinct）" : "木（下の数は優先度の上位 10 bit。親ほど大きい）", [{id: snap.root}],
      k => [snap.nodes[k].left, snap.nodes[k].right], {
        label: k => (snap.nodes[k].count > 1 ? `${snap.nodes[k].key}×${snap.nodes[k].count}` : String(snap.nodes[k].key)),
        sub: k => (isRBST ? `d ${snap.nodes[k].distinct}` : `p ${short(snap.nodes[k].priority)}`),
        cls: k => (fresh.includes(k) ? "changed" : ""), active, empty: "空の木です（root_ = 0）。"});
    const s = session(({panels}) => ({
      state: {"size()": length(root), "中身（昇順）": keys().join(" ") || "空", "nodes_.size()": nodes.length},
      panels: panels || [view(copy())],
    }));
    function insert(x, quiet) {
      if (find(x).k) {
        if (isSet) {
          if (!quiet) s.emit(`insert(${x})：すでにある`, "Ordered Set は重複を入れず false を返します（木は変わりません）。", {panels: [view(copy(), {active: find(x).path})]});
          return false;
        }
        const path = find(x).path;
        increment(root, x);
        s.emit(`insert(${x})：個数を 1 増やす`, `同じキーの節点があるので新しい節点は作らず、count を増やして経路の size を直します。`, {panels: [view(copy(), {active: path, fresh: [last(path)]})]});
        return true;
      }
      const before = copy(), p = nodes.length, path = [];
      nodes.push({key: x, priority: g.next(), left: 0, right: 0, count: 1, size: 1, distinct: 1});
      draws = [];
      root = insertNew(root, p, path);
      const where = path.length && nodes[p].left !== path[path.length - 1] && nodes[p].right !== path[path.length - 1] ? null : last(path);
      const how = isRBST
        ? `新しい節点を作り（乱数を 1 つ使う）、根から順に「その部分木の節点数 + 1 分の 1」の確率で新しい節点を根にするか決めます。${draws.join("。")}${draws.length ? "。" : ""}`
        : `新しい節点の優先度は ${short(nodes[p].priority)}（上位 10 bit）。優先度が自分より小さい節点に当たるまで二分探索木として降り、${where ? `キー ${nodes[where].key} の部分木を x で split して左右の子にします。` : "葉の位置に付けます。"}`;
      if (!quiet) s.emit(`insert(${x})：降りる道`, how, {panels: [view(before, {active: path.filter(k => k !== where)})]});
      s.emit(`insert(${x})${quiet ? "（最初の挿入）" : "：つないだ"}`, quiet ? how : `新しい節点（オレンジ）を根とする部分木に、split した ${where ? "2 つ" : "0 個"}の部分木を左右の子としてつなぎました。`,
        {panels: [view(copy(), {fresh: [p]})]});
      return true;
    }
    initial.forEach(x => insert(x, true));
    if (!initial.length) s.emit("空の木", "root_ = 0（番兵）です。操作で値を入れてください。");
    s.run(input.ops || [], {
      insert(x) {
        integer(x, -999, 999, "値 x ");
        if (length(root) >= 24) fail("図の木は 24 個までにしてください。");
        const ok = insert(x, false);
        if (isSet) s.answer(ok);
      },
      erase(x) {
        integer(x, -999, 999, "値 x ");
        const {k, path} = find(x);
        if (!k) { s.emit(`erase(${x})：ない`, "count(x) = 0 なので false を返し、木は変わりません。", {panels: [view(copy(), {active: path})]}); s.answer(false); return; }
        const before = copy(), many = nodes[k].count > 1;
        draws = [];
        root = remove(root, x);
        s.emit(`erase(${x})：見つけた`, many ? "count が 2 以上なので 1 減らすだけです。" : "この節点の左右の部分木を merge して、節点の代わりにつなぎます。", {panels: [view(before, {active: path})]});
        s.emit(`erase(${x})：${many ? "個数を 1 減らした" : "左右を merge した"}`, many ? "経路の size を直しました。" : `${isRBST ? `merge は乱数で根を選びます。${draws.join("。")}${draws.length ? "。" : ""}` : "merge は優先度の大きい方を根にします。"}`, {panels: [view(copy(), {fresh: many ? [k] : []})]});
        s.answer(true);
      },
      count(x) {
        integer(x, -999, 999, "値 x ");
        const {k, path} = find(x);
        s.emit(`count(${x}) = ${k ? nodes[k].count : 0}`, "根から二分探索木として降ります。節点ごとに同じキーの個数 count を持っています。", {panels: [view(copy(), {active: path})]});
        s.answer(k ? nodes[k].count : 0);
      },
      order_of_key(x) {
        integer(x, -999, 999, "値 x ");
        const {result, path} = orderOfKey(x);
        s.emit(`order_of_key(${x}) = ${result}`, "x より小さいキーの節点で右へ進むたびに、左の部分木の size とその節点の count を足します。", {panels: [view(copy(), {active: path})]});
        s.answer(result);
      },
      kth(p) {
        integer(p, -99, 99, "順位 k ");
        const {value, path} = kth(p);
        s.emit(`kth(${p}) = ${show(value)}`, value === null ? "k < 0 か k ≥ size() なので nullopt です。" : "左の部分木の size と count を k と比べて降ります（0 始まり）。", {panels: [view(copy(), {active: path})]});
        s.answer(value);
      },
      lower_bound(x) {
        integer(x, -999, 999, "値 x ");
        const rank = orderOfKey(x).result, {value, path} = kth(rank);
        s.emit(`lower_bound(${x}) = ${show(value)}`, `kth(order_of_key(x)) = kth(${rank}) として求めます。x 以上の値がなければ nullopt です。`, {panels: [view(copy(), {active: path})]});
        s.answer(value);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Splay Tree（splay_tree.hpp） ----------------------------------------------------------------
  // 参照した節点（見つからなければ最後に見た節点）を回転で根へ上げる。nodes_ は 1 始まりの添字で持つ。
  function splayTree(input) {
    const initial = numbers(input.values || [], "最初に入れる値 ", 0, 12);
    const nodes = [null];
    let root = 0, quiet = false;
    const at = k => nodes[k], length = k => (k ? nodes[k].size : 0);
    const pull = k => { at(k).size = length(at(k).left) + length(at(k).right) + at(k).count; };
    const copy = () => ({nodes: nodes.map(x => x && {...x}), root});
    const view = (snap, {active = [], fresh = []} = {}) => treePanel("木（下の数は部分木の size）", [{id: snap.root}], k => [snap.nodes[k].left, snap.nodes[k].right], {
      label: k => (snap.nodes[k].count > 1 ? `${snap.nodes[k].key}×${snap.nodes[k].count}` : String(snap.nodes[k].key)),
      sub: k => `size ${snap.nodes[k].size}`, cls: k => (fresh.includes(k) ? "changed" : ""), active, empty: "空の木です（root_ = 0）。"});
    const keys = () => { const out = [], walk = k => { if (!k) return; walk(at(k).left); for (let i = 0; i < at(k).count; i++) out.push(at(k).key); walk(at(k).right); }; walk(root); return out; };
    const s = session(({panels}) => ({state: {"size()": length(root), "中身（昇順）": keys().join(" ") || "空", "根のキー": root ? at(root).key : "なし"}, panels: panels || [view(copy())]}));
    function rotate(x) {
      const p = at(x).parent, g = at(p).parent, right = at(p).right === x, middle = right ? at(x).left : at(x).right;
      if (g) { if (at(g).left === p) at(g).left = x; else at(g).right = x; } else root = x;
      at(x).parent = g;
      if (right) { at(p).right = middle; at(x).left = p; } else { at(p).left = middle; at(x).right = p; }
      at(p).parent = x;
      if (middle) at(middle).parent = p;
      pull(p); pull(x);
    }
    function splay(x) {
      while (at(x).parent) {
        const p = at(x).parent, g = at(p).parent;
        let kind = "zig（親が根なので 1 回の回転）";
        if (g) {
          const straight = (at(g).left === p) === (at(p).left === x);
          kind = straight ? "zig-zig（親を先に回し、次に自分を回す）" : "zig-zag（自分を 2 回回す）";
          rotate(straight ? p : x);
        }
        rotate(x);
        if (!quiet) s.emit(`splay(${at(x).key})：${kind.split("（")[0]}`, `${kind}。キー ${at(x).key} が ${at(x).parent ? "上がりました" : "根になりました"}。`, {panels: [view(copy(), {active: [x]})]});
      }
    }
    function find(key) {
      let k = root, lastSeen = 0;
      const path = [];
      while (k) {
        lastSeen = k; path.push(k);
        if (key < at(k).key) k = at(k).left;
        else if (at(k).key < key) k = at(k).right;
        else break;
      }
      if (!quiet && path.length) s.emit(`${key} を探す`, k ? `キー ${key} の節点を見つけました。これを splay します。` : `キー ${key} はありません。最後に見た節点（キー ${at(lastSeen).key}）を splay します。`, {panels: [view(copy(), {active: path})]});
      if (k) { splay(k); return k; }
      if (lastSeen) splay(lastSeen);
      return 0;
    }
    function insert(key) {
      if (!root) { nodes.push({key, parent: 0, left: 0, right: 0, count: 1, size: 1}); root = nodes.length - 1; s.emit(`insert(${key})${quiet ? "（最初の挿入）" : ""}`, "空の木なので根にします。", {panels: [view(copy(), {fresh: [root]})]}); return; }
      let k = root;
      const path = [];
      for (;;) {
        path.push(k);
        if (!(key < at(k).key) && !(at(k).key < key)) {
          ++at(k).count; pull(k);
          if (!quiet) s.emit(`insert(${key})：個数を 1 増やす`, "同じキーの節点の count を増やし、その節点を splay します（経路の size は回転のたびに直ります）。", {panels: [view(copy(), {active: path, fresh: [k]})]});
          splay(k);
          if (quiet) s.emit(`insert(${key})（最初の挿入）`, "同じキーの count を増やし、その節点を splay しました。", {panels: [view(copy(), {fresh: [k]})]});
          return;
        }
        const right = at(k).key < key, next = right ? at(k).right : at(k).left;
        if (next) { k = next; continue; }
        nodes.push({key, parent: k, left: 0, right: 0, count: 1, size: 1});
        const x = nodes.length - 1;
        if (right) at(k).right = x; else at(k).left = x;
        if (!quiet) s.emit(`insert(${key})：葉に付ける`, "普通の二分探索木と同じく葉に付けます（祖先の size はまだ古いまま。splay の回転で直ります）。", {panels: [view(copy(), {active: path, fresh: [x]})]});
        splay(x);
        if (quiet) s.emit(`insert(${key})（最初の挿入）`, "葉に付けて、その節点を根まで splay しました。", {panels: [view(copy(), {fresh: [x]})]});
        return;
      }
    }
    quiet = true;
    initial.forEach(insert);
    quiet = false;
    if (!initial.length) s.emit("空の木", "root_ = 0 です。操作で値を入れてください。");
    s.run(input.ops || [], {
      insert(x) { integer(x, -999, 999, "値 x "); if (length(root) >= 24) fail("図の木は 24 個までにしてください。"); insert(x); },
      erase(x) {
        integer(x, -999, 999, "値 x ");
        const k = find(x);
        if (!k) { s.emit(`erase(${x}) = false`, "キーがないので false を返します（最後に見た節点は splay 済み）。"); s.answer(false); return; }
        if (at(k).count > 1) { --at(k).count; pull(k); s.emit(`erase(${x})：個数を 1 減らす`, "根にある節点の count を減らしました。", {panels: [view(copy(), {fresh: [k]})]}); s.answer(true); return; }
        const left = at(k).left, right = at(k).right;
        if (left) at(left).parent = 0;
        if (right) at(right).parent = 0;
        root = left;
        if (!left) { root = right; s.emit(`erase(${x})：根を外す`, "左の部分木がないので、右の部分木をそのまま木にします。"); s.answer(true); return; }
        let m = left;
        while (at(m).right) m = at(m).right;
        s.emit(`erase(${x})：根を外す`, `左の部分木の最大（キー ${at(m).key}）を splay して左の根にし、その右に元の右の部分木をつなぎます。`, {panels: [view({nodes: copy().nodes, root: left}, {active: [m]})]});
        splay(m);
        at(m).right = right;
        if (right) at(right).parent = m;
        pull(m);
        s.emit(`erase(${x})：右をつないだ`, "左の最大は右の子を持たないので、そこへ右の部分木をつなげます。", {panels: [view(copy(), {fresh: [m]})]});
        s.answer(true);
      },
      count(x) { integer(x, -999, 999, "値 x "); const k = find(x); const c = k ? at(k).count : 0; s.emit(`count(${x}) = ${c}`, "探索のたびに木の形が変わります（splay）。"); s.answer(c); },
      order_of_key(x) {
        integer(x, -999, 999, "値 x ");
        let k = root, lastSeen = 0, result = 0;
        const path = [];
        while (k) { lastSeen = k; path.push(k); if (at(k).key < x) { result += length(at(k).left) + at(k).count; k = at(k).right; } else k = at(k).left; }
        s.emit(`order_of_key(${x})：降りる`, "x より小さいキーで右へ進むたびに、左の size と count を足します。最後に見た節点を splay します。", {panels: [view(copy(), {active: path})]});
        if (lastSeen) splay(lastSeen);
        s.emit(`order_of_key(${x}) = ${result}`, "x 未満の個数です。");
        s.answer(result);
      },
      kth(p) {
        integer(p, -99, 99, "順位 k ");
        if (p < 0 || p >= length(root)) { s.emit(`kth(${p}) = nullopt`, "範囲外なので木は変わりません。"); s.answer(null); return; }
        let k = root, rank = p;
        const path = [];
        for (;;) {
          path.push(k);
          const l = length(at(k).left);
          if (rank < l) k = at(k).left;
          else if (rank < l + at(k).count) break;
          else { rank -= l + at(k).count; k = at(k).right; }
        }
        s.emit(`kth(${p})：降りる`, "左の size と count を k と比べて降り、見つけた節点を splay します。", {panels: [view(copy(), {active: path})]});
        splay(k);
        s.emit(`kth(${p}) = ${at(k).key}`, "見つけた節点が根になりました。");
        s.answer(at(k).key);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Red-Black Tree（red_black_tree.hpp。左傾 Red-Black Tree） --------------------------------------
  // 赤は「親と 1 つにまとめた 2-3 木の節点」の印。右の赤は左回転、左の赤が 2 つ続けば右回転、両方の子が赤なら色反転で直す。
  function redBlackTree(input) {
    const initial = numbers(input.values || [], "最初に入れる値 ", 0, 12);
    const nodes = [null];
    let root = 0, log = [];
    const at = k => nodes[k], red = k => !!k && at(k).red, length = k => (k ? at(k).size : 0);
    const pull = k => { at(k).size = length(at(k).left) + at(k).count + length(at(k).right); };
    function leftRotate(k) { const x = at(k).right; at(k).right = at(x).left; at(x).left = k; at(x).red = at(k).red; at(k).red = true; pull(k); pull(x); log.push(`左回転（${at(k).key} の右の子 ${at(x).key} を上へ）`); return x; }
    function rightRotate(k) { const x = at(k).left; at(k).left = at(x).right; at(x).right = k; at(x).red = at(k).red; at(k).red = true; pull(k); pull(x); log.push(`右回転（${at(k).key} の左の子 ${at(x).key} を上へ）`); return x; }
    function flip(k) { at(k).red = !at(k).red; at(at(k).left).red = !at(at(k).left).red; at(at(k).right).red = !at(at(k).right).red; log.push(`色反転（${at(k).key} と 2 つの子）`); }
    function fix(k) {
      if (red(at(k).right)) k = leftRotate(k);
      if (red(at(k).left) && red(at(at(k).left).left)) k = rightRotate(k);
      if (red(at(k).left) && red(at(k).right)) flip(k);
      pull(k); return k;
    }
    function moveLeft(k) { flip(k); if (red(at(at(k).right).left)) { at(k).right = rightRotate(at(k).right); k = leftRotate(k); flip(k); } return k; }
    function moveRight(k) { flip(k); if (red(at(at(k).left).left)) { k = rightRotate(k); flip(k); } return k; }
    function add(k, key) {
      if (!k) { nodes.push({key, left: 0, right: 0, count: 1, size: 1, red: true}); return nodes.length - 1; }
      if (key < at(k).key) { const x = add(at(k).left, key); at(k).left = x; }
      else if (at(k).key < key) { const x = add(at(k).right, key); at(k).right = x; }
      else ++at(k).count;
      if (red(at(k).right) && !red(at(k).left)) k = leftRotate(k);
      if (red(at(k).left) && red(at(at(k).left).left)) k = rightRotate(k);
      if (red(at(k).left) && red(at(k).right)) flip(k);
      pull(k); return k;
    }
    function deleteMin(k) {
      if (!at(k).left) return 0;
      if (!red(at(k).left) && !red(at(at(k).left).left)) k = moveLeft(k);
      at(k).left = deleteMin(at(k).left); return fix(k);
    }
    function remove(k, key) {
      if (key < at(k).key) {
        if (!red(at(k).left) && !red(at(at(k).left).left)) k = moveLeft(k);
        at(k).left = remove(at(k).left, key);
      } else {
        if (red(at(k).left)) k = rightRotate(k);
        let equal = !(key < at(k).key) && !(at(k).key < key);
        if (equal && !at(k).right) return 0;
        if (!red(at(k).right) && !red(at(at(k).right).left)) k = moveRight(k);
        equal = !(key < at(k).key) && !(at(k).key < key);
        if (equal) {
          let x = at(k).right;
          while (at(x).left) x = at(x).left;
          log.push(`${key} の代わりに右の部分木の最小 ${at(x).key} を写し、その最小を消す`);
          at(k).key = at(x).key; at(k).count = at(x).count; at(k).right = deleteMin(at(k).right);
        } else at(k).right = remove(at(k).right, key);
      }
      return fix(k);
    }
    function decrement(k, key) {
      if (key < at(k).key) decrement(at(k).left, key);
      else if (at(k).key < key) decrement(at(k).right, key);
      else --at(k).count;
      pull(k);
    }
    function path(key) { const out = []; let k = root; while (k) { out.push(k); if (key < at(k).key) k = at(k).left; else if (at(k).key < key) k = at(k).right; else break; } return {path: out, k}; }
    const count = key => { const {k} = path(key); return k ? at(k).count : 0; };
    function validate() {
      const walk = k => {
        if (!k) return 1;
        if (red(at(k).right) || (red(k) && red(at(k).left))) return -1;
        if (at(k).size !== length(at(k).left) + at(k).count + length(at(k).right)) return -1;
        const a = walk(at(k).left), b = walk(at(k).right);
        return a < 0 || a !== b ? -1 : a + (red(k) ? 0 : 1);
      };
      return !red(root) && walk(root) > 0;
    }
    const copy = () => ({nodes: nodes.map(x => x && {...x}), root});
    const view = (snap, {active = [], fresh = []} = {}) => treePanel("木（点線の枠が赤の節点。下は色と size）", [{id: snap.root}], k => [snap.nodes[k].left, snap.nodes[k].right], {
      label: k => (snap.nodes[k].count > 1 ? `${snap.nodes[k].key}×${snap.nodes[k].count}` : String(snap.nodes[k].key)),
      sub: k => `${snap.nodes[k].red ? "赤" : "黒"} · ${snap.nodes[k].size}`,
      cls: k => [snap.nodes[k].red ? "red" : "", fresh.includes(k) ? "changed" : ""].filter(Boolean).join(" "), active, empty: "空の木です（root_ = 0）。"});
    const keys = () => { const out = [], walk = k => { if (!k) return; walk(at(k).left); for (let i = 0; i < at(k).count; i++) out.push(at(k).key); walk(at(k).right); }; walk(root); return out; };
    const blackHeight = () => { let h = 0; for (let k = root; k; k = at(k).left) if (!red(k)) ++h; return h; };
    const s = session(({panels}) => ({state: {"size()": length(root), "中身（昇順）": keys().join(" ") || "空", "黒の高さ": blackHeight(), "validate()": validate()}, panels: panels || [view(copy())]}));
    const fixes = () => (log.length ? `直した順：${log.join("、")}。` : "回転も色反転も要りませんでした。");
    function insert(x, quiet) {
      const before = copy(), {path: p} = path(x), size = nodes.length;
      log = [];
      root = add(root, x); at(root).red = false;
      if (!quiet) s.emit(`insert(${x})：降りる道`, "二分探索木として降り、葉に赤の節点を付けます（同じキーなら count を増やすだけ）。", {panels: [view(before, {active: p})]});
      s.emit(`insert(${x})${quiet ? "（最初の挿入）" : "：戻りながら直した"}`, `戻りながら各節点で「右だけ赤 → 左回転」「左が赤赤 → 右回転」「両方赤 → 色反転」の順に直し、最後に根を黒にします。${fixes()}`,
        {panels: [view(copy(), {fresh: nodes.length > size ? [nodes.length - 1] : []})]});
    }
    initial.forEach(x => insert(x, true));
    if (!initial.length) s.emit("空の木", "root_ = 0 です。操作で値を入れてください。");
    s.run(input.ops || [], {
      insert(x) { integer(x, -999, 999, "値 x "); if (length(root) >= 24) fail("図の木は 24 個までにしてください。"); insert(x, false); },
      erase(x) {
        integer(x, -999, 999, "値 x ");
        const n = count(x), {path: p} = path(x);
        if (!n) { s.emit(`erase(${x}) = false`, "count(x) = 0 なので木は変わりません。", {panels: [view(copy(), {active: p})]}); s.answer(false); return; }
        if (n > 1) { decrement(root, x); s.emit(`erase(${x})：個数を 1 減らす`, "count が 2 以上なので、経路の size を直すだけです（形は変わりません）。", {panels: [view(copy(), {active: p})]}); s.answer(true); return; }
        const before = copy();
        log = [];
        if (!red(at(root).left) && !red(at(root).right)) { at(root).red = true; log.push("根の子がどちらも黒なので根を一時的に赤に"); }
        root = remove(root, x);
        if (root) at(root).red = false;
        s.emit(`erase(${x})：降りる道`, "消す節点まで降りる途中で、行き先の子が 2-3 木の 1 キーの節点にならないよう、兄弟から赤を借ります（move_left・move_right）。", {panels: [view(before, {active: p})]});
        s.emit(`erase(${x})：消して直した`, `${fixes()}戻りながら fix で右の赤や赤の連続を直します。`, {panels: [view(copy())]});
        s.answer(true);
      },
      count(x) { integer(x, -999, 999, "値 x "); const {path: p, k} = path(x); s.emit(`count(${x}) = ${k ? at(k).count : 0}`, "最悪でも O(log n) の深さを降ります。", {panels: [view(copy(), {active: p})]}); s.answer(k ? at(k).count : 0); },
      order_of_key(x) {
        integer(x, -999, 999, "値 x ");
        let k = root, result = 0;
        const p = [];
        while (k) { p.push(k); if (at(k).key < x) { result += length(at(k).left) + at(k).count; k = at(k).right; } else k = at(k).left; }
        s.emit(`order_of_key(${x}) = ${result}`, "右へ進むたびに、左の size と count を足します。", {panels: [view(copy(), {active: p})]});
        s.answer(result);
      },
      kth(p) {
        integer(p, -99, 99, "順位 k ");
        if (p < 0 || p >= length(root)) { s.emit(`kth(${p}) = nullopt`, "範囲外です。"); s.answer(null); return; }
        let k = root, rank = p;
        const way = [];
        for (;;) { way.push(k); const n = length(at(k).left); if (rank < n) k = at(k).left; else if (rank < n + at(k).count) break; else { rank -= n + at(k).count; k = at(k).right; } }
        s.emit(`kth(${p}) = ${at(k).key}`, "左の size と count を k と比べて降ります。", {panels: [view(copy(), {active: way})]});
        s.answer(at(k).key);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Weight-Balanced Tree（weight_balanced_tree.hpp） ---------------------------------------------
  // weight = 部分木の節点数（重複は 1 節点）。どちらかの子の weight が 3/4 を超えたら、その部分木を並べ直して作り直す。
  function weightBalancedTree(input) {
    const initial = numbers(input.values || [], "最初に入れる値 ", 0, 16);
    const nodes = [null];
    let root = 0, rebuilt = [], log = [];
    const at = k => nodes[k], length = k => (k ? at(k).size : 0), weight = k => (k ? at(k).weight : 0);
    const pull = k => { at(k).size = length(at(k).left) + at(k).count + length(at(k).right); at(k).weight = weight(at(k).left) + 1 + weight(at(k).right); };
    function flatten(k, ids) { if (!k) return; flatten(at(k).left, ids); ids.push(k); flatten(at(k).right, ids); }
    function build(ids, l, r) { if (l === r) return 0; const m = l + ((r - l) >> 1), k = ids[m]; at(k).left = build(ids, l, m); at(k).right = build(ids, m + 1, r); pull(k); return k; }
    function balance(k) {
      if (!k) return 0;
      pull(k);
      if (4 * Math.max(weight(at(k).left), weight(at(k).right)) > 3 * weight(k)) {
        const ids = [];
        flatten(k, ids);
        log.push(`キー ${at(k).key} の部分木（weight ${weight(k)}：左 ${weight(at(k).left)}・右 ${weight(at(k).right)}）を作り直す`);
        rebuilt.push(...ids);
        return build(ids, 0, ids.length);
      }
      return k;
    }
    function insertNode(k, key) {
      if (!k) { nodes.push({key, left: 0, right: 0, count: 1, size: 1, weight: 1}); return nodes.length - 1; }
      if (key < at(k).key) { const x = insertNode(at(k).left, key); at(k).left = x; }
      else if (at(k).key < key) { const x = insertNode(at(k).right, key); at(k).right = x; }
      else ++at(k).count;
      return balance(k);
    }
    function eraseMin(k) { if (!at(k).left) return at(k).right; at(k).left = eraseMin(at(k).left); return balance(k); }
    function eraseNode(k, key) {
      if (key < at(k).key) at(k).left = eraseNode(at(k).left, key);
      else if (at(k).key < key) at(k).right = eraseNode(at(k).right, key);
      else if (at(k).count > 1) --at(k).count;
      else {
        if (!at(k).left) return at(k).right;
        if (!at(k).right) return at(k).left;
        let x = at(k).right;
        while (at(x).left) x = at(x).left;
        log.push(`${key} の代わりに右の部分木の最小 ${at(x).key} を写す`);
        at(k).key = at(x).key; at(k).count = at(x).count; at(k).right = eraseMin(at(k).right);
      }
      return balance(k);
    }
    function path(key) { const out = []; let k = root; while (k) { out.push(k); if (key < at(k).key) k = at(k).left; else if (at(k).key < key) k = at(k).right; else break; } return {path: out, k}; }
    const copy = () => ({nodes: nodes.map(x => x && {...x}), root});
    const view = (snap, {active = [], fresh = []} = {}) => treePanel("木（下の数は weight。どちらの子も 3/4 以下）", [{id: snap.root}], k => [snap.nodes[k].left, snap.nodes[k].right], {
      label: k => (snap.nodes[k].count > 1 ? `${snap.nodes[k].key}×${snap.nodes[k].count}` : String(snap.nodes[k].key)),
      sub: k => `w ${snap.nodes[k].weight}`, cls: k => (fresh.includes(k) ? "changed" : ""), active, empty: "空の木です（root_ = 0）。"});
    const keys = () => { const out = [], walk = k => { if (!k) return; walk(at(k).left); for (let i = 0; i < at(k).count; i++) out.push(at(k).key); walk(at(k).right); }; walk(root); return out; };
    const height = k => (k ? 1 + Math.max(height(at(k).left), height(at(k).right)) : 0);
    const s = session(({panels}) => ({state: {"size()": length(root), "中身（昇順）": keys().join(" ") || "空", "高さ": height(root)}, panels: panels || [view(copy())]}));
    const story = () => (log.length ? `${log.join("。")}。オレンジは作り直した節点です（中央を根にして並べ直す）。` : "どの節点でも 3/4 の条件を満たしているので、作り直しはありません。");
    function insert(x, quiet) {
      const before = copy(), {path: p} = path(x), size = nodes.length;
      rebuilt = []; log = [];
      root = insertNode(root, x);
      if (!quiet) s.emit(`insert(${x})：降りる道`, "二分探索木として降りて葉に付けます。同じキーなら count を増やします（weight は変わりません）。", {panels: [view(before, {active: p})]});
      s.emit(`insert(${x})${quiet ? "（最初の挿入）" : "：戻りながら確かめた"}`, `戻りながら各節点で 4·max(左, 右) > 3·weight かを確かめます。${story()}`,
        {panels: [view(copy(), {fresh: rebuilt.length ? rebuilt : nodes.length > size ? [nodes.length - 1] : []})]});
    }
    initial.forEach(x => insert(x, true));
    if (!initial.length) s.emit("空の木", "root_ = 0 です。操作で値を入れてください。");
    s.run(input.ops || [], {
      insert(x) { integer(x, -999, 999, "値 x "); if (length(root) >= 24) fail("図の木は 24 個までにしてください。"); insert(x, false); },
      erase(x) {
        integer(x, -999, 999, "値 x ");
        const {path: p, k} = path(x);
        if (!k) { s.emit(`erase(${x}) = false`, "count(x) = 0 なので木は変わりません。", {panels: [view(copy(), {active: p})]}); s.answer(false); return; }
        const before = copy();
        rebuilt = []; log = [];
        root = eraseNode(root, x);
        s.emit(`erase(${x})：降りる道`, "消す節点まで降ります。", {panels: [view(before, {active: p})]});
        s.emit(`erase(${x})：消して確かめた`, story(), {panels: [view(copy(), {fresh: rebuilt})]});
        s.answer(true);
      },
      count(x) { integer(x, -999, 999, "値 x "); const {path: p, k} = path(x); s.emit(`count(${x}) = ${k ? at(k).count : 0}`, "二分探索木として降ります。", {panels: [view(copy(), {active: p})]}); s.answer(k ? at(k).count : 0); },
      order_of_key(x) {
        integer(x, -999, 999, "値 x ");
        let k = root, result = 0;
        const p = [];
        while (k) { p.push(k); if (at(k).key < x) { result += length(at(k).left) + at(k).count; k = at(k).right; } else k = at(k).left; }
        s.emit(`order_of_key(${x}) = ${result}`, "右へ進むたびに、左の size と count を足します。", {panels: [view(copy(), {active: p})]});
        s.answer(result);
      },
      kth(p) {
        integer(p, -99, 99, "順位 k ");
        if (p < 0 || p >= length(root)) { s.emit(`kth(${p}) = nullopt`, "範囲外です。"); s.answer(null); return; }
        let k = root, rank = p;
        const way = [];
        for (;;) { way.push(k); const n = length(at(k).left); if (rank < n) k = at(k).left; else if (rank < n + at(k).count) break; else { rank -= n + at(k).count; k = at(k).right; } }
        s.emit(`kth(${p}) = ${at(k).key}`, "左の size と count を k と比べて降ります。", {panels: [view(copy(), {active: way})]});
        s.answer(at(k).key);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- 永続平衡 BST（persistent_balanced_bst.hpp。不変節点の Treap） ----------------------------------
  // insert・erase は経路の節点だけを作り直した新しい版を返し、元の版は変わらない。乱数の状態も版ごとに持つ（コピー先で進める）。
  function persistentBalancedBST(input) {
    const initial = numbers(input.values || [], "最初に入れる値 ", 0, 10);
    const pool = [null];
    const make = (key, priority, count, left, right) => { pool.push({key, priority, count, size: count + size(left) + size(right), left, right}); return pool.length - 1; };
    const size = p => (p ? pool[p].size : 0);
    function merge(a, b) {
      if (!a || !b) return a || b;
      const A = pool[a], B = pool[b];
      if (A.priority > B.priority) return make(A.key, A.priority, A.count, A.left, merge(A.right, b));
      return make(B.key, B.priority, B.count, merge(a, B.left), B.right);
    }
    function add(p, key, priority) {
      if (!p) return make(key, priority, 1, 0, 0);
      const P = pool[p];
      if (!(key < P.key) && !(P.key < key)) return make(P.key, P.priority, P.count + 1, P.left, P.right);
      if (key < P.key) {
        const x = add(P.left, key, priority), X = pool[x];
        if (X.priority > P.priority) return make(X.key, X.priority, X.count, X.left, make(P.key, P.priority, P.count, X.right, P.right));
        return make(P.key, P.priority, P.count, x, P.right);
      }
      const x = add(P.right, key, priority), X = pool[x];
      if (X.priority > P.priority) return make(X.key, X.priority, X.count, make(P.key, P.priority, P.count, P.left, X.left), X.right);
      return make(P.key, P.priority, P.count, P.left, x);
    }
    function remove(p, key) {
      if (!p) return p;
      const P = pool[p];
      if (key < P.key) return make(P.key, P.priority, P.count, remove(P.left, key), P.right);
      if (P.key < key) return make(P.key, P.priority, P.count, P.left, remove(P.right, key));
      return P.count > 1 ? make(P.key, P.priority, P.count - 1, P.left, P.right) : merge(P.left, P.right);
    }
    const versions = [{root: 0, state: 712367821n}];
    const version = v => { integer(v, 0, versions.length - 1, "版 "); return versions[v]; };
    function count(root, key) { let p = root; const path = []; while (p) { path.push(p); if (key < pool[p].key) p = pool[p].left; else if (pool[p].key < key) p = pool[p].right; else return {c: pool[p].count, path}; } return {c: 0, path}; }
    const keys = r => { const out = [], walk = p => { if (!p) return; walk(pool[p].left); for (let i = 0; i < pool[p].count; i++) out.push(pool[p].key); walk(pool[p].right); }; walk(r); return out; };
    const view = (title, r, {active = [], fresh = 0} = {}) => treePanel(title, [{id: r}], p => [pool[p].left, pool[p].right], {
      label: p => (pool[p].count > 1 ? `${pool[p].key}×${pool[p].count}` : String(pool[p].key)), top: p => `#${p}`,
      sub: p => `p ${short(pool[p].priority)}`, cls: p => (fresh && p >= fresh ? "changed" : ""), active, empty: "空の版です（root_ = nullptr）。"});
    const versionTable = hot => table("版の一覧（根の #番号が同じ部分木は共有）", ["版", "中身（昇順）", "size()", "根"],
      versions.map((v, i) => [i, keys(v.root).join(" ") || "空", size(v.root), v.root ? `#${v.root}` : "nullptr"]), {hot});
    const s = session(({panels, hot = []}) => ({state: {"版の数": versions.length, "作った節点の数": pool.length - 1}, panels: [...(panels || [view(`版 ${versions.length - 1}`, last(versions).root)]), versionTable(hot)]}));
    function insert(v, x, quiet) {
      const from = versions[v], next = {root: from.root, state: from.state}, fresh = pool.length;
      const [state, priority] = splitmix(next.state);
      next.state = state;
      next.root = add(from.root, x, priority);
      versions.push(next);
      const k = versions.length - 1;
      s.emit(`insert(${x})：版 ${v} → 版 ${k}${quiet ? "（最初の挿入）" : ""}`, `コピーした側で乱数を進めて優先度 ${short(priority)} を作り、根から ${x} までの経路だけを新しい節点（オレンジ）で作り直します。それ以外の部分木は版 ${v} と共有します（#番号が同じ）。`,
        {panels: [view(`版 ${k}（新しい版）`, next.root, {fresh}), ...(v === k - 1 && quiet ? [] : [view(`版 ${v}（元の版。変わらない）`, from.root)])], hot: [k]});
      return k;
    }
    initial.forEach((x, i) => insert(i, x, true));
    if (!initial.length) s.emit("版 0（空）", "空の版だけがあります。insert で新しい版を作ってください。");
    s.run(input.ops || [], {
      insert(v, x) {
        version(v); integer(x, -999, 999, "値 x ");
        if (versions.length >= 30) fail("版は 30 個までにしてください。");
        if (size(versions[v].root) >= 16) fail("図の木は 16 個までにしてください。");
        s.answer(`版 ${insert(v, x, false)}`);
      },
      erase(v, x) {
        const from = version(v); integer(x, -999, 999, "値 x ");
        if (versions.length >= 30) fail("版は 30 個までにしてください。");
        const fresh = pool.length, {c, path} = count(from.root, x), next = {root: from.root, state: from.state};
        if (c) next.root = remove(from.root, x);
        versions.push(next);
        const k = versions.length - 1;
        s.emit(`erase(${x})：版 ${v} → 版 ${k}`, c ? (c > 1 ? "count を 1 減らした節点と、そこまでの経路を作り直します。" : "消す節点の左右を merge し、経路を作り直します。merge で作る節点も新しくなります。") : `${x} はないので、同じ根を指す版をそのまま返します。`,
          {panels: [view(`版 ${k}（新しい版）`, next.root, {fresh}), view(`版 ${v}（元の版。変わらない）`, from.root, {active: path})], hot: [k]});
        s.answer(`版 ${k}`);
      },
      count(v, x) { const from = version(v); integer(x, -999, 999, "値 x "); const {c, path} = count(from.root, x); s.emit(`版 ${v} の count(${x}) = ${c}`, "どの版も根から普通に降りて調べます。", {panels: [view(`版 ${v}`, from.root, {active: path})], hot: [v]}); s.answer(c); },
      order_of_key(v, x) {
        const from = version(v); integer(x, -999, 999, "値 x ");
        let p = from.root, result = 0;
        const path = [];
        while (p) { path.push(p); if (pool[p].key < x) { result += size(pool[p].left) + pool[p].count; p = pool[p].right; } else p = pool[p].left; }
        s.emit(`版 ${v} の order_of_key(${x}) = ${result}`, "右へ進むたびに左の size と count を足します。", {panels: [view(`版 ${v}`, from.root, {active: path})], hot: [v]});
        s.answer(result);
      },
      kth(v, rank) {
        const from = version(v); integer(rank, -99, 99, "順位 k ");
        if (rank < 0 || rank >= size(from.root)) { s.emit(`版 ${v} の kth(${rank}) = nullopt`, "範囲外です。", {hot: [v]}); s.answer(null); return; }
        let p = from.root, k = rank;
        const path = [];
        for (;;) { path.push(p); const n = size(pool[p].left); if (k < n) p = pool[p].left; else if (k < n + pool[p].count) break; else { k -= n + pool[p].count; p = pool[p].right; } }
        s.emit(`版 ${v} の kth(${rank}) = ${pool[p].key}`, "左の size と count を k と比べて降ります。", {panels: [view(`版 ${v}`, from.root, {active: path})], hot: [v]});
        s.answer(pool[p].key);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- 列を扱う木で使うモノイド。和・最小・文字列の連結と、作用（区間加算）つきの 2 つ ----------------------------
  function parseNumber(x, name = "値 ") {
    const v = typeof x === "number" ? x : String(x).trim() === "" ? NaN : Number(x);
    return integer(v, -999, 999, name);
  }
  const MONOIDS = {
    sum: {label: "和", e: () => 0, op: (a, b) => a + b, parse: x => parseNumber(x), show: String},
    min: {label: "最小", e: () => Infinity, op: Math.min, parse: x => parseNumber(x), show},
    concat: {label: "連結", e: () => "", op: (a, b) => a + b, show,
      parse: x => { const v = String(x).trim(); if (!v.length || v.length > 3) fail("文字列の値は 1〜3 文字にしてください。"); return v; }},
    sum_add: {label: "和（区間加算）", e: () => ({sum: 0, length: 0}), op: (a, b) => ({sum: a.sum + b.sum, length: a.length + b.length}),
      parse: x => ({sum: parseNumber(x), length: 1}), show: a => String(a.sum),
      mapping: (f, x) => ({sum: x.sum + f * x.length, length: x.length}), composition: (f, g) => f + g, id: () => 0},
    min_add: {label: "最小（区間加算）", e: () => Infinity, op: Math.min, parse: x => parseNumber(x), show,
      mapping: (f, x) => (x === Infinity ? x : x + f), composition: (f, g) => f + g, id: () => 0},
  };
  const IDENTITY_ACTION = {mapping: (f, x) => x, composition: () => 0, id: () => 0};
  function monoid(name, allowed) {
    if (!allowed.includes(name)) fail(`演算は ${allowed.join("・")} のどれかにしてください。`);
    return MONOIDS[name];
  }
  // 複数行の欄の 1 行。ビューアは空白で分けた語の配列、例は文字列で渡す。「-」だけの行は空
  const words = line => {
    const list = Array.isArray(line) ? line.map(String) : String(line).trim() ? String(line).trim().split(/[\s,]+/) : [];
    return list.length === 1 && list[0] === "-" ? [] : list;
  };
  const values = (list, M, max) => {
    if (!Array.isArray(list) || list.length > max) fail(`値の列は 0〜${max} 個にしてください。`);
    return list.map(x => M.parse(x));
  };

  // ---- Implicit Treap・Lazy Reversible Treap（implicit_treap.hpp・lazy_reversible_treap.hpp） ----------------
  // 位置をキーにした Treap。split(k, count) で先頭 count 個とそれ以外に分け、merge で戻す。反転は forward と backward を入れ替える印で遅らせる。
  function sequenceTreap(id, input) {
    const lazy = id !== "implicit_treap";
    const M = monoid(input.monoid || (lazy ? "sum_add" : "sum"), lazy ? ["sum_add", "min_add"] : ["sum", "min", "concat"]);
    const initial = values(input.values || [], M, 12);
    const id0 = lazy ? M.id() : 0;
    const nodes = [{value: M.e(), forward: M.e(), backward: M.e(), priority: 0n, left: 0, right: 0, size: 0, reverse: false, lazy: id0, pending: false}];
    const g = generator(0x51f15e);
    let root = 0;
    const length = k => (k ? nodes[k].size : 0);
    const product = (k, rev = false) => (k ? (rev ? nodes[k].backward : nodes[k].forward) : M.e());
    function flip(k) { if (!k) return; const n = nodes[k]; [n.left, n.right] = [n.right, n.left]; [n.forward, n.backward] = [n.backward, n.forward]; n.reverse = !n.reverse; }
    function applyNode(k, f) {
      if (!k) return;
      const n = nodes[k];
      n.value = M.mapping(f, n.value); n.forward = M.mapping(f, n.forward); n.backward = M.mapping(f, n.backward);
      n.lazy = M.composition(f, n.lazy); n.pending = true;
    }
    function push(k) {
      const n = nodes[k];
      if (lazy && n.pending) { applyNode(n.left, n.lazy); applyNode(n.right, n.lazy); n.lazy = M.id(); n.pending = false; }
      if (n.reverse) { flip(n.left); flip(n.right); n.reverse = false; }
    }
    function pull(k) {
      const n = nodes[k];
      n.size = 1 + length(n.left) + length(n.right);
      n.forward = M.op(M.op(product(n.left), n.value), product(n.right));
      n.backward = M.op(M.op(product(n.right, true), n.value), product(n.left, true));
    }
    function split(k, count) {
      if (!k) return [0, 0];
      push(k);
      const left = length(nodes[k].left);
      if (count <= left) { const [a, b] = split(nodes[k].left, count); nodes[k].left = b; pull(k); return [a, k]; }
      const [a, b] = split(nodes[k].right, count - left - 1); nodes[k].right = a; pull(k); return [k, b];
    }
    function merge(a, b) {
      if (!a || !b) return a || b;
      if (nodes[a].priority > nodes[b].priority) { push(a); nodes[a].right = merge(nodes[a].right, b); pull(a); return a; }
      push(b); nodes[b].left = merge(a, nodes[b].left); pull(b); return b;
    }
    const make = x => { nodes.push({value: x, forward: x, backward: x, priority: g.next(), left: 0, right: 0, size: 1, reverse: false, lazy: id0, pending: false}); return nodes.length - 1; };
    // 印（反転待ち・作用待ち）を反映した列。木は書きかえない
    function sequence(k, flipped = false, f = null, out = []) {
      if (!k) return out;
      const n = nodes[k];
      const [l, r] = flipped ? [n.right, n.left] : [n.left, n.right];
      const own = lazy && n.pending ? n.lazy : null, down = f === null ? own : own === null ? f : M.composition(f, own);
      sequence(l, flipped !== n.reverse, down, out);
      out.push(f === null ? n.value : M.mapping(f, n.value));
      sequence(r, flipped !== n.reverse, down, out);
      return out;
    }
    const subOf = n => `${M.show(n.forward)}${n.reverse ? " ↔" : ""}${n.pending ? ` +${n.lazy}` : ""}`;
    const view = (parts, {active = [], fresh = []} = {}) => treePanel(`木（中は値、上は優先度の上位 10 bit（split 中の根は区間）、下は部分木の積${lazy ? "。+f は子へ配っていない作用" : ""}。↔ は子へ配っていない反転）`,
      parts.map(([k, top]) => ({id: k, top})), k => [nodes[k].left, nodes[k].right], {
        label: k => M.show(nodes[k].value), sub: k => subOf(nodes[k]), top: k => `p ${short(nodes[k].priority)}`,
        cls: k => (fresh.includes(k) ? "changed" : ""), active, empty: "空の列です（root_ = 0）。"});
    const seq = parts => parts.flatMap(([k]) => sequence(k));
    const s = session(({parts = [[root]], active, fresh, hot = []}) => {
      const list = seq(parts);
      return {state: {"size()": list.length, "列": list.map(M.show).join(" ") || "空", "all_prod()": M.show(product(root))},
        panels: [view(parts, {active, fresh}), strip("列（印を反映して読んだ順）", list.map(M.show), {hot})]};
    });
    const subtree = k => { const out = [], walk = x => { if (!x) return; out.push(x); walk(nodes[x].left); walk(nodes[x].right); }; walk(k); return out; };
    const three = (a, mid, c, l, r) => [[a, `[0, ${l})`], [mid, `[${l}, ${r})`], [c, `[${r}, n)`]];
    initial.forEach(x => { const k = make(x), [a, b] = split(root, length(root)); root = merge(merge(a, k), b); });
    s.emit("構築", initial.length ? `insert(size(), x) を ${initial.length} 回。節点ごとに乱数の優先度（上の数は上位 10 bit）を持ち、親ほど大きくなるように merge します。` : "空の列です。", {});
    // 区間 [l, r) を取り出して body(mid) を行い、戻す
    function around(l, r, name, body, after) {
      const [a, b] = split(root, l), [mid, c] = split(b, r - l);
      const message = body(mid);
      s.emit(`${name}：split で 3 つに分ける`, `split(root, ${l}) と split(残り, ${r - l}) で、真ん中の木がちょうど [${l}, ${r}) になります。${message}`, {parts: three(a, mid, c, l, r), active: subtree(mid), hot: range(l, r)});
      root = merge(a, merge(mid, c));
      s.emit(`${name}：merge で戻す`, after ? after() : "優先度を比べて merge し直します。下りながら印を子へ配ります（push）。", {active: [], hot: range(l, r)});
    }
    const handlers = {
      insert(p, x) {
        integer(p, 0, length(root), "位置 p "); const v = M.parse(x);
        if (length(root) >= 16) fail("図の列は 16 個までにしてください。");
        const k = make(v), [a, b] = split(root, p);
        s.emit(`insert(${p}, ${M.show(v)})：split`, `split(root, ${p}) で前 ${p} 個と残りに分け、新しい節点（優先度 ${short(nodes[k].priority)}）を間に置きます。`, {parts: [[a, `[0, ${p})`], [k, "新しい節点"], [b, `[${p}, n)`]], fresh: [k]});
        root = merge(merge(a, k), b);
        s.emit(`insert(${p}, ${M.show(v)})：merge`, "merge(merge(a, k), b) でつなぎます。新しい節点は優先度に応じた高さに入ります。", {fresh: [k], hot: [p]});
      },
      erase(p) {
        integer(p, 0, length(root) - 1, "位置 p ");
        const [a, b] = split(root, p), [mid, c] = split(b, 1);
        s.emit(`erase(${p})：split`, `真ん中の 1 節点が位置 ${p} の要素です。これを捨てて残りを merge します（C++ は節点を clear まで残す）。`, {parts: three(a, mid, c, p, p + 1), active: [mid]});
        root = merge(a, c);
        s.emit(`erase(${p})：merge`, "merge(a, c) でつなぎました。", {});
      },
      set(p, x) {
        integer(p, 0, length(root) - 1, "位置 p "); const v = M.parse(x);
        around(p, p + 1, `set(${p}, ${M.show(v)})`, mid => { nodes[mid].value = v; pull(mid); return "真ん中の節点の値を書きかえ、pull で積を直します。"; });
      },
      get(p) {
        integer(p, 0, length(root) - 1, "位置 p ");
        let result;
        around(p, p + 1, `get(${p})`, mid => { result = product(mid); return `prod(${p}, ${p + 1}) と同じです。値は ${M.show(result)}。`; });
        s.answer(M.show(result));
      },
      prod(l, r) {
        bounds(l, r, length(root));
        let result;
        around(l, r, `prod(${l}, ${r})`, mid => { result = product(mid); return `真ん中の根の forward = ${M.show(result)} が答えです。`; }, () => `答えは ${l === r ? "e()" : M.show(result)}。木を元どおりにつなぎます。`);
        s.answer(M.show(result));
      },
      all_prod() { s.emit(`all_prod() = ${M.show(product(root))}`, "根の forward です。split は要りません。", {active: root ? [root] : []}); s.answer(M.show(product(root))); },
      reverse(l, r) {
        bounds(l, r, length(root));
        around(l, r, `reverse(${l}, ${r})`, mid => { flip(mid); return "真ん中の根だけで左右の子と forward・backward を入れ替え、↔ の印を付けます。中の節点は、あとで通るときに push で入れ替えます。"; });
      },
      move(l, r, p) {
        bounds(l, r, length(root)); integer(p, 0, length(root) - (r - l), "移す先 p ");
        const [a, b] = split(root, l), [mid, c] = split(b, r - l);
        s.emit(`move(${l}, ${r}, ${p})：取り出す`, `[${l}, ${r}) を取り出します。`, {parts: three(a, mid, c, l, r), active: subtree(mid)});
        const [x, y] = split(merge(a, c), p);
        s.emit(`move(${l}, ${r}, ${p})：残りを分ける`, `残りの列を merge して、先頭 ${p} 個とそれ以外に split します。`, {parts: [[x, `残りの [0, ${p})`], [mid, "取り出した区間"], [y, `残りの [${p}, …)`]], active: subtree(mid)});
        root = merge(x, merge(mid, y));
        s.emit(`move(${l}, ${r}, ${p})：つなぐ`, "取り出した区間を間に入れて merge しました。", {hot: range(p, p + r - l)});
      },
    };
    if (lazy) handlers.apply = (l, r, f) => {
      bounds(l, r, length(root)); integer(f, -999, 999, "加える値 f ");
      around(l, r, `apply(${l}, ${r}, +${f})`, mid => { applyNode(mid, f); return `真ん中の根の値と積に作用を当て、+${f} の印を付けます。子へは push のときに配ります。`; });
    };
    s.run(input.ops || [], handlers);
    return {steps: s.steps, answers: s.answers};
  }

  // ---- RBST Segment Tree・Persistent Lazy RBST（rbst_segment_tree.hpp・persistent_lazy_rbst.hpp） ---------------
  // 節点は不変。split・concat・作用は経路の節点を作り直し、残りは元の版と共有する。根はサイズ比の乱数で選ぶ（join）。
  // RBST Segment Tree は作用を恒等にした Persistent Lazy RBST そのもの。乱数の状態はオブジェクトごと（コピーで複製）。
  function persistentRBST(id, input) {
    const lazy = id === "persistent_lazy_rbst";
    const M = monoid(input.monoid || (lazy ? "sum_add" : "concat"), lazy ? ["sum_add", "min_add"] : ["concat", "sum", "min"]);
    const A = lazy ? M : IDENTITY_ACTION;
    const pool = [null];
    const length = p => (p ? pool[p].size : 0);
    const product = (p, rev = false) => (p ? (rev ? pool[p].backward : pool[p].forward) : M.e());
    const leaf = x => { pool.push({value: x, forward: x, backward: x, left: 0, right: 0, size: 1, lazy: A.id(), pending: false, reverse: false}); return pool.length - 1; };
    const dup = p => { pool.push({...pool[p]}); return pool.length - 1; };
    function pull(q) {
      const n = pool[q];
      n.size = length(n.left) + 1 + length(n.right);
      n.forward = M.op(M.op(product(n.left), n.value), product(n.right));
      n.backward = M.op(M.op(product(n.right, true), n.value), product(n.left, true));
    }
    function acted(p, f) {
      if (!p) return p;
      const q = dup(p), n = pool[q];
      n.value = A.mapping(f, n.value); n.forward = A.mapping(f, n.forward); n.backward = A.mapping(f, n.backward);
      n.lazy = n.pending ? A.composition(f, n.lazy) : f; n.pending = true; return q;
    }
    function flipped(p) {
      if (!p) return p;
      const q = dup(p), n = pool[q];
      [n.left, n.right] = [n.right, n.left]; [n.forward, n.backward] = [n.backward, n.forward]; n.reverse = !n.reverse; return q;
    }
    function pushed(p) {
      const q = dup(p), n = pool[q];
      if (n.pending) { n.left = acted(n.left, n.lazy); n.right = acted(n.right, n.lazy); n.lazy = A.id(); n.pending = false; }
      if (n.reverse) { n.left = flipped(n.left); n.right = flipped(n.right); n.reverse = false; }
      return q;
    }
    let rng = null, draws = [];
    function bounded(n) {
      const N = BigInt(n), threshold = ((1n << 64n) - N) % N;
      let x = rng.next();
      while (x < threshold) x = rng.next();
      return x % N;
    }
    function join(a, b) {
      if (!a || !b) return a || b;
      const total = length(a) + length(b), r = bounded(total);
      draws.push(`${r} < ${length(a)}`);
      if (r < BigInt(length(a))) { const q = pushed(a); pool[q].right = join(pool[q].right, b); pull(q); return q; }
      const q = pushed(b); pool[q].left = join(a, pool[q].left); pull(q); return q;
    }
    function cut(p, count) {
      if (!p) return [0, 0];
      if (!count) return [0, p];
      if (count === length(p)) return [p, 0];
      const q = pushed(p), n = length(pool[q].left);
      if (count <= n) { const [a, b] = cut(pool[q].left, count); pool[q].left = b; pull(q); return [a, q]; }
      const [a, b] = cut(pool[q].right, count - n - 1); pool[q].right = a; pull(q); return [q, b];
    }
    function query(p, l, r) {
      if (l === r) return M.e();
      if (!l && r === length(p)) return pool[p].forward;
      const q = pushed(p), n = length(pool[q].left);
      let result = M.e();
      if (l < n) result = query(pool[q].left, l, r < n ? r : n);
      if (l <= n && n < r) result = M.op(result, pool[q].value);
      if (n + 1 < r) result = M.op(result, query(pool[q].right, l > n + 1 ? l - n - 1 : 0, r - n - 1));
      return result;
    }
    function sequence(p, flip = false, f = null, out = []) {
      if (!p) return out;
      const n = pool[p], [l, r] = flip ? [n.right, n.left] : [n.left, n.right];
      const own = n.pending ? n.lazy : null, down = f === null ? own : own === null ? f : A.composition(f, own);
      sequence(l, flip !== n.reverse, down, out);
      out.push(f === null ? n.value : A.mapping(f, n.value));
      sequence(r, flip !== n.reverse, down, out);
      return out;
    }
    const initial = values(input.values || [], M, 12);
    const versions = [];
    {
      rng = generator(0x51f15e);
      let r = 0;
      for (const x of initial) r = join(r, leaf(x));
      versions.push({root: r, state: rng.state});
    }
    const version = v => { integer(v, 0, versions.length - 1, "版 "); return versions[v]; };
    const subOf = n => `${M.show(n.forward)}${n.reverse ? " ↔" : ""}${n.pending ? ` +${n.lazy}` : ""}`;
    const view = (parts, fresh = 0) => treePanel(`木（上は節点の #番号。同じ番号は版どうしで共有。下は部分木の積${lazy ? "、+f は作用待ち" : ""}、↔ は反転待ち）`,
      parts.map(([p, top]) => ({id: p, top})), p => [pool[p].left, pool[p].right], {
        label: p => M.show(pool[p].value), sub: p => subOf(pool[p]), top: p => `#${p}`, cls: p => (fresh && p >= fresh ? "changed" : ""), empty: "空の列です。"});
    const versionTable = hot => table("版の一覧", ["版", "列", "all_prod()", "根"], versions.map((v, i) => [i, sequence(v.root).map(M.show).join(" ") || "空", M.show(product(v.root)), v.root ? `#${v.root}` : "空"]), {hot});
    const s = session(({parts, fresh = 0, hot = [], cells = []}) => {
      const shown = parts || [[last(versions).root, `版 ${versions.length - 1}`]];
      return {state: {"版の数": versions.length, "pool の節点数": pool.length - 1},
        panels: [view(shown, fresh), strip(`${shown[0][1]} の列`, sequence(shown[0][0]).map(M.show), {hot: cells}), versionTable(hot)]};
    });
    s.emit("版 0 を作る", `${initial.length} 個の値を 1 つずつ join します。join は「左の個数 / 合計」の確率で左の根を上にします（乱数は種 0x51f15e から）。`, {hot: [0]});
    // 版 v をコピーして body(copy) で書きかえ、新しい版にする
    function derive(v, name, body, detail) {
      const from = version(v);
      if (versions.length >= 30) fail("版は 30 個までにしてください。");
      const fresh = pool.length;
      rng = generator(0); rng.state = from.state; draws = [];
      const root = body(from.root);
      versions.push({root, state: rng.state});
      const k = versions.length - 1;
      s.emit(`${name}：版 ${v} → 版 ${k}`, `${detail}オレンジは作り直した節点、白は版 ${v} と共有する節点です。`, {parts: [[root, `版 ${k}`]], fresh, hot: [v, k]});
      s.answer(`版 ${k}`);
      return k;
    }
    const handlers = {
      insert(v, p, x) {
        const value = M.parse(x); integer(p, 0, length(version(v).root), "位置 p ");
        if (length(version(v).root) >= 16) fail("図の列は 16 個までにしてください。");
        derive(v, `insert(${p}, ${M.show(value)})`, r => { const [a, b] = cut(r, p); return join(join(a, leaf(value)), b); }, `cut で前 ${p} 個と残りに分け、新しい節点を挟んで join します。`);
      },
      erase(v, p) {
        integer(p, 0, length(version(v).root) - 1, "位置 p ");
        derive(v, `erase(${p})`, r => { const [a, b] = cut(r, p), [, c] = cut(b, 1); return join(a, c); }, "cut を 2 回して真ん中の 1 節点を外し、残りを join します。");
      },
      set(v, p, x) {
        const value = M.parse(x); integer(p, 0, length(version(v).root) - 1, "位置 p ");
        derive(v, `set(${p}, ${M.show(value)})`, r => { const [a, b] = cut(r, p), [, c] = cut(b, 1); return join(join(a, leaf(value)), c); }, "位置 p の節点を新しい節点に取りかえて join します。");
      },
      reverse(v, l, r) {
        bounds(l, r, length(version(v).root));
        derive(v, `reverse(${l}, ${r})`, t => { const [a, b] = cut(t, l), [mid, c] = cut(b, r - l); return join(join(a, flipped(mid)), c); }, "真ん中の根のコピーに ↔ の印を付けて join します。");
      },
      move(v, l, r, p) {
        bounds(l, r, length(version(v).root)); integer(p, 0, length(version(v).root) - (r - l), "移す先 p ");
        derive(v, `move(${l}, ${r}, ${p})`, t => { const [a, b] = cut(t, l), [mid, c] = cut(b, r - l), [x, y] = cut(join(a, c), p); return join(join(x, mid), y); }, "区間を取り出し、残りの p 番目の前へ入れます。");
      },
      prod(v, l, r) {
        const from = version(v); bounds(l, r, length(from.root));
        const result = query(from.root, l, r);
        s.emit(`版 ${v} の prod(${l}, ${r}) = ${M.show(result)}`, "区間を丸ごと覆う部分木は forward をそのまま使い、はみ出す節点だけ印を配ったコピー（pushed）を見て降ります。版は変わりません。", {parts: [[from.root, `版 ${v}`]], hot: [v], cells: range(l, r)});
        s.answer(M.show(result));
      },
      get(v, p) { const from = version(v); integer(p, 0, length(from.root) - 1, "位置 p "); const result = query(from.root, p, p + 1); s.emit(`版 ${v} の get(${p}) = ${M.show(result)}`, "prod(p, p + 1) です。", {parts: [[from.root, `版 ${v}`]], hot: [v], cells: [p]}); s.answer(M.show(result)); },
      all_prod(v) { const from = version(v); s.emit(`版 ${v} の all_prod() = ${M.show(product(from.root))}`, "根の forward です。", {parts: [[from.root, `版 ${v}`]], hot: [v]}); s.answer(M.show(product(from.root))); },
      split(v, p) {
        const from = version(v); integer(p, 0, length(from.root), "位置 p ");
        if (versions.length >= 29) fail("版は 30 個までにしてください。");
        const fresh = pool.length, [a, b] = cut(from.root, p);
        versions.push({root: a, state: from.state}, {root: b, state: from.state});
        const k = versions.length - 2;
        s.emit(`split(${p})：版 ${v} → 版 ${k}・版 ${k + 1}`, `cut で前 ${p} 個（版 ${k}）と残り（版 ${k + 1}）に分けます。どちらも元のオブジェクトのコピーなので、乱数の状態も同じものを受け継ぎます。`, {parts: [[a, `版 ${k}`], [b, `版 ${k + 1}`]], fresh, hot: [v, k, k + 1]});
        s.answer(`版 ${k}・版 ${k + 1}`);
      },
      concat(a, b) {
        const right = version(b).root;
        derive(a, `concat(版 ${b})`, r => join(r, right), `版 ${a} の後ろに版 ${b} を join します（乱数は版 ${a} のものを進める）。`);
      },
    };
    if (lazy) handlers.apply = (v, l, r, f) => {
      bounds(l, r, length(version(v).root)); integer(f, -999, 999, "加える値 f ");
      derive(v, `apply(${l}, ${r}, +${f})`, t => { const [a, b] = cut(t, l), [mid, c] = cut(b, r - l); return join(join(a, acted(mid, f)), c); }, `真ん中の根のコピーに +${f} を当てて印を付け、join します。`);
    };
    s.run(input.ops || [], handlers);
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Finger Tree（finger_tree.hpp。計測つきの永続 2-3 Finger Tree） --------------------------------------
  // 木は single か deep（prefix・middle・suffix）。prefix・suffix は 1〜4 個の item、middle は 1 段深い木で、item は 2〜3 個の子をまとめた node。
  function fingerTree(input) {
    const M = monoid(input.monoid || "concat", ["concat", "sum"]);
    const lengthD = d => d.reduce((n, p) => n + p.count, 0), productD = d => d.reduce((v, p) => M.op(v, p.measure), M.e());
    const lengthT = p => (p ? p.count : 0), productT = p => (p ? p.measure : M.e());
    const leaf = x => ({measure: x, count: 1, children: []});
    const node = children => { if (children.length < 2 || children.length > 3) fail("node は 2〜3 個の子です。"); return {measure: productD(children), count: lengthD(children), children}; };
    const single = p => ({measure: p.measure, count: p.count, single: p, prefix: [], suffix: [], middle: null});
    const deep = (prefix, middle, suffix) => {
      if (!prefix.length || prefix.length > 4 || !suffix.length || suffix.length > 4) fail("digit は 1〜4 個です。");
      return {measure: M.op(M.op(productD(prefix), productT(middle)), productD(suffix)), count: lengthD(prefix) + lengthT(middle) + lengthD(suffix), single: null, prefix, suffix, middle};
    };
    let moves = [];
    function prepend(x, p) {
      if (!p) return single(x);
      if (p.single) return deep([x], null, [p.single]);
      const d = p.prefix.slice();
      if (d.length < 4) { d.unshift(x); return deep(d, p.middle, p.suffix); }
      moves.push("prefix が 4 個なので、後ろの 3 個を node にまとめて 1 段深い木へ送る");
      return deep([x, d[0]], prepend(node([d[1], d[2], d[3]]), p.middle), p.suffix);
    }
    function append(p, x) {
      if (!p) return single(x);
      if (p.single) return deep([p.single], null, [x]);
      const d = p.suffix.slice();
      if (d.length < 4) { d.push(x); return deep(p.prefix, p.middle, d); }
      moves.push("suffix が 4 個なので、前の 3 個を node にまとめて 1 段深い木へ送る");
      return deep(p.prefix, append(p.middle, node([d[0], d[1], d[2]])), [d[3], x]);
    }
    const fromDigit = d => d.reduce((p, x) => append(p, x), null);
    function deepLeft(prefix, middle, suffix) {
      if (prefix.length) return deep(prefix, middle, suffix);
      if (!middle) return fromDigit(suffix);
      moves.push("prefix が空になったので、1 段深い木の先頭の node をほどいて prefix にする");
      const [x, rest] = removeFront(middle); return deep(x.children, rest, suffix);
    }
    function deepRight(prefix, middle, suffix) {
      if (suffix.length) return deep(prefix, middle, suffix);
      if (!middle) return fromDigit(prefix);
      moves.push("suffix が空になったので、1 段深い木の末尾の node をほどいて suffix にする");
      const [rest, x] = removeBack(middle); return deep(prefix, rest, x.children);
    }
    function removeFront(p) { if (p.single) return [p.single, null]; const d = p.prefix.slice(), x = d.shift(); return [x, deepLeft(d, p.middle, p.suffix)]; }
    function removeBack(p) { if (p.single) return [null, p.single]; const d = p.suffix.slice(), x = d.pop(); return [deepRight(p.prefix, p.middle, d), x]; }
    function join(a, between, b) {
      if (!a) { let result = b; for (let i = between.length - 1; i >= 0; i--) result = prepend(between[i], result); return result; }
      if (!b) { let result = a; for (const x of between) result = append(result, x); return result; }
      if (a.single) return prepend(a.single, join(null, between, b));
      if (b.single) return append(join(a, between, null), b.single);
      const combined = [...a.suffix, ...between, ...b.prefix], packed = [];
      for (let i = 0; i < combined.length;) { const n = combined.length - i, group = n === 2 || n === 4 ? 2 : 3; packed.push(node(combined.slice(i, i + group))); i += group; }
      moves.push(`左の suffix・間・右の prefix の ${combined.length} 個を ${packed.map(x => x.children.length).join("・")} 個ずつの node にまとめて、1 段深い木どうしをつなぐ`);
      return deep(a.prefix, join(a.middle, packed, b.middle), b.suffix);
    }
    function splitDigit(d, p) {
      for (let i = 0; i < d.length; i++) { if (p < d[i].count) return {left: d.slice(0, i), pivot: d[i], right: d.slice(i + 1)}; p -= d[i].count; }
      fail("位置が範囲外です。");
    }
    function cut(t, p) {
      if (t.single) return {left: null, pivot: t.single, right: null};
      const first = lengthD(t.prefix), middle = lengthT(t.middle);
      if (p < first) { const d = splitDigit(t.prefix, p); return {left: fromDigit(d.left), pivot: d.pivot, right: deepLeft(d.right, t.middle, t.suffix)}; }
      if (p < first + middle) {
        const m = cut(t.middle, p - first), d = splitDigit(m.pivot.children, p - first - lengthT(m.left));
        return {left: deepRight(t.prefix, m.left, d.left), pivot: d.pivot, right: deepLeft(d.right, m.right, t.suffix)};
      }
      const d = splitDigit(t.suffix, p - first - middle);
      return {left: deepRight(t.prefix, t.middle, d.left), pivot: d.pivot, right: fromDigit(d.right)};
    }
    const split = (t, p) => { if (p === lengthT(t)) return [t, null]; const c = cut(t, p); return [c.left, prepend(c.pivot, c.right)]; };
    const collect = (p, out = []) => { if (!p) return out; const item = x => (x.children.length ? x.children.forEach(item) : out.push(x.measure)); if (p.single) item(p.single); else { p.prefix.forEach(item); collect(p.middle, out); p.suffix.forEach(item); } return out; };
    const itemText = x => (x.children.length ? `(${x.children.map(itemText).join(" ")})` : M.show(x.measure));
    function shape(t) {
      const rows = [];
      for (let d = 0, p = t; ; d++, p = p.middle) {
        if (!p) { rows.push([d, "空", "", "", ""]); break; }
        if (p.single) { rows.push([d, "single", itemText(p.single), "", M.show(p.measure)]); break; }
        rows.push([d, "deep", p.prefix.map(itemText).join(" "), p.suffix.map(itemText).join(" "), M.show(p.measure)]);
      }
      return rows;
    }
    const lines = input.lines || [];
    if (!Array.isArray(lines) || lines.length < 1 || lines.length > 3) fail("最初の版は 1〜3 行で書いてください。");
    const versions = lines.map(line => {
      const list = values(words(line), M, 12);
      return list.reduce((p, x) => append(p, leaf(x)), null);
    });
    const version = v => { integer(v, 0, versions.length - 1, "版 "); return versions[v]; };
    const versionTable = hot => table("版の一覧", ["版", "列", "all_prod()", "size()"], versions.map((t, i) => [i, collect(t).map(M.show).join(" ") || "空", M.show(productT(t)), lengthT(t)]), {hot});
    const s = session(({shown = versions.length - 1, hot = [], cells = []}) => ({
      state: {"版の数": versions.length},
      panels: [table(`版 ${shown} の形（深さ d の item は 3^d 個ほどの要素をまとめた node。括弧が node）`, ["深さ", "形", "prefix", "suffix", "積 measure"], shape(versions[shown])),
        strip(`版 ${shown} の列`, collect(versions[shown]).map(M.show), {hot: cells}), versionTable(hot)],
    }));
    s.emit("最初の版", `${versions.length} 個の版を push_back で作りました。両端の digit が 4 個を超えると、3 個を node にまとめて 1 段深い木へ送ります。`, {hot: range(0, versions.length)});
    const story = () => (moves.length ? `${[...new Set(moves)].join("。")}。` : "両端の digit の中で済みました。");
    function derive(v, name, body, detail) {
      const t = version(v);
      if (versions.length >= 30) fail("版は 30 個までにしてください。");
      moves = [];
      const out = body(t);
      versions.push(out.tree);
      const k = versions.length - 1;
      s.emit(`${name}：版 ${v} → 版 ${k}`, `${detail}${story()}元の版は変わりません。`, {shown: k, hot: [v, k]});
      s.answer(out.answer === undefined ? `版 ${k}` : `${M.show(out.answer)}（版 ${k}）`);
    }
    const nonEmpty = v => { if (!lengthT(version(v))) fail(`版 ${v} は空です。`); };
    s.run(input.ops || [], {
      push_front(v, x) { const value = M.parse(x); if (lengthT(version(v)) >= 24) fail("図の列は 24 個までにしてください。"); derive(v, `push_front(${M.show(value)})`, t => ({tree: prepend(leaf(value), t)}), "先頭の digit に足します。"); },
      push_back(v, x) { const value = M.parse(x); if (lengthT(version(v)) >= 24) fail("図の列は 24 個までにしてください。"); derive(v, `push_back(${M.show(value)})`, t => ({tree: append(t, leaf(value))}), "末尾の digit に足します。"); },
      pop_front(v) { nonEmpty(v); derive(v, "pop_front()", t => { const [x, rest] = removeFront(t); return {tree: rest, answer: x.measure}; }, "先頭の digit から 1 個外します。"); },
      pop_back(v) { nonEmpty(v); derive(v, "pop_back()", t => { const [rest, x] = removeBack(t); return {tree: rest, answer: x.measure}; }, "末尾の digit から 1 個外します。"); },
      front(v) { nonEmpty(v); const t = versions[v], x = t.single ? t.single.measure : t.prefix[0].measure; s.emit(`版 ${v} の front() = ${M.show(x)}`, "prefix の先頭の item（葉）です。O(1)。", {shown: v, hot: [v], cells: [0]}); s.answer(M.show(x)); },
      back(v) { nonEmpty(v); const t = versions[v], x = t.single ? t.single.measure : last(t.suffix).measure; s.emit(`版 ${v} の back() = ${M.show(x)}`, "suffix の末尾の item（葉）です。O(1)。", {shown: v, hot: [v], cells: [lengthT(t) - 1]}); s.answer(M.show(x)); },
      get(v, p) { const t = version(v); integer(p, 0, lengthT(t) - 1, "位置 p "); const x = collect(t)[p]; s.emit(`版 ${v} の get(${p}) = ${M.show(x)}`, "digit と middle の要素数 count を見て、p を含む item へ降ります。O(log n)。", {shown: v, hot: [v], cells: [p]}); s.answer(M.show(x)); },
      prod(v, l, r) {
        const t = version(v); bounds(l, r, lengthT(t));
        const x = l === r ? M.e() : productT(split(split(t, l)[1], r - l)[0]);
        s.emit(`版 ${v} の prod(${l}, ${r}) = ${M.show(x)}`, "split(l) の右側をさらに split(r − l) した左側の all_prod() です。split も永続なので版は変わりません。", {shown: v, hot: [v], cells: range(l, r)});
        s.answer(M.show(x));
      },
      all_prod(v) { const t = version(v); s.emit(`版 ${v} の all_prod() = ${M.show(productT(t))}`, "木の根に積 measure を持っているので O(1) です。", {shown: v, hot: [v]}); s.answer(M.show(productT(t))); },
      split(v, p) {
        const t = version(v); integer(p, 0, lengthT(t), "位置 p ");
        if (versions.length >= 29) fail("版は 30 個までにしてください。");
        moves = [];
        const [a, b] = split(t, p);
        versions.push(a, b);
        const k = versions.length - 2;
        s.emit(`split(${p})：版 ${v} → 版 ${k}・版 ${k + 1}`, `count を見て p 番目の要素を含む item まで降り、その左右で木を組み直します（左が版 ${k}、p 番目から右が版 ${k + 1}）。${story()}`, {shown: k + 1, hot: [v, k, k + 1]});
        s.answer(`版 ${k}・版 ${k + 1}`);
      },
      concat(a, b) { const right = version(b); derive(a, `concat(版 ${b})`, t => ({tree: join(t, [], right)}), `版 ${a} の後ろに版 ${b} をつなぎます。`); },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Dynamic Bit Vector（dynamic_bit_vector.hpp。挿入・削除できる rank・select） ---------------------------
  // ビットを位置の順に並べた Treap。節点は部分木の大きさ size と 1 の個数 ones を持つ。消した節点は free_ に戻して使い回す。
  function dynamicBitVector(input) {
    const initial = input.bits || [];
    if (!Array.isArray(initial) || initial.length > 24 || initial.some(b => b !== 0 && b !== 1)) fail("最初のビット列は 0 か 1 を 24 個までにしてください。");
    const nodes = [{left: 0, right: 0, size: 0, ones: 0, priority: 0n, bit: 0}], free = [];
    const g = generator(0x6a09e667f3bcc909n);
    let root = 0;
    const length = p => nodes[p].size, ones = p => nodes[p].ones;
    const pull = p => { const n = nodes[p]; n.size = 1 + length(n.left) + length(n.right); n.ones = n.bit + ones(n.left) + ones(n.right); };
    function make(bit) {
      let p;
      if (!free.length) { p = nodes.length; nodes.push({}); } else p = free.pop();
      nodes[p] = {left: 0, right: 0, size: 1, ones: bit, priority: g.next(), bit};
      return p;
    }
    function join(a, b) {
      if (!a || !b) return a || b;
      if (nodes[a].priority > nodes[b].priority) { nodes[a].right = join(nodes[a].right, b); pull(a); return a; }
      nodes[b].left = join(a, nodes[b].left); pull(b); return b;
    }
    function split(p, count) {
      if (!p) return [0, 0];
      const n = length(nodes[p].left);
      if (count <= n) { const [a, b] = split(nodes[p].left, count); nodes[p].left = b; pull(p); return [a, p]; }
      const [a, b] = split(nodes[p].right, count - n - 1); nodes[p].right = a; pull(p); return [p, b];
    }
    const insert = (p, bit) => { const k = make(bit), [a, b] = split(root, p); root = join(join(a, k), b); return k; };
    const erase = p => { const [a, b] = split(root, p), [mid, c] = split(b, 1), bit = nodes[mid].bit; free.push(mid); root = join(a, c); return bit; };
    const bits = () => { const out = [], walk = p => { if (!p) return; walk(nodes[p].left); out.push(nodes[p].bit); walk(nodes[p].right); }; walk(root); return out; };
    const view = ({active = [], fresh = []} = {}) => treePanel("Treap（中はビット、下は部分木の 1 の個数 / 大きさ、上は優先度の上位 10 bit）", [{id: root}], p => [nodes[p].left, nodes[p].right], {
      label: p => String(nodes[p].bit), sub: p => `${nodes[p].ones}/${nodes[p].size}`, top: p => `p ${short(nodes[p].priority)}`, cls: p => (fresh.includes(p) ? "changed" : ""), active, empty: "空です（root_ = 0）。"});
    const s = session(({active, fresh, hot = []}) => ({state: {"size()": length(root), "ビット列": bits().join("") || "空", "1 の個数": ones(root), "free_": free.join(" ") || "空"},
      panels: [strip("ビット列（位置の順）", bits(), {hot}), view({active, fresh})]}));
    initial.forEach(b => insert(length(root), b));
    s.emit("構築", initial.length ? `insert(size(), b) を ${initial.length} 回。乱数（種 0x6a09e667f3bcc909）の優先度で Treap にします。` : "空のビット列です。", {});
    s.run(input.ops || [], {
      insert(p, b) {
        integer(p, 0, length(root), "位置 p "); integer(b, 0, 1, "ビット ");
        if (length(root) >= 32) fail("図のビット列は 32 個までにしてください。");
        const reused = free.length > 0, k = insert(p, b);
        s.emit(`insert(${p}, ${b})`, `${reused ? `free_ にあった節点 #${k} を使い回し、` : ""}新しい優先度で節点を作り、split(root, ${p}) の間に join します。祖先の ones と size が 1 ずつ変わります。`, {fresh: [k], hot: [p]});
      },
      erase(p) {
        integer(p, 0, length(root) - 1, "位置 p ");
        const bit = erase(p);
        s.emit(`erase(${p}) = ${bit}`, "split を 2 回して真ん中の 1 節点を外し、残りを join します。外した節点は free_ に入れ、次の insert で使い回します。", {});
        s.answer(bit);
      },
      set(p, b) {
        integer(p, 0, length(root) - 1, "位置 p "); integer(b, 0, 1, "ビット ");
        erase(p); const k = insert(p, b);
        s.emit(`set(${p}, ${b})`, "erase(p) のあと insert(p, b) です。節点は free_ から使い回しますが、優先度は新しく作るので木の形は変わることがあります。", {fresh: [k], hot: [p]});
      },
      access(p) {
        integer(p, 0, length(root) - 1, "位置 p ");
        let k = root, q = p;
        const path = [];
        for (;;) { path.push(k); const n = length(nodes[k].left); if (q < n) k = nodes[k].left; else if (q === n) break; else { q -= n + 1; k = nodes[k].right; } }
        s.emit(`access(${p}) = ${nodes[k].bit}`, "左の部分木の size と比べて降ります。", {active: path, hot: [p]});
        s.answer(nodes[k].bit);
      },
      rank(b, end) {
        integer(b, 0, 1, "数えるビット "); integer(end, 0, length(root), "終わり end ");
        let p = root, remaining = end, result = 0;
        const path = [];
        while (p && remaining) {
          path.push(p);
          const left = length(nodes[p].left);
          if (remaining <= left) p = nodes[p].left;
          else { result += ones(nodes[p].left) + nodes[p].bit; remaining -= left + 1; p = nodes[p].right; }
        }
        const answer = b ? result : end - result;
        s.emit(`rank(${b}, ${end}) = ${answer}`, `[0, ${end}) の 1 を数えます。右へ進むたびに左の ones と自分のビットを足します${b ? "" : "。0 の個数は end − （1 の個数）"}。`, {active: path, hot: range(0, end)});
        s.answer(answer);
      },
      select(b, k) {
        integer(b, 0, 1, "探すビット "); integer(k, -99, 99, "何番目 k ");
        const total = b ? ones(root) : length(root) - ones(root);
        if (k < 0 || k >= total) { s.emit(`select(${b}, ${k}) = −1`, `${b} は ${total} 個しかないので −1 です。`, {}); s.answer(-1); return; }
        let p = root, offset = 0, occurrence = k, answer = -1;
        const path = [];
        while (p) {
          path.push(p);
          const n = nodes[p], left = b ? ones(n.left) : length(n.left) - ones(n.left);
          if (occurrence < left) { p = n.left; continue; }
          occurrence -= left; offset += length(n.left);
          if (n.bit === b) { if (!occurrence) { answer = offset; break; } --occurrence; }
          ++offset; p = n.right;
        }
        s.emit(`select(${b}, ${k}) = ${answer}`, `左の部分木にある ${b} の個数と k を比べて降ります（0 始まり）。`, {active: path, hot: [answer]});
        s.answer(answer);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- 永続 Stack（persistent_stack.hpp） ---------------------------------------------------------------
  // 節点は「値と、1 つ下の節点」。root はこの節点の番号（0 は空）。push は節点を 1 つ足し、pop は 1 つ下の番号を返すだけ。
  function persistentStack(input) {
    const nodes = [{value: null, previous: 0, size: 0}], handles = [0];
    const handle = v => { integer(v, 0, handles.length - 1, "版 "); return handles[v]; };
    const contents = r => { const out = []; for (let k = r; k; k = nodes[k].previous) out.push(nodes[k].value); return out; };
    const pathOf = r => { const out = []; for (let k = r; k; k = nodes[k].previous) out.push(k); return [...out, 0]; };
    const view = (active = [], fresh = -1) => treePanel("節点のプール（親は 1 つ下の節点 previous。#0 が空）", [{id: 0, zero: true}],
      k => nodes.map((n, i) => (i && n.previous === k ? i : 0)).filter(Boolean), {
        label: k => (k ? show(nodes[k].value) : "空"), top: k => `#${k}`, sub: k => `size ${nodes[k].size}`, cls: k => (k === fresh ? "changed" : ""), active, binary: false});
    const versionTable = hot => table("版（root の番号）", ["版", "root", "size()", "中身（上から）"], handles.map((r, i) => [i, r, nodes[r].size, contents(r).map(show).join(" ") || "空"]), {hot});
    const s = session(({active, fresh, hot = []}) => ({state: {"版の数": handles.length, "nodes_.size()": nodes.length}, panels: [view(active, fresh), versionTable(hot)]}));
    for (const x of input.values || []) {
      const v = parseNumber(x); nodes.push({value: v, previous: last(handles), size: nodes[last(handles)].size + 1}); handles.push(nodes.length - 1);
    }
    if (handles.length > 13) fail("最初に積む値は 12 個までにしてください。");
    s.emit("最初の版", handles.length > 1 ? `版 0 は空（root = 0）。最初の値を 1 つずつ push して版 1〜${handles.length - 1} を作りました。` : "版 0 は空（root = 0）です。", {active: pathOf(last(handles)), hot: [handles.length - 1]});
    s.run(input.ops || [], {
      push(v, x) {
        const r = handle(v), value = parseNumber(x);
        if (nodes.length >= 30) fail("図の節点は 30 個までにしてください。");
        nodes.push({value, previous: r, size: nodes[r].size + 1}); handles.push(nodes.length - 1);
        const k = handles.length - 1;
        s.emit(`push(版 ${v}, ${value}) → 版 ${k}`, `節点 #${nodes.length - 1}（値 ${value}、previous = #${r}）を足し、その番号を新しい root にします。版 ${v} の節点は書きかえないので、版 ${v} もそのまま使えます。`, {active: pathOf(last(handles)), fresh: nodes.length - 1, hot: [v, k]});
        s.answer(`版 ${k}（root = ${last(handles)}）`);
      },
      pop(v) {
        const r = handle(v);
        if (!r) fail(`版 ${v} は空です（C++ は assert）。`);
        handles.push(nodes[r].previous);
        const k = handles.length - 1;
        s.emit(`pop(版 ${v}) → 版 ${k}`, `#${r} の previous = #${nodes[r].previous} を返すだけです。節点は消えず、ほかの版から使えます。`, {active: pathOf(last(handles)), hot: [v, k]});
        s.answer(`版 ${k}（root = ${last(handles)}）`);
      },
      top(v) { const r = handle(v); if (!r) fail(`版 ${v} は空です（C++ は assert）。`); s.emit(`版 ${v} の top() = ${nodes[r].value}`, `root = #${r} の値です。`, {active: [r], hot: [v]}); s.answer(nodes[r].value); },
      size(v) { const r = handle(v); s.emit(`版 ${v} の size() = ${nodes[r].size}`, "節点に積んだ高さを持っています。", {active: pathOf(r), hot: [v]}); s.answer(nodes[r].size); },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- 永続 Queue（persistent_queue.hpp） ---------------------------------------------------------------
  // 後ろに足した節点を「1 つ前に足した節点」へつなぎ、ダブリング表 up[b]（2^b 個前）を持つ。版は {tail, size}。
  // 先頭は tail から size − 1 個前の節点で、ダブリングで O(log) で求める。
  function persistentQueue(input) {
    const nodes = [{value: null, up: []}], versions = [{tail: 0, size: 0}];
    const version = v => { integer(v, 0, versions.length - 1, "版 "); return versions[v]; };
    function ancestor(v, count, jumps) { for (let b = 0; count; ++b, count >>= 1) if (count & 1) { v = nodes[v].up[b]; if (jumps) jumps.push([b, v]); } return v; }
    const contents = ({tail, size}) => { const out = []; for (let k = tail, i = 0; i < size; i++, k = nodes[k].up[0]) out.push(nodes[k].value); return out.reverse(); };
    function push(root, x) {
      const v = versions[root], tail = v.size ? v.tail : 0, node = {value: x, up: [tail]};
      for (let b = 1; node.up[b - 1] && nodes[node.up[b - 1]].up.length >= b; ++b) node.up.push(nodes[node.up[b - 1]].up[b - 1]);
      nodes.push(node); versions.push({tail: nodes.length - 1, size: v.size + 1});
      return {tail, k: nodes.length - 1};
    }
    const view = (active = [], fresh = -1) => treePanel("節点のプール（親は 1 つ前に足した節点 up[0]。下はダブリング表 up）", [{id: 0, zero: true}],
      k => nodes.map((n, i) => (i && n.up[0] === k ? i : 0)).filter(Boolean), {
        label: k => (k ? show(nodes[k].value) : "番兵"), top: k => `#${k}`, sub: k => (k ? `up ${nodes[k].up.join(",")}` : ""), cls: k => (k === fresh ? "changed" : ""), active, binary: false});
    const versionTable = hot => table("版の一覧（tail と size だけを持つ）", ["版", "tail", "size()", "列（先頭から）"], versions.map((v, i) => [i, `#${v.tail}`, v.size, contents(v).map(show).join(" ") || "空"]), {hot});
    const s = session(({active, fresh, hot = []}) => ({state: {"版の数": versions.length, "nodes_.size()": nodes.length}, panels: [view(active, fresh), versionTable(hot)]}));
    for (const x of input.values || []) push(versions.length - 1, parseNumber(x));
    if (versions.length > 13) fail("最初に入れる値は 12 個までにしてください。");
    s.emit("最初の版", versions.length > 1 ? `版 0 は空。最初の値を 1 つずつ push して版 1〜${versions.length - 1} を作りました。` : "版 0 は空です。", {hot: [versions.length - 1]});
    s.run(input.ops || [], {
      push(v, x) {
        version(v); const value = parseNumber(x);
        if (nodes.length >= 30) fail("図の節点は 30 個までにしてください。");
        const {tail, k} = push(v, value), n = versions.length - 1;
        s.emit(`push(版 ${v}, ${value}) → 版 ${n}`, `節点 #${k} を tail = #${tail} の後ろにつなぎます${versions[v].size ? "" : "（空の版からは、取り出し済みの列を祖先に残さないよう番兵につなぐ）"}。up[b] = up[b−1] の up[b−1] でダブリング表を作ります：${nodes[k].up.join(", ")}。`,
          {active: [k], fresh: k, hot: [v, n]});
        s.answer(`版 ${n}`);
      },
      pop(v) {
        const from = version(v);
        if (!from.size) fail(`版 ${v} は空です（C++ は assert）。`);
        versions.push({tail: from.tail, size: from.size - 1});
        const n = versions.length - 1;
        s.emit(`pop(版 ${v}) → 版 ${n}`, "tail はそのままで size を 1 減らすだけです。先頭は「tail から size − 1 個前」なので、1 つ後ろへずれます。", {hot: [v, n]});
        s.answer(`版 ${n}`);
      },
      front(v) {
        const from = version(v);
        if (!from.size) fail(`版 ${v} は空です（C++ は assert）。`);
        const jumps = [], k = ancestor(from.tail, from.size - 1, jumps);
        s.emit(`版 ${v} の front() = ${nodes[k].value}`, `tail = #${from.tail} から ${from.size - 1} 個前へ、2 進数のビットごとに up[b] で跳びます：${jumps.map(([b, to]) => `up[${b}] → #${to}`).join("、") || "跳ばない"}。`, {active: [from.tail, ...jumps.map(j => j[1])], hot: [v]});
        s.answer(nodes[k].value);
      },
      back(v) { const from = version(v); if (!from.size) fail(`版 ${v} は空です（C++ は assert）。`); s.emit(`版 ${v} の back() = ${nodes[from.tail].value}`, "tail の節点の値です。", {active: [from.tail], hot: [v]}); s.answer(nodes[from.tail].value); },
      size(v) { const from = version(v); s.emit(`版 ${v} の size() = ${from.size}`, "版が size を持っています。", {hot: [v]}); s.answer(from.size); },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- 永続セグメント木（persistent_segment_tree.hpp） -----------------------------------------------------
  // set は根から葉までの節点をコピーして新しい根を返す。0 番の節点は「全部 e()」で、どの版のどの区間とも共有する。
  function persistentSegmentTree(input) {
    const n = integer(input.n, 1, 16, "長さ n ");
    const M = {sum: MONOIDS.sum, min: MONOIDS.min, max: {e: () => -Infinity, op: Math.max, show: x => (x === -Infinity ? "−∞" : String(x))}}[input.monoid || "sum"] || fail("演算は sum・min・max のどれかにしてください。");
    const nodes = [{value: M.e(), left: 0, right: 0, range: null}], roots = [0];
    function update(root, l, r, p, x) {
      const k = nodes.length;
      nodes.push({...nodes[root], range: [l, r]});
      if (r - l === 1) { nodes[k].value = x; return k; }
      const m = l + ((r - l) >> 1);
      if (p < m) { const child = update(nodes[k].left, l, m, p, x); nodes[k].left = child; }
      else { const child = update(nodes[k].right, m, r, p, x); nodes[k].right = child; }
      nodes[k].value = M.op(nodes[nodes[k].left].value, nodes[nodes[k].right].value);
      return k;
    }
    function query(k, l, r, ql, qr, seen) {
      if (!k || qr <= l || r <= ql) return M.e();
      if (ql <= l && r <= qr) { seen.push(k); return nodes[k].value; }
      const m = l + ((r - l) >> 1);
      return M.op(query(nodes[k].left, l, m, ql, qr, seen), query(nodes[k].right, m, r, ql, qr, seen));
    }
    const root = v => { integer(v, 0, roots.length - 1, "版 "); return roots[v]; };
    const valuesOf = r => range(0, n).map(p => query(r, 0, n, p, p + 1, []));
    const view = (v, {active = [], fresh = 0} = {}) => treePanel(`版 ${v} の木（上は区間、下は節点の番号。0 番の「全部 e()」の子は省略）`, [{id: roots[v]}], k => [nodes[k].left, nodes[k].right], {
      label: k => M.show(nodes[k].value), top: k => `[${nodes[k].range[0]},${nodes[k].range[1]})`, sub: k => `#${k}`, cls: k => (fresh && k >= fresh ? "changed" : ""), active, empty: "根は 0 番（全部 e()）です。"});
    const versionTable = hot => table("版（根の番号）", ["版", "root", "値の列"], roots.map((r, i) => [i, r, valuesOf(r).map(M.show).join(" ")]), {hot});
    const s = session(({v = roots.length - 1, active, fresh, hot = [], cells = []}) => ({state: {"版の数": roots.length, "node_count()": nodes.length},
      panels: [view(v, {active, fresh}), strip(`版 ${v} の値`, valuesOf(roots[v]).map(M.show), {hot: cells}), versionTable(hot)]}));
    s.emit("版 0", `empty_root() = 0 です。0 番の節点は全部 e()（${M.show(M.e())}）の部分木で、子も 0 番を指します。`, {hot: [0]});
    s.run(input.ops || [], {
      set(v, p, x) {
        const r = root(v); integer(p, 0, n - 1, "位置 p "); integer(x, -999, 999, "値 x ");
        if (roots.length >= 30) fail("版は 30 個までにしてください。");
        const fresh = nodes.length;
        roots.push(update(r, 0, n, p, x));
        const k = roots.length - 1;
        s.emit(`set(版 ${v}, ${p}, ${x}) → 版 ${k}`, `根から葉 [${p},${p + 1}) までの ${nodes.length - fresh} 節点をコピーして作り直し（オレンジ）、新しい根 #${last(roots)} を返します。残りの部分木は版 ${v} と共有します。`, {v: k, fresh, hot: [v, k], cells: [p]});
        s.answer(`版 ${k}（root = ${last(roots)}）`);
      },
      get(v, p) { const r = root(v); integer(p, 0, n - 1, "位置 p "); const seen = [], x = query(r, 0, n, p, p + 1, seen); s.emit(`版 ${v} の get(${p}) = ${M.show(x)}`, "prod(p, p + 1) です。途中で 0 番に当たれば e() です。", {v, active: seen, hot: [v], cells: [p]}); s.answer(M.show(x)); },
      prod(v, l, r) {
        const t = root(v); bounds(l, r, n);
        const seen = [], x = query(t, 0, n, l, r, seen);
        s.emit(`版 ${v} の prod(${l}, ${r}) = ${M.show(x)}`, "区間に丸ごと入る節点（青）の値を左から op でまとめます。0 番の節点は e() として飛ばします。", {v, active: seen, hot: [v], cells: range(l, r)});
        s.answer(M.show(x));
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Persistent Order Statistics（persistent_order_statistics.hpp） ----------------------------------------
  // 値を座標圧縮し、先頭 i 個の頻度を数える木を i = 0, 1, …, n の版として持つ（版 i は版 i − 1 に 1 本の経路を足したもの）。
  // 区間 [l, r) の頻度は、版 r と版 l の同じ節点の個数の差で、2 つの版を並べて降りれば k 番目や個数がわかる。
  function persistentOrderStatistics(input) {
    const a = numbers(input.values, "配列 a ", 1, 12);
    const values_ = [...new Set(a)].sort((x, y) => x - y), sigma = values_.length;
    const nodes = [{left: 0, right: 0, count: 0}], roots = [0], ranges = new Map();
    const lowerBound = x => { let i = 0; while (i < sigma && values_[i] < x) i++; return i; };
    function insert(root, l, r, p) {
      const k = nodes.length;
      nodes.push({...nodes[root]}); ++nodes[k].count; ranges.set(k, [l, r]);
      if (r - l === 1) return k;
      const m = l + ((r - l) >> 1);
      if (p < m) { const child = insert(nodes[k].left, l, m, p); nodes[k].left = child; }
      else { const child = insert(nodes[k].right, m, r, p); nodes[k].right = child; }
      return k;
    }
    // 版 r の木を描き、版 l の同じ区間の節点との個数の差を添える
    function view(l, r, {active = [], fresh = 0, title} = {}) {
      const partner = new Map(), walk = (b, x) => { if (!b) return; partner.set(b, x); walk(nodes[b].left, nodes[x].left); walk(nodes[b].right, nodes[x].right); };
      walk(roots[r], roots[l]);
      const rangeText = k => { const [lo, hi] = ranges.get(k); return hi - lo === 1 ? `値 ${values_[lo]}` : `値 ${values_[lo]}〜${values_[hi - 1]}`; };
      return treePanel(title || `版 ${r} − 版 ${l}（中は [${l}, ${r}) にある個数、下は版 ${r} の個数 − 版 ${l} の個数）`, [{id: roots[r]}], k => [nodes[k].left, nodes[k].right], {
        label: k => String(nodes[k].count - nodes[partner.get(k) || 0].count), sub: k => `${nodes[k].count} − ${nodes[partner.get(k) || 0].count}`, top: rangeText,
        cls: k => (fresh && k >= fresh ? "changed" : ""), active, empty: "版 0 は空の木（全部 0）です。"});
    }
    const s = session(({panel, hot = []}) => ({state: {"size()": roots.length - 1, "values_（座標圧縮）": values_.join(" "), "nodes_.size()": nodes.length},
      panels: [panel || view(0, roots.length - 1), strip("配列 a", a, {hot})]}));
    for (const x of a) {
      const fresh = nodes.length;
      roots.push(insert(last(roots), 0, sigma, lowerBound(x)));
      const i = roots.length - 1;
      s.emit(`版 ${i}：a[${i - 1}] = ${x} を足す`, `版 ${i - 1} から、${x} の順位（${lowerBound(x)}）の葉までの経路だけをコピーして個数を 1 増やします（オレンジ）。`,
        {panel: view(0, i, {fresh, title: `版 ${i}（先頭 ${i} 個の頻度。中と下は個数）`}), hot: [i - 1]});
    }
    const bounded = (l, r) => bounds(l, r, a.length);
    function prefixCount(x, y, l, r, end, seen) {
      if (end <= l) return 0;
      if (r <= end) { seen.push(y); return nodes[y].count - nodes[x].count; }
      const m = l + ((r - l) >> 1);
      return prefixCount(nodes[x].left, nodes[y].left, l, m, end, seen) + prefixCount(nodes[x].right, nodes[y].right, m, r, end, seen);
    }
    const countLess = (l, r, x, seen) => prefixCount(roots[l], roots[r], 0, sigma, lowerBound(x), seen);
    s.run(input.ops || [], {
      kth_smallest(l, r, k) {
        bounded(l, r); integer(k, -99, 99, "順位 k ");
        if (k < 0 || k >= r - l) { s.emit(`kth_smallest(${l}, ${r}, ${k}) = nullopt`, "k が 0〜r − l − 1 の外です。", {panel: view(l, r), hot: range(l, r)}); s.answer(null); return; }
        let x = roots[l], y = roots[r], lo = 0, hi = sigma, rest = k;
        const path = [y];
        while (hi - lo > 1) {
          const count = nodes[nodes[y].left].count - nodes[nodes[x].left].count, m = lo + ((hi - lo) >> 1);
          if (rest < count) { x = nodes[x].left; y = nodes[y].left; hi = m; } else { rest -= count; x = nodes[x].right; y = nodes[y].right; lo = m; }
          path.push(y);
        }
        s.emit(`kth_smallest(${l}, ${r}, ${k}) = ${values_[lo]}`, "版 r と版 l を並べて降ります。左の子の個数の差が k より大きければ左へ、そうでなければ k から引いて右へ進みます。", {panel: view(l, r, {active: path}), hot: range(l, r)});
        s.answer(values_[lo]);
      },
      count_less(l, r, x) {
        bounded(l, r); integer(x, -999, 999, "値 x ");
        const seen = [], c = countLess(l, r, x, seen);
        s.emit(`count_less(${l}, ${r}, ${x}) = ${c}`, `x の順位 ${lowerBound(x)} より前の値の範囲を覆う節点（青）の個数の差を足します。`, {panel: view(l, r, {active: seen}), hot: range(l, r)});
        s.answer(c);
      },
      range_freq(l, r, low, high) {
        bounded(l, r); integer(low, -999, 999, "下限 low "); integer(high, -999, 999, "上限 high ");
        if (high < low) { s.emit(`range_freq(${l}, ${r}, ${low}, ${high}) = 0`, "high < low なので 0 です。", {panel: view(l, r), hot: range(l, r)}); s.answer(0); return; }
        const seen = [], c = countLess(l, r, high, seen) - countLess(l, r, low, []);
        s.emit(`range_freq(${l}, ${r}, ${low}, ${high}) = ${c}`, "count_less(high) − count_less(low) です。", {panel: view(l, r, {active: seen}), hot: range(l, r)});
        s.answer(c);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- 比較 Compare。std::priority_queue と同じく、less なら最大が top、greater なら最小が top -------------------
  function comparator(order) {
    if (order === "less" || order === undefined) return {comp: (a, b) => a < b, name: "std::less", top: "最大"};
    if (order === "greater") return {comp: (a, b) => a > b, name: "std::greater", top: "最小"};
    return fail("比較は less か greater にしてください。");
  }

  // ---- Leftist Heap・Skew Heap（detail/meldable_heap.hpp） -------------------------------------------------
  // merge は 2 つの根を比べて top 側を残し、その右の子と相手をまた比べる（右の背骨をたどる）。戻りながら左右の子を入れ替える：
  // Leftist は rank（右の背骨の長さ）が左 < 右のときだけ、Skew はいつも入れ替える。
  function meldableHeap(id, input) {
    const leftist = id === "leftist_heap", C = comparator(input.order);
    const lines = input.heaps || [];
    if (!Array.isArray(lines) || lines.length < 1 || lines.length > 4) fail("ヒープは 1〜4 個にしてください（1 行に 1 個）。");
    const nodes = [null], roots = [], sizes = [];
    const rank = p => (p ? nodes[p].rank : 0);
    let swapped = [], spine = [];
    function merge(a, b) {
      const path = [];
      while (a && b) {
        if (C.comp(nodes[a].value, nodes[b].value)) [a, b] = [b, a];
        path.push(a); a = nodes[a].right;
      }
      spine = path.slice();
      let result = a || b;
      while (path.length) {
        const p = path.pop();
        nodes[p].right = result;
        if (!leftist || rank(nodes[p].left) < rank(nodes[p].right)) { [nodes[p].left, nodes[p].right] = [nodes[p].right, nodes[p].left]; swapped.push(p); }
        nodes[p].rank = 1 + rank(nodes[p].right);
        result = p;
      }
      return result;
    }
    const push = (h, x) => { nodes.push({value: x, left: 0, right: 0, rank: 1}); swapped = []; roots[h] = merge(roots[h], nodes.length - 1); ++sizes[h]; return nodes.length - 1; };
    lines.forEach((line, h) => {
      roots.push(0); sizes.push(0);
      const list = words(line).map(x => parseNumber(x));
      if (list.length > 10) fail("1 つのヒープの最初の値は 10 個までにしてください。");
      list.forEach(x => push(h, x));
    });
    const view = ({active = [], fresh = []} = {}) => treePanel(`ヒープ（${C.name}：${C.top}が根。${leftist ? "下は rank" : "下は右の背骨の長さ（使わない）"}）`, roots.map((r, h) => ({id: r, top: `h${h}`})), p => [nodes[p].left, nodes[p].right], {
      label: p => String(nodes[p].value), sub: p => (leftist ? `rank ${nodes[p].rank}` : ""), cls: p => (fresh.includes(p) ? "changed" : ""), active, empty: "どのヒープも空です。"});
    const heap = h => { integer(h, 0, roots.length - 1, "ヒープの番号 "); return h; };
    const s = session(({active, fresh}) => ({state: Object.fromEntries(roots.map((r, h) => [`h${h}：size()`, sizes[h]]).concat(roots.map((r, h) => [`h${h}：top()`, r ? nodes[r].value : "空"]))), panels: [view({active, fresh})]}));
    s.emit("最初のヒープ", `${lines.length} 個のヒープに、それぞれ値を push しました。`, {});
    const story = () => `${C.top}を根に残しながら右の背骨 ${spine.map(p => nodes[p].value).join(" → ") || "（なし）"} をたどってつなぎ、戻りながら${leftist ? " rank が左 < 右の節点" : "すべての節点"}で左右を入れ替えました${swapped.length ? `（${swapped.map(p => nodes[p].value).join("・")}）` : "（入れ替えなし）"}。`;
    s.run(input.ops || [], {
      push(h, x) {
        heap(h); const value = parseNumber(x);
        if (sizes.reduce((a, b) => a + b, 0) >= 24) fail("図の節点は合わせて 24 個までにしてください。");
        const k = push(h, value);
        s.emit(`h${h}.push(${value})`, `1 節点のヒープとの merge です。${story()}`, {active: spine, fresh: [k]});
      },
      pop(h) {
        heap(h);
        if (!roots[h]) fail(`h${h} は空です（C++ は assert）。`);
        const top = nodes[roots[h]].value, r = roots[h];
        s.emit(`h${h}.pop()：根を外す`, `根（${top}）を外し、左右の部分木を merge します。`, {active: [r]});
        swapped = [];
        roots[h] = merge(nodes[r].left, nodes[r].right); --sizes[h];
        s.emit(`h${h}.pop()：左右を merge した`, story(), {active: spine});
      },
      top(h) { heap(h); if (!roots[h]) fail(`h${h} は空です（C++ は assert）。`); s.emit(`h${h}.top() = ${nodes[roots[h]].value}`, "根の値です。O(1)。", {active: [roots[h]]}); s.answer(nodes[roots[h]].value); },
      size(h) { heap(h); s.emit(`h${h}.size() = ${sizes[h]}`, "個数を数えて持っています。", {}); s.answer(sizes[h]); },
      meld(a, b) {
        heap(a); heap(b);
        if (a === b) { s.emit(`h${a}.meld(h${b})`, "自分自身との meld は何もしません。", {}); return; }
        swapped = [];
        roots[a] = merge(roots[a], roots[b]); sizes[a] += sizes[b]; roots[b] = 0; sizes[b] = 0;
        s.emit(`h${a}.meld(h${b})`, `${story()}h${b} は空になります。`, {active: spine});
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Persistent Leftist Heap（persistent_leftist_heap.hpp） ------------------------------------------------
  // join は右の背骨の節点をコピーしながらつなぐ（元の版の節点は書きかえない）。root はプールの節点の番号で、0 は空。
  function persistentLeftistHeap(input) {
    const C = comparator(input.order || "greater");
    const nodes = [{value: null, left: 0, right: 0, rank: 0, size: 0}], handles = [0];
    const make = node => { nodes.push(node); return nodes.length - 1; };
    function join(a, b, copy) {
      if (!a || !b) return a || b;
      if (C.comp(nodes[a].value, nodes[b].value)) [a, b] = [b, a];
      if (copy) a = make({...nodes[a]});
      const child = join(nodes[a].right, b, copy);
      nodes[a].right = child;
      const n = nodes[a];
      if (nodes[n.left].rank < nodes[n.right].rank) [n.left, n.right] = [n.right, n.left];
      n.rank = nodes[n.right].rank + 1;
      n.size = 1 + nodes[n.left].size + nodes[n.right].size;
      return a;
    }
    const handle = v => { integer(v, 0, handles.length - 1, "版 "); return handles[v]; };
    const view = (shown, {fresh = 0, active = []} = {}) => treePanel(`ヒープ（${C.name}：${C.top}が根。上は節点の番号、下は rank）`, shown.map(([v]) => ({id: handles[v], top: `版 ${v}`})), p => [nodes[p].left, nodes[p].right], {
      label: p => String(nodes[p].value), top: p => `#${p}`, sub: p => `rank ${nodes[p].rank}`, cls: p => (fresh && p >= fresh ? "changed" : ""), active, empty: "空の版です（root = 0）。"});
    const contents = r => { const out = [], walk = p => { if (!p) return; out.push(nodes[p].value); walk(nodes[p].left); walk(nodes[p].right); }; walk(r); return out.sort((x, y) => (C.comp(x, y) ? 1 : C.comp(y, x) ? -1 : 0)); };
    const versionTable = hot => table("版（root の番号）", ["版", "root", "top()", "size()", "中身（top から）"], handles.map((r, i) => [i, r, r ? nodes[r].value : "空", nodes[r].size, contents(r).join(" ") || "空"]), {hot});
    const s = session(({shown = [[handles.length - 1]], fresh, active, hot = []}) => ({state: {"版の数": handles.length, "node_count()": nodes.length - 1}, panels: [view(shown, {fresh, active}), versionTable(hot)]}));
    s.emit("版 0", "empty_root() = 0（空）です。", {hot: [0]});
    function derive(name, body, detail, from) {
      if (handles.length >= 30) fail("版は 30 個までにしてください。");
      const fresh = nodes.length;
      handles.push(body());
      const k = handles.length - 1;
      s.emit(`${name} → 版 ${k}`, `${detail}オレンジは新しく作った節点です。元の版の節点は書きかえません。`, {shown: [[k], ...from.filter(v => handles[v]).map(v => [v])], fresh, hot: [...from, k]});
      s.answer(`版 ${k}（root = ${last(handles)}）`);
    }
    s.run(input.ops || [], {
      push(v, x) {
        const r = handle(v), value = parseNumber(x);
        if (nodes[r].size >= 16) fail("図のヒープは 16 個までにしてください。");
        derive(`push(版 ${v}, ${value})`, () => join(r, make({value, left: 0, right: 0, rank: 1, size: 1}), true), "値 1 つの節点を作り、版の根と join します。右の背骨でたどった節点はコピーします（新しい節点自身もコピーされることがあります）。", [v]);
      },
      pop(v) {
        const r = handle(v);
        if (!r) fail(`版 ${v} は空です（C++ は assert）。`);
        derive(`pop(版 ${v})`, () => join(nodes[r].left, nodes[r].right, true), `根の左右の部分木を meld します（top は ${nodes[r].value}）。`, [v]);
      },
      meld(a, b) {
        const x = handle(a), y = handle(b);
        if (nodes[x].size + nodes[y].size > 16) fail("図のヒープは 16 個までにしてください。");
        derive(`meld(版 ${a}, 版 ${b})`, () => join(x, y, true), "2 つの根を比べて top 側をコピーし、その右の子と相手を再帰で join します。戻りながら rank が左 < 右なら左右を入れ替えます。", [a, b]);
      },
      top(v) { const r = handle(v); if (!r) fail(`版 ${v} は空です（C++ は assert）。`); s.emit(`版 ${v} の top() = ${nodes[r].value}`, "根の値です。", {shown: [[v]], active: [r], hot: [v]}); s.answer(nodes[r].value); },
      size(v) { const r = handle(v); s.emit(`版 ${v} の size() = ${nodes[r].size}`, "節点が部分木の大きさを持っています。", {shown: [[v]], hot: [v]}); s.answer(nodes[r].size); },
      build(list) {
        const items = words(list).map(x => parseNumber(x));
        if (items.length > 12) fail("build する値は 12 個までにしてください。");
        derive(`build(${items.join(",") || "空"})`, () => {
          let rs = items.map(x => make({value: x, left: 0, right: 0, rank: 1, size: 1}));
          while (rs.length > 1) { const next = []; for (let i = 0; i < rs.length; i += 2) next.push(i + 1 < rs.length ? join(rs[i], rs[i + 1], false) : rs[i]); rs = next; }
          return rs.length ? rs[0] : 0;
        }, "新しい節点だけを 2 つずつ書きかえながら（コピーせず）join して、O(n) で作ります。", []);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Radix Heap（radix_heap.hpp → data_structure/radix_heap_iwiwi.hpp の pair_radix_heap<uint32_t, V>） ----------
  // 最後に取り出したキー last_ と XOR した値の最上位ビットでバケット 0〜32 に分ける。バケット 0 は last_ と同じキー。
  // 取り出しでバケット 0 が空なら、空でない最小のバケットの最小値を新しい last_ にして、そのバケットの中身を配り直す。
  function radixHeap(input) {
    const buckets = Array.from({length: 33}, () => []), mins = Array(33).fill(null);
    let last_ = 0, size = 0, moved = null;
    const find = x => (x === last_ ? 0 : 32 - Math.clz32((x ^ last_) >>> 0));
    function push(key, value) {
      if (key < last_) fail(`キー ${key} は最後に取り出したキー ${last_} より小さいので入れられません（C++ は assert）。`);
      ++size;
      const k = find(key);
      buckets[k].push([key, value]); mins[k] = mins[k] === null ? key : Math.min(mins[k], key);
      return k;
    }
    function pull() {
      moved = null;
      if (buckets[0].length) return;
      let i = 1;
      while (!buckets[i].length) ++i;
      last_ = mins[i];
      const items = buckets[i];
      buckets[i] = []; mins[i] = null;
      for (const [x, v] of items) { const k = find(x); buckets[k].push([x, v]); mins[k] = mins[k] === null ? x : Math.min(mins[k], x); }
      moved = {from: i, count: items.length};
    }
    const rows = () => buckets.map((b, i) => [i, i === 0 ? `= ${last_}` : `最上位の違い 2^${i - 1}`, b.map(([x, v]) => `${x}:${v}`).join(" ") || "", mins[i] === null ? "" : mins[i]]).filter(r => r[2] !== "" || r[0] === 0);
    const s = session(({hot = []}) => ({state: {"size()": size, "last_": last_},
      panels: [table("空でないバケット（キー:値。バケット i は key ⊕ last_ の最上位ビットが i − 1）", ["バケット", "キーの条件", "中身（後ろに足す）", "buckets_min_"], rows(), {hot})]}));
    for (const [key, value] of input.items || []) { integer(key, 0, 1000000000, "キー "); push(key, value === undefined ? "" : String(value)); }
    if (size > 12) fail("最初に入れる組は 12 個までにしてください。");
    s.emit("最初の組", `last_ = 0 で ${size} 個を push しました。キーと last_ の XOR の最上位ビットでバケットを決めます。`, {});
    const ensure = () => { if (!size) fail("空です（C++ は assert）。"); };
    s.run(input.ops || [], {
      push(key, value) {
        integer(key, 0, 1000000000, "キー ");
        if (size >= 20) fail("図では 20 個までにしてください。");
        const k = push(key, String(value));
        s.emit(`push(${key}, ${value})`, `${key} ⊕ last_（${last_}）の最上位ビットから、バケット ${k} の後ろに足します。`, {hot: [k]});
      },
      pop() {
        ensure(); pull();
        const [key, value] = last(buckets[0]);
        s.emit(moved ? `pull：バケット ${moved.from} を配り直す` : "pull：バケット 0 にある", moved ? `バケット 0 が空なので、空でない最小のバケット ${moved.from} の最小値 ${last_} を新しい last_ にし、中身 ${moved.count} 個を配り直しました。どれも前より小さいバケットへ移ります。` : `last_ = ${last_} と同じキーがバケット 0 にあります。`, {hot: [0]});
        buckets[0].pop(); --size;
        s.emit(`pop() → (${key}, ${value})`, "バケット 0 の末尾（最後に入ったもの）を取り出します。同じキーどうしの順は後入れ先出しです。", {hot: [0]});
        s.answer(`${key}:${value}`);
      },
      top() {
        ensure(); pull();
        const [key, value] = last(buckets[0]);
        s.emit(`top_key() = ${key}、top_value() = ${value}`, moved ? `取り出す前にも pull します。バケット ${moved.from} を配り直しました。` : "バケット 0 の末尾です。", {hot: [0]});
        s.answer(`${key}:${value}`);
      },
      size() { s.emit(`size() = ${size}`, "個数を数えて持っています。", {}); s.answer(size); },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Erasable Priority Queue（erasable_priority_queue.hpp） ------------------------------------------------
  // 消した値は「消す予定」のヒープ deleted_ に入れ、2 つの top が等しい間だけ両方から取り出す（遅延削除）。counts_ で存在を確かめる。
  function erasablePriorityQueue(input) {
    const C = comparator(input.order);
    const heap_ = [], deleted_ = [], counts = new Map();
    let size = 0;
    const order = list => list.slice().sort((x, y) => (C.comp(x, y) ? 1 : C.comp(y, x) ? -1 : 0));
    const top = list => order(list)[0];
    const take = (list, x) => list.splice(list.indexOf(x), 1);
    let cleaned = [];
    function clean() { while (deleted_.length && top(heap_) === top(deleted_)) { const x = top(heap_); take(heap_, x); take(deleted_, x); cleaned.push(x); } }
    const s = session(({hot = []}) => ({state: {"size()": size, "counts_": [...counts].sort((a, b) => a[0] - b[0]).map(([k, v]) => `${k}×${v}`).join(" ") || "空"},
      panels: [strip(`heap_（${C.name}。左が top）`, order(heap_), {hot}), strip("deleted_（消す予定。左が top）", order(deleted_)),
        table("counts_（入っている個数）", ["値", "個数"], [...counts].sort((a, b) => a[0] - b[0]))]}));
    for (const x of input.values || []) { const v = parseNumber(x); heap_.push(v); counts.set(v, (counts.get(v) || 0) + 1); ++size; }
    if (size > 12) fail("最初の値は 12 個までにしてください。");
    s.emit("最初の値", `${size} 個を push しました。`, {});
    const ensure = () => { if (!size) fail("空です（C++ は assert）。"); };
    const story = () => (cleaned.length ? `top が等しい間、両方から取り出しました（${cleaned.join("・")}）。` : "2 つの top は等しくないので、heap_ はそのままです。");
    s.run(input.ops || [], {
      push(x) { const v = parseNumber(x); if (heap_.length >= 20) fail("図では 20 個までにしてください。"); heap_.push(v); counts.set(v, (counts.get(v) || 0) + 1); ++size; s.emit(`push(${v})`, "heap_ に入れ、counts_ を 1 増やします。", {}); },
      erase(x) {
        const v = parseNumber(x);
        if (!counts.has(v)) { s.emit(`erase(${v}) = false`, "counts_ にないので何もしません。", {}); s.answer(false); return; }
        if (counts.get(v) === 1) counts.delete(v); else counts.set(v, counts.get(v) - 1);
        deleted_.push(v); --size; cleaned = []; clean();
        s.emit(`erase(${v}) = true`, `deleted_ に入れて counts_ を減らします。${story()}`, {});
        s.answer(true);
      },
      top() { ensure(); cleaned = []; clean(); const x = top(heap_); s.emit(`top() = ${x}`, `top の前にも clean します。${story()}`, {hot: [0]}); s.answer(x); },
      pop() {
        ensure(); cleaned = []; clean();
        const x = top(heap_); take(heap_, x);
        if (counts.get(x) === 1) counts.delete(x); else counts.set(x, counts.get(x) - 1);
        --size; const before = cleaned.length; clean();
        s.emit(`pop() → ${x}`, `top を取り出して counts_ を減らし、もう一度 clean します。${cleaned.length > before ? `続けて ${cleaned.slice(before).join("・")} を両方から取り出しました。` : ""}`, {});
        s.answer(x);
      },
      size() { s.emit(`size() = ${size}`, "消す予定の値は数えません。", {}); s.answer(size); },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Double-Ended Priority Queue（double_ended_priority_queue.hpp。std::multiset の両端） --------------------------
  function doubleEndedPriorityQueue(input) {
    const values = [];
    const insert = v => { let i = 0; while (i < values.length && !(v < values[i])) i++; values.splice(i, 0, v); return i; };
    const s = session(({hot = []}) => ({state: {"size()": values.length, "min()": values.length ? values[0] : "空", "max()": values.length ? last(values) : "空"},
      panels: [strip("values_（std::multiset。左が begin() = min、右が rbegin() = max）", values, {hot})]}));
    for (const x of input.values || []) insert(parseNumber(x));
    if (values.length > 16) fail("最初の値は 16 個までにしてください。");
    s.emit("最初の値", `${values.length} 個を multiset に入れました。`, {});
    const ensure = () => { if (!values.length) fail("空です（C++ は assert）。"); };
    s.run(input.ops || [], {
      push(x) { const v = parseNumber(x); if (values.length >= 24) fail("図では 24 個までにしてください。"); const i = insert(v); s.emit(`push(${v})`, "同じ値の後ろ（upper_bound の位置）に入ります。O(log n)。", {hot: [i]}); },
      min() { ensure(); s.emit(`min() = ${values[0]}`, "*begin() です。O(1)。", {hot: [0]}); s.answer(values[0]); },
      max() { ensure(); s.emit(`max() = ${last(values)}`, "*rbegin() です。O(1)。", {hot: [values.length - 1]}); s.answer(last(values)); },
      pop_min() { ensure(); const x = values.shift(); s.emit(`pop_min()（${x}）`, "begin() を erase します。同じ値が複数あっても 1 個だけ消します。", {}); },
      pop_max() { ensure(); const x = values.pop(); s.emit(`pop_max()（${x}）`, "prev(end()) を erase します。1 個だけ消します。", {}); },
      size() { s.emit(`size() = ${values.length}`, "", {}); s.answer(values.length); },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Partially Retroactive Priority Queue（partially_retroactive_priority_queue.hpp） --------------------------
  // 時刻を先に登録し、過去の時刻へ insert・delete-min を足したり消したりする。各 insert は「最後まで残る（live）」か「途中で消える（dead）」。
  // 境界 j（操作 j の直前）の重み = j より前の dead の insert の数 − delete-min の数。0 の境界が bridge で、そこより前の操作は後ろに影響しない。
  // 過去へ insert すると、直前の bridge より後ろの dead のうち最大のものと比べ、大きい方が live になる（Demaine–Iacono–Langerman）。
  function partiallyRetroactivePQ(input) {
    const times = [...new Set(numbers(input.times, "登録する時刻 ", 1, 12, 9999))].sort((a, b) => a - b), m = times.length;
    const ops = Array.from({length: m}, () => ({type: 0, key: null, live: false}));
    const w = Array(m + 1).fill(0);
    const index = t => { integer(t, -9999, 9999, "時刻 "); const i = times.indexOf(t); if (i < 0) fail(`時刻 ${t} は登録されていません（C++ は invalid_argument）。`); return i; };
    const less = (a, b) => ops[a].key < ops[b].key || (ops[a].key === ops[b].key && a < b);
    const minimum = (a, b) => (a < 0 ? b : b < 0 ? a : less(a, b) ? a : b), maximum = (a, b) => (a < 0 ? b : b < 0 ? a : less(a, b) ? b : a);
    function query(l, r) {
      let acc = {balance: 0, low: 0, minLive: -1, maxDead: -1};
      for (let p = l; p < r; p++) {
        const o = ops[p], x = {balance: o.type, low: Math.min(0, o.type), minLive: o.type === 1 && o.live ? p : -1, maxDead: o.type === 1 && !o.live ? p : -1};
        acc = {balance: acc.balance + x.balance, low: Math.min(acc.low, acc.balance + x.low), minLive: minimum(acc.minLive, x.minLive), maxDead: maximum(acc.maxDead, x.maxDead)};
      }
      return acc;
    }
    const previousBridge = p => { let j = p; while (j >= 0 && w[j] > 0) j--; return j; };
    const nextBridge = p => { let j = p; while (j <= m && w[j] > 0) j++; return j; };
    const weight = (p, delta) => { for (let j = p + 1; j <= m; j++) w[j] += delta; };
    const makeLive = (p, live) => { ops[p].live = live; weight(p, live ? -1 : 1); };
    const liveKeys = () => ops.filter(o => o.type === 1 && o.live).map(o => o.key).sort((a, b) => a - b);
    const s = session(({cols = [], bridges = []}) => {
      const all = query(0, m), minimum_ = all.minLive < 0 ? null : ops[all.minLive].key;
      return {state: {"size()": all.balance, "min()": show(minimum_), "bridge（重み 0 の境界）": w.map((x, j) => (x ? null : j)).filter(j => j !== null).join(" ")},
        panels: [{title: "時刻ごとの操作（insert は最後まで残るか途中で消えるか）", grid: [ops.map(o => (o.type === 1 ? "insert" : o.type === -1 ? "delete-min" : "")), ops.map(o => (o.type === 1 ? o.key : "")), ops.map(o => (o.type === 1 ? (o.live ? "残る" : "消える") : ""))],
          rowLabels: ["操作", "キー", "最後"], colLabels: times.map(t => `t=${t}`), hot: cols.flatMap(c => [[0, c], [1, c], [2, c]])},
        strip("境界の重み（j は時刻 j 番目の操作の直前。0 が bridge）", w, {labels: w.map((_, j) => (j < m ? `前${times[j]}` : "末尾")), hot: bridges}),
        strip("いまのキュー（残る insert のキー。左が min）", liveKeys())]};
    });
    s.emit("時刻を登録", `時刻 ${times.join("・")} を登録しました。まだ操作はありません。`, {});
    s.run(input.ops || [], {
      insert(t, key) {
        const p = index(t); integer(key, -999, 999, "キー ");
        if (ops[p].type) { s.emit(`insert(${t}, ${key}) = false`, `時刻 ${t} にはもう操作があります。`, {cols: [p]}); s.answer(false); return; }
        const bridge = previousBridge(p), candidate = query(bridge, m).maxDead;
        ops[p] = {type: 1, key, live: true};
        let detail = `直前の bridge は境界 ${bridge}。そこから後ろで消える insert ${candidate < 0 ? "はありません" : `の最大はキー ${ops[candidate].key}（t=${times[candidate]}）`}。`;
        if (candidate >= 0 && less(p, candidate)) {
          ops[p].live = false; weight(p, 1); makeLive(candidate, true);
          detail += `新しいキー ${key} の方が小さいので、${key} が代わりに消え、${ops[candidate].key} が最後まで残るようになります。`;
        } else detail += `新しいキー ${key} が最後まで残ります。`;
        s.emit(`insert(${t}, ${key})`, detail, {cols: candidate >= 0 ? [p, candidate] : [p], bridges: [bridge]});
        s.answer(true);
      },
      insert_delete_min(t) {
        const p = index(t);
        if (ops[p].type) { s.emit(`insert_delete_min(${t}) = false`, `時刻 ${t} にはもう操作があります。`, {cols: [p]}); s.answer(false); return; }
        ops[p].type = -1;
        if (query(0, m).low < 0) { ops[p].type = 0; s.emit(`insert_delete_min(${t}) = false`, "どこかで空のキューから取り出すことになるので、履歴を変えずに false を返します。", {cols: [p]}); s.answer(false); return; }
        const next = nextBridge(p), candidate = query(0, next).minLive;
        makeLive(candidate, false); weight(p, -1);
        s.emit(`insert_delete_min(${t})`, `t=${t} 以降で最初の bridge は境界 ${next}。それより前で最後まで残る insert のうち最小のキー ${ops[candidate].key}（t=${times[candidate]}）が、代わりに消えます。`, {cols: [p, candidate], bridges: [next]});
        s.answer(true);
      },
      erase(t) {
        const p = index(t), old = {...ops[p]};
        if (!old.type) { s.emit(`erase(${t}) = false`, `時刻 ${t} に操作はありません。`, {cols: [p]}); s.answer(false); return; }
        let candidate = -1;
        if (old.type === -1) candidate = query(previousBridge(p), m).maxDead;
        else if (!old.live) candidate = query(0, nextBridge(p + 1)).minLive;
        ops[p].type = 0;
        if (query(0, m).low < 0) { ops[p] = old; s.emit(`erase(${t}) = false`, "消すとどこかで空のキューから取り出すことになるので、履歴を変えずに false を返します。", {cols: [p]}); s.answer(false); return; }
        ops[p] = {type: 0, key: null, live: false};
        let detail;
        if (old.type === -1) { weight(p, 1); makeLive(candidate, true); detail = `delete-min を消すので、直前の bridge より後ろで消えていた最大のキー ${ops[candidate].key} が最後まで残るようになります。`; }
        else if (!old.live) { weight(p, -1); makeLive(candidate, false); detail = `途中で消えていた insert（キー ${old.key}）を消すので、代わりに、次の bridge より前で残っていた最小のキー ${ops[candidate].key} が消えます。`; }
        else detail = `最後まで残る insert（キー ${old.key}）を消すだけで、ほかは変わりません。`;
        s.emit(`erase(${t})`, detail, {cols: candidate >= 0 ? [p, candidate] : [p]});
        s.answer(true);
      },
      min() { const all = query(0, m), x = all.minLive < 0 ? null : ops[all.minLive].key; s.emit(`min() = ${show(x)}`, "最後まで残る insert のうち最小のキーです（区間木の根に持っているので O(1)）。", {cols: all.minLive < 0 ? [] : [all.minLive]}); s.answer(x); },
      size() { const n = query(0, m).balance; s.emit(`size() = ${n}`, "insert の数 − delete-min の数です。", {}); s.answer(n); },
      contains_operation(t) { const p = index(t); s.emit(`contains_operation(${t}) = ${!!ops[p].type}`, "", {cols: [p]}); s.answer(!!ops[p].type); },
    });
    return {steps: s.steps, answers: s.answers};
  }

  const MODELS = {
    treap: input => orderedTree("treap", input), rbst: input => orderedTree("rbst", input), ordered_set: input => orderedTree("ordered_set", input),
    splay_tree: splayTree, red_black_tree: redBlackTree, weight_balanced_tree: weightBalancedTree, persistent_balanced_bst: persistentBalancedBST,
    implicit_treap: input => sequenceTreap("implicit_treap", input), lazy_reversible_treap: input => sequenceTreap("lazy_reversible_treap", input),
    lazy_balanced_bst: input => sequenceTreap("lazy_balanced_bst", input),
    rbst_segment_tree: input => persistentRBST("rbst_segment_tree", input), persistent_lazy_rbst: input => persistentRBST("persistent_lazy_rbst", input),
    finger_tree: fingerTree, dynamic_bit_vector: dynamicBitVector,
    persistent_stack: persistentStack, persistent_queue: persistentQueue, persistent_segment_tree: persistentSegmentTree, persistent_order_statistics: persistentOrderStatistics,
    leftist_heap: input => meldableHeap("leftist_heap", input), skew_heap: input => meldableHeap("skew_heap", input), persistent_leftist_heap: persistentLeftistHeap,
    radix_heap: radixHeap, erasable_priority_queue: erasablePriorityQueue, double_ended_priority_queue: doubleEndedPriorityQueue,
    partially_retroactive_priority_queue: partiallyRetroactivePQ,
  };
  const api = {
    ids: Object.keys(MODELS),
    run(id, input) { if (!Object.prototype.hasOwnProperty.call(MODELS, id)) fail(`図解 ${id} はありません。`); return MODELS[id](input || {}); },
  };
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.OrderedStructureVariants = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
