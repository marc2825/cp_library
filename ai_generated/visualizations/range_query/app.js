/* 区間クエリ（range_query）の図解 28 件。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 5 件（Fenwick・Segtree・Lazy・Dual・区間加算 BIT）は model.js を使い、木と BIT の図をこのファイルで描く。
 * 残りは旧ページの計算モデル（b_1_6・a_priority・advanced・data_structure_extensions・foundation_structures・
 * data_structure_advanced の model.js）を ../assets/adapters.js でつなぐ。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, Adapters, RangeQueryModel, BModels, APriorityModels, AdvancedModels,
          DataStructureExtensionsModel, FoundationStructuresModel, DataStructureAdvancedModel */
(function () {
  "use strict";
  const F = Figures, A = Adapters, M = RangeQueryModel;
  const docs = name => `../../docs/range_query/${name}.md`, code = name => `../../range_query/${name}.hpp`;
  const L = ["l", "左端 l"], R = ["r", "右端 r（含まない）"], P = ["p", "添字 p"], X = ["x", "値 x"];
  const HALF_OPEN = "区間は [l, r) です。右端 r は含みません。添字は 0 から数えます。";
  const LEGEND = F.LEGEND;

  // ---- 基本の 5 件（model.js） ---------------------------------------------------
  const isId = f => f.a === 1 && f.b === 0;
  function tagText(f) {
    if (isId(f)) return "なし";
    if (f.a === 1) return f.b > 0 ? `+${f.b}` : `−${-f.b}`;
    if (f.a === 0) return `= ${f.b}`;
    return `${f.a}x ${f.b >= 0 ? "+" : "−"} ${Math.abs(f.b)}`;
  }
  const CORE = {
    fenwick: {add: (p, x) => ({type: "add", p, x}), set: (p, x) => ({type: "set", p, x}), sum: (l, r) => ({type: "sum", l, r}), lower_bound: w => ({type: "lower", w})},
    segtree: {set: (p, x) => ({type: "set", p, x}), prod: (l, r) => ({type: "sum", l, r})},
    lazy: {apply: (l, r, a, b) => ({type: "apply", l, r, a, b}), set: (p, x) => ({type: "set", p, x}), prod: (l, r) => ({type: "sum", l, r}), get: p => ({type: "get", p})},
    dual: {apply: (l, r, a, b) => ({type: "apply", l, r, a, b}), set: (p, x) => ({type: "set", p, x}), get: p => ({type: "get", p})},
    "range-bit": {add: (l, r, x) => ({type: "add", l, r, x}), sum: (l, r) => ({type: "sum", l, r})},
  };
  function coreState(s) {
    const state = {};
    if (s.nodes) {
      for (let k = 1; k < s.nodes.length; ++k) {
        const node = s.nodes[k];
        if (node.l >= s.n) continue;
        const name = `[${node.l}, ${node.r})`;
        if (node.sum !== null) state[s.mode === "dual" ? `a[${node.l}]` : `sum${name}`] = node.sum;
        if (k < s.base && (s.mode === "lazy" || s.mode === "dual")) state[`lazy${name}`] = tagText(node.tag);
      }
    } else {
      const two = !!s.weighted;
      for (let k = 1; k <= s.n; ++k) state[`${two ? "B1" : "BIT"}[${k}]`] = s.bit[k];
      if (two) for (let k = 1; k <= s.n; ++k) state[`B2[${k}]`] = s.weighted[k];
    }
    return state;
  }
  function coreRun(id, input) {
    const values = input.values;
    if (!Array.isArray(values) || values.length < 1 || values.length > 16 || values.some(x => !Number.isSafeInteger(x) || Math.abs(x) > 1000))
      throw new Error("初期値は −1000〜1000 の整数を 1〜16 個入れてください。");
    let s = M.create(id, values);
    const steps = [{title: "配列を初期化", detail: "左の操作列を上から順に実行します。「次へ」または「再生」で 1 手順ずつ進みます。", op: -1, state: coreState(s), s, active: [], last: true}];
    const answers = {};
    (input.ops || []).forEach((op, k) => {
      const [name, ...args] = op;
      try {
        if (args.some(x => !Number.isSafeInteger(x) || Math.abs(x) > 1000000)) throw new Error("引数は −1000000〜1000000 の整数にしてください。");
        const out = M.run(s, CORE[id][name](...args));
        out.frames.slice(1).forEach((frame, i, list) => steps.push({title: frame.title, detail: frame.detail, op: k, state: coreState(frame.state),
          s: frame.state, active: frame.active, last: i === list.length - 1, line: frame.line, calls: frame.calls}));
        if (out.result !== null) answers[k] = out.result;
        s = out.state;
      } catch (error) { throw new Error(`${k + 1} 番目の操作（${op.join(" ")}）：${error.message}`); }
    });
    return {steps, answers};
  }
  function drawTree(el, step, prev, context) {
    const s = step.s, before = prev && prev.s, active = new Set(step.active || []);
    const lazyLike = s.mode === "lazy" || s.mode === "dual";
    const updating = context.opItem && ["apply", "set"].includes(context.opItem[0]) && s.mode !== "dual" && !step.last;
    const later = new Set();
    if (updating) for (const k of active) for (let a = k >> 1; a >= 1; a >>= 1) if (!active.has(a)) later.add(a);
    const rows = [];
    for (let k = 1; k < s.nodes.length; ++k) {
      const node = s.nodes[k], old = before && before.nodes ? before.nodes[k] : null, leaf = k >= s.base, depth = Math.floor(Math.log2(k));
      const outside = node.l >= s.n;
      let pending = false;
      if (lazyLike) for (let a = k >> 1; a >= 1; a >>= 1) if (!isId(s.nodes[a].tag)) pending = true;
      const shown = n => (n.sum === null ? tagText(n.tag) : n.sum);
      const tagged = lazyLike && !leaf && node.sum !== null && !isId(node.tag);
      const changed = !outside && old && (String(shown(old)) !== String(shown(node)) || (!leaf && lazyLike && tagText(old.tag) !== tagText(node.tag)));
      const states = [outside ? "outside" : "", changed ? "changed" : "", later.has(k) ? "later" : "", pending && !outside ? "pending" : "", active.has(k) ? "now" : ""];
      (rows[depth] = rows[depth] || []).push({start: node.l, span: node.r - node.l, key: k,
        range: leaf ? undefined : `[${node.l}, ${node.r})`, value: outside ? "—" : shown(node), small: node.sum === null,
        was: changed && String(shown(old)) !== String(shown(node)) ? shown(old) : undefined,
        tag: tagged ? `保留 ${tagText(node.tag)}` : null, note: pending && !outside ? "未反映" : null,
        title: outside ? "配列の外。和の単位元 0 として扱います。" : null, state: states.join(" ")});
    }
    const title = s.mode === "dual" ? "内部ノードは保留中の作用だけを持ち、葉が値を持つ" : s.mode === "lazy" ? "各ノードは区間の和と、子へまだ渡していない作用を持つ" : "各ノードは区間の和を持つ";
    F.levels(el, {cols: s.base, rows, title});
  }
  function drawBits(el, step, prev) {
    const s = step.s, before = prev && prev.s, active = new Set(step.active || []);
    const panels = s.weighted ? [["B1", s.bit, before && before.bit, "B1：差分 D[i] の和"], ["B2", s.weighted, before && before.weighted, "B2：i × D[i] の和"]]
      : [["BIT", s.bit, before && before.bit, "BIT[k] はブロック [k − lowbit(k), k) の和"]];
    const touched = step.title.slice(0, 2);
    for (const [name, bit, old, title] of panels) {
      const rows = [];
      for (let size = 1 << Math.floor(Math.log2(Math.max(1, s.n))); size >= 1; size >>= 1) {
        const row = [];
        for (let k = size; k <= s.n; k += 2 * size) {
          const changed = old && old[k] !== bit[k];
          const now = active.has(k) && (!s.weighted || touched === name);
          row.push({start: k - size, span: size, key: `${name}${k}`, range: `${name}[${k}]`, value: bit[k], was: changed ? old[k] : undefined,
            state: `${changed ? "changed " : ""}${now ? "now" : ""}`});
        }
        if (row.length) rows.push(row);
      }
      F.levels(el, {cols: s.n, rows, title});
    }
  }
  function coreAux(el, step, prev, context) {
    const values = M.values(step.s), old = prev ? M.values(prev.s) : null;
    let sum = 0;
    el.append(context.h("table", {class: "kv", id: "array-values"},
      context.h("thead", {}, context.h("tr", {}, ["添字", "値", "累積和"].map(t => context.h("th", {scope: "col"}, t)))),
      context.h("tbody", {}, values.map((x, i) => {
        sum += x;
        const changed = old && old[i] !== x;
        return context.h("tr", {}, context.h("th", {scope: "row"}, i),
          context.h("td", {}, changed && context.h("span", {class: "was"}, old[i]), changed ? " " : "", context.h("span", {class: changed ? "now-value" : ""}, x)),
          context.h("td", {}, sum));
      }))));
    return step.s.nodes && step.s.mode !== "segtree" ? "配列の値（保留を反映した値）" : "配列の値";
  }
  function core(id, def) {
    return {
      ...def, id, menuGroup: "基本",
      fields: [{key: "values", label: "初期値（空白区切り）", hint: "−1000〜1000 の整数を 1〜16 個。", type: "numbers"}],
      addHint: def.addHint || HALF_OPEN,
      run: input => coreRun(id, input),
      draw: (el, step, prev, context) => (step.s.nodes ? drawTree : drawBits)(el, step, prev, context),
      aux: coreAux,
    };
  }

  const coreModes = [
    core("fenwick", {
      title: "Fenwick Tree と lower_bound", keywords: "BIT 累積和 二分探索 lowbit", doc: docs("fenwick_tree"), source: code("fenwick_tree"),
      code: M.code.fenwick,
      stageNote: "BIT[k] の幅は lowbit(k)。同じ段のブロックは重ならない",
      ops: {add: {label: "一点加算", args: [P, X]}, set: {label: "一点代入", args: [P, X]}, sum: {label: "区間和", args: [L, R], query: true},
        lower_bound: {label: "累積和の探索", args: [["w", "目標 w"]], query: true, hint: "sum(0, i + 1) ≥ w となる最小の i を返します。全要素が非負のときに使えます。"}},
      examples: [
        {name: "基本", input: {values: [1, 2, 3, 4, 5, 6, 7, 8], ops: [["add", 3, 5], ["sum", 1, 6], ["lower_bound", 15]]}},
        {name: "一点代入は差分の加算", input: {values: [3, 0, 2, 5, 1], ops: [["set", 1, 4], ["sum", 0, 5]]}},
        {name: "lower_bound の端", input: {values: [3, 0, 2, 5, 1], ops: [["lower_bound", 0], ["lower_bound", 100], ["lower_bound", 3]]}},
      ],
      legend: [LEGEND.now, LEGEND.changed],
      points: ["BIT[k] は区間 [k − lowbit(k), k) の和を持ちます。", "加算は k += lowbit(k) で上へ、prefix 和は k −= lowbit(k) で左へ進みます。", "lower_bound(w) は大きな幅から順に、目標未満のブロックを飛ばします。"],
      omissions: ["図は整数の和だけを扱います。C++ は T(0)・+=・引き算を持つ型 T を受け取ります。", "lower_bound は、図では全要素が非負のときだけ実行できます。C++ は非負を前提とし、検査はしません。", "get(p)・size() は図の操作にありません。右の「配列の値」で代わりに確かめられます。", "擬似コードの get(p) は sum(p, p + 1) です。図の一点代入は、この差分を計算してから add の手順を見せます。"],
    }),
    core("segtree", {
      title: "Segtree", keywords: "セグ木 区間和 区間の集約 モノイド", doc: docs("segtree"), source: code("segtree"),
      stageNote: "各マスは区間とその和",
      ops: {set: {label: "一点代入", args: [P, X]}, prod: {label: "区間の積（ここでは和）", args: [L, R], query: true}},
      examples: [
        {name: "基本", input: {values: [1, 2, 3, 4, 5, 6, 7, 8], ops: [["set", 3, 9], ["prod", 1, 7]]}},
        {name: "要素数が 2 の冪でない", input: {values: [1, 2, 3, 4, 5], ops: [["prod", 0, 5], ["set", 4, 10], ["prod", 3, 5]]}},
        {name: "空区間は単位元", input: {values: [5, 1, 4, 1, 5, 9], ops: [["prod", 2, 2], ["prod", 0, 6]]}},
      ],
      legend: [LEGEND.now, LEGEND.changed, LEGEND.later, LEGEND.outside],
      points: ["区間 [l, r) を O(log n) 個のノードに分けて集約します。", "一点代入のあとは、葉から根までの親を再計算します。", "op には結合律と単位元が必要で、左右の順序を入れ替えません。"],
      omissions: ["図は和のモノイドだけを扱います。C++ は任意のモノイド (S, op, e) を受け取り、左右の順序を保ちます。", "図は根から再帰的に降りて区間を分けます。C++ は葉の側から l と r を上へ動かす非再帰の実装です（選ぶノードは同じです）。", "get・all_prod・max_right・min_left は図の操作にありません。"],
    }),
    core("lazy", {
      title: "Lazy Segtree", keywords: "遅延 遅延セグ木 遅延伝播 区間更新 区間作用 保留", doc: docs("lazy_segtree"), source: code("lazy_segtree"),
      stageNote: "各マスは区間・和・保留中の作用",
      ops: {apply: {label: "区間に作用 x → a·x + b", args: [L, R, ["a", "倍率 a"], ["b", "加算 b"]], hint: "a = 1 で b を足す、a = 0 で b を代入します。区間は [l, r) です。"},
        set: {label: "一点代入", args: [P, X]}, prod: {label: "区間の和", args: [L, R], query: true}, get: {label: "一点取得", args: [P], query: true}},
      examples: [
        {name: "加算のあとに代入", input: {values: [1, 2, 3, 4, 5, 6, 7, 8], ops: [["apply", 0, 8, 1, 5], ["apply", 2, 6, 0, 2], ["prod", 1, 7]]}},
        {name: "代入のあとに加算", input: {values: [1, 2, 3, 4, 5, 6, 7, 8], ops: [["apply", 0, 8, 0, 2], ["apply", 2, 6, 1, 5], ["get", 3], ["prod", 0, 8]]}},
        {name: "一点代入が保留を押し出す", input: {values: [1, 2, 3, 4, 5, 6], ops: [["apply", 1, 5, 2, 0], ["set", 2, 10], ["prod", 0, 6]]}},
      ],
      legend: [LEGEND.now, LEGEND.changed, LEGEND.later, LEGEND.pending, LEGEND.outside],
      points: ["完全に覆うノードは和を更新し、子への作用を「保留」として残します。", "一部だけ重なるノードを通る前に、保留を子へ渡します（push）。", "composition(f, g) は g のあとに f を行う合成です。"],
      omissions: ["図はアフィン作用 x → a·x + b と和だけを扱います。C++ は任意の S・F・mapping・composition を受け取ります。", "図は長さをノードの区間から求めます。C++ では長さを S に持たせます。", "図は根から再帰で push・作用・再計算を表示します。C++ は境界の祖先を先にまとめて push し、葉の側から作用と再計算を行います（対象のノードは同じです）。", "保留が恒等写像のときの push は図では省きます。", "一点の apply(p, f)・all_prod・max_right・min_left は図の操作にありません。"],
    }),
    core("dual", {
      title: "Dual Segtree", keywords: "双対セグ木 区間更新 一点取得 作用の合成", doc: docs("dual_segtree"), source: code("dual_segtree"),
      stageNote: "内部ノードは保留中の作用、葉は値",
      ops: {apply: {label: "区間に作用 x → a·x + b", args: [L, R, ["a", "倍率 a"], ["b", "加算 b"]], hint: "a = 1 で b を足す、a = 0 で b を代入します。区間は [l, r) です。"},
        set: {label: "一点代入", args: [P, X]}, get: {label: "一点取得", args: [P], query: true}},
      examples: [
        {name: "加算のあとに代入", input: {values: [1, 2, 3, 4, 5, 6, 7, 8], ops: [["apply", 0, 8, 1, 5], ["apply", 2, 6, 0, 2], ["get", 3]]}},
        {name: "合成の向き（+5 のあとに ×2）", input: {values: [1, 2, 3, 4, 5, 6, 7, 8], ops: [["apply", 0, 8, 1, 5], ["apply", 0, 8, 2, 0], ["get", 0]]}},
        {name: "保留を反映してから一点代入", input: {values: [1, 2, 3, 4, 5, 6, 7, 8], ops: [["apply", 0, 8, 0, 2], ["apply", 2, 6, 1, 5], ["set", 3, 100], ["get", 3], ["get", 2]]}},
      ],
      legend: [LEGEND.now, LEGEND.changed, LEGEND.pending, LEGEND.outside],
      points: ["内部ノードは和を持たず、まだ渡していない作用だけを持ちます。", "get(p) は根から葉まで作用を渡してから値を読みます。", "古い作用が先に適用されるよう、合成の順序を保ちます。"],
      omissions: ["図はアフィン作用 x → a·x + b だけを扱います。C++ は任意の S・F・mapping・composition を受け取ります。", "C++ の apply(l, r, f) は、作用を置く前に l と r − 1 の祖先をすべて push します。図は一部だけ重なるノードだけを push します（答えは同じです）。", "一点の apply(p, f) は図の操作になく、apply(p, p + 1, f) で代用します。"],
    }),
    core("range-bit", {
      title: "区間加算・区間和 BIT", keywords: "BIT Fenwick 区間加算 区間和 差分", doc: docs("range_add_range_sum_fenwick_tree"), source: code("range_add_range_sum_fenwick_tree"),
      stageNote: "2 本の BIT。上が B1、下が B2",
      ops: {add: {label: "区間加算", args: [L, R, X]}, sum: {label: "区間和", args: [L, R], query: true}},
      examples: [
        {name: "基本", input: {values: [1, 2, 3, 4, 5, 6, 7, 8], ops: [["add", 1, 6, 5], ["sum", 2, 7]]}},
        {name: "右端が n なら打ち消さない", input: {values: [1, 2, 3, 4, 5, 6, 7, 8], ops: [["add", 3, 8, 10], ["sum", 0, 8]]}},
        {name: "空区間の加算", input: {values: [1, 2, 3, 4, 5, 6, 7, 8], ops: [["add", 4, 4, 7], ["sum", 3, 5]]}},
      ],
      legend: [LEGEND.now, LEGEND.changed],
      points: ["差分 D[i] と i × D[i] を 2 本の BIT に持ちます。", "[l, r) への加算は、l に +x、r に −x を置きます（r = n なら省略）。", "prefix(r) = r × B1(r) − B2(r) から区間和を求めます。"],
      omissions: ["図は整数だけを扱います。C++ は T(0)・+=・引き算・T × int を持つ型 T を受け取ります。", "get(p)・set(p, x) は図の操作にありません。", "図の B1・B2 は C++ の slope_・offset_ に当たります。"],
    }),
  ];

  // ---- 旧ページのモデル -------------------------------------------------------------
  const nodeLabel = row => `${row[1]} ${row[2]}`;
  const lazyOps = {
    affine: {label: "区間に作用 x → a·x + b", args: [L, R, ["a", "倍率 a（−3〜3）"], ["b", "加算 b（−100〜100）"]]},
    assign: {label: "区間代入", args: [L, R, ["x", "代入する値 x"]]},
    add: {label: "区間加算", args: [L, R, ["x", "足す値 x"]]},
    set: {label: "一点代入", args: [P, X]},
    prod: {label: "区間の和", args: [L, R], query: true, model: "sum"},
  };
  const N64 = {key: "n", label: "要素数 n", hint: "0〜64 の整数。添字は [0, n)。", type: "number"};
  const grid2 = {key: "h", label: "行数 h", hint: "0〜8 の整数。", type: "number"}, gridW = {key: "w", label: "列数 w", hint: "0〜8 の整数。", type: "number"};
  const rect = [["l", "行の下端 l"], ["d", "列の下端 d"], ["r", "行の上端 r（含まない）"], ["u", "列の上端 u（含まない）"]];
  const withPoints = input => ({...input, points: []});

  const batchModes = [
    A.batch(APriorityModels, {
      id: "dynamic_segtree", title: "Dynamic Segtree", keywords: "動的セグ木 座標圧縮なし 疎", menuGroup: "動的・永続・巻き戻し", doc: docs("dynamic_segtree"), source: code("dynamic_segtree"),
      figure: "priority", nodeLabel, graphTitle: "作ったノード（区間と和）", fields: [N64], addHint: HALF_OPEN,
      ops: {set: {label: "一点代入", args: [P, X]}, prod: {label: "区間の和", args: [L, R], query: true, model: "sum"}},
      examples: [
        {name: "基本", input: {n: 16, ops: [["set", 3, 7], ["set", 12, 5], ["prod", 2, 14]]}},
        {name: "同じ点を上書きする", input: {n: 8, ops: [["set", 5, 4], ["set", 5, -2], ["prod", 0, 8]]}},
        {name: "離れた 2 点だけを作る", input: {n: 64, ops: [["set", 0, 1], ["set", 63, 2], ["prod", 0, 64], ["prod", 1, 63]]}},
      ],
      points: ["更新した点の経路だけノードを作り、作っていない部分は e() とみなします。", "set は経路をコピーして新しい根を作り、古いノードを共有します。", "prod はノードを作らず、作っていない部分では e() を返します。"],
      omissions: ["図は木をその場で書き換え、ノードの番号を作った順に振ります。C++ は set のたびに経路をコピーして新しいノードを作り、古い版とノードを共有します（作るノードの区間は図と同じです）。", "図は和のモノイドで n ≤ 64 です。C++ は任意のモノイドと n ≤ LLONG_MAX を扱います。", "get・all_prod・node_count・split・merge は図の操作にありません。"],
    }),
    A.batch(APriorityModels, {
      id: "dynamic_lazy_segtree", title: "Dynamic Lazy Segtree", keywords: "遅延 動的セグ木 区間更新", menuGroup: "動的・永続・巻き戻し", doc: docs("dynamic_lazy_segtree"), source: code("dynamic_lazy_segtree"),
      figure: "priority", nodeLabel, graphTitle: "作ったノード（区間と和）", fields: [N64], addHint: HALF_OPEN,
      ops: {...lazyOps, set: {label: "一点代入（[p, p + 1) への代入で代用）", args: [P, X]}},
      examples: [
        {name: "基本", input: {n: 16, ops: [["affine", 2, 13, 2, 3], ["assign", 5, 9, 1], ["add", 0, 7, 2], ["prod", 3, 12]]}},
        {name: "問い合わせで遅延が葉まで届く", input: {n: 16, ops: [["add", 0, 16, 3], ["prod", 5, 6]]}},
        {name: "代入のあとに加算", input: {n: 8, ops: [["assign", 0, 8, 4], ["add", 2, 6, 1], ["prod", 0, 8], ["prod", 3, 4]]}},
        {name: "負の倍率", input: {n: 8, ops: [["add", 0, 8, 2], ["affine", 0, 4, -1, 0], ["prod", 0, 8]]}},
      ],
      points: ["必要になった区間だけノードを作り、作っていない区間の値は default_prod で決めます。", "push のときに子を作り、保留中の作用を子へ渡します。", "prod も push するので、問い合わせでもノードが増えます。"],
      omissions: ["図は default_prod を常に 0 の和（全点 0）にしています。C++ は default_prod(l, r) を利用者が与えます。", "図はアフィン作用と和だけを扱います。C++ は任意の S・F を受け取ります。", "C++ は pending フラグで伝播するかを決めます。図は作用が恒等写像かどうかで決めます。", "C++ に一点代入 set はありません。図の set は [p, p + 1) への代入作用です。"],
    }),
    A.batch(APriorityModels, {
      id: "range_actions", title: "Add/Assign/Affineと区間和モノイド", keywords: "区間加算 区間代入 アフィン 作用", menuGroup: "作用とモノイド", doc: docs("range_actions"), source: code("range_actions"),
      figure: "priority", nodeLabel, graphTitle: "ノード（区間と和）", fields: [N64], addHint: HALF_OPEN, ops: lazyOps,
      examples: [
        {name: "基本", input: {n: 16, ops: [["affine", 2, 13, 2, 3], ["assign", 5, 9, 1], ["add", 0, 7, 2], ["prod", 3, 12]]}},
        {name: "0 の代入は恒等写像ではない", input: {n: 8, ops: [["add", 0, 8, 5], ["assign", 2, 4, 0], ["prod", 0, 8]]}},
        {name: "アフィンのあとに一点代入", input: {n: 8, ops: [["affine", 0, 8, 2, 1], ["set", 3, 10], ["prod", 0, 8]]}},
      ],
      points: ["S は {sum, length} を持ち、長さを使って作用を和に反映します。", "Add・Assign・Affine は別々の作用型で、1 本の木では 1 種類を使います。", "代入の恒等写像は nullopt なので、0 の代入とは区別されます。"],
      omissions: ["図は加算・代入・アフィンを 1 本の木で混ぜます。C++ では 1 本の木は 1 種類の作用型を使い、混ぜるなら AffineSumAction を使います。", "図は必要なノードだけを作る木で描きます。C++ の ActionLazySegtree は通常の LazySegtree で、ノードは最初からすべてあります。", "図は長さをノードの区間から求めます。C++ は S = {sum, length} に長さを持ちます。", "図の代入は a = 0 のアフィンで表します。C++ の AssignSumAction は optional で、nullopt を恒等写像とします。"],
    }),
    A.batch(APriorityModels, {
      id: "fenwick_tree_2d", title: "二次元Fenwick Tree", keywords: "二次元BIT 2D BIT 長方形", menuGroup: "二次元・多次元", doc: docs("fenwick_tree_2d"), source: code("fenwick_tree_2d"),
      figure: "priority", gridTitle: "各点の値（行 x、列 y）", rowLabel: r => `x=${r}`, colLabel: c => `y=${c}`, fields: [grid2, gridW], toModel: withPoints,
      addHint: "長方形は [l, r) × [d, u) です。上端は含みません。",
      ops: {add: {label: "一点加算", args: [["x", "行 x"], ["y", "列 y"], ["v", "足す値 v"]]}, sum: {label: "長方形の和", args: rect, query: true}},
      examples: [
        {name: "基本", input: {h: 4, w: 5, ops: [["add", 1, 2, 7], ["add", 3, 4, 9], ["sum", 0, 0, 3, 4]]}},
        {name: "負の加算と全体の和", input: {h: 4, w: 4, ops: [["add", 0, 0, 5], ["add", 3, 3, 2], ["add", 0, 0, -1], ["sum", 0, 0, 4, 4]]}},
        {name: "空の長方形は 0", input: {h: 3, w: 3, ops: [["add", 1, 1, 4], ["sum", 1, 1, 1, 3], ["sum", 1, 1, 2, 2]]}},
      ],
      points: ["セル (i, j) は、2 方向の lowbit で決まる長方形の和を持ちます。", "一点加算は x と y の両方向に i += lowbit(i) で進みます。", "[l, r) × [d, u) の和は 4 つの prefix 和の包除で求めます。"],
      omissions: ["図は 8 × 8 以下の格子と整数の和だけを扱います。C++ は加法について可換群の T と大きな格子を扱います。", "長方形の和は結果だけを表示し、包除に使う 4 つの prefix 和は示しません。", "prefix 和 sum(x, y) は図の操作にありません。"],
    }),
    A.batch(APriorityModels, {
      id: "segtree_2d", title: "二次元Segtree", keywords: "二次元セグ木 2D 長方形", menuGroup: "二次元・多次元", doc: docs("segtree_2d"), source: code("segtree_2d"),
      figure: "priority", gridTitle: "各点の値（行 x、列 y）", rowLabel: r => `x=${r}`, colLabel: c => `y=${c}`, fields: [grid2, gridW], toModel: withPoints,
      addHint: "長方形は [l, r) × [d, u) です。上端は含みません。",
      ops: {add: {label: "一点加算（get と set で行う）", args: [["x", "行 x"], ["y", "列 y"], ["v", "足す値 v"]]}, prod: {label: "長方形の和", args: rect, query: true, model: "sum"}},
      examples: [
        {name: "基本", input: {h: 4, w: 5, ops: [["add", 1, 2, 7], ["add", 3, 4, 9], ["prod", 0, 0, 3, 4]]}},
        {name: "同じ点に 2 回加算", input: {h: 4, w: 4, ops: [["add", 2, 1, 3], ["add", 2, 1, 4], ["prod", 2, 1, 3, 2]]}},
        {name: "2 の冪でない格子", input: {h: 3, w: 5, ops: [["add", 2, 4, 6], ["add", 0, 0, 1], ["prod", 0, 0, 3, 5], ["prod", 1, 2, 3, 5]]}},
      ],
      points: ["x 方向の各ノードが、y 方向のセグメント木を 1 本ずつ持ちます。", "一点の更新では、x 方向の祖先ごとに y 方向の祖先を再計算します。", "2 方向の集約が一致するため、op には可換性が必要です。"],
      omissions: ["図の add は get と set を組み合わせた使い方です。C++ の API は set と get です。", "図は和だけを扱います。C++ は任意の可換モノイドを受け取ります。", "長方形の和は結果だけを表示し、使った x ノードと行ごとの集約は示しません。", "行数が 1 以下のときは、更新の途中の手順を表示しません。"],
    }),
    A.batch(AdvancedModels, {
      id: "beats", title: "Segment Tree Beats", keywords: "chmin chmax 区間最小 区間最大 beats", menuGroup: "作用とモノイド", doc: docs("segment_tree_beats"), source: code("segment_tree_beats"),
      valuesTitle: "配列 a（強調はいま見ている区間）", tableTitle: "いま見ているノードの集約",
      fields: [{key: "a", label: "初期値（空白区切り）", hint: "−1000000000〜1000000000 の整数を 0〜16 個。", type: "numbers"}], addHint: `${HALF_OPEN} x は −1000〜1000 です。`,
      ops: {range_chmin: {label: "区間 chmin", args: [L, R, ["x", "上限 x"]], model: "chmin"}, range_chmax: {label: "区間 chmax", args: [L, R, ["x", "下限 x"]], model: "chmax"},
        range_add: {label: "区間加算", args: [L, R, ["x", "足す値 x"]], model: "add"}},
      examples: [
        {name: "基本", input: {a: [8, 3, 7, 1, 9, 4], ops: [["range_chmin", 0, 6, 6], ["range_add", 1, 5, 2], ["range_chmax", 2, 6, 5]]}},
        {name: "最大 ≤ x なら打ち切る", input: {a: [8, 3, 7, 1, 9, 4], ops: [["range_chmin", 0, 3, 8], ["range_chmin", 0, 6, 100]]}},
        {name: "x が第 2 最大と等しいと子へ降りる", input: {a: [5, 5, 3, 3], ops: [["range_chmin", 0, 4, 3]]}},
        {name: "chmax と負の加算", input: {a: [1, 6, 2, 8, 3], ops: [["range_chmax", 0, 5, 4], ["range_add", 0, 5, -2], ["range_chmin", 1, 4, 3]]}},
      ],
      resultLabels: {result: "最後の配列"},
      points: ["各ノードは最大・第 2 最大・最小・第 2 最小と、その個数を持ちます。", "chmin は「第 2 最大 < x < 最大」なら最大値だけをまとめて変えます。", "最大 ≤ x のノードは何もせずに打ち切ります。"],
      omissions: ["図は配列を直接書き換え、遅延 add と、親から渡す上限・下限の push を表示しません。", "最大 ≤ x（chmin）や最小 ≥ x（chmax）で打ち切るノードは図に出ません。", "range_sum・range_min・range_max・get の問い合わせは図になく、最後に配列全体を示します。", "図は x を −1000〜1000、要素を 16 個までに限ります。C++ は絶対値が 2^60 未満の値を扱います。", "表の「最大個数」は chmax でも最大の個数です。chmax で使うのは最小の個数です。"],
    }),
    A.batch(BModels, {
      id: "sparse_dynamic_segtree", title: "Sparse Dynamic Segtree", keywords: "動的セグ木 疎 経路", menuGroup: "動的・永続・巻き戻し", doc: docs("sparse_dynamic_segtree"), source: code("sparse_dynamic_segtree"),
      graphTitle: "作った節点（番号:値）", gridTitle: "配列 a（作っていない位置は 0）", gridName: "a",
      fields: [{key: "n", label: "添字の範囲 n", hint: "0〜128 の整数。添字は [0, n)。", type: "number"}], addHint: HALF_OPEN,
      ops: {set: {label: "一点代入", args: [P, X]}, prod: {label: "区間の和", args: [L, R], query: true, model: "sum"}},
      examples: [
        {name: "基本", input: {n: 32, ops: [["set", 3, 5], ["set", 26, 7], ["prod", 0, 16], ["prod", 0, 32]]}},
        {name: "同じ位置への再代入", input: {n: 32, ops: [["set", 3, 5], ["set", 3, 9], ["set", 2, 1], ["prod", 2, 4]]}},
        {name: "空区間の和は 0", input: {n: 16, ops: [["set", 0, 4], ["prod", 5, 5], ["prod", 0, 16]]}},
      ],
      points: ["set は根から葉までの経路の節点だけを作ります。", "作っていない節点は単位元 e() とみなし、問い合わせでは節点を作りません。", "K 回の set で節点は O(K log n) 個なので、n が巨大でも使えます。"],
      omissions: ["図の n は 0〜128 です。C++ は n を long long で受け取り、2^40 のような広い座標を扱えます。", "図は 2 の冪に切り上げた完全二分木の番号で描きます。C++ は [0, n) を中点で分け、切り上げをしないので、n が 2 の冪でないと作る節点が異なります。", "C++ は set のたびに根から葉までの節点を新しく作ります（経路コピー）。図はその場で書き換えます。", "表の「履歴長」は図の都合の列で、C++ には対応するものがありません。", "get・all_prod・node_count と merge・split は図の操作にありません。"],
    }),
    A.batch(BModels, {
      id: "rollback_segtree", title: "Rollback Segtree", keywords: "巻き戻し undo スナップショット", menuGroup: "動的・永続・巻き戻し", doc: docs("rollback_segtree"), source: code("rollback_segtree"),
      graphTitle: "節点（番号:値）", gridTitle: "配列 a", gridName: "a",
      fields: [{key: "values", label: "初期値（空白区切り）", hint: "−1000000〜1000000 の整数を 0〜64 個。", type: "numbers"}], addHint: HALF_OPEN,
      ops: {set: {label: "一点代入", args: [P, X]}, prod: {label: "区間の和", args: [L, R], query: true, model: "sum"},
        snapshot: {label: "いまの履歴長を保存", args: []}, rollback: {label: "保存した時点へ戻す", args: [["i", "何番目の snapshot か i（0 から）"]]}},
      examples: [
        {name: "基本", input: {values: [1, 2, 3, 4], ops: [["snapshot"], ["set", 1, 8], ["prod", 0, 3], ["rollback", 0], ["prod", 0, 4]]}},
        {name: "2 つの snapshot へ順に戻す", input: {values: [1, 2, 3, 4], ops: [["snapshot"], ["set", 0, 10], ["snapshot"], ["set", 3, -4], ["prod", 0, 4], ["rollback", 1], ["prod", 0, 4], ["rollback", 0], ["prod", 0, 4]]}},
        {name: "問い合わせは履歴を増やさない", input: {values: [5, 5, 5], ops: [["snapshot"], ["prod", 0, 3], ["prod", 1, 2], ["rollback", 0], ["set", 2, 0], ["prod", 0, 3]]}},
      ],
      points: ["set は、葉から根までの各節点の古い値をスタックに積みます。", "snapshot は履歴長を覚えるだけで、rollback はそこまで取り出して戻します。", "巻き戻したあとに set すると、それより後の snapshot は使えません。"],
      omissions: ["図は整数の和だけを扱います。C++ は任意のモノイドを受け取ります。", "図の rollback は「何番目の snapshot か」（0 から）で指定します。C++ の snapshot() は履歴長を返し、その値を rollback に渡します。", "get・all_prod は図の操作にありません。"],
    }),
    A.batch(BModels, {
      id: "persistent_lazy_segtree", title: "Persistent Lazy Segtree", keywords: "永続 遅延 版 区間作用", menuGroup: "動的・永続・巻き戻し", doc: docs("persistent_lazy_segtree"), source: code("persistent_lazy_segtree"),
      graphTitle: "いまの版から見える節点（和）", gridTitle: "版と根の節点", gridName: "版",
      fields: [{key: "values", label: "初期値（空白区切り）", hint: "−1000000〜1000000 の整数を 0〜24 個。", type: "numbers"}],
      addHint: "版 v は 0 が初期版で、apply のたびに 1 つ増えます。区間は [l, r) です。",
      ops: {apply: {label: "区間に作用して新しい版を作る", args: [["v", "元の版 v"], L, R, ["a", "倍率 a（−4〜4）"], ["b", "加算 b（−20〜20）"]]},
        prod: {label: "版 v の区間の和", args: [["v", "版 v"], L, R], query: true, model: "sum"}},
      examples: [
        {name: "初期版から 2 つに分岐", input: {values: [1, 2, 3, 4], ops: [["apply", 0, 0, 3, 2, 1], ["apply", 0, 1, 4, 0, 5], ["prod", 1, 0, 4], ["prod", 2, 0, 4]]}},
        {name: "版を重ねて古い版も問い合わせる", input: {values: [1, 2, 3, 4, 5], ops: [["apply", 0, 1, 4, 1, 3], ["apply", 1, 0, 2, 2, 0], ["prod", 0, 0, 5], ["prod", 1, 0, 5], ["prod", 2, 0, 5], ["prod", 2, 1, 3]]}},
        {name: "空区間の apply は同じ根", input: {values: [1, 2, 3], ops: [["apply", 0, 1, 1, 3, 3], ["prod", 1, 0, 3]]}},
      ],
      resultLabels: {totals: "各版の全体の和", nodeCount: "作った節点の数"},
      points: ["apply は新しい根を返し、元の版の節点は 1 つも変えません。", "一部だけ重なる節点では、子に保留を作用させた複製を作ります。", "問い合わせは節点を作らず、祖先の保留を合成しながら答えます。"],
      omissions: ["図は区間の和とアフィン作用 x → a·x + b だけを扱います。C++ は任意の S・F を受け取ります。", "図は版を v0, v1, … の番号で指定します。C++ の apply は新しい根の節点番号を返し、その番号を prod・apply に渡します。", "問い合わせで祖先の保留を合成する途中は表示しません。答えは右の「結果」に出ます。", "図は途中の値が ±2^53 を超える入力を受け付けません。C++ では S の型の範囲に従います。", "get は図の操作にありません。"],
    }),
    A.batch(BModels, {
      id: "sortable_segtree", title: "Sortable Segtree", keywords: "区間ソート 並べ替え", menuGroup: "列の並べ替え・頻度", doc: docs("sortable_segtree"), source: code("sortable_segtree"),
      gridTitle: "列（上が key、下が値）", grid2d: true, rowLabel: r => ["key", "値"][r] ?? r, gridName: "列", tableTitle: "run（同じ向きに並んだかたまり）",
      fields: [{key: "keys", label: "key（相異なる 0 以上の整数）", hint: "相異なる 0 以上の整数を 0〜24 個。値と同じ個数。", type: "numbers"},
        {key: "values", label: "値", hint: "−1000000〜1000000 の整数を key と同じ個数。", type: "numbers"}],
      addHint: "sort の desc は 1 で降順、0 で昇順です。区間は [l, r) です。",
      ops: {sort: {label: "区間を key 順に並べ替え", args: [L, R, ["desc", "降順なら 1"]]}, prod: {label: "値の区間和", args: [L, R], query: true, model: "sum"},
        set: {label: "一点の key と値を変更", args: [P, ["key", "新しい key"], ["value", "新しい値"]]}},
      examples: [
        {name: "基本", input: {keys: [4, 1, 3, 0, 2], values: [10, 20, 30, 40, 50], ops: [["sort", 0, 5, 0], ["prod", 0, 3], ["sort", 1, 5, 1], ["set", 2, 7, 60], ["prod", 1, 4]]}},
        {name: "降順の run の一部を昇順に", input: {keys: [5, 2, 8, 1, 9, 3], values: [1, 2, 3, 4, 5, 6], ops: [["sort", 0, 6, 1], ["prod", 1, 3], ["sort", 2, 5, 0], ["prod", 0, 6]]}},
        {name: "set で key を変えてから sort", input: {keys: [3, 1, 2], values: [30, 10, 20], ops: [["set", 0, 0, 5], ["sort", 0, 3, 0], ["prod", 0, 1]]}},
      ],
      resultLabels: {items: "最後の列（key, 値）"},
      points: ["sort は区間の境界で run を切り、中の run を 1 つにまとめます（meld）。", "各 run は key の値域の木で、昇順と降順の両方向の積を持ちます。", "列の順の集約は、run の先頭位置に積を置いた外側の Segtree で取ります。"],
      omissions: ["図は値の整数和だけを扱うので、順方向と逆方向の積が常に一致します。C++ は非可換なモノイドも受け取り、降順の run では逆方向の積を使います。", "run の中の値域の木は描かず、key を並べた列として表示します。split と meld の節点操作は省きます。", "図には key の上限（universe）がありません。C++ は [0, universe) の相異なる int を key に要求します。", "get(p) は図の操作にありません。"],
    }),
    A.batch(BModels, {
      id: "range_tree", title: "Range Tree", keywords: "領域木 二次元 長方形", menuGroup: "二次元・多次元", doc: docs("range_tree"), source: code("range_tree"),
      gridTitle: "点の重み（点 ID 順）", colLabel: i => `点${i}`, gridName: "重み", tableTitle: "x の節点ごとの y 座標と Fenwick Tree",
      fields: [{key: "points", label: "点（1 行に x y）", hint: "0〜32 個。座標は −50〜50 の整数。同じ座標でも別の点で、ID は入力順（0 から）。", type: "rows"}],
      addHint: "矩形は [left, right) × [down, up) です。上端は含みません。",
      ops: {add: {label: "重みに加算", args: [["id", "点の ID"], ["delta", "足す値"]]}, set: {label: "重みを代入", args: [["id", "点の ID"], ["value", "新しい重み"]]},
        sum: {label: "矩形の和", args: [["left", "x の下端"], ["down", "y の下端"], ["right", "x の上端（含まない）"], ["up", "y の上端（含まない）"]], query: true}},
      examples: [
        {name: "基本（同じ座標の別の点）", input: {points: [[1, 2], [3, 4], [1, 2], [5, 1]], ops: [["add", 0, 7], ["add", 2, 3], ["add", 1, 5], ["sum", 0, 0, 4, 5]]}},
        {name: "set で上書き、逆向きの矩形は 0", input: {points: [[0, 0], [2, 3], [4, 1], [2, 3]], ops: [["add", 1, 5], ["add", 3, 2], ["set", 1, 1], ["sum", 2, 0, 3, 4], ["sum", 3, 3, 1, 5]]}},
        {name: "負の座標と全体の和", input: {points: [[-3, -2], [0, 5], [7, -1]], ops: [["add", 0, 4], ["add", 1, 6], ["add", 2, 8], ["sum", -5, -5, 1, 0], ["sum", -100, -100, 100, 100]]}},
      ],
      resultLabels: {weights: "最後の重み"},
      points: ["x 順のセグメント木の各節点に、y 座標の列と Fenwick Tree を置きます。", "点の座標は構築時に決め、重みだけを add・set で変えます。", "矩形の和は、x 方向の各節点で y の prefix 和の差を足して求めます。"],
      omissions: ["図の座標は −50〜50 の整数、重みは整数です。C++ は座標と重みの型を受け取り、重みは加法について可換群なら使えます。", "同じ x 座標の点は入力順に並べて表示します。C++ は std::sort なので並びが異なる場合があります（答えは同じです）。", "get(id) は図の操作にありません。"],
    }),
    A.batch(BModels, {
      id: "segtree_fractional_cascading", resultLabels: {result: "個数"}, title: "Segtree with Fractional Cascading", keywords: "マージソート木 merge sort tree 個数", menuGroup: "列の並べ替え・頻度", doc: docs("segtree_fractional_cascading"), source: code("segtree_fractional_cascading"),
      gridTitle: "この節点の列（上）と、左の子から来た個数の prefix（下）", grid2d: true, rowLabel: r => ["列", "left"][r] ?? r, gridName: "節点",
      fields: [{key: "values", label: "配列（空白区切り）", hint: "−1000000〜1000000 の整数を 0〜32 個。", type: "numbers"},
        {key: "query", label: "問い合わせ l r lower upper", hint: "位置 [l, r) にある、lower 以上 upper 未満の値を数えます。", type: "numbers"}],
      examples: [
        {name: "基本", input: {values: [4, 1, 7, 2, 4, 6, 3, 8], query: [1, 7, 2, 6]}},
        {name: "重複した値も数える", input: {values: [4, 1, 4, 2], query: [0, 4, 2, 5]}},
        {name: "n が 2 の冪でない", input: {values: [5, 3, 5, 1, 2], query: [0, 5, 2, 6]}},
        {name: "値の範囲が空なら 0", input: {values: [5, 3, 5, 1, 2], query: [1, 5, 5, 5]}},
      ],
      points: ["各節点は子の列を安定に併合し、左の子から来た個数の prefix を持ちます。", "二分探索は根で 1 回だけ行い、子へは left[i] と i − left[i] で位置を写します。", "完全に含まれる節点では、写した 2 つの位置の差がそのまま個数です。"],
      omissions: ["図は整数だけを扱います。C++ は < で比べられる型 T を受け取ります。", "一部だけ重なる節点で位置を子へ写す途中は表示せず、完全に含まれる節点と個数だけを表示します。", "根での位置は、二分探索の代わりに要素を数えて求めます（結果は lower_bound と同じです）。", "図は 1 回の問い合わせだけを扱います。"],
    }),
    A.batch(BModels, {
      id: "dual_segtree_2d", title: "2D Dual Segtree", keywords: "二次元 双対 長方形", menuGroup: "二次元・多次元", doc: docs("dual_segtree_2d"), source: code("dual_segtree_2d"),
      gridTitle: "加算 tag（行が x の節点、列が y の節点）", grid2d: true, rowLabel: r => `x${r}`, colLabel: c => `y${c}`, gridName: "tag", tableTitle: "tag を持つ節点の組",
      fields: [{key: "height", label: "行数 H", hint: "0〜8 の整数。", type: "number"}, {key: "width", label: "列数 W", hint: "0〜8 の整数。", type: "number"}],
      addHint: "矩形は行 [top, bottom) × 列 [left, right) です。",
      ops: {apply: {label: "矩形に加算", args: [["top", "上端の行"], ["bottom", "下端の行（含まない）"], ["left", "左端の列"], ["right", "右端の列（含まない）"], ["value", "足す値"]], model: "add"},
        get: {label: "一点の作用を取得", args: [["row", "行"], ["column", "列"]], query: true}},
      examples: [
        {name: "基本", input: {height: 4, width: 5, ops: [["apply", 0, 3, 1, 5, 4], ["apply", 1, 4, 2, 4, -1], ["get", 2, 3], ["get", 3, 0]]}},
        {name: "全面と一部の加算が重なる", input: {height: 3, width: 4, ops: [["apply", 0, 3, 0, 4, 2], ["apply", 0, 2, 1, 4, 5], ["get", 1, 2], ["get", 2, 0]]}},
        {name: "空の矩形は何も変えない", input: {height: 4, width: 4, ops: [["apply", 2, 2, 0, 4, 9], ["apply", 1, 3, 3, 3, 9], ["get", 2, 3]]}},
      ],
      points: ["行の区間を x の節点に分け、各 x 節点で列の区間を y の節点に分けます。", "apply は O(log H · log W) 個の節点の組に tag を合成します。", "get は x と y の祖先のすべての組の tag を合成します。"],
      omissions: ["図は可換な整数の加算だけを扱います。C++ は可換モノイド (F, composition, id) を受け取ります。", "get でたどる祖先の組とその合計は表示せず、答えは右の「結果」に出ます。", "行数・列数はそれぞれ 0〜8 です。"],
    }),
    A.trace(DataStructureExtensionsModel, {
      id: "point_set_range_frequency", title: "Point Set Range Frequency", keywords: "頻度 出現回数 個数", menuGroup: "列の並べ替え・頻度", doc: docs("point_set_range_frequency"), source: code("point_set_range_frequency"),
      opsKey: "operations", fields: [{key: "values", label: "初期値（空白区切り）", hint: "−1000000〜1000000 の整数を 0〜32 個。操作は 40 個まで。", type: "numbers"}], addHint: HALF_OPEN,
      ops: {set: {label: "一点代入", args: [P, ["x", "新しい値 x"]]}, frequency: {label: "区間内の値の個数", args: [L, R, ["x", "数える値 x"]], query: true, model: "count"}},
      examples: [
        {name: "基本", input: {values: [2, 1, 2, 3], operations: [["frequency", 0, 4, 2], ["set", 1, 2], ["set", 3, 100], ["frequency", 0, 3, 2]]}},
        {name: "新しい値へ代入してから数える", input: {values: [5, 5, 1, 5, 2], operations: [["frequency", 1, 4, 5], ["set", 2, 7], ["set", 3, 7], ["frequency", 0, 5, 7], ["frequency", 0, 5, 5]]}},
        {name: "空区間は 0", input: {values: [3, 3, 3], operations: [["frequency", 1, 1, 3], ["frequency", 0, 3, 3]]}},
        {name: "同じ値への set は何もしない", input: {values: [4, 4, 1], operations: [["set", 0, 4], ["set", 2, 4], ["frequency", 0, 3, 4]]}},
      ],
      points: ["各節点は、担当する区間の「値 → 個数」の map を持ちます。", "set は葉から根までの map で、古い値を 1 減らし新しい値を 1 増やします。", "frequency は [l, r) を節点に分け、各 map の個数を足します。"],
      omissions: ["図は整数と通常の大小比較だけを扱います。C++ は比較器 Compare で同じ値かを決め、任意の型 T を受け取ります。", "各節点の頻度表は配列から数え直して表示し、std::map の木の中身は描きません。", "構築直後の頻度表は表示せず、最初の操作から始めます。", "get(p) は図の操作にありません。"],
    }),
    A.trace(DataStructureExtensionsModel, {
      id: "dynamic_segtree_merge_split", title: "Dynamic Segtree merge/split", keywords: "併合 分割 マージ", menuGroup: "動的・永続・巻き戻し", doc: docs("dynamic_segtree_merge_split"), source: code("dynamic_segtree"),
      opsKey: "operations", fields: [{key: "size", label: "座標の範囲 n", hint: "0〜32 の整数。座標は [0, n)。操作は 40 個まで。", type: "number"}],
      addHint: "版 v は 0 が空の初期版です。操作のたびに新しい版が末尾に増えます（split は 2 つ）。",
      ops: {set: {label: "一点代入（新しい版）", args: [["v", "元の版 v"], P, X]}, split: {label: "位置 p で 2 つの版に分ける", args: [["v", "元の版 v"], ["p", "分ける位置 p"]]},
        merge: {label: "2 つの版を併合（新しい版）", args: [["v", "版 v"], ["w", "版 w"]]}},
      examples: [
        {name: "基本", input: {size: 10, operations: [["set", 0, 2, 5], ["set", 1, 8, 7], ["split", 2, 5], ["set", 3, 2, 9], ["merge", 5, 4]]}},
        {name: "同じ座標を併合すると値を足す", input: {size: 8, operations: [["set", 0, 3, 4], ["set", 0, 3, 10], ["set", 1, 6, 1], ["merge", 3, 2]]}},
        {name: "端で分けると片側が空", input: {size: 6, operations: [["set", 0, 0, 1], ["set", 1, 5, 2], ["split", 2, 0], ["split", 2, 6]]}},
      ],
      resultLabels: {totals: "各版の全体の和"},
      points: ["split は座標を詰めず、同じ座標の範囲のまま [0, p) と [p, n) の 2 本に分けます。", "両方にある座標だけ値を結合し、片方だけの点はそのまま移します。", "節点は書き換えずに共有するので、元の版は後の操作の影響を受けません。"],
      omissions: ["図は木の節点を描かず、各版の「座標 → 値」と全体の和だけを表示します。", "重なった点の結合は和に固定しています。C++ の merge・merged は任意の結合関数を受け取ります。", "図の merge・split は元の版を残します（C++ の merged・split_copy に当たります）。C++ の merge は相手を空にし、split は自身を左側に変えます。", "図の n は 0〜32 です。prod・get は図の操作にありません。"],
    }),
    A.trace(DataStructureExtensionsModel, {
      id: "segment_tree_cover", title: "Segment Tree Cover", keywords: "区間の分解 標準ノード", menuGroup: "基本", doc: docs("segment_tree_cover"), source: code("segment_tree_cover"),
      fields: [{key: "size", label: "要素数 n", hint: "0〜32 の整数。", type: "number"}, {key: "left", label: "左端 l", hint: "0〜n の整数。", type: "number"},
        {key: "right", label: "右端 r（含まない）", hint: "l〜n の整数。", type: "number"}],
      examples: [
        {name: "基本", input: {size: 8, left: 1, right: 7}},
        {name: "埋め草がある木で全体を分ける", input: {size: 5, left: 0, right: 5}},
        {name: "1 点の区間は葉 1 つ", input: {size: 6, left: 5, right: 6}},
        {name: "空区間は分解も空", input: {size: 8, left: 3, right: 3}},
      ],
      resultLabels: {nodes: "選んだ節点", intervals: "それぞれの区間"},
      points: ["根は 1、節点 k の子は 2k と 2k + 1、葉は base + p です。", "選ぶ節点は互いに重ならず、左から右の順に並びます。", "埋め草を含む節点の区間は [0, n) に切り詰めて表します。"],
      omissions: ["図は 1 つの区間の分解だけを扱います。C++ は for_each で同じ順に関数を呼び、leaf(p)・node_capacity() もあります。", "n は 0〜32 です。C++ は 0 以上の int を扱います。"],
    }),
    A.trace(FoundationStructuresModel, {
      id: "monoid_catalog", resultLabels: {a: "合成した a", b: "合成した b", atX: "x での値", value: "値", count: "個数", sum: "全体の和", best: "最大部分和", length: "長さ", matrix: "積の行列", hash: "hash", power: "base の累乗"}, title: "Monoidの集約", keywords: "モノイド 最大部分配列 行列 アフィン ハッシュ", menuGroup: "作用とモノイド", doc: docs("monoid_catalog"), source: code("monoid_catalog"),
      cardsTitle: "いまの集約値",
      fields: [{key: "kind", label: "モノイドの種類", type: "choice", options: [["min", "min（最小と個数）"], ["max", "max（最大と個数）"], ["subarray", "最大部分配列"], ["matrix", "2×2 行列の積"], ["affine", "アフィン関数の合成"], ["fractional", "一次分数関数の合成"], ["hash", "列の hash"]]},
        {key: "values", label: "結合する値（1 行に 1 つ、左から順）", hint: "0〜20 個。affine は「a b」、matrix・fractional は「a b c d」を 1 行に書きます。ほかは整数を 1 つずつ。", type: "lines"},
        {key: "x", label: "評価する点 x", hint: "affine と fractional で使います。fractional で空欄にすると無限遠点です。", type: "string", empty: null}],
      examples: [
        {name: "アフィン関数を順に合成", input: {kind: "affine", values: [["2", "1"], ["3", "4"]], x: "5"}},
        {name: "min と個数", input: {kind: "min", values: ["3", "1", "1"]}},
        {name: "空でない最大部分配列", input: {kind: "subarray", values: ["-3", "5", "-1", "4", "-6"]}},
        {name: "無限遠点を逆数に通してから +2", input: {kind: "fractional", values: [["0", "1", "1", "0"], ["1", "2", "0", "1"]], x: null}},
      ],
      points: ["区間の積は左から右へ結合し、非可換な演算では順序で答えが変わります。", "affine と一次分数の op(f, g) は f を先に、g を後に適用します。", "単位元は空区間に当たり、個数 0 や長さ 0 で空を区別します。"],
      omissions: ["図は値を左から 1 つずつ結合するだけで、Segtree の節点ごとの結合は描きません。", "行列は 2×2、行列・affine・一次分数・hash は法 101、hash の base は 7 に固定しています。C++ は型引数で選べます。", "最大部分配列は空を許さない版だけを扱います。", "min・max・最大部分配列は多倍長で計算し、C++ の固定幅整数の overflow は再現しません。", "range_actions.hpp の作用付きモノイドは図にありません（「Add/Assign/Affineと区間和モノイド」を見てください）。"],
    }),
    A.trace(FoundationStructuresModel, {
      id: "polynomial_add_sum", title: "多項式加算と区間和", keywords: "等差数列 多項式 区間加算", menuGroup: "作用とモノイド", doc: docs("polynomial_add_sum"), source: code("polynomial_add_sum"),
      cardsTitle: "値",
      fields: [{key: "values", label: "初期値（空白区切り）", hint: "64bit 符号付き整数を 0〜20 個。", type: "strings"},
        {key: "coefficients", label: "係数（低次から、空白区切り）", hint: "1〜6 個。k 番目が x^k の係数で、x は配列の添字そのものです。", type: "strings"},
        {key: "l", label: "左端 l", hint: "0〜n の整数。", type: "number"}, {key: "r", label: "右端 r（含まない）", hint: "l〜n の整数。", type: "number"}],
      examples: [
        {name: "i² を足す", input: {values: ["1", "2", "3", "4"], coefficients: ["0", "0", "1"], l: 0, r: 4}},
        {name: "等差数列 3, 5, 7 を足す", input: {values: ["1", "2", "3", "4"], coefficients: ["1", "2"], l: 1, r: 4}},
        {name: "定数を足す", input: {values: ["5", "-2", "7"], coefficients: ["10"], l: 1, r: 3}},
      ],
      resultLabels: {values: "足したあとの配列", sum: "全体の和"},
      points: ["各節点は、区間内の添字 x について x^k の和（moment）を持ちます。", "和の増分は Σ 係数[k] × moment[k] で、moment 自体は変わりません。", "係数 {first − step·l, step} で、l から始まる等差数列を足せます。"],
      omissions: ["図は 1 回の区間加算を配列で直接計算し、Lazy Segtree の節点と作用の合成は描きません。", "値は多倍長で計算し、C++ の固定幅整数の overflow は再現しません。", "次数は 0〜5、要素は 20 個までです。C++ の次数はコンパイル時の定数です。"],
    }),
    A.trace(DataStructureAdvancedModel, {
      id: "kinetic_segtree", resultNames: ["next_event（時刻 0 の木）", "時刻 t の最小の添字", "その値"], title: "Kinetic Segment Tree", keywords: "一次関数 時刻 最小 KST", menuGroup: "作用とモノイド", doc: docs("kinetic_segtree"), source: code("kinetic_segtree"),
      fields: [{key: "lines", label: "一次関数（1 行に a b、値は a·t + b）", hint: "−1000000〜1000000 の整数の組を 1〜60 個。", type: "rows"},
        {key: "time", label: "進める時刻 t", hint: "0〜1000 の整数。", type: "number"}],
      examples: [
        {name: "基本", input: {lines: [[1, 0], [-1, 10]], time: 6}},
        {name: "同じ値なら添字の小さい方", input: {lines: [[1, 0], [-1, 10]], time: 5}},
        {name: "内部の節点だけ勝者が入れ替わる", input: {lines: [[0, 0], [2, 1], [1, 2]], time: 3}},
        {name: "逆転が起きない", input: {lines: [[1, 0], [2, 5]], time: 10}},
      ],
      points: ["各節点は勝者（最小の関数）と、勝者が入れ替わる最初の整数時刻を持ちます。", "時刻を進めると、期限の切れた節点だけを計算し直します。", "値が同じなら、添字の小さい関数が勝ちます。"],
      omissions: ["図はすべての関数の値を直接比べて勝者を求め、トーナメント木と各節点の期限（certificate）を描きません。", "時刻は 1 回だけ進めます。set(p, line)・区間の最小値は図の操作にありません。", "next_event は時刻 0 で作った木の値だけを出します。"],
    }),
    A.trace(DataStructureAdvancedModel, {
      id: "division_segment_tree_beats", resultNames: ["全体の和", "最小", "最大"], title: "Floor Division Segment Tree Beats", keywords: "切り捨て除算 区間除算 beats", menuGroup: "作用とモノイド", doc: docs("division_segment_tree_beats"), source: code("division_segment_tree_beats"),
      fields: [{key: "values", label: "初期値（空白区切り）", hint: "0〜1000000 の整数を 0〜60 個。", type: "numbers"}], addHint: HALF_OPEN,
      ops: {range_divide: {label: "区間を x で割る（切り捨て）", args: [L, R, ["x", "割る数 x（1 以上）"]], model: "divide"},
        range_add: {label: "区間加算", args: [L, R, ["x", "足す値 x（0 以上）"]], model: "add"}, range_assign: {label: "区間代入", args: [L, R, ["x", "代入する値 x（0 以上）"]], model: "assign"}},
      examples: [
        {name: "基本", input: {values: [10, 21, 32, 43], ops: [["range_divide", 0, 4, 3], ["range_add", 1, 3, 2]]}},
        {name: "商がそろうので代入になる", input: {values: [6, 7, 8, 9], ops: [["range_divide", 0, 4, 5]]}},
        {name: "減る量がそろうので加算になる", input: {values: [1, 2, 2, 1], ops: [["range_divide", 0, 4, 2]]}},
        {name: "代入と加算のあとに割る", input: {values: [0, 5, 9, 12], ops: [["range_assign", 1, 3, 7], ["range_add", 0, 4, 1], ["range_divide", 0, 4, 3]]}},
      ],
      points: ["節点の最小と最大の商が同じなら、その節点は代入にできます。", "最小と最大の減る量が同じなら、一様な加算にできます。", "どちらも成り立たない節点だけ子へ降ります。"],
      omissions: ["図は列を直接書き換え、節点の木と、遅延の押し下げ（push）を描きません。判定に使う最小・最大は、その節点の区間の値から求めます。", "一部だけ重なる節点を通る手順は省き、完全に含まれる節点の判定だけを表示します。", "x = 1 や空区間のとき、C++ は何もせずに戻ります。図はそのことを 1 手順で示します。", "区間和・最小・最大は、最後に列全体についてだけ出します。空の列では C++ と同じく、最小に LLONG_MAX、最大に 0 を出します。"],
    }),
    A.trace(DataStructureAdvancedModel, {
      id: "dynamic_wavelet_matrix", valuesTitle: "いまの列（強調は問い合わせで数えた区間）", tableTitle: "段ごとの安定分割", title: "Dynamic Wavelet Matrix", keywords: "ウェーブレット 動的 k番目", menuGroup: "列の並べ替え・頻度", doc: docs("dynamic_wavelet_matrix"), source: code("dynamic_wavelet_matrix"),
      fields: [{key: "values", label: "初期の列（空白区切り）", hint: "0〜2^B − 1 の整数を 0〜60 個。", type: "numbers"}, {key: "bits", label: "bit 幅 B", hint: "1〜20 の整数。", type: "number"}],
      addHint: HALF_OPEN,
      ops: {insert: {label: "挿入", args: [["p", "位置 p（0〜n）"], X]}, set: {label: "一点代入", args: [P, X]}, erase: {label: "削除（消した値を答える）", args: [P], query: true},
        rank: {label: "先頭から end 未満にある x の個数", args: [X, ["end", "右端 end（含まない）"]], query: true},
        select: {label: "x の k 番目の位置（なければ −1）", args: [X, ["k", "k（0 から）"]], query: true},
        kth_smallest: {label: "区間で k 番目に小さい値", args: [L, R, ["k", "k（0 から）"]], query: true, model: "kth"},
        range_freq: {label: "区間内で [lower, upper) にある値の個数", args: [L, R, ["lower", "下限 lower"], ["upper", "上限 upper（含まない）"]], query: true, model: "freq"}},
      examples: [
        {name: "基本", input: {values: [5, 1, 4, 1], bits: 3, ops: [["insert", 2, 7], ["set", 0, 2], ["rank", 1, 5], ["kth_smallest", 0, 5, 2], ["select", 1, 1], ["erase", 2], ["range_freq", 0, 4, 1, 4]]}},
        {name: "先頭・末尾への挿入と削除", input: {values: [0, 3, 1], bits: 2, ops: [["insert", 3, 2], ["insert", 0, 3], ["erase", 2], ["kth_smallest", 0, 4, 0], ["range_freq", 0, 4, 2, 4]]}},
        {name: "見つからないときの答え", input: {values: [6, 2, 6], bits: 3, ops: [["set", 1, 5], ["select", 6, 2], ["kth_smallest", 1, 2, 1], ["rank", 2, 3]]}},
      ],
      points: ["上の bit から順に、0 の要素を前、1 の要素を後ろへ安定に分けます。", "各段が動的な bit 列なので、途中への挿入・削除も O(B log n) です。", "区間 [l, r) は、各段の rank で次の段の区間へ写します。"],
      omissions: ["図の bit 幅は 1〜20 です。C++ は 1〜64 の uint64 を扱います。", "更新のたびに全段の分け方を作り直して表示します。C++ は各段の bit 列に 1 bit を挿入・削除し、rank で次の段の位置を求めます。", "各段の表に値そのものを並べています。C++ の各段が持つのは bit 列と 0 の個数だけです。", "rank・select・kth_smallest・range_freq は配列を直接数えて答え、数えた区間を強調します。段をたどる手順は表示せず、表には最下段（bit 0）を出します。"],
    }),
    A.trace(DataStructureAdvancedModel, {
      id: "dynamic_nearest_neighbor", resultNames: ["1 回目の最近傍の ID", "2 回目の最近傍の ID", "2 回目の二乗距離"], title: "Dynamic Multidimensional Nearest Neighbor", keywords: "最近傍 KD-tree kd木", menuGroup: "二次元・多次元", doc: docs("dynamic_nearest_neighbor"), source: code("dynamic_nearest_neighbor"),
      fields: [{key: "points", label: "初期の点（1 行に座標）", hint: "1〜60 個。次元は 1〜10 でそろえます。ID は入力順（0 から）。", type: "rows"},
        {key: "query", label: "1 回目の検索点", hint: "点と同じ次元の整数座標。", type: "numbers"},
        {key: "moveId", label: "動かす点の ID", hint: "0〜点の数 − 1。", type: "number"}, {key: "moveTo", label: "動かした先の座標", hint: "点と同じ次元。", type: "numbers"},
        {key: "erase", label: "消す点の ID", hint: "移動のあとに消します。", type: "number"}, {key: "query2", label: "2 回目の検索点", hint: "移動と削除のあとに検索します。", type: "numbers"}],
      toModel: input => ({points: input.points, query: input.query, move: [input.moveId, input.moveTo], erase: input.erase, query2: input.query2}),
      examples: [
        {name: "基本", input: {points: [[0, 0, 0], [3, 0, 0]], query: [2, 0, 0], moveId: 0, moveTo: [2, 0, 0], erase: 1, query2: [2, 1, 0]}},
        {name: "同じ距離なら小さい ID", input: {points: [[0, 0], [2, 0], [1, 5]], query: [1, 0], moveId: 2, moveTo: [1, 1], erase: 0, query2: [1, 0]}},
        {name: "動かした点が最近傍になる", input: {points: [[10], [-4], [7]], query: [0], moveId: 1, moveTo: [9], erase: 2, query2: [8]}},
      ],
      points: ["距離は二乗ユークリッド距離で比べ、同じ距離なら小さい ID を返します。", "move は世代番号を進め、古い座標の記録を無効にします。", "更新はバッファに貯め、約 √M 回ごとに KD-tree を作り直します。"],
      omissions: ["図はすべての点との二乗距離を並べて最小を選びます。C++ は KD-tree の箱で枝刈りし、バッファを約 √M 回ごとに作り直します。", "図の操作は「検索 → 1 点の移動 → 1 点の削除 → 検索」の固定の順です。C++ は insert・erase・move・nearest を任意の順に呼べます。", "点がすべて消えたとき、図は −1 と Infinity を出します。C++ は空の optional を返します。"],
    }),
    A.trace(DataStructureAdvancedModel, {
      id: "fenwick_tree_nd", resultNames: ["prefix 和", "箱の和"], title: "Sparse Multidimensional Fenwick Tree", keywords: "多次元BIT 多次元 包除", menuGroup: "二次元・多次元", doc: docs("fenwick_tree_nd"), source: code("fenwick_tree_nd"),
      fields: [{key: "points", label: "登録する点（1 行に座標）", hint: "1〜60 個。次元は 1〜10 でそろえます。", type: "rows"},
        {key: "weights", label: "各点の重み", hint: "点と同じ個数の整数。", type: "numbers"},
        {key: "upper", label: "prefix 和の上端", hint: "各軸で upper 未満を数えます。", type: "numbers"},
        {key: "lower", label: "箱の下端", hint: "各軸で lower 以上。", type: "numbers"}, {key: "boxUpper", label: "箱の上端", hint: "各軸で boxUpper 未満。", type: "numbers"}],
      examples: [
        {name: "基本", input: {points: [[1, 2, 3], [4, 5, 6]], weights: [7, 11], upper: [5, 6, 7], lower: [0, 0, 0], boxUpper: [3, 4, 5]}},
        {name: "2 次元・同じ座標の点", input: {points: [[1, 1], [1, 1], [3, 2], [0, 4]], weights: [2, 3, -1, 5], upper: [2, 5], lower: [0, 1], boxUpper: [4, 3]}},
        {name: "逆向きの箱は 0", input: {points: [[2], [5], [9]], weights: [1, 10, 100], upper: [6], lower: [7], boxUpper: [3]}},
      ],
      points: ["更新する座標を構築時に登録し、その座標だけで疎な木を作ります。", "第 1 軸の Fenwick の各節点に、残りの次元の Fenwick を入れ子で置きます。", "箱の和は 2^D 個の prefix 和の包除で求めます。"],
      omissions: ["図は箱の中の点を直接数えて和を出します。C++ は 2^D 個の prefix 和を包除します。", "Fenwick の経路は第 1 軸だけを表示し、各節点の中の (D − 1) 次元の木は省きます。", "1 つ目の出力（prefix 和）を求める手順は表示しません。", "図は各点に一度だけ重みを足します。C++ は登録した点への add を何度でも呼べます。"],
    }),
  ];

  // 一覧（visualizations/entries.json）と同じ順：基本 → 動的・永続 → 作用 → 列 → 多次元
  const order = ["基本", "動的・永続・巻き戻し", "作用とモノイド", "列の並べ替え・頻度", "二次元・多次元"];
  const modes = [...coreModes, ...batchModes].sort((a, b) => order.indexOf(a.menuGroup) - order.indexOf(b.menuGroup));
  Viewer.start({folder: "range_query", category: "range_query", categoryName: "区間クエリ", groupId: "data-structures", groupName: "データ構造",
    defaultMode: "fenwick", modes});
})();
