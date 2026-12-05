/* 平衡二分探索木・永続データ構造（ordered_structure）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * set・multiset・map・座標圧縮・圧縮＋BIT の 5 件は model.js（OrderedStructureModel）、
 * 残りの 25 件は variants_model.js（OrderedStructureVariants）の計算モデルを使い、図をこのファイルで描く。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, OrderedStructureModel, OrderedStructureVariants */
(function () {
  "use strict";
  const F = Figures, M = OrderedStructureModel, VM = OrderedStructureVariants, LEGEND = F.LEGEND;
  const docs = name => `../../docs/ordered_structure/${name}.md`, code = name => `../../ordered_structure/${name}.hpp`;
  const X = ["x", "値 x"], K = ["k", "順位 k（0 始まり）"], INCLUSIVE = ["inclusive", "x 自身を含むか（1 なら含む）"];

  // ---- 基本の 5 件（model.js） -----------------------------------------------------
  const keysOf = s => (s.mode === "map" ? s.entries.map(e => e.key) : s.mode === "compression" || s.mode === "statistics" ? s.coordinates : s.values);
  // 変化の欄は C++ の名前で出す
  function coreState(s) {
    if (s.mode === "set" || s.mode === "multiset") return {"中身": s.values.join(" ") || "空", "size()": s.values.length};
    if (s.mode === "map") return Object.fromEntries([["size()", s.entries.length], ...s.entries.map(e => [`m[${e.key}]`, e.value])]);
    if (s.mode === "compression") return {"values_": s.coordinates.join(" ") || "空", "size()": s.coordinates.length};
    return {"frequency_": s.frequency.join(" "), "BIT": s.bit.slice(1).join(" "), "size()": s.total};
  }
  const NOT_FOUND = {set: "end()", multiset: "end()", map: "end()", compression: "nullopt", statistics: "nullopt"};
  function format(id, type, value) {
    if (value === null || value === undefined) return type === "pop_first" || type === "pop_last" ? "nullopt" : NOT_FOUND[id];
    if (type === "assign") return value === "inserted" ? "true（新しく挿入）" : "false（上書き）";
    if (typeof value === "object") return `${value.key} → ${value.value}`;
    return value;
  }
  function request(id, name, args) {
    const [a, b] = args;
    switch (name) {
      case "insert": return id === "map" ? {type: "insert", x: a, value: b} : id === "statistics" ? {type: "insert", x: a, count: b} : {type: "insert", x: a};
      case "erase": return id === "statistics" ? {type: "erase", x: a, count: b} : {type: "erase", x: a};
      case "assign": return {type: "assign", x: a, value: b};
      case "range": return {type: "range", x: a, high: b};
      case "kth": return {type: "kth", k: a};
      case "predecessor": case "successor": return {type: name, x: a, inclusive: b === 1};
      case "pop_first": case "pop_last": case "clear": return {type: name};
      default: return {type: name, x: a};
    }
  }
  const ANSWERED = new Set(["insert", "erase", "erase_all", "count", "predecessor", "successor", "pop_first", "pop_last", "assign", "lookup", "bracket", "index", "lower", "upper", "rank", "rank_le", "range", "kth"]);
  function coreRun(id, input) {
    const initial = input.values || [], universe = id === "statistics" ? input.universe || [] : initial;
    let s = M.create(id, initial, {universe, reverse: input.order === "descending"});
    const steps = [], answers = {};
    const add = (f, op) => steps.push({title: f.title, detail: f.detail, op, state: coreState(f.state), s: f.state, active: f.active || [], bitActive: f.bitActive || [], region: f.region || null});
    const first = {set: "初期の要素を std::set に入れました（重複は 1 つ）。", multiset: "初期の要素を std::multiset に入れました（重複も保つ）。", map: "初期のキーを std::map に入れ、値はキー × 10 にしました。",
      compression: "入力の配列を受け取ります。次の手順から、ソートと同値の集約で values_ を作ります。", statistics: "登録する座標 universe を座標圧縮し、初期の要素の頻度を BIT に入れました。"}[id];
    // 座標圧縮は作る手順を見せるので、最初の手順は空の values_ にする
    const shown = id === "compression" ? {...s, coordinates: []} : s;
    steps.push({title: "初期状態", detail: first, op: -1, state: coreState(shown), s: shown, active: [], bitActive: [], region: null});
    const apply = (req, op) => { const r = M.run(s, req); r.frames.slice(1).forEach(f => add(f, op)); s = r.state; return r.result; };
    if (id === "compression") apply({type: "build"}, -1);
    const ops = input.ops || [];
    if (ops.length > 40) throw new Error("操作は 40 個までにしてください。");
    ops.forEach((op, j) => {
      const [name, ...args] = op;
      try {
        if (["insert", "assign", "bracket"].includes(name) && ["set", "multiset", "map"].includes(id) && keysOf(s).length >= 16 && (id === "multiset" || !keysOf(s).includes(args[0])))
          throw new Error("図の要素は 16 個までです。");
        const result = apply(request(id, name, args), j);
        if (ANSWERED.has(name)) answers[j] = format(id, name, result.value);
      } catch (error) { throw new Error(`${j + 1} 番目の操作（${op.join(" ")}）：${error.message}`); }
    });
    return {steps, answers};
  }
  function drawCore(el, step, prev) {
    const s = step.s, p = prev && prev.s, active = new Set(step.active), keys = keysOf(s);
    const region = step.region, outside = i => region && (i < region[0] || i >= region[1]);
    if (s.mode === "set" || s.mode === "multiset") {
      F.strip(el, {values: s.values, prev: p && p.values, title: `${s.mode === "set" ? "std::set" : "std::multiset"}（${s.reverse ? "std::greater：降順" : "std::less：昇順"}）`,
        active: i => active.has(i), state: i => (outside(i) ? "outside" : "")});
    } else if (s.mode === "map") {
      F.table(el, {columns: ["キー", "対応する値"], rows: s.entries.map(e => [e.key, e.value]), prev: p && {columns: ["キー", "対応する値"], rows: p.entries.map(e => [e.key, e.value])},
        title: `std::map（キーの${s.reverse ? "降順" : "昇順"}）`, hot: [...active]});
      if (region) F.strip(el, {values: keys, title: "二分探索の範囲（灰色は外れた）", active: i => active.has(i), state: i => (outside(i) ? "outside" : "")});
    } else if (s.mode === "compression") {
      F.strip(el, {values: s.initial, title: "元の入力（書きかえない）", label: i => `入力 ${i}`});
      if (s.building || !s.coordinates.length || s.working.length) {
        const sorted = s.initial.slice().sort((x, y) => (s.reverse ? y - x : x - y));
        F.strip(el, {values: sorted, title: "比較の順にソート（重複を含む）"});
      }
      F.strip(el, {values: s.coordinates, prev: p && p.coordinates, title: "values_（同値をまとめた座標。下は添字）", label: i => `添字 ${i}`, active: i => active.has(i), state: i => (outside(i) ? "outside" : "")});
    } else {
      F.strip(el, {values: s.coordinates, title: "登録した座標（下は頻度）", label: i => `${s.frequency[i]} 個`, active: i => active.has(i), state: i => (outside(i) ? "outside" : "")});
      const n = s.coordinates.length, rows = [];
      for (let k = 0; 1 << k <= n; k++) {
        const row = [];
        for (let i = 1 << k; i <= n; i += 1 << (k + 1)) row.push({start: i - (1 << k), span: 1 << k, range: `BIT[${i}]`, value: s.bit[i], state: step.bitActive.includes(i) ? "now" : ""});
        rows.push(row);
      }
      F.levels(el, {cols: n, rows, title: "BIT（Fenwick Tree）：BIT[i] は座標 [i − lowbit(i), i) の頻度の和"});
    }
  }
  function core(id, menuGroup, def) {
    return {answerHeads: ["操作", "戻り値"], legend: [LEGEND.now, LEGEND.changed, ["outside", "二分探索で外れた範囲"]], ...def, id, menuGroup, doc: docs(def.name), source: code(def.name),
      run: input => coreRun(id, input), draw: drawCore};
  }
  const ORDER = {key: "order", label: "比較 Compare", type: "choice", options: [["ascending", "std::less（昇順）"], ["descending", "std::greater（降順）"]]};
  const INITIAL = {key: "values", label: "初期の要素", type: "numbers", hint: "−1000〜1000 の整数を 0〜16 個。"};
  const NEIGHBOR = {predecessor: {label: "前の要素 predecessor", args: [X, INCLUSIVE], query: true, hint: "inclusive = 1 なら x 自身も候補。なければ end()。"},
    successor: {label: "次の要素 successor", args: [X, INCLUSIVE], query: true, hint: "inclusive = 1 なら x 自身も候補。なければ end()。"}};
  const coreModes = [
    core("set", "標準コンテナと座標", {
      name: "ordered_associative", title: "std::set と前後検索", keywords: "set 集合 lower_bound upper_bound predecessor successor pop_first pop_last 前後検索",
      fields: [INITIAL, ORDER], stageNote: "lower_bound・upper_bound の二分探索で位置を決める",
      ops: {insert: {label: "追加 insert", args: [X], query: true, hint: "新しく入れたら true。同じ値があれば false で変わりません。"}, erase: {label: "1 個削除 erase_one", args: [X], query: true},
        count: {label: "個数 count", args: [X], query: true}, ...NEIGHBOR,
        pop_first: {label: "先頭を取り出す pop_first", args: [], query: true}, pop_last: {label: "末尾を取り出す pop_last", args: [], query: true}},
      examples: [
        {name: "前後検索（旧ページの例）", input: {values: [100, -5, 20, 20], order: "ascending", ops: [["insert", 20], ["insert", 7], ["predecessor", 20, 0], ["successor", 20, 1]]}},
        {name: "降順の set と取り出し", input: {values: [3, 9, 1, 7], order: "descending", ops: [["predecessor", 5, 0], ["successor", 5, 0], ["pop_first"], ["pop_last"], ["erase", 4]]}},
      ],
      points: ["std::set は重複のない順序付き集合です。lower_bound(x) は x 以上の最初の位置、upper_bound(x) は x より大きい最初の位置です（比較の順で読みます）。",
        "predecessor(x) は lower_bound(x)（inclusive なら upper_bound(x)）の 1 つ前、successor(x) は upper_bound(x)（inclusive なら lower_bound(x)）です。該当がなければ end() を返します。",
        "begin() の前へ戻ったり end() を参照したりしないよう、補助関数は境界を確かめます。pop_first・pop_last は空なら nullopt です。"],
      omissions: ["図の二分探索は並びの上で描いています。std::set の中の木の形は実装しだいなので描きません。", "図の要素は 16 個までです。"],
    }),
    core("multiset", "標準コンテナと座標", {
      name: "ordered_associative", title: "std::multiset と重複の削除", keywords: "multiset 多重集合 erase_one erase 全削除 count 重複",
      fields: [INITIAL, ORDER], stageNote: "1 個だけの削除と、同値の全削除",
      ops: {insert: {label: "追加 insert", args: [X], query: true, hint: "multiset はいつも入ります。"}, erase: {label: "1 個削除 erase_one", args: [X], query: true, hint: "find した 1 個だけを消して true。"},
        erase_all: {label: "全削除 ms.erase(x)", args: [X], query: true, hint: "同値をすべて消し、消した個数を返します。"}, count: {label: "個数 count", args: [X], query: true}, ...NEIGHBOR,
        pop_first: {label: "先頭を取り出す pop_first", args: [], query: true}, pop_last: {label: "末尾を取り出す pop_last", args: [], query: true}},
      examples: [
        {name: "1 個と全部（旧ページの例）", input: {values: [100, -5, 20, 20], order: "ascending", ops: [["insert", 20], ["erase", 20], ["count", 20], ["erase_all", 20], ["count", 20]]}},
        {name: "同値の前後", input: {values: [4, 4, 4, 1, 9], order: "ascending", ops: [["predecessor", 4, 0], ["predecessor", 4, 1], ["successor", 4, 0], ["pop_last"]]}},
      ],
      points: ["std::multiset は同じ値を複数持ちます。erase_one(ms, x) は find した 1 個だけを消して true（なければ false）、標準の ms.erase(x) は同値をすべて消して個数を返します。",
        "count(x) は同値の個数に比例する時間もかかります。",
        "前後検索は set と同じです。同値が複数あるとき、predecessor(x, inclusive) は同値のうち最後の 1 個を返します。"],
      omissions: ["図の要素は 16 個までです。標準コンテナで k 番目へ iterator を進めるのは O(k) です（順位がほしいときは Treap など）。"],
    }),
    core("map", "標準コンテナと座標", {
      name: "ordered_associative", title: "std::map の挿入・上書き・参照", keywords: "map 連想配列 try_emplace insert_or_assign find operator[]",
      fields: [{...INITIAL, label: "初期のキー", hint: "−1000〜1000 の整数を 0〜16 個。値はキー × 10。"}, ORDER], stageNote: "キーの順に並ぶ対応表",
      ops: {insert: {label: "try_emplace（既存を保つ）", args: [X, ["value", "値"]], query: true, hint: "新しく入れたら true。あれば値を変えずに false。"},
        assign: {label: "insert_or_assign（上書き）", args: [X, ["value", "値"]], query: true}, erase: {label: "削除 erase_one", args: [X], query: true},
        lookup: {label: "find（挿入しない）", args: [X], query: true}, bracket: {label: "m[x]（不在なら 0 を挿入）", args: [X], query: true}, ...NEIGHBOR},
      examples: [
        {name: "保つ・上書き・参照（旧ページの例）", input: {values: [100, -5, 20, 20], order: "ascending", ops: [["insert", 20, 7], ["assign", 20, 7], ["lookup", 7], ["bracket", 7]]}},
        {name: "前後のキー", input: {values: [10, 30, 50], order: "ascending", ops: [["predecessor", 30, 0], ["successor", 30, 1], ["assign", 40, 1], ["successor", 30, 0]]}},
      ],
      points: ["try_emplace は既存の値を保ち、insert_or_assign は上書きします（戻り値の bool は「新しく入れたか」）。",
        "find は不在でも挿入しません。operator[] は不在のキーを値の初期値（0）で挿入してから参照を返します。",
        "並びはキーの順です。値の大小では並びません。predecessor・successor はキーで探します。"],
      omissions: ["図の初期の値はキー × 10 です。", "図の要素は 16 個までです。"],
    }),
    core("compression", "標準コンテナと座標", {
      name: "coordinate_compression", title: "座標圧縮（CoordinateCompression）", keywords: "座標圧縮 coordinate compression index lower_bound upper_bound unique",
      fields: [{...INITIAL, label: "入力の配列", hint: "−1000〜1000 の整数を 0〜16 個。"}, ORDER], stageNote: "ソートして同値をまとめる",
      ops: {index: {label: "添字 index", args: [X], query: true, hint: "登録された値の添字。なければ nullopt。"}, lower: {label: "境界 lower_bound", args: [X], query: true, hint: "x 以上の最初の添字（なければ size()）。"},
        upper: {label: "境界 upper_bound", args: [X], query: true, hint: "x より大きい最初の添字。"}},
      examples: [
        {name: "未登録の閾値", input: {values: [100, -5, 20, 20], order: "ascending", ops: [["index", 7], ["lower", 7], ["index", 20], ["upper", 20]]}},
        {name: "重複の多い入力", input: {values: [5, 3, 5, 9, 3, 1, 9], order: "ascending", ops: [["index", 9], ["lower", 10], ["upper", 0]]}},
      ],
      points: ["入力をコピーしてソートし、同値を 1 つにまとめた values_ を作ります（O(n log n)）。元の配列は書きかえません。",
        "index(x) は登録された値の添字で、なければ nullopt です。lower_bound・upper_bound は未登録の閾値でも境界の添字を返します（末尾は size()）。",
        "添字は順序だけを表します。添字の差は元の値の距離ではありません。"],
      omissions: ["図の入力は 16 個までです。C++ は Compare を受け取り、同値は比較で決めます（== ではない）。"],
    }),
    core("statistics", "標準コンテナと座標", {
      name: "compressed_order_statistics", title: "座標圧縮＋BIT の順位管理（CompressedOrderStatistics）", keywords: "BIT Fenwick 順位 order_of_key kth 座標圧縮 多重集合 count_range",
      fields: [{...INITIAL, label: "初期の要素", hint: "登録した座標のどれかを 0〜16 個。"}, {key: "universe", label: "登録する座標 universe", type: "numbers", hint: "挿入しうる値を 1〜16 個。"}],
      stageNote: "頻度の累積和で順位、BIT の二分探索で k 番目",
      ops: {insert: {label: "追加 insert", args: [X, ["count", "個数"]], query: true, hint: "登録していない値・負の個数は false。"}, erase: {label: "削除 erase", args: [X, ["count", "個数"]], query: true, hint: "足りなければ false。"},
        erase_all: {label: "全削除 erase_all", args: [X], query: true}, count: {label: "個数 count", args: [X], query: true},
        rank: {label: "x 未満の個数 order_of_key", args: [X], query: true}, rank_le: {label: "x 以下の個数 count_less_equal", args: [X], query: true},
        range: {label: "[x, high) の個数 count_range", args: [X, ["high", "上限 high（含まない）"]], query: true}, kth: {label: "k 番目 kth", args: [K], query: true},
        predecessor: {label: "前の値 predecessor", args: [X, INCLUSIVE], query: true}, successor: {label: "次の値 successor", args: [X, INCLUSIVE], query: true},
        clear: {label: "全部 0 に clear", args: []}},
      examples: [
        {name: "順位と k 番目（旧ページの例）", input: {values: [100, -5, 20, 20], universe: [-5, 20, 100], ops: [["insert", 20, 2], ["erase", 20, 7], ["insert", 7, 1], ["rank", 7], ["kth", 3]]}},
        {name: "閾値は未登録でよい", input: {values: [1, 3, 3, 8], universe: [1, 3, 5, 8, 13], ops: [["range", 2, 9], ["rank_le", 4], ["successor", 4, 0], ["predecessor", 3, 0], ["kth", 0]]}},
      ],
      points: ["登録した座標ごとの非負の頻度を BIT（Fenwick Tree）に入れます。BIT[i] は座標 [i − lowbit(i), i) の頻度の和です。",
        "order_of_key(x) は lower_bound(x) までの prefix 和、count_less_equal(x) は upper_bound(x) までの prefix 和で、閾値は未登録でも使えます（O(log n)）。",
        "kth(k) は BIT の上で幅を 2 の冪の大きい順に試し、累積が k + 1 に届く最初の座標を探します（O(log n)）。predecessor・successor は順位を kth に戻して求めます。",
        "insert・erase は登録した値だけです。頻度が負になる erase は false で、何も変えません。"],
      omissions: ["C++ の個数は long long です。図は個数の合計を安全な整数の範囲にしています。", "図の座標は 16 個までです。"],
    }),
  ];

  // ---- 移した 25 件（variants_model.js） --------------------------------------------
  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [];
      if (panel.tree) {
        const t = panel.tree, active = new Set(panel.active || []);
        if (!t.n) { target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, panel.empty || "節点がありません。"))); continue; }
        F.graph(target, {n: t.n, tree: true, edges: t.edges, labels: t.labels, sublabels: t.sub, topLabels: t.top, activeVertices: [...active],
          activeEdges: t.edges.map(([u, v], i) => (active.has(u) && active.has(v) ? i : -1)).filter(i => i >= 0), nodeClasses: t.classes}, null, {title: panel.title});
      } else if (panel.strip) F.strip(target, {values: panel.strip, prev: old && old.strip, active: i => hot.includes(i), title: panel.title, label: i => (panel.labels ? panel.labels[i] : i)});
      else if (panel.grid) F.grid(target, {rows: panel.grid, prev: old && old.grid, active: (r, c) => hot.some(([a, b]) => a === r && b === c), title: panel.title,
        rowLabel: r => (panel.rowLabels ? panel.rowLabels[r] : r), colLabel: c => (panel.colLabels ? panel.colLabels[c] : c)});
      else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
    }
  }
  function variant(id, menuGroup, def) {
    return {answerHeads: ["操作", "戻り値"], legend: TREE_LEGEND, ...def, id, menuGroup, doc: docs(def.name || id), source: code(def.name || id),
      run: input => VM.run(id, input), draw: drawPanels};
  }
  const TREE_LEGEND = [LEGEND.now, ["edge-now", "いまたどっている辺"], LEGEND.changed];
  const P = ["p", "位置 p"], L = ["l", "左端 l"], R = ["r", "右端 r（含まない）"], V = ["v", "版"], S = ["x", "値 x", "string"], H = ["h", "ヒープの番号"];
  const KEYS = (max = 12) => ({key: "values", label: "最初に入れる値", type: "numbers", hint: `−999〜999 の整数を 0〜${max} 個。順に insert します。`});
  const BST_OPS = {insert: {label: "追加 insert", args: [X]}, erase: {label: "1 個削除 erase", args: [X], query: true, hint: "あれば 1 個消して true。"},
    count: {label: "個数 count", args: [X], query: true}, order_of_key: {label: "x 未満の個数 order_of_key", args: [X], query: true},
    kth: {label: "k 番目 kth", args: [K], query: true, hint: "0 始まり。範囲外は nullopt。"}};
  const SEQ_FIELDS = (options, def) => [{key: "values", label: "最初の列", type: "strings", hint: "空白区切りで 0〜12 個。和・最小は −999〜999 の整数、連結は 1〜3 文字。"},
    {key: "monoid", label: "演算", type: "choice", options, empty: def}];
  const SEQ_OPS = {insert: {label: "挿入 insert", args: [P, S]}, erase: {label: "削除 erase", args: [P]}, set: {label: "書きかえ set", args: [P, S]},
    get: {label: "読む get", args: [P], query: true}, prod: {label: "区間の積 prod", args: [L, R], query: true}, all_prod: {label: "全体の積 all_prod", args: [], query: true},
    reverse: {label: "反転 reverse", args: [L, R]}, move: {label: "区間を移す move", args: [L, R, ["p", "移す先 p（残りの列での位置）"]]}};
  const vOps = ops => Object.fromEntries(Object.entries(ops).map(([name, def]) => [name, {...def, args: [V, ...def.args]}]));
  const ORDER_HEAP = (def = "less") => ({key: "order", label: "比較 Compare", type: "choice", options: def === "less" ? [["less", "std::less（最大が top）"], ["greater", "std::greater（最小が top）"]] : [["greater", "std::greater（最小が top）"], ["less", "std::less（最大が top）"]]});
  const variantModes = [
    variant("treap", "順位つきの平衡二分探索木", {
      title: "Treap（優先度つき二分探索木の多重集合）", keywords: "treap ツリープ 平衡二分探索木 多重集合 優先度 split merge order_of_key kth lower_bound",
      fields: [KEYS()], stageNote: "キーは二分探索木、優先度は親が大きいヒープ",
      ops: {...BST_OPS, lower_bound: {label: "x 以上の最小 lower_bound", args: [X], query: true, hint: "なければ nullopt。"}},
      examples: [
        {name: "順位と k 番目", input: {values: [5, 2, 8, 1, 9, 3], ops: [["insert", 6], ["order_of_key", 6], ["kth", 4], ["lower_bound", 4], ["erase", 5]]}},
        {name: "同じキーは count でまとめる", input: {values: [4, 4, 7, 2], ops: [["insert", 4], ["count", 4], ["erase", 4], ["kth", 1], ["kth", 9]]}},
      ],
      points: ["各節点はキーと乱数の優先度を持ちます。キーについては二分探索木、優先度については親が大きいヒープになるように保つので、形は乱数で決まり、深さの期待値は O(log n) です。",
        "insert は、新しい節点より優先度が小さい節点に当たるまで降り、その部分木をキー x で split して新しい節点の左右の子にします。同じキーがあれば count を増やすだけです。",
        "erase は count が 2 以上なら減らし、1 なら左右の部分木を merge（優先度の大きい方を根に）して節点の代わりにつなぎます。",
        "節点は部分木の size（count の合計）を持つので、order_of_key・kth も根から 1 回降りるだけです。lower_bound(x) は kth(order_of_key(x)) です。"],
      omissions: ["優先度は 64 bit の乱数（種 712367 の splitmix64）で、図は上位 10 bit だけを出しています。木の形は C++ と同じです。", "C++ は Compare を受け取ります。図は std::less の整数で、木は 24 個までです。"],
    }),
    variant("rbst", "順位つきの平衡二分探索木", {
      title: "RBST（乱数で根を選ぶ二分探索木の多重集合）", keywords: "RBST randomized binary search tree 乱択平衡二分探索木 多重集合 merge split",
      fields: [KEYS()], stageNote: "根は「部分木の節点数」に比例した確率で選ぶ",
      ops: {...BST_OPS, lower_bound: {label: "x 以上の最小 lower_bound", args: [X], query: true}},
      examples: [
        {name: "乱数で根を選ぶ", input: {values: [5, 2, 8, 1, 9, 3], ops: [["insert", 6], ["order_of_key", 6], ["kth", 4], ["erase", 5]]}},
        {name: "昇順に入れても偏らない", input: {values: [1, 2, 3, 4, 5, 6, 7, 8], ops: [["kth", 3], ["erase", 4], ["erase", 1], ["lower_bound", 4]]}},
      ],
      points: ["Treap と同じ多重集合ですが優先度を使わず、merge のたびに「左の節点数 / 合計」の確率で左の根を上にします（節点数 distinct は重複を 1 と数える）。",
        "insert は根から順に、その部分木の節点数 + 1 分の 1 の確率で新しい節点を根にするか決め、根にするならその部分木を x で split して左右の子にします。",
        "どの節点も同じ確率で根になるので、ランダムな順に入れた二分探索木と同じ分布になり、深さの期待値は O(log n) です。昇順に入れても偏りません。",
        "count・order_of_key・kth・lower_bound は Treap と同じです。"],
      omissions: ["C++ は Treap と同じ OrderedTree を共有します。乱数は種 712367 の splitmix64 で、insert では使わない優先度の分も 1 つ乱数を進めます。図の形は C++ と同じです。", "図の木は 24 個までです。"],
    }),
    variant("ordered_set", "順位つきの平衡二分探索木", {
      title: "Ordered Set（重複を入れない順位つき集合）", keywords: "ordered set 順位つき集合 order_of_key find_by_order kth pbds tree",
      fields: [KEYS()], stageNote: "Treap に「重複なら入れない」を足した集合",
      ops: {...BST_OPS, insert: {label: "追加 insert", args: [X], query: true, hint: "新しく入れたら true、あれば false。"}, lower_bound: {label: "x 以上の最小 lower_bound", args: [X], query: true}},
      examples: [
        {name: "重複は false", input: {values: [3, 1, 4], ops: [["insert", 1], ["insert", 5], ["order_of_key", 4], ["kth", 3], ["erase", 3], ["kth", 3]]}},
        {name: "順位と値の行き来", input: {values: [10, 20, 30, 40], ops: [["order_of_key", 25], ["kth", 2], ["lower_bound", 25], ["lower_bound", 41]]}},
      ],
      points: ["Treap を継承し、insert(x) だけを「count(x) が 0 のときだけ入れて true、あれば何もせず false」に変えた集合です。",
        "order_of_key と kth で、値と順位を相互に O(log n) で変換できます（std::set にはない機能で、GNU の pb_ds の tree の代わりになります）。",
        "erase は Treap のまま（なければ false）です。"],
      omissions: ["木の形と乱数は Treap と同じです。図は std::less の整数で、木は 24 個までです。"],
    }),
    variant("splay_tree", "順位つきの平衡二分探索木", {
      title: "Splay Tree（参照した節点を根へ上げる木）", keywords: "splay tree スプレー木 zig zig-zig zig-zag 償却 回転",
      fields: [KEYS()], stageNote: "参照した節点を回転で根へ（splay）",
      ops: BST_OPS,
      examples: [
        {name: "探すたびに形が変わる", input: {values: [5, 2, 8, 1, 9, 3], ops: [["count", 1], ["kth", 4], ["erase", 5], ["order_of_key", 7]]}},
        {name: "昇順に入れると一直線", input: {values: [1, 2, 3, 4, 5, 6], ops: [["count", 1], ["count", 3]]}},
      ],
      points: ["参照した節点（見つからなければ最後に見た節点）を回転で根まで上げます（splay）。親が根なら zig、自分と親が同じ向きの子なら zig-zig（親を先に回す）、逆向きなら zig-zag です。",
        "1 回の操作は最悪 O(n) でも、どんな操作列でも償却 O(log n) です。zig-zig で経路がほぼ半分に縮むのが効きます。よく使うキーほど根の近くに集まります。",
        "insert は葉に付けてから splay、erase は消す節点を splay して根から外し、左の部分木の最大を splay して右の部分木をつなぎます。",
        "count・order_of_key・kth も木の形を変えます（C++ のメンバー関数は const ではありません）。"],
      omissions: ["C++ は Compare を受け取ります。図は std::less の整数で、木は 24 個までです。"],
    }),
    variant("red_black_tree", "順位つきの平衡二分探索木", {
      title: "Red-Black Tree（左傾赤黒木）", keywords: "red black tree 赤黒木 LLRB 左傾 2-3 木 回転 色反転 最悪 O(log n)",
      fields: [KEYS()], stageNote: "赤は「親とまとめた 2-3 木の節点」の印", legend: [...TREE_LEGEND, ["red", "点線の枠：赤の節点"]],
      ops: BST_OPS,
      examples: [
        {name: "回転と色反転", input: {values: [5, 2, 8, 1, 9, 3], ops: [["insert", 4], ["erase", 8], ["kth", 2], ["order_of_key", 6]]}},
        {name: "昇順に入れる", input: {values: [1, 2, 3, 4, 5, 6, 7], ops: [["insert", 8], ["erase", 1], ["erase", 4]]}},
      ],
      points: ["赤の節点は親と 1 つにまとめて 2-3 木の 3 節点を表します。左傾（LLRB）では赤は左の子だけで、赤は続かず、根からどの葉までも黒の数（黒の高さ）が同じです。",
        "insert は葉に赤を付け、戻りながら各節点で「右だけ赤 → 左回転」「左が赤赤 → 右回転」「両方赤 → 色反転」の順に直し、最後に根を黒にします。",
        "erase は、降りる途中で move_left・move_right（色反転と回転）を使って行き先が 2-3 木の 1 キーの節点にならないようにしてから消し、戻りながら fix で直します。",
        "高さは最悪でも 2 log₂(n + 1) 以下で、どの操作も最悪 O(log n) です。変化の欄の validate() は C++ と同じ不変条件の検査です。"],
      omissions: ["同じキーは count でまとめ、count が 2 以上の erase は形を変えません。", "図の木は 24 個までです。"],
    }),
    variant("weight_balanced_tree", "順位つきの平衡二分探索木", {
      title: "Weight-Balanced Tree（部分木の大きさで釣り合う木）", keywords: "weight balanced tree 重み平衡木 BB[α] 作り直し scapegoat 決定的",
      fields: [KEYS(16)], stageNote: "子の weight は自分の 3/4 以下",
      ops: BST_OPS,
      examples: [
        {name: "偏ったら作り直す", input: {values: [1, 2, 3, 4, 5, 6], ops: [["insert", 7], ["insert", 8], ["erase", 1], ["kth", 3]]}},
        {name: "ランダムな順", input: {values: [8, 3, 10, 1, 6, 14, 4, 7, 13], ops: [["erase", 8], ["erase", 3], ["order_of_key", 7]]}},
      ],
      points: ["weight は部分木の節点数（重複は 1 節点）です。どの節点でも、子の weight が自分の weight の 3/4 以下になるように保ちます。",
        "insert・erase のあと、戻りながら各節点で 4·max(左, 右) > 3·weight かを確かめ、破れたらその部分木を中順に並べ、中央を根にして作り直します。",
        "作り直しは大きい部分木ほどまれなので、償却 O(log n) です。乱数を使わない決定的な木で、高さは O(log n) です。"],
      omissions: ["図の木は 24 個までです。"],
    }),
    variant("implicit_treap", "列を扱う木", {
      title: "Implicit Treap（位置をキーにした列）", keywords: "implicit treap 暗黙のキー 列 split merge 区間反転 reverse move 挿入 削除",
      fields: SEQ_FIELDS([["sum", "和"], ["min", "最小"], ["concat", "文字列の連結"]], "sum"), stageNote: "split を 2 回して真ん中の木で処理し、merge で戻す",
      ops: SEQ_OPS,
      examples: [
        {name: "区間の和と反転", input: {values: ["3", "1", "4", "1", "5"], monoid: "sum", ops: [["insert", 2, "9"], ["prod", 1, 4], ["reverse", 0, 3], ["get", 0]]}},
        {name: "連結で順序を見る", input: {values: ["a", "b", "c", "d", "e"], monoid: "concat", ops: [["reverse", 1, 4], ["all_prod"], ["move", 0, 2, 3], ["all_prod"], ["prod", 1, 3]]}},
      ],
      points: ["キーを持たず、部分木の大きさ size で位置を決める Treap です。split(k, c) は先頭 c 個とそれ以外に分け、merge は優先度の大きい方を根にしてつなぎます。",
        "区間 [l, r) の操作は、split を 2 回して真ん中の木を取り出し、その根で処理してから merge で戻します。どれも期待 O(log n) です。",
        "節点は部分木の積 forward と逆順の積 backward を持ちます。reverse は真ん中の根の左右と forward・backward を入れ替えて ↔ の印を付け、子へは通るとき（push）に配ります。",
        "move(l, r, p) は区間を取り出し、残りの列の p 番目の前へ入れます。"],
      omissions: ["C++ は ImplicitTreap<S, op, e> でモノイドを受け取ります。図は和・最小・文字列の連結から選べます。", "消した節点は clear まで残ります（図には出しません）。図の列は 16 個までです。"],
    }),
    variant("lazy_reversible_treap", "列を扱う木", {
      title: "Lazy Reversible Treap（区間作用と反転の列）", keywords: "lazy reversible treap 遅延評価 区間加算 区間反転 implicit treap 作用",
      fields: SEQ_FIELDS([["sum_add", "和（区間加算）"], ["min_add", "最小（区間加算）"]], "sum_add"), stageNote: "作用と反転の印を根に付け、通るときに配る",
      ops: {...SEQ_OPS, apply: {label: "区間に加算 apply", args: [L, R, ["f", "加える値 f"]]}},
      examples: [
        {name: "加算して反転", input: {values: ["3", "1", "4", "1", "5"], monoid: "sum_add", ops: [["apply", 1, 4, 10], ["reverse", 0, 3], ["prod", 0, 2], ["get", 4], ["all_prod"]]}},
        {name: "区間の最小", input: {values: ["5", "2", "8", "6", "3"], monoid: "min_add", ops: [["apply", 0, 3, -4], ["prod", 0, 5], ["reverse", 1, 5], ["prod", 2, 4]]}},
      ],
      points: ["Implicit Treap に区間作用を足したものです。apply(l, r, f) は真ん中の根の値と積に f を当て、印 +f を付けます。",
        "push で子へ配るとき、作用は composition(f, 子の印) で重ね、反転は子の左右と forward・backward を入れ替えます。作用を先に、反転をあとに配ります。",
        "作用は和の向きを変えない（mapping が op と両立する）ことを前提にしているので、反転と順番を気にせず重ねられます。どの操作も期待 O(log n) です。"],
      omissions: ["図の作用は区間加算だけで、和（長さつき）と最小から選べます。C++ は S・F・mapping・composition・id を受け取ります。", "図の列は 16 個までです。"],
    }),
    variant("lazy_balanced_bst", "列を扱う木", {
      title: "Lazy Balanced BST（区間作用つき平衡 BST の共通入口）", keywords: "lazy balanced bst 平衡二分探索木 遅延評価 共通入口 alias LazyReversibleTreap",
      fields: SEQ_FIELDS([["sum_add", "和（区間加算）"], ["min_add", "最小（区間加算）"]], "sum_add"), stageNote: "中身は Lazy Reversible Treap",
      ops: {...SEQ_OPS, apply: {label: "区間に加算 apply", args: [L, R, ["f", "加える値 f"]]}},
      examples: [
        {name: "挿入・削除と区間加算", input: {values: ["1", "2", "3", "4"], monoid: "sum_add", ops: [["insert", 2, "10"], ["apply", 0, 3, 5], ["erase", 4], ["prod", 0, 4]]}},
        {name: "区間を移す", input: {values: ["9", "4", "7", "1", "6"], monoid: "min_add", ops: [["move", 3, 5, 0], ["prod", 0, 2], ["apply", 2, 5, 3], ["all_prod"]]}},
      ],
      points: ["LazyBalancedBST は LazyReversibleTreap の別名（using）です。型が同じなので、手順も計算量も Lazy Reversible Treap と同じです。",
        "区間作用・区間反転・位置での挿入と削除・区間の移動（move）を、どれも期待 O(log n) で行います。",
        "区間作用つきの平衡 BST を名前で選ぶための入口です。"],
      omissions: ["図の作用は区間加算だけです。図の列は 16 個までです。"],
    }),
    variant("rbst_segment_tree", "列を扱う木", {
      title: "RBST Segment Tree（split・concat できる列の区間積）", keywords: "RBST segment tree 永続 split concat 区間積 反転 挿入 削除 コピー O(1)",
      fields: SEQ_FIELDS([["concat", "文字列の連結"], ["sum", "和"], ["min", "最小"]], "concat"), stageNote: "経路だけ作り直し、残りは元の版と共有",
      ops: {...vOps(SEQ_OPS), insert: {...vOps(SEQ_OPS).insert, query: true}, erase: {...vOps(SEQ_OPS).erase, query: true}, set: {...vOps(SEQ_OPS).set, query: true},
        reverse: {...vOps(SEQ_OPS).reverse, query: true}, move: {...vOps(SEQ_OPS).move, query: true},
        split: {label: "2 つに分ける split", args: [V, ["p", "位置 p"]], query: true, hint: "前 p 個と残りの 2 つの版を作ります。"}, concat: {label: "つなぐ concat", args: [V, ["w", "後ろにつなぐ版"]], query: true}},
      examples: [
        {name: "C++ の使用例", input: {values: ["a", "b", "c", "d"], monoid: "concat", ops: [["insert", 0, 2, "X"], ["reverse", 1, 1, 4], ["all_prod", 2], ["prod", 2, 1, 4], ["split", 2, 3], ["concat", 4, 3], ["all_prod", 5]]}},
        {name: "古い版はそのまま", input: {values: ["3", "1", "4", "1", "5"], monoid: "sum", ops: [["set", 0, 2, "9"], ["prod", 0, 0, 5], ["prod", 1, 0, 5], ["erase", 1, 0], ["all_prod", 2]]}},
      ],
      points: ["作用を恒等にした Persistent Lazy RBST そのものです。点の更新・区間積・反転・挿入・削除・split・concat を期待 O(log n) で行います。",
        "節点は書きかえず、更新は経路の節点だけを作り直すので、オブジェクトのコピー（版）は O(1) で、古い版もそのまま使えます。",
        "join は「左の個数 / 合計」の確率で左の根を上にします（64 bit の乱数を棄却法で偏りなく割る）。cut（split）は乱数を使いません。",
        "split(p) が返す 2 つは元のオブジェクトのコピーなので、乱数の状態も同じものを受け継ぎます。concat は自分の乱数を進めます。"],
      omissions: ["C++ は RBSTSegmentTree<S, op, e> でモノイドを受け取ります。図は文字列の連結・和・最小から選べます。",
        "C++ ではコピー（auto old = tree）が版です。図は版に番号を付け、どの更新も元の版を変えずに新しい版を作るようにしています。", "図の版は 30 個まで、列は 16 個までです。"],
    }),
    variant("persistent_lazy_rbst", "列を扱う木", {
      title: "Persistent Lazy RBST（区間作用つきの完全永続列）", keywords: "persistent lazy RBST 完全永続 遅延評価 区間加算 区間反転 split concat 経路コピー",
      fields: SEQ_FIELDS([["sum_add", "和（区間加算）"], ["min_add", "最小（区間加算）"]], "sum_add"), stageNote: "印はコピーした節点に付け、通るときに子のコピーへ配る",
      ops: {...vOps(SEQ_OPS), insert: {...vOps(SEQ_OPS).insert, query: true}, erase: {...vOps(SEQ_OPS).erase, query: true}, set: {...vOps(SEQ_OPS).set, query: true},
        reverse: {...vOps(SEQ_OPS).reverse, query: true}, move: {...vOps(SEQ_OPS).move, query: true},
        apply: {label: "区間に加算 apply", args: [V, L, R, ["f", "加える値 f"]], query: true},
        split: {label: "2 つに分ける split", args: [V, ["p", "位置 p"]], query: true}, concat: {label: "つなぐ concat", args: [V, ["w", "後ろにつなぐ版"]], query: true}},
      examples: [
        {name: "C++ の使用例", input: {values: ["1", "2", "3"], monoid: "sum_add", ops: [["apply", 0, 0, 2, 10], ["reverse", 1, 0, 3], ["all_prod", 0], ["all_prod", 2], ["prod", 2, 0, 2]]}},
        {name: "同じ版から枝分かれ", input: {values: ["4", "8", "1", "5"], monoid: "min_add", ops: [["apply", 0, 1, 3, -5], ["apply", 0, 0, 2, 2], ["prod", 1, 0, 4], ["prod", 2, 0, 4], ["concat", 1, 2], ["prod", 3, 2, 6]]}},
      ],
      points: ["節点を書きかえない RBST です。apply・reverse は真ん中の根のコピーに印（+f・↔）を付けます。印は、あとで通るとき（pushed）に子のコピーへ配ります。",
        "どの更新も経路の O(log n) 個の節点だけを作り、残りは元の版と共有します。古い版はいつまでも使えます（完全永続）。",
        "mapping は op を保つ一様な作用、composition(f, g) は「g のあとに f」です。印を重ねるときは composition(新しい作用, 古い印) にします。",
        "prod は区間を丸ごと覆う部分木の forward をそのまま使い、はみ出す節点だけ印を配ったコピーを見て降ります（版は変わりません）。"],
      omissions: ["図の作用は区間加算だけです。C++ は S・F・mapping・composition・id を受け取ります。", "図の版は 30 個まで、列は 16 個までです。"],
    }),
    variant("finger_tree", "列を扱う木", {
      title: "Finger Tree（計測つきの永続 2-3 Finger Tree）", keywords: "finger tree フィンガーツリー 永続 deque 両端 split concat measure 2-3 木",
      fields: [{key: "lines", label: "最初の版（1 行に 1 つ）", type: "lines", hint: "1〜3 行。各行は空白区切りで 0〜12 個（空の版は -）。"}, {key: "monoid", label: "演算 measure", type: "choice", options: [["concat", "文字列の連結"], ["sum", "和"]]}],
      stageNote: "両端の digit と、1 段深い木 middle",
      ops: {push_front: {label: "先頭に足す push_front", args: [V, S], query: true}, push_back: {label: "末尾に足す push_back", args: [V, S], query: true},
        pop_front: {label: "先頭を取る pop_front", args: [V], query: true}, pop_back: {label: "末尾を取る pop_back", args: [V], query: true},
        front: {label: "先頭 front", args: [V], query: true}, back: {label: "末尾 back", args: [V], query: true}, get: {label: "読む get", args: [V, P], query: true},
        prod: {label: "区間の積 prod", args: [V, L, R], query: true}, all_prod: {label: "全体の積 all_prod", args: [V], query: true},
        split: {label: "2 つに分ける split", args: [V, P], query: true}, concat: {label: "つなぐ concat", args: [V, ["w", "後ろにつなぐ版"]], query: true}},
      examples: [
        {name: "C++ の使用例", input: {lines: ["a b c", "x y"], monoid: "concat", ops: [["concat", 0, 1], ["split", 2, 2], ["all_prod", 3], ["all_prod", 4], ["pop_front", 4], ["all_prod", 5], ["all_prod", 0]]}},
        {name: "digit があふれる", input: {lines: ["a b c d e f g h"], monoid: "concat", ops: [["push_back", 0, "i"], ["push_back", 1, "j"], ["push_front", 2, "z"], ["get", 3, 5], ["prod", 3, 2, 9]]}},
      ],
      points: ["木は single か deep で、deep は両端の digit（1〜4 個の item）と、1 段深い木 middle を持ちます。深さ d の item は 2〜3 個の子をまとめた node です。",
        "push_front・push_back は端の digit に足し、4 個を超えたら 3 個を node にまとめて middle へ送ります。pop で digit が空になったら middle の端の node をほどいて digit にします。",
        "item と木は積 measure と要素数 count を持つので、get・split は count を見て降り、prod(l, r) は split 2 回の all_prod です。concat は間の item を 2〜3 個ずつ node にまとめて middle どうしをつなぎます。",
        "C++ は遅延評価をしない（strict）ので、両端の操作も split・concat も最悪 O(log n) です。節点は不変で、コピーは O(1) です。"],
      omissions: ["C++ は FingerTree<S, op, e> で非可換モノイドを受け取ります。図は文字列の連結と和から選べます。", "図は版を番号で表します。版は 30 個まで、列は 24 個までです。"],
    }),
    variant("dynamic_bit_vector", "列を扱う木", {
      title: "Dynamic Bit Vector（挿入・削除できる rank・select）", keywords: "dynamic bit vector 動的ビットベクトル rank select 挿入 削除 treap",
      fields: [{key: "bits", label: "最初のビット列", type: "numbers", hint: "0 か 1 を空白区切りで 0〜24 個。"}], stageNote: "ビットを位置の順に並べた Treap",
      ops: {insert: {label: "挿入 insert", args: [P, ["b", "ビット（0 か 1）"]]}, erase: {label: "削除 erase", args: [P], query: true, hint: "消したビットを返します。"},
        set: {label: "書きかえ set", args: [P, ["b", "ビット（0 か 1）"]]}, access: {label: "読む access", args: [P], query: true},
        rank: {label: "個数 rank", args: [["b", "数えるビット"], ["end", "終わり end（含まない）"]], query: true, hint: "[0, end) の b の個数。"},
        select: {label: "位置 select", args: [["b", "探すビット"], ["k", "何番目 k（0 始まり）"]], query: true, hint: "k 番目の b の位置。なければ −1。"}},
      examples: [
        {name: "C++ の使用例", input: {bits: [1, 0, 1, 1], ops: [["insert", 1, 1], ["erase", 3], ["rank", 1, 4], ["select", 0, 0], ["select", 1, 2]]}},
        {name: "書きかえと rank", input: {bits: [0, 1, 1, 0, 1, 0, 0, 1], ops: [["set", 2, 0], ["rank", 1, 8], ["rank", 0, 5], ["insert", 0, 1], ["select", 1, 3], ["select", 0, 9]]}},
      ],
      points: ["ビットを位置の順に並べた Implicit Treap です。節点は部分木の大きさ size と 1 の個数 ones を持ちます。",
        "rank(b, end) は [0, end) を数えます。右へ進むたびに左の部分木の ones と自分のビットを足し、0 の個数は end − （1 の個数）です。",
        "select(b, k) は左の部分木にある b の個数と k を比べて降ります。b が k + 1 個なければ −1 です。",
        "insert・erase は split と join で期待 O(log n) です。set は erase のあと insert で、消した節点を free_ から使い回しても優先度は作り直します。"],
      omissions: ["C++ は 1 ビットを 1 節点で持つ非圧縮の実装です（ビットを語にまとめる簡潔版ではありません）。", "図のビット列は 32 個までです。"],
    }),
    variant("persistent_stack", "永続データ構造", {
      title: "永続 Stack（版を分岐できるスタック）", keywords: "persistent stack 永続スタック 版 分岐 連結リスト O(1)",
      fields: [{key: "values", label: "最初に積む値", type: "numbers", hint: "−999〜999 の整数を 0〜12 個。1 つ積むごとに版ができます。"}], stageNote: "節点は「値と 1 つ下の節点」",
      ops: {push: {label: "積む push", args: [V, X], query: true}, pop: {label: "取り出す pop", args: [V], query: true}, top: {label: "頂上 top", args: [V], query: true}, size: {label: "高さ size", args: [V], query: true}},
      examples: [
        {name: "同じ版から枝分かれ", input: {values: [1, 2], ops: [["push", 2, 3], ["pop", 3], ["push", 4, 9], ["top", 5], ["top", 3], ["size", 5]]}},
        {name: "空まで pop", input: {values: [5, 6, 7], ops: [["pop", 3], ["pop", 4], ["pop", 5], ["size", 6], ["push", 6, 8], ["top", 7]]}},
      ],
      points: ["節点は値と 1 つ下の節点 previous を持ち、root はその節点の番号です（0 が空）。push は節点を 1 つ足して新しい番号を返し、pop は previous を返すだけです。どれも O(1) です。",
        "節点を書きかえないので、古い root からもその時点の中身が読めます。同じ版から 2 回 push すると、節点の木が枝分かれします。",
        "size は節点に積んだ高さで、O(1) で読めます。"],
      omissions: ["C++ の root はこのオブジェクト専用の番号です。図は版の番号と root を並べて出します。", "空の版の top・pop は assert です（図ではエラー）。図の節点は 30 個までです。"],
    }),
    variant("persistent_queue", "永続データ構造", {
      title: "永続 Queue（ダブリングで先頭を探すキュー）", keywords: "persistent queue 永続キュー ダブリング binary lifting 祖先 版",
      fields: [{key: "values", label: "最初に入れる値", type: "numbers", hint: "−999〜999 の整数を 0〜12 個。1 つ入れるごとに版ができます。"}], stageNote: "版は {tail, size}。先頭は tail から size − 1 個前",
      ops: {push: {label: "入れる push", args: [V, X], query: true}, pop: {label: "取り出す pop", args: [V], query: true}, front: {label: "先頭 front", args: [V], query: true},
        back: {label: "末尾 back", args: [V], query: true}, size: {label: "長さ size", args: [V], query: true}},
      examples: [
        {name: "pop は size を減らすだけ", input: {values: [1, 2, 3], ops: [["pop", 3], ["push", 4, 4], ["front", 5], ["back", 5], ["push", 3, 7], ["front", 6]]}},
        {name: "空にしてから入れる", input: {values: [1, 2], ops: [["pop", 2], ["pop", 3], ["push", 4, 9], ["front", 5], ["size", 5]]}},
      ],
      points: ["push は新しい節点を、1 つ前に足した節点（tail）へつなぎ、2^b 個前の節点 up[b] の表を作ります（up[b] = up[b − 1] の up[b − 1]）。版は tail と size だけを持ちます。",
        "pop は tail をそのままに size を 1 減らすだけです（O(1)）。先頭は tail から size − 1 個前の節点で、size − 1 を 2 進数にしたビットごとに up[b] で跳べば O(log M) で求まります。",
        "空の版から push するときは、取り出し済みの古い列を祖先に残さないよう、番兵（#0）につなぎます。",
        "版をいくつ分岐させても、どの操作も O(log M) 以下です（M は push の総数）。"],
      omissions: ["C++ の root は版の番号そのものです。", "空の版の front・back・pop は assert です（図ではエラー）。図の節点は 30 個までです。"],
    }),
    variant("persistent_segment_tree", "永続データ構造", {
      title: "永続セグメント木（経路コピーの一点更新）", keywords: "persistent segment tree 永続セグメント木 主席木 経路コピー 版 一点更新 区間積",
      fields: [{key: "n", label: "長さ n", type: "number", hint: "1〜16 の整数。最初はすべて e()。"}, {key: "monoid", label: "演算", type: "choice", options: [["sum", "和"], ["min", "最小"], ["max", "最大"]]}],
      stageNote: "set は根から葉までをコピーして新しい根を返す",
      ops: {set: {label: "書きかえ set", args: [V, P, X], query: true, hint: "新しい版（根の番号）を返します。"}, get: {label: "読む get", args: [V, P], query: true}, prod: {label: "区間の積 prod", args: [V, L, R], query: true}},
      examples: [
        {name: "版ごとの区間和", input: {n: 8, monoid: "sum", ops: [["set", 0, 2, 5], ["set", 1, 6, 3], ["prod", 2, 0, 8], ["prod", 1, 0, 8], ["set", 1, 2, 1], ["prod", 3, 0, 4]]}},
        {name: "最小と e()", input: {n: 6, monoid: "min", ops: [["set", 0, 4, 7], ["set", 1, 1, 3], ["prod", 2, 0, 3], ["prod", 2, 2, 4], ["get", 0, 4]]}},
      ],
      points: ["set(root, p, x) は根から葉 p までの節点（約 log n 個）をコピーして作り直し、新しい根の番号を返します。残りの部分木は元の版と共有します。",
        "0 番の節点は「全部 e()」の部分木で、子も 0 番を指します。空の版（empty_root() = 0）から始めれば、触れていない区間には節点を作りません。",
        "prod(root, l, r) は普通のセグメント木と同じ O(log n) です。0 番に当たれば e() です。"],
      omissions: ["C++ は PersistentSegmentTree<S, op, e> でモノイドを受け取ります。図は和・最小・最大から選べます。", "C++ の版は根の番号です。図は版の番号と根の番号を並べます。n は 16、版は 30 個までです。"],
    }),
    variant("persistent_order_statistics", "永続データ構造", {
      title: "Persistent Order Statistics（区間の k 番目）", keywords: "persistent order statistics 永続セグメント木 区間 k 番目 kth smallest count less range freq 主席木",
      fields: [{key: "values", label: "配列 a", type: "numbers", hint: "−999〜999 の整数を 1〜12 個。"}], stageNote: "版 i は先頭 i 個の頻度。版 r − 版 l が区間の頻度",
      ops: {kth_smallest: {label: "k 番目に小さい値 kth_smallest", args: [L, R, K], query: true, hint: "範囲外の k は nullopt。"}, count_less: {label: "x 未満の個数 count_less", args: [L, R, X], query: true},
        range_freq: {label: "[low, high) の個数 range_freq", args: [L, R, ["low", "下限 low"], ["high", "上限 high（含まない）"]], query: true}},
      examples: [
        {name: "区間の k 番目", input: {values: [5, 1, 4, 1, 3, 8], ops: [["kth_smallest", 1, 6, 2], ["count_less", 0, 6, 4], ["range_freq", 1, 5, 1, 4]]}},
        {name: "同じ値が多い", input: {values: [2, 7, 2, 2, 9, 7, 1], ops: [["kth_smallest", 0, 7, 3], ["kth_smallest", 3, 7, 0], ["count_less", 2, 6, 7], ["kth_smallest", 2, 2, 0]]}},
      ],
      points: ["値を座標圧縮し、先頭 i 個の値の頻度を数えるセグメント木を版 i として持ちます。版 i は版 i − 1 から 1 本の経路（O(log σ) 節点）をコピーして作ります。",
        "区間 [l, r) にある値の頻度は、版 r と版 l の同じ位置の節点の個数の差です。",
        "kth_smallest は 2 つの版を並べて降り、左の子の個数の差が k より大きければ左、そうでなければ k から引いて右へ進みます（O(log σ)）。",
        "count_less(x) は x の順位より前の範囲を覆う節点の差を足し、range_freq は count_less(high) − count_less(low) です。"],
      omissions: ["C++ は PersistentOrderStatistics<T> で、構築は O(n log n) です。図は配列を 12 個までにしています。"],
    }),
    variant("persistent_balanced_bst", "永続データ構造", {
      title: "永続平衡 BST（不変節点の Treap）", keywords: "persistent balanced bst 永続平衡二分探索木 永続 treap 経路コピー 版 多重集合",
      fields: [{key: "values", label: "最初に入れる値", type: "numbers", hint: "−999〜999 の整数を 0〜10 個。1 つ入れるごとに版ができます。"}], stageNote: "経路だけを作り直した新しい版を返す",
      ops: {insert: {label: "追加 insert", args: [V, X], query: true}, erase: {label: "1 個削除 erase", args: [V, X], query: true, hint: "なければ同じ根の版を返します。"},
        count: {label: "個数 count", args: [V, X], query: true}, order_of_key: {label: "x 未満の個数 order_of_key", args: [V, X], query: true}, kth: {label: "k 番目 kth", args: [V, K], query: true}},
      examples: [
        {name: "古い版と共有する", input: {values: [5, 2, 8], ops: [["insert", 3, 4], ["erase", 2, 5], ["count", 3, 5], ["count", 4, 5], ["kth", 4, 1]]}},
        {name: "同じ版から 2 回 insert", input: {values: [10, 20], ops: [["insert", 2, 15], ["insert", 2, 25], ["order_of_key", 3, 18], ["order_of_key", 4, 18]]}},
      ],
      points: ["節点を書きかえず、insert・erase は根から目的の節点までの経路だけを新しく作った版を返します。それ以外の部分木は元の版と共有するので、1 回で増える節点は期待 O(log n) 個です。",
        "insert は新しい版のコピーで乱数を進めて優先度を作り、葉に付けてから、戻りながら優先度が親より大きければ回転した形の節点を作ります。",
        "erase は count を減らした節点か、左右を merge した部分木で経路を作り直します。ないキーなら同じ根の版を返します。",
        "どの版でも count・order_of_key・kth を O(log n) で使えます。"],
      omissions: ["C++ の版はオブジェクトのコピーです（shared_ptr で節点を共有）。図は版に番号を付け、節点に #番号を付けて共有を見せています。",
        "乱数の状態は版ごとに持ちます。同じ版から 2 回 insert すると、同じ優先度を使います。", "図の版は 30 個まで、木は 16 個までです。"],
    }),
    variant("leftist_heap", "ヒープ・優先度付きキュー", {
      title: "Leftist Heap（右の背骨が短いマージ可能ヒープ）", keywords: "leftist heap 左偏ヒープ meld マージ rank 優先度付きキュー",
      fields: [{key: "heaps", label: "最初のヒープ（1 行に 1 つ）", type: "lines", hint: "1〜4 行。各行は空白区切りの整数を 0〜10 個（空は -）。"}, ORDER_HEAP()],
      stageNote: "右の背骨をたどって merge し、rank で左右を入れ替える",
      ops: {push: {label: "追加 push", args: [H, X]}, pop: {label: "取り出す pop", args: [H]}, top: {label: "先頭 top", args: [H], query: true}, size: {label: "個数 size", args: [H], query: true},
        meld: {label: "合わせる meld", args: [H, ["g", "合わせるヒープ（空になる）"]]}},
      examples: [
        {name: "2 つのヒープを meld", input: {heaps: ["5 2 8", "7 1"], order: "less", ops: [["push", 0, 6], ["meld", 0, 1], ["top", 0], ["pop", 0], ["top", 0], ["size", 1]]}},
        {name: "最小が top", input: {heaps: ["9 4 7 1", "3 8"], order: "greater", ops: [["meld", 1, 0], ["pop", 1], ["pop", 1], ["top", 1]]}},
      ],
      points: ["rank は右の背骨の長さです（空は 0）。どの節点でも左の rank ≥ 右の rank に保つので、右の背骨の長さは O(log n) です。",
        "merge は 2 つの根を比べて top 側を残し、その右の子と相手をまた比べて右の背骨をたどります。戻りながら rank が左 < 右なら左右を入れ替え、rank を 1 + 右の rank にします。",
        "push は 1 節点との merge、pop は根の左右の merge、meld はヒープどうしの merge で、どれも O(log n) です。meld した相手は空になります。",
        "比較は std::priority_queue と同じ向きで、std::less なら最大が top です。"],
      omissions: ["C++ の merge は経路を配列に積む繰り返しで、再帰しません。", "図はヒープを 4 個まで、節点を合わせて 24 個までにしています。"],
    }),
    variant("skew_heap", "ヒープ・優先度付きキュー", {
      title: "Skew Heap（毎回左右を入れ替えるマージ可能ヒープ）", keywords: "skew heap 斜めヒープ meld マージ 償却 優先度付きキュー",
      fields: [{key: "heaps", label: "最初のヒープ（1 行に 1 つ）", type: "lines", hint: "1〜4 行。各行は空白区切りの整数を 0〜10 個（空は -）。"}, ORDER_HEAP()],
      stageNote: "たどった節点はすべて左右を入れ替える",
      ops: {push: {label: "追加 push", args: [H, X]}, pop: {label: "取り出す pop", args: [H]}, top: {label: "先頭 top", args: [H], query: true}, size: {label: "個数 size", args: [H], query: true},
        meld: {label: "合わせる meld", args: [H, ["g", "合わせるヒープ（空になる）"]]}},
      examples: [
        {name: "2 つのヒープを meld", input: {heaps: ["5 2 8", "7 1"], order: "less", ops: [["push", 0, 6], ["meld", 0, 1], ["top", 0], ["pop", 0], ["top", 0]]}},
        {name: "昇順に push", input: {heaps: ["-"], order: "greater", ops: [["push", 0, 1], ["push", 0, 2], ["push", 0, 3], ["push", 0, 4], ["push", 0, 5], ["pop", 0], ["top", 0]]}},
      ],
      points: ["Leftist Heap と同じく右の背骨をたどって merge しますが、rank を見ずに、たどった節点すべてで左右を入れ替えます。",
        "1 回の merge は O(n) になりえますが、償却 O(log n) です（右の子が重い節点の数で解析します）。",
        "rank を持たなくてよい分、実装が単純です。"],
      omissions: ["C++ は Leftist Heap と同じ MeldableHeap を共有し、rank も計算します（Skew では使いません）。", "図はヒープを 4 個まで、節点を合わせて 24 個までにしています。"],
    }),
    variant("persistent_leftist_heap", "ヒープ・優先度付きキュー", {
      title: "永続 Leftist Heap（コピーしながら merge する）", keywords: "persistent leftist heap 永続 左偏ヒープ meld 版 k 番目の最短路",
      fields: [ORDER_HEAP("greater")], stageNote: "右の背骨でたどった節点をコピーしてつなぐ",
      ops: {push: {label: "追加 push", args: [V, X], query: true}, pop: {label: "取り出す pop", args: [V], query: true}, meld: {label: "合わせる meld", args: [V, ["w", "合わせる版"]], query: true},
        top: {label: "先頭 top", args: [V], query: true}, size: {label: "個数 size", args: [V], query: true},
        build: {label: "まとめて作る build", args: [["list", "値の列（例 5,2,8。空は -）", "string"]], query: true}},
      examples: [
        {name: "C++ の使用例", input: {order: "greater", ops: [["push", 0, 4], ["push", 1, 1], ["push", 1, 7], ["meld", 2, 3], ["pop", 4], ["top", 1], ["top", 2], ["top", 3], ["top", 4], ["top", 5], ["size", 4], ["size", 5]]}},
        {name: "build と枝分かれ", input: {order: "less", ops: [["build", "5,2,8,1,9"], ["pop", 1], ["push", 1, 7], ["top", 2], ["top", 3], ["size", 1]]}},
      ],
      points: ["join は右の背骨でたどった節点をコピーしてからつなぐので、元の版の節点は書きかえません。1 回で作る節点は O(log n) 個です。",
        "push は値 1 つの節点を作ってから join、pop は根の左右を meld した新しい根を返します。root は節点の番号で、0 が空です。",
        "build は新しい節点だけを 2 つずつ書きかえながら（コピーせず）join するので O(n) です。",
        "k 番目の最短路（Eppstein）のように、たくさんの版のヒープを少しずつ変えて持つときに使います。"],
      omissions: ["C++ の root はこのオブジェクト専用の番号です。図は版の番号と root を並べます。", "push では、作った節点が top 側になるとそれもコピーします。図の版は 30 個まで、1 つのヒープは 16 個までです。"],
    }),
    variant("radix_heap", "ヒープ・優先度付きキュー", {
      title: "Radix Heap（取り出す値が単調なヒープ）", keywords: "radix heap 基数ヒープ dijkstra 単調 バケット xor",
      fields: [{key: "items", label: "最初の組（1 行に キー 値）", type: "rows", hint: "キーは 0〜10^9 の整数、値は文字列。0〜12 組。"}], stageNote: "キー ⊕ last_ の最上位ビットでバケットに分ける", legend: [LEGEND.now],
      ops: {push: {label: "追加 push", args: [["key", "キー（last_ 以上）"], ["value", "値", "string"]]}, pop: {label: "取り出す pop", args: [], query: true},
        top: {label: "先頭 top_key・top_value", args: [], query: true}, size: {label: "個数 size", args: [], query: true}},
      examples: [
        {name: "取り出すたびに配り直す", input: {items: [[5, "a"], [3, "b"], [9, "c"], [3, "d"]], ops: [["pop"], ["pop"], ["push", 4, "e"], ["top"], ["pop"], ["pop"]]}},
        {name: "Dijkstra のように使う", input: {items: [[0, "s"]], ops: [["pop"], ["push", 7, "a"], ["push", 2, "b"], ["pop"], ["push", 5, "c"], ["push", 9, "d"], ["pop"], ["pop"], ["size"]]}},
      ],
      points: ["キーは符号なし整数で、push するキーは最後に取り出したキー last_ 以上でなければなりません（Dijkstra 法のように取り出す値が単調なときに使います）。",
        "キー x は x ⊕ last_ の最上位ビットの位置 + 1 のバケットに入ります（x = last_ ならバケット 0）。",
        "取り出すときバケット 0 が空なら、空でない最小のバケット i の最小値を新しい last_ にし、そのバケットの中身を配り直します。どの要素も i より小さいバケットへ移るので、1 つの要素が動くのはキーの bit 数回までです。",
        "pop はバケット 0 の末尾を取るので、同じキーどうしは後に入れたものから出ます。"],
      omissions: ["図のキーは uint32_t で、0〜10^9 にしています（C++ は 32 bit か 64 bit の符号なし整数）。値は文字列です。", "C++ は iwiwi/radix-heap の pair_radix_heap をそのまま使います（MIT License）。図の要素は 20 個までです。"],
    }),
    variant("erasable_priority_queue", "ヒープ・優先度付きキュー", {
      title: "Erasable Priority Queue（遅延削除つき）", keywords: "erasable priority queue 削除可能 優先度付きキュー 遅延削除 2 本のヒープ",
      fields: [{key: "values", label: "最初の値", type: "numbers", hint: "−999〜999 の整数を 0〜12 個。"}, ORDER_HEAP()], stageNote: "消す値は deleted_ に入れ、top が等しい間だけ取り除く", legend: [LEGEND.now, LEGEND.changed],
      ops: {push: {label: "追加 push", args: [X]}, erase: {label: "1 個削除 erase", args: [X], query: true, hint: "なければ false。"}, top: {label: "先頭 top", args: [], query: true},
        pop: {label: "取り出す pop", args: [], query: true}, size: {label: "個数 size", args: [], query: true}},
      examples: [
        {name: "消した値が top に来たら取り除く", input: {values: [5, 3, 9, 9], order: "less", ops: [["erase", 9], ["top"], ["erase", 5], ["erase", 7], ["pop"], ["top"], ["size"]]}},
        {name: "最小が top", input: {values: [4, 1, 6, 1, 8], order: "greater", ops: [["erase", 6], ["erase", 1], ["top"], ["pop"], ["top"]]}},
      ],
      points: ["std::priority_queue を 2 本持ちます。heap_ には入れた値、deleted_ には消す予定の値を入れ、counts_（std::map）で今ある個数を数えます。",
        "erase(x) は counts_ にあれば deleted_ に入れて true、なければ false です。同じ値が複数あれば 1 個だけ消します。",
        "top・pop・erase のたびに、2 本の top が等しい間は両方から取り出します（clean）。消す予定の値が top に来たときだけ実際に取り除くので、どの操作も償却 O(log n) です。"],
      omissions: ["図は 2 本のヒープを、top を左にした順で並べています。std::priority_queue の中の配列の並びは描きません。"],
    }),
    variant("double_ended_priority_queue", "ヒープ・優先度付きキュー", {
      title: "Double-Ended Priority Queue（最小と最大の両方）", keywords: "double ended priority queue 両端優先度付きキュー min max multiset interval heap",
      fields: [{key: "values", label: "最初の値", type: "numbers", hint: "−999〜999 の整数を 0〜16 個。"}], stageNote: "std::multiset の両端", legend: [LEGEND.now, LEGEND.changed],
      ops: {push: {label: "追加 push", args: [X]}, min: {label: "最小 min", args: [], query: true}, max: {label: "最大 max", args: [], query: true},
        pop_min: {label: "最小を取る pop_min", args: []}, pop_max: {label: "最大を取る pop_max", args: []}, size: {label: "個数 size", args: [], query: true}},
      examples: [
        {name: "C++ の使用例", input: {values: [4, 1, 4, 9], ops: [["pop_max"], ["pop_min"], ["min"], ["max"], ["size"]]}},
        {name: "同じ値は 1 個ずつ", input: {values: [2, 2, 2, 5], ops: [["pop_min"], ["min"], ["push", 7], ["pop_max"], ["pop_max"], ["max"], ["size"]]}},
      ],
      points: ["std::multiset に入れて、*begin() を最小、*rbegin() を最大として O(1) で参照します。",
        "pop_min・pop_max は端の 1 個だけを erase します（O(log n)）。同じ値が複数あっても 1 個です。",
        "push は O(log n) で、同じ値の後ろに入ります。"],
      omissions: ["C++ は Compare を受け取ります。図は std::less の整数だけです。空の min・max・pop は assert です（図ではエラー）。"],
    }),
    variant("partially_retroactive_priority_queue", "ヒープ・優先度付きキュー", {
      title: "Partially Retroactive Priority Queue（過去の操作を足し引きする）", keywords: "partially retroactive priority queue 部分遡及 優先度付きキュー bridge 過去の操作",
      fields: [{key: "times", label: "登録する時刻", type: "numbers", hint: "−9999〜9999 の整数を 1〜12 個（重複は 1 つ）。"}], stageNote: "insert は「最後まで残る」か「途中で消える」。bridge で影響を区切る",
      legend: [LEGEND.now, LEGEND.changed],
      ops: {insert: {label: "過去へ insert", args: [["t", "時刻 t"], ["key", "キー"]], query: true, hint: "その時刻に操作があれば false。"},
        insert_delete_min: {label: "過去へ delete-min", args: [["t", "時刻 t"]], query: true, hint: "空から取り出すことになるなら false。"},
        erase: {label: "その時刻の操作を消す erase", args: [["t", "時刻 t"]], query: true}, min: {label: "いまの最小 min", args: [], query: true},
        size: {label: "いまの個数 size", args: [], query: true}, contains_operation: {label: "操作があるか contains_operation", args: [["t", "時刻 t"]], query: true}},
      examples: [
        {name: "C++ の使用例", input: {times: [1, 3, 4, 8], ops: [["insert", 1, 5], ["insert", 4, 2], ["insert_delete_min", 8], ["min"], ["size"], ["insert", 3, 1], ["min"], ["size"], ["erase", 8], ["min"], ["size"]]}},
        {name: "取り出しすぎは false", input: {times: [1, 2, 3, 4, 5], ops: [["insert", 2, 7], ["insert_delete_min", 1], ["insert_delete_min", 3], ["insert", 1, 4], ["insert_delete_min", 5], ["erase", 2], ["min"], ["size"]]}},
      ],
      points: ["時刻を先に登録し、過去の時刻へ insert(t, key)・insert_delete_min(t) を足したり、erase(t) で消したりできます。問い合わせ min・size は現在（すべての操作のあと）だけです。",
        "各 insert は最後まで残る（live）か途中で消える（dead）かです。境界 j の重み = j より前の dead の insert の数 − delete-min の数で、重み 0 の境界を bridge と呼びます。",
        "過去へ insert すると、直前の bridge より後ろの dead の最大と比べ、大きい方が最後まで残ります。delete-min を足すと、次の bridge より前の live の最小が消えます。",
        "どこかで空のキューから取り出すことになる変更は、履歴を変えずに false を返します。更新は O(log m)、min・size は O(1) です（m は登録した時刻の数）。"],
      omissions: ["C++ は区間木（live の最小・dead の最大・残高の最小）と遅延セグメント木（境界の重み）を使います。図は同じ値を表で見せ、木そのものは描きません。", "図の時刻は 12 個までです。"],
    }),
  ];
  const GROUP_ORDER = ["標準コンテナと座標", "順位つきの平衡二分探索木", "列を扱う木", "永続データ構造", "ヒープ・優先度付きキュー"];
  const ORDER_OF = ["set", "multiset", "map", "compression", "statistics", "treap", "rbst", "ordered_set", "splay_tree", "red_black_tree", "weight_balanced_tree",
    "implicit_treap", "lazy_reversible_treap", "lazy_balanced_bst", "rbst_segment_tree", "persistent_lazy_rbst", "finger_tree", "dynamic_bit_vector",
    "persistent_stack", "persistent_queue", "persistent_segment_tree", "persistent_order_statistics", "persistent_balanced_bst",
    "leftist_heap", "skew_heap", "persistent_leftist_heap", "radix_heap", "erasable_priority_queue", "double_ended_priority_queue", "partially_retroactive_priority_queue"];
  const modes = [...coreModes, ...variantModes].sort((a, b) => GROUP_ORDER.indexOf(a.menuGroup) - GROUP_ORDER.indexOf(b.menuGroup) || ORDER_OF.indexOf(a.id) - ORDER_OF.indexOf(b.id));
  Viewer.start({folder: "ordered_structure", category: "ordered_structure", categoryName: "平衡二分探索木・永続データ構造", groupId: "data-structures", groupName: "データ構造",
    defaultMode: "set", modes});
})();
