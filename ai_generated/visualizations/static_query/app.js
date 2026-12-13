/* 静的クエリ・順序統計・集合管理（static_query）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * Sparse Table・単調スタック・単調キュー・スライド窓・SWAG・SWAG Deque の 6 件は model.js（StaticQueryModel）、
 * 残りの 16 件は variants_model.js（StaticQueryVariants）の計算モデルを使い、図をこのファイルで描く。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, StaticQueryModel, StaticQueryVariants */
(function () {
  "use strict";
  const F = Figures, M = StaticQueryModel, VM = StaticQueryVariants, LEGEND = F.LEGEND;
  const docs = name => `../../docs/static_query/${name}.md`, code = name => `../../static_query/${name}.hpp`;
  const L = ["l", "左端 l"], R = ["r", "右端 r（含まない）"], X = ["x", "値 x"];
  const ORDER = {key: "order", label: "比較 Compare", type: "choice", options: [["min", "std::less（最小）"], ["max", "std::greater（最大）"]]};
  const VALUES = (max, extra = "") => ({key: "values", label: "配列 a", type: "numbers", hint: `−1000〜1000 の整数を 1〜${max} 個。${extra}`});

  // ---- 基本の 6 件（model.js） -----------------------------------------------------
  const pair = x => `${x.value}（i=${x.index}）`;
  const nodeText = x => `${x.value}(積 ${x.aggregate === "" ? "ε" : x.aggregate})`;
  // 変化の欄は C++ のメンバー名で出す
  function coreState(s) {
    const state = {};
    if (s.mode === "sparse") (s.table || []).forEach((row, k) => row.forEach((x, i) => { state[`table_[${k}][${i}]`] = x; }));
    else if (s.mode === "stack") { state["data_（候補）"] = s.candidates.map(pair).join(" ") || "空"; state["処理した個数"] = s.count; }
    else if (s.mode === "queue" || s.mode === "window") {
      state["data_（候補）"] = s.candidates.map(pair).join(" ") || "空"; state.left_ = s.left; state.right_ = s.items.length;
      if (s.mode === "window") state.result = s.outputs.map(x => x.value).join(" ") || "空";
    } else { state.front_ = s.front.map(nodeText).join(" ") || "空"; state.back_ = s.back.map(nodeText).join(" ") || "空"; }
    return state;
  }
  const inner = frames => (frames.length > 2 ? frames.slice(1, -1) : frames.slice(-1));
  const show = x => (x === "" ? "ε（空文字）" : x);
  function coreRun(id, input) {
    const needsValues = ["sparse", "stack", "window"].includes(id), a = needsValues ? input.values : [];
    if (needsValues && (!Array.isArray(a) || a.length < 1 || a.length > 16 || a.some(x => !Number.isInteger(x) || Math.abs(x) > 1000)))
      throw new Error("配列 a は −1000〜1000 の整数を 1〜16 個入れてください。");
    const k = id === "window" ? input.k : 3;
    if (!Number.isInteger(k) || k < 1 || k > 16) throw new Error("窓幅 k は 1〜16 の整数にしてください。");
    let s = M.create(id, a, {order: input.order || "min", strict: (input.strict || "strict") === "strict", direction: input.direction || "previous", aggregation: input.aggregation || "sum", k});
    const steps = [], answers = {};
    const add = (frames, op) => frames.forEach(f => steps.push({title: f.title, detail: f.detail, op, state: coreState(f.state), s: f.state, active: f.active || [], line: f.line}));
    const first = {sparse: ["配列 a を受け取る", "段 0 は a そのもの、段 k は長さ 2^k の区間の最小です。前の段の 2 マスから作ります。"],
      stack: ["入力を受け取る", `${input.direction === "next" ? "右から左" : "左から右"}へ 1 つずつ読み、候補のスタックで最も近い条件を満たす要素を答えます。`],
      window: ["入力を受け取る", `左から 1 つずつ読み、長さ ${k} の窓ができるたびに最良値を出します。`],
      queue: ["空の単調キュー", "push(x) で末尾に足し、pop() で論理的な先頭を取り除きます。最良値の候補だけを data_ に残します。"],
      swag: ["空の SWAG", "front_ と back_ の 2 本のスタックで、列（キュー）の積を保ちます。"],
      swag_deque: ["空の SWAG Deque", "front_ の逆順と back_ をつないだものが論理列です。"]}[id];
    // Sparse Table は構築の手順を見せるので、最初の手順は空の表にする
    const shown = id === "sparse" ? {...s, table: []} : s;
    steps.push({title: first[0], detail: first[1], op: -1, state: coreState(shown), s: shown, active: []});
    const apply = (request, op) => { const r = M.run(s, request); add(inner(r.frames), op); s = r.state; return r.result; };
    if (id === "sparse") apply({type: "build"}, -1);
    if (id === "stack" || id === "window") {
      // 操作列のない図解：最初の手順だけが初期状態で、読む手順は「実行」（op 0）にまとめる
      while (s.cursor < a.length) apply({type: "step"}, 0);
      return {steps, answers, result: id === "stack" ? {indices: s.answers} : {minimum: s.outputs.map(x => x.value), argmin: s.outputs.map(x => x.index)}};
    }
    const ops = input.ops || [];
    if (ops.length > 40) throw new Error("操作は 40 個までにしてください。");
    let pushes = 0;
    ops.forEach((op, j) => {
      const [name, ...args] = op, where = `${j + 1} 番目の操作（${op.join(" ")}）：`;
      try {
        if (/^push/.test(name)) {
          if (!Number.isInteger(args[0]) || Math.abs(args[0]) > 1000) throw new Error("値は −1000〜1000 の整数にしてください。");
          if (++pushes > 16) throw new Error("図では追加を 16 回までにしています。");
        }
        if (id === "sparse") answers[j] = apply({type: "query", l: args[0], r: args[1]}, j);
        else if (name === "size") {
          const size = M.logical(s).length;
          steps.push({title: `size() = ${size}`, detail: id === "queue" ? "論理的な列の長さ right_ − left_ です（候補の数ではありません）。" : "front_ と back_ の大きさの和です。", op: j, state: coreState(s), s, active: []});
          answers[j] = size;
        } else if (id === "queue") {
          const result = apply({type: name === "best" || name === "best_index" ? "query" : name, value: args[0]}, j);
          if (name === "best") answers[j] = result;
          if (name === "best_index") { answers[j] = s.candidates[0].index; last(steps).title = `best_index() = ${s.candidates[0].index}`; }
        } else {
          const result = apply({type: name === "prod" ? "query" : name, value: args[0]}, j);
          if (name === "prod") answers[j] = show(result);
        }
      } catch (error) { throw new Error(where + error.message); }
    });
    return {steps, answers};
  }
  const last = list => list[list.length - 1];

  function drawCore(el, step, prev, context) {
    const s = step.s, p = prev && prev.s, active = new Set(step.active);
    if (s.mode === "sparse") {
      F.strip(el, {values: s.a, title: "配列 a", active: i => !!s.range && i >= s.range[0] && i < s.range[1]});
      if (!s.table.length) el.append(F.block("table_[k][l]", context.h("p", {class: "figure-empty"}, "まだ段がありません。構築の手順で段 0 から 1 段ずつ作ります。")));
      else F.grid(el, {rows: s.table, prev: p && p.table, active: (k, i) => active.has(`${k}:${i}`), rowLabel: k => `k = ${k}（幅 ${2 ** k}）`, colLabel: i => `l = ${i}`,
        title: `table_[k][l]：[l, l + 2^k) の${s.order === "min" ? "最小" : "最大"}`});
      if (s.blocks && s.blocks.length) {
        const k = Math.log2(s.blocks[0][1] - s.blocks[0][0]);
        F.levels(el, {cols: s.a.length, title: "問い合わせを覆う 2 区間（重なってよい）", rows: s.blocks.map(([l, r]) => [{start: l, span: r - l, range: `table_[${k}][${l}]：[${l}, ${r})`, value: s.table[k][l], state: "now"}])});
      }
    } else if (s.mode === "stack") {
      const left = s.direction === "previous";
      F.strip(el, {values: s.a, title: `入力 a（${left ? "左 → 右" : "右 → 左"}に読む）`, active: i => active.has(i), state: i => (s.answers[i] === null ? "" : "later")});
      F.strip(el, {values: s.candidates.map(x => x.value), title: "候補のスタック（左が底、右が頂上）", label: i => `i=${s.candidates[i].index}`, active: i => active.has(s.candidates[i].index)});
      F.strip(el, {values: s.answers.map(x => (x === null ? "·" : x)), prev: p && p.answers.map(x => (x === null ? "·" : x)), title: "答え（−1 は該当なし、· はまだ）", label: i => `ans[${i}]`});
    } else if (s.mode === "queue" || s.mode === "window") {
      const stream = s.mode === "window" ? s.a : s.items;
      F.strip(el, {values: stream, title: s.mode === "window" ? `入力 a（窓幅 ${s.k}。灰色は窓から出た要素）` : "追加した要素（灰色は pop 済み）",
        active: i => active.has(i), state: i => (i < s.left || i >= s.items.length ? "outside" : "")});
      F.strip(el, {values: s.candidates.map(x => x.value), title: "候補 data_（左端が最良値）", label: i => `i=${s.candidates[i].index}`, active: i => active.has(s.candidates[i].index)});
      if (s.mode === "window") F.strip(el, {values: s.outputs.map(x => x.value), title: "出力（窓ごとの最良値）", label: i => `[${s.outputs[i].l},${s.outputs[i].r})`});
    } else {
      const logical = s.rebuildSource || (s.transferring ? s.back.concat(s.front.slice().reverse()) : s.front.slice().reverse().concat(s.back));
      F.strip(el, {values: logical.map(x => x.value), title: s.rebuildSource ? "論理列（作り直す前の並び）" : s.mode === "swag" ? "論理キュー（左が先頭）" : "論理 Deque（左が先頭）",
        label: i => `i=${logical[i].index}`, active: i => active.has(logical[i].index)});
      F.strip(el, {values: s.front.map(x => x.value), title: "front_（左が底、右が頂上。先頭側）", label: i => `積 ${s.front[i].aggregate}`, active: i => active.has(s.front[i].index)});
      F.strip(el, {values: s.back.map(x => x.value), title: "back_（左が底、右が頂上。末尾側）", label: i => `積 ${s.back[i].aggregate}`, active: i => active.has(s.back[i].index)});
    }
  }
  function core(id, menuGroup, def) {
    return {answerHeads: ["操作", "戻り値"], legend: [LEGEND.now, LEGEND.changed], ...def, id, menuGroup, doc: docs(def.name), source: code(def.name),
      run: input => coreRun(id, input), draw: drawCore};
  }
  const AGGREGATION = {key: "aggregation", label: "演算 op", type: "choice", options: [["sum", "和（+）"], ["concat", "文字列の連結（順序が見える）"]]};
  const coreModes = [
    core("sparse", "区間の積・最小", {
      name: "sparse_table", title: "Sparse Table（冪等な区間の最小）", keywords: "sparse table スパーステーブル RMQ 区間最小 冪等 doubling",
      fields: [VALUES(16), ORDER], stageNote: "段 k は長さ 2^k の区間", code: M.code.sparse,
      ops: {prod: {label: "区間の積 prod", args: [L, R], query: true, hint: "[l, r) の最小（最大）。l = r なら単位元 e() です。"}},
      examples: [
        {name: "C++ の使用例", input: {values: [3, 1, 1, 2], order: "min", ops: [["prod", 0, 4], ["prod", 3, 4]]}},
        {name: "重なる 2 区間で答える", input: {values: [4, 2, 2, 5, 1, 3, 1, 6], order: "min", ops: [["prod", 1, 7], ["prod", 2, 5], ["prod", 3, 3]]}},
        {name: "最大でも同じ形", input: {values: [5, 1, 4, 1, 3, 8, 2, 7], order: "max", ops: [["prod", 0, 8], ["prod", 2, 6]]}},
      ],
      points: ["table_[k][l] は [l, l + 2^k) の積です。段 k は段 k − 1 の 2 マス（l と l + 2^(k−1)）から作ります。",
        "prod(l, r) は k = ⌊log₂(r − l)⌋ として、[l, l + 2^k) と [r − 2^k, r) の 2 区間の積です。2 区間は重なってよいので O(1) です。",
        "重なりを 2 回数えても答えが変わらない、冪等な演算（min・max・gcd・AND・OR など）だけに使えます。和には Disjoint Sparse Table を使います。",
        "構築は O(n log n) の時間と空間です。値を変えたら build(a) で作り直します。"],
      omissions: ["図の演算は min と max だけです。C++ は SparseTable<S, op, e> で冪等な演算 op と単位元 e を受け取ります。",
        "空区間の答えは e() です。図では min のとき ∞、max のとき −∞ と書きます。", "get(p)・all_prod()・size()・build(a) は図の操作にありません。"],
    }),
    core("stack", "単調な候補・スライド窓", {
      name: "monotonic_stack", title: "単調スタック（最も近い条件を満たす要素）", keywords: "monotonic stack 単調スタック previous smaller next greater 最近傍 nearest",
      code: M.code.stack,
      fields: [VALUES(16), ORDER,
        {key: "strict", label: "同じ値の扱い", type: "choice", options: [["strict", "厳密（strict = true）"], ["nonstrict", "同じ値も条件を満たす（strict = false）"]]},
        {key: "direction", label: "向き", type: "choice", options: [["previous", "左側を探す previous_better_indices"], ["next", "右側を探す next_better_indices"]]}],
      stageNote: "候補は底から頂上へ単調", resultLabels: {indices: "各添字の答え（−1 は該当なし）"},
      legend: [LEGEND.now, ["later", "答えが決まった要素"], LEGEND.changed],
      examples: [
        {name: "C++ の使用例（左側・厳密）", input: {values: [3, 1, 1, 2], order: "min", strict: "strict", direction: "previous"}},
        {name: "C++ の使用例（右側・同じ値を含む）", input: {values: [3, 1, 1, 2], order: "min", strict: "nonstrict", direction: "next"}},
        {name: "左側のより大きい要素", input: {values: [4, 2, 2, 5, 1, 3, 1, 6], order: "max", strict: "strict", direction: "previous"}},
      ],
      points: ["新しい値 x を見るたびに、条件を満たさない候補を頂上から取り除きます。残った頂上が x に最も近い答えです。その後 x を積みます。",
        "std::less・厳密なら「a[j] < x」の j を探します。厳密でなければ「a[j] ≤ x」です。同じ値を入れて切り替えると違いが見えます。",
        "取り除いた候補は、x がある限り後の要素の答えにもなりません。各要素は 1 回積まれ高々 1 回取り除かれるので、全体で O(n) です。",
        "MonotonicStack::push(x) は左側の答えを返します。右側は next_better_indices が右から左へ同じ手順で求めます。"],
      omissions: ["図の比較は std::less と std::greater だけです。C++ は任意の Compare を受け取ります。", "candidates()・processed_count()・clear() は図にありません。",
        "擬似コードの「t が x より良い」は strict = true のときの条件です。strict = false では「t が x と同じか、より良い」ときに抜けます。読む順は previous_better_indices が左から、next_better_indices が右からです。"],
    }),
    core("queue", "単調な候補・スライド窓", {
      name: "monotonic_queue", title: "単調キュー（FIFO の最良値）", keywords: "monotonic queue 単調キュー deque 最小値 キュー sliding",
      fields: [ORDER], stageNote: "候補は先頭が最良",
      legend: [LEGEND.now, LEGEND.outside, LEGEND.changed],
      ops: {push: {label: "末尾に追加 push", args: [X]}, pop: {label: "先頭を削除 pop", args: []},
        best: {label: "最良値 best", args: [], query: true}, best_index: {label: "最良値の添字 best_index", args: [], query: true},
        size: {label: "論理的な長さ size", args: [], query: true}},
      examples: [
        {name: "C++ の使用例", input: {order: "min", ops: [["push", 4], ["push", 2], ["push", 2], ["pop"], ["size"], ["best"], ["best_index"]]}},
        {name: "候補にない要素を pop する", input: {order: "min", ops: [["push", 5], ["push", 3], ["push", 4], ["pop"], ["best"], ["pop"], ["best"]]}},
        {name: "最大値のキュー", input: {order: "max", ops: [["push", 1], ["push", 3], ["push", 2], ["best"], ["pop"], ["pop"], ["best"]]}},
      ],
      points: ["push(x) は、x より悪い候補を末尾から取り除いてから x を足します。悪い候補は x より先に出ていくので、もう最良値になりません。",
        "同じ値は取り除きません。先に入った（添字の小さい）方が best_index() になります。",
        "pop() は論理的な先頭 left_ を 1 つ進めます。先頭の候補の添字が left_ と同じときだけ候補も取り除きます。",
        "各要素は候補に 1 回入り高々 1 回出るので、操作はならし O(1) です。"],
      omissions: ["図の比較は std::less と std::greater だけです。", "図は追加を 16 回までに限ります。candidates()・empty()・clear() は図の操作にありません。"],
    }),
    core("window", "単調な候補・スライド窓", {
      name: "sliding_window_minimum", title: "スライド窓の最小値", keywords: "sliding window minimum スライド最小値 スライド窓 argmin 単調キュー",
      fields: [VALUES(16), {key: "k", label: "窓幅 k", type: "number", hint: "1〜16 の整数。"}, ORDER],
      stageNote: "窓を 1 つずつ右へ", resultLabels: {minimum: "sliding_window_minimum(a, k)", argmin: "sliding_window_argmin(a, k)"}, code: M.code.window,
      legend: [LEGEND.now, LEGEND.outside, LEGEND.changed],
      examples: [
        {name: "C++ の使用例", input: {values: [4, 2, 2, 5, 1], k: 3, order: "min"}},
        {name: "同じ値は左を答える", input: {values: [3, 1, 4, 1, 5, 9, 2, 6], k: 3, order: "min"}},
        {name: "窓の最大値", input: {values: [1, 3, 2, 5, 4, 1, 1, 7], k: 4, order: "max"}},
      ],
      points: ["単調キューに a を左から入れます。窓が k 個になったら最良値を出し、次の要素を入れる前に最も古い要素を pop します。",
        "argmin は元の配列の添字です。同じ値なら最も左を答え、それが窓から出たら次の同じ値に移ります。",
        "各要素は候補に 1 回入り高々 1 回出るので、全体で O(n) です。"],
      omissions: ["a の長さが k 未満なら答えは空です。", "図の比較は std::less と std::greater だけです。",
        "擬似コードは MonotonicQueue の pop()・push(x)・best() を展開して書いています。l と r は、窓の左端と右端の添字（C++ の left_・right_）です。"],
    }),
    core("swag", "単調な候補・スライド窓", {
      name: "swag", title: "SWAG（2 本のスタックで作るキュー）", keywords: "SWAG sliding window aggregation 2 スタック キュー 集約 非可換",
      fields: [AGGREGATION], stageNote: "front_ は逆向きに積む",
      ops: {push: {label: "末尾に追加 push", args: [X]}, pop: {label: "先頭を削除 pop", args: []},
        prod: {label: "全体の積 prod", args: [], query: true}, size: {label: "要素数 size", args: [], query: true}},
      examples: [
        {name: "連結で順序を確かめる", input: {aggregation: "concat", ops: [["push", 1], ["push", 2], ["push", 3], ["prod"], ["pop"], ["prod"], ["push", 4], ["prod"]]}},
        {name: "移し替えは front_ が空のときだけ", input: {aggregation: "sum", ops: [["push", 5], ["push", 1], ["pop"], ["push", 7], ["pop"], ["prod"], ["pop"], ["prod"]]}},
      ],
      points: ["push(x) は back_ に積み、back_ の累積は op(前の累積, x) です。",
        "pop() は front_ の頂上を取ります。front_ が空なら back_ の要素をすべて front_ へ移し、front_ の累積は op(x, 前の累積) で作ります。",
        "prod() は op(front_ の累積, back_ の累積) です。演算の向きを守るので、行列の積や関数の合成のような非可換な演算にも使えます。",
        "各要素は高々 1 回移るので、pop はならし O(1)（1 回の移し替えは O(n)）です。"],
      omissions: ["図の演算は和と文字列の連結だけです。C++ は SWAG<S, op, e> でモノイドを受け取ります（使用例はアフィン関数の合成）。",
        "front()・back()・clear() は図の操作にありません。図は追加を 16 回までに限ります。"],
    }),
    core("swag_deque", "単調な候補・スライド窓", {
      name: "swag_deque", title: "SWAG Deque（両端の追加・削除）", keywords: "SWAG deque 両端キュー 集約 半分ずつ 再構築",
      fields: [AGGREGATION], stageNote: "空になった側は半分ずつ作り直す",
      ops: {push_front: {label: "先頭に追加 push_front", args: [X]}, push_back: {label: "末尾に追加 push_back", args: [X]},
        pop_front: {label: "先頭を削除 pop_front", args: []}, pop_back: {label: "末尾を削除 pop_back", args: []},
        clear: {label: "空にする clear", args: []}, prod: {label: "全体の積 prod", args: [], query: true}, size: {label: "要素数 size", args: [], query: true}},
      examples: [
        {name: "両端から交互に消す", input: {aggregation: "concat", ops: [["push_back", 1], ["push_back", 2], ["push_back", 3], ["push_back", 4], ["pop_front"], ["prod"], ["pop_back"], ["prod"], ["pop_front"], ["prod"]]}},
        {name: "C++ の使用例と同じ並べ方", input: {aggregation: "concat", ops: [["push_back", 3], ["push_front", 2], ["prod"], ["pop_back"], ["prod"], ["push_front", 0], ["prod"], ["pop_front"], ["pop_front"], ["prod"]]}},
      ],
      points: ["front_ の逆順と back_ をつないだものが論理列です。push_front は front_ に op(x, 前の累積)、push_back は back_ に op(前の累積, x) で積みます。",
        "取り除く側のスタックが空なら、論理列を半分に分けて両方を作り直します（pop_front なら先頭側に ⌈n/2⌉ 個）。",
        "全部を片側に移すと、両端から交互に消すたびに作り直しが続きます。半分ずつ残すので操作はならし O(1) です。",
        "prod() は op(front_ の累積, back_ の累積) です。"],
      omissions: ["図の演算は和と文字列の連結だけです。C++ は SWAGDeque<S, op, e> でモノイドを受け取ります（使用例はアフィン関数の合成）。",
        "front()・back() は図の操作にありません。図は追加を 16 回までに限ります。"],
    }),
  ];

  // ---- 移してきた 16 件（variants_model.js） ------------------------------------------
  // 図の部品（panel）を描く。tree は木、levels は段、grid は格子、strip は列、それ以外は表。
  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(p => p.title === panel.title);
      const hot = panel.hot || [];
      if (panel.tree) {
        const t = panel.tree, active = panel.active || [];
        if (!t.n) { target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, panel.empty || "節点がありません。"))); continue; }
        F.graph(target, {n: t.n, tree: true, edges: t.edges, labels: t.labels, sublabels: t.sub, topLabels: t.top, activeVertices: active,
          activeEdges: t.edges.map(([u, v], i) => (active.includes(u) && active.includes(v) ? i : -1)).filter(i => i >= 0),
          nodeClasses: Array.from({length: t.n}, (_, i) => (t.roots && t.roots[i] ? "root" : ""))}, null, {title: panel.title});
      } else if (panel.strip) F.strip(target, {values: panel.strip, prev: old && old.strip, active: i => hot.includes(i), title: panel.title, label: i => (panel.labels ? panel.labels[i] : i)});
      else if (panel.grid) F.grid(target, {rows: panel.grid, prev: old && old.grid, active: (r, c) => hot.some(([a, b]) => a === r && b === c), title: panel.title,
        rowLabel: r => (panel.rowLabels ? panel.rowLabels[r] : r), colLabel: c => (panel.colLabels ? panel.colLabels[c] : c)});
      else if (panel.levels) F.levels(target, {cols: panel.levels.cols, rows: panel.levels.rows, title: panel.title});
      else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
    }
  }
  function variant(id, menuGroup, def) {
    return {answerHeads: ["操作", "戻り値"], legend: [LEGEND.now, LEGEND.changed], ...def, id, menuGroup, doc: docs(def.name || id), source: code(def.name || id),
      run: input => VM.run(id, input), draw: drawPanels};
  }
  const P = ["p", "位置 p"], K = ["k", "順位 k（0 始まり）"], LOWER = ["lower", "下限 lower"], UPPER = ["upper", "上限 upper（含まない）"];
  const V = ["v", "版"], BIT = ["value", "値（0 か 1）"];
  const W12 = VALUES(12), W16 = VALUES(16);
  const TREE_LEGEND = [["root", "太枠：根"], LEGEND.now, ["edge-now", "いまたどっている辺"], LEGEND.changed];
  const variantModes = [
    variant("disjoint_sparse_table", "区間の積・最小", {
      title: "Disjoint Sparse Table（冪等でない演算の区間積）", keywords: "disjoint sparse table 区間和 非冪等 O(1) 区間積",
      fields: [W16], stageNote: "段 b は幅 2^(b+1) のブロックの中央から累積",
      ops: {prod: {label: "区間の積 prod", args: [L, R], query: true, hint: "[l, r) の和。l = r なら e() = 0 です。"}},
      examples: [
        {name: "区間和（旧ページの例）", input: {values: [2, 3, 5, 7, 11, 13], ops: [["prod", 1, 5], ["prod", 2, 2], ["prod", 3, 4]]}},
        {name: "中央をまたぐ区間", input: {values: [1, -2, 3, 4, -5, 6, 7, 8], ops: [["prod", 0, 8], ["prod", 3, 5], ["prod", 5, 7]]}},
      ],
      points: ["段 b では配列を幅 2^(b+1) のブロックに分け、各ブロックの中央 mid から左へ [i, mid) の積、右へ [mid, i] の積を持ちます。",
        "prod(l, r) は b = msb(l ⊕ (r − 1)) の段を見ます。l と r − 1 はその段の同じブロックの中央の左右に分かれるので、table_[b][l] と table_[b][r − 1] の 2 つを 1 回の op で合わせれば答えです。",
        "2 つの区間は重ならないので、和のような冪等でない演算でも O(1) で答えられます。構築は O(n log n) です。",
        "l = r は e()、r − l = 1 は a_[l] を表を引かずに返します。"],
      omissions: ["図の演算は和だけです。C++ は DisjointSparseTable<S, op, e> でモノイドを受け取ります。", "図は配列を 16 個までに限ります。"],
    }),
    variant("sqrt_tree", "区間の積・最小", {
      title: "Sqrt Tree（区間積を O(1)・構築 O(n log log n)）", keywords: "sqrt tree 平方分割 区間積 O(1) 層 prefix suffix between",
      fields: [W16], stageNote: "層ごとに prefix・suffix・between",
      ops: {prod: {label: "区間の積 prod", args: [L, R], query: true, hint: "[l, r) の和。l = r なら e() = 0 です。"}},
      examples: [
        {name: "1〜12 の区間和（旧ページの例）", input: {values: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12], ops: [["prod", 1, 11], ["prod", 4, 8], ["prod", 5, 5]]}},
        {name: "同じブロックの中の区間", input: {values: [3, 1, 4, 1, 5, 9, 2, 6, 5, 3, 5, 8, 9, 7, 9, 3], ops: [["prod", 4, 7], ["prod", 0, 16], ["prod", 9, 10]]}},
      ],
      points: ["長さを 2 の冪 base_ まで e() で埋め、大きさ 2^log の区間を幅 2^half のブロックに分ける層を、log を半分にしながら積みます。",
        "各ブロックはブロック内の prefix・suffix を持ち、between はブロック a〜b をまとめた積です。",
        "l と r − 1 の最上位の違うビットから、両端を別のブロックに分ける層を lookup_ で 1 回で選びます。答えは suffix[l]・between・prefix[r − 1] の高々 3 つの積です。",
        "層の数は O(log log n) で、構築も O(n log log n) です。"],
      omissions: ["図の演算は和だけです。C++ は SqrtTree<S, op, e> でモノイドを受け取ります。", "図は配列を 16 個までに限ります。"],
    }),
    variant("linear_rmq", "区間の積・最小", {
      title: "Linear RMQ（ブロックとマスクで O(1) の区間最小）", keywords: "linear RMQ 線形 RMQ argmin ビットマスク 単調スタック ブロック sparse table",
      fields: [VALUES(32), {key: "width", label: "ブロック幅", type: "choice", options: [["auto", "C++ と同じ（max(1, log n / 2)）"], ["1", "1"], ["2", "2"], ["3", "3"], ["4", "4"], ["8", "8"]]}],
      stageNote: "ブロック内はマスク、ブロック間は Sparse Table",
      ops: {argmin: {label: "最小の位置 argmin", args: [L, R], query: true, hint: "[l, r) の最小値の位置（同じ値なら左）。l = r なら −1 です。"}},
      examples: [
        {name: "16 要素（旧ページの例）", input: {values: [7, 3, 5, 2, 8, 1, 4, 1, 9, 6, 3, 2, 5, 0, 4, 8], width: "auto", ops: [["argmin", 2, 10], ["argmin", 6, 15], ["argmin", 4, 4]]}},
        {name: "ブロック内で完結する区間", input: {values: [5, 2, 7, 2, 9, 4, 1, 3], width: "4", ops: [["argmin", 1, 4], ["argmin", 4, 8], ["argmin", 0, 8]]}},
      ],
      points: ["配列を幅 w のブロックに分けます。各位置 i のマスクは、ブロックの先頭から i まで単調スタックを回したとき残る候補の集合です（a[i] < a[j] の j を取り除くので、同じ値は左が残ります）。",
        "ブロック内の区間 [l, r) の最小の位置は、マスク masks[r − 1] から l より前のビットを消した最下位のビット（ctz）です。",
        "ブロックをまたぐ区間は、両端のブロックの部分と、間のブロックの最小を引く Sparse Table の 3 つを比べます。",
        "ブロックは n / w 個なので Sparse Table は O(n) の大きさで済み、全体の構築は O(n) です。"],
      omissions: ["C++ のマスクは 64 bit 語で、幅は max(1, log n / 2) です。図はブロック幅を選べるようにし、自動のときは C++ と同じ幅にします。",
        "図は配列を 32 個までに限ります。C++ は比較 Compare を受け取ります（図は最小だけ）。"],
    }),
    variant("succinct_bit_vector", "ビット列とウェーブレット", {
      title: "簡潔ビットベクトル（rank・select）", keywords: "succinct bit vector 簡潔 ビットベクトル rank select popcount",
      fields: [{key: "n", label: "長さ n", type: "number", hint: "1〜48 の整数。"}, {key: "ones", label: "最初に 1 にする位置", type: "numbers", hint: "0〜n − 1 の位置を空白区切りで。"}],
      stageNote: "語ごとの 1 の個数を累積", legend: [LEGEND.now, LEGEND.changed],
      ops: {set: {label: "ビットを書く set", args: [P, BIT], hint: "書いたら build() し直すまで rank・select は使えません。"}, build: {label: "累積を作る build", args: []},
        get: {label: "ビットを読む get", args: [P], query: true}, rank: {label: "個数 rank", args: [["r", "位置 r（含まない）"], ["value", "数える値（0 か 1）"]], query: true, hint: "[0, r) の value の個数。"},
        select: {label: "位置 select", args: [K, ["value", "探す値（0 か 1）"]], query: true, hint: "k 番目（0 始まり）の value の位置。なければ −1。"}},
      examples: [
        {name: "rank と select（旧ページの例）", input: {n: 12, ones: [1, 3, 4, 7, 9], ops: [["build"], ["rank", 8, 1], ["select", 2, 1], ["select", 4, 0]]}},
        {name: "書きかえたら build し直す", input: {n: 20, ones: [0, 5, 6, 13], ops: [["build"], ["rank", 14, 1], ["set", 9, 1], ["build"], ["rank", 14, 1], ["select", 2, 1], ["select", 9, 1]]}},
      ],
      points: ["ビット列を語に分け、build() で prefix_[i] = 語 0〜i − 1 の 1 の個数を累積します。",
        "rank(r, 1) は prefix_[r / 語の幅] と、語の下位 r mod 語の幅 ビットの popcount の和です（O(1)）。rank(r, 0) は r − rank(r, 1) です。",
        "select(k, value) は rank(m + 1, value) > k となる最小の m を二分探索します（O(log n)）。value が k + 1 個なければ −1 です。",
        "set は built_ を false に戻します。build() するまで rank・select は使えません（C++ は assert）。"],
      omissions: ["C++ の語は 64 bit です。図は 1 語を 8 bit にして、語の境目が見えるようにしています。", "図は長さを 48 までに限ります。"],
    }),
    variant("wavelet", "ビット列とウェーブレット", {
      name: "wavelet_matrix", title: "Wavelet Matrix（区間の k 番目・個数）", keywords: "wavelet matrix ウェーブレット行列 kth smallest 区間 k 番目 range freq 座標圧縮",
      fields: [W12], stageNote: "上位ビットから段ごとに安定分割",
      ops: {access: {label: "値 access", args: [P], query: true}, kth_smallest: {label: "k 番目に小さい値 kth_smallest", args: [L, R, K], query: true, hint: "範囲外の k は nullopt です。"},
        count_less: {label: "x 未満の個数 count_less", args: [L, R, X], query: true}, count: {label: "x の個数 count", args: [L, R, X], query: true},
        range_freq: {label: "[lower, upper) の個数 range_freq", args: [L, R, LOWER, UPPER], query: true},
        predecessor: {label: "x 未満で最大 predecessor", args: [L, R, X], query: true}, successor: {label: "x 以上で最小 successor", args: [L, R, X], query: true}},
      examples: [
        {name: "区間の 2 番目（旧ページの例）", input: {values: [5, 1, 4, 1, 3, 8], ops: [["kth_smallest", 1, 6, 2], ["count_less", 0, 6, 4], ["predecessor", 0, 6, 4], ["successor", 0, 6, 6], ["access", 2]]}},
        {name: "個数を数える", input: {values: [3, 1, 4, 1, 5, 9, 2, 6, 5, 3, 5, 8], ops: [["count", 2, 11, 5], ["range_freq", 0, 12, 3, 6], ["kth_smallest", 4, 9, 0], ["kth_smallest", 4, 9, 5]]}},
      ],
      points: ["値を座標圧縮し、順位を上位ビットから見ます。各段で、見るビットが 0 の要素を前、1 の要素を後ろに、順序を保って並べ替えます（安定分割）。zeros_[d] は段 d の 0 の個数です。",
        "区間 [l, r) は次の段で、0 なら [rank0(l), rank0(r))、1 なら [zeros_ + rank1(l), zeros_ + rank1(r)) に移ります。",
        "kth_smallest は 0 の個数と k を比べて降りる側を決め、たどったビットが答えの順位です。count_less は順位 x のビットが 1 の段で、0 の側の個数を足します。",
        "どの問い合わせも段の数 O(log σ) 回の rank で済みます（σ は異なる値の数）。"],
      omissions: ["C++ の rank は、64 bit 語ごとの 1 の個数の累積と popcount で O(1) です。図は rank の数え方を省き、結果だけを使います。", "図は配列を 12 個までに限ります。"],
    }),
    variant("weighted_wavelet_matrix", "ビット列とウェーブレット", {
      title: "重み付き Wavelet Matrix（区間の重み和）", keywords: "weighted wavelet matrix 重み 区間和 sum less 小さい方から k 個の和",
      fields: [{key: "keys", label: "キー keys", type: "numbers", hint: "−1000〜1000 の整数を 1〜12 個。"}, {key: "weights", label: "重み weights", type: "numbers", hint: "keys と同じ個数の整数。"}],
      stageNote: "段ごとに並べ替えた重みの累積和",
      ops: {sum_less: {label: "キー < upper の重み和 sum_less", args: [L, R, ["upper", "上限 upper"]], query: true},
        range_sum: {label: "キーが [lower, upper) の重み和 range_sum", args: [L, R, LOWER, UPPER], query: true},
        sum_smallest: {label: "キーが小さい k 個の重み和 sum_smallest", args: [L, R, ["k", "個数 k"]], query: true, hint: "0 ≤ k ≤ r − l。同じキーは前の位置から取ります。"}},
      examples: [
        {name: "区間の重み和（旧ページの例）", input: {keys: [3, 1, 4, 1, 5, 2], weights: [10, 20, -3, 7, 5, 9], ops: [["range_sum", 0, 6, 1, 4], ["sum_smallest", 0, 6, 3], ["sum_less", 2, 6, 5]]}},
        {name: "同じキーは前から取る", input: {keys: [2, 2, 1, 2, 3], weights: [1, 10, 100, 1000, 5], ops: [["sum_smallest", 0, 5, 2], ["sum_smallest", 0, 5, 3]]}},
      ],
      points: ["Wavelet Matrix と同じ並べ替えをし、段 d の並びで重みの累積和 prefix_[d] を持ちます。",
        "sum_less は、順位のビットが 1 の段で、0 の側に行く要素の重み和を prefix_ の差で足します。",
        "sum_smallest は 0 の個数が k 以下なら 0 の側をすべて取り、残りを 1 の側で探します。最後の段で同じキーの残り k 個を足します。",
        "どれも O(log σ) です。"],
      omissions: ["C++ は重みの型 Weight を受け取ります。図は整数だけです。", "図は 12 個までに限ります。"],
    }),
    variant("wavelet_tree", "ビット列とウェーブレット", {
      title: "Wavelet Tree（値の範囲を半分ずつ分ける木）", keywords: "wavelet tree ウェーブレット木 kth smallest 区間 k 番目 値の範囲",
      fields: [W12], stageNote: "節点は値の範囲 [lo, hi) を半分に分ける", legend: TREE_LEGEND,
      ops: {kth_smallest: {label: "k 番目に小さい値 kth_smallest", args: [L, R, K], query: true}, count_less: {label: "x 未満の個数 count_less", args: [L, R, X], query: true},
        range_freq: {label: "[lower, upper) の個数 range_freq", args: [L, R, LOWER, UPPER], query: true}},
      examples: [
        {name: "区間の k 番目（旧ページの例）", input: {values: [4, 1, 4, 2, 7, 2], ops: [["kth_smallest", 1, 6, 2], ["range_freq", 1, 6, 2, 5]]}},
        {name: "count_less の打ち切り", input: {values: [5, 2, 8, 1, 9, 3, 7, 4], ops: [["count_less", 1, 7, 6], ["kth_smallest", 0, 8, 7], ["range_freq", 2, 6, 3, 9]]}},
      ],
      points: ["根は座標圧縮した順位の範囲 [0, σ) 全体を受け持ち、中央 mid で [lo, mid) と [mid, hi) の子に分けます。要素は順序を保って子に配ります。",
        "prefix[i] は節点の列の先頭 i 個のうち左の子へ行く個数です。区間 [l, r) は左の子で [prefix[l], prefix[r])、右の子で [l − prefix[l], r − prefix[r]) になります。",
        "kth_smallest は左の子に行く個数と k を比べて降ります。count_less は範囲がすべて x 未満の節点で r − l を足し、x 以上の節点は打ち切ります。",
        "木の高さは O(log σ) です。"],
      omissions: ["図は配列を 12 個までに限ります。C++ の WaveletTree<T> は値の型 T だけを受け取り、std::less の順で比べます。"],
    }),
    variant("fast_set", "整数の集合", {
      title: "Fast Set（64 分木の整数集合）", keywords: "fast set 64 分木 predecessor successor 整数集合 bitset van Emde Boas",
      fields: [{key: "n", label: "大きさ n", type: "number", hint: "1〜64 の整数。値は 0〜n − 1。"},
        {key: "word", label: "図の語の幅", type: "choice", options: [["4", "4 bit（段が増えて見やすい）"], ["8", "8 bit"], ["2", "2 bit"]]}],
      stageNote: "上の段の 1 bit は下の段の語 1 つが空でないこと",
      legend: [LEGEND.now, LEGEND.outside, LEGEND.changed],
      ops: {insert: {label: "追加 insert", args: [X], query: true, hint: "新しく入れたら true。"}, erase: {label: "削除 erase", args: [X], query: true},
        contains: {label: "含むか contains", args: [X], query: true}, next: {label: "x 以上で最小 next", args: [X], query: true, hint: "なければ n。"},
        prev: {label: "x 以下で最大 prev", args: [X], query: true, hint: "なければ −1。"}, size: {label: "要素数 size", args: [], query: true}},
      examples: [
        {name: "段をまたいで探す", input: {n: 40, word: "4", ops: [["insert", 3], ["insert", 17], ["insert", 33], ["next", 4], ["prev", 32], ["erase", 17], ["next", 4], ["prev", 16]]}},
        {name: "C++ の使用例と同じ考え方", input: {n: 64, word: "8", ops: [["insert", 3], ["insert", 40], ["insert", 63], ["next", 4], ["prev", 62], ["contains", 40]]}},
      ],
      points: ["段 0 は値ごとの 1 bit、段 h + 1 の bit は段 h の語 1 つが空でないことを表します。語の数が 1 になるまで段を積みます。",
        "insert は下の段から bit を立て、語がもともと空でなかったらそこで止めます。erase は bit を消し、語が空にならなければ止めます。",
        "next(x) は今の語で x 以上の 1 を探し、なければ上の段の次の bit へ上がります。見つかったら各段の最下位の 1 をたどって降ります。prev は最上位の 1 で同じことをします。",
        "C++ の語は 64 bit なので、段の数は log₆₄ n、操作は O(log₆₄ n) です。"],
      omissions: ["C++ の語は 64 bit です。図は語を 2・4・8 bit から選び、段が積み上がる様子を見えるようにしています。", "図は n を 64 までに限ります。"],
    }),
    variant("dynamic_bitset", "整数の集合", {
      title: "Dynamic Bitset（実行時の長さのビット列）", keywords: "dynamic bitset ビットセット シフト popcount find_next AND OR XOR",
      fields: [{key: "n", label: "長さ n", type: "number", hint: "1〜48 の整数。"}, {key: "ones", label: "最初に 1 にする位置", type: "numbers", hint: "0〜n − 1 の位置を空白区切りで。"}],
      stageNote: "語ごとに演算し、最後の語は trim",
      ops: {set: {label: "ビットを書く set", args: [P, ["v", "値（0 か 1）"]]}, flip: {label: "反転 flip", args: [P]}, test: {label: "読む test", args: [P], query: true},
        reset: {label: "すべて 0 reset", args: []}, count: {label: "1 の個数 count", args: [], query: true}, any: {label: "1 があるか any", args: [], query: true},
        and: {label: "&=", args: [["list", "相手の 1 の位置（例 2,6,10。空は -）", "string"]]}, or: {label: "|=", args: [["list", "相手の 1 の位置（例 2,6,10。空は -）", "string"]]},
        xor: {label: "^=", args: [["list", "相手の 1 の位置（例 2,6,10。空は -）", "string"]]}, not: {label: "~（すべて反転）", args: []},
        shl: {label: "<<（添字が大きい方へ）", args: [["k", "ずらす量"]]}, shr: {label: ">>（添字が小さい方へ）", args: [["k", "ずらす量"]]},
        find_next: {label: "p 以上の最初の 1 find_next", args: [P], query: true, hint: "なければ n。"}},
      examples: [
        {name: "シフトと XOR（旧ページの例）", input: {n: 18, ones: [0, 3, 7, 8, 17], ops: [["shl", 1], ["set", 6, 1], ["xor", "2,6,10"], ["shr", 3], ["find_next", 2], ["count"]]}},
        {name: "語をまたぐシフト", input: {n: 24, ones: [5, 6, 7], ops: [["shl", 3], ["shl", 9], ["shr", 12], ["not"], ["count"], ["find_next", 9]]}},
      ],
      points: ["n bit を語に分けて持ち、AND・OR・XOR・count は語ごとに 1 回の演算です（O(n / 語の幅)）。",
        "<< k は添字が大きい方へずらします。語を q = k / 語の幅 個ずらし、語の中で s = k mod 語の幅 bit ずらして、下の語からあふれた分をつなぎます。>> は逆向きです。",
        "最後の語の n 以上のビットは、~ や << のあとに trim で 0 に戻します。count や find_next に余計な 1 が入らないためです。",
        "find_next(p) は語の中で p 以上を残し、0 なら次の語へ進んで、最下位の 1（ctz）を返します。"],
      omissions: ["C++ の語は 64 bit です。図は 1 語を 8 bit にしています。", "図では & | ^ の相手を 1 の位置の列で指定し、結果を自分に書き戻す形（&= など）だけにしています。"],
    }),
    variant("binary_trie", "整数の集合", {
      title: "Binary Trie（全体 XOR と k 番目）", keywords: "binary trie 二分トライ XOR xor_all kth order_of_key 多重集合 最小 XOR",
      fields: [{key: "bits", label: "ビット数 Bits", type: "number", hint: "1〜5 の整数。値は 0〜2^Bits − 1。"}], stageNote: "上位ビットから 0・1 の子へ", legend: TREE_LEGEND,
      ops: {insert: {label: "追加 insert", args: [X]}, erase: {label: "1 個削除 erase", args: [X], query: true}, count: {label: "個数 count", args: [X], query: true},
        xor_all: {label: "全体に XOR xor_all", args: [X]}, kth: {label: "k 番目 kth", args: [K], query: true},
        kth_xor: {label: "x との XOR で k 番目 kth_xor", args: [K, X], query: true}, order_of_key: {label: "x 未満の個数 order_of_key", args: [X], query: true},
        size: {label: "要素数 size", args: [], query: true}},
      examples: [
        {name: "C++ の使用例", input: {bits: 3, ops: [["insert", 1], ["insert", 6], ["insert", 6], ["xor_all", 3], ["kth", 0], ["kth_xor", 0, 7], ["order_of_key", 5], ["erase", 5], ["count", 5]]}},
        {name: "最小の XOR を探す", input: {bits: 4, ops: [["insert", 9], ["insert", 3], ["insert", 12], ["kth_xor", 0, 10], ["kth_xor", 2, 10], ["erase", 3], ["kth_xor", 0, 10]]}},
      ],
      points: ["値を上位ビットから 0・1 の子にたどって格納します。各節点は下にある値の個数を持つので、多重集合です。",
        "xor_all(x) は格納した値を書きかえず、mask_ に x を XOR するだけです（O(1)）。いまの値は 格納値 ⊕ mask_ です。",
        "kth_xor(k, x) は key = x ⊕ mask_ のビットと同じ側の個数と k を比べて降ります。返すのはいまの値 v（v ⊕ x が k 番目に小さいもの）です。",
        "order_of_key(x) は x のビットが 1 の段で、いまの値のビットが 0 の側の個数を足します。どの操作も O(Bits) です。"],
      omissions: ["C++ は BinaryTrie<U, Bits> で既定は 64 bit です。図は Bits を 1〜5 に限ります。",
        "erase で個数が 0 になった節点も消さずに残ります（図では点線の辺）。clear()・empty() は図の操作にありません。"],
    }),
    variant("persistent_binary_trie", "整数の集合", {
      title: "永続 Binary Trie（版を分岐できる多重集合）", keywords: "persistent binary trie 永続 トライ 版 path copying kth xor",
      fields: [{key: "bits", label: "ビット数", type: "number", hint: "1〜4 の整数。値は 0〜2^bits − 1。"}], stageNote: "insert・erase は経路だけコピーして新しい根",
      legend: [["root", "太枠：この版で作った節点"], LEGEND.now, ["edge-now", "いまたどっている辺"]],
      ops: {insert: {label: "版 v に追加 insert", args: [V, X], query: true, hint: "新しい版の根（と版の番号）を返します。"},
        erase: {label: "版 v から 1 個削除 erase", args: [V, X], query: true, hint: "x がなければ nullopt で、版は増えません。"},
        count: {label: "版 v の x の個数 count", args: [V, X], query: true}, size: {label: "版 v の要素数 size", args: [V], query: true},
        kth: {label: "版 v で XOR 後の k 番目 kth", args: [V, K, ["mask", "xor_mask"]], query: true, hint: "値 ⊕ mask の k 番目（XOR したあとの値）を返します。"}},
      examples: [
        {name: "版を分岐する（旧ページの例）", input: {bits: 4, ops: [["insert", 0, 7], ["insert", 1, 2], ["insert", 1, 12], ["kth", 3, 0, 0], ["kth", 3, 1, 3], ["erase", 3, 7], ["size", 4], ["count", 3, 7]]}},
        {name: "古い版は変わらない", input: {bits: 3, ops: [["insert", 0, 5], ["insert", 1, 5], ["erase", 2, 5], ["count", 1, 5], ["count", 2, 5], ["count", 3, 5], ["erase", 0, 5]]}},
      ],
      points: ["節点 0 は子が自分自身（0）の空の節点で、版 0 の根です。",
        "insert・erase は経路上の Bits + 1 個の節点をコピーして新しい根を返します。経路から外れた子は元の版の節点をそのまま指すので、元の版は変わりません。",
        "erase は x がなければ nullopt を返し、節点を作りません。",
        "kth(root, k, xor_mask) は xor_mask のビットと同じ側の個数と k を比べて降り、XOR したあとの値を返します。どの操作も O(Bits) です。"],
      omissions: ["C++ は 64 bit の値で、1 回の insert・erase で 65 節点を作ります。図はビット数を 1〜4 に限ります。",
        "C++ は根の節点番号で版を指定します。図では版の番号で指定し、版の一覧に根の節点番号を載せます。"],
    }),
    variant("priority_sum", "整数の集合", {
      title: "Priority Sum（上位 k 個の和）", keywords: "priority sum 上位 k 個 下位 k 個 和 multiset top k",
      fields: [{key: "k", label: "k", type: "number", hint: "0〜40 の整数。"}, {key: "order", label: "比較 Compare", type: "choice", options: [["less", "std::less（小さい方から k 個）"], ["greater", "std::greater（大きい方から k 個）"]]}],
      stageNote: "selected_ と rest_ の 2 つの multiset", legend: [LEGEND.now, LEGEND.changed],
      ops: {insert: {label: "追加 insert", args: [X]}, erase: {label: "1 個削除 erase", args: [X], query: true}, set_k: {label: "k を変える set_k", args: [["k", "新しい k"]]},
        sum: {label: "和 sum", args: [], query: true}, size: {label: "要素数 size", args: [], query: true}},
      examples: [
        {name: "C++ の使用例", input: {k: 2, order: "less", ops: [["insert", 8], ["insert", 1], ["insert", 3], ["sum"], ["erase", 1], ["sum"], ["set_k", 3], ["sum"]]}},
        {name: "大きい方から k 個", input: {k: 2, order: "greater", ops: [["insert", 5], ["insert", 9], ["insert", 2], ["insert", 7], ["sum"], ["erase", 9], ["sum"]]}},
      ],
      points: ["比較の順で先頭 k 個を selected_、残りを rest_ の multiset に分け、selected_ の和 sum_ を持ちます。",
        "insert は rest_ に入れてから balance() します。balance() は selected_ の大きさを min(k, size) に合わせ、rest_ の先頭が selected_ の末尾より前に来る間は 2 つを入れかえます。",
        "erase は selected_ を先に探し、なければ rest_ から消します。insert・erase は O(log n)、set_k は k の変化量を d として O((d + 1) log n) です。"],
      omissions: ["図の比較は std::less と std::greater だけで、値は整数です。C++ は型 T と Compare を受け取ります。", "get_k() は図の操作にありません。"],
    }),
    variant("static_range_mex", "区間の統計", {
      title: "区間 mex（Static Range Mex）", keywords: "static range mex 区間 mex 永続セグメント木 最後の出現",
      fields: [W12], stageNote: "版 r は先頭 r 個の「値ごとの最後の位置」",
      legend: [LEGEND.now, ["mark", "太枠：この版で作った節点"], ["outside", "空の節点 0（last = −1）"]],
      ops: {mex: {label: "区間 mex", args: [L, R], query: true, hint: "[l, r) に出ない最小の非負整数。"}},
      examples: [
        {name: "C++ の使用例", input: {values: [0, 1, 0, 3, 2], ops: [["mex", 0, 5], ["mex", 1, 4], ["mex", 2, 2]]}},
        {name: "大きい値と負の値は飛ばす", input: {values: [2, 9, 0, -1, 1, 3, 0], ops: [["mex", 0, 7], ["mex", 1, 4], ["mex", 4, 7]]}},
      ],
      points: ["値 0〜n について「最後に出た位置」を葉に持ち、内側の節点は子の最小を持つセグメント木を作ります。",
        "先頭から 1 つずつ値を足し、葉から根までの節点だけをコピーして版 roots_[1..n] を作ります（永続セグメント木）。n より大きい値と負の値は mex に関係しないので飛ばします。",
        "mex(l, r) は版 roots_[r] で、左の子の最小 last が l 未満なら左（[l, r) に出ない値がある）、そうでなければ右へ降ります。着いた葉の値が答えです。",
        "構築は O(n log n)、問い合わせは O(log n) です。"],
      omissions: ["図は配列を 12 個までに限ります。size()・node_count() は図の操作にありません。"],
    }),
    variant("range_majority", "区間の統計", {
      title: "区間の過半数（Range Majority）", keywords: "range majority 過半数 Boyer-Moore 多数決 投票 セグメント木",
      fields: [W16], stageNote: "Boyer–Moore の投票をセグメント木で合わせる", legend: [LEGEND.now, LEGEND.outside, LEGEND.changed],
      ops: {majority: {label: "過半数の値 majority", args: [L, R], query: true, hint: "出現数が (r − l) / 2 を超える値。なければ nullopt。"},
        candidate: {label: "候補 candidate", args: [L, R], query: true, hint: "過半数があれば必ずこれ。過半数とは限りません。"},
        frequency: {label: "出現数 frequency", args: [L, R, X], query: true}},
      examples: [
        {name: "C++ の使用例", input: {values: [2, 1, 2, 2, 3, 1], ops: [["majority", 0, 4], ["majority", 0, 6], ["frequency", 1, 5, 2]]}},
        {name: "候補は過半数とは限らない", input: {values: [1, 2, 3, 3, 1, 1, 2, 1], ops: [["candidate", 0, 4], ["majority", 0, 4], ["majority", 0, 8], ["majority", 3, 8]]}},
      ],
      points: ["葉は「候補 a[i]・票 1」です。2 つを合わせるとき、同じ値なら票を足し、違えば票の多い方から少ない方を引きます（Boyer–Moore の多数決）。",
        "区間に過半数の値があれば、どう分けて合わせても最後に候補として残ります。",
        "candidate は非再帰のセグメント木で O(log n) です。majority は候補の出現数を値ごとの位置の列の二分探索で数え、(r − l) / 2 を超えるか確かめます。"],
      omissions: ["図は配列を 16 個までに限ります。C++ は比較 Compare を受け取ります。"],
    }),
    variant("static_range_mode", "区間の統計", {
      title: "区間の最頻値（Static Range Mode）", keywords: "static range mode 区間 最頻値 平方分割 ブロック",
      fields: [W16, {key: "block", label: "ブロック幅", type: "choice", options: [["auto", "C++ と同じ（⌊√(n + 1)⌋）"], ["1", "1"], ["2", "2"], ["3", "3"], ["4", "4"]]}],
      stageNote: "ブロック列の最頻値と両端のはみ出し",
      ops: {mode: {label: "最頻値 mode", args: [L, R], query: true, hint: "(値, 回数)。同じ回数なら小さい値。空区間は nullopt。"}},
      examples: [
        {name: "C++ の使用例", input: {values: [2, 1, 2, 3, 1, 2], block: "auto", ops: [["mode", 0, 6], ["mode", 1, 5]]}},
        {name: "はみ出しが答えになる", input: {values: [1, 2, 2, 3, 3, 3, 4, 4, 1, 1, 1, 2], block: "3", ops: [["mode", 1, 11], ["mode", 2, 7], ["mode", 0, 2]]}},
      ],
      points: ["値を座標圧縮し、幅 block_ のブロックに分けます。best_[b][c] はブロック b〜c をつないだ区間の最頻値で、各 b から右へ数えて O(n√n) で作ります。",
        "問い合わせでは、中に丸ごと入るブロック列の最頻値と、両端のはみ出した要素の値だけが答えの候補です。",
        "各候補の出現数は値ごとの位置の列の二分探索で数えます。候補は O(√n) 個なので O(√n log n) です。",
        "同じ回数なら圧縮した番号の小さい（値の小さい）方を答えます。"],
      omissions: ["C++ の block_size は既定で ⌊√(n + 1)⌋ です。図はブロック幅を選べるようにしています。", "図は配列を 16 個までに限ります。"],
    }),
    variant("static_range_lis", "区間の統計", {
      title: "区間 LIS（Static Range LIS）", keywords: "static range LIS 最長増加部分列 区間 seaweed unit-Monge",
      fields: [W12], stageNote: "値を順位の順列に直す",
      ops: {query: {label: "区間の LIS の長さ query", args: [L, R], query: true, hint: "[l, r) の狭義増加部分列の最長の長さ。"}},
      examples: [
        {name: "C++ の使用例", input: {values: [3, 1, 2, 2, 4, 0, 5], ops: [["query", 0, 7], ["query", 1, 5], ["query", 3, 3]]}},
        {name: "同じ値は伸ばさない", input: {values: [2, 2, 2, 3, 3, 1, 4], ops: [["query", 0, 7], ["query", 0, 3], ["query", 2, 5]]}},
      ],
      points: ["値を順位の順列に直します。同じ値は後ろの位置ほど小さい順位にするので、順列の増加部分列は元の列の狭義増加部分列と対応します。",
        "C++ はこの順列の seaweed（unit-Monge 行列の積）を O(n log² n) で作り、どの区間の LIS も O(log n) で答えます。",
        "図の手順は、答えを確かめるための tails（長さ k + 1 の増加列の末尾の最小）の計算です。"],
      omissions: ["seaweed の構築と問い合わせの中身は図にありません。図は区間ごとに tails で LIS を計算し、C++ と同じ答えを示します。", "図は配列を 12 個までに限ります。"],
    }),
  ];
  const GROUP_ORDER = ["区間の積・最小", "単調な候補・スライド窓", "ビット列とウェーブレット", "整数の集合", "区間の統計"];
  const ORDER_OF = ["sparse", "disjoint_sparse_table", "sqrt_tree", "linear_rmq", "stack", "queue", "window", "swag", "swag_deque",
    "succinct_bit_vector", "wavelet", "weighted_wavelet_matrix", "wavelet_tree", "fast_set", "dynamic_bitset", "binary_trie", "persistent_binary_trie", "priority_sum",
    "static_range_mex", "range_majority", "static_range_mode", "static_range_lis"];
  const modes = [...coreModes, ...variantModes].sort((a, b) => GROUP_ORDER.indexOf(a.menuGroup) - GROUP_ORDER.indexOf(b.menuGroup) || ORDER_OF.indexOf(a.id) - ORDER_OF.indexOf(b.id));
  Viewer.start({folder: "static_query", category: "static_query", categoryName: "静的クエリ・順序統計・集合管理", groupId: "data-structures", groupName: "データ構造",
    defaultMode: "sparse", modes});
})();
