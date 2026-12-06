// オフラインクエリ・二次元データ構造（offline_query）のうち、旧ページから移した 15 件の教材用モデル。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ offline_query/*.hpp の C++ と同じ手順・返り値で動かす
// （Kd 木の std::nth_element も libstdc++ と同じ手順でなぞるので、同じ座標の点があっても木の形は C++ と一致する）。
//
//   OfflineQueryVariants.run(id, input) → {steps, answers, result?}
//   step = {title, detail, op（-1 は構築・初期状態）, state（C++ のメンバー名 → 値。変化の欄に出す）, panels（図の部品）}
//   panel = {title, place?: "figure" | "details", hot?} と、次のどれか 1 つ
//     table: {columns, rows}  strip: {strip: [...], labels?, states?}  grid: {grid, rowLabels?, colLabels?}
//     tree: {tree: {n, labels, sub, top, edges, classes}, active}  levels: {cols, rows}  bars: [[l, r], …]
//     plane: {points: [{x, y, label, sub?, state?}], rects: [{l, d, r, u, label?, state?}], lines: [{x?, y?, label?}]}
// 問い合わせをためてから最後にまとめて処理する構造（Mo・SegmentTreeOverTime など）は、処理の手順を最後の操作の下に並べ、
// 答えは記録した add_query の行に出す。関数（static_range_count_distinct など）は操作列を持たず、手順は操作 0 の下に並べる。
(function (root) {
  "use strict";
  const clone = value => JSON.parse(JSON.stringify(value));
  const last = list => list[list.length - 1];
  const fail = message => { throw new Error(message); };
  function integer(x, lo, hi, name) {
    if (!Number.isInteger(x) || x < lo || x > hi) fail(`${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  function numbers(list, name, min, max, abs = 99) {
    if (!Array.isArray(list) || list.length < min || list.length > max || list.some(x => !Number.isSafeInteger(x) || Math.abs(x) > abs))
      fail(`${name}は −${abs}〜${abs} の整数を ${min}〜${max} 個入れてください。`);
    return list.slice();
  }
  function rows(list, name, width, min, max, abs = 99) {
    if (!Array.isArray(list) || list.length < min || list.length > max) fail(`${name}は ${min}〜${max} 行にしてください。`);
    return list.map((row, i) => {
      if (!Array.isArray(row) || row.length !== width || row.some(x => !Number.isSafeInteger(x) || Math.abs(x) > abs))
        fail(`${name}の ${i + 1} 行目は −${abs}〜${abs} の整数を ${width} 個にしてください。`);
      return row.slice();
    });
  }
  function bounds(l, r, n, name = "") {
    integer(l, 0, n, `${name}左端 l `);
    integer(r, 0, n, `${name}右端 r `);
    if (l > r) fail(`${name}l ≤ r にしてください（l = ${l}、r = ${r}）。`);
  }
  const show = x => (x === null || x === undefined ? "nullopt" : String(x));
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const lowerBound = (a, x) => { let l = 0, r = a.length; while (l < r) { const m = (l + r) >> 1; if (a[m] < x) l = m + 1; else r = m; } return l; };
  const upperBound = (a, x) => { let l = 0, r = a.length; while (l < r) { const m = (l + r) >> 1; if (a[m] <= x) l = m + 1; else r = m; } return l; };
  const uniqueSorted = list => [...new Set(list)].sort((a, b) => a - b);
  // ブロック幅。0（または未指定）は C++ の既定値を使う
  const blockOf = input => (input.block === undefined || input.block === null || input.block === "" ? 0 : integer(input.block, 0, 16, "ブロック幅（0 は自動） "));
  const safe = (x, what = "値") => { if (!Number.isSafeInteger(x) || Math.abs(x) > 1e15) fail(`${what}が大きくなりすぎました（図は ±10^15 まで）。`); return x; };

  // 操作列を順に実行し、手順と答えを集める。snapshot(extra) は {state, panels} を返す。
  function session(snapshot) {
    const steps = [], answers = {};
    let op = -1;
    return {
      steps, answers,
      get op() { return op; },
      set op(value) { op = value; },
      emit(title, detail, extra = {}) { steps.push({title, detail, op, ...clone(snapshot(extra))}); },
      answer(value, at = op) { answers[at] = value; },
      run(ops, handlers, max = 40) {
        if (!Array.isArray(ops)) fail("操作列は配列で指定してください。");
        if (ops.length > max) fail(`操作は ${max} 個までにしてください。`);
        ops.forEach((item, k) => {
          op = k;
          if (!Array.isArray(item) || !Object.prototype.hasOwnProperty.call(handlers, item[0])) fail(`${k + 1} 番目の操作「${Array.isArray(item) ? item[0] : item}」は使えません。使える操作：${Object.keys(handlers).join("、")}`);
          try { handlers[item[0]](...item.slice(1)); }
          catch (error) { throw new Error(`${k + 1} 番目の操作（${item.join(" ")}）：${error.message}`); }
        });
      },
    };
  }
  const strip = (title, values, {labels, hot = [], states, place} = {}) => ({title, strip: values.map(show), labels, hot, states, place});
  const table = (title, columns, body, {hot = [], place} = {}) => ({title, columns, rows: body, hot, place});
  const plane = (title, {points = [], rects = [], lines = [], place} = {}) => ({title, plane: {points, rects, lines}, place});
  // 区間 [l, r) の中を now、外を outside にした strip の状態
  const window = (n, l, r, now = []) => range(0, n).map(i => `${now.includes(i) ? "now " : ""}${i < l || i >= r ? "outside" : ""}`.trim());

  // 二分木の図。roots = [{id, top}]、child(id) = [左, 右]（-1 は空）。片方の子しかない節点には見えない節点（ghost）を足す。
  function treePanel(title, roots, child, {label, sub = () => "", top = () => "", cls = () => "", active = [], place, empty = "空です。"} = {}) {
    const labels = [], subs = [], tops = [], classes = [], edges = [], where = new Map();
    const add = (text, s, t, c) => { labels.push(text); subs.push(s); tops.push(t); classes.push(c); return labels.length - 1; };
    const visit = (k, rootTop) => {
      const me = add(label(k), sub(k), rootTop !== undefined ? rootTop : top(k), cls(k));
      where.set(k, me);
      const kids = child(k);
      if (kids.some(c => c >= 0)) for (const c of kids) {
        if (c >= 0) edges.push([me, visit(c)]);
        else edges.push([me, add("", "", "", "ghost"), "", "hidden"]);
      }
      return me;
    };
    for (const r of roots) if (r.id >= 0) visit(r.id, r.top);
    return {title, place, empty, active: active.filter(k => where.has(k)).map(k => where.get(k)), tree: {n: labels.length, labels, sub: subs, top: tops, edges, classes}};
  }

  // ---- libstdc++ の std::nth_element（introselect）。Kd 木の形を C++ と一致させるため、比較と入れ替えの順までなぞる -----
  function nthElement(a, first, nth, end, less) {
    if (first === end || nth === end) return;
    const swap = (i, j) => { const t = a[i]; a[i] = a[j]; a[j] = t; };
    const lg = n => 31 - Math.clz32(n);
    function adjustHeap(base, hole, len, value) {
      const top = hole;
      let second = hole;
      while (second < Math.trunc((len - 1) / 2)) {
        second = 2 * (second + 1);
        if (less(a[base + second], a[base + second - 1])) second--;
        a[base + hole] = a[base + second];
        hole = second;
      }
      if ((len & 1) === 0 && second === Math.trunc((len - 2) / 2)) {
        second = 2 * (second + 1);
        a[base + hole] = a[base + second - 1];
        hole = second - 1;
      }
      let parent = Math.trunc((hole - 1) / 2);
      while (hole > top && less(a[base + parent], value)) {
        a[base + hole] = a[base + parent];
        hole = parent;
        parent = Math.trunc((hole - 1) / 2);
      }
      a[base + hole] = value;
    }
    function heapSelect(lo, middle, hi) {
      const len = middle - lo;
      if (len >= 2) for (let parent = Math.trunc((len - 2) / 2); ; parent--) { adjustHeap(lo, parent, len, a[lo + parent]); if (parent === 0) break; }
      for (let i = middle; i < hi; ++i) if (less(a[i], a[lo])) { const value = a[i]; a[i] = a[lo]; adjustHeap(lo, 0, len, value); }
    }
    function medianToFirst(result, x, y, z) {
      if (less(a[x], a[y])) {
        if (less(a[y], a[z])) swap(result, y);
        else if (less(a[x], a[z])) swap(result, z);
        else swap(result, x);
      } else if (less(a[x], a[z])) swap(result, x);
      else if (less(a[y], a[z])) swap(result, z);
      else swap(result, y);
    }
    function partition(lo, hi, pivot) {
      for (;;) {
        while (less(a[lo], a[pivot])) ++lo;
        --hi;
        while (less(a[pivot], a[hi])) --hi;
        if (!(lo < hi)) return lo;
        swap(lo, hi);
        ++lo;
      }
    }
    function insertionSort(lo, hi) {
      if (lo === hi) return;
      for (let i = lo + 1; i < hi; ++i) {
        const value = a[i];
        if (less(value, a[lo])) { for (let j = i; j > lo; --j) a[j] = a[j - 1]; a[lo] = value; }
        else { let j = i; while (less(value, a[j - 1])) { a[j] = a[j - 1]; --j; } a[j] = value; }
      }
    }
    let depth = lg(end - first) * 2;
    while (end - first > 3) {
      if (depth === 0) { heapSelect(first, nth + 1, end); swap(first, nth); return; }
      --depth;
      const mid = first + Math.trunc((end - first) / 2);
      medianToFirst(first, first + 1, mid, end - 1);
      const cut = partition(first + 1, end, first);
      if (cut <= nth) first = cut; else end = cut;
    }
    insertionSort(first, end);
  }

  // ---- Mo の並べ替え（offline_query/mo.hpp と同じ比較） ---------------------------------------------------
  function moOrder(queries, n, blockSize) {
    const b = blockSize || Math.max(1, Math.trunc(n / Math.sqrt(Math.max(1, queries.length))));
    const order = range(0, queries.length).sort((i, j) => {
      const a = Math.trunc(queries[i][0] / b), c = Math.trunc(queries[j][0] / b);
      if (a !== c) return a - c;
      const x = queries[i][1], y = queries[j][1];
      if (x !== y) return (a & 1) ? y - x : x - y;
      return i - j;
    });
    return {order, b};
  }

  // 区間の集計（Mo 系で共有）。sum は和、distinct は異なる値の個数、max は最大。
  // max は値ごとの個数（std::map の多重集合に当たる）から消すときに選び直す。RollbackMo は消さずに巻き戻すので、変数 1 つで足りる
  function aggregate(kind) {
    if (!["sum", "distinct", "max"].includes(kind)) fail("集計は sum・distinct・max のどれかにしてください。");
    const freq = new Map();
    const agg = {
      kind, sum: 0, distinct: 0, max: null, freq,
      add(x) {
        agg.sum += x;
        const c = freq.get(x) || 0; freq.set(x, c + 1); if (!c) agg.distinct++;
        if (agg.max === null || x > agg.max) agg.max = x;
      },
      remove(x) {
        agg.sum -= x;
        const c = freq.get(x); if (c === 1) { freq.delete(x); agg.distinct--; } else freq.set(x, c - 1);
        if (x === agg.max && !freq.has(x)) agg.max = freq.size ? Math.max(...freq.keys()) : null;
      },
      reset() { agg.sum = 0; agg.distinct = 0; agg.max = null; freq.clear(); },
      get value() { return kind === "sum" ? agg.sum : kind === "distinct" ? agg.distinct : agg.max; },
      text() { return kind === "sum" ? `和 ${agg.sum}` : kind === "distinct" ? `異なる値 ${agg.distinct} 種類` : `最大 ${show(agg.max)}`; },
      frequencyText() { return [...freq.entries()].sort((a, b) => a[0] - b[0]).map(([x, c]) => `${x}×${c}`).join(" ") || "空"; },
    };
    return agg;
  }
  const AGG_NAME = {sum: "和", distinct: "異なる値の個数", max: "最大"};

  // ---- Mo with Updates（offline_query/mo_with_updates.hpp） ------------------------------------------------
  // 操作は update(p, x)（add_update。中身は利用側が持つ）と query(l, r)（add_query）。run() は最後の操作の下に並べる。
  function moWithUpdates(input) {
    const a = numbers(input.values, "配列 a ", 0, 12), n = a.length, agg = aggregate(input.aggregate || "sum"), blockInput = blockOf(input);
    const updates = [], queries = [];
    let l = 0, r = 0, t = 0, current = null, order = [], b = 0;
    const answers = {};
    const s = session(({now = []} = {}) => ({
      state: {l, r, t, [AGG_NAME[agg.kind]]: agg.value === null ? "なし" : agg.value},
      panels: [
        strip(`配列 a（時刻 t = ${t} の値。[l, r) = [${l}, ${r}) の外は灰色）`, a, {hot: now, states: window(n, l, r, now)}),
        table("問い合わせ（処理する順）", ["順", "ID", "[l, r)", "時刻 t", "l / B", "r / B", "答え"],
          (order.length ? order : range(0, queries.length)).map((id, k) => [order.length ? k + 1 : "—", id, `[${queries[id].l}, ${queries[id].r})`, queries[id].t,
            b ? Math.trunc(queries[id].l / b) : "—", b ? Math.trunc(queries[id].r / b) : "—", queries[id].answer === undefined ? "—" : show(queries[id].answer)]),
          {hot: current === null ? [] : [order.indexOf(current)]}),
        table("更新（add_update の順）", ["番号", "書きかえ", "状態"], updates.map((u, k) => [k, `a[${u.p}] = ${u.x}`, k < t ? `適用済み（元は ${u.old}）` : "未適用"]), {hot: t ? [t - 1] : [], place: "details"}),
        table("集計の中身", ["集計", "値の個数"], [[agg.text(), agg.frequencyText()]], {place: "details"}),
      ]}));
    s.emit(`MoWithUpdates(${n})`, `長さ ${n} の配列で、空区間 [0, 0)・時刻 0 から始めます。更新の中身（a[p] = x）と集計（${AGG_NAME[agg.kind]}）は利用側が持ちます。`);
    s.run(input.ops, {
      update(p, x) {
        integer(p, 0, n - 1, "位置 p "); integer(x, -99, 99, "値 x ");
        if (updates.length >= 8) fail("更新は 8 個までにしてください。");
        updates.push({p, x, old: null});
        s.emit(`add_update() = ${updates.length - 1}`, `更新 ${updates.length - 1}（a[${p}] = ${x}）を記録しました。これより後に足す問い合わせは、この更新のあとの配列を見ます。`);
      },
      query(ql, qr) {
        bounds(ql, qr, n);
        if (queries.length >= 8) fail("問い合わせは 8 個までにしてください。");
        queries.push({l: ql, r: qr, t: updates.length, op: s.op});
        s.emit(`add_query(${ql}, ${qr}) = ${queries.length - 1}`, `時刻 t = ${updates.length}（更新 ${updates.length} 個のあと）の区間 [${ql}, ${qr}) として記録しました。答えは run() で決まります。`);
      },
    });
    if (queries.length) {
      b = blockInput || Math.max(1, Math.trunc(Math.pow(Math.max(1, n), 2 / 3)));
      order = range(0, queries.length).sort((i, j) => {
        const x = queries[i], y = queries[j], xl = Math.trunc(x.l / b), yl = Math.trunc(y.l / b), xr = Math.trunc(x.r / b), yr = Math.trunc(y.r / b);
        if (xl !== yl) return xl - yl;
        if (xr !== yr) return (xl & 1) ? yr - xr : xr - yr;
        if (x.t !== y.t) return (xr & 1) ? y.t - x.t : x.t - y.t;
        return i - j;
      });
      s.emit("run()：問い合わせを並べ替える", `ブロック幅 B = ${blockInput ? `${b}（指定）` : `max(1, ⌊n^(2/3)⌋) = ${b}`}。l / B、r / B、時刻 t の順に比べ、奇数のブロックでは次の鍵を逆向きにします（行き来を減らす）。`);
      const apply = k => { const u = updates[k]; u.old = a[u.p]; if (l <= u.p && u.p < r) { agg.remove(a[u.p]); agg.add(u.x); } a[u.p] = u.x; };
      const undo = k => { const u = updates[k]; if (l <= u.p && u.p < r) { agg.remove(a[u.p]); agg.add(u.old); } a[u.p] = u.old; };
      for (const id of order) {
        const q = queries[id];
        current = id;
        while (t < q.t) { const k = t; apply(k); ++t; s.emit(`apply(${k}, ${l}, ${r})`, `更新 ${k}：a[${updates[k].p}] を ${updates[k].old} → ${updates[k].x}。${l <= updates[k].p && updates[k].p < r ? "区間の中なので集計も直します" : "区間の外なので集計はそのまま"}。${agg.text()}。`, {now: [updates[k].p]}); }
        while (t > q.t) { const k = --t; undo(k); s.emit(`undo(${k}, ${l}, ${r})`, `更新 ${k} を取り消し：a[${updates[k].p}] を ${updates[k].x} → ${updates[k].old}。${agg.text()}。`, {now: [updates[k].p]}); }
        while (l > q.l) { --l; agg.add(a[l]); s.emit(`add_left(${l})`, `a[${l}] = ${a[l]} を足します。${agg.text()}。`, {now: [l]}); }
        while (r < q.r) { agg.add(a[r]); s.emit(`add_right(${r})`, `a[${r}] = ${a[r]} を足します。${agg.text()}。`, {now: [r]}); ++r; }
        while (l < q.l) { agg.remove(a[l]); s.emit(`remove_left(${l})`, `a[${l}] = ${a[l]} を除きます。${agg.text()}。`, {now: [l]}); ++l; }
        while (r > q.r) { --r; agg.remove(a[r]); s.emit(`remove_right(${r})`, `a[${r}] = ${a[r]} を除きます。${agg.text()}。`, {now: [r]}); }
        q.answer = agg.value; answers[q.op] = q.answer;
        s.emit(`answer(${id}) = ${show(q.answer)}`, `時刻 ${q.t}・区間 [${q.l}, ${q.r}) の${AGG_NAME[agg.kind]}です。`);
      }
      current = null;
    }
    return {steps: s.steps, answers: {...s.answers, ...answers}};
  }

  // ---- RollbackMo（offline_query/rollback_mo.hpp）：消す代わりに snapshot・rollback ----------------------------
  function rollbackMo(input) {
    const a = numbers(input.values, "配列 a ", 0, 12), n = a.length, agg = aggregate(input.aggregate || "max"), blockInput = blockOf(input);
    const queries = [], history = [], answers = {};
    let base = 0, b = 0, current = null;
    const s = session(({now = []} = {}) => ({
      state: {[AGG_NAME[agg.kind]]: agg.value === null ? "なし" : agg.value, "history.size()": history.length},
      panels: [
        strip(`配列 a（いま集計に入っている位置以外は灰色${base ? `。ブロックの右端 base = ${base}` : ""}）`, a, {hot: now, labels: range(0, n).map(i => (i === base ? `${i}｜` : String(i))),
          states: range(0, n).map(i => `${now.includes(i) ? "now " : ""}${history.includes(i) ? "" : "outside"}`.trim())}),
        strip("history（足した位置。rollback は末尾から戻す）", history),
        table("問い合わせ", ["ID", "[l, r)", "ブロック l / B", "種類", "答え"], queries.map((q, id) => [id, `[${q.l}, ${q.r})`, b ? Math.trunc(q.l / b) : "—", q.kind || "—", q.answer === undefined ? "—" : show(q.answer)]), {hot: current === null ? [] : [current]}),
      ]}));
    s.emit(`RollbackMo(${n})`, `集計（${AGG_NAME[agg.kind]}）は足すことしかできない前提です。消す代わりに snapshot() で履歴の長さを覚え、rollback() で戻します。`);
    s.run(input.ops, {
      add_query(l, r) {
        bounds(l, r, n);
        if (queries.length >= 8) fail("問い合わせは 8 個までにしてください。");
        queries.push({l, r, op: s.op});
        s.emit(`add_query(${l}, ${r}) = ${queries.length - 1}`, "区間を記録しました。答えは run() で決まります。");
      },
    });
    if (queries.length) {
      b = blockInput || Math.max(1, Math.trunc(Math.sqrt(Math.max(1, n))));
      const groups = Array.from({length: Math.trunc(n / b) + 1}, () => []);
      queries.forEach((q, id) => groups[Math.trunc(q.l / b)].push(id));
      const reset = () => { agg.reset(); history.length = 0; };
      const addAt = p => { history.push(p); agg.add(a[p]); };
      s.emit("run()：左端のブロックで分ける", `ブロック幅 B = ${blockInput ? `${b}（指定）` : `max(1, ⌊√n⌋) = ${b}`}。各ブロックで、右端がブロックの中で終わる短い問い合わせは毎回作り直し、長い問い合わせは右端の順に右へ伸ばします。`);
      groups.forEach((ids, blk) => {
        if (!ids.length) return;
        base = Math.min(n, (blk + 1) * b);
        const long = [];
        for (const id of ids) {
          const q = queries[id];
          if (q.r > base) { long.push(id); q.kind = "長い"; continue; }
          q.kind = "短い"; current = id;
          reset();
          for (let p = q.l; p < q.r; ++p) addAt(p);
          q.answer = agg.value; answers[q.op] = q.answer;
          s.emit(`短い問い合わせ ${id}：reset() して [${q.l}, ${q.r}) を足す`, `右端 ${q.r} がブロック ${blk} の右端 base = ${base} 以下なので、長さ ${q.r - q.l} だけ足して答えます。${agg.text()}。`, {now: range(q.l, q.r)});
        }
        reset(); current = null;
        long.sort((i, j) => queries[i].r - queries[j].r);
        s.emit(`ブロック ${blk}：reset()、right = base = ${base}`, `長い問い合わせ ${long.length} 個を右端の順（${long.map(id => `${id}`).join(" → ") || "なし"}）に処理します。`);
        let right0 = base;
        for (const id of long) {
          const q = queries[id];
          current = id;
          const added = [];
          while (right0 < q.r) { addAt(right0); added.push(right0); ++right0; }
          if (added.length) s.emit(`問い合わせ ${id}：右へ add_right`, `位置 ${added.join("・")} を足しました（右側は次の問い合わせでも使うので戻しません）。${agg.text()}。`, {now: added});
          const token = history.length;
          const lefts = [];
          for (let p = base; p > q.l;) { --p; addAt(p); lefts.push(p); }
          q.answer = agg.value; answers[q.op] = q.answer;
          s.emit(`snapshot() = ${token}、左へ add_left して answer(${id}) = ${show(q.answer)}`, `位置 ${lefts.join("・") || "（なし）"} を足して [${q.l}, ${q.r}) にしました。${agg.text()}。`, {now: lefts});
          while (history.length > token) history.pop();
          agg.reset(); for (const p of history) agg.add(a[p]);
          s.emit(`rollback(${token})`, `左に足した分を履歴の末尾から取り消し、[${base}, ${right0}) に戻しました。`);
        }
        current = null;
      });
      base = 0;
      reset();
      s.emit("reset()", "最後に集計を空にして終わります。");
    }
    return {steps: s.steps, answers: {...s.answers, ...answers}};
  }

  // ---- Hilbert Order Mo（offline_query/hilbert_order_mo.hpp） -------------------------------------------
  function hilbertOrder(x, y, bits = 31) {
    // C++ と同じ再帰（64 bit の値は BigInt で持つ）。小さい座標では上の段がすべて象限 0 なので、値は小さい
    if (!bits) return 0n;
    const half = 2 ** (bits - 1), quadrant = x < half ? (y < half ? 0 : 3) : (y < half ? 1 : 2);
    x %= half; y %= half;
    if (quadrant === 0) [x, y] = [y, x];
    if (quadrant === 3) [x, y] = [half - 1 - y, half - 1 - x];
    return (BigInt(quadrant) << BigInt(2 * bits - 2)) + hilbertOrder(x, y, bits - 1);
  }
  function hilbertMo(input) {
    const a = numbers(input.values, "配列 a ", 0, 12), n = a.length, agg = aggregate("sum");
    const queries = [], answers = {};
    let l = 0, r = 0, order = [], current = null;
    const keyGrid = () => range(0, n + 1).reverse().map(y => range(0, n + 1).map(x => (x <= y ? String(Number(hilbertOrder(x, y))) : "")));
    const s = session(({now = []} = {}) => ({
      state: {l, r, "和": agg.sum},
      panels: [
        strip(`配列 a（[l, r) = [${l}, ${r}) の外は灰色）`, a, {hot: now, states: window(n, l, r, now)}),
        table("問い合わせ（hilbert_order(l, r) の小さい順）", ["順", "ID", "[l, r)", "hilbert_order", "答え"],
          (order.length ? order : range(0, queries.length)).map((id, k) => [order.length ? k + 1 : "—", id, `[${queries[id].l}, ${queries[id].r})`, String(queries[id].key), queries[id].answer === undefined ? "—" : show(queries[id].answer)]),
          {hot: current === null ? [] : [order.indexOf(current)]}),
        {title: "hilbert_order(l, r)（横が l、縦が r。l ≤ r の所だけ）", grid: keyGrid(), rowLabels: range(0, n + 1).reverse().map(y => `r=${y}`), colLabels: range(0, n + 1).map(x => `l=${x}`),
          hot: current === null ? [] : [[n - queries[current].r, queries[current].l]], place: "details"},
      ]}));
    s.emit(`HilbertOrderMo(${n})`, "区間 [l, r) を平面の点 (l, r) と見て、ヒルベルト曲線の上の順（hilbert_order）で並べます。集計はこの図では区間の和です。");
    s.run(input.ops, {
      add_query(ql, qr) {
        bounds(ql, qr, n);
        if (queries.length >= 8) fail("問い合わせは 8 個までにしてください。");
        queries.push({l: ql, r: qr, op: s.op, key: hilbertOrder(ql, qr)});
        s.emit(`add_query(${ql}, ${qr}) = ${queries.length - 1}`, `hilbert_order(${ql}, ${qr}) = ${queries[queries.length - 1].key}。答えは run() で決まります。`);
      },
    });
    if (queries.length) {
      order = range(0, queries.length).sort((i, j) => (queries[i].key < queries[j].key ? -1 : queries[i].key > queries[j].key ? 1 : 0));
      s.emit("run()：hilbert_order の順に並べる（stable_sort）", `順は ${order.join(" → ")}。同じ鍵なら追加した順です。`);
      for (const id of order) {
        const q = queries[id];
        current = id;
        while (l > q.l) { --l; agg.add(a[l]); s.emit(`add_left(${l})`, `a[${l}] = ${a[l]} を足します。和 ${agg.sum}。`, {now: [l]}); }
        while (r < q.r) { agg.add(a[r]); s.emit(`add_right(${r})`, `a[${r}] = ${a[r]} を足します。和 ${agg.sum}。`, {now: [r]}); ++r; }
        while (l < q.l) { agg.remove(a[l]); s.emit(`remove_left(${l})`, `a[${l}] = ${a[l]} を除きます。和 ${agg.sum}。`, {now: [l]}); ++l; }
        while (r > q.r) { --r; agg.remove(a[r]); s.emit(`remove_right(${r})`, `a[${r}] = ${a[r]} を除きます。和 ${agg.sum}。`, {now: [r]}); }
        q.answer = agg.sum; answers[q.op] = q.answer;
        s.emit(`answer(${id}) = ${q.answer}`, `区間 [${q.l}, ${q.r}) の和です。`);
      }
      current = null;
    }
    return {steps: s.steps, answers: {...s.answers, ...answers}};
  }

  // ---- Mo on Tree（offline_query/mo_on_tree.hpp）：Euler 列の出現回数の偶奇で頂点を toggle ---------------------
  function moOnTree(input) {
    const w = numbers(input.values, "頂点の値 ", 1, 10), n = w.length, edges = rows(input.edges || [], "辺", 2, 0, n - 1, 99);
    const blockInput = blockOf(input), root = input.root === undefined ? 0 : integer(input.root, 0, n - 1, "根 ");
    const adjacency = Array.from({length: n}, () => []);
    const find = Array.from({length: n}, (_, i) => i), leader = x => (find[x] === x ? x : (find[x] = leader(find[x])));
    edges.forEach(([u, v], i) => {
      integer(u, 0, n - 1, `${i + 1} 本目の辺の端 `); integer(v, 0, n - 1, `${i + 1} 本目の辺の端 `);
      if (leader(u) === leader(v)) fail(`${i + 1} 本目の辺 ${u}−${v} で閉路ができます。木（森）にしてください。`);
      find[leader(u)] = leader(v);
      adjacency[u].push(v); adjacency[v].push(u);
    });
    // RootedTree：根 root、残りの成分は小さい頂点から。親は DFS で決まる（木なので順によらない）
    const parent = Array(n).fill(-2), depth = Array(n).fill(0), roots = [];
    for (let i = -1; i < n; ++i) {
      const start = i === -1 ? root : i;
      if (parent[start] !== -2) continue;
      roots.push(start); parent[start] = -1;
      const stack = [start];
      while (stack.length) { const v = stack.pop(); for (const u of adjacency[v]) if (parent[u] === -2) { parent[u] = v; depth[u] = depth[v] + 1; stack.push(u); } }
    }
    const component = Array(n);
    roots.forEach((r, c) => { const stack = [r]; component[r] = c; while (stack.length) { const v = stack.pop(); for (const u of adjacency[v]) if (parent[u] === v) { component[u] = c; stack.push(u); } } });
    const lca = (u, v) => {
      if (component[u] !== component[v]) return -1;
      while (depth[u] > depth[v]) u = parent[u];
      while (depth[v] > depth[u]) v = parent[v];
      while (u !== v) { u = parent[u]; v = parent[v]; }
      return u;
    };
    // Euler 列：入るときと出るときに 1 回ずつ。子は隣接の順に訪ねる（C++ は逆順に積む）
    const tour = [], tin = Array(n), tout = Array(n);
    for (const r of roots) {
      const stack = [[r, false]];
      while (stack.length) {
        const [v, exit] = stack.pop();
        if (exit) { tout[v] = tour.length; tour.push(v); continue; }
        tin[v] = tour.length; tour.push(v); stack.push([v, true]);
        for (let k = adjacency[v].length - 1; k >= 0; --k) if (parent[adjacency[v][k]] === v) stack.push([adjacency[v][k], false]);
      }
    }
    const queries = [], answers = {}, active = Array(n).fill(false);
    let L = 0, R = 0, sum = 0, order = [], current = null, b = 0;
    const s = session(({now = [], extra = -1} = {}) => ({
      state: {"区間 [l, r)": `[${L}, ${R})`, "和": sum, "active": active.map((x, v) => (x ? v : null)).filter(v => v !== null).join(" ") || "なし"},
      panels: [
        {title: "木（太枠は集計に入っている頂点。下は値）", tree: {n, labels: range(0, n).map(String), sub: w.map(String), top: range(0, n).map(v => (roots.includes(v) ? "根" : "")),
          edges: range(0, n).filter(v => parent[v] >= 0).map(v => [parent[v], v]), classes: range(0, n).map(v => (active[v] ? "root" : v === extra ? "changed" : ""))}, active: now},
        strip(`Euler 列 tour_（[l, r) = [${L}, ${R}) の外は灰色。中で 2 回出る頂点は打ち消し合う）`, tour, {labels: range(0, 2 * n), hot: [], states: range(0, 2 * n).map(p => (p < L || p >= R ? "outside" : now.includes(tour[p]) ? "now" : ""))}),
        table("問い合わせ（Mo の順）", ["順", "ID", "パス", "LCA", "tour の区間", "答え"], (order.length ? order : range(0, queries.length)).map((id, k) => {
          const q = queries[id];
          return [order.length ? k + 1 : "—", id, `${q.u} … ${q.v}`, q.w, `[${q.l}, ${q.r})${q.extra >= 0 ? ` ＋ LCA ${q.extra}` : ""}`, q.answer === undefined ? "—" : q.answer];
        }), {hot: current === null ? [] : [order.indexOf(current)]}),
        table("in_・out_（Euler 列の位置）", ["頂点", "in_", "out_", "親", "深さ"], range(0, n).map(v => [v, tin[v], tout[v], parent[v] < 0 ? "—" : parent[v], depth[v]]), {place: "details"}),
      ]}));
    s.emit(`MoOnTree(g, ${root})`, `Euler 列（長さ 2n = ${2 * n}）を作りました。パス u … v は、列の区間で奇数回出る頂点の集合になります（2 回出る頂点は toggle で打ち消し合う）。`);
    s.run(input.ops, {
      add_query(u, v) {
        integer(u, 0, n - 1, "頂点 u "); integer(v, 0, n - 1, "頂点 v ");
        if (queries.length >= 8) fail("問い合わせは 8 個までにしてください。");
        const top = lca(u, v);
        if (top === -1) fail(`頂点 ${u} と ${v} は別の木にあります（C++ は invalid_argument）。`);
        let x = u, y = v;
        if (tin[x] > tin[y]) [x, y] = [y, x];
        const q = top === x ? {l: tin[x], r: tin[y] + 1, extra: -1} : {l: tout[x], r: tin[y] + 1, extra: top};
        queries.push({...q, u, v, w: top, op: s.op});
        s.emit(`add_query(${u}, ${v}) = ${queries.length - 1}`, top === x
          ? `LCA ${top} が端点なので、tour の [in_[${x}], in_[${y}] + 1) = [${q.l}, ${q.r}) だけで済みます。`
          : `LCA は ${top}。tour の [out_[${x}], in_[${y}] + 1) = [${q.l}, ${q.r}) には LCA が出ないので、答える前後に LCA を toggle します。`);
      },
    });
    if (queries.length) {
      const mo = moOrder(queries.map(q => [q.l, q.r]), 2 * n, blockInput);
      order = mo.order; b = mo.b;
      s.emit("run()：tour の区間を Mo の順に並べる", `長さ 2n = ${2 * n} の列で、ブロック幅 B = ${blockInput ? `${b}（指定）` : `max(1, ⌊2n / √q⌋) = ${b}`}。順は ${order.join(" → ")}。`);
      const toggle = v => { if (active[v]) { sum -= w[v]; active[v] = false; return "remove"; } sum += w[v]; active[v] = true; return "add"; };
      const move = (p, side) => { const v = tour[p], kind = toggle(v); s.emit(`${side}：位置 ${p} の頂点 ${v} を toggle → ${kind}(${v})`, `頂点 ${v}（値 ${w[v]}）を${kind === "add" ? "足しました" : "除きました"}。和 ${sum}。`, {now: [v]}); };
      for (const id of order) {
        const q = queries[id];
        current = id;
        while (L > q.l) { --L; move(L, "左へ広げる"); }
        while (R < q.r) { move(R, "右へ広げる"); ++R; }
        while (L < q.l) { move(L, "左を縮める"); ++L; }
        while (R > q.r) { --R; move(R, "右を縮める"); }
        if (q.extra >= 0) { toggle(q.extra); s.emit(`LCA ${q.extra} を toggle（足す）`, `区間に LCA が出ないので、答える間だけ足します。和 ${sum}。`, {now: [q.extra], extra: q.extra}); }
        q.answer = sum; answers[q.op] = sum;
        s.emit(`answer(${id}) = ${sum}`, `パス ${q.u} … ${q.v} の頂点の値の和です。`);
        if (q.extra >= 0) { toggle(q.extra); s.emit(`LCA ${q.extra} を toggle（戻す）`, `和 ${sum}。`, {now: [q.extra]}); }
      }
      current = null;
    }
    return {steps: s.steps, answers: {...s.answers, ...answers}};
  }

  // ---- Static Range Inversions（offline_query/static_range_inversions.hpp）：Mo ＋ Fenwick ---------------------
  function staticRangeInversions(input) {
    const values = numbers(input.values, "配列 ", 0, 12), n = values.length, queries = rows(input.queries || [], "区間", 2, 0, 8, 99), blockInput = blockOf(input);
    queries.forEach(([l, r], i) => bounds(l, r, n, `${i + 1} 行目の`));
    const xs = uniqueSorted(values), a = values.map(x => lowerBound(xs, x)), m = xs.length;
    const bit = Array(m + 1).fill(0), freq = Array(m).fill(0);
    const add = (i, x) => { freq[i] += x; for (let j = i + 1; j <= m; j += j & -j) bit[j] += x; };
    const prefix = r => { let s = 0; for (let j = r; j > 0; j -= j & -j) s += bit[j]; return s; };
    const result = Array(queries.length).fill(null);
    let L = 0, R = 0, length = 0, inversions = 0, current = null, order = [];
    const s = session(({now = [], hotRank = []} = {}) => ({
      state: {length, inversions},
      panels: [
        strip(`配列（下は圧縮した順位 a[i]。[l, r) = [${L}, ${R}) の外は灰色）`, values.map((x, i) => `${x}（${a[i]}）`), {hot: now, states: window(n, L, R, now)}),
        strip("frequency（区間の中の各順位の個数。Fenwick で前の和を取る）", freq, {labels: xs.map((x, i) => `${i}: ${x}`), hot: hotRank}),
        table("問い合わせ（Mo の順）", ["順", "ID", "[l, r)", "答え"], (order.length ? order : range(0, queries.length)).map((id, k) => [order.length ? k + 1 : "—", id, `[${queries[id][0]}, ${queries[id][1]})`, result[id] === null ? "—" : result[id]]),
          {hot: current === null ? [] : [order.indexOf(current)]}),
      ]}));
    s.op = 0;
    s.emit("座標圧縮", `値を順位 0〜${m - 1} に直しました（同じ値は同じ順位）。転倒数は i < j かつ a[i] > a[j] の組の数（狭義）です。`);
    const mo = moOrder(queries, n, blockInput);
    order = mo.order;
    if (queries.length) s.emit("Mo の順に並べる", `ブロック幅 B = ${blockInput ? `${mo.b}（指定）` : `max(1, ⌊n / √q⌋) = ${mo.b}`}。順は ${order.join(" → ")}。`);
    for (const id of order) {
      const [ql, qr] = queries[id];
      current = id;
      while (L > ql) { const i = --L, c = prefix(a[i]); inversions += c; add(a[i], 1); ++length; s.emit(`add_left(${i})`, `左に ${values[i]} を足します。区間の中で ${values[i]} より小さい値 ${c} 個と新しく組になります（frequency.sum(${a[i]}) = ${c}）。転倒数 ${inversions}。`, {now: [i], hotRank: [a[i]]}); }
      while (R < qr) { const i = R++, c = length - prefix(a[i] + 1); inversions += c; add(a[i], 1); ++length; s.emit(`add_right(${i})`, `右に ${values[i]} を足します。区間の中で ${values[i]} より大きい値 ${c} 個と組になります（length − sum(${a[i]} + 1) = ${c}）。転倒数 ${inversions}。`, {now: [i], hotRank: [a[i]]}); }
      while (L < ql) { const i = L++; add(a[i], -1); --length; const c = prefix(a[i]); inversions -= c; s.emit(`remove_left(${i})`, `左の ${values[i]} を除き、残りの中の小さい値 ${c} 個との組を引きます。転倒数 ${inversions}。`, {now: [i], hotRank: [a[i]]}); }
      while (R > qr) { const i = --R; add(a[i], -1); --length; const c = length - prefix(a[i] + 1); inversions -= c; s.emit(`remove_right(${i})`, `右の ${values[i]} を除き、残りの中の大きい値 ${c} 個との組を引きます。転倒数 ${inversions}。`, {now: [i], hotRank: [a[i]]}); }
      result[id] = inversions;
      s.emit(`answer[${id}] = ${inversions}`, `区間 [${ql}, ${qr}) の転倒数です。`);
    }
    current = null;
    if (!queries.length) s.emit("問い合わせがありません", "答えは空の配列です。");
    return {steps: s.steps, answers: {}, result: {answer: result}};
  }

  // ---- Static Range Count Distinct（offline_query/static_range_count_distinct.hpp）：右端で走査、最後の出現だけ 1 -----
  function staticRangeCountDistinct(input) {
    const a = numbers(input.values, "配列 ", 0, 12), n = a.length, queries = rows(input.queries || [], "区間", 2, 0, 8, 99);
    queries.forEach(([l, r], i) => bounds(l, r, n, `${i + 1} 行目の`));
    const bit = Array(n + 1).fill(0), point = Array(n).fill(0), last = new Map(), result = Array(queries.length).fill(null);
    const add = (i, x) => { point[i] += x; for (let j = i + 1; j <= n; j += j & -j) bit[j] += x; };
    const prefix = r => { let s = 0; for (let j = r; j > 0; j -= j & -j) s += bit[j]; return s; };
    const order = range(0, queries.length).sort((x, y) => queries[x][1] - queries[y][1]);
    let r = 0, current = null;
    const s = session(({now = [], query = null} = {}) => ({
      state: {r, "last（値 → 最後の位置）": [...last.entries()].sort((x, y) => x[0] - y[0]).map(([x, p]) => `${x}→${p}`).join(" ") || "空"},
      panels: [
        strip(`配列 a（r = ${r} より右はまだ見ていない）`, a, {hot: now, states: range(0, n).map(i => `${now.includes(i) ? "now " : ""}${i >= r ? "outside" : ""}`.trim())}),
        strip("bit の各位置の値（その値が最後に出た位置だけ 1）", point, {hot: query ? range(query[0], query[1]) : []}),
        table("問い合わせ（右端の小さい順。stable_sort）", ["順", "ID", "[l, r)", "答え"], order.map((id, k) => [k + 1, id, `[${queries[id][0]}, ${queries[id][1]})`, result[id] === null ? "—" : result[id]]),
          {hot: current === null ? [] : [order.indexOf(current)]}),
      ]}));
    s.op = 0;
    s.emit("問い合わせを右端の順に並べる", `順は ${order.join(" → ") || "（なし）"}。各値の最後の出現位置だけに 1 を置けば、[l, r) の和が異なる値の個数になります。`);
    for (const id of order) {
      const [ql, qr] = queries[id];
      current = id;
      while (r < qr) {
        const x = a[r], old = last.has(x) ? last.get(x) : null;
        if (old !== null) add(old, -1);
        last.set(x, r); add(r, 1); ++r;
        s.emit(`a[${r - 1}] = ${x} を見る`, old === null ? `${x} は初めてなので、位置 ${r - 1} に 1 を足します。` : `${x} は位置 ${old} にも出ていたので、そこを 0 にして位置 ${r - 1} に 1 を置きます。`, {now: [r - 1]});
      }
      result[id] = prefix(qr) - prefix(ql);
      s.emit(`answer[${id}] = bit.sum(${ql}, ${qr}) = ${result[id]}`, `位置 ${ql}〜${qr - 1} の 1 の個数が、区間 [${ql}, ${qr}) の異なる値の個数です。`, {query: [ql, qr]});
    }
    current = null;
    if (!queries.length) s.emit("問い合わせがありません", "答えは空の配列です。");
    return {steps: s.steps, answers: {}, result: {answer: result}};
  }

  // ---- Offline RMQ（offline_query/offline_rmq.hpp）：単調スタック＋次の小さい位置へのリンク（経路圧縮） -----------
  function offlineRmq(input) {
    const a = numbers(input.values, "配列 ", 0, 12), n = a.length, queries = rows(input.queries || [], "区間", 2, 0, 8, 99);
    const greater = input.order === "greater";
    if (input.order !== undefined && !["less", "greater"].includes(input.order)) fail("比較は less か greater にしてください。");
    const compare = (x, y) => (greater ? x > y : x < y);
    queries.forEach(([l, r], i) => bounds(l, r, n, `${i + 1} 行目の`));
    const ends = Array.from({length: n + 1}, () => []), result = Array(queries.length).fill(-1), parent = Array(n).fill(null), stack = [];
    queries.forEach(([l, r], id) => { if (l < r) ends[r].push([l, id]); });
    let i0 = -1, current = null;
    const s = session(({now = [], path = []} = {}) => ({
      state: {i: i0 < 0 ? "—" : i0, stack: stack.join(" ") || "空"},
      panels: [
        strip(`配列 a（i = ${i0 < 0 ? "—" : i0} より右はまだ見ていない）`, a, {hot: now, states: range(0, n).map(i => `${now.includes(i) ? "now " : ""}${i > i0 ? "outside" : ""}`.trim())}),
        strip("parent（自分より後ろで最初に勝つ位置へのリンク。根は自分）", parent.map(p => (p === null ? "—" : p)), {hot: path}),
        strip("stack（a が単調に並ぶ位置）", stack),
        table("問い合わせ", ["ID", "[l, r)", "答え（最も左の" + (greater ? "最大" : "最小") + "の位置）"], queries.map(([l, r], id) => [id, `[${l}, ${r})`, l === r ? "-1（空区間）" : result[id] === -1 && current !== id ? "—" : result[id]]),
          {hot: current === null ? [] : [current]}),
      ]}));
    s.op = 0;
    s.emit("問い合わせを右端ごとに分ける", `空でない区間を ends[r] に入れます（空区間の答えは -1）。比較は ${greater ? "std::greater（最大の位置）" : "std::less（最小の位置）"}。`);
    const find = x => {
      const path = [];
      let r = x;
      while (parent[r] !== r) { path.push(r); r = parent[r]; }
      path.push(r);
      while (parent[x] !== x) { const y = parent[x]; parent[x] = r; x = y; }
      return {root: r, path};
    };
    for (let i = 0; i < n; ++i) {
      i0 = i; parent[i] = i;
      const popped = [];
      while (stack.length && compare(a[i], a[last(stack)])) { const top = stack.pop(); parent[top] = i; popped.push(top); }
      stack.push(i);
      s.emit(`i = ${i}：a[${i}] = ${a[i]}`, popped.length ? `stack から ${popped.join("・")} を取り出し、その parent を ${i} にします（a[${i}] の方が${greater ? "大きい" : "小さい"}）。` : `stack の末尾の値は a[${i}] より${greater ? "大きいか等しい" : "小さいか等しい"}ので、そのまま積みます。`, {now: [i, ...popped]});
      for (const [l, id] of ends[i + 1]) {
        current = id;
        const {root: r, path} = find(l);
        result[id] = r;
        s.emit(`answer[${id}] = find(${l}) = ${r}`, `区間 [${l}, ${i + 1})：位置 ${l} からリンクをたどった先 ${path.join(" → ")} が、最も左の${greater ? "最大" : "最小"}です。たどった位置は根へ直接つなぎ直します（経路圧縮）。`, {now: [r], path});
      }
    }
    current = null;
    return {steps: s.steps, answers: {}, result: {answer: result}};
  }

  // ---- RangeSet（offline_query/range_set.hpp）：半開区間の集合。接する区間も併合 -----------------------------
  function rangeSet(input) {
    let ranges = [];
    const sorted = () => ranges.sort((x, y) => x[0] - y[0]);
    const s = session(({hot = [], probe = null} = {}) => ({
      state: {"interval_count()": ranges.length, "ranges_": ranges.map(([l, r]) => `[${l}, ${r})`).join(" ") || "空"},
      panels: [{title: "ranges_（std::map<l, r>。左端の順）", bars: ranges.map(x => x.slice()), probe, hot}]}));
    const coord = (x, name) => integer(x, -50, 50, name);
    s.emit("RangeSet()", "空の集合から始めます。区間は半開区間 [l, r) で、座標に ±1 をしません。");
    s.run(input.ops, {
      insert(l, r) {
        coord(l, "l "); coord(r, "r ");
        if (r < l) fail("l ≤ r にしてください（C++ は assert）。");
        if (!(l < r)) { s.emit(`insert(${l}, ${r})`, "空の区間なので何もしません。"); return; }
        if (ranges.length >= 12) fail("図の区間は 12 個までにしてください。");
        const merged = [];
        let a = l, b = r;
        ranges = ranges.filter(([x, y]) => {
          if (y < l || r < x) return true;
          merged.push([x, y]); a = Math.min(a, x); b = Math.max(b, y); return false;
        });
        ranges.push([a, b]); sorted();
        s.emit(`insert(${l}, ${r})`, merged.length ? `重なるか接する区間 ${merged.map(([x, y]) => `[${x}, ${y})`).join("・")} を消し、まとめて [${a}, ${b}) にしました。` : `重なる区間も接する区間もないので、[${a}, ${b}) をそのまま入れました。`, {hot: [ranges.findIndex(x => x[0] === a)]});
      },
      erase(l, r) {
        coord(l, "l "); coord(r, "r ");
        if (r < l) fail("l ≤ r にしてください（C++ は assert）。");
        if (!(l < r)) { s.emit(`erase(${l}, ${r})`, "空の区間なので何もしません。"); return; }
        const touched = [], next = [];
        for (const [x, y] of ranges) {
          if (y <= l || r <= x) { next.push([x, y]); continue; }
          touched.push([x, y]);
          if (x < l) next.push([x, l]);
          if (r < y) next.push([r, y]);
        }
        if (next.length > 12) fail("図の区間は 12 個までにしてください。");
        ranges = next; sorted();
        s.emit(`erase(${l}, ${r})`, touched.length ? `重なる区間 ${touched.map(([x, y]) => `[${x}, ${y})`).join("・")} から [${l}, ${r}) を取り除きました（はみ出した部分は残ります）。` : "重なる区間がないので変わりません。");
      },
      contains(x) {
        coord(x, "x ");
        const k = ranges.findIndex(([a, b]) => a <= x && x < b);
        s.emit(`contains(${x}) = ${k >= 0}`, k >= 0 ? `[${ranges[k][0]}, ${ranges[k][1]}) に入っています。` : "どの区間にも入っていません（右端は含みません）。", {hot: k >= 0 ? [k] : [], probe: [x, x + 1]});
        s.answer(k >= 0);
      },
      containing(x) {
        coord(x, "x ");
        const k = ranges.findIndex(([a, b]) => a <= x && x < b);
        const text = k >= 0 ? `[${ranges[k][0]}, ${ranges[k][1]})` : "nullopt";
        s.emit(`containing(${x}) = ${text}`, "upper_bound(x) の 1 つ前の区間が x を含むかを見ます。", {hot: k >= 0 ? [k] : [], probe: [x, x + 1]});
        s.answer(text);
      },
      covers(l, r) {
        coord(l, "l "); coord(r, "r ");
        if (r < l) fail("l ≤ r にしてください（C++ は assert）。");
        const k = ranges.findIndex(([a, b]) => a <= l && l < b);
        const ok = !(l < r) || (k >= 0 && r <= ranges[k][1]);
        s.emit(`covers(${l}, ${r}) = ${ok}`, !(l < r) ? "空の区間はいつも覆われています。" : k >= 0 ? `l を含む区間 [${ranges[k][0]}, ${ranges[k][1]}) が r まで${ok ? "届きます" : "届きません"}。` : "l を含む区間がありません。", {hot: k >= 0 ? [k] : [], probe: [l, r]});
        s.answer(ok);
      },
      interval_count() { s.emit(`interval_count() = ${ranges.length}`, "まとめたあとの区間の個数です。"); s.answer(ranges.length); },
      clear() { ranges = []; s.emit("clear()", "すべての区間を消しました。"); },
    });
    return {steps: s.steps, answers: s.answers, result: {intervals: ranges.map(([l, r]) => `${l}:${r}`)}};
  }

  // ---- SegmentTreeOverTime（offline_query/segment_tree_over_time.hpp）＋ RollbackDisjointSetUnion -----------------
  // 使用例と同じく、出来事は辺 (u, v)、状態は Rollback DSU。visit(t) は時刻 t の連結成分の個数を出す。
  function segmentTreeOverTime(input) {
    const times = integer(input.times, 0, 8, "時刻の数 "), n = integer(input.n, 1, 8, "頂点数 n ");
    let base = 1; while (base < times) base *= 2;
    const buckets = Array.from({length: 2 * base}, () => []), events = [];
    const parent = range(0, n), size = Array(n).fill(1), history = [];
    let components = n, node = 0;
    const leader = v => { while (parent[v] !== v) v = parent[v]; return v; };
    const merge = (u, v) => {
      u = leader(u); v = leader(v);
      if (u === v) { history.push([-1, -1]); return null; }
      if (size[u] < size[v]) [u, v] = [v, u];
      history.push([u, v]); parent[v] = u; size[u] += size[v]; --components; return [u, v];
    };
    const undo = () => { const [u, v] = history.pop(); if (u !== -1) { size[u] -= size[v]; parent[v] = v; ++components; } };
    const cover = (l, r) => {
      const left = [], right = [];
      for (let a = base + l, b = base + r; a < b; a = Math.floor(a / 2), b = Math.floor(b / 2)) {
        if (a & 1) left.push(a++);
        if (b & 1) right.push(--b);
      }
      return left.concat(right.reverse());
    };
    const interval = k => { let width = base, level = 1; while (2 * level <= k) { level *= 2; width /= 2; } const l = (k - level) * width; return [Math.min(l, times), Math.min(l + width, times)]; };
    const visits = Array(times).fill(null);
    const s = session(({now = []} = {}) => ({
      state: {"component_count()": components, "snapshot()": history.length},
      panels: [
        {title: "時間軸のセグメント木（各ノードに、その区間の間ずっと有効な出来事）", levels: {cols: base, rows: range(0, Math.log2(base) + 1).map(depth => range(2 ** depth, 2 ** (depth + 1)).map(k => {
          const [l, r] = interval(k), width = base / 2 ** depth, start = (k - 2 ** depth) * width;
          return {start, span: width, key: k, range: l < r ? `[${l}, ${r})` : "（範囲外）", value: buckets[k].map(id => `${events[id].u}−${events[id].v}`).join(" ") || "—", small: true,
            state: `${k === node ? "now" : ""}${l >= r ? " outside" : ""}`.trim()};
        }))}, place: "figure"},
        {title: "Rollback DSU の森（上の頂点が parent_。根の下は size）", tree: {n, labels: range(0, n).map(String), sub: range(0, n).map(v => (parent[v] === v ? `size ${size[v]}` : "")), top: range(0, n).map(() => ""),
          edges: range(0, n).filter(v => parent[v] !== v).map(v => [parent[v], v]), classes: range(0, n).map(v => (parent[v] === v ? "root" : ""))}, active: now},
        strip("visit(t) の結果（component_count()）", visits.map(x => (x === null ? "—" : x)), {labels: range(0, times).map(t => `t=${t}`)}),
        table("出来事（add の順）", ["ID", "辺", "[l, r)", "置いたノード"], events.map((e, id) => [id, `${e.u}−${e.v}`, `[${e.l}, ${e.r})`, e.nodes.join(" ")]), {place: "details"}),
      ]}));
    s.emit(`SegmentTreeOverTime(${times})`, `時刻 0〜${times - 1} を葉にしたセグメント木（葉の数 ${base}）を作り、頂点 ${n} 個の Rollback DSU を状態にします。`);
    s.run(input.ops, {
      add(l, r, u, v) {
        bounds(l, r, times); integer(u, 0, n - 1, "頂点 u "); integer(v, 0, n - 1, "頂点 v ");
        if (events.length >= 8) fail("出来事は 8 個までにしてください。");
        const nodes = cover(l, r);
        if (!nodes.length) { s.emit(`add(${l}, ${r}, {${u}, ${v}})`, "空の区間なので何も置きません。"); return; }
        const id = events.length;
        events.push({l, r, u, v, nodes});
        for (const k of nodes) buckets[k].push(id);
        node = nodes[0];
        s.emit(`add(${l}, ${r}, {${u}, ${v}})`, `区間 [${l}, ${r}) をノード ${nodes.join("・")}（${nodes.map(k => `[${interval(k)[0]}, ${interval(k)[1]})`).join("・")}）に分けて置きました。`);
      },
    });
    if (times) {
      const dfs = (k, l, r) => {
        if (l >= times) return;
        const saved = history.length;
        node = k;
        const merged = buckets[k].map(id => [events[id], merge(events[id].u, events[id].v)]);
        s.emit(`ノード ${k}（[${l}, ${Math.min(r, times)})）に入る：snapshot() = ${saved}`, merged.length ? `出来事を apply：${merged.map(([e, out]) => `merge(${e.u}, ${e.v})${out ? `（${out[1]} を ${out[0]} の下へ）` : "（同じ成分）"}`).join("、")}。` : "このノードに出来事はありません。",
          {now: merged.flatMap(([e]) => [e.u, e.v])});
        if (r - l === 1) {
          visits[l] = components;
          s.emit(`visit(state, ${l})：component_count() = ${components}`, `時刻 ${l} に有効な辺だけを merge した状態です。`);
        } else { const m = l + (r - l) / 2; dfs(2 * k, l, m); dfs(2 * k + 1, m, r); }
        while (history.length > saved) undo();
        node = k;
        s.emit(`ノード ${k} を出る：rollback(${saved})`, "このノードで merge した分を取り消し、入る前の状態に戻します。");
      };
      dfs(1, 0, base);
      node = 0;
      s.emit("run() の終わり", `状態は元に戻りました（component_count() = ${components}）。visit の結果：[${visits.join(", ")}]。`);
    }
    return {steps: s.steps, answers: s.answers, result: {counts: visits}};
  }

  // ---- CompressedFenwickTree2D（offline_query/compressed_fenwick_tree_2d.hpp）。下の 2 つの矩形の構造でも使う -------------
  // group = {zero, add, show}。外側は x の Fenwick、各節点 i に「担当する x の点の y」だけの Fenwick bits_[i] を持つ。
  function fenwick2D(points, group) {
    const pts = points.map(p => p.slice()).sort((p, q) => p[0] - q[0] || p[1] - q[1]);
    const xs = uniqueSorted(pts.map(p => p[0]));
    const ys = Array.from({length: xs.length + 1}, () => []);
    for (const [x, y] of pts) for (let i = lowerBound(xs, x) + 1; i <= xs.length; i += i & -i) ys[i].push(y);
    for (let i = 1; i <= xs.length; ++i) ys[i] = uniqueSorted(ys[i]);
    const bits = ys.map(list => Array(list.length + 1).fill(group.zero));
    const t = {
      pts, xs, ys, bits,
      contains: (x, y) => pts.some(p => p[0] === x && p[1] === y),
      add(x, y, value) {
        if (!t.contains(x, y)) fail(`点 (${x}, ${y}) は登録されていません（C++ は invalid_argument）。`);
        const path = [];
        for (let i = lowerBound(xs, x) + 1; i <= xs.length; i += i & -i) {
          const j = lowerBound(ys[i], y);
          for (let k = j + 1; k < bits[i].length; k += k & -k) bits[i][k] = group.add(bits[i][k], value);
          path.push(i);
        }
        return path;
      },
      // x 未満・y 未満（strict）か、x 以下・y 以下（inclusive）の和
      prefix(x, y, inclusive = false) {
        let result = group.zero;
        const path = [];
        for (let i = (inclusive ? upperBound : lowerBound)(xs, x); i > 0; i -= i & -i) {
          const j = (inclusive ? upperBound : lowerBound)(ys[i], y);
          for (let k = j; k > 0; k -= k & -k) result = group.add(result, bits[i][k]);
          path.push(i);
        }
        return {value: result, path};
      },
      table: (title, hot = []) => table(title, ["i（x の Fenwick）", "担当する x", "ys_[i]", "bits_[i][1..]"],
        range(1, xs.length + 1).map(i => [i, `${xs[i - (i & -i)]}〜${xs[i - 1]}`, ys[i].join(" "), bits[i].slice(1).map(group.show).join(" | ")]), {hot: hot.map(i => i - 1)}),
    };
    return t;
  }
  const SCALAR = {zero: 0, add: (a, b) => safe(a + b), show: String};
  const coordRows = (list, name, width, max) => rows(list || [], name, width, 0, max, 999);

  function compressedFenwick(input) {
    const points = coordRows(input.points, "登録する点", 2, 8);
    const t = fenwick2D(points, SCALAR), weight = new Map(), key = (x, y) => `${x},${y}`;
    const s = session(({path = [], rect = null, point = null} = {}) => ({
      state: {"xs_": t.xs.join(" ") || "空"},
      panels: [
        plane("登録した点（下の数はいままでに足した値）", {points: t.pts.filter((p, i) => i === 0 || key(...p) !== key(...t.pts[i - 1])).map(([x, y]) => ({x, y, label: `(${x}, ${y})`, sub: String(weight.get(key(x, y)) || 0), state: point && point[0] === x && point[1] === y ? "now" : ""})),
          rects: rect ? [{...rect, state: "now"}] : []}),
        t.table("bits_（太字の行がいまたどっている Fenwick）", path),
      ]}));
    s.emit("CompressedFenwickTree2D(points)", `点を (x, y) の順に並べ、x を圧縮しました（${t.xs.length} 個）。x の Fenwick の各節点 i が受け持つ x の点の y だけを ys_[i] に集め、その長さの Fenwick を置きます。`);
    // x 未満・y 未満（closed なら以下）の領域。左と下は端まで
    const fullBox = (x, y, closed = false) => ({l: null, d: null, r: x, u: y, closed});
    s.run(input.ops, {
      add(x, y, v) {
        integer(x, -999, 999, "x "); integer(y, -999, 999, "y "); integer(v, -999, 999, "値 ");
        const path = t.add(x, y, v);
        weight.set(key(x, y), (weight.get(key(x, y)) || 0) + v);
        s.emit(`add(${x}, ${y}, ${v})`, `x の Fenwick の節点 ${path.join(" → ")} で、それぞれの ys_[i] の中の y = ${y} の位置に ${v} を足しました。`, {path, point: [x, y]});
      },
      prefix_sum(x, y) {
        integer(x, -999, 999, "x "); integer(y, -999, 999, "y ");
        const {value, path} = t.prefix(x, y);
        s.emit(`sum(${x}, ${y}) = ${value}`, `x < ${x}・y < ${y} の点の和。節点 ${path.join(" → ") || "（なし）"} の bits_[i].sum(lower_bound(ys_[i], ${y})) を足しました。閾値の座標は登録していなくてかまいません。`, {path, rect: fullBox(x, y)});
        s.answer(value);
      },
      sum(l, d, r, u) {
        for (const [v, name] of [[l, "left "], [d, "down "], [r, "right "], [u, "up "]]) integer(v, -999, 999, name);
        if (!(l < r) || !(d < u)) { s.emit(`sum(${l}, ${d}, ${r}, ${u}) = 0`, "空・逆向きの長方形は 0 です。", {rect: {l, d, r, u}}); s.answer(0); return; }
        const terms = [[r, u, 1], [l, u, -1], [r, d, -1], [l, d, 1]].map(([x, y, sign]) => ({x, y, sign, ...t.prefix(x, y)}));
        const value = terms.reduce((acc, q) => acc + q.sign * q.value, 0);
        s.emit(`sum(${l}, ${d}, ${r}, ${u}) = ${value}`, `sum(r, u) − sum(l, u) − sum(r, d) + sum(l, d) = ${terms.map(q => `${q.sign > 0 ? "+" : "−"}${q.value}`).join(" ")}。`, {path: terms.flatMap(q => q.path), rect: {l, d, r, u}});
        s.answer(value);
      },
      sum_inclusive(x, y) {
        integer(x, -999, 999, "x "); integer(y, -999, 999, "y ");
        const {value, path} = t.prefix(x, y, true);
        s.emit(`sum_inclusive(${x}, ${y}) = ${value}`, `x ≤ ${x}・y ≤ ${y} の点の和。lower_bound の代わりに upper_bound を使い、座標に +1 をしません。`, {path, rect: fullBox(x, y, true)});
        s.answer(value);
      },
      contains(x, y) { integer(x, -999, 999, "x "); integer(y, -999, 999, "y "); const ok = t.contains(x, y); s.emit(`contains(${x}, ${y}) = ${ok}`, "登録した点の中を二分探索します。", {point: [x, y]}); s.answer(ok); },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- RectangleAddPointGet / RectangleAddRectangleSum：更新矩形の四隅を 2D BIT に登録 ------------------------------
  function corners(rects) { const out = []; for (const [l, d, r, u] of rects) if (l < r && d < u) out.push([l, d], [l, u], [r, d], [r, u]); return out; }
  function rectangleStructure(id, input) {
    const sumMode = id === "rectangle_add_rectangle_sum";
    const rects = coordRows(input.rectangles, "更新する長方形", 4, 4);
    const QUAD = {zero: [0, 0, 0, 0], add: (a, b) => a.map((x, i) => safe(x + b[i])), show: c => `(${c.join(",")})`};
    const t = fenwick2D(corners(rects), sumMode ? QUAD : SCALAR);
    const applied = [];
    const s = session(({path = [], rect = null, point = null, now = []} = {}) => ({
      state: {"登録した隅": t.pts.length},
      panels: [
        plane(sumMode ? "長方形（点線は登録した更新の長方形、実線は足した長方形）" : "長方形（点線は登録した更新の長方形、実線は足した長方形、● は問い合わせの点）", {
          rects: rects.filter(([l, d, r, u]) => l < r && d < u).map(([l, d, r, u]) => ({l, d, r, u, state: "dashed"})).concat(applied.map((a, k) => ({l: a[0], d: a[1], r: a[2], u: a[3], label: `+${a[4]}`, state: now.includes(k) ? "changed" : ""})))
            .concat(rect ? [{...rect, state: "now"}] : []),
          points: point ? [{x: point[0], y: point[1], label: `(${point[0]}, ${point[1]})`, state: "now"}] : []}),
        t.table(sumMode ? "bits_（各隅に 4 つの係数 (δ, −δx, −δy, δxy) を足す）" : "bits_（各隅に ±value を足す）", path),
      ]}));
    s.emit(`${sumMode ? "RectangleAddRectangleSum" : "RectangleAddPointGet"}(rectangles)`, `更新する長方形の四隅 ${t.pts.length} 点を CompressedFenwickTree2D に登録しました（空の長方形は除く）。`);
    const coords = (args, names) => args.forEach((v, i) => integer(v, -999, 999, names[i]));
    s.run(input.ops, {
      add(l, d, r, u, v) {
        coords([l, d, r, u], ["left ", "down ", "right ", "up "]); integer(v, -999, 999, "値 ");
        if (l >= r || d >= u) { s.emit(`add(${l}, ${d}, ${r}, ${u}, ${v})`, "空の長方形なので何もしません。"); return; }
        const missing = [[l, d], [l, u], [r, d], [r, u]].filter(([x, y]) => !t.contains(x, y));
        if (missing.length) fail(`隅 ${missing.map(([x, y]) => `(${x}, ${y})`).join("・")} が登録されていません（C++ は invalid_argument。4 隅を先に確かめるので何も変わりません）。`);
        const path = [];
        const corner = (x, y, delta) => path.push(...t.add(x, y, sumMode ? [delta, -delta * x, -delta * y, delta * x * y] : delta));
        corner(l, d, v); corner(l, u, -v); corner(r, d, -v); corner(r, u, v);
        applied.push([l, d, r, u, v]);
        s.emit(`add(${l}, ${d}, ${r}, ${u}, ${v})`, sumMode
          ? `四隅に係数を足しました：(${l}, ${d}) と (${r}, ${u}) は δ = ${v}、(${l}, ${u}) と (${r}, ${d}) は δ = ${-v}。prefix(x, y) = c0·x·y + c1·y + c2·x + c3 が、x 未満・y 未満のセルの和になります。`
          : `四隅に差分を置きました：(${l}, ${d}) と (${r}, ${u}) に +${v}、(${l}, ${u}) と (${r}, ${d}) に −${v}。点の値は「x 以下・y 以下の隅の和」です。`, {path, now: [applied.length - 1]});
      },
      ...(sumMode ? {
        sum(l, d, r, u) {
          coords([l, d, r, u], ["left ", "down ", "right ", "up "]);
          if (l >= r || d >= u) { s.emit(`sum(${l}, ${d}, ${r}, ${u}) = 0`, "空の長方形は 0 です。", {rect: {l, d, r, u}}); s.answer(0); return; }
          const prefix = (x, y) => { const {value: c, path} = t.prefix(x, y); return {value: safe(c[0] * x * y + c[1] * y + c[2] * x + c[3]), c, path}; };
          const terms = [[r, u, 1], [l, u, -1], [r, d, -1], [l, d, 1]].map(([x, y, sign]) => ({x, y, sign, ...prefix(x, y)}));
          const value = terms.reduce((acc, q) => acc + q.sign * q.value, 0);
          s.emit(`sum(${l}, ${d}, ${r}, ${u}) = ${value}`, `prefix(r, u) − prefix(l, u) − prefix(r, d) + prefix(l, d)。${terms.map(q => `prefix(${q.x}, ${q.y}) = ${q.value}（係数 ${q.c.join(", ")}）`).join("、")}。`, {path: terms.flatMap(q => q.path), rect: {l, d, r, u}});
          s.answer(value);
        },
      } : {
        get(x, y) {
          coords([x, y], ["x ", "y "]);
          const {value, path} = t.prefix(x, y, true);
          s.emit(`get(${x}, ${y}) = ${value}`, `x ≤ ${x}・y ≤ ${y} の隅の差分の和（sum_inclusive）が、点 (${x}, ${y}) を含む長方形に足した値の合計です。`, {path, point: [x, y]});
          s.answer(value);
        },
      }),
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- OrthogonalRangeQuery（offline_query/orthogonal_range_query.hpp）：疎な多次元 Fenwick の包除 ---------------------
  function orthogonalRangeQuery(input) {
    const raw = input.points || [];
    if (!Array.isArray(raw) || raw.length > 8) fail("点は 0〜8 個にしてください。");
    const D = raw.length ? raw[0].length : 2;
    if (D < 1 || D > 3) fail("次元は 1〜3 にしてください（1 行に座標を D 個）。");
    const points = rows(raw, "点", D, 0, 8, 99);
    const weights = input.weights === undefined || (Array.isArray(input.weights) && !input.weights.length) ? points.map(() => 1) : numbers(input.weights, "重み ", 0, 8);
    if (weights.length !== points.length) fail("点と重みの個数をそろえてください（C++ は invalid_argument）。");
    const parse = text => {
      const list = String(text).split(/[,\s]+/).filter(Boolean).map(Number);
      if (list.length !== D || list.some(x => !Number.isInteger(x) || Math.abs(x) > 99)) fail(`点は「${range(0, D).map(i => "xyz"[i]).join(",")}」のように −99〜99 の整数を ${D} 個、カンマ区切りで書いてください。`);
      return list;
    };
    const prefix = (p, w) => points.reduce((acc, q, i) => acc + (q.every((c, d) => c < p[d]) ? w(i) : 0), 0);
    let terms = [];
    const s = session(({box = null, inside = []} = {}) => ({
      state: {D, "点の個数": points.length},
      panels: [
        D === 2 ? plane("点（下は重み）と箱", {points: points.map(([x, y], i) => ({x, y, label: `P${i}`, sub: String(weights[i]), state: inside.includes(i) ? "now" : ""})), rects: box ? [{l: box[0][0], d: box[0][1], r: box[1][0], u: box[1][1], state: "now"}] : []})
          : table("点", ["点", "座標", "重み"], points.map((p, i) => [`P${i}`, `(${p.join(", ")})`, weights[i]]), {hot: inside}),
        table(`包除の 2^${D} 項（prefix(p) は各軸で p 未満の点の和）`, ["mask", "角 p", "符号", "prefix(p)"], terms.map(q => [q.mask.toString(2).padStart(D, "0"), `(${q.p.join(", ")})`, q.sign > 0 ? "+" : "−", q.value])),
      ]}));
    s.emit(`OrthogonalRangeQuery<${D}>(points, weights)`, `点 ${points.length} 個を登録し、重みの和用と個数用の 2 つの疎な ${D} 次元 Fenwick に足しました（同じ座標の点は足し合わさる）。`);
    const query = (kind, lowerText, upperText) => {
      const lo = parse(lowerText), hi = parse(upperText), w = kind === "sum" ? i => weights[i] : () => 1;
      const inside = points.map((p, i) => (p.every((c, d) => lo[d] <= c && c < hi[d]) ? i : -1)).filter(i => i >= 0);
      if (lo.some((x, d) => !(x < hi[d]))) {
        terms = [];
        s.emit(`${kind}({${lo.join(",")}}, {${hi.join(",")}}) = 0`, "どこかの軸で lower ≥ upper なので、箱は空です。", {box: [lo, hi]});
        s.answer(0); return;
      }
      terms = range(0, 2 ** D).map(mask => {
        const p = lo.map((x, d) => ((mask >> d) & 1 ? x : hi[d])), negative = range(0, D).reduce((acc, d) => acc ^ ((mask >> d) & 1), 0);
        return {mask, p, sign: negative ? -1 : 1, value: prefix(p, w)};
      });
      const value = terms.reduce((acc, q) => acc + q.sign * q.value, 0);
      s.emit(`${kind}({${lo.join(",")}}, {${hi.join(",")}}) = ${value}`, `各軸で lower か upper を選んだ 2^${D} 個の角で prefix を取り、lower を選んだ軸の数が奇数の項を引きます。箱の中の点：${inside.map(i => `P${i}`).join("・") || "なし"}。`, {box: [lo, hi], inside});
      s.answer(value);
    };
    s.run(input.ops, {sum: (lo, hi) => query("sum", lo, hi), count: (lo, hi) => query("count", lo, hi)});
    return {steps: s.steps, answers: s.answers};
  }

  // ---- KdTree（offline_query/kd_tree.hpp）：静的な点、矩形報告と最近点 -------------------------------------------
  function kdTree(input) {
    const points = coordRows(input.points, "点", 2, 12);
    const nodes = [];
    let root = -1, visiting = -1, box = null, probe = null, reported = [], best = -1;
    const s = session(({now = [], cut = null} = {}) => ({
      state: {"nodes_": nodes.length, "root_": root},
      panels: [
        treePanel("Kd 木（上は分ける軸、下は点の座標）", [{id: root}], k => [nodes[k].left, nodes[k].right], {
          label: k => `P${nodes[k].id}`, sub: k => `(${points[nodes[k].id].join(", ")})`, top: k => (nodes[k].depth % 2 ? "y で分ける" : "x で分ける"),
          cls: k => (reported.includes(nodes[k].id) || best === nodes[k].id ? "changed" : ""), active: now, empty: "点がありません。"}),
        plane("点（● は報告した点・最近点）", {points: points.map(([x, y], i) => ({x, y, label: `P${i}`, state: reported.includes(i) || best === i ? "now" : ""})).concat(probe ? [{x: probe[0], y: probe[1], label: "q", state: "changed"}] : []),
          rects: (box ? [{...box, state: "now"}] : []).concat(visiting >= 0 ? [{l: nodes[visiting].xmin, d: nodes[visiting].ymin, r: nodes[visiting].xmax, u: nodes[visiting].ymax, label: "部分木の箱", state: "dashed"}] : []),
          lines: cut ? [cut] : []}),
      ]}));
    const ids = range(0, points.length);
    // C++ は子の再帰から戻ってから left・right を書くが、図では作った節点をすぐ親につないで途中の木を見せる（できる木は同じ）
    const build = (l, r, depth, parent = -1, side = "left") => {
      if (l === r) return -1;
      const mid = l + Math.trunc((r - l) / 2), axis = depth % 2;
      nthElement(ids, l, mid, r, (a, b) => points[a][axis] < points[b][axis]);
      const k = nodes.length, id = ids[mid], [x, y] = points[id];
      nodes.push({id, left: -1, right: -1, xmin: x, xmax: x, ymin: y, ymax: y, depth});
      if (root < 0) root = k;
      if (parent >= 0) nodes[parent][side] = k;
      s.emit(`build([${l}, ${r}), 深さ ${depth})：${axis ? "y" : "x"} で中央を選ぶ`, `nth_element で ${r - l} 点の中央（${mid - l} 番目に小さい ${axis ? "y" : "x"}）を選び、P${id} (${x}, ${y}) を節点 ${k} にしました。左右の部分木は残りの点を半分ずつ受け持ちます。`, {now: [k], cut: axis ? {y, label: `y = ${y}`} : {x, label: `x = ${x}`}});
      const a = build(l, mid, depth + 1, k, "left"), b = build(mid + 1, r, depth + 1, k, "right");
      nodes[k].left = a; nodes[k].right = b;
      for (const c of [a, b]) if (c >= 0) { const n = nodes[k], m = nodes[c]; n.xmin = Math.min(n.xmin, m.xmin); n.xmax = Math.max(n.xmax, m.xmax); n.ymin = Math.min(n.ymin, m.ymin); n.ymax = Math.max(n.ymax, m.ymax); }
      return k;
    };
    s.emit(`KdTree(points)`, `点 ${points.length} 個から木を作ります。深さが偶数なら x、奇数なら y の中央で分けます。`);
    build(0, points.length, 0);
    if (points.length) s.emit("構築の終わり", "各節点は部分木の点を囲む箱（xmin・xmax・ymin・ymax）を持ちます。");
    const boxDistance = (k, x, y) => {
      if (k < 0) return Infinity;
      const n = nodes[k], dx = Math.max(n.xmin - x, 0, x - n.xmax), dy = Math.max(n.ymin - y, 0, y - n.ymax);
      return dx * dx + dy * dy;
    };
    s.run(input.ops, {
      report(l, d, r, u) {
        for (const [v, name] of [[l, "left "], [d, "down "], [r, "right "], [u, "up "]]) integer(v, -999, 999, name);
        reported = []; best = -1; probe = null; box = {l, d, r, u};
        if (!(l < r) || !(d < u)) { s.emit(`report(${l}, ${d}, ${r}, ${u}) = []`, "空の長方形なので何も返しません。"); s.answer("[]"); box = null; return; }
        const visit = k => {
          if (k < 0) return;
          const n = nodes[k];
          visiting = k;
          if (n.xmax < l || !(n.xmin < r) || n.ymax < d || !(n.ymin < u)) { s.emit(`節点 ${k}（P${n.id}）：箱が長方形と重ならない`, "部分木ごと飛ばします（枝刈り）。", {now: [k]}); return; }
          const [x, y] = points[n.id], inside = !(x < l) && x < r && !(y < d) && y < u;
          if (inside) reported.push(n.id);
          s.emit(`節点 ${k}（P${n.id}）を訪ねる`, `箱が長方形と重なるので、点 (${x}, ${y}) を調べます：${inside ? "長方形の中なので報告します" : "長方形の外です"}。続けて左右の子へ。`, {now: [k]});
          visit(n.left); visit(n.right);
        };
        visit(root);
        visiting = -1;
        const text = `[${reported.join(", ")}]`;
        s.emit(`report(${l}, ${d}, ${r}, ${u}) = ${text}`, "訪ねた順に点の番号を返します（並べ替えはしません）。");
        s.answer(text);
      },
      nearest(x, y) {
        integer(x, -999, 999, "x "); integer(y, -999, 999, "y ");
        reported = []; box = null; probe = [x, y]; best = -1;
        if (root < 0) { s.emit(`nearest(${x}, ${y}) = nullopt`, "点がないので nullopt です。"); s.answer("nullopt"); probe = null; return; }
        let distance = Infinity;
        const visit = k => {
          if (k < 0) return;
          const bd = boxDistance(k, x, y), n = nodes[k];
          visiting = k;
          if (bd > distance) { s.emit(`節点 ${k}（P${n.id}）：箱までの距離² ${bd} > いまの最良 ${distance}`, "これより近い点はないので飛ばします。", {now: [k]}); return; }
          const [a, b] = points[n.id], dd = (a - x) ** 2 + (b - y) ** 2;
          const better = dd < distance || (dd === distance && (best < 0 || n.id < best));
          if (better) { distance = dd; best = n.id; }
          let [first, second] = [n.left, n.right];
          if (boxDistance(first, x, y) > boxDistance(second, x, y)) [first, second] = [second, first];
          s.emit(`節点 ${k}（P${n.id}）：距離² ${dd}`, `${better ? `最良を P${n.id}（距離² ${dd}）に更新します。` : `いまの最良 P${best}（距離² ${distance}）より近くありません。`}${n.left >= 0 || n.right >= 0 ? `箱の近い子${first >= 0 ? `（節点 ${first}）` : ""}から調べます。` : ""}`, {now: [k]});
          visit(first); visit(second);
        };
        visit(root);
        visiting = -1;
        s.emit(`nearest(${x}, ${y}) = (${best}, ${distance})`, `いちばん近い点は P${best}（距離の 2 乗 ${distance}。同じ距離なら番号の小さい点）。`);
        s.answer(best);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- DynamicRectangleAffineSum（offline_query/dynamic_rectangle_affine_sum.hpp）：Kd 木＋遅延作用＋作り直し ----------
  function dynamicRectangleAffineSum(input) {
    const nodes = [];
    let root = -1, rect = null;
    const size = k => (k < 0 ? 0 : nodes[k].size);
    const applyNode = (k, a, b) => {
      if (k < 0) return;
      const n = nodes[k];
      n.value = safe(a * n.value + b); n.sum = safe(a * n.sum + b * n.size); n.a = safe(a * n.a); n.b = safe(a * n.b + b);
    };
    const push = k => { const {a, b} = nodes[k]; applyNode(nodes[k].left, a, b); applyNode(nodes[k].right, a, b); nodes[k].a = 1; nodes[k].b = 0; };
    const pull = k => {
      const n = nodes[k];
      n.size = 1; n.sum = n.value; n.xmin = n.xmax = n.x; n.ymin = n.ymax = n.y;
      for (const c of [n.left, n.right]) if (c >= 0) { const m = nodes[c]; n.size += m.size; n.sum = safe(n.sum + m.sum); n.xmin = Math.min(n.xmin, m.xmin); n.xmax = Math.max(n.xmax, m.xmax); n.ymin = Math.min(n.ymin, m.ymin); n.ymax = Math.max(n.ymax, m.ymax); }
    };
    const flatten = (k, ids) => { if (k < 0) return; push(k); flatten(nodes[k].left, ids); ids.push(k); flatten(nodes[k].right, ids); };
    const build = (ids, l, r, depth, parent) => {
      if (l === r) return -1;
      const mid = l + Math.trunc((r - l) / 2);
      nthElement(ids, l, mid, r, (a, b) => (depth % 2 ? nodes[a].y < nodes[b].y : nodes[a].x < nodes[b].x));
      const k = ids[mid];
      nodes[k].parent = parent; nodes[k].a = 1; nodes[k].b = 0;
      nodes[k].left = build(ids, l, mid, depth + 1, k); nodes[k].right = build(ids, mid + 1, r, depth + 1, k);
      pull(k); return k;
    };
    const s = session(({now = [], fresh = []} = {}) => ({
      state: {"size()": nodes.length, "root_": root},
      panels: [
        treePanel("Kd 木（上は分ける軸と遅延作用 (a, b)、下は値と部分木の和）", [{id: root}], k => [nodes[k].left, nodes[k].right], {
          label: k => `#${k} (${nodes[k].x}, ${nodes[k].y})`, sub: k => `値 ${nodes[k].value}・和 ${nodes[k].sum}`,
          top: k => `${nodes[k].depth % 2 ? "y" : "x"}${nodes[k].a !== 1 || nodes[k].b !== 0 ? `・(${nodes[k].a}, ${nodes[k].b})` : ""}`,
          cls: k => (fresh.includes(k) ? "changed" : ""), active: now, empty: "点がありません。"}),
        plane("点（下は値。値は部分木の遅延作用を配る前のもの）", {points: nodes.map((n, k) => ({x: n.x, y: n.y, label: `#${k}`, sub: String(n.value), state: now.includes(k) ? "now" : ""})), rects: rect ? [{...rect, state: "now"}] : []}),
      ]}));
    // 深さは図の軸の表示だけに使う（C++ は再帰の引数で持つ）
    const setDepth = (k, depth) => { if (k < 0) return; nodes[k].depth = depth; setDepth(nodes[k].left, depth + 1); setDepth(nodes[k].right, depth + 1); };
    s.emit("DynamicRectangleAffineSum()", "空の Kd 木から始めます。点は追加した順の番号 id で指します。");
    const rebuilt = [];
    const insert = (k, id, depth, parent) => {
      if (k < 0) { nodes[id].parent = parent; return id; }
      push(k);
      const left = depth % 2 ? nodes[id].y < nodes[k].y : nodes[id].x < nodes[k].x;
      if (left) nodes[k].left = insert(nodes[k].left, id, depth + 1, k);
      else nodes[k].right = insert(nodes[k].right, id, depth + 1, k);
      pull(k);
      if (4 * Math.max(size(nodes[k].left), size(nodes[k].right)) > 3 * nodes[k].size) {
        const ids = []; flatten(k, ids);
        const top = build(ids, 0, ids.length, depth, parent);
        rebuilt.push({at: k, ids: ids.slice(), top});
        return top;
      }
      return k;
    };
    const relation = (k, l, d, r, u) => {
      const n = nodes[k];
      if (n.xmax < l || !(n.xmin < r) || n.ymax < d || !(n.ymin < u)) return 0;
      return !(n.xmin < l) && n.xmax < r && !(n.ymin < d) && n.ymax < u ? 2 : 1;
    };
    const inside = (n, l, d, r, u) => !(n.x < l) && n.x < r && !(n.y < d) && n.y < u;
    const rectArgs = (l, d, r, u) => { for (const [v, name] of [[l, "left "], [d, "down "], [r, "right "], [u, "up "]]) integer(v, -99, 99, name); };
    s.run(input.ops, {
      add_point(x, y, v) {
        integer(x, -99, 99, "x "); integer(y, -99, 99, "y "); integer(v, -99, 99, "値 ");
        if (nodes.length >= 12) fail("図の点は 12 個までにしてください。");
        const id = nodes.length;
        nodes.push({x, y, xmin: x, xmax: x, ymin: y, ymax: y, value: v, sum: v, a: 1, b: 0, left: -1, right: -1, parent: -1, size: 1, depth: 0});
        rebuilt.length = 0;
        root = insert(root, id, 0, -1);
        setDepth(root, 0);
        rect = null;
        s.emit(`add_point(${x}, ${y}, ${v}) = ${id}`, `根から、深さが偶数なら x、奇数なら y を比べて降り、空いた所に節点 ${id} を付けました。通った節点の遅延作用は先に子へ配ります（新しい点は過去の作用を引き継がない）。${rebuilt.length ? `子の大きさが 3/4 を超えた部分木（${rebuilt.map(q => `節点 ${q.at} の下 ${q.ids.length} 点`).join("・")}）を、中央で分けて作り直しました。` : ""}`, {now: [id], fresh: rebuilt.flatMap(q => q.ids)});
        s.answer(id);
      },
      get(id) {
        if (!nodes.length) fail("点がまだありません（先に add_point）。");
        integer(id, 0, nodes.length - 1, "点の番号 id ");
        const path = []; for (let k = id; k >= 0; k = nodes[k].parent) path.push(k);
        for (const k of path.slice().reverse()) push(k);
        s.emit(`get(${id}) = ${nodes[id].value}`, `根から節点 ${id} までの遅延作用を上から順に配り（expose）、値を読みました。`, {now: path});
        s.answer(nodes[id].value);
      },
      set(id, v) {
        if (!nodes.length) fail("点がまだありません（先に add_point）。");
        integer(id, 0, nodes.length - 1, "点の番号 id "); integer(v, -99, 99, "値 ");
        const path = []; for (let k = id; k >= 0; k = nodes[k].parent) path.push(k);
        for (const k of path.slice().reverse()) push(k);
        nodes[id].value = v;
        for (const k of path) pull(k);
        s.emit(`set(${id}, ${v})`, "expose で作用を配ってから値を書きかえ、親へ向かって和を直しました。", {now: path, fresh: [id]});
      },
      sum(l, d, r, u) {
        rectArgs(l, d, r, u); rect = {l, d, r, u};
        if (!(l < r) || !(d < u)) { s.emit(`sum(${l}, ${d}, ${r}, ${u}) = 0`, "空の長方形は 0 です。"); s.answer(0); return; }
        const whole = [], partial = [];
        const query = k => {
          if (k < 0) return 0;
          const type = relation(k, l, d, r, u);
          if (!type) return 0;
          if (type === 2) { whole.push(k); return nodes[k].sum; }
          push(k); partial.push(k);
          const n = nodes[k];
          return (inside(n, l, d, r, u) ? n.value : 0) + query(n.left) + query(n.right);
        };
        const value = query(root);
        s.emit(`sum(${l}, ${d}, ${r}, ${u}) = ${value}`, `箱がまるごと入る部分木 ${whole.map(k => `#${k}`).join("・") || "なし"} は和をそのまま使い、一部だけ重なる節点 ${partial.map(k => `#${k}`).join("・") || "なし"} は作用を配ってから自分の点と子を調べました。`, {now: [...whole, ...partial]});
        s.answer(value);
      },
      apply(l, d, r, u, a, b) {
        rectArgs(l, d, r, u); integer(a, -9, 9, "a "); integer(b, -99, 99, "b ");
        rect = {l, d, r, u};
        if (!(l < r) || !(d < u)) { s.emit(`apply(${l}, ${d}, ${r}, ${u}, ${a}, ${b})`, "空の長方形なので何もしません。"); return; }
        const whole = [], partial = [];
        const update = k => {
          if (k < 0) return;
          const type = relation(k, l, d, r, u);
          if (!type) return;
          if (type === 2) { applyNode(k, a, b); whole.push(k); return; }
          push(k); partial.push(k);
          if (inside(nodes[k], l, d, r, u)) nodes[k].value = safe(a * nodes[k].value + b);
          update(nodes[k].left); update(nodes[k].right); pull(k);
        };
        update(root);
        s.emit(`apply(${l}, ${d}, ${r}, ${u}, ${a}, ${b})`, `w ← ${a}·w + ${b}。まるごと入る部分木 ${whole.map(k => `#${k}`).join("・") || "なし"} は根に作用を貯め（遅延）、一部だけ重なる節点 ${partial.map(k => `#${k}`).join("・") || "なし"} は自分の点を直して子へ進み、戻りながら和を直しました。`, {now: [...whole, ...partial], fresh: whole});
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  const MODES = {
    mo_with_updates: moWithUpdates, rollback_mo: rollbackMo, hilbert_order_mo: hilbertMo, mo_on_tree: moOnTree,
    static_range_inversions: staticRangeInversions, static_range_count_distinct: staticRangeCountDistinct, offline_rmq: offlineRmq,
    range_set: rangeSet, segment_tree_over_time: segmentTreeOverTime,
    compressed_fenwick_tree_2d: compressedFenwick, rectangle_add_point_get: input => rectangleStructure("rectangle_add_point_get", input),
    rectangle_add_rectangle_sum: input => rectangleStructure("rectangle_add_rectangle_sum", input), orthogonal_range_query: orthogonalRangeQuery,
    kd_tree: kdTree, dynamic_rectangle_affine_sum: dynamicRectangleAffineSum,
  };
  const api = {
    ids: Object.keys(MODES),
    run(id, input) { if (!MODES[id]) fail(`図解 ${id} はありません。`); return MODES[id](input || {}); },
    nthElement, hilbertOrder, moOrder,
  };
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.OfflineQueryVariants = api;
})(typeof window !== "undefined" ? window : globalThis);
