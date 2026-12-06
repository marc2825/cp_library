// DP・最適化（dp_optimization）のうち、直線・凸関数の図解 5 件の教材用モデル（Convex Hull Trick の DP・Li Chao 木・
// Li Chao 木の DP・Slope Trick・重み付き Slope Trick）。C++ と同じ手順で動かす：
//   ConvexHullTrick（data_structure/ConvexHullTrick.hpp）は直線を傾きの順の multiset に置き、隣との交点 p を持つ（最小化は符号を反転して最大化）。
//   LiChaoTree（li_chao_tree.hpp）は登録した座標の上のセグメント木で、真ん中の座標で勝つ直線を節に残す。
//   SlopeTrick（slope_trick.hpp）は左右 2 つのヒープと平行移動量、WeightedSlopeTrick は座標 → 重みの map で折れ点を持つ。
// 出力の形は variants_model.js（DPVariants）と同じで、その部品（helpers）を使う。
(function (root) {
  "use strict";
  const V = typeof module !== "undefined" && module.exports ? require("./variants_model.js") : root.DPVariants;
  const {fail, range, integer, list, vec, opt, numbers, choice, readOps, recorder, strip, table, grid} = V.helpers;
  const lineText = (a, b) => {
    const slope = a === 0 ? "" : a === 1 ? "x" : a === -1 ? "−x" : `${a < 0 ? "−" : ""}${Math.abs(a)}x`;
    if (!slope) return `${b < 0 ? "−" : ""}${Math.abs(b)}`;
    return b ? `${slope} ${b < 0 ? "−" : "+"} ${Math.abs(b)}` : slope;
  };
  const pText = p => (p === Infinity ? "+∞" : p === -Infinity ? "−∞" : p);

  // ---- Convex Hull Trick（CHT_min：MonotonicAdd = false）-----------------------------------
  // 直線 {k, m, p} を k の順に並べる（同じ k は後ろへ）。p はこの直線が最大になる x の右端（次の直線との交点の床）
  function cht(log) {
    const lines = [];
    const floorDiv = (a, b) => Math.floor(a / b);
    const calc = (a, b) => {
      if (b === lines.length) { lines[a].p = Infinity; return false; }
      const x = lines[a], y = lines[b];
      if (x.k === y.k) x.p = x.m > y.m ? Infinity : -Infinity;
      else x.p = floorDiv(y.m - x.m, x.k - y.k);
      return x.p >= y.p;
    };
    return {
      lines,
      add(k, m) {
        k = -k; m = -m;
        let c = 0; while (c < lines.length && lines[c].k <= k) ++c;
        lines.splice(c, 0, {k, m, p: 0});
        const removed = [];
        while (calc(c, c + 1)) removed.push(lines.splice(c + 1, 1)[0]);
        let prev = c, selfRemoved = false;
        if (c !== 0) { prev = c - 1; if (calc(prev, c)) { removed.push(lines.splice(c, 1)[0]); selfRemoved = true; calc(prev, c); } }
        for (;;) {
          const cur = prev;
          if (cur === 0) break;
          prev = cur - 1;
          if (!(lines[prev].p >= lines[cur].p)) break;
          removed.push(lines.splice(cur, 1)[0]); calc(prev, cur);
        }
        log && log({kind: "add", k, m, removed, selfRemoved});
      },
      query(x) {
        if (!lines.length) fail("直線が無いのに query を呼びました（C++ は assert で止まります）。");
        let i = 0; while (i < lines.length && lines[i].p < x) ++i;
        const l = lines[i];
        return {value: -(l.k * x + l.m), index: i};
      },
    };
  }
  function readHeights(input) {
    const h = numbers(input, "h", 8, 0, 50, "高さ h"), C = integer(input.c, 0, 99, "定数 C ");
    return {h, C};
  }
  function convexHullTrickDp(input) {
    const {h, C} = readHeights(input);
    const dp = h.map(() => null);
    let hot = [], at = -1, lastRemoved = [];
    const hull = cht(e => { lastRemoved = e.removed; });
    const {steps, emit} = recorder(() => ({
      state: {i: at, lines: hull.lines.length},
      panels: [table("multiset の直線（保存は符号を反転した −a, −b。傾きの順。p はその直線が最良の x の右端）", ["保存 k", "保存 m", "元の直線", "p"],
        hull.lines.map(l => [l.k, l.m, lineText(-l.k, -l.m), pText(l.p)]), {hot}),
        strip("dp[i]", dp.map(opt), {hot: at >= 0 && at < h.length ? [at] : [], labels: h.map((x, i) => `h=${x}`)})]}));
    emit("dp[i] = min_j dp[j] + (h[i] − h[j])² + C", `展開すると dp[j] + h[j]² − 2h[j]·h[i] は x = h[i] の直線の値です。直線 y = −2h[j]·x + (dp[j] + h[j]²) を足し、x = h[i] の最小を問い合わせます。C = ${C}。`, -1);
    h.forEach((x, i) => {
      at = i;
      if (i) {
        const q = hull.query(x);
        dp[i] = q.value + x * x + C; hot = [q.index];
        emit(`query(${x}) = ${q.value}`, `p ≥ ${x} となる最初の直線（lower_bound）が最良です。dp[${i}] = ${q.value} + ${x}² + ${C} = ${dp[i]}。`);
      } else { dp[0] = 0; }
      hull.add(-2 * x, dp[i] + x * x);
      hot = hull.lines.map((l, k) => (l.k === 2 * x && l.m === -(dp[i] + x * x) ? k : -1)).filter(k => k >= 0);
      emit(`add(${-2 * x}, ${dp[i] + x * x})`, `${i ? "" : "dp[0] = 0。"}直線 ${lineText(-2 * x, dp[i] + x * x)} を足しました。${lastRemoved.length ? `どの x でも最良にならない直線 ${lastRemoved.map(l => lineText(-l.k, -l.m)).join("・")} を消しました。` : ""}隣との交点 p を計算し直します。`);
    });
    at = h.length; hot = [];
    emit(`dp.back() = ${h.length ? dp[h.length - 1] : "—"}`, "直線の追加は償却 O(log n)、問い合わせは O(log n) です。");
    return {steps, answers: {}, result: {dp: vec(dp.map(opt)), last: h.length ? dp[h.length - 1] : "—"}, raw: dp};
  }

  // ---- Li Chao Tree（li_chao_tree.hpp。最小化）---------------------------------------------
  function liChao(coords, log) {
    const xs = [...new Set(coords)].sort((a, b) => a - b), size = xs.length;
    const tree = range(0, Math.max(1, 4 * size)).map(() => null);
    const evalLine = (line, x) => line.a * x + line.b;
    const insert = (k, l, r, line) => {
      if (!tree[k]) { tree[k] = line; log && log({kind: "place", k, l, r, line}); return; }
      const m = l + Math.floor((r - l) / 2);
      const left = evalLine(line, xs[l]) < evalLine(tree[k], xs[l]), mid = evalLine(line, xs[m]) < evalLine(tree[k], xs[m]);
      if (mid) { const t = tree[k]; tree[k] = line; line = t; }
      log && log({kind: "compare", k, l, r, m, mx: xs[m], left, mid, kept: tree[k], down: r - l === 1 ? null : line, side: left !== mid ? "左" : "右"});
      if (r - l === 1) return;
      if (left !== mid) insert(2 * k, l, m, line); else insert(2 * k + 1, m, r, line);
    };
    const segment = (k, l, r, ql, qr, line) => {
      if (qr <= l || r <= ql) return;
      if (ql <= l && r <= qr) { insert(k, l, r, line); return; }
      const m = l + Math.floor((r - l) / 2); segment(2 * k, l, m, ql, qr, line); segment(2 * k + 1, m, r, ql, qr, line);
    };
    const lowerBound = v => { let i = 0; while (i < size && xs[i] < v) ++i; return i; };
    return {
      xs, tree,
      addLine(a, b) { if (size) insert(1, 0, size, {a, b}); },
      addSegment(left, right, a, b) { if (left >= right || !size) return; segment(1, 0, size, lowerBound(left), lowerBound(right), {a, b}); },
      query(x) {
        const p = lowerBound(x);
        if (p === size || xs[p] !== x) fail(`座標 ${x} は登録していません（query は out_of_range を投げます）。`);
        let k = 1, l = 0, r = size, result = null;
        const path = [];
        for (;;) {
          path.push(k);
          if (tree[k]) { const y = evalLine(tree[k], x); if (result === null || y < result) result = y; }
          if (r - l === 1) return {value: result, path};
          const m = l + Math.floor((r - l) / 2);
          if (p < m) { k *= 2; r = m; } else { k = 2 * k + 1; l = m; }
        }
      },
      // 段ごとの節（根から）
      levels(hot) {
        const rows = [];
        const walk = (k, l, r, depth) => {
          if (l >= r) return;
          (rows[depth] = rows[depth] || []).push({start: l, span: r - l, range: `節 ${k}：x ∈ {${xs.slice(l, r).join(", ")}}`, value: tree[k] ? lineText(tree[k].a, tree[k].b) : "—", state: hot.includes(k) ? "now" : ""});
          if (r - l === 1) return;
          const m = l + Math.floor((r - l) / 2); walk(2 * k, l, m, depth + 1); walk(2 * k + 1, m, r, depth + 1);
        };
        walk(1, 0, size, 0);
        return rows;
      },
    };
  }
  const liChaoPanel = (t, hot) => ({title: `Li Chao 木（登録した座標 ${list(t.xs)} の上のセグメント木。節には「真ん中の座標で勝った直線」を置く。列の番号は座標の順位）`, levels: {cols: Math.max(1, t.xs.length), rows: t.xs.length ? t.levels(hot) : [[{start: 0, span: 1, range: "座標なし", value: "—"}]]}});
  function describe(events) {
    return events.map(e => (e.kind === "place" ? `節 ${e.k} は空なので置く` : `節 ${e.k}：真ん中 x = ${e.mx} で${e.mid ? "新しい直線が勝つので入れ替え" : "今の直線が勝つ"}${e.down ? `、負けた直線を${e.side}の子へ` : ""}`)).join("。");
  }
  function liChaoTree(input) {
    const coords = numbers(input, "xs", 8, -20, 20, "座標 xs");
    const ops = readOps(input, {add_line: ["int", "int"], add_segment: ["int", "int", "int", "int"], query: ["int"]}, 10);
    ops.forEach((op, k) => op.slice(1).forEach((x, i) => integer(x, -99, 99, `${k + 1} 番目の操作の ${i + 1} 番目の引数 `)));
    let events = [];
    const t = liChao(coords, e => events.push(e));
    const answers = {};
    let hot = [];
    const {steps, emit} = recorder(() => ({state: {}, panels: [liChaoPanel(t, hot)]}));
    emit("座標を登録", `座標を小さい順にして重複を除きます（${list(t.xs)}）。直線はこの座標の上だけで比べ、query もここにある x だけを受け付けます。`, -1);
    ops.forEach((op, k) => {
      events = [];
      const [name, ...args] = op;
      if (name === "add_line") {
        t.addLine(args[0], args[1]);
        hot = events.map(e => e.k);
        emit(`add_line(${args[0]}, ${args[1]})`, `${lineText(args[0], args[1])} を根から入れます。${describe(events) || "座標が無いので何もしません"}。`, k);
      } else if (name === "add_segment") {
        t.addSegment(...args);
        hot = events.map(e => e.k);
        emit(`add_segment(${args[0]}, ${args[1]}, ${args[2]}, ${args[3]})`, `x ∈ [${args[0]}, ${args[1]}) の座標だけに ${lineText(args[2], args[3])} を入れます：範囲をちょうど覆う節から下へ入れます。${describe(events) || "範囲に座標が無いので何もしません"}。`, k);
      } else {
        const q = t.query(args[0]);
        answers[k] = q.value === null ? "nullopt" : q.value; hot = q.path;
        emit(`query(${args[0]}) = ${answers[k]}`, `根から x = ${args[0]} の葉まで下り、途中の節の直線の値の最小を取ります（${q.path.length} 個の節）。`, k);
      }
    });
    hot = [];
    return {steps, answers, result: {coordinates: vec(t.xs)}, raw: {tree: t.tree}};
  }
  function liChaoDp(input) {
    const {h, C} = readHeights(input);
    let events = [];
    const t = liChao(h, e => events.push(e)), dp = h.map(() => null);
    let hot = [], at = -1;
    const {steps, emit} = recorder(() => ({
      state: {i: at},
      panels: [liChaoPanel(t, hot), strip("dp[i]", dp.map(opt), {hot: at >= 0 && at < h.length ? [at] : [], labels: h.map(x => `h=${x}`)})]}));
    emit("dp[i] = min_j dp[j] + (h[i] − h[j])² + C", `問い合わせる座標 h を先に登録し、直線 y = −2h[j]·x + (dp[j] + h[j]²) を足して x = h[i] の最小を問い合わせます。C = ${C}。`, -1);
    h.forEach((x, i) => {
      at = i;
      if (i) {
        events = [];
        const q = t.query(x);
        dp[i] = q.value + x * x + C; hot = q.path;
        emit(`query(${x}) = ${q.value}`, `根から x = ${x} の葉までの直線の最小です。dp[${i}] = ${q.value} + ${x}² + ${C} = ${dp[i]}。`);
      } else dp[0] = 0;
      events = [];
      t.addLine(-2 * x, dp[i] + x * x);
      hot = events.map(e => e.k);
      emit(`add_line(${-2 * x}, ${dp[i] + x * x})`, `${i ? "" : "dp[0] = 0。"}${describe(events)}。`);
    });
    at = h.length; hot = [];
    emit(`dp.back() = ${h.length ? dp[h.length - 1] : "—"}`, "追加・問い合わせとも O(log 座標の数) です。");
    return {steps, answers: {}, result: {dp: vec(dp.map(opt)), last: h.length ? dp[h.length - 1] : "—"}, raw: dp};
  }

  // ---- Slope Trick（slope_trick.hpp）----------------------------------------------------
  // 関数の値の表：折れ点の両側 2 つまで（最大 15 点）
  function valuesRow(points, evaluate) {
    const lo = points.length ? Math.min(...points) - 2 : -3, hi = points.length ? Math.max(...points) + 2 : 3;
    const xs = range(lo, hi + 1);
    const step = Math.max(1, Math.ceil(xs.length / 15));
    const shown = xs.filter((x, i) => i % step === 0 || x === hi);
    return {xs: shown, values: shown.map(evaluate)};
  }
  function slopeTrick(input) {
    const ops = readOps(input, {add_constant: ["int"], add_a_minus_x: ["int"], add_x_minus_a: ["int"], add_abs: ["int"], prefix_min: [], suffix_min: [], shift: ["int", "int"], evaluate: ["int"], argmin: [], minimum: []}, 12);
    ops.forEach((op, k) => op.slice(1).forEach((x, i) => integer(x, -50, 50, `${k + 1} 番目の操作の ${i + 1} 番目の引数 `)));
    const L = [], R = [];
    let shiftL = 0, shiftR = 0, minimum = 0;
    const left = () => Math.max(...L) + shiftL, right = () => Math.min(...R) + shiftR;
    const popMax = a => a.splice(a.indexOf(Math.max(...a)), 1);
    const popMin = a => a.splice(a.indexOf(Math.min(...a)), 1);
    const addAMinusX = a => {
      if (R.length && right() < a) { const r = right(); minimum += a - r; popMin(R); R.push(a - shiftR); L.push(r - shiftL); return `右の最小の折れ点 ${r} < ${a} なので、その分 ${a - r} を最小値に足し、${r} を左へ、${a} を右へ移します。`; }
      L.push(a - shiftL); return `${a} を左のヒープに入れます。`;
    };
    const addXMinusA = a => {
      if (L.length && left() > a) { const l = left(); minimum += l - a; popMax(L); L.push(a - shiftL); R.push(l - shiftR); return `左の最大の折れ点 ${l} > ${a} なので、その分 ${l - a} を最小値に足し、${l} を右へ、${a} を左へ移します。`; }
      R.push(a - shiftR); return `${a} を右のヒープに入れます。`;
    };
    const evaluate = x => { let v = minimum; for (const p of L) if (p + shiftL > x) v += p + shiftL - x; for (const p of R) if (p + shiftR < x) v += x - p - shiftR; return v; };
    const answers = {};
    const {steps, emit} = recorder(() => {
      const ls = L.map(p => p + shiftL).sort((a, b) => b - a), rs = R.map(p => p + shiftR).sort((a, b) => a - b), row = valuesRow([...ls, ...rs], evaluate);
      return {state: {min_f: minimum, shift_left: shiftL, shift_right: shiftR, L: vec(ls), R: vec(rs)},
        panels: [strip("左のヒープ L（折れ点。左ほど大きい。保存値 + shift_left）", ls.length ? ls : ["空"]), strip("右のヒープ R（折れ点。左ほど小さい。保存値 + shift_right）", rs.length ? rs : ["空"]),
          grid(`f(x)（最小値 ${minimum}。L の最大〜R の最小が最小の範囲）`, [row.values], {rowLabels: ["f(x)"], colLabels: row.xs.map(x => `x=${x}`)})]};
    });
    emit("f(x) = 0", "折れ点を左右 2 つのヒープに分けて持ちます。L の折れ点 p は (p − x)⁺、R の折れ点 p は (x − p)⁺ を表し、最小値 min_f と合わせて f を表します。", -1);
    ops.forEach((op, k) => {
      const [name, ...args] = op;
      let detail = "";
      if (name === "add_constant") { minimum += args[0]; detail = "最小値に足すだけです。"; }
      else if (name === "add_a_minus_x") detail = addAMinusX(args[0]);
      else if (name === "add_x_minus_a") detail = addXMinusA(args[0]);
      else if (name === "add_abs") detail = `${addAMinusX(args[0])} 続けて ${addXMinusA(args[0])}`;
      else if (name === "prefix_min") { R.length = 0; detail = "右のヒープを空にします（f(x) ← min_{y ≤ x} f(y)）。"; }
      else if (name === "suffix_min") { L.length = 0; detail = "左のヒープを空にします（f(x) ← min_{y ≥ x} f(y)）。"; }
      else if (name === "shift") {
        const [a, b] = args;
        if (a > b) fail(`${k + 1} 番目の操作：shift(${a}, ${b}) は a ≤ b にしてください（C++ は invalid_argument を投げます）。`);
        shiftL += a; shiftR += b; detail = `f(x) ← min_{x − b ≤ y ≤ x − a} f(y)：左の折れ点を ${a}、右の折れ点を ${b} だけずらします（ヒープの中身は変えず、ずらす量だけ持つ）。`;
      } else if (name === "evaluate") { answers[k] = evaluate(args[0]); detail = "ヒープを写して全部の折れ点を足します（O(N log N)）。"; }
      else if (name === "argmin") { answers[k] = `[${L.length ? left() : "−∞"}, ${R.length ? right() : "+∞"}]`; detail = "L の最大と R の最小の間が最小になる範囲です（空なら端が無い）。"; }
      else { answers[k] = minimum; detail = "min_f を返します。"; }
      emit(`${name}(${args.join(", ")})${k in answers ? ` = ${answers[k]}` : ""}`, detail, k);
    });
    return {steps, answers, result: {minimum, argmin: `[${L.length ? left() : "−∞"}, ${R.length ? right() : "+∞"}]`}, raw: {minimum}};
  }

  // ---- 重み付き Slope Trick（weighted_slope_trick.hpp）--------------------------------------
  function weightedSlopeTrick(input) {
    const ops = readOps(input, {add_constant: ["int"], add_a_minus_x: ["int", "int"], add_x_minus_a: ["int", "int"], add_abs: ["int", "int"], prefix_min: [], suffix_min: [], shift: ["int", "int"], reflect: [], evaluate: ["int"], argmin: [], minimum: [], breakpoint_count: []}, 12);
    ops.forEach((op, k) => op.slice(1).forEach((x, i) => integer(x, -50, 50, `${k + 1} 番目の操作の ${i + 1} 番目の引数 `)));
    let left = new Map(), right = new Map(), shiftL = 0, shiftR = 0, minimum = 0;
    const keys = m => [...m.keys()].sort((a, b) => a - b);
    const bump = (m, key, w) => m.set(key, (m.get(key) || 0) + w);
    const addAMinusX = (a, weight) => {
      if (weight < 0) fail("重みが負です（C++ は invalid_argument を投げます）。");
      const notes = [];
      while (weight > 0 && right.size) {
        const key = keys(right)[0], x = key + shiftR;
        if (x >= a) break;
        const moved = Math.min(weight, right.get(key));
        minimum += (a - x) * moved; weight -= moved;
        right.set(key, right.get(key) - moved); if (!right.get(key)) right.delete(key);
        bump(right, a - shiftR, moved); bump(left, x - shiftL, moved);
        notes.push(`右の折れ点 ${x} を重み ${moved} だけ左へ移す（最小値 +${(a - x) * moved}）`);
      }
      if (weight > 0) { bump(left, a - shiftL, weight); notes.push(`${a} を重み ${weight} で左へ`); }
      return notes.join("、");
    };
    const addXMinusA = (a, weight) => {
      if (weight < 0) fail("重みが負です（C++ は invalid_argument を投げます）。");
      const notes = [];
      while (weight > 0 && left.size) {
        const ks = keys(left), key = ks[ks.length - 1], x = key + shiftL;
        if (x <= a) break;
        const moved = Math.min(weight, left.get(key));
        minimum += (x - a) * moved; weight -= moved;
        left.set(key, left.get(key) - moved); if (!left.get(key)) left.delete(key);
        bump(left, a - shiftL, moved); bump(right, x - shiftR, moved);
        notes.push(`左の折れ点 ${x} を重み ${moved} だけ右へ移す（最小値 +${(x - a) * moved}）`);
      }
      if (weight > 0) { bump(right, a - shiftR, weight); notes.push(`${a} を重み ${weight} で右へ`); }
      return notes.join("、");
    };
    const evaluate = x => { let v = minimum; for (const [p, w] of left) if (p + shiftL > x) v += (p + shiftL - x) * w; for (const [p, w] of right) if (p + shiftR < x) v += (x - p - shiftR) * w; return v; };
    const argmin = () => { const lk = keys(left), rk = keys(right); return `[${lk.length ? lk[lk.length - 1] + shiftL : "−∞"}, ${rk.length ? rk[0] + shiftR : "+∞"}]`; };
    const answers = {};
    const {steps, emit} = recorder(() => {
      const ls = keys(left).reverse().map(p => `${p + shiftL}×${left.get(p)}`), rs = keys(right).map(p => `${p + shiftR}×${right.get(p)}`);
      const row = valuesRow([...keys(left).map(p => p + shiftL), ...keys(right).map(p => p + shiftR)], evaluate);
      return {state: {min_f: minimum, shift_left: shiftL, shift_right: shiftR, breakpoints: left.size + right.size},
        panels: [strip("左の map（座標×重み。左ほど大きい座標）", ls.length ? ls : ["空"]), strip("右の map（座標×重み。左ほど小さい座標）", rs.length ? rs : ["空"]),
          grid(`f(x)（最小値 ${minimum}）`, [row.values], {rowLabels: ["f(x)"], colLabels: row.xs.map(x => `x=${x}`)})]};
    });
    emit("f(x) = 0", "同じ座標の折れ点を 1 つにまとめ、重み（傾きの変化）を持たせます。重み w の折れ点を w 回くり返さずに、交差して動く折れ点の数だけの手間で更新します。", -1);
    ops.forEach((op, k) => {
      const [name, ...args] = op;
      let detail = "";
      if (name === "add_constant") { minimum += args[0]; detail = "最小値に足すだけです。"; }
      else if (name === "add_a_minus_x") detail = `${addAMinusX(args[0], args[1])}。`;
      else if (name === "add_x_minus_a") detail = `${addXMinusA(args[0], args[1])}。`;
      else if (name === "add_abs") detail = `${addAMinusX(args[0], args[1])}。続けて ${addXMinusA(args[0], args[1])}。`;
      else if (name === "prefix_min") { right = new Map(); detail = "右の map を空にします。"; }
      else if (name === "suffix_min") { left = new Map(); detail = "左の map を空にします。"; }
      else if (name === "shift") {
        const [a, b] = args;
        if (a > b) fail(`${k + 1} 番目の操作：shift(${a}, ${b}) は a ≤ b にしてください（C++ は invalid_argument を投げます）。`);
        shiftL += a; shiftR += b; detail = `左の折れ点を ${a}、右の折れ点を ${b} だけずらします。`;
      } else if (name === "reflect") {
        const l = new Map(), r = new Map();
        for (const [p, w] of right) l.set(-p, w);
        for (const [p, w] of left) r.set(-p, w);
        left = l; right = r;
        const offset = shiftL; shiftL = -shiftR; shiftR = -offset;
        detail = "f(x) ← f(−x)：左右の map を入れ替えて座標の符号を反転し、ずらす量も入れ替えて反転します。";
      } else if (name === "evaluate") { answers[k] = evaluate(args[0]); detail = "折れ点ごとに重み × 距離を足します。"; }
      else if (name === "argmin") { answers[k] = argmin(); detail = "左の最大の座標と右の最小の座標の間です。"; }
      else if (name === "minimum") { answers[k] = minimum; detail = "min_f を返します。"; }
      else { answers[k] = left.size + right.size; detail = "まとめた後の折れ点の数です。"; }
      emit(`${name}(${args.join(", ")})${k in answers ? ` = ${answers[k]}` : ""}`, detail, k);
    });
    return {steps, answers, result: {minimum, argmin: argmin()}, raw: {minimum}};
  }

  const MODELS = {convex_hull_trick_dp: convexHullTrickDp, li_chao_tree: liChaoTree, li_chao_dp: liChaoDp, slope_trick: slopeTrick, weighted_slope_trick: weightedSlopeTrick};
  const api = {MODES: Object.keys(MODELS), run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    return MODELS[id](input || {});
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.DPConvex = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
