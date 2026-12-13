/* 数値解析：合成 Simpson 則と適応 Simpson 則（integration.hpp）の 2 件。C++ と同じ順に long double（LongDouble）で計算し、手順を記録する。
 * 適応 Simpson の優先度付きキューは libstdc++ の std::priority_queue（push_heap・pop_heap）と同じ並びにする（推定誤差が同じ区間の順も一致）。
 *   NAIntegration.run(id, input) → {steps, result, raw}
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const C = node ? require("./common_model.js") : root.NACommon;
  const {LD, H, S, Stop, raise, guard, input, checked, num, count, tolerance, validate, midpoint, CompensatedSum, CppThrow, functionOf, graph, pt, seg, statusText} = C;
  const {fail, recorder, table, vars} = H;
  const K = LD.key, N = LD.toNumber, ZERO = LD.zero();
  const third = w => LD.div(LD.fromInt(w), LD.fromInt(3));

  // detail::integration_product：仮数どうしを掛けてから指数を戻す（途中で溢れない）
  function product(a, b, weight) {
    const [ma, ea] = LD.frexp(a), [mb, eb] = LD.frexp(b);
    return checked(LD.ldexp(LD.mul(LD.mul(ma, mb), weight), ea + eb));
  }
  // detail::integration_add：和の溢れ（overflow_error）は non_finite の停止に
  function addTo(sum, x) {
    try { sum.add(x); } catch (e) {
      if (e instanceof CppThrow && e.kind === "overflow_error") throw new Stop("non_finite");
      throw e;
    }
  }
  // Simpson の放物線（図用、double）
  const parabola = (fn, l, r, fl, fm, fr, samples = 16) => {
    const L = N(l), Rr = N(r), M = (L + Rr) / 2, a = N(fl), b = N(fm), c = N(fr);
    if (![L, Rr, a, b, c].every(Number.isFinite)) return [];
    return Array.from({length: samples + 1}, (_, i) => {
      const x = L + (Rr - L) * i / samples, u = (x - M) / ((Rr - L) / 2 || 1);
      return [x, b + (c - a) / 2 * u + (a - 2 * b + c) / 2 * u * u];
    });
  };
  const area = (pts, state) => (pts.length ? {points: [[pts[0][0], 0], ...pts, [pts[pts.length - 1][0], 0]], state} : null);

  // ================================ 合成 Simpson 則 ================================
  const SIMPSON_CAP = 128;
  function simpson(inp) {
    const fn = functionOf(inp);
    const a = num(inp.lower, "a（lower）"), b = num(inp.upper, "b（upper）");
    const n = count(inp.subdivisions, "分割数 n", 0, 1e9);
    input(a, "a"); input(b, "b");
    if (!n || n % 2) raise("invalid_argument", `分割数 n = ${n} が正の偶数ではありません（Simpson needs a positive even subdivision count）`);
    if (n > SIMPSON_CAP) fail(`図では分割数 ${SIMPSON_CAP} までです。`);
    const {steps, emit} = recorder();
    const r = {status: "converged", value: ZERO, evaluations: 0, panels: 0};
    const nodes = [];
    const plot = (hot, done) => graph(`y = ${fn.text}（Simpson の放物線で近似）`, fn, LD.min(a, b), LD.max(a, b), {
      polygons: done.map((k, i) => area(parabola(fn, nodes[2 * k].x, nodes[2 * k + 2].x, nodes[2 * k].y, nodes[2 * k + 1].y, nodes[2 * k + 2].y), i === done.length - 1 && hot ? "changed" : "")).filter(Boolean),
      points: nodes.map((p, i) => pt(p.x, p.y, i === nodes.length - 1 && hot ? `x${i}` : "", i === nodes.length - 1 && hot ? "now" : "muted"))});
    const nodeTable = hot => table("節点（重みは h/3 · 1, 4, 2, …, 4, 1）", ["i", "x_i", "f(x_i)", "重み / 3", "h·f·重み/3"], nodes.map((p, i) => [i, S(p.x), S(p.y), `${p.w}/3`, S(p.term)]),
      {hot: hot ? [nodes.length - 1] : []});
    emit("入力", `∫ ${fn.text} dx を a = ${S(a)} から b = ${S(b)} まで、幅 h = (b − a)/n の n = ${n} 個（偶数）の小区間で近似します。2 つずつ組にした ${n / 2} 個の区間で、端・中点・端を通る放物線を積分します（重み 1 : 4 : 1）。`,
      {n}, [plot(false, []), vars("入力", [["a", S(a)], ["b", S(b)], ["n", n]])]);
    if (LD.eq(a, b)) {
      emit("a = b", "区間の幅が 0 なので積分は 0（評価なし、panels = 0）。", {value: "0"}, [plot(false, []), vars("結果", [["value", "0"]])]);
      return done();
    }
    let sum = new CompensatedSum(), h;
    try {
      h = checked(LD.div(LD.sub(b, a), LD.fromInt(n)));
      if (LD.isZero(h)) throw new Stop("stagnation");
      let previous = a;
      for (let i = 0; i <= n; ++i) {
        const x = i === n ? b : LD.fma(h, LD.fromInt(i), a);
        if (i && (LD.lt(a, b) ? LD.le(x, previous) : LD.ge(x, previous))) throw new Stop("stagnation");
        previous = x;
        ++r.evaluations;
        const y = checked(fn.f(x));
        const w = i === 0 || i === n ? 1 : i % 2 ? 4 : 2, term = product(y, h, third(w));
        addTo(sum, term);
        nodes.push({x, y, w, term});
        const doneList = Array.from({length: Math.floor(i / 2)}, (_, k) => k);
        emit(`節点 ${i}`, `x_${i} = ${i === n ? "b" : `fma(h, ${i}, a)`} = ${S(x)}、f = ${S(y)}。重み ${w}/3 を掛けた h·f·${w}/3 = ${S(term)} を補償和（Neumaier）に足します。${i && i % 2 === 0 ? `区間 ${i / 2} の放物線が閉じました。` : ""}いまの和 ${S(sum.value())}。`,
          {i, sum: S(sum.value())}, [plot(i >= 2 && i % 2 === 0, doneList), nodeTable(true), vars("和", [["h", S(h)], ["sum.value()", S(sum.value())], ["evaluations", r.evaluations]])]);
      }
      r.value = sum.value();
      r.panels = n / 2;
    } catch (e) {
      if (e instanceof Stop) r.status = e.status;
      else throw e;
    }
    return done();
    function done() {
      const why = {stagnation: "幅 h が 0 か、節点が丸めで増えなくなりました。", non_finite: "関数値・積・和のどれかが有限でなくなりました。"};
      emit("結果", `status = ${statusText(r.status)}。${why[r.status] || ""}value = ${S(r.value)}（評価 ${r.evaluations} 回、放物線 ${r.panels} 個）。3 次以下の多項式なら丸めを除き正確です。error_estimate は持ちません。`,
        {status: r.status, value: S(r.value)}, [plot(false, Array.from({length: r.panels}, (_, k) => k)), ...(nodes.length ? [nodeTable(false)] : [])]);
      return {steps, result: {status: r.status, value: S(r.value), evaluations: r.evaluations, panels: r.panels},
        raw: `${r.status} ${K(r.value)} none ${r.evaluations} ${r.panels}`};
    }
  }

  // ================================ 適応 Simpson 則 ================================
  // libstdc++ の std::priority_queue<Panel>（operator< は error の比較、最大が top）
  class Heap {
    constructor() { this.c = []; }
    less(x, y) { return LD.lt(x.error, y.error); }
    pushUp(hole, top, value) {
      const c = this.c;
      let parent = Math.floor((hole - 1) / 2);
      while (hole > top && this.less(c[parent], value)) { c[hole] = c[parent]; hole = parent; parent = Math.floor((hole - 1) / 2); }
      c[hole] = value;
    }
    push(x) { this.c.push(x); this.pushUp(this.c.length - 1, 0, x); }
    pop() {
      const c = this.c, len = c.length - 1;
      if (len > 0) { // __pop_heap(first, last − 1, last − 1)
        const value = c[len];
        c[len] = c[0];
        let hole = 0, second = 0;
        while (second < Math.floor((len - 1) / 2)) {
          second = 2 * (second + 1);
          if (this.less(c[second], c[second - 1])) --second;
          c[hole] = c[second]; hole = second;
        }
        if ((len & 1) === 0 && second === Math.floor((len - 2) / 2)) { second = 2 * (second + 1); c[hole] = c[second - 1]; hole = second - 1; }
        this.pushUp(hole, 0, value);
      }
      return c.pop();
    }
    top() { return this.c[0]; }
    get size() { return this.c.length; }
  }
  const EVALUATION_CAP = 4000;
  function adaptiveSimpson(inp) {
    const fn = functionOf(inp);
    let a = num(inp.lower, "a（lower）"), b = num(inp.upper, "b（upper）");
    const tol = tolerance(inp.absolute, inp.relative);
    const maxEv = count(inp.max_evaluations, "max_evaluations", 0, 1e9), maxDepth = count(inp.max_depth, "max_depth", 0, 1e9);
    input(a, "a"); input(b, "b");
    validate(tol);
    const {steps, emit} = recorder();
    const out = {status: "converged", value: ZERO, error: ZERO, evaluations: 0, panels: 0};
    const lo0 = LD.min(a, b), hi0 = LD.max(a, b);
    const leaves = []; // 図：いまの分割（キューにある区間と、深さの上限で外した区間）
    // 区間が多いときは、いま見ている区間だけ放物線で塗り、ほかは x 軸上の境目の線にする
    const plot = (hot, fresh) => {
      const many = leaves.length > 48, shown = many ? leaves.filter(p => p === hot || fresh.includes(p)) : leaves;
      return graph(`y = ${fn.text}`, fn, lo0, hi0, {
        polygons: shown.map(p => area(parabola(fn, p.a, p.b, p.fa, p.fm, p.fb, 8), p === hot ? "now" : fresh.includes(p) ? "changed" : "")).filter(Boolean),
        segments: many ? leaves.map(p => seg(p.a, ZERO, p.a, p.fa, "muted")) : [],
        points: hot ? [pt(hot.a, hot.fa, "", "now"), pt(hot.b, hot.fb, "", "now")] : []});
    };
    const queueTable = (heap, hot) => {
      const list = heap.c.slice().sort((x, y) => LD.cmp(y.error, x.error) || 0).slice(0, 12);
      return table(`優先度付きキュー（推定誤差の大きい順、${heap.size} 区間${heap.size > 12 ? "のうち上位 12" : ""}）`, ["区間", "深さ", "推定誤差 |δ|", "値 fine + δ"],
        list.map(p => [`[${LD.g(p.a, 8)}, ${LD.g(p.b, 8)}]`, p.depth, S(p.error), S(p.value)]), {hot: hot && list[0] === hot ? [0] : []});
    };
    const totals = (total, errors) => vars("全体", [["value = sign · total", S(out.value)], ["error_estimate = max(0, errors)", S(out.error)],
      ["許容 absolute + relative · |value|", S(LD.add(tol.absolute, LD.mul(tol.relative, LD.abs(out.value))))], ["evaluations", `${out.evaluations} / ${maxEv}`], ["panels", out.panels]]);
    emit("入力", `∫ ${fn.text} dx を a = ${S(a)} から b = ${S(b)} まで。区間ごとに Simpson（端と中点）と、半分ずつの Simpson（4 等分点も使う）の差 δ = (fine − coarse)/15 を誤差の推定にし、全体の推定誤差が absolute + relative·|値| 以下になるまで、推定誤差の最も大きい区間から 2 つに割ります。`,
      {a: S(a), b: S(b)}, [plot(null, []), vars("入力", [["a", S(a)], ["b", S(b)], ["absolute", S(tol.absolute)], ["relative", S(tol.relative)], ["max_evaluations", maxEv], ["max_depth", maxDepth]])]);
    if (LD.eq(a, b)) {
      emit("a = b", "区間の幅が 0 なので積分 0、推定誤差 0（評価なし）。", {}, [plot(null, []), totals()]);
      return finish();
    }
    const sign = LD.lt(a, b) ? 1 : -1;
    if (LD.gt(a, b)) [a, b] = [b, a];
    const heap = new Heap(), total = new CompensatedSum(), errors = new CompensatedSum();
    let roundoff = false;
    const evaluate = x => {
      if (out.evaluations === maxEv) throw new Stop("max_evaluations");
      if (out.evaluations === EVALUATION_CAP) fail(`図では評価 ${EVALUATION_CAP} 回までです。max_evaluations を ${EVALUATION_CAP} 以下にするか、許容誤差を大きくしてください。`);
      ++out.evaluations;
      return checked(fn.f(x));
    };
    const W6 = LD.div(LD.fromInt(1), LD.fromInt(6)), W23 = LD.div(LD.fromInt(2), LD.fromInt(3)), W12 = LD.div(LD.fromInt(1), LD.fromInt(12)), W3 = LD.div(LD.fromInt(1), LD.fromInt(3));
    const make = (l, r, fl, fm, fr, depth) => {
      const m = midpoint(l, r), lm = midpoint(l, m), rm = midpoint(m, r);
      if (LD.eq(lm, l) || LD.eq(lm, m) || LD.eq(rm, m) || LD.eq(rm, r)) throw new Stop("stagnation");
      const ql = evaluate(lm), qr = evaluate(rm), h = checked(LD.sub(r, l));
      const coarse = new CompensatedSum(), fine = new CompensatedSum();
      for (const [y, w] of [[fl, W6], [fm, W23], [fr, W6]]) addTo(coarse, product(y, h, w));
      for (const [y, w] of [[fl, W12], [ql, W3], [fm, W6], [qr, W3], [fr, W12]]) addTo(fine, product(y, h, w));
      const cv = coarse.value(), fv = fine.value(), delta = checked(LD.div(LD.sub(fv, cv), LD.fromInt(15)));
      return {a: l, b: r, fa: fl, fm, fb: fr, fl: ql, fr: qr, value: checked(LD.add(fv, delta)), error: LD.abs(delta), depth, coarse: cv, fine: fv};
    };
    const push = p => { if (p.depth < maxDepth) heap.push(p); };
    const panelRows = list => table("作った区間", ["区間", "深さ", "coarse", "fine", "δ = (fine − coarse)/15", "値 fine + δ"],
      list.map(p => [`[${LD.g(p.a, 8)}, ${LD.g(p.b, 8)}]`, p.depth, S(p.coarse), S(p.fine), S(LD.div(LD.sub(p.fine, p.coarse), LD.fromInt(15))), S(p.value)]));
    // 手順は最初の SHOWN 回の反復まで記録し、その先は最後にまとめる（ページが重くならないように）
    const SHOWN = 200;
    let iteration = 0;
    const show = (title, text, state, panels) => { if (iteration <= SHOWN) emit(title, text, state, panels); };
    const skipped = () => { if (iteration > SHOWN) emit(`反復 ${SHOWN + 1}〜${iteration}（省略）`, `図では最初の ${SHOWN} 回の反復だけ手順を記録しています。この間も同じ規則で、推定誤差の最も大きい区間から割りました。`, {}, [plot(null, []), totals()]); };
    try {
      const m = midpoint(a, b);
      const fa = evaluate(a), fm = evaluate(m), fb = evaluate(b);
      const first = make(a, b, fa, fm, fb, 0);
      addTo(total, first.value);
      addTo(errors, first.error);
      out.panels = 1;
      push(first);
      leaves.push(first);
      emit("最初の区間", `[a, b] の端・中点・4 等分点の 5 点（評価 ${out.evaluations} 回）で coarse と fine を作り、値 fine + δ と推定誤差 |δ| = ${S(first.error)} を全体の和に入れます。${first.depth < maxDepth ? "区間をキューに入れます。" : "深さの上限 0 なのでキューには入れません。"}`,
        {panels: 1}, [plot(first, [first]), panelRows([first])]);
      for (;;) {
        out.value = LD.mul(LD.fromInt(sign), total.value());
        out.error = LD.max(ZERO, errors.value());
        const threshold = LD.add(tol.absolute, LD.mul(tol.relative, LD.abs(out.value)));
        if (LD.le(out.error, threshold)) {
          skipped();
          emit("推定誤差が許容以下", `全体の推定誤差 ${S(out.error)} ≤ 許容 ${S(threshold)} なので止めます（converged）。`, {status: "converged"}, [plot(null, []), totals(), queueTable(heap, null)]);
          return finish();
        }
        if (!heap.size) {
          out.status = roundoff ? "stagnation" : "max_depth";
          skipped();
          emit("割れる区間がない", `キューが空です。${roundoff ? "丸めで 4 等分点が区別できない区間を外したので stagnation" : `どの区間も深さの上限 ${maxDepth} に達したので max_depth`} で止めます。`, {status: out.status}, [plot(null, []), totals(), queueTable(heap, null)]);
          return finish();
        }
        const p = heap.top();
        const qt = iteration < SHOWN || maxEv - out.evaluations < 4 ? queueTable(heap, p) : null;
        heap.pop();
        if (maxEv - out.evaluations < 4) {
          out.status = "max_evaluations";
          skipped();
          emit("評価の残りが足りない", `区間を 2 つに割ると評価が 4 回要りますが、残りは ${maxEv - out.evaluations} 回です。max_evaluations で止めます。`, {status: out.status}, [plot(p, []), totals(), qt]);
          return finish();
        }
        ++iteration;
        const mid = midpoint(p.a, p.b), lmid = midpoint(p.a, mid), rmid = midpoint(mid, p.b);
        const ok = (lo, hi) => { const x = midpoint(lo, hi); return LD.gt(x, lo) && LD.lt(x, hi); };
        if (!(ok(p.a, lmid) && ok(lmid, mid) && ok(mid, rmid) && ok(rmid, p.b))) {
          roundoff = true;
          show(`反復 ${iteration}：丸めで割れない`, `区間 [${S(p.a)}, ${S(p.b)}] を割ると子の 4 等分点が丸めで重なるので、割らずにキューから外します（値はそのまま全体に残ります）。`, {roundoff: "true"}, [plot(p, []), totals(), qt]);
          continue;
        }
        const left = make(p.a, mid, p.fa, p.fl, p.fm, p.depth + 1);
        const right = make(mid, p.b, p.fm, p.fr, p.fb, p.depth + 1);
        addTo(total, LD.neg(p.value)); addTo(total, left.value); addTo(total, right.value);
        addTo(errors, LD.neg(p.error)); addTo(errors, left.error); addTo(errors, right.error);
        ++out.panels;
        push(left); push(right);
        leaves.splice(leaves.indexOf(p), 1, left, right);
        if (iteration <= SHOWN) {
          const now = {value: out.value, error: out.error};
          out.value = LD.mul(LD.fromInt(sign), total.value());
          out.error = LD.max(ZERO, errors.value());
          const t = totals();
          out.value = now.value; out.error = now.error; // C++ は次の反復の始めで更新する
          show(`反復 ${iteration}：区間を割る`, `推定誤差が最大の区間 [${S(p.a)}, ${S(p.b)}]（|δ| = ${S(p.error)}、深さ ${p.depth}）を中点で 2 つに割ります。親の点を使い回すので新しい評価は 4 回。全体の和から親の値と誤差を引き、子の 2 つを足します${left.depth < maxDepth ? "" : "（子は深さの上限なのでキューに入れません）"}。`,
          {panels: out.panels}, [plot(null, [left, right]), panelRows([left, right]), t, qt]);
        }
      }
    } catch (e) {
      if (e instanceof Stop) out.status = e.status;
      else throw e;
    }
    if (!out.panels) out.error = LD.inf();
    skipped();
    emit("途中で停止", `${out.status === "max_evaluations" ? "評価の回数が max_evaluations に達しました" : out.status === "stagnation" ? "区間の 4 等分点が丸めで重なりました" : "関数値・積・和のどれかが有限でなくなりました"}（${out.status}）。${out.panels ? "" : "区間が 1 つもできていないので error_estimate = inf。"}`,
      {status: out.status}, [plot(null, []), totals()]);
    return finish();
    function finish() {
      emit("結果", `status = ${statusText(out.status)}。value = ${S(out.value)}、error_estimate = ${S(out.error)}（厳密な上界ではありません）。評価 ${out.evaluations} 回、区間 ${out.panels} 個。`,
        {status: out.status, value: S(out.value)}, [plot(null, []), totals()]);
      return {steps, result: {status: out.status, value: S(out.value), error_estimate: S(out.error), evaluations: out.evaluations, panels: out.panels},
        raw: `${out.status} ${K(out.value)} ${K(out.error)} ${out.evaluations} ${out.panels}`};
    }
  }

  const MODELS = {simpson, adaptive_simpson: adaptiveSimpson};
  const api = {MODES: Object.keys(MODELS), run(id, inp) {
    if (!MODELS[id]) fail("内部エラー：モードが分かりません。");
    return guard(MODELS[id])(inp);
  }};
  if (node) module.exports = api;
  else root.NAIntegration = api;
})(typeof window !== "undefined" ? window : globalThis);
