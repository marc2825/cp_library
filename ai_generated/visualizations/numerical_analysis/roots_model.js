/* 数値解析：安定な二次方程式（quadratic.hpp）・二分法と Brent 法と Newton 法（root_finding.hpp）・
 * 多項式の実根の分離（polynomial_roots.hpp）の 5 件。C++ と同じ順に long double（LongDouble）と有理数で計算し、手順を記録する。
 *   NARoots.run(id, input) → {steps, result, raw}（raw は C++ のドライバと同じ形の 1 行。テストで比べる）
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const C = node ? require("./common_model.js") : root.NACommon;
  const {LD, H, S, Stop, raise, guard, input, checked, num, nums, count, tolerance, validate, almostEqual, midpoint, opposite, halfDistance, maxOf,
    functionOf, graph, pt, seg, statusText} = C;
  const {fail, recorder, table, vars} = H;
  const R = LD.R, K = LD.key, N = LD.toNumber, ZERO = LD.zero(), TWO = LD.fromInt(2);
  const G = (x, p = 21) => LD.g(x, p);
  const yes = b => (b ? "true" : "false");

  // ================================ 二次方程式 ================================
  function quadratic(inp) {
    const a = num(inp.a, "a"), b = num(inp.b, "b"), c = num(inp.c, "c");
    const {steps, emit} = recorder();
    const out = {status: "converged", all_real: false, roots: []};
    const an = N(a), bn = N(b), cn = N(c), fn = {plot: x => (an * x + bn) * x + cn};
    const coef = [["a", String(inp.a).trim(), S(a)], ["b", String(inp.b).trim(), S(b)], ["c", String(inp.c).trim(), S(c)]];
    const inputTable = table("係数（入力した 10 進 → いちばん近い long double）", ["係数", "入力", "long double の値"], coef);
    const view = () => {
      const xs = out.roots.map(N).filter(Number.isFinite);
      if (an && Number.isFinite(-bn / (2 * an))) xs.push(-bn / (2 * an));
      if (!xs.length) xs.push(0);
      const lo = Math.min(...xs), hi = Math.max(...xs), pad = Math.max((hi - lo) * 0.35, Math.abs(hi) * 0.05, 1);
      return [lo - pad, hi + pad];
    };
    const plot = state => { const [lo, hi] = view(); return graph("y = ax² + bx + c（根は x 軸との交点）", fn, lo, hi, {points: out.roots.map((r, i) => pt(r, ZERO, `x${i + 1}`, state))}); };
    emit("入力", `long double の a = ${S(a)}, b = ${S(b)}, c = ${S(c)} から、ax² + bx + c = 0 の実根を昇順に求めます。入力の 10 進は最も近い long double に丸めてから使います（0.1 などは二進で割り切れません）。`,
      {a: S(a), b: S(b), c: S(c)}, [plot(""), inputTable]);
    for (const [x, name] of [[a, "a"], [b, "b"], [c, "c"]]) input(x, name);
    try {
      if (LD.isZero(a)) {
        if (LD.isZero(b)) {
          out.all_real = LD.isZero(c);
          emit("a = b = 0：定数の式", out.all_real ? "式は 0 = 0 なので、すべての実数が解です（all_real = true、roots は空）。" : `式は ${S(c)} = 0 で、解がありません（roots は空）。`, {all_real: yes(out.all_real)}, [plot(""), inputTable]);
        } else {
          const r = checked(LD.div(LD.neg(c), b));
          out.roots.push(r);
          emit("a = 0：一次式", `bx + c = 0 なので x = −c / b = ${S(r)}（long double の割り算 1 回）。`, {roots: S(r)}, [plot("changed"), inputTable]);
        }
      } else if (LD.isZero(c)) {
        const other = checked(LD.div(LD.neg(b), a));
        out.roots = LD.isZero(other) ? [ZERO] : [LD.min(ZERO, other), LD.max(ZERO, other)];
        emit("c = 0：x(ax + b) = 0", `根は 0 と −b / a = ${S(other)}。${LD.isZero(other) ? "同じ値なので 1 回だけ（重根）。" : "昇順に並べます。"}`, {roots: out.roots.map(S).join(" ")}, [plot("changed"), inputTable]);
      } else {
        const A = R.fromBinary(a), B = R.fromBinary(b), Cq = R.fromBinary(c);
        const disc = R.sub(R.mul(B, B), R.mul(R.mul(R.of(4), A), Cq)), sign = R.sign(disc);
        const naive = LD.sub(LD.mul(b, b), LD.mul(LD.mul(LD.fromInt(4), a), c));
        const discRows = [["判別式 D = b² − 4ac（入力の二進値で正確に）", LD.gq(disc.n, disc.d, 12), sign > 0 ? "正" : sign < 0 ? "負" : "0"],
          ["比較：long double でそのまま計算した b·b − 4·a·c", G(naive, 12), LD.isZero(naive) ? "0" : LD.signbit(naive) ? "負" : "正"]];
        emit("判別式の符号を正確に", `a, b, c の二進の値を有理数（BigRational）に直し、D = b² − 4ac を誤差なく計算します。符号は ${sign > 0 ? "正（実根 2 個）" : sign < 0 ? "負（実根なし）" : "0（重根）"}です。long double のままだと b² と 4ac が近いとき符号を誤ることがあります。`,
          {D: sign > 0 ? "正" : sign < 0 ? "負" : "0"}, [plot(""), table("判別式", ["値", "≈", "符号"], discRows), inputTable]);
        if (sign < 0) {
          // 実根なし
        } else if (sign === 0) {
          const r = R.toBinary(R.div(R.neg(B), R.mul(R.of(2), A)));
          out.roots.push(r);
          emit("重根 −b / 2a", `D = 0 なので根は −b / (2a) の 1 つ。有理数で正確に求めてから long double に直します（rational_to_long_double）：${S(r)}。`, {roots: S(r)}, [plot("changed"), inputTable]);
        } else {
          const scale = maxOf(LD.abs(a), LD.abs(b), LD.abs(c));
          const aa = LD.div(a, scale), bb = LD.div(b, scale), cc = LD.div(c, scale);
          const rows = [["scale = max(|a|, |b|, |c|)", S(scale)], ["a / scale", S(aa)], ["b / scale", S(bb)], ["c / scale", S(cc)]];
          if (LD.isZero(aa) || (!LD.isZero(b) && LD.isZero(bb)) || (!LD.isZero(c) && LD.isZero(cc))) {
            emit("正規化でアンダーフロー", "係数を最大の絶対値で割ったら 0 になる係数が出ました。long double では表せない比なので non_finite で止めます。", {}, [plot(""), vars("正規化", rows)]);
            throw new Stop("non_finite");
          }
          const ES = R.fromBinary(scale), d = R.toBinary(R.div(disc, R.mul(ES, ES)));
          rows.push(["d = D / scale²（有理数 → long double）", S(d)]);
          if (LD.isZero(d)) {
            emit("正規化した判別式が 0 に", "D / scale² が long double で 0 に丸まりました（アンダーフロー）。non_finite で止めます。", {}, [plot(""), vars("正規化", rows)]);
            throw new Stop("non_finite");
          }
          const sq = LD.sqrt(d), q = LD.div(LD.neg(LD.add(bb, LD.copysign(sq, bb))), TWO);
          rows.push(["√d", S(sq)], ["q = −(b + sign(b)·√d) / 2", S(q)]);
          const x = checked(LD.div(q, aa)), y = checked(LD.div(cc, q));
          out.roots = [LD.min(x, y), LD.max(x, y)];
          rows.push(["q / a", S(x)], ["c / q", S(y)]);
          const comp = [];
          const ns = LD.sqrt(naive);
          if (!LD.isNaN(ns)) {
            const two = LD.mul(TWO, a), r1 = LD.div(LD.sub(LD.neg(b), ns), two), r2 = LD.div(LD.add(LD.neg(b), ns), two);
            comp.push(["(−b − √(b² − 4ac)) / 2a", S(LD.min(r1, r2))], ["(−b + √(b² − 4ac)) / 2a", S(LD.max(r1, r2))]);
          }
          emit("相殺を避ける q と、q/a・c/q", `係数を scale で割って溢れを防ぎ、q = −(b + sign(b)√d) / 2 を作ります。b と sign(b)√d は同じ符号なので足しても桁が落ちません。根は q / a と c / q（積が c / a になる組）です。${comp.length ? "下の表の素朴な公式は −b と √(b² − 4ac) が近いとき桁落ちします。" : ""}`,
            {roots: out.roots.map(S).join(" ")}, [plot("changed"), vars("計算（正規化した係数で）", rows), ...(comp.length ? [vars("比較：素朴な公式（long double。ライブラリは使わない）", comp)] : [])]);
        }
      }
    } catch (e) {
      if (e instanceof Stop) { out.status = e.status; out.roots = []; }
      else if (e && e.kind === "overflow_error") { out.status = "non_finite"; out.roots = []; }
      else throw e;
    }
    emit("結果", `status = ${statusText(out.status)}。${out.roots.length ? `根は ${out.roots.map(S).join(", ")}（昇順。重根は 1 回）。` : out.all_real ? "すべての実数が解です。" : "実根はありません。"}根そのものは近似値で、判別式の符号だけが正確です。`,
      {status: out.status, roots: out.roots.map(S).join(" ")}, [plot("changed"), inputTable]);
    return {steps, result: {status: out.status, all_real: yes(out.all_real), roots: out.roots.length ? out.roots.map(S).join(" ") : "（なし）"},
      raw: `${out.status} ${out.all_real ? 1 : 0} ${out.roots.length}${out.roots.map(r => " " + K(r)).join("")}`};
  }

  // ================================ 二分法・Brent 法・Newton 法 ================================
  const ITERATION_CAP = 400;
  const CRIT = {none: "none（停止の理由は status）", exact: "exact（f = 0）", residual: "residual（|f| ≤ value_tolerance）", interval: "interval（区間が x_tolerance 以下）"};
  function rootOptions(inp, needX) {
    const xt = needX ? tolerance(inp.x_absolute, inp.x_relative, "x_tolerance") : {absolute: LD.parse("1e-12"), relative: LD.parse("1e-12")};
    const vt = num(inp.value_tolerance, "value_tolerance");
    const maxIt = count(inp.max_iterations, "max_iterations", 0, 1e9), maxEv = count(inp.max_evaluations, "max_evaluations", 0, 1e9);
    return {xt, vt, maxIt, maxEv};
  }
  function validateRoot(o) { // RootOptions::validate
    validate(o.xt);
    if (!LD.isFinite(o.vt)) raise("invalid_argument", `value_tolerance = ${S(o.vt)} が有限ではありません（finite input required）`);
    if (LD.lt(o.vt, ZERO)) raise("invalid_argument", `value_tolerance = ${S(o.vt)} が負です（negative residual tolerance）`);
  }
  const rootResult = r => ({status: r.status, criterion: r.criterion, root: S(r.root), value: S(r.value), lower: S(r.lower), upper: S(r.upper),
    iterations: r.iterations, evaluations: r.evaluations, bracketed: yes(r.bracketed)});
  const rootRaw = r => `${r.status} ${r.criterion} ${K(r.root)} ${K(r.value)} ${K(r.lower)} ${K(r.upper)} ${r.iterations} ${r.evaluations} ${r.bracketed ? 1 : 0}`;
  function rootValue(r, o) {
    if (LD.isZero(r.value) || LD.le(LD.abs(r.value), o.vt)) {
      r.status = "converged"; r.criterion = LD.isZero(r.value) ? "exact" : "residual";
      return true;
    }
    return false;
  }

  function bracket(inp, brent) {
    const fn = functionOf(inp);
    const lower = num(inp.lower, "lower"), upper = num(inp.upper, "upper"), o = rootOptions(inp, true);
    input(lower, "lower"); input(upper, "upper");
    validateRoot(o);
    if (LD.gt(lower, upper)) raise("invalid_argument", `lower = ${S(lower)} > upper = ${S(upper)} です（reversed root interval）`);
    const {steps, emit} = recorder();
    const r = {status: "max_iterations", criterion: "none", root: lower, value: LD.NAN, lower, upper, iterations: 0, evaluations: 0, bracketed: false};
    const evaluate = x => { if (r.evaluations === o.maxEv) throw new Stop("max_evaluations"); ++r.evaluations; return checked(fn.f(x)); };
    const name = brent ? "Brent 法" : "二分法";
    const plot = (marks, bracketSeg) => graph(`y = ${fn.text}`, fn, lower, upper, {points: marks.filter(m => m && LD.isFinite(m[1])).map(([x, y, label, state]) => pt(x, y, label, state)),
      segments: bracketSeg ? [seg(bracketSeg[0], ZERO, bracketSeg[1], ZERO, "now", "")] : []});
    const pointTable = rows => table("点と関数値", ["点", "x", "f(x)", "役割"], rows.filter(Boolean));
    const counters = extra => vars("数え上げ", [["iterations", r.iterations], ["evaluations", `${r.evaluations} / ${o.maxEv}`], ...(extra || [])]);
    emit("入力", `f(x) = ${fn.text} の根を [${S(lower)}, ${S(upper)}] で${name}で探します。端点の f の符号（signbit）が違えば、連続関数なら間に根があります。止まる条件は |f| ≤ value_tolerance（${S(o.vt)}）、区間が almost_equal（absolute ${S(o.xt.absolute)}・relative ${S(o.xt.relative)}）、反復 ${o.maxIt} 回、評価 ${o.maxEv} 回です。`,
      {lower: S(lower), upper: S(upper)}, [plot([], [lower, upper]), counters()]);
    let a = lower, b = upper, fa, fb, c, fc, d, bisected = true;
    try {
      fa = evaluate(a);
      r.value = fa;
      if (rootValue(r, o)) {
        emit("f(lower) で停止", `f(lower) = ${S(fa)}：${r.criterion === "exact" ? "ちょうど 0" : "|f| ≤ value_tolerance"} なので lower を根とします。`, {root: S(r.root)}, [plot([[a, fa, "lower", "changed"]]), counters()]);
        return finish();
      }
      fb = evaluate(b);
      r.root = b; r.value = fb;
      if (rootValue(r, o)) {
        emit("f(upper) で停止", `f(upper) = ${S(fb)}：${r.criterion === "exact" ? "ちょうど 0" : "|f| ≤ value_tolerance"} なので upper を根とします。`, {root: S(r.root)}, [plot([[a, fa, "lower", ""], [b, fb, "upper", "changed"]]), counters()]);
        return finish();
      }
      if (!opposite(fa, fb)) {
        r.status = "invalid_bracket";
        emit("端点の符号が同じ", `f(lower) = ${S(fa)} と f(upper) = ${S(fb)} の符号が同じなので、間に根がある保証がありません。invalid_bracket で止めます（root は upper のまま）。`, {status: r.status},
          [plot([[a, fa, "lower", "now"], [b, fb, "upper", "now"]], [lower, upper]), counters()]);
        return finish();
      }
      r.bracketed = true;
      const swap = LD.lt(LD.abs(fa), LD.abs(fb));
      if (swap) { [a, b] = [b, a]; [fa, fb] = [fb, fa]; }
      c = a; fc = fa; d = c;
      emit("区間を確認", `符号が違うので根を挟んでいます（bracketed）。|f| の小さい方を b（いまの最良の点）、反対側を a とします${swap ? "（lower と upper を入れ替えました）" : ""}。c は前の b、d はその前の値で、最初は c = d = a です。`,
        {a: S(a), b: S(b)}, [plot([[a, fa, "a", ""], [b, fb, "b", "now"]], [LD.min(a, b), LD.max(a, b)]),
          pointTable([["a", S(a), S(fa), "反対側の端"], ["b", S(b), S(fb), "最良の端（|f| が小さい）"]]), counters()]);
      for (;;) {
        r.root = b; r.value = fb; r.lower = LD.min(a, b); r.upper = LD.max(a, b);
        if (rootValue(r, o)) break;
        const close = almostEqual(a, b, o.xt);
        if (close.ok) { r.status = "converged"; r.criterion = "interval"; break; }
        if (r.iterations === o.maxIt) break;
        if (r.iterations === ITERATION_CAP) fail(`図では反復 ${ITERATION_CAP} 回までです。max_iterations を ${ITERATION_CAP} 以下にしてください。`);
        let s = midpoint(a, b), useBisection = true, how = "二分（中点）", why = "";
        const extra = [];
        if (brent) {
          const scale = maxOf(LD.abs(fa), LD.abs(fb), LD.abs(fc));
          const x = LD.div(fa, scale), y = LD.div(fb, scale), z = LD.div(fc, scale);
          let candidate, kind;
          if (!LD.eq(x, z) && !LD.eq(y, z) && !LD.eq(x, y)) {
            kind = "逆二次補間";
            const t1 = LD.mul(LD.mul(a, LD.div(y, LD.sub(x, y))), LD.div(z, LD.sub(x, z)));
            const t2 = LD.mul(LD.mul(b, LD.div(x, LD.sub(y, x))), LD.div(z, LD.sub(y, z)));
            const t3 = LD.mul(LD.mul(c, LD.div(x, LD.sub(z, x))), LD.div(y, LD.sub(z, y)));
            candidate = LD.add(LD.add(t1, t2), t3);
          } else {
            kind = "割線";
            const t = LD.div(LD.neg(x), LD.sub(y, x));
            candidate = LD.add(LD.mul(LD.sub(LD.fromInt(1), t), a), LD.mul(t, b));
          }
          const guardPt = LD.add(LD.mul(a, LD.parse("0.75")), LD.mul(b, LD.parse("0.25")));
          const previous = bisected ? halfDistance(b, c) : halfDistance(c, d);
          const lo = LD.min(guardPt, b), hi = LD.max(guardPt, b);
          const conds = [[LD.isFinite(candidate), "候補が有限でない"], [LD.gt(candidate, lo) && LD.lt(candidate, hi), "候補が (3a + b)/4 と b の間にない"],
            [LD.lt(halfDistance(candidate, b), LD.div(previous, TWO)), `|候補 − b| / 2 が前の歩幅の半分（${S(LD.div(previous, TWO))}）以上`],
            [!almostEqual(bisected ? b : c, bisected ? c : d, o.xt).ok, "前の歩幅が x_tolerance 以下"]];
          const bad = conds.find(([ok]) => !ok);
          extra.push([`${kind}の候補`, S(candidate)], ["ガード (3a + b)/4", S(guardPt)], [bisected ? "前の歩幅 |b − c| / 2" : "前の前の歩幅 |c − d| / 2", S(previous)]);
          if (!bad) { s = candidate; useBisection = false; how = kind; }
          else why = `${kind}の候補 ${S(candidate)} は使えません（${bad[1]}）。`;
        }
        if (LD.eq(s, a) || LD.eq(s, b)) {
          r.status = "stagnation";
          emit(`反復 ${r.iterations + 1}：丸めで止まる`, `${why}候補 s = ${S(s)} が端点と同じ値になりました（a と b が隣り合う long double）。stagnation で止めます。`, {status: r.status},
            [plot([[a, fa, "a", ""], [b, fb, "b", "now"]], [r.lower, r.upper]), counters(extra)]);
          return finish();
        }
        const before = [["a", S(a), S(fa), "反対側の端"], ["b", S(b), S(fb), "最良の端"], brent ? ["c", S(c), S(fc), "前の b"] : null];
        const fs = evaluate(s);
        ++r.iterations;
        d = c; c = b; fc = fb; bisected = useBisection;
        const side = opposite(fa, fs);
        if (side) { b = s; fb = fs; } else { a = s; fa = fs; }
        const swapped = LD.lt(LD.abs(fa), LD.abs(fb));
        if (swapped) { [a, b] = [b, a]; [fa, fb] = [fb, fa]; }
        emit(`反復 ${r.iterations}：${how}`, `${why}s = ${S(s)}、f(s) = ${S(fs)}。f(a) と f(s) の符号が${side ? "違うので b を s に" : "同じなので a を s に"}置き換えます${swapped ? "。|f(a)| < |f(b)| になったので a と b を入れ替えます" : ""}。新しい区間の幅は ${G(LD.abs(LD.sub(b, a)), 6)}。`,
          {a: S(a), b: S(b), s: S(s)}, [plot([[a, fa, "a", ""], [b, fb, "b", "now"], brent ? [c, fc, "c", "muted"] : null, [s, fs, "s", "changed"]], [LD.min(a, b), LD.max(a, b)]),
            pointTable([...before, ["s", S(s), S(fs), `候補（${how}）`]]), counters(extra)]);
      }
    } catch (e) {
      if (e instanceof Stop) r.status = e.status;
      else throw e;
    }
    return finish();
    function finish() {
      const marks = [[r.root, r.value, "root", "changed"]];
      emit("結果", `status = ${statusText(r.status)}、criterion = ${CRIT[r.criterion]}。root = ${S(r.root)}、f(root) = ${S(r.value)}。${r.bracketed ? `根は [${S(r.lower)}, ${S(r.upper)}] にあります（符号が違う端点）。` : ""}`,
        {status: r.status, root: S(r.root)}, [plot(marks.filter(m => LD.isFinite(m[1])), r.bracketed ? [r.lower, r.upper] : null), counters()]);
      return {steps, result: rootResult(r), raw: rootRaw(r)};
    }
  }

  function newton(inp) {
    const fn = functionOf(inp);
    const start = num(inp.start, "start"), o = rootOptions(inp, false);
    input(start, "start");
    validateRoot(o);
    const r = {status: "max_iterations", criterion: "none", root: start, value: LD.NAN, lower: start, upper: start, iterations: 0, evaluations: 0, bracketed: false};
    const evaluate = (g, x) => { if (r.evaluations === o.maxEv) throw new Stop("max_evaluations"); ++r.evaluations; return checked(g(x)); };
    const events = []; // {x, fx, df, next}
    let ending = "";
    try {
      r.value = evaluate(fn.f, r.root);
      for (;;) {
        if (rootValue(r, o)) break;
        if (r.iterations === o.maxIt) break;
        if (r.iterations === ITERATION_CAP) fail(`図では反復 ${ITERATION_CAP} 回までです。max_iterations を ${ITERATION_CAP} 以下にしてください。`);
        const df = evaluate(fn.d, r.root);
        if (LD.isZero(df)) { r.status = "zero_derivative"; ending = `f′(${S(r.root)}) = 0 なので接線が x 軸と交わりません。`; events.push({x: r.root, fx: r.value, df}); break; }
        const next = checked(LD.sub(r.root, LD.div(r.value, df)));
        if (LD.eq(next, r.root)) { r.status = "stagnation"; ending = `次の点 x − f/f′ が丸めで今の点と同じ値になりました。`; events.push({x: r.root, fx: r.value, df, next}); break; }
        const value = evaluate(fn.f, next);
        events.push({x: r.root, fx: r.value, df, next, fnext: value});
        ++r.iterations;
        r.root = next; r.lower = r.upper = next; r.value = value;
      }
    } catch (e) {
      if (e instanceof Stop) { r.status = e.status; ending = e.status === "max_evaluations" ? "評価の回数が max_evaluations に達しました（f と f′ の呼び出しを合わせて数えます）。" : "f か f′ か次の点が有限でなくなりました。"; }
      else throw e;
    }
    // 図の範囲は通った点の全体
    const xs = [start, ...events.flatMap(e => [e.x, e.next].filter(Boolean)), r.root].map(N).filter(Number.isFinite);
    let lo = Math.min(...xs), hi = Math.max(...xs);
    const pad = Math.max((hi - lo) * 0.25, Math.abs(hi) * 0.05, 0.5);
    lo -= pad; hi += pad;
    const {steps, emit} = recorder();
    const plot = (marks, tangent) => graph(`y = ${fn.text}`, fn, lo, hi, {points: marks.filter(m => LD.isFinite(m[1])).map(([x, y, label, state]) => pt(x, y, label, state)),
      segments: tangent ? [seg(tangent[0], tangent[1], tangent[2], ZERO, "now", "")] : []});
    let evals = 1;
    emit("入力", `f(x) = ${fn.text}、f′(x) = ${fn.dtext} で、start = ${S(start)} から x ← x − f(x) / f′(x) を繰り返します。区間の保証はありません。止まる条件は |f| ≤ value_tolerance（${S(o.vt)}）、反復 ${o.maxIt} 回、評価 ${o.maxEv} 回（f と f′ を合わせて）です。`,
      {x: S(start)}, [plot([[start, events.length ? events[0].x === start ? events[0].fx : r.value : r.value, "x₀", "now"]]), vars("数え上げ", [["evaluations", 1]])]);
    events.forEach((e, k) => {
      evals += e.fnext ? 2 : 1;
      if (e.fnext) emit(`反復 ${k + 1}`, `x = ${S(e.x)} で f = ${S(e.fx)}、f′ = ${S(e.df)}。接線と x 軸の交点 x − f/f′ = ${S(e.next)} へ進み、f = ${S(e.fnext)}。`,
        {x: S(e.next), f: S(e.fnext)}, [plot([[e.x, e.fx, "x", ""], [e.next, e.fnext, "次", "changed"]], [e.x, e.fx, e.next]),
          table("点と値", ["点", "x", "f(x)", "f′(x)"], [["いま", S(e.x), S(e.fx), S(e.df)], ["次", S(e.next), S(e.fnext), ""]]), vars("数え上げ", [["iterations", k + 1], ["evaluations", evals]])]);
      else emit(`反復 ${k + 1}：止まる`, `x = ${S(e.x)} で f = ${S(e.fx)}、f′ = ${S(e.df)}。${ending}`, {x: S(e.x)},
        [plot([[e.x, e.fx, "x", "now"]], e.next ? [e.x, e.fx, e.next] : null), vars("数え上げ", [["iterations", k], ["evaluations", evals]])]);
    });
    emit("結果", `status = ${statusText(r.status)}、criterion = ${CRIT[r.criterion]}。${ending && !events.some(e => !e.fnext) ? ending : ""}root = ${S(r.root)}、f(root) = ${S(r.value)}。lower = upper = root（Newton 法は区間を持ちません）。`,
      {status: r.status, root: S(r.root)}, [plot([[r.root, r.value, "root", "changed"]]), vars("数え上げ", [["iterations", r.iterations], ["evaluations", r.evaluations]])]);
    return {steps, result: rootResult(r), raw: rootRaw(r)};
  }

  // ================================ 多項式の実根の分離 ================================
  // basic_utility/detail/rational_polynomial.hpp と同じ（係数は昇べき）
  const P = {
    trim: p => { while (p.length && R.isZero(p[p.length - 1])) p.pop(); return p; },
    derivative: p => P.trim(p.slice(1).map((x, i) => R.mul(x, R.of(i + 1)))),
    divide(a, b) {
      a = a.slice();
      const q = Array.from({length: a.length >= b.length ? a.length - b.length + 1 : 0}, () => R.of(0));
      while (a.length >= b.length) {
        const k = a.length - b.length, c = R.div(a[a.length - 1], b[b.length - 1]);
        q[k] = c;
        for (let j = 0; j < b.length; ++j) a[j + k] = R.sub(a[j + k], R.mul(c, b[j]));
        P.trim(a);
      }
      return [P.trim(q), a];
    },
    normalize: (p, positive = false) => { if (!p.length) return p; const lead = positive ? R.abs(p[p.length - 1]) : p[p.length - 1]; return p.map(x => R.div(x, lead)); },
    gcd(a, b) { while (b.length) { const r = P.divide(a, b)[1]; a = b; b = P.normalize(r); } return P.normalize(a); },
    evaluate: (p, x) => { let v = R.of(0); for (let i = p.length; i > 0; --i) v = R.add(R.mul(v, x), p[i - 1]); return v; },
  };
  function qText(p) { // 有理数係数の多項式を読める形に
    const terms = [];
    for (let k = p.length - 1; k >= 0; --k) {
      if (R.isZero(p[k])) continue;
      const negative = R.sign(p[k]) < 0, mag = R.str(R.abs(p[k])), pw = k === 0 ? "" : k === 1 ? "x" : "x" + String(k).split("").map(ch => "⁰¹²³⁴⁵⁶⁷⁸⁹"[ch]).join("");
      const body = k && mag === "1" ? pw : (mag.includes("/") && k ? `(${mag})` : mag) + pw;
      terms.push(terms.length ? `${negative ? " − " : " + "}${body}` : `${negative ? "−" : ""}${body}`);
    }
    return terms.length ? terms.join("") : "0";
  }
  const SUBDIVISION_CAP = 1000;
  function polynomialRoots(inp) {
    const coef = nums(inp.coefficients, "係数", {min: 0, max: 11});
    const t = tolerance(inp.absolute, inp.relative);
    const maxSub = count(inp.max_subdivisions, "max_subdivisions", 0, 1e9), maxDeg = count(inp.max_degree, "max_degree", 0, 1e9);
    coef.forEach((x, i) => { if (!LD.isFinite(x)) raise("invalid_argument", `${i} 次の係数 ${S(x)} が有限ではありません（finite binary value required）`); });
    const {steps, emit} = recorder();
    const out = {status: "converged", all_real: false, distinct: 0, subdivisions: 0, intervals: []};
    const exact = P.trim(coef.map(R.fromBinary));
    const orig = coef.map(N), fn = {plot: x => { let v = 0; for (let i = orig.length - 1; i >= 0; --i) v = v * x + orig[i]; return v; }};
    const finish = (title, text) => {
      emit(title, text, {status: out.status}, [graph(`y = ${qText(exact)}`, fn, -4, 4), table("根の区間", ["下端", "上端", "count", "value"], [])]);
      return result();
    };
    const result = () => ({steps, result: {status: out.status, all_real: yes(out.all_real), distinct_roots: out.distinct, subdivisions: out.subdivisions,
      intervals: out.intervals.length ? out.intervals.map(iv => iv.lower === iv.upper ? `{${R.str(iv.lower)}}` : `(${R.str(iv.lower)}, ${R.str(iv.upper)}]${iv.count > 1 ? `×${iv.count}` : ""}`).join(" ") : "（なし）",
      values: out.intervals.length ? out.intervals.map(iv => S(iv.value)).join(" ") : "（なし）"},
    raw: `${out.status} ${out.all_real ? 1 : 0} ${out.distinct} ${out.subdivisions} ${out.intervals.length}${out.intervals.map(iv => ` ${iv.lower.n}/${iv.lower.d} ${iv.upper.n}/${iv.upper.d} ${iv.count} ${K(iv.value)}`).join("")}`});
    emit("入力", `係数（昇べき）の long double の値を有理数に直し、${qText(exact)} の実根を Sturm 列で数えて分離します。区間の端は有理数で正確です。`,
      {degree: Math.max(exact.length - 1, 0)}, [graph(`y = ${qText(exact)}`, fn, -4, 4), table("係数（i 次）", ["i", "long double", "有理数"], coef.map((x, i) => [i, S(x), R.str(R.fromBinary(x))]))]);
    if (!exact.length) { out.all_real = true; return finish("零多項式", "係数がすべて 0 なので、すべての実数が根です（all_real = true、区間は空）。"); }
    if (exact.length === 1) return finish("定数", "0 でない定数なので根はありません。");
    if (exact.length - 1 > maxDeg) raise("length_error", `次数 ${exact.length - 1} が max_degree = ${maxDeg} を超えます（polynomial degree budget exceeded）`);
    const g = P.gcd(exact, P.derivative(exact)), p = P.normalize(P.divide(exact, g)[0]);
    const chain = [p, P.derivative(p)];
    while (chain[chain.length - 1].length) {
      const r = P.divide(chain[chain.length - 2], chain[chain.length - 1])[1].map(R.neg);
      chain.push(P.normalize(r, true));
    }
    chain.pop();
    const variations = x => { let previous = 0, changes = 0; for (const q of chain) { const s = R.sign(P.evaluate(q, x)); if (s) { changes += previous && previous !== s ? 1 : 0; previous = s; } } return changes; };
    let bound = R.of(1);
    for (let i = 0; i + 1 < p.length; ++i) { const v = R.add(R.of(1), R.abs(p[i])); if (R.cmp(bound, v) < 0) bound = v; }
    bound = R.add(bound, R.of(1));
    const lo = R.neg(bound), bn = R.toNumber(bound);
    const plotRange = [-bn, bn];
    const plot = (segs, pts) => graph(`y = ${qText(exact)}`, fn, plotRange[0], plotRange[1], {segments: segs, points: pts});
    const qa = x => LD.gq(x.n, x.d, 10);
    emit("平方因子を除く", `g = gcd(f, f′) = ${qText(g)} で割り、重根を 1 回ずつにした p = ${qText(p)}（最高次の係数 1）を使います。p の実根は f の相異なる実根と同じです。`,
      {p: qText(p)}, [plot([], []), vars("多項式", [["f", qText(exact)], ["gcd(f, f′)", qText(g)], ["p = f / gcd（最高次 1）", qText(p)]])]);
    const atol = R.fromBinary(t.absolute), rtol = R.fromBinary(t.relative);
    const stack = [{a: lo, b: bound, va: variations(lo), vb: variations(bound)}];
    out.distinct = stack[0].va - stack[0].vb;
    const chainRows = chain.map((q, i) => [`p${i}`, qText(q), R.sign(P.evaluate(q, lo)), R.sign(P.evaluate(q, bound))]);
    emit("Sturm 列と範囲", `Sturm 列 p0 = p、p1 = p′、p_{k+1} = −(p_{k−1} を p_k で割った余り)（最高次の係数を正に）を作ります。x での符号変化の数を V(x) とすると、(a, b] の相異なる実根の数は V(a) − V(b) です。すべての根は Cauchy の上界 ±${R.str(bound)} の内側にあり、V(−${R.str(bound)}) − V(${R.str(bound)}) = ${stack[0].va} − ${stack[0].vb} = ${out.distinct} 個です。`,
      {distinct_roots: out.distinct}, [plot([seg(LD.fromRational(lo.n, lo.d), ZERO, LD.fromRational(bound.n, bound.d), ZERO, "now", "範囲")], []),
        table("Sturm 列（−bound と bound での符号）", ["列", "多項式", `x = −${R.str(bound)}`, `x = ${R.str(bound)}`], chainRows.map(([n, text, s1, s2]) => [n, text, s1 > 0 ? "+" : s1 < 0 ? "−" : "0", s2 > 0 ? "+" : s2 < 0 ? "−" : "0"]))]);
    const toLD = x => LD.fromRational(x.n, x.d);
    const emitInterval = (a, b, cnt) => {
      if (!cnt) return;
      const mid = R.div(R.add(a, b), R.of(2));
      let value;
      try { value = R.toBinary(mid); } catch (e) {
        if (!(e && e.kind === "overflow_error")) throw e;
        value = LD.inf(R.sign(mid) < 0);
        out.status = "non_finite";
      }
      out.intervals.push({lower: a, upper: b, count: cnt, value});
    };
    const segsNow = cur => [...stack.map(w => seg(toLD(w.a), ZERO, toLD(w.b), ZERO, "", "")), ...(cur ? [seg(toLD(cur.a), ZERO, toLD(cur.b), ZERO, "now", "")] : []),
      ...out.intervals.filter(iv => iv.lower !== iv.upper).map(iv => seg(toLD(iv.lower), ZERO, toLD(iv.upper), ZERO, "changed", ""))];
    const ptsNow = () => out.intervals.map(iv => pt(iv.value, ZERO, iv.count > 1 ? `×${iv.count}` : "", "changed"));
    const stackTable = cur => table("調べる区間（スタック。上が次）", ["区間", "≈ 下端", "≈ 上端", "V(a) − V(b)"],
      [...(cur ? [[`いま (a, b]`, qa(cur.a), qa(cur.b), `${cur.va} − ${cur.vb} = ${cur.va - cur.vb}`]] : []), ...stack.slice().reverse().map((w, i) => [`待ち ${i + 1}`, qa(w.a), qa(w.b), `${w.va} − ${w.vb} = ${w.va - w.vb}`])],
      {hot: cur ? [0] : []});
    while (stack.length) {
      const w = stack.pop(), cnt = w.va - w.vb;
      if (!cnt) continue;
      if (cnt === 1 && R.isZero(P.evaluate(p, w.b))) {
        emitInterval(w.b, w.b, 1);
        emit("右端がちょうど根", `(a, b] = (${qa(w.a)}, ${qa(w.b)}] の根は 1 個で、p(b) = 0 です。根 b = ${R.str(w.b)} を幅 0 の区間 [b, b] として出します。`, {intervals: out.intervals.length},
          [plot(segsNow(null), ptsNow()), stackTable(null)]);
        continue;
      }
      const width = R.sub(w.b, w.a), allowed = R.add(atol, R.mul(rtol, R.cmp(R.abs(w.a), R.abs(w.b)) < 0 ? R.abs(w.b) : R.abs(w.a)));
      if (cnt === 1 && R.cmp(width, allowed) <= 0) {
        emitInterval(w.a, w.b, 1);
        emit("1 個に分離できた", `(a, b] の根は 1 個で、幅 ${LD.gq(width.n, width.d, 6)} が許容 absolute + relative·max(|a|, |b|) = ${LD.gq(allowed.n, allowed.d, 6)} 以下です。区間と中点の近似値 value = ${S(out.intervals[out.intervals.length - 1].value)} を出します。`,
          {intervals: out.intervals.length}, [plot(segsNow(null), ptsNow()), stackTable(null), vars("区間（正確な値）", [["a", R.str(w.a)], ["b", R.str(w.b)]])]);
        continue;
      }
      if (out.subdivisions === maxSub) {
        if (out.status === "converged") out.status = "max_iterations";
        emitInterval(w.a, w.b, cnt);
        for (const pending of stack) emitInterval(pending.a, pending.b, pending.va - pending.vb);
        stack.length = 0;
        emit("分割の上限", `分割が max_subdivisions = ${maxSub} 回に達したので、いまの区間と待っている区間をそのまま出します（count > 1 は分離が終わっていない塊）。status = max_iterations。`, {status: out.status},
          [plot(segsNow(null), ptsNow()), stackTable(null)]);
        break;
      }
      if (out.subdivisions === SUBDIVISION_CAP) fail(`図では分割 ${SUBDIVISION_CAP} 回までです。max_subdivisions を ${SUBDIVISION_CAP} 以下にするか、許容誤差を大きくしてください。`);
      const mid = R.div(R.add(w.a, w.b), R.of(2)), vm = variations(mid);
      ++out.subdivisions;
      if (vm > w.vb) stack.push({a: mid, b: w.b, va: vm, vb: w.vb});
      if (w.va > vm) stack.push({a: w.a, b: mid, va: w.va, vb: vm});
      emit(`分割 ${out.subdivisions}`, `(a, b] = (${qa(w.a)}, ${qa(w.b)}] には根が ${cnt} 個。中点 m = ${qa(mid)} で V(m) = ${vm} なので、(a, m] に ${w.va - vm} 個、(m, b] に ${vm - w.vb} 個。根のある側だけスタックに積みます（左を上に）。`,
        {subdivisions: out.subdivisions}, [plot(segsNow(w), [...ptsNow(), {x: LD.toNumber(toLD(mid)), y: 0, label: "m", state: "now"}]), stackTable(w)]);
    }
    out.intervals.sort((x, y) => R.cmp(x.lower, y.lower) || R.cmp(x.upper, y.upper));
    emit("結果", `status = ${statusText(out.status)}。相異なる実根は ${out.distinct} 個、分割 ${out.subdivisions} 回。区間 (lower, upper]（幅 0 なら根そのもの）を下端の順に並べます。value は区間の中点の近似で、根の保証は区間の方です。`,
      {status: out.status, intervals: out.intervals.length}, [plot(segsNow(null), ptsNow()),
        table("根の区間", ["lower", "upper", "count", "value"], out.intervals.map(iv => [R.str(iv.lower), R.str(iv.upper), iv.count, S(iv.value)]))]);
    return result();
  }

  const MODELS = {quadratic, bisection: i => bracket(i, false), brent: i => bracket(i, true), newton, polynomial_roots: polynomialRoots};
  const api = {MODES: Object.keys(MODELS), run(id, inp) {
    if (!MODELS[id]) fail("内部エラー：モードが分かりません。");
    return guard(MODELS[id])(inp);
  }};
  if (node) module.exports = api;
  else root.NARoots = api;
})(typeof window !== "undefined" ? window : globalThis);
