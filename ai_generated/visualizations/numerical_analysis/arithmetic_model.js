/* 数値解析：Kahan・Neumaier の補償和と log-sum-exp（stable_arithmetic.hpp）・許容誤差の比較 almost_equal（common.hpp）・
 * 三重対角の連立一次方程式（tridiagonal.hpp）の 4 件。C++ と同じ順に long double（LongDouble）で計算し、手順を記録する。
 *   NAArithmetic.run(id, input) → {steps, result, raw}
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const C = node ? require("./common_model.js") : root.NACommon;
  const {LD, H, S, Stop, raise, guard, input, checked, num, nums, tolerance, almostEqual, KahanSum, CompensatedSum, statusText} = C;
  const {fail, recorder, table, vars, strip, grid} = H;
  const K = LD.key, ZERO = LD.zero();

  // ================================ 補償和 ================================
  function summation(inp) {
    const values = nums(inp.values, "値", {min: 0, max: 40});
    const {steps, emit} = recorder();
    const kahan = new KahanSum(), comp = new CompensatedSum();
    let plain = ZERO, exactN = 0n, exactD = 1n, exactOk = true;
    const labels = values.map((_, i) => `x${i}`);
    const valueStrip = hot => strip("加える値", values.map(S), {labels, hot: hot === null ? [] : [hot]});
    const state = () => vars("和の状態", [["通常の和（そのまま足す）", S(plain)], ["Kahan の sum", S(kahan.sum)], ["Kahan の補正 c", S(kahan.correction)],
      ["Neumaier の sum", S(comp.sum)], ["Neumaier の補正", S(comp.correction)], ["Neumaier の value() = sum + 補正", S(comp.value())],
      ["正確な和（を long double に丸めた値）", exactOk ? S(LD.fromRational(exactN, exactD)) : "（有限でない値を含む）"]]);
    emit("入力", `${values.length} 個の long double を順に足します。Kahan は「前の足し算で失った分 c」を次の値から引いてから足し、Neumaier（CompensatedSum）は失った分を別の変数に貯めて最後に足します。大きさの違う値を足すと、通常の和では小さい方の桁が消えます。`,
      {}, [valueStrip(null), state()]);
    values.forEach((x, i) => {
      kahan.add(x);
      comp.add(x);
      plain = LD.add(plain, x);
      if (LD.isFinite(x)) { // 分母はどれも 2 の冪なので、大きい方にそろえる
        const [n, d] = LD.rational(x);
        if (d > exactD) { exactN = exactN * (d / exactD) + n; exactD = d; } else exactN += n * (exactD / d);
      } else exactOk = false;
      const k = kahan.last, c = comp.last;
      emit(`x${i} = ${S(x)} を足す`, `Kahan：y = x − c = ${S(k.y)}、next = sum + y = ${S(k.next)}、新しい c = (next − sum) − y = ${S(k.correction)}。Neumaier：next = ${S(c.next)}、|sum| ${c.bigger ? "≥" : "<"} |x| なので失った分は ${c.bigger ? "(sum − next) + x" : "(x − next) + sum"} = ${S(c.error)}、補正の合計 ${S(c.correction)}。`,
        {kahan: S(kahan.value()), compensated: S(comp.value()), plain: S(plain)}, [valueStrip(i), state()]);
    });
    emit("結果", `Kahan の value() = ${S(kahan.value())}、Neumaier の value() = ${S(comp.value())}、通常の和 = ${S(plain)}。Neumaier は新しい値が今の和より大きいときも失った分を正しく拾います。`,
      {}, [valueStrip(null), state()]);
    return {steps, result: {kahan: S(kahan.value()), compensated: S(comp.value()), plain: S(plain)}, raw: `${K(kahan.value())} ${K(comp.value())} ${K(plain)}`};
  }

  // ================================ log-sum-exp ================================
  function logSumExp(inp) {
    const values = nums(inp.values, "値", {min: 0, max: 40});
    const {steps, emit} = recorder();
    const labels = values.map((_, i) => `x${i}`);
    const valueStrip = (hot, title = "値 x_i（対数の重み）") => strip(title, values.map(S), {labels, hot: hot === null ? [] : [hot]});
    emit("入力", `log(Σ exp(x_i)) を、最大値 M を引いてから M + log1p(Σ_{i ≠ 最大} exp(x_i − M)) として計算します。exp が溢れず、最大の項（ちょうど 1）を除くので log1p で小さな和も精度よく扱えます。`,
      {}, [valueStrip(null)]);
    let largest = LD.inf(true);
    values.forEach((x, i) => {
      if (LD.isNaN(x)) raise("invalid_argument", `x${i} が nan（非数）です（NaN log weight）`);
      largest = LD.max(largest, x);
    });
    const naive = Math.log(values.reduce((s, x) => s + Math.exp(LD.toNumber(x)), 0));
    emit("最大値 M", `M = ${S(largest)}。${LD.isFinite(largest) ? "" : values.length ? "M が有限でないので、そのまま答えにします（+inf があれば +inf、すべて −inf なら −inf）。" : "値がないので M = −inf をそのまま答えにします。"}比較：double で素朴に log(Σ exp(x)) を計算すると ${Number.isNaN(naive) ? "nan" : naive === Infinity ? "inf（exp が溢れる）" : naive === -Infinity ? "−inf" : String(Number(naive.toPrecision(12)))}。`,
      {M: S(largest)}, [valueStrip(values.findIndex(x => LD.eq(x, largest)) >= 0 ? values.findIndex(x => LD.eq(x, largest)) : null)]);
    if (!LD.isFinite(largest)) {
      emit("結果", `log_sum_exp = ${S(largest)}。`, {}, [valueStrip(null)]);
      return {steps, result: {log_sum_exp: S(largest)}, raw: K(largest)};
    }
    const s = new CompensatedSum(), terms = values.map(() => "");
    let skipped = false;
    values.forEach((x, i) => {
      if (!skipped && LD.eq(x, largest)) { skipped = true; terms[i] = "（最大・飛ばす）"; return; }
      const t = LD.exp(LD.sub(x, largest));
      s.add(t);
      terms[i] = S(t);
      emit(`x${i} の項`, `exp(x${i} − M) = exp(${S(LD.sub(x, largest))}) = ${S(t)} を補償和に足します。いまの和 ${S(s.value())}。`, {sum: S(s.value())},
        [strip("項 exp(x_i − M)", terms.slice(), {labels, hot: [i]}), valueStrip(i)]);
    });
    const l = LD.log1p(s.value()), answer = LD.add(largest, l);
    if (!LD.isFinite(answer)) raise("overflow_error", `M + log1p(和) = ${S(answer)} が有限ではありません（log-sum-exp overflow）`);
    emit("結果", `和 ${S(s.value())} から log1p(和) = ${S(l)}、答えは M + log1p(和) = ${S(answer)}。exp と log1p は正しく丸めた値で計算しています（C++ の glibc とは最後の 1 ulp が違うことがあります）。`,
      {log_sum_exp: S(answer)}, [strip("項 exp(x_i − M)", terms, {labels}), vars("結果", [["M", S(largest)], ["Σ（最大を除く）", S(s.value())], ["log1p(Σ)", S(l)], ["log_sum_exp", S(answer)]])]);
    return {steps, result: {log_sum_exp: S(answer)}, raw: K(answer)};
  }

  // ================================ almost_equal ================================
  function tolerancePage(inp) {
    const a = num(inp.a, "a"), b = num(inp.b, "b"), t = tolerance(inp.absolute, inp.relative);
    const {steps, emit} = recorder();
    const values = strip("比べる 2 つの値", [S(a), S(b)], {labels: ["a", "b"]});
    emit("入力", `almost_equal(a, b, {absolute = ${S(t.absolute)}, relative = ${S(t.relative)}})：|a − b| ≤ absolute か、|a − b| / max(|a|, |b|) ≤ relative + absolute / max(|a|, |b|) なら等しいとみなします（|a − b| ≤ absolute + relative · max(|a|, |b|) を割り算で溢れないように書いた形）。`,
      {}, [values, vars("許容誤差", [["absolute", S(t.absolute)], ["relative", S(t.relative)]])]);
    const r = almostEqual(a, b, t), rows = [];
    let text;
    if (r.branch === "equal") text = "a == b なので true（同じ無限大も等しい。+0 と −0 も等しい）。";
    else if (r.branch === "nonfinite") text = "どちらかが無限大か nan（非数）で、a == b でもないので false（nan はどの値とも等しくない）。";
    else if (r.branch === "zero") text = "max(|a|, |b|) = 0 なので true。";
    else if (r.branch === "diff") {
      const rel = LD.div(r.diff, r.scale), allowed = LD.add(t.relative, LD.div(t.absolute, r.scale));
      rows.push(["scale = max(|a|, |b|)", S(r.scale)], ["|a − b|", S(r.diff)], ["|a − b| ≤ absolute ?", LD.le(r.diff, t.absolute) ? "はい" : "いいえ"],
        ["|a − b| / scale", S(rel)], ["relative + absolute / scale", S(allowed)]);
      text = `|a − b| = ${S(r.diff)} は有限。${LD.le(r.diff, t.absolute) ? "absolute 以下なので true。" : `${S(rel)} ${LD.le(rel, allowed) ? "≤" : ">"} ${S(allowed)} なので ${r.ok}。`}`;
    } else {
      const allowed = LD.add(t.relative, LD.div(t.absolute, r.scale));
      rows.push(["scale = max(|a|, |b|)", S(r.scale)], ["|a − b|", "inf（溢れる）"], ["|a / scale − b / scale|", S(r.scaled)], ["relative + absolute / scale", S(allowed)]);
      text = `a − b が溢れるので、先に scale で割った差 ${S(r.scaled)} を比べて ${r.ok}。`;
    }
    emit("比べる", text, {almost_equal: String(r.ok)}, [values, ...(rows.length ? [vars("計算", rows)] : [])]);
    emit("結果", `almost_equal = ${r.ok}。`, {almost_equal: String(r.ok)}, [values]);
    return {steps, result: {almost_equal: String(r.ok)}, raw: r.ok ? "1" : "0"};
  }

  // ================================ 三重対角 ================================
  function tridiagonal(inp) {
    const lower = nums(inp.lower, "下の対角 lower", {min: 0, max: 11}), diagonal = nums(inp.diagonal, "対角 diagonal", {min: 0, max: 12});
    const upper = nums(inp.upper, "上の対角 upper", {min: 0, max: 11}), rhs = nums(inp.rhs, "右辺 b", {min: 0, max: 12});
    const pivot = tolerance(inp.absolute, inp.relative, "pivot_tolerance");
    const n = diagonal.length, off = n ? n - 1 : 0;
    if (upper.length !== off || lower.length !== off)
      raise("invalid_argument", `対角が ${n} 個なら lower と upper は ${off} 個ずつです（lower ${lower.length} 個・upper ${upper.length} 個、tridiagonal dimensions differ）`);
    const d = diagonal.slice(), u = upper.slice(), m = lower.slice(), second = Array.from({length: n > 1 ? n - 2 : 0}, () => ZERO), swaps = Array(off).fill(false);
    let scale = ZERO;
    for (const [v, name] of [[d, "diagonal"], [u, "upper"], [m, "lower"]]) v.forEach((x, i) => { input(x, `${name}[${i}]`); scale = LD.max(scale, LD.abs(x)); });
    const {steps, emit} = recorder();
    let status = "converged", singular = n, done = 0;
    const small = x => LD.isZero(x) || (!LD.isZero(scale) && LD.le(LD.div(LD.abs(x), scale), LD.add(pivot.relative, LD.div(pivot.absolute, scale))));
    // 図：作業中の行列。処理済みの行 r < done は U（対角・上・2 つ上）と、左下に消去の係数 ℓ。
    const matrix = hot => grid("作業中の行列（左下の ℓ は消去に使った係数、2 つ右は行交換で生じた成分）",
      Array.from({length: n}, (_, r) => Array.from({length: n}, (_, c) => {
        if (c === r) return S(d[r]);
        if (c === r + 1) return S(u[r]);
        if (c === r + 2 && r < done && r < second.length && (swaps[r] || !LD.isZero(second[r]))) return S(second[r]);
        if (c === r - 1) return r - 1 < done ? `ℓ ${S(m[r - 1])}` : S(m[r - 1]);
        return "";
      })), {rowLabels: Array.from({length: n}, (_, r) => `行 ${r}`), colLabels: Array.from({length: n}, (_, c) => `列 ${c}`), hot: hot || []});
    emit("入力", `${n} × ${n} の三重対角行列（対角 diagonal、下 lower、上 upper）を、隣の行との部分ピボット選択つきで LU 分解し、右辺 b を解きます。行を入れ替えると 2 つ右に成分が 1 つ増えますが、帯の幅は 3 本に収まります。ピボットは |x| / scale ≤ relative + absolute / scale で小さいとみなします（scale = 成分の最大の絶対値 ${S(scale)}）。`,
      {n}, [matrix(), strip("右辺 b", rhs.map(S))]);
    try {
      for (let i = 0; i < off; ++i) {
        const sub = m[i];
        if (LD.ge(LD.abs(d[i]), LD.abs(sub))) {
          if (small(d[i])) { status = "singular"; singular = i; break; }
          const factor = LD.div(sub, d[i]);
          m[i] = factor;
          d[i + 1] = checked(LD.fma(LD.neg(factor), u[i], d[i + 1]));
          done = i + 1;
          emit(`列 ${i} を消去`, `|対角 ${S(d[i])}| ≥ |下 ${S(sub)}| なので交換しません。係数 ℓ = 下 / 対角 = ${S(factor)}、行 ${i + 1} の対角を fma(−ℓ, 上, 対角) = ${S(d[i + 1])} に更新します。`,
            {[`d${i + 1}`]: S(d[i + 1])}, [matrix([[i + 1, i], [i + 1, i + 1]]), strip("右辺 b", rhs.map(S))]);
        } else {
          if (small(sub)) { status = "singular"; singular = i; break; }
          const factor = LD.div(d[i], sub), oldNext = d[i + 1];
          m[i] = factor;
          d[i] = sub;
          d[i + 1] = checked(LD.fma(LD.neg(factor), oldNext, u[i]));
          u[i] = oldNext;
          swaps[i] = true;
          if (i + 1 < off) { second[i] = u[i + 1]; u[i + 1] = checked(LD.mul(LD.neg(factor), u[i + 1])); }
          done = i + 1;
          emit(`列 ${i} を消去（行 ${i} と行 ${i + 1} を交換）`, `|下 ${S(sub)}| の方が大きいので 2 行を入れ替えます。係数 ℓ = ${S(factor)}、行 ${i + 1} の対角 = fma(−ℓ, 旧の対角, 上) = ${S(d[i + 1])}${i + 1 < off ? `、行 ${i} の 2 つ右の成分 = ${S(second[i])}、行 ${i + 1} の上 = −ℓ · 上 = ${S(u[i + 1])}` : ""}。`,
            {[`d${i + 1}`]: S(d[i + 1]), swap: i}, [matrix([[i, i], [i, i + 1], ...(i + 2 < n ? [[i, i + 2]] : []), [i + 1, i], [i + 1, i + 1], ...(i + 2 < n ? [[i + 1, i + 2]] : [])]), strip("右辺 b", rhs.map(S))]);
        }
      }
      if (status === "converged" && n && small(d[n - 1])) { status = "singular"; singular = n - 1; }
    } catch (e) {
      if (e instanceof Stop) status = e.status;
      else throw e;
    }
    const swapCount = swaps.filter(Boolean).length;
    if (status !== "converged") emit("分解が止まる", status === "singular" ? `行 ${singular} のピボットが小さい（0 か許容以下）ので singular（singular_index = ${singular}）。` : "更新した成分が有限でなくなりました（non_finite）。",
      {status}, [matrix(status === "singular" && singular < n ? [[singular, singular]] : []), strip("右辺 b", rhs.map(S))]);
    // solve
    if (rhs.length !== n) raise("invalid_argument", `右辺の個数 ${rhs.length} が ${n} ではありません（tridiagonal RHS dimension differs）`);
    rhs.forEach((x, i) => input(x, `b[${i}]`));
    let solveStatus = status, solution = [];
    if (status === "converged") {
      const b = rhs.slice();
      const bStrip = hot => strip("作業中の右辺 b", b.map(S), {labels: b.map((_, i) => `b${i}`), hot});
      try {
        for (let i = 0; i + 1 < n; ++i) {
          if (swaps[i]) [b[i], b[i + 1]] = [b[i + 1], b[i]];
          b[i + 1] = checked(LD.fma(LD.neg(m[i]), b[i], b[i + 1]));
          emit(`前進代入 ${i + 1}`, `${swaps[i] ? `分解と同じく b${i} と b${i + 1} を入れ替え、` : ""}b${i + 1} ← fma(−ℓ${i}, b${i}, b${i + 1}) = ${S(b[i + 1])}。`, {[`b${i + 1}`]: S(b[i + 1])}, [bStrip([i + 1]), matrix([[i + 1, i]])]);
        }
        for (let i = n; i > 0;) {
          --i;
          if (i + 1 < n) b[i] = checked(LD.fma(LD.neg(u[i]), b[i + 1], b[i]));
          if (i + 2 < n) b[i] = checked(LD.fma(LD.neg(second[i]), b[i + 2], b[i]));
          b[i] = checked(LD.div(b[i], d[i]));
          emit(`後退代入：x${i}`, `x${i} = (b${i}${i + 1 < n ? ` − 上·x${i + 1}` : ""}${i + 2 < n ? ` − 2 つ右·x${i + 2}` : ""}) / 対角 = ${S(b[i])}（引き算は fma）。`, {[`x${i}`]: S(b[i])},
            [bStrip([i]), matrix([[i, i], ...(i + 1 < n ? [[i, i + 1]] : []), ...(i + 2 < n ? [[i, i + 2]] : [])])]);
        }
        solution = b;
      } catch (e) {
        if (e instanceof Stop) solveStatus = e.status;
        else throw e;
      }
    }
    emit("結果", `分解：${statusText(status)}、行交換 ${swapCount} 回。solve：${statusText(solveStatus)}${solution.length ? `、x = (${solution.map(S).join(", ")})` : ""}。`,
      {status: solveStatus}, [matrix(), strip("解 x", solution.map(S), {empty: "解はありません。"})]);
    return {steps, result: {status: solveStatus, solution: solution.length ? solution.map(S).join(" ") : "（なし）", row_swaps: swapCount, singular_index: status === "singular" ? singular : "（なし）"},
      raw: `${status} ${singular} ${swapCount} ${solveStatus} ${solution.length}${solution.map(x => " " + K(x)).join("")}`};
  }

  const MODELS = {summation, log_sum_exp: logSumExp, tolerance: tolerancePage, tridiagonal};
  const api = {MODES: Object.keys(MODELS), run(id, inp) {
    if (!MODELS[id]) fail("内部エラー：モードが分かりません。");
    return guard(MODELS[id])(inp);
  }};
  if (node) module.exports = api;
  else root.NAArithmetic = api;
})(typeof window !== "undefined" ? window : globalThis);
