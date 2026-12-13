/* 探索・ヒューリスティック：局所探索（local_search.hpp）・焼きなまし（simulated_annealing.hpp）・tabu search（tabu_search.hpp）・
 * 差分評価の焼きなまし（incremental_score.hpp）・表引きの採択判定（fast_annealing_acceptance.hpp）・多点スタート（multi_start_sa.hpp）・
 * 並列の多点スタート（parallel_search.hpp）・温度の調整（temperature_control.hpp）・近傍の重み付き選択（neighborhood_manager.hpp）・
 * 多腕バンディット（multi_armed_bandit.hpp）・パラメータ調整（parameter_tuning.hpp）の 11 件。C++ と同じ順に計算し、手順を記録する。
 *   HSAnnealing.run(id, input) → {steps, result, raw}
 * 図の問題は「1 次元の評価値の列」（位置が状態、近傍は ±1〜±reach）と「平面の巡回路」（2-opt）。C++ は任意の State と callback を受け取る。
 * C++ の long double の平均（バンディット・パラメータ調整）は、64 ビットの仮数で丸める有理数の計算で同じ値にする。
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const H = node ? require("../number_theory_basic/modular_model.js").helpers : root.NTModular.helpers;
  const B = node ? require("./basics_model.js").helpers : root.HSBasics.helpers;
  const {fail, thrown, recorder, table, vars, strip} = H;
  const {Random, words, small, u64, real, opsOf, argc, list, fnum, pointsOf, distanceOf, tourOf, tourCost, twoOptDelta, tourPanel, range} = B;

  // ---- 入力 ------------------------------------------------------------------------------------
  function scoresOf(input) {
    const ws = words(input.scores);
    if (!ws.length || ws.length > 24) fail("評価値は 1〜24 個にしてください。");
    return ws.map((s, i) => small(s, -1000000, 1000000, `位置 ${i} の評価値`));
  }
  const goalOf = input => {
    const g = String(input.goal || "minimize");
    if (g !== "minimize" && g !== "maximize") fail("目的は minimize か maximize にしてください。");
    return g;
  };
  const better = (a, b, goal) => (goal === "minimize" ? a < b : a > b);
  const neighborsOf = (n, reach) => pos => {
    const out = [];
    for (let d = 1; d <= reach; ++d) { if (pos - d >= 0) out.push(pos - d); if (pos + d < n) out.push(pos + d); }
    return out;
  };
  function annealingOf(input, maxIter) {
    const iterations = small(input.iterations, 0, maxIter, "反復回数");
    const t0 = real(input.start_temperature, "開始温度"), t1 = real(input.end_temperature, "終了温度");
    const cooling = String(input.cooling || "geometric");
    if (cooling !== "geometric" && cooling !== "linear") fail("冷却は geometric か linear にしてください。");
    return {iterations, t0, t1, cooling};
  }
  // annealing_temperature（progress ∈ [0, 1]）
  function temperature(o, progress) {
    if (!(o.t0 > 0) || !(o.t1 > 0)) thrown("invalid_argument", `温度 ${o.t0} → ${o.t1} は正の有限値にしてください（invalid annealing schedule）`);
    if (progress === 0) return o.t0;
    if (progress === 1) return o.t1;
    const v = o.cooling === "linear" ? (1 - progress) * o.t0 + progress * o.t1 : Math.exp((1 - progress) * Math.log(o.t0) + progress * Math.log(o.t1));
    return Math.min(Math.max(v, Math.min(o.t0, o.t1)), Math.max(o.t0, o.t1));
  }
  const progressAt = (o, step) => (o.iterations <= 1 ? 0 : step / (o.iterations - 1));
  const loss = (cur, cand, goal) => (goal === "minimize" ? cand - cur : cur - cand);
  const landscape = (scores, marks, title = "評価値（位置ごと）") => strip(title, scores.slice(), {hot: marks.hot || [],
    states: scores.map((_, i) => (marks.tabu && marks.tabu.includes(i) ? "outside" : marks.best === i ? "mark" : marks.candidates && marks.candidates.includes(i) ? "pending" : ""))});
  const TERM = {iteration_limit: "反復の上限", local_optimum: "局所最適", exhausted: "移れる近傍がない", depth_limit: "深さの上限", stopped: "停止"};
  const summary = r => `${r.best} ${r.bestScore} ${r.current} ${r.currentScore} ${r.iterations} ${r.evaluations} ${r.accepted} ${r.termination}`;
  const resultOf = r => ({best_state: r.best, best_score: r.bestScore, current_state: r.current, current_score: r.currentScore, iterations: r.iterations, evaluations: r.evaluations, accepted: r.accepted, termination: r.termination});

  // ---- long double（x87 の 80 ビット、仮数 64 ビット）の丸め ------------------------------------------
  // 値は m · 2^s（m は BigInt）。演算は正確な有理数で行い、最も近い仮数 64 ビットの値へ丸める（偶数への丸め）。
  const bitlen = x => x.toString(2).length;
  function ldRound(num, den) {
    if (num === 0n) return {m: 0n, s: 0};
    const neg = num < 0n;
    let a = neg ? -num : num, s = bitlen(a) - bitlen(den) - 64;
    const div = sh => (sh <= 0 ? [a << BigInt(-sh), den] : [a, den << BigInt(sh)]);
    let [p, q] = div(s), m = p / q;
    while (m >= (1n << 64n)) { s += 1; [p, q] = div(s); m = p / q; }
    while (m < (1n << 63n)) { s -= 1; [p, q] = div(s); m = p / q; }
    const r = p - m * q;
    if (2n * r > q || (2n * r === q && (m & 1n))) m += 1n;
    return {m: neg ? -m : m, s};
  }
  const ldRat = x => (x.s >= 0 ? [x.m << BigInt(x.s), 1n] : [x.m, 1n << BigInt(-x.s)]);
  const ldOf = v => { // double（または整数）をそのまま long double に
    if (typeof v === "bigint") return ldRound(v, 1n);
    if (v === 0) return {m: 0n, s: 0};
    let s = 0, x = v;
    while (!Number.isInteger(x)) { x *= 2; --s; }
    return ldRound(BigInt(x), 1n << BigInt(-s));
  };
  const ldAdd = (x, y, sign = 1) => { const [a, b] = ldRat(x), [c, d] = ldRat(y); return ldRound(a * d + BigInt(sign) * c * b, b * d); };
  const ldDiv = (x, n) => { const [a, b] = ldRat(x); return ldRound(a, b * BigInt(n)); };
  const ldCmp = (x, y) => { const [a, b] = ldRat(x), [c, d] = ldRat(y); const l = a * d, r = c * b; return l < r ? -1 : l > r ? 1 : 0; };
  const ldNum = x => Number(x.m) * 2 ** x.s;
  // mean += (value − mean) / k（k は 1 から）
  const ldMean = (mean, value, k) => ldAdd(mean, ldDiv(ldAdd(ldOf(value), mean, -1), k));
  const ldMul = (x, y) => { const [a, b] = ldRat(x), [c, d] = ldRat(y); return ldRound(a * c, b * d); };
  const ldDivL = (x, y) => { const [a, b] = ldRat(x), [c, d] = ldRat(y); return c < 0n ? ldRound(-a * d, -b * c) : ldRound(a * d, b * c); };
  function ldParse(s) { // 10 進の文字列 → long double（stold と同じ丸め）
    const m = /^([-+]?)(\d*)(?:\.(\d*))?(?:[eE]([-+]?\d+))?$/.exec(String(s).trim());
    const frac = m[3] || "", e = Number(m[4] || 0) - frac.length;
    let num = BigInt((m[2] || "") + frac || "0"), den = 1n;
    if (e >= 0) num *= 10n ** BigInt(e); else den = 10n ** BigInt(-e);
    return ldRound(m[1] === "-" ? -num : num, den);
  }
  function isqrt(n) {
    if (n < 2n) return n;
    let x = 1n << BigInt(Math.ceil(bitlen(n) / 2)), y;
    while ((y = (x + n / x) >> 1n) < x) x = y;
    return x;
  }
  function ldSqrt(x) { // 正しく丸めた平方根（x87 の fsqrt と同じ）
    if (x.m === 0n) return x;
    let k = 140;
    if ((((x.s - k) % 2) + 2) % 2) ++k;
    const N = x.m << BigInt(k), r = isqrt(N), e = (x.s - k) / 2;
    const v = r * r === N ? ldRound(r, 1n) : ldRound(2n * r + 1n, 2n); // r は 66 ビット以上あるので r + 1/2 と同じ丸め
    return {m: v.m, s: v.s + e};
  }
  const LP = 320n;
  function atanhFixed(p, q) { // atanh(p / q) · 2^LP（p / q ≤ 1/3）
    let sum = 0n, pow = (p << LP) / q, i = 1n;
    const p2 = p * p, q2 = q * q;
    while (pow) { sum += pow / i; pow = pow * p2 / q2; i += 2n; }
    return sum;
  }
  // x86-64 の glibc の logl（x87 の fyl2x）は、n ≤ 64 では次の n だけ正しく丸めた値より 1 ulp 大きい（ローカルで n ≤ 20000 を照合）。
  // 図の UCB1 は総回数 ≤ 39 なので、この表で C++ と同じ long double の値になる。
  const GLIBC_LOGL_UP = new Set([7, 41, 45, 47, 48, 49]);
  function ldLogInt(n) { // log(n)（n は 1〜64 の整数）
    n = BigInt(n);
    if (n === 1n) return {m: 0n, s: 0};
    const k = BigInt(bitlen(n) - 1), low = 1n << k;
    const v = ldRound(k * 2n * atanhFixed(1n, 3n) + 2n * atanhFixed(n - low, n + low), 1n << LP);
    return GLIBC_LOGL_UP.has(Number(n)) ? {m: v.m + 1n, s: v.s} : v;
  }

  // ================================ 局所探索 ================================
  function localSearch(input) {
    const scores = scoresOf(input), n = scores.length;
    const start = small(input.start, 0, n - 1, "開始位置"), reach = small(input.reach, 1, 3, "近傍の幅 reach");
    const mode = String(input.mode || "best");
    if (mode !== "first" && mode !== "best") fail("選び方は first か best にしてください。");
    const goal = goalOf(input), maxIter = small(input.iterations, 0, 50, "反復の上限");
    const nb = neighborsOf(n, reach);
    const {steps, emit} = recorder();
    const r = {best: start, bestScore: scores[start], current: start, currentScore: scores[start], iterations: 0, evaluations: 1, accepted: 0, termination: "iteration_limit"};
    const path = [];
    emit("初期解", `位置 ${start}（評価値 ${scores[start]}）から始めます。近傍は ±1〜±${reach} の位置で、列挙順は −1, +1, −2, +2, … です。厳密に${goal === "minimize" ? "小さい" : "大きい"}近傍にだけ移ります。`,
      {current: start, score: scores[start]}, [landscape(scores, {hot: [start], best: start})], -1);
    for (let step = 0; step < maxIter; ++step) {
      const cands = nb(r.current), rows = [];
      let chosen = null, chosenScore = r.currentScore;
      for (const c of cands) {
        ++r.evaluations;
        const s = scores[c], imp = better(s, chosenScore, goal);
        rows.push([c, s, imp ? "改善" : ""]);
        if (imp) { chosen = c; chosenScore = s; if (mode === "first") break; }
      }
      ++r.iterations;
      if (chosen === null) {
        r.termination = "local_optimum";
        emit(`反復 ${r.iterations}：改善する近傍がない`, "列挙した近傍に厳密な改善がないので、局所最適として止まります（同じ値への移動もしません）。", {current: r.current, score: r.currentScore},
          [landscape(scores, {hot: [r.current], best: r.best, candidates: cands}), table("調べた近傍", ["位置", "評価値", ""], rows)], step);
        break;
      }
      const from = r.current;
      r.current = r.best = chosen; r.currentScore = r.bestScore = chosenScore; ++r.accepted; path.push(chosen);
      emit(`反復 ${r.iterations}：位置 ${from} → ${chosen}（${chosenScore}）`, mode === "first" ? "列挙順で最初に見つけた改善へ移ります（残りの近傍は調べません）。" : "全部の近傍を調べ、いちばん良い近傍へ移ります（同じ値なら先に列挙した方）。",
        {current: r.current, score: r.currentScore}, [landscape(scores, {hot: [chosen], best: r.best, candidates: cands}), table("調べた近傍", ["位置", "評価値", ""], rows, {hot: rows.map((x, i) => (x[0] === chosen ? i : -1)).filter(i => i >= 0)})], step);
    }
    emit("結果", `${TERM[r.termination]}で終わりました。局所最適は、この近傍で改善がないというだけで、全体の最適とは限りません。評価 ${r.evaluations} 回（初期解を含む）。`,
      {current: r.current, score: r.currentScore}, [landscape(scores, {hot: [r.current], best: r.best})]);
    return {steps, result: resultOf(r), raw: `${summary(r)}|${path.join(" ")}`};
  }

  // ================================ 焼きなまし ================================
  function runSA(scores, start, reach, goal, o, rng, emit, opBase) {
    const n = scores.length, nb = neighborsOf(n, reach);
    temperature(o, 0);
    const r = {best: start, bestScore: scores[start], current: start, currentScore: scores[start], iterations: 0, evaluations: 1, accepted: 0, termination: "iteration_limit"};
    const path = [];
    for (let step = 0; step < o.iterations; ++step) {
      const cands = nb(r.current);
      const cand = cands.length ? cands[Number(rng.uniform(BigInt(cands.length)))] : r.current;
      ++r.evaluations;
      const s = scores[cand], t = temperature(o, progressAt(o, step)), worse = loss(r.currentScore, s, goal);
      let accept = !better(r.currentScore, s, goal), p = 1, u = null;
      if (!accept) { p = Math.exp(-worse / t); u = rng.real(); accept = u < p; }
      const from = r.current;
      if (accept) {
        r.current = cand; r.currentScore = s; ++r.accepted;
        if (better(s, r.bestScore, goal)) { r.best = cand; r.bestScore = s; }
      }
      ++r.iterations;
      path.push(r.current);
      if (emit) emit(`反復 ${r.iterations}：${from} → 候補 ${cand}（${s}）${accept ? "採用" : "棄却"}`,
        u === null ? `候補は現在の解より悪くないので必ず採用します（乱数を使いません）。温度 T = ${fnum(t)}。`
          : `悪化幅 ${worse}、T = ${fnum(t)}、確率 exp(−悪化幅 / T) = ${fnum(p)}。乱数 ${fnum(u)} ${accept ? "<" : "≥"} 確率なので${accept ? "採用" : "棄却"}します。`,
        {current: r.current, score: r.currentScore, best: r.best, temperature: fnum(t)},
        [landscape(scores, {hot: [r.current], best: r.best, candidates: [cand]}), vars("この反復", [["候補", `位置 ${cand}（${s}）`], ["温度 T", fnum(t)], ["採択確率", fnum(p)], ["乱数", u === null ? "使わない" : fnum(u)], ["採用", accept ? "する" : "しない"]])],
        opBase === undefined ? step : opBase);
    }
    return {r, path};
  }
  function simulatedAnnealing(input) {
    const scores = scoresOf(input), n = scores.length;
    const start = small(input.start, 0, n - 1, "開始位置"), reach = small(input.reach, 1, 3, "近傍の幅 reach");
    const goal = goalOf(input), seed = u64(input.seed, "seed"), o = annealingOf(input, 60);
    const {steps, emit} = recorder();
    temperature(o, 0);
    emit("初期解", `位置 ${start}（${scores[start]}）。毎回、近傍（±1〜±${reach}）から一様に 1 つ選びます。悪くない候補は必ず採用し、悪化する候補は確率 exp(−悪化幅 / T) で採用します。温度は ${o.cooling === "geometric" ? "等比" : "等差"}で ${o.t0} → ${o.t1}。`,
      {current: start, score: scores[start]}, [landscape(scores, {hot: [start], best: start})], -1);
    const {r, path} = runSA(scores, start, reach, goal, o, new Random(seed), emit);
    emit("結果", `採用 ${r.accepted} 回／${r.iterations} 回。現在の解が悪化しても、それまでの最良解（位置 ${r.best}、${r.bestScore}）を別に覚えています。`, {current: r.current, best: r.best},
      [landscape(scores, {hot: [r.current], best: r.best})]);
    return {steps, result: resultOf(r), raw: `${summary(r)}|${path.join(" ")}`};
  }

  // ================================ tabu search ================================
  function tabuSearch(input) {
    const scores = scoresOf(input), n = scores.length;
    const start = small(input.start, 0, n - 1, "開始位置"), reach = small(input.reach, 1, 3, "近傍の幅 reach");
    const tenure = small(input.tenure, 0, 10, "tenure"), maxIter = small(input.iterations, 0, 50, "反復の上限"), goal = goalOf(input);
    const nb = neighborsOf(n, reach);
    const {steps, emit} = recorder();
    const r = {best: start, bestScore: scores[start], current: start, currentScore: scores[start], iterations: 0, evaluations: 1, accepted: 0, termination: "iteration_limit"};
    const until = new Map(), expiry = [], path = [];
    const remember = (key, end) => { if (!tenure) return; until.set(key, end); expiry.push([key, end]); };
    remember(start, tenure);
    const tabuList = step => [...until.entries()].filter(([, e]) => e > step).map(([k]) => k);
    emit("初期解", `位置 ${start}（${scores[start]}）。訪れた状態を tenure = ${tenure} 回の走査の間 tabu（禁止）にします。tabu でも全体の最良を更新する候補は許します（aspiration）。悪化する手でも、許される中でいちばん良い近傍へ移ります。`,
      {current: start, score: scores[start]}, [landscape(scores, {hot: [start], best: start, tabu: tabuList(0)})], -1);
    for (let step = 0; step < maxIter; ++step) {
      while (expiry.length && expiry[0][1] <= step) { const [k, e] = expiry.shift(); if (until.get(k) === e) until.delete(k); }
      const tabuNow = tabuList(step), cands = nb(r.current), rows = [];
      let chosen = null, chosenScore = r.currentScore;
      for (const c of cands) {
        ++r.evaluations;
        const s = scores[c], e = until.get(c);
        if (e !== undefined && e > step && !better(s, r.bestScore, goal)) { rows.push([c, s, "tabu"]); continue; }
        rows.push([c, s, e !== undefined && e > step ? "tabu だが最良を更新（aspiration）" : ""]);
        if (chosen === null || better(s, chosenScore, goal)) { chosen = c; chosenScore = s; }
      }
      ++r.iterations;
      if (chosen === null) {
        r.termination = "exhausted";
        emit(`反復 ${r.iterations}：移れる近傍がない`, "近傍がすべて tabu で、最良も更新しないので止まります。", {current: r.current, score: r.currentScore},
          [landscape(scores, {hot: [r.current], best: r.best, tabu: tabuNow}), table("調べた近傍", ["位置", "評価値", ""], rows)], step);
        break;
      }
      const from = r.current;
      r.current = chosen; r.currentScore = chosenScore; ++r.accepted; path.push(chosen);
      if (better(chosenScore, r.bestScore, goal)) { r.best = chosen; r.bestScore = chosenScore; }
      remember(chosen, step + tenure + 1);
      emit(`反復 ${r.iterations}：${from} → ${chosen}（${chosenScore}）`, `許される近傍でいちばん良い候補へ移ります（悪化しても移ります）。位置 ${chosen} は反復 ${step + tenure + 1} 回目の走査まで tabu です。`,
        {current: r.current, score: r.currentScore, best: r.best}, [landscape(scores, {hot: [chosen], best: r.best, tabu: tabuList(step + 1)}),
          table("調べた近傍", ["位置", "評価値", ""], rows, {hot: rows.map((x, i) => (x[0] === chosen ? i : -1)).filter(i => i >= 0)})], step);
    }
    emit("結果", `${TERM[r.termination]}で終わりました。最良解は位置 ${r.best}（${r.bestScore}）です。tabu により、局所最適から悪化する方向へも抜け出せます。`, {current: r.current, best: r.best},
      [landscape(scores, {hot: [r.current], best: r.best})]);
    return {steps, result: resultOf(r), raw: `${summary(r)}|${path.join(" ")}`};
  }

  // ================================ 差分評価の焼きなまし（TSP の 2-opt）================================
  function deltaSA(input, fast) {
    let bits = 12, thresholds = null;
    if (fast) {
      bits = small(input.bits, 0, 30, "bits");
      if (bits < 1 || bits > 24) thrown("invalid_argument", `bits = ${bits} が 1〜24 の外です（acceptance table bits must be 1..24）`);
      if (bits > 12) fail("図では bits を 12 以下にしてください（表の大きさ 2^bits）。");
      thresholds = range(1 << bits).map(i => -Math.log((i + 0.5) / (1 << bits)));
    }
    const pts = pointsOf(input.points), n = pts.length;
    if (n < 1) fail("都市を 1 個以上書いてください。");
    const tour0 = tourOf(input.tour, n), seed = u64(input.seed, "seed"), o = annealingOf(input, 60);
    const d = distanceOf(pts), rng = new Random(seed);
    const {steps, emit} = recorder();
    temperature(o, 0);
    const tour = tour0.slice();
    const r = {bestScore: tourCost(tour, d), currentScore: 0, iterations: 0, evaluations: 1, accepted: 0, best: tour.slice()};
    r.currentScore = r.bestScore;
    const intro = fast ? `表引きの採択：閾値 t_i = −log((i + 0.5) / 2^${bits}) の表を作り、悪化幅 < T · t_index なら採用します（index は乱数の上位 ${bits} ビット）。確率の誤差は 1/2^${bits + 1} 以下です。`
      : "評価は最初の 1 回だけ全体を計算し、以降は 2-opt の差分（2 辺の付け替え）だけで更新します。採用しなければ元に戻します（undo）。";
    emit(`初期の巡回路（長さ ${r.currentScore}）`, intro, {score: r.currentScore}, [tourPanel("巡回路", pts, tour), fast ? strip(`閾値の表（先頭 ${Math.min(16, thresholds.length)} 個）`, thresholds.slice(0, 16).map(fnum)) : strip("巡回路（位置 → 都市）", tour.slice())], -1);
    for (let step = 0; step < o.iterations; ++step) {
      let a = Number(rng.uniform(BigInt(n))), b = Number(rng.uniform(BigInt(n)));
      if (a > b) [a, b] = [b, a];
      const l = a, rr = b + 1;
      ++r.evaluations;
      const delta = twoOptDelta(tour, l, rr, d), old = r.currentScore, cand = old + delta;
      const t = temperature(o, progressAt(o, step));
      let accept, detail, info = [["反転する区間", `[${l}, ${rr})`], ["差分", delta], ["温度 T", fnum(t)]];
      if (!(cand > old)) { accept = true; detail = "悪くならないので必ず採用します。"; }
      else if (fast) {
        const index = Number(rng.next() >> BigInt(64 - bits)), th = thresholds[index];
        accept = delta < t * th;
        info.push(["index（乱数の上位ビット）", index], ["閾値 t_index", fnum(th)], ["T · t_index", fnum(t * th)]);
        detail = `悪化幅 ${delta} ${accept ? "<" : "≥"} T · t_${index} = ${fnum(t * th)} なので${accept ? "採用" : "棄却"}（exp と乱数の比較の代わりに表を引くだけ）。`;
      } else {
        const p = Math.exp(-delta / t), u = rng.real();
        accept = u < p;
        info.push(["確率", fnum(p)], ["乱数", fnum(u)]);
        detail = `悪化幅 ${delta}、確率 exp(−${delta} / T) = ${fnum(p)}、乱数 ${fnum(u)} なので${accept ? "採用" : "棄却して元に戻します"}。`;
      }
      let hot = [];
      if (accept) {
        for (let i = l, j = rr - 1; i < j; ++i, --j) [tour[i], tour[j]] = [tour[j], tour[i]];
        r.currentScore = cand; ++r.accepted;
        if (cand < r.bestScore) { r.bestScore = cand; r.best = tour.slice(); }
        if (rr - l > 1 && rr - l < n) hot = [[tour[(l + n - 1) % n], tour[l]], [tour[rr - 1], tour[rr % n]]];
      }
      ++r.iterations;
      emit(`反復 ${r.iterations}：2-opt [${l}, ${rr})、差分 ${delta >= 0 ? "+" : ""}${delta}、${accept ? "採用" : "棄却"}`, detail, {score: r.currentScore, best: r.bestScore},
        [tourPanel(accept && hot.length ? "巡回路（付け替えた 2 辺を強調）" : "巡回路", pts, tour, hot), vars("この反復", info.concat([["採用", accept ? "する" : "しない"], ["長さ", r.currentScore], ["最良の長さ", r.bestScore]]))], step);
    }
    const result = {best_score: r.bestScore, current_score: r.currentScore, iterations: r.iterations, evaluations: r.evaluations, accepted: r.accepted, best_tour: r.best.join(" ")};
    emit("結果", `最良の長さ ${r.bestScore}（巡回路 ${r.best.join(" ")}）。評価は初期の全体計算 1 回と差分 ${r.iterations} 回です。最良を更新したときだけ状態をコピーします。`, {best: r.bestScore},
      [tourPanel("最良の巡回路", pts, r.best)]);
    let raw = `${r.bestScore} ${r.currentScore} ${r.iterations} ${r.evaluations} ${r.accepted}|${r.best.join(" ")}|${tour.join(" ")}`;
    if (fast) raw += `|${thresholds[0]} ${thresholds[thresholds.length - 1]} ${0.5 / thresholds.length}`;
    return {steps, result, raw};
  }

  // ================================ 多点スタート（逐次・並列）================================
  function multiStart(input, parallel) {
    const scores = scoresOf(input), n = scores.length;
    const reach = small(input.reach, 1, 3, "近傍の幅 reach"), starts = small(input.starts, 0, 6, "run の数");
    const seed = u64(input.seed, "seed"), goal = goalOf(input), o = annealingOf(input, 30);
    const workers = parallel ? small(input.workers, 0, 8, "workers") : 1;
    const {steps, emit} = recorder();
    if (!starts || !workers) thrown("invalid_argument", parallel ? "run の数と workers は 1 以上にしてください（parallel search needs runs and workers）" : "run の数が 0 です（multi-start needs at least one run）");
    temperature(o, 0);
    const gen = new Random(seed), seeds = range(starts).map(() => gen.next());
    emit(parallel ? "run ごとの seed を先に決める" : "run ごとに seed を割り当てる", `Random(${seed}) から run ごとの seed を順に作ります。どの run も自分の seed の Random だけを使うので、${parallel ? `${workers} 個の worker のどれがどの順に実行しても結果は同じです。` : "run どうしは独立です。"}`,
      {starts}, [landscape(scores, {}), table("run", ["run", "seed"], seeds.map((s, i) => [i, String(s)]))], -1);
    const runs = [];
    let bestIndex = 0;
    for (let i = 0; i < starts; ++i) {
      const rng = new Random(seeds[i]);
      const start = Number(rng.uniform(BigInt(n)));
      const {r, path} = runSA(scores, start, reach, goal, o, rng, null);
      runs.push({start, r, path});
      if (parallel ? (i === 0 || better(r.bestScore, runs[bestIndex].r.bestScore, goal)) : better(r.bestScore, runs[bestIndex].r.bestScore, goal)) bestIndex = i;
      emit(`run ${i}：開始 ${start} → 最良 ${r.best}（${r.bestScore}）`, `factory(run, rng) が初期位置を rng.uniform(${n}) = ${start} で選び、同じ rng で焼きなましを ${o.iterations} 回します。${i === bestIndex ? "今までで最良の run です。" : ""}`,
        {run: i, best: r.bestScore}, [landscape(scores, {hot: [r.current], best: r.best, candidates: [start]}), strip(`run ${i} の現在の解の推移`, path.slice()),
          table("run", ["run", "seed", "開始", "最良の位置", "最良の値", "採用"], runs.map((x, k) => [k, String(seeds[k]), x.start, x.r.best, x.r.bestScore, x.r.accepted]), {hot: [i]})], i);
    }
    const best = runs[bestIndex];
    const result = {best_run_index: bestIndex, best_state: best.r.best, best_score: best.r.bestScore};
    if (parallel) result.completed = starts;
    emit("結果", `最良の run は ${bestIndex}（位置 ${best.r.best}、${best.r.bestScore}）。同じ値なら番号の小さい run です。${parallel ? `完了した run は ${starts} 個。stop が要求されると、まだ始めていない run は実行しません。` : ""}`,
      {best: bestIndex}, [landscape(scores, {hot: [best.r.best], best: best.r.best}), table("run", ["run", "seed", "開始", "最良の位置", "最良の値", "採用"], runs.map((x, k) => [k, String(seeds[k]), x.start, x.r.best, x.r.bestScore, x.r.accepted]), {hot: [bestIndex]})]);
    const raw = runs.map(x => `${x.r.best} ${x.r.bestScore} ${x.r.current} ${x.r.accepted}`).join(";") + `|${bestIndex}` + (parallel ? ` ${starts}` : "");
    return {steps, result, raw};
  }

  // ================================ 温度の調整 ================================
  const LOG_LDBL_MIN = -16382 * Math.LN2, LOG_LDBL_MAX = 16384 * Math.LN2;
  function temperatureControl(input) {
    const method = String(input.method || "calibrate");
    const {steps, emit} = recorder();
    if (method === "calibrate") {
      const ws = words(input.losses);
      if (ws.length > 12) fail("悪化幅は 12 個までにしてください。");
      const losses = ws.map((s, i) => real(s, `悪化幅 ${i + 1}`));
      const target = real(input.target, "目標の採択率");
      if (!losses.length || !(target > 0) || !(target < 1)) thrown("invalid_argument", "悪化幅が空か、目標が (0, 1) の外です（temperature calibration needs losses and target in (0,1)）");
      losses.forEach((x, i) => { if (!(x > 0)) thrown("invalid_argument", `悪化幅 ${i + 1} = ${x} が正ではありません（calibration losses must be positive and finite）`); });
      losses.forEach((x, i) => { if (x < 1e-6) fail(`図では悪化幅 ${i + 1} を 10^-6 以上にしてください。`); });
      const rate = lg => { const t = Math.exp(lg); let mean = 0; losses.forEach((x, i) => { mean += (Math.exp(-x / t) - mean) / (i + 1); }); return mean; };
      let low = LOG_LDBL_MIN, high = LOG_LDBL_MAX - 1;
      emit("平均の採択率を目標に合わせる", `温度 T での平均採択率 = 平均 exp(−悪化幅 / T) は T について単調に増えます。log T の上で二分探索し、目標 ${target} になる T を探します（long double の範囲全体から 160 回）。`,
        {target}, [strip("悪化幅", losses.map(fnum)), table("悪化幅", ["#", "悪化幅"], losses.map((x, i) => [i + 1, fnum(x)]))], -1);
      if (rate(high) < target || rate(low) > target) thrown("overflow_error", "目標の採択率になる温度が範囲の外です（calibrated temperature is outside the supported positive range）");
      const rows = [];
      for (let i = 0; i < 160; ++i) {
        const mid = (low + high) / 2, rt = rate(mid);
        if (rt < target) low = mid; else high = mid;
        if (i < 12 || i === 159) rows.push([i + 1, fnum(Math.exp(mid)), fnum(rt), rt < target ? "低すぎる → 上げる" : "高い → 下げる"]);
        if (i < 12) emit(`二分探索 ${i + 1} 回目：T = ${fnum(Math.exp(mid))}`, `平均採択率 ${fnum(rt)} は目標 ${target} より${rt < target ? "小さいので温度を上げます" : "大きい（か等しい）ので温度を下げます"}。`,
          {temperature: fnum(Math.exp(mid)), rate: fnum(rt)}, [strip(`各悪化幅の採択確率 exp(−悪化幅 / T)（T = ${fnum(Math.exp(mid))}）`, losses.map(x => fnum(Math.exp(-x / Math.exp(mid))))),
            table("二分探索", ["回", "T", "平均採択率", ""], rows.slice(), {hot: [rows.length - 1]})], 0);
      }
      const T = Math.exp((low + high) / 2);
      emit(`結果：T = ${fnum(T)}`, `この温度で悪化幅 ${list(losses.map(fnum))} の平均採択率は ${fnum(rate(Math.log(T)))} です。焼きなましの開始温度の目安に使えます。`, {temperature: fnum(T)},
        [strip(`各悪化幅の採択確率 exp(−悪化幅 / T)（T = ${fnum(T)}）`, losses.map(x => fnum(Math.exp(-x / T)))),
          table("各悪化幅の採択確率", ["悪化幅", "exp(−悪化幅 / T)"], losses.map(x => [fnum(x), fnum(Math.exp(-x / T))])), table("二分探索", ["回", "T", "平均採択率", ""], rows)]);
      return {steps, result: {temperature: fnum(T)}, raw: String(T)};
    }
    const ps = ["temperature", "target", "gain", "minimum", "maximum"].map(k => real(input[k], k));
    let [T, target, gain, minimum, maximum] = ps;
    if (!(T > 0) || !(target > 0) || !(target < 1) || gain < 0 || !(minimum > 0) || maximum < minimum || T < minimum || T > maximum)
      thrown("invalid_argument", "温度・目標・gain・下限・上限が条件を満たしません（invalid acceptance-temperature controller）");
    const ops = opsOf(input.ops, 16, "操作");
    let attempts = 0, accepted = 0;
    const out = [], hist = [], temps = [T];
    const panel = () => [strip("温度の推移（初め・update ごと）", temps.map(fnum), {hot: [temps.length - 1]}), vars("コントローラ", [["温度", fnum(T)], ["悪化の試行", attempts], ["そのうち採用", accepted], ["目標の採択率", target], ["gain", gain], ["範囲", `[${minimum}, ${maximum}]`]]),
      table("update の履歴", ["回", "採択率", "誤差", "新しい温度"], hist.slice(), {hot: hist.length ? [hist.length - 1] : []})];
    emit("AcceptanceTemperatureController を作る", "悪化する候補の採択率を数え、update のたびに log 温度を gain × (目標 − 実際の採択率) だけ動かします（採択が少なすぎれば温度を上げる）。", {temperature: fnum(T)}, panel(), -1);
    const USAGE = "observe 悪化(0/1) 採用(0/1)・update";
    ops.forEach((row, k) => {
      let detail;
      if (row[0] === "observe") {
        argc(row, k, 2, USAGE);
        const w = small(row[1], 0, 1, `${k + 1} 行目の悪化`), a = small(row[2], 0, 1, `${k + 1} 行目の採用`);
        if (w) { ++attempts; if (a) ++accepted; detail = `悪化する候補を${a ? "採用" : "棄却"}しました（試行 ${attempts}、採用 ${accepted}）。`; }
        else detail = "悪化しない候補は数えません。";
        out.push(String(attempts));
      } else if (row[0] === "update") {
        argc(row, k, 0, USAGE);
        if (!attempts) { detail = "まだ悪化の試行がないので温度を変えません。"; out.push(String(T)); hist.push([hist.length + 1, "−", "−", fnum(T)]); temps.push(T); }
        else {
          const rate = accepted / attempts, error = target - rate;
          const lt = Math.min(Math.max(Math.log(T) + gain * error, Math.log(minimum)), Math.log(maximum));
          T = Math.min(Math.max(Math.exp(lt), minimum), maximum);
          hist.push([hist.length + 1, fnum(rate), fnum(error), fnum(T)]); temps.push(T);
          detail = `採択率 ${fnum(rate)}、誤差 = 目標 − 採択率 = ${fnum(error)}。log T に gain × 誤差 = ${fnum(gain * error)} を足して T = ${fnum(T)}（範囲に収める）。数え直します。`;
          attempts = accepted = 0;
          out.push(String(T));
        }
      } else fail(`${k + 1} 行目「${row.join(" ")}」の操作が分かりません（${USAGE}）。`);
      emit(`${k + 1} 行目：${row.join(" ")}`, detail, {temperature: fnum(T), attempts}, panel(), k);
    });
    emit("結果", `温度 ${fnum(T)}。焼きなましの途中で採択率を見ながら温度を合わせるときに使います。`, {temperature: fnum(T)}, panel());
    return {steps, result: {temperature: fnum(T)}, raw: out.join(";")};
  }

  // ================================ 近傍の重み付き選択 ================================
  function nextDown(x) { // nextafter(x, 0)（x > 0）
    if (x <= 0) return x;
    const b = new DataView(new ArrayBuffer(8));
    b.setFloat64(0, x);
    b.setBigUint64(0, b.getBigUint64(0) - 1n);
    return b.getFloat64(0);
  }
  class Manager {
    constructor(weights) {
      if (!weights.length) thrown("invalid_argument", "近傍が空です（neighborhood manager needs at least one entry）");
      this.n = weights.length; this.base = 1;
      while (this.base < this.n) this.base *= 2;
      this.sums = Array(2 * this.base).fill(0); this.weights = Array(this.n).fill(0);
      this.stats = range(this.n).map(() => ({attempts: 0, accepted: 0, improved: 0}));
      weights.forEach((w, i) => this.set(i, w));
    }
    check(i) { if (i < 0 || i >= this.n) thrown("out_of_range", `近傍の番号 ${i} が範囲外です（neighborhood ID）`); }
    total() { return this.sums[1]; }
    set(id, w) {
      this.check(id);
      if (!(w >= 0) || !Number.isFinite(w)) thrown("invalid_argument", `重み ${w} は有限の非負の数にしてください（neighborhood weight must be finite and nonnegative）`);
      let nd = this.base + id, v = w;
      const ups = [[nd, v]];
      while (nd > 1) { v += this.sums[nd ^ 1]; nd = Math.floor(nd / 2); ups.push([nd, v]); }
      for (const [i, s] of ups) this.sums[i] = s;
      this.weights[id] = w;
    }
    select(rng, trace) {
      const total = this.total();
      if (!(total > 0)) thrown("domain_error", "重みがすべて 0 です（all neighborhoods are disabled）");
      const u = rng.real();
      let target = Math.min(u * total, nextDown(total)), nd = 1;
      if (trace) trace.push(["根", fnum(total), fnum(target)]);
      while (nd < this.base) {
        nd *= 2;
        if (target >= this.sums[nd]) { target -= this.sums[nd]; ++nd; }
        target = Math.min(target, nextDown(this.sums[nd]));
        if (trace) trace.push([`ノード ${nd}`, fnum(this.sums[nd]), fnum(target)]);
      }
      return {id: nd - this.base, u};
    }
    observe(id, a, imp) {
      this.check(id);
      if (imp && !a) thrown("invalid_argument", "改善した手は採用されているはずです（an improving move must be accepted）");
      const s = this.stats[id]; ++s.attempts; if (a) ++s.accepted; if (imp) ++s.improved;
    }
    adapt(prior, floor) {
      if (!(prior > 0) || !(floor >= 0) || floor > 1) thrown("invalid_argument", "prior は正、floor は [0, 1] にしてください（invalid neighborhood adaptation）");
      for (let i = 0; i < this.n; ++i) if (this.weights[i] > 0) {
        const s = this.stats[i], score = (s.improved / 2 + prior / 2) / (s.attempts / 2 + prior);
        this.set(i, Math.max(floor, score));
      }
    }
  }
  const statsText = m => m.stats.map(s => `${s.attempts},${s.accepted},${s.improved}`).join(" ");
  const managerPanels = (m, hot = []) => [table("近傍", ["番号", "重み", "試行", "採用", "改善"], range(m.n).map(i => [i, fnum(m.weights[i]), m.stats[i].attempts, m.stats[i].accepted, m.stats[i].improved]), {hot}),
    strip("重みの和の木（1 番が根。葉が各近傍）", m.sums.slice(1).map(fnum), {labels: range(2 * m.base - 1).map(i => i + 1)})];
  function neighborhoodManager(input) {
    const method = String(input.method || "manager");
    const ws = words(input.weights);
    if (ws.length > 8) fail("近傍は 8 個までにしてください。");
    const weights = ws.map((s, i) => real(s, `重み ${i}`));
    const seed = u64(input.seed, "seed"), rng = new Random(seed);
    const {steps, emit} = recorder();
    const m = new Manager(weights);
    if (method === "manager") {
      const ops = opsOf(input.ops, 16, "操作");
      emit("NeighborhoodManager を作る", `重み ${list(weights.map(fnum))} を完全二分木（葉 ${m.base} 個）の和に持ちます。select は重みに比例した確率で近傍を選び（O(log k)）、observe で採用・改善を数え、adapt_weights で重みを更新します。`,
        {total: fnum(m.total())}, managerPanels(m), -1);
      const out = [], USAGE = "select・observe id 採用 改善・adapt prior floor・set id w";
      ops.forEach((row, k) => {
        let detail, hot = [], extra = [];
        if (row[0] === "select") {
          argc(row, k, 0, USAGE);
          const trace = [], {id, u} = m.select(rng, trace);
          out.push(String(id)); hot = [id];
          detail = `乱数 ${fnum(u)} × 合計 ${fnum(m.total())} = ${fnum(u * m.total())} を、木を根から下りながら左の子の和と比べて、近傍 ${id} を選びます。`;
          extra = [table("木を下りる", ["ノード", "和", "残りの目標"], trace)];
        } else if (row[0] === "observe") {
          argc(row, k, 3, USAGE);
          const id = small(row[1], -1, 100, `${k + 1} 行目の id`), a = small(row[2], 0, 1, `${k + 1} 行目の採用`), imp = small(row[3], 0, 1, `${k + 1} 行目の改善`);
          m.observe(id, a, imp); out.push("-"); hot = [id];
          detail = `近傍 ${id} の試行を数えます（採用 ${a ? "した" : "しない"}、改善 ${imp ? "した" : "しない"}）。`;
        } else if (row[0] === "adapt") {
          argc(row, k, 2, USAGE);
          const prior = real(row[1], `${k + 1} 行目の prior`), floor = real(row[2], `${k + 1} 行目の floor`);
          m.adapt(prior, floor); out.push(m.weights.map(String).join(","));
          detail = `重みが正の近傍の重みを (改善/2 + prior/2) / (試行/2 + prior)（改善率を prior で均したもの、下限 floor = ${floor}）にします。重み 0 の近傍は 0 のままです。`;
        } else if (row[0] === "set") {
          argc(row, k, 2, USAGE);
          const id = small(row[1], -1, 100, `${k + 1} 行目の id`), w = real(row[2], `${k + 1} 行目の重み`);
          m.set(id, w); out.push(String(m.total())); hot = [id];
          detail = `近傍 ${id} の重みを ${fnum(w)} にし、葉から根までの和を直します（O(log k)）。重み 0 の近傍は選ばれません。`;
        } else fail(`${k + 1} 行目「${row.join(" ")}」の操作が分かりません（${USAGE}）。`);
        emit(`${k + 1} 行目：${row.join(" ")}${row[0] === "select" ? ` → ${out[out.length - 1]}` : ""}`, detail, {total: fnum(m.total())}, managerPanels(m, hot).concat(extra), k);
      });
      emit("結果", "焼きなましで近傍を選ぶときに使い、うまくいく近傍の重みを上げていきます。", {total: fnum(m.total())}, managerPanels(m));
      return {steps, result: {results: list(out), statistics: statsText(m)}, raw: `${out.join(";")}|${statsText(m)}`};
    }
    // managed_simulated_annealing：近傍 i は「±step_i へ動く」
    const scores = scoresOf(input), n = scores.length;
    const start = small(input.start, 0, n - 1, "開始位置");
    const stepsOf = words(input.moves).map((s, i) => small(s, 1, 24, `近傍 ${i} の移動幅`));
    if (stepsOf.length !== weights.length) fail(`移動幅の個数 ${stepsOf.length} を重みの個数 ${weights.length} と同じにしてください。`);
    const goal = goalOf(input), o = annealingOf(input, 60);
    temperature(o, 0);
    const r = {best: start, bestScore: scores[start], current: start, currentScore: scores[start], iterations: 0, evaluations: 1, accepted: 0, termination: "iteration_limit"};
    const path = [];
    emit("初期解", `位置 ${start}（${scores[start]}）。毎回、重みに比例して近傍を選び（近傍 i は ±${list(stepsOf)} の i 番目の幅で動く）、焼きなましと同じ規則で採否を決め、近傍ごとに採用・改善を数えます。`,
      {current: start}, [landscape(scores, {hot: [start], best: start})].concat(managerPanels(m)), -1);
    for (let step = 0; step < o.iterations; ++step) {
      if (!(m.total() > 0)) { r.termination = "exhausted"; break; }
      const {id} = m.select(rng);
      const c = [r.current - stepsOf[id], r.current + stepsOf[id]].filter(x => x >= 0 && x < n);
      const cand = c.length ? c[Number(rng.uniform(BigInt(c.length)))] : r.current;
      ++r.evaluations;
      const s = scores[cand], t = temperature(o, progressAt(o, step));
      let accept = !better(r.currentScore, s, goal), p = 1, u = null;
      if (!accept) { p = Math.exp(-loss(r.currentScore, s, goal) / t); u = rng.real(); accept = u < p; }
      const improved = accept && better(s, r.bestScore, goal);
      m.observe(id, accept, improved);
      const from = r.current;
      if (accept) { r.current = cand; r.currentScore = s; ++r.accepted; if (improved) { r.best = cand; r.bestScore = s; } }
      ++r.iterations;
      path.push(r.current);
      emit(`反復 ${r.iterations}：近傍 ${id}（±${stepsOf[id]}）、${from} → 候補 ${cand}、${accept ? "採用" : "棄却"}${improved ? "（最良を更新）" : ""}`,
        u === null ? `候補は悪くないので採用します。T = ${fnum(t)}。` : `確率 ${fnum(p)}、乱数 ${fnum(u)}。`, {current: r.current, best: r.best},
        [landscape(scores, {hot: [r.current], best: r.best, candidates: [cand]})].concat(managerPanels(m, [id])), step);
    }
    emit("結果", `${TERM[r.termination]}で終わりました。近傍ごとの試行・採用・改善の数は adapt_weights で重みに反映できます（この関数自体は重みを変えません）。`, {best: r.best},
      [landscape(scores, {hot: [r.current], best: r.best})].concat(managerPanels(m)));
    return {steps, result: Object.assign(resultOf(r), {statistics: statsText(m)}), raw: `${summary(r)}|${path.join(" ")}|${statsText(m)}`};
  }

  // ================================ 多腕バンディット ================================
  function bandit(input) {
    const ws = words(input.probabilities);
    if (ws.length > 6) fail("腕は 6 本までにしてください。");
    const probs = ws.map((s, i) => { const p = real(s, `腕 ${i} の確率`); if (p < 0 || p > 1) fail(`腕 ${i} の確率は 0〜1 にしてください。`); return p; });
    const policy = String(input.policy || "ucb1");
    if (policy !== "ucb1" && policy !== "epsilon") fail("方策は ucb1 か epsilon にしてください。");
    const c = real(input.exploration, "探索係数"), eps = policy === "epsilon" ? real(input.epsilon, "epsilon") : 0;
    const seed = u64(input.seed, "seed"), rounds = small(input.rounds, 0, 40, "回数");
    // C++ は long double で計算する。係数・平均・UCB1 の値を long double の丸めどおりに求める（同じ値の腕の比べ方まで一致させる）
    const cLd = ldParse(input.exploration), epsLd = policy === "epsilon" ? ldParse(input.epsilon) : ldOf(0), ONE = ldOf(1);
    const {steps, emit} = recorder();
    if (!probs.length || cLd.m < 0n) thrown("invalid_argument", "腕が 0 本か、探索係数が負です（invalid bandit parameters）");
    if (policy === "epsilon" && rounds && (epsLd.m < 0n || ldCmp(epsLd, ONE) > 0)) thrown("invalid_argument", `epsilon = ${eps} が [0, 1] の外です（epsilon must be in [0,1]）`);
    const k = probs.length, rng = new Random(seed), pulls = Array(k).fill(0), means = range(k).map(() => ldOf(0));
    let total = 0;
    const arms = [];
    const ucb = i => {
      const bonus = ldSqrt(ldDivL(ldLogInt(total), ldOf(pulls[i])));
      return ldCmp(cLd, ONE) > 0 ? ldAdd(ldDivL(means[i], cLd), bonus) : ldAdd(means[i], ldMul(cLd, bonus));
    };
    const panel = (hot, values) => [strip("平均の報酬（腕ごと）", means.map(x => fnum(ldNum(x))), {labels: range(k).map(i => `腕 ${i}`), hot}), table("腕", ["腕", "当たりの確率", "引いた回数", "平均の報酬", policy === "ucb1" ? "UCB1 の値" : ""], range(k).map(i => [i, probs[i], pulls[i], fnum(ldNum(means[i])), values ? fnum(ldNum(values[i])) : ""]), {hot})];
    emit(policy === "ucb1" ? "UCB1 で腕を選ぶ" : "ε-greedy で腕を選ぶ", policy === "ucb1"
      ? `まだ引いていない腕があればそれを、なければ 平均 + c √(log 総回数 / 回数) が最大の腕を選びます（c = ${c}。c > 1 のときは全体を c で割って比べる）。報酬は乱数 < 当たりの確率なら 1、そうでなければ 0（図の報酬）。`
      : `まだ引いていない腕があればそれを、なければ確率 ε = ${eps} で一様に、残りは平均が最大の腕を選びます。報酬は乱数 < 当たりの確率なら 1（図の報酬）。`, {total}, panel([]), -1);
    for (let t = 0; t < rounds; ++t) {
      let arm = pulls.findIndex(x => !x), detail, values = null;
      if (arm >= 0) detail = `腕 ${arm} はまだ引いていないので、まず引きます。`;
      else if (policy === "ucb1") {
        values = range(k).map(ucb);
        arm = 0;
        for (let i = 1; i < k; ++i) if (ldCmp(values[i], values[arm]) > 0) arm = i;
        detail = `UCB1 の値が最大の腕 ${arm} を選びます（同じ値なら番号の小さい腕）。`;
      } else {
        const u = rng.real();
        if (ldCmp(ldOf(u), epsLd) < 0) { arm = Number(rng.uniform(BigInt(k))); detail = `乱数 ${fnum(u)} < ε なので、腕を一様に選びました（${arm}）。`; }
        else {
          arm = 0;
          for (let i = 1; i < k; ++i) if (ldCmp(means[i], means[arm]) > 0) arm = i;
          detail = `乱数 ${fnum(u)} ≥ ε なので、平均が最大の腕 ${arm} を選びます。`;
        }
      }
      const reward = rng.real() < probs[arm] ? 1 : 0;
      ++pulls[arm]; ++total;
      means[arm] = ldMean(means[arm], reward, pulls[arm]);
      arms.push(arm);
      emit(`${t + 1} 回目：腕 ${arm}、報酬 ${reward}`, `${detail} 平均を mean += (報酬 − mean) / 回数 で更新します。`, {arm, reward, total}, panel([arm], values), t);
    }
    const result = {arms: list(arms), pulls: list(pulls), means: list(means.map(x => fnum(ldNum(x))))};
    emit("結果", `腕ごとの回数 ${list(pulls)}。当たりやすい腕ほど多く引かれていきます（探索と活用の釣り合い）。`, {total}, panel([]));
    return {steps, result, raw: `${arms.join(" ")}|${means.map(x => String(ldNum(x))).join(" ")}|${pulls.join(" ")}`};
  }

  // ================================ パラメータ調整 ================================
  function parameterTuning(input) {
    const axes = opsOf(input.axes, 2, "軸").map((row, a) => row.map((s, i) => real(s, `${a + 1} 行目の ${i + 1} 番目`)));
    if (axes.length !== 2) fail("軸は 2 行（開始温度の候補・終了温度の候補）にしてください。");
    axes.forEach((ax, a) => { if (ax.length > 3) fail(`${a + 1} 行目の候補は 3 個までにしてください。`); });
    const seeds = words(input.seeds).map((s, i) => u64(s, `seed ${i + 1}`));
    if (seeds.length > 4) fail("seed は 4 個までにしてください。");
    const scores = scoresOf(input), n = scores.length;
    const start = small(input.start, 0, n - 1, "開始位置"), reach = small(input.reach, 1, 3, "近傍の幅 reach");
    const iterations = small(input.iterations, 0, 30, "反復回数"), goal = goalOf(input);
    const cooling = String(input.cooling || "geometric");
    if (cooling !== "geometric" && cooling !== "linear") fail("冷却は geometric か linear にしてください。");
    const {steps, emit} = recorder();
    let grid = [[]];
    for (const ax of axes) { if (!ax.length) { grid = []; break; } grid = grid.flatMap(p => ax.map(v => p.concat([v]))); }
    const meanGrid = (hot = []) => ({title: "平均（行：開始温度、列：終了温度）", grid: axes[0].map((a, r) => axes[1].map((b, c) => {
      const i = r * axes[1].length + c;
      return i < means.length ? fnum(ldNum(means[i])) : "−";
    })), rowLabels: axes[0].map(String), colLabels: axes[1].map(String), hot});
    const means = [];
    emit("設定の格子を作る", `parameter_grid は各軸の候補の直積を、前の軸を外側にして並べます（${grid.length} 通り）。各設定を同じ seed の列 ${list(seeds.map(String))} で評価し、平均が最も${goal === "minimize" ? "小さい" : "大きい"}設定を選びます。評価は焼きなまし（開始温度・終了温度を設定から）の最良値です。`,
      {configs: grid.length}, [meanGrid(), table("設定", ["番号", "開始温度", "終了温度"], grid.map((g, i) => [i, g[0], g[1]]))], -1);
    if (!grid.length || !seeds.length) thrown("invalid_argument", "設定か seed が空です（tuning needs configurations and seeds）");
    const all = [];
    let bestIndex = 0;
    grid.forEach((cfg, ci) => {
      const o = {iterations, t0: cfg[0], t1: cfg[1], cooling};
      const row = [];
      let mean = ldOf(0);
      seeds.forEach((sd, i) => {
        const {r} = runSA(scores, start, reach, goal, o, new Random(sd), null);
        row.push(r.bestScore);
        mean = ldMean(mean, r.bestScore, i + 1);
      });
      all.push(row); means.push(mean);
      if (better(ldCmp(mean, means[bestIndex]), 0, goal)) bestIndex = ci;
      emit(`設定 ${ci}：T ${cfg[0]} → ${cfg[1]}、平均 ${fnum(ldNum(mean))}`, `seed ごとの最良値 ${list(row)}。平均は mean += (値 − mean) / k で求めます。${ci === bestIndex ? "今までで最良の設定です（同じ平均なら先の設定）。" : ""}`,
        {config: ci, mean: fnum(ldNum(mean))}, [meanGrid([[Math.floor(ci / axes[1].length), ci % axes[1].length]]), table("設定ごとの結果", ["番号", "開始温度", "終了温度", "最良値（seed ごと）", "平均"], all.map((x, k) => [k, grid[k][0], grid[k][1], x.join(" "), fnum(ldNum(means[k]))]), {hot: [ci]})], ci);
    });
    const result = {best_index: bestIndex, best_config: grid[bestIndex].join(" → "), best_mean: fnum(ldNum(means[bestIndex]))};
    emit("結果", `最良は設定 ${bestIndex}（開始温度 ${grid[bestIndex][0]}、終了温度 ${grid[bestIndex][1]}）です。どの設定も同じ seed の列で比べるので、乱数の運の差が減ります。`, {best: bestIndex},
      [meanGrid([[Math.floor(bestIndex / axes[1].length), bestIndex % axes[1].length]]), table("設定ごとの結果", ["番号", "開始温度", "終了温度", "最良値（seed ごと）", "平均"], all.map((x, k) => [k, grid[k][0], grid[k][1], x.join(" "), fnum(ldNum(means[k]))]), {hot: [bestIndex]})]);
    return {steps, result, raw: `${grid.length} ${bestIndex}|${means.map(x => String(ldNum(x))).join(" ")}|${all.map(x => x.join(" ")).join(";")}`};
  }

  const MODELS = {local_search: localSearch, simulated_annealing: simulatedAnnealing, tabu_search: tabuSearch, incremental_score: i => deltaSA(i, false),
    fast_annealing_acceptance: i => deltaSA(i, true), multi_start_sa: i => multiStart(i, false), parallel_search: i => multiStart(i, true),
    temperature_control: temperatureControl, neighborhood_manager: neighborhoodManager, multi_armed_bandit: bandit, parameter_tuning: parameterTuning};
  const api = {MODES: Object.keys(MODELS), helpers: {ldRound, ldOf, ldAdd, ldDiv, ldMean, ldNum, ldCmp, ldMul, ldDivL, ldParse, ldSqrt, ldLogInt, temperature, landscape, scoresOf, goalOf, better}, run(id, input) {
    if (!MODELS[id]) fail("内部エラー：モードが分かりません。");
    return MODELS[id](input || {});
  }};
  if (node) module.exports = api;
  else root.HSAnnealing = api;
})(typeof window !== "undefined" ? window : globalThis);
