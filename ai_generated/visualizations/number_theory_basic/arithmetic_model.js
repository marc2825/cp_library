// 基本数論（number_theory_basic）のうち、旧ページから移した「篩・乗法的関数・商・Floor Sum・連分数・Pell・Gaussian 整数」の図解の教材用モデル。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ number_theory_basic/*.hpp（と、そこが読む
// basic_utility/quotient_enumeration.hpp・number_theory_convolution/prime_counting.hpp）の C++ と同じ手順・返り値で動かす。
// 部品（入力の読み取り・図・BigInt の整数演算）は modular_model.js（NTModular.helpers）を使う。形は modular_model.js の冒頭の説明と同じ。
(function (root) {
  "use strict";
  const NTM = typeof module !== "undefined" && module.exports ? require("./modular_model.js") : root.NTModular;
  const {fail, thrown, range, list, toBig, big, readOps, recorder, strip, table, grid, vars, last, abs, nmod, gcd, isqrt, factorize, factorText,
    primitiveRootOf, powmod, I32_MIN, U32_MAX, I64_MIN, I64_MAX, U64_MAX, E12} = NTM.helpers;
  const E18 = 10n ** 18n;
  const floorDiv = (a, m) => { let q = a / m; if (a % m < 0n) --q; return q; };

  // ---- 区間篩（segmented_sieve.hpp）--------------------------------------------------------
  function segmentedSieve(input) {
    const left = big(input, "left", 0n, E12, "left"), right = big(input, "right", 0n, E12, "right");
    const ops = readOps(input, {factorization: 1}, 8, E12, "x");
    if (left > right) thrown("invalid_argument", "left > right の区間です");
    if (right - left > 60n) fail("区間の幅 right − left は 60 までにしています。");
    const L = Number(left), W = Number(right - left), remaining = range(0, W).map(i => L + i), factors = remaining.map(() => []);
    const answers = {}, primes = [], {steps, emit} = recorder();
    let hot = [], skipped = [];
    const panels = done => [strip("remaining（まだ割っていない部分。強調は今の素数で割った数、印は素数）", remaining, {labels: remaining.map((_, i) => String(L + i)), hot,
      states: remaining.map((_, i) => (done && primes.includes(L + i) ? "mark" : ""))}),
      table("見つけた素因数", ["x", "分解"], remaining.map((_, i) => [L + i, factors[i].map(([p, e]) => (e > 1 ? `${p}^${e}` : `${p}`)).join(" × ") || "—"]), {hot, place: "details"})];
    emit(`[${left}, ${right}) を篩う`, W ? `√(right − 1) = ${isqrt(right - 1n)} 以下の素数 p で、区間の p の倍数だけを割ります。最後に 1 より大きく残った部分は √ を超える素因数です。` : "空の区間なので何もしません。",
      {left, right}, [W ? panels(false)[0] : vars("区間", [["left", left], ["right", right]])], -1);
    if (W) {
      const root = Number(isqrt(right - 1n)), composite = new Uint8Array(root + 1);
      for (let p = 2; p <= root; ++p) {
        if (composite[p]) continue;
        if (p <= Math.floor(root / p)) for (let j = p * p; j <= root; j += p) composite[j] = 1;
        const offset = (p - L % p) % p, hits = [];
        for (let j = offset; j < W;) {
          if (remaining[j] > 1 && remaining[j] % p === 0) {
            let e = 0;
            do { remaining[j] /= p; ++e; } while (remaining[j] % p === 0);
            factors[j].push([p, e]);
            hits.push(j);
          }
          if (p >= W - j) break;
          j += p;
        }
        if (!hits.length) { skipped.push(p); continue; }
        hot = hits;
        emit(`素数 p = ${p} で割る`, `区間の最初の倍数は left + ${offset}。そこから p おきに、p で割れるだけ割って指数を記録します。${skipped.length ? `（その前の素数 ${skipped.length > 6 ? `${skipped.slice(0, 6).join(", ")} ほか ${skipped.length - 6} 個` : skipped.join(", ")} は、割れる数が残っていませんでした）` : ""}`,
          {p, offset}, panels(false), -1);
        skipped = [];
      }
      remaining.forEach((v, i) => {
        if (v > 1) factors[i].push([v, 1]);
        if (factors[i].length === 1 && factors[i][0][0] === L + i && factors[i][0][1] === 1) primes.push(L + i);
      });
      hot = remaining.map((v, i) => (v > 1 ? i : -1)).filter(i => i >= 0);
      emit(`素数は ${primes.length} 個`, `1 より大きく残った ${hot.length} 個は、√(right − 1) を超える素因数 1 つです。分解が (x, 1) だけの x が素数です${skipped.length ? `（素数 ${skipped.length > 6 ? `${skipped.slice(0, 6).join(", ")} ほか ${skipped.length - 6} 個` : skipped.join(", ")} は割れる数がありませんでした）` : ""}。`,
        {primes: primes.length}, panels(true), -1);
    }
    const raw = [primes.join(" ")];
    hot = [];
    ops.forEach(([, x], k) => {
      if (x < left || x >= right) thrown("out_of_range", `${k + 1} 番目の factorization(${x}) は区間 [${left}, ${right}) の外です`);
      if (!x) thrown("domain_error", `${k + 1} 番目の factorization(0) は 0 の分解です`);
      const i = Number(x - left), f = factors[i], text = f.map(([p, e]) => `${p}^${e}`).join(" ") || "（空）";
      answers[k] = text;
      raw.push(f.map(([p, e]) => `${p} ${e}`).join(" "));
      hot = [i];
      emit(`factorization(${x}) = ${text}`, x === 1n ? "1 の分解は空です。" : "篩で記録した (素数, 指数) の列を、小さい素数から返します。", {x}, panels(true), k);
    });
    return {steps, answers, result: {primes: primes.join(" ") || "なし"}, raw: raw.join(" | ")};
  }

  // ---- Euler φ・Möbius μ（euler_phi.hpp・mobius.hpp）-------------------------------------------
  function multiplicative(kind) {
    const phi = kind === "phi";
    return input => {
      const limit = big(input, "limit", I32_MIN, 60n, "篩の上限 limit"), n = big(input, "n", 0n, E12, "n");
      if (limit < 0n) thrown("invalid_argument", "篩の上限 limit が負です");
      const N = Number(limit), spf = range(0, N + 1).map(() => 0), primes = [], values = range(0, N + 1).map(() => null);
      if (N >= 1) spf[1] = 1;
      for (let i = 2; i <= N; ++i) {
        if (!spf[i]) { spf[i] = i; primes.push(i); }
        for (const p of primes) { if (p > spf[i] || p > Math.floor(N / i)) break; spf[i * p] = p; }
      }
      const name = phi ? "φ" : "μ", {steps, emit} = recorder();
      let hot = [];
      const sieve = () => [strip(`${name}[i]（i = 0〜${N}。強調は今の i と、参照した i/p）`, values.map(v => (v === null ? "…" : v)), {labels: values.map((_, i) => `i=${i}`), hot}),
        strip("SPF[i]（最小素因数）", spf, {labels: spf.map((_, i) => `i=${i}`), hot, place: "details"})];
      values[0] = 0;
      if (N >= 1) values[1] = 1;
      emit(`${phi ? "euler_phi_sieve" : "mobius_sieve"}(${N})`, `線形篩で SPF（最小素因数）の表を作り、i = p·q（p = SPF[i]）から ${name}[i] を ${name}[q] で決めます。${name}[0] = 0（便宜上）、${name}[1] = 1。`,
        {limit: N}, sieve());
      for (let i = 2; i <= N; ++i) {
        const p = spf[i], q = i / p, same = q % p === 0;
        values[i] = phi ? values[q] * (same ? p : p - 1) : same ? 0 : -values[q];
        hot = [i, q];
        emit(`${name}[${i}] = ${values[i]}`, phi ? `${i} = ${p}·${q}。${same ? `q も p で割れるので φ(p·q) = φ(q)·p` : `q は p で割れないので φ(p·q) = φ(q)·(p − 1)`}。`
          : `${i} = ${p}·${q}。${same ? "p が 2 回以上現れるので 0" : "新しい素因数なので μ(q) の符号を反転"}。`, {i, p, q}, sieve());
      }
      hot = [];
      if (!n) thrown("invalid_argument", `${phi ? "euler_phi" : "mobius"}(0) は正でない引数です`);
      const fs = factorize(n), rows = [];
      let value = phi ? n : 1n;
      for (const [p, e] of fs) {
        if (phi) value = value / p * (p - 1n);
        else value = e > 1 ? 0n : -value;
        rows.push([p, e, value]);
        if (!phi && e > 1) break;
      }
      emit(`${phi ? "euler_phi" : "mobius"}(${n}) = ${value}`, phi ? `1 個の値は素因数分解（C++ は Pollard–Rho）の素数 p ごとに n·(1 − 1/p) を掛けます。${n} = ${factorText(fs)}。`
        : `素因数分解して、平方因子があれば 0、なければ素因数の個数の偶奇で ±1。${n} = ${factorText(fs)}。`,
        {n, result: value}, [table(`${n} の素因数ごとの計算`, ["p", "e", phi ? "n·Π(1 − 1/p)" : "μ"], rows, {hot: last(rows), empty: "1 は素因数がありません。"}), ...sieve()]);
      return {steps, answers: {}, result: {single: value, sieve: values[N]}, raw: `${value} ${values[N]}`};
    };
  }

  // ---- 素数の個数（prime_count.hpp → number_theory_convolution/prime_counting.hpp、Lucy DP）----------
  function primeCount(input) {
    const n = big(input, "n", 0n, 3000n, "N"), N = Number(n), rt = Number(isqrt(n)), values = [], counts = [], small = [], large = [];
    for (let l = 1; l <= N;) {
      const q = Math.floor(N / l), r = Math.floor(N / q), id = values.length;
      values.push(q); counts.push(q - 1);
      if (q <= rt) small[q] = id; else large[Math.floor(N / q)] = id;
      if (r === N) break;
      l = r + 1;
    }
    const index = x => (x <= rt ? small[x] : large[Math.floor(N / x)]);
    const {steps, emit} = recorder();
    let hot = [], skipped = [];
    const panels = () => [strip("counts[x]（x 以下で、まだ消していない数の個数 − 1。x は N の商 floor(N/i)）", counts, {labels: values.map(x => `x=${x}`), hot,
      empty: "N = 0 なので商はありません。"})];
    emit(`π(${N}) を Lucy DP で`, `状態は N の商 x = floor(N/i)（${values.length} 個）だけです。初めは「2〜x の全部」を素数の候補として counts[x] = x − 1。√N = ${rt} 以下の素数 p ごとに、最小素因数が p の合成数を消します。`,
      {N, root: rt}, panels());
    for (let p = 2; p <= rt; ++p) {
      const before = counts[index(p - 1)];
      if (counts[index(p)] === before) { skipped.push(p); continue; }
      hot = [];
      for (let i = 0; i < values.length && values[i] >= p * p; ++i) { counts[i] -= counts[index(Math.floor(values[i] / p))] - before; hot.push(i); }
      emit(`素数 p = ${p} の倍数を消す`, `counts[x] −= counts[x/p] − counts[p − 1]（= ${before}）。x/p 以下の候補のうち p 以上のものに p を掛けた数が、最小素因数 p の合成数です。p² 以上の x だけが変わります。${skipped.length ? `（${skipped.join(", ")} は counts[p] = counts[p − 1] なので合成数で、飛ばしました）` : ""}`,
        {p, before}, panels());
      skipped = [];
    }
    hot = N ? [0] : [];
    const answer = N ? counts[0] : 0;
    emit(`prime_count(${N}) = ${answer}`, `counts[N] が N 以下の素数の個数です。O(N^(3/4)) 時間、O(√N) 領域。${skipped.length ? `（${skipped.join(", ")} は合成数なので飛ばしました）` : ""}`, {result: answer}, panels());
    return {steps, answers: {}, result: {result: answer}, raw: String(answer)};
  }

  // ---- 商の列挙（quotient_enumeration.hpp → basic_utility/quotient_enumeration.hpp）-------------
  function quotientEnumeration(input) {
    const n = big(input, "n", 0n, 1000n, "n"), N = Number(n), blocks = [], {steps, emit} = recorder();
    const showStrip = N <= 60;
    const panels = cur => [...(showStrip && N ? [strip(`floor(n/i)（i = 1〜${N}。強調は今の区間 [l, r]）`, range(1, N + 1).map(i => Math.floor(N / i)),
      {labels: range(1, N + 1).map(i => `i=${i}`), hot: cur ? range(cur[0] - 1, cur[1]) : []})] : []),
      table("callback(l, r, q) の呼び出し", ["l", "r", "q = n/l"], blocks, {hot: last(blocks), empty: "n = 0 なので呼び出しはありません。"})];
    emit(`for_each_quotient(${N})`, "floor(n/i) が同じ値になる i の最大の閉区間 [l, r] ごとに callback(l, r, q) を呼びます。区間は O(√n) 個です。", {n: N}, panels(null));
    for (let l = 1; l <= N;) {
      const q = Math.floor(N / l), r = Math.floor(N / q);
      blocks.push([l, r, q]);
      emit(`[${l}, ${r}]：q = ${q}`, `q = n/l、r = n/q が同じ商の最後の i です。${r === N ? "r = n なので終わります（r + 1 は計算しない）。" : `次は l = r + 1 = ${r + 1}。`}`, {l, r, q}, panels([l, r]));
      if (r === N) break;
      l = r + 1;
    }
    return {steps, answers: {}, result: {count: blocks.length, blocks: blocks.map(([l, r, q]) => `[${l}, ${r}]→${q}`).join(" ") || "なし"}, raw: blocks.map(b => b.join(" ")).join(" | ")};
  }

  // ---- Floor Sum（floor_sum.hpp）------------------------------------------------------------
  function floorSum(input) {
    const n = big(input, "n", I64_MIN, I64_MAX, "n"), m = big(input, "m", I64_MIN, I64_MAX, "m"), a = big(input, "a", I64_MIN, I64_MAX, "a"), b = big(input, "b", I64_MIN, I64_MAX, "b");
    if (n < 0n || n > U32_MAX || m <= 0n || m > U32_MAX) thrown("invalid_argument", "n は 0〜2^32 − 1、m は 1〜2^32 − 1 にしてください");
    const rows = [], {steps, emit} = recorder();
    const values = n <= 40n ? range(0, Number(n)).map(i => floorDiv(a * BigInt(i) + b, m)) : null;
    const panels = () => [...(values && values.length ? [strip("floor((a·i + b)/m)（i = 0〜n − 1。この和を求める）", values, {labels: values.map((_, i) => `i=${i}`)})] : []),
      table("Euclid 型の繰り返し（un, um, ua, ub は符号なし。sum は足した非負部分）", ["un", "um", "ua", "ub", "足した値", "sum"], rows, {hot: last(rows), empty: "n = 0 なので 0 です。"})];
    emit(`Σ floor((${a}·i + ${b})/${m})（i < ${n}）`, "a, b を m で割った商 qa, qb と余りに分け、余りの部分を Euclid の互除法と同じ形の繰り返しで数えます。", {n, m, a, b}, panels());
    if (!n) { emit("floor_sum = 0", "n = 0 なので 0 を返します。", {result: 0n}, panels()); return {steps, answers: {}, result: {result: 0n}, raw: "0"}; }
    const qa = floorDiv(a, m), qb = floorDiv(b, m);
    let ua = nmod(a, m), ub = nmod(b, m), un = n, um = m, sum = 0n;
    rows.push([un, um, ua, ub, "—", sum]);
    emit(`qa = ${qa}, qb = ${qb}`, `a = qa·m + ${ua}、b = qb·m + ${ub}。qa·i + qb の部分は最後に qa·n(n−1)/2 + qb·n として足します。残りは 0 ≤ ua, ub < m の和です。`, {qa, qb, ua, ub}, panels());
    for (;;) {
      let added = 0n;
      if (ua >= um) { added += un * (un - 1n) / 2n * (ua / um); ua %= um; }
      if (ub >= um) { added += un * (ub / um); ub %= um; }
      sum += added;
      const y = ua * un + ub;
      if (y < um) {
        rows.push([un, um, ua, ub, added, sum]);
        emit(`ua·un + ub = ${y} < um で終わる`, "もう格子点はありません。", {sum}, panels());
        break;
      }
      un = y / um; ub = y % um;
      [um, ua] = [ua, um];
      rows.push([un, um, ua, ub, added, sum]);
      emit(`縦横を入れ替える（un = ${un}）`, `${added ? `商の部分 ${added} を足し、` : ""}直線 y = (ua·x + ub)/um の下の格子点を、横に数え直します。un = (ua·un + ub)/um、ub = 余り、um と ua を入れ替え（互除法と同じく小さくなる）。`,
        {un, um, ua, ub, sum}, panels());
    }
    const triangle = n * (n - 1n) / 2n, inRange = x => x >= I64_MIN && x <= I64_MAX;
    const first = triangle * qa, second = n * qb;
    if (!inRange(first) || !inRange(second)) thrown("overflow_error", `qa·n(n−1)/2 = ${first} か qb·n = ${second} が long long を超えます`);
    if (!inRange(first + second) || !inRange(first + second + sum)) thrown("overflow_error", "答えが long long を超えます");
    const answer = first + second + sum;
    emit(`floor_sum = ${answer}`, `qa·n(n−1)/2 + qb·n + sum = ${first} + ${second} + ${sum}。long long を超えるときは overflow_error です。`, {result: answer}, panels());
    return {steps, answers: {}, result: {result: answer}, raw: String(answer)};
  }

  // ---- floor_sum_big と万能 Euclid（floor_sum_polynomial.hpp）---------------------------------------
  function floorSumBig(n, m, a, b) {
    let result = 0n;
    for (;;) {
      const qa = floorDiv(a, m), qb = floorDiv(b, m);
      result += qa * n * (n - 1n) / 2n + qb * n;
      a -= qa * m; b -= qb * m;
      const top = a * n + b;
      if (top < m) break;
      n = top / m; b = top % m;
      [a, m] = [m, a];
    }
    return result;
  }
  // floor_sum_moments(n, m, a, b, degree)。calls に euclid_word の呼び出し（深さ, n, m, a, b, …）を記録する
  function floorMoments(n, m, a, b, degree, calls) {
    if (n < 0n || m <= 0n) thrown("invalid_argument", "n ≥ 0、m > 0 にしてください");
    const size = degree + 1;
    const choose = range(0, size).map(() => range(0, size).map(() => 0n));
    for (let i = 0; i <= degree; ++i) { choose[i][0] = choose[i][i] = 1n; for (let j = 1; j < i; ++j) choose[i][j] = choose[i - 1][j - 1] + choose[i - 1][j]; }
    const zero = () => range(0, size).map(() => range(0, size).map(() => 0n));
    const identity = {x: 0n, y: 0n, sum: zero()};
    let products = 0;
    const op = (L, R) => {
      ++products;
      const res = {x: L.x + R.x, y: L.y + R.y, sum: L.sum.map(row => row.slice())}, xp = [1n], yp = [1n];
      for (let i = 1; i <= degree; ++i) { xp.push(xp[i - 1] * L.x); yp.push(yp[i - 1] * L.y); }
      for (let p = 0; p <= degree; ++p) for (let q = 0; p + q <= degree; ++q)
        for (let i = 0; i <= p; ++i) for (let j = 0; j <= q; ++j) res.sum[p][q] += choose[p][i] * choose[q][j] * xp[p - i] * yp[q - j] * R.sum[i][j];
      return res;
    };
    const power = (x, e) => {
      let result = identity;
      while (e !== 0n) { if (e % 2n) result = op(result, x); e /= 2n; if (e !== 0n) x = op(x, x); }
      return result;
    };
    const euclidWord = (n, m, a, b, up, right, depth) => {
      if (n === 0n) { calls.push([depth, n, m, a, b, "—", "空"]); return identity; }
      right = op(power(up, a / m), right);
      a %= m;
      const height = (a * n + b) / m;
      if (height === 0n) { calls.push([depth, n, m, a, b, height, "R^n で終わり"]); return power(right, n); }
      const first = (m - b - 1n) / a, lastI = (m * height - b - 1n) / a;
      calls.push([depth, n, m, a, b, height, `U・R を入れ替えて (${height - 1n}, ${a}, ${m}, ${(m - b - 1n) % a}) へ`]);
      const prefix = op(power(right, first), up);
      const middle = euclidWord(height - 1n, a, m, (m - b - 1n) % a, right, up, depth + 1);
      return op(op(prefix, middle), power(right, n - lastI));
    };
    const up = {x: 0n, y: 1n, sum: zero()}, right = {x: 1n, y: floorDiv(a, m), sum: zero()}, initial = {x: 0n, y: floorDiv(b, m), sum: zero()};
    right.sum[0][0] = 1n;
    const ar = a - right.y * m, br = b - initial.y * m;
    let word;
    if (n === 0n) word = identity;
    else {
      const prefix = op(power(up, br / m), right);
      word = op(prefix, euclidWord(n - 1n, m, ar, br % m, up, right, 0));
    }
    return {moments: op(initial, word).sum, products, qa: right.y, qb: initial.y, ar, br};
  }
  const momentGrid = (title, mo, degree, hot = []) => grid(title, mo.map((row, p) => row.map((v, q) => (p + q <= degree ? v : ""))),
    {rowLabels: mo.map((_, p) => `p=${p}`), colLabels: mo.map((_, q) => `q=${q}`), hot});

  function floorSumPolynomial(input) {
    const n = big(input, "n", -E18, E18, "n"), m = big(input, "m", -E18, E18, "m"), a = big(input, "a", -E18, E18, "a"), b = big(input, "b", -E18, E18, "b");
    const degree = Number(big(input, "degree", 0n, 6n, "次数 degree"));
    const calls = [], {steps, emit} = recorder();
    const brute = n >= 0n && m > 0n && n <= 24n ? range(0, Number(n)).map(i => floorDiv(a * BigInt(i) + b, m)) : null;
    const bruteStrip = brute && brute.length ? [strip("y_i = floor((a·i + b)/m)（i = 0〜n − 1）", brute, {labels: brute.map((_, i) => `i=${i}`), place: "details"})] : [];
    emit(`Σ i^p·floor((a·i + b)/m)^q（p + q ≤ ${degree}）`, "直線の下の格子を、右へ 1（R）と上へ 1（U）の文字列として読み、文字ごとの「区間の和の表」を掛け合わせるモノイドに乗せます（万能 Euclid）。文字列の圧縮は floor_sum と同じ互除法です。",
      {n, m, a, b, degree}, [vars("入力", [["n", n], ["m", m], ["a", a], ["b", b], ["degree", degree]]), ...bruteStrip]);
    const r = floorMoments(n, m, a, b, degree, calls);
    emit(`a = ${r.qa}·m + ${r.ar}、b = ${r.qb}·m + ${r.br}`, `負の a, b も扱えるよう、R の y に floor(a/m)、最初の要素の y に floor(b/m) を入れて、残り 0 ≤ a', b' < m の文字列を作ります。`,
      {qa: r.qa, qb: r.qb}, [table("euclid_word の呼び出し（深さが 1 増えるたびに U と R の役を入れ替える）", ["深さ", "n", "m", "a", "b", "高さ", "次"], calls), ...bruteStrip]);
    calls.forEach((c, k) => {
      emit(`深さ ${c[0]}：(n, m, a, b) = (${c[1]}, ${c[2]}, ${c[3]}, ${c[4]})`, c[6] === "空" ? "長さ 0 の文字列なので単位元です。" : c[6] === "R^n で終わり" ? "直線が 1 段も上がらないので、残りは R を n 個並べるだけです。"
        : `a ≥ m の分は R の前に U を a/m 個まとめ、残りの文字列は「U の間に R がいくつ入るか」を数え直した小さい問題になります（${c[6]}）。`,
        {depth: c[0]}, [table("euclid_word の呼び出し", ["深さ", "n", "m", "a", "b", "高さ", "次"], calls, {hot: [k]}), ...bruteStrip]);
    });
    const flat = [];
    for (let p = 0; p <= degree; ++p) for (let q = 0; p + q <= degree; ++q) flat.push(r.moments[p][q]);
    emit("moments[p][q]", `モノイドの積 ${r.products} 回で表全体が出ます（p + q > degree の欄は 0）。`, {products: r.products},
      [momentGrid("moments[p][q] = Σ i^p·y_i^q（i < n）", r.moments, degree), ...bruteStrip]);
    const pick = (p, q) => (p + q <= degree ? r.moments[p][q] : "—");
    return {steps, answers: {}, result: {m01: pick(0, 1), m11: pick(1, 1), m02: pick(0, 2)}, raw: flat.join(" ")};
  }

  // ---- 重み付きの mod の和（mod_sum_polynomial.hpp）-----------------------------------------
  function modSumPolynomial(input) {
    const left = big(input, "left", -E18, E18, "left"), right = big(input, "right", -E18, E18, "right"), a = big(input, "a", -E18, E18, "a"), b = big(input, "b", -E18, E18, "b");
    const m = big(input, "m", -E18, E18, "m"), p = Number(big(input, "p", 0n, 6n, "p")), q = Number(big(input, "q", 0n, 6n, "q"));
    if (left > right || m <= 0n) thrown("invalid_argument", left > right ? "left > right の区間です" : "法 m は正にしてください");
    if (p + q > 6) fail("図では p + q ≤ 6 にしています。");
    const degree = p + q, c = a * left + b, calls = [], {steps, emit} = recorder();
    const width = right - left;
    const brute = width <= 30n ? range(0, Number(width)).map(j => { const i = left + BigInt(j), r = nmod(a * i + b, m); return [i, r, i ** BigInt(p) * r ** BigInt(q)]; }) : null;
    const bruteTable = brute ? [table("項ごとの値（i, (a·i + b) mod m, i^p·r^q）", ["i", "r", "i^p·r^q"], brute, {place: "details", empty: "空の区間です。"})] : [];
    emit(`Σ i^p·((a·i + b) mod m)^q（i ∈ [${left}, ${right})）`, `(a·i + b) mod m = (a·i + b) − m·floor((a·i + b)/m) なので、i = left + j と置いて展開すると、floor の moments Σ j^r·floor((a·j + c)/m)^t（c = a·left + b = ${c}）の一次結合になります。`,
      {c, degree}, [vars("入力", [["[left, right)", `[${left}, ${right})`], ["a", a], ["b", b], ["m", m], ["p", p], ["q", q]]), ...bruteTable]);
    const r = floorMoments(width, m, a, c, degree, calls);
    emit(`floor_sum_moments(${width}, ${m}, ${a}, ${c}, ${degree})`, `万能 Euclid で moments を求めます（euclid_word ${calls.length} 回、モノイドの積 ${r.products} 回）。`, {products: r.products},
      [momentGrid("moments[r][t] = Σ j^r·floor((a·j + c)/m)^t", r.moments, degree), ...bruteTable]);
    const C = (n, k) => { let x = 1n; for (let i = 0; i < k; ++i) x = x * BigInt(n - i) / BigInt(i + 1); return x; };
    const terms = [];
    let result = 0n;
    for (let rr = 0; rr <= p; ++rr) for (let t = 0; t <= q; ++t) for (let s = 0; s <= q - t; ++s) {
      const coef = C(p, rr) * left ** BigInt(p - rr) * C(q, t) * (-m) ** BigInt(t) * C(q - t, s) * a ** BigInt(s) * c ** BigInt(q - t - s), term = coef * r.moments[rr + s][t];
      result += term;
      if (term) terms.push([rr, t, s, coef, `moments[${rr + s}][${t}]`, term]);
    }
    emit(`= ${result}`, "i^p = Σ C(p, r)·left^(p−r)·j^r、r^q = Σ C(q, t)·(−m)^t·floor^t·(a·j + c)^(q−t) を展開し、0 でない項を足しました。", {result},
      [table("0 でない項（係数 × moments）", ["r", "t", "s", "係数", "moments", "項"], terms, {empty: "どの項も 0 です。"}), ...bruteTable]);
    return {steps, answers: {}, result: {result}, raw: String(result)};
  }

  // ---- 一次式の mod の最小値（min_mod_linear.hpp）---------------------------------------------
  function minModLinear(input) {
    const left = big(input, "left", -E18, E18, "left"), right = big(input, "right", -E18, E18, "right"), a = big(input, "a", -E18, E18, "a"), b = big(input, "b", -E18, E18, "b");
    const m = big(input, "m", -E18, E18, "m");
    if (left > right || m <= 0n) thrown("invalid_argument", left > right ? "left > right の区間です" : "法 m は正にしてください");
    const rows = [], {steps, emit} = recorder(), width = right - left;
    let lo = 0n, hi = m - 1n;
    const showStrip = width > 0n && width <= 40n;
    const residues = showStrip ? range(0, Number(width)).map(j => nmod(a * (left + BigInt(j)) + b, m)) : [];
    const panels = (mark = null) => [...(showStrip ? [strip(`(a·i + b) mod m（i = ${left}〜${right - 1n}。強調は lo〜hi に入る値、印は答え）`, residues,
      {labels: residues.map((_, j) => `i=${left + BigInt(j)}`), hot: residues.map((v, j) => (v >= lo && v <= hi ? j : -1)).filter(j => j >= 0),
        states: residues.map((_, j) => (mark !== null && left + BigInt(j) === mark ? "mark" : ""))})] : []),
      table("最小値の二分探索（mid より大きい余りの個数を floor_sum で数える）", ["lo", "hi", "mid", "mid より大きい個数", "判定"], rows, {hot: last(rows), empty: "まだ調べていません。"})];
    emit(`min (a·i + b) mod m（i ∈ [${left}, ${right})）`, "値を mid 以下に絞る二分探索をします。各段で「余りが mid より大きい i の個数」を floor_sum の差で O(log m) で数えます。最後に、最小値を取る最初の i を拡張 Euclid で求めます。",
      {left, right, a, b, m}, panels());
    if (left === right) { emit("nullopt", "空の区間なので nullopt を返します。", {}, panels()); return {steps, answers: {}, result: {result: "nullopt"}, raw: "nullopt"}; }
    const n = width, offset = a * left + b, base = floorSumBig(n, m, a, offset);
    while (lo < hi) {
      const mid = (lo + hi) / 2n, larger = floorSumBig(n, m, a, offset + m - 1n - mid) - base;
      const ok = larger < n;
      rows.push([lo, hi, mid, larger, ok ? `${n} 未満 → hi = mid` : `全部 → lo = mid + 1`]);
      if (ok) hi = mid; else lo = mid + 1n;
      emit(`mid = ${mid}：大きいのは ${larger} 個`, `Σ floor((a·i + offset + m − 1 − mid)/m) − Σ floor((a·i + offset)/m) は、余りが mid より大きい i の個数です。${ok ? "mid 以下の余りがあるので hi = mid。" : "すべて mid より大きいので lo = mid + 1。"}`,
        {lo, hi, mid, larger}, panels());
    }
    let r = m, s = a - floorDiv(a, m) * m, x = 0n, y = 1n;
    const ext = [];
    while (s !== 0n) { const qq = r / s; ext.push([r, s, qq]); [r, s] = [s, r - qq * s]; [x, y] = [y, x - qq * y]; }
    const period = m / r;
    let index = ((lo - offset) / r * x) % period;
    if (index < 0n) index += period;
    emit(`最小値 ${lo}、位置 left + ${index} = ${left + index}`, `a·j ≡ ${lo} − offset (mod m) を解きます。g = gcd(a mod m, m) = ${r}、(a mod m)·x ≡ g の x = ${x} から j ≡ ((${lo} − offset)/g)·x (mod m/g = ${period})。その最小の j が、最小値を取る最初の位置です。`,
      {value: lo, index: left + index}, [...panels(left + index), table("拡張 Euclid（r, s, 商）", ["r", "s", "商"], ext, {place: "details", empty: "a mod m = 0 です。"})]);
    return {steps, answers: {}, result: {value: lo, index: left + index}, raw: `${lo} ${left + index}`};
  }

  // ---- 連分数・有理数近似（continued_fraction.hpp）--------------------------------------------
  const ratNorm = (n, d) => { if (!d) thrown("domain_error", "分母が 0 です（BigRational）"); if (d < 0n) { n = -n; d = -d; } const g = gcd(n, d) || 1n; return [n / g, d / g]; };
  const ratCmp = ([a, b], [c, d]) => { const x = a * d, y = c * b; return x < y ? -1 : x > y ? 1 : 0; };
  const ratSubAbs = ([a, b], [c, d]) => ratNorm(abs(a * d - c * b), b * d);
  const ratText = ([n, d]) => `${n}/${d}`;
  function continuedFraction(input) {
    const num = big(input, "numerator", -E18, E18, "分子"), den = big(input, "denominator", -E18, E18, "分母"), bound = big(input, "bound", -E18, E18, "分母の上限 bound");
    const value = ratNorm(num, den), coeffs = [], rows = [], {steps, emit} = recorder();
    const panels = () => [table("Euclid の商 a と収束分数 p/q（p = a·p₋₁ + p₋₂、q = a·q₋₁ + q₋₂）", ["k", "a", "p", "q", "p/q"], rows, {hot: last(rows), empty: "まだ求めていません。"})];
    emit(`${num}/${den} = ${ratText(value)}`, "BigRational は約分し、分母を正にします。分子 ÷ 分母の商（床）を取り、(分母, 余り) で続けるのが連分数展開です。", {value: ratText(value)}, panels());
    let a = value[0], b = value[1], p0 = 0n, p1 = 1n, q0 = 1n, q1 = 0n;
    while (b !== 0n) {
      const qq = floorDiv(a, b), r = a - qq * b, p = qq * p1 + p0, q = qq * q1 + q0;
      coeffs.push(qq);
      rows.push([rows.length, qq, p, q, `${p}/${q}`]);
      emit(`a${rows.length - 1} = ${qq}`, `${a} = ${qq}·${b} + ${r}。収束分数 ${p}/${q}。`, {a: qq, p, q}, panels());
      [a, b] = [b, r];
      [p0, p1, q0, q1] = [p1, p, q1, q];
    }
    if (bound < 1n) thrown("invalid_argument", "分母の上限 bound は 1 以上にしてください");
    const best = [], bestRows = [];
    const bestPanels = () => [...panels(), table(`分母 ≤ ${bound} の最良近似の候補`, ["候補", "値", "|値 − x|"], bestRows, {empty: "—"})];
    let answer;
    if (value[1] <= bound) {
      answer = value;
      emit(`分母 ${value[1]} ≤ ${bound}`, "x 自身の分母が上限以下なので、x そのものを返します。", {result: ratText(answer)}, bestPanels());
    } else {
      let n = value[0], d = value[1];
      p0 = 0n; p1 = 1n; q0 = 1n; q1 = 0n;
      for (;;) {
        const aa = floorDiv(n, d), q2 = q0 + aa * q1;
        if (q2 > bound) { best.push(aa); break; }
        const p2 = p0 + aa * p1, rem = n - aa * d;
        [p0, p1, q0, q1] = [p1, p2, q1, q2];
        n = d; d = rem;
      }
      const k = (bound - q0) / q1, A = ratNorm(p0 + k * p1, q0 + k * q1), B = ratNorm(p1, q1), da = ratSubAbs(A, value), db = ratSubAbs(B, value);
      bestRows.push(["半収束 (p₀ + k·p₁)/(q₀ + k·q₁)", ratText(A), ratText(da)], ["収束 p₁/q₁", ratText(B), ratText(db)]);
      const c = ratCmp(da, db);
      answer = c ? (c < 0 ? A : B) : A[1] !== B[1] ? (A[1] < B[1] ? A : B) : (ratCmp(A, B) < 0 ? A : B);
      emit(`best_rational_approximation = ${ratText(answer)}`, `分母が ${bound} を超える直前の収束分数 ${p1}/${q1} と、ひとつ前の収束分数に k = ${k} 回足した半収束分数を比べます。誤差が小さい方、同じなら分母が小さい方、それも同じなら値が小さい方です。`,
        {k, result: ratText(answer)}, bestPanels());
    }
    return {steps, answers: {}, result: {coefficients: coeffs.join(" "), best: ratText(answer)}, raw: `${coeffs.join(" ")} | ${ratText(answer)}`};
  }

  // ---- Pell 方程式（pell_equation.hpp）-----------------------------------------------------
  function pellEquation(input) {
    const D = big(input, "D", 0n, 2000n, "D"), sign = big(input, "sign", -9n, 9n, "符号 sign"), exponent = big(input, "exponent", 0n, 30n, "冪 exponent");
    const root = isqrt(D);
    if (!D || root * root === D || (sign !== 1n && sign !== -1n)) thrown("invalid_argument", "D は平方数でない正の整数、sign は ±1 にしてください");
    const rows = [], {steps, emit} = recorder();
    const panels = () => [table(`√${D} の連分数と収束分数 x/y（x² − D·y² を調べる）`, ["k", "a", "x", "y", "x² − D·y²"], rows, {hot: last(rows), empty: "まだ求めていません。"})];
    emit(`x² − ${D}·y² = ${sign}`, `√D の連分数の収束分数 x/y を順に作り、x² − D·y² がちょうど ${sign} になる最初のものが最小の正の解です。`, {D, sign}, panels());
    let m = 0n, d = 1n, a = root, p0 = 0n, p1 = 1n, q0 = 1n, q1 = 0n, solution = null;
    for (let it = 0; it < 1000000; ++it) {
      const p = a * p1 + p0, q = a * q1 + q0, norm = p * p - D * q * q;
      rows.push([it, a, p, q, norm]);
      if (norm === sign) { solution = [p, q]; emit(`(x, y) = (${p}, ${q})`, `${p}² − ${D}·${q}² = ${sign}。これが最小の正の解です。`, {x: p, y: q}, panels()); break; }
      if (norm === 1n && sign === -1n) { emit("nullopt", "−1 より先に +1 が現れたので、x² − D·y² = −1 は解を持ちません（周期が偶数）。", {}, panels()); break; }
      emit(`a${it} = ${a}：${norm}`, `x² − D·y² = ${norm}。次の係数 a は m = d·a − m、d = (D − m²)/d、a = (⌊√D⌋ + m)/d で求めます（整数だけで √D を展開）。`, {a, m, d}, panels());
      [p0, p1, q0, q1] = [p1, p, q1, q];
      m = d * a - m; d = (D - m * m) / d; a = (root + m) / d;
    }
    if (!solution) return {steps, answers: {}, result: {fundamental: "nullopt"}, raw: "nullopt"};
    const powRows = [];
    let res = [1n, 0n], sol = solution, e = exponent;
    const mul = ([x1, y1], [x2, y2]) => [x1 * x2 + D * y1 * y2, x1 * y2 + y1 * x2];
    for (; e; e >>= 1n) {
      if (e & 1n) res = mul(res, sol);
      powRows.push([e & 1n ? "掛ける" : "—", `${res[0]} + ${res[1]}√D`]);
      if (e > 1n) sol = mul(sol, sol);
    }
    emit(`pell_solution_power(${exponent}) = (${res[0]}, ${res[1]})`, `(x + y√D)^${exponent} を二分累乗で展開します（(x₁ + y₁√D)(x₂ + y₂√D) = (x₁x₂ + D·y₁y₂) + (x₁y₂ + y₁x₂)√D）。`,
      {x: res[0], y: res[1]}, [...panels(), table("二分累乗（指数の下の桁から）", ["この桁", "結果"], powRows, {empty: "冪 0 は (1, 0) です。"})]);
    return {steps, answers: {}, result: {fundamental: `(${solution[0]}, ${solution[1]})`, power: `(${res[0]}, ${res[1]})`}, raw: `${solution[0]} ${solution[1]} | ${res[0]} ${res[1]}`};
  }

  // ---- Gaussian 整数（gaussian_integer.hpp）-----------------------------------------------
  const gMul = ([a, b], [c, d]) => [a * c - b * d, a * d + b * c];
  const gNorm = ([a, b]) => a * a + b * b;
  const gUnit = b => (b === 1n ? "i" : `${b}i`);
  const gText = ([a, b]) => (b === 0n ? `${a}` : a === 0n ? (b === -1n ? "-i" : gUnit(b)) : `${a} ${b < 0n ? "−" : "+"} ${gUnit(abs(b))}`);
  function gDivmod(a, b) {
    const norm = gNorm(b);
    if (!norm) thrown("domain_error", "0 で割っています");
    const prod = gMul(a, [b[0], -b[1]]), q = [floorDiv(2n * prod[0] + norm, 2n * norm), floorDiv(2n * prod[1] + norm, 2n * norm)], bq = gMul(b, q);
    return {q, r: [a[0] - bq[0], a[1] - bq[1]], prod, norm};
  }
  function gGcd(a, b, log) {
    while (b[0] || b[1]) { const {q, r} = gDivmod(a, b); if (log) log.push([gText(a), gText(b), gText(q), gText(r), gNorm(r)]); a = b; b = r; }
    if (!a[0] && !a[1]) return a;
    while (a[0] <= 0n || a[1] < 0n) { a = [-a[1], a[0]]; if (log) log.push(["×i", "", "", gText(a), gNorm(a)]); }
    return a;
  }
  function pairOf(input, key, name) {
    const xs = input[key];
    if (!Array.isArray(xs) || xs.length !== 2) fail(`${name}は「実部 虚部」の 2 つの整数にしてください。`);
    return xs.map((x, i) => { const v = toBig(x, `${name}の${i ? "虚部" : "実部"}`); if (abs(v) > 10n ** 9n) fail(`${name}の各部は −10^9〜10^9 にしてください。`); return v; });
  }
  function gaussianInteger(input) {
    const a = pairOf(input, "a", "a"), b = pairOf(input, "b", "b"), {steps, emit} = recorder();
    emit(`a = ${gText(a)}, b = ${gText(b)}`, "Z[i] の割り算は、a/b = a·b̄/N(b) の実部と虚部をそれぞれ最も近い整数に丸めます（ちょうど半分は +∞ 側）。余りのノルムは N(b) の半分以下になります。",
      {a: gText(a), b: gText(b)}, [vars("入力", [["a", gText(a)], ["b", gText(b)], ["N(a)", gNorm(a)], ["N(b)", gNorm(b)]])]);
    const d = gDivmod(a, b);
    emit(`gaussian_divmod：q = ${gText(d.q)}, r = ${gText(d.r)}`, `a·b̄ = ${gText(d.prod)}、N(b) = ${d.norm}。q = (floor((2·${d.prod[0]} + N)/(2N)), floor((2·${d.prod[1]} + N)/(2N)))、r = a − b·q（N(r) = ${gNorm(d.r)}）。`,
      {q: gText(d.q), r: gText(d.r)}, [vars("divmod", [["a·b̄", gText(d.prod)], ["N(b)", d.norm], ["q", gText(d.q)], ["r", gText(d.r)], ["N(r)", gNorm(d.r)]])]);
    const log = [], g = gGcd(a, b, log);
    log.forEach((row, k) => {
      const rows = log.slice(0, k + 1);
      emit(row[0] === "×i" ? `i を掛けて ${row[3]}` : `${row[0]} = (${row[1]})·(${row[2]}) + (${row[3]})`, row[0] === "×i" ? "単数 1, i, −1, −i の違いをなくすため、実部 > 0 かつ虚部 ≥ 0 になるまで i を掛けます。" : "互除法：(a, b) → (b, a mod b)。余りのノルムが減るので止まります。",
        {}, [table("gaussian_gcd の互除法", ["a", "b", "q", "r", "N(r)"], rows, {hot: [k]})]);
    });
    emit(`gaussian_gcd = ${gText(g)}`, "最後に残った値（単数倍をそろえたもの）が gcd です。0 と 0 の gcd は 0 です。", {g: gText(g)},
      [table("gaussian_gcd の互除法", ["a", "b", "q", "r", "N(r)"], log, {empty: "b = 0 なので割り算はありません。"})]);
    return {steps, answers: {}, result: {q: gText(d.q), r: gText(d.r), gcd: gText(g)}, raw: `${d.q[0]} ${d.q[1]} ${d.r[0]} ${d.r[1]} | ${g[0]} ${g[1]}`};
  }

  // ---- 二平方和（sum_two_squares.hpp）------------------------------------------------------
  function sumTwoSquares(input) {
    const n = big(input, "n", 0n, E12, "n"), {steps, emit} = recorder();
    if (!n) {
      emit("n = 0", "0 = 0² + 0² だけです。", {n}, [vars("入力", [["n", n]])]);
      emit("{(0, 0)}", "(0, 0) を返します。", {}, [table("表し方 x ≤ y", ["x", "y"], [[0, 0]])]);
      return {steps, answers: {}, result: {pairs: "(0, 0)"}, raw: "0 0"};
    }
    const fs = factorize(n), kinds = fs.map(([p, e]) => [p, e, p === 2n ? "2 = −i(1 + i)²" : p % 4n === 3n ? (e % 2 ? "3 mod 4・奇数乗" : "3 mod 4・偶数乗") : "1 mod 4"]);
    const fsTable = hot => table(`${n} = ${factorText(fs)}`, ["p", "e", "種類"], kinds, {hot});
    emit(`${n} = x² + y² の表し方`, "x² + y² = N(x + yi) なので、ノルムが n の Gaussian 整数を全部作ります。素数 p ≡ 1 (mod 4) は p = π·π̄ と分かれ、e 乗を π^i·π̄^(e−i) の e + 1 通りに配ります。",
      {n}, [fsTable([])]);
    const bad = fs.findIndex(([p, e]) => p % 4n === 3n && e % 2);
    if (bad >= 0) {
      emit("表せない", `${fs[bad][0]} ≡ 3 (mod 4) が奇数乗なので、二平方和で表せません。空の列を返します。`, {}, [fsTable([bad])]);
      return {steps, answers: {}, result: {pairs: "なし"}, raw: ""};
    }
    let states = [[1n, 0n]];
    const show = () => table(`状態（Gaussian 整数 ${states.length} 個${states.length > 24 ? "。先頭 24 個" : ""}）`, ["z", "N(z)"], states.slice(0, 24).map(z => [gText(z), gNorm(z)]));
    fs.forEach(([p, e], k) => {
      let why;
      if (p % 4n === 3n) {
        const scale = p ** BigInt(e / 2);
        states = states.map(z => [z[0] * scale, z[1] * scale]);
        why = `${p} は Z[i] でも素数なので、${p}^${e / 2} をそのまま掛けます。`;
      } else if (p === 2n) {
        let f = [1n, 0n];
        for (let i = 0; i < e; ++i) f = gMul(f, [1n, 1n]);
        states = states.map(z => gMul(z, f));
        why = `2 = −i(1 + i)² なので (1 + i)^${e} = ${gText(f)} を掛けます（単数倍の違いは最後に絶対値で消える）。`;
      } else {
        const g = primitiveRootOf(p).g, r = powmod(g, (p - 1n) / 4n, p), z = gGcd([p, 0n], [r, 1n]);
        const L = [[1n, 0n]], R = [[1n, 0n]];
        for (let i = 1; i <= e; ++i) { L.push(gMul(L[i - 1], z)); R.push(gMul(R[i - 1], [z[0], -z[1]])); }
        const next = [];
        for (const v of states) for (let i = 0; i <= e; ++i) next.push(gMul(gMul(v, L[i]), R[e - i]));
        states = next;
        why = `r = g^((p−1)/4) = ${r}（g = ${g} は原始根）は r² ≡ −1。π = gcd(${p}, ${r} + i) = ${gText(z)}（N(π) = ${p}）。各状態に π^i·π̄^(${e}−i) を掛けて ${e + 1} 通りに増やします。`;
      }
      emit(`p = ${p}^${e}`, why, {p, e, states: states.length}, [fsTable([k]), show()]);
    });
    const set = new Map();
    for (const [x0, y0] of states) { let x = abs(x0), y = abs(y0); if (x > y) [x, y] = [y, x]; set.set(`${x} ${y}`, [x, y]); }
    const pairs = [...set.values()].sort((u, v) => (u[0] < v[0] ? -1 : u[0] > v[0] ? 1 : u[1] < v[1] ? -1 : u[1] > v[1] ? 1 : 0));
    emit(`表し方は ${pairs.length} 通り`, "各状態 z = x + yi の |x|, |y| を小さい順にした組を集合に入れ、重複を除いて昇順に返します。", {count: pairs.length},
      [table("表し方 x ≤ y（x² + y² = n）", ["x", "y"], pairs), show()]);
    return {steps, answers: {}, result: {pairs: pairs.map(([x, y]) => `(${x}, ${y})`).join(" ")}, raw: pairs.map(([x, y]) => `${x} ${y}`).join(" | ")};
  }

  const MODELS = {segmented_sieve: segmentedSieve, euler_phi: multiplicative("phi"), mobius: multiplicative("mu"), prime_count: primeCount, quotient_enumeration: quotientEnumeration,
    floor_sum: floorSum, floor_sum_polynomial: floorSumPolynomial, mod_sum_polynomial: modSumPolynomial, min_mod_linear: minModLinear, continued_fraction: continuedFraction,
    pell_equation: pellEquation, gaussian_integer: gaussianInteger, sum_two_squares: sumTwoSquares};
  const api = {MODES: Object.keys(MODELS), helpers: {floorDiv, floorSumBig, floorMoments, gDivmod, gGcd}, run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    const out = MODELS[id](input || {});
    out.result = NTM.helpers.clone(out.result);
    return out;
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.NTArithmetic = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
