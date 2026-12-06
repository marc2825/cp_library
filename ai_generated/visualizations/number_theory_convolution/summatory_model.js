// 数論の畳み込み・総和（number_theory_convolution）のうち、商 floor(N/i) の表で数える図解と、乗法的関数の表・Dirichlet 逆元の教材用モデル。
// それぞれ number_theory_convolution/*.hpp の C++ と同じ手順・同じ順序で動かす（値は BigInt。商の並び、メモの共有、
// 素数を逆順にたどる篩、Stirling 数による冪和、例外の条件まで C++ に合わせる）。図のために N などの上限を小さくしている。
//
//   NTCSummatory.run(id, input) → {steps, answers, result, raw}（形は ../number_theory_basic/modular_model.js と同じ）
// 部品（入力の読み取り・記録・図の部品）は ../number_theory_basic/modular_model.js（NTModular.helpers）を使う。
(function (root) {
  "use strict";
  const NTM = typeof module !== "undefined" && module.exports ? require("../number_theory_basic/modular_model.js") : root.NTModular;
  const {clone, fail, thrown, big, bigs, readOps, recorder, strip, table, vars, isqrt} = NTM.helpers;
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const last = rows => (rows.length ? [rows.length - 1] : []);
  const QMAX = 3000n, SMALLMAX = 1000n;

  // ---- 商の表（QuotientPrefix）と商の列挙（for_each_quotient）---------------------------------
  // 商 floor(n/l) を l = 1 から（値は大きい順に）並べる。n = 0 は空
  function quotients(n) {
    const qs = [];
    for (let left = 1n; left <= n;) { const q = n / left, right = n / q; qs.push(q); if (right === n) break; left = right + 1n; }
    return qs;
  }
  // [l, r, q]（floor(n/i) = q となる i の区間）を l の小さい順に
  function blocks(n, from = 1n) {
    const out = [];
    for (let left = from; left <= n;) { const q = n / left, right = n / q; out.push([left, right, q]); left = right + 1n; }
    return out;
  }
  class Quotient {
    constructor(n, prefix) { this.n = n; this.root = isqrt(n); this.qs = quotients(n); this.data = new Map(this.qs.map(q => [q, prefix(q)])); }
    check(x) { if (!x || x > this.n || this.n / (this.n / x) !== x) thrown("invalid_argument", `${x} は floor(${this.n}/i) の形の正の値ではありません`); }
    sum(x) { if (!x) return 0n; this.check(x); return this.data.get(x); }
    set(x, v) { this.check(x); this.data.set(x, v); }
    total() { return this.sum(this.n); }
    copy() { const t = Object.create(Quotient.prototype); Object.assign(t, this, {qs: this.qs.slice(), data: new Map(this.data)}); return t; }
    raw() { return this.qs.map(q => `${q}:${this.data.get(q)}`).join(" "); }
  }
  // 商の表を帯で描く（左が大きい x）
  const quotientStrip = (title, t, {hot = [], states} = {}) => strip(title, t.qs.map(q => String(t.data.get(q))),
    {labels: t.qs.map(q => `x=${q}`), hot, states});
  function smallPrimes(n) {
    const composite = Array(Number(n) + 1).fill(false), out = [];
    for (let p = 2; p <= Number(n); ++p) if (!composite[p]) { out.push(BigInt(p)); for (let j = p * p; j <= Number(n); j += p) composite[j] = true; }
    return out;
  }
  // 篩（limit まで）：最小素因数・φ・μ
  function spfTable(limit) { const spf = Array(limit + 1).fill(0); for (let i = 2; i <= limit; ++i) if (!spf[i]) for (let j = i; j <= limit; j += i) if (!spf[j]) spf[j] = i; return spf; }
  function phiTable(limit) { const phi = range(0, limit + 1); for (let p = 2; p <= limit; ++p) if (phi[p] === p) for (let j = p; j <= limit; j += p) phi[j] -= phi[j] / p; return phi.map(BigInt); }
  function muTable(limit) {
    const mu = Array(limit + 1).fill(1), spf = spfTable(limit); if (limit >= 0) mu[0] = 0;
    for (let i = 2; i <= limit; ++i) { const p = spf[i], q = i / p; mu[i] = q % p === 0 ? 0 : -mu[q]; }
    return mu.map(BigInt);
  }

  // ---- 関数の選択肢 --------------------------------------------------------------------------
  // 商の表の prefix F(x) = Σ_{i≤x} f(i)
  const PREFIX = {
    one: {name: "1（定数関数）", f: "1", F: x => x},
    id: {name: "id（f(i) = i）", f: "i", F: x => x * (x + 1n) / 2n},
    square: {name: "id²（f(i) = i²）", f: "i²", F: x => x * (x + 1n) * (2n * x + 1n) / 6n},
    epsilon: {name: "ε（f(1) = 1、ほかは 0）", f: "ε", F: x => (x ? 1n : 0n)},
    mobius: {name: "μ（Möbius 関数）", f: "μ", F: null},
    double: {name: "2（定数 2。f(1) = 2 は単数でない）", f: "2", F: x => 2n * x},
  };
  function prefixFunction(kind, n) {
    const def = PREFIX[kind];
    if (!def) fail("関数は one / id / square / epsilon / mobius / double のどれかにしてください。");
    if (def.F) return def.F;
    const mu = muTable(Number(n)), M = [0n];
    for (let i = 1; i <= Number(n); ++i) M.push(M[i - 1] + mu[i]);
    return x => M[Number(x)];
  }
  // 乗法的関数：素数での値の多項式の係数（min25_sieve の prime_coefficients）と f(p^e)
  const MULT = {
    phi: {name: "φ（Euler 関数）", coeffs: [-1n, 1n], pp: (p, e, pw) => pw / p * (p - 1n), text: "f(p) = p − 1、f(p^e) = p^e − p^(e−1)"},
    tau: {name: "τ（約数の個数）", coeffs: [2n], pp: (p, e) => BigInt(e + 1), text: "f(p) = 2、f(p^e) = e + 1"},
    sigma: {name: "σ（約数の和）", coeffs: [1n, 1n], pp: (p, e) => { let s = 0n, t = 1n; for (let i = 0; i <= e; ++i, t *= p) s += t; return s; }, text: "f(p) = 1 + p、f(p^e) = 1 + p + … + p^e"},
    mu: {name: "μ（Möbius 関数）", coeffs: [-1n], pp: (p, e) => (e === 1 ? -1n : 0n), text: "f(p) = −1、f(p^e) = 0（e ≥ 2）"},
    id: {name: "id（f(n) = n）", coeffs: [0n, 1n], pp: (p, e, pw) => pw, text: "f(p) = p、f(p^e) = p^e"},
    one: {name: "1（定数関数）", coeffs: [1n], pp: () => 1n, text: "f(p) = 1、f(p^e) = 1"},
  };
  function multiplicative(kind) { const def = MULT[kind]; if (!def) fail("関数は phi / tau / sigma / mu / id / one のどれかにしてください。"); return def; }

  // ---- divisor_count_sum：Σ_{i≤n} floor(n/i) ---------------------------------------------------
  function divisorCountSum(input) {
    const n = big(input, "n", 0n, QMAX, "n"), {steps, emit} = recorder(), rows = [];
    let result = 0n;
    emit(`divisor_count_sum(${n})`, "Σ_{k≤n} τ(k) は「i が k を割る組 (i, k)」の個数なので、i ごとに倍数の個数 floor(n/i) を足したものと同じです。floor(n/i) は O(√n) 種類しかないので、同じ値の i をまとめて足します。",
      {n, result}, [vars("初期値", [["n", n], ["result", 0]])]);
    for (const [l, r, q] of blocks(n)) {
      result += (r - l + 1n) * q;
      rows.push([`[${l}, ${r}]`, q, r - l + 1n, (r - l + 1n) * q, result]);
      emit(`i ∈ [${l}, ${r}]：floor(n/i) = ${q}`, `この区間の ${r - l + 1n} 個の i はどれも floor(n/i) = ${q} なので、(${r} − ${l} + 1) × ${q} = ${(r - l + 1n) * q} を一度に足します。次の区間は ${r + 1n} からです。`,
        {l, r, q, result}, [table("商の区間（for_each_quotient）", ["i の区間", "q = floor(n/i)", "個数", "足す値", "result"], rows, {hot: last(rows)})]);
    }
    emit("結果", `区間は ${rows.length} 個でした。答えは ${result} です（C++ は 128 ビット整数で返します）。`, {result},
      [table("商の区間（for_each_quotient）", ["i の区間", "q = floor(n/i)", "個数", "足す値", "result"], rows)]);
    return {steps, answers: {}, result: {result: String(result)}, raw: String(result)};
  }

  // ---- SummatoryTotient / MertensFunction（メモつきの再帰。複数の問い合わせでメモを共有）---------------
  function memoSum(input, kind) {
    const totient = kind === "totient";
    const P = big(input, "precompute", -(1n << 31n), QMAX, "precompute");
    if (P < 1n) thrown("invalid_argument", totient ? "precompute は正にしてください（positive totient precomputation required）" : "precompute は正にしてください（positive Mertens precomputation required）");
    const ops = readOps(input, {query: 1}, 8, QMAX, "n"), {steps, emit} = recorder(), answers = {};
    const base = totient ? phiTable(Number(P)) : muTable(Number(P)), prefix = [0n];
    for (let i = 1; i <= Number(P); ++i) prefix.push(prefix[i - 1] + base[i]);
    const memo = new Map(), name = totient ? "Φ" : "M", order = [];
    const head = totient ? x => (x * (x + 1n) / 2n) : () => 1n;
    const memoPanel = hot => table(`メモ（${memo.size} 個。計算した順）`, ["n", `${name}(n)`], order.map(x => [x, memo.get(x)]), {hot: order.includes(hot) ? [order.indexOf(hot)] : [], empty: "まだ空です。"});
    const prefixPanel = () => strip(`前計算した ${name}(0..${P})（篩で求めた ${totient ? "φ" : "μ"} の累積和）`, prefix.slice(0, 41).map(String), {labels: prefix.slice(0, 41).map((_, i) => i)});
    emit(`${totient ? "SummatoryTotient" : "MertensFunction"}(${P})`, `${totient ? "φ" : "μ"} を ${P} まで篩い、累積和の表を作ります。n ≤ ${P} の問い合わせは表を引くだけです。`
      + (P > 40n ? "（帯は先頭 41 個）" : ""), {precompute: P}, [prefixPanel(), memoPanel()]);
    let k = -1;
    function value(n) {
      if (n < BigInt(prefix.length)) return prefix[Number(n)];
      if (memo.has(n)) return memo.get(n);
      let result = head(n);
      const rows = [];
      for (const [l0, r, q] of blocks(n)) {
        const l = l0 === 1n ? 2n : l0;
        if (l > r) continue;
        const sub = value(q), from = q < BigInt(prefix.length) ? "表" : "メモ";
        result -= (r - l + 1n) * sub;
        rows.push([`[${l}, ${r}]`, q, sub, from, (r - l + 1n) * sub]);
      }
      memo.set(n, result); order.push(n);
      emit(`${name}(${n}) = ${result}`, totient
        ? `Σ_{d≤n} φ(d)·floor(n/d) = n(n+1)/2 を、商 q = floor(n/d) でまとめて Φ(n) = n(n+1)/2 − Σ_{d≥2} Φ(floor(n/d)) とします。右辺の Φ は先に（再帰で）求めてメモしてあります。`
        : `Σ_{d≤n} M(floor(n/d)) = 1 から M(n) = 1 − Σ_{d≥2} M(floor(n/d)) とします。右辺の M は先に（再帰で）求めてメモしてあります。`,
        {n, result}, [table(`${name}(${n}) = ${head(n)} − Σ（区間の長さ × ${name}(q)）`, ["d の区間", "q = floor(n/d)", `${name}(q)`, "どこから", "引く値"], rows), memoPanel(n)], k);
      return result;
    }
    ops.forEach(([, n], i) => {
      k = i;
      const before = memo.size, from = n < BigInt(prefix.length) ? "table" : memo.has(n) ? "memo" : "new", v = value(n);
      answers[i] = String(v);
      emit(`query(${n}) = ${v}`, from === "table" ? `n = ${n} ≤ ${P} なので、前計算の表から返します。` : from === "memo" ? "前の問い合わせで計算したメモから返します。再計算はしません。"
        : `メモが ${memo.size - before} 個増えました。計算した値は次の問い合わせでも使います。`, {n, value: v, memo_size: memo.size}, [memoPanel(n)], i);
    });
    const values = ops.map((_, i) => answers[i]);
    return {steps, answers, result: {memo_size: memo.size}, raw: `${values.join(" ")} | ${memo.size}`};
  }

  // ---- PrimeCounting（Lucy DP）--------------------------------------------------------------
  function primeCounting(input) {
    const n = big(input, "n", 0n, QMAX, "N"), ops = readOps(input, {count_quotient: 1}, 8, QMAX, "x"), {steps, emit} = recorder(), answers = {};
    const root = isqrt(n), values = quotients(n), counts = values.map(q => q - 1n), index = new Map(values.map((q, i) => [q, i]));
    const cnt = x => counts[index.get(x)];
    const panel = (hot = [], changed = []) => strip("S(x)：x 以下で、まだ消えていない 2 以上の数の個数", counts.map(String),
      {labels: values.map(q => `x=${q}`), hot, states: counts.map((_, i) => (changed.includes(i) ? "changed" : ""))});
    emit(`PrimeCounting(${n})`, `N の商 x = floor(N/i)（${values.length} 個）ごとに S(x) = x − 1（2〜x の個数）から始めます。√N = ${root} 以下の素数 p で、最小素因数が p の合成数を順に消していきます。`, {n, root}, [panel()]);
    for (let p = 2n; p <= root; ++p) {
      const before = cnt(p - 1n);
      if (cnt(p) === before) continue;
      const changed = [];
      for (let i = 0; i < values.length && values[i] >= p * p; ++i) { counts[i] -= cnt(values[i] / p) - before; changed.push(i); }
      emit(`素数 p = ${p} で消す`, `S(p) ≠ S(p − 1) なので p は素数です。x ≥ p² の商ごとに、S(x) −= S(floor(x/p)) − S(p − 1)（最小素因数が p の合成数の個数）とします。x は大きい順に更新するので、右辺の S(floor(x/p)) はまだ p より前の段の値です。`,
        {p, before}, [panel(changed, changed)], -1);
    }
    const count = n ? counts[0] : 0n;
    emit(`count() = ${count}`, "すべての素数で消し終わると、S(x) は x 以下の素数の個数 π(x) です。count() は π(N) です。", {count}, [panel(n ? [0] : [])], -1);
    const out = [String(count)];
    ops.forEach(([, x], k) => {
      let v = 0n;
      if (x) { if (x > n || n / (n / x) !== x) thrown("invalid_argument", `${k + 1} 番目の count_quotient(${x}) の ${x} は floor(N/i) の形ではありません`); v = cnt(x); }
      answers[k] = String(v); out.push(String(v));
      emit(`count_quotient(${x}) = ${v}`, x ? `x = ${x} は N の商なので、表の π(${x}) を返します。` : "0 には 0 を返します。", {x, value: v}, [panel(x ? [index.get(x)] : [])], k);
    });
    return {steps, answers, result: {count: String(count)}, raw: out.join(" ")};
  }

  // ---- multiplicative_function_sums：SPF から乗法的関数の表と累積和 ---------------------------------
  function multiplicativeFunctionSum(input) {
    const limit = Number(big(input, "limit", -(1n << 31n), 60n, "limit")), def = multiplicative(input.kind);
    if (limit < 0) thrown("invalid_argument", "limit が負です（SmallestPrimeFactor が拒否します）");
    const {steps, emit} = recorder(), spf = spfTable(limit), values = Array(limit + 1).fill(0n), prefix = Array(limit + 1).fill(0n);
    const exponent = Array(limit + 1).fill(0), power = Array(limit + 1).fill(1n);
    if (limit) values[1] = 1n;
    const panel = (hot = []) => strip(`f(i)（${def.name}）`, values.map(String), {labels: values.map((_, i) => i), hot});
    emit(`multiplicative_function_sums(${limit}, ${input.kind})`, `${def.text}。SPF（最小素因数）の表で i = p^e·m（m は p で割れない）に分け、f(i) = f(m)·f(p^e) で小さい i から埋めます。f(1) = 1。`,
      {limit}, [panel(limit >= 1 ? [1] : [])]);
    for (let i = 2; i <= limit; ++i) {
      const p = spf[i], q = i / p;
      if (q % p === 0) { exponent[i] = exponent[q] + 1; power[i] = power[q] * BigInt(p); } else { exponent[i] = 1; power[i] = BigInt(p); }
      const m = i / Number(power[i]), fp = def.pp(BigInt(p), exponent[i], power[i]);
      values[i] = values[m] * fp;
      emit(`i = ${i} = ${p}^${exponent[i]} × ${m}`, `最小素因数 p = ${p}、i/p = ${q} が p で${q % p === 0 ? "割れるので指数を 1 増やし" : "割れないので指数は 1 で"}、p^e = ${power[i]}。f(${i}) = f(${m}) × f(${power[i]}) = ${values[m]} × ${fp} = ${values[i]}。`,
        {i, p, e: exponent[i], power: power[i], value: values[i]}, [panel([m, i].filter((x, j, a) => a.indexOf(x) === j))]);
    }
    for (let i = 1; i <= limit; ++i) prefix[i] = prefix[i - 1] + values[i];
    emit("累積和", `prefix[i] = f(1) + … + f(i) を作ります。prefix[${limit}] = ${prefix[limit]}。`, {total: prefix[limit]},
      [panel(), strip("prefix[i]", prefix.map(String), {labels: prefix.map((_, i) => i), hot: [limit]})]);
    return {steps, answers: {}, result: {total: String(prefix[limit])}, raw: `${values.join(" ")} | ${prefix.join(" ")}`};
  }

  // ---- square_free_count：Σ μ(i)·floor(n/i²) --------------------------------------------------
  function squareFreeCount(input) {
    const n = big(input, "n", 0n, 3600n, "n"), root = isqrt(n), mu = muTable(Number(root)), {steps, emit} = recorder(), rows = [];
    let result = 0n;
    emit(`square_free_count(${n})`, `平方因子を持たない数は、包除原理で Σ_{i ≤ √n} μ(i)·floor(n/i²) 個です（i² の倍数を μ の符号で足し引き）。μ を √n = ${root} まで篩います。`,
      {n, root}, [strip(`μ(i)（i = 0〜${root}）`, mu.map(String), {labels: mu.map((_, i) => i)})]);
    for (let i = 1n; i <= root; ++i) {
      const m = mu[Number(i)], term = m * (n / (i * i));
      result += term;
      rows.push([i, m, n / (i * i), term, result]);
      emit(`i = ${i}：μ = ${m}`, m ? `${i}² = ${i * i} の倍数 ${n / (i * i)} 個を ${m > 0n ? "足します" : "引きます"}。` : `${i} は平方因子を持つので μ(${i}) = 0、何もしません。`,
        {i, mu: m, result}, [table("包除の項", ["i", "μ(i)", "floor(n/i²)", "μ·floor", "result"], rows.slice(-20), {hot: [Math.min(rows.length, 20) - 1]})]);
    }
    emit("結果", `${n} 以下で平方因子を持たない正の整数は ${result} 個です。`, {result}, [table("包除の項（全部）", ["i", "μ(i)", "floor(n/i²)", "μ·floor", "result"], rows)]);
    return {steps, answers: {}, result: {result: String(result)}, raw: String(result)};
  }

  // ---- dirichlet_prefix_product：双曲線法で、商ごとに (f*g) の累積和 --------------------------------
  function dirichletPrefixProduct(input) {
    const n = big(input, "n", 0n, SMALLMAX, "N"), fk = input.f, gk = input.g;
    const F = new Quotient(n, prefixFunction(fk, n)), G = new Quotient(n, prefixFunction(gk, n)), {steps, emit} = recorder();
    const H = new Quotient(n, () => 0n), done = [];
    const sv = (t, x) => t.sum(x);
    emit(`dirichlet_prefix_product(F, G)（N = ${n}）`, `F(x) = Σ_{i≤x} f(i)（f = ${PREFIX[fk].f}）、G(x) = Σ g(i)（g = ${PREFIX[gk].f}）を、N の商 x = floor(N/j) だけで持ちます（${F.qs.length} 個）。H(x) = Σ_{ij≤x} f(i)g(j) を、双曲線 ij ≤ x の i ≤ √x と j ≤ √x の部分に分けて求めます。`,
      {n}, [quotientStrip("F(x)", F), quotientStrip("G(x)", G)]);
    for (const x of F.qs) {
      const r = isqrt(x), rows = [];
      let result = 0n;
      for (let i = 1n; i <= r; ++i) {
        const f = sv(F, i) - sv(F, i - 1n), g = sv(G, i) - sv(G, i - 1n), a = f * sv(G, x / i), b = g * sv(F, x / i);
        result += a + b;
        rows.push([i, f, sv(G, x / i), g, sv(F, x / i), a + b]);
      }
      const corr = sv(F, r) * sv(G, r);
      result -= corr;
      H.data.set(x, result); done.push(x);
      emit(`H(${x}) = ${result}`, `i ≤ √x = ${r} について f(i)·G(x/i) と g(i)·F(x/i) を足すと、i も j も √x 以下の組を 2 回数えるので、F(${r})·G(${r}) = ${corr} を引きます。`,
        {x, root: r, result}, [table(`H(${x}) の内訳（i = 1〜${r}）`, ["i", "f(i)", "G(x/i)", "g(i)", "F(x/i)", "足す値"], rows),
          quotientStrip("H(x)（求めた所まで）", H, {hot: [H.qs.indexOf(x)], states: H.qs.map(q => (done.includes(q) ? (q === x ? "changed" : "") : "pending"))})]);
    }
    emit("結果", n ? `H(N) = H(${n}) = ${H.total()} です。表のどの x でも H(x) を引けます。` : "N = 0 なので表は空です。", {total: n ? H.total() : 0n}, [quotientStrip("H(x)", H)]);
    return {steps, answers: {}, result: {total: String(n ? H.total() : 0n)}, raw: H.raw()};
  }

  // ---- dirichlet_inverse（配列）と dirichlet_prefix_inverse（商の表）------------------------------------
  const unitOf = x => (x === 1n ? 1n : x === -1n ? -1n : null);   // 整数の単数は ±1
  function dirichletInverse(input) {
    const f = [0n, ...bigs(input, "f", 30, -(10n ** 18n), 10n ** 18n, "f")], {steps, emit} = recorder(), size = f.length;
    const result = Array(size).fill(0n);
    const panel = (hot = [], changed = []) => strip("result（g = f の逆元）", result.slice(1).map(String), {labels: range(1, size), hot: hot.map(i => i - 1), states: range(1, size).map(i => (changed.includes(i) ? "changed" : ""))});
    const fPanel = () => strip("f", f.slice(1).map(String), {labels: range(1, size)});
    emit(`dirichlet_inverse(f)（長さ ${size - 1}）`, "f * g = ε（ε(1) = 1、ほかは 0）となる g を求めます。g(1) = 1/f(1) で、n ≥ 2 では Σ_{d|n} f(d)·g(n/d) = 0 から g(n) を決めます。整数では f(1) = ±1 のときだけ逆元があります。",
      {}, [fPanel(), panel()]);
    if (size <= 1) {
      emit("空の入力", "長さ 0 なので、何もせず空の列を返します。", {}, [fPanel(), panel()]);
      return {steps, answers: {}, result: {inverse: "（空）"}, raw: ""};
    }
    const unit = unitOf(f[1]);
    if (unit === null) {
      emit("逆元なし（nullopt）", `f(1) = ${f[1]} は整数の単数（±1）ではないので、inverse(f(1)) が nullopt を返し、dirichlet_inverse も nullopt です。`, {f1: f[1]}, [fPanel(), panel()]);
      return {steps, answers: {}, result: {inverse: "nullopt"}, raw: "nullopt"};
    }
    result[1] = 1n;
    for (let i = 1; i < size; ++i) {
      result[i] = result[i] * unit;
      const changed = [];
      for (let j = 2; j <= Math.floor((size - 1) / i); ++j) { result[i * j] -= result[i] * f[j]; changed.push(i * j); }
      emit(`g(${i}) = ${result[i]} が確定`, `g(${i}) にはそれまでに −Σ f(d)·g(${i}/d)（d ≥ 2）が集まっているので、1/f(1) = ${unit} を掛けて確定します。`
        + (changed.length ? `確定した g(${i}) を使い、倍数 ${changed.join(", ")} へ −g(${i})·f(j) を配ります。` : "倍数は上限を超えるので配る先はありません。"),
        {i, value: result[i]}, [fPanel(), panel([i], changed)]);
    }
    emit("結果", "すべての g(n) が確定しました。f と g の Dirichlet 積は ε です。", {}, [fPanel(), panel()]);
    return {steps, answers: {}, result: {inverse: result.slice(1).join(" ")}, raw: result.slice(1).join(" ")};
  }
  function dirichletPrefixInverse(input) {
    const n = big(input, "n", 0n, SMALLMAX, "N"), fk = input.f, F = new Quotient(n, prefixFunction(fk, n)), {steps, emit} = recorder();
    const R = new Quotient(n, () => 0n), done = [];
    emit(`dirichlet_prefix_inverse(F)（N = ${n}）`, `F(x) = Σ_{i≤x} f(i)（f = ${PREFIX[fk].f}）の表から、逆元 g の累積和 R(x) = Σ_{i≤x} g(i) を、N の商 x ごとに求めます。Σ_{i≤x} f(i)·R(x/i) = 1 を R(x) について解きます。`,
      {n}, [quotientStrip("F(x)", F)]);
    if (!n) {
      emit("N = 0", "表は空なので、何もせず空の表を返します。", {}, [quotientStrip("R(x)", R)]);
      return {steps, answers: {}, result: {total: "0"}, raw: ""};
    }
    const unit = unitOf(F.sum(1n));
    if (unit === null) {
      emit("逆元なし（nullopt）", `f(1) = F(1) = ${F.sum(1n)} は ±1 ではないので nullopt です。`, {f1: F.sum(1n)}, [quotientStrip("F(x)", F)]);
      return {steps, answers: {}, result: {total: "nullopt"}, raw: "nullopt"};
    }
    for (const x of F.qs.slice().reverse()) {
      let value = 1n;
      const rows = [];
      for (const [l, r, q] of blocks(x, 2n)) {
        const fs = F.sum(r) - F.sum(l - 1n), term = fs * R.sum(q);
        value -= term;
        rows.push([`[${l}, ${r}]`, fs, q, R.sum(q), term]);
      }
      R.set(x, value * unit); done.push(x);
      emit(`R(${x}) = ${R.sum(x)}`, `R(x) = (1 − Σ_{i≥2} f(i)·R(x/i)) / f(1)。i を floor(x/i) が同じ区間にまとめると、f の区間和 F(r) − F(l − 1) と、小さい x で求めた R(floor(x/i)) の積になります。小さい x から順に求めます。`,
        {x, result: R.sum(x)}, [table(`R(${x}) の内訳（i ≥ 2 の区間）`, ["i の区間", "F(r) − F(l−1)", "q = floor(x/i)", "R(q)", "引く値"], rows, {empty: "i ≥ 2 の区間はありません（x = 1）。"}),
          quotientStrip("R(x)（求めた所まで）", R, {hot: [R.qs.indexOf(x)], states: R.qs.map(q => (done.includes(q) ? (q === x ? "changed" : "") : "pending"))})]);
    }
    emit("結果", `R(N) = R(${n}) = ${R.total()} です。`, {total: R.total()}, [quotientStrip("R(x)", R)]);
    return {steps, answers: {}, result: {total: String(R.total())}, raw: R.raw()};
  }

  // ---- prime_sum_sieve：完全乗法的な h の素数での和（Lucy DP の一般化）-------------------------------
  const WEIGHT = {
    0: {name: "素数の個数（h = 1）", prefix: x => x, h: () => 1n, text: "h(p) = 1"},
    1: {name: "素数の和（h(p) = p）", prefix: x => x * (x + 1n) / 2n, h: p => p, text: "h(p) = p"},
    2: {name: "素数の 2 乗の和（h(p) = p²）", prefix: x => x * (x + 1n) * (2n * x + 1n) / 6n, h: p => p * p, text: "h(p) = p²"},
  };
  // 篩の本体。emitPrime(p, changed, table) を素数ごとに呼ぶ
  function primeSumSieve(n, prefix, weight, emitPrime) {
    const t = new Quotient(n, x => prefix(x) - 1n);
    for (const p of smallPrimes(t.root)) {
      const before = t.sum(p - 1n), w = weight(p), changed = [];
      for (const x of t.qs) { if (x < p * p) break; t.set(x, t.sum(x) - w * (t.sum(x / p) - before)); changed.push(t.qs.indexOf(x)); }
      if (emitPrime) emitPrime(p, w, before, changed, t);
    }
    return t;
  }
  function primeSum(input) {
    const n = big(input, "n", 0n, QMAX, "N"), wk = String(input.weight), def = WEIGHT[wk], {steps, emit} = recorder();
    if (!def) fail("重みは 0（個数）・1（和）・2（2 乗の和）のどれかにしてください。");
    const init = new Quotient(n, x => def.prefix(x) - 1n);
    emit(`prime_sum_sieve（N = ${n}、${def.text}）`, `N の商 x ごとに S(x) = Σ_{2≤i≤x} h(i) から始めます（h は完全乗法的、prefix(x) − 1）。√N = ${init.root} 以下の素数 p ごとに、最小素因数が p の合成数の分を引いていきます。`,
      {n}, [quotientStrip("S(x)", init)]);
    const t = primeSumSieve(n, def.prefix, def.h, (p, w, before, changed, tbl) => {
      emit(`素数 p = ${p}`, `x ≥ p² の商ごとに S(x) −= h(p)·(S(floor(x/p)) − S(p − 1))。h(p) = ${w}、S(p − 1) = ${before}（p 未満の素数の分）。x は大きい順に更新するので、S(floor(x/p)) はまだ前の段の値です。`,
        {p, weight: w, before}, [quotientStrip("S(x)", tbl, {hot: changed, states: tbl.qs.map((_, i) => (changed.includes(i) ? "changed" : ""))})]);
    });
    emit("結果", `S(x) は x 以下の素数 p についての Σ h(p) になりました。S(N) = ${n ? t.total() : 0n}。`, {total: n ? t.total() : 0n}, [quotientStrip("S(x)", t)]);
    return {steps, answers: {}, result: {total: String(n ? t.total() : 0n)}, raw: t.raw()};
  }

  // ---- min25_sieve と multiplicative_summatory ----------------------------------------------
  // 冪和 Σ_{i≤n} i^d を、Stirling 数と二項係数で（C++ の power_prefix）
  function powerPrefix(n, stirlingFactorial) {
    let choose = 1n, result = 0n;
    for (let j = 0; j < stirlingFactorial.length; ++j) { choose = choose * (n + 1n - BigInt(j)) / BigInt(j + 1); result += stirlingFactorial[j] * choose; }
    if (stirlingFactorial.length === 1) --result;
    return result;
  }
  // polynomial_prime_sum_table。onDegree(degree, factorialStirling, table, coefficient) と onPrime を呼ぶ
  function polynomialPrimeSum(n, coeffs, hooks = {}) {
    const result = new Quotient(n, () => 0n);
    let stirling = [1n];
    coeffs.forEach((c, degree) => {
      const fs = stirling.map((s, j) => { let f = 1n; for (let i = 2; i <= j; ++i) f *= BigInt(i); return s * f; });
      if (hooks.onDegreeStart) hooks.onDegreeStart(degree, fs, new Quotient(n, x => powerPrefix(x, fs) - 1n));
      const t = primeSumSieve(n, x => powerPrefix(x, fs), p => p ** BigInt(degree), hooks.onPrime ? (...a) => hooks.onPrime(degree, ...a) : null);
      for (const x of result.qs) result.set(x, result.sum(x) + c * t.sum(x));
      if (hooks.onDegreeEnd) hooks.onDegreeEnd(degree, c, t, result);
      const next = Array(stirling.length + 1).fill(0n);
      for (let j = 1; j < next.length; ++j) next[j] = stirling[j - 1] + (j < stirling.length ? BigInt(j) * stirling[j] : 0n);
      stirling = next;
    });
    return result;
  }
  // multiplicative_summatory_table。onPrime(p, before, changed, rows, table) を素数ごとに（大きい素数から）呼ぶ
  function summatory(primePrefix, pp, onPrime) {
    const result = primePrefix.copy();
    const primes = smallPrimes(result.root).reverse();
    for (const p of primes) {
      const before = primePrefix.sum(p), changed = [], rows = [];
      for (const x of result.qs) {
        if (x < p * p) break;
        let value = result.sum(x), power = p, e = 1;
        const parts = [];
        while (power <= x / p) {
          const contribution = pp(p, e, power) * (result.sum(x / power) - before);
          value += contribution;
          parts.push(`f(${p}^${e})·(${result.sum(x / power)} − ${before})`);
          power *= p; ++e;
          value += pp(p, e, power);
          parts.push(`f(${p}^${e})`);
        }
        rows.push([x, result.sum(x), parts.join(" + "), value]);
        result.set(x, value); changed.push(result.qs.indexOf(x));
      }
      if (onPrime) onPrime(p, before, changed, rows, result);
    }
    for (const x of result.qs) result.set(x, result.sum(x) + 1n);
    return result;
  }
  function min25(input) {
    const n = big(input, "n", 0n, QMAX, "N"), def = multiplicative(input.kind), {steps, emit} = recorder();
    emit(`min25_sieve（N = ${n}、${def.name}）`, `${def.text}。前半で素数 p ≤ x についての Σ f(p) を、f(p) の多項式 ${def.coeffs.map((c, d) => `${c}·p^${d}`).join(" + ")} の次数ごとに求め（Lucy DP の一般化）、後半で大きい素数から順に合成数の分を足し戻します。`,
      {n}, [vars("係数（prime_coefficients）", def.coeffs.map((c, d) => [`p^${d}`, c]))]);
    const primePrefix = polynomialPrimeSum(n, def.coeffs, {
      onDegreeStart: (d, fs, init) => emit(`次数 ${d}：Σ i^${d} から始める`, `Σ_{i≤x} i^${d} を Stirling 数と二項係数で求め（Σ_j S(${d}, j)·j!·C(x+1, j+1)）、1 を引いた値から篩います。係数は ${fs.join(", ")}。`,
        {degree: d}, [quotientStrip(`S_${d}(x) の初期値`, init)]),
      onPrime: (d, p, w, before, changed, t) => emit(`次数 ${d}、素数 p = ${p}`, `x ≥ p² の商ごとに S_${d}(x) −= p^${d}·(S_${d}(x/p) − S_${d}(p − 1))。`,
        {degree: d, p, before}, [quotientStrip(`S_${d}(x)`, t, {hot: changed, states: t.qs.map((_, i) => (changed.includes(i) ? "changed" : ""))})]),
      onDegreeEnd: (d, c, t, acc) => emit(`次数 ${d} を係数 ${c} 倍して足す`, `S_${d}(x) は x 以下の素数 p の Σ p^${d} です。× ${c} を足すと、ここまでの Σ_{p≤x} f(p) になります。`,
        {degree: d, coefficient: c}, [quotientStrip("Σ_{p≤x} f(p)", acc)]),
    });
    const t = summatory(primePrefix, def.pp, (p, before, changed, rows, tbl) => emit(`素数 p = ${p} の合成数を足す`, `大きい素数から順に、最小素因数が p の数の f を足し戻します。x ≥ p² の商ごとに、f(p^e)·(T(x/p^e) − Σ_{q≤p} f(q)) と f(p^(e+1)) を足します（Σ_{q≤p} f(q) = ${before}）。`,
      {p, before}, [table(`p = ${p} で変わる x`, ["x", "前", "足す項", "後"], rows), quotientStrip("T(x)", tbl, {hot: changed, states: tbl.qs.map((_, i) => (changed.includes(i) ? "changed" : ""))})]));
    emit("最後に f(1) = 1 を足す", `T(x) は 2 以上の数の f の和なので、全体に 1 を足して Σ_{i≤x} f(i) にします。Σ_{i≤${n}} f(i) = ${n ? t.total() : 0n}。`, {total: n ? t.total() : 0n}, [quotientStrip("Σ_{i≤x} f(i)", t)]);
    return {steps, answers: {}, result: {total: String(n ? t.total() : 0n)}, raw: t.raw()};
  }
  function multiplicativeSummatory(input) {
    const n = big(input, "n", 0n, QMAX, "N"), def = multiplicative(input.kind), {steps, emit} = recorder();
    const primePrefix = polynomialPrimeSum(n, def.coeffs);
    emit(`multiplicative_summatory（N = ${n}、${def.name}）`, `${def.text}。素数での和 P(x) = Σ_{p≤x} f(p) の表（min25_sieve の前半や prime_sum_sieve で作る）を受け取り、大きい素数から順に、最小素因数が p の合成数の分を足し戻します。`,
      {n}, [quotientStrip("P(x) = Σ_{p≤x} f(p)（受け取る表）", primePrefix)]);
    const t = summatory(primePrefix, def.pp, (p, before, changed, rows, tbl) => emit(`素数 p = ${p}`, `x ≥ p² の商を大きい順に見て、f(p^e)·(T(x/p^e) − P(${p})) と f(p^(e+1)) を足します（P(${p}) = ${before}）。x/p^e は x より小さく、この段ではまだ更新していないので、p より大きい素数だけを使った値です。`,
      {p, before}, [table(`p = ${p} で変わる x`, ["x", "前", "足す項", "後"], rows), quotientStrip("T(x)", tbl, {hot: changed, states: tbl.qs.map((_, i) => (changed.includes(i) ? "changed" : ""))})]));
    emit("最後に f(1) = 1 を足す", `全体に 1 を足すと Σ_{i≤x} f(i) です。合計 Σ_{i≤${n}} f(i) = ${n ? t.total() : 0n}（multiplicative_summatory の戻り値）。`, {total: n ? t.total() : 0n}, [quotientStrip("Σ_{i≤x} f(i)", t)]);
    return {steps, answers: {}, result: {total: String(n ? t.total() : 0n)}, raw: t.raw()};
  }

  const MODELS = {
    divisor_count_sum: divisorCountSum, summatory_totient: input => memoSum(input, "totient"), mertens: input => memoSum(input, "mertens"),
    prime_counting: primeCounting, multiplicative_function_sum: multiplicativeFunctionSum, square_free_counting: squareFreeCount,
    dirichlet_prefix_product: dirichletPrefixProduct, dirichlet_inverse: dirichletInverse, dirichlet_prefix_inverse: dirichletPrefixInverse,
    prime_sum: primeSum, min25_sieve: min25, multiplicative_summatory: multiplicativeSummatory,
  };
  const api = {MODES: Object.keys(MODELS), PREFIX, MULT, WEIGHT, run(id, input) {
    const model = MODELS[id];
    if (!model) fail(`未対応の図解です：${id}`);
    const out = model(input);
    out.result = clone(out.result);
    return out;
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  root.NTCSummatory = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
