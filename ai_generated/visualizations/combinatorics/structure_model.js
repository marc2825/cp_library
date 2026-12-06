// 組合せ論（combinatorics）のうち、number_theory_extensions・b_12_15・combinatorics_extensions から移した「素数・素冪を法とする計算と
// Young 図形・RSK・単調列」の 9 件の教材用モデル。描画から独立し、ブラウザと Node.js の両方で検証する。
// それぞれ combinatorics/*.hpp の C++ と同じ式・同じ順序・同じ例外の条件で動かす（値は BigInt で持つ）。
// C++ が多項式の多点評価（大きな階乗）や NTT（単調列の通路）で速くしているところは、同じ値を素朴な計算で求め、
// そのことを各図解の「図で省略していること」に書く。部品は number_theory_basic/modular_model.js（NTModular.helpers）を使う。
//
//   CombStructure.run(id, input) → {steps, answers, result, raw}（形は NTModular と同じ）
(function (root) {
  "use strict";
  const NTM = typeof module !== "undefined" && module.exports ? require("../number_theory_basic/modular_model.js") : root.NTModular;
  const {clone, fail, thrown, big, bigs, recorder, strip, table, grid, vars, last, nmod, powmod, isPrime, modInverse, I32_MIN, I32_MAX, I64_MIN, I64_MAX, U64_MAX} = NTM.helpers;
  const P998 = 998244353n;
  const S = x => String(x);
  const join = xs => xs.map(S).join(" ");
  const rows = t => t.map(join).join(" / ");
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const min = (a, b) => (a < b ? a : b), max = (a, b) => (a > b ? a : b);
  // 長い列は先頭と末尾だけ見せる
  function clip(values, head = 16, tail = 4) {
    if (values.length <= head + tail + 1) return {values: values.map(S), labels: values.map((_, i) => S(i))};
    return {values: [...values.slice(0, head).map(S), "…", ...values.slice(-tail).map(S)],
      labels: [...range(0, head).map(S), "", ...range(values.length - tail, values.length).map(S)]};
  }
  // 長い行は hot のまわり 21 個だけ見せる
  function around(title, values, hot) {
    if (values.length <= 21) return strip(title, values.map(S), {labels: values.map((_, i) => S(i)), hot: hot.filter(h => h >= 0 && h < values.length)});
    const lo = Math.max(0, Math.min((hot.length ? hot[0] : 0) - 10, values.length - 21)), idx = range(lo, lo + 21);
    return strip(`${title}（${lo}〜${lo + 20} 番目）`, idx.map(i => S(values[i])), {labels: idx.map(S), hot: hot.map(h => h - lo).filter(h => h >= 0 && h < 21)});
  }
  const clipped = (title, values, opts = {}) => { const c = clip(values); return strip(title, c.values, {labels: c.labels.map(l => (opts.prefix && l ? `${opts.prefix}${l}` : l)), hot: opts.hot}); };

  // ---- 素冪を法とする二項係数（prime_power_binomial.hpp）-----------------------------------------
  const BUDGET = 2000000n;
  // 2·10^6 未満の素因数を試し割りで取り、残り（1、素数、または 2·10^6 以上の素因数だけを持つ数）を返す
  function trialFactor(m) {
    const out = []; let r = m, p = 2;
    while (p < 2000000 && BigInt(p) * BigInt(p) <= r) {
      if (r <= 9007199254740991n) {
        let x = Number(r);
        for (; p < 2000000 && p * p <= x; p += p === 2 ? 1 : 2) if (x % p === 0) { let e = 0; while (x % p === 0) { x /= p; ++e; } out.push([BigInt(p), e]); }
        return {factors: out, rest: BigInt(x)};
      }
      const bp = BigInt(p);
      if (r % bp === 0n) { let e = 0; while (r % bp === 0n) { r /= bp; ++e; } out.push([bp, e]); }
      p += p === 2 ? 1 : 2;
    }
    return {factors: out, rest: r};
  }
  const valuation = (n, p) => { let r = 0n; while (n) { n /= p; r += n; } return r; };
  function unitFactorial(n, part) { // n! から p を全部除いたものの mod q
    const rows = []; let result = 1n;
    while (n) {
      const full = n / part.q, rest = n % part.q;
      result = result * powmod(part.whole, full, part.q) % part.q * BigInt(part.prefix[Number(rest)]) % part.q;
      rows.push([S(n), S(full), S(rest), S(result)]);
      n /= part.p;
    }
    return {value: result, rows};
  }
  function primePowerBinomial(input) {
    const m = big(input, "modulus", 0n, U64_MAX, "法"), n = big(input, "n", 0n, U64_MAX, "n"), k = big(input, "k", 0n, U64_MAX, "k");
    if (!m) thrown("invalid_argument", "法が 0 です（zero binomial modulus）");
    const {steps, emit} = recorder(), {factors, rest} = trialFactor(m);
    if (rest > 1n) factors.push([rest, 1]);
    const parts = [], plan = []; let used = 0n;
    for (const [p, e] of factors) {
      const q = p ** BigInt(e);
      if (q >= BUDGET - used) thrown("length_error", `素冪 ${p}^${e} = ${q} の表が予算 2·10^6 を超えます（prime-power binomial table budget）`);
      used += q + 1n; plan.push([S(p), e, S(q), S(used)]);
      const size = Number(q), prefix = new Uint32Array(size + 1); prefix[0] = 1;
      for (let i = 1; i <= size; ++i) prefix[i] = i % Number(p) === 0 ? prefix[i - 1] : (prefix[i - 1] * i) % size;
      const cofactor = m / q, coefficient = cofactor * modInverse(cofactor % q, q) % m;
      parts.push({p, e, q, prefix, whole: BigInt(prefix[size]), cofactor, coefficient});
    }
    emit(`法 ${m} を素冪に分ける`, m === 1n ? "法 1 は素因数を持ちません（答えはいつも 0）。"
      : `${parts.map(x => `${x.p}^${x.e}`).join(" × ")}。各素冪 q = p^e について、p の倍数を飛ばした積の表 prefix[0..q] を作ります（表の大きさの合計は 2·10^6 未満）。`,
      {parts: parts.length}, [table("素冪と表", ["p", "e", "q = p^e", "使った表の大きさ"], plan, {empty: "素冪はありません。"})]);
    for (const part of parts) {
      emit(`q = ${part.q} の表と CRT の係数`, `prefix[i] = i 以下で ${part.p} と互いに素な数の積 mod ${part.q}。CRT の係数は (m/q)·((m/q)^(−1) mod q) = ${part.coefficient}（mod q で 1、他の素冪で 0）。`,
        {q: part.q, coefficient: part.coefficient}, [clipped(`prefix（mod ${part.q}）`, Array.from(part.prefix)), vars("CRT", [["m / q", S(part.cofactor)], ["係数", S(part.coefficient)]])]);
    }
    let result = 0n;
    if (k > n || m === 1n) {
      emit(`C(${n}, ${k}) mod ${m} = 0`, k > n ? "k > n なので 0 です。" : "法 1 では 0 です。", {value: 0}, [vars("結果", [["C(n, k)", "0"]])]);
      return {steps, answers: {}, result: {value: "0"}, raw: "0"};
    }
    const summary = [];
    for (const part of parts) {
      const e = valuation(n, part.p) - valuation(k, part.p) - valuation(n - k, part.p);
      if (e >= BigInt(part.e)) {
        summary.push([S(part.q), S(e), "—", "0", S(result)]);
        emit(`mod ${part.q}：${part.p}^${e} で割り切れる`, `Legendre の公式で C(n, k) の ${part.p} の指数は ${e} ≥ ${part.e}。この素冪では 0 なので足しません。`, {e},
          [table("素冪ごとの値", ["q", "p の指数", "単元部分", "寄与", "途中の和"], summary, {hot: last(summary)})]);
        continue;
      }
      const a = unitFactorial(n, part), b = unitFactorial(k, part), c = unitFactorial(n - k, part);
      const den = b.value * c.value % part.q;
      let value = a.value * modInverse(den, part.q) % part.q;
      value = value * powmod(part.p, e, part.q) % part.q;
      const add = value * part.coefficient % m;
      result = (result + add) % m;
      summary.push([S(part.q), S(e), S(value), S(add), S(result)]);
      emit(`mod ${part.q}：C(n, k) ≡ ${value}`, `(n!)_p / ((k!)_p ((n−k)!)_p) × ${part.p}^${e}。(x!)_p は x! から ${part.p} を全部除いたもので、prefix[q]^(x/q)·prefix[x mod q] を x ← x/p で繰り返して掛けます。CRT の係数を掛けて足します。`,
        {e, value}, [table("素冪ごとの値", ["q", "p の指数", "単元部分", "寄与", "途中の和"], summary, {hot: last(summary)}),
          table(`(n!)_p の計算（n = ${n}）`, ["x", "x / q", "x mod q", "積"], a.rows, {place: "details"}),
          table(`(k!)_p の計算（k = ${k}）`, ["x", "x / q", "x mod q", "積"], b.rows, {place: "details"}),
          table(`((n−k)!)_p の計算`, ["x", "x / q", "x mod q", "積"], c.rows, {place: "details"})]);
    }
    emit(`C(${n}, ${k}) mod ${m} = ${result}`, "素冪ごとの値を CRT でまとめた和です。", {value: result}, [table("素冪ごとの値", ["q", "p の指数", "単元部分", "寄与", "途中の和"], summary, {hot: last(summary)})]);
    return {steps, answers: {}, result: {value: S(result)}, raw: S(result)};
  }

  // ---- 大きな n の階乗 mod p（large_factorial.hpp）------------------------------------------------
  const mulmod = (a, b, p) => ((a * (b >>> 16)) % p * 65536 + a * (b & 65535)) % p; // a, b < p < 2^31
  function largeFactorial(input) {
    const n0 = big(input, "n", 0n, U64_MAX, "n"), p = big(input, "p", I32_MIN, I32_MAX, "素数 p");
    if (p < 2n || p > 2000000000n || !isPrime(p)) thrown("invalid_argument", `p = ${p} は 2〜2·10^9 の素数ではありません（factorial requires prime in [2,2e9]）`);
    const {steps, emit} = recorder();
    if (n0 >= p) {
      emit(`${n0}! ≡ 0 (mod ${p})`, `n ≥ p なので n! は p を因数に持ちます。`, {value: 0}, [vars("値", [["n", S(n0)], ["p", S(p)], ["n! mod p", "0"]])]);
      return {steps, answers: {}, result: {value: "0"}, raw: "0"};
    }
    const complement = n0 > (p - 1n) / 2n, n = complement ? p - 1n - n0 : n0;
    if (n > 1000000n) fail("図では（Wilson の定理で小さい側に寄せた後の）n を 10^6 までにしています。");
    emit(complement ? `n = ${n0} を p − 1 − n = ${n} に寄せる` : `n = ${n0} は (p−1)/2 以下`, complement
      ? `Wilson の定理 (p−1)! ≡ −1 から n! ≡ (−1)^(m+1) / m!（m = p−1−n = ${n}）。小さい側 m! を求めて最後に逆元をとります。`
      : "そのまま n! を求めます。", {n, complement: complement ? 1 : 0}, [vars("入力", [["n", S(n0)], ["p", S(p)], ["計算する階乗", `${n}!`]])]);
    const P = Number(p); let result = 1;
    if (n) {
      const N = Number(n);
      let block = Math.floor(Math.sqrt(N));
      while (block * block > N) --block;
      while ((block + 1) * (block + 1) <= N) ++block;
      const count = Math.floor(N / block);
      const values = [], rowsOut = [];
      for (let i = 0; i < count; ++i) {
        let v = 1; for (let j = 1; j <= block; ++j) v = mulmod(v, (i * block + j) % P, P);
        values.push(v); result = mulmod(result, v, P);
        if (i < 8 || i === count - 1) rowsOut.push([i, `${i * block + 1}〜${(i + 1) * block}`, S(v), S(result)]);
        else if (i === 8) rowsOut.push(["…", "", "", ""]);
      }
      emit(`${count} 個のブロック（幅 ${block}）`, `幅 b = ⌊√${N}⌋ = ${block}。P(x) = (x+1)(x+2)…(x+b) を x = 0, b, 2b, …, ${(count - 1) * block} で評価すると各ブロックの積になります（C++ は P を作って多点評価。ここでは各ブロックをそのまま掛けます）。`,
        {block, count, product: result}, [table("ブロックの積", ["#", "範囲", "P(i·b)", "途中の積"], rowsOut, {hot: [rowsOut.length - 1]}), clipped("P(i·b) の列", values)]);
      const tail = [];
      for (let i = count * block + 1; i <= N; ++i) { result = mulmod(result, i % P, P); tail.push(i); }
      emit(`残り ${tail.length} 個を掛ける：${n}! ≡ ${result}`, tail.length ? `${count * block + 1}〜${N} を 1 つずつ掛けます。` : "ブロックで割り切れたので残りはありません。", {value: result},
        [vars("値", [[`${n}! mod ${p}`, S(result)]])]);
    } else emit("0! = 1", "空の積です。", {value: 1}, [vars("値", [["0!", "1"]])]);
    if (complement) {
      const inv = Number(modInverse(BigInt(result), p)), value = n % 2n === 0n ? (P - inv) % P : inv;
      emit(`${n0}! ≡ ${value} (mod ${p})`, `m! = ${result} の逆元 ${inv}。m = ${n} が${n % 2n === 0n ? "偶数なので符号を反転し p − " + inv : "奇数なのでそのまま"}。`, {value},
        [vars("Wilson", [["m!", S(result)], ["(m!)^(−1)", S(inv)], ["n! mod p", S(value)]])]);
      result = value;
    }
    return {steps, answers: {}, result: {value: S(result)}, raw: S(result)};
  }

  // ---- Lucas の定理（number_theory_basic/lucas.hpp）-----------------------------------------------
  function lucas(p) { // p は素数（Number）
    const fact = new Float64Array(p); fact[0] = 1;
    for (let i = 1; i < p; ++i) fact[i] = (fact[i - 1] * i) % p;
    const bp = BigInt(p), inv = x => powmod(BigInt(x), bp - 2n, bp);
    return (n, k, rowsOut) => {
      if (k > n) return 0n;
      let result = 1n % bp;
      while (n || k) {
        const a = Number(n % bp), b = Number(k % bp);
        if (b > a) { if (rowsOut) rowsOut.push([a, b, "0", "0"]); return 0n; }
        const c = BigInt(fact[a]) * inv(fact[b]) % bp * inv(fact[a - b]) % bp;
        result = result * c % bp; if (rowsOut) rowsOut.push([a, b, S(c), S(result)]);
        n /= bp; k /= bp;
      }
      return result;
    };
  }

  // ---- q 二項係数（q_binomial.hpp）----------------------------------------------------------------
  function qBinomial(input) {
    const p = big(input, "p", I32_MIN, I32_MAX, "素数 p"), q0 = big(input, "q", I64_MIN, I64_MAX, "q");
    const n = big(input, "n", 0n, U64_MAX, "n"), k = big(input, "k", 0n, U64_MAX, "k");
    if (p < 2n || !isPrime(p)) thrown("invalid_argument", `p = ${p} は素数ではありません（QBinomial needs a prime modulus）`);
    if (p > 2000000n) thrown("length_error", `p = ${p} が表の予算 2·10^6 を超えます`);
    const {steps, emit} = recorder(), P = Number(p), q = Number(nmod(q0, p));
    let order = 0;
    if (q === 1) order = P;
    else if (q) { let x = q; order = 1; while (x !== 1) { x = (x * q) % P; ++order; } }
    const fac = [1], ints = [0];
    for (let i = 1, power = 1, sum = 0; i < order; ++i) { sum = (sum + power) % P; power = (power * q) % P; ints.push(sum); fac.push((fac[i - 1] * sum) % P); }
    emit(`q = ${q0} ≡ ${q} (mod ${p})、周期 ${order}`, q === 0 ? "q ≡ 0 なら [i]_q = 1 なので、q 階乗も q 二項係数もいつも 1 です（周期は 0 とします）。"
      : q === 1 ? `q ≡ 1 なら [i]_q = i、q 二項係数は普通の二項係数で、Lucas の定理を使います（周期 p = ${p}）。`
        : `[i]_q = 1 + q + … + q^(i−1) は i が q の位数 ${order} の倍数のとき 0 になります。i < ${order} の [i]_q と [i]_q! の表を作ります。`,
      {q, order}, q > 1 ? [clipped("[i]_q", ints), clipped("[i]_q!", fac)] : [vars("q", [["q mod p", S(q)], ["周期", S(order)]])]);
    const factorial = !q ? 1n : n >= BigInt(order) ? 0n : BigInt(fac[Number(n)]);
    let value;
    const lucasRows = [];
    if (k > n) { value = 0n; emit(`C_q(${n}, ${k}) = 0`, "k > n なので 0 です。", {value}, [vars("値", [["C_q(n, k)", "0"]])]); }
    else if (!q) { value = 1n; emit(`C_q(${n}, ${k}) = 1`, "q ≡ 0 なので 1 です。", {value}, [vars("値", [["C_q(n, k)", "1"]])]); }
    else if (q === 1) {
      value = lucas(P)(n, k, lucasRows);
      emit(`C(${n}, ${k}) ≡ ${value} (mod ${p})`, "n と k を p 進で桁に分け、桁ごとの二項係数を掛けます（Lucas の定理）。", {value},
        [table("p 進の桁ごと", ["n の桁", "k の桁", "C(桁)", "途中の積"], lucasRows, {hot: last(lucasRows)})]);
    } else {
      const ord = BigInt(order), a = Number(n % ord), b = Number(k % ord);
      if (b > a) { value = 0n; emit(`C_q(${n}, ${k}) = 0`, `n mod ${order} = ${a} < k mod ${order} = ${b} なので 0 です（q-Lucas の定理）。`, {value}, [vars("値", [["n mod 周期", S(a)], ["k mod 周期", S(b)], ["C_q(n, k)", "0"]])]); }
      else {
        const L = lucas(P)(n / ord, k / ord, lucasRows), inv = x => modInverse(BigInt(x), p);
        const small = BigInt(fac[a]) * inv(fac[b]) % p * inv(fac[a - b]) % p;
        value = L * small % p;
        emit(`C_q(${n}, ${k}) ≡ ${value} (mod ${p})`, `q-Lucas の定理：C_q(n, k) = C(${n / ord}, ${k / ord}) × C_q(${a}, ${b})。前は普通の二項係数（Lucas）、後は表の [${a}]_q! / ([${b}]_q! [${a - b}]_q!) です。`,
          {value}, [table("q-Lucas", ["部分", "値"], [[`C(${n / ord}, ${k / ord}) mod ${p}`, S(L)], [`C_q(${a}, ${b})`, S(small)], ["積", S(value)]], {hot: [2]}),
            table("C(n / 周期, k / 周期) の桁ごと", ["n の桁", "k の桁", "C(桁)", "途中の積"], lucasRows, {place: "details"})]);
      }
    }
    emit(`[${n}]_q! ≡ ${factorial}`, !q ? "q ≡ 0 なので 1 です。" : n >= BigInt(order) ? `n ≥ 周期 ${order} なので [${order}]_q ≡ 0 を含み 0 です。` : "表の値です。", {factorial},
      [vars("結果", [["C_q(n, k)", S(value)], ["[n]_q!", S(factorial)], ["周期", S(order)]])]);
    return {steps, answers: {}, result: {value: S(value), factorial: S(factorial), period: S(order)}, raw: `${value} ${factorial} ${order}`};
  }

  // ---- 小さな素数を法とする Stirling 数（stirling_small_prime.hpp）-------------------------------------
  function stirlingSmallPrime(input) {
    const p = big(input, "p", I32_MIN, I32_MAX, "素数 p"), n = big(input, "n", 0n, U64_MAX, "n"), k = big(input, "k", 0n, U64_MAX, "k");
    if (p < 2n || !isPrime(p)) thrown("invalid_argument", `p = ${p} は素数ではありません（Stirling modulus must be prime）`);
    if (p > 2000000n / p) thrown("length_error", `p × p の表が予算 4·10^6 / 2 を超えます（p ≤ 1409）`);
    const {steps, emit} = recorder(), P = Number(p), C = lucas(P);
    const firstRow = r => { let row = [1]; for (let i = 1; i <= r; ++i) { const next = Array(i + 1).fill(0); for (let c = 1; c <= i; ++c) next[c] = (row[c - 1] + (c < i ? (i - 1) * row[c] : 0)) % P; row = next; } return row; };
    const periodicRow = r => { let row = Array(P - 1).fill(0); row[0] = 1; for (let i = 1; i <= r; ++i) { const next = Array(P - 1).fill(0); next[0] = 1; for (let t = 1; t < P - 1; ++t) next[t] = (row[t] + i * next[t - 1]) % P; row = next; } return row; };
    // 第 1 種
    let first = 0n, signed = 0n;
    if (k > n) emit("第 1 種：k > n なので 0", "", {first: 0}, [vars("値", [["c(n,k)", "0"]])]);
    else {
      const q = n / p, r = Number(n % p), d = p - 1n;
      if (k < q) emit(`第 1 種：k < ⌊n/p⌋ = ${q} なので 0`, `x^(n) = (x^p − x)^q · x^(r) の形なので、最低次は q です。`, {first: 0}, [vars("値", [["c(n,k)", "0"]])]);
      else {
        const i = (k - q) % d, j = (k - q) / d, row = firstRow(r), out = [];
        const term = (degree, index) => {
          if (degree > BigInt(r) || index > q) { out.push([S(degree), S(index), "範囲外", "0"]); return 0n; }
          let value = BigInt(row[Number(degree)]) * C(q, index) % p;
          if ((q - index) & 1n && value) value = p - value;
          out.push([S(degree), S(index), `c(${r},${degree})·C(${q},${index})·(−1)^(${q - index})`, S(value)]);
          return value;
        };
        first = term(i, j);
        if (j && i + d <= BigInt(r)) first = (first + term(i + d, j - 1n)) % p;
        emit(`第 1 種 c(${n}, ${k}) ≡ ${first}`, `n = ${q}·p + ${r}。上昇階乗 x^(n) ≡ (x^p − x)^${q} · x^(${r}) (mod p) を展開します。(x^p − x)^q = Σ_j C(q,j)(−1)^(q−j) x^(q+j(p−1)) なので、k − q = ${k - q} を p−1 = ${d} で割った商 j = ${j}・余り i = ${i} の項（と i + p − 1 の項）を拾います。`,
          {q, r, i, j, first}, [around(`c(${r}, ·) mod ${p}`, row, [Number(i), ...(i + d <= BigInt(r) ? [Number(i + d)] : [])]),
            table("拾う項", ["x^(r) の次数", "j", "式", "値"], out, {hot: last(out)})]);
      }
    }
    signed = (n - k) & 1n && first ? p - first : first;
    if (k <= n) emit(`符号付き s(${n}, ${k}) ≡ ${signed}`, `(−1)^(n−k) = (−1)^${n - k} を掛けます。`, {signed}, [vars("第 1 種", [["c(n,k)", S(first)], ["s(n,k)", S(signed)]])]);
    // 第 2 種
    let second;
    if (k > n) { second = 0n; emit("第 2 種：k > n なので 0", "", {second}, [vars("値", [["S(n,k)", "0"]])]); }
    else if (!k) { second = n === 0n ? 1n : 0n; emit(`第 2 種 S(${n}, 0) = ${second}`, "k = 0 は n = 0 のときだけ 1 です。", {second}, [vars("値", [["S(n,0)", S(second)]])]); }
    else {
      const q = k / p, r = Number(k % p), t = n - k, u = t / (p - 1n), v = Number(t % (p - 1n));
      if (!r) {
        second = v ? 0n : C(q + u - 1n, u);
        emit(`第 2 種 S(${n}, ${k}) ≡ ${second}`, `k = ${q}·p（余り 0）。n − k = ${t} = ${u}·(p−1) + ${v}。${v ? "余りが 0 でないので 0" : `C(q+u−1, u) = C(${q + u - 1n}, ${u})`} です。`, {second},
          [vars("第 2 種", [["q, r", `${q}, 0`], ["u, v", `${u}, ${v}`], ["S(n,k)", S(second)]])]);
      } else {
        const row = periodicRow(r), c = C(q + u, u);
        second = BigInt(row[v]) * c % p;
        emit(`第 2 種 S(${n}, ${k}) ≡ ${second}`, `k = ${q}·p + ${r}、n − k = ${t} = ${u}·(p−1) + ${v}。S(n,k) = h_(n−k)(1..k) の周期性から S(r+v, r) × C(q+u, u) = ${row[v]} × ${c} です。`, {second},
          [around(`S(${r}+v, ${r}) mod ${p}（v = 0..p−2）`, row, [v]), vars("第 2 種", [["S(r+v, r)", S(row[v])], [`C(${q + u}, ${u})`, S(c)], ["S(n,k)", S(second)]])]);
      }
    }
    return {steps, answers: {}, result: {first: S(first), signed: S(signed), second: S(second)}, raw: `${first} ${signed} ${second}`};
  }

  // ---- ラベルなし木の数（unlabeled_trees.hpp）-------------------------------------------------------
  function unlabeledTrees(input) {
    const n = big(input, "n", 0n, U64_MAX, "n");
    if (n > 2000n) thrown("length_error", `n = ${n} が予算 2000 を超えます（unlabeled tree prefix exceeds budget）`);
    if (n > 40n) fail("n は図では 40 までにしています。");
    const N = Number(n), {steps, emit} = recorder(), rooted = Array(N + 1).fill(0n), unrooted = Array(N + 1).fill(0n), divisor = Array(N + 1).fill(0n);
    const view = hot => table("木の数", ["v", "根付き a(v)", "根なし t(v)", "Σ_{d|v} d·a(d)"], range(1, N + 1).map(v => [v, v <= hot ? S(rooted[v]) : "", v <= hot ? S(unrooted[v]) : "", S(divisor[v])]), {hot: hot ? [hot - 1] : []});
    emit(`頂点 1〜${N} の木の数`, "根付き木 a(v) は Euler 変換の漸化式 a(v) = (1/(v−1)) Σ_{k=1}^{v−1} (Σ_{d|k} d·a(d))·a(v−k)、根なし木 t(v) は Otter の式 t(v) = a(v) − (Σ_{k} a(k)a(v−k) − [v 偶数] a(v/2)) / 2 で求めます。",
      {v: 0}, [N ? view(0) : table("木の数", ["v"], [], {empty: "n = 0 なので空です。"})]);
    for (let v = 1; v <= N; ++v) {
      let t = 0n;
      if (v === 1) t = 1n;
      else { for (let k = 1; k < v; ++k) t += divisor[k] * rooted[v - k]; t /= BigInt(v - 1); }
      rooted[v] = t;
      for (let k = v; k <= N; k += v) divisor[k] += BigInt(v) * t;
      let pairs = 0n;
      for (let k = 1; k < v; ++k) pairs += rooted[k] * rooted[v - k];
      if (v % 2 === 0) pairs -= rooted[v / 2];
      unrooted[v] = t - pairs / 2n;
      emit(`v = ${v}：a = ${t}、t = ${unrooted[v]}`, v === 1 ? "頂点 1 個の木は 1 つです。" : `Σ_{k<v} (Σ_{d|k} d·a(d))·a(v−k) を v−1 = ${v - 1} で割って a(${v})。根の対称な辺の数え過ぎ ${pairs} / 2 を引いて t(${v})。`,
        {v, rooted: t, unrooted: unrooted[v]}, [view(v)]);
    }
    return {steps, answers: {}, result: {rooted: S(rooted[N]), unrooted: S(unrooted[N])}, raw: `${join(rooted)} | ${join(unrooted)}`};
  }

  // ---- Young 図形（young_tableaux.hpp・hook_length.hpp）----------------------------------------------
  function shapeOf(input, key = "shape") {
    const shape = bigs(input, key, 64, I32_MIN, I32_MAX, "Young 図形の行").map(Number);
    shape.forEach((x, r) => { if (x <= 0 || (r && x > shape[r - 1])) thrown("invalid_argument", "Young 図形の行は正で、上から広い順（非増加）にしてください（Young rows must be positive and nonincreasing）"); });
    let n = 0; for (const x of shape) { if (x > 1000000 - n) thrown("length_error", "Young 図形のマスが予算 10^6 を超えます（Young shape exceeds cell budget）"); n += x; }
    return {shape, n};
  }
  const conjugate = shape => { const out = Array(shape[0] || 0).fill(0); for (const len of shape) for (let c = 0; c < len; ++c) ++out[c]; return out; };
  const cells = (shape, f) => shape.map((len, r) => [...range(0, len).map(c => f(r, c)), ...Array((shape[0] || 0) - len).fill("")]);
  const diagram = (title, shape, f, hot, place) => grid(title, cells(shape, f), {rowLabels: shape.map((_, r) => `${r}`), colLabels: range(0, shape[0] || 0).map(S), hot, place,
    empty: "空の図形です。"});
  function youngTableaux(input) {
    const {shape, n} = shapeOf(input), {steps, emit} = recorder(), conj = conjugate(shape);
    if (n > 10) fail("図では Young 図形のマスを 10 個までにしています。");
    emit(`Young 図形 (${shape.join(", ") || "空"})、${n} マス`, `転置（共役）は (${conj.join(", ") || "空"})。標準盤は 1〜${n} を各行・各列で増えるように入れたものです。C++ と同じく、数を 1 から順に、入れられる一番上の行へ入れる深さ優先探索で列挙します。`,
      {cells: n}, [diagram("図形", shape, () => "□"), strip("共役（列の長さ）", conj.map(S), {labels: conj.map((_, c) => `列${c}`)})]);
    const all = [], tableau = shape.map(() => []);
    (function dfs(depth) {
      if (depth === n) { all.push(tableau.map(r => r.slice())); return; }
      for (let r = 0; r < shape.length; ++r) {
        if (tableau[r].length === shape[r] || (r && tableau[r].length === tableau[r - 1].length)) continue;
        tableau[r].push(depth + 1); dfs(depth + 1); tableau[r].pop();
      }
    })(0);
    all.slice(0, 24).forEach((t, i) => emit(`標準盤 ${i + 1} 個目`, `各行の左から右、各列の上から下で増えています。`, {count: i + 1},
      [diagram(`標準盤 #${i + 1}`, shape, (r, c) => S(t[r][c]))]));
    emit(`標準盤は ${all.length} 個`, all.length > 24 ? `最初の 24 個だけ図にしました。数はフック長公式 ${n}! / Π(フック長) とも一致します。` : `数はフック長公式 ${n}! / Π(フック長) とも一致します。`, {count: all.length},
      [table("標準盤（行を / で区切る）", ["#", "標準盤"], all.map((t, i) => [i + 1, t.map(r => r.join(",")).join(" / ") || "（空）"]), {place: "details"}), vars("結果", [["標準盤の数", S(all.length)], ["共役", conj.join(" ") || "（空）"]])]);
    const text = all.map(t => t.map(r => r.join(",")).join("/"));
    return {steps, answers: {}, result: {count: S(all.length), conjugate: conj.join(" ") || "（空）"}, raw: `${all.length} | ${join(conj)} | ${text.join(" ")}`};
  }
  function hookLength(input) {
    const {shape, n} = shapeOf(input), {steps, emit} = recorder(), conj = conjugate(shape);
    if (n > 60) fail("図では Young 図形のマスを 60 個までにしています。");
    const hooks = shape.map((len, r) => range(0, len).map(c => len - c + conj[c] - r - 1));
    emit("フック長", "マス (r, c) のフック長 = 右の腕 + 下の脚 + 1 = (行の長さ − c) + (列の長さ − r) − 1。", {cells: n},
      [diagram("フック長", shape, (r, c) => S(hooks[r][c]))]);
    let fact = 1n; for (let i = 2; i <= n; ++i) fact *= BigInt(i);
    const prod = hooks.flat().reduce((a, h) => a * BigInt(h), 1n), count = fact / prod;
    emit(`標準盤の数 = ${count}`, `フック長公式：f^λ = n! / Π h = ${n}! / ${prod}（C++ は素因数の指数で割り算を避けて計算します）。`, {count},
      [vars("フック長公式", [["n!", S(fact)], ["Π フック長", S(prod)], ["f^λ", S(count)]])]);
    const m = big(input, "modulus", 0n, U64_MAX, "法");
    if (!m) thrown("invalid_argument", "法が 0 です（hook count modulus must be positive）");
    const countMod = count % m;
    const alphabet = big(input, "alphabet", 0n, U64_MAX, "文字の数");
    let semi;
    if (alphabet < BigInt(shape.length)) {
      semi = 0n;
      emit("半標準盤：0 個", `文字の数 ${alphabet} が行数 ${shape.length} より少ないので、列を狭義増加にできません。`, {semi}, [vars("結果", [["f^λ mod 法", S(countMod)], ["半標準盤", "0"]])]);
    } else {
      let num = 1n; for (let r = 0; r < shape.length; ++r) for (let c = 0; c < shape[r]; ++c) num *= alphabet + BigInt(c) - BigInt(r);
      semi = num / prod;
      emit(`半標準盤（1〜${alphabet}）：${semi} 個`, `Stanley のフック内容公式：Π (N + c − r) / Π h。マスの内容 c − r に文字の数 N = ${alphabet} を足して掛けます。`, {semi},
        [diagram("N + c − r", shape, (r, c) => S(alphabet + BigInt(c) - BigInt(r))), vars("結果", [["f^λ mod 法", S(countMod)], ["Π (N + c − r)", S(num)], ["半標準盤", S(semi)]])]);
    }
    return {steps, answers: {}, result: {count: S(count), mod: S(countMod), semistandard: S(semi)}, raw: `${rows(hooks)} | ${count} ${countMod} ${semi}`};
  }

  // ---- RSK 対応（rsk.hpp）---------------------------------------------------------------------------
  function rsk(input) {
    const word = bigs(input, "word", 16, I64_MIN, I64_MAX, "語"), {steps, emit} = recorder();
    const P = [], Q = [];
    const view = (hotP, hotQ) => [grid("挿入盤 P", P.map(r => [...r.map(S), ...Array((P[0] || []).length - r.length).fill("")]), {hot: hotP, empty: "空です。"}),
      grid("記録盤 Q", Q.map(r => [...r.map(S), ...Array((Q[0] || []).length - r.length).fill("")]), {hot: hotQ, empty: "空です。"})];
    emit(`語 ${join(word) || "（空）"} を RSK で 2 つの盤にする`, "左から順に P へ行挿入します：行の中で x より大きい最初の数を x で置き換え（はじき出し）、はじき出した数を次の行へ。行の末尾に置けたら止め、そのマスの位置の Q に番号を書きます。",
      {i: 0}, view([], []));
    word.forEach((x, i) => {
      let value = x, r = 0; const path = [], hot = [];
      for (; r < P.length; ++r) {
        const row = P[r]; let at = row.findIndex(y => y > value);
        if (at < 0) { row.push(value); hot.push([r, row.length - 1]); path.push(`${r} 行目の末尾に ${value}`); break; }
        path.push(`${r} 行目で ${row[at]} を ${value} がはじく`); hot.push([r, at]);
        [value, row[at]] = [row[at], value];
      }
      if (r === P.length) { P.push([value]); Q.push([]); hot.push([r, 0]); path.push(`新しい ${r} 行目に ${value}`); }
      Q[r].push(i + 1);
      emit(`${i + 1} 文字目 ${x} を挿入`, `${path.join("、")}。Q の ${r} 行目に ${i + 1} を書きます。`, {i: i + 1}, view(hot, [[r, Q[r].length - 1]]));
    });
    // 逆 RSK：Q の最大の番号のマスから取り除き、逆向きにはじき戻す
    const p = P.map(r => r.slice()), q = Q.map(r => r.slice()), back = [];
    while (q.length) {
      let chosen = 0;
      for (let r = 1; r < q.length; ++r) { const a = q[chosen][q[chosen].length - 1], b = q[r][q[r].length - 1]; if (a < b || (a === b && q[r].length > q[chosen].length)) chosen = r; }
      const label = q[chosen].pop(); let value = p[chosen].pop();
      if (!q[chosen].length) { q.pop(); p.pop(); }
      for (let r = chosen; r; --r) {
        const row = p[r - 1]; let at = row.findIndex(y => y >= value);
        if (at < 0) at = row.length;
        --at; [value, row[at]] = [row[at], value];
      }
      back.push([label, value]);
    }
    back.reverse();
    const inverse = back.map(x => x[1]);
    emit("逆 RSK で語に戻す", "Q の一番大きい番号のマスを外し、P の同じマスの数を上の行へ逆にはじき戻します（行の中で自分より小さい最後の数と入れ替え）。最上行から出た数が、その番号の文字です。",
      {length: inverse.length}, [table("戻した語", ["番号", "文字"], back.map(([l, v]) => [S(l), S(v)])), vars("確認", [["元の語", join(word) || "（空）"], ["戻した語", join(inverse) || "（空）"]])]);
    return {steps, answers: {}, result: {P: rows(P) || "（空）", Q: rows(Q) || "（空）", shape: P.map(r => r.length).join(" ") || "（空）"}, raw: `${rows(P)} | ${rows(Q)} | ${join(inverse)}`};
  }

  // ---- 上下の境界つき単調列（bounded_monotone.hpp）----------------------------------------------------
  function boundedMonotone(input) {
    const lower = bigs(input, "lower", 64, I64_MIN, I64_MAX, "下限"), upper = bigs(input, "upper", 64, I64_MIN, I64_MAX, "上限"), strict = String(input.strict) === "1";
    if (lower.length !== upper.length) thrown("invalid_argument", `下限 ${lower.length} 個と上限 ${upper.length} 個の数が違います（boundary sizes differ）`);
    const n = lower.length, {steps, emit} = recorder();
    if (!n) { emit("長さ 0：1 通り", "空の列 1 つだけです。", {count: 1}, [vars("結果", [["数", "1"]])]); return {steps, answers: {}, result: {count: "1"}, raw: "1"}; }
    const lo = lower.map((x, i) => x - (strict ? BigInt(i) : 0n)), hi = upper.map((x, i) => x - (strict ? BigInt(i) : 0n));
    for (let i = 1; i < n; ++i) lo[i] = max(lo[i], lo[i - 1]);
    for (let i = n - 1; i; --i) hi[i - 1] = min(hi[i - 1], hi[i]);
    const bounds = range(0, n).map(i => [i, S(lower[i]), S(upper[i]), S(lo[i]), S(hi[i])]);
    emit(strict ? "狭義増加を広義増加に直し、境界を詰める" : "境界を詰める", `${strict ? "x_i − i を考えると狭義増加は広義増加になります。" : ""}広義増加なので、下限は左から max で、上限は右から min で詰めても数は変わりません。`,
      {n}, [table("境界", ["i", "下限", "上限", "詰めた下限", "詰めた上限"], bounds)]);
    const empty = range(0, n).find(i => lo[i] > hi[i]);
    if (empty !== undefined) {
      emit("0 通り", `i = ${empty} で詰めた下限 ${lo[empty]} > 上限 ${hi[empty]} なので、列は作れません。`, {count: 0}, [vars("結果", [["数", "0"]])]);
      return {steps, answers: {}, result: {count: "0"}, raw: "0"};
    }
    const extent = hi[n - 1] - lo[0] + BigInt(n) + 2n;
    if (extent > 1000000n || n >= 1000000) thrown("length_error", `通路の大きさ ${extent} が予算 10^6 を超えます（corridor exceeds extent budget）`);
    const width = Number(hi[n - 1] - lo[0]) + 1;
    if (n > 16 || width > 40) fail("図では列の長さを 16、値の幅（最大の上限 − 最小の下限 + 1）を 40 までにしています。");
    const base = lo[0], labels = range(0, width).map(v => S(base + BigInt(v)));
    const table2 = [], hotRows = [];
    let prev = null;
    for (let i = 0; i < n; ++i) {
      const row = Array(width).fill(0n); let acc = 0n;
      for (let v = 0; v < width; ++v) {
        if (prev) acc = (acc + prev[v]) % P998;
        const value = base + BigInt(v);
        row[v] = value >= lo[i] && value <= hi[i] ? (prev ? acc : 1n) : 0n;
      }
      table2.push(row); prev = row; hotRows.push(i);
      const shown = table2.map((r, a) => r.map((x, v) => (base + BigInt(v) < lo[a] || base + BigInt(v) > hi[a] ? "·" : S(x))));
      emit(`x_${i} を決める`, i ? `f_${i}(v) = Σ_{u ≤ v} f_${i - 1}(u)（v が [${lo[i]}, ${hi[i]}] のとき）。左からの累積和です。` : `x_0 は [${lo[0]}, ${hi[0]}] のどれでも 1 通り。`, {i},
        [grid("値ごとの通り数 f_i(v)（· は範囲外）", shown, {rowLabels: range(0, i + 1).map(a => `x_${a}`), colLabels: labels, hot: range(0, width).filter(v => base + BigInt(v) >= lo[i] && base + BigInt(v) <= hi[i]).map(v => [i, v])})]);
    }
    const count = prev.reduce((a, x) => (a + x) % P998, 0n);
    emit(`${count} 通り（mod 998244353）`, `最後の行の和です。C++ は同じ数を、通路の格子路として分割統治と NTT で数えます。`, {count}, [vars("結果", [["数", S(count)]])]);
    return {steps, answers: {}, result: {count: S(count)}, raw: S(count)};
  }

  const MODELS = {
    prime_power_binomial: primePowerBinomial, large_factorial: largeFactorial, q_binomial: qBinomial, stirling_small_prime: stirlingSmallPrime,
    unlabeled_trees: unlabeledTrees, young_tableaux: youngTableaux, hook_length: hookLength, rsk, bounded_monotone: boundedMonotone,
  };
  const api = {MODES: Object.keys(MODELS), run(id, input) {
    const model = MODELS[id];
    if (!model) fail(`未対応の図解です：${id}`);
    const out = model(input);
    return {...out, steps: clone(out.steps), result: clone(out.result), answers: clone(out.answers)};
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  root.CombStructure = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
