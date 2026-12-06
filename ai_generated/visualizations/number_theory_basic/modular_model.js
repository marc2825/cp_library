// 基本数論（number_theory_basic）のうち、旧ページから移した「合同式・累乗・根・位数・離散対数」の図解の教材用モデル。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ number_theory_basic/*.hpp の C++ と同じ手順・返り値で動かす
// （64 ビットの値は BigInt で持ち、正規化・打ち切り・同点の選び方・例外の条件まで C++ に合わせる）。
// 素因数分解が要る図解は、C++ が Pollard–Rho で分解するところを試し割りで分解する（分解は一意なので結果は同じ。入力は 10^12 まで）。
// 素数判定は C++ と同じく 64 ビット全域で決定的な Miller–Rabin。
// Floor Sum・篩・連分数などの 13 件は arithmetic_model.js（NTArithmetic）にあり、ここの部品（helpers）を使う。
//
//   NTModular.run(id, input) → {steps, answers, result, raw}
//   step = {title, detail, op（操作の番号。初期状態は −1、操作の無い図解は 0）, state（C++ の変数名 → 値）, panels（図の部品）}
//   panel = {title, place?: "figure" | "details", hot?} と、次のどれか 1 つ
//     strip: [...]（labels?, states?, hot = [i]）  columns + rows（表。hot は行の番号）  grid: [[...]]（rowLabels?, colLabels?, hot = [[r, c]]）
//   raw は C++ の使用例と同じ形で結果を書いた文字列（検証で C++ の出力と比べる）。
// 入力は app.js の欄と同じ形（大きい整数は文字列）。誤った入力・C++ が例外を投げる入力は例外にする。
(function (root) {
  "use strict";
  const clone = value => JSON.parse(JSON.stringify(value, (key, x) => (typeof x === "bigint" ? x.toString() : x)));
  const fail = message => { throw new Error(message); };
  const thrown = (kind, why) => fail(`${why}（C++ は ${kind} を投げます）。`);
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const I32_MIN = -(1n << 31n), I32_MAX = (1n << 31n) - 1n, U32_MAX = (1n << 32n) - 1n;
  const I64_MIN = -(1n << 63n), I64_MAX = (1n << 63n) - 1n, U64_MAX = (1n << 64n) - 1n, E12 = 10n ** 12n;
  const showBound = x => (x === I64_MIN ? "−2^63" : x === I64_MAX ? "2^63 − 1" : x === U64_MAX ? "2^64 − 1" : x === U32_MAX ? "2^32 − 1"
    : x === I32_MIN ? "−2^31" : x === I32_MAX ? "2^31 − 1" : x >= 10n ** 6n && /^10+$/.test(String(x)) ? `10^${String(x).length - 1}`
    : x <= -(10n ** 6n) && /^-10+$/.test(String(x)) ? `−10^${String(x).length - 2}` : String(x));
  const list = xs => (xs.length ? xs.join(", ") : "なし");

  // ---- 入力 -----------------------------------------------------------------------------
  function toBig(x, name) {
    if (typeof x === "bigint") return x;
    if (typeof x === "number") { if (!Number.isSafeInteger(x)) fail(`${name}は整数にしてください。`); return BigInt(x); }
    if (typeof x === "string" && /^[-+]?\d+$/.test(x.trim())) return BigInt(x.trim().replace(/^\+/, ""));
    return fail(`${name}は整数にしてください。`);
  }
  function big(input, key, lo, hi, name) {
    const x = toBig(input[key] === undefined ? "" : input[key], name);
    if (x < lo || x > hi) fail(`${name}は ${showBound(lo)}〜${showBound(hi)} の整数にしてください。`);
    return x;
  }
  function bigs(input, key, maxLen, lo, hi, name, minLen = 0) {
    const xs = input[key] === undefined ? [] : input[key];
    if (!Array.isArray(xs) || xs.length < minLen || xs.length > maxLen) fail(`${name}は ${minLen}〜${maxLen} 個の整数にしてください。`);
    return xs.map((x, i) => {
      const v = toBig(x, `${name}の ${i + 1} 番目`);
      if (v < lo || v > hi) fail(`${name}の ${i + 1} 番目は ${showBound(lo)}〜${showBound(hi)} の整数にしてください。`);
      return v;
    });
  }
  // 操作の列。defs[名前] = 引数の個数。引数は 0〜hi の整数
  function readOps(input, defs, max, hi, name) {
    const ops = input.ops || [];
    if (!Array.isArray(ops) || ops.length > max) fail(`操作は 0〜${max} 個にしてください。`);
    return ops.map((op, k) => {
      if (!Array.isArray(op) || !Object.prototype.hasOwnProperty.call(defs, op[0])) fail(`${k + 1} 番目の操作の名前が分かりません。`);
      const args = op.slice(1);
      if (args.length !== defs[op[0]]) fail(`${k + 1} 番目の操作 ${op[0]} の引数は ${defs[op[0]]} 個です。`);
      return [op[0], ...args.map(x => {
        const v = toBig(x, `${k + 1} 番目の操作の${name}`);
        if (v < 0n || v > hi) fail(`${k + 1} 番目の操作の${name}は 0〜${showBound(hi)} の整数にしてください。`);
        return v;
      })];
    });
  }

  // ---- 記録と図の部品 ----------------------------------------------------------------------
  function recorder() {
    const steps = [];
    return {steps, emit(title, detail, state, panels, op) {
      steps.push({title, detail, op: op === undefined ? (steps.length ? 0 : -1) : op, state: clone(state || {}), panels: clone(panels)});
    }};
  }
  const strip = (title, values, {labels, states, hot, place, empty} = {}) => ({title, place, empty, strip: values, labels, states, hot});
  const table = (title, columns, rows, {hot, place, empty} = {}) => ({title, place, empty, columns, rows, hot});
  const grid = (title, rows, {rowLabels, colLabels, hot, place, empty} = {}) => ({title, place, empty, grid: rows, rowLabels, colLabels, hot});
  const vars = (title, pairs, opts) => table(title, ["変数", "値"], pairs, opts);
  const last = rows => (rows.length ? [rows.length - 1] : []);

  // ---- 整数の部品（BigInt）------------------------------------------------------------------
  const abs = x => (x < 0n ? -x : x);
  const nmod = (a, m) => ((a % m) + m) % m;
  const gcd = (a, b) => { a = abs(a); b = abs(b); while (b) [a, b] = [b, a % b]; return a; };
  function powmod(a, e, m) {
    let r = 1n % m;
    a = nmod(a, m);
    while (e > 0n) { if (e & 1n) r = r * a % m; e >>= 1n; if (e) a = a * a % m; }
    return r;
  }
  function isqrt(n) {
    if (n < 2n) return n;
    let x = BigInt(Math.floor(Math.sqrt(Number(n))));
    while (x * x > n) --x;
    while ((x + 1n) * (x + 1n) <= n) ++x;
    return x;
  }
  // 64 ビット全域で決定的な Miller–Rabin（miller_rabin.hpp の is_prime_64 と同じ判定）
  const MR_BASES = [2n, 3n, 5n, 7n, 11n, 13n, 17n, 19n, 23n, 29n, 31n, 37n];
  function isPrime(n) {
    if (n < 2n) return false;
    for (const p of MR_BASES) if (n % p === 0n) return n === p;
    let d = n - 1n, s = 0;
    while (!(d & 1n)) { d >>= 1n; ++s; }
    for (const a of MR_BASES) {
      let x = powmod(a, d, n);
      if (x === 1n || x === n - 1n) continue;
      let ok = false;
      for (let i = 1; i < s && !ok; ++i) { x = x * x % n; ok = x === n - 1n; }
      if (!ok) return false;
    }
    return true;
  }
  // 素因数分解（昇順の [p, e]）。n ≤ 10^12 は Number の試し割り、それより大きい n は呼ばない
  function factorize(n) {
    if (n < 1n) return [];
    if (n > E12) fail("内部エラー：分解する数が 10^12 を超えています。");
    let x = Number(n);
    const out = [];
    for (let p = 2; p * p <= x; p += p === 2 ? 1 : 2) {
      if (x % p) continue;
      let e = 0;
      while (x % p === 0) { x /= p; ++e; }
      out.push([BigInt(p), e]);
    }
    if (x > 1) out.push([BigInt(x), 1]);
    return out;
  }
  const factorText = fs => (fs.length ? fs.map(([p, e]) => (e > 1 ? `${p}^${e}` : `${p}`)).join(" × ") : "1");
  // std::gcd の互除法の記録（非負）。rows = [x, y, 商, 余り]
  function gcdRows(a, b) {
    const rows = [];
    while (b) { rows.push([a, b, a / b, a % b]); [a, b] = [b, a % b]; }
    return {g: a, rows};
  }
  // extended_gcd.hpp：絶対値で互除法をし、余り 0 で係数の更新を省いて打ち切る。rows = [r0, r1, 商, 余り, x0, y0]
  function extendedGcd(a, b) {
    let r0 = abs(a), r1 = abs(b), x0 = 1n, y0 = 0n, x1 = 0n, y1 = 1n;
    const rows = [];
    if (!r0 && !r1) return {gcd: 0n, x: 0n, y: 0n, rows};
    while (r1) {
      const q = r0 / r1, rem = r0 % r1;
      if (!rem) { rows.push([r0, r1, q, rem, x1, y1]); r0 = r1; x0 = x1; y0 = y1; break; }
      const x = x0 - q * x1, y = y0 - q * y1;
      rows.push([r0, r1, q, rem, x, y]);
      r0 = r1; r1 = rem; x0 = x1; x1 = x; y0 = y1; y1 = y;
    }
    return {gcd: r0, x: a < 0n ? -x0 : x0, y: b < 0n ? -y0 : y0, rows};
  }
  // mod_inverse.hpp（m ≥ 1）。逆元が無ければ null。m = 1 の代表元は 0
  function modInverse(a, m) {
    const e = extendedGcd(a, m);
    return e.gcd === 1n ? nmod(e.x, m) : null;
  }
  // nt_detail::inverse（単元でなければ domain_error）
  function ntInverse(a, m) {
    if (!m) thrown("invalid_argument", "法が 0 です");
    let r = m, s = a % m, x = 0n, y = 1n;
    while (s) { const q = r / s; [r, s] = [s, r - q * s]; [x, y] = [y, x - q * y]; }
    if (r !== 1n) thrown("domain_error", `${a} は mod ${m} で逆元を持ちません`);
    return nmod(x, m);
  }
  const eulerPhi = n => factorize(n).reduce((r, [p]) => r / p * (p - 1n), n);
  // primitive_root.hpp：p − 1 の各素因数 q について g^((p−1)/q) ≠ 1 となる最小の g（p = 2 は 1）
  function primitiveRootOf(p) {
    if (!isPrime(p)) thrown("invalid_argument", `primitive_root の引数 ${p} は素数ではありません`);
    if (p === 2n) return {g: 1n, factors: [], trials: []};
    const factors = factorize(p - 1n), trials = [];
    for (let g = 2n; g < p; ++g) {
      const tests = [];
      let good = true;
      for (const [q] of factors) {
        const v = powmod(g, (p - 1n) / q, p);
        tests.push([q, (p - 1n) / q, v]);
        if (v === 1n) { good = false; break; }
      }
      trials.push({g, tests, good});
      if (good) return {g, factors, trials};
    }
    return fail("内部エラー：原始根が見つかりません。");
  }
  // discrete_log_table.hpp の DiscreteLogTable（構築と query）
  function makeLogTable(base, modulus) {
    base %= modulus;
    let factor = 1n % modulus, reduced = modulus;
    const stages = [];
    for (;;) {
      const g = gcd(base, reduced);
      stages.push({modulus: reduced, divisor: g, factor});
      if (g === 1n) break;
      reduced /= g;
      factor = (factor % reduced) * ((base / g) % reduced) % reduced;
    }
    const t = {base, modulus, reduced, stages, width: 0n, baby: new Map(), step: 0n, inverseFactor: 0n, power: 1n};
    if (reduced === 1n) return t;
    t.width = isqrt(reduced);
    if (t.width * t.width < reduced) ++t.width;
    let value = 1n;
    for (let i = 0n; i < t.width; ++i) { if (!t.baby.has(value)) t.baby.set(value, i); value = value * (base % reduced) % reduced; }
    t.power = value;
    t.step = ntInverse(value, reduced);
    t.inverseFactor = ntInverse(factor, reduced);
    return t;
  }
  // query(target) → {answer（null は nullopt）, walk（段の記録）, giants（[i, current, 見つかった j]）}
  function queryLogTable(t, target) {
    target %= t.modulus;
    let offset = 0n;
    const walk = [], giants = [];
    for (const s of t.stages) {
      if (target === s.factor) { walk.push([s.modulus, s.divisor, s.factor, target, "一致"]); return {answer: offset, walk, giants}; }
      if (s.divisor === 1n) { walk.push([s.modulus, s.divisor, s.factor, target, "BSGS へ"]); break; }
      if (target % s.divisor) { walk.push([s.modulus, s.divisor, s.factor, target, "割り切れない"]); return {answer: null, walk, giants}; }
      walk.push([s.modulus, s.divisor, s.factor, target, `÷${s.divisor}`]);
      target /= s.divisor; ++offset;
    }
    let current = target * t.inverseFactor % t.reduced;
    for (let i = 0n; i <= t.width; ++i) {
      const j = t.baby.get(current);
      giants.push([i, current, j === undefined ? "—" : j]);
      if (j !== undefined) return {answer: i * t.width + j + offset, walk, giants};
      current = current * t.step % t.reduced;
    }
    return {answer: null, walk, giants};
  }

  // ---- 線形合同方程式（linear_congruence.hpp）-----------------------------------------------
  function linearCongruence(input) {
    const a0 = big(input, "a", I64_MIN, I64_MAX, "a"), b0 = big(input, "b", I64_MIN, I64_MAX, "b"), m = big(input, "modulus", I64_MIN, I64_MAX, "法 m");
    if (m <= 0n) thrown("invalid_argument", "法 m は正にしてください");
    const a = nmod(a0, m), b = nmod(b0, m), {g, rows} = gcdRows(a, m);
    const {steps, emit} = recorder();
    const small = m <= 36n;
    const residues = sol => (small ? [strip(`a·x mod m（x = 0〜${m - 1n}。${sol ? "印は解" : `b = ${b} に一致するところが解`}）`,
      range(0, Number(m)).map(x => a * BigInt(x) % m), {labels: range(0, Number(m)).map(x => `x=${x}`), states: range(0, Number(m)).map(x => (sol && a * BigInt(x) % m === b ? "mark" : ""))})] : []);
    const euclid = table("std::gcd(a, m) の互除法", ["x", "y", "商", "余り"], rows, {empty: "a = 0 なので gcd(0, m) = m です。"});
    emit("a と b を [0, m) に直す", `a = ${a0} → ${a}、b = ${b0} → ${b}（mod ${m}）。a·x ≡ b (mod m) の解を [0, m) で全部求めます。`,
      {a, b, modulus: m}, [vars("入力", [["a", a], ["b", b], ["m", m]]), ...residues(false)]);
    emit(`g = gcd(a, m) = ${g}`, b % g ? `b = ${b} は g = ${g} で割り切れないので、a·x ≡ b は解を持ちません。`
      : `b = ${b} は g で割り切れます。両辺と法を g で割った (a/g)·x ≡ b/g (mod m/g) は解が 1 つに決まり、[0, m) には m/g おきに g = ${g} 個並びます。`,
      {a, b, modulus: m, g}, [euclid, ...residues(false)]);
    if (b % g) {
      emit("nullopt", "解なし（nullopt）を返します。", {g}, [euclid, ...residues(false)]);
      return {steps, answers: {}, result: {result: "nullopt"}, raw: "nullopt"};
    }
    const step = m / g;
    let first = 0n, ext = null;
    if (step !== 1n) {
      ext = extendedGcd(a / g, step);
      first = nmod(b / g, step) * nmod(ext.x, step) % step;
      emit(`a/g = ${a / g} の mod ${step} の逆元は ${nmod(ext.x, step)}`, `mod_inverse(a/g, m/g) を拡張 Euclid で求め、first = (b/g)·逆元 mod (m/g) = ${first}。`,
        {step, inverse: nmod(ext.x, step), first},
        [table(`extended_gcd(${a / g}, ${step})（余りが 0 になったら係数の更新を省いて止める）`, ["r0", "r1", "商", "余り", "次の x", "次の y"], ext.rows), euclid]);
    } else emit("m/g = 1", "法 m/g が 1 なので、すべての x が解です。first = 0、step = 1。", {step, first}, [euclid]);
    const sols = range(0, Number(g < 16n ? g : 16n)).map(t => first + BigInt(t) * step);
    emit(`first = ${first}, step = ${step}, count = ${g}`, `解は first + t·step（0 ≤ t < count）です。${g > 16n ? "先頭の 16 個を並べます。" : ""}`,
      {first, step, count: g}, [strip("解 first + t·step", sols, {labels: sols.map((_, t) => `t=${t}`), states: sols.map(() => "mark")}), ...residues(true)]);
    return {steps, answers: {}, result: {first, step, count: g, solutions: sols.join(", ") + (g > 16n ? ", …" : "")}, raw: `${first} ${step} ${g}`};
  }

  // ---- 中国剰余定理（crt.hpp）---------------------------------------------------------------
  function crt(input) {
    const rs = bigs(input, "residues", 8, I64_MIN, I64_MAX, "剰余"), ms = bigs(input, "moduli", 8, I64_MIN, I64_MAX, "法");
    if (rs.length !== ms.length) thrown("invalid_argument", `剰余（${rs.length} 個）と法（${ms.length} 個）の個数をそろえてください`);
    ms.forEach((m, i) => { if (m <= 0n) thrown("invalid_argument", `${i + 1} 番目の法 ${m} は正にしてください`); });
    let L = 1n;
    for (const n of ms) { L = L / gcd(L, n) * n; if (L > 40n) break; }
    const width = Number(L), showGrid = ms.length > 0 && L <= 40n;
    const gridPanel = hotRow => (showGrid ? [grid(`x ≡ b (mod n) を満たす x（列は x = 0〜${L - 1n}。全部の行で ○ の列が解）`,
      ms.map((n, i) => range(0, width).map(x => (nmod(BigInt(x) - rs[i], n) === 0n ? "○" : "·"))),
      {rowLabels: ms.map((n, i) => `≡ ${nmod(rs[i], n)} mod ${n}`), colLabels: range(0, width).map(String), hot: hotRow === undefined ? [] : range(0, width).map(c => [hotRow, c])})] : []);
    let r = 0n, m = 1n;
    const rows = [], {steps, emit} = recorder();
    const merged = hot => table("併合の記録（r, m は併合後。x ≡ r (mod m) がここまでの式をまとめたもの）", ["i", "b", "n", "g = gcd(m, n)", "b − r", "t", "r", "m"], rows, {hot, empty: "まだ併合していません。"});
    emit("r = 0, m = 1 から始める", `x ≡ 0 (mod 1) はすべての整数です。${ms.length} 本の合同式を 1 本ずつ併合します。${ms.length ? "" : "空の入力は {0, 1} を返します。"}`,
      {r, m}, [merged([]), ...gridPanel()]);
    for (let i = 0; i < ms.length; ++i) {
      const b = nmod(rs[i], ms[i]), n = ms[i], g = gcd(m, n), delta = b - r;
      if (delta % g) {
        rows.push([i, b, n, g, delta, "—", "—", "—"]);
        emit(`b − r = ${delta} が g = ${g} で割り切れない`, `x ≡ ${r} (mod ${m}) と x ≡ ${b} (mod ${n}) は両立しません（どちらも mod ${g} で決まる値が違う）。nullopt を返します。`,
          {i, b, n, g, delta}, [merged(last(rows)), ...gridPanel(i)]);
        return {steps, answers: {}, result: {result: "nullopt"}, raw: "nullopt"};
      }
      const reduced = n / g;
      if (m > I64_MAX / reduced) thrown("overflow_error", `${i + 1} 本目で lcm = ${m}·${reduced} が 2^63 − 1 を超えます`);
      const t = nmod(delta / g, reduced) * modInverse(m / g, reduced) % reduced;
      r += m * t; m *= reduced;
      rows.push([i, b, n, g, delta, t, r, m]);
      emit(`x ≡ ${b} (mod ${n}) を併合 → x ≡ ${r} (mod ${m})`, `x = r + m·t と置くと m·t ≡ b − r (mod n)。g で割って t ≡ ((b − r)/g)·(m/g)⁻¹ (mod n/g) = ${t}。r += m·t、m に n/g を掛けて lcm にします。`,
        {i, g, t, r, m}, [merged(last(rows)), ...gridPanel(i)]);
    }
    emit(`{remainder: ${r}, modulus: ${m}}`, `解は x ≡ ${r} (mod ${m}) です（m は法の lcm）。`, {r, m}, [merged([]), ...gridPanel()]);
    return {steps, answers: {}, result: {remainder: r, modulus: m}, raw: `${r} ${m}`};
  }

  // ---- Garner（garner.hpp）-----------------------------------------------------------------
  function garner(input) {
    const rs = bigs(input, "residues", 8, I64_MIN, I64_MAX, "剰余"), ms = bigs(input, "moduli", 8, I64_MIN, I64_MAX, "法"), target = big(input, "target", I64_MIN, I64_MAX, "target_mod");
    if (rs.length !== ms.length) thrown("invalid_argument", `剰余（${rs.length} 個）と法（${ms.length} 個）の個数をそろえてください`);
    if (target <= 0n) thrown("invalid_argument", "target_mod は正にしてください");
    ms.forEach((m, i) => {
      if (m <= 0n) thrown("invalid_argument", `${i + 1} 番目の法 ${m} は正にしてください`);
      for (let j = 0; j < i; ++j) if (gcd(m, ms[j]) !== 1n) thrown("invalid_argument", `法 ${ms[j]} と ${m} が互いに素ではありません`);
    });
    const mods = [...ms, target], constant = mods.map(() => 0n), coefficient = mods.map(x => 1n % x), digits = [];
    const {steps, emit} = recorder();
    const panels = (i, hot) => [table("constant[j]・coefficient[j]（x₀ + x₁·m₀ + … を確定した桁まで mods[j] で割った余りと、次の桁に掛かる m₀·m₁·… mod mods[j]。最後の行が target_mod）",
      ["j", "mods[j]", "constant[j]", "coefficient[j]"], mods.map((n, j) => [j === mods.length - 1 ? "target" : j, n, constant[j], coefficient[j]]), {hot}),
      strip("確定した混合基数の桁 t（x = t₀ + t₁·m₀ + t₂·m₀m₁ + …）", digits, {labels: digits.map((_, k) => `t${k}`), hot: i === undefined ? [] : [i]})];
    emit("constant = 0, coefficient = 1 から始める", `最小の非負解 x を混合基数 x = t₀ + t₁·m₀ + t₂·m₀m₁ + … で表し、桁 t を前から 1 つずつ決めます。法の積は 64 ビットを超えてもかまいません。`,
      {target}, panels(undefined, []));
    for (let i = 0; i < ms.length; ++i) {
      const t = nmod(nmod(rs[i], mods[i]) - constant[i], mods[i]) * modInverse(coefficient[i], mods[i]) % mods[i];
      digits.push(t);
      for (let j = i + 1; j < mods.length; ++j) {
        constant[j] = (constant[j] + coefficient[j] * t) % mods[j];
        coefficient[j] = coefficient[j] * mods[i] % mods[j];
      }
      emit(`桁 t${i} = ${t}（mod ${mods[i]}）`, `x ≡ ${nmod(rs[i], mods[i])} (mod ${mods[i]}) になるよう t = (b − constant[${i}])·coefficient[${i}]⁻¹ mod ${mods[i]} = ${t}。後ろの j すべてで constant[j] += coefficient[j]·t、coefficient[j] *= ${mods[i]}。`,
        {i, t}, panels(i, range(i + 1, mods.length)));
    }
    const answer = constant[mods.length - 1];
    emit(`garner = ${answer}`, `constant.back() が、最小の非負解 x を target_mod = ${target} で割った余りです。`, {result: answer}, panels(undefined, [mods.length - 1]));
    return {steps, answers: {}, result: {result: answer}, raw: String(answer)};
  }

  // ---- Batch Inversion（batch_inversion.hpp の batch_inverse_mod）------------------------------
  function batchInversion(input) {
    const values = bigs(input, "values", 10, 0n, U64_MAX, "values"), m = big(input, "modulus", 0n, U64_MAX, "法 modulus");
    if (!m) thrown("invalid_argument", "法が 0 です");
    const prefix = [1n % m], result = values.map(() => null), {steps, emit} = recorder();
    let current = null;
    const panels = (hotV, hotP) => [strip("values[i] mod m", values.map(v => v % m), {labels: values.map((_, i) => `i=${i}`), hot: hotV}),
      strip("prefix[i]（values[0..i) の積 mod m）", prefix, {labels: prefix.map((_, i) => `[${i}]`), hot: hotP}),
      strip("result[i]（逆元）", result.map(x => (x === null ? "—" : x)), {labels: values.map((_, i) => `i=${i}`), hot: hotV, states: result.map(x => (x === null ? "" : "mark"))}),
      vars("current（後ろから掛けていく積の逆元）", [["current", current === null ? "—" : current], ["m", m]])];
    emit("prefix[0] = 1 mod m", `${values.length} 個の逆元を、逆元の計算 1 回と掛け算 3(n − 1) 回ほどで求めます。`, {modulus: m}, panels([], [0]));
    if (!values.length) {
      emit("空の入力", "values が空なので空の列を返します（積の逆元は求めません）。", {}, panels([], []));
      return {steps, answers: {}, result: {inverses: "[]"}, raw: ""};
    }
    values.forEach((v, i) => {
      prefix.push(prefix[i] * (v % m) % m);
      emit(`prefix[${i + 1}] = prefix[${i}]·values[${i}] = ${prefix[i + 1]}`, "前から積を取ります。", {i}, panels([i], [i + 1]));
    });
    const total = prefix[values.length];
    if (gcd(total, m) !== 1n) {
      emit("nullopt", `全体の積 ${total} と m の gcd が ${gcd(total, m)} なので、どれかの要素が逆元を持ちません。nullopt を返します。`, {product: total}, panels([], [values.length]));
      return {steps, answers: {}, result: {inverses: "nullopt"}, raw: "nullopt"};
    }
    current = ntInverse(total, m);
    emit(`積の逆元 current = ${current}`, `全体の積 ${total} の逆元を 1 回だけ拡張 Euclid で求めます。current は values[0..n) の積の逆元です。`, {current}, panels([], [values.length]));
    for (let i = values.length - 1; i >= 0; --i) {
      result[i] = current * prefix[i] % m;
      const before = current;
      current = current * (values[i] % m) % m;
      emit(`result[${i}] = current·prefix[${i}] = ${result[i]}`, `current = (values[0..${i + 1}) の積)⁻¹ に prefix[${i}] を掛けると values[${i}]⁻¹ が残ります。次に current に values[${i}] を掛け、values[0..${i}) の積の逆元にします（${before} → ${current}）。`,
        {i, current}, panels([i], [i]));
    }
    return {steps, answers: {}, result: {inverses: result.join(" ")}, raw: result.join(" ")};
  }

  // ---- mod テトレーション（mod_tetration.hpp）----------------------------------------------
  function modTetration(input) {
    const a = big(input, "a", 0n, U64_MAX, "a"), height = big(input, "height", 0n, U64_MAX, "高さ"), m0 = big(input, "modulus", I64_MIN, E12, "法 m");
    if (m0 <= 0n) thrown("invalid_argument", "法 m は正にしてください");
    function capped(h, limit) {
      if (!limit) return 0n;
      if (!h) return limit < 1n ? limit : 1n;
      if (a === 0n) return h % 2n ? 0n : (limit < 1n ? limit : 1n);
      if (a === 1n || limit === 1n) return 1n;
      let value = 1n, needed = 0n;
      while (value < limit) { ++needed; if (value > (limit - 1n) / a) { value = limit; break; } value *= a; }
      const exponent = capped(h - 1n, needed);
      if (exponent >= needed) return limit;
      value = 1n;
      for (let i = 0n; i < exponent; ++i) value *= a;
      return value;
    }
    const levels = [], {steps, emit} = recorder();
    const panel = hot => table("solve(a, h, m) の段（下の段の法は φ(m)。指数がφ以上なら φ を足して戻す）", ["h", "m", "φ(m)", "下の段の値", "min(φ, a↑↑(h−1))", "指数", "値"],
      levels.map(l => [l.h, l.m, l.phi ?? "—", l.below ?? "—", l.cap ?? "—", l.exponent ?? "—", l.value ?? "…"]), {hot});
    emit(`a↑↑h mod m（a = ${a}, h = ${height}, m = ${m0}）`, "a↑↑h = a^(a↑↑(h−1)) です。指数は mod φ(m) で考えればよい（a^e ≡ a^(e mod φ + φ)、e ≥ φ のとき）ので、法を φ, φ(φ), … と小さくしながら下の段へ降ります。",
      {a, height, modulus: m0}, [panel([])]);
    function solve(h, m) {
      const level = {h, m};
      levels.push(level);
      const at = levels.length - 1;
      const base = (value, why) => { level.value = value; emit(`solve(h = ${h}, m = ${m}) = ${value}`, why, {h, m, value}, [panel([at])]); return value; };
      if (m === 1n) return base(0n, "法が 1 なので 0 です。");
      if (!h) return base(1n, "高さ 0 は 1（0↑↑0 も 1）です。");
      if (a === 0n) return base(h % 2n ? 0n : 1n, "a = 0 は 0^0 = 1 なので、高さが奇数なら 0、偶数なら 1 です。");
      if (a === 1n) return base(1n, "a = 1 は何段でも 1 です。");
      const phi = eulerPhi(m);
      level.phi = phi;
      emit(`solve(h = ${h}, m = ${m})：φ(${m}) = ${phi}`, `指数 a↑↑${h - 1n} を mod ${phi} で求めに、下の段へ降ります。`, {h, m, phi}, [panel([at])]);
      let exponent = solve(h - 1n, phi);
      level.below = exponent;
      const c = capped(h - 1n, phi);
      level.cap = c;
      if (c >= phi) exponent += phi;
      level.exponent = exponent;
      const value = powmod(a % m, exponent, m);
      level.value = value;
      emit(`a^${exponent} mod ${m} = ${value}`, `${c >= phi ? `a↑↑${h - 1n} は φ = ${phi} 以上なので、mod φ の値 ${level.below} に φ を足した ${exponent} を指数にします。`
        : `a↑↑${h - 1n} = ${c} は φ = ${phi} 未満なので、そのまま指数にします。`}capped は a↑↑(h−1) を φ で頭打ちにして、巨大な数を作らずに比べます。`,
        {h, m, exponent, value}, [panel([at])]);
      return value;
    }
    const answer = solve(height, m0);
    emit(`mod_tetration = ${answer}`, "一番上の段の値が答えです。", {result: answer}, [panel([0])]);
    return {steps, answers: {}, result: {result: answer}, raw: String(answer)};
  }

  // ---- 整数 k 乗根（basic_utility/integer_kth_root.hpp）---------------------------------------
  function integerKthRoot(input) {
    const n = big(input, "n", 0n, U64_MAX, "n"), k = big(input, "k", 0n, U32_MAX, "k");
    if (!k) thrown("invalid_argument", "k = 0 の根は求めません");
    const history = [], {steps, emit} = recorder();
    let chain = [], lo = 1n, hi = n;
    const panels = () => [table("二分探索（mid^k ≤ n なら lo = mid、そうでなければ hi = mid − 1）", ["lo", "hi", "mid", "mid^k ≤ n"], history, {hot: last(history), empty: "まだ調べていません。"}),
      strip("mid の累乗 mid¹, mid², …（n / mid を超える前に掛けるのを止める）", chain, {labels: chain.map((_, i) => `^${i + 1}`), empty: "まだ調べていません。"})];
    emit(`floor(n^(1/k))（n = ${n}, k = ${k}）`, "x^k ≤ n となる最大の x を求めます。掛ける前に p > n / x を調べるので、64 ビットであふれません。", {n, k}, panels());
    const finish = (x, why) => { emit(`integer_kth_root = ${x}`, why, {result: x}, panels()); return {steps, answers: {}, result: {result: x}, raw: String(x)}; };
    if (n < 2n || k === 1n) return finish(n, n < 2n ? "n < 2 なので n 自身です。" : "k = 1 なので n 自身です。");
    if (k >= 64n) return finish(1n, "k ≥ 64 なら 2^k > n なので 1 です。");
    while (lo < hi) {
      const mid = lo + (hi - lo) / 2n + (hi - lo) % 2n;
      let p = 1n, ok = true;
      chain = [];
      for (let i = 0n; i < k; ++i) { if (p > n / mid) { ok = false; break; } p *= mid; chain.push(p); }
      history.push([lo, hi, mid, ok ? "はい" : "いいえ"]);
      if (ok) lo = mid; else hi = mid - 1n;
      emit(`mid = ${mid}：${ok ? "mid^k ≤ n" : "mid^k > n"}`, ok ? `${mid}^${k} = ${p} ≤ n なので lo = ${mid}。` : `途中で n を超えるので hi = ${mid - 1n}。`, {lo, hi, mid}, panels());
    }
    return finish(lo, "lo = hi になったところが答えです（上側の中点を取るので必ず縮む）。");
  }

  // ---- mod 平方根（mod_sqrt.hpp、Tonelli–Shanks）---------------------------------------------
  function modSqrt(input) {
    const a0 = big(input, "a", I64_MIN, I64_MAX, "a"), p = big(input, "p", I64_MIN, I64_MAX, "法 p");
    if (p < 2n || !isPrime(p)) thrown("invalid_argument", `法 p = ${p} は素数にしてください`);
    const value = nmod(a0, p), rows = [], {steps, emit} = recorder();
    let chain = [];
    const squares = p <= 50n ? [strip(`x² mod p（x = 0〜${p - 1n}。印は a = ${value} に一致する x）`, range(0, Number(p)).map(x => BigInt(x) * BigInt(x) % p),
      {labels: range(0, Number(p)).map(x => `x=${x}`), states: range(0, Number(p)).map(x => (BigInt(x) * BigInt(x) % p === value ? "mark" : ""))})] : [];
    const panels = () => [table("Tonelli–Shanks の状態（x² ≡ a·t を保ち、t の位数を 2^M から下げる）", ["段階", "M", "c", "x", "t"], rows, {hot: last(rows), empty: "まだ始めていません。"}),
      strip("t, t², t⁴, …（1 になるまでの回数 i が t の位数 2^i）", chain, {labels: chain.map((_, i) => `2^${i}`), empty: "—"}), ...squares];
    emit(`x² ≡ ${a0} (mod ${p})`, `a を [0, p) に直すと ${value}。2 つの根 x, p − x のうち小さい方を返します。`, {a: value, p}, panels());
    const finish = (x, why) => { emit(x === null ? "nullopt" : `mod_sqrt = ${x}`, why, {result: x === null ? "nullopt" : x}, panels()); return {steps, answers: {}, result: {result: x === null ? "nullopt" : x}, raw: x === null ? "nullopt" : String(x)}; };
    if (value === 0n || p === 2n) return finish(value, value === 0n ? "a ≡ 0 の根は 0 だけです。" : "p = 2 では x = a が根です。");
    const euler = powmod(value, (p - 1n) / 2n, p);
    emit(`Euler の判定：a^((p−1)/2) = ${euler}`, euler === 1n ? "1 なので a は平方剰余で、根があります。" : "p − 1（≡ −1）なので a は平方非剰余で、根はありません。", {euler}, panels());
    if (euler !== 1n) return finish(null, "nullopt を返します。");
    if (p % 4n === 3n) {
      const x = powmod(value, (p + 1n) / 4n, p);
      rows.push(["p ≡ 3 (mod 4)", "—", "—", x, "—"]);
      return finish(x < p - x ? x : p - x, `p ≡ 3 (mod 4) なので x = a^((p+1)/4) = ${x} が直接の根です（x² = a^((p+1)/2) = a·a^((p−1)/2) = a）。`);
    }
    let odd = p - 1n, order = 0;
    while (odd % 2n === 0n) { odd /= 2n; ++order; }
    let nonresidue = 2n;
    const tested = [];
    while (powmod(nonresidue, (p - 1n) / 2n, p) === 1n) { tested.push(nonresidue); ++nonresidue; }
    let c = powmod(nonresidue, odd, p), x = powmod(value, (odd + 1n) / 2n, p), t = powmod(value, odd, p);
    rows.push(["初期", order, c, x, t]);
    emit(`p − 1 = ${odd}·2^${order}、非剰余 z = ${nonresidue}`, `2 から順に平方非剰余を探しました（${tested.length ? `${list(tested)} は剰余` : "2 がすぐ非剰余"}）。c = z^Q、x = a^((Q+1)/2)、t = a^Q（Q = ${odd}）から始めます。x² = a·t なので t = 1 になれば x が根です。`,
      {Q: odd, M: order, z: nonresidue, c, x, t}, panels());
    while (t !== 1n) {
      let i = 0, square = t;
      chain = [t];
      while (square !== 1n) { square = square * square % p; ++i; chain.push(square); }
      const b = powmod(c, 1n << BigInt(order - i - 1), p);
      x = x * b % p; c = b * b % p; t = t * c % p; order = i;
      rows.push([`i = ${i}`, order, c, x, t]);
      emit(`t の位数は 2^${i}：b = c^(2^(M−i−1)) = ${b}`, `x *= b、c = b²、t *= c で t の位数が 2^${i} 未満に下がります。M = ${i}。`, {i, b, x, c, t, M: order}, panels());
    }
    chain = [];
    return finish(x < p - x ? x : p - x, `t = 1 なので x = ${x} が根です。もう 1 つの根 ${p - x} と比べて小さい方を返します。`);
  }

  // ---- 原始根（primitive_root.hpp）----------------------------------------------------------
  function primitiveRoot(input) {
    const p = big(input, "p", 0n, E12, "p");
    if (!isPrime(p)) thrown("invalid_argument", `p = ${p} は素数ではありません`);
    const {steps, emit} = recorder();
    if (p === 2n) {
      emit("p = 2", "p = 2 の原始根は 1 です。", {p}, [vars("入力", [["p", p]])]);
      emit("primitive_root = 1", "1 を返します。", {result: 1n}, [vars("結果", [["primitive_root", 1n]])]);
      return {steps, answers: {}, result: {result: 1n}, raw: "1"};
    }
    const {g, factors, trials} = primitiveRootOf(p), history = [];
    const powers = cand => (p <= 40n ? [strip(`g = ${cand} の累乗 g^k mod p（k = 1〜${p - 1n}。印は 1。最初の 1 が位数）`, range(1, Number(p)).map(k => powmod(cand, BigInt(k), p)),
      {labels: range(1, Number(p)).map(k => `k=${k}`), states: range(1, Number(p)).map(k => (powmod(cand, BigInt(k), p) === 1n ? "mark" : ""))})] : []);
    const fs = table(`p − 1 = ${p - 1n} の素因数 q`, ["q", "指数"], factors);
    emit(`p − 1 = ${factorText(factors)}`, "g が原始根 ⇔ g の位数が p − 1 ⇔ p − 1 の各素因数 q について g^((p−1)/q) ≢ 1。2 から順に調べます。", {p}, [fs, ...powers(2n)]);
    for (const tr of trials) {
      const bad = tr.tests.find(x => x[2] === 1n);
      history.push([tr.g, tr.good ? "原始根" : `q = ${bad[0]} で 1`]);
      emit(`g = ${tr.g}：${tr.good ? "原始根" : `g^(${bad[1]}) ≡ 1`}`, tr.good ? "どの q でも 1 にならないので、位数は p − 1 です。" : `位数が (p−1)/${bad[0]} の約数なので原始根ではありません。残りの q は調べません。`,
        {g: tr.g}, [table(`g = ${tr.g} の検査`, ["q", "(p−1)/q", "g^((p−1)/q) mod p"], tr.tests, {hot: tr.good ? [] : last(tr.tests)}),
          table("調べた候補", ["g", "結果"], history, {hot: last(history), place: "details"}), ...powers(tr.g)]);
    }
    emit(`primitive_root = ${g}`, "最小の原始根を返します。", {result: g}, [fs, table("調べた候補", ["g", "結果"], history, {hot: last(history), place: "details"}), ...powers(g)]);
    return {steps, answers: {}, result: {result: g}, raw: String(g)};
  }

  // ---- Carmichael 関数と乗法的位数（multiplicative_order.hpp）----------------------------------
  function multiplicativeOrder(input) {
    const a = big(input, "a", 0n, U64_MAX, "a"), m = big(input, "modulus", 0n, E12, "法 m");
    if (!m) thrown("invalid_argument", "法が 0 です");
    const parts = [], tests = [], {steps, emit} = recorder();
    const panels = () => [table("λ(m)：素数冪ごとの λ(p^e) の lcm（2^e, e ≥ 3 は半分）", ["p", "e", "λ(p^e)", "ここまでの lcm"], parts, {hot: last(parts), empty: "m = 1 なので λ = 1 です。"}),
      table("位数の絞り込み（a^(order/p) ≡ 1 なら order /= p）", ["p", "order", "order/p", "a^(order/p) mod m", "結果"], tests, {hot: last(tests), empty: "まだ調べていません。"})];
    emit(`λ(${m}) と a = ${a} の位数`, "Carmichael 関数 λ(m) は、m と互いに素なすべての a で a^λ ≡ 1 となる最小の指数です。位数は λ の約数なので、λ から素因数を外していきます。", {a, modulus: m}, panels());
    let lambda = 1n;
    for (const [p, e] of factorize(m)) {
      let value = p - 1n;
      for (let i = 1; i < e; ++i) value *= p;
      if (p === 2n && e >= 3) value /= 2n;
      lambda = lambda / gcd(lambda, value) * value;
      parts.push([p, e, value, lambda]);
      emit(`λ(${p}^${e}) = ${value} → λ = ${lambda}`, p === 2n && e >= 3 ? "2^e（e ≥ 3）は φ の半分です（単数群が巡回群でないため）。" : "奇素数冪と 2, 4 は φ(p^e) = p^(e−1)(p − 1) です。", {lambda}, panels());
    }
    const result = {lambda};
    if (gcd(a, m) !== 1n) {
      emit("位数は nullopt", `gcd(a, m) = ${gcd(a, m)} ≠ 1 なので、a^k ≡ 1 となる k はありません。`, {gcd: gcd(a, m)}, panels());
      return {steps, answers: {}, result: {...result, order: "nullopt"}, raw: `${lambda} nullopt`};
    }
    let order = lambda;
    for (const [p] of factorize(order)) {
      while (order % p === 0n) {
        const v = powmod(a % m, order / p, m), ok = v === 1n % m;
        tests.push([p, order, order / p, v, ok ? "割る" : "止める"]);
        emit(`p = ${p}：a^${order / p} = ${v}`, ok ? `1 なので位数は ${order / p} の約数です。order = ${order / p}。` : `1 ではないので、p = ${p} はこれ以上外せません。`, {p, order}, panels());
        if (!ok) break;
        order /= p;
      }
    }
    emit(`multiplicative_order = ${order}`, "λ の素因数をすべて調べ終えた order が、a の位数です。", {order}, panels());
    return {steps, answers: {}, result: {...result, order}, raw: `${lambda} ${order}`};
  }

  // ---- Lucas の定理（lucas.hpp）-------------------------------------------------------------
  function lucas(input) {
    const p = big(input, "prime", I32_MIN, 100000n, "素数 p"), n0 = big(input, "n", 0n, U64_MAX, "n"), k0 = big(input, "k", 0n, U64_MAX, "k");
    if (p < 2n || !isPrime(p)) thrown("invalid_argument", `法 p = ${p} は素数にしてください`);
    const P = Number(p), fact = [1];
    for (let i = 1; i < P; ++i) fact.push(fact[i - 1] * i % P);
    const powN = (a, e) => { let r = 1; for (; e; e >>= 1, a = a * a % P) if (e & 1) r = r * a % P; return r; };
    const inv = range(0, P).map(() => 0);
    inv[P - 1] = powN(fact[P - 1], P - 2);
    for (let i = P - 1; i > 0; --i) inv[i - 1] = inv[i] * i % P;
    const binom = (a, b) => (b > a ? 0 : fact[a] * inv[b] % P * inv[a - b] % P);
    const rows = [], {steps, emit} = recorder();
    const pascal = (hot) => (P <= 13 ? [grid(`C(a, b) mod ${P}（行 a、列 b。強調は今の桁）`, range(0, P).map(a => range(0, P).map(b => (b > a ? "" : binom(a, b)))),
      {rowLabels: range(0, P).map(String), colLabels: range(0, P).map(String), hot})] : []);
    const panels = hot => [table("p 進の桁ごとの二項係数（下の桁から）", ["桁", "n の桁 a", "k の桁 b", "C(a, b) mod p", "ここまでの積"], rows, {hot: last(rows), empty: "まだ調べていません。"}), ...pascal(hot)];
    emit(`C(${n0}, ${k0}) mod ${p}`, `階乗表は 0〜p − 1 まで（O(p)）。n と k を p 進で表し、桁ごとの C(n_i, k_i) を掛けます（Lucas の定理）。`, {n: n0, k: k0, p}, panels([]));
    const finish = (v, why) => { emit(`= ${v}`, why, {result: v}, panels([])); return {steps, answers: {}, result: {result: v}, raw: String(v)}; };
    if (k0 > n0) return finish(0, "k > n なので 0 です。");
    let n = n0, k = k0, result = 1;
    while (n || k) {
      const a = Number(n % p), b = Number(k % p);
      if (b > a) {
        rows.push([rows.length, a, b, 0, 0]);
        emit(`桁 ${rows.length - 1}：b = ${b} > a = ${a}`, "この桁の C(a, b) が 0 なので、全体も 0 です。", {a, b}, panels([[a, b]]));
        return finish(0, "0 を返します。");
      }
      result = result * binom(a, b) % P;
      rows.push([rows.length, a, b, binom(a, b), result]);
      emit(`桁 ${rows.length - 1}：C(${a}, ${b}) = ${binom(a, b)}`, `積は ${result}。n と k を p で割って次の桁へ。`, {a, b, result}, panels([[a, b]]));
      n /= p; k /= p;
    }
    return finish(result, "すべての桁を掛け終えました。");
  }

  // ---- 離散対数（discrete_log.hpp、BSGS）----------------------------------------------------
  function discreteLog(input) {
    let a = big(input, "a", I64_MIN, I64_MAX, "a"), b = big(input, "b", I64_MIN, I64_MAX, "b");
    const m0 = big(input, "modulus", I64_MIN, 10000n, "法 m");
    if (m0 <= 0n) thrown("invalid_argument", "法 m は正にしてください");
    let modulus = m0;
    a = nmod(a, modulus); b = nmod(b, modulus);
    let factor = 1n % modulus, offset = 0n;
    const stages = [], babyRows = [], giants = [], {steps, emit} = recorder();
    let found = -1;
    const panels = () => [table("gcd を外す段（a^x ≡ b を a/g·a^(x−1) ≡ b/g (mod m/g) に直す）", ["offset", "g", "m", "b", "factor"], stages, {hot: last(stages), empty: "a と m が互いに素なので外す段はありません。"}),
      table("baby step：a^j mod m（同じ値は最初の j だけ）", ["j", "a^j"], babyRows, {hot: found >= 0 ? [found] : [], empty: "まだ作っていません。", place: babyRows.length > 12 ? "details" : undefined}),
      table("giant step：target·(a^(−w))^i", ["i", "値", "baby の j"], giants, {hot: last(giants), empty: "まだ始めていません。"})];
    emit(`a^x ≡ b (mod ${m0})（a = ${a}, b = ${b}）`, "最小の x ≥ 0 を求めます。a と m が互いに素でないときは、先に gcd を外します。", {a, b, modulus: m0}, panels());
    const finish = (x, why) => { emit(x === null ? "nullopt" : `discrete_log = ${x}`, why, {result: x === null ? "nullopt" : x}, panels()); return {steps, answers: {}, result: {result: x === null ? "nullopt" : x}, raw: x === null ? "nullopt" : String(x)}; };
    for (;;) {
      if (b === factor) return finish(offset, `b = factor = ${factor} なので x = offset = ${offset} が答えです。`);
      const g = gcd(a, modulus);
      if (g === 1n) break;
      if (b % g) return finish(null, `b = ${b} が g = ${g} で割り切れないので、解はありません。`);
      b /= g; modulus /= g; ++offset;
      factor = nmod(factor, modulus) * nmod(a / g, modulus) % modulus;
      stages.push([offset, g, modulus, b, factor]);
      emit(`g = ${g} を外す`, `x ≥ 1 なら a^x = a·a^(x−1)。両辺と法を g で割り、factor に a/g を掛けます（offset = ${offset}）。`, {g, modulus, b, factor, offset}, panels());
    }
    if (b === 0n) return finish(null, "b = 0 で、a と m が互いに素なので解はありません。");
    const target = b * modInverse(factor, modulus) % modulus;
    let width = isqrt(modulus);
    if (width * width < modulus) ++width;
    const baby = new Map();
    let power = 1n % modulus;
    for (let j = 0n; j < width; ++j) { if (!baby.has(power)) baby.set(power, j); babyRows.push([j, power]); power = power * nmod(a, modulus) % modulus; }
    const step = modInverse(powmod(a, width, modulus), modulus);
    emit(`baby step を ${width} 個（w = ⌈√${modulus}⌉）`, `target = b·factor⁻¹ = ${target}。a^(i·w + j) ≡ target ⇔ target·(a^(−w))^i ≡ a^j なので、a^j（j < w）を表に入れ、左辺を i = 0, 1, … と表で探します。a^(−w) = ${step}。`,
      {target, w: width, step}, panels());
    let current = target;
    for (let i = 0n; i <= width; ++i) {
      const j = baby.get(current);
      giants.push([i, current, j === undefined ? "—" : j]);
      if (j !== undefined) {
        found = Number(j);
        return finish(offset + i * width + j, `${current} が表にあります（j = ${j}）。x = offset + i·w + j = ${offset} + ${i}·${width} + ${j}。i を小さい順、j は最初の値なので最小の x です。`);
      }
      emit(`i = ${i}：${current} は表にない`, "a^(−w) を掛けて次の i へ。", {i, current}, panels());
      current = current * step % modulus;
    }
    return finish(null, `i = 0〜${width} で見つからないので、解はありません。`);
  }

  // ---- 再利用できる離散対数表（discrete_log_table.hpp）---------------------------------------
  function discreteLogTable(input) {
    const base = big(input, "base", 0n, U64_MAX, "base"), modulus = big(input, "modulus", 0n, 10000n, "法 modulus");
    const ops = readOps(input, {query: 1}, 8, 10n ** 15n, "target");
    if (!modulus) thrown("invalid_argument", "法が 0 です");
    const t = makeLogTable(base, modulus), answers = {}, {steps, emit} = recorder();
    const stageRows = t.stages.map(s => [s.modulus, s.divisor, s.factor]);
    const babyRows = [...t.baby].map(([v, j]) => [j, v]);
    const stagePanel = hot => table("段（modulus, divisor = gcd(base, modulus), factor）", ["modulus", "divisor", "factor"], stageRows, {hot});
    const babyPanel = hot => table(`baby step：base^j mod ${t.reduced}`, ["j", "base^j"], babyRows, {hot, empty: "法が 1 まで縮んだので表は作りません。", place: babyRows.length > 12 ? "details" : undefined});
    emit("段を作る", `base = ${t.base}（mod ${modulus}）。gcd(base, modulus) ≠ 1 の間、法を gcd で割り、factor に base/g を掛けた段を積みます。最後の法 ${t.reduced} では base が可逆です。`, {base: t.base, modulus, reduced: t.reduced},
      [stagePanel(range(0, stageRows.length)), babyPanel([])], -1);
    if (t.reduced !== 1n) {
      emit(`baby step を ${t.width} 個`, `w = ⌈√${t.reduced}⌉ = ${t.width}。base^j（j < w）を表にし、step = base^(−w) = ${t.step}、factor⁻¹ = ${t.inverseFactor} も前計算します。query のたびにこの表を使い回します。`,
        {width: t.width, step: t.step, inverse_factor: t.inverseFactor}, [stagePanel([]), babyPanel([])], -1);
    }
    const raw = [];
    ops.forEach(([, target], k) => {
      const q = queryLogTable(t, target), ans = q.answer === null ? "nullopt" : String(q.answer);
      answers[k] = ans;
      raw.push(q.answer === null ? "-1" : ans);
      const hit = q.giants.length && q.answer !== null ? babyRows.findIndex(r => r[0] === q.giants[q.giants.length - 1][2]) : -1;
      emit(`query(${target}) = ${ans}`, q.giants.length ? `段を下りて残りを BSGS で探しました（giant step ${q.giants.length} 回）。` : q.answer === null ? "段の途中で割り切れなくなったので nullopt です。" : "段の factor に一致したので、その段の番号が答えです。",
        {target, answer: ans}, [table(`query(${target}) の段の下り方`, ["modulus", "divisor", "factor", "target", "結果"], q.walk, {hot: last(q.walk)}),
          table("giant step（target·factor⁻¹·step^i）", ["i", "値", "baby の j"], q.giants, {hot: last(q.giants), empty: "BSGS まで進みませんでした。"}), babyPanel(hit >= 0 ? [hit] : [])], k);
    });
    return {steps, answers, result: {baby_steps: t.baby.size}, raw: raw.join(" ")};
  }

  // ---- mod k 乗根（mod_kth_root.hpp）-------------------------------------------------------
  function modKthRoot(input) {
    const a0 = big(input, "a", 0n, U64_MAX, "a"), k = big(input, "k", 0n, U64_MAX, "k"), p = big(input, "prime", 0n, 20000n, "素数 p");
    if (!isPrime(p)) thrown("invalid_argument", `法 ${p} は素数にしてください`);
    const a = a0 % p, {steps, emit} = recorder(), info = [];
    let roots = [];
    const table1 = () => vars("計算した値", info);
    const powers = () => (p <= 40n ? [strip(`x^k mod p（x = 0〜${p - 1n}。印は a = ${a} に一致する x。x^0 は 0 も含め 1）`, range(0, Number(p)).map(x => powmod(BigInt(x), k, p)),
      {labels: range(0, Number(p)).map(x => `x=${x}`), states: range(0, Number(p)).map(x => (powmod(BigInt(x), k, p) === a ? "mark" : ""))})] : []);
    const panels = () => [table1(), strip("根（enumerate() は昇順）", roots, {states: roots.map(() => "mark"), empty: "根はありません。"}), ...powers()];
    emit(`x^${k} ≡ ${a0} (mod ${p})`, `a mod p = ${a}。0 でない根は原始根 g の累乗 g^y で、y·k ≡ log_g a (mod p − 1) を解けば全部求まります。`, {a, k, p}, panels());
    const done = (r, why) => {
      roots = [];
      if (r.zero) roots.push(0n);
      let x = r.first;
      for (let j = 0n; j < r.count; ++j) { roots.push(x); x = x * r.ratio % p; }
      roots.sort((x, y) => (x < y ? -1 : x > y ? 1 : 0));
      emit(`根は ${roots.length} 個`, why, {first: r.first, ratio: r.ratio, count: r.count, zero: r.zero}, panels());
      return {steps, answers: {}, result: {roots: roots.join(" ") || "なし", first: r.first, ratio: r.ratio, count: r.count, zero: String(r.zero)},
        raw: `${r.zero ? 1 : 0} ${r.first} ${r.ratio} ${r.count} | ${roots.join(" ")}`};
    };
    if (k === 0n) {
      if (a === 1n) return done({zero: true, first: 1n, ratio: primitiveRootOf(p).g, count: p - 1n}, "k = 0 で a = 1 なので、0 も含めすべての x が根です（x^0 = 1）。");
      return done({zero: false, first: 0n, ratio: 1n, count: 0n}, "k = 0 では x^0 = 1 なので、a ≠ 1 の根はありません。");
    }
    if (a === 0n) return done({zero: true, first: 0n, ratio: 1n, count: 0n}, "a = 0 の根は 0 だけです（p は素数）。");
    const pr = primitiveRootOf(p), gen = pr.g, order = p - 1n;
    info.push(["原始根 g", gen]);
    emit(`原始根 g = ${gen}`, `primitive_root(p) で最小の原始根を求めました（${pr.trials.length} 個の候補を調べた）。`, {g: gen}, panels());
    const t = makeLogTable(gen, p), q = queryLogTable(t, a), log = q.answer;
    info.push(["log_g a", log]);
    emit(`log_g a = ${log}`, `DiscreteLogTable(g, p).query(a)：baby step ${t.baby.size} 個、giant step ${q.giants.length} 回で g^${log} ≡ ${a}。`, {log}, panels());
    const g = gcd(k, order);
    info.push(["gcd(k, p − 1)", g]);
    if (log % g) return done({zero: false, first: 0n, ratio: 1n, count: 0n}, `y·k ≡ ${log} (mod ${order}) は、${log} が gcd = ${g} で割り切れないので解けません。根はありません。`);
    const period = order / g, exponent = (log / g % period) * ntInverse(k / g % period, period) % period;
    const first = powmod(gen, exponent, p), ratio = powmod(gen, period, p);
    info.push(["period = (p − 1)/gcd", period], ["y₀", exponent], ["first = g^y₀", first], ["ratio = g^period", ratio]);
    emit(`y ≡ ${exponent} (mod ${period})`, `両辺を gcd = ${g} で割って y ≡ (log/g)·(k/g)⁻¹ (mod ${period})。根は first = g^y₀ に ratio = g^period を掛けていった ${g} 個です。`, {exponent, first, ratio, count: g}, panels());
    return done({zero: false, first, ratio, count: g}, "first·ratio^j（0 ≤ j < count）を並べ、昇順にします。");
  }

  const MODELS = {linear_congruence: linearCongruence, crt, garner, batch_inversion: batchInversion, mod_tetration: modTetration, integer_kth_root: integerKthRoot,
    mod_sqrt: modSqrt, primitive_root: primitiveRoot, multiplicative_order: multiplicativeOrder, lucas, discrete_log: discreteLog, discrete_log_table: discreteLogTable, mod_kth_root: modKthRoot};
  const helpers = {clone, fail, thrown, range, list, toBig, big, bigs, readOps, recorder, strip, table, grid, vars, last, abs, nmod, gcd, powmod, isqrt, isPrime, factorize, factorText,
    extendedGcd, modInverse, ntInverse, eulerPhi, primitiveRootOf, I32_MIN, I32_MAX, U32_MAX, I64_MIN, I64_MAX, U64_MAX, E12, showBound};
  const api = {MODES: Object.keys(MODELS), helpers, run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    const out = MODELS[id](input || {});
    out.result = clone(out.result);
    return out;
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.NTModular = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
