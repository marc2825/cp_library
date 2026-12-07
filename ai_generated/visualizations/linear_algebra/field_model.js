// 線形代数（linear_algebra）のうち、体（素数 mod・double）の上で計算する 12 件の教材用モデル
// （逆行列・GF(2) の連立方程式・部分空間の交差・特性多項式（Hessenberg と Krylov）・最小多項式・Frobenius 標準形・
// 疎行列・ブラックボックス線形代数・Wiedemann 法・低ランク更新・有限体の拡大）。描画から独立し、ブラウザと Node.js の両方で検証する。
// それぞれ linear_algebra/*.hpp の C++ と同じ式・同じ順序・同じ分岐・同じ例外の条件で動かす（法の値は BigInt、double は Number）。
// 乱数を使う API（wiedemann_solve・characteristic_polynomial_fast）は、C++ と同じ std::mt19937_64 と
// libstdc++ の std::uniform_int_distribution<int>（128 ビット積による Lemire 法）で同じ乱数を引く。
// integer_model.js（LinearAlgebraInteger）はここの部品（helpers：Smith 標準形の変形など）を使う。
//
//   LinearAlgebraField.run(id, input) → {steps, answers, result, raw}（raw は C++ ドライバの出力と同じ書式）
(function (root) {
  "use strict";
  const NTM = typeof module !== "undefined" && module.exports ? require("../number_theory_basic/modular_model.js") : root.NTModular;
  const {clone, fail, thrown, range, toBig, big, recorder, strip, table, grid, vars, nmod, I32_MIN, I32_MAX, I64_MIN, I64_MAX, U64_MAX} = NTM.helpers;
  const S = x => String(x);
  const join = xs => xs.map(S).join(" ");
  const list = xs => (xs.length ? join(xs) : "（空）");
  const MASK64 = U64_MAX, MAX_STEPS = 400;

  // ---- 法（テンプレート引数 Mod）と体 ---------------------------------------------------------------
  const PRIMES = ["998244353", "1000000007", "101", "97", "17", "7", "5", "3", "2"], ANY = [...PRIMES, "12", "1"];
  // linear_recurrence_detail::Arithmetic<Mod>（norm・add・sub・mul・inverse）。inverse は a^(Mod − 2) で、0 の逆元は調べない
  function arithmetic(key) {
    const p = BigInt(key);
    const inv = a => { let r = 1n; for (let e = p - 2n; e > 0n; e >>= 1n, a = a * a % p) if (e & 1n) r = r * a % p; return r; };
    return {p, key, norm: x => nmod(x, p), add: (a, b) => (a + b) % p, sub: (a, b) => nmod(a - b, p), mul: (a, b) => a * b % p, inv};
  }
  function modulus(input, {prime = true, def = "998244353", what = "この API"} = {}) {
    const key = String(input.mod === undefined || input.mod === "" ? def : input.mod);
    if (!ANY.includes(key)) fail(`法 Mod は ${ANY.join("・")} から選んでください。`);
    if (prime && !PRIMES.includes(key)) fail(`法 ${key} は素数ではないので、${what}はコンパイルできません（C++ の static_assert で止まります）。`);
    return arithmetic(key);
  }
  // 行列の要素の体。PrimeField<Mod>（*_mod<Mod> の中で使う型）か double（epsilon で 0 とみなす）
  function primeField(F) {
    return {real: false, F, zero: 0n, one: 1n % F.p, isZero: x => x === 0n, exact: x => x === 0n, add: F.add, sub: F.sub, mul: F.mul,
      // PrimeField の operator/：0 で割ると domain_error。消去では T(1) / divisor を掛ける
      inverse: b => { if (b === 0n) thrown("domain_error", "素数体で 0 で割りました"); return F.inv(b); },
      div: (a, b) => F.mul(a, F.inv(b)), show: S, raw: S, name: `PrimeField<${F.key}>`};
  }
  const nonFinite = () => thrown("overflow_error", "途中の値が有限でなくなりました（matrix arithmetic became nonfinite）");
  const finite = x => (Number.isFinite(x) ? x : nonFinite());
  function showReal(x) {
    if (Object.is(x, -0)) return "0";
    if (Number.isInteger(x) && Math.abs(x) < 1e15) return String(x);
    return String(Number(x.toPrecision(6)));
  }
  function realField(eps) {
    return {real: true, eps, zero: 0, one: 1, isZero: x => Math.abs(x) <= eps, exact: x => x === 0, add: (a, b) => finite(a + b), sub: (a, b) => finite(a - b),
      mul: (a, b) => finite(a * b), div: (a, b) => finite(a / b), show: showReal, raw: x => (Object.is(x, -0) ? "0" : String(x)), name: "double"};
  }
  // 「法」欄で double を選べる API（matrix_inverse・characteristic_polynomial）
  function scalar(input, {real = false, epsilon = false} = {}) {
    if (real && String(input.mod) === "double") {
      const eps = epsilon ? Number(String(input.epsilon === undefined || input.epsilon === "" ? "1e-10" : input.epsilon).trim()) : 0;
      if (epsilon && Number.isNaN(eps) && !/^nan$/i.test(String(input.epsilon).trim())) fail("epsilon は数にしてください。");
      return realField(eps);
    }
    return primeField(modulus(input));
  }

  // ---- 入力 -------------------------------------------------------------------------------------
  const realToken = t => /^[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?$/.test(t) || /^[-+]?(inf|infinity|nan)$/i.test(t);
  const toReal = t => (/^[-+]?inf(inity)?$/i.test(t) ? (t.startsWith("-") ? -Infinity : Infinity) : /nan/i.test(t) ? NaN : Number(t));
  // 行列：1 行が 1 つの行（Matrix のコンストラクタは行の長さがそろわないと invalid_argument）。0 行の行列は 0×0
  function readMatrix(input, key, name, {K = null, lo = I32_MIN, hi = I32_MAX, typeName = "int", max = 5} = {}) {
    const rows = input[key] === undefined ? [] : input[key];
    if (!Array.isArray(rows) || rows.some(r => !Array.isArray(r))) fail(`${name}は 1 行に 1 つの行を空白区切りで書いてください。`);
    if (rows.length > max || rows.some(r => r.length > max)) fail(`図では${name}を ${max}×${max} までにしています。`);
    if (rows.some(r => !r.length)) fail(`${name}に値の無い行があります。`);
    const data = rows.map((r, i) => r.map((x, j) => {
      const where = `${name}の (${i}, ${j}) 成分`;
      if (K && K.real) { const t = String(x).trim(); if (!realToken(t)) fail(`${where}は数にしてください。`); return toReal(t); }
      const v = toBig(x, where);
      if (v < lo || v > hi) fail(`${where}は ${typeName}（${lo === I32_MIN ? "−2^31〜2^31 − 1" : lo === I64_MIN ? "−2^63〜2^63 − 1" : `${lo}〜${hi}`}）にしてください。`);
      return v;
    }));
    const cols = data.length ? data[0].length : 0;
    if (data.some(r => r.length !== cols)) thrown("invalid_argument", `${name}の行の長さがそろっていません（matrix rows must have equal lengths）`);
    return {rows: data.length, cols, data};
  }
  function readVector(input, key, name, {K = null, lo = I32_MIN, hi = I32_MAX, typeName = "int（−2^31〜2^31 − 1）", max = 8} = {}) {
    const xs = input[key] === undefined ? [] : input[key];
    if (!Array.isArray(xs)) fail(`${name}は空白区切りの値にしてください。`);
    if (xs.length > max) fail(`図では${name}を ${max} 個までにしています。`);
    return xs.map((x, i) => {
      if (K && K.real) { const t = String(x).trim(); if (!realToken(t)) fail(`${name}の ${i + 1} 番目は数にしてください。`); return toReal(t); }
      const v = toBig(x, `${name}の ${i + 1} 番目`);
      if (v < lo || v > hi) fail(`${name}の ${i + 1} 番目は ${typeName}にしてください。`);
      return v;
    });
  }
  const checkFinite = values => { for (const x of values) if (!Number.isFinite(x)) thrown("invalid_argument", "行列の値が有限ではありません（matrix input must be finite）"); };
  function choice(input, key, options, def, name) {
    const v = String(input[key] === undefined || input[key] === "" ? def : input[key]);
    if (!options.includes(v)) fail(`${name}は ${options.join("・")} から選んでください。`);
    return v;
  }
  function count(input, key, name, lo, hi, def) {
    const v = input[key] === undefined || input[key] === "" ? BigInt(def) : toBig(input[key], name);
    if (v < BigInt(lo) || v > BigInt(hi)) fail(`${name}は ${lo}〜${hi} の整数にしてください。`);
    return v;
  }

  // ---- 表示の部品 ---------------------------------------------------------------------------------
  const zeros = (r, c, z) => range(0, r).map(() => Array(c).fill(z));
  const identity = (n, K) => range(0, n).map(i => range(0, n).map(j => (i === j ? K.one : K.zero)));
  const show = (rows, f = S) => rows.map(r => r.map(f));
  const rowsRaw = (rows, f = S) => (rows.length ? rows.map(r => r.map(f).join(" ")).join("; ") : "(0x0)");
  const matGrid = (title, rows, f, opts = {}) => grid(title, show(rows, f), opts);
  const xs = n => range(0, n).map(j => `x${j}`);
  // 昇冪の係数列を多項式の文字列に（[3, 0, 1] → x^2 + 3）
  function polyText(a, v = "x") {
    let out = "";
    for (let i = a.length - 1; i >= 0; --i) {
      const c = a[i];
      if (c === 0n || c === 0) continue;
      const neg = c < 0, m = neg ? -c : c, mono = i === 0 ? "" : i === 1 ? v : `${v}^${i}`;
      const term = mono ? (m === 1n || m === 1 ? mono : `${m}${mono}`) : S(m);
      out += out ? (neg ? " − " : " + ") + term : (neg ? "−" : "") + term;
    }
    return out || "0";
  }
  // 手順が多すぎるときは途中を省く（計算は最後まで行う）
  function limited(emit) {
    let n = 0;
    return (...args) => { if (++n <= MAX_STEPS) emit(...args); else if (n === MAX_STEPS + 1) emit("（以降の手順は省略）", `手順が ${MAX_STEPS} を超えたので、途中の表示を省きます。計算は最後まで行い、結果を表示します。`, {}, [vars("省略", [["表示した手順", S(MAX_STEPS)]])]); };
  }

  // ---- 乱数：std::mt19937_64 と std::uniform_int_distribution<int>（libstdc++）--------------------------
  function mt19937_64(seed) {
    const N = 312, M = 156, A = 0xB5026F5AA96619E9n, UPPER = 0xFFFFFFFF80000000n, LOWER = 0x7FFFFFFFn, mt = Array(N);
    mt[0] = BigInt(seed) & MASK64;
    for (let i = 1; i < N; ++i) mt[i] = (6364136223846793005n * (mt[i - 1] ^ (mt[i - 1] >> 62n)) + BigInt(i)) & MASK64;
    let index = N;
    return () => {
      if (index >= N) {
        for (let i = 0; i < N; ++i) {
          const x = (mt[i] & UPPER) | (mt[(i + 1) % N] & LOWER);
          mt[i] = mt[(i + M) % N] ^ (x >> 1n) ^ (x & 1n ? A : 0n);
        }
        index = 0;
      }
      let y = mt[index++];
      y ^= (y >> 29n) & 0x5555555555555555n;
      y ^= (y << 17n) & 0x71D67FFFEDA60000n;
      y ^= (y << 37n) & 0xFFF7EEE000000000n;
      y ^= y >> 43n;
      return y;
    };
  }
  // uniform_int_distribution<int>(0, Mod − 1)：64 ビットの乱数 × Mod の 128 ビット積の上位（下位が閾値未満なら引き直す）
  function uniform(next, range) {
    let product = next() * range, low = product & MASK64;
    if (low < range) {
      const threshold = ((MASK64 + 1n) - range) % range;
      while (low < threshold) { product = next() * range; low = product & MASK64; }
    }
    return product >> 64n;
  }

  // ---- 共通の計算 ---------------------------------------------------------------------------------
  // gauss_jordan.hpp の linear_algebra_detail::solve（trace があれば行操作ごとに呼ぶ）
  function solve(K, a, b, trace) {
    const rows = a.length, cols = rows ? a[0].length : 0, r = a.map((row, i) => [...row, b[i]]);
    let rank = 0;
    const pivots = [];
    for (let col = 0; col < cols && rank < rows; ++col) {
      let pivot = rank;
      if (K.real) { for (let i = rank + 1; i < rows; ++i) if (Math.abs(r[i][col]) > Math.abs(r[pivot][col])) pivot = i; }
      else while (pivot < rows && K.isZero(r[pivot][col])) ++pivot;
      if (pivot === rows || K.isZero(r[pivot][col])) {
        for (let i = rank; i < rows; ++i) r[i][col] = K.zero;
        if (trace) trace("skip", {r, col, rank});
        continue;
      }
      const row = rank;
      if (pivot !== row) [r[row], r[pivot]] = [r[pivot], r[row]];
      const divisor = r[row][col];
      if (K.real) for (let j = col + 1; j <= cols; ++j) r[row][j] = K.div(r[row][j], divisor);
      else { const inv = K.inverse(divisor); for (let j = col + 1; j <= cols; ++j) r[row][j] = K.mul(r[row][j], inv); }
      r[row][col] = K.one;
      for (let i = 0; i < rows; ++i) if (i !== row) {
        const factor = r[i][col];
        for (let j = col + 1; j <= cols; ++j) r[i][j] = K.sub(r[i][j], K.mul(factor, r[row][j]));
        r[i][col] = K.zero;
      }
      pivots.push(col); ++rank;
      if (trace) trace("pivot", {r, col, rank, pivot, row, divisor});
    }
    const out = {status: "no_solution", rank, pivots, reduced: r, particular: [], basis: []};
    for (let i = rank; i < rows; ++i) if (!K.isZero(r[i][cols])) return out;
    out.status = rank === cols ? "unique" : "multiple";
    out.particular = Array(cols).fill(K.zero);
    for (let i = 0; i < rank; ++i) out.particular[pivots[i]] = r[i][cols];
    for (let col = 0, p = 0; col < cols; ++col) {
      if (p < rank && pivots[p] === col) { ++p; continue; }
      const v = Array(cols).fill(K.zero);
      v[col] = K.one;
      for (let i = 0; i < rank; ++i) v[pivots[i]] = K.sub(v[pivots[i]], r[i][col]);
      out.basis.push(v);
    }
    return out;
  }
  // inverse.hpp の linear_algebra_detail::inverse（emit があれば手順を残す）。逆行列が無ければ null
  function invert(K, input, emit) {
    const n = input.length, a = input.map(r => r.slice()), res = identity(n, K);
    const panel = (hot = []) => grid("[A | 結果]（左が A、右が単位行列から始めた結果）", show(a.map((r, i) => [...r, ...res[i]]), K.show),
      {colLabels: [...range(0, n).map(j => `A${j}`), ...range(0, n).map(j => `R${j}`)], hot});
    if (emit) emit("[A | I] から始める", "A を行基本変形で単位行列にすると、同じ変形を受けた右側が A⁻¹ になります。", {n}, [panel()]);
    for (let col = 0; col < n; ++col) {
      let pivot = col;
      if (K.real) { for (let row = col + 1; row < n; ++row) if (Math.abs(a[row][col]) > Math.abs(a[pivot][col])) pivot = row; }
      else while (pivot < n && K.isZero(a[pivot][col])) ++pivot;
      if (pivot === n || K.isZero(a[pivot][col])) {
        if (emit) emit(`列 ${col}：pivot が無い → 特異`, K.real ? `行 ${col} 以降で |A(i, ${col})| が最大のものも epsilon = ${K.eps} 以下です。逆行列は無いので nullopt を返します。`
          : `行 ${col} 以降の A(i, ${col}) がすべて 0 です。逆行列は無いので nullopt を返します。`, {col}, [panel(range(col, n).map(i => [i, col]))]);
        return null;
      }
      if (pivot !== col) {
        [a[col], a[pivot]] = [a[pivot], a[col]];
        [res[col], res[pivot]] = [res[pivot], res[col]];
        if (emit) emit(`列 ${col}：行 ${col} と行 ${pivot} を入れ替える`, K.real ? "行 col 以降で絶対値が最大の値を pivot にします（部分ピボット選択）。" : "行 col から下へ、最初の 0 でない値を pivot にします。",
          {col, pivot}, [panel([[col, col]])]);
      }
      const divisor = a[col][col];
      if (K.real) {
        for (let j = col + 1; j < n; ++j) a[col][j] = K.div(a[col][j], divisor);
        for (let j = 0; j < n; ++j) res[col][j] = K.div(res[col][j], divisor);
      } else {
        const inv = K.inverse(divisor);
        for (let j = col + 1; j < n; ++j) a[col][j] = K.mul(a[col][j], inv);
        for (let j = 0; j < n; ++j) res[col][j] = K.mul(res[col][j], inv);
      }
      a[col][col] = K.one;
      if (emit) emit(`列 ${col}：行 ${col} を ${K.show(divisor)} で割る`, K.real ? "pivot の行を pivot の値で割り、pivot を 1 にします。" : "pivot の逆元（T(1) / divisor）を行に掛け、pivot を 1 にします。",
        {col, divisor: K.show(divisor)}, [panel(range(0, 2 * n).map(j => [col, j]))]);
      for (let row = 0; row < n; ++row) if (row !== col) {
        const factor = a[row][col];
        for (let j = col + 1; j < n; ++j) a[row][j] = K.sub(a[row][j], K.mul(factor, a[col][j]));
        for (let j = 0; j < n; ++j) res[row][j] = K.sub(res[row][j], K.mul(factor, res[col][j]));
        a[row][col] = K.zero;
        if (emit && !K.exact(factor)) emit(`行 ${row} −= ${K.show(factor)} × 行 ${col}`, `列 ${col} の行 ${row} の値を 0 にします（ほかの行もすべて消すので、最後は左が単位行列になります）。`,
          {row, factor: K.show(factor)}, [panel(range(0, 2 * n).map(j => [row, j]))]);
      }
    }
    return res;
  }
  // characteristic_polynomial.hpp（Hessenberg 化 → 主小行列の特性多項式の漸化式）
  function hessenberg(K, input, emit) {
    const n = input.length, a = input.map(r => r.slice());
    const panel = (hot = []) => matGrid("a（相似変形の途中）", a, K.show, {hot});
    if (emit) emit("入力", "相似変形 P⁻¹AP は特性多項式を変えません。下側の三角（i > j + 1）を 0 にして Hessenberg 行列にします。", {n}, [panel()]);
    for (let col = 0; col + 2 < n; ++col) {
      let pivot = col + 1;
      if (K.real) { for (let i = col + 2; i < n; ++i) if (Math.abs(a[i][col]) > Math.abs(a[pivot][col])) pivot = i; }
      else while (pivot < n && K.exact(a[pivot][col])) ++pivot;
      if (pivot === n || K.exact(a[pivot][col])) {
        if (emit) emit(`列 ${col}：消す値が無い`, `行 ${col + 1} 以降の a(i, ${col}) がすべて 0 なので、この列は飛ばします。`, {col}, [panel(range(col + 1, n).map(i => [i, col]))]);
        continue;
      }
      if (pivot !== col + 1) {
        for (let j = 0; j < n; ++j) [a[col + 1][j], a[pivot][j]] = [a[pivot][j], a[col + 1][j]];
        for (let i = 0; i < n; ++i) [a[i][col + 1], a[i][pivot]] = [a[i][pivot], a[i][col + 1]];
        if (emit) emit(`列 ${col}：行と列の ${col + 1}・${pivot} を入れ替える`, K.real ? "行 col + 1 以降で絶対値が最大の値を (col + 1, col) に持ってきます。行を入れ替えたら同じ列も入れ替えて、相似変形にします。"
          : "0 でない値を (col + 1, col) に持ってきます。行を入れ替えたら同じ列も入れ替えて、相似変形にします。", {col, pivot}, [panel([[col + 1, col]])]);
      }
      for (let i = col + 2; i < n; ++i) {
        const factor = K.div(a[i][col], a[col + 1][col]);
        a[i][col] = K.zero;
        for (let j = col + 1; j < n; ++j) a[i][j] = K.sub(a[i][j], K.mul(factor, a[col + 1][j]));
        for (let j = 0; j < n; ++j) a[j][col + 1] = K.add(a[j][col + 1], K.mul(factor, a[j][i]));
        if (emit && !K.exact(factor)) emit(`(${i}, ${col}) を 0 にする`, `行 ${i} −= ${K.show(factor)} × 行 ${col + 1} の後、逆の変形として 列 ${col + 1} += ${K.show(factor)} × 列 ${i} を行います。`,
          {i, col, factor: K.show(factor)}, [panel([[i, col], ...range(0, n).map(j => [j, col + 1])])]);
      }
    }
    const p = [[K.one]];
    for (let size = 1; size <= n; ++size) {
      p[size] = Array(size + 1).fill(K.zero);
      for (let j = 0; j < size; ++j) {
        p[size][j + 1] = K.add(p[size][j + 1], p[size - 1][j]);
        p[size][j] = K.sub(p[size][j], K.mul(a[size - 1][size - 1], p[size - 1][j]));
      }
      let product = K.one;
      for (let i = size - 1; i > 0; --i) {
        product = K.mul(product, a[i][i - 1]);
        const factor = K.mul(a[i - 1][size - 1], product);
        for (let j = 0; j < i; ++j) p[size][j] = K.sub(p[size][j], K.mul(factor, p[i - 1][j]));
      }
      if (emit) emit(`p_${size}：左上 ${size}×${size} の特性多項式`, "最後の行で展開すると p_size = (x − a(s, s))·p_(size−1) − Σ a(i − 1, s)·(下の対角の積)·p_(i−1)（s = size − 1）。Hessenberg なので項が少なく、O(n³) です。",
        {size}, [matGrid("Hessenberg 行列", a, K.show, {hot: range(0, size).map(i => [i, size - 1])}),
          table("主小行列の特性多項式（昇冪）", ["size", "係数", "多項式"], p.map((q, s) => [S(s), q.map(K.show).join(" "), polyText(K.real ? q.map(x => Number(showReal(x))) : q)]), {hot: [size]})]);
    }
    return p[n];
  }
  // berlekamp_massey.hpp（trace があれば添字ごとに呼ぶ）
  function berlekampMassey(F, samples, trace) {
    const s = samples.map(F.norm);
    let connection = [1n], previous = [1n], length = 0, shift = 1, last = 1n;
    for (let index = 0; index < s.length; ++index) {
      let d = s[index];
      for (let j = 1; j <= length; ++j) d = F.add(d, F.mul(connection[j], s[index - j]));
      if (!d) { ++shift; if (trace) trace(index, d, connection, length); continue; }
      const saved = connection.slice(), scale = F.mul(d, F.inv(last));
      while (connection.length < shift + previous.length) connection.push(0n);
      for (let j = 0; j < previous.length; ++j) connection[j + shift] = F.sub(connection[j + shift], F.mul(scale, previous[j]));
      if (length <= Math.floor(index / 2)) { length = index + 1 - length; previous = saved; last = d; shift = 1; } else ++shift;
      if (trace) trace(index, d, connection, length);
    }
    return range(0, length).map(j => F.sub(0n, connection[j + 1]));
  }
  // kitamasa.hpp の kitamasa_coefficients：x^n mod（特性多項式）の係数
  function kitamasaCoefficients(F, c, n) {
    if (!c.length) thrown("invalid_argument", "漸化式が空です（Kitamasa needs a nonempty recurrence）");
    const d = c.length, cc = c.map(F.norm), one = 1n % F.p;
    const combine = (a, b) => {
      const prod = Array(2 * d - 1).fill(0n);
      for (let i = 0; i < d; ++i) for (let j = 0; j < d; ++j) prod[i + j] = F.add(prod[i + j], F.mul(a[i], b[j]));
      for (let i = prod.length - 1; i >= d; --i) for (let j = 0; j < d; ++j) prod[i - 1 - j] = F.add(prod[i - 1 - j], F.mul(prod[i], cc[j]));
      return prod.slice(0, d);
    };
    let result = Array(d).fill(0n), base = Array(d).fill(0n);
    result[0] = one;
    if (d === 1) base[0] = cc[0]; else base[1] = one;
    for (; n; n >>= 1n) { if (n & 1n) result = combine(result, base); if (n > 1n) base = combine(base, base); }
    return result;
  }
  // graph_combinatorics/determinant_mod.hpp
  function determinantMod(F, m) {
    const a = m.map(r => r.map(F.norm)), n = a.length, p = F.p;
    let result = 1n;
    for (let col = 0; col < n; ++col) {
      let pivot = col;
      while (pivot < n && a[pivot][col] === 0n) ++pivot;
      if (pivot === n) return 0n;
      if (pivot !== col) { [a[pivot], a[col]] = [a[col], a[pivot]]; result = (p - result) % p; }
      result = result * a[col][col] % p;
      let inverse = 1n;
      for (let e = p - 2n, x = a[col][col]; e > 0n; e >>= 1n, x = x * x % p) if (e & 1n) inverse = inverse * x % p;
      for (let row = col + 1; row < n; ++row) {
        const factor = a[row][col] * inverse % p;
        for (let j = col; j < n; ++j) a[row][j] = nmod(a[row][j] - factor * a[col][j], p);
      }
    }
    return result;
  }
  // fps/detail/finite_field_polynomial.hpp の Algebra<Mod>（係数は昇冪、末尾の 0 を除く）
  function algebra(F) {
    const trim = a => { const b = a.map(F.norm); while (b.length && b[b.length - 1] === 0n) b.pop(); return b; };
    const add = (a, b) => trim(range(0, Math.max(a.length, b.length)).map(i => F.add(F.norm(a[i] || 0n), F.norm(b[i] || 0n))));
    const sub = (a, b) => trim(range(0, Math.max(a.length, b.length)).map(i => F.sub(F.norm(a[i] || 0n), F.norm(b[i] || 0n))));
    const scale = (a, c) => trim(a.map(x => F.mul(F.norm(x), c)));
    const mul = (a, b) => {
      if (!a.length || !b.length) return [];
      const c = Array(a.length + b.length - 1).fill(0n);
      for (let i = 0; i < a.length; ++i) for (let j = 0; j < b.length; ++j) c[i + j] = F.add(c[i + j], F.mul(F.norm(a[i]), F.norm(b[j])));
      return trim(c);
    };
    const divmod = (a, b) => {
      a = trim(a); b = trim(b);
      if (!b.length) thrown("domain_error", "多項式を 0 で割りました（polynomial division by zero）");
      if (a.length < b.length) return [[], a];
      const q = Array(a.length - b.length + 1).fill(0n), inv = F.inv(b[b.length - 1]);
      for (let i = q.length - 1; i >= 0; --i) {
        q[i] = F.mul(a[i + b.length - 1], inv);
        for (let j = 0; j < b.length; ++j) a[i + j] = F.sub(a[i + j], F.mul(q[i], b[j]));
      }
      return [trim(q), trim(a)];
    };
    const mod = (a, b) => divmod(a, b)[1];
    const monic = a => { a = trim(a); return a.length ? scale(a, F.inv(a[a.length - 1])) : a; };
    const gcd = (a, b) => { a = trim(a); b = trim(b); while (b.length) [a, b] = [b, mod(a, b)]; return monic(a); };
    const power = (a, e, m) => {
      let r = mod([1n], m);
      a = mod(a, m);
      for (; e; e >>= 1n) { if (e & 1n) r = mod(mul(r, a), m); if (e > 1n) a = mod(mul(a, a), m); }
      return r;
    };
    // polynomial_extended_gcd.hpp
    const extendedGcd = (a, b) => {
      a = trim(a); b = trim(b);
      let u = [1n], v = [], s = [], t = [1n];
      while (b.length) {
        const [q, r] = divmod(a, b), ns = sub(u, mul(q, s)), nt = sub(v, mul(q, t));
        [a, b, u, s, v, t] = [b, r, s, ns, t, nt];
      }
      if (!a.length) return [[], [], []];
      const c = F.inv(a[a.length - 1]);
      return [scale(a, c), scale(u, c), scale(v, c)];
    };
    const equal = (a, b) => a.length === b.length && a.every((x, i) => x === b[i]);
    return {F, trim, add, sub, scale, mul, divmod, mod, monic, gcd, power, extendedGcd, equal};
  }
  // detail/smith_reduction.hpp の normal_form_detail::smith<R, TrackInverse>。R は環の演算
  // （zero・one・add・sub・mul・divmod・isZero・unit = normalizing_unit・inverseUnit・show）。emit があれば変形ごとに残す
  function smith(R, input, track, emit) {
    const a = input.map(r => r.slice()), m = a.length, n = m ? a[0].length : 0;
    const eye = k => range(0, k).map(i => range(0, k).map(j => (i === j ? R.one : R.zero)));
    const u = eye(m), v = eye(n), w = track ? eye(m) : null;
    const rowAdd = (i, j, f) => {
      for (let c = 0; c < n; ++c) a[i][c] = R.add(a[i][c], R.mul(f, a[j][c]));
      for (let c = 0; c < m; ++c) u[i][c] = R.add(u[i][c], R.mul(f, u[j][c]));
      if (track) for (let r = 0; r < m; ++r) w[r][j] = R.sub(w[r][j], R.mul(f, w[r][i]));
    };
    const rowSwap = (i, j) => {
      [a[i], a[j]] = [a[j], a[i]];
      [u[i], u[j]] = [u[j], u[i]];
      if (track) for (let r = 0; r < m; ++r) [w[r][i], w[r][j]] = [w[r][j], w[r][i]];
    };
    const colAdd = (i, j, f) => {
      for (let r = 0; r < m; ++r) a[r][i] = R.add(a[r][i], R.mul(f, a[r][j]));
      for (let r = 0; r < n; ++r) v[r][i] = R.add(v[r][i], R.mul(f, v[r][j]));
    };
    const colSwap = (i, j) => {
      for (let r = 0; r < m; ++r) [a[r][i], a[r][j]] = [a[r][j], a[r][i]];
      for (let r = 0; r < n; ++r) [v[r][i], v[r][j]] = [v[r][j], v[r][i]];
    };
    const snap = (title, detail, k, hot) => { if (emit) emit(title, detail, {k, rank}, [matGrid("行列（変形の途中）", a, R.show, {hot})]); };
    let rank = 0;
    while (rank < Math.min(m, n)) {
      const k = rank;
      let pr = m, pc = n;
      for (let i = k; i < m && pr === m; ++i) for (let j = k; j < n; ++j) if (!R.isZero(a[i][j])) { pr = i; pc = j; break; }
      if (pr === m) { snap(`残りがすべて 0：rank = ${rank}`, "左上 rank 個の対角のほかはすべて 0 になりました。", k, []); break; }
      rowSwap(k, pr);
      colSwap(k, pc);
      snap(`(${k}, ${k})：pivot を選ぶ`, `行 ${k}・列 ${k} から右下を行ごとに見て、最初の 0 でない値（元の (${pr}, ${pc})）を行と列の入れ替えで (${k}, ${k}) に置きます。`, k, [[k, k]]);
      for (;;) {
        for (let i = k + 1; i < m; ++i) while (!R.isZero(a[i][k])) {
          const q = R.divmod(a[i][k], a[k][k])[0];
          rowAdd(i, k, R.sub(R.zero, q));
          const swapped = !R.isZero(a[i][k]);
          if (swapped) rowSwap(k, i);
          snap(`行 ${i} −= (${R.show(q)}) × 行 ${k}${swapped ? `、行 ${k} と行 ${i} を交換` : ""}`,
            swapped ? "余りが 0 でないので、小さい方の余りを pivot にします（行どうしの Euclid の互除法）。" : `余りが 0 になり、(${i}, ${k}) が消えました。`, k, [[k, k], [i, k]]);
        }
        for (let j = k + 1; j < n; ++j) while (!R.isZero(a[k][j])) {
          const q = R.divmod(a[k][j], a[k][k])[0];
          colAdd(j, k, R.sub(R.zero, q));
          const swapped = !R.isZero(a[k][j]);
          if (swapped) colSwap(k, j);
          snap(`列 ${j} −= (${R.show(q)}) × 列 ${k}${swapped ? `、列 ${k} と列 ${j} を交換` : ""}`,
            swapped ? "余りが 0 でないので、小さい方を pivot にします（列どうしの Euclid の互除法）。" : `余りが 0 になり、(${k}, ${j}) が消えました。`, k, [[k, k], [k, j]]);
        }
        let clear = true;
        for (let i = k + 1; i < m; ++i) if (!R.isZero(a[i][k])) clear = false;
        if (!clear) continue;
        let bad = m;
        for (let i = k + 1; i < m && bad === m; ++i) for (let j = k + 1; j < n; ++j) if (!R.isZero(R.divmod(a[i][j], a[k][k])[1])) { bad = i; break; }
        if (bad === m) break;
        rowAdd(k, bad, R.one);
        snap(`行 ${k} += 行 ${bad}`, `pivot ${R.show(a[k][k])} で割り切れない値が行 ${bad} に残っています。行 ${bad} を足して行 ${k} に入れ、もう一度消します（pivot は割り切れない値との gcd へ小さくなります）。`, k, [[k, k]]);
      }
      const unit = R.unit(a[k][k]);
      for (let j = 0; j < n; ++j) a[k][j] = R.mul(unit, a[k][j]);
      for (let j = 0; j < m; ++j) u[k][j] = R.mul(unit, u[k][j]);
      if (track) for (let i = 0; i < m; ++i) w[i][k] = R.mul(R.inverseUnit(unit), w[i][k]);
      ++rank;
      snap(`d${k} = ${R.show(a[k][k])} が決まる`, `行 ${k} と列 ${k} のほかの値が消え、右下の値はすべて d${k} で割り切れます。${R.unitNote}`, k, [[k, k]]);
    }
    return {diagonal: a, left: u, right: v, inverseLeft: w, rank};
  }

  // ======== 1. 逆行列（inverse.hpp）================================================================
  function inverseModel(input) {
    if (String(input.mod) === "12") fail("法 12 は素数ではないので、matrix_inverse_mod はコンパイルできません（C++ の static_assert で止まります）。");
    const K = scalar(input, {real: true, epsilon: true}), A = readMatrix(input, "a", "A", {K});
    const {steps, emit} = recorder();
    if (A.rows !== A.cols) thrown("invalid_argument", `正方行列ではありません（${A.rows}×${A.cols}。inverse requires a square matrix）`);
    if (K.real && (!Number.isFinite(K.eps) || K.eps <= 0)) thrown("invalid_argument", "epsilon は正の有限値にしてください（epsilon must be positive and finite）");
    if (K.real) checkFinite(A.data.flat());
    const res = invert(K, K.real ? A.data : A.data.map(r => r.map(K.F.norm)), emit);
    if (!res) return {steps, answers: {}, result: {inverse: "nullopt（逆行列が無い）"}, raw: "nullopt"};
    emit("A⁻¹ が求まった", "左側が単位行列になりました。右側が A⁻¹ です。", {}, [matGrid("A⁻¹", res, K.show)]);
    return {steps, answers: {}, result: {inverse: rowsRaw(res, K.show)}, raw: rowsRaw(res, K.raw)};
  }

  // ======== 2. GF(2) の連立方程式（gf2_gauss.hpp）===================================================
  function gf2Gauss(input) {
    const bits = Number(count(input, "bits", "Bits（std::bitset の幅）", 1, 8, 4));
    const rows = input.a === undefined ? [] : input.a;
    if (!Array.isArray(rows) || rows.length > 6) fail("図では A を 6 行までにしています。");
    const a = rows.map((r, i) => {
      if (!Array.isArray(r) || r.length !== bits || r.some(x => !/^[01]$/.test(String(x).trim()))) fail(`A の ${i + 1} 行目は 0 / 1 を Bits = ${bits} 個並べてください（左から x0, x1, …）。`);
      return r.map(x => (String(x).trim() === "1" ? 1 : 0));
    });
    const b = readVector(input, "b", "b", {max: 6}).map(Number);
    const variables = Number(count(input, "variables", "variables", 0, 64, bits));
    const {steps, emit} = recorder();
    if (variables > bits || a.length !== b.length) thrown("invalid_argument", variables > bits ? `variables = ${variables} が Bits = ${bits} を超えます（GF(2) dimensions differ）` : `A の行数 ${a.length} と b の長さ ${b.length} が違います（GF(2) dimensions differ）`);
    const reduced = [];
    for (let i = 0; i < a.length; ++i) {
      if (b[i] !== 0 && b[i] !== 1) thrown("invalid_argument", `b[${i}] = ${b[i]} が 0 / 1 ではありません（GF(2) RHS must be zero or one）`);
      const row = Array(bits + 1).fill(0);
      for (let j = 0; j < bits; ++j) {
        if (j >= variables && a[i][j]) thrown("invalid_argument", `行 ${i} のビット ${j} が variables = ${variables} 以上なのに 1 です（GF(2) unused high bits must be zero）`);
        row[j] = a[i][j];
      }
      row[variables] = b[i] !== 0 ? 1 : 0;
      reduced.push(row);
    }
    const labels = [...xs(variables), "b"], view = r => r.slice(0, variables + 1);
    const panel = (hot = []) => grid("reduced（[A | b] のビット。右端が b）", reduced.map(r => view(r).map(S)), {colLabels: labels, hot});
    emit("[A | b] をビットで持つ", `行 i の bitset のビット j が x_j の係数、ビット variables（= ${variables}）が右辺です。GF(2) では足し算も引き算も XOR です。`, {variables, rank: 0}, [panel()]);
    let rank = 0;
    const pivots = [];
    for (let col = 0; col < variables && rank < a.length; ++col) {
      let pivot = rank;
      while (pivot < a.length && !reduced[pivot][col]) ++pivot;
      if (pivot === a.length) { emit(`列 x${col}：1 が無い`, `行 ${rank} 以降の x${col} がすべて 0 なので、x${col} は自由変数です。`, {col, rank}, [panel(range(rank, a.length).map(i => [i, col]))]); continue; }
      [reduced[rank], reduced[pivot]] = [reduced[pivot], reduced[rank]];
      const hit = [];
      for (let row = 0; row < a.length; ++row) if (row !== rank && reduced[row][col]) {
        for (let j = 0; j <= bits; ++j) reduced[row][j] ^= reduced[rank][j];
        hit.push(row);
      }
      pivots.push(col); ++rank;
      emit(`列 x${col}：行 ${pivot} を pivot に`, `${pivot !== rank - 1 ? `行 ${rank - 1} と行 ${pivot} を入れ替え、` : ""}x${col} が 1 のほかの行（${hit.length ? hit.join("・") : "なし"}）に pivot 行を XOR します。`,
        {col, rank}, [panel([[rank - 1, col], ...hit.map(r => [r, col])])]);
    }
    const bitsText = v => v.slice(0, bits).join("");
    const pivotText = list(pivots);
    let status = "no_solution", particular = Array(bits).fill(0);
    const basis = [];
    if (!range(rank, a.length).some(r => reduced[r][variables])) {
      status = rank === variables ? "unique" : "multiple";
      for (let i = 0; i < rank; ++i) particular[pivots[i]] = reduced[i][variables];
      for (let col = 0, p = 0; col < variables; ++col) {
        if (p < rank && pivots[p] === col) { ++p; continue; }
        const v = Array(bits).fill(0);
        v[col] = 1;
        for (let i = 0; i < rank; ++i) v[pivots[i]] = reduced[i][col];
        basis.push(v);
      }
    }
    emit(status === "no_solution" ? "解なし" : "解を読み取る", status === "no_solution" ? `行 ${rank} 以降に「0 = 1」の行があります。status = no_solution（particular と nullspace_basis は空のまま）。`
      : "pivot 列の変数は右辺の値、自由変数は 0 にしたものが特解です。自由変数 x_col を 1 にした解の差が零空間の基底です（v[pivot_i] = reduced[i][col]。GF(2) では −1 = 1）。",
    {status, rank}, [panel(range(rank, a.length).filter(r => reduced[r][variables]).map(r => [r, variables])),
      table("解（ビット 0 から並べた 0 / 1）", ["", "値"], [["status", status], ["rank", S(rank)], ["pivot_columns", pivotText], ["particular", bitsText(particular)],
        ...basis.map((v, k) => [`nullspace_basis[${k}]`, bitsText(v)])])]);
    const raw = [status, rank, pivotText === "（空）" ? "-" : join(pivots), bitsText(particular), basis.length ? basis.map(bitsText).join(" ") : "-"].join(" | ");
    return {steps, answers: {}, result: {status, rank: S(rank), pivots: pivotText, particular: bitsText(particular), basis: basis.length ? basis.map(bitsText).join(" ") : "（空）"}, raw};
  }

  // ======== 3. 部分空間の交差（space_intersection.hpp）==============================================
  function spaceIntersection(input) {
    const kind = choice(input, "kind", ["mod", "xor"], "mod", "種類");
    const {steps, emit} = recorder();
    if (kind === "xor") {
      const xa = readVector(input, "xa", "a に入れる値", {lo: 0n, hi: U64_MAX, typeName: "uint64（0〜2^64 − 1）"}),
        xb = readVector(input, "xb", "b に入れる値", {lo: 0n, hi: U64_MAX, typeName: "uint64（0〜2^64 − 1）"});
      const basisOf = vals => { const p = Array(64).fill(0n); for (let v of vals) for (let bit = 63; bit >= 0; --bit) if ((v >> BigInt(bit)) & 1n) { if (p[bit]) v ^= p[bit]; else { p[bit] = v; break; } }
        return range(0, 64).reverse().filter(b => p[b]).map(b => p[b]); };
      const ba = basisOf(xa), bb = basisOf(xb), pivots = Array(64).fill(0n), images = Array(64).fill(0n), result = Array(64).fill(0n), rows = [];
      emit("a・b の基底", "XorBasis::basis() は pivot のビットの高い順です。a の基底を「像 = 自分自身」、b の基底を「像 = 0」として 1 つの消去表に入れていきます。",
        {}, [table("基底", ["", "値"], [["a.basis()", list(ba)], ["b.basis()", list(bb)]])]);
      const insert = (x, image, from) => {
        const x0 = x;
        for (let bit = 63; bit >= 0; --bit) if ((x >> BigInt(bit)) & 1n) {
          if (pivots[bit]) { x ^= pivots[bit]; image ^= images[bit]; }
          else { pivots[bit] = x; images[bit] = image; rows.push([from, S(x0), `pivot ${bit} に入る（像 ${image}）`]); return; }
        }
        let y = image;
        for (let bit = 63; bit >= 0; --bit) if ((y >> BigInt(bit)) & 1n) { if (result[bit]) y ^= result[bit]; else { result[bit] = y; break; } }
        rows.push([from, S(x0), `0 まで消えた → 像 ${image} を答えに insert`]);
      };
      for (const x of ba) { insert(x, x, "a"); emit(`a の ${x} を入れる`, "a 側の値は、消去に使った値の像も XOR していきます。", {}, [table("insert の記録", ["から", "値", "結果"], rows, {hot: [rows.length - 1]})]); }
      for (const x of bb) { insert(x, 0n, "b"); emit(`b の ${x} を入れる`, "b の値が 0 まで消えたら、「b の値 = 使った値の XOR」です。像（a 側の部分の XOR）は a と b の両方の空間に入るので、答えに insert します。", {},
        [table("insert の記録", ["から", "値", "結果"], rows, {hot: [rows.length - 1]})]); }
      const basis = range(0, 64).reverse().filter(b => result[b]).map(b => result[b]);
      let mx = 0n;
      for (const p of range(0, 64).reverse().map(b => result[b])) if ((mx ^ p) > mx) mx ^= p;
      emit("交差の基底", "答えの XorBasis の rank が交差の次元です。", {rank: basis.length}, [table("結果", ["", "値"], [["basis()", list(basis)], ["max_xor()", S(mx)]])]);
      return {steps, answers: {}, result: {basis: list(basis), rank: S(basis.length), max: S(mx)}, raw: `${basis.length} | ${basis.length ? join(basis) : "-"}`};
    }
    const F = modulus(input, {what: "linear_space_intersection_mod"}), K = primeField(F);
    const A = readMatrix(input, "a", "A", {max: 4}), B = readMatrix(input, "b", "B", {max: 4});
    if (A.cols !== B.cols) thrown("invalid_argument", `A と B の列数（${A.cols}・${B.cols}）が違います（spaces must have the same ambient dimension）`);
    const d = A.cols, cols = xs(d);
    const basisOf = (M, name) => {
      const m = M.data.map(r => r.map(F.norm)), s = solve(K, m, Array(m.length).fill(0n));
      const u = s.reduced.slice(0, s.rank).map(r => r.slice(0, d));
      emit(`${name} の行基底`, `gauss_jordan で ${name} を簡約し、0 でない最初の rank = ${s.rank} 行を基底にします。`, {rank: s.rank},
        [matGrid(`${name}（法 ${F.key} の値）`, m, S, {colLabels: cols}), matGrid(`${name} の基底`, u, S, {colLabels: cols, empty: "基底は空（0 次元）"})]);
      return u;
    };
    const u = basisOf(A, "A"), v = basisOf(B, "B");
    const eq = range(0, d).map(j => [...u.map(r => r[j]), ...v.map(r => F.sub(0n, r[j]))]);
    emit("Σ α_i u_i = Σ β_i v_i の係数を解く", "列 i が u_i、列 (|u| + i) が −v_i の係数の連立方程式（行は座標）です。解 (α, β) ごとに Σ α_i u_i が両方の空間に入ります。",
      {}, [matGrid("equations", eq, S, {colLabels: [...u.map((_, i) => `α${i}`), ...v.map((_, i) => `β${i}`)], empty: "空"})]);
    const s = solve(K, eq, Array(d).fill(0n)), kernel = s.basis;
    const result = kernel.map(k => { const r = Array(d).fill(0n); for (let i = 0; i < u.length; ++i) for (let j = 0; j < d; ++j) r[j] = F.add(r[j], F.mul(k[i], u[i][j])); return r; });
    emit("零空間の基底 → 交差の基底", "零空間の基底（自由列の昇順）の α 部分で u を足し合わせた行が、交差の基底です。u と v がそれぞれ独立なので、これも独立です。",
      {rank: result.length}, [matGrid("kernel（α, β）", kernel, S, {empty: "零空間は {0}"}), matGrid("交差の基底", result, S, {colLabels: cols, empty: "交差は {0}"})]);
    return {steps, answers: {}, result: {basis: result.length ? rowsRaw(result) : "（なし：交差は {0}）", rank: S(result.length)}, raw: `${result.length} | ${rowsRaw(result)}`};
  }

  // ======== 4. 特性多項式（characteristic_polynomial.hpp）==========================================
  function charpoly(input) {
    if (String(input.mod) === "12") fail("法 12 は素数ではないので、characteristic_polynomial_mod はコンパイルできません（C++ の static_assert で止まります）。");
    const K = scalar(input, {real: true}), A = readMatrix(input, "a", "A", {K});
    const {steps, emit} = recorder();
    if (A.rows !== A.cols) thrown("invalid_argument", `正方行列ではありません（${A.rows}×${A.cols}。characteristic polynomial requires a square matrix）`);
    if (K.real) checkFinite(A.data.flat());
    const a = K.real ? A.data : A.data.map(r => r.map(K.F.norm));
    const p = hessenberg(K, a, emit);
    return {steps, answers: {}, result: {coefficients: p.map(K.show).join(" "), polynomial: polyText(p)}, raw: p.map(K.raw).join(" ")};
  }

  // ======== 5. 特性多項式の Krylov 法（characteristic_polynomial_fast.hpp）==========================
  function charpolyFast(input) {
    const F = modulus(input, {what: "characteristic_polynomial_fast"}), K = primeField(F), A = readMatrix(input, "a", "A", {max: 6});
    const attempts = Number(count(input, "attempts", "attempts", 0, 20, 2)), seed = count(input, "seed", "seed", 0, U64_MAX, 20261027),
      cutoff = Number(count(input, "cutoff", "strassen_cutoff", 0, 64, 32));
    const {steps, emit} = recorder();
    if (A.rows !== A.cols) thrown("invalid_argument", `正方行列ではありません（${A.rows}×${A.cols}）`);
    if (!cutoff) thrown("invalid_argument", "strassen_cutoff が 0 です（Strassen cutoff must be positive）");
    const n = A.rows, a = A.data.map(r => r.map(F.norm));
    const fallback = (why, tried) => {
      emit("Hessenberg 法で求める", why, {used_krylov: "false", attempts: tried}, [matGrid("A", a, S)]);
      const p = hessenberg(K, a, null);
      emit("結果（characteristic_polynomial_mod）", "決定的な O(n³) の方法です。", {used_krylov: "false", attempts: tried}, [strip("係数（昇冪）", p.map(S)), vars("多項式", [["p(x)", polyText(p)]])]);
      return {steps, answers: {}, result: {coefficients: join(p), polynomial: polyText(p), used: "false", attempts: S(tried)}, raw: `${join(p)} | 0 | ${tried}`};
    };
    if (!n || n <= cutoff || !attempts) return fallback(!n ? "0×0 行列は Hessenberg 法（結果は 1）。" : !attempts ? "attempts = 0 なので Krylov 法を試しません。"
      : `n = ${n} ≤ strassen_cutoff = ${cutoff} なので、Krylov 法を使わず Hessenberg 法で求めます（小さい行列ではこちらが速い）。`, 0);
    const next = mt19937_64(seed), P = F.p;
    for (let trial = 0; trial < attempts; ++trial) {
      const left = Array(n), kr = zeros(n, 2 * n, 0n);
      for (let i = 0; i < n; ++i) { left[i] = uniform(next, P); kr[i][0] = uniform(next, P); }
      emit(`試行 ${trial + 1}：乱数の u と v₀`, "std::mt19937_64(seed) から left[i]・krylov(i, 0) を i ごとに交互に引きます（uniform_int_distribution<int>(0, Mod − 1)）。",
        {trial: trial + 1}, [strip("left u", left.map(S)), matGrid("krylov（列 k が A^k v₀）", kr, S, {colLabels: range(0, 2 * n).map(k => `A^${k}v`)})]);
      let power = a.map(r => r.slice());
      for (let filled = 1; filled < 2 * n;) {
        const width = Math.min(filled, 2 * n - filled), strassen = !(n <= cutoff || width <= cutoff);
        for (let i = 0; i < n; ++i) for (let j = 0; j < width; ++j) {
          let s = 0n;
          for (let k = 0; k < n; ++k) if (power[i][k]) s = F.add(s, F.mul(power[i][k], kr[k][j]));
          kr[i][filled + j] = s;
        }
        const lo = filled;
        filled += width;
        emit(`A^${lo} × [v₀ … A^${width - 1}v₀] で列 ${lo}〜${filled - 1} を作る`, `いま持っている A^${lo} を ${width} 本のベクトルにまとめて掛けます（${strassen ? `幅 ${width} > cutoff なので Strassen 法` : `幅 ${width} ≤ cutoff なので通常の積`}。値は同じ）。${filled < 2 * n ? ` 次のために A^${lo} を二乗して A^${2 * lo} にします。` : ""}`,
          {filled}, [matGrid("krylov", kr, S, {colLabels: range(0, 2 * n).map(k => `A^${k}v`), hot: range(0, n).flatMap(i => range(lo, filled).map(j => [i, j]))})]);
        if (filled < 2 * n) {
          const sq = zeros(n, n, 0n);
          for (let i = 0; i < n; ++i) for (let k = 0; k < n; ++k) if (power[i][k]) for (let j = 0; j < n; ++j) sq[i][j] = F.add(sq[i][j], F.mul(power[i][k], power[k][j]));
          power = sq;
        }
      }
      const seq = Array(2 * n).fill(0n);
      for (let k = 0; k < 2 * n; ++k) for (let i = 0; i < n; ++i) seq[k] = F.add(seq[k], F.mul(left[i], kr[i][k]));
      const relation = berlekampMassey(F, seq);
      const ok = relation.length === n;
      emit(`s_k = u·A^k v₀ に Berlekamp–Massey`, ok ? `最短の漸化式の長さが n = ${n} なので、その特性多項式が A の特性多項式です。`
        : `漸化式の長さが ${relation.length} < n = ${n} でした（u・v₀ の運が悪いか、最小多項式の次数が n 未満）。${trial + 1 < attempts ? "次の試行へ。" : ""}`,
      {trial: trial + 1, length: relation.length}, [strip("s_k", seq.map(S)), strip("漸化式 c（s_k = Σ c_i s_(k−1−i)）", relation.map(S), {empty: "（空）"})]);
      if (ok) {
        const poly = Array(n + 1).fill(1n);
        for (let i = 0; i < n; ++i) poly[n - 1 - i] = F.sub(0n, relation[i]);
        emit("特性多項式", "x^n − Σ c_i x^(n−1−i) を昇冪で並べます。used_krylov = true、attempts は成功した試行の番号です。", {used_krylov: "true", attempts: trial + 1},
          [strip("係数（昇冪）", poly.map(S)), vars("多項式", [["p(x)", polyText(poly)]])]);
        return {steps, answers: {}, result: {coefficients: join(poly), polynomial: polyText(poly), used: "true", attempts: S(trial + 1)}, raw: `${join(poly)} | 1 | ${trial + 1}`};
      }
    }
    return fallback(`${attempts} 回の試行で長さ n の漸化式が得られませんでした。Hessenberg 法で求めます（attempts = options.attempts）。`, attempts);
  }

  // ======== 6. 最小多項式（minimal_polynomial.hpp）================================================
  function minimalPolynomial(input) {
    const F = modulus(input, {what: "matrix_minimal_polynomial_mod"}), A = readMatrix(input, "a", "A");
    const {steps, emit} = recorder();
    if (A.rows !== A.cols) thrown("invalid_argument", `正方行列ではありません（${A.rows}×${A.cols}。minimal polynomial requires a square matrix）`);
    const n = A.rows, a = A.data.map(r => r.map(F.norm));
    const apply = v => range(0, n).map(i => { let s = 0n; for (let j = 0; j < n; ++j) s = F.add(s, F.mul(a[i][j], v[j])); return s; });
    const trim = f => { while (f.length && !f[f.length - 1]) f.pop(); return f; };
    const divide = (f, g) => {
      f = f.slice();
      const q = Array(f.length < g.length ? 0 : f.length - g.length + 1).fill(0n), inv = F.inv(g[g.length - 1]);
      while (f.length >= g.length) {
        const shift = f.length - g.length, scale = F.mul(f[f.length - 1], inv);
        q[shift] = scale;
        for (let i = 0; i < g.length; ++i) f[shift + i] = F.sub(f[shift + i], F.mul(scale, g[i]));
        trim(f);
      }
      return [trim(q), f];
    };
    let result = [1n];
    emit("result = 1 から始める", "単位ベクトル e_j ごとに「e_j を消す最小の多項式」m_j を求め、result = lcm(result, m_j) にします。次数が n になったら打ち切ります。", {n}, [matGrid("A", a, S)]);
    for (let j = 0; j < n && result.length <= n; ++j) {
      const basis = Array(n).fill(null), exprs = Array(n).fill(null), rows = [];
      let power = Array(n).fill(0n), m = null;
      power[j] = 1n;
      for (let degree = 0; degree <= n && !m; ++degree) {
        const reduced = power.slice(), expr = Array(degree + 1).fill(0n);
        expr[degree] = 1n;
        let inserted = false;
        for (let pivot = 0; pivot < n; ++pivot) {
          if (!reduced[pivot]) continue;
          if (!basis[pivot]) {
            const inv = F.inv(reduced[pivot]);
            for (let k = 0; k < n; ++k) reduced[k] = F.mul(reduced[k], inv);
            for (let k = 0; k < expr.length; ++k) expr[k] = F.mul(expr[k], inv);
            basis[pivot] = reduced; exprs[pivot] = expr; inserted = true;
            break;
          }
          const factor = reduced[pivot];
          for (let k = pivot; k < n; ++k) reduced[k] = F.sub(reduced[k], F.mul(factor, basis[pivot][k]));
          for (let k = 0; k < exprs[pivot].length; ++k) expr[k] = F.sub(expr[k], F.mul(factor, exprs[pivot][k]));
        }
        rows.push([`A^${degree} e${j}`, join(power), inserted ? "独立 → 基底に入れる" : `0 に消えた → m = ${polyText(expr)}`]);
        if (!inserted) m = expr; else power = apply(power);
      }
      let x = result, y = m;
      while (y.length) { const r = divide(x, y)[1]; x = y; y = r; }
      const q = divide(result, x)[0], nextPoly = Array(q.length + m.length - 1).fill(0n);
      for (let i = 0; i < q.length; ++i) for (let k = 0; k < m.length; ++k) nextPoly[i + k] = F.add(nextPoly[i + k], F.mul(q[i], m[k]));
      const scale = F.inv(nextPoly[nextPoly.length - 1]);
      const before = result;
      result = nextPoly.map(v => F.mul(v, scale));
      emit(`e${j} の最小多項式 m${j} と lcm`, `Krylov 列 e_j, Ae_j, … を順に消去し、初めて従属になった式（消去の記録）が m_j です。result = (result / gcd(result, m_j))·m_j をモニックにします。`,
        {j, degree: result.length - 1}, [table(`e${j} の Krylov 列`, ["ベクトル", "値", "消去"], rows, {hot: [rows.length - 1]}),
          vars("多項式（昇冪）", [[`m${j}`, `${join(m)}（${polyText(m)}）`], ["gcd", polyText(x)], ["前の result", polyText(before)], ["result", `${join(result)}（${polyText(result)}）`]])]);
    }
    return {steps, answers: {}, result: {coefficients: join(result), polynomial: polyText(result)}, raw: join(result)};
  }

  // ======== 7. Frobenius 標準形（frobenius_normal_form.hpp）=======================================
  function frobenius(input) {
    const F = modulus(input, {what: "frobenius_normal_form"}), A = readMatrix(input, "a", "A", {max: 4});
    const {steps, emit} = recorder();
    if (A.rows !== A.cols) thrown("invalid_argument", `正方行列ではありません（${A.rows}×${A.cols}。Frobenius form needs a square matrix）`);
    const n = A.rows, a = A.data.map(r => r.map(F.norm)), P = algebra(F);
    const R = {zero: [], one: [1n % F.p], add: P.add, sub: P.sub, mul: P.mul, divmod: P.divmod, isZero: x => !x.length,
      unit: x => [F.inv(x[x.length - 1])], inverseUnit: x => [F.inv(x[0])], show: x => polyText(x), unitNote: "最高次の係数の逆元を掛けてモニックにします。"};
    const pencil = range(0, n).map(i => range(0, n).map(j => { const e = P.trim([F.sub(0n, a[i][j])]); if (i === j) { while (e.length < 2) e.push(0n); e[1] = 1n; } return e; }));
    emit("xI − A（多項式の行列）", "成分が x の多項式の行列 xI − A を、行と列の基本変形（多項式倍の加算・交換・定数倍）で対角にします。対角に残る多項式が不変因子です。",
      {n}, [matGrid("xI − A", pencil, R.show)]);
    const s = smith(R, pencil, true, limited(emit));
    const out = {form: zeros(n, n, 0n), basis: zeros(n, n, 0n), factors: []};
    const apply = v => range(0, n).map(i => { let x = 0n; for (let j = 0; j < n; ++j) x = F.add(x, F.mul(a[i][j], v[j])); return x; });
    let offset = 0;
    for (let c = 0; c < n; ++c) {
      const f = s.diagonal[c][c];
      if (f.length < 2) continue;
      const d = f.length - 1;
      out.factors.push(f);
      let length = 0;
      for (let i = 0; i < n; ++i) length = Math.max(length, s.inverseLeft[i][c].length);
      let v = Array(n).fill(0n);
      for (let k = length - 1; k >= 0; --k) {
        v = apply(v);
        for (let i = 0; i < n; ++i) if (k < s.inverseLeft[i][c].length) v[i] = F.add(v[i], s.inverseLeft[i][c][k]);
      }
      const cyc = [];
      for (let j = 0; j < d; ++j) {
        for (let i = 0; i < n; ++i) out.basis[i][offset + j] = v[i];
        cyc.push(join(v));
        if (j + 1 < d) { out.form[offset + j + 1][offset + j] = 1n; v = apply(v); }
        out.form[offset + j][offset + d - 1] = F.sub(0n, f[j]);
      }
      emit(`不変因子 ${polyText(f)} の巡回部分空間`, `左の変形の逆行列（inverse_left）の列 ${c} の多項式を A に代入した v を作り（Horner 法）、v, Av, …, A^${d - 1}v を basis の列 ${offset}〜${offset + d - 1} にします。この空間で A は f の同伴行列として働きます。`,
        {offset, degree: d}, [table("巡回ベクトル", ["", "値"], cyc.map((t, j) => [`A^${j} v`, t])), matGrid("form", out.form, S, {hot: range(offset, offset + d).flatMap(i => range(offset, offset + d).map(j => [i, j]))}),
          matGrid("basis", out.basis, S, {hot: range(0, n).flatMap(i => range(offset, offset + d).map(j => [i, j]))})]);
      offset += d;
    }
    const inv = invert(primeField(F), out.basis, null);
    if (offset !== n || !inv) thrown("logic_error", "巡回基底の不変条件が崩れました（Frobenius cyclic basis invariant failed）");
    emit("A·basis = basis·form", "不変因子の同伴行列を対角に並べたものが Frobenius 標準形です。basis はその基底、inverse_basis は basis の逆行列です。",
      {}, [matGrid("form", out.form, S), matGrid("basis", out.basis, S), matGrid("inverse_basis", inv, S)]);
    const factors = out.factors.map(join).join(" / ");
    return {steps, answers: {}, result: {factors: out.factors.map(f => polyText(f)).join(" ｜ "), form: rowsRaw(out.form), basis: rowsRaw(out.basis), inverse: rowsRaw(inv)},
      raw: `${factors || "-"} | ${rowsRaw(out.form)} | ${rowsRaw(out.basis)} | ${rowsRaw(inv)}`};
  }

  // ======== 8. 疎行列（sparse_matrix.hpp）===========================================================
  function sparse(input) {
    const type = String(input.mod === undefined || input.mod === "" ? "long long" : input.mod);
    if (type !== "long long" && !ANY.includes(type)) fail(`型・法は long long か ${ANY.join("・")} から選んでください。`);
    const F = type === "long long" ? null : arithmetic(type), lo = F ? I32_MIN : I64_MIN, hi = F ? I32_MAX : I64_MAX, tn = F ? "int（−2^31〜2^31 − 1）" : "long long（−2^63〜2^63 − 1）";
    const rows = Number(count(input, "rows", "rows", 0, 6, 2)), cols = Number(count(input, "cols", "cols", 0, 6, 3));
    const ent = input.entries === undefined ? [] : input.entries;
    if (!Array.isArray(ent) || ent.length > 12) fail("図では格納項を 12 個までにしています。");
    const entries = ent.map((e, k) => {
      if (!Array.isArray(e) || e.length !== 3) fail(`${k + 1} 番目の格納項は「行 列 値」の 3 つにしてください。`);
      const r = toBig(e[0], `${k + 1} 番目の行`), c = toBig(e[1], `${k + 1} 番目の列`), v = toBig(e[2], `${k + 1} 番目の値`);
      if (r < 0n || c < 0n || r > 100n || c > 100n) fail(`${k + 1} 番目の行・列は 0〜100 の整数にしてください。`);
      if (v < lo || v > hi) fail(`${k + 1} 番目の値は ${tn}にしてください。`);
      return [Number(r), Number(c), v];
    });
    const x = readVector(input, "x", "x", {lo, hi, typeName: tn});
    const {steps, emit} = recorder();
    const offsets = Array(rows + 1).fill(0);
    for (const [r, c] of entries) {
      if (r >= rows || c >= cols) thrown("out_of_range", `格納項 (${r}, ${c}) が ${rows}×${cols} の外です（sparse entry index）`);
      ++offsets[r + 1];
    }
    emit("行ごとの項数を数える", "offsets[r + 1] に行 r の格納項の数を数えます（同じ位置の項や値 0 の項も、別々に格納します）。", {nonzeros: entries.length},
      [table("格納項（入力の順）", ["#", "行", "列", "値"], entries.map((e, k) => [S(k), S(e[0]), S(e[1]), S(e[2])])), strip("offsets（数えた後）", offsets.map(S))]);
    for (let i = 0; i < rows; ++i) offsets[i + 1] += offsets[i];
    const next = offsets.slice(), columns = Array(entries.length), values = Array(entries.length);
    for (const [r, c, v] of entries) { const index = next[r]++; columns[index] = c; values[index] = v; }
    emit("CSR に並べる", "offsets を累積和にすると、行 r の項は [offsets[r], offsets[r + 1]) に入ります。入力の順に、各行の次の空きへ置きます（行の中は入力の順）。",
      {}, [strip("row_offsets", offsets.map(S)), strip("column_indices", columns.map(S), {empty: "（空）"}), strip("values", values.map(S), {empty: "（空）"})]);
    if (x.length !== cols) thrown("invalid_argument", `x の長さ ${x.length} が cols = ${cols} と違います（sparse vector dimension mismatch）`);
    const y = Array(rows).fill(0n), xn = F ? x.map(F.norm) : x;
    const llAdd = (p, q) => { const s = p + q; if (s < I64_MIN || s > I64_MAX) thrown("overflow_error", "途中の加算が long long を超えます"); return s; };
    const llMul = (p, q) => { const s = p * q; if (s < I64_MIN || s > I64_MAX) thrown("overflow_error", "途中の乗算が long long を超えます"); return s; };
    for (let i = 0; i < rows; ++i) {
      const terms = [];
      for (let k = offsets[i]; k < offsets[i + 1]; ++k) {
        y[i] = F ? F.add(y[i], F.mul(F.norm(values[k]), xn[columns[k]])) : llAdd(y[i], llMul(values[k], x[columns[k]]));
        terms.push([S(k), S(columns[k]), S(values[k]), S(x[columns[k]]), S(y[i])]);
      }
      emit(`y[${i}]：行 ${i} の項だけを足す`, F ? `sparse_matrix_vector_multiply_mod<${F.key}>：値を法で正規化して掛け、足します。` : "SparseMatrix<long long>::multiply：積と和が long long を超えると overflow_error です。",
        {i, [`y[${i}]`]: S(y[i])}, [table(`行 ${i} の項`, ["k", "列", "値", "x[列]", "部分和"], terms, {empty: "この行に項はありません（y = 0）"}), strip("y", y.map(S), {hot: [i]})]);
    }
    return {steps, answers: {}, result: {y: list(y), offsets: join(offsets)}, raw: `${join(offsets)} | ${columns.length ? join(columns) : "-"} | ${values.length ? join(values) : "-"} | ${y.length ? join(y) : "-"}`};
  }

  // ======== 9. ブラックボックス線形代数（black_box.hpp）============================================
  // 行列 A を apply(x) = A·x（法で正規化）として渡す。次元 dimension は A の列数
  function blackBoxSetup(input, opts) {
    const F = modulus(input, opts), A = readMatrix(input, "a", "A（apply が掛ける行列）", {max: 5}), n = A.cols, a = A.data.map(r => r.map(F.norm));
    const apply = v => {
      const out = range(0, A.rows).map(i => { let s = 0n; for (let j = 0; j < n; ++j) s = F.add(s, F.mul(a[i][j], v[j])); return s; });
      if (out.length !== n) thrown("invalid_argument", `apply の返り値の長さ ${out.length} が dimension = ${n} と違います（black-box callback returned wrong dimension）`);
      return out;
    };
    return {F, A, a, n, apply};
  }
  function blackBoxSolveCore(F, n, apply, b, m0, emit) {
    const m = m0.map(F.norm);
    if (m.length < 2 || m[m.length - 1] !== 1n) thrown("invalid_argument", "消去多項式がモニックで次数 1 以上ではありません（annihilator must be monic and have positive degree）");
    if (!m[0]) { if (emit) emit("m[0] = 0：nullopt", "定数項が 0 だと A^(−1) の式が作れないので nullopt です（A が特異な可能性もあります）。", {}, [strip("m", m.map(S))]); return null; }
    let power = b.map(F.norm);
    const rhs = power.slice(), result = Array(n).fill(0n), scale = F.sub(0n, F.inv(m[0])), rows = [];
    for (let i = 1; i < m.length; ++i) {
      const c = F.mul(scale, m[i]);
      for (let j = 0; j < n; ++j) result[j] = F.add(result[j], F.mul(c, power[j]));
      rows.push([S(i), S(c), join(power), join(result)]);
      if (i + 1 < m.length) power = apply(power);
    }
    const check = apply(result), ok = check.every((v, i) => v === rhs[i]);
    if (emit) emit("x = −(1/m₀) Σ m_i A^(i−1) b", `m(A)b = 0 から A·(−(1/m₀) Σ_{i≥1} m_i A^(i−1) b) = b です。最後に A·x = b を確かめ、${ok ? "一致したので x を返します" : "一致しないので nullopt を返します（m が b を消さない）"}。`,
      {ok: ok ? "true" : "false"}, [table("項", ["i", "係数 −m_i/m₀", "A^(i−1) b", "x（途中）"], rows), strip("A·x", check.map(S)), strip("b", rhs.map(S))]);
    return ok ? result : null;
  }
  function blackBox(input) {
    const op = choice(input, "op", ["krylov", "solve", "power"], "power", "関数");
    const {F, a, n, apply} = blackBoxSetup(input, {prime: op === "solve", what: "black_box_solve"});
    const {steps, emit} = recorder();
    if (op === "krylov") {
      const left = readVector(input, "left", "left u", {max: 5}), right = readVector(input, "right", "right v", {max: 5}), cnt = Number(count(input, "count", "count", 0, 12, 4));
      if (left.length !== n || right.length !== n) thrown("invalid_argument", `u・v の長さ（${left.length}・${right.length}）が dimension = ${n} と違います（Krylov vector dimension mismatch）`);
      const u = left.map(F.norm);
      let v = right.map(F.norm);
      const seq = Array(cnt).fill(0n), rows = [];
      for (let i = 0; i < cnt; ++i) {
        for (let j = 0; j < n; ++j) seq[i] = F.add(seq[i], F.mul(u[j], v[j]));
        rows.push([S(i), join(v), S(seq[i])]);
        if (i + 1 < cnt) v = apply(v);
      }
      emit("s_i = u·A^i v", "apply を count − 1 回だけ呼び、v に A を掛けながら u との内積を並べます。行列そのものは見ません。", {count: cnt},
        [matGrid("A", a, S), table("Krylov 列", ["i", "A^i v", "s_i"], rows, {empty: "count = 0：空の列"})]);
      return {steps, answers: {}, result: {sequence: list(seq)}, raw: seq.length ? join(seq) : "-"};
    }
    const ann = readVector(input, "annihilator", "消去多項式 m（昇冪）", {max: 8});
    if (op === "solve") {
      const b = readVector(input, "b", "b", {max: 5});
      if (b.length !== n) thrown("invalid_argument", `b の長さ ${b.length} が dimension = ${n} と違います（black-box RHS dimension mismatch）`);
      emit("入力", "m(A)b = 0 を満たすモニックな m（例えば A の最小多項式や特性多項式）を渡すと、A⁻¹b を A の冪と b の積和で作れます。", {dimension: n},
        [matGrid("A", a, S), strip("b", b.map(S)), strip("m（昇冪）", ann.map(S))]);
      const x = blackBoxSolveCore(F, n, apply, b, ann, emit);
      return {steps, answers: {}, result: {x: x ? list(x) : "nullopt"}, raw: x ? (x.length ? join(x) : "-") : "nullopt"};
    }
    const v0 = readVector(input, "v", "v", {max: 5}), e = count(input, "exponent", "exponent", 0, U64_MAX, 10);
    if (v0.length !== n) thrown("invalid_argument", `v の長さ ${v0.length} が dimension = ${n} と違います（black-box vector dimension mismatch）`);
    const m = ann.map(F.norm);
    // 法 1 ではどの値も 0 なので、monic は「最高次が 1 % Mod」と読む（C++ と同じ）
    if (m.length < 2 || m[m.length - 1] !== F.norm(1n)) thrown("invalid_argument", "消去多項式がモニックで次数 1 以上ではありません（annihilator must be monic and have positive degree）");
    const degree = m.length - 1, rec = range(0, degree).map(i => F.sub(0n, m[degree - 1 - i])), w = kitamasaCoefficients(F, rec, e);
    emit("x^e mod m(x) の係数（Kitamasa）", `m(A)v = 0 なら A^e v = Σ w_i A^i v（w = x^e mod m の係数）です。kitamasa_coefficients で w を O(d² log e) で求めます。`,
      {e: S(e), degree}, [matGrid("A", a, S), strip("m（昇冪）", m.map(S)), strip("w", w.map(S))]);
    let power = v0.map(F.norm);
    const result = Array(n).fill(0n), residual = Array(n).fill(0n), rows = [];
    for (let i = 0; i <= degree; ++i) {
      for (let j = 0; j < n; ++j) {
        residual[j] = F.add(residual[j], F.mul(m[i], power[j]));
        if (i < degree) result[j] = F.add(result[j], F.mul(w[i], power[j]));
      }
      rows.push([S(i), join(power), i < degree ? S(w[i]) : "—", join(residual)]);
      if (i < degree) power = apply(power);
    }
    const bad = residual.some(x => x);
    emit(bad ? "m(A)v ≠ 0：domain_error" : "A^e v = Σ w_i A^i v", bad ? "同時に計算した Σ m_i A^i v が 0 になりません。m は v を消さないので、C++ は domain_error を投げます。"
      : "Σ m_i A^i v = 0 を確かめたうえで、w で足し合わせた値を返します。", {}, [table("A^i v", ["i", "A^i v", "w_i", "Σ m_k A^k v（途中）"], rows), strip("A^e v", result.map(S))]);
    if (bad) thrown("domain_error", "多項式が v を消しません（polynomial does not annihilate the supplied vector）");
    return {steps, answers: {}, result: {y: list(result)}, raw: result.length ? join(result) : "-"};
  }

  // ======== 10. Wiedemann 法（wiedemann.hpp）======================================================
  function wiedemannPolynomial(F, n, apply, left, right, emit, label = "") {
    const u = left.map(F.norm);
    let v = right.map(F.norm);
    const seq = Array(2 * n).fill(0n);
    for (let i = 0; i < 2 * n; ++i) { for (let j = 0; j < n; ++j) seq[i] = F.add(seq[i], F.mul(u[j], v[j])); if (i + 1 < 2 * n) v = apply(v); }
    const rows = [];
    const c = berlekampMassey(F, seq, (index, d, conn, length) => rows.push([S(index), S(seq[index]), S(d), S(length)]));
    const result = Array(c.length + 1).fill(1n);
    for (let i = 0; i < c.length; ++i) result[c.length - 1 - i] = F.sub(0n, c[i]);
    if (emit) emit(`${label}s_i = u·A^i v（2n 項）に Berlekamp–Massey`, "最短の漸化式 s_k = Σ c_i s_(k−1−i) を求め、x^L − Σ c_i x^(L−1−i) を昇冪で返します。これは v の最小多項式の約数（u によっては真の約数）です。",
      {length: c.length}, [strip("s", seq.map(S), {empty: "（空）"}), table("Berlekamp–Massey", ["添字", "s", "不一致 d", "長さ L"], rows, {empty: "（空）"}), strip("多項式（昇冪）", result.map(S))]);
    return result;
  }
  function wiedemann(input) {
    const op = choice(input, "op", ["solve", "polynomial"], "solve", "関数");
    const {F, a, n, apply} = blackBoxSetup(input, {what: "Wiedemann 法"});
    const {steps, emit} = recorder();
    if (op === "polynomial") {
      const left = readVector(input, "left", "left u", {max: 5}), right = readVector(input, "right", "right v", {max: 5});
      if (left.length !== n || right.length !== n) thrown("invalid_argument", `u・v の長さ（${left.length}・${right.length}）が dimension = ${n} と違います（Krylov vector dimension mismatch）`);
      emit("入力", "apply（A の掛け算）だけを使います。", {dimension: n}, [matGrid("A", a, S)]);
      const p = wiedemannPolynomial(F, n, apply, left, right, emit);
      return {steps, answers: {}, result: {polynomial: `${join(p)}（${polyText(p)}）`}, raw: join(p)};
    }
    const b = readVector(input, "b", "b", {max: 5}), attempts = Number(count(input, "attempts", "attempts", 0, 20, 8)), seed = count(input, "seed", "seed", 0, U64_MAX, 20261018);
    if (b.length !== n) thrown("invalid_argument", `b の長さ ${b.length} が dimension = ${n} と違います（Wiedemann RHS dimension mismatch）`);
    emit("入力", "A x = b を、A の掛け算だけで解きます（A が正則なら高い確率で成功）。", {dimension: n, attempts}, [matGrid("A", a, S), strip("b", b.map(S))]);
    if (b.every(x => F.norm(x) === 0n)) {
      emit("b = 0：零ベクトルを返す", "右辺が 0 なら x = 0 が解です（乱数は引きません）。", {}, [strip("x", Array(n).fill("0"))]);
      return {steps, answers: {}, result: {x: list(Array(n).fill(0n)), trial: "0"}, raw: n ? join(Array(n).fill(0n)) : "-"};
    }
    const next = mt19937_64(seed);
    for (let trial = 0; trial < attempts; ++trial) {
      const left = range(0, n).map(() => uniform(next, F.p));
      emit(`試行 ${trial + 1}：乱数の u`, "std::mt19937_64(seed) と uniform_int_distribution<int>(0, Mod − 1) で u を引きます。", {trial: trial + 1}, [strip("u", left.map(S))]);
      const m = wiedemannPolynomial(F, n, apply, left, b, emit, `試行 ${trial + 1}：`);
      if (m.length < 2) { emit("次数 0：やり直し", "s がすべて 0 で、多項式が定数 1 でした。次の試行へ進みます。", {trial: trial + 1}, [vars(`試行 ${trial + 1}`, [["多項式", "1（定数）"], ["残りの試行", S(attempts - trial - 1)]])]); continue; }
      const x = blackBoxSolveCore(F, n, apply, b, m, emit);
      if (x) return {steps, answers: {}, result: {x: list(x), trial: S(trial + 1)}, raw: x.length ? join(x) : "-"};
    }
    emit("nullopt", `${attempts} 回の試行で解を確かめられませんでした（A が特異なら解が無いこともあります）。`, {}, [vars("結果", [["x", "nullopt"], ["試行回数", S(attempts)]])]);
    return {steps, answers: {}, result: {x: "nullopt", trial: S(attempts)}, raw: "nullopt"};
  }

  // ======== 11. 低ランク更新（low_rank_update.hpp）================================================
  function lowRank(input) {
    const F = modulus(input, {what: "low_rank_inverse_update_mod"}), K = primeField(F);
    const I = readMatrix(input, "inverse", "A⁻¹", {max: 4}), U = readMatrix(input, "u", "U", {max: 4}), V = readMatrix(input, "v", "V", {max: 4});
    const {steps, emit} = recorder();
    if (I.rows !== I.cols || U.rows !== I.rows || V.rows !== I.rows || U.cols !== V.cols)
      thrown("invalid_argument", `形が合いません（A⁻¹ ${I.rows}×${I.cols}・U ${U.rows}×${U.cols}・V ${V.rows}×${V.cols}。low-rank update dimensions differ）`);
    const prod = (x, y) => { const c = zeros(x.length, y[0] ? y[0].length : 0, 0n); for (let i = 0; i < x.length; ++i) for (let k = 0; k < y.length; ++k) for (let j = 0; j < c[0].length; ++j) c[i][j] = F.add(c[i][j], F.mul(F.norm(x[i][k]), F.norm(y[k][j]))); return c; };
    const n = I.rows, k = U.cols, Vt = range(0, k).map(j => range(0, n).map(i => V.data[i][j]));
    const prodT = (x, y, rowsN, colsN) => (rowsN === 0 || colsN === 0 ? zeros(rowsN, colsN, 0n) : prod(x, y));
    const iu = prodT(I.data, U.data, n, k), kernel = prodT(Vt, iu, k, k);
    for (let i = 0; i < k; ++i) kernel[i][i] = F.add(kernel[i][i], 1n);
    emit("小さい核 K = I + Vᵀ A⁻¹ U", `(A + UVᵀ)⁻¹ = A⁻¹ − A⁻¹U K⁻¹ VᵀA⁻¹（Woodbury の公式）。n×n の逆行列を作り直さず、${k}×${k} の K だけを逆にします。`,
      {n, k}, [matGrid("A⁻¹", I.data.map(r => r.map(F.norm)), S), matGrid("A⁻¹U", iu, S, {empty: "空"}), matGrid("K", kernel, S, {empty: "0×0"})]);
    const ratio = determinantMod(F, kernel);
    const kinv = invert(K, kernel, null);
    let updated = null;
    if (kinv) {
      const right = prodT(Vt, I.data, k, n), corr = k ? prod(prod(iu, kinv), right) : zeros(n, n, 0n);
      updated = range(0, n).map(i => range(0, n).map(j => F.sub(F.norm(I.data[i][j]), corr[i][j])));
      emit("A⁻¹ − A⁻¹U K⁻¹ VᵀA⁻¹", "K⁻¹ があれば更新後の逆行列が求まります。", {}, [matGrid("K⁻¹", kinv, S, {empty: "0×0"}), matGrid("(A + UVᵀ)⁻¹", updated, S)]);
    } else emit("K が特異：nullopt", "K に逆行列が無いと A + UVᵀ も特異なので、low_rank_inverse_update_mod は nullopt を返します。", {}, [matGrid("K", kernel, S)]);
    emit("det(A + UVᵀ) / det(A) = det(K)", "行列式の比は K の行列式です（low_rank_determinant_ratio_mod。graph_combinatorics の determinant_mod で求めます）。", {ratio: S(ratio)}, [vars("結果", [["det(K)", S(ratio)]])]);
    return {steps, answers: {}, result: {inverse: updated ? rowsRaw(updated) : "nullopt", ratio: S(ratio)}, raw: `${updated ? rowsRaw(updated) : "nullopt"} | ${ratio}`};
  }

  // ======== 12. 有限体の拡大（finite_extension_field.hpp）==========================================
  function extension(input) {
    const F = modulus(input, {what: "FiniteExtensionField"}), P = algebra(F);
    const op = choice(input, "op", ["add", "subtract", "multiply", "divide", "inverse", "power"], "multiply", "演算");
    const poly = (key, name) => readVector(input, key, name, {max: 8});
    const fm = poly("modulus", "法の多項式 f（昇冪）"), a = poly("a", "a（昇冪）"), b = poly("b", "b（昇冪）"), e = count(input, "exponent", "exponent", 0, U64_MAX, 5);
    const {steps, emit} = recorder();
    const f = P.monic(fm);
    const show1 = p => `${p.length ? join(p) : "（0）"}（${polyText(p)}）`;
    let irreducible = f.length >= 2;
    const rows = [];
    if (irreducible) {
      const n = f.length - 1, checks = [];
      let r = n;
      for (let p = 2; p <= Math.floor(r / p); ++p) if (r % p === 0) { checks.push(n / p); while (r % p === 0) r /= p; }
      if (r > 1) checks.push(n / r);
      const x = P.mod([0n, 1n], f);
      let h = x;
      for (let i = 1; i <= n; ++i) {
        h = P.power(h, F.p, f);
        let note = "";
        if (checks.includes(i)) {
          const g = P.gcd(P.sub(h, x), f);
          note = `gcd(x^(p^${i}) − x, f) = ${polyText(g)}`;
          if (g.length !== 1) { irreducible = false; rows.push([S(i), polyText(h), note + " → 可約"]); break; }
        }
        rows.push([S(i), polyText(h), note]);
      }
      if (irreducible && !P.equal(h, x)) { irreducible = false; rows[rows.length - 1][2] += " x^(p^n) ≠ x → 可約"; }
    }
    emit("f をモニックにして既約性を確かめる（Rabin の判定）", "次数 n の f が既約 ⇔ x^(p^n) ≡ x (mod f) かつ n の各素因数 q で gcd(x^(p^(n/q)) − x, f) = 1。h = x から p 乗を n 回繰り返します。",
      {degree: Math.max(0, f.length - 1)}, [vars("法", [["入力 f", show1(P.trim(fm))], ["monic(f)", show1(f)]]), table("h = x^(p^i) mod f", ["i", "h", "判定"], rows, {empty: f.length < 2 ? "定数なので既約でない" : "（なし）"})]);
    if (!irreducible) thrown("invalid_argument", "法の多項式が既約でない、または定数です（extension field modulus must be irreducible and nonconstant）");
    const deg = f.length - 1, el = p => { const r = P.mod(p, f); while (r.length < deg) r.push(0n); return r.slice(0, Math.max(deg, r.length)); };
    const A = el(a), B = el(b);
    let result;
    if (op === "add") result = el(P.add(A, B));
    else if (op === "subtract") result = el(P.sub(A, B));
    else if (op === "multiply") result = el(P.mul(A, B));
    else if (op === "power") result = el(P.power(A, e, f));
    else {
      const target = op === "inverse" ? A : B, m = P.trim(f);
      const [g, first] = P.extendedGcd(target, m), ok = g.length === 1 && g[0] === 1n;
      emit(`${op === "inverse" ? "a" : "b"} の逆元（拡張 Euclid）`, "s·t + u·f = gcd(t, f) を求め、gcd = 1 なら s mod f が逆元です。0 には逆元が無く domain_error です。",
        {}, [vars("拡張 Euclid", [["t", show1(P.trim(target))], ["gcd", show1(g)], ["s", show1(first)]])]);
      if (!ok) thrown("domain_error", "0 の逆元を求めました（extension field division by zero）");
      const invt = el(P.mod(first, m));
      result = op === "inverse" ? invt : el(P.mul(A, invt));
    }
    const sym = {add: "a + b", subtract: "a − b", multiply: "a × b", divide: "a ÷ b", inverse: "a⁻¹", power: `a^${e}`}[op];
    emit(`${sym}（mod f）`, `元は次数 ${deg} 未満の多項式で、長さ ${deg} の係数列（昇冪）で返します。積は f で割った余りにします。`, {},
      [vars("元（長さ degree の係数列）", [["a", join(A)], ["b", join(B)], [sym, join(result)]]), vars("多項式", [[sym, polyText(result)]])]);
    return {steps, answers: {}, result: {value: join(result), polynomial: polyText(result), degree: S(deg)}, raw: `${join(f)} | ${join(result)}`};
  }

  const MODELS = {
    inverse: inverseModel, gf2_gauss: gf2Gauss, space_intersection: spaceIntersection, characteristic_polynomial: charpoly,
    characteristic_polynomial_fast: charpolyFast, minimal_polynomial: minimalPolynomial, frobenius_normal_form: frobenius,
    sparse_matrix: sparse, black_box: blackBox, wiedemann, low_rank_update: lowRank, finite_extension_field: extension,
  };
  const helpers = {modulus, arithmetic, primeField, realField, readMatrix, readVector, choice, count, smith, solve, invert, algebra, polyText, limited,
    matGrid, rowsRaw, zeros, xs, mt19937_64, uniform, berlekampMassey, kitamasaCoefficients, determinantMod, PRIMES, ANY};
  const api = {MODES: Object.keys(MODELS), helpers, run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    const out = MODELS[id](input || {});
    out.result = clone(out.result);
    return out;
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.LinearAlgebraField = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
